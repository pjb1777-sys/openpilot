"""Opt-in EV9 right-to-left clearance experiment.

Positive curvature points right. Width is a 1.98 m body approximation.
The thresholds below are experimental, not validated tire-clearance limits.
"""
import math
import numpy as np


def preview_margins(model):
    """Compare the path and both lane boundaries at the same 10 m section."""
    if len(model.laneLines) < 3 or len(model.laneLineProbs) < 3:
        return math.nan, math.nan, False
    curves = []
    for line in (model.laneLines[1], model.position, model.laneLines[2]):
        x, y = np.asarray(line.x), np.asarray(line.y)
        if len(x) < 3 or len(x) != len(y):
            return math.nan, math.nan, False
        # A distant hairpin can turn back in x. Only the contiguous near-field
        # branch covering the measurement section is relevant.
        turns = np.flatnonzero(np.diff(x) <= 0)
        stop = int(turns[0])+1 if len(turns) else len(x)
        x, y = x[:stop], y[:stop]
        if len(x) < 3 or not np.isfinite(np.r_[x,y]).all() or x[0] > 8 or x[-1] < 12:
            return math.nan, math.nan, False
        curves.append((x, y))
    left, path, right = curves
    centers = [float(np.interp(10, *curve)) for curve in curves]
    slopes = [float(np.interp(10.5, *curve)-np.interp(9.5, *curve)) for curve in curves]
    normal_width = (centers[2]-centers[0])/math.hypot(1, (slopes[0]+slopes[2])/2)
    if not 2.6 <= normal_width <= 4.5:
        return math.nan, math.nan, False
    heading = math.atan(slopes[1])
    margins = []
    for side, curve, slope in ((-1, left, slopes[0]), (1, right, slopes[2])):
        x = 10-side*.99*math.sin(heading)
        y = centers[1]+side*.99*math.cos(heading)
        margins.append(side*(np.interp(x, *curve)-y)/math.hypot(1, slope))
    return float(margins[0]), float(margins[1]), True


class LeftClearanceCandidate:
    def __init__(self):
        self.last = None
        self.last_right = -math.inf
        self.reset()

    def reset(self):
        self.filtered_left = None
        self.pending = None
        self.active = False
        self.output = 0.
        self.reason = "off"
        self.last_confident = -math.inf

    def update(self, t, left, right, speed, target, requested, confidence, eligible):
        if self.last is None or not 0 < t-self.last <= .2:
            self.last_right = -math.inf
            self.reset()
        dt = .05 if self.last is None else max(0., min(.2, t-self.last))
        self.last = t
        if not all(math.isfinite(x) for x in (t, speed, target, requested, confidence)):
            self.reset()
            self.reason = "invalid"
            return 0.
        if eligible and target > .003:
            self.last_right = t
        if not eligible:
            self.reset()
            self.reason = "excluded"
            return 0.
        if target >= -.003 or requested >= 0:
            self.reset()
            self.reason = "not_left_turn"
            return 0.
        if not self.active and t-self.last_right > 10:
            self.reset()
            self.reason = "no_recent_right_turn"
            return 0.
        if not all(math.isfinite(x) for x in (left, right)) or not 5 <= speed <= 25:
            self.reset()
            self.reason = "invalid_geometry_or_speed"
            return 0.
        # A lower hold threshold prevents repeated toggles near 0.85.
        threshold = .75 if self.active else .85
        if right <= .45:
            self.reset()
            self.reason = "opposite_clearance"
            return 0.
        if confidence < threshold:
            if self.active and t-self.last_confident <= .20:
                # No new correction from uncertain perception. Decay the
                # previous candidate for at most 200 ms, then stop.
                self.output = min(self.output*math.exp(-dt/.15),
                                  .10/speed**2, .08*abs(target),
                                  2*max(0.,right-.45)/100)
                self.reason = "confidence_decay"
                return self.output
            self.reset()
            self.reason = "confidence"
            return 0.
        self.last_confident = t
        alpha = 1-math.exp(-dt/.20)
        self.filtered_left = left if self.filtered_left is None else self.filtered_left + alpha*(left-self.filtered_left)
        if self.active and self.filtered_left >= .45:
            self.active = False
            self.pending = None
        if not self.active:
            if self.filtered_left < .30:
                if self.pending is None:
                    self.pending = t
                self.active = t-self.pending >= .30
            else:
                self.pending = None
        limit = min(.10/speed**2, .08*abs(target))
        desired = 0.
        if self.active:
            shift = max(0., min(.45-self.filtered_left, right-.45, .15))
            desired = min(2*shift/100, limit)
        self.output += (1-math.exp(-dt/.30))*(desired-self.output)
        self.output = min(self.output, limit, 2*max(0.,right-.45)/100)
        if self.output < 1e-7:
            self.output = 0.
        self.reason = "active" if self.active else "release" if self.output else "waiting"
        return self.output



class EV9ClearanceTest:
    """Bound the experiment to fresh EV9 laneless inputs and driver permission."""
    def __init__(self):
        self.candidate = LeftClearanceCandidate()
        self.last_model_time = None
        self.delta = 0.
        self.left = self.right = math.nan
        self.reason = "disabled"

    def clear(self, reason):
        self.candidate = LeftClearanceCandidate()
        self.last_model_time = None
        self.delta = 0.
        self.left = self.right = math.nan
        self.reason = reason

    def adjust(self, model, cs, *, enabled, fingerprint, lateral_active,
               laneless, fresh, model_time, requested):
        target = float(model.action.desiredCurvature)
        permitted = (enabled and fingerprint == "KIA_EV9" and lateral_active and laneless
                     and fresh and not cs.steeringPressed and not cs.leftBlinker
                     and not cs.rightBlinker and not cs.steerFaultTemporary
                     and not cs.steerFaultPermanent and str(model.meta.laneChangeState) == "off"
                     and math.isfinite(cs.vEgo) and 5 <= cs.vEgo <= 25
                     and math.isfinite(target) and math.isfinite(requested)
                     and math.isfinite(model_time))
        if not permitted:
            self.clear("disabled" if not enabled else "inhibited")
            return target
        if self.last_model_time is None or model_time != self.last_model_time:
            self.left, self.right, valid = preview_margins(model)
            confidence = min(model.laneLineProbs[1], model.laneLineProbs[2]) if len(model.laneLineProbs) >= 3 else 0.
            self.delta = self.candidate.update(model_time, self.left, self.right, cs.vEgo,
                                               target, requested, confidence, valid)
            self.reason = self.candidate.reason
            self.last_model_time = model_time
        # Recheck limits at the control rate, including held model frames.
        if target >= -.003 or requested >= 0:
            self.delta = 0.
        self.delta = min(self.delta, .10/cs.vEgo**2, .08*abs(target))
        return target + self.delta
