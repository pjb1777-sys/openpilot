"""EV9 camera-view inset. Read-only, never a source of control or HUD messages."""
import math
import time
import logging

_reader = None
_failed = False
FRESH_NS = 150_000_000
COL = {"left": -1, "ego": 0, "right": 1}


def icons(objects):
  """Nearest displayed contact per lane and side-rear sector. No following-status inference."""
  sectors = {}
  for obj in objects:
    lane = COL.get(obj.get("lane"))
    d = float(obj["distanceMeters"])
    if lane is None or obj.get("kind") != "vehicle" or not math.isfinite(d):
      continue
    if obj["id"] >= 0:
      # A confirmed crossing doesn't fit a lane-column display.
      if not 0 < d <= 60 or "motionHeadingRadians" in obj:
        continue
      sector = (lane, False)
    elif lane and obj.get("approximate") and -35 <= d < 0:
      sector = (lane, True)
    else:
      continue
    if sector not in sectors or abs(d) < abs(sectors[sector]):
      sectors[sector] = d
  return [(lane, rear, d) for (lane, rear), d in sorted(sectors.items())]


def contacts(ui, now_ns):
  global _reader
  cp = ui.CP
  if not ui.started or cp is None or cp.carFingerprint != "KIA_EV9" or not cp.radarUnavailable:
    return []
  sm = ui.sm
  for service in ("carState", "modelV2"):
    if not (sm.valid[service] and sm.alive[service] and 0 <= now_ns - sm.logMonoTime[service] < FRESH_NS):
      return []
  if not sm["carState"].canValid or str(sm["carState"].gearShifter) == "reverse":
    return []
  if _reader is None:
    # Independent subscriber on a low-priority worker. Never call Link.sent or open a WebSocket.
    from openpilot.kovapilot.gateway.ev9_link import Link
    _reader = Link()
  frame, info = _reader.attach({})
  if info is None or not 0 <= time.monotonic_ns() - info[0] < FRESH_NS:
    return []
  from openpilot.kovapilot.gateway.radar_objects import rear_cell_objects, blind_spot_sides, blind_spot_objects
  objects = frame["objects"] + rear_cell_objects(sm, now_ns)
  return icons(blind_spot_objects(objects, blind_spot_sides(sm, now_ns)))


def paint(rl, rect, cars):
  if not cars or rect.width < 340 or rect.height < 235:
    return
  # Stay inside the camera panel, left of the confidence indicator. No alert colours.
  x = int(rect.x + rect.width) - 95
  y = int(rect.y + rect.height) - 54
  ink = rl.Color(10, 22, 32, 203)
  rule = rl.Color(192, 213, 224, 96)
  def box(cx, cy, w, h, color, radius=0.38):
    rl.draw_rectangle_rounded(rl.Rectangle(cx - w / 2, cy - h / 2, w, h), radius, 5, color)
  def car(cx, cy, body):
    box(cx, cy, 13, 21, body)
    box(cx, cy - 4, 9, 4, ink)
    box(cx, cy + 5, 9, 3, ink)
  box(x, y - 26, 86, 122, ink, 0.23)
  for offset in (-13, 13):
    for dy in range(-75, 29, 15):
      box(x + offset, y + dy, 1.5, 8, rule)
  car(x, y, rl.Color(243, 246, 249, 246))
  for lane, rear, d in cars:
    dy = min(21, round(-d * 0.9)) if rear else -26 - round(d * 0.78)
    car(x + lane * 26, y + dy, rl.Color(151, 180, 206, 245) if rear else rl.Color(78, 210, 245, 248))


def render(rl, rect, ui):
  global _failed
  if _failed:
    return
  try:
    paint(rl, rect, contacts(ui, time.monotonic_ns()))
  except Exception:
    _failed = True
    logging.getLogger(__name__).exception("EV9 inset disabled")
