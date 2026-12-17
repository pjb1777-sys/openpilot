"""Offline comparisons for the EV9 slot-based Group 2 decoder."""
import pytest

from openpilot.kovapilot.tests.test_front_radar_group2 import FIRST, frame, sweep
from openpilot.kovapilot.vehicle.ev9_group2_reader import Group2Reader, MAX_GAP
from openpilot.kovapilot.vehicle.front_radar_group2 import FrontRadarGroup2
from openpilot.kovapilot.vehicle.front_radar_input import Group2TrackInput

STEP = 50_000_000


def confirmed():
  reader = Group2Reader(1)
  for i in range(3):
    packets = sweep((i + 254) % 256)
    reader.update([(STEP*i, packets[:9]), (STEP*i+1, packets[9:])])
  assert len(reader.fresh_tracks(2*STEP+1)) == 1
  return reader


def test_receiver_selected(monkeypatch):
  monkeypatch.setattr("openpilot.kovapilot.vehicle.front_radar_input.messaging.SubMaster", lambda _: None)
  monkeypatch.setattr("openpilot.kovapilot.vehicle.front_radar_input.experiment_enabled", lambda _: True)
  assert type(Group2TrackInput(1).radar) is Group2Reader


def test_slot_migration_requires_new_confirmation():
  ours, reference = Group2Reader(1), FrontRadarGroup2(1)
  for i in range(5):
    packet = [(STEP*i, sweep(i, {FIRST + min(i, 2): 28}))]
    ours.update(packet)
    reference.update(packet)
    if i == 2:
      assert reference.fresh_tracks(STEP*i)
      assert not ours.fresh_tracks(STEP*i)
  assert len(ours.fresh_tracks(4*STEP)) == 1


def test_age_limit():
  reader = confirmed()
  assert not reader.fresh_tracks(2*STEP+2+MAX_GAP)


@pytest.mark.parametrize("fault", ["crc", "short", "duplicate", "counter", "group3", "clock", "mixed", "timeout"])
def test_reject_bad_cycle(fault):
  reader = confirmed()
  packets = sweep(1)
  addr, data, bus = packets[0]
  t = STEP*3
  if fault == "crc":
    packets[0] = addr, data[:-1]+b"X", bus
  elif fault == "short":
    packets[0] = addr, data[:8], bus
  elif fault == "duplicate":
    packets.insert(0, packets[0])
  elif fault == "counter":
    packets = sweep(3)
  elif fault == "group3":
    packets.append(frame(0x400, 1))
  elif fault == "clock":
    t = 0
  elif fault == "mixed":
    packets[5] = sweep(2)[5]
  elif fault == "timeout":
    packets = packets[:-1]
    t += STEP
  reader.update([(t, packets)])
  assert not reader.fresh_tracks(t)
