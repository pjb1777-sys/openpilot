"""EV9 Group 2 receiver for Kova 1.0 review. No CAN output or control code."""
# Ported from local opendbc c8da4821ca2b5bddc0c02d32cdf559ad1e1731bd.
from openpilot.kovapilot.vehicle.front_radar_group2 import CONFIRM_SWEEPS, STALE_NS, Detection, FrontRadarGroup2, Track, valid_crc
from opendbc.car.hyundai.hyundaicanfd import hkg_can_fd_checksum

SLOTS = range(0x3A5, 0x3C5)
DLC = 24
MAX_SPAN = 50_000_000
MAX_GAP = 80_000_000


def present(bus: dict[int, int]) -> bool:
  return all(bus.get(addr) == DLC for addr in SLOTS)


def signed(value: int, bits: int) -> int:
  sign = 1 << (bits - 1)
  return (value ^ sign) - sign


def unpack(data: bytes) -> tuple[float, float, float] | None:
  if data[5] <= 10 or (data[3] & 3) not in (2, 3):
    return None
  raw = int.from_bytes(data, 'little')
  x = ((raw >> 63) & 8191) * .05
  y = signed((raw >> 76) & 4095, 12) * .05
  v = signed((raw >> 88) & 16383, 14) * .01
  # Same distance reference as the EV9 display decoder, not a Group 3 object centre.
  return (x, y, v) if 0.2 < x < 200 and abs(y) <= 30 else None


class Group2Reader(FrontRadarGroup2):
  """Only publish complete, CRC-checked cycles. A slot is not a permanent vehicle ID."""

  def __init__(self, bus: int):
    super().__init__(bus)
    self.serial = 0
    self.now = 0
    self.report_ns: int | None = None
    self.idle = 0
    self.pending: dict[int, bytes] = {}
    self.first = 0
    self.counter = -1
    self.discard: int | None = None
    self.last: tuple[int, int] | None = None
    self.slots: dict[int, Track] = {}

  def fresh_tracks(self, now_ns: int) -> tuple[Track, ...]:
    if self.last is None or now_ns - self.last[0] > MAX_GAP:
      return ()
    return super().fresh_tracks(now_ns)

  def _clear(self):
    self.pending.clear()
    self.slots.clear()
    self.tracks = ()
    self.last_sweep_ns = None
    self.confirmed_sweeps = 0
    self.last = None

  def _error(self, discard=None):
    self.discard = discard
    self._clear()
    self.report_ns = self.now
    self.idle = 0

  def _complete(self):
    elapsed = (self.now - self.last[0]) * 1e-9 if self.last else 0.
    slots = {}
    for addr in SLOTS:
      obj = unpack(self.pending[addr])
      if obj is None:
        continue
      point = Detection(*obj, self.pending[addr][5])
      prev = self.slots.get(addr)
      if prev is not None:
        old = prev.detection
        if (point.age >= old.age and abs(point.distance - old.distance - old.relative_speed * elapsed) <= 5
            and abs(point.lateral - old.lateral) <= 2.5 and abs(point.relative_speed - old.relative_speed) <= 3):
          slots[addr] = Track(prev.track_id, point, prev.hits + 1)
          continue
      self.serial += 1
      slots[addr] = Track(self.serial, point, 1)

    self.pending.clear()
    self.last = (self.now, self.counter)
    self.last_sweep_ns = self.now
    self.confirmed_sweeps = min(CONFIRM_SWEEPS, self.confirmed_sweeps + 1)
    self.slots = slots
    self.tracks = tuple(slots.values())

  def update(self, packets) -> None:
    self.idle += 1
    for ts, frames in packets:
      if ts < self.now:
        self.now = ts
        self.last_group3_ns = None
        return self._error()
      self.now = ts
      if self.report_ns is None:
        self.report_ns = ts
      if (self.pending and ts - self.first > MAX_SPAN) or (self.last and ts - self.last[0] > MAX_GAP):
        self._error(self.counter)
      for addr, data, src in frames:
        if src != self.bus:
          continue
        if 0x400 <= addr <= 0x41D and valid_crc(addr, data):
          self.last_group3_ns = ts
          return self._error()
        if addr not in SLOTS or (self.last_group3_ns is not None and ts - self.last_group3_ns <= STALE_NS):
          continue
        if len(data) != DLC or int.from_bytes(data[:2], 'little') != hkg_can_fd_checksum(addr, None, data):
          return self._error(self.counter if self.pending else None)
        if data[2] == self.discard:
          continue
        self.discard = None
        if self.pending and data[2] != self.counter:
          # A capture may start mid-cycle. Keep the beginning of the next cycle.
          self._error()
        if not self.pending:
          if self.last and data[2] != (self.last[1] + 1) % 256:
            return self._error(data[2])
          self.first, self.counter = ts, data[2]
        if addr in self.pending:
          return self._error(self.counter)
        self.pending[addr] = data
        if len(self.pending) == len(SLOTS):
          if self.last and ts <= self.last[0]:
            return self._error()
          self._complete()
          self.report_ns = ts
          self.idle = 0
    if self.idle >= 8 or (self.report_ns is not None and self.now - self.report_ns > MAX_GAP):
      return self._error(self.counter if self.pending else None)
