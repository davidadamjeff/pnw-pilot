"""leadconfirm-se (2026-12-29): a NEW car far ahead must be seen for a moment, in our lane, before we brake for it.

Why: 2026-12-28 22:52 (139 km/h, empty lane, three bookmarks) the camera believed in a car ~100 m ahead for less than
0.1 s at a time. radard's lead probability rises at once, so one frame made a lead, and the radar matched it to a truck in
the lane to the right (81 km/h, 2.1-2.5 m beside our path): braking to -2.5 m/s^2 for nothing. leadTwo did it first.

How: the camera's own (unfiltered) probability must have been > 0.5 for NEED_S within the last WINDOW_S, for this very car.
A radar car beside our path needs longer, an established moving radar car on our path is accepted at once, and so is a car
that needs real braking now. Near or slow: no waiting. Once accepted it stays accepted, also through short gaps.

Pure: no params, no clock. It can only hold a lead back, never make one up."""
import math

FAR_M = 60.0                 # m: nearer than this, never wait
MIN_V = 70.0 / 3.6           # m/s: slower than this, never wait
PROB = 0.5
WINDOW_S = 1.0
NEED_S = 0.3
NEED_OFF_S = 1.0             # radar car more than OFF_LAT_M beside our path
OFF_LAT_M = 1.7              # m, half a lane
ON_LAT_M = 1.0               # m, radar car on our path ...
ON_CNT = 10                  # ... for this many radar updates, and moving
ON_MIN_V = 3.0               # m/s
URGENT_A = 2.5               # m/s^2 needed to match its speed STOP_M behind it: do not wait
STOP_M = 10.0
GONE_S = 1.0                 # an accepted car may be away this long
SAME_V = 5.0                 # m/s closing faster than the accepted car = another car
SAME_D = 25.0                # m nearer than the accepted car = another car


class LeadConfirm:
  def __init__(self) -> None:
    self.ok = None             # (distance, vRel) of the accepted car
    self.ok_t = -1e9
    self.cand = None           # the same for the one being watched
    self.seen: list[tuple[float, bool]] = []       # (t, camera saw it)
    self.held = False

  @staticmethod
  def _same(a, d, v) -> bool:
    return a is not None and v > a[1] - SAME_V and d > a[0] - SAME_D

  def update(self, t: float, v_ego: float, lead: dict, prob: float, off_path: float | None, cnt: int) -> bool:
    """True = use this lead. off_path: m beside our path (None = unknown). cnt: radar updates of its track (0 = camera)."""
    self.held = False
    self.seen = [s for s in self.seen if t - WINDOW_S < s[0] <= t]
    if not lead.get("status"):
      self.seen.append((t, False))
      return True
    d, v = float(lead["dRel"]), float(lead["vRel"])
    if not (math.isfinite(d) and math.isfinite(v)):
      return True
    if d < FAR_M or v_ego < MIN_V or (t - self.ok_t < GONE_S and self._same(self.ok, d, v)):
      self.ok, self.ok_t, self.cand = (d, v), t, None
      return True
    if not self._same(self.cand, d, v):
      self.seen = []
    self.cand = (d, v)
    self.seen.append((t, prob > PROB))
    off = lead.get("radar") and off_path is not None and not abs(off_path) <= OFF_LAT_M
    urgent = v < 0.0 and v * v / (2.0 * max(d - STOP_M, 1.0)) > URGENT_A
    on = (lead.get("radar") and off_path is not None and abs(off_path) <= ON_LAT_M and cnt >= ON_CNT
          and float(lead["vLead"]) >= ON_MIN_V)
    need = (NEED_S if off else 0.0) if urgent else NEED_OFF_S if off else 0.0 if on else NEED_S
    n = sum(1 for _, s in self.seen if s)
    if n * 0.05 >= need - 1e-6:
      self.ok, self.ok_t, self.cand = (d, v), t, None
      return True
    self.held = True
    return False
