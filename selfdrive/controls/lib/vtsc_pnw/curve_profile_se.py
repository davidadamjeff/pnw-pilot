"""curveprofile-se (2026-12-23): one speed profile over the whole camera path instead of a single apex + state machine.

Why: the apex machine (idle/brake/hold/release) picks ONE sharpest point. Once in a curve that point is ~0 m ahead, so
idle never armed (19:20:12: 90 km/h where the camera said 72-80), and incurve-se switched itself on and off around
1.10 x the curve speed: gas/brake/gas inside the curve in simulation.

How: every point of the path has a curve speed v_i (the driver's sideways accel, latprofile-se). Braking softly at B
from here, the speed allowed NOW because of point i is sqrt(v_i^2 + 2*B*d_i). The cap is the smallest of those, plus the
curve the car is in right now. No states, so nothing to toggle: it falls ahead of the curve, stays through it and rises
as the road straightens.

The camera under-reads far curves in town, not on the motorway. 501 rlogs of 2026-12-22, true/seen sideways accel when
it sees 1.2-2.5 m/s^2 (median): 40-70 km/h 1.10 at 2 s, 1.20 at 4 s, 1.24 at 5 s; 70-100 km/h 1.00-1.02; above that
0.95-1.05. (Measured the other way, seen/true for curves known to be real, it looks far worse, but correcting by that
number brakes for curves that are not there.) SEEN corrects in town and fades out to nothing at SEEN_V[1].

Pure: no params, no clock. Reduce-only, the caller clamps to the set speed."""
import math
from collections import deque

from openpilot.selfdrive.controls.lib.vtsc_pnw import vtsc_constants as C
from openpilot.selfdrive.controls.lib.vtsc_pnw.vtsc_pnw import LAT_PROFILE_V, LAT_PROFILE_A

B = 0.55                   # m/s^2, planned slowing before a curve (lift-off/regen; the driver starts ~4 s before)
LEAD_S = 1.2               # s, be at the curve speed this long before the point (actuator + planner lag)
SEEN_T = (0.0, 1.0, 2.0, 3.0, 4.0, 8.0)
SEEN = (1.0, 0.92, 0.90, 0.85, 0.78, 0.72)
SEEN_V = (80.0 / 3.6, 120.0 / 3.6)
CONFIRM_S = 0.25           # s, every tick this long must ask for the lower cap (one odd model frame does nothing)
DROP = 1.5                 # m/s^2, fastest the cap falls when a curve is seen late
RISE = 1.2                 # m/s^2, cap rise once the road is straight again
RISE_CURVE = 0.4           # m/s^2, ... while still turning
TURNING_LAT = 0.8          # m/s^2 sideways: "still turning"
NOW_LAT_MIN = 1.0          # m/s^2 sideways: below this the curve we are in does not limit
# Straightening up after a lane change bends the path 1.5-2 m/s^2 at 0.5-1 s and is gone at 2 s (4b/1 34 s, 40/14 8 s):
# it would have braked in the middle of an overtake. A real curve goes on, so near points count only as far as the
# path 2-4.5 s ahead bends too, and the SEEN correction is off meanwhile.
LC_MIN_V = 70.0 / 3.6      # m/s
LC_NEAR_S = 2.0            # s
LC_FAR_S = 4.5             # s
LC_LAT_MAX = 3.0           # m/s^2: no lane change bends this hard, so it is the road
LC_HOLD_S = 2.0            # s after the blinker/lane change ended
NOW_TAU = 0.3              # s, filter on the measured sideways accel
BAND = 0.3                 # m/s, no rise for less than this
# curvekeep-se (2026-12-24, closed-loop test): when the camera lost a curve for 1 s just before it, the cap rose at once
# and we went in 10-13 km/h too fast (3.8 instead of 2.6 m/s^2 sideways). A confirmed curve ahead is now remembered.
KEEP_S = 1.5               # s a confirmed curve is kept after the camera stopped seeing it
KEEP_SHARPER = 2.0         # m/s: a curve this much slower than the kept one needs its own confirmation
KEEP_GONE = 0.5            # "stopped seeing it": less than this share of its curvature is left ahead
# mwaycurve-se (driver 2026-12-29: no slowing for curves on the motorway, unless we take an exit with a curve). A curve
# that needs less than the exit speed cannot be the motorway itself (R < ~300 m), so it is the exit and slows as usual.
# Any other motorway curve is left alone up to MWAY_LAT: at 130 km/h that is also all openpilot is allowed to steer.
MWAY_EXIT_V = 80.0 / 3.6         # m/s
MWAY_EXIT_BLINKER_V = 90.0 / 3.6 # m/s, ... with the blinker on lately
MWAY_LAT = 3.0                   # m/s^2


def interp(x: float, xs, ys) -> float:
  if x <= xs[0]:
    return ys[0]
  for i in range(1, len(xs)):
    if x <= xs[i]:
      return ys[i - 1] + (x - xs[i - 1]) / (xs[i] - xs[i - 1]) * (ys[i] - ys[i - 1])
  return ys[-1]


def curve_speed(k: float, scale: float = 1.0) -> float:
  """Closed form of vtsc_pnw.v_safe_profile (that one bisects: too slow for 33 points at 20 Hz)."""
  if not math.isfinite(k) or k <= C.MIN_CURVATURE:
    return float('inf')
  vs, as_ = LAT_PROFILE_V, LAT_PROFILE_A
  v = math.sqrt(scale * as_[0] / k)
  if v <= vs[0]:
    return v
  for i in range(1, len(vs)):
    if vs[i] * vs[i] * k >= scale * as_[i]:                       # crossing lies in this segment: k v^2 = m v + c
      m = scale * (as_[i] - as_[i - 1]) / (vs[i] - vs[i - 1])
      c = scale * as_[i - 1] - m * vs[i - 1]
      return (m + math.sqrt(m * m + 4.0 * k * c)) / (2.0 * k)
  return math.sqrt(scale * as_[-1] / k)


def motorway_curve_speed(k: float, scale: float, exit_v: float) -> float:
  """curve_speed, but on the motorway only an exit's curve (slower than exit_v) limits like on other roads."""
  v = curve_speed(k, scale)
  return v if v < exit_v or v == float('inf') else max(v, math.sqrt(MWAY_LAT / k))


class CurveProfile:
  def __init__(self) -> None:
    self.reset()

  def reset(self) -> None:
    self.cap = None
    self._free = True                                             # nothing limited on the last tick
    self.lat = 0.0
    self._asks = deque()
    self._sharper = 0.0                                           # s the camera has seen a clearly sharper one than kept
    self._kept = None                                             # [curvature, distance, curve speed, age] of that curve
    self._t = 0.0
    self.bind = (0.0, -1.0, float('inf'), "none")                 # curvature, distance, curve speed, who

  def _want(self, v_ego, curvs, dists, scale, pen, map_pt, lane_change, exit_v=0.0):
    best, bind = float('inf'), (0.0, -1.0, float('inf'), "none")

    def point(k, d, v, room, who):
      nonlocal best, bind
      v = max(v - pen, C.V_MIN)
      w = math.sqrt(v * v + 2.0 * B * max(room, 0.0))
      if w < best:
        best, bind = w, (k, d, v, who)

    def speed(k):
      return motorway_curve_speed(k, scale, exit_v) if exit_v > 0.0 else curve_speed(k, scale)

    ve = max(v_ego, 3.0)
    town = interp(v_ego, SEEN_V, (1.0, 0.0))
    moving_over = lane_change and v_ego > LC_MIN_V
    goes_on = max((k for k, d in zip(curvs, dists, strict=False)
                   if math.isfinite(k) and LC_NEAR_S * ve <= d <= LC_FAR_S * ve), default=0.0) if moving_over else 0.0
    for k, d in zip(curvs, dists, strict=False):
      if not (math.isfinite(k) and math.isfinite(d)) or d > ve * C.LOOKAHEAD_MAX_S:
        continue
      if not moving_over:
        k = k / (1.0 - town * (1.0 - interp(d / ve, SEEN_T, SEEN)))
      elif d < LC_NEAR_S * ve and k * ve * ve < LC_LAT_MAX:
        k = min(k, goes_on)
      v = speed(k)
      if v < 80.0:
        point(k, d, v, d - LEAD_S * v_ego, "vis")
    if self.lat >= NOW_LAT_MIN and v_ego > 5.0:
      k = self.lat / (v_ego * v_ego)
      v = speed(k)
      if v < 80.0:
        point(k, 0.0, v, 0.0, "now")
    if map_pt is not None:
      k, d, v = map_pt
      if math.isfinite(v) and d >= 0.0:
        point(k, d, v, d - C.APEX_FINISH_S * v_ego, "map")
    return best, bind

  def forget(self) -> None:
    """The camera's curves are switched off."""
    self._kept = None

  def _keep(self, want, bind, v_ego, dt):
    kept = self._kept
    if kept is not None:
      kept[1] -= v_ego * dt
      kept[3] += dt
      if kept[3] > KEEP_S or kept[1] <= 0.0:
        kept = self._kept = None
    if bind[3] == "vis" and bind[1] > 0.0 and (kept is None or bind[0] >= KEEP_GONE * kept[0]):
      # confirmed = the cap already follows it (every tick for CONFIRM_S)
      self._sharper = self._sharper + dt if kept is not None and bind[2] < kept[2] - KEEP_SHARPER else 0.0
      if self.bind[3] in ("vis", "kept") and (self._sharper <= 0.0 or self._sharper >= CONFIRM_S):
        self._kept = [bind[0], bind[1], bind[2], 0.0]
    elif kept is not None:
      w = math.sqrt(kept[2] * kept[2] + 2.0 * B * max(kept[1] - LEAD_S * v_ego, 0.0))
      if w < want:
        return w, (kept[0], kept[1], kept[2], "kept")
    return want, bind

  def update(self, v_ego: float, v_cruise: float, curvs, dists, lat_now: float, scale: float, dt: float,
             pen: float = 0.0, map_pt=None, drop: float = DROP, lane_change: bool = False,
             exit_v: float = 0.0) -> float:
    """The cap (m/s), <= v_cruise. curvs/dists: the camera path (empty = camera off). lat_now: measured sideways accel.
    map_pt: (curvature, distance, curve speed) of the map curve that passed the map's own checks, or None.
    lane_change: moving over (or just did): see LC_MIN_V. exit_v: > 0 on the motorway, see MWAY_EXIT_V."""
    lat_now = abs(lat_now) if math.isfinite(lat_now) else 0.0
    self.lat += (lat_now - self.lat) * min(1.0, dt / NOW_TAU)
    want, bind = self._want(v_ego, curvs, dists, scale, pen, map_pt, lane_change, exit_v)
    want, bind = self._keep(want, bind, v_ego, dt)
    self._t += dt
    self._asks.append((self._t, want))
    while len(self._asks) > 1 and self._asks[1][0] <= self._t - CONFIRM_S + 1e-6:
      self._asks.popleft()
    want = min(max(w for _, w in self._asks), v_cruise)
    self.bind = bind if want < v_cruise - 0.1 else (0.0, -1.0, float('inf'), "none")
    if self.cap is None or (self._free and want >= v_cruise):     # a raised set speed is not a curve exit: no ramp
      self.cap = v_cruise
    self.cap = min(self.cap, v_cruise)
    if want < self.cap:
      self.cap = max(want, min(self.cap, v_ego + 0.3) - drop * dt)
    elif want > self.cap + BAND or want >= v_cruise:
      turning = self.lat >= TURNING_LAT
      start = max(self.cap, min(v_ego, want))
      self.cap = min(want, start + (RISE_CURVE if turning else RISE) * dt)
    self.cap = max(min(self.cap, v_cruise), min(C.V_MIN, v_cruise))
    self._free = self.cap >= v_cruise - 1e-6
    return self.cap
