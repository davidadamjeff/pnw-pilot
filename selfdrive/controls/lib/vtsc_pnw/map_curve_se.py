"""mapcurve2-se (driver 2026-12-24): the map as an early hint for curves, checked against the green path on screen.

The map sees a curve 200-400 m ahead, the camera only when it is close. But the map follows one guessed road, and its
position is a GPS fix that is 1-2 s old. So a map curve is judged by its SHAPE, not by where its points lie: how much
the road turns around the curve on the map against how much the camera's path turns there, with the map allowed to
slide +-SLIDE_M. Three answers, and each gives the map a different say:
  agree   the path turns the same way             -> brake normally to the curve speed
  unseen  the path does not reach the curve yet   -> ease off only (EASE_A)
  no      the path goes straight on past it       -> ignore the map
22 Dec logs, mapd 2.3.1 replayed on the Mac: beyond ~90 m the path often misses real curves, so "no" only counts nearer.
"""
import math

_R = 6371000.0
MIN_S = 5.0                # m: closer, the camera and the measured yaw take over
MAX_S = 450.0
MAX_OFF = 12.0             # m sideways from the map road / degrees from its direction: else we are on another road
MAX_BEARING = 25.0
MAX_AGE = 4.0              # s: an older GPS fix is no position
WINDOW_M = 30.0            # the turn is measured this far on both sides of the curve
SLIDE_M = 35               # the map may be this wrong along the road
BEND_GAP_M = 60.0          # m: map points nearer each other than this are one bend
MIN_TURN = 0.05            # rad: less is no curve worth checking
AGREE, NO = 0.5, 0.25      # camera turn / map turn
NO_WITHIN = 90.0           # m: the camera's "straight" counts only this near
NO_S = 0.3                 # s it must last
JUNCTION_V = 35.0 / 3.6    # slower than this = a turn at a junction: only with the blinker or the camera
PLAN_A = 0.6               # m/s^2 the slowing is planned with
EASE_A = 0.6               # m/s^2 at most while only the map knows
BRAKE_A = 1.0              # m/s^2 at most once the camera agrees
# rampgas-se (2026-12-29 12:43, a ramp with R ~100 m): the map showed the curve 291 m ahead, lost it for 5 s while it guessed
# another way, and we sped up from 74 to 97 km/h into it; then 1.0 m/s^2 was too little. A curve the map has just shown is
# remembered: no speeding up towards it (no braking either). And with the camera agreeing, a late curve may take more.
LATE_A = 2.0               # m/s^2 at most when the camera agrees and the curve needs it
LATE_K = 1.15              # ... this much of what it needs
MEM_S = 6.0                # s a lost curve is remembered
MEM_NEAR = 60.0            # m: nearer than this the camera decides alone
MEM_MIN_V = 35.0 / 3.6     # slower than this in the map = a junction, not remembered (JUNCTION_V)
RELAX_A = 1.2              # m/s^2 the cap rises with
END_LEAD_S = 1.0           # be done this long before the curve
T_IDXS = [10.0 * (i / 32.0) ** 2 for i in range(33)]


def _interp(x, xs, ys):
  if x <= xs[0]:
    return ys[0]
  if x >= xs[-1]:
    return ys[-1]
  lo, hi = 0, len(xs) - 1
  while hi - lo > 1:
    m = (lo + hi) // 2
    lo, hi = (m, hi) if xs[m] <= x else (lo, m)
  d = xs[hi] - xs[lo]
  return ys[lo] + (ys[hi] - ys[lo]) * ((x - xs[lo]) / d if d > 0 else 1.0)


def road_ahead(points, lat, lon, bearing, adv):
  """(s[], v[], heading[]) along the map road from the car, adv m past the fix; heading + = right. None: not on it."""
  c = math.cos(math.radians(lat))
  xy, vs = [], []
  for p in points:
    e = math.radians(float(p["longitude"]) - lon) * _R * c
    n = math.radians(float(p["latitude"]) - lat) * _R
    v = float(p.get("velocity", 0.0))
    if not (math.isfinite(e) and math.isfinite(n) and math.isfinite(v)) or (xy and math.hypot(e - xy[-1][0], n - xy[-1][1]) < 0.05):
      continue
    xy.append((e, n))
    vs.append(v)
  if len(xy) < 4:
    return None
  best, s, hs, acc = None, [0.0], [], 0.0
  for (x0, y0), (x1, y1) in zip(xy, xy[1:], strict=False):
    dx, dy = x1 - x0, y1 - y0
    ln = math.hypot(dx, dy)
    h = math.atan2(dx, dy)
    hs.append(h if not hs else hs[-1] + (h - hs[-1] + math.pi) % (2 * math.pi) - math.pi)
    u = min(max(-(x0 * dx + y0 * dy) / ln ** 2, 0.0), 1.0)
    off = math.hypot(x0 + u * dx, y0 + u * dy)
    db = abs((math.degrees(h) - bearing + 180.0) % 360.0 - 180.0)
    if db <= MAX_BEARING and off <= MAX_OFF and (best is None or off < best[0]):
      best = (off, acc + u * ln)
    acc += ln
    s.append(acc)
  if best is None:
    return None
  return [x - best[1] - adv for x in s], vs, [hs[0], *hs]     # heading[i] = after the turn before point i


def camera_heading(model):
  """(x[], heading[]) of the model path, + = right; None when it is missing or broken."""
  x, z, t = [float(q) for q in model.position.x], [float(q) for q in model.orientationRate.z], T_IDXS
  if len(x) != len(t) or len(z) != len(t) or not all(map(math.isfinite, x)) or not all(map(math.isfinite, z)):
    return None
  h, out = 0.0, [0.0]
  for i in range(1, len(t)):
    h += (z[i] + z[i - 1]) / 2.0 * (t[i] - t[i - 1])
    out.append(h)
    if x[i] < x[i - 1]:
      return None
  return x, out


def judge(road, st, cam):
  """'agree' | 'unsure' | 'no' | 'unseen' | 'flat' for the map curve st m ahead."""
  s, _, h = road
  turn = _interp(st + WINDOW_M, s, h) - _interp(st - WINDOW_M, s, h)
  if abs(turn) < MIN_TURN:
    return "flat"
  if cam is None or cam[0][-1] < st + WINDOW_M - 10.0:
    return "unseen"
  x, c = cam
  r = max(((_interp(st + WINDOW_M + d, x, c) - _interp(max(st - WINDOW_M + d, 0.0), x, c)) / turn
           for d in range(-SLIDE_M, SLIDE_M + 1, 7) if st + WINDOW_M + d <= x[-1]), default=0.0)
  if r >= AGREE:
    return "agree"
  return "no" if r < NO and st <= NO_WITHIN else "unseen" if st > NO_WITHIN else "unsure"


class MapCurve:
  def __init__(self) -> None:
    self.cap = None              # m/s now, None = the map asks for nothing
    self.say = ""                # the answer for the curve that limits (telemetry)
    self.at = (0.0, 0.0)         # its distance and speed
    self._no_t = 0.0
    self._mem = None             # [distance, curve speed, age, speed held] of the curve the map showed last

  def reset(self) -> None:
    self.cap, self.say, self._no_t, self._mem = None, "", 0.0, None

  def _remember(self, bend, v_ego, dt):
    """The speed to hold for a curve the map has just lost, or None. bend: (distance, curve speed) it shows now."""
    if bend is not None:
      if self._mem is None or bend[1] < self._mem[1] + 2.0 or bend[0] < self._mem[0] - BEND_GAP_M or self._mem[2] > MEM_S:
        self._mem = [bend[0], bend[1], 0.0, None]
        return None
    m = self._mem
    if m is None:
      return None
    m[0] -= v_ego * dt
    m[2] += dt
    if m[2] > MEM_S or m[0] < MEM_NEAR:
      self._mem = None
      return None
    if m[3] is None:
      m[3] = v_ego
    return max(m[3], math.sqrt(m[1] * m[1] + 2.0 * PLAN_A * max(m[0] - END_LEAD_S * v_ego, 0.0)))

  def update(self, points, lat, lon, bearing, age, model, v_ego, v_set, dt, rescale=None, min_raw_v=0.0, blinker=False,
             camera_on=True, remember=True):
    """Speed cap from the map, or None."""
    want, brake, say, at = None, EASE_A, "", (0.0, 0.0)
    shown = None
    road = None
    if points and lat is not None and lon is not None and bearing is not None and 0.0 <= age <= MAX_AGE and v_ego > 5.0:
      road = road_ahead(points, lat, lon, bearing, age * v_ego)
    if road is not None:
      cam = camera_heading(model) if camera_on else None
      bends = []                                 # [[(cap wanted now, distance, curve speed, mapd's speed)]], one list per bend
      for s, v in zip(road[0], road[1], strict=True):
        if MIN_S < s < MAX_S and v > max(min_raw_v, 0.0):
          vc = rescale(v) if rescale is not None else v
          w = math.sqrt(vc * vc + 2.0 * PLAN_A * max(s - END_LEAD_S * v_ego, 0.0))
          if w < v_set:
            if not bends or s - bends[-1][-1][1] > BEND_GAP_M:
              bends.append([])
            bends[-1].append((w, s, vc, v))
      seen_no = False
      for bend in sorted(bends, key=min):
        # one answer for the whole bend, from its nearest point the camera path says anything about
        a = next((q for q in (judge(road, c[1], cam) for c in bend) if q not in ("unseen", "flat")), "unseen")
        w, s, vc, raw = min(bend)
        if a == "no":
          seen_no = True
          self._mem = None
          if self._no_t + dt >= NO_S or self.cap is None:
            continue
        if raw < JUNCTION_V and a != "agree" and not blinker and camera_on:
          continue
        want, say, at = w, a, (s, vc)
        shown = (s, vc) if raw >= MEM_MIN_V else None
        brake = BRAKE_A if a == "agree" or not camera_on else EASE_A
        if a == "agree":
          need = (v_ego * v_ego - vc * vc) / (2.0 * max(s - END_LEAD_S * v_ego, 10.0))
          if need > BRAKE_A:
            brake = min(LATE_K * need, LATE_A)
        break
      self._no_t = self._no_t + dt if seen_no else 0.0
    else:
      self._no_t = 0.0
    if not remember:
      self._mem = None
    else:
      kept = self._remember(shown, v_ego, dt)
      if kept is not None and kept < v_set and (want is None or kept < want):
        want, brake, say, at = kept, EASE_A, "kept", (self._mem[0], self._mem[1])
    prev = self.cap
    if want is not None and want < v_ego + 1.0:
      start = v_ego if prev is None else min(prev, v_ego + 1.0)
      self.cap = max(want, start - brake * dt)
    elif prev is not None:
      self.cap = prev + RELAX_A * dt
      if self.cap >= min(v_set, want if want is not None else v_set):
        self.cap = None if want is None or want >= v_set else want
    self.say, self.at = say, at
    return self.cap
