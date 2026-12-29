"""ussassist-se: Tesla Model S ultrasonic side sensing -> blind-spot hold for lane changes + lean away in lane.

The Model S parking ECU broadcasts its 12 ultrasonic distances on CAN bus 0, also at highway speed:
  0x20E (front bumper) and 0x22E (rear bumper), 6 fields of 9 bits, little endian, cm,
  500 = nothing, 1 = closer than it can measure (~15 cm), 0 = blocked, 511 = not available.
uss12-se (2026-12-29): six per bumper, not five -- front right side and rear left side were never read before. Order
around the car, clockwise: front [0..5] = left side, left corner, two in the middle, right corner, right side; rear
[0..5] = right side, right corner, two in the middle, left corner, left side. (Above 60 km/h front [0] and rear [5] see
the same distance 88 % of the time, front [5] and rear [0] 89 %.)
Rear right reads 1.2-1.5 m far more often than the others (likely a car close behind), so it only feeds
the blind-spot check, never the lean.

Thresholds from 103 min above 60 km/h (2026-12-21): cars alongside 1.8-2.2 m typical, under 1.2 m
3-6 times/h per side; guardrails steady at 1.0-2.0 m on the left.
"""
from collections import deque

import numpy as np

USS_FRONT = 0x20E
USS_REAR = 0x22E
NOTHING_CM = 500
PER_BUMPER = 6
NO_READING = (0, 511)            # blocked / not available: unknown, counted as nothing
STALE_S = 0.5

BLINDSPOT_M = 2.5
BLINDSPOT_MIN_V = 8.0            # m/s, below openpilot's lowest lane-change speed (a 50 km/h motorway queue counts too)

LEAN_MIN_V = 50 / 3.6            # m/s
CAR_HALF_WIDTH = 0.98            # m, Model S body
BARRIER_MATCH_M = 0.4            # sensor distance within this of the model's road-edge gap -> guardrail
# distance (m) -> lean (m, away from the object)
# ussassist v2 (2026-12-22 autobahn): v1 leaned for every car passing within 2 m and weaved from side to side
# in steady overtaking traffic. Now only cars really close (< 1.4 m), present for 0.4 s, slower, longer hold.
CAR_D = [0.8, 1.0, 1.15, 1.25]     # driver 2026-12-22: nothing at 1.25 m or more
CAR_LEAN = [0.25, 0.15, 0.06, 0.0]
# Long neighbours (trucks, cars driving alongside -- normally 2.0-2.4 m on the sensor, log 2026-12-21): a small,
# slow lean once one has been beside us 2.5 s. Overtaking cars are gone long before that.
LONG_D = [1.0, 1.25]               # long neighbours: also only below 1.25 m now (driver 2026-12-22)
LONG_LEAN = [0.12, 0.0]
LONG_N = 250                     # ticks (2.5 s)
PERSIST_N = 150                  # ticks (1.5 s): a car counts only at the farthest distance seen over this window --
                                 # an overtaking car is beside the sensor ~1 s (log 07:59: 0.77 m for one sample), a car
                                 # or truck driving alongside stays; only the latter is worth moving for
BARRIER_D = [0.5, 1.0, 1.15, 1.25]
BARRIER_LEAN = [0.20, 0.12, 0.05, 0.0]
# lateral speed (m/s) by the pushing side's distance; one step faster if it closes in > 0.3 m/s
RATE_D = [0.9, 1.2, 1.6]
RATES = [0.12, 0.08, 0.05, 0.04]
CLOSING_FAST = 0.3               # m/s
RETURN_RATE = 0.02               # m/s, top speed of the way back
RETURN_ACC = 0.01                # m/s^2: the way back starts gently ...
RETURN_EASE = 0.25               # 1/s: ... and slows down near the centre (rate <= 0.25 * distance left)
HOLD_S = 3.0
ROOM_FULL, ROOM_NONE = 2.0, 1.4  # m: room on the side we move toward
# leansafe-se (2026-12-28 review): a lean already out ignored a car turning up on the side it leans to (held 3 s, still
# 0.17 of 0.25 m after 8 s). It now lets go at once, and waits until that side has been free for a while.
LEAN_MAX = 0.25                  # m
LETGO_D = [1.0, 1.25]            # m on the side it leans to: all of the lean gone .. all kept (driver: nothing at 1.25 m)
RELEASE_RATE = 0.20              # m/s
REGROW_N = 500                   # ticks (5 s): the nearest thing seen there over this long counts, so cars passing one by
                                 # one do not make it pump in and out
LINE_MARGIN = 0.25               # m, always left between the body and the lane line


def decode(dat) -> list[int]:
  x = int.from_bytes(bytes(dat[:7]), 'little')
  return [(x >> (9 * i)) & 511 for i in range(PER_BUMPER)]


class UltrasonicSides:
  """Collects 0x20E/0x22E frames; robust per-sensor distance = 2nd lowest of the last 5 readings."""

  def __init__(self) -> None:
    self.hist = {(a, i): deque(maxlen=5) for a in (USS_FRONT, USS_REAR) for i in range(PER_BUMPER)}
    self.no_reading = dict.fromkeys(self.hist, False)
    self.t_last = -1e9
    self.t_addr: dict[int, float] = {}

  def update(self, can_list, now: float) -> None:
    for _, frames in can_list:
      for f in frames:
        addr, dat, src = f[0], f[1], f[2]
        if src == 0 and (addr == USS_FRONT or addr == USS_REAR) and len(dat) >= 7:
          if now - self.t_addr.get(addr, -1e9) > STALE_S:           # each bumper ages on its own
            for i in range(PER_BUMPER):
              self.hist[(addr, i)].clear()
          self.t_addr[addr] = now
          for i, d in enumerate(decode(dat)):
            self.no_reading[(addr, i)] = d in NO_READING
            self.hist[(addr, i)].append(NOTHING_CM if d in NO_READING else d)
          self.t_last = now

  def _robust(self, addr: int, i: int) -> float:
    h = self.hist[(addr, i)]
    if len(h) < 2:
      return NOTHING_CM / 100.0
    return sorted(h)[1] / 100.0

  def sides(self, now: float) -> dict | None:
    if now - self.t_last > STALE_S:
      return None
    def r(addr, i):
      return self._robust(addr, i) if now - self.t_addr.get(addr, -1e9) <= STALE_S else NOTHING_CM / 100.0
    return {
      "lf": min(r(USS_FRONT, 0), r(USS_FRONT, 1)),
      "rf": min(r(USS_FRONT, 4), r(USS_FRONT, 5)),
      "lr": min(r(USS_REAR, 4), r(USS_REAR, 5)),
      "rr": min(r(USS_REAR, 0), r(USS_REAR, 1)),
      "fc": r(USS_FRONT, 2),                         # ussfront-se: front centre (agrees with the radar +-0.2 m)
    }


def blindspot(sides: dict | None, v_ego: float) -> tuple[bool, bool]:
  if sides is None or v_ego < BLINDSPOT_MIN_V:
    return False, False
  return (min(sides["lf"], sides["lr"]) < BLINDSPOT_M,
          min(sides["rf"], sides["rr"]) < BLINDSPOT_M)


def _rate_for(d: float, closing: float) -> float:
  idx = int(np.searchsorted(RATE_D, d))          # 0 = closest band
  if closing > CLOSING_FAST:
    idx = max(idx - 1, 0)
  return RATES[min(idx, len(RATES) - 1)]


class LeanAway:
  """Lateral offset (m, +right) away from close cars/guardrails, fed to the lane-centering target."""

  def __init__(self) -> None:
    self.offset = 0.0
    self.hold = 0.0
    self.ret_v = 0.0
    self.room = {1: deque(maxlen=REGROW_N), -1: deque(maxlen=REGROW_N)}   # leansafe-se: free space right (1) / left (-1)
    self.hist = deque(maxlen=LONG_N)             # (left, right) distances over the last 2.5 s

  def _closing(self, i: int, d: float, dt: float) -> float:
    """Lateral closing speed (m/s) over the last ~0.5 s; 0 unless the object was present throughout."""
    recent = list(self.hist)[-50:]               # closing over the last 0.5 s
    if len(recent) < 10 or d >= 4.9 or max(h[i] for h in recent) >= 4.9:
      return 0.0
    return (recent[0][i] - d) / (len(recent) * dt)

  def _push(self, d: float, edge_gap: float | None, d_long: float = 5.0) -> float:
    """d: farthest distance over 1.5 s; d_long: over 2.5 s (a long neighbour)."""
    if d >= 4.9 and d_long >= 4.9:
      return 0.0
    barrier = edge_gap is not None and abs(d - edge_gap) < BARRIER_MATCH_M
    if barrier:
      return float(np.interp(d, BARRIER_D, BARRIER_LEAN))
    near = float(np.interp(d, CAR_D, CAR_LEAN)) if d < 4.9 else 0.0
    far = float(np.interp(d_long, LONG_D, LONG_LEAN)) if d_long < 4.9 else 0.0
    return max(near, far)

  def update(self, active: bool, sides: dict | None, v_ego: float, left_edge_gap: float | None,
             right_edge_gap: float | None, dt: float, allow_left: bool = True) -> float:
    """allow_left: False unless the map says one-way carriageway -- nothing here can see oncoming traffic."""
    target, rate = 0.0, RETURN_RATE
    cap = LEAN_MAX                                 # leansafe-se: how far the present lean may still be out
    keep = {1: LEAN_MAX, -1: LEAN_MAX}
    if sides is not None:                          # at any speed: letting go must not depend on LEAN_MIN_V
      for side, room in ((1, min(sides.get("rf", 0.0), sides.get("rr", 0.0))), (-1, min(sides.get("lf", 0.0), sides.get("lr", 0.0)))):
        self.room[side].append(room)
        keep[side] = float(np.interp(min(self.room[side]), LETGO_D, [0.0, LEAN_MAX]))
      if not allow_left:
        keep[-1] = 0.0
      if abs(self.offset) > 0.0:
        cap = keep[1 if self.offset > 0.0 else -1]
    if active and sides is not None and v_ego >= LEAN_MIN_V:
      dl = min(sides["lf"], sides["lr"])
      dr = sides["rf"]                               # rear right excluded (see module doc)
      cl, cr = self._closing(0, dl, dt), self._closing(1, dr, dt)
      self.hist.append((dl, dr))
      allh = list(self.hist)
      recent = allh[-PERSIST_N:]
      pl = max(h[0] for h in recent) if len(recent) >= PERSIST_N else 5.0   # persistent distance
      pr = max(h[1] for h in recent) if len(recent) >= PERSIST_N else 5.0
      ll = max(h[0] for h in allh) if len(allh) >= LONG_N else 5.0          # long neighbour
      lr = max(h[1] for h in allh) if len(allh) >= LONG_N else 5.0
      push_l, push_r = self._push(pl, left_edge_gap, ll), self._push(pr, right_edge_gap, lr)
      target = push_l - push_r
      # room on the side we move toward (all sensors on that side, rear right included)
      toward = min(sides["rf"], sides["rr"]) if target > 0 else dl
      target *= float(np.clip((toward - ROOM_NONE) / (ROOM_FULL - ROOM_NONE), 0.0, 1.0))
      target = float(np.clip(target, -keep[-1], keep[1]))
      if abs(target) > 1e-3:
        d_push, c_push = (dl, cl) if target > 0 else (dr, cr)
        rate = _rate_for(d_push, c_push)
    else:
      self.hist.clear()
      if sides is None:                            # blind: do not sit on a lean, go back like when switched off
        active = False

    if abs(self.offset) > cap + 1e-3:
      self.hold = self.ret_v = 0.0
      self.offset -= float(np.sign(self.offset)) * min(RELEASE_RATE * dt, abs(self.offset) - cap)
      return self.offset

    growing = abs(target) > abs(self.offset) + 1e-3 or target * self.offset < 0
    if growing or (abs(target) > 1e-3 and abs(target) >= abs(self.offset) - 1e-3):
      self.hold = HOLD_S                         # still pushing: keep the hold topped up
    if growing:
      step = rate
      self.ret_v = 0.0
    else:
      if self.hold > 0.0 and active:
        self.hold -= dt
        self.ret_v = 0.0
        return self.offset
      if active:
        # soft return: ramp up to RETURN_RATE, ease out near the target
        self.ret_v = min(RETURN_RATE, getattr(self, "ret_v", 0.0) + RETURN_ACC * dt)
        step = max(0.002, min(self.ret_v, RETURN_EASE * abs(target - self.offset)))
      else:
        step = max(RETURN_RATE, 0.1)
    self.offset += float(np.clip(target - self.offset, -step * dt, step * dt))
    return self.offset


class LeanSteer:
  """PI curvature bias (+ = toward +y = right) that moves the car `offset` m from where it normally sits.

  The driving model keeps pulling back to its own line, so a plain target shift only gets a fraction of
  the offset; the integral takes over that pull. Displacement is measured from the near lane lines,
  relative to a slow baseline of where the car sits with no lean, so it never re-centres the car.
  """
  KI_S = 2.0                 # integral time constant (s)
  I_MAX = 0.4                # m
  A_MAX = 0.8                # m/s^2 lateral accel the bias may add
  JERK = 0.6                 # m/s^3 rate limit on the bias
  BASE_TAU = 20.0            # s

  def __init__(self) -> None:
    self.bias = 0.0
    self.i = 0.0
    self.base = None
    self.pos = None                               # leansafe-se: where the car sat just before the lean (1 s filter)
    self.width = None                             # leansafe-se: lane width from sure lines (narrower 0.3 s, wider 1 s)
    self.lost = 0.0                               # s without sure lines / while not steering (lane change)
    self.rel = None                               # oneline-se: how far it has moved the car now, None = not at work

  def limits(self, width: float) -> tuple[float, float]:
    """leansafe-se: (left, right) m the car may move and still keep LINE_MARGIN to the line. Counted from where it
    sits, not from the middle of the lane: 0.2 m right of centre leaves 0.2 m less on the right."""
    if self.width is not None:                    # line noise must not reach the lean (replay: 199 turns, 23 before)
      width = self.width
    half = max(0.0, 0.5 * width - CAR_HALF_WIDTH - LINE_MARGIN)
    sits = [p for p in (self.base, self.pos) if p is not None] or [0.0]
    return max(0.0, min(half, half + min(sits))), max(0.0, min(half, half - max(sits)))

  def update(self, offset: float, v_ego: float, left_y, right_y, lines_ok: bool, dt: float,
             min_v: float = 10.0) -> float:
    if v_ego < 0.5:
      return self.bias                            # rgasse-se: standing still -- hold, no wind-up
    v = max(v_ego, 1.0)
    target = 0.0
    self.rel = None
    if lines_ok and left_y is not None and right_y is not None and v_ego > min_v:
      disp = -0.5 * (left_y + right_y)            # car position from lane centre, +right
      if self.base is None:
        self.base = disp
      if self.pos is None:
        self.pos, self.width = disp, right_y - left_y
      w = right_y - left_y
      if self.lost > 0.5 or w < self.width - 0.3:  # another lane by now, or one that is clearly narrower
        self.width = w
      if self.lost > 0.5 and abs(offset) < 0.01:
        self.pos = disp
      self.width += (w - self.width) * min(dt / (0.3 if w < self.width else 1.0), 1.0)
      self.lost = 0.0
      if abs(offset) < 0.01:
        self.base += (disp - self.base) * min(dt / self.BASE_TAU, 1.0)
        self.pos += (disp - self.pos) * min(dt / 1.0, 1.0)
      self.rel = disp - self.base
      err = offset - self.rel
      if abs(offset) >= 0.01:
        self.i = float(np.clip(self.i + err * dt / self.KI_S, -self.I_MAX, self.I_MAX))
      else:
        self.i *= max(1.0 - dt / 1.0, 0.0)
      look = float(np.clip(v, 15.0, 35.0))
      target = 2.0 * (err + self.i) / look ** 2
      if abs(offset) < 0.01 and abs(self.i) < 0.01:
        target = 0.0                              # nothing to do: never steer on lane-line noise
      k_max = self.A_MAX / v ** 2
      target = float(np.clip(target, -k_max, k_max))
    else:
      self.i *= max(1.0 - dt / 0.5, 0.0)
      self.lost += dt
    step = self.JERK / v ** 2 * dt
    self.bias += float(np.clip(target - self.bias, -step, step))
    return self.bias


class OneLineSteer:
  """oneline-se (driver 2026-12-28): next to a roadwork barrier the near line is too faint for LeanSteer (0.34-0.48), while
  the line on the far side is sure (0.9+). This steers the lean by that one line: how much nearer it has come since
  before the lean. Weaker than LeanSteer, only ever pushes away from the barrier, never nearer than LINE_MARGIN to the
  line, and lets go when the line jumps (yellow/white), moves away (an exit), fades or changes lane."""
  PROB_ON, PROB_KEEP = 0.7, 0.6
  JUMP_M = 0.2               # m between two model frames: another line
  AWAY_M = 0.15              # m the line may move away while we steer toward it. Not when the barrier comes as much nearer:
                             # then it is the car that drifts, and the push is needed
  READY_S = 1.0              # s of steady line before a lean may start from it
  AGAIN_S = 2.0              # s of steady line before it may be used again during a lean
  STEADY_M = 0.1
  LOST_S = 0.5
  KI_S, I_MAX = 2.0, 0.2     # as LeanSteer, half the integral
  A_MAX, JERK = 0.4, 0.6     # m/s^2, m/s^3

  def __init__(self) -> None:
    self.bias = 0.0
    self.i = 0.0
    self.active = False
    self.why = ""                                 # why it let go last, for the log
    self.across = None                            # barrier to far line, m, when the push began
    self.start = {1: None, -1: None}              # distance to the right (1) / left (-1) line without the lean
    self._reset(1)
    self._reset(-1)

  def _reset(self, s: int) -> None:
    self.start[s] = None
    self.last = getattr(self, "last", {})
    self.slow = getattr(self, "slow", {})
    self.ready = getattr(self, "ready", {})
    self.lost = getattr(self, "lost", {})
    self.last[s], self.slow[s], self.ready[s], self.lost[s] = None, None, 0.0, 0.0

  def _track(self, s: int, y, p: float, lean: float, rel: float | None, dt: float) -> float | None:
    """Follow one line; its distance from the middle of the car if it can be used now."""
    d = None if y is None else s * float(y)
    if d is None or not np.isfinite(d) or not np.isfinite(p) or p < self.PROB_KEEP or not CAR_HALF_WIDTH - 0.3 < d < 4.0:
      self.lost[s] += dt
      if self.lost[s] > self.LOST_S and self.last[s] is not None:
        self._reset(s)
        self.why = "lost" if s * lean > 0.01 else self.why
      return None
    if self.last[s] is not None and abs(d - self.last[s]) > self.JUMP_M:
      self._reset(s)
      self.why = "jump" if s * lean > 0.01 else self.why
    self.last[s], self.lost[s] = d, 0.0
    if self.slow[s] is None:
      self.slow[s] = d
    self.slow[s] += (d - self.slow[s]) * min(dt / 1.0, 1.0)
    self.ready[s] = self.ready[s] + dt if p > self.PROB_ON and abs(d - self.slow[s]) < self.STEADY_M else 0.0
    if s * lean < 0.01:                           # no lean toward this line: this is where the car sits
      self.start[s] = self.slow[s] if self.ready[s] > self.READY_S or self.start[s] is not None else None
    elif rel is not None:                         # LeanSteer moves the car by both lines: keep in step with it
      self.start[s] = d + s * rel
    elif self.start[s] is None and self.ready[s] > self.AGAIN_S:
      self.start[s] = self.slow[s]
    return d

  def limit(self, s: int) -> float | None:
    """m the car may move toward line s, None if that line is not known."""
    return None if self.start[s] is None else max(0.0, self.start[s] - CAR_HALF_WIDTH - LINE_MARGIN)

  def update(self, offset: float, allowed: bool, steer: bool, v_ego: float, left, right, lines_ok: bool,
             rel: float | None, gap: float | None, dt: float) -> float:
    """offset: the lean asked for. allowed: it comes from the ultrasonic lean. steer: may act now (not while the driver
    steers). left/right: (y, prob), or None in a lane change. rel: how far LeanSteer has moved the car, if it is at work.
    gap: ultrasonic distance to the barrier."""
    d = {}
    for s, line in ((-1, left), (1, right)):
      if line is None:
        self._reset(s)
        d[s] = None
      else:
        d[s] = self._track(s, line[0], float(line[1]), offset, rel, dt)
    s = 1 if offset > 0.0 else -1
    v = max(v_ego, 10.0)
    target = 0.0
    want = allowed and abs(offset) >= 0.02 and v_ego > 10.0 and self.start[s] is not None
    use = want and steer and d[s] is not None and (self.active or not lines_ok)
    if use:
      moved = self.start[s] - d[s]                # toward the line, m
      across = None if gap is None or gap >= 2.0 else d[s] + gap
      if self.across is None:
        self.across = across
      if moved < -self.AWAY_M and (across is None or self.across is None or across > self.across + self.AWAY_M):
        self._reset(s)
        self.why, use = "away", False
    if use:
      room = d[s] - CAR_HALF_WIDTH - LINE_MARGIN
      err = float(np.clip(min(abs(offset), self.limit(s)) - moved, -LEAN_MAX, LEAN_MAX))
      if room <= 0.0:
        err = min(err, 0.0)
        self.i *= max(1.0 - dt / 0.5, 0.0)
      self.i = float(np.clip(self.i + err * dt / self.KI_S, 0.0, self.I_MAX))
      look = float(np.clip(v, 15.0, 35.0))
      target = s * float(np.clip(2.0 * (err + self.i) / look ** 2, 0.0, self.A_MAX / v ** 2))
    else:
      self.i *= max(1.0 - dt / 0.5, 0.0)
    self.across = self.across if use else None
    self.active = use
    step = self.JERK / v ** 2 * dt
    self.bias += float(np.clip(target - self.bias, -step, step))
    return self.bias

  def info(self) -> dict | None:
    r = lambda x: None if x is None else round(x, 2)
    if not self.active and abs(self.bias) < 1e-6 and not self.why:
      return None
    out = {"on": self.active, "k": round(self.bias * 1e4, 2), "l": [r(self.start[-1]), r(self.last[-1])],
           "r": [r(self.start[1]), r(self.last[1])], "why": self.why}
    self.why = ""
    return out


class CurveBias:
  """curvebias-se v2 (2026-12-22, B251): the driving model cuts the inside of curves by itself -- measured
  +0.45 m toward the right edge per m/s^2 in right curves (0.7-0.8 m at 1.5 m/s^2, wheels on the edge line,
  also on the version without any bias) and ~0.15-0.3 m toward the centre line in left curves.
  So: left curves -> up to 20 cm right (away from oncoming traffic cutting the curve); right curves -> up to
  15 cm LEFT (back from the edge; the car still ends up right of centre). Only curves >= 1 m/s^2, slow rates
  so it does not weave. curv_ahead is signed, + = right curve (model frame)."""
  LAT = [1.0, 2.0]           # m/s^2 lateral accel of the curve ahead
  OFF_LEFT = [0.0, 0.20]     # m to the right in left curves
  OFF_RIGHT = [0.0, 0.15]    # m to the left in right curves
  RATE_IN = 0.10             # m/s away from 0
  RATE_OUT = 0.05            # m/s back toward 0
  MIN_V = 8.0                # m/s
  UNKNOWN_MAX_V = 29.2       # m/s: only below 105 km/h (country roads at 100, not motorway speeds)

  def __init__(self) -> None:
    self.offset = 0.0

  def update(self, active: bool, v_ego: float, curv_ahead: float, road_context: str, right_room: float,
             left_room: float, dt: float) -> float:
    target = 0.0
    # road_context from controlsd: "two_way" (OSM oneway=no, one lane each way), "freeway" (one-way carriageway /
    # motorway / trunk: never), "" (no map: below 105 km/h, the old guess).
    two_way = road_context == "two_way" or (road_context != "freeway" and v_ego < self.UNKNOWN_MAX_V)
    two_way = two_way and v_ego < 120 / 3.6
    if active and two_way and v_ego >= self.MIN_V:
      lat = v_ego * v_ego * abs(curv_ahead)
      if curv_ahead < 0.0:     # left curve -> right
        target = float(np.interp(lat, self.LAT, self.OFF_LEFT))
        target *= float(np.clip((right_room - ROOM_NONE) / (ROOM_FULL - ROOM_NONE), 0.0, 1.0))
      else:                    # right curve -> left, back from the edge
        target = -float(np.interp(lat, self.LAT, self.OFF_RIGHT))
        target *= float(np.clip((left_room - ROOM_NONE) / (ROOM_FULL - ROOM_NONE), 0.0, 1.0))   # leftroom-se
    away = abs(target) > abs(self.offset) and target * self.offset >= 0.0
    rate = self.RATE_IN if away else self.RATE_OUT
    self.offset += float(np.clip(target - self.offset, -rate * dt, rate * dt))
    return self.offset
