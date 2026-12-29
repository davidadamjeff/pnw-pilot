"""parkview-se: everything the car senses around it while parking, for the reversing view (driver 2026-12-29).

ParkSensors (card.py): all twelve parking-sensor distances + the radar points close ahead -> mem-param `ParkSensors`.
ParkMap (UI): turns them into one estimated line around the car. There are no sensors along the doors: there the map
uses what the side sensors saw a moment ago, moved with the car (dead reckoning over a few metres).
Display only: nothing here steers, brakes or warns.

Car frame: x right, y forward, metres, origin in the middle of the car. Angles: degrees clockwise from straight ahead.
"""
import math

from openpilot.selfdrive.controls.lib.uss_pnw import NOTHING_CM, PER_BUMPER, STALE_S, USS_FRONT, USS_REAR

NOTHING_M = NOTHING_CM / 100.0
MAX_V = 4.0                      # m/s: published below this only
PUBLISH_S = 0.1
RADAR_MAX_M, RADAR_SIDE_M = 7.0, 6.0
RADAR_MIN_AGE_S = 0.3            # a radar point must have been there this long (single-frame ghosts)

HALF_L, HALF_W = 2.49, 0.98      # Model S body
REAR_AXLE_Y = -1.45
WHEELBASE, STEER_RATIO = 2.96, 15.0

# (x, y, direction) in the order of the CAN frames: front left -> right, then rear right -> left = clockwise
SENSORS = ((-0.93, 2.05, -80.0), (-0.70, 2.35, -42.0), (-0.27, 2.47, -13.0),
           (0.27, 2.47, 13.0), (0.70, 2.35, 42.0), (0.93, 2.05, 80.0),
           (0.93, -2.05, 100.0), (0.70, -2.35, 138.0), (0.27, -2.47, 167.0),
           (-0.27, -2.47, 193.0), (-0.70, -2.35, 222.0), (-0.93, -2.05, 260.0))
SIDE_Y = (1.2, 0.4, -0.4, -1.2)  # stations along the doors, memory only
CONE = 17.0                      # half width of a sensor's view

MEM_S, MEM_TRAVEL = 60.0, 9.0    # how long / how far a remembered point counts
MEM_MAX_M = 2.5                  # only things this close are worth remembering
MEM_FROM = (0, 5, 6, 11)         # the four side sensors: what they pass is what ends up along the doors
MEM_STEP = 0.10                  # m travelled between remembered points
JUMP_M = 1.5                     # neighbours further apart than this are not the same thing: no line between them


class ParkSensors:
  """The mem-param value: {"d": twelve distances in m (5.0 = nothing, None = silent or blocked), "r": [[ahead, left]], "t"}."""

  def __init__(self) -> None:
    self._t_pub = -1e9
    self._seen: dict[int, list[float]] = {}       # trackId -> [first, last]
    self._pts, self._pts_t = (), -1e9

  def step(self, uss, points, v_ego: float, now: float) -> dict | None:
    if points is not None:
      self._pts, self._pts_t = points, now
      for p in points:
        self._seen.setdefault(p.trackId, [now, now])[1] = now
      self._seen = {k: v for k, v in self._seen.items() if now - v[1] < 0.5}
    if v_ego > MAX_V or now - self._t_pub < PUBLISH_S:
      return None
    self._t_pub = now
    d: list[float | None] = []
    for addr in (USS_FRONT, USS_REAR):
      ok = now - uss.t_addr.get(addr, -1e9) <= STALE_S
      d += [round(min(uss._robust(addr, i), NOTHING_M), 2) if ok and not uss.no_reading[(addr, i)] else None
            for i in range(PER_BUMPER)]
    r = [[round(float(p.dRel), 2), round(float(p.yRel), 2)] for p in (self._pts if now - self._pts_t < 0.3 else ())
         if 0.0 < p.dRel < RADAR_MAX_M and abs(p.yRel) < RADAR_SIDE_M and p.trackId in self._seen and
         now - self._seen[p.trackId][0] >= RADAR_MIN_AGE_S]
    return {"d": d, "r": r, "t": now}


def spot(station, dist: float, off: float = 0.0) -> tuple[float, float]:
  a = math.radians(station[2] + off)
  return station[0] + dist * math.sin(a), station[1] + dist * math.cos(a)


class ParkMap:
  """Stations clockwise around the car, each with a distance or None, and whether it is measured right now."""

  STATIONS = SENSORS[:6] + tuple((HALF_W, y, 90.0) for y in SIDE_Y) + SENSORS[6:] + tuple((-HALF_W, -y, 270.0) for y in SIDE_Y)
  LIVE = tuple(range(6)) + tuple(range(10, 16))      # index in STATIONS of each sensor
  BACK = (11, 12, 13, 14)                           # the four that look back

  def __init__(self) -> None:
    self.reset()

  def reset(self) -> None:
    self.mem: list[list[float]] = []                # [x, y, t, travel]
    self.travel = 0.0
    self._t = None
    self._mem_travel = [-1e9] * len(SENSORS)
    self.dist: list[float | None] = [None] * len(self.STATIONS)

  def move(self, ds: float, steer_deg: float) -> None:
    """The car moved ds m (negative = backwards); steer_deg positive = left. Everything remembered moves the other way."""
    if ds == 0.0:
      return
    self.travel += abs(ds)
    turn = ds * math.tan(math.radians(max(min(steer_deg / STEER_RATIO, 40.0), -40.0))) / WHEELBASE   # rad, left positive
    c, s = math.cos(turn), math.sin(turn)
    for p in self.mem:
      x, y = p[0], p[1] - REAR_AXLE_Y - ds
      p[0], p[1] = c * x + s * y, -s * x + c * y + REAR_AXLE_Y

  def update(self, dists, v_ego: float, reverse: bool, steer_deg: float, now: float) -> None:
    dt = 0.0 if self._t is None else min(max(now - self._t, 0.0), 0.5)
    self._t = now
    self.move((-v_ego if reverse else v_ego) * dt, steer_deg)

    self.mem = [p for p in self.mem if now - p[2] < MEM_S and self.travel - p[3] < MEM_TRAVEL and not self._gone(p, dists)]
    for i, d in enumerate(dists):
      if i in MEM_FROM and d is not None and d < MEM_MAX_M and abs(self.travel - self._mem_travel[i]) >= MEM_STEP:
        self._mem_travel[i] = self.travel
        x, y = spot(SENSORS[i], d)
        self.mem.append([x, y, now, self.travel])

    self.dist = [None] * len(self.STATIONS)
    for i, k in enumerate(self.LIVE):
      if dists[i] is not None and dists[i] < NOTHING_M:
        self.dist[k] = dists[i]
    for k, (x, y, a) in enumerate(self.STATIONS):
      if k not in self.LIVE:
        side = 1.0 if a == 90.0 else -1.0
        near = [side * p[0] - abs(x) for p in self.mem if abs(p[1] - y) <= 0.45 and side * p[0] > 0.6]
        if near:
          self.dist[k] = min(max(min(near), 0.0), NOTHING_M)

  @staticmethod
  def _gone(p, dists) -> bool:
    """A sensor looks straight at the remembered spot and sees further: it is not there any more."""
    for (x, y, a), d in zip(SENSORS, dists, strict=True):
      if d is None:
        continue
      dx, dy = p[0] - x, p[1] - y
      r = math.hypot(dx, dy)
      off = (math.degrees(math.atan2(dx, dy)) - a + 180.0) % 360.0 - 180.0
      if 0.25 < r < d - 0.4 and abs(off) < 0.7 * CONE:
        return True
    return False

  def nearest(self) -> tuple[float, int] | None:
    """(distance, station) of the closest thing measured right now."""
    live = [(self.dist[k], k) for k in self.LIVE if self.dist[k] is not None]
    return min(live) if live else None

  def line(self, steps: int = 8, back_max: float = NOTHING_M):
    """The estimated line: [(points [(x, y)], distance, measured)] per stretch between two neighbouring stations.
    Interpolated along the body (place, direction and distance), so it can never cut through the car.
    back_max: how far out the screen has room for behind the car (drawing only)."""
    out = []
    n = len(self.STATIONS)
    for i in range(n):
      j = (i + 1) % n
      a, b = self.dist[i], self.dist[j]
      measured = i in self.LIVE and j in self.LIVE
      if a is not None and b is None and j not in self.LIVE:
        # along the doors with no memory yet: bridge to the next station that knows, as an estimate
        k = j
        while self.dist[k] is None and k not in self.LIVE:
          k = (k + 1) % n
        j, b = k, self.dist[k]
      if a is None or b is None or abs(a - b) > JUMP_M:
        continue
      sa, sb = self.STATIONS[i], self.STATIONS[j]
      turn = (sb[2] - sa[2] + 180.0) % 360.0 - 180.0
      da, db = (min(d, back_max) if k in self.BACK else d for d, k in ((a, i), (b, j)))
      pts = []
      for s in range(steps + 1):
        f = s / steps
        g = f * f * (3 - 2 * f)
        pts.append(spot((sa[0] + (sb[0] - sa[0]) * f, sa[1] + (sb[1] - sa[1]) * f, sa[2] + turn * f), da + (db - da) * g))
      out.append((pts, min(a, b), measured))
    return out


class ParkViewState:
  """When the view is up. Reverse: always. Forward below 8 km/h: when it looks like parking -- openpilot and cruise off,
  not a motorway, and something within 0.8 m, or within 1.5 m with the wheel turned. (Driver's logs 2026-12-29: "below
  8 km/h" alone came up 84 times in ordinary traffic against 33 times at a parking; with this, 7 against 17.)
  Down again: park, above 10 km/h, openpilot/cruise on, nothing within 2 m for 5 s, or a tap (then until the next
  reverse, or until the car has been above 10 km/h)."""
  ENTER_V, LEAVE_V = 8 / 3.6, 10 / 3.6
  NEAR_M, NEAR_TURN_M, TURN_DEG = 0.8, 1.5, 90.0
  CLEAR_M, CLEAR_S = 2.0, 5.0

  def __init__(self) -> None:
    self.active = False
    self._tapped: str | None = None          # the gear it was dismissed in
    self._near_t = -1e9

  def dismiss(self, gear: str) -> None:
    self.active, self._tapped = False, gear

  def update(self, gear: str, v_ego: float, steer_deg: float, dists, busy: bool, motorway: bool, now: float) -> bool:
    if v_ego > self.LEAVE_V or (gear == "reverse" and self._tapped not in (None, "reverse")):
      self._tapped = None
    near = min((d for d in dists if d is not None), default=NOTHING_M)
    if near < self.CLEAR_M:
      self._near_t = now
    if gear == "reverse":
      self._near_t = now
      self.active = self._tapped is None
    elif gear == "park" or busy or v_ego > self.LEAVE_V:
      if gear == "park":
        self._tapped = None
      self.active = False
    elif self.active:
      self.active = now - self._near_t < self.CLEAR_S
    elif self._tapped is None and not motorway and 0.1 < v_ego < self.ENTER_V:
      self.active = near < self.NEAR_M or (near < self.NEAR_TURN_M and abs(steer_deg) > self.TURN_DEG)
    return self.active
