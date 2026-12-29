"""radarmap-se (2026-12-29, experiment): a map of standing things ahead from the radar. LOG ONLY.

Why: on 16 clips the radar saw guard rails, walls, hedges and posts as rows of standing points, and in 0.3 % of the
pictures only did it put something where the car then drove. Before anything uses that, it must hold on many drives.

How: standing radar points of the last KEEP_S are put together in one fixed frame (own speed + the model's yaw rate). A
CELL m square with at least NEED points is a thing. Written to LOG_PATH twice a second: free room to the left and right of
our path and the nearest thing on it. A thing on our path that the car then drives over was not one: logged as "over".

Nothing here is published, no other process reads it, and it changes no gas, brake or steering."""
import json
import math
import os
import time
from collections import deque

import numpy as np

LOG_PATH = "/data/pnw/radarmap.jsonl"
LOG_MAX_BYTES = 10_000_000
CELL = 0.5                    # m
KEEP_S = 2.0                  # s of radar put together
NEED = 6                      # points in a square
STILL = 1.0                   # m/s over ground: standing
HIGH_LAT = 1.5                # m from our path where a high point is left out (radarheight_se): a high wall beside us stays
D_MIN, D_MAX, SIDE = 1.0, 80.0, 10.0       # m
MIN_V = 5.0                   # m/s: slower than this, no map
PERIOD_S = 0.5
FLUSH_S = 10.0
RADAR_TO_CAMERA = 1.52        # as radard.py
HALF = 0.95                   # m, half our car
ROOM = (3.0, 25.0)            # m ahead, where the room beside us is measured
AHEAD_LAT, AHEAD_MAX = 1.0, 60.0           # m from our path = on it, and how far
MEET_M = 1.0                  # m: the same thing seen again
NY = int(2 * SIDE / CELL)
FORGET_S = 30.0               # s: a thing we never came to (turned off)


class RadarMap:
  def __init__(self, path: str = LOG_PATH):
    self.path = path
    self.x = self.y = self.h = 0.0                       # our own place in the fixed frame, y to the right
    self.t = None
    self.pts: deque = deque()                            # (t, x[], y[]) in the fixed frame
    self.things: list[list[float]] = []                  # [x, y, t first, distance then] that stood on our path
    self.next = self.flushed = -1e9
    self.out: list[str] = []
    self.ms = self.km = 0.0
    self.last: dict = {}
    self._put({"ev": "start", "wall": round(time.time())})

  def _put(self, r: dict) -> None:
    self.out.append(json.dumps(r))

  def _to_car(self, x, y):
    dx, dy, c, s = x - self.x, y - self.y, math.cos(self.h), math.sin(self.h)
    return dx * c + dy * s, dy * c - dx * s

  def _to_fixed(self, x, y):
    c, s = math.cos(self.h), math.sin(self.h)
    return self.x + x * c - y * s, self.y + x * s + y * c

  def update(self, t: float, v_ego: float, yaw_right: float, tracks, path) -> None:
    """tracks: (dRel, yRel (+ left), speed over ground, hangs above the road). path: (x[], y[]) of the model, y + right. yaw_right: rad/s."""
    dt, self.t = (t - self.t if self.t is not None else 0.0), t
    if not 0.0 <= dt < 0.5 or not all(map(math.isfinite, (v_ego, yaw_right))):
      self.pts.clear()                                   # a gap: we do not know how we moved
      self.things = []
      return
    self.h += yaw_right * dt
    self.x += v_ego * dt * math.cos(self.h)
    self.y += v_ego * dt * math.sin(self.h)
    self.km += v_ego * dt / 1000.0
    p = [(d + RADAR_TO_CAMERA, -y) for d, y, v, up in tracks if abs(v) < STILL and D_MIN < d < D_MAX and abs(y) < SIDE
         and not (up and abs(-y - np.interp(d + RADAR_TO_CAMERA, *path)) < HIGH_LAT)]
    if p:
      self.pts.append((t, *self._to_fixed(*np.array(p).T)))
    while self.pts and self.pts[0][0] < t - KEEP_S:
      self.pts.popleft()
    self._driven_over(t, v_ego)
    if t >= self.next and v_ego >= MIN_V:
      self.next = t + PERIOD_S
      t0 = time.perf_counter()
      self._look(t, v_ego, path)
      self.ms = max(self.ms, (time.perf_counter() - t0) * 1000.0)
    if t - self.flushed > FLUSH_S:
      self._put({"ev": "sum", "t": round(t, 1), "km": round(self.km, 2), "ms": round(self.ms, 2)})
      self.flush()
      self.flushed, self.ms = t, 0.0

  def cells(self):
    """Middle of every square with a thing in it, as seen from the car now: (x[], y[])."""
    if not self.pts:
      return np.zeros(0), np.zeros(0)
    x, y = self._to_car(np.concatenate([q[1] for q in self.pts]), np.concatenate([q[2] for q in self.pts]))
    ok = (x > 0.0) & (x < D_MAX) & (np.abs(y) < SIDE)
    k = (x[ok] / CELL).astype(int) * NY + ((y[ok] + SIDE) / CELL).astype(int)
    k = np.nonzero(np.bincount(k, minlength=1) >= NEED)[0]
    return (k // NY + 0.5) * CELL, (k % NY + 0.5) * CELL - SIDE

  def _look(self, t, v_ego, path):
    x, y = self.cells()
    off = y - np.interp(x, *path) if len(x) else y       # beside our path, + right
    near = (x > ROOM[0]) & (x < ROOM[1]) & (np.abs(off) > AHEAD_LAT)
    left, right = -off[near & (off < 0.0)], off[near & (off > 0.0)]
    on = np.nonzero((np.abs(off) <= AHEAD_LAT) & (x > ROOM[0]) & (x < min(AHEAD_MAX, float(path[0][-1]))))[0]
    room = lambda q: round(float(q.min()) - HALF, 1) if len(q) else None
    self.last = {"t": round(t, 1), "v": round(v_ego, 1), "n": len(x), "l": room(left), "r": room(right), "a": None}
    if len(on):
      i = on[np.argmin(x[on])]
      self.last["a"] = [round(float(x[i]), 1), round(float(off[i]), 1)]
      wx, wy = self._to_fixed(float(x[i]), float(y[i]))
      if not any(math.hypot(wx - q[0], wy - q[1]) < MEET_M for q in self.things):
        self.things.append([wx, wy, t, float(x[i])])
    self._put(self.last)

  def _driven_over(self, t, v_ego):
    keep = []
    for q in self.things:
      x, y = self._to_car(q[0], q[1])
      if x > 0.0:
        if t - q[2] < FORGET_S:
          keep.append(q)
      elif abs(y) < HALF:                                # went under the car: nothing stood there
        self._put({"ev": "over", "t": round(t, 1), "v": round(v_ego, 1), "seen": round(q[3], 1), "s": round(t - q[2], 1)})
      else:
        self._put({"ev": "past", "t": round(t, 1), "v": round(v_ego, 1), "seen": round(q[3], 1), "y": round(y, 1)})
    self.things = keep

  def flush(self) -> None:
    try:
      try:
        if os.path.getsize(self.path) > LOG_MAX_BYTES:
          os.replace(self.path, self.path + ".1")
      except OSError:
        pass
      with open(self.path, "a") as f:
        f.write("\n".join(self.out) + "\n")
    except OSError:
      pass
    self.out = []
