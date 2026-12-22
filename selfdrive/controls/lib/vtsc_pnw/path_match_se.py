"""pathmatch-se (driver 2026-12-22, SHADOW ONLY): does a map curve lie on the road the car is actually driving?

The map (mapd) follows ONE guessed way; at an exit it sometimes guesses the exit, and its curve then slows the car on
a straight road. The model's predicted path (the green path on screen; it bends toward a blinked turn) shows where
the car is going for the next ~100-200 m. This projects the map's curve points into the car frame (GPS + bearing,
advanced to now) and measures each point's lateral distance to that path. Nothing here changes driving: the result
is only logged, to see whether wrong-road curves land far off the path and real ones on it.
"""
import math

_R = 6371000.0
X_MIN = 15.0          # closer points: GPS/bearing noise dominates
X_MAX = 200.0         # never beyond this, even if the path reaches further
TOL_BASE = 2.0        # m lateral tolerance at 0 m ...
TOL_PER_M = 0.04      # ... + 4 cm per metre (~2.3 deg bearing error)


def to_car_frame(lat0, lon0, brg_deg, lat, lon, adv_m=0.0):
  """(forward, right) metres of (lat, lon) from (lat0, lon0) heading brg_deg (clockwise from north), with the car
  advanced adv_m along its heading (GPS fix age * speed)."""
  dn = math.radians(lat - lat0) * _R
  de = math.radians(lon - lon0) * _R * math.cos(math.radians(lat0))
  b = math.radians(brg_deg)
  fwd = dn * math.cos(b) + de * math.sin(b) - adv_m
  right = de * math.cos(b) - dn * math.sin(b)   # openpilot device frame: y is RIGHT (z down)
  return fwd, right


def _interp(x, xs, ys):
  if x <= xs[0]:
    return ys[0]
  for i in range(1, len(xs)):
    if x <= xs[i]:
      x0, x1 = xs[i - 1], xs[i]
      f = 0.0 if x1 == x0 else (x - x0) / (x1 - x0)
      return ys[i - 1] + f * (ys[i] - ys[i - 1])
  return ys[-1]


def map_path_match(points, lat0, lon0, brg_deg, adv_m, path_x, path_y):
  """Summary dict of how far the map points within the model path's reach lie from that path, or None when there
  is nothing to compare. points: [{latitude, longitude, velocity}]; path_x/path_y: modelV2.position (device frame: x forward, y RIGHT)."""
  if lat0 is None or lon0 is None or brg_deg is None or not points or len(path_x) < 2:
    return None
  x_end = min(float(path_x[-1]), X_MAX)
  rows = []
  for p in points:
    try:
      fwd, right = to_car_frame(lat0, lon0, brg_deg, float(p["latitude"]), float(p["longitude"]), adv_m)
      v = float(p.get("velocity", 0.0))
    except (KeyError, TypeError, ValueError):
      continue
    if X_MIN < fwd <= x_end:
      rows.append((fwd, right - _interp(fwd, path_x, path_y), v))
  if not rows:
    return {"n": 0, "path_end": round(x_end, 1)}
  off = [r for r in rows if abs(r[1]) > TOL_BASE + TOL_PER_M * r[0]]
  apex = min(rows, key=lambda r: r[2] if r[2] > 0 else 1e9)
  return {"n": len(rows), "path_end": round(x_end, 1), "n_off": len(off),
          "max_off": round(max(abs(r[1]) for r in rows), 1),
          "first_off_x": round(min(r[0] for r in off), 1) if off else None,
          "apex_x": round(apex[0], 1), "apex_v": round(apex[2], 1), "apex_off": round(apex[1], 1),
          "verdict": "off" if off else "on"}
