import math
from openpilot.selfdrive.controls.lib.vtsc_pnw.path_match_se import map_path_match, to_car_frame

LAT0, LON0 = 48.0, 10.0
M_LAT = 1.0 / 111195.0                       # degrees per metre north
M_LON = M_LAT / math.cos(math.radians(LAT0))  # degrees per metre east


def pt(north, east, v=30.0):
  return {"latitude": LAT0 + north * M_LAT, "longitude": LON0 + east * M_LON, "velocity": v}


STRAIGHT_X = [float(x) for x in range(0, 181, 10)]
STRAIGHT_Y = [0.0] * len(STRAIGHT_X)


def test_frame_heading_north_and_east():
  f, l = to_car_frame(LAT0, LON0, 0.0, LAT0 + 100 * M_LAT, LON0 - 5 * M_LON)
  assert abs(f - 100) < 0.5 and abs(l - 5) < 0.5          # 5 m west = left when heading north
  f, l = to_car_frame(LAT0, LON0, 90.0, LAT0 + 5 * M_LAT, LON0 + 100 * M_LON)
  assert abs(f - 100) < 0.5 and abs(l - 5) < 0.5          # 5 m north = left when heading east
  f, _ = to_car_frame(LAT0, LON0, 0.0, LAT0 + 100 * M_LAT, LON0, adv_m=30.0)
  assert abs(f - 70) < 0.5


def test_exit_veering_right_off_straight_path():
  # heading north on a straight path; the map follows an exit that leaves to the right from 40 m (curving away)
  pts = [pt(n, 0.0, 33.0) for n in (20, 30, 40)] + [pt(40 + s, 0.002 * s * s * 10, 18.0) for s in (20, 40, 60, 80)]
  r = map_path_match(pts, LAT0, LON0, 0.0, 0.0, STRAIGHT_X, STRAIGHT_Y)
  assert r["verdict"] == "off" and r["apex_off"] < -5 and r["apex_v"] == 18.0


def test_real_curve_on_the_bending_path():
  # the road (and the model path) bend left with radius 300 m; the map points sit on that arc
  R = 300.0
  xs = [R * math.sin(s / R) for s in range(0, 181, 10)]
  ys = [R * (1 - math.cos(s / R)) for s in range(0, 181, 10)]
  pts = [pt(R * math.sin(s / R), -R * (1 - math.cos(s / R)), 25.0) for s in range(20, 161, 20)]
  r = map_path_match(pts, LAT0, LON0, 0.0, 0.0, xs, ys)
  assert r["verdict"] == "on" and r["max_off"] < 1.0


def test_beyond_path_or_no_position():
  assert map_path_match([pt(300, 0)], LAT0, LON0, 0.0, 0.0, STRAIGHT_X, STRAIGHT_Y)["n"] == 0
  assert map_path_match([pt(50, 0)], None, None, None, 0.0, STRAIGHT_X, STRAIGHT_Y) is None
