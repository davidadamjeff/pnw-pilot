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
  f, r = to_car_frame(LAT0, LON0, 0.0, LAT0 + 100 * M_LAT, LON0 - 5 * M_LON)
  assert abs(f - 100) < 0.5 and abs(r + 5) < 0.5          # 5 m west = left (negative y) when heading north
  f, r = to_car_frame(LAT0, LON0, 90.0, LAT0 - 5 * M_LAT, LON0 + 100 * M_LON)
  assert abs(f - 100) < 0.5 and abs(r - 5) < 0.5          # 5 m south = right (positive y) when heading east
  f, _ = to_car_frame(LAT0, LON0, 0.0, LAT0 + 100 * M_LAT, LON0, adv_m=30.0)
  assert abs(f - 70) < 0.5


def test_exit_veering_right_off_straight_path():
  # heading north on a straight path; the map follows an exit that leaves to the right from 40 m (curving away)
  pts = [pt(n, 0.0, 33.0) for n in (20, 30, 40)] + [pt(40 + s, 0.002 * s * s * 10, 18.0) for s in (20, 40, 60, 80)]
  r = map_path_match(pts, LAT0, LON0, 0.0, 0.0, STRAIGHT_X, STRAIGHT_Y)
  assert r["verdict"] == "off" and r["apex_off"] > 5 and r["apex_v"] == 18.0     # right of the path = +y


def test_real_curve_on_the_bending_path():
  # the road (and the model path) bend left with radius 300 m; the map points sit on that arc (left = -y)
  R = 300.0
  xs = [R * math.sin(s / R) for s in range(0, 181, 10)]
  ys = [-R * (1 - math.cos(s / R)) for s in range(0, 181, 10)]
  pts = [pt(R * math.sin(s / R), -R * (1 - math.cos(s / R)), 25.0) for s in range(20, 161, 20)]
  r = map_path_match(pts, LAT0, LON0, 0.0, 0.0, xs, ys)
  assert r["verdict"] == "on" and r["max_off"] < 1.0


def test_beyond_path_or_no_position():
  assert map_path_match([pt(300, 0)], LAT0, LON0, 0.0, 0.0, STRAIGHT_X, STRAIGHT_Y)["n"] == 0
  assert map_path_match([pt(50, 0)], None, None, None, 0.0, STRAIGHT_X, STRAIGHT_Y) is None


def test_curve_shadow_record_written(tmp_path, monkeypatch):
  """curveshadow-se: in a curve (lat acc >= 1) a record with camera-alone, map-alone and driver fields is written."""
  import json, builtins, time as _t
  from types import SimpleNamespace as N
  from openpilot.selfdrive.controls.lib.vtsc_pnw import vtsc_controller as vc
  c = vc.VtscController.__new__(vc.VtscController) if hasattr(vc, "VtscController") else None
  if c is None:
    cls = [v for v in vars(vc).values() if isinstance(v, type) and hasattr(v, "_path_log")][0]
    c = cls.__new__(cls)
  c._tele_map_raw = c._tele_map_eff = c._tele_map_d = 0.0
  c._tele_vis_v, c._tele_vis_d, c._tele_curve_win = 20.0, 80.0, "vis"
  c._gps_fix_ts = None; c._map_targets = []; c._cur_lat = c._cur_lon = c._cur_bearing = None
  out_file = tmp_path / "p.jsonl"
  real_open = builtins.open
  monkeypatch.setattr(builtins, "open", lambda p, *a, **k: real_open(out_file if p == "/data/pnw/vtsc_path.jsonl" else p, *a, **k))
  sm = {"modelV2": N(orientationRate=N(z=[0.05]), position=N(x=[0.0, 100.0], y=[0.0, 0.0])),
        "carState": N(aEgo=-0.4, gasPressed=False, brakePressed=False, steeringPressed=True),
        "selfdriveState": N(enabled=False)}
  c._path_log(sm, 33.0, 27.0, 33.0)
  r = json.loads(out_file.read_text().splitlines()[0])
  assert r["en"] is False and r["steer"] is True and abs(r["lat"] - 1.35) < 0.01
  assert r["cam"] == 20.0 and r["a_cam"] > 0 and r["a_map"] == 0.0 and "path" not in r


def test_curve_shadow_logs_gentle_motorway_bend(tmp_path, monkeypatch):
  """driver 2026-12-22: also motorway curves at 120 km/h that ask for nothing (lat 0.6 m/s^2, camera ok at set)."""
  import json, builtins
  from types import SimpleNamespace as N
  from openpilot.selfdrive.controls.lib.vtsc_pnw import vtsc_controller as vc
  cls = [v for v in vars(vc).values() if isinstance(v, type) and hasattr(v, "_path_log")][0]
  c = cls.__new__(cls)
  c._tele_map_raw = c._tele_map_eff = c._tele_map_d = 0.0
  c._tele_vis_v, c._tele_vis_d, c._tele_curve_win = 0.0, 0.0, "vis"
  c._gps_fix_ts = None; c._map_targets = []; c._cur_lat = c._cur_lon = c._cur_bearing = None
  out_file = tmp_path / "p.jsonl"
  real_open = builtins.open
  monkeypatch.setattr(builtins, "open", lambda p, *a, **k: real_open(out_file if p == "/data/pnw/vtsc_path.jsonl" else p, *a, **k))
  sm = {"modelV2": N(orientationRate=N(z=[0.018]), position=N(x=[0.0, 100.0], y=[0.0, 0.0])),
        "carState": N(aEgo=0.0, gasPressed=False, brakePressed=False, steeringPressed=False),
        "selfdriveState": N(enabled=True)}
  c._path_log(sm, 36.0, 33.3, 36.0)
  assert json.loads(out_file.read_text().splitlines()[0])["en"] is True
