"""curveshadow-se: the curve log (camera alone, map alone, what the driver did)."""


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
