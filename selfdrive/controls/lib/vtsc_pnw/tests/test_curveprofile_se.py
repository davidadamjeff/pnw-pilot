"""curveprofile-se: one speed profile over the camera path (see curve_profile_se.py)."""
import math
import time
import types

import pytest

from openpilot.selfdrive.controls.lib.vtsc_pnw import curve_profile_se as CP
from openpilot.selfdrive.controls.lib.vtsc_pnw import vtsc_controller as VC
from openpilot.selfdrive.controls.lib.vtsc_pnw.tests import test_vtsc_pnw as T
from openpilot.selfdrive.controls.lib.vtsc_pnw.vtsc_pnw import v_safe_profile

DT = 0.05
SEEN_T, SEEN = (0.0, 1.0, 3.0, 5.0, 8.0), (0.95, 0.91, 0.78, 0.6, 0.3)   # measured: how much of a curve the camera sees
TI = [10.0 * (i / 32) ** 2 for i in range(33)]


def _drive(v0, radius, length=200.0, start=250.0, trans=40.0, t_end=50.0, map_pt=None, camera=True):
  """Closed loop with a simple car. Returns [(t, s, v, a, cap, lateral accel)]."""
  p = CP.CurveProfile()

  def k(s):
    if s < start or s > start + 2 * trans + length:
      return 0.0
    return min((s - start) / trans, 1.0, (start + 2 * trans + length - s) / trans) / radius
  s, v, a, out = 0.0, v0, 0.0, []
  for n in range(int(t_end / DT)):
    d = [v * q for q in TI]
    curvs = [k(s + x) * CP.interp(q, SEEN_T, SEEN) for x, q in zip(d, TI, strict=True)] if camera else []
    cap = p.update(v, v0, curvs, d if camera else [], v * v * k(s), 1.0, DT, map_pt=map_pt(s) if map_pt else None)
    cmd = min(max(0.8 * (cap - v), -2.0), 0.8)
    a += min(max(cmd - a, -0.075), 0.075)
    v = max(v + a * DT, 1.0)
    s += v * DT
    out.append((n * DT, s, v, a, cap, v * v * k(s)))
  return out


def test_closed_form_matches_bisection():
  for i in range(200):
    k = 2e-4 * 1.035 ** i
    for scale in (0.8, 1.0, 1.13):
      ref = v_safe_profile(k, scale)
      if math.isfinite(ref):
        assert CP.curve_speed(k, scale) == pytest.approx(ref, abs=1e-6)


def test_straight_road_never_caps():
  p = CP.CurveProfile()
  for _ in range(100):
    assert p.update(30.0, 33.0, [0.0] * 33, [30.0 * t for t in TI], 0.0, 1.0, DT) == 33.0


@pytest.mark.parametrize("v0,radius", [(25.0, 226.0), (27.8, 120.0), (22.2, 60.0)])
def test_slows_before_the_curve_and_does_not_pump(v0, radius):
  h = _drive(v0, radius)
  assert next(x[2] for x in h if x[1] >= 250.0) < v0 - 1.5                  # already slower at the entrance
  inside = [x for x in h if x[5] > 0.6]
  sg = [math.copysign(1, x[3]) for x in inside if abs(x[3]) > 0.12]
  assert sum(p != q for p, q in zip(sg, sg[1:], strict=False)) <= 1         # one change: slowing, then out
  assert min(x[3] for x in h) > -1.7
  assert h[-1][2] > v0 - 1.0                                                # and back up to speed


def test_one_odd_frame_does_nothing():
  p, d = CP.CurveProfile(), [25.0 * t for t in TI]
  for _ in range(20):
    p.update(25.0, 27.0, [0.0] * 33, d, 0.0, 1.0, DT)
  assert p.update(25.0, 27.0, [0.02] * 33, d, 0.0, 1.0, DT) == 27.0
  assert p.update(25.0, 27.0, [0.0] * 33, d, 0.0, 1.0, DT) == 27.0


def test_raised_set_speed_is_not_ramped():
  p, d = CP.CurveProfile(), [25.0 * t for t in TI]
  p.update(25.0, 25.0, [0.0] * 33, d, 0.0, 1.0, DT)
  assert p.update(25.0, 33.0, [0.0] * 33, d, 0.0, 1.0, DT) == 33.0


def test_in_the_curve_limits_even_if_the_camera_is_blank():
  p = CP.CurveProfile()
  for _ in range(60):
    cap = p.update(25.0, 25.0, [], [], 2.75, 1.0, DT)
  assert cap < 23.5


def test_bad_values_are_ignored():
  p = CP.CurveProfile()
  for _ in range(10):
    cap = p.update(25.0, 27.0, [float('nan'), float('inf'), 0.0], [5.0, 10.0, float('nan')], float('nan'), 1.0, DT)
  assert cap == 27.0


def test_straightening_after_a_lane_change_is_not_a_curve_but_a_ramp_is():
  v = 25.6                                          # 4b/1 34.3 s: 1.8 m/s^2 at 0.5 s, 0.9 at 1 s, straight from 2 s
  d = [v * t for t in TI]
  bend = [CP.interp(t, (0.0, 0.5, 1.0, 2.0), (0.4, 1.8, 0.9, 0.0)) * 1.4 / (v * v) for t in TI]
  ramp = [2.6 / (v * v)] * 33
  for path, lc, limited in ((bend, True, False), (bend, False, True), (ramp, True, True)):
    p = CP.CurveProfile()
    for _ in range(40):
      cap = p.update(v, v + 2.0, path, d, 0.4, 1.0, DT, lane_change=lc)
    assert (cap < v) == limited


def test_lane_change_on_a_gentle_motorway_bend_is_left_alone():
  v, d = 33.0, [33.0 * t for t in TI]
  k = [1.1 / (v * v)] * 33                          # 1.1 m/s^2 of path bend: below the 1.2 he accepts at this speed
  caps = {}
  for lc in (False, True):
    p = CP.CurveProfile()
    for _ in range(40):
      caps[lc] = p.update(v, v, k, d, 0.6, 1.0, DT, lane_change=lc)
  assert caps[True] == v and caps[False] <= v


def test_no_far_correction_on_the_motorway():
  v, d = 35.0, [35.0 * t for t in TI]                 # 17:19 at 126 km/h: a steady 1.3 m/s^2 bend he drives through
  p = CP.CurveProfile()
  for _ in range(40):
    cap = p.update(v, v, [1.3 / (v * v)] * 33, d, 0.0, 1.0, DT, exit_v=CP.MWAY_EXIT_V)
  assert cap == v
  p = CP.CurveProfile()
  for _ in range(40):
    cap = p.update(v, v, [1.15 / (v * v)] * 33, d, 0.0, 1.0, DT)      # another road: still no far correction
  assert cap == v


# --- mwaycurve-se ---
@pytest.mark.parametrize("radius,exit_v,slows", [
  (600, 0.0, True),                      # another road: slows
  (600, CP.MWAY_EXIT_V, False),          # the motorway itself: 2.2 m/s^2 at 130 km/h, no slowing
  (600, CP.MWAY_EXIT_BLINKER_V, False),  # ... nor during an overtake (blinker)
  (300, CP.MWAY_EXIT_BLINKER_V, True),   # an exit with the blinker on
  (200, CP.MWAY_EXIT_V, True),           # an exit, blinker forgotten
])
def test_motorway_curves_only_slow_for_an_exit(radius, exit_v, slows):
  v = 130 / 3.6
  d = [v * t for t in TI]
  p = CP.CurveProfile()
  for _ in range(100):
    cap = p.update(v, v, [0.0 if x < 60.0 else 1.0 / radius for x in d], d, 0.0, 1.0, DT, exit_v=exit_v)
  assert (cap < v - 1.0) == slows
  if slows and exit_v:
    assert p.bind[2] == pytest.approx(CP.curve_speed(1.0 / radius), abs=0.01)     # the exit's normal curve speed


def test_motorway_never_asks_for_more_than_can_be_steered():
  assert CP.motorway_curve_speed(1 / 400, 1.0, CP.MWAY_EXIT_V) == pytest.approx(math.sqrt(3.0 * 400))
  assert CP.motorway_curve_speed(0.0, 1.0, CP.MWAY_EXIT_V) == float("inf")


def _mway(road_class, blinker=False):
  c = T._make_ctrl()
  now = time.monotonic()
  c.mem_params = types.SimpleNamespace(get=lambda k, return_default=False: {
    "MapHighwayClass": road_class, "MapHighwayClassTs": str(now)}.get(k), put_nonblocking=lambda *a: None)
  c._read_enabled(now)
  c._blinker = blinker
  return c


def test_controller_knows_the_motorway_from_its_ramp():
  assert _mway("motorway")._exit_v() == CP.MWAY_EXIT_V
  assert _mway("motorway", blinker=True)._exit_v() == CP.MWAY_EXIT_BLINKER_V
  assert _mway("motorwayLink")._exit_v() == 0.0 and _mway("trunk")._exit_v() == 0.0
  c = _mway("motorway")
  assert c._shown(30.0) == 0.0 and c._shown(15.0) == 15.0
  assert _mway("trunk")._shown(30.0) == 30.0


def test_the_map_slows_on_the_motorway_only_for_an_exit():
  from openpilot.selfdrive.controls.lib.vtsc_pnw.tests import test_mapcurve_se as M

  def lowest(road_class, blinker, radius):
    c = _mway(road_class, blinker)
    c._map_curves, c._vision_off, c._map_targets = True, True, M.road(150.0, radius)
    c._cur_lat, c._cur_lon, c._cur_bearing = M.LAT, M.LON, 0.0
    v = 33.0
    caps = []
    for _ in range(40):
      now = c._gps_fix_ts = time.monotonic()
      caps.append(c._map_cap(M.model(v, 150.0, radius), v, v, 0.0, DT, now))
    return min((x for x in caps if x is not None), default=v)
  assert lowest("trunk", False, 100.0) < 32.5
  assert lowest("motorway", True, 100.0) < 32.5             # taking the exit
  assert lowest("motorway", False, 100.0) == 33.0           # an exit we pass
  assert lowest("trunk", False, 450.0) < 33.0
  assert lowest("motorway", True, 450.0) == 33.0            # the motorway's own curve, blinker from an overtake


def test_map_point_slows_and_lets_go():
  h = _drive(27.8, 1e9, map_pt=lambda s: (0.01, 300.0 - s, 15.0) if s < 300.0 else None, camera=False)
  assert min(x[2] for x in h) < 17.0
  assert h[-1][2] > 22.0


def test_controller_uses_it_and_falls_back(monkeypatch):
  c = T._make_ctrl()
  gb = c.params.get_bool
  c.params.get_bool = lambda k, *a, **kw: False if k == "DisableVtscVision" else gb(k, *a, **kw)
  v = 25.0
  m = types.SimpleNamespace(
    orientationRate=types.SimpleNamespace(z=[v / 226.0] * 33, t=TI), velocity=types.SimpleNamespace(x=[v] * 33),
    position=types.SimpleNamespace(x=[v * t for t in TI]))
  for _ in range(40):
    c._last_t = time.monotonic() - DT
    c.cap({'modelV2': m}, v, v)
  assert c.msg["vTarget"] < v - 1.0 and c._tele_prof in ("vis", "now")

  monkeypatch.setattr(c._profile, "update", lambda *a, **kw: 1 / 0)
  c._last_t = time.monotonic() - DT
  c.cap({'modelV2': m}, v, v)                       # the apex states take over, no exception out of plannerd
  assert c._tele_prof == "err" and 0.0 < c.msg["vTarget"] <= v
  assert VC.CURVE_PROFILE_ON


# --- curvekeep-se ---

def _approach(lost=(9e9, 9e9), k_far=1 / 130, v=25.0, start=120.0, seconds=3.0, lost_k=0.0, **kw):
  """Constant speed towards a curve; the camera sees lost_k instead of it between lost[0] and lost[1] s. Returns caps."""
  p, out = CP.CurveProfile(), []
  for n in range(int(seconds / DT)):
    t = n * DT
    d = [v * q for q in TI]
    k = lost_k if lost[0] <= t < lost[1] else k_far
    out.append(p.update(v, v, [k if x + v * t > start else 0.0 for x in d], d, 0.0, 1.0, DT, **kw))
  return p, out


def test_confirmed_curve_survives_a_short_loss():
  _, seen = _approach()
  p, lost = _approach(lost=(1.5, 2.5))
  assert max(abs(a - b) for a, b in zip(seen, lost, strict=True)) < 0.6


def test_kept_curve_is_forgotten():
  p, caps = _approach(lost=(1.5, 99.0), start=200.0, k_far=1 / 60, seconds=6.0)
  assert caps[int(1.4 / DT)] < 24.0                # it did limit
  assert p.bind[3] == "none" and caps[-1] > caps[int(2.9 / DT)]


def test_a_gentler_look_at_the_same_curve_is_believed():
  p, _ = _approach(lost=(1.5, 99.0), lost_k=1 / 200)
  assert p.bind[3] != "kept"


def test_one_odd_frame_is_never_kept():
  p = CP.CurveProfile()
  d = [25.0 * q for q in TI]
  p.update(25.0, 25.0, [0.0 if x < 50 else 1 / 60 for x in d], d, 0.0, 1.0, DT)
  for _ in range(20):
    assert p.update(25.0, 25.0, [0.0] * 33, d, 0.0, 1.0, DT) == 25.0


@pytest.mark.parametrize("empty,blink", [(True, False), (False, True)])
def test_a_confirmed_curve_survives_empty_model_fields_and_the_blinker(empty, blink):
  _, seen = _approach(seconds=2.0)
  p, _ = _approach(seconds=1.5)
  d = [] if empty else [25.0 * q for q in TI]
  for _ in range(10):
    cap = p.update(25.0, 25.0, [0.0] * len(d), d, 0.0, 1.0, DT, lane_change=blink)
  assert p.bind[3] == "kept" and abs(cap - seen[-1]) < 0.6
  p.forget()                                       # the camera's curves were switched off
  assert p._kept is None


def test_the_rain_margin_is_not_taken_twice():
  _, seen = _approach(pen=1.5)
  _, lost = _approach(lost=(1.5, 2.5), pen=1.5)
  assert max(abs(a - b) for a, b in zip(seen, lost, strict=True)) < 0.6



def test_a_planned_stop_is_not_a_sharp_curve():
  """zerov-se: yaw rate / ~0 m/s gave a hairpin 40 m ahead."""
  from openpilot.selfdrive.controls.lib.vtsc_pnw.vtsc_pnw import curvatures_from_model
  xyz = types.SimpleNamespace
  m = xyz(orientationRate=xyz(z=[0.0, 0.01, 0.08], t=[0.0, 1.0, 2.0]), velocity=xyz(x=[30.0, 15.0, 0.0]), position=xyz(x=[0.0, 22.0, 40.0]))
  assert max(curvatures_from_model(m)[0]) < 0.001


def test_one_odd_sharp_frame_does_not_replace_the_kept_curve():
  p, _ = _approach(k_far=1 / 200, seconds=1.0)
  before = p._kept[2]
  d = [25.0 * q for q in TI]
  p.update(25.0, 25.0, [1 / 35 if 60 < x < 75 else 1 / 200 if x > 95 else 0.0 for x in d], d, 0.0, 1.0, DT)
  assert p._kept[2] == before


def test_the_posted_limit_never_holds_speed_into_a_confirmed_sharp_curve():
  def lowest(radius):
    c = T._make_ctrl()
    gb = c.params.get_bool
    c.params.get_bool = lambda k, *a, **kw: False if k == "DisableVtscVision" else gb(k, *a, **kw)
    c._read_enabled = lambda now: None
    c._enabled, c._is_freeway, c._speed_limit = True, True, 27.8
    m = types.SimpleNamespace(
      orientationRate=types.SimpleNamespace(z=[27.8 / radius] * 33, t=TI), velocity=types.SimpleNamespace(x=[27.8] * 33),
      position=types.SimpleNamespace(x=[27.8 * t for t in TI]))
    for _ in range(100):
      c._last_t = time.monotonic() - DT
      c.cap({'modelV2': m}, 27.8, 27.8)
    return c.msg["vTarget"]
  assert lowest(180.0) < 24.0
  assert lowest(330.0) >= 27.7
