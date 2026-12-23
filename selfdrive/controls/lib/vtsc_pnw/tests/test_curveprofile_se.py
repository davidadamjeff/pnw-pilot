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
  k = [1.1 / (v * v)] * 33                          # 1.1 m/s^2 of path bend: below the 1.5 he accepts at this speed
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
    cap = p.update(v, v, [1.3 / (v * v)] * 33, d, 0.0, 1.0, DT)
  assert cap == v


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
