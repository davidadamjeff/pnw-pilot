"""behindmap-se: map curve points behind the car are ignored (E45 on-ramp, 2026-12-22)."""
import math
from openpilot.selfdrive.controls.lib.vtsc_pnw.vtsc_pnw import most_binding_map_curve, twisty_section_cap

LAT, LON = 54.936, 9.3831
M_PER_DEG = 111320.0


def _pt(dn, v):
  return {"latitude": LAT + dn / M_PER_DEG, "longitude": LON, "velocity": v}


def _bind(points, brg):
  return most_binding_map_curve(points, LAT, LON, 25.0, 500.0, 1.0, 1.0, 20.0, 1.0, 36.0, 0.0, 0.0, cur_bearing=brg)


def test_curve_behind_is_ignored():
  v, d, *_ = _bind([_pt(-60.0, 19.7)], 0.0)      # heading north, curve 60 m south
  assert v == 0.0 and d == math.inf


def test_curve_ahead_still_counts():
  v, d, *_ = _bind([_pt(60.0, 19.7)], 0.0)
  assert 0.0 < v < 25.0 and abs(d - 60.0) < 1.0


def test_no_bearing_keeps_old_behaviour():
  v, d, *_ = _bind([_pt(-60.0, 19.7)], None)
  assert 0.0 < v < 25.0


def test_twisty_ignores_points_behind():
  pts = [_pt(-30.0 * i, 15.0) for i in range(1, 6)]
  assert twisty_section_cap(pts, LAT, LON, 30.0, 25.0, 500.0, pitch=-0.08, cur_bearing=0.0) == 30.0
