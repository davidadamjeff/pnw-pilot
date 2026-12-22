"""rampskip-se: on a motorway, a slow map 'curve' (exit ramp) is skipped unless blinker / camera confirm."""
from openpilot.selfdrive.controls.lib.vtsc_pnw.vtsc_pnw import most_binding_map_curve
from openpilot.selfdrive.controls.lib.vtsc_pnw import vtsc_controller as VC

LAT, LON = 52.9496, 9.8781
RAMP = [{"latitude": 52.9466, "longitude": 9.8736, "velocity": 12.2}]   # ~450 m ahead, 44 km/h


def test_min_raw_v_skips_slow_point():
  v, d, *_ = most_binding_map_curve(RAMP, LAT, LON, 27.0, 500.0, v_cruise_cap=35.0, cur_bearing=222.0)
  assert 0.0 < v < 20.0 and d < 500.0
  v, d, *_ = most_binding_map_curve(RAMP, LAT, LON, 27.0, 500.0, v_cruise_cap=35.0, cur_bearing=222.0,
                                    min_raw_v=VC.RAMP_SKIP_V)
  assert v == 0.0 and d == float('inf')


class _C:
  _ramp_skip_v = VC.VTSCController._ramp_skip_v


def _c(mw, blink):
  c = _C()
  c._is_motorway, c._is_freeway, c._blinker = mw, False, blink
  return c


def test_ramp_skip_rules():
  inf = float('inf')
  assert _c(True, False)._ramp_skip_v(30.0, inf) == VC.RAMP_SKIP_V        # motorway, straight camera -> skip
  assert _c(True, True)._ramp_skip_v(30.0, inf) == 0.0                    # blinker -> maybe exiting, keep
  assert _c(True, False)._ramp_skip_v(30.0, 15.0) == 0.0                  # camera sees a tight curve -> keep
  assert _c(False, False)._ramp_skip_v(30.0, inf) == 0.0                  # country road -> keep
  assert _c(True, False)._ramp_skip_v(15.0, inf) == 0.0                   # slow (queue / ramp) -> keep
