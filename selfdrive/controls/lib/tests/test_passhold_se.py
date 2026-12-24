"""passhold-se: the speed must not dip before we are out in the left lane (see lcguard_pnw.PassHold)."""
import types

import pytest

from openpilot.selfdrive.controls.lib.lcguard_pnw import PH_LOST_S, PassHold
from openpilot.selfdrive.controls.lib.softfollow_se import CRUISE_A, cruise_brake

DT = 0.05
NONE = types.SimpleNamespace(status=False, dRel=0.0, vLead=0.0, aLeadK=0.0)


def _lead(d, vl, al=0.0):
  return types.SimpleNamespace(status=True, dRel=d, vLead=vl, aLeadK=al)


def _run(leads, v=36.0, left=True, right=False, blocked=False, changing=True, n=1, ph=None):
  ph = ph or PassHold()
  r = False
  for _ in range(n):
    r = ph.update(leads, v, left, right, blocked, changing, DT)
  return r


def test_truck_far_ahead_does_not_slow_us_down():
  assert _run((_lead(80.0, 26.5), NONE))                          # 16:47:22: 130 vs 95 km/h, the planner braked -1.0


def test_same_speed_at_a_short_gap_is_held():
  assert _run((_lead(30.0, 35.5), NONE))


@pytest.mark.parametrize("lead", [_lead(35.0, 24.0), _lead(20.0, 33.0), _lead(60.0, 34.0, -2.5), _lead(60.0, 5.0), _lead(float('nan'), 30.0)])
def test_too_close_or_braking_lead_is_not_ignored(lead):
  assert not _run((lead, NONE))
  assert not _run((_lead(90.0, 36.0), lead))                      # also as the second lead


@pytest.mark.parametrize("kw", [dict(blocked=True), dict(right=True), dict(left=False, changing=False), dict(v=12.0)])
def test_only_when_moving_out_left_on_a_fast_road(kw):
  assert not _run((_lead(80.0, 34.0), NONE), **kw)


def test_no_lead_means_leftover_braking_is_dropped():
  assert _run((NONE, NONE))


def test_a_close_lead_that_drops_out_is_remembered():
  ph = PassHold()
  assert not _run((_lead(20.0, 28.0), NONE), ph=ph)
  assert not _run((NONE, NONE), ph=ph, n=int(PH_LOST_S / DT) - 2)
  assert _run((NONE, NONE), ph=ph, n=5)


def test_a_sudden_brake_hidden_by_lcguard_counts_when_near():
  hidden, near, far = _lead(45.0, 35.0), _lead(45.0, 35.0, -3.0), _lead(90.0, 35.0, -1.6)
  assert not PassHold().update((hidden, NONE), 36.0, True, False, False, True, DT, raw=(near, NONE))
  assert PassHold().update((_lead(90.0, 35.0), NONE), 36.0, True, False, False, True, DT, raw=(far, NONE))


def test_waiting_does_not_shorten_the_look_ahead():
  ph, lead = PassHold(), (_lead(45.0, 30.0), NONE)
  assert not _run(lead, changing=False, n=200, ph=ph)
  assert not _run(lead, changing=True, ph=ph)


def test_cruise_and_curve_braking_is_put_back():
  assert cruise_brake(30.0, 29.0) == float('inf')
  assert cruise_brake(20.0, 30.0) == CRUISE_A


def test_another_car_further_ahead_does_not_clear_the_one_that_vanished():
  ph = PassHold()
  assert not _run((_lead(28.0, 30.0, -3.0), _lead(100.0, 36.0)), n=5, ph=ph)
  assert not _run((_lead(100.0, 36.0), NONE), n=int(PH_LOST_S / DT) - 1, ph=ph)
  assert _run((_lead(100.0, 36.0), NONE), n=3, ph=ph)


def test_the_same_car_getting_clear_counts_at_once():
  ph = PassHold()
  assert not _run((_lead(30.0, 35.5, -1.5), NONE), ph=ph)
  assert _run((_lead(30.0, 35.5), NONE), ph=ph)


def test_a_gap_is_kept_once_the_speeds_match():
  assert not _run((_lead(45.9, 25.0), NONE), v=33.3, n=60)       # 120 vs 90 km/h: only 4.5 m would have been left


def test_a_slow_car_in_the_new_lane_stops_the_hold():
  ph = PassHold()
  assert not ph.update((_lead(90.0, 34.0), NONE), 33.0, True, False, False, True, DT, raw=(_lead(30.0, 20.0),))


def test_another_radar_track_nearby_does_not_clear_the_lost_one():
  ph, car = PassHold(), lambda d, v, a, i: types.SimpleNamespace(status=True, dRel=d, vLead=v, aLeadK=a, radar=True, radarTrackId=i)
  assert not _run((car(26.0, 32.0, -2.5, 3), NONE), n=5, ph=ph)
  assert not _run((car(34.0, 36.0, 0.0, 4), NONE), n=10, ph=ph)
