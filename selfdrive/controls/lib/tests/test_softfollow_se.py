"""softfollow-se: one rule for how softly we may brake behind a lead (see softfollow_se.py)."""
import types

import pytest

from openpilot.selfdrive.controls.lib import softfollow_se as SF

DT = 0.05


def _lead(d, vl, al=0.0, status=True):
  return types.SimpleNamespace(status=status, dRel=d, vLeadK=vl, aLeadK=al)


def _hold(d, v, vl, al=0.0, a_mpc=-3.0, tf=1.3, n=40):
  sf, a = SF.SoftFollow(), 0.0
  for _ in range(n):
    a = sf.update(_lead(d, vl, al), v, a_mpc, tf, DT)
  return a


def _follow(v0, gap_s, lead_decel, drop, t_end=25.0):
  """Closed loop, MPC stand-in asks for full braking whenever the lead limits. Returns (min gap, hardest accel, end speed)."""
  sf, v, vl, d, al, worst, hard = SF.SoftFollow(), v0, v0, gap_s * v0, 0.0, 1e9, 0.0
  for _ in range(int(t_end / DT)):
    tgt = -lead_decel if vl > v0 - drop else 0.0
    al += (tgt - al) * DT / 0.3
    vl2 = max(vl + al * DT, 0.0)
    a = sf.update(_lead(d, vl, al), v, -3.5 if d < 2.0 + 1.3 * v else 0.0, 1.3, DT)
    v2 = max(v + a * DT, 0.0)
    d += 0.5 * (vl + vl2 - v - v2) * DT
    v, vl = v2, vl2
    worst, hard = min(worst, d), min(hard, a)
  return worst, hard, v


@pytest.mark.parametrize("kmh", [50, 80, 100, 130, 150])
def test_least_gap_stays_above_the_german_fine_limit(kmh):
  v = kmh / 3.6
  if kmh > 80:
    assert SF.least_gap(v) / v >= 0.9
  assert SF.least_gap(0.0) >= 2.0


def test_noise_in_lead_accel_is_only_a_lift_off():
  assert _hold(45.0, 33.0, 33.0, al=-0.8) >= SF.COAST_A - 1e-6       # its speed never drops


def test_small_closing_speed_uses_the_gap_as_buffer():
  assert _hold(53.0, 38.0, 34.5) > -0.6                              # 15:22:52: the MPC asked for -0.97


def test_firm_lead_braking_counts_at_once():
  sf = SF.SoftFollow()
  assert sf.update(_lead(40.0, 30.0, -4.0), 30.0, -3.5, 1.3, DT) < -1.5


@pytest.mark.parametrize("v0,gap", [(120 / 3.6, 1.3), (80 / 3.6, 1.4), (50 / 3.6, 1.5), (30 / 3.6, 1.5)])
def test_lead_braking_to_a_stop_leaves_a_gap(v0, gap):
  worst, _, v = _follow(v0, gap, 2.5, v0)
  assert worst > 1.2 and v < 1.0


def test_short_slowdown_is_absorbed():
  worst, hard, _ = _follow(33.0, 1.4, 1.0, 2.0)
  assert hard > -0.9 and worst > SF.least_gap(31.0) - 3.0


def test_tight_situation_is_left_to_the_mpc():
  assert _hold(8.0, 25.0, 15.0, a_mpc=-3.5) == pytest.approx(-3.5)


@pytest.mark.parametrize("d", [25.0, 20.0, 15.0, 12.0])
def test_inside_the_least_gap_it_reopens_gently(d):
  assert _hold(d, 33.0, 33.0) == pytest.approx(-SF.RESTORE_A, abs=0.06)


def test_cut_in_closer_and_slower_is_matched_not_slammed():
  v, vl = 33.0, 30.5                                # 9 km/h slower at 0.75 s
  a = _hold(25.0, v, vl)
  assert -1.3 < a < -0.25


def test_never_harder_than_the_mpc_except_letting_go():
  sf = SF.SoftFollow()
  assert sf.update(_lead(60.0, 30.0), 30.0, -0.05, 1.3, DT) >= -0.05 - 1e-9


def test_brake_is_let_go_gently():
  sf = SF.SoftFollow()
  for _ in range(5):
    a = sf.update(_lead(25.0, 20.0, -3.0), 28.0, -3.0, 1.3, DT)
  b = sf.update(_lead(90.0, 40.0, 1.0), 28.0, 1.0, 1.3, DT)
  assert b == pytest.approx(a + SF.SOFTEN * DT)


@pytest.mark.parametrize("lead", [None, _lead(20.0, 10.0, status=False), _lead(float('nan'), 10.0), types.SimpleNamespace()])
def test_bad_lead_means_the_mpc_brakes(lead):
  assert SF.SoftFollow().update(lead, 20.0, -2.0, 1.3, DT) == -2.0


@pytest.mark.parametrize("d", [30.0, 38.0, 45.0])
def test_braking_for_a_curve_is_kept_behind_a_lead(d):
  sf = SF.SoftFollow()
  for _ in range(20):
    a = sf.update(_lead(d, 28.0), 28.0, -1.0, 1.3, DT, 22.0)     # calm lead, curve speed 80 km/h
  assert a == pytest.approx(-1.0)
  assert sf.update(_lead(d, 28.0), 28.0, -1.0, 1.3, DT, 40.0) > -1.0


def test_almost_standing_the_mpc_stops():
  assert _hold(5.0, 0.5, 0.0, a_mpc=-0.8) == -0.8


def test_a_jump_to_a_car_further_ahead_does_not_let_go_of_a_hard_brake():
  """leadjump-se: the track may well come back."""
  def run(al):
    s = SF.SoftFollow()
    for i in range(20):
      s.update(_lead(40.0, 30.0 + al * i * DT, al), 33.0, -0.6, 1.25, DT)
    out = [s.update(_lead(65.0, 33.0), 33.0, -0.6, 1.25, DT) for _ in range(40)]
    return out
  hard = run(-3.0)
  assert max(hard[:18]) == -0.6 and hard[-1] > -0.3       # the MPC's own braking for a second, then soft again


def test_brake_veto_only_ever_brakes_more():
  """brakeveto-se: the last word after every floor that looks at one lead only."""
  assert SF.brake_veto(-0.15, -3.5, 3.5) == -3.5           # a second car brakes hard ahead of the one we pass
  assert SF.brake_veto(0.6, -3.5, float("inf")) == pytest.approx(-3.5)     # the rule failed: the MPC's own braking
  assert SF.brake_veto(-0.15, -1.0, 1.0) == -0.15           # an ordinary pass keeps its floor
  assert SF.brake_veto(-2.0, -1.0, 3.0) == -2.0
  assert SF.brake_veto(-0.15, float('nan'), 3.0) == -0.15


def test_an_idle_lead_needs_nothing():
  sf = SF.SoftFollow()
  for _ in range(20):
    sf.update(_lead(30.0, 20.0, -3.0), 30.0, -3.0, 1.3, DT)
  assert sf.need > 2.0
  sf.idle(_lead(30.0, 20.0), DT)
  assert sf.need == 0.0


def test_after_a_jump_no_floor_may_let_go():
  s = SF.SoftFollow()
  for i in range(20):
    s.update(_lead(28.0, 22.0 - 2.5 * i * DT, -2.5), 22.0, -1.6, 1.4, DT)
  a = s.update(_lead(48.0, 24.0), 22.0, -1.57, 1.4, DT)
  assert SF.brake_veto(-0.15, a, s.need) == pytest.approx(-1.57)


def test_a_hard_braked_for_lead_that_vanishes_is_not_replaced_by_gas():
  g = SF.BrakeGuard()
  g.seen(True, 3.0, DT)
  assert g.update(-2.5, -2.5, -2.5, 3.0, True, DT) == -2.5
  for _ in range(int(SF.HARD_LOST_S / DT) - 1):
    g.seen(False, 3.0, DT)
    assert not g.gas_ok(False, 3.0)
    assert g.update(0.6, -1.5, -2.5, 3.0, False, DT) <= -1.5      # the MPC's own braking, not the gas before moving out
  for _ in range(60):
    g.seen(False, 0.0, DT)
    out = g.update(0.6, 0.6, 0.0, 0.0, False, DT)
  assert g.gas_ok(False, 0.0) and out == 0.6


def test_no_gas_toward_a_lead_that_needs_braking():
  g = SF.BrakeGuard()
  assert g.gas_ok(True, 0.3) and not g.gas_ok(True, 1.0)


def test_a_floor_lets_go_of_the_brake_gently():
  g = SF.BrakeGuard()
  g.update(-2.0, -2.0, -2.0, 1.0, True, DT)
  assert g.update(-0.15, -2.0, -0.15, 1.0, True, DT) == pytest.approx(-2.0 + SF.LET_GO * DT)
  assert g.update(-0.15, 0.2, -0.15, 0.0, True, DT) == -0.15          # the MPC itself has let go


def test_a_calm_car_further_ahead_does_not_replace_the_one_that_vanished():
  g = SF.BrakeGuard()
  g.seen(True, 2.5, DT, 28.0, 4)
  g.update(-2.0, -2.0, -2.0, 2.5, True, DT)
  g.seen(False, 0.0, DT)
  g.update(0.6, 0.3, 0.0, 0.0, False, DT)
  g.seen(True, 0.0, DT, 63.0, 9)
  assert not g.gas_ok(True, 0.0) and g.update(0.6, 0.3, 0.6, 0.0, True, DT) <= 0.0
  g.seen(True, 0.0, DT, 30.0, 4)                       # the same car, and it is fine now
  assert g.gas_ok(True, 0.0)


def test_the_planner_drops_the_last_leads_need_when_no_lead_limits_us():
  # needreset-se: a hard brake for a car that then left was remembered and came back minutes later (-2.2 for a need of 0.65)
  import inspect
  import re
  from openpilot.selfdrive.controls.lib import softfollow_se as S
  path = inspect.getfile(S).replace("softfollow_se.py", "longitudinal_planner.py")
  with open(path) as f:
    src = f.read()
  assert re.search(r"else:\n\s+self\._sf_idle\(radar_plan\)\n\s+self\._lead_need = \(a_raw, 0\.0\)", src)
  g, dt, worst = S.BrakeGuard(), 0.05, 0.0
  for i in range(int(20 / dt)):
    t = i * dt
    raw = 0.65 if t >= 15 else 0.0
    need, a_raw = ((-2.2, 2.0), -2.2) if t < 2 else ((0.0, 0.0), 0.0)
    need = (need[0], max(need[1], raw))
    limits = t < 2 or raw >= S.BOOST_NEED
    g.seen(limits, need[1], dt, 60.0, 1 if t < 2 else 2)
    out = g.update(a_raw, a_raw, *need, limits, dt, raw)
    if t >= 15:
      worst = min(worst, out)
  assert worst > -1.0


def test_gas_limit_fades_out_instead_of_switching():
  """gasfade-se (2026-12-29 15:06): 45 m behind a car 1.0 m/s faster at 122 km/h the gas hopped between 0.8 and 0.3."""
  v, gas = 34.0, []
  for i in range(61):
    gas.append(SF.SoftFollow().update(_lead(45.0, v + i * 0.05), v, 0.8, 1.3, 0.05))
  assert max(b - a for a, b in zip(gas, gas[1:], strict=False)) < 0.06 and gas == sorted(gas)
  assert gas[20] < 0.45                                    # 1.0 m/s faster: held back in full, as before
  assert abs(gas[40] - 0.8) < 1e-6                         # 2.0 m/s faster: free
