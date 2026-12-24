"""LaneChangeLeadGuard: hides false lead-decel spikes during a lane change, never real braking."""
from types import SimpleNamespace as NS

from openpilot.selfdrive.controls.lib.lcguard_pnw import LCG_A_CLAMP, LaneChangeLeadGuard

DT = 0.05
NONE = NS(status=False, dRel=0., vLead=0., aLeadK=0.)


def lead(d, v, a):
  return NS(status=True, dRel=d, vLead=v, aLeadK=a)


def step(g, one, v_ego=33., changing=True):
  return g.update(NS(leadOne=one, leadTwo=NONE), changing, v_ego, DT).leadOne


def brake(g, t, lost=(9., 9.), v0=33., gap=45.):
  """The lead brakes at 3 m/s^2 from t=0; returns the aLeadK planned with at time t."""
  out = None
  for i in range(int(round(t / DT)) + 1):
    s = i * DT
    # we follow about as fast, so the gap closes slowly at first
    out = step(g, NONE if lost[0] <= s < lost[1] else lead(gap - 1.5 * max(s - .5, 0.) ** 2, v0 - 3. * s, -3.))
  return out.aLeadK


def test_spike_without_speed_change_is_hidden():
  g = LaneChangeLeadGuard()
  for _ in range(10):
    step(g, lead(60., 32., 0.))
  assert step(g, lead(60., 31.8, -3.)).aLeadK == LCG_A_CLAMP


def test_outside_a_lane_change_nothing_is_hidden():
  assert step(LaneChangeLeadGuard(), lead(60., 31.8, -3.), changing=False).aLeadK == -3.


def test_real_speed_drop_is_believed_before_the_timer():
  assert brake(LaneChangeLeadGuard(), 0.3) == LCG_A_CLAMP
  assert brake(LaneChangeLeadGuard(), 1.25) == -3.


def test_lost_track_does_not_hide_braking_again():
  assert brake(LaneChangeLeadGuard(), 1.6, lost=(.5, 1.5)) == -3.


def test_switch_to_a_slower_car_is_not_a_speed_drop():
  g = LaneChangeLeadGuard()
  for _ in range(20):
    step(g, lead(80., 36., 0.))
  assert step(g, lead(60., 30., -3.)).aLeadK == LCG_A_CLAMP


def test_close_lead_is_always_believed():
  assert step(LaneChangeLeadGuard(), lead(25., 32., -3.)).aLeadK == -3.


def test_hard_braking_on_one_radar_track_is_believed_at_once():
  g = LaneChangeLeadGuard()
  car = NS(status=True, dRel=45., vLead=25., aLeadK=-3., radar=True, radarTrackId=7)
  out = [step(g, car, v_ego=25.).aLeadK for _ in range(8)]
  assert out[0] == LCG_A_CLAMP and out[-1] == -3.


def test_a_new_radar_track_does_not_inherit_the_speed_history():
  g = LaneChangeLeadGuard()
  for _ in range(20):
    step(g, NS(status=True, dRel=70., vLead=33., aLeadK=0., radar=True, radarTrackId=7))
  for _ in range(10):
    step(g, NONE)
  assert step(g, NS(status=True, dRel=73., vLead=30., aLeadK=-3., radar=True, radarTrackId=8)).aLeadK == LCG_A_CLAMP


def test_a_track_that_comes_back_is_still_known():
  g = LaneChangeLeadGuard()
  for i, n, d, v in ((5, 20, 50., 29.), (9, 25, 75., 28.)):
    for _ in range(n):
      step(g, NS(status=True, dRel=d, vLead=v, aLeadK=0., radar=True, radarTrackId=i), v_ego=29.)
  assert step(g, NS(status=True, dRel=48., vLead=22.5, aLeadK=-3., radar=True, radarTrackId=5), v_ego=29.).aLeadK == -3.
