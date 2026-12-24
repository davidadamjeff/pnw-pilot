"""2026-12-24, third review (Codex Astra): what the comfort rules may never hide or lift."""
import types

import pytest

from openpilot.selfdrive.controls.lib import softfollow_se as SF
from openpilot.selfdrive.controls.lib.adjlane_shadow_se import AdjLaneShadow
from openpilot.selfdrive.controls.lib.lcguard_pnw import FarLeadFilter, LaneChangeLeadGuard
from openpilot.selfdrive.controls.lib.uss_pnw import USS_FRONT, USS_REAR, UltrasonicSides
from openpilot.selfdrive.controls.lib.ussfront_se import UssFrontLead
from openpilot.selfdrive.controls.radard import KalmanParams, Track, VisionLeadFilter, get_lead

DT = 0.05
NONE = types.SimpleNamespace(status=False)


def L(d, vl, al=0.0, tid=5, radar=True):
  return types.SimpleNamespace(status=True, dRel=d, vLead=vl, vLeadK=vl, vRel=0.0, aLeadK=al, aLeadTau=1.5, radar=radar, radarTrackId=tid)


def brake(need, a=-3.2, ids=lambda i: 5, n=24, d=40.0, v=30.0):
  out, vl = 0.0, v
  for i in range(n):
    out = need.update((L(d, vl, a, ids(i)), NONE), v, DT)
    d, vl = d - (v - vl) * DT, vl + a * DT
  return out


def test_real_braking_is_seen_even_when_the_track_number_keeps_changing():
  assert brake(SF.RawNeed()) > 1.5
  assert brake(SF.RawNeed(), ids=lambda i: 6 + i % 2) > 1.5


def test_a_false_decel_spike_without_a_speed_drop_is_nothing():
  r = SF.RawNeed()
  assert all(r.update((L(40.0, 30.0, -3.5), NONE), 30.0, DT) == 0.0 for _ in range(30))


def test_the_guard_brakes_for_the_raw_need_and_builds_it_up():
  g, outs = SF.BrakeGuard(), []
  for _ in range(20):
    g.seen(True, 3.0, DT, 30.0, 5)
    outs.append(g.update(0.0, -0.2, -0.2, 3.0, True, DT, 2.6))
  assert outs[-1] == pytest.approx(-2.6)
  assert max(a - b for a, b in zip(outs, outs[1:], strict=False)) <= SF.NEED_JERK * DT + 1e-6


def test_the_hard_lead_in_the_second_place_is_remembered_by_its_own_number():
  g = SF.BrakeGuard()
  g.seen(True, 3.0, DT, 35.0, 8, other=(65.0, 7))
  g.seen(True, 0.0, DT, 65.0, 7, other=(1e3, -1))         # 8 is gone, 7 is the calm car further ahead
  assert g.lost > 1.0 and not g.gas_ok(True, 0.0)
  g.seen(True, 0.0, DT, 65.0, 7, other=(35.0, 8))         # 8 is back and fine
  assert g.lost == 0.0


def test_gas_after_a_brake_comes_gently():
  g = SF.BrakeGuard()
  outs = [g.update(-2.0, -2.0, 0.0, 0.0, False, DT)] + [g.update(1.5, 1.5, 0.0, 0.0, False, DT) for _ in range(40)]
  pos = [a for a in outs if a > 0.0]
  assert max(b - a for a, b in zip([0.0, *pos], pos, strict=False)) <= SF.GAS_UP * DT + 1e-6 and outs[-1] == 1.5


def test_a_fast_closing_far_camera_lead_is_believed():
  f = FarLeadFilter()
  rs = types.SimpleNamespace(leadOne=L(75.0, 19.0, radar=False, tid=-1), leadTwo=NONE)
  assert f.update(rs, 30.0, DT) is rs


def test_a_renumbered_track_keeps_its_history_in_a_lane_change():
  g, v, d, vl, seen = LaneChangeLeadGuard(), 30.0, 42.0, 30.0, []
  for i in range(24):
    al = -3.2 if i > 4 else 0.0
    rs = types.SimpleNamespace(leadOne=L(d, vl, al, 6 + i % 2), leadTwo=NONE)
    seen.append(g.update(rs, True, v, DT).leadOne.aLeadK)
    d, vl = d - (v - vl) * DT, vl + al * DT
  assert min(seen[-10:]) == -3.2


# --- sensors ---
def _track(d, v, y=0.0, tid=5, v0=None):
  tr = Track(tid, v, KalmanParams(DT))
  for i in range(12):
    vi = v if v0 is None else v0 + (v - v0) * i / 11.0
    tr.update(d, y, vi - 25.0, vi, True)
  return tr


def _cam(d, v, prob=0.98):
  return types.SimpleNamespace(x=[d + 1.52], y=[0.0], v=[float(v)], a=[0.0], xStd=[1.0], yStd=[0.3], vStd=[1.0], prob=prob)


STRAIGHT = ([0.0, 100.0], [0.0, 0.0])


def _lead(tr, cam, path=STRAIGHT, **kw):
  return get_lead(25.0, True, {5: tr}, cam, 25.0, cam.prob, path=path, **kw)


def test_a_car_or_sign_beside_us_is_not_the_cameras_car():
  assert _lead(_track(35.0, 32.0, 3.6), _cam(35.0, 14.0))["vLead"] == 14.0
  assert _lead(_track(35.0, 0.0, 4.0), _cam(35.0, 9.0))["vLead"] == 9.0
  assert _lead(_track(35.0, 14.0, 0.8), _cam(36.0, 14.5))["radar"] is True


def test_the_closer_radar_car():
  assert _lead(_track(25.0, 14.0, 3.6), _cam(45.0, 25.0), ([0.0, 100.0], [0.0, float("nan")]))["dRel"] == 45.0
  assert _lead(_track(25.0, 1.0, v0=20.0), _cam(45.0, 25.0))["dRel"] == 25.0          # it was driving: still a car when it stops
  assert _lead(_track(25.0, 1.0), _cam(45.0, 25.0))["dRel"] == 45.0
  left = ([0.0, 25.0, 100.0], [0.0, -3.1, -3.6])
  assert _lead(_track(25.0, 14.0, 3.1), _cam(45.0, 25.0), left)["dRel"] == 25.0
  assert _lead(_track(25.0, 14.0, 3.1), _cam(45.0, 25.0), left, skip=(5,))["dRel"] == 45.0


def test_a_confirmed_radar_car_outlives_the_camera():
  assert _lead(_track(35.0, 14.0), _cam(35.0, 14.0, 0.1))["status"] is False
  assert _lead(_track(35.0, 14.0), _cam(35.0, 14.0, 0.1), keep=5)["dRel"] == 35.0


@pytest.mark.parametrize("shrinks", [True, False])
def test_camera_speed_drop_counts_at_once_only_if_the_distance_agrees(shrinks):
  f, v, d = VisionLeadFilter(KalmanParams(DT)), 25.0, 37.0
  for i in range(50):
    if i >= 30:
      v -= 3.5 * DT
    d -= (25.0 - v) * DT if shrinks else 0.0
    out = f.update(v, d, 25.0)[0]
  assert (out - v < 1.2) if shrinks else (out - v > 1.2)


def test_echo_rules_front():
  u = UssFrontLead(types.SimpleNamespace(get=lambda k: None))
  cam = {"status": True, "dRel": 2.0, "vRel": -4.0, "radar": False}
  assert u.update(cam, 4.0, 0.9, fc=4.4, now=10.0)["dRel"] == 2.0                    # never moved away
  u.update({"status": True, "dRel": 1.5, "vRel": 0.0, "radar": False}, 0.0, 0.9, fc=1.5, now=11.0)
  for i in range(1, 100):                                                            # standing: the car is still there
    out = u.update({"status": False}, 0.0, 0.0, fc=1.5, now=11.0 + 0.1 * i)
  assert out["status"] and out["dRel"] == 1.5
  assert u.update({"status": False}, 0.0, 0.0, fc=5.0, now=22.0)["status"] is False


def test_each_bumper_ages_on_its_own():
  def frame(addr, cm):
    return (addr, sum(cm << (9 * i) for i in range(5)).to_bytes(6, "little"), 0)
  s = UltrasonicSides()
  s.update([(0, [frame(USS_FRONT, 130)]), (0, [frame(USS_FRONT, 130)])], 1.0)
  for i in range(20):
    s.update([(0, [frame(USS_REAR, 200)])], 1.0 + 0.1 * i)
  assert s.sides(2.9)["fc"] == 5.0 and s.sides(2.9)["lr"] == 2.0


# --- side radar ---
LINES = [([0.0, 100.0], [y, y]) for y in (-5.4, -1.8, 1.8, 5.4)]


def test_a_standing_car_in_the_new_lane_is_not_an_empty_lane(tmp_path):
  for v, empty in ((0.0, False), (None, True)):
    a = AdjLaneShadow(str(tmp_path / "a"))
    a.update(1.0, 25.0, [] if v is None else [(1, 35.0, 3.6, v, 0.0)], LINES, [0.9] * 4, (False, 0.0, 0.0, -1), "pre", "left")
    assert (a.live["lcc"] is not None) is empty and a.live["cut"] is None


def test_no_braking_for_the_new_lane_before_the_line_is_crossed(tmp_path):
  a = AdjLaneShadow(str(tmp_path / "a"))
  for i, st in enumerate(("pre", "start", "finish")):
    a.update(1.0 + i, 30.0, [(3, 45.0, 3.6, 23.0, 0.0)], LINES, [0.9] * 4, (False, 0.0, 0.0, -1), st, "left")
  assert a.live["lc"][2] == 1 and a.not_ours == (3,)


def test_a_car_we_braked_hard_for_is_not_forgotten_when_the_radar_jumps():
  need = SF.RawNeed()
  assert brake(need) > 2.0
  jumped = need.update((L(60.0, 34.0, 0.0, 9), NONE), 28.0, DT)      # another, farther track for a moment
  assert jumped > 2.0
  for _ in range(int(SF.GHOST_S / DT) + 1):
    left = need.update((L(60.0, 34.0, 0.0, 9), NONE), 28.0, DT)
  assert left < 0.5                                                    # and let go of if it stays away


def test_a_one_tick_speed_jump_is_a_new_estimate_not_a_brake():
  need = SF.RawNeed()
  for _ in range(20):
    need.update((L(126.0, 39.0), NONE), 38.6, DT)
  assert max(need.update((L(126.0, 30.5), NONE), 38.6, DT) for _ in range(10)) < 1.2


def test_closing_fast_is_braked_for_a_little_earlier_but_small_differences_are_not():
  def ask(d, v, vl):
    return SF.SoftFollow().update(L(d, vl), v, -2.0, 0.75, DT)
  assert ask(24.0, 17.8, 14.2) < ask(24.0, 17.8, 16.4) - 0.2
