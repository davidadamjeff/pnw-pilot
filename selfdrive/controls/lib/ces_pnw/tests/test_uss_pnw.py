"""ussassist-se: ultrasonic decode, blind spot, lean-away target and the lean steering loop."""
import math

from openpilot.selfdrive.controls.lib.uss_pnw import (USS_FRONT, USS_REAR, UltrasonicSides, LeanAway, LeanSteer, CurveBias,
                                                       blindspot, decode)

DT = 0.01


def enc(vals, counter=0):
  x = 0
  for i, v in enumerate(vals):
    x |= (v & 511) << (9 * i)
  return x.to_bytes(6, 'little') + bytes([counter << 4, 0])


def frames(front, rear):
  return [(0, [(USS_FRONT, enc(front), 0), (USS_REAR, enc(rear), 0)])]


def feed(s, front, rear, n=5, t0=0.0):
  for k in range(n):
    s.update(frames(front, rear), t0 + k * 0.05)
  return t0 + (n - 1) * 0.05


def sides(lf=5.0, rf=5.0, lr=5.0, rr=5.0):
  return {"lf": lf, "rf": rf, "lr": lr, "rr": rr}


def test_decode_roundtrip():
  assert decode(enc([123, 500, 0, 511, 77])) == [123, 500, 0, 511, 77]


def test_sides_mapping_and_stale():
  s = UltrasonicSides()
  t = feed(s, [500, 180, 500, 500, 210], [500, 230, 500, 140, 500])
  d = s.sides(t)
  assert d == {"lf": 1.8, "rf": 2.1, "lr": 1.4, "rr": 2.3}
  assert s.sides(t + 0.6) is None


def test_single_spike_ignored():
  s = UltrasonicSides()
  t = feed(s, [500] * 5, [500] * 5, n=4)
  s.update(frames([60, 500, 500, 500, 500], [500] * 5), t + 0.05)
  assert s.sides(t + 0.05)["lf"] == 5.0
  s.update(frames([60, 500, 500, 500, 500], [500] * 5), t + 0.1)
  assert s.sides(t + 0.1)["lf"] == 0.6


def test_other_bus_ignored():
  s = UltrasonicSides()
  s.update([(0, [(USS_FRONT, enc([50] * 5), 1)])], 0.0)
  assert s.sides(0.0) is None


def test_blindspot():
  assert blindspot(sides(lr=2.0), 25.0) == (True, False)
  assert blindspot(sides(rf=2.4), 25.0) == (False, True)
  assert blindspot(sides(lr=2.6, rf=2.6), 25.0) == (False, False)
  assert blindspot(sides(lr=1.0), 10.0) == (False, False)
  assert blindspot(None, 25.0) == (False, False)


def run(la, n, s, v=30.0, lg=None, rg=None, active=True):
  off = 0.0
  for _ in range(n):
    off = la.update(active, s, v, lg, rg, DT)
  return off


def test_car_close_left_moves_right():
  la = LeanAway()
  assert run(la, 149, sides(lf=1.0)) == 0.0    # must be beside us 1.5 s first
  off = run(la, 61, sides(lf=1.0))
  assert 0.04 < off < 0.06                     # 8 cm/s band at 1.0 m
  off = run(la, 300, sides(lf=1.0))
  assert abs(off - 0.15) < 1e-3


def test_car_close_right_moves_left():
  la = LeanAway()
  assert run(la, 500, sides(rf=0.8)) < -0.24


def test_rear_right_never_pushes():
  la = LeanAway()
  assert run(la, 300, sides(rr=0.8)) == 0.0


def test_far_or_brief_car_ignored():
  la = LeanAway()
  assert run(la, 240, sides(lf=1.6)) == 0.0     # v2: nothing beyond 1.4 m before 2.5 s
  la = LeanAway()
  run(la, 120, sides(lf=0.8))                    # 1.2 s overtaking car
  assert run(la, 100, sides()) == 0.0


def test_barrier_matched_to_road_edge_is_gentle():
  la = LeanAway()
  assert abs(run(la, 1000, sides(lf=1.0, lr=1.0), lg=1.1) - 0.12) < 1e-3
  la = LeanAway()
  assert run(la, 1000, sides(lf=1.6, lr=1.6), lg=1.5) < 0.03


def test_both_sides_cancel_and_no_room():
  la = LeanAway()
  assert abs(run(la, 300, sides(lf=1.2, rf=1.2))) < 1e-6
  la = LeanAway()
  assert abs(run(la, 300, sides(lf=1.0, rr=1.3))) < 1e-6      # no room on the right


def test_hold_then_slow_return():
  la = LeanAway()
  run(la, 500, sides(lf=1.0))
  off = run(la, 290, sides())
  assert abs(off - 0.15) < 2e-3                # held for 3 s
  off = run(la, 300, sides())
  assert 0.05 < off < 0.08                     # back at 3 cm/s


def test_inactive_and_slow_release():
  la = LeanAway()
  run(la, 500, sides(lf=1.0))
  assert run(la, 100, sides(lf=1.0), active=False) < 0.13
  la = LeanAway()
  assert run(la, 300, sides(lf=0.8), v=12.0) == 0.0


def test_closing_fast_uses_quicker_rate():
  from openpilot.selfdrive.controls.lib.uss_pnw import _rate_for
  assert _rate_for(1.0, 0.5) > _rate_for(1.0, 0.0)


def test_lean_steer_reaches_offset_against_model_pull():
  """Kinematic car; the model steers back to its line by pure pursuit, the lean loop must win."""
  ls = LeanSteer()
  v, look = 30.0, 30.0
  disp = psi = 0.0
  hist = []
  for k in range(1500):
    offset = 0.0 if k < 200 else 0.25
    y_err = -(disp + psi * look)
    k_model = 2.0 * y_err / look ** 2
    b = ls.update(offset, v, -1.75 - disp, 1.75 - disp, True, DT)
    psi += v * (k_model + b) * DT
    disp += v * psi * DT
    hist.append(disp)
    assert abs(b) * v ** 2 <= LeanSteer.A_MAX + 1e-9
  assert abs(hist[-1] - 0.25) < 0.03
  assert max(hist) < 0.25 * 1.3
  assert abs(hist[199]) < 1e-9


def test_lean_steer_idle_and_bad_lines():
  ls = LeanSteer()
  for _ in range(300):
    assert ls.update(0.0, 30.0, -1.70, 1.80, True, DT) == 0.0
  for _ in range(300):
    b = ls.update(0.2, 30.0, None, None, False, DT)
  assert b == 0.0 and math.isfinite(b)


def cb_run(n, **kw):
  cb = CurveBias()
  args = dict(active=True, v_ego=22.0, curv_ahead=2.0 / 22.0 ** 2, road_context="", right_room=5.0)
  args.update(kw)
  off = 0.0
  for _ in range(n):
    off = cb.update(args["active"], args["v_ego"], args["curv_ahead"], args["road_context"], args["right_room"], DT)
  return off


def test_curve_bias_left_curves_right_right_curves_left():
  L = -2.0 / 22.0 ** 2                                          # 2 m/s^2 left curve
  assert abs(cb_run(400, curv_ahead=L) - 0.20) < 1e-6           # left curve -> 20 cm right
  assert 0.09 < cb_run(100, curv_ahead=L) < 0.11                # at 10 cm/s
  assert abs(cb_run(400) + 0.15) < 1e-6                         # right curve -> 15 cm left
  assert abs(cb_run(400, curv_ahead=-1.5 / 22.0 ** 2) - 0.10) < 1e-6
  assert cb_run(400, curv_ahead=-0.9 / 22.0 ** 2) == 0.0        # gentle curves: nothing
  assert cb_run(400, curv_ahead=L, right_room=1.3) == 0.0       # no room on the right


def test_curve_bias_off_on_freeway_unknown_fast_blocked_or_inactive():
  assert cb_run(300, road_context="freeway") == 0.0
  assert cb_run(300, v_ego=30.0, curv_ahead=2.0 / 900) == 0.0   # 108 km/h
  assert cb_run(300, v_ego=28.5, curv_ahead=-2.0 / 28.5 ** 2) > 0.19   # 103 km/h on a country road
  assert cb_run(300, v_ego=30.0, curv_ahead=-2.0 / 900, road_context="city") == 0.0
  assert cb_run(300, curv_ahead=-2.0 / 22.0 ** 2, road_context="unknown") > 0.19
  assert cb_run(300, curv_ahead=-2.0 / 22.0 ** 2, right_room=1.3) == 0.0
  assert cb_run(300, active=False) == 0.0


def test_truck_alongside_gets_a_small_slow_lean():
  la = LeanAway()
  assert run(la, 249, sides(rf=2.0)) == 0.0     # not before 2.5 s
  off = run(la, 600, sides(rf=2.0))
  assert abs(off + 0.12) < 1e-3                 # 12 cm away from a truck at 2.0 m
  la = LeanAway()
  assert abs(run(la, 900, sides(lf=2.2)) - 0.06) < 1e-3
  la = LeanAway()
  assert run(la, 900, sides(lf=2.5)) == 0.0


def test_curve_bias_follows_the_map_road_type():
  L = -2.0 / 22.0 ** 2
  assert cb_run(400, curv_ahead=L, road_context="two_way") > 0.19
  assert cb_run(400, curv_ahead=L, road_context="freeway") == 0.0          # one-way carriageway / motorway
  assert cb_run(400, v_ego=30.0, curv_ahead=-2.0 / 900, road_context="two_way") > 0.19   # 108 km/h on a B-road
  assert cb_run(400, v_ego=30.0, curv_ahead=-2.0 / 900, road_context="") == 0.0         # no map: below 105 only
