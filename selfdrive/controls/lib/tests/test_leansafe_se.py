"""leansafe-se: the ultrasonic lean lets go for a car on the side it leans to, keeps its margin to the lane line from
where the car really sits, and never leans left where there may be oncoming traffic."""
import random

import pytest

from openpilot.selfdrive.controls.lib.uss_pnw import (CAR_HALF_WIDTH, LEAN_MAX, LETGO_D, LINE_MARGIN, LeanAway, LeanSteer,
                                                       OneLineShadow)

DT = 0.01
FREE = {"lf": 5.0, "lr": 5.0, "rf": 5.0, "rr": 5.0}


def sides(**k):
  return {**FREE, **k}


def run(la, n, s, v=28.0, active=True, **k):
  o = la.offset
  for _ in range(n):
    o = la.update(active, s, v, None, None, DT, **k)
  return o


def leaned(right=True):
  la = LeanAway()
  o = run(la, 1000, sides(lf=0.7, lr=0.8) if right else sides(rf=0.7))
  assert abs(o - (LEAN_MAX if right else -LEAN_MAX)) < 2e-3
  return la


@pytest.mark.parametrize("car", [{"rf": 1.0}, {"rr": 1.0}, {"rf": 1.0, "rr": 1.0}, {"rr": 0.6}])
def test_car_turns_up_on_the_right(car):
  la = leaned()
  assert run(la, 50, sides(lf=0.7, lr=0.8, **car)) < 0.16     # already letting go after 0.5 s
  assert abs(run(la, 90, sides(lf=0.7, lr=0.8, **car))) < 2e-3  # gone after 1.4 s


def test_car_turns_up_on_the_left_while_leaning_left():
  la = leaned(right=False)
  assert abs(run(la, 140, sides(rf=0.7, lf=1.0))) < 2e-3


def test_half_room_keeps_half():
  la = leaned()
  o = run(la, 200, sides(lf=0.7, lr=0.8, rf=1.125))
  assert abs(o - LEAN_MAX / 2) < 0.01


def test_waits_before_leaning_that_way_again():
  la = leaned()
  run(la, 200, sides(lf=0.7, lr=0.8, rf=1.0))
  assert abs(run(la, 490, sides(lf=0.7, lr=0.8))) < 2e-3
  assert run(la, 400, sides(lf=0.7, lr=0.8)) > 0.24


def test_flicker_on_the_right_does_not_make_it_weave():
  la = leaned()
  prev, turns, d0 = la.offset, 0, 0
  for k in range(3000):
    o = la.update(True, sides(lf=0.7, lr=0.8, rr=1.0 if (k // 50) % 2 else 5.0), 28.0, None, None, DT)
    d = (o > prev + 1e-6) - (o < prev - 1e-6)
    if d and d != d0:
      turns, d0 = turns + 1, d
    prev = o
  assert turns <= 1 and abs(prev) < 2e-3


def test_half_near_car_flickering_does_not_pump():
  la = leaned()
  run(la, 200, sides(lf=0.7, lr=0.8, rr=1.5))
  got = []
  for k in range(2000):
    got.append(la.update(True, sides(lf=0.7, lr=0.8, rr=1.5 if (k // 50) % 2 else 5.0), 28.0, None, None, DT))
  assert max(got) - min(got) < 2e-3


@pytest.mark.parametrize("gap,room", [(50, 0.9), (150, 1.1), (440, 1.0)] + [(g, r) for g in (50, 350, 750, 1500) for r in (1.25, 1.5, 1.8)])
def test_cars_passing_one_by_one_do_not_pump(gap, room):
  la = leaned()
  got = []
  for k in range(6000):
    rr = room if k % (gap + 50) < 50 else 5.0
    o = la.update(True, sides(lf=0.7, lr=0.8, rr=rr), 28.0, None, None, DT)
    if k > 600:
      got.append(o)
  assert max(got) - min(got) < 5e-3


def test_missing_sensor_counts_as_occupied():
  la = leaned()
  s = sides(lf=0.7, lr=0.8)
  del s["rr"]
  for _ in range(300):
    o = la.update(False, s, 28.0, None, None, DT)
  assert abs(o) < 2e-3


@pytest.mark.parametrize("v", [5.0, 13.0, 28.0])
def test_lets_go_at_any_speed(v):
  la = leaned()
  assert abs(run(la, 140, sides(lf=0.7, rf=1.0), v=v)) < 2e-3
  la = leaned(right=False)
  assert abs(run(la, 140, sides(rf=0.7, lf=1.0), v=v)) < 2e-3
  la = leaned(right=False)
  assert abs(run(la, 140, sides(rf=0.7), v=v, allow_left=False)) < 2e-3


def test_free_road_unchanged():
  la = leaned()
  assert abs(run(la, 290, FREE) - LEAN_MAX) < 2e-3             # the 3 s hold is still there
  assert 0.15 < run(la, 400, FREE) < LEAN_MAX                  # and the soft way back


def test_no_left_lean_without_one_way():
  la = LeanAway()
  assert run(la, 1000, sides(rf=0.7), allow_left=False) == 0.0
  assert run(LeanAway(), 1000, sides(lf=0.7, lr=0.8), allow_left=False) > 0.24     # right is fine
  la = leaned(right=False)                                    # one-way ends while leaning left
  assert abs(run(la, 140, sides(rf=0.7), allow_left=False)) < 2e-3


def test_sensors_lost():
  la = leaned()
  assert abs(run(la, 260, None)) < 2e-3


def test_random_never_moves_toward_a_car():
  rnd = random.Random(1)
  for _ in range(60):
    la, near, prev = LeanAway(), {1: 0, -1: 0}, 0.0
    s, left = dict(FREE), rnd.random() < 0.5
    for k in range(4000):
      if k % 40 == 0:
        for key in FREE:
          if rnd.random() < 0.15:
            s[key] = rnd.choice([5.0, 5.0, rnd.uniform(0.4, 2.6)])
      cur = None if rnd.random() < 0.002 else s
      o = la.update(True, cur, 28.0, None, None, DT, allow_left=left)
      assert abs(o) <= LEAN_MAX + 1e-6 and abs(o - prev) <= 0.2 * DT + 1e-9
      if not left:
        assert o >= -1e-9
      for sd, room in ((1, min(s["rf"], s["rr"])), (-1, min(s["lf"], s["lr"]))):
        near[sd] = near[sd] + 1 if cur is not None and room < LETGO_D[0] else 0
        if near[sd]:
          assert sd * o <= max(0.0, sd * prev) + 1e-9          # never further toward it
        if near[sd] > 140:
          assert sd * o < 2e-3                                 # and gone after 1.4 s
      prev = o


@pytest.mark.parametrize("width", [2.8, 3.0, 3.3, 3.6, 4.0])
@pytest.mark.parametrize("sits", [-0.6, -0.4, -0.2, 0.0, 0.2, 0.4, 0.6])
def test_margin_from_where_the_car_sits(width, sits):
  ls = LeanSteer()
  for _ in range(300):
    ls.update(0.0, 28.0, -width / 2 - sits, width / 2 - sits, True, DT)
  l, r = ls.limits(width)
  half = width / 2 - CAR_HALF_WIDTH
  assert 0.0 <= l <= max(0.0, half - LINE_MARGIN) + 1e-9 and 0.0 <= r <= max(0.0, half - LINE_MARGIN) + 1e-9
  if r > 0:
    assert half - sits - r >= LINE_MARGIN - 1e-3
  if l > 0:
    assert half + sits - l >= LINE_MARGIN - 1e-3


def test_margin_uses_the_new_lane_at_once():
  ls = LeanSteer()
  for _ in range(6000):
    ls.update(0.0, 28.0, -1.65, 1.65, True, DT)
  for _ in range(300):                                        # new lane, 0.3 m to the right in it
    ls.update(0.0, 28.0, -1.95, 1.35, True, DT)
  assert ls.limits(3.3)[1] < 0.16


@pytest.mark.parametrize("sits", [0.0, 0.2, 0.4])
def test_closed_loop_keeps_the_margin(sits):
  """Point car that the driving model pulls back to its own place (tau 3 s), lean steered by LeanSteer."""
  la, ls, v, w = LeanAway(), LeanSteer(), 28.0, 3.3
  y, vy, worst = sits, 0.0, 9.0
  for k in range(6000):
    off = la.update(True, sides(lf=0.7, lr=0.8) if k > 1500 else FREE, v, None, None, DT)
    l, r = ls.limits(w)
    b = ls.update(max(-l, min(r, off)), v, -w / 2 - y, w / 2 - y, True, DT)
    vy += (b * v * v - 0.6 * (y - sits) - 1.4 * vy) * DT
    y += vy * DT
    worst = min(worst, w / 2 - CAR_HALF_WIDTH - y)
  start = w / 2 - CAR_HALF_WIDTH - sits
  assert worst > min(start, LINE_MARGIN) - 0.06               # the PI loop overshoots by up to ~5 cm in this simple model


def test_narrower_lane_after_a_lane_change():
  ls = LeanSteer()
  for _ in range(3000):
    ls.update(0.0, 28.0, -1.8, 1.8, True, DT)
  for _ in range(200):                                        # lane change: not steering the lean
    ls.update(0.0, 28.0, None, None, False, DT)
  ls.update(0.0, 28.0, -1.4, 1.4, True, DT)
  assert ls.limits(2.8)[1] <= 1.4 - CAR_HALF_WIDTH - LINE_MARGIN + 1e-9


def test_clearly_narrower_counts_at_once():
  ls = LeanSteer()
  for _ in range(300):
    ls.update(0.0, 28.0, -1.8, 1.8, True, DT)
  ls.update(0.25, 28.0, -1.4, 1.4, True, DT)
  assert ls.limits(2.8)[1] <= 0.17 + 1e-9


def test_lines_coming_and_going_keep_the_limit_still():
  ls = LeanSteer()
  for _ in range(300):
    ls.update(0.0, 28.0, -1.75, 1.55, True, DT)
  got = []
  for k in range(1000):
    ok = (k // 80) % 2 == 0
    ls.update(0.15, 28.0, -1.8 if ok else -2.6, 1.5, ok, DT)
    got.append(ls.limits(3.3 if ok else 4.1)[1])
  assert max(got) - min(got) < 0.01


def test_noisy_lines_do_not_shake_the_limit():
  rnd, ls, got = random.Random(2), LeanSteer(), []
  for k in range(1000):
    n = rnd.uniform(-0.1, 0.1) if k % 5 == 0 else 0.0
    off = 0.0 if k < 400 else 0.2
    ls.update(off, 28.0, -1.75 - n, 1.55 + n, True, DT)
    if k > 400:
      got.append(ls.limits(3.3 + 2 * n)[1])
  assert max(got) - min(got) < 0.04
  for _ in range(200):                                        # a lane that really narrows is followed
    ls.update(0.2, 28.0, -1.5, 1.3, True, DT)
  assert ls.limits(2.8)[1] < 0.12


def test_one_line_shadow():
  s = OneLineShadow()
  assert s.update(0.2, -1.6, 0.9, 1.7, 0.95, True) is None
  assert s.update(0.0, -1.6, 0.4, 1.7, 0.95, False) is None
  r = s.update(0.2, -1.6, 0.4, 1.4, 0.95, False)
  assert r == {"side": "r", "p": 0.95, "room": 0.42, "w": 3.3, "jumps": 0}
  assert s.update(0.2, -1.6, 0.4, 1.0, 0.95, False)["jumps"] == 1
  assert s.update(0.2, -1.6, 0.4, 1.0, 0.5, False) is None
