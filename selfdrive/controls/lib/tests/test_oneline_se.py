"""oneline-se: the ultrasonic lean steered by the far lane line alone, next to barriers where the near line is too faint."""
import math
import random

import pytest

from openpilot.selfdrive.controls.lib.uss_pnw import CAR_HALF_WIDTH, LINE_MARGIN, LeanAway, LeanSteer, OneLineSteer

DT, V, W = 0.01, 28.0, 3.3
FREE = {"lf": 5.0, "lr": 5.0, "rf": 5.0, "rr": 5.0}


class Road:
  """Point car the driving model pulls back to `sits`; same wiring as controlsd. side 1: barrier on the left."""

  def __init__(self, sits=0.0, side=1, noise=0.0, seed=1):
    self.la, self.ls, self.one = LeanAway(), LeanSteer(), OneLineSteer()
    self.y, self.vy, self.sits, self.side, self.noise, self.rnd = sits, 0.0, sits, side, noise, random.Random(seed)
    self.k, self.n, self.off, self.a, self.tot = 0, 0.0, 0.0, 0.0, 0.0

  def step(self, near_p=0.4, far_p=0.95, barrier=0.75, far_shift=0.0, pressed=False, change=False, driver=0.0, other=5.0,
           sits=None):
    sd, on = self.side, barrier is not None
    if self.k % 5 == 0:
      self.n = self.rnd.gauss(0.0, self.noise) if self.noise else 0.0
    self.k += 1
    x = sd * self.y                                             # toward the far line
    near = min(5.0, barrier + x) if on else 5.0
    s = dict(FREE)
    s.update({"lf": near, "lr": near, "rf": other, "rr": other} if sd == 1 else {"rf": near, "rr": near, "lf": other, "lr": other})
    self.off = self.la.update(not change, s, V, None, None, DT)
    far, nr = W / 2 - x + far_shift + self.n, W / 2 + x + self.n
    left, right = (-nr, far) if sd == 1 else (-far, nr)
    pl, pr = (near_p, far_p) if sd == 1 else (far_p, near_p)
    lim_l, lim_r = self.ls.limits(right - left)
    if self.one.active:
      ol, o_r = self.one.limit(-1), self.one.limit(1)
      lim_l, lim_r = lim_l if ol is None else ol, lim_r if o_r is None else o_r
    off = max(-lim_l, min(lim_r, self.off))
    ok, steer = min(pl, pr) > 0.5, not pressed and not change
    kl = None if change else (left, pl)
    kr = None if change else (right, pr)
    b = self.one.update(off, abs(self.la.offset) >= 0.02, steer, V, kl, kr, ok and steer, self.ls.rel, near, DT)
    b2 = self.ls.update(off if steer else 0.0, V, left if ok else None, right if ok else None, ok and steer and not self.one.active, DT)
    self.tot, self.a = b + b2, b * V * V
    base = self.sits if sits is None else sits
    self.vy += (self.tot * V * V - 0.6 * (self.y - base) - 1.4 * self.vy + driver) * DT
    self.y += self.vy * DT
    return sd * self.y

  def run(self, n, **k):
    return [self.step(**k) for _ in range(n)]

  def room(self):
    return W / 2 - CAR_HALF_WIDTH - self.side * self.y


@pytest.mark.parametrize("side", [1, -1])
def test_moves_away_from_the_barrier(side):
  r = Road(side=side)
  r.run(500, barrier=None)
  assert not r.one.active and abs(r.y) < 1e-6
  got = r.run(1500)
  assert r.one.active and 0.17 < got[-1] < 0.30
  back = r.run(2500, barrier=None)
  assert not r.one.active and abs(back[-1]) < 0.03


def test_did_nothing_before():
  r = Road()
  r.one.update = lambda *a: 0.0                                 # LeanSteer alone, as before
  r.run(500, barrier=None)
  assert abs(r.run(1500)[-1]) < 0.01


@pytest.mark.parametrize("side", [1, -1])
@pytest.mark.parametrize("sits", [0.0, 0.2, 0.3, 0.4, 0.5])
def test_margin_to_the_far_line(sits, side):
  r = Road(sits=side * sits, side=side, noise=0.02)
  r.run(500, barrier=None)
  start, worst = r.room(), 9.0
  for _ in range(3000):
    r.step()
    worst = min(worst, r.room())
  assert worst > min(start, LINE_MARGIN) - 0.06


def test_never_pushes_toward_the_barrier():
  for seed in range(30):
    rnd = random.Random(seed)
    r = Road(sits=rnd.uniform(-0.3, 0.3), side=rnd.choice([1, -1]), noise=rnd.uniform(0, 0.08), seed=seed)
    r.run(300, barrier=None)
    prev, k = 0.0, {}
    for i in range(4000):
      if i % 60 == 0:
        k = {"near_p": rnd.choice([0.3, 0.45, 0.55, 0.9]), "far_p": rnd.choice([0.95, 0.95, 0.95, 0.65, 0.4]),
             "barrier": rnd.choice([0.6, 0.75, 0.9, 1.1]), "far_shift": rnd.choice([0, 0, 0, 0, 0.4, -0.4, 0.1]),
             "pressed": rnd.random() < 0.15, "change": rnd.random() < 0.04, "driver": rnd.choice([0, 0, 0, 0.3, -0.3]),
             "other": rnd.choice([5.0, 5.0, 5.0, 1.1])}
      r.step(**k)
      assert math.isfinite(r.a) and r.side * r.a > -1e-9          # only ever away from it
      assert abs(r.a) <= OneLineSteer.A_MAX + 1e-6 and abs(r.a - prev) <= OneLineSteer.JERK * DT + 1e-9
      prev = r.a


@pytest.mark.parametrize("shift", [0.4, -0.4, 1.0])
def test_line_jumps_yellow_to_white(shift):
  r = Road()
  r.run(500, barrier=None)
  r.run(1000)
  r.step(far_shift=shift)
  assert not r.one.active and r.one.why == "jump"
  before = r.a
  r.run(60, far_shift=shift)
  assert r.a <= max(0.0, before - 0.3) + 1e-6                     # let go, softly


def test_line_leaves_at_an_exit():
  r = Road()
  r.run(500, barrier=None)
  r.run(1000)
  y0, top = r.y, 0.0
  for i in range(1500):
    r.step(far_shift=min(3.0, i * DT * 0.4))
    top = max(top, r.y)
  assert top < y0 + 0.12                                         # does not follow it out


def test_car_drifts_at_the_barrier_keeps_pushing():
  r = Road(noise=0.01)
  r.run(500, barrier=None)
  r.run(600)
  for _ in range(800):                                           # the driving model wants 0.35 m nearer the barrier
    r.step(sits=-0.35)
  assert r.one.active and r.a > 0.1 and r.y > -0.15


def test_lane_narrows():
  r = Road(noise=0.01)
  r.run(500, barrier=None)
  r.run(1000)
  for i in range(1500):
    r.step(far_shift=-min(0.25, i * DT * 0.1))
  assert r.side * r.y < 0.17                                      # gives back what the line takes


def test_line_fades():
  r = Road()
  r.run(500, barrier=None)
  r.run(1000)
  r.run(70, far_p=0.3)
  assert not r.one.active
  r.run(150, far_p=0.3)
  assert abs(r.a) < 1e-6


def test_starts_only_from_a_steady_line():
  r = Road()
  for i in range(900):
    r.step(far_p=0.5 if (i // 50) % 2 else 0.95)
    assert not r.one.active


def test_lane_change_starts_over():
  r = Road()
  r.run(500, barrier=None)
  r.run(1000)
  r.run(30, change=True)
  assert not r.one.active and r.one.start[1] is None and r.one.start[-1] is None


def test_driver_steers_then_lets_go():
  r = Road()
  r.run(500, barrier=None)
  r.run(1000)
  r.run(300, pressed=True, driver=0.25)
  assert not r.one.active and abs(r.a) < 1e-6
  y = r.y
  after = r.run(1500)
  assert r.one.active and min(after) > 0.05 and max(after) < y + 0.05    # never back past where it sat, none further out


def test_near_line_coming_and_going_does_not_jerk():
  r = Road(noise=0.02)
  r.run(800, barrier=None, near_p=0.9)
  prev, ys = 0.0, []
  for i in range(4000):
    r.step(near_p=0.45 if (i // 90) % 2 else 0.55)
    assert abs(r.tot - prev) * V * V < 0.013
    prev = r.tot
    ys.append(r.y)
  assert max(ys[1500:]) - min(ys[1500:]) < 0.08 and min(ys[1500:]) > 0.13


def test_car_on_the_far_side_lets_go():
  r = Road()
  r.run(500, barrier=None)
  r.run(1000)
  r.run(250, other=0.95)
  assert not r.one.active and r.la.offset == 0.0
  assert abs(r.run(400, other=0.95)[-1]) < 0.06


def test_both_lines_sure_leaves_it_to_leansteer():
  r = Road()
  r.run(500, barrier=None, near_p=0.95)
  for _ in range(1500):
    r.step(near_p=0.95)
    assert not r.one.active and r.a == 0.0
  assert r.y > 0.17


def test_not_for_other_leans_or_bad_numbers():
  o = OneLineSteer()
  for _ in range(500):
    o.update(0.0, False, True, V, (-1.65, 0.4), (1.65, 0.95), False, None, 0.7, DT)
  for _ in range(300):
    assert o.update(0.2, False, True, V, (-1.65, 0.4), (1.65, 0.95), False, None, 0.7, DT) == 0.0    # Rettungsgasse / curves
  for y in (None, float("nan"), float("inf")):
    assert math.isfinite(o.update(0.2, True, True, V, (-1.65, 0.4), (y, 0.95), False, None, 0.7, DT))
  assert math.isfinite(o.update(0.2, True, True, V, (-1.65, 0.4), (1.65, float("nan")), False, None, 0.7, DT))
