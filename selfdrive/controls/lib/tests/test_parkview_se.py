"""parkview-se: the twelve sensors, the line around the car, the memory along the doors, and when the view shows."""
import math
from types import SimpleNamespace

import pytest

from openpilot.selfdrive.controls.lib.parkview_se import (HALF_L, HALF_W, NOTHING_M, SENSORS, ParkMap, ParkSensors,
                                                          ParkViewState, spot)
from openpilot.selfdrive.controls.lib.uss_pnw import USS_FRONT, USS_REAR

FREE = [NOTHING_M] * 12


class FakeUss:
  def __init__(self, front, rear, t_front=10.0, t_rear=10.0):
    self.v = {USS_FRONT: front, USS_REAR: rear}
    self.t_addr = {USS_FRONT: t_front, USS_REAR: t_rear}
    self.no_reading = {(a, i): False for a in self.v for i in range(6)}

  def _robust(self, addr, i):
    return self.v[addr][i]


def track(i, d, y):
  return SimpleNamespace(trackId=i, dRel=d, yRel=y)


def test_all_twelve_in_order_and_nothing_is_capped():
  out = ParkSensors().step(FakeUss([1, 2, 3, 4, 9, .01], [.5, .6, .7, .8, .9, 1.1]), None, 1.0, 10.0)
  assert out["d"] == [1, 2, 3, 4, 5.0, .01, .5, .6, .7, .8, .9, 1.1]


def test_silent_bumper_is_unknown_not_free():
  out = ParkSensors().step(FakeUss([1] * 6, [1] * 6, t_rear=5.0), None, 1.0, 10.0)
  assert out["d"] == [1] * 6 + [None] * 6


def test_blocked_sensor_is_unknown_too():
  u = FakeUss([1] * 6, [1] * 6)
  u.no_reading[(USS_REAR, 5)] = True
  assert ParkSensors().step(u, None, 1.0, 10.0)["d"] == [1] * 11 + [None]


def test_only_at_low_speed_and_ten_times_a_second():
  p, u = ParkSensors(), FakeUss([1] * 6, [1] * 6)
  assert p.step(u, None, 6.0, 10.0) is None
  assert p.step(u, None, 1.0, 10.0) is not None
  assert p.step(u, None, 1.0, 10.05) is None


def test_radar_ghost_needs_age_and_survives_ticks_without_radar():
  p, u = ParkSensors(), FakeUss([1] * 6, [1] * 6)
  assert p.step(u, [track(7, 2.0, .5)], 1.0, 10.0)["r"] == []
  for k in range(1, 9):
    p.step(u, [track(7, 2.0, .5), track(8, 30.0, 0)], 1.0, 10.0 + k * .05)
  assert p.step(u, None, 1.0, 10.55)["r"] == [[2.0, .5]]
  assert p.step(u, None, 1.0, 10.95)["r"] == []


def inside(p):
  """Within the drawn body, whose corners are rounded (radius 0.6 x half the width), less 5 cm."""
  r = .6 * HALF_W
  dx, dy = max(abs(p[0]) - (HALF_W - r), 0), max(abs(p[1]) - (HALF_L - r), 0)
  return math.hypot(dx, dy) < r - .05


@pytest.mark.parametrize("d", [0.1, 0.5, 2.0, 4.9])
def test_line_goes_all_the_way_round_and_never_through_the_car(d):
  m = ParkMap()
  m.update([d] * 12, 0.0, True, 0.0, 1.0)
  lines = m.line()
  pts = [p for seg, _, _ in lines for p in seg]
  assert not any(inside(p) for p in pts)
  angles = {int(math.degrees(math.atan2(*p)) % 360 // 30) for p in pts}
  assert len(angles) == 12
  assert any(not measured for _, _, measured in lines)      # the doors are an estimate, and marked so


def test_no_line_between_different_things_or_where_nothing_is_seen():
  m = ParkMap()
  m.update([.5, 3.0] + FREE[2:], 0.0, True, 0.0, 1.0)
  assert m.line() == []


def test_back_is_drawn_within_the_screen():
  m = ParkMap()
  m.update([4.0] * 12, 0.0, True, 0.0, 1.0)
  assert min(p[1] for seg, _, _ in m.line(back_max=2.4) for p in seg) >= -HALF_L - 2.4 - .01


def drive(m, dists, metres, reverse, steer=0.0, t0=1.0):
  t = t0
  for _ in range(int(metres / .1) + 1):
    m.update(dists, 1.0, reverse, steer, t)
    t += .1
  return t


def test_post_seen_by_the_rear_corner_is_remembered_along_the_door_when_reversing():
  m = ParkMap()
  near = list(FREE)
  near[6] = .4                                               # rear right corner
  t = drive(m, near, .3, True)
  drive(m, FREE, 2.0, True, t0=t)
  right = [m.dist[k] for k in range(6, 10)]
  assert min(d for d in right if d is not None) == pytest.approx(.4, abs=.12)
  assert all(m.dist[k] is None for k in range(16, 20))       # nothing invented on the left


def test_memory_is_forgotten_after_a_while():
  m = ParkMap()
  near = list(FREE)
  near[6] = .4
  t = drive(m, near, .3, True)
  t = drive(m, FREE, 2.0, True, t0=t)
  m.update(FREE, 0.0, True, 0.0, t + 61)
  assert m.mem == []


def test_remembered_spot_goes_when_a_sensor_sees_past_it():
  m = ParkMap()
  near = list(FREE)
  near[11] = 1.0
  m.update(near, 0.0, True, 0.0, 1.0)
  assert m.mem
  m.update(FREE, 0.0, True, 0.0, 1.1)
  assert m.mem == []


def test_turning_left_backwards_swings_the_front_out_to_the_right():
  m = ParkMap()
  m.mem = [[2.0, 2.0, 0.0, 0.0]]
  m.move(-1.0, 300.0)
  assert m.mem[0][0] < 2.0 and m.mem[0][1] > 2.0             # comes closer on the right, and further ahead


def test_spot_directions():
  assert spot((0, 0, 90.0), 1.0) == pytest.approx((1.0, 0.0))
  assert SENSORS[0][0] < 0 < SENSORS[5][0] and SENSORS[6][0] > 0 > SENSORS[11][0]


# --- when it shows
NEAR = [.6] + FREE[1:]
MID = [1.3] + FREE[1:]


def st(s, gear="drive", v=1.5, steer=0.0, d=NEAR, busy=False, motorway=False, t=0.0):
  return s.update(gear, v, steer, d, busy, motorway, t)


def test_reverse_always_even_with_nothing_near():
  assert st(ParkViewState(), "reverse", 0.0, d=FREE, busy=True, motorway=True)


def test_stays_when_shifting_to_drive_and_leaves_above_10():
  s = ParkViewState()
  st(s, "reverse")
  assert st(s, v=2.5, t=1.0)
  assert not st(s, v=3.0, t=2.0)


@pytest.mark.parametrize("kw,shown", [
  ({}, True), ({"v": 2.5}, False), ({"v": 0.0}, False), ({"d": FREE}, False), ({"d": MID}, False),
  ({"d": MID, "steer": -200.0}, True), ({"busy": True}, False), ({"motorway": True}, False), ({"gear": "park"}, False)])
def test_slow_forward(kw, shown):
  assert st(ParkViewState(), **kw) is shown


def test_goes_away_when_clear_for_five_seconds():
  s = ParkViewState()
  st(s)
  assert st(s, d=FREE, t=4.9)
  assert not st(s, d=FREE, t=5.1)


def test_tap_forward_lasts_until_reverse_or_a_drive():
  s = ParkViewState()
  st(s)
  s.dismiss("drive")
  assert not st(s, t=1.0)
  assert st(s, "reverse", t=2.0)
  s.dismiss("reverse")
  assert not st(s, "reverse", t=3.0)
  assert not st(s, t=4.0)
  st(s, v=5.0, t=5.0)
  assert st(s, t=6.0)


def test_tap_in_reverse_then_reverse_again():
  s = ParkViewState()
  st(s, "reverse")
  s.dismiss("reverse")
  st(s, d=FREE)
  assert not st(s, "reverse")
  st(s, "park")
  assert st(s, "reverse")
