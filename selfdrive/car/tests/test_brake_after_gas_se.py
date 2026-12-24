"""gasbrake-se. Builder has the same ramp as TeslaCANRaven.create_longitudinal_command in opendbc."""
import types

import pytest

from openpilot.selfdrive.car.brake_after_gas_se import OPEN, STEP, attach, opened

RAMP = 4.9 * 0.002


class Builder:
  def __init__(self):
    self.CCP = types.SimpleNamespace(JERK_LIMIT_MIN=-4.9, JERK_LIMIT_MAX=4.9, JERK_RAMP_RATE=RAMP)
    self.jerk_lower, self.jerk_upper = -4.9, 4.9

  def create_longitudinal_command(self, acc_state, accel, counter, v_ego, active, gas_pressed):
    if gas_pressed:
      self.jerk_upper = self.jerk_lower = 0.0
    else:
      self.jerk_lower = max(self.jerk_lower - RAMP, -4.9)
      self.jerk_upper = min(self.jerk_upper + RAMP, 4.9)
    return self.jerk_lower, self.jerk_upper, accel, acc_state, counter, v_ego, active


def pair():
  new, old = Builder(), Builder()
  assert attach(types.SimpleNamespace(tesla_can=new)) is not None
  return new, old


def send(can, accel, gas=False, active=True):
  return can.create_longitudinal_command(4, accel, 0, 25.0, active, gas)


def after_gas():
  new, old = pair()
  for _ in range(5):
    assert send(new, -2.0, gas=True) == send(old, -2.0, gas=True)     # the driver's gas always wins
  return new, old


@pytest.mark.parametrize("accel", [2.0, 0.0, -0.3, -0.5, float("nan")])
def test_light_braking_and_gas_are_sent_as_before(accel):
  new, old = after_gas()
  for _ in range(600):
    assert send(new, accel)[:2] == send(old, accel)[:2]


def test_real_braking_opens_the_limit_at_once_but_in_steps():
  new, old = after_gas()
  lims = [-send(new, -3.5)[0] for _ in range(12)]
  assert max(b - a for a, b in zip([0.0] + lims, lims, strict=False)) <= STEP + 2 * RAMP
  assert lims[-1] == pytest.approx(4.9)
  assert -send(new, -1.0)[0] == pytest.approx(OPEN[1])


def test_gas_side_is_untouched_and_the_old_ramp_goes_on_underneath():
  new, old = after_gas()
  for i in range(700):
    accel = -2.0 if 20 < i < 60 else 0.5
    n, o = send(new, accel), send(old, accel)
    assert n[1:] == o[1:] and n[0] <= o[0] + 1e-9
    if accel > 0:
      assert n[0] == pytest.approx(o[0])


def test_gas_again_closes_it_and_an_inactive_system_opens_nothing():
  new, old = after_gas()
  for _ in range(20):
    send(new, -3.0)
  assert send(new, -3.0, gas=True)[0] == 0.0
  assert -send(new, -3.0)[0] <= STEP + 2 * RAMP
  new, old = after_gas()
  for _ in range(20):
    assert send(new, -3.0, active=False)[:2] == send(old, -3.0, active=False)[:2]


def test_never_beyond_the_normal_limit():
  new, _ = after_gas()
  assert min(send(new, -9.0)[0] for _ in range(600)) >= -4.9
  assert all(0.0 <= opened(-a / 100) <= 4.9 for a in range(-500, 1500))


def test_never_less_than_the_old_limit_whatever_is_asked():
  new, old = after_gas()
  for i in range(3000):
    accel = -0.5 - 1.5 * ((i * 37) % 100) / 100
    assert send(new, accel)[0] <= send(old, accel)[0] + 1e-9


def test_another_message_builder_is_left_alone():
  assert attach(types.SimpleNamespace(tesla_can=object())) is None
  assert attach(None) is None
