"""rightcoast-se: lift off and roll during a lane change to the right."""
from openpilot.selfdrive.controls.lib.lcguard_pnw import RightLaneCoast, RC_COAST_A, RC_HOLD_S

DT = 0.05
V = 33.0


def test_coasts_while_changing_right_and_hold_after():
  rc = RightLaneCoast()
  assert rc.update(False, V, False, DT) is None
  assert rc.update(True, V, False, DT) == RC_COAST_A
  t = 0.0
  while rc.update(False, V, False, DT) is not None:
    t += DT
  assert abs(t - RC_HOLD_S) < 2 * DT


def test_gas_pedal_ends_it():
  rc = RightLaneCoast()
  rc.update(True, V, False, DT)
  assert rc.update(True, V, True, DT) is None
  assert rc.update(False, V, False, DT) is None


def test_not_in_town():
  rc = RightLaneCoast()
  assert rc.update(True, 12.0, False, DT) is None
