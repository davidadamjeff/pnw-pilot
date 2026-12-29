"""rightcoast-se: lift off and roll during a lane change to the right."""
from types import SimpleNamespace

from openpilot.selfdrive.controls.lib.lcguard_pnw import RightLaneCoast, right_lane_free, RC_COAST_A, RC_HOLD_S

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


def _info(**kw):
  return {"t": 10.0, "dir": "right", "over": True, "lc": None, "lcc": 1, "risk": None, "cut": None} | kw


def test_coast_ends_when_over_and_new_lane_free():
  assert right_lane_free(_info(), V, 10.1)
  assert right_lane_free(_info(lcc=None, lc=[60.0, V + 2.0, 1]), V, 10.1)              # faster car there
  for bad in (_info(over=False), _info(dir="left"), _info(lcc=None), _info(lcc=None, lc=[60.0, V - 2.0, 1]),
              _info(risk=[40.0, 20.0]), _info(cut=[40.0, 20.0, 1, 0.2]), None, {}, _info(lc=[1.0])):
    assert not right_lane_free(bad, V, 10.1)
  assert not right_lane_free(_info(), V, 11.0)                                         # old message
  def lead(d, v):
    return SimpleNamespace(status=True, dRel=d, vLead=v)
  assert not right_lane_free(_info(), V, 10.1, lead(31.0, V - 3.0))                    # the camera's slower lead
  assert right_lane_free(_info(), V, 10.1, lead(100.0, V - 3.0)) and right_lane_free(_info(), V, 10.1, lead(40.0, V + 2.0))
  rc = RightLaneCoast()
  assert rc.update(True, V, False, DT, False) == RC_COAST_A
  assert rc.update(True, V, False, DT, True) is None
  assert rc.update(False, V, False, DT, False) is None                                 # no 2 s hold afterwards
