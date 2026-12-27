"""lanethere-se: the automatic lane change needs a lane on that side; a nudge does not."""
import math
from types import SimpleNamespace as NS

import pytest

from openpilot.common.realtime import DT_MDL
from openpilot.selfdrive.controls.lib.desire_helper import AUTO_LANE_CHANGE_DELAY, LaneChangeState
from openpilot.selfdrive.controls.lib.lanethere_se import CONFIRM_FRAMES, LaneThere, lane_there
from openpilot.selfdrive.controls.lib.tests.test_desire_helper import _CS, _dh

X = [192.0 * (i / 32) ** 2 for i in range(33)]
STATE = LaneChangeState


def road(left=(3.5, 4.7, 0.7), right=(3.6, 6.1, 0.7), curve=0.0):
  """(width to the next line, distance to the road edge, probability of the next line), per side."""
  def line(y0):
    return NS(x=X, y=[y0 + curve * x * x for x in X])
  return NS(laneLines=[line(-1.75 - left[0]), line(-1.75), line(1.75), line(1.75 + right[0])],
            roadEdges=[line(-1.75 - left[1]), line(1.75 + right[1])],
            laneLineProbs=[left[2], 0.95, 0.95, right[2]])


SHOULDER = (2.7, 3.2, 0.01)     # typical German hard shoulder in the logs


def run(d, cs, model, seconds):
  for _ in range(round(seconds / DT_MDL)):
    d.update(cs, True, 0.5, model)
  return d.lane_change_state


@pytest.mark.parametrize("side,want", [
  ((3.5, 4.7, 0.7), True),      # ordinary lane
  ((3.0, 3.7, 0.5), True),      # narrow lane, clear line (narrowest real change)
  ((3.6, 6.1, 0.05), True),     # worn line, plenty of road
  (SHOULDER, False),
  ((3.5, 4.2, 0.04), False),    # wide shoulder at night
  ((3.6, 5.1, 0.28), False),    # wide shoulder, faint line
  ((3.4, 0.8, 0.0), False),     # leftmost lane, barrier next to it
  ((2.8, 3.1, 0.9), False),     # oncoming lane on a narrow country road
  ((1.4, 6.0, 0.9), False),     # exit lane that has only started to open
])
@pytest.mark.parametrize("curve", [0.0, 0.0008, -0.0008])
def test_rule_both_sides(side, want, curve):
  assert lane_there(road(left=side, curve=curve), True) is want
  assert lane_there(road(right=side, curve=curve), False) is want


def test_sides_are_not_mixed_up():
  m = road(left=SHOULDER)
  assert not lane_there(m, True) and lane_there(m, False)


def test_broken_model_is_no_lane():
  nan = road()
  nan.laneLines[0].y = [math.nan] * 33
  short = road()
  short.laneLines[0].x, short.laneLines[0].y = [], []
  noprob = road()
  noprob.laneLineProbs = []
  for m in (nan, short, noprob, NS(), None):
    assert not lane_there(m, True)


def test_confirm_and_side_switch():
  lt = LaneThere()
  assert [lt.update(road(), True) for _ in range(CONFIRM_FRAMES)] == [False] * (CONFIRM_FRAMES - 1) + [True]
  assert not lt.update(road(), False)                       # other side starts over
  for _ in range(CONFIRM_FRAMES):
    lt.update(road(), False)
  assert not lt.update(road(right=SHOULDER), False)         # one bad frame drops it


@pytest.mark.parametrize("left", [True, False])
def test_auto_starts_on_time_with_a_lane(monkeypatch, left):
  cs = _CS(33.0, left_blinker=left, right_blinker=not left)
  old, new = _dh(monkeypatch), _dh(monkeypatch)
  for _ in range(60):
    old.update(cs, True, 0.5)
    new.update(cs, True, 0.5, road())
    assert old.lane_change_state == new.lane_change_state   # not one frame later than before
  assert new.lane_change_state == STATE.laneChangeStarting


@pytest.mark.parametrize("left", [True, False])
def test_auto_never_starts_onto_the_shoulder(monkeypatch, left):
  d = _dh(monkeypatch)
  cs = _CS(33.0, left_blinker=left, right_blinker=not left)
  assert run(d, cs, road(left=SHOULDER, right=SHOULDER), 8.0) == STATE.preLaneChange


def test_nudge_still_starts(monkeypatch):
  d = _dh(monkeypatch)
  cs = _CS(33.0, right_blinker=True)
  m = road(right=SHOULDER)
  run(d, cs, m, 2.0)
  cs.steeringPressed, cs.steeringTorque = True, -1.0
  assert run(d, cs, m, DT_MDL) == STATE.laneChangeStarting


def test_exit_lane_opens_while_blinking(monkeypatch):
  d = _dh(monkeypatch)
  cs = _CS(28.0, right_blinker=True)
  assert run(d, cs, road(right=SHOULDER), 3.0) == STATE.preLaneChange
  assert run(d, cs, road(), (CONFIRM_FRAMES - 1) * DT_MDL) == STATE.preLaneChange
  assert run(d, cs, road(), DT_MDL) == STATE.laneChangeStarting


def test_lane_does_not_overrule_the_blind_spot(monkeypatch):
  d = _dh(monkeypatch)
  cs = _CS(33.0, left_blinker=True)
  cs.leftBlindspot = True
  assert run(d, cs, road(), 3.0) == STATE.preLaneChange


def test_running_change_is_not_stopped(monkeypatch):
  d = _dh(monkeypatch)
  cs = _CS(33.0, left_blinker=True)
  assert run(d, cs, road(), AUTO_LANE_CHANGE_DELAY + 0.2) == STATE.laneChangeStarting
  assert run(d, cs, road(left=SHOULDER), 0.5) == STATE.laneChangeStarting


def test_second_change_still_needs_a_new_blinker(monkeypatch):
  d = _dh(monkeypatch)
  cs = _CS(33.0, left_blinker=True)
  run(d, cs, road(), 1.5)
  for _ in range(200):
    d.update(cs, True, 0.0, road())
  assert d.lane_change_state == STATE.preLaneChange
