"""radarheight-se: the radar's own height -> which track ids hang above the road (log only)."""
import json
from types import SimpleNamespace as NS

import pytest

from opendbc.can import CANPacker
from opendbc.car import structs
from opendbc.car.can_definitions import CanData
from opendbc.car.tesla.radar_interface import RadarInterface
from opendbc.car.tesla.values import CAR

from openpilot.selfdrive.controls.lib.radarheight_se import BEAT_S, EVERY, STALE_S, HighPoints, HighReader


def ri(points):
  """points: slot -> (track id, dZ, Index, Index2)."""
  vl = {}
  for i, (_, dz, a, b) in points.items():
    vl[f"RadarPoint{i}_A"], vl[f"RadarPoint{i}_B"] = {"Index": a}, {"Index2": b, "dZ": dz}
  return NS(bosch_radar=True, rcp=NS(vl=vl), pts={i: NS(trackId=q[0]) for i, q in points.items()})


def step(h, r, now):
  out = [h.step(r, now) for _ in range(EVERY)]
  assert out[:-1] == [None] * (EVERY - 1)
  return out[-1]


@pytest.mark.parametrize("dz, high", [(-5.0, False), (0.75, False), (2.5, False), (2.75, True), (5.5, True)])
def test_only_what_hangs_above_a_car(dz, high):
  assert step(HighPoints(), ri({3: (40, dz, 0, 0)}), 1.0)["ids"] == ([40] if high else [])


def test_halves_of_two_frames_keep_the_last_answer_but_not_for_a_new_track():
  h = HighPoints()
  assert step(h, ri({3: (40, 5.0, 0, 0)}), 1.0)["ids"] == [40]
  assert step(h, ri({3: (40, 0.5, 1, 0)}), 1.1) is None
  assert step(h, ri({3: (41, 5.0, 1, 0)}), 1.2)["ids"] == []


def test_sent_on_change_and_once_a_second():
  h, r = HighPoints(), ri({3: (40, 5.0, 0, 0)})
  assert step(h, r, 1.0) and step(h, r, 1.5) is None and step(h, r, 1.0 + BEAT_S)


def test_another_radar_or_none_is_left_alone():
  assert step(HighPoints(), NS(), 1.0) is None
  assert step(HighPoints(), NS(bosch_radar=True, rcp=None, pts={}), 1.0) is None


def test_the_reader_never_raises_and_forgets_old_news():
  s = {"t": 10.0, "ids": [4, 7]}
  assert HighReader(NS(get=lambda k: s)).ids(10.5) == {4, 7}
  assert HighReader(NS(get=lambda k: s)).ids(10.1 + STALE_S) == set() == HighReader(NS(get=lambda k: s)).ids(9.0)
  for bad in (None, {}, {"t": 1}, "x"):
    assert HighReader(NS(get=lambda k, b=bad: b)).ids(1.0) == set()
  assert HighReader(NS()).ids(1.0) == set()               # a build without the key raises


def test_with_the_real_radar_interface():
  CP = structs.CarParams()
  CP.carFingerprint = CAR.TESLA_MODEL_S_HW2
  r, pk = RadarInterface(CP), CANPacker("tesla_radar_bosch_generated")
  m = [pk.make_can_msg("RadarPoint31_B", 1, {})]
  for i, dz in ((0, 5.5), (1, 0.75), (2, -5.0)):
    m += [pk.make_can_msg(f"RadarPoint{i}_A", 1, {"LongDist": 40, "ProbExist": 96.875, "Tracked": 1}),
          pk.make_can_msg(f"RadarPoint{i}_B", 1, {"dZ": dz})]
  rd = r.update([(10**9, [CanData(*q) for q in m])])
  v = json.loads(json.dumps(step(HighPoints(), r, 1.0)))
  assert len(rd.points) == 3 and v["ids"] == [rd.points[0].trackId]
