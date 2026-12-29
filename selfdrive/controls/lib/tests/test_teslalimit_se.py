"""teslalimit-se: the limit the Tesla shows -> speedadjust."""
import types

import pytest

import openpilot.selfdrive.controls.lib.speedadjust_pnw.speedadjust_controller as M
from openpilot.selfdrive.controls.lib.teslalimit_se import FREE_KPH, STALE_S, LimitMerge, TeslaLimit, parse

KMH = 1 / 3.6


def _status(raw, bus=2):
  return (0x399, bytes([0, raw, 0, 0, 0, 0, 0, 0]), bus)


def _map(metric=True, bus=0):
  return (0x3C8, bytes([0x80 if metric else 0, 0, 0, 0, 0, 0, 0, 0]), bus)


def _feed(*frames, now=10.0, t=None):
  t = t or TeslaLimit()
  t.update([(0, list(frames))], now)
  return t


@pytest.mark.parametrize("raw,kph", [(12, 60.0), (24, 120.0), (31, FREE_KPH), (0, 0.0), (1, 0.0), (2, 0.0), (30, FREE_KPH)])
def test_decode(raw, kph):
  assert _feed(_map(), _status(raw)).publish(10.0)["kph"] == kph


def test_mph():
  assert _feed(_map(metric=False), _status(12)).publish(10.0)["kph"] == pytest.approx(60 * 1.609344)


def test_no_unit_or_wrong_bus_no_value():
  assert _feed(_status(12)).publish(10.0) is None
  assert _feed(_map(), _status(12, bus=128)).publish(10.0) is None      # openpilot's own forwarded copy


def test_publish_rate_and_silence():
  t = _feed(_map(), _status(12))
  assert t.publish(10.0) is not None
  assert t.publish(10.1) is None
  assert t.publish(10.6) is not None
  assert t.publish(10.0 + STALE_S + 0.1) is None


@pytest.mark.parametrize("raw", [None, {}, {"kph": 60}, {"kph": "x", "t": 1}, {"kph": float("nan"), "t": 10.0}, [], "60",
                                 {"kph": 60, "t": 10.0 - STALE_S - 0.1}, {"kph": 60, "t": 20.0}, {"kph": 0, "t": 10.0}])
def test_parse_rejects(raw):
  assert parse(raw, 10.0) == 0.0


def test_free_is_accepted_by_speedadjust():
  assert parse({"kph": FREE_KPH, "t": 10.0}, 10.0) <= M.SANE_MAX_SL


def test_merge():
  m = LimitMerge()
  assert m(100, 60, 0.0) == 60
  assert m(80, 120, 1.0) == 80
  assert m(0, 120, 3.0) == 80              # a flickering map limit is held ...
  assert m(0, 120, 7.0) == 120             # ... for 5 s
  assert m(0, 0, 8.0) == 0
  assert m(90, 0, 9.0) == 90               # no Tesla value: the map alone, unchanged


class _Params(dict):
  def get(self, k, return_default=False):
    return dict.get(self, k)

  def put(self, k, v):
    self[k] = v

  put_nonblocking = put

  def remove(self, k):
    self.pop(k, None)


class _Rig:
  """The real cap() on a fake clock at 5 Hz."""

  def __init__(self, monkeypatch, osm=0.0):
    self.now = 100.0
    monkeypatch.setattr(M, "time", types.SimpleNamespace(monotonic=lambda: self.now, time=lambda: self.now))
    self.c = M.SpeedAdjustController(types.SimpleNamespace(openpilotLongitudinalControl=True), params=_Params(AutoSpeedReduce=2))
    self.c.mem_params = _Params()
    self.osm, self.tesla = osm, None

  def run(self, secs, set_kph, v_kph=110.0):
    cs = types.SimpleNamespace(cruiseState=types.SimpleNamespace(enabled=True, speed=set_kph * KMH), gasPressed=False,
                               brakePressed=False, vEgo=v_kph * KMH)
    for _ in range(int(secs * 5)):
      self.now += 0.2
      self.c.mem_params["MapSpeedLimit"] = str(self.osm * KMH)
      if self.tesla is not None:
        self.c.mem_params["TeslaSpeedLimit"] = {"kph": self.tesla, "t": self.now}
      out = self.c.cap({"carState": cs}, set_kph * KMH, set_kph * KMH, v_kph * KMH, True)
    return out * 3.6


def test_sign_slows_to_limit_plus_7_and_back(monkeypatch):
  r = _Rig(monkeypatch)
  r.tesla = FREE_KPH
  assert r.run(5, 130) == pytest.approx(130)
  r.tesla = 100.0
  assert r.run(20, 130) == pytest.approx(107)
  r.tesla = 120.0
  assert r.run(20, 130) == pytest.approx(127)
  r.tesla = FREE_KPH
  assert r.run(20, 130) == pytest.approx(130)


def test_road_works_sign_beats_the_map(monkeypatch):
  r = _Rig(monkeypatch, osm=80.0)
  r.tesla = 120.0
  r.run(5, 87)
  r.tesla = 60.0
  assert r.run(20, 87) == pytest.approx(67)


def test_driver_raises_max_and_his_value_applies(monkeypatch):
  r = _Rig(monkeypatch)
  r.tesla = FREE_KPH
  r.run(5, 130)
  r.tesla = 100.0
  assert r.run(20, 130) == pytest.approx(107)
  assert r.run(0.4, 135) == pytest.approx(135)         # at once
  assert r.run(120, 135) == pytest.approx(135)         # and for as long as this limit lasts
  r.tesla = 80.0                                       # the next lower sign counts again
  assert r.run(30, 135) == pytest.approx(87)


def test_silent_tesla_falls_back_to_the_map(monkeypatch):
  r = _Rig(monkeypatch, osm=120.0)
  r.run(5, 130)
  r.osm = 100.0
  assert r.run(20, 130) == pytest.approx(107)


def test_garbage_param_never_raises(monkeypatch):
  r = _Rig(monkeypatch, osm=120.0)
  r.c.mem_params["TeslaSpeedLimit"] = "garbage"
  assert r.run(5, 130) == pytest.approx(130)


def test_card_step_publishes_for_tesla_only(monkeypatch):
  card = pytest.importorskip("openpilot.selfdrive.car.card")
  mem = _Params()
  monkeypatch.setattr(card, "Params", lambda *_: mem)
  frames = [(0, [_map(), _status(12)])]
  for brand, want in (("ford", None), ("tesla", 60.0)):
    fake = types.SimpleNamespace(CP=types.SimpleNamespace(brand=brand))
    card.Car._tesla_limit_step(fake, frames)
    assert (mem.get("TeslaSpeedLimit") or {}).get("kph") == want
