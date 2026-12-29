"""radarmap-se: the log of standing things from the radar (log only)."""
import json
import math

import pytest

from openpilot.selfdrive.controls.lib import radarmap_shadow_se as RM

PATH = ([float(x) for x in range(0, 101, 5)], [0.0] * 21)


def drive(tmp_path, things, seconds=6.0, v=20.0, yaw=0.0, path=PATH, moving=(), up=False):
  """Drive past things standing at (x forward, y right) from where we start; returns the log and the map."""
  m = RM.RadarMap(str(tmp_path / "r.jsonl"))
  x = y = h = 0.0
  for i in range(int(seconds / 0.05)):
    if i:
      h += yaw * 0.05
      x, y = x + v * 0.05 * math.cos(h), y + v * 0.05 * math.sin(h)
    tr = list(moving)
    for a, b in things:
      dx, dy = a - x, b - y
      f, r = dx * math.cos(h) + dy * math.sin(h), dy * math.cos(h) - dx * math.sin(h)
      if 1.0 < f - RM.RADAR_TO_CAMERA < 75.0:
        tr.append((f - RM.RADAR_TO_CAMERA, -r, 0.0, up))
    m.update(100.0 + i * 0.05, v, yaw, tr, path)
  m.flush()
  return [json.loads(q) for q in open(tmp_path / "r.jsonl")], m


def test_a_guard_rail_to_the_right_gives_the_room_on_that_side_only(tmp_path):
  log, _ = drive(tmp_path, [(float(x), 4.2) for x in range(5, 200, 3)])
  r = [q for q in log if "n" in q][3:]
  assert r and all(2.7 <= q["r"] <= 3.8 and q["l"] is None and q["a"] is None for q in r)
  assert not [q for q in log if q.get("ev") in ("over", "past")]


@pytest.mark.parametrize("yaw", [0.05, -0.05])
def test_standing_things_stay_put_in_a_curve(tmp_path, yaw):
  _, m = drive(tmp_path, [(60.0, 5.0)], seconds=1.5, yaw=yaw)
  x, y = m.cells()
  assert len(x) == 1
  fx, fy = m._to_fixed(x[0], y[0])
  assert math.hypot(fx - 60.0, fy - 5.0) < 0.6


def test_a_thing_we_drive_over_is_logged_as_wrong_and_one_we_pass_is_not(tmp_path):
  ev = [q["ev"] for q in drive(tmp_path, [(50.0, 0.1)])[0] if "ev" in q]
  assert ev.count("over") == 1 and "past" not in ev


@pytest.mark.parametrize("up", [False, True])
def test_a_bridge_over_our_path_is_left_out(tmp_path, up):
  log, _ = drive(tmp_path, [(50.0, 0.1)], up=up)
  assert any(q.get("a") for q in log) is not up


def test_a_high_wall_beside_us_stays(tmp_path):
  log, _ = drive(tmp_path, [(float(x), 4.2) for x in range(5, 200, 3)], up=True)
  assert all(q["r"] is not None for q in [q for q in log if "n" in q][3:])


def test_moving_cars_are_not_in_the_map(tmp_path):
  log, _ = drive(tmp_path, [], moving=[(30.0, 0.0, 20.0, False), (20.0, 3.5, 25.0, False)])
  assert all(q["n"] == 0 for q in log if "n" in q)


def test_a_gap_in_time_empties_the_map_and_broken_numbers_do_not_raise(tmp_path):
  _, m = drive(tmp_path, [(80.0, 3.0)], seconds=1.0)
  assert len(m.cells()[0])
  m.update(200.0, 20.0, 0.0, [], PATH)
  assert not len(m.cells()[0])
  m.update(200.05, float("nan"), 0.0, [(20.0, 0.0, 0.0, False)], PATH)
  m.update(200.10, 20.0, 0.0, [(float("nan"), 0.0, 0.0, True)], PATH)


def test_the_log_file_is_rotated(tmp_path, monkeypatch):
  monkeypatch.setattr(RM, "LOG_MAX_BYTES", 10)
  m = RM.RadarMap(str(tmp_path / "r.jsonl"))
  m.flush()
  m._put({"ev": "x"})
  m.flush()
  assert (tmp_path / "r.jsonl.1").exists() and len((tmp_path / "r.jsonl").read_text().splitlines()) == 1


def test_radarstate_is_the_same_with_and_without_it():
  src = open(RM.__file__.replace("lib/radarmap_shadow_se.py", "radard.py")).read()
  body = src[src.index("def _radarmap_shadow"):src.index("def publish(self")]
  assert "radar_state" not in body.replace("never touches\n    radarState", "") and "except Exception" in body
