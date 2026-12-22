"""adjlane-se: neighbour-lane radar shadow log (cut-in warning, lane-change target lane)."""
import numpy as np
from openpilot.selfdrive.controls.lib.adjlane_shadow_se import AdjLaneShadow

X = list(np.linspace(0.0, 150.0, 33))
LINES = [(X, [-5.4] * 33), (X, [-1.8] * 33), (X, [1.8] * 33), (X, [5.4] * 33)]   # model frame, + right
PROBS = [0.8, 0.9, 0.9, 0.8]
NO_LEAD = (False, 0.0, 0.0, -1)
V = 30.0


def _run(sh, t0, t1, track_fn, lead_fn=lambda t: NO_LEAD, lc=("off", "none")):
  recs, t = [], t0
  while t <= t1 + 1e-9:
    recs += sh.update(t, V, track_fn(t), LINES, PROBS, lead_fn(t), *lc)
    t += 0.1
  return recs


def test_cutin_from_right_warns_then_hit(tmp_path):
  sh = AdjLaneShadow(str(tmp_path / "a.jsonl"))
  # car 40 m ahead in the right lane (model y +3.6 -> radar yRel -3.6) drifting left at 0.6 m/s
  def tracks(t):
    y_model = max(3.6 - 0.6 * t, 0.0)
    return [(7, 40.0, -y_model, 28.0, 0.0)]
  recs = _run(sh, 0.0, 6.0, tracks, lead_fn=lambda t: (True, 40.0, 28.0, 7) if t > 4.0 else NO_LEAD)
  ev = [r["ev"] for r in recs]
  assert ev.count("cutin") == 1
  w = next(r for r in recs if r["ev"] == "cutin")
  assert w["side"] == "right" and w["latv"] > 0.35
  hit = next(r for r in recs if r["ev"] == "cutin_hit")
  assert hit["early_s"] > 0.5


def test_steady_neighbour_no_warning(tmp_path):
  sh = AdjLaneShadow(str(tmp_path / "a.jsonl"))
  recs = _run(sh, 0.0, 5.0, lambda t: [(3, 35.0, 3.6, 29.0, 0.0)])   # left lane, steady
  assert not [r for r in recs if r["ev"].startswith("cutin")]


def test_lane_change_right_reports_target_lane_car(tmp_path):
  sh = AdjLaneShadow(str(tmp_path / "a.jsonl"))
  recs = _run(sh, 0.0, 1.0, lambda t: [(5, 60.0, -3.6, 24.0, 0.0), (6, 30.0, 0.0, 30.0, 0.0)], lc=("pre", "right"))
  lc = [r for r in recs if r["ev"] == "lc"]
  assert len(lc) >= 2
  assert lc[0]["dir"] == "right" and lc[0]["d"] == 60.0 and lc[0]["vL"] == 24.0 and lc[0]["a_match"] < 0.0
  assert lc[0]["own_d"] == 30.0


def test_static_objects_ignored_and_flush_writes(tmp_path):
  p = tmp_path / "a.jsonl"
  sh = AdjLaneShadow(str(p))
  recs = _run(sh, 0.0, 1.0, lambda t: [(9, 20.0, -2.5, 0.5, 0.0)], lc=("pre", "right"))
  assert all(r.get("n", 0) == 0 for r in recs if r["ev"] == "lc")
  sh.flush()
  assert p.read_text().count("\n") == len(recs)


def test_sideradar_live_state():
  from openpilot.selfdrive.controls.lib.adjlane_shadow_se import AdjLaneShadow
  import tempfile, os
  s = AdjLaneShadow(path=os.path.join(tempfile.mkdtemp(), "a.jsonl"))
  xs = [float(i) for i in range(0, 120, 10)]
  lines = [(xs, [-5.4] * len(xs)), (xs, [-1.8] * len(xs)), (xs, [1.8] * len(xs)), (xs, [5.4] * len(xs))]
  probs = [0.9] * 4
  t = 0.0
  for k in range(20):                                   # left-lane car at 30 m drifting right toward our line
    t += 0.1
    y_model = -3.6 + 0.06 * k                            # model y, + = right
    s.update(t, 30.0, [(7, 30.0, -y_model, 26.0, 0.0)], lines, probs, (False, 0, 0, -1), "off", "none")
  assert s.live["cut"] is not None and abs(s.live["cut"][0] - 30.0) < 0.1
  s.update(t + 0.1, 30.0, [(9, 40.0, 3.6, 22.0, 0.0)], lines, probs, (False, 0, 0, -1), "start", "left")
  assert s.live["lc"] == (40.0, 22.0)
