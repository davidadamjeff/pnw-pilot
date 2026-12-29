"""adjlane-se: neighbour-lane radar shadow log (cut-in warning, lane-change target lane)."""
import numpy as np
from openpilot.selfdrive.controls.lib.adjlane_shadow_se import CUTIN_SURE_M, AdjLaneShadow
from openpilot.selfdrive.controls.lib.pnw_vehicle import PnwVehicle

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
  assert s.live["lc"] == (40.0, 22.0, 1)


def test_cutin2_bookmark_1508_earlier():
  """15:08:01: right-lane car 30 m ahead, centre 1.9 m from our line, braking 126 -> 108 km/h, then ~1 m/s left."""
  from openpilot.selfdrive.controls.lib.adjlane_shadow_se import AdjLaneShadow
  import tempfile, os
  s = AdjLaneShadow(path=os.path.join(tempfile.mkdtemp(), "a.jsonl"))
  xs = [float(i) for i in range(0, 120, 10)]
  lines = [(xs, [-5.4] * len(xs)), (xs, [-1.8] * len(xs)), (xs, [1.8] * len(xs)), (xs, [5.4] * len(xs))]
  t, cut_at, risk_at = 0.0, None, None
  for k in range(40):
    t += 0.1
    if k < 20:
      to_line, vl, al = 1.9, 33.0 - 0.1 * k, -1.7      # braking in its lane
    else:
      to_line, vl, al = 1.9 - 0.1 * (k - 20), 30.0, 0.3   # 1 m/s toward us
    y_model = 1.8 + to_line
    s.update(t, 35.5, [(13, 32.0 - 0.15 * k, -y_model, vl, al)], lines, [0.9] * 4, (False, 0, 0, -1), "off", "none")
    if risk_at is None and s.live["risk"]:
      risk_at = t
    if cut_at is None and s.live["cut"]:
      cut_at = (t, to_line)
  assert risk_at is not None and risk_at < 2.1
  assert cut_at is not None and cut_at[1] > 1.0       # before it is within 1 m of the line (old rule: 0.4 m)


def test_lclock_target_lane_follows_the_crossing(tmp_path):
  """A7 16:46:53: changing right, the model re-indexes its lines half-way; the lane two over must not become the target."""
  sh = AdjLaneShadow(str(tmp_path / "a.jsonl"))
  seen = []
  for i in range(40):
    t = i * 0.1
    s = min(t, 3.6)                                   # our offset to the right (m) from the old lane centre
    if s < 1.8:
      ys = [-5.4 - s, -1.8 - s, 1.8 - s, 5.4 - s]
    else:                                             # re-indexed: the old right line is now our left line
      ys = [-1.8 - s, 1.8 - s, 5.4 - s, 9.0 - s]
    lines = [(X, [y] * 33) for y in ys]
    tracks = [(1, 40.0, -(3.6 - s), 25.0, 0.0),       # A: target lane
              (2, 35.0, -(7.2 - s), 24.0, 0.0)]       # B: two lanes over, taken as the MPC lead
    sh.update(t, 38.0, tracks, lines, PROBS, (True, 35.0, 24.0, 2), "start", "right")
    seen.append((s, sh.lc_crossed, sh.live["lc"], sh.live["loff"]))
  assert seen[5][1] is False and seen[-1][1] is True
  for s, crossed, lc, loff in seen:
    assert lc is not None and abs(lc[0] - 40.0) < 0.1     # always A, never B
    assert loff == 35.0                                  # B is in neither the old nor the new lane
  assert sh.live["over"] is True
  assert seen[-1][2][2] == 1                             # lcfaint-se: never the braking stage (2), a lift-off at most


def test_lclock_lead_in_target_lane_is_not_flagged(tmp_path):
  sh = AdjLaneShadow(str(tmp_path / "a.jsonl"))
  for i in range(10):
    sh.update(i * 0.1, 38.0, [(1, 40.0, -3.6, 25.0, 0.0)], LINES, PROBS, (True, 40.0, 25.0, 1), "start", "right")
  assert sh.live["loff"] is None


def test_lclock_left_is_the_same(tmp_path):
  sh = AdjLaneShadow(str(tmp_path / "a.jsonl"))
  seen = []
  for i in range(40):
    t = i * 0.1
    s = min(t, 3.6)                                   # our offset to the LEFT
    ys = [-5.4 + s, -1.8 + s, 1.8 + s, 5.4 + s] if s < 1.8 else [-9.0 + s, -5.4 + s, -1.8 + s, 1.8 + s]
    lines = [(X, [y] * 33) for y in ys]
    tracks = [(1, 40.0, (3.6 - s), 40.0, 0.0),        # A: left (target) lane
              (2, 35.0, (7.2 - s), 41.0, 0.0)]        # B: two lanes left, taken as the MPC lead
    sh.update(t, 34.0, tracks, lines, PROBS, (True, 35.0, 41.0, 2), "start", "left")
    seen.append((sh.lc_crossed, sh.live["lc"], sh.live["loff"]))
  assert seen[5][0] is False and seen[-1][0] is True
  assert all(lc is not None and abs(lc[0] - 40.0) < 0.1 and loff == 35.0 for _, lc, loff in seen)


def test_lanetrace_lead_leaving_and_neighbour(tmp_path):
  """lanetrace-se: 10 Hz trace of our lead moving out to the left and of a near neighbour; a far one is left out."""
  import json
  sh = AdjLaneShadow(str(tmp_path / "a.jsonl"))
  def tracks(t):
    y_lead = -0.8 * t                       # our lead drifts left (model y negative)
    return [(3, 35.0, -y_lead, 27.0, 0.0),  # lead
            (8, 50.0, -3.6, 29.0, 0.0),     # right neighbour, 1.8 m past our right line
            (9, 50.0, 6.0, 29.0, 0.0)]      # 2 lanes left: not traced
  _run(sh, 0.0, 3.0, tracks, lead_fn=lambda t: (True, 35.0, 27.0, 3))
  sh.flush()
  rows = [json.loads(l) for l in open(sh.trace_path)]
  assert 25 <= len(rows) <= 32
  first, last = rows[0], rows[-1]
  ids0 = {c[0] for c in first["c"]}
  assert ids0 == {3, 8} and first["lead"] == 3
  lead_last = next(c for c in last["c"] if c[0] == 3)
  assert lead_last[2] > 0.0                 # past our LEFT line by the end
  right = next(c for c in first["c"] if c[0] == 8)
  assert abs(right[3] - 1.8) < 0.05


# chainline-se: a second change right after the first (blinker still on), or toward the other side, starts afresh
def test_chained_change_and_direction_flip_start_on_a_new_line(tmp_path):
  for nxt in (("pre", "right"), ("start", "left")):
    sh = AdjLaneShadow(str(tmp_path / "a.jsonl"))
    _run(sh, 0.0, 0.5, lambda t: [], lc=("finish", "right"))
    sh.lc_crossed = True
    _run(sh, 0.6, 0.7, lambda t: [], lc=nxt)
    assert not sh.lc_crossed
    assert abs(sh.lc_line - (1.8 if nxt[1] == "right" else -1.8)) < 1e-6


def test_crossing_is_kept_through_one_change(tmp_path):
  sh = AdjLaneShadow(str(tmp_path / "a.jsonl"))
  _run(sh, 0.0, 0.5, lambda t: [], lc=("start", "right"))
  sh.lc_crossed, sh.lc_line = True, -1.8
  _run(sh, 0.6, 1.0, lambda t: [], lc=("finish", "right"))
  assert sh.lc_crossed


# cutsure-se (driver 2026-12-29 14:34): the echo wanders across the car we pass in the right lane; it never came in
def _live(tmp_path, tracks, n=16):
  sh = AdjLaneShadow(str(tmp_path / "a.jsonl"))
  for i in range(n):
    sh.update(i * 0.1, 27.5, tracks(i * 0.1), LINES, PROBS, NO_LEAD, "off", "none")
  return sh.live["cut"]


def test_passed_car_with_wandering_echo_only_lifts_off(tmp_path):
  cut = _live(tmp_path, lambda t: [(7, 28.7 - 5.4 * t, -(3.75 - 0.6 * t), 22.2, 0.0)])
  assert cut is not None and cut[3] >= CUTIN_SURE_M
  assert PnwVehicle.side_radar_cap({"t": 1.0, "cut": list(cut)}, 27.5, None, 1.0) == -PnwVehicle.SR_CUT_COAST


def test_car_at_the_line_still_brakes_and_goes_first(tmp_path):
  # 7: nearer, only drifting; 8: about to cross the line
  cut = _live(tmp_path, lambda t: [(7, 20.0, -(3.75 - 0.6 * t), 22.2, 0.0), (8, 30.0, -(3.3 - 0.75 * t), 22.2, 0.0)], 15)
  assert cut[0] == 30.0 and cut[3] < CUTIN_SURE_M
  assert PnwVehicle.side_radar_cap({"t": 1.0, "cut": list(cut)}, 27.5, None, 1.0) < -0.5


def _faint_change(sh, side, offs, tracks=lambda s: []):
  """lcfaint-se: offs = our offset toward side per look; the model is unsure of the lines between 0.3 and 2.2 m and slides
  them over to the next lane in small steps from 1.8 m on. Returns [(offset, crossed)]."""
  k = 1 if side == "right" else -1
  out, slid = [], 0.0
  for i, s in enumerate(offs):
    slid = min(slid + 0.8, 3.6) if s > 1.8 else 0.0
    ys = [y - k * s + k * slid for y in (-5.4, -1.8, 1.8, 5.4)]
    probs = [0.02] * 4 if 0.3 < s < 2.2 else PROBS
    sh.update(100.0 + i * 0.1, 34.0, tracks(k * s), [(X, [y] * 33) for y in ys], probs, NO_LEAD, "start", side)
    out.append((s, sh.lc_crossed))
  return out


def test_crossing_is_seen_with_faint_lines(tmp_path):
  for side in ("right", "left"):
    sh = AdjLaneShadow(str(tmp_path / "a.jsonl"))
    out = _faint_change(sh, side, [min(i * 0.12, 3.6) for i in range(45)])
    assert not any(c for s, c in out if s < 1.8)
    assert out[-1][1] and sh.live["over"], side


def test_aborted_change_with_faint_lines_is_not_a_crossing(tmp_path):
  for side in ("right", "left"):
    sh = AdjLaneShadow(str(tmp_path / "a.jsonl"))
    up = [i * 0.12 for i in range(13)]                   # 1.4 m over, then back
    out = _faint_change(sh, side, up + up[::-1] + [0.0] * 15)
    assert not any(c for _, c in out) and not sh.live["over"], side
    assert abs(abs(sh.lc_line) - 1.8) < 0.1              # and it follows the right line again


def test_bookmark_car_two_lanes_over_does_not_hold_us(tmp_path):
  """2026-12-29 15:01: the car that moved on to the next lane was taken as the car in our new lane (-0.3 for 2.4 s)."""
  sh = AdjLaneShadow(str(tmp_path / "a.jsonl"))
  _faint_change(sh, "right", [min(i * 0.12, 3.6) for i in range(45)], lambda s: [(242, 52.0, -(7.2 - s), 31.0, 0.0)])
  assert sh.live["lc"] is None and sh.live["lcc"] == 1


def test_left_change_slow_car_ahead_gives_no_lift_off_after_the_line(tmp_path):
  sh = AdjLaneShadow(str(tmp_path / "a.jsonl"))
  _faint_change(sh, "left", [min(i * 0.12, 3.6) for i in range(45)], lambda s: [(5, 52.0, 3.6 + s, 28.0, 0.0)])
  assert sh.live["over"] and sh.live["lc"] is None and sh.live["lcc"] is None
