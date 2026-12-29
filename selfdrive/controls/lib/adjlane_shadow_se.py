"""adjlane-se: SHADOW log of what the radar sees in the neighbour lanes (driver 2026-12-22). Changes nothing.

The Bosch radar reports up to 32 objects with a lateral position; openpilot only uses the one the camera picked as
the lead. This module sorts the moving radar objects into lanes with the model's lane lines and writes two kinds of
records to /data/pnw/adjlane.jsonl, so the ideas can be judged on real drives before anything acts on them:

  cut-in warning   a car in a neighbour lane drifting toward ours ("cutin"), and afterwards whether it became our
                   lead ("cutin_hit", with how many seconds the warning came early) or not ("cutin_miss"). A car that
                   became the lead from a neighbour lane without a warning is logged as "cutin_nowarn".
  lane change      while the blinker / lane change is on ("lc"), the nearest car ahead in the target lane, its speed,
                   and the accel that would match its speed at a 1 s gap ("a_match"), at 2 Hz.

Frames: radar yRel is + left; the model's lane lines are + right, so the model-frame y of a track is -yRel.
"""
import json
import math
import os

import numpy as np

LOG_PATH = "/data/pnw/adjlane.jsonl"
LOG_MAX_BYTES = 5_000_000
# lanetrace-se (driver 2026-12-22, SHADOW): 10 Hz sideways track of every car in our lane and of neighbour cars within
# TRACE_EDGE_M of our lane, so it can be measured afterwards how early a lane change (into OR out of our lane) is
# certain. Its own file; ~6 MB per hour of busy motorway, kept as the file + .1.
TRACE_PATH = "/data/pnw/lanetrace.jsonl"
TRACE_MAX_BYTES = 30_000_000
TRACE_PERIOD_S = 0.1
TRACE_EDGE_M = 2.0
TRACE_D_MAX = 80.0
MIN_MOVING_V = 4.0          # m/s, slower radar objects (guard rails, signs, parked cars) are ignored
MAX_D = 120.0               # m
LANE_W = 3.6                # m, neighbour lane width when an outer lane line is not seen
LINE_PROB_MIN = 0.3
CUTIN_D_MAX = 70.0          # m
CUTIN_EDGE_M = 0.9          # m, a neighbour car this close to our lane line ...
CUTIN_LATV = 0.35           # m/s ... and moving toward it this fast, or already over the line
# cutin2-se (bookmark 15:08:01, 128 km/h): a right-lane car at 30 m moved left at ~1 m/s from 1.9 m (its centre to
# our line); the 0.9 m rule fired only at 0.4 m, as it crossed. A faster sideways move counts from further out.
CUTIN_EDGE_FAST_M = 1.6     # m
# cutsure-se (driver 2026-12-29 "varför bromsar den"): the radar echo wanders across the back of a car we pass in the next
# lane, up to its width, and looks like it is moving in. 4.7 h of logs: 59 of 71 such brakings were false, 5 with this.
CUTIN_SURE_M = 0.5          # m to our line: nearer than this it may brake, farther out only a lift-off
CUTIN_LATV_FAST = 0.6       # m/s (sideways jitter p90 <= 0.2 m within 50 m)
# ... and before that it braked 126 -> 108 km/h in its lane (behind a slower car) while we did 128: the classic
# "about to pull out". A slower, braking neighbour car ahead -> no gas (risk only, no braking).
RISK_D_MAX = 60.0           # m
RISK_SLOWER = 1.5           # m/s slower than us
RISK_DECEL = -0.8           # m/s^2 radar aLeadK
CUTIN_FOLLOW_S = 6.0        # s to wait for the warned car to become the lead
CUTIN_COOLDOWN_S = 8.0      # s, one warning per car
LATV_WINDOW_S = 1.0         # s of history for the lateral speed
LC_PERIOD_S = 0.5
GAP_T = 1.0                 # s, Xtra following time for a_match
STOP_DISTANCE = 6.0
# sideradar-se: live use (planner), only where the radar can tell the lanes apart reliably
# 2026-12-22 log (6 segments, 12 000 moving tracks at > 54 km/h): share of cars within 0.6 m of a lane line /
# lane flips per 10 s / lateral jitter p90 by distance: 20-50 m 1-2 % / 0.1 / 0.2 m, 50-70 m 5 % / 0.3 / 0.25 m,
# 70-90 m 10 % / 0.9 / 0.3 m, > 90 m 15-20 % / 0.6-1.8 / 0.3-0.4 m.
LIVE_D_MAX = 50.0           # m, cut-in: needs the sideways speed, so only where the jitter is small
LIVE_LC_D_MAX = 70.0        # m, lane-change target: only the lane and the speed are needed
# lclock-se (A7 16:46:53, driver: "why did it slow down"): changing right at 140 the model re-indexed its lane lines
# half-way over, so the lane two over became "right" and its 89 km/h car the lane-change target; the MPC also took
# that car as its lead (-0.9 m/s^2). The boundary line being crossed is followed by continuity, so after crossing the
# target lane is "own", and a lead in neither the old nor the target lane is flagged (loff) for the planner.
LC_LINE_D = 10.0            # m, distance at which the boundary line is followed
# lcfaint-se (driver 2026-12-29 15:01, "varför höll den igen"): the model was unsure of the lines for 2.4 s half-way over
# (prob 0.01-0.1), so the crossing was missed and a car two lanes over held us at -0.3. Its faint line still moves smoothly.
# While unsure it also slides from one line to the next in small steps, so it is only followed the way we are moving.
LC_FAINT_STEP = 0.5         # m between two looks (0.1 s): a faint boundary line is followed when it moves less than this
LC_FAINT_BACK = 0.1         # m it may move the wrong way between two looks
LC_JUMP_LOOKS = 6           # looks in a row (0.6 s) before a line that jumped the wrong way is believed (change aborted)
NOT_OURS_T = 0.8            # s: a car in the new lane nearer than this counts at once, over the line or not
LOFF_MARGIN = 0.6           # m beyond a lane line before a lead counts as in another lane
LOFF_D_MAX = 90.0           # m
LOFF_D_MIN = 25.0           # m: anything nearer is braked for whatever lane it seems to be in


def _interp_line(line, d):
  x, y = line
  if len(x) < 2:
    return None
  return float(np.interp(d, x, y))


class AdjLaneShadow:
  def __init__(self, path: str = LOG_PATH):
    self.path = path
    self.hist: dict[int, list[tuple[float, float]]] = {}   # track id -> [(t, edge distance)]
    self.lane_of: dict[int, tuple[str, float]] = {}        # track id -> (lane, last t seen there)
    self.warned: dict[int, dict] = {}                     # track id -> warning record (pending)
    self.last_warn: dict[int, float] = {}
    self.last_lead_id = -1
    self.last_lc_t = -1e9
    self.out: list[dict] = []
    self.trace_out: list[str] = []   # lanetrace-se: json lines
    self.trace_t = -1e9
    self.trace_path = TRACE_PATH if path == LOG_PATH else path + ".trace"
    self.lc_jump = 0            # lcfaint-se: looks in a row where the line had jumped the wrong way
    self.lc_line = None         # lclock-se: model-frame y of the boundary line being crossed (at LC_LINE_D)
    self.lc_crossed = False
    self.lc_key = ("off", "none")   # chainline-se: last (lc_state, lc_dir)
    self.not_ours: tuple = ()   # tracks in the lane we move to while we are still in the old one
    self.not_ours_t = -1e9

  # ---- geometry --------------------------------------------------------------------------------------------
  @staticmethod
  def lane_bounds(lines, probs, d):
    """(l0, l1, l2, l3) model-frame y of the 4 lane lines at distance d, outer ones filled in at LANE_W."""
    if len(lines) < 4 or len(probs) < 4 or probs[1] < LINE_PROB_MIN or probs[2] < LINE_PROB_MIN:
      return None
    l1, l2 = _interp_line(lines[1], d), _interp_line(lines[2], d)
    if l1 is None or l2 is None or not (1.5 < l2 - l1 < 6.0):
      return None
    l0 = _interp_line(lines[0], d) if probs[0] >= LINE_PROB_MIN else None
    l3 = _interp_line(lines[3], d) if probs[3] >= LINE_PROB_MIN else None
    if l0 is None or not (1.5 < l1 - l0 < 6.0):
      l0 = l1 - LANE_W
    if l3 is None or not (1.5 < l3 - l2 < 6.0):
      l3 = l2 + LANE_W
    return l0, l1, l2, l3

  @staticmethod
  def faint_line(lines, d, right: bool):
    """y at d of our lane's right / left line, however unsure the model is. None = no such line."""
    return _interp_line(lines[2 if right else 1], d) if len(lines) >= 4 else None

  @staticmethod
  def classify(y, b):
    l0, l1, l2, l3 = b
    if l1 <= y <= l2:
      return "own", min(y - l1, l2 - y)
    if l0 <= y < l1:
      return "left", l1 - y          # distance to our lane's left line
    if l2 < y <= l3:
      return "right", y - l2
    return None, 0.0

  # ---- main --------------------------------------------------------------------------------------------------
  def update(self, t: float, v_ego: float, tracks, lines, probs, lead, lc_state: str, lc_dir: str):
    """tracks: iterable of (id, dRel, yRel, vLead, aLeadK). lines: 4 x (x[], y[]) model lane lines.
    lead: (status, dRel, vLead, radarTrackId). lc_state/lc_dir: 'off'/'pre'/'start'/'finish', 'left'/'right'/'none'.
    Returns the records produced this call (also queued in self.out)."""
    recs = []
    seen = set()
    live_cut = None             # sideradar-se: (d, vL, side, edge) of the neighbour car moving into our lane now
    live_risk = None            # cutin2-se: (d, vL) of the nearest slower, braking neighbour car ahead
    lanes: dict[str, list] = {"left": [], "right": [], "own": []}
    # lclock-se: follow the boundary line through the lane change
    lc_on = lc_state in ("pre", "start", "finish") and lc_dir in ("left", "right")
    prev_state, prev_dir = self.lc_key
    self.lc_key = (lc_state, lc_dir)
    if not lc_on or lc_dir != prev_dir or (lc_state == "pre" and prev_state != "pre"):
      # chainline-se: a new change (blinker still on after the last one, or the other side) starts from its own line
      self.lc_line, self.lc_crossed, self.lc_jump = None, False, 0
    if lc_on:
      bn = self.lane_bounds(lines, probs, LC_LINE_D)
      if bn is not None:
        before = bn[2] if lc_dir == "right" else bn[1]           # the line we will cross
        after = bn[1] if lc_dir == "right" else bn[2]            # where it sits once the model re-indexes
        if self.lc_line is None:
          self.lc_line = before
        da, db = abs(after - self.lc_line), abs(before - self.lc_line)
        if not self.lc_crossed and da < db and da < 1.0:
          self.lc_crossed = True
        ahead = self.lc_line - before if lc_dir == "right" else before - self.lc_line   # + = the way we are moving
        self.lc_jump = 0 if self.lc_crossed or (db < LC_FAINT_STEP and ahead > -LC_FAINT_BACK) else self.lc_jump + 1
        if self.lc_jump == 0 or self.lc_jump >= LC_JUMP_LOOKS:
          self.lc_line, self.lc_jump = (after if self.lc_crossed else before), 0
      elif self.lc_line is not None:
        faint = self.faint_line(lines, LC_LINE_D, (lc_dir == "right") != self.lc_crossed)
        ahead = 0.0 if faint is None else (self.lc_line - faint if lc_dir == "right" else faint - self.lc_line)
        if faint is not None and -LC_FAINT_BACK < ahead < LC_FAINT_STEP:
          self.lc_line = faint
    lead_id_now = int(lead[3]) if lead[0] else -1
    lead_geo = None
    trace: list = []            # lanetrace-se
    slow_there = False         # something slow or standing in the lane we want: no gas toward it (never a brake by itself)
    for tid, d, y_rel, v_lead, a_lead in tracks:
      if lc_on and 0.0 < d <= LIVE_LC_D_MAX and math.isfinite(v_lead) and v_lead < MIN_MOVING_V:
        b = self.lane_bounds(lines, probs, d)
        lane, edge = self.classify(-y_rel, b) if b is not None else (None, 0.0)
        slow_there = slow_there or (lane == ("own" if self.lc_crossed else lc_dir) and 0.4 < edge < LANE_W - 0.4)
      if not (0.0 < d <= MAX_D) or not math.isfinite(v_lead) or v_lead < MIN_MOVING_V:
        continue
      b = self.lane_bounds(lines, probs, d)
      if b is None:
        continue
      y = -y_rel
      if tid == lead_id_now:
        lead_geo = (d, y, b)
      lane, edge = self.classify(y, b)
      if d <= TRACE_D_MAX and (lane == "own" or (lane in ("left", "right") and edge <= TRACE_EDGE_M)):
        # lanetrace-se: [id, d, past-left-line m, past-right-line m, vLead]; both signed, + = outside that line
        trace.append([int(tid), round(d, 1), round(b[1] - y, 2), round(y - b[2], 2), round(v_lead, 1)])
      if lane is None:
        continue
      seen.add(tid)
      lanes[lane].append((d, v_lead, a_lead, tid, edge))
      prev = self.lane_of.get(tid)
      if lane in ("left", "right"):
        self.lane_of[tid] = (lane, t)
      elif prev is not None and lane == "own" and t - prev[1] > 3.0:
        self.lane_of.pop(tid, None)
      h = self.hist.setdefault(tid, [])
      h.append((t, edge if lane != "own" else -edge))
      while h and t - h[0][0] > LATV_WINDOW_S:
        h.pop(0)
      # cut-in warning: neighbour car close to / over our line and moving toward it
      latv = 0.0
      if len(h) >= 3 and h[-1][0] - h[0][0] > 0.5:
        latv = -(h[-1][1] - h[0][1]) / (h[-1][0] - h[0][0])        # + = moving toward our lane
      moving_in = (edge < CUTIN_EDGE_M and latv > CUTIN_LATV) or (edge < CUTIN_EDGE_FAST_M and latv > CUTIN_LATV_FAST)
      if lane in ("left", "right") and d <= LIVE_D_MAX and moving_in:
        # cutsure-se: a car at the line goes before a nearer one that only seems to drift
        if live_cut is None or (edge >= CUTIN_SURE_M, d) < (live_cut[3] >= CUTIN_SURE_M, live_cut[0]):
          live_cut = (d, v_lead, 0 if lane == "left" else 1, edge)
      if lane in ("left", "right") and d <= RISK_D_MAX and v_lead < v_ego - RISK_SLOWER and a_lead < RISK_DECEL:
        if live_risk is None or d < live_risk[0]:
          live_risk = (d, v_lead, 0 if lane == "left" else 1)
      if lane in ("left", "right") and d <= CUTIN_D_MAX and t - self.last_warn.get(tid, -1e9) > CUTIN_COOLDOWN_S:
        if moving_in:
          r = {"t": round(t, 2), "ev": "cutin", "id": tid, "side": lane, "d": round(d, 1), "edge": round(edge, 2),
               "latv": round(latv, 2), "vL": round(v_lead, 2), "aL": round(a_lead, 2), "v": round(v_ego, 2),
               "lead_d": round(lead[1], 1) if lead[0] else None, "lead_vL": round(lead[2], 2) if lead[0] else None}
          self.warned[tid] = r
          self.last_warn[tid] = t
          recs.append(r)
    for tid in list(self.hist):
      if tid not in seen and (not self.hist[tid] or t - self.hist[tid][-1][0] > 2.0):
        self.hist.pop(tid, None)

    # did a warned car become the lead?
    lead_id = int(lead[3]) if lead[0] else -1
    for tid, w in list(self.warned.items()):
      if lead_id == tid:
        recs.append({"t": round(t, 2), "ev": "cutin_hit", "id": tid, "early_s": round(t - w["t"], 2),
                     "d": round(lead[1], 1), "vL": round(lead[2], 2), "v": round(v_ego, 2)})
        self.warned.pop(tid)
      elif t - w["t"] > CUTIN_FOLLOW_S:
        recs.append({"t": round(t, 2), "ev": "cutin_miss", "id": tid})
        self.warned.pop(tid)
    if lead_id >= 0 and lead_id != self.last_lead_id and lead_id not in self.warned:
      prev = self.lane_of.get(lead_id)
      if prev is not None and t - prev[1] < 3.0 and t - self.last_warn.get(lead_id, -1e9) > CUTIN_FOLLOW_S:
        recs.append({"t": round(t, 2), "ev": "cutin_nowarn", "id": lead_id, "from": prev[0], "d": round(lead[1], 1),
                     "vL": round(lead[2], 2), "v": round(v_ego, 2)})
    self.last_lead_id = lead_id

    # sideradar-se live state for the planner
    live_lc, live_lcc = None, None
    if lc_state in ("pre", "start", "finish") and lc_dir in ("left", "right"):   # whole change: keep tracking it
      stage = {"pre": 0, "start": 1, "finish": 2}[lc_state]
      # lcfaint-se: never "finish" (2: match speed, up to -1.0). In 124 logged changes the crossing was seen in 5; now that it
      # is seen, 3 of them would have got -1.0 for the car in the new lane. Lift-off at most here, braking is the planner's.
      stage = min(stage, 1)
      near = [c for c in lanes["own" if self.lc_crossed else lc_dir] if c[0] <= LIVE_LC_D_MAX]
      if near:
        c = min(near)
        if not (self.lc_crossed and lc_dir == "left" and c[1] < v_ego - 0.5):   # out to the left: the planner's own lead now
          live_lc = (c[0], c[1], stage)
      elif not slow_there and self.lane_bounds(lines, probs, 40.0) is not None:
        live_lcc = stage                               # lcboost-se: target lane seen and empty within 70 m
    ours = lc_on and not self.lc_crossed
    self.not_ours = tuple(c[3] for c in lanes[lc_dir] if c[0] > NOT_OURS_T * v_ego and c[4] > CUTIN_EDGE_M) if ours else ()
    self.not_ours_t = t
    # lclock-se: lead in neither the lane we leave nor the one we go to (clearly past a line)
    loff = None
    if lc_on and lead_geo is not None and LOFF_D_MIN <= lead_geo[0] <= LOFF_D_MAX:
      d, y, (l0, l1, l2, l3) = lead_geo
      if lc_dir == "right":
        lo, hi = (l0, l2) if self.lc_crossed else (l1, l3)   # old + new lane
      else:
        lo, hi = (l1, l3) if self.lc_crossed else (l0, l2)
      if y < lo - LOFF_MARGIN or y > hi + LOFF_MARGIN:
        loff = round(d, 1)
    self.live = {"cut": live_cut, "lc": live_lc, "risk": live_risk, "lcc": live_lcc, "loff": loff,
                 "dir": lc_dir if lc_state in ("pre", "start", "finish") else None, "over": bool(lc_on and self.lc_crossed)}

    # lane change: the target lane's nearest car ahead
    if lc_state in ("pre", "start") and lc_dir in ("left", "right") and t - self.last_lc_t >= LC_PERIOD_S:
      self.last_lc_t = t
      cars = sorted(lanes[lc_dir])
      r = {"t": round(t, 2), "ev": "lc", "dir": lc_dir, "state": lc_state, "v": round(v_ego, 2), "n": len(cars)}
      if cars:
        d, vl, al, tid, _ = cars[0]
        room = d - (STOP_DISTANCE + GAP_T * vl)
        if vl < v_ego:
          a = -((v_ego - vl) ** 2) / (2.0 * max(room, 5.0))
        else:
          a = min(0.8, (vl - v_ego) / 3.0)
        r.update({"id": tid, "d": round(d, 1), "vL": round(vl, 2), "aL": round(al, 2), "a_match": round(max(a, -3.0), 2),
                  "speeds": [round(c[1], 1) for c in cars[:4]]})
      own = sorted(lanes["own"])
      if own:
        r["own_d"], r["own_vL"] = round(own[0][0], 1), round(own[0][1], 2)
      recs.append(r)

    self.out.extend(recs)
    if trace and t - self.trace_t >= TRACE_PERIOD_S - 1e-3:   # lanetrace-se
      self.trace_t = t
      self.trace_out.append(json.dumps({"t": round(t, 2), "v": round(v_ego, 2), "lead": lead_id_now,
                                        "lc": (lc_state + "-" + lc_dir) if lc_on else "", "c": trace},
                                       separators=(",", ":")))
    return recs

  def flush(self) -> None:
    if self.trace_out:                       # lanetrace-se
      try:
        try:
          if os.path.getsize(self.trace_path) > TRACE_MAX_BYTES:
            os.replace(self.trace_path, self.trace_path + ".1")
        except OSError:
          pass
        with open(self.trace_path, "a") as f:
          f.write("\n".join(self.trace_out) + "\n")
      except OSError:
        pass
      self.trace_out = []
    if not self.out:
      return
    try:
      try:
        if os.path.getsize(self.path) > LOG_MAX_BYTES:
          os.replace(self.path, self.path + ".1")
      except OSError:
        pass
      with open(self.path, "a") as f:
        for r in self.out:
          f.write(json.dumps(r) + "\n")
    except OSError:
      pass
    self.out = []
