"""lcguard-se + overtake-se: two lane-change fixes for the longitudinal planner.

lcguard: while the camera pans to the new lane, the vision lead's aLeadK spikes to -2..-4 m/s^2 and
rebounds to +2..+4 within ~2 s while vLead barely moves (2026-12-21: 18 of 53 lane changes, 11 with
an obvious rebound; openpilot braked down to -2.8 and the driver pressed the gas in most of them).
Inside the lane-change window the lead's deceleration is clamped to LCG_A_CLAMP unless it is
believable: it has lasted LCG_CONFIRM_S, or the lead is already close (gap < LCG_MIN_GAP s or time to
contact < LCG_MIN_TTC s). Distance and lead speed are never touched, so real closing still brakes.

overtake: with the blinker on (and that side not blocked), lead braking is held to what keeps at
least OT_MIN_T s to a steady slower lead -- the driver is leaving that car, not following it
(2026-12-21: 14 gas presses with the blinker already on).
"""
import math

LCG_WINDOW_S = 2.0        # s after the lane change ends that the clamp still applies
LCG_A_CLAMP = -1.0        # m/s^2
LCG_CONFIRM_S = 1.5       # s a hard lead decel must persist to be believed
LCG_MIN_GAP = 1.0         # s (0.8 hid real braking at 90 km/h, 28 m: 5 km/h impact; same comfort)
LCG_MIN_TTC = 4.0         # s
LCG_MIN_V = 15.0          # m/s
# lcguard2-se (2026-12-24, closed-loop test with a lead lost for 1 s in the middle of a lane change): losing the track
# restarted the 1.5 s confirmation, so real -3 m/s^2 braking stayed hidden and we hit at 19 km/h instead of stopping.
# The false spikes leave the lead's SPEED almost unchanged, so a real speed drop is proof enough, also across a gap.
LCG_DROP_V = 2.5          # m/s the lead has slowed within LCG_DROP_S: the deceleration is real
LCG_DROP_S = 3.0          # s
LCG_RADAR_S = 0.3         # s a hard decel must persist on one and the same radar track (the spikes are the camera's)
LCG_SEEN_S = 3.0          # s a radar track's top speed is remembered while another one is the lead (it may come back)
LCG_LOST_S = 1.5          # s a lost track keeps its history
SAME_D, SAME_V = 2.5, 1.5 # m, m/s: a new radar number this near the old one is the same car (a track can be renumbered)

OT_MIN_V = 15.0           # m/s
OT_MIN_T = 0.8            # s gap kept to the car being overtaken
OT_K = 1.3                # margin on the kinematic decel
OT_BASE = 0.15            # m/s^2 mildest floor
OT_MIN_ROOM = 3.0         # m
OT_LEAD_SLOWING = -1.0    # m/s^2: a lead slowing harder than this gets normal following
STOP_DISTANCE = 6.0       # m, long_mpc STOP_DISTANCE


def _f(x) -> float:
  return float(x)


def track_id(lead) -> int:
  """The radar track of a lead, -1 when only the camera sees it (or it is unknown)."""
  try:
    return int(lead.radarTrackId) if bool(lead.radar) else -1
  except (AttributeError, TypeError, ValueError):
    return -1


class _LeadView:
  """Read-only stand-in for a radarState lead with a replaced aLeadK."""

  def __init__(self, lead, a_lead: float) -> None:
    self._lead = lead
    self.aLeadK = a_lead

  def __getattr__(self, name):
    return getattr(self._lead, name)


class _RadarView:
  def __init__(self, rs, lead_one, lead_two) -> None:
    self._rs = rs
    self.leadOne = lead_one
    self.leadTwo = lead_two

  def __getattr__(self, name):
    return getattr(self._rs, name)


class _Clamp:
  def __init__(self) -> None:
    self.hard_s = 0.0
    self.lost_s = 0.0
    self.v_ref = 0.0          # this car's recent top speed, forgotten at LCG_DROP_V per LCG_DROP_S
    self.d = None             # its last distance
    self.vl = 0.0             # and speed
    self.id = -1              # its radar track
    self.same_s = 0.0         # s of hard decel on that track
    self.t = 0.0
    self.seen: dict[int, tuple[float, float]] = {}   # radar track -> (when, recent top speed)

  def a_lead(self, lead, v_ego: float, in_window: bool, dt: float) -> float | None:
    """Replacement aLeadK, or None to keep the lead as it is."""
    self.t += dt
    try:
      if lead is None or not bool(lead.status):
        self.lost_s += dt
        if self.lost_s >= LCG_LOST_S:
          self.hard_s = self.v_ref = 0.0
          self.d = None
        return None
      d, vl, al = _f(lead.dRel), _f(lead.vLead), _f(lead.aLeadK)
    except (AttributeError, TypeError, ValueError):
      return None
    if not all(math.isfinite(x) for x in (d, vl, al)):
      return None
    tid = track_id(lead)
    known = tid >= 0 and self.id >= 0
    if (known and tid != self.id and not (self.d is not None and abs(d - self.d) < SAME_D and abs(vl - self.vl) < SAME_V)) or (not (known and tid == self.id) and self.d is not None and
                                      abs(d - self.d) > max(5.0 + 5.0 * self.lost_s, 0.1 * d)):   # another car: no speed history
      when, top = self.seen.get(tid, (-1e9, 0.0))
      self.v_ref = top - LCG_DROP_V / LCG_DROP_S * (self.t - when) if self.t - when < LCG_SEEN_S else 0.0
    self.same_s = self.same_s + dt if known and al < LCG_A_CLAMP and abs(vl - self.vl) < SAME_V and \
      (tid == self.id or (self.d is not None and abs(d - self.d) < SAME_D)) else 0.0
    self.id, self.vl = tid, vl
    self.d, self.lost_s = d, 0.0
    self.v_ref = max(self.v_ref - LCG_DROP_V / LCG_DROP_S * dt, vl)
    if tid >= 0:
      self.seen[tid] = (self.t, self.v_ref)
      if len(self.seen) > 8:
        self.seen = {i: x for i, x in self.seen.items() if self.t - x[0] < LCG_SEEN_S}
    self.hard_s = self.hard_s + dt if al < LCG_A_CLAMP else 0.0
    if not in_window or v_ego < LCG_MIN_V or al >= LCG_A_CLAMP or self.hard_s >= LCG_CONFIRM_S or \
       self.v_ref - vl > LCG_DROP_V or self.same_s >= LCG_RADAR_S:
      return None
    gap = (d - STOP_DISTANCE) / max(v_ego, 1.0)
    closing = v_ego - vl
    ttc = (d - STOP_DISTANCE) / closing if closing > 0.1 else math.inf
    if gap < LCG_MIN_GAP or ttc < LCG_MIN_TTC:
      return None
    return LCG_A_CLAMP


class LaneChangeLeadGuard:
  def __init__(self) -> None:
    self.window = 0.0
    self.one = _Clamp()
    self.two = _Clamp()
    self.active = False

  def update(self, radar_state, lane_changing: bool, v_ego: float, dt: float):
    """Returns the radarState to plan with (the original object when nothing is clamped)."""
    self.window = LCG_WINDOW_S if lane_changing else max(self.window - dt, 0.0)
    in_window = lane_changing or self.window > 0.0
    try:
      l1, l2 = radar_state.leadOne, radar_state.leadTwo
    except AttributeError:
      self.active = False
      return radar_state
    a1 = self.one.a_lead(l1, v_ego, in_window, dt)
    a2 = self.two.a_lead(l2, v_ego, in_window, dt)
    self.active = a1 is not None
    if a1 is None and a2 is None:
      return radar_state
    return _RadarView(radar_state,
                      l1 if a1 is None else _LeadView(l1, a1),
                      l2 if a2 is None else _LeadView(l2, a2))


OT_LC_T = 3.0             # s, otlc-se: moving over takes about this long; a car we reach later than that is left behind


def overtake_floor(lead, v_ego: float, blinker_left: bool, blinker_right: bool,
                   blocked_left: bool, blocked_right: bool, changing: bool = False) -> float | None:
  """Braking floor (m/s^2, negative) while signalling to pass a slower lead, or None.
  changing: the lane change is under way in the signalled direction (blinker may already be off)."""
  if blinker_left == blinker_right:                      # none, or hazards
    return None
  if (blinker_left and blocked_left) or (blinker_right and blocked_right):
    return None
  try:
    if lead is None or not bool(lead.status):
      return None
    d, vl, al = _f(lead.dRel), _f(lead.vLead), _f(lead.aLeadK)
  except (AttributeError, TypeError, ValueError):
    return None
  if not all(math.isfinite(x) for x in (v_ego, d, vl, al)) or v_ego < OT_MIN_V or al < OT_LEAD_SLOWING:
    return None
  room = d - (OT_MIN_T * vl + STOP_DISTANCE)
  if room < OT_MIN_ROOM:
    return None
  closing = max(v_ego - vl, 0.0)
  # otlc-se (A7 16:47:22): while moving out past a truck 78 m ahead (130 vs 96 km/h) the planner braked -1.0 for it
  # right after the lift-off gas: brake-gas-brake. We are out of its lane before we would reach it -> mildest only.
  if changing and closing > 0.0 and room / closing >= OT_LC_T:
    return -OT_BASE
  return -max(OT_BASE, OT_K * closing * closing / (2.0 * room))


# passhold-se (driver 2026-12-23): "the speed must not dip before the car is out". Logs of 2026-12-22: 34 of 58 left lane
# changes with openpilot dipped below -0.4 m/s^2, mostly 2-4 s in, for the car being left behind. While moving out left
# the speed is held as long as the gap at the end of the move is still fine, whichever lane that lead is in.
PH_OUT_S = 4.0            # s from the blinker until we are out of the lane
PH_MIN_OUT_S = 1.5        # s, always looked ahead at least this far
PH_GAP_T, PH_GAP_M = 0.5, 3.4   # s, m: the gap left when we are out
PH_RAW_T = 2.0            # s: nearer than this the unfiltered lead must allow it too (lcguard hides a sudden brake)
PH_KEEP_T = 0.3           # s: and this much gap must be left once the speeds match
PH_LOST_S = 1.0           # s: a lead that was too close and drops out of sight is not forgotten at once
PH_SAME_M = 10.0          # m: a car this near the last "too close" one is that car
PH_MAX_DECEL = 1.5        # m/s^2: and matching its speed from there must still be this easy (the change may be aborted)


class PassHold:
  """True while the speed may be held (no braking for the leads) because we are moving out to the left."""
  def __init__(self) -> None:
    self.reset()

  def reset(self) -> None:
    self.t = 0.0
    self.tight = 0.0          # s the last "too close" still counts
    self.tight_d = 0.0        # m, that car's last distance
    self.tight_id = -1        # and its radar track

  def update(self, leads, v_ego: float, blinker_left: bool, blinker_right: bool, blocked_left: bool, changing_left: bool,
             dt: float, raw=()) -> bool:
    out_s = max(PH_OUT_S - (self.t if changing_left else 0.0), PH_MIN_OUT_S)
    look = list(leads) + [lead for lead in raw if lead.status and lead.dRel < PH_RAW_T * v_ego]
    bad = [lead for lead in look if not self._clear(lead, v_ego, out_s)]
    clear = not bad
    if bad:
      self.tight = PH_LOST_S
      near = min(bad, key=lambda lead: float(getattr(lead, "dRel", 0.0)))
      self.tight_d, self.tight_id = float(getattr(near, "dRel", 0.0)), track_id(near)
    elif any(getattr(lead, "status", False) and self._same(lead) for lead in leads):
      self.tight = 0.0                                     # the same car, and it is fine now
    else:
      self.tight = max(self.tight - dt, 0.0)               # it vanished: another car further ahead proves nothing
    if not (blinker_left or changing_left) or blinker_right or not math.isfinite(v_ego) or v_ego < OT_MIN_V:
      self.t = 0.0
      return False
    self.t = self.t + dt if changing_left else 0.0         # waiting with the blinker on: the whole move is still ahead
    return not blocked_left and clear and self.tight <= 0.0

  def _same(self, lead) -> bool:
    tid = track_id(lead)
    return tid == self.tight_id if tid >= 0 and self.tight_id >= 0 else abs(lead.dRel - self.tight_d) < PH_SAME_M

  @staticmethod
  def _clear(lead, v: float, t: float) -> bool:
    try:
      if lead is None or not bool(lead.status):
        return True
      d, vl, al = _f(lead.dRel), _f(lead.vLead), min(_f(lead.aLeadK), 0.0)
    except (AttributeError, TypeError, ValueError):
      return False
    if not all(math.isfinite(x) for x in (d, vl, al)) or al < OT_LEAD_SLOWING:
      return False
    vl_end = max(vl + al * t, 0.0)
    left = d + (0.5 * (vl + vl_end) - v) * t - PH_GAP_M
    closing = max(v - vl_end, 0.0)
    return left >= PH_GAP_T * v and closing * closing <= 2.0 * PH_MAX_DECEL * (left - PH_KEEP_T * vl_end)


# farlead-se (driver 2026-12-22): the camera-only lead speed is unreliable beyond ~70 m. Logs from the A7: right after
# a lane change (and under a viaduct) a car 70-100 m ahead got vRel -15..-25 km/h while the distance to it was
# GROWING, and the planner braked 0.3-0.9 m/s^2 for 2-3 s -- the driver answered with the throttle. For a far lead
# this never plans with a closing speed the measured distance contradicts:
#   * just after the lead jumped (a new car, FL_NEW_S): no closing at all, unless the model's own TTC is short;
#   * otherwise: closing speed = the smaller of the model's and the distance-rate's (both must say "closing").
# It only ever makes the lead faster (less braking), and only beyond FL_MIN_D with a TTC above FL_MIN_TTC.
FL_MIN_D = 70.0           # m
FL_MIN_TTC = 6.0          # s: below this (model closing speed) the lead is believed as is
FL_NEW_S = 1.0            # s a newly appeared lead (a different car) is not braked for
FL_JUMP_M = 25.0          # m (or FL_JUMP_FRAC of the distance) change in one tick = a different car
FL_JUMP_FRAC = 0.30
FL_RATE_S = 3.0           # s window for the distance trend (least squares: the far camera distance jitters 10-20 m)
FL_MIN_SPAN = 1.0         # s of history before the trend is used
FL_TRUST_CLOSING = 1.5    # m/s: the distance shrinks this fast -> the model's closing speed is believed in full
FL_USE_RATE = 3.0         # m/s per s: how fast the closing speed used may grow (more braking)
FL_USE_DOWN = 1.0         # m/s per s: how fast it may shrink (braking released slowly: no on/off pulses)
FL_MIN_V = 15.0           # m/s
FL_GAP_S = 0.5            # s: the model may lose the lead this long and it is still the same car (fargap-se)
FL_BELIEVE = 0.8          # m/s^2 of braking needed at the model's own closing speed: from here on it is always believed
# farlead2-se (2026-12-22 11:38): the first version reset on every 8 m distance step. A car 110 m ahead jitters
# 85 <-> 102 m in the far field, so it was "new" nearly all the time and got no closing speed at all while we
# closed on it at 15 km/h; the braking then came late and hard (-1.36 m/s^2 at 25 m). Now: a 3 s trend that the
# jitter cannot fool, a reset only for a real jump, and the filter only acts while the distance is NOT shrinking.
# farlead3-se (11:46): the trust switch flipped with the trend (jitter around 0) -> braking pulsed -0.58/-0.22/-0.6.
# Now the share of the model's closing speed grows with the measured shrink rate (0 at 0, all at FL_TRUST_CLOSING)
# and the value used is rate limited.


def _slope(hist) -> float:
  n = len(hist)
  mt = sum(t for t, _ in hist) / n
  md = sum(d for _, d in hist) / n
  den = sum((t - mt) ** 2 for t, _ in hist)
  return 0.0 if den <= 0.0 else sum((t - mt) * (d - md) for t, d in hist) / den


class _SpeedView:
  """Read-only stand-in for a radarState lead with a replaced vLead/vRel."""

  def __init__(self, lead, v_lead: float, v_ego: float) -> None:
    self._lead = lead
    self.vLead = v_lead
    self.vLeadK = v_lead
    self.vRel = v_lead - v_ego

  def __getattr__(self, name):
    return getattr(self._lead, name)


class FarLeadFilter:
  def __init__(self) -> None:
    self.hist: list[tuple[float, float]] = []   # (t, dRel)
    self.t = 0.0
    self.seen_t = -1e9                         # last tick with a lead (fargap-se)
    self.new_until = 0.0
    self.active = False
    self.use = None                            # closing speed used last tick (m/s), None = not filtering

  def update(self, radar_state, v_ego: float, dt: float):
    self.t += dt
    self.active = False
    try:
      lead = radar_state.leadOne
      ok = bool(lead.status)
      d, vl = _f(lead.dRel), _f(lead.vLead)
    except (AttributeError, TypeError, ValueError):
      self.hist = []
      return radar_state
    if not ok or not math.isfinite(d) or not math.isfinite(vl) or not math.isfinite(v_ego):
      if self.t - self.seen_t > FL_GAP_S:
        self.hist = []
      return radar_state
    if self.t - self.seen_t > FL_GAP_S:
      self.hist = []
    self.seen_t = self.t
    if getattr(lead, "radar", False) is True:
      # radarse: a radar-measured lead has a true closing speed -- the vision-noise filter is not needed
      self.hist = []
      self.use = None
      return radar_state
    if self.hist and abs(d - self.hist[-1][1]) > max(FL_JUMP_M, FL_JUMP_FRAC * self.hist[-1][1]):
      self.hist = []
    if not self.hist:
      self.new_until = self.t + FL_NEW_S       # a different car (or the first sight)
    self.hist.append((self.t, d))
    while self.hist and self.hist[0][0] < self.t - FL_RATE_S:
      self.hist.pop(0)
    closing = v_ego - vl                       # model, m/s (> 0 = closing)
    if d < FL_MIN_D or v_ego < FL_MIN_V or closing <= 0.0 or d / closing < FL_MIN_TTC or \
       closing * closing > 2.0 * FL_BELIEVE * max(d - STOP_DISTANCE - max(vl, 0.0), 5.0):
      self.use = None
      return radar_state
    if self.t < self.new_until:
      target = 0.0
    elif self.hist[-1][0] - self.hist[0][0] < FL_MIN_SPAN:
      target = closing if self.use is None else self.use
    else:
      share = min(1.0, max(0.0, -_slope(self.hist) / FL_TRUST_CLOSING))   # 0 = not shrinking, 1 = clearly shrinking
      target = closing * share
    prev = closing if self.use is None else self.use
    use = min(closing, max(0.0, prev + min(max(target - prev, -FL_USE_DOWN * dt), FL_USE_RATE * dt)))
    if self.t < self.new_until and self.use is None:
      use = 0.0                                # a new far car: start from no braking
    self.use = use
    if use >= closing - 0.1:
      return radar_state
    self.active = True
    return _RadarView(radar_state, _SpeedView(lead, v_ego - use, v_ego), radar_state.leadTwo)



# calmfollow-se (driver 2026-12-22 11:49): with Xtra (1.0 s) at 130 km/h behind a car that varies its speed by a couple
# of km/h, the planner alternated -0.2..-0.3 m/s^2 braking, ~0 and +0.1..+0.5 every few seconds, and the Tesla
# (DAS_setSpeed flips between 0 and max with the sign of the request) made each brake phase a noticeable "dutt".
# In STEADY following only (gap 0.8..1.6x t_follow, not closing, lead not braking, small requests) the request is
# low-passed (CF_TAU) and small values inside +-CF_DEAD become an exact 0 (hold). Anything firmer passes at once:
# a request CF_SNAP below the smoothed one, a closing speed, a braking lead or a short gap ends the calm mode.
CF_TAU = 1.5              # s
CF_DEAD = 0.10            # m/s^2
CF_SNAP = 0.30            # m/s^2: the raw request this much firmer (more braking) -> raw at once
CF_MIN_A = -0.6           # m/s^2: requests below this are never calmed
CF_MIN_D = 15.0           # m
CF_MAX_D = 80.0           # m
CF_MIN_V = 15.0           # m/s
CF_MAX_CLOSING = 1.5      # m/s
CF_LEAD_BRAKE = -1.0      # m/s^2
CF_GAP = (0.8, 1.6)       # x t_follow


class CalmFollow:
  def __init__(self) -> None:
    self.a = None
    self.active = False

  def update(self, lead, v_ego: float, a_raw: float, t_follow: float, dt: float) -> float:
    self.active = False
    try:
      ok = bool(lead.status)
      d, vl, al = _f(lead.dRel), _f(lead.vLead), _f(lead.aLeadK)
    except (AttributeError, TypeError, ValueError):
      ok = False
    calm = (ok and all(math.isfinite(x) for x in (d, vl, al, v_ego, a_raw, t_follow)) and t_follow > 0.0
            and CF_MIN_D <= d <= CF_MAX_D and v_ego >= CF_MIN_V and v_ego - vl < CF_MAX_CLOSING
            and al > CF_LEAD_BRAKE and a_raw > CF_MIN_A
            and CF_GAP[0] * t_follow <= d / max(v_ego, 1.0) <= CF_GAP[1] * t_follow)
    if not calm or self.a is None:
      self.a = a_raw
      if not calm:
        return a_raw
    if a_raw < self.a - CF_SNAP:
      self.a = a_raw                           # firmer braking wanted: at once
    else:
      self.a += (a_raw - self.a) * min(1.0, dt / CF_TAU)
    out = min(self.a, max(a_raw, 0.0))         # never gas while the planner asks to slow
    if -CF_DEAD < out < CF_DEAD:
      out = 0.0
    self.active = abs(out - a_raw) > 0.01
    return out


# rightcoast-se (driver 2026-12-22): moving RIGHT is usually into a slower lane, but openpilot kept accelerating
# through the lane change toward the set speed. From the right blinker (preLaneChange) through the lane change and
# RC_HOLD_S after it, positive accel is capped at RC_COAST_A (lift off, roll); after that the planner decides again
# for the new lane. Braking is never limited, and the gas pedal ends it at once.
RC_COAST_A = -0.1         # m/s^2, ceiling while coasting into the right lane
RC_HOLD_S = 2.0           # s the coast lasts after the lane change has ended
RC_MIN_V = 15.0           # m/s (54 km/h): not in town


# coastfree-se (driver 2026-12-29): once over the line, and the new lane is empty (70 m) or its car is faster: no more coast.
RC_LEAD_D = 70.0          # m, a slower lead (also one only the camera sees) nearer than this keeps the coast


def right_lane_free(info, v_ego: float, now: float, lead=None) -> bool:
  """info: mem-param SideRadar (radard). True only when it says so now. lead: radarState.leadOne."""
  try:
    if lead is not None and lead.status and float(lead.dRel) < RC_LEAD_D and float(lead.vLead) < v_ego + 0.5:
      return False
    if not isinstance(info, dict) or not 0.0 <= now - float(info["t"]) <= 0.5 or info.get("dir") != "right" or not info.get("over"):
      return False
    lc = info.get("lc")
    if lc:
      return float(lc[1]) > v_ego + 0.5
    return info.get("lcc") is not None and not info.get("risk") and not info.get("cut")
  except (KeyError, TypeError, ValueError, IndexError, AttributeError):
    return False


class RightLaneCoast:
  def __init__(self) -> None:
    self.hold = 0.0
    self.free = False                          # this change: the new lane was seen free
    self.active = False

  def update(self, changing_right: bool, v_ego: float, gas_pressed: bool, dt: float, free: bool = False) -> float | None:
    """Accel ceiling (m/s^2) or None. changing_right: the right blinker/lane change is on (pre/start/finish).
    free: right_lane_free() now."""
    self.free = changing_right and free
    if self.free or gas_pressed or not math.isfinite(_f(v_ego)) or _f(v_ego) < RC_MIN_V:
      self.hold = 0.0
    elif changing_right:
      self.hold = RC_HOLD_S
    else:
      self.hold = max(self.hold - max(_f(dt), 0.0), 0.0)
    self.active = self.hold > 0.0
    return RC_COAST_A if self.active else None
