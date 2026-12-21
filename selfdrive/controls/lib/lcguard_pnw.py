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
LCG_MIN_GAP = 0.8         # s
LCG_MIN_TTC = 4.0         # s
LCG_MIN_V = 15.0          # m/s

OT_MIN_V = 15.0           # m/s
OT_MIN_T = 0.8            # s gap kept to the car being overtaken
OT_K = 1.3                # margin on the kinematic decel
OT_BASE = 0.15            # m/s^2 mildest floor
OT_MIN_ROOM = 3.0         # m
OT_LEAD_SLOWING = -1.0    # m/s^2: a lead slowing harder than this gets normal following
STOP_DISTANCE = 6.0       # m, long_mpc STOP_DISTANCE


def _f(x) -> float:
  return float(x)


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

  def a_lead(self, lead, v_ego: float, in_window: bool, dt: float) -> float | None:
    """Replacement aLeadK, or None to keep the lead as it is."""
    try:
      if lead is None or not bool(lead.status):
        self.hard_s = 0.0
        return None
      d, vl, al = _f(lead.dRel), _f(lead.vLead), _f(lead.aLeadK)
    except (AttributeError, TypeError, ValueError):
      return None
    if not all(math.isfinite(x) for x in (d, vl, al)):
      return None
    self.hard_s = self.hard_s + dt if al < LCG_A_CLAMP else 0.0
    if not in_window or v_ego < LCG_MIN_V or al >= LCG_A_CLAMP or self.hard_s >= LCG_CONFIRM_S:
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


def overtake_floor(lead, v_ego: float, blinker_left: bool, blinker_right: bool,
                   blocked_left: bool, blocked_right: bool) -> float | None:
  """Braking floor (m/s^2, negative) while signalling to pass a slower lead, or None."""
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
  return -max(OT_BASE, OT_K * closing * closing / (2.0 * room))
