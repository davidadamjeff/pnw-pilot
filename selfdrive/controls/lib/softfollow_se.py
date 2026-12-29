"""softfollow-se (2026-12-24): one rule for how softly we may brake behind a lead, instead of four floors stacked with max().

Why: softapproach, queuesoft, matchfloor and calmfollow each allowed softer braking in their own situation, so the softest
always won, also when the lead braked for real; and queuesoft assumed every small lead decel lasts until the lead stands
still, so noise in aLeadK became a brake tap. In 2/3 of the measured brake taps of 2026-12-22 the lead lost < 3 km/h.

How: the gap is a buffer. Each tick: the softest constant decel that keeps the gap above least_gap(v) for the next 8 s.
  * A small lead decel is taken to last HOLD_LO s, a firm one until the lead stands still.
  * A lead decel counts in full only once its speed has really dropped (or at once when it is firm, FIRM).
  * Under COAST of needed decel: just lift off. Above it the MPC may brake, never harder than needed (+ margin).
  * What is needed is never cut: from NEED_FULL up the MPC decides alone.
Only ever softens the MPC (max), so with this off or failing the MPC brakes as upstream.

Pure: no params, no clock."""
import math
from collections import deque

from openpilot.selfdrive.controls.lib.lcguard_pnw import SAME_D, SAME_V, track_id

STOP_GAP = 4.5                                    # m, planned; lands at 1.6-2.2 m after a lead's -2..-3 (driver: ~2 m)
LEAST_T_V = (20.0 / 3.6, 50.0 / 3.6, 80.0 / 3.6)  # m/s
LEAST_T = (0.25, 0.5, 0.85)                       # s, + STOP_GAP: 1.05 s at 80, 0.99 s at 120 (German fine: under 0.9 s)
HOLD_A = (0.5, 2.0)                               # m/s^2 lead decel ...
HOLD_LO, HOLD_HI = 1.5, 8.0                       # s ... is assumed to last this long
FIRM = (1.0, 2.0)                                 # m/s^2: unconfirmed lead decel counts by 0..1 between these
TREND_S = 0.8                                     # s, the lead's speed drop over this confirms its decel
COAST = 0.15                                      # m/s^2 needed: up to here lift off only
COAST_A = -0.25                                   # m/s^2, lift off
COAST_BAND_S = 0.2                                # s inside the wanted gap: full lift off
GAS_K, GAS_G = 0.4, 0.8                           # 1/s: gas toward a car that is not pulling away
# gasfade-se (driver 2026-12-29 15:06, "jerky"): this limit was on below 1.0 m/s and off above it, so the gas hopped 0.8 <-> 0.3
# several times a second behind a car right at that speed. It now fades out over GAS_FREE_DV. Never more gas than before.
GAS_FREE_DV = (1.0, 2.0)                          # m/s the lead is faster than us: full limit .. no limit
MIN_V = 1.0                                       # m/s, below: the MPC's own stop
MARGIN = 0.15                                     # share added to the needed decel
NEED_FULL = (1.8, 2.5)                            # m/s^2 needed: the floor fades out, the MPC decides
CRIT_T = 0.55                                     # s, + STOP_GAP: not planned below after a cut-in ...
CRIT_KEEP = 0.9                                   # ... and when already below: keep this share of the gap we have
RESTORE_A = 0.25                                  # m/s^2, to reopen a gap below least_gap when not closing
SOFTEN = 0.8                                      # m/s^3, how fast braking is let go
CRUISE_K, CRUISE_A = 1.5, -1.35                   # 1/s, m/s^2: braking toward the cruise / curve speed is not softened
HORIZON, DT = 8.0, 0.2


def interp(x, xs, ys):
  if x <= xs[0]:
    return ys[0]
  for i in range(1, len(xs)):
    if x <= xs[i]:
      return ys[i - 1] + (x - xs[i - 1]) / (xs[i] - xs[i - 1]) * (ys[i] - ys[i - 1])
  return ys[-1]


def cruise_brake(v_cruise: float, v_ego: float) -> float:
  """How much of the MPC's braking may be for the cruise / curve speed (m/s^2; > 0 below that speed)."""
  a = CRUISE_K * (v_cruise - v_ego)
  return max(a, CRUISE_A) if a < 0.0 else float('inf')


def least_gap(v: float) -> float:
  return STOP_GAP + interp(v, LEAST_T_V, LEAST_T) * v


def margin(v: float, d: float, vl: float, al: float, hold: float, b: float, short: float) -> float:
  """Smallest (gap - least gap) over the horizon when we brake at b and the lead at al for hold s. short: how far
  inside the least gap we may go because we already are (cut-in): shrinks to nothing as we slow to a stop."""
  t, worst, ve = 0.0, float('inf'), v
  short /= max(v, 1.0)
  while t < HORIZON:
    worst = min(worst, d - least_gap(ve) + short * ve)
    if ve <= 0.0:
      break
    v2, w2 = max(ve - b * DT, 0.0), max(vl + (al if t < hold else 0.0) * DT, 0.0)
    d += 0.5 * (vl + w2 - ve - v2) * DT
    ve, vl, t = v2, w2, t + DT
  return worst


def needed_decel(v: float, d: float, vl: float, al: float, hold: float) -> float:
  """Softest constant decel (m/s^2, 0..3.5) that keeps the least gap; 3.5 = not enough."""
  least = least_gap(v)
  crit = min(STOP_GAP + CRIT_T * v, CRIT_KEEP * d)
  short = min(max(1.5 * (least - d), 0.0), max(least - crit, 0.0))
  if margin(v, d, vl, al, hold, 0.0, short) >= 0.0:
    return 0.0
  lo, hi = 0.0, 3.5
  if margin(v, d, vl, al, hold, hi, short) < 0.0:
    return hi
  for _ in range(9):
    mid = 0.5 * (lo + hi)
    if margin(v, d, vl, al, hold, mid, short) >= 0.0:
      hi = mid
    else:
      lo = mid
  return hi


# leadjump-se (2026-12-24, closed loop): the track jumped to a car further ahead for 1 s while the real lead braked hard.
# The brake was let go at once and we hit at 5 km/h; the MPC itself keeps most of it. So nothing is softened just then.
JUMP_S, JUMP_NEED = 1.5, 1.2                       # s, m/s^2 needed when the lead became a car further ahead


# brakeveto-se (2026-12-24, second review): the lane-change floors, the lift-off cap and the gas before moving out each look
# at one lead only. With a second car braking hard ahead of it they held -0.15 (or gas) where -3.5 was needed. From this
# need on, whatever they say, we brake at least as this rule wants for the worst lead.
VETO_NEED = (1.1, 1.7)                             # m/s^2 needed: nothing .. all of it
BOOST_NEED = 0.6                                   # m/s^2 needed: no gas before moving out from here on
HARD_NEED, HARD_LOST_S = 1.2, 1.5                  # a lead that needed this much is still there for a while when it vanishes
LCB_LEAD_A, LCB_NEED, LCB_SLOWING = -3.3, 3.2, 0.15   # m/s^2, m/s^2, m/s: gas before moving out must still allow this
ESC_MORE = 0.6                                     # m/s^2 at most on top of the soft braking
ESC_DV, ESC_A, ESC_NEED = (0.1, 0.16), -3.3, (2.7, 3.1)   # share of our speed, m/s^2, m/s^2
LET_GO = 1.5                                       # m/s^3: no floor lets go of a brake faster than this
RAW_VETO = (1.2, 2.0)                              # m/s^2 of RawNeed: nothing .. all of it is braked at once
RAW_HOLD = 4.5                                     # s the lead is taken to go on braking as it does
STEP_V = 2.5                                       # m/s in one tick
GHOST_S = 1.2                                      # s
HIT_GAP, HIT_T = 2.5, 0.3                          # m, s: RawNeed keeps this much, whatever the comfort rules want
NEED_JERK = 5.0                                    # m/s^3: how fast that braking may build up
GAS_UP = 2.5                                       # m/s^3: nor does the gas come faster than this after a brake
GONE_SOFTEN = 2.5                                  # m/s^3: the car braked for has gone, another one is ahead: let go this fast


class BrakeGuard:
  """What the lane-change floors and the gas before moving out may do to the braking the leads need (planner output)."""
  def __init__(self) -> None:
    self.lost = 0.0                               # s left of a hard-braked-for lead that vanished
    self.hard = (0.0, -1)                         # its distance and radar track
    self.slow_gas = False                         # after a real brake the gas comes back gently
    self.out = 0.0

  def seen(self, lead: bool, need: float, dt: float, d: float = 0.0, tid: int = -1, other=None) -> None:
    """Every tick, before update(). lead: a lead limits now; need: the braking it needs; d, tid: distance and track of
    the lead that needs most; other: (d, tid) of the second lead, if there is one."""
    if lead and need >= HARD_NEED:
      self.lost, self.hard = HARD_LOST_S, (d, tid)
      return
    same = any(i == self.hard[1] if i >= 0 and self.hard[1] >= 0 else x < self.hard[0] + 5.0
               for x, i in ((d, tid), *((other,) if other else ())))
    self.lost = 0.0 if lead and same else max(self.lost - dt, 0.0)     # a calm car further ahead does not replace it

  def gas_ok(self, lead: bool, need: float) -> bool:
    return self.lost <= 0.0 and (need < BOOST_NEED or not lead)

  def update(self, out: float, a_raw: float, a_lead: float, need: float, lead: bool, dt: float, raw: float = 0.0) -> float:
    """out after every floor -> the final word. a_raw: the MPC's own accel. raw: RawNeed."""
    if lead:
      out = brake_veto(out, a_lead, need)
    if raw > RAW_VETO[0]:                         # the MPC builds up hard braking slowly: be ahead of it
      ahead = max(-raw, self.out - NEED_JERK * dt)
      out = min(out, out + (ahead - out) * interp(raw, RAW_VETO, (0.0, 1.0)))
    if self.lost > 0.0 and not (lead and need >= HARD_NEED):
      out = min(out, a_raw, 0.0)
    if out < 0.0 or self.out < 0.0:
      out = min(out, max(a_raw, self.out + LET_GO * dt))
    if out > 0.0:
      out = min(out, max(self.out, 0.0) + GAS_UP * dt) if self.slow_gas else out
      self.slow_gas = self.slow_gas and out > self.out + 1e-3
    self.slow_gas = self.slow_gas or out < -0.5
    self.out = out
    return out


def brake_veto(out: float, a_lead: float, need: float) -> float:
  """out, or toward the braking a_lead that the leads need. Never softer than out."""
  if not (math.isfinite(out) and math.isfinite(a_lead)) or a_lead >= out:
    return out
  return out + (a_lead - out) * interp(need, VETO_NEED, (0.0, 1.0))


class SoftFollow:
  def __init__(self) -> None:
    self.reset()

  def reset(self) -> None:
    self._v = deque()                             # (t, lead speed)
    self._t = 0.0
    self._d = None
    self.out = None
    self.need = 0.0
    self._jump = 0.0                              # s left
    self._gone = False                            # the car braked for has left, this one is further ahead
    self._vl = 0.0
    self._id = -1                                 # radar track

  def lead_decel(self, vl: float, al: float) -> float:
    """The lead decel to plan with (<= 0)."""
    if al >= 0.0:
      return 0.0
    t0, v0 = self._v[0]
    span = self._t - t0
    real = min((vl - v0) / span, 0.0) if span >= 0.5 * TREND_S else 0.0
    sure = interp(-al, FIRM, (0.0, 1.0))
    return min(al * sure, max(al, real))

  def slowing(self, vl: float) -> bool:
    """The lead has lost speed over the last TREND_S."""
    return bool(self._v) and max(v for _, v in self._v) - vl > LCB_SLOWING

  def _watch(self, d: float, vl: float, dt: float, tid: int = -1) -> None:
    self._t += dt
    known = tid >= 0 and self._id >= 0
    if self._d is not None and (tid != self._id and not (abs(d - self._d) < SAME_D and abs(vl - self._vl) < SAME_V) if known else abs(d - self._d) > max(4.0, 0.1 * d)):   # another car
      self._v.clear()
      self._gone = d > self._d + 4.0
      if d > self._d + 4.0 and self.need >= JUMP_NEED and self._jump <= 0.0:
        self._jump = JUMP_S
    elif self._d is not None and abs(vl - self._vl) > STEP_V:                            # no car brakes like that: a new estimate
      self._v.clear()
    self._d, self._id, self._vl = d, tid, vl
    self._v.append((self._t, vl))
    while len(self._v) > 1 and self._v[1][0] <= self._t - TREND_S:
      self._v.popleft()

  def idle(self, lead, dt: float) -> None:
    """The lead does not limit us now: keep watching its speed, so that a brake tap is judged at once later."""
    self.out = None
    try:
      if lead is not None and bool(lead.status) and math.isfinite(lead.dRel) and math.isfinite(lead.vLeadK):
        self._watch(float(lead.dRel), float(lead.vLeadK), dt, track_id(lead))
        self.need = 0.0
        return
    except (AttributeError, TypeError, ValueError):
      pass
    self.reset()

  def update(self, lead, v_ego: float, a_mpc: float, t_follow: float, dt: float, v_cruise: float = 1e3) -> float:
    """a_mpc (the lead-limited MPC accel) or something softer. v_cruise: the MPC names the lead as its source although a
    curve or speed limit is what it brakes for, so that part of the braking is kept."""
    try:
      ok = lead is not None and bool(lead.status)
      d, vl, al = (float(lead.dRel), float(lead.vLeadK), float(lead.aLeadK)) if ok else (0.0, 0.0, 0.0)
    except (AttributeError, TypeError, ValueError):
      ok = False
    if not ok or not all(math.isfinite(x) for x in (d, vl, al, v_ego, a_mpc)):
      self.reset()
      return a_mpc
    self._jump = max(self._jump - dt, 0.0)
    self._watch(d, vl, dt, track_id(lead))

    al = self.lead_decel(vl, al)
    self.need = need = needed_decel(v_ego, d, max(vl, 0.0), al, interp(-al, HOLD_A, (HOLD_LO, HOLD_HI)))
    wanted = STOP_GAP + t_follow * v_ego
    if need <= COAST:
      floor = COAST_A * min(1.0, max(need / COAST, (wanted - d) / (COAST_BAND_S * max(v_ego, 5.0)), 0.0))
    else:
      floor = -need * (1.0 + MARGIN)
      floor += (min(a_mpc, floor) - floor) * interp(need, NEED_FULL, (0.0, 1.0))
    if v_ego - vl > ESC_DV[0] * v_ego and floor > a_mpc:             # closing in: softly only while a hard brake of the lead stays survivable
      hard = contact_need(v_ego, d, max(vl, 0.0), ESC_A, HOLD_HI)
      floor += max(a_mpc - floor, -ESC_MORE) * interp(hard, ESC_NEED, (0.0, 1.0)) * interp((v_ego - vl) / v_ego, ESC_DV, (0.0, 1.0))
    if d < least_gap(v_ego) and v_ego > 8.0 and vl < v_ego + 1.0:
      floor = min(floor, -RESTORE_A)
    floor = min(floor, cruise_brake(v_cruise, v_ego))
    if self._jump > 0.0:
      floor = min(floor, a_mpc)
    a = max(a_mpc, floor)
    if a > 0.0:                                           # no gas we would have to brake away again
      gas = min(a, max(0.0, GAS_K * (vl - v_ego) + GAS_G * (d - wanted) / max(v_ego, 5.0)))
      a = gas + (a - gas) * interp(vl - v_ego, GAS_FREE_DV, (0.0, 1.0))
    if self.out is not None and a > self.out and self.out < 0.0:       # let go of the brake gently
      a = min(a, self.out + (GONE_SOFTEN if self._gone and self._jump <= 0.0 and need < COAST else SOFTEN) * dt)
    if v_ego < MIN_V:
      a = a_mpc
    self.out = a
    if self._jump > 0.0:
      self.need = math.inf                        # and no lane-change floor may let go of it either (brake_veto)
    return a


def contact_need(v: float, d: float, vl: float, al: float, hold: float) -> float:
  """Softest constant decel (m/s^2, 0..3.5) that never comes nearer than HIT_GAP + HIT_T * v. Not comfort: contact."""
  def ok(b: float) -> bool:
    x, ve, w, t = d, v, vl, 0.0
    while t < 2.0 * HORIZON:
      if x < min(HIT_GAP + HIT_T * ve, 0.9 * d):
        return False
      if ve <= 0.0:
        return True
      v2, w2 = max(ve - b * DT, 0.0), max(w + (al if t < hold else 0.0) * DT, 0.0)
      x += 0.5 * (w + w2 - ve - v2) * DT
      if w2 >= v2 and t >= hold:
        return x >= min(HIT_GAP + HIT_T * v2, 0.9 * d)
      ve, w, t = v2, w2, t + DT
    return True
  if ok(0.0):
    return 0.0
  if not ok(3.5):
    return 3.5
  lo, hi = 0.0, 3.5
  for _ in range(7):
    mid = 0.5 * (lo + hi)
    lo, hi = (lo, mid) if ok(mid) else (mid, hi)
  return hi


class RawNeed:
  """rawneed-se: the braking the leads need as radar and camera report them, before any filter of ours. The lead's decel is
  taken from its own speed (the false spikes in lane changes leave the speed unchanged). A car we were braking hard for and
  that is suddenly not seen is still there for GHOST_S: it goes on as it did."""
  def __init__(self) -> None:
    self._sf = (SoftFollow(), SoftFollow())
    self._ghost = None                             # [s left, distance, speed, decel, track]

  def update(self, leads, v_ego: float, dt: float) -> float:
    worst, now = 0.0, []
    for sf, lead in zip(self._sf, leads, strict=True):
      sf.idle(lead, dt)
      if not sf._v:
        continue
      d, vl = float(lead.dRel), max(float(lead.vLeadK), 0.0)
      t0, v0 = sf._v[0]
      span = sf._t - t0
      al = min((vl - v0) / span, 0.0) if span >= 0.5 * TREND_S else 0.0
      al = max(al, -4.0) if al < -0.3 else 0.0
      need = contact_need(v_ego, d, vl, al, interp(-al, HOLD_A, (HOLD_LO, RAW_HOLD)))
      now.append((need, d, vl, al, track_id(lead)))
      worst = max(worst, need)
    g = self._ghost
    if g is not None:
      g[0], g[1], g[2] = g[0] - dt, g[1] + (g[2] - v_ego) * dt, max(g[2] + g[3] * dt, 0.0)
      back = any((i == g[4] if i >= 0 and g[4] >= 0 else False) or d < g[1] + max(4.0, 0.1 * g[1]) for _, d, _, _, i in now)
      if g[0] <= 0.0 or back:
        self._ghost = g = None
    if now and max(now)[0] >= RAW_VETO[0] and (g is None or max(now)[0] >= HARD_NEED):
      _, d, vl, al, i = max(now)
      self._ghost = [GHOST_S, d, vl, al, i]
    elif g is not None:
      worst = max(worst, contact_need(v_ego, max(g[1], 0.5), g[2], g[3], interp(-g[3], HOLD_A, (HOLD_LO, RAW_HOLD))))
    return worst
