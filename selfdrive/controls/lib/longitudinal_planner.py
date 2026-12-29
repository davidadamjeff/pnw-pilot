#!/usr/bin/env python3
import math
import time
from types import SimpleNamespace
import numpy as np

import cereal.messaging as messaging
from cereal import log  # xtra-se
from opendbc.car.interfaces import ACCEL_MIN, ACCEL_MAX
from openpilot.common.constants import CV
from openpilot.common.filter_simple import FirstOrderFilter
from openpilot.common.realtime import DT_MDL
from openpilot.selfdrive.modeld.constants import ModelConstants
from openpilot.selfdrive.controls.lib.longcontrol import LongCtrlState
from openpilot.selfdrive.controls.lib.longitudinal_mpc_lib.long_mpc import LongitudinalMpc, LongitudinalPlanSource
from openpilot.selfdrive.controls.lib.longitudinal_mpc_lib.long_mpc import T_IDXS as T_IDXS_MPC
from openpilot.selfdrive.controls.lib.longitudinal_mpc_lib.long_mpc import get_T_FOLLOW  # tightfollow2pnw v2
from openpilot.selfdrive.controls.lib.drive_helpers import CONTROL_N, get_accel_from_plan
from openpilot.selfdrive.controls.lib.softfollow_se import BOOST_NEED, LCB_LEAD_A, LCB_NEED, BrakeGuard, RawNeed, SoftFollow, cruise_brake, \
                                                               needed_decel
from openpilot.selfdrive.controls.lib.vtsc_pnw.vtsc_controller import VTSCController  # vtsc
from openpilot.selfdrive.controls.lib.speedadjust_pnw.speedadjust_controller import SpeedAdjustController  # speedadjust2pnw
from openpilot.selfdrive.controls.lib.pnw_vehicle import PnwVehicle  # standstillsoft2pnw
from openpilot.selfdrive.controls.lib.leadloss_pnw import LeadLossHoldShadow  # leadloss2pnw (shadow)
from openpilot.selfdrive.controls.lib.lcguard_pnw import LaneChangeLeadGuard, track_id, overtake_floor, FarLeadFilter, CalmFollow, RightLaneCoast, right_lane_free, PassHold  # lcguard-se, overtake-se, farlead-se, calmfollow-se, rightcoast-se, passhold-se
from openpilot.selfdrive.car.cruise import V_CRUISE_MAX, V_CRUISE_UNSET
from openpilot.common.swaglog import cloudlog
from openpilot.common.params import Params  # xtra-se

# long2pnw (2026-06-28): brisker free-flow / on-ramp-merge acceleration. Stock [1.6,1.2,0.8,0.6] capped
# accel at ~0.82 m/s^2 (0.08 g) at 55 mph -> timid merges (driver had to use the pedal). Raised the mid/high
# bands -> ~1.2 m/s^2 (0.12 g) at 55 mph, peak 1.5 (0.15 g), still below the ~0.2 g comfort knee and within
# ACCEL_MAX=2.0 / panda tesla_legacy max_accel=2. Standstill band (0-10 m/s) unchanged. The MPC still takes
# the most-conservative of lead/curve/free trajectories, so a higher free-flow ceiling can't drive into a
# lead or curve. Gemini-endorsed. (Coast-dip after a gas override = separate future hold-off, not this.)
#
# long2pnw ITER 2 (2026-07-07): the [.,.,1.2,0.9] tune above was live for the 2026-07-05 (US-12) and
# 2026-07-06 (I-84/I-5) drives and STILL wasn't enough — of highway gas-overrides >55 mph, 60% (freeway)
# to 73% (2-lane) had vEgo BELOW vSet and only ~0-1% exceeded it: the driver was pedaling to close the
# gap to an already-set cruise speed because op ramps up too gently (see drives/2026-07-0{5,6}/*/DRIVE_REPORT.md).
# So lift ONLY the highway region (25 & 40 m/s bands) again: 1.2->1.4 (0.14 g) at 56 mph, 0.9->1.2 (0.12 g)
# at 89 mph. Still under the 0.2 g knee and ACCEL_MAX. Straight-road only: limit_accel_in_turns() clamps
# this AFTER get_max_accel() (line ~130), and VTSC only lowers the target speed, so curve braking is untouched.
SOFT_FOLLOW_ON = True   # softfollow-se; False = the four separate floors
A_CRUISE_MAX_VALS = [1.6, 1.5, 1.4, 1.2]
A_CRUISE_MAX_BP = [0., 10.0, 25., 40.]
CONTROL_N_T_IDX = ModelConstants.T_IDXS[:CONTROL_N]
ALLOW_THROTTLE_THRESHOLD = 0.4
MIN_ALLOW_THROTTLE_SPEED = 2.5

# mapd2pnw: reject a mapd suggested speed below this (m/s, ~4.5 mph) as garbage/glitch — mapd only
# emits suggestedSpeed > 0 when confident, but this floors out near-zero noise from capping cruise.
MIN_MAPD_SUGGESTED_SPEED = 2.0

# leadlossr2pnw (Rule 2): a failing lead-loss shadow detector is logged -- the first failure at once, then
# at most one log line per this many seconds (plannerd runs at 20 Hz, so an unthrottled log would flood).
LEADLOSS_ERR_LOG_S = 60.0

# Lookup table for turns
_A_TOTAL_MAX_V = [1.7, 3.2]
_A_TOTAL_MAX_BP = [20., 40.]

def get_max_accel(v_ego):
  return np.interp(v_ego, A_CRUISE_MAX_BP, A_CRUISE_MAX_VALS)

def get_coast_accel(pitch):
  return np.sin(pitch) * -5.65 - 0.3  # fitted from data using xx/projects/allow_throttle/compute_coast_accel.py

def limit_accel_in_turns(v_ego, angle_steers, a_target, CP):
  """
  This function returns a limited long acceleration allowed, depending on the existing lateral acceleration
  this should avoid accelerating when losing the target in turns
  """
  # FIXME: This function to calculate lateral accel is incorrect and should use the VehicleModel
  # The lookup table for turns should also be updated if we do this
  a_total_max = np.interp(v_ego, _A_TOTAL_MAX_BP, _A_TOTAL_MAX_V)
  a_y = v_ego ** 2 * angle_steers * CV.DEG_TO_RAD / (CP.steerRatio * CP.wheelbase)
  a_x_allowed = math.sqrt(max(a_total_max ** 2 - a_y ** 2, 0.))

  return [a_target[0], min(a_target[1], a_x_allowed)]


class LongitudinalPlanner:
  def __init__(self, CP, init_v=0.0, init_a=0.0, dt=DT_MDL):
    self.CP = CP
    self.mpc = LongitudinalMpc(dt=dt)
    self.fcw = False
    self.dt = dt
    self.allow_throttle = True
    self.soft_follow = (SoftFollow(), SoftFollow())   # softfollow-se: lead one, lead two
    self._sf_err_t = None
    self.pass_hold = PassHold()   # passhold-se
    self._pass_holding = False    # on the last tick
    self.brake_guard = BrakeGuard()
    self.raw_need = RawNeed()                    # rawneed-se
    self._lead_need = (0.0, 0.0)  # brakeveto-se: (accel the leads allow, m/s^2 of braking they need)
    self.vtsc = VTSCController(CP)   # vtsc: curve speed control, default OFF (behavior-neutral)
    self.speedadjust = SpeedAdjustController(CP)   # speedadjust2pnw: limit-drop + police cruise cap, default OFF
    self.veh = PnwVehicle(CP)   # standstillsoft2pnw: Lightning gentle standstill-launch accel cap (Tesla -> inf)
    # xtra-se: the Xtra personality flag (param XtraFollow), re-read ~1 Hz in update().
    self._xtra_params = Params()
    self._xtra = self._xtra_params.get_bool("XtraFollow")
    self._xtra_tick = 0
    self.leadloss = LeadLossHoldShadow()   # leadloss2pnw: SHADOW-only lead-dropout detector (logs, never actuates)
    self._leadloss_err_t = None   # leadlossr2pnw: monotonic time of the last logged detector failure (None = never)
    self._leadloss_err_n = 0      # leadlossr2pnw: detector failures since that log line

    self.a_desired = init_a
    self.v_desired_filter = FirstOrderFilter(init_v, 2.0, self.dt)
    self.prev_accel_clip = [ACCEL_MIN, ACCEL_MAX]
    self.output_a_target = 0.0
    self.output_should_stop = False

    self.v_desired_trajectory = np.zeros(CONTROL_N)
    self.a_desired_trajectory = np.zeros(CONTROL_N)
    self.j_desired_trajectory = np.zeros(CONTROL_N)

  @staticmethod
  def parse_model(model_msg):
    if (len(model_msg.position.x) == ModelConstants.IDX_N and
      len(model_msg.velocity.x) == ModelConstants.IDX_N and
      len(model_msg.acceleration.x) == ModelConstants.IDX_N):
      x = np.interp(T_IDXS_MPC, ModelConstants.T_IDXS, model_msg.position.x)
      v = np.interp(T_IDXS_MPC, ModelConstants.T_IDXS, model_msg.velocity.x)
      a = np.interp(T_IDXS_MPC, ModelConstants.T_IDXS, model_msg.acceleration.x)
      j = np.zeros(len(T_IDXS_MPC))
    else:
      x = np.zeros(len(T_IDXS_MPC))
      v = np.zeros(len(T_IDXS_MPC))
      a = np.zeros(len(T_IDXS_MPC))
      j = np.zeros(len(T_IDXS_MPC))
    if len(model_msg.meta.disengagePredictions.gasPressProbs) > 1:
      throttle_prob = model_msg.meta.disengagePredictions.gasPressProbs[1]
    else:
      throttle_prob = 1.0
    return x, v, a, j, throttle_prob

  def _leadloss_shadow_step(self, sm, v_ego):
    """leadloss2pnw: SHADOW lead-dropout detector -- logs a `lead_loss_hold_shadow` event when a close,
    closing, confident lead suddenly vanishes (the radar-less-Lightning-in-a-curve dropout). Log-only, never
    touches control, and must NEVER raise into the planner, even on a bad message.

    leadlossr2pnw (Rule 2): the failure path used to be `except Exception: pass`, so a broken detector would
    have silently stopped the very telemetry the lead-loss-hold decision is based on. It now logs: the first
    failure immediately (with traceback), then at most one line per LEADLOSS_ERR_LOG_S, each carrying how many
    failures happened since the previous line."""
    try:
      # leadlossgate2pnw: sm.valid['carState'] is the carState message's own valid flag -- False on the frozen-carState /
      # canBusMissing segments that produced 3 of the reviewed shadow events
      self.leadloss.update(sm['radarState'].leadOne, v_ego, sm['carState'].aEgo, sm.valid['carState'])
    except Exception:
      self._leadloss_err_n += 1
      now = time.monotonic()
      if self._leadloss_err_t is None or now - self._leadloss_err_t >= LEADLOSS_ERR_LOG_S:
        cloudlog.exception("leadloss2pnw: shadow detector FAILED -- planner unaffected, but lead_loss_hold_shadow telemetry " +
                           f"is NOT being recorded ({self._leadloss_err_n} failure(s) since the last log)")
        self._leadloss_err_t = now
        self._leadloss_err_n = 0

  def update(self, sm):
    if len(sm['carControl'].orientationNED) == 3:
      accel_coast = get_coast_accel(sm['carControl'].orientationNED[1])
    else:
      accel_coast = ACCEL_MAX

    v_ego = sm['carState'].vEgo

    self._leadloss_shadow_step(sm, v_ego)

    v_cruise_kph = min(sm['carState'].vCruise, V_CRUISE_MAX)
    v_cruise = v_cruise_kph * CV.KPH_TO_MS
    v_cruise_initialized = sm['carState'].vCruise != V_CRUISE_UNSET
    # speedanchor2pnw (F2): keep the driver's raw, PRE-VTSC cruise set around — speedadjust needs it to
    # anchor its limit-drop ratio / seed its cap slew off the driver's actual intent, not a value VTSC
    # has already curve-reduced (see the SpeedAdjustController.cap() docstring for the full rationale).
    v_cruise_set = v_cruise

    # vtsc: lower the cruise target for an upcoming curve (default OFF -> returns v_cruise unchanged).
    # SAFETY (Gemini-reviewed): enforce in the WIRING that VTSC can only ever REDUCE v_cruise and can
    # never inject NaN/negative — don't trust the core's contract. A bad cap could otherwise make the
    # car accelerate (cap > set speed) or brake violently / crash the MPC (negative / NaN).
    cap_v = self.vtsc.cap(sm, v_cruise, v_ego)
    if cap_v is not None and not math.isnan(cap_v):
      v_cruise = max(0.0, min(v_cruise, float(cap_v)))

    # speedadjust2pnw: auto speed reduction for a lower posted limit / police ahead (default OFF ->
    # returns v_cruise unchanged). SAME wiring-enforced REDUCE-ONLY + NaN guard as VTSC above — never
    # trust the core's contract: a bad cap must not accelerate the car or inject NaN into the MPC.
    # speedanchor2pnw (F2): pass v_cruise_set (pre-VTSC) SEPARATELY from v_cruise (the VTSC-reduced
    # effective ceiling) — anchor/seed off the driver's raw set, but stay reduce-only bounded against
    # the effective ceiling below, same as before. speedanchor2pnw (F_uninit): also pass
    # v_cruise_initialized so speedadjust skips anchoring/seeding off the V_CRUISE_UNSET sentinel.
    cap_sa = self.speedadjust.cap(sm, v_cruise_set, v_cruise, v_ego, v_cruise_initialized)
    if cap_sa is not None and not math.isnan(cap_sa):
      v_cruise = max(0.0, min(v_cruise, float(cap_sa)))

    long_control_off = sm['controlsState'].longControlState == LongCtrlState.off
    force_slow_decel = sm['controlsState'].forceDecel

    # Reset current state when not engaged, or user is controlling the speed
    reset_state = long_control_off if self.CP.openpilotLongitudinalControl else not sm['selfdriveState'].enabled
    # PCM cruise speed may be updated a few cycles later, check if initialized
    reset_state = reset_state or not v_cruise_initialized

    # No change cost when user is controlling the speed, or when standstill
    prev_accel_constraint = not (reset_state or sm['carState'].standstill)

    accel_clip = [ACCEL_MIN, get_max_accel(v_ego)]
    steer_angle_without_offset = sm['carState'].steeringAngleDeg - sm['liveParameters'].angleOffsetDeg
    accel_clip = limit_accel_in_turns(v_ego, steer_angle_without_offset, accel_clip, self.CP)
    turn_clip = accel_clip[1]

    # standstillsoft2pnw: gentle the accel CEILING out of a standstill so a follow-launch behind a
    # departing lead is a soft ramp, not a ~2.0 m/s^2 lurch (the red-light "lurch forward" fix). REDUCE-
    # ONLY on the ceiling (min) so it can never raise the accel limit / speed the car up; braking bound
    # accel_clip[0] is untouched. Lightning-only — the Tesla path returns +inf (min leaves it unchanged).
    accel_clip[1] = min(accel_clip[1], self.veh.gentle_launch_accel(v_ego))
    # nochase-se: no hard gas toward a close lead; no gas at all while that lead is slowing down.
    # farlead-se: don't believe a closing speed the distance contradicts for a lead > 70 m (chase cap + MPC).
    if not hasattr(self, "far_lead"):
      self.far_lead = FarLeadFilter()
    try:
      rs_far = self.far_lead.update(sm['radarState'], v_ego, self.dt)
    except Exception:
      rs_far = sm['radarState']
    chase_cap = self.veh.chase_accel_cap(rs_far.leadOne if sm.alive['radarState'] else None, v_ego,
                                         getattr(self, "_t_follow_used", 1.45))
    if chase_cap is not None and self._pass_holding:             # passhold2-se: it coasts (up to -1) for the car we leave
      chase_cap = max(chase_cap, 0.0)
    if chase_cap is not None:
      accel_clip[1] = min(accel_clip[1], chase_cap)
    # rightcoast-se: right blinker / lane change to the right -> lift off and roll into the (usually slower) lane
    if not hasattr(self, "right_coast"):
      self.right_coast = RightLaneCoast()
    rc_cap = None
    try:
      meta = sm['modelV2'].meta
      changing_right = (meta.laneChangeDirection == log.LaneChangeDirection.right and
                        meta.laneChangeState in (log.LaneChangeState.preLaneChange, log.LaneChangeState.laneChangeStarting,
                                                 log.LaneChangeState.laneChangeFinishing))
      free = changing_right and getattr(self, "_side_on", False) and right_lane_free(
        self._side_mem.get("SideRadar"), v_ego, time.monotonic(), sm['radarState'].leadOne)
      rc_cap = self.right_coast.update(changing_right, v_ego, bool(sm['carState'].gasPressed), self.dt, free)
    except Exception:
      rc_cap = None
    if rc_cap is not None:
      accel_clip[1] = min(accel_clip[1], rc_cap)
    # sideradar-se: cars in the neighbour lanes (cut-in / lane-change target), toggle SideRadarSE (quick bar)
    try:
      if not hasattr(self, "_side_mem"):
        self._side_mem = Params("/dev/shm/params")
        self._side_on, self._side_tick = True, 0
      self._side_tick += 1
      if self._side_tick % 20 == 1:
        self._side_on = self._xtra_params.get_bool("SideRadarSE")
      self.side_cap = None
      if self._side_on:
        lo = sm['radarState'].leadOne
        self.side_cap = self.veh.side_radar_cap(self._side_mem.get("SideRadar"), v_ego,
                                                float(lo.dRel) if lo.status else None, time.monotonic(),
                                                float(lo.vLead) if lo.status else None)
        if self.side_cap is not None:
          accel_clip[1] = min(accel_clip[1], self.side_cap)
    except Exception:
      self.side_cap = None
    if reset_state:
      self.v_desired_filter.x = v_ego
      # Clip aEgo to cruise limits to prevent large accelerations when becoming active
      self.a_desired = np.clip(sm['carState'].aEgo, accel_clip[0], accel_clip[1])

    # Prevent divergence, smooth in current v_ego
    self.v_desired_filter.x = max(0.0, self.v_desired_filter.update(v_ego))
    _, _, _, _, throttle_prob = self.parse_model(sm['modelV2'])
    # Don't clip at low speeds since throttle_prob doesn't account for creep
    self.allow_throttle = throttle_prob > ALLOW_THROTTLE_THRESHOLD or v_ego <= MIN_ALLOW_THROTTLE_SPEED

    if not self.allow_throttle:
      clipped_accel_coast = max(accel_coast, accel_clip[0])
      clipped_accel_coast_interp = np.interp(v_ego, [MIN_ALLOW_THROTTLE_SPEED, MIN_ALLOW_THROTTLE_SPEED*2], [accel_clip[1], clipped_accel_coast])
      accel_clip[1] = min(accel_clip[1], clipped_accel_coast_interp)

    # mapd2pnw: cap cruise to the official pfeiferj mapd suggested speed (speed-limit + map/vision
    # curve control). Inert by default — suggestedSpeed is 0 unless the user enables a mapd control
    # in MapdSettings (all default OFF). Only ever REDUCES v_cruise, only when openpilot controls
    # longitudinal. Guards: alive (NOT just valid — a crashed mapd leaves a stale 'valid' last message)
    # and a low floor to reject near-zero garbage. The MPC bounds the resulting decel rate, and this
    # composes with VTSC (both only lower the speed → the minimum wins).
    if self.CP.openpilotLongitudinalControl and sm.alive['mapdOut'] and sm.valid['mapdOut']:
      mapd_suggested = sm['mapdOut'].suggestedSpeed
      if MIN_MAPD_SUGGESTED_SPEED < mapd_suggested < v_cruise:
        v_cruise = mapd_suggested

    if force_slow_decel:
      v_cruise = 0.0

    self.side_boost = self._left_gas(sm, v_ego, v_cruise, force_slow_decel, reset_state, turn_clip)   # after every speed cap
    if not self.allow_throttle:
      self.side_boost = None
    if self.side_boost is not None:
      accel_clip[1] = max(accel_clip[1], self.side_boost)

    # xtra-se: Xtra = Aggressive's personality slot + a shorter highway gap, but Standard's smoothness.
    self._xtra_tick += 1
    if self._xtra_tick >= 20:
      self._xtra_tick = 0
      try:
        self._xtra = self._xtra_params.get_bool("XtraFollow")
      except Exception:
        self._xtra = False
    xtra = self._xtra and sm['selfdriveState'].personality == log.LongitudinalPersonality.aggressive
    weights_personality = log.LongitudinalPersonality.standard if xtra else sm['selfdriveState'].personality
    self.mpc.set_weights(prev_accel_constraint, personality=weights_personality)
    self.mpc.set_cur_state(self.v_desired_filter.x, self.a_desired)
    # tightfollow2pnw v2: None on every car/personality except the Lightning's Aggressive — see
    # PnwVehicle.aggressive_t_follow (capability-gated, the shared upstream T_FOLLOW is untouched).
    # v2 is lead-stability-gated and slewed, so it needs the live lead + v_ego + the personality's
    # own baseline each tick. leadOne is the lead the MPC itself follows.
    personality = sm['selfdriveState'].personality
    t_follow_override = self.veh.aggressive_t_follow(
      personality,
      # Fable review (LOW): SubMaster CONFLATES, so a hung radard leaves the last (possibly calm)
      # lead frozen in place and the gate would hold the tightened target on stale data until the
      # process watchdog ends the drive. Hand in None instead -> the calm clock zeroes and the
      # override slews back to baseline within ~2 s.
      lead=sm['radarState'].leadOne if sm.alive['radarState'] else None,
      v_ego=sm['carState'].vEgo,
      baseline=get_T_FOLLOW(personality),
      dt=self.dt,
      xtra=xtra,
    )
    # lcmerge-se: accept the short gap to the new-lane car during/just after a lane change.
    try:
      lane_changing = sm['modelV2'].meta.laneChangeState in (log.LaneChangeState.laneChangeStarting,
                                                             log.LaneChangeState.laneChangeFinishing)
    except Exception:
      lane_changing = False
    # lcguard-se: during/just after a lane change, don't believe a sudden hard brake of the lead.
    if not hasattr(self, "lc_guard"):
      self.lc_guard = LaneChangeLeadGuard()
    try:
      radar_plan = self.lc_guard.update(rs_far, lane_changing, v_ego, self.dt)
    except Exception:
      radar_plan = rs_far
    lead_plan = radar_plan.leadOne if sm.alive['radarState'] else None
    lc_t = self.veh.lane_change_t_follow(
      lane_changing,
      lead_plan,
      sm['carState'].vEgo,
      get_T_FOLLOW(personality) if t_follow_override is None else t_follow_override,
      dt=self.dt,
      a_lead=float(sm['radarState'].leadOne.aLeadK) if lead_plan is not None and lead_plan.status else 0.0,
    )
    if reset_state:                       # not driving: no short gap to carry along
      self.veh.lane_change_t_reset()
      lc_t = None
    if lc_t is not None:
      t_follow_override = lc_t
    self._t_follow_used = get_T_FOLLOW(personality) if t_follow_override is None else float(t_follow_override)  # softapproach-se
    self.mpc.update(radar_plan, v_cruise, personality=sm['selfdriveState'].personality,
                     t_follow_override=t_follow_override,
                     stop_shift=self.veh.stop_shift(xtra, v_ego))  # flow-se

    self.v_desired_trajectory = np.interp(CONTROL_N_T_IDX, T_IDXS_MPC, self.mpc.v_solution)
    self.a_desired_trajectory = np.interp(CONTROL_N_T_IDX, T_IDXS_MPC, self.mpc.a_solution)
    self.j_desired_trajectory = np.interp(CONTROL_N_T_IDX, T_IDXS_MPC[:-1], self.mpc.j_solution)

    # TODO counter is only needed because radar is glitchy, remove once radar is gone
    self.fcw = self.mpc.crash_cnt > 2 and not sm['carState'].standstill
    if self.fcw:
      cloudlog.info("FCW triggered")

    # Interpolate 0.05 seconds and save as starting point for next iteration
    a_prev = self.a_desired
    self.a_desired = float(np.interp(self.dt, CONTROL_N_T_IDX, self.a_desired_trajectory))
    self.v_desired_filter.x = self.v_desired_filter.x + self.dt * (self.a_desired + a_prev) / 2.0

    action_t =  self.CP.longitudinalActuatorDelay + DT_MDL
    output_a_target_mpc, output_should_stop_mpc = get_accel_from_plan(self.v_desired_trajectory, self.a_desired_trajectory, CONTROL_N_T_IDX,
                                                                        action_t=action_t, vEgoStopping=self.CP.vEgoStopping)
    # softapproach-se: lead-induced MPC braking no harder than the approach needs (see pnw_vehicle).
    a_raw = float(output_a_target_mpc)
    # The source only names the nearest obstacle now, not what is braked for: with a lead there the floors always apply, and
    # what the cruise / curve speed needs is put back after them (cruise_brake).
    lead_limits = self.mpc.source in (LongitudinalPlanSource.lead0, LongitudinalPlanSource.lead1)
    if SOFT_FOLLOW_ON and lead_plan is not None and lead_plan.status:
      lead_limits = True
    if lead_limits:
      if SOFT_FOLLOW_ON:
        # softfollow-se: one rule for how softly we may brake behind a lead (replaces the three below + calmfollow)
        output_a_target_mpc = self._soft_follow(radar_plan, v_ego, float(output_a_target_mpc), v_cruise)
      else:
        soft_floor = self.veh.soft_approach_floor(lead_plan,
                                                  v_ego, getattr(self, "_t_follow_used", 1.45))
        if soft_floor is not None:
          output_a_target_mpc = max(output_a_target_mpc, soft_floor)
        # queuesoft-se: in a queue, use the gap as a buffer instead of braking as hard as the lead.
        qs_floor = self.veh.queue_soft_floor(lead_plan, v_ego, getattr(self, "_t_follow_used", None))
        if qs_floor is not None:
          output_a_target_mpc = max(output_a_target_mpc, qs_floor)
        # matchfloor-se: a bit too close behind a steady lead -> brake only to its speed, then roll.
        mf_floor = self.veh.match_speed_floor(lead_plan, v_ego)
        if mf_floor is not None:
          output_a_target_mpc = max(output_a_target_mpc, mf_floor)
      # lcroll-se: roll in behind a new-lane car instead of braking to rebuild the gap.
      lcr_floor = self.veh.lane_change_roll_floor(lead_plan, v_ego)
      if lcr_floor is not None:
        output_a_target_mpc = max(output_a_target_mpc, lcr_floor)
      # overtake-se: blinker on to pass -> don't slow down for the car being left beyond a 0.8 s gap.
      try:
        cs = sm['carState']
        meta = sm['modelV2'].meta                                  # otlc-se: the whole change, not just the blinker
        lcs, lcd = str(meta.laneChangeState), str(meta.laneChangeDirection)
        moving = lcs in ("laneChangeStarting", "laneChangeFinishing")
        ot_l = bool(cs.leftBlinker) or (moving and lcd == "left")
        ot_r = bool(cs.rightBlinker) or (moving and lcd == "right")
        ot_floor = overtake_floor(lead_plan, v_ego, ot_l, ot_r,
                                  bool(cs.leftBlindspot), bool(cs.rightBlindspot), changing=moving and lcd == "left")
      except Exception:
        ot_floor = None
      if ot_floor is not None:
        output_a_target_mpc = max(output_a_target_mpc, ot_floor)
    else:
      self._sf_idle(radar_plan)
      self._lead_need = (a_raw, 0.0)                               # needreset-se: no lead -> nothing left of the last one's need
    # lclock-se: during a lane change the MPC lead sits in neither the old nor the new lane -> lift-off at most
    try:
      if self._side_on and self.mpc.source in (LongitudinalPlanSource.lead0, LongitudinalPlanSource.lead1):
        si = self._side_mem.get("SideRadar")
        if isinstance(si, dict) and si.get("loff") and time.monotonic() - float(si.get("t", -1e9)) < 0.5:
          output_a_target_mpc = max(output_a_target_mpc, -0.3)
    except Exception:
      pass
    # rawneed-se: what the unfiltered leads need is never hidden by the far-lead and lane-change filters above
    raw_need = 0.0
    try:
      if sm.alive['radarState']:
        raw_need = self.raw_need.update((sm['radarState'].leadOne, sm['radarState'].leadTwo), v_ego, self.dt)
    except Exception:
      self.raw_need = RawNeed()
    self._lead_need = (self._lead_need[0], max(self._lead_need[1], raw_need))
    lead_limits = lead_limits or raw_need >= BOOST_NEED
    two = [(float(q.dRel) if q.status else 1e3, track_id(q)) for q in (radar_plan.leadOne, radar_plan.leadTwo)]
    if self.soft_follow[1].need > self.soft_follow[0].need:
      two.reverse()                                                # the one that needs most first
    self.brake_guard.seen(lead_limits, self._lead_need[1], self.dt, *two[0], other=two[1])
    self._pass_holding = SOFT_FOLLOW_ON and self._pass_hold(sm, radar_plan, v_ego)
    if self._pass_holding:  # passhold-se: no speed dip before we are out
      output_a_target_mpc = max(output_a_target_mpc, a_raw, 0.0)
    if SOFT_FOLLOW_ON:
      output_a_target_mpc = min(output_a_target_mpc, max(a_raw, cruise_brake(v_cruise, v_ego)))
    if SOFT_FOLLOW_ON and not self.brake_guard.gas_ok(lead_limits, self._lead_need[1]):
      self.side_boost = None
    if getattr(self, "side_boost", None) is not None:              # lcboost-se
      output_a_target_mpc = max(output_a_target_mpc, self.side_boost)
    if SOFT_FOLLOW_ON:                                             # brakeveto-se: last word when a lead needs real braking
      output_a_target_mpc = self.brake_guard.update(float(output_a_target_mpc), a_raw, *self._lead_need, lead_limits, self.dt, raw_need)
    output_a_target_e2e = sm['modelV2'].action.desiredAcceleration
    output_should_stop_e2e = sm['modelV2'].action.shouldStop

    if sm['selfdriveState'].experimentalMode:
      output_a_target = min(output_a_target_e2e, output_a_target_mpc)
      self.output_should_stop = output_should_stop_e2e or output_should_stop_mpc
      if output_a_target < output_a_target_mpc:
        self.mpc.source = LongitudinalPlanSource.e2e
    else:
      output_a_target = output_a_target_mpc
      self.output_should_stop = output_should_stop_mpc

    # a car cutting in: off the gas at once; cutsure-se: only a lift-off asked for -> softly
    down = 0.15 if (self.side_cap is not None and self.side_cap != -self.veh.SR_CUT_COAST) or rc_cap is not None else 0.05
    accel_clip[1] = max(accel_clip[1], self.prev_accel_clip[1] - down)
    if down > 0.05:
      self.prev_accel_clip[1] = min(self.prev_accel_clip[1], accel_clip[1] + 0.05)
    for idx in range(2):
      accel_clip[idx] = np.clip(accel_clip[idx], self.prev_accel_clip[idx] - 0.05, self.prev_accel_clip[idx] + 0.05)
    self.output_a_target = np.clip(output_a_target, accel_clip[0], accel_clip[1])
    # standstillsoft2pnw: the accel_clip[1] jerk-limiter (±0.05/cycle, loop above) lags during a ROLLING
    # near-stop -> launch — the truck crawls to ~1-2 mph and op-long launches before the ceiling has
    # ramped down from its cruising value, letting a firm ~1.3-1.7 m/s^2 launch slip through (the red-
    # light "jolt forward" the driver had to brake to stop; rlog seg 0000014e--...--80). The line-166
    # cap on accel_clip[1] only bites from a *dead* stop (where it converged to launch_accel). Re-apply
    # the gentle launch ceiling DIRECTLY on the output so it binds on the first cycle. Reduce-only (min);
    # the ceiling is always >= launch_accel (0.6) so braking is never touched; Tesla path returns +inf.
    self.output_a_target = min(self.output_a_target, self.veh.gentle_launch_accel(v_ego))
    # calmfollow-se: steady close following (Xtra / Aggressive) -> no brake pulses for small lead speed changes
    if not hasattr(self, "calm_follow"):
      self.calm_follow = CalmFollow()
    try:
      t_f = getattr(self, "_t_follow_used", 1.45)
      if t_f <= 1.3 and not sm['carState'].gasPressed and not SOFT_FOLLOW_ON:
        self.output_a_target = self.calm_follow.update(lead_plan, v_ego, float(self.output_a_target), t_f, self.dt)
      else:
        self.calm_follow.a = None
    except Exception:
      self.calm_follow.a = None
    if rc_cap is not None:                                       # rightcoast-se: calm-follow may not lift it again
      self.output_a_target = min(self.output_a_target, accel_clip[1])
    self.prev_accel_clip = accel_clip

  def _soft_follow(self, radar_plan, v_ego: float, a_mpc: float, v_cruise: float) -> float:
    """softfollow-se: a_mpc, softened as far as every lead and the cruise / curve speed allow. Any failure -> the MPC's own
    braking."""
    try:
      tf = float(getattr(self, "_t_follow_used", 1.45))
      a = self.soft_follow[0].update(radar_plan.leadOne, v_ego, a_mpc, tf, self.dt, v_cruise)
      if radar_plan.leadTwo.status or self.mpc.source == LongitudinalPlanSource.lead1:
        a = min(a, self.soft_follow[1].update(radar_plan.leadTwo, v_ego, a_mpc, tf, self.dt, v_cruise))
      else:
        self.soft_follow[1].idle(radar_plan.leadTwo, self.dt)
      a = a if math.isfinite(a) else a_mpc
      self._lead_need = (a, max(sf.need for sf in self.soft_follow))
      return a
    except Exception as e:
      self._lead_need = (a_mpc, math.inf)
      for sf in self.soft_follow:
        sf.reset()
      if self._sf_err_t is None or time.monotonic() - self._sf_err_t > 60.0:
        cloudlog.exception(f"softfollow failed ({type(e).__name__}) -- the MPC brakes alone")
        self._sf_err_t = time.monotonic()
      return a_mpc

  def _left_gas(self, sm, v_ego: float, v_cruise: float, slow: bool, off: bool, turn_clip: float):
    """lcboost-se: left lane change into an empty / faster lane -> gentle gas already before moving out; None = none.
    v_cruise is the lowest of the set speed and every curve / map / limit cap, turn_clip the ceiling in a bend."""
    try:
      if not self._side_on or off or slow or sm['carState'].gasPressed or not (sm.alive['radarState'] and sm.valid['radarState']):
        return None
      rs, info, now = sm['radarState'], self._side_mem.get("SideRadar"), time.monotonic()
      # brakeveto-se: the left side must be free, no other limit may ask for less, and it holds for both leads
      # (and only while we do want out to the left now: the side radar's word may be half a second old)
      cs, meta = sm['carState'], sm['modelV2'].meta
      out_left = cs.leftBlinker or (str(meta.laneChangeState) in ("laneChangeStarting", "laneChangeFinishing") and
                                    str(meta.laneChangeDirection) == "left")
      back = cs.steeringPressed and cs.steeringTorque < 0.0                        # the driver steers against it
      if not out_left or back or cs.rightBlinker or cs.leftBlindspot or (self.side_cap is not None and self.side_cap <= 0.0):
        return None
      a = self.veh.side_radar_boost(info, v_ego, v_cruise, rs.leadOne, now)
      if a is None or self.veh.side_radar_boost(info, v_ego, v_cruise, rs.leadTwo, now) is None:
        return None
      # abortable: the lead we leave has not begun to slow, and may still brake at LCB_LEAD_A a second from now
      for sf, q in zip(self.soft_follow, (rs.leadOne, rs.leadTwo), strict=True):
        if q.status and (sf.slowing(float(q.vLeadK)) or needed_decel(v_ego + a, float(q.dRel) + float(q.vLeadK) - v_ego, float(q.vLeadK),
                                                                     LCB_LEAD_A, 8.0) >= LCB_NEED):
          return None
      a = min(a, turn_clip)
      return a if a > 0.05 else None
    except Exception:
      return None

  def _pass_hold(self, sm, radar_plan, v_ego: float) -> bool:
    try:
      cs, meta = sm['carState'], sm['modelV2'].meta
      moving = str(meta.laneChangeState) in ("laneChangeStarting", "laneChangeFinishing") and str(meta.laneChangeDirection) == "left"
      raw = sm['radarState']
      if not sm.alive['radarState']:
        self.pass_hold.reset()
        return False
      return self.pass_hold.update((radar_plan.leadOne, radar_plan.leadTwo), v_ego, bool(cs.leftBlinker),
                                                              bool(cs.rightBlinker), bool(cs.leftBlindspot), moving, self.dt,
                                                              raw=(raw.leadOne, raw.leadTwo, *self._new_lane_lead()))
    except Exception:
      self.pass_hold.reset()
      return False

  def _new_lane_lead(self):
    """The car ahead in the lane we move to (side radar), as a lead for PassHold; () when there is none."""
    si = self._side_mem.get("SideRadar") if self._side_on else None
    if not isinstance(si, dict) or not si.get("lc") or time.monotonic() - float(si.get("t", -1e9)) > 0.5:
      return ()
    return (SimpleNamespace(status=True, dRel=float(si["lc"][0]), vLead=float(si["lc"][1]), aLeadK=0.0),)

  def _sf_idle(self, radar_plan) -> None:
    try:
      for sf, lead in zip(self.soft_follow, (radar_plan.leadOne, radar_plan.leadTwo), strict=True):
        sf.idle(lead, self.dt)
    except Exception:
      for sf in self.soft_follow:
        sf.reset()

  def publish(self, sm, pm):
    plan_send = messaging.new_message('longitudinalPlan')

    plan_send.valid = sm.all_checks(service_list=['carState', 'controlsState', 'selfdriveState', 'radarState'])

    longitudinalPlan = plan_send.longitudinalPlan
    longitudinalPlan.modelMonoTime = sm.logMonoTime['modelV2']
    longitudinalPlan.processingDelay = (plan_send.logMonoTime / 1e9) - sm.logMonoTime['modelV2']
    longitudinalPlan.solverExecutionTime = self.mpc.solve_time

    longitudinalPlan.speeds = self.v_desired_trajectory.tolist()
    longitudinalPlan.accels = self.a_desired_trajectory.tolist()
    longitudinalPlan.jerks = self.j_desired_trajectory.tolist()

    longitudinalPlan.hasLead = sm['radarState'].leadOne.status
    longitudinalPlan.longitudinalPlanSource = self.mpc.source
    longitudinalPlan.fcw = self.fcw

    longitudinalPlan.aTarget = float(self.output_a_target)
    longitudinalPlan.shouldStop = bool(self.output_should_stop)
    longitudinalPlan.allowBrake = True
    longitudinalPlan.allowThrottle = bool(self.allow_throttle)

    pm.send('longitudinalPlan', plan_send)

    # vtsc: log the curve-speed-control decision so drives are analyzable (recorded in qlog/rlog)
    # SAFETY (Gemini-reviewed): defensive .get() — a missing key here would KeyError and crash
    # plannerd. msg may be partially populated at startup or when VTSC is OFF.
    vtsc_send = messaging.new_message('vtscState')
    vtsc_send.valid = plan_send.valid
    vs = vtsc_send.vtscState
    m = self.vtsc.msg
    vs.enabled = bool(m.get("enabled", False))
    vs.active = bool(m.get("active", False))
    vs.state = str(m.get("state", "idle"))
    vs.vCruise = float(m.get("vCruise", 0.0))
    vs.vTarget = float(m.get("vTarget", 0.0))
    vs.vEgo = float(m.get("vEgo", 0.0))
    vs.apexDist = float(m.get("apexDist", -1.0))
    vs.apexCurvature = float(m.get("apexCurvature", 0.0))
    vs.vCurveSafe = float(m.get("vCurveSafe", 0.0))
    vs.timeToApex = float(m.get("timeToApex", -1.0))
    pm.send('vtscState', vtsc_send)
