import time

from cereal import log
from openpilot.common.constants import CV
from openpilot.common.params import Params
from openpilot.common.realtime import DT_MDL
from openpilot.common.swaglog import cloudlog
from openpilot.selfdrive.controls.lib.lanethere_se import LaneThere

LaneChangeState = log.LaneChangeState
LaneChangeDirection = log.LaneChangeDirection

LANE_CHANGE_SPEED_MIN = 20 * CV.MPH_TO_MS
LANE_CHANGE_TIME_MAX = 10.

# auto2xnor: nudgeless lane change — hold the blinker this long (no blindspot) to
# auto-start the lane change without a steering-wheel nudge.
AUTO_LANE_CHANGE_DELAY = 0.75  # seconds (driver feedback: 1.5 felt too slow to commit the change)

# nudgelesshighway2pnw: gate the AUTO (nudgeless) lane change to highways only. Driver report — a
# family member flipped the turn signal to make an ordinary CITY turn and openpilot auto-lane-changed
# into cross-traffic. The manual steering-torque nudge path is UNCHANGED and still works everywhere;
# only the no-touch auto path is restricted here.
HIGHWAY_MIN_SPEED = 45 * CV.MPH_TO_MS  # speed floor: allowed even with no/stale map data (fail-open on speed alone)
# fail-review fix: hysteresis disarm floor for HIGHWAY_MIN_SPEED — arm the speed-alone path at
# HIGHWAY_MIN_SPEED, only disarm once BELOW this lower floor. Debounces a v_ego reading oscillating
# right at the 45 mph line from repeatedly toggling on_highway (compounds with FIX 2's continuous-hold
# requirement below, but the latch alone also protects the "stayed just above 45" case).
HIGHWAY_DISARM_SPEED = 42 * CV.MPH_TO_MS
# mapd's HighwayClass enum (cereal/custom.capnp), freeway-grade values only. Deliberately excludes
# primary/secondary/tertiary/unclassified/residential/livingStreet — those carry city arterials with
# cross-traffic, which is exactly the road class the driver report happened on.
FREEWAY_CLASSES = frozenset({"motorway", "motorwayLink", "trunk", "trunkLink"})
# fail-review fix: MapHighwayClass is a PERSISTENT mem-param that mapd_configd only overwrites while
# mapdOut is alive -- a dead/stalled mapd otherwise latches whatever freeway class it last saw, which
# would re-enable the exact city-turn auto-lane-change this branch exists to prevent (drive from a
# freeway onto a city street with mapd wedged). Reject the class as unknown once its bridged write-
# timestamp (MapHighwayClassTs, mapd_configd.py) is older than this.
MAP_CLASS_TTL_S = 5.0

# lcabort2pnw: the driver steering AGAINST an openpilot lane change -- carstate's debounced steeringPressed
# with the torque sign opposite the change direction -- for this many consecutive model ticks (0.3 s).
# From the 2026-08-31 Raven capture (tests/data/lcabort_2026.json): a 3-tick blip as the wheel first moved
# under the driver's hands 0.15 s into the change, then the real 15-tick fight that ended in steerDisengage.
# 6 ticks ignores the blip and fires 0.46 s before that disengage; it also outlasts carstate's own
# release tail (<= 60 ms, so <= 2 ticks) after a manual nudge.
LANE_CHANGE_ABORT_TICKS = round(0.3 / DT_MDL)

# navse: route maneuver hints (NavStateSE mem param). Always DRIVER-CONFIRMED, mirroring StarPilot:
# a turn hint needs the driver's own blinker on that side; a keep hint at an exit/fork needs his nudge.
NAV_TURN_MAX_SPEED = 14.0          # m/s (~50 km/h)
NAV_TURN_PREVIEW_S = 6.0
NAV_TURN_MIN_M = 35.0
NAV_TURN_MAX_M = 90.0
NAV_KEEP_SPEEDS = (0.0, 15.0, 30.0)
NAV_KEEP_DISTS = (25.0, 90.0, 160.0)
NAV_STALE_S = 2.5
NAV_TURN_TYPES = ("turn", "end of road")
NAV_KEEP_TYPES = ("off ramp", "fork")


def _interp(x, xs, ys):
  if x <= xs[0]:
    return ys[0]
  for i in range(1, len(xs)):
    if x <= xs[i]:
      return ys[i - 1] + (ys[i] - ys[i - 1]) * (x - xs[i - 1]) / (xs[i] - xs[i - 1])
  return ys[-1]

DESIRES = {
  LaneChangeDirection.none: {
    LaneChangeState.off: log.Desire.none,
    LaneChangeState.preLaneChange: log.Desire.none,
    LaneChangeState.laneChangeStarting: log.Desire.none,
    LaneChangeState.laneChangeFinishing: log.Desire.none,
  },
  LaneChangeDirection.left: {
    LaneChangeState.off: log.Desire.none,
    LaneChangeState.preLaneChange: log.Desire.none,
    LaneChangeState.laneChangeStarting: log.Desire.laneChangeLeft,
    LaneChangeState.laneChangeFinishing: log.Desire.laneChangeLeft,
  },
  LaneChangeDirection.right: {
    LaneChangeState.off: log.Desire.none,
    LaneChangeState.preLaneChange: log.Desire.none,
    LaneChangeState.laneChangeStarting: log.Desire.laneChangeRight,
    LaneChangeState.laneChangeFinishing: log.Desire.laneChangeRight,
  },
}


class DesireHelper:
  def __init__(self, CP=None):
    self.lane_change_state = LaneChangeState.off
    self.lane_change_direction = LaneChangeDirection.none
    self.lane_change_timer = 0.0
    self.lane_change_ll_prob = 1.0
    self.keep_pulse_timer = 0.0
    self.prev_one_blinker = False
    self.desire = log.Desire.none

    # auto2xnor: nudgeless lane change — Tesla, plus the Ford F-150 Lightning.
    # Gated to specific platforms, NOT whole brands: every Tesla, and the F-150
    # Lightning specifically (CAR.FORD_F_150_LIGHTNING_MK1). Other Ford models
    # (and all other brands) keep the steering-wheel nudge requirement.
    self.params = Params()
    self.brand = CP.brand if CP is not None else ""
    self.car_fingerprint = CP.carFingerprint if CP is not None else ""
    self.nudgeless_supported = self.brand == "tesla" or self.car_fingerprint == "FORD_F_150_LIGHTNING_MK1"
    # toggles-invert2pnw: NudgeForLaneChange is opt-out (ON == nudge required); nudgeless by default.
    self.nudgeless_lane_change = self.nudgeless_supported and not self.params.get_bool("NudgeForLaneChange")
    self.auto_lane_change_timer = 0.0
    # chainlc-se (2026-12-22, 13:42 on the autobahn): after a finished lane change with the blinker still on, the
    # nudgeless timer was still past its delay, so a SECOND lane change started at once (driver fought it and
    # disengaged). The auto path now needs a fresh blinker press after each change; a wheel nudge still chains.
    self.auto_lc_rearm = False
    self.lane_there = LaneThere()       # lanethere-se: the auto path needs a lane on that side
    self._lane_there_logged = False
    self._param_read_counter = 0
    self.against_ticks = 0  # lcabort2pnw: consecutive laneChangeStarting ticks with torque against the change
    self._nav_st = {}             # navse: last NavStateSE
    self._nav_enabled = False     # navse: NavTurnDesires toggle
    self._nav_counter = 0
    self.nav_desire = log.Desire.none

    # nudgelesshighway2pnw: highway/freeway gate for the auto (nudgeless) path — mem-param read of
    # mapd's bridged road class, same guarded-import pattern speedadjust_controller.py uses (a mem
    # Params("/dev/shm/params") read, NOT a msgq/carState subscription).
    self._map_highway_class = ""  # "" == unknown/no data -> fail-safe: only the speed floor can allow auto
    self._map_class_ts = -1e9    # fail-review fix: monotonic write-ts of the class above; -1e9 = never seen -> always stale until the first successful read
    self._map_class_read_counter = 0
    self._speed_armed = False    # fail-review fix: hysteresis latch for the HIGHWAY_MIN_SPEED floor
    import platform
    try:
      from openpilot.common.params import Params as _P
      self.mem_params = _P("/dev/shm/params") if platform.system() != "Darwin" else self.params
    except Exception:
      self.mem_params = None

  @staticmethod
  def get_lane_change_direction(CS):
    return LaneChangeDirection.left if CS.leftBlinker else LaneChangeDirection.right

  @staticmethod
  def torque_against(CS, direction):
    # lcabort2pnw: the mirror of the nudge test in preLaneChange (steeringTorque > 0 is left on both our cars:
    # the Lightning's manual nudges start left changes on +torque, the Raven's torque is co-signed with its angle)
    return CS.steeringPressed and ((CS.steeringTorque < 0 and direction == LaneChangeDirection.left) or
                                   (CS.steeringTorque > 0 and direction == LaneChangeDirection.right))

  def _update_nav(self):
    """navse: NavStateSE every 2 ticks (10 Hz), the toggle every 60 (~3 s). Fail-safe: any error -> no hint."""
    self._nav_counter += 1
    if self._nav_counter % 60 == 1:
      try:
        self._nav_enabled = self.params.get_bool("NavTurnDesires")
      except Exception:
        self._nav_enabled = False
    if not self._nav_enabled:
      self._nav_st = {}
      return
    if self._nav_counter % 2 == 0 and self.mem_params is not None:
      try:
        st = self.mem_params.get("NavStateSE", return_default=True)
        self._nav_st = st if isinstance(st, dict) else {}
      except Exception:
        self._nav_st = {}

  def nav_desire_for(self, carstate):
    """navse: the route hint for this tick, or Desire.none."""
    st = self._nav_st
    if not self._nav_enabled or not st or not st.get("valid"):
      return log.Desire.none
    try:
      age = time.monotonic() - float(st.get("ts") or 0.0)
      m = (st.get("maneuvers") or [])[0]
      v = max(0.0, float(carstate.vEgo))
      d = float(m["dist_m"]) - v * max(0.0, age)
    except (IndexError, KeyError, TypeError, ValueError):
      return log.Desire.none
    if age < 0.0 or age > NAV_STALE_S:
      return log.Desire.none
    t = str(m.get("type") or "").lower()
    mod = str(m.get("modifier") or "").lower()
    left = mod in ("left", "sharp left", "slight left")
    right = mod in ("right", "sharp right", "slight right")
    if t in NAV_TURN_TYPES and mod in ("left", "sharp left", "right", "sharp right"):
      if carstate.standstill or v >= NAV_TURN_MAX_SPEED:
        return log.Desire.none
      preview = min(max(v * NAV_TURN_PREVIEW_S, NAV_TURN_MIN_M), NAV_TURN_MAX_M)
      if not (-5.0 <= d <= preview):
        return log.Desire.none
      if left and carstate.leftBlinker and not carstate.rightBlinker and not carstate.leftBlindspot:
        return log.Desire.turnLeft
      if right and carstate.rightBlinker and not carstate.leftBlinker and not carstate.rightBlindspot:
        return log.Desire.turnRight
      return log.Desire.none
    if t in NAV_KEEP_TYPES and (left or right):
      if not (-10.0 <= d <= _interp(v, NAV_KEEP_SPEEDS, NAV_KEEP_DISTS)):
        return log.Desire.none
      if left and carstate.steeringPressed and carstate.steeringTorque > 0 and not carstate.rightBlinker and not carstate.leftBlindspot:
        return log.Desire.keepLeft
      if right and carstate.steeringPressed and carstate.steeringTorque < 0 and not carstate.leftBlinker and not carstate.rightBlindspot:
        return log.Desire.keepRight
    return log.Desire.none

  def update(self, carstate, lateral_active, lane_change_prob, model=None):
    v_ego = carstate.vEgo
    one_blinker = carstate.leftBlinker != carstate.rightBlinker
    below_lane_change_speed = v_ego < LANE_CHANGE_SPEED_MIN

    # fail-review fix: hysteresis latch for the HIGHWAY_MIN_SPEED floor — arm at/above HIGHWAY_MIN_SPEED,
    # only disarm once below HIGHWAY_DISARM_SPEED. Runs every tick (not just while a lane change is
    # pending) so it reflects the car's actual recent speed the moment a blinker goes up.
    if v_ego >= HIGHWAY_MIN_SPEED:
      self._speed_armed = True
    elif v_ego < HIGHWAY_DISARM_SPEED:
      self._speed_armed = False

    # auto2xnor: refresh the nudgeless toggle ~ every 3s so changing it doesn't need a restart
    # (still gated by nudgeless_supported — Tesla + F-150 Lightning only)
    self._param_read_counter += 1
    if self._param_read_counter % 60 == 0:
      self.nudgeless_lane_change = self.nudgeless_supported and not self.params.get_bool("NudgeForLaneChange")

    # nudgelesshighway2pnw: refresh the map-derived road class ~ every 0.5s (10 cycles @ 20Hz — FIX 3:
    # tightened from 1s so a freeway->city change can't be missed for longer than the AUTO_LANE_CHANGE_DELAY
    # hold). Fail-safe to "" / very-stale ts on any missing/unparseable read — never raise, never let a
    # bad read widen the gate. Reads BOTH the class and its bridged write-timestamp (mapd_configd.py) —
    # the ts is what mapd_configd stamped, not when WE last read it, so a dead/stalled mapd (which stops
    # advancing the ts) is caught even though our own read keeps happening on schedule.
    self._map_class_read_counter += 1
    if self._map_class_read_counter % 10 == 0:
      hwy_class = ""
      hwy_ts = -1e9
      if self.mem_params is not None:
        try:
          raw = self.mem_params.get("MapHighwayClass", return_default=True)
          raw = raw.decode() if isinstance(raw, bytes) else raw
          hwy_class = raw if raw else ""
        except Exception:
          hwy_class = ""
        try:
          raw_ts = self.mem_params.get("MapHighwayClassTs", return_default=True)
          raw_ts = raw_ts.decode() if isinstance(raw_ts, bytes) else raw_ts
          hwy_ts = float(raw_ts) if raw_ts else -1e9
        except Exception:
          hwy_ts = -1e9
      self._map_highway_class = hwy_class
      self._map_class_ts = hwy_ts

    # fail-review fix: the freeway-class half of the gate only counts if the bridged write-ts is FRESH
    # (mapd_configd is alive and actually publishing) — a dead/stalled mapd can no longer latch a stale
    # freeway reading. Computed every tick (not just while pending) so FIX 2's continuous-hold
    # requirement below sees a stable, up-to-date value.
    # Gemini re-review: bound the age BOTH ways. A ts ahead of "now" (negative age) would otherwise
    # pass `age <= MAP_CLASS_TTL_S` and wrongly trust a stale class. Unreachable via the real
    # /dev/shm tmpfs mem-param path (wiped by the same reboot that resets time.monotonic()), but the
    # Darwin/sim fallback (mem_params = self.params, on-disk) can surface a pre-reboot ts.
    map_class_age = time.monotonic() - self._map_class_ts
    map_class_fresh = 0.0 <= map_class_age <= MAP_CLASS_TTL_S
    on_highway = (map_class_fresh and self._map_highway_class in FREEWAY_CLASSES) or self._speed_armed

    # navse: a driver-confirmed route turn owns the blinker -- no lane change may start from it.
    self._update_nav()
    self.nav_desire = self.nav_desire_for(carstate) if lateral_active else log.Desire.none
    nav_turn = (self.nav_desire in (log.Desire.turnLeft, log.Desire.turnRight) and
                self.lane_change_state in (LaneChangeState.off, LaneChangeState.preLaneChange))

    if not lateral_active or self.lane_change_timer > LANE_CHANGE_TIME_MAX or nav_turn:
      self.lane_change_state = LaneChangeState.off
      self.lane_change_direction = LaneChangeDirection.none
    else:
      # LaneChangeState.off
      if self.lane_change_state == LaneChangeState.off and one_blinker and not self.prev_one_blinker and not below_lane_change_speed:
        self.lane_change_state = LaneChangeState.preLaneChange
        self.lane_change_ll_prob = 1.0
        self.auto_lane_change_timer = 0.0  # auto2xnor: reset nudgeless timer on entry
        self.auto_lc_rearm = False         # chainlc-se: a fresh blinker press re-arms the auto path
        # Initialize lane change direction to prevent UI alert flicker
        self.lane_change_direction = self.get_lane_change_direction(carstate)

      # LaneChangeState.preLaneChange
      elif self.lane_change_state == LaneChangeState.preLaneChange:
        # Update lane change direction
        prev_direction = self.lane_change_direction
        self.lane_change_direction = self.get_lane_change_direction(carstate)
        if self.lane_change_direction != prev_direction:
          self.auto_lane_change_timer = 0.0     # sidehold-se: the hold time of one side is not worth anything on the other

        torque_applied = carstate.steeringPressed and \
                         ((carstate.steeringTorque > 0 and self.lane_change_direction == LaneChangeDirection.left) or
                          (carstate.steeringTorque < 0 and self.lane_change_direction == LaneChangeDirection.right))

        blindspot_detected = ((carstate.leftBlindspot and self.lane_change_direction == LaneChangeDirection.left) or
                              (carstate.rightBlindspot and self.lane_change_direction == LaneChangeDirection.right))

        # auto2xnor: nudgeless — accumulate time while the blinker is held with no
        # blindspot; once past the delay, allow the lane change without a wheel nudge.
        # Reset the timer whenever a blindspot is present so the hold must be clear.
        # nudgelesshighway2pnw FIX 2: also require on_highway (computed above) for EVERY tick the timer
        # accumulates — not just at the moment it crosses the delay threshold. Without this, the timer
        # could arm fully during a city-street blinker hold (nudgeless_lane_change true, no blindspot,
        # off-highway) and then fire on the very first tick on_highway flips true (a single-tick 45.0 mph
        # speed blip, or a momentary mapd way-match flicker to "motorway"). Gating accumulation itself
        # means a full continuous AUTO_LANE_CHANGE_DELAY of on_highway is required, not just one tick.
        if self.nudgeless_lane_change and not blindspot_detected and on_highway:
          self.auto_lane_change_timer += DT_MDL
        else:
          self.auto_lane_change_timer = 0.0

        # City streets with no fresh map data and low speed are always blocked, matching the manual-
        # nudge-only behavior a driver would expect making an ordinary city turn. `and on_highway` here
        # is redundant with the accumulation gate above (the timer can't exceed the delay without it) but
        # kept as defense-in-depth against a future refactor of the accumulation block.
        auto_lane_change = (self.nudgeless_lane_change and self.auto_lane_change_timer > AUTO_LANE_CHANGE_DELAY and on_highway
                            and not self.auto_lc_rearm)   # chainlc-se

        # lanethere-se: never move over by itself onto a hard shoulder or off the road. The hold time keeps
        # counting, so the change starts as soon as the lane opens; a nudge is not affected.
        if self.nudgeless_lane_change and model is not None:
          there = self.lane_there.update(model, self.lane_change_direction == LaneChangeDirection.left)
          if auto_lane_change and not there:
            auto_lane_change = False
            if not self._lane_there_logged:
              self._lane_there_logged = True
              cloudlog.event("lane_there_hold", error=False, v_ego=round(v_ego, 2),
                             direction="left" if self.lane_change_direction == LaneChangeDirection.left else "right")

        if not one_blinker or below_lane_change_speed:
          self.lane_change_state = LaneChangeState.off
          self.lane_change_direction = LaneChangeDirection.none
        elif (torque_applied or auto_lane_change) and not blindspot_detected:
          self.lane_change_state = LaneChangeState.laneChangeStarting
          self.against_ticks = 0

      # LaneChangeState.laneChangeStarting
      elif self.lane_change_state == LaneChangeState.laneChangeStarting:
        # fade out over .5s
        self.lane_change_ll_prob = max(self.lane_change_ll_prob - 2 * DT_MDL, 0.0)

        # lcabort2pnw SHADOW: log, once per sustained override, what an abort would act on. Changes nothing.
        self.against_ticks = self.against_ticks + 1 if self.torque_against(carstate, self.lane_change_direction) else 0
        if self.against_ticks == LANE_CHANGE_ABORT_TICKS:
          # error=False still logs at ERROR level, which is what puts the event in every qlog
          cloudlog.event("lane_change_abort_shadow", error=False,
                         direction="left" if self.lane_change_direction == LaneChangeDirection.left else "right",
                         torque=round(carstate.steeringTorque, 2), v_ego=round(v_ego, 2),
                         lane_change_ll_prob=round(self.lane_change_ll_prob, 3), lane_change_prob=round(lane_change_prob, 3),
                         t_in_change=round(self.lane_change_timer, 2))

        # 98% certainty
        if lane_change_prob < 0.02 and self.lane_change_ll_prob < 0.01:
          self.lane_change_state = LaneChangeState.laneChangeFinishing

      # LaneChangeState.laneChangeFinishing
      elif self.lane_change_state == LaneChangeState.laneChangeFinishing:
        # fade in laneline over 1s
        self.lane_change_ll_prob = min(self.lane_change_ll_prob + DT_MDL, 1.0)

        if self.lane_change_ll_prob > 0.99:
          self.lane_change_direction = LaneChangeDirection.none
          if one_blinker:
            self.lane_change_state = LaneChangeState.preLaneChange
            self.auto_lane_change_timer = 0.0   # chainlc-se
            self.auto_lc_rearm = True
          else:
            self.lane_change_state = LaneChangeState.off

    if self.lane_change_state != LaneChangeState.preLaneChange:   # lanethere-se
      self.lane_there.reset()
      self._lane_there_logged = False

    if self.lane_change_state in (LaneChangeState.off, LaneChangeState.preLaneChange):
      self.lane_change_timer = 0.0
    else:
      self.lane_change_timer += DT_MDL

    self.prev_one_blinker = one_blinker

    self.desire = DESIRES[self.lane_change_direction][self.lane_change_state]
    if self.nav_desire != log.Desire.none and self.lane_change_state == LaneChangeState.off:
      self.desire = self.nav_desire                     # navse

    # Send keep pulse once per second during LaneChangeStart.preLaneChange
    if self.lane_change_state in (LaneChangeState.off, LaneChangeState.laneChangeStarting):
      self.keep_pulse_timer = 0.0
    elif self.lane_change_state == LaneChangeState.preLaneChange:
      self.keep_pulse_timer += DT_MDL
      if self.keep_pulse_timer > 1.0:
        self.keep_pulse_timer = 0.0
      elif self.desire in (log.Desire.keepLeft, log.Desire.keepRight):
        self.desire = log.Desire.none
