#!/usr/bin/env python3
import math
import numpy as np
from collections import deque
from typing import Any

import capnp
from cereal import messaging, log, car
from openpilot.common.filter_simple import FirstOrderFilter
from openpilot.common.params import Params
from openpilot.common.realtime import DT_MDL, Priority, config_realtime_process
from openpilot.common.swaglog import cloudlog
from openpilot.common.simple_kalman import KF1D
from openpilot.selfdrive.controls.lib.leadconfirm_se import LeadConfirm


# Default lead acceleration decay set to 50% at 1s
_LEAD_ACCEL_TAU = 1.5

# radar tracks
SPEED, ACCEL = 0, 1     # Kalman filter states enum

# stationary qualification parameters
V_EGO_STATIONARY = 4.   # no stationary object flag below this speed

RADAR_TO_CENTER = 2.7   # (deprecated) RADAR is ~ 2.7m ahead from center of car
RADAR_TO_CAMERA = 1.52  # RADAR is ~ 1.5m ahead from center of mesh frame

# radarse (after Dirk's radarvision2pnw): any radar error -- including a radar-bus CAN error (missing radar frames) --
# makes radard drop the radar tracks for lead selection and use the vision-only path, until the radar has been
# healthy this long. selfdrived does not disengage on radar errors for this car (TeslaRadarSE); the car's own CAN
# checks (carState.canValid) are unchanged.
RADAR_RECOVER_S = 2.0


def radar_fallback_reasons(errors) -> list[str]:
  """radarse: the RadarData.Error flags that put radard on vision-only leads; [] = use the radar."""
  out = []
  for k in ("canError", "radarFault", "radarUnavailableTemporary", "wrongConfig"):
    try:
      if getattr(errors, k):
        out.append(k)
    except AttributeError:
      pass
  return out


class KalmanParams:
  def __init__(self, dt: float):
    # Lead Kalman Filter params, calculating K from A, C, Q, R requires the control library.
    # hardcoding a lookup table to compute K for values of radar_ts between 0.01s and 0.2s
    assert dt > .01 and dt < .2, "Radar time step must be between .01s and 0.2s"
    self.A = [[1.0, dt], [0.0, 1.0]]
    self.C = [1.0, 0.0]
    #Q = np.matrix([[10., 0.0], [0.0, 100.]])
    #R = 1e3
    #K = np.matrix([[ 0.05705578], [ 0.03073241]])
    dts = [i * 0.01 for i in range(1, 21)]
    K0 = [0.12287673, 0.14556536, 0.16522756, 0.18281627, 0.1988689,  0.21372394,
          0.22761098, 0.24069424, 0.253096,   0.26491023, 0.27621103, 0.28705801,
          0.29750003, 0.30757767, 0.31732515, 0.32677158, 0.33594201, 0.34485814,
          0.35353899, 0.36200124]
    K1 = [0.29666309, 0.29330885, 0.29042818, 0.28787125, 0.28555364, 0.28342219,
          0.28144091, 0.27958406, 0.27783249, 0.27617149, 0.27458948, 0.27307714,
          0.27162685, 0.27023228, 0.26888809, 0.26758976, 0.26633338, 0.26511557,
          0.26393339, 0.26278425]
    self.K = [[np.interp(dt, dts, K0)], [np.interp(dt, dts, K1)]]


class Track:
  def __init__(self, identifier: int, v_lead: float, kalman_params: KalmanParams):
    self.identifier = identifier
    self.cnt = 0
    self.aLeadTau = FirstOrderFilter(_LEAD_ACCEL_TAU, 0.45, DT_MDL)
    self.K_A = kalman_params.A
    self.K_C = kalman_params.C
    self.K_K = kalman_params.K
    self.kf = KF1D([[v_lead], [0.0]], self.K_A, self.K_C, self.K_K)

  def update(self, d_rel: float, y_rel: float, v_rel: float, v_lead: float, measured: float):
    # relative values, copy
    self.dRel = d_rel   # LONG_DIST
    self.yRel = y_rel   # -LAT_DIST
    self.vRel = v_rel   # REL_SPEED
    self.vLead = v_lead
    self.v_top = max(getattr(self, "v_top", v_lead), v_lead)     # its top speed: a car that stops is still a car
    self.measured = measured   # measured or estimate

    # computed velocity and accelerations
    if self.cnt > 0:
      self.kf.update(self.vLead)

    self.vLeadK = float(self.kf.x[SPEED][0])
    self.aLeadK = float(self.kf.x[ACCEL][0])

    # Learn if constant acceleration
    if abs(self.aLeadK) < 0.5:
      self.aLeadTau.x = _LEAD_ACCEL_TAU
    else:
      self.aLeadTau.update(0.0)

    self.cnt += 1

  def get_RadarState(self, model_prob: float = 0.0):
    return {
      "dRel": float(self.dRel),
      "yRel": float(self.yRel),
      "vRel": float(self.vRel),
      "vLead": float(self.vLead),
      "vLeadK": float(self.vLeadK),
      "aLeadK": float(self.aLeadK),
      "aLeadTau": float(self.aLeadTau.x),
      "status": True,
      "fcw": self.is_potential_fcw(model_prob),
      "modelProb": model_prob,
      "radar": True,
      "radarTrackId": self.identifier,
    }

  def potential_low_speed_lead(self, v_ego: float):
    # stop for stuff in front of you and low speed, even without model confirmation
    # Radar points closer than 0.75, are almost always glitches on toyota radars
    return abs(self.yRel) < 1.0 and (v_ego < V_EGO_STATIONARY) and (0.75 < self.dRel < 25)

  def is_potential_fcw(self, model_prob: float):
    return model_prob > .9

  def __str__(self):
    ret = f"x: {self.dRel:4.1f}  y: {self.yRel:4.1f}  v: {self.vRel:4.1f}  a: {self.aLeadK:4.1f}"
    return ret


class VisionLeadFilter:
  """radarless2pnw: Kalman-filters the vision-only lead's vLead/aLeadK, mirroring Track's own
  radar-track filtering, so a radarless car (CarParams.radarUnavailable -- e.g. the Ford Lightning)
  doesn't feed raw per-frame model noise straight into the MPC. get_safe_obstacle_distance's
  v/COMFORT_BRAKE term amplifies vLead noise into a much larger obstacle-distance swing at highway
  speed, so smoothing THIS field is the actual lever -- dRel is deliberately left raw (filtering
  distance would delay braking response to a genuinely closing lead). One instance per lead SLOT
  (one/two, held by RadarD); get_lead() calls reset() whenever this slot isn't the one supplying the
  published lead this tick (radar took over, or there's no lead at all) so state never smears across
  two different cars. Not car-specific: it only ever activates on the vision-only fallback path
  (track is None), which for a radar-equipped car is just a dropout safety net."""
  # a lead SWAP (a different car cutting in) looks like a step change in v_lead that the filter must
  # not smooth over across ~1s -- reset outright past this jump instead of dragging toward it.
  _SWAP_JUMP_MS = 8.0
  # visionsmooth-se: the KF above uses the RADAR gain (time constant ~0.25 s), which still passed
  # 1-s vision vLead dips of 10-15 km/h (120 -> 105 -> 113 km/h, aLeadK -2.7..-3.6) straight to the
  # MPC; through the v^2/(2*COMFORT_BRAKE) term that is ~50 m of phantom obstacle distance, and the
  # car braked at -1.4..-1.6 m/s^2 for nothing (2026-12-21, Tesla, Xtra 1.0 s gap). Pre-smooth the
  # raw vision vLead with this low-pass before the KF. dRel stays raw, so a lead that really brakes
  # still closes the distance immediately in the MPC.
  _V_PRE_TAU = 0.5

  def __init__(self, kalman_params: KalmanParams):
    self._kalman_params = kalman_params
    self.kf: KF1D | None = None
    self.aLeadTau = FirstOrderFilter(_LEAD_ACCEL_TAU, 0.45, DT_MDL)
    self.v_pre = FirstOrderFilter(0.0, self._V_PRE_TAU, DT_MDL)   # visionsmooth-se

    self.t, self.hist = 0.0, deque()

  def reset(self) -> None:
    self.kf = None
    self.hist.clear()

  # visionbrake-se: the low-pass delayed a REAL brake by half a second when the radar is out. The false dips leave the
  # distance as it was, so once the distance itself shrinks as fast as the speeds say, the raw speed is used at once.
  _RATE_S, _RATE_MIN_S, _RATE_SHARE = 0.8, 0.35, 0.6

  def _confirmed(self, v_lead: float, d: float | None, v_ego: float) -> bool:
    if d is None or not math.isfinite(d):
      self.hist.clear()
      return False
    self.t += DT_MDL
    self.hist.append((self.t, d))
    while self.t - self.hist[0][0] > self._RATE_S:
      self.hist.popleft()
    if self.t - self.hist[0][0] < self._RATE_MIN_S or v_lead >= self.v_pre.x:
      return False
    ts, ds = zip(*self.hist, strict=True)
    return -float(np.polyfit(ts, ds, 1)[0]) > max(self._RATE_SHARE * (v_ego - v_lead), 0.5)

  def update(self, v_lead: float, d: float | None = None, v_ego: float = 0.0) -> tuple[float, float, float]:
    kp = self._kalman_params
    sure = self._confirmed(v_lead, d, v_ego)
    if self.kf is None or abs(v_lead - self.kf.x[SPEED][0]) > self._SWAP_JUMP_MS:
      self.kf = KF1D([[v_lead], [0.0]], kp.A, kp.C, kp.K)
      self.v_pre.x = v_lead                       # visionsmooth-se: restart the low-pass on the new car
      self.hist.clear()
    else:
      if sure:
        self.v_pre.x = v_lead
      self.kf.update(self.v_pre.update(v_lead))   # visionsmooth-se: smoothed vision speed into the KF
    v_lead_k = float(self.kf.x[SPEED][0])
    a_lead_k = float(self.kf.x[ACCEL][0])
    # Learn if constant acceleration (same rule as Track.update)
    if abs(a_lead_k) < 0.5:
      self.aLeadTau.x = _LEAD_ACCEL_TAU
    else:
      self.aLeadTau.update(0.0)
    return v_lead_k, a_lead_k, float(self.aLeadTau.x)


def laplacian_pdf(x: float, mu: float, b: float):
  b = max(b, 1e-4)
  return math.exp(-abs(x-mu)/b)


def match_vision_to_track(v_ego: float, lead: capnp._DynamicStructReader, tracks: dict[int, Track]):
  offset_vision_dist = lead.x[0] - RADAR_TO_CAMERA

  def prob(c):
    prob_d = laplacian_pdf(c.dRel, offset_vision_dist, lead.xStd[0])
    prob_y = laplacian_pdf(c.yRel, -lead.y[0], lead.yStd[0])
    prob_v = laplacian_pdf(c.vRel + v_ego, lead.v[0], lead.vStd[0])

    # This isn't exactly right, but it's a good heuristic
    return prob_d * prob_y * prob_v

  # matchlat-se: a car in the next lane or a sign beside the road is not the camera's car, however well its distance fits
  near = [c for c in tracks.values() if all(map(math.isfinite, (c.dRel, c.yRel, c.vRel))) and
          abs(c.yRel + lead.y[0]) <= max(MATCH_LAT_M + MATCH_LAT_K * offset_vision_dist, min(2.0 * lead.yStd[0], 3.0))]
  if not near:
    return None
  track = max(near, key=prob)

  # if no 'sane' match is found return -1
  # stationary radar points can be false positives
  dist_sane = abs(track.dRel - offset_vision_dist) < max([(offset_vision_dist)*.25, 5.0])
  vel_sane = (abs(track.vRel + v_ego - lead.v[0]) < 10) or (v_ego + track.vRel > 3)
  if dist_sane and vel_sane:
    return track
  else:
    return None


def get_RadarState_from_vision(lead_msg: capnp._DynamicStructReader, v_ego: float, model_v_ego: float,
                                lead_prob: float, vision_filter: "VisionLeadFilter | None" = None):
  lead_v_rel_pred = lead_msg.v[0] - model_v_ego
  v_lead_raw = v_ego + lead_v_rel_pred
  if vision_filter is not None:
    v_lead_out, a_lead_out, a_lead_tau_out = vision_filter.update(v_lead_raw, float(lead_msg.x[0]), v_ego)
  else:
    v_lead_out, a_lead_out, a_lead_tau_out = v_lead_raw, float(lead_msg.a[0]), 0.3
  return {
    "dRel": float(lead_msg.x[0] - RADAR_TO_CAMERA),
    "yRel": float(-lead_msg.y[0]),
    "vRel": float(lead_v_rel_pred),
    "vLead": float(v_lead_out),
    "vLeadK": float(v_lead_out),
    "aLeadK": float(a_lead_out),
    "aLeadTau": float(a_lead_tau_out),
    "fcw": False,
    "modelProb": float(lead_prob),
    "status": True,
    "radar": False,
    "radarTrackId": -1,
  }


INPATH_LAT_M = 1.0        # inpathradar-se: radar track within this of the driving path = in our lane
INPATH_MIN_CNT = 10       # radar updates (~0.5 s) before a track may override the camera
INPATH_MIN_V = 3.0        # m/s: moving objects only (bridges / signs are static)
MATCH_LAT_M, MATCH_LAT_K = 1.8, 0.02   # m, m per m of distance: sideways difference between radar and camera car
KEEP_S = 3.0              # s: a radar car the camera has confirmed is kept this long without the camera
INPATH_CLOSER_M = 3.0     # must be at least this much closer than the camera's lead


def inpath_radar_track(tracks: dict[int, Track], v_ego: float, path, beyond_d: float, skip=()):
  """inpathradar-se (driver 2026-12-22, A7 14:28:49-56: 'it felt like it wanted to accelerate into the car ahead').
  The camera put the lead 10 m too far (38-43 m) while the radar tracked it straight ahead at 28 -> 12 m, braking;
  match_vision_to_track's distance check then rejected the radar and the planner followed the camera's distance
  for 8 s until the driver braked hard. Returns the closest moving, established radar track within INPATH_LAT_M of
  the model's driving path and closer than beyond_d - INPATH_CLOSER_M, or None. path = (x[], y[]) model frame
  (+y right); radar yRel is +left."""
  if path is None:
    return None
  px, py = path
  if len(px) < 2:
    return None
  best = None
  for c in tracks.values():
    if not (0.75 < c.dRel < beyond_d - INPATH_CLOSER_M) or c.cnt < INPATH_MIN_CNT or getattr(c, "v_top", c.vLead) < INPATH_MIN_V:
      continue
    if not abs(-c.yRel - float(np.interp(c.dRel, px, py))) <= INPATH_LAT_M or getattr(c, "identifier", -1) in skip:      # NaN: no path
      continue
    if best is None or c.dRel < best.dRel:
      best = c
  return best


def get_lead(v_ego: float, ready: bool, tracks: dict[int, Track], lead_msg: capnp._DynamicStructReader,
             model_v_ego: float, lead_prob: float, low_speed_override: bool = True,
             vision_filter: "VisionLeadFilter | None" = None, path=None, keep=None, skip=()) -> dict[str, Any]:
  """keep: radar track of the lead the camera confirmed a moment ago. skip: tracks still in the lane we move to."""
  # Determine leads, this is where the essential logic happens
  if len(tracks) > 0 and ready and lead_prob > .5:
    track = match_vision_to_track(v_ego, lead_msg, tracks)
  else:
    track = None

  lead_dict = {'status': False}
  vision_lead_active = False
  if track is not None:
    lead_dict = track.get_RadarState(lead_prob)
  elif (track is None) and ready and (lead_prob > .5):
    lead_dict = get_RadarState_from_vision(lead_msg, v_ego, model_v_ego, lead_prob, vision_filter)
    vision_lead_active = True
  if lead_dict['status'] and path is not None and ready:
    # inpathradar-se: a closer moving radar car in our path beats the camera's (or a farther matched) lead
    try:
      c = inpath_radar_track(tracks, v_ego, path, float(lead_dict['dRel']), skip)
    except Exception:
      c = None
    if c is not None:
      lead_dict = c.get_RadarState(lead_prob)
      vision_lead_active = False
  if not lead_dict['status'] and keep in tracks and path is not None and ready:
    # keeplead-se: the camera lost the car (glare, spray), the radar still has it straight ahead
    try:
      c = tracks[keep]
      if inpath_radar_track({keep: c}, v_ego, path, 1e3) is not None:
        lead_dict = c.get_RadarState(lead_prob)
    except Exception:
      pass
  if vision_filter is not None and not vision_lead_active:
    # radarless2pnw: this slot isn't being supplied by the vision-only path this tick (radar took
    # over, or there's no lead at all) -- reset so stale filter state can't leak into a future lead.
    vision_filter.reset()

  if low_speed_override:
    low_speed_tracks = [c for c in tracks.values() if c.potential_low_speed_lead(v_ego)]
    if len(low_speed_tracks) > 0:
      closest_track = min(low_speed_tracks, key=lambda c: c.dRel)

      # Only choose new track if it is actually closer than the previous one
      if (not lead_dict['status']) or (closest_track.dRel < lead_dict['dRel']):
        lead_dict = closest_track.get_RadarState()

  return lead_dict


class RadarD:
  def __init__(self, delay: float = 0.0):
    self.current_time = 0.0

    self.tracks: dict[int, Track] = {}
    self.kalman_params = KalmanParams(DT_MDL)
    self.lead_prob_filters = [FirstOrderFilter(0.0, 0.2, DT_MDL) for _ in range(2)]
    # radarless2pnw: one persistent vision-lead filter per lead slot (one/two)
    self.vision_lead_filters = [VisionLeadFilter(self.kalman_params) for _ in range(2)]

    self.v_ego = 0.0
    self.v_ego_hist = deque([0.0], maxlen=int(round(delay / DT_MDL))+1)
    self.last_v_ego_frame = -1

    self.radar_state: capnp._DynamicStructBuilder | None = None
    self.radar_state_valid = False

    self.ready = False

    # radarse: vision-only lead state + healthy-tick count toward recovery
    self.vision_only = False
    self._radar_ok_n = 0
    self._vision_only_n = 0
    self._keep, self._keep_t = None, -1e9        # keeplead-se
    self._map, self._map_off = None, False       # radarmap-se
    self._confirm: list[LeadConfirm] | None = [LeadConfirm(), LeadConfirm()]     # leadconfirm-se, one per lead slot

  def _update_vision_only(self, errors) -> None:
    reasons = radar_fallback_reasons(errors)
    if reasons:
      self._radar_ok_n = 0
      if not self.vision_only:
        self.vision_only = True
        self._vision_only_n = 0
        cloudlog.event("radar_vision_fallback", on=True, reasons=reasons)
    elif self.vision_only:
      self._radar_ok_n += 1
      if self._radar_ok_n * DT_MDL >= RADAR_RECOVER_S:
        self.vision_only = False
        cloudlog.event("radar_vision_fallback", on=False, duration_s=round(self._vision_only_n * DT_MDL, 1))
    if self.vision_only:
      self._vision_only_n += 1

  def update(self, sm: messaging.SubMaster, rr: car.RadarData):
    self.ready = sm.seen['modelV2']
    self.current_time = 1e-9*max(sm.logMonoTime.values())

    if sm.recv_frame['carState'] != self.last_v_ego_frame:
      self.v_ego = sm['carState'].vEgo
      self.v_ego_hist.append(self.v_ego)
      self.last_v_ego_frame = sm.recv_frame['carState']

    ar_pts = {pt.trackId: [pt.dRel, pt.yRel, pt.vRel, pt.measured] for pt in rr.points}

    # *** remove missing points from meta data ***
    for ids in list(self.tracks.keys()):
      if ids not in ar_pts:
        self.tracks.pop(ids, None)

    # *** compute the tracks ***
    for ids in ar_pts:
      rpt = ar_pts[ids]

      # align v_ego by a fixed time to align it with the radar measurement
      v_lead = rpt[2] + self.v_ego_hist[0]

      # create the track if it doesn't exist or it's a new track
      if ids not in self.tracks:
        self.tracks[ids] = Track(ids, v_lead, self.kalman_params)
      self.tracks[ids].update(rpt[0], rpt[1], rpt[2], v_lead, rpt[3])

    # *** publish radarState ***
    self.radar_state_valid = sm.all_checks()
    self.radar_state = log.RadarState.new_message()
    self.radar_state.mdMonoTime = sm.logMonoTime['modelV2']
    self.radar_state.radarErrors = rr.errors
    self._update_vision_only(rr.errors)
    # radarse: a faulted radar's tracks are not used for the lead (they keep updating, warm for the recovery)
    lead_tracks = {} if self.vision_only else self.tracks
    self.radar_state.carStateMonoTime = sm.logMonoTime['carState']

    if len(sm['modelV2'].velocity.x):
      model_v_ego = sm['modelV2'].velocity.x[0]
    else:
      model_v_ego = self.v_ego
    leads_v3 = sm['modelV2'].leadsV3
    if len(leads_v3) > 1:
      for i in range(2):
        # Asymmetric filter on lead prob to keep lead when uncertain
        lead_prob = leads_v3[i].prob
        if lead_prob > self.lead_prob_filters[i].x:
          self.lead_prob_filters[i].x = lead_prob
        else:
          self.lead_prob_filters[i].update(lead_prob)

      try:                                       # inpathradar-se: the model's driving path
        pos = sm['modelV2'].position
        path = (list(pos.x), list(pos.y))
      except Exception:
        path = None
      lead_one = get_lead(self.v_ego, self.ready, lead_tracks, leads_v3[0], model_v_ego,
                          self.lead_prob_filters[0].x, low_speed_override=True,
                          vision_filter=self.vision_lead_filters[0], path=path,
                          keep=self._keep if self.current_time - self._keep_t < KEEP_S else None, skip=self._other_lane())
      lead_one = self._confirmed_lead(0, lead_one, leads_v3[0].prob, path)
      if lead_one["status"] and lead_one["radar"] and self.lead_prob_filters[0].x > 0.5:
        self._keep, self._keep_t = lead_one["radarTrackId"], self.current_time
      self.radar_state.leadOne = self._uss_front(lead_one)
      lead_two = get_lead(self.v_ego, self.ready, lead_tracks, leads_v3[1], model_v_ego,
                          self.lead_prob_filters[1].x, low_speed_override=False,
                          vision_filter=self.vision_lead_filters[1])
      self.radar_state.leadTwo = self._confirmed_lead(1, lead_two, leads_v3[1].prob, path)
    self._adjlane_shadow(sm, lead_tracks)
    self._radarmap_shadow(sm, lead_tracks)

  def _confirmed_lead(self, i: int, lead: dict, prob: float, path) -> dict:
    """leadconfirm-se: a new car far ahead counts once the camera has seen it for a moment (see leadconfirm_se)."""
    if self._confirm is None:
      return lead
    try:
      off, cnt = None, 0
      if lead["status"] and lead["radar"]:
        cnt = self.tracks[lead["radarTrackId"]].cnt
        if path is not None and len(path[0]) > 1:
          off = -lead["yRel"] - float(np.interp(lead["dRel"], *path))
      return lead if self._confirm[i].update(self.current_time, self.v_ego, lead, float(prob), off, cnt) else {"status": False}
    except Exception:
      cloudlog.exception("leadconfirm failed, off for this drive")
      self._confirm = None
      return lead

  def _other_lane(self):
    """Tracks in the lane we are moving to, until we are over the line: not ours to brake for yet (unless very near)."""
    adj = getattr(self, "_adj", None)
    if adj is None or self.current_time - getattr(adj, "not_ours_t", -1e9) > 0.3:
      return ()
    return adj.not_ours

  def _side_publish(self) -> None:
    """sideradar-se: the live cut-in / lane-change target (adjlane) to the planner via the mem param SideRadar,
    only while there is something (and once when it clears)."""
    live = getattr(self._adj, "live", None) or {}
    has = bool(live.get("cut") or live.get("lc") or live.get("risk") or live.get("lcc") is not None or live.get("loff"))
    if not has and not getattr(self, "_side_had", False):
      return
    self._side_had = has
    if not hasattr(self, "_side_mem"):
      from openpilot.common.params import Params
      self._side_mem = Params("/dev/shm/params")
    import time as _t
    self._side_mem.put_nonblocking("SideRadar", {"t": _t.monotonic(),
                                                 "cut": [round(x, 2) for x in live["cut"]] if live.get("cut") else None,
                                                 "lc": [round(float(x), 2) for x in live["lc"]] if live.get("lc") else None,
                                                 "risk": [round(x, 2) for x in live["risk"]] if live.get("risk") else None,
                                                 "lcc": live.get("lcc"), "dir": live.get("dir"), "over": bool(live.get("over")), "loff": live.get("loff")})

  def _uss_front(self, lead: dict) -> dict:
    """ussfront-se: radar -> front ultrasonic -> camera (see ussfront_se). Any error turns it off for the drive."""
    if getattr(self, "_ussf_off", False):
      return lead
    try:
      if not hasattr(self, "_ussf"):
        from openpilot.selfdrive.controls.lib.ussfront_se import UssFrontLead
        self._ussf = UssFrontLead()
      was = self._ussf.active
      out = self._ussf.update(lead, self.v_ego, self.lead_prob_filters[0].x)
      if self._ussf.active != was:
        cloudlog.info(f"ussfront {'on' if self._ussf.active else 'off'} d={out.get('dRel', -1):.2f} v={self.v_ego:.1f}")
      return out
    except Exception:
      cloudlog.exception("ussfront failed, off for this drive")
      self._ussf_off = True
      return lead

  def _adjlane_shadow(self, sm, lead_tracks) -> None:
    """adjlane-se: shadow log of neighbour-lane radar objects (cut-in warning, lane-change target lane). File only,
    10 Hz, never touches radarState. Any error turns it off for the rest of the drive."""
    if getattr(self, "_adj_off", False) or not lead_tracks or self.v_ego < 8.0:
      if getattr(self, "_side_had", False):                # no radar any more: what it said last is worth nothing
        self._side_had = False
        self._side_mem.put_nonblocking("SideRadar", {"t": -1e9})
      return
    self._adj_n = getattr(self, "_adj_n", 0) + 1
    if self._adj_n % 2:
      return
    try:
      if not hasattr(self, "_adj"):
        from openpilot.selfdrive.controls.lib.adjlane_shadow_se import AdjLaneShadow
        self._adj = AdjLaneShadow()
      md = sm['modelV2']
      lines = [(list(ll.x), list(ll.y)) for ll in md.laneLines]
      tracks = [(tid, tr.dRel, tr.yRel, tr.vLead, tr.aLeadK) for tid, tr in lead_tracks.items()]
      L = self.radar_state.leadOne
      # capnp enums are not ints (2026-12-22: int() here raised on every drive -> the log never ran); match names.
      lc_state = {"preLaneChange": "pre", "laneChangeStarting": "start",
                  "laneChangeFinishing": "finish"}.get(str(md.meta.laneChangeState), "off")
      lc_dir = {"left": "left", "right": "right"}.get(str(md.meta.laneChangeDirection), "none")
      self._adj.update(self.current_time, self.v_ego, tracks, lines, list(md.laneLineProbs),
                       (bool(L.status), float(L.dRel), float(L.vLead), int(L.radarTrackId)), lc_state, lc_dir)
      if self._adj_n % 40 == 0:
        self._adj.flush()
      self._side_publish()
    except Exception:
      cloudlog.exception("adjlane shadow failed, off for this drive")
      self._adj_off = True

  def _radarmap_shadow(self, sm, lead_tracks) -> None:
    """radarmap-se: log of standing things beside and on our path (see radarmap_shadow_se). File only, never touches
    radarState. Any error turns it off for the rest of the drive."""
    if self._map_off or self.vision_only:
      return
    try:
      if self._map is None:
        from openpilot.selfdrive.controls.lib.radarmap_shadow_se import RadarMap
        from openpilot.selfdrive.controls.lib.radarheight_se import HighReader
        self._map = RadarMap()
        self._high = HighReader()
      md = sm['modelV2']
      if len(md.position.x) > 1 and len(md.orientationRate.z):
        high = self._high.ids()
        self._map.update(self.current_time, self.v_ego, float(md.orientationRate.z[0]),
                         [(c.dRel, c.yRel, c.vLead, i in high) for i, c in lead_tracks.items()], (list(md.position.x), list(md.position.y)))
    except Exception:
      cloudlog.exception("radarmap shadow failed, off for this drive")
      self._map_off = True

  def publish(self, pm: messaging.PubMaster):
    assert self.radar_state is not None

    radar_msg = messaging.new_message("radarState")
    radar_msg.valid = self.radar_state_valid
    radar_msg.radarState = self.radar_state
    pm.send("radarState", radar_msg)


# fuses camera and radar data for best lead detection
def main() -> None:
  config_realtime_process(5, Priority.CTRL_LOW)

  # wait for stats about the car to come in from controls
  cloudlog.info("radard is waiting for CarParams")
  CP = messaging.log_from_bytes(Params().get("CarParams", block=True), car.CarParams)
  cloudlog.info("radard got CarParams")

  # *** setup messaging
  sm = messaging.SubMaster(['modelV2', 'carState', 'liveTracks'], poll='modelV2')
  pm = messaging.PubMaster(['radarState'])

  RD = RadarD(CP.radarDelay)

  while 1:
    sm.update()

    RD.update(sm, sm['liveTracks'])
    RD.publish(pm)


if __name__ == "__main__":
  main()
