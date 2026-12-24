"""ussfront-se: lead distance source order radar -> front ultrasonic -> camera (driver 2026-12-22).

The Tesla's front-centre ultrasonic sensor (0x20E field 2, published by card in the mem param UltrasonicSides as "fc")
read within 0.1..0.2 m of the Bosch radar from 4.6 m down to 1.5 m in the 2026-12-22 A7 queue. Close up the radar can
drop the car ahead and the camera is coarse (it was 10 m off at 14:29). So at low speed, when the lead is missing, is
the camera's, or is clearly farther than what the sensor sees, the sensor's distance becomes the lead. Speed comes
from the distance change. Only used while there is reason to believe a car is ahead (camera lead probability or a
lead within the last few seconds), so a kerb or a wall never stops the car on its own.
"""
import time

USS_MAX_M = 4.5            # m, the sensor reads up to ~5 m; beyond 4.5 it is unreliable
USS_MAX_V = 25.0 / 3.6     # m/s, queue / parking-lot speeds only
USS_STALE_S = 0.6
USS_CLOSER_M = 0.7         # replace a radar lead only if the sensor sees the car this much closer
USS_RECENT_S = 3.0         # a lead within this long ago makes a sensor reading believable
USS_V_ALPHA = 0.3


class UssFrontLead:
  def __init__(self, mem=None) -> None:
    self._mem = mem
    self._last_lead_t = -1e9
    self._prev = None          # (t, d)
    self._vrel = 0.0
    self.active = False

  def _read(self, now: float):
    if self._mem is None:
      try:
        from openpilot.common.params import Params
        self._mem = Params("/dev/shm/params")
      except Exception:
        return None
    try:
      s = self._mem.get("UltrasonicSides")
      if not isinstance(s, dict) or now - float(s.get("t", 0.0)) > USS_STALE_S:
        return None
      return float(s.get("t", now)), float(s.get("fc", 5.0))
    except Exception:
      return None

  def update(self, lead: dict, v_ego: float, lead_prob: float, fc: float | None = None, now: float | None = None,
             t_fc: float | None = None) -> dict:
    now = time.monotonic() if now is None else now
    if lead.get("status"):
      self._last_lead_t = now
    if v_ego > USS_MAX_V:
      self._prev, self.active = None, False
      return lead
    if fc is None:
      r = self._read(now)
      t_fc, fc = r if r is not None else (None, None)
    t_fc = now if t_fc is None else t_fc               # speed from the sensor's own sample time (card: 10 Hz)
    if fc is None or not (0.2 < fc < USS_MAX_M):
      self._prev, self.active = None, False
      return lead
    if self._prev is None or t_fc - self._prev[0] > 1.0:
      self._prev = (t_fc, fc)
      self._vrel = max(-5.0, min(5.0, float(lead.get("vRel", 0.0)))) if lead.get("status") else 0.0   # first echo
    elif t_fc - self._prev[0] > 0.05:
      raw = (fc - self._prev[1]) / (t_fc - self._prev[0])
      self._vrel += USS_V_ALPHA * (max(-5.0, min(5.0, raw)) - self._vrel)
      self._prev = (t_fc, fc)
    believable = lead_prob > 0.5 or now - self._last_lead_t < USS_RECENT_S
    radar_ok = bool(lead.get("status")) and bool(lead.get("radar")) and float(lead.get("dRel", 1e9)) < fc + USS_CLOSER_M
    if not believable or radar_ok:
      self.active = False
      return lead
    if lead.get("status") and float(lead.get("dRel", 0.0)) < fc - USS_CLOSER_M:
      self.active = False                              # the camera's car is nearer than the echo: never move a lead away
      return lead
    if v_ego < 0.5:
      self._last_lead_t = now                          # standing behind it: it is there until the sensor says otherwise
    self.active = True
    v_lead = max(0.0, v_ego + self._vrel)
    return {
      "dRel": fc, "yRel": 0.0, "vRel": v_lead - v_ego, "vLead": v_lead, "vLeadK": v_lead,
      "aLeadK": 0.0, "aLeadTau": 0.3, "fcw": False, "modelProb": float(lead_prob),
      "status": True, "radar": False, "radarTrackId": -2,
    }
