"""policebudget-se: own-key (direct OpenWebNinja) police polling on a tiny monthly quota.

The free OpenWebNinja plan allows 50 requests/month, so polling is rationed:
  * a poll window opens only on a "long" drive: the drive has lasted >= activate_after_drive_s
    (default 30 min) OR the car has been continuously >= activate_speed_kmh (80 km/h) for
    activate_speed_hold_s (10 min);
  * once open: poll immediately, then every interval_s (default 1 h) until the drive ends;
  * standing still for idle_end_s (10 min) pauses the drive (no polls); moving again within pause_keep_s
    (60 min, a charging stop) continues it, longer ends it;
  * also polls early when the car is about to leave the last box (see box_for / near_edge);
  * a persistent per-month counter hard-stops at monthly_cap (default 50, the free plan's limit).
Pure/stdlib so it is unit-testable off-device. Times are monotonic seconds; the counter file is the
only persistence. Never raises: a broken counter file fails CLOSED (no poll)."""
import json
import math
import os
import time

DEFAULTS = {
  "monthly_cap": 50,       # the free plan's hard limit; counted before sending, never exceeded
  "activate_after_drive_s": 1800,
  "activate_speed_kmh": 80.0,
  "activate_speed_hold_s": 600,
  "interval_s": 3600,
  "moving_kmh": 5.0,
  "idle_end_s": 600,
  "bbox_deg": 0.8,          # ~±90 km lat: an hourly poll should cover the next hour of driving
  # roadtrip-se (2026-12-22): a charging/food stop shorter than this keeps the poll window and the hourly
  # clock (before: every stop >= 10 min ended the drive and the next poll waited another 30 min)
  "pause_keep_s": 3600,
  # roadtrip-se: the box is square in km (lon half-width / cos(lat)) and centred ahead of the car (ahead_frac
  # x half-width along the GPS bearing); a new poll is due when the point edge_km ahead leaves it (at most
  # every min_gap_s), not only hourly
  "ahead_frac": 0.5,
  "edge_km": 30.0,
  "min_gap_s": 1200,
  "max_alerts": 200,        # API max; results are newest-first, so fresh police reports are never crowded out
}
USAGE_FILE = "/data/pnw/location/police_budget_usage.json"
CFG_FILE = "/data/pnw/location/police_proxy.json"

# wazetypes-se: Waze alert types fetched in the SAME lookup (no extra quota), each behind its own toggle.
# Names verified against a live OpenWebNinja response (2026-11-18, Stockholm): POLICE, HAZARD,
# ROAD_CLOSED, JAM; ACCIDENT accepted by the alert_types filter.
WAZE_TYPES = {
  "POLICE": "PoliceReports",
  "ACCIDENT": "AccidentReports",
  "HAZARD": "HazardReports",
  "ROAD_CLOSED": "RoadClosureReports",
}
_HAZARD_LABELS = {
  "HAZARD_ON_ROAD_POT_HOLE": "Pothole",
  "HAZARD_ON_ROAD_LANE_CLOSED": "Lane closed",
  "HAZARD_ON_ROAD_CONSTRUCTION": "Roadwork",
  "HAZARD_ON_ROAD_CAR_STOPPED": "Stopped car",
  "HAZARD_ON_SHOULDER_CAR_STOPPED": "Stopped car (shoulder)",
  "HAZARD_ON_ROAD_OBJECT": "Object on road",
  "HAZARD_ON_ROAD_ROAD_KILL": "Roadkill",
  "HAZARD_ON_SHOULDER_ANIMALS": "Animals",
  "HAZARD_ON_ROAD_ICE": "Ice",
  "HAZARD_WEATHER_FOG": "Fog",
  "HAZARD_WEATHER_FLOOD": "Flood",
  "HAZARD_WEATHER_HAIL": "Hail",
  "HAZARD_WEATHER_HEAVY_SNOW": "Heavy snow",
}


def type_label(typ, subtype) -> str:
  """Short English overlay label for a non-police Waze alert."""
  if typ == "ACCIDENT":
    return "Major accident" if subtype == "ACCIDENT_MAJOR" else "Accident"
  if typ == "ROAD_CLOSED":
    return "Road closed"
  if typ == "HAZARD":
    if subtype in _HAZARD_LABELS:
      return _HAZARD_LABELS[subtype]
    if subtype and str(subtype).startswith("HAZARD_WEATHER"):
      return "Weather"
    return "Hazard"
  return str(typ or "").title()


def usage_summary(cfg_path=None, path=None, now_epoch=None):
  """-> (used, cap) for the Settings screen. used None = counter unreadable; cap from the device config."""
  cap = DEFAULTS["monthly_cap"]
  try:
    with open(CFG_FILE if cfg_path is None else cfg_path) as f:
      cap = settings(json.load(f).get("budget"))["monthly_cap"]
  except (OSError, ValueError, AttributeError):
    pass
  _, used = read_usage(path, now_epoch)
  return used, int(cap)


def settings(cfg_budget) -> dict:
  s = dict(DEFAULTS)
  if isinstance(cfg_budget, dict):
    for k, v in cfg_budget.items():
      if k in DEFAULTS and isinstance(v, (int, float)) and not isinstance(v, bool) and v > 0:
        s[k] = v
  return s


class DriveGate:
  """Decides when an own-key poll is due. Feed update(now, speed_ms) every few seconds."""
  def __init__(self, s: dict):
    self.s = s
    self.drive_start = None      # monotonic start of the current drive (None = parked)
    self.last_moving = None      # last time speed >= moving_kmh
    self.fast_since = None       # start of the current continuous >= activate_speed_kmh streak
    self.active = False          # poll window open for this drive
    self.last_poll = None
    self.box = None              # (south, west, north, east) of the last poll
    self.paused = False          # standing still >= idle_end_s, drive kept for pause_keep_s

  def update(self, now: float, speed_ms):
    s = self.s
    kmh = None if speed_ms is None else speed_ms * 3.6
    if kmh is not None and kmh >= s["moving_kmh"]:
      if self.drive_start is None:
        self.drive_start = now
      self.last_moving = now
      self.paused = False
    if self.drive_start is not None:
      still = now - self.last_moving if self.last_moving is not None else float("inf")
      if still >= s["pause_keep_s"]:            # a real stop: the drive is over
        self.drive_start = self.last_moving = self.fast_since = self.last_poll = self.box = None
        self.active = self.paused = False
        return
      if still >= s["idle_end_s"]:              # a charging/food stop: no polls, but keep the window
        self.paused = True
        self.fast_since = None
        return
    if kmh is not None and kmh >= s["activate_speed_kmh"]:
      self.fast_since = now if self.fast_since is None else self.fast_since
    else:
      self.fast_since = None
    if self.drive_start is not None and not self.active:
      long_drive = now - self.drive_start >= s["activate_after_drive_s"]
      fast_hold = self.fast_since is not None and now - self.fast_since >= s["activate_speed_hold_s"]
      if long_drive or fast_hold:
        self.active = True

  def due(self, now: float, pos=None, bearing=None) -> bool:
    if not self.active or self.paused:
      return False
    if self.last_poll is None or now - self.last_poll >= self.s["interval_s"]:
      return True
    return (pos is not None and now - self.last_poll >= self.s["min_gap_s"]
            and near_edge(self.box, pos[0], pos[1], bearing, self.s["edge_km"]))

  def mark_polled(self, now: float, box="keep"):
    self.last_poll = now
    if box != "keep":
      self.box = box

  def reason(self, now: float) -> str:
    if self.drive_start is None:
      return "own key: parked"
    if not self.active:
      return "own key: waiting (30 min / 10 min ≥80)"
    if self.paused:
      return "own key: stopped (window kept 60 min)"
    left = int(max(0, self.s["interval_s"] - (now - (self.last_poll or now))) // 60)
    return f"own key: next in {left} min"


def _ahead(lat: float, lon: float, bearing_deg: float, km: float):
  b = math.radians(bearing_deg)
  dlat = km * math.cos(b) / 111.0
  dlon = km * math.sin(b) / (111.0 * max(0.2, math.cos(math.radians(lat))))
  return lat + dlat, lon + dlon


def box_for(lat: float, lon: float, bearing, s: dict):
  """(south, west, north, east): square in km, ahead_frac x half-width ahead along bearing (None = centred)."""
  bb = float(s["bbox_deg"])
  half_km = bb * 111.0
  if bearing is not None:
    lat, lon = _ahead(lat, lon, float(bearing), half_km * float(s["ahead_frac"]))
  bl = bb / max(0.2, math.cos(math.radians(lat)))
  return lat - bb, lon - bl, lat + bb, lon + bl


def near_edge(box, lat: float, lon: float, bearing, edge_km: float) -> bool:
  """True when the point edge_km ahead (or any point within edge_km, no bearing) is outside box."""
  if box is None:
    return False
  s_, w, n, e = box
  if bearing is None:
    m = edge_km / 111.0
    ml = m / max(0.2, math.cos(math.radians(lat)))
    return not (s_ + m <= lat <= n - m and w + ml <= lon <= e - ml)
  la, lo = _ahead(lat, lon, float(bearing), edge_km)
  return not (s_ <= la <= n and w <= lo <= e)


def _month(epoch: float) -> str:
  return time.strftime("%Y-%m", time.gmtime(epoch))


def read_usage(path=None, now_epoch=None):
  """-> (month, used). Missing file -> (this month, 0). Corrupt file -> (this month, None) = fail closed."""
  path = USAGE_FILE if path is None else path
  now_epoch = time.time() if now_epoch is None else now_epoch  # noqa: TID251 -- calendar month needs wall clock
  m = _month(now_epoch)
  try:
    with open(path) as f:
      d = json.load(f)
    used = int(d.get("used", 0))
    return m, (used if d.get("month") == m else 0)
  except FileNotFoundError:
    return m, 0
  except (OSError, ValueError, TypeError, AttributeError):
    return m, None


def quota_left(cap, path=None, now_epoch=None) -> int:
  _, used = read_usage(path, now_epoch)
  return 0 if used is None else max(0, int(cap) - used)


def record_use(path=None, now_epoch=None) -> int:
  """Count ONE request BEFORE it is sent (a request that fails still costs quota). Atomic write."""
  path = USAGE_FILE if path is None else path
  m, used = read_usage(path, now_epoch)
  used = (used or 0) + 1
  tmp = path + ".tmp"
  try:
    os.makedirs(os.path.dirname(path), exist_ok=True)
    with open(tmp, "w") as f:
      json.dump({"month": m, "used": used}, f)
      f.flush()
      os.fsync(f.fileno())
    os.replace(tmp, path)
  except OSError:
    pass
  return used
