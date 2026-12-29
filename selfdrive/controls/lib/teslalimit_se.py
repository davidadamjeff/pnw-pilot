"""teslalimit-se: the speed limit the Tesla itself shows, read from CAN (driver 2026-12-29: follow the signs + 7 km/h).

The Tesla's own computer (HW3) broadcasts AutopilotStatus (0x399) with `DAS_fusedSpeedLimit`: its map, corrected by the
signs its cameras read. Checked against video 2026-12-29: road works signed 60 where the Tesla's map said 120 and OSM 80.
Read-only: nothing is sent to the car.

card.py decodes it and publishes the mem-param `TeslaSpeedLimit` {"kph", "t"}; speedadjust combines it with the OSM limit.
Everything downstream (limit + 7 km/h, confirm times, slew, "the driver changed the set -> his value applies") is
speedadjust's own and unchanged.
"""
import math

STATUS_ADDR, STATUS_BUS = 0x399, 2       # AutopilotStatus, from the Tesla's own computer
MAP_ADDR, MAP_BUS = 0x3C8, 0             # UI_driverAssistMapData: carries the unit
FLEET_ADDR, FLEET_BUS, FLEET_MUX = 0x238, 0, 4   # UI_driverAssistRoadSign: median speed of other Teslas here, 0.25 m/s
RAW_NONE = 31                            # "no limit" (autobahn)
STALE_S = 3.0                            # 0x399 comes at 2 Hz
FREE_KPH = 144.0                         # no limit, as a number: the next sign is then a drop. Just under speedadjust's
                                         # SANE_MAX_SL (90 mph)
MIN_KPH = 20.0                           # 5 and 10 are the Tesla map's filler on ramps and unmapped roads
PUBLISH_S = 0.5
MAP_HOLD_S = 5.0                         # a flickering OSM limit is held this long (== speedadjust's SL_HOLD_S)


class TeslaLimit:
  """Decodes the limit from the raw CAN frames card.py already has."""

  def __init__(self) -> None:
    self.kph = 0.0                       # 0 = unknown
    self.metric: bool | None = None      # unknown until the map frame is seen: no value without a unit
    self.t = -1e9
    self._t_pub = -1e9
    self.fleet_kph, self.fleet_t = 0.0, -1e9     # signmax-se: shown on the screen only

  def update(self, can_list, now: float) -> None:
    for _, frames in can_list:
      for f in frames:
        addr, dat, src = f[0], f[1], f[2]
        if addr == MAP_ADDR and src == MAP_BUS and len(dat) >= 1:
          self.metric = bool(dat[0] >> 7)
        elif addr == FLEET_ADDR and src == FLEET_BUS and len(dat) >= 3 and dat[0] == FLEET_MUX:
          self.fleet_kph, self.fleet_t = dat[2] * 0.25 * 3.6, now
        elif addr == STATUS_ADDR and src == STATUS_BUS and len(dat) >= 2 and self.metric is not None:
          raw = dat[1] & 31
          kph = FREE_KPH if raw == RAW_NONE else raw * 5.0 * (1.0 if self.metric else 1.609344)
          self.kph = min(kph, FREE_KPH) if kph >= MIN_KPH else 0.0
          self.t = now

  def publish(self, now: float) -> dict | None:
    """The mem-param value, at most every PUBLISH_S; None = nothing to write."""
    if now - self.t > STALE_S or now - self._t_pub < PUBLISH_S:
      return None
    self._t_pub = now
    return {"kph": self.kph, "t": now, "fleet": round(self.fleet_kph, 1) if now - self.fleet_t <= STALE_S else 0.0}


def parse(raw, now: float) -> float:
  """The mem-param as m/s, 0 = unknown (missing, malformed, stale)."""
  try:
    kph, t = float(raw["kph"]), float(raw["t"])
  except (TypeError, KeyError, ValueError):
    return 0.0
  if not (math.isfinite(kph) and math.isfinite(t)) or kph <= 0.0 or not -1.0 <= now - t <= STALE_S:
    return 0.0
  return min(kph, FREE_KPH) / 3.6


def parse_fleet(raw, now: float) -> float:
  """What other Teslas usually drive here, m/s, 0 = unknown."""
  try:
    kph, t = float(raw["fleet"]), float(raw["t"])
  except (TypeError, KeyError, ValueError):
    return 0.0
  return kph / 3.6 if 10.0 <= kph <= 250.0 and -1.0 <= now - t <= STALE_S else 0.0


class LimitMerge:
  """The lower of the two limits; whichever is known when only one is."""

  def __init__(self) -> None:
    self._map, self._map_t = 0.0, -1e9

  def __call__(self, osm: float, tesla: float, now: float) -> float:
    if osm > 0.0:
      self._map, self._map_t = osm, now
    if tesla <= 0.0:
      return osm                         # exactly as before: speedadjust's own dropout hold applies
    held = osm if osm > 0.0 else (self._map if now - self._map_t < MAP_HOLD_S else 0.0)
    return min(held, tesla) if held > 0.0 else tesla
