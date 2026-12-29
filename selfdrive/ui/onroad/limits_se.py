"""signmax-se: what the MAX box, the limit sign and the "Teslor" box show (driver 2026-12-29). Display only.

- max_ms:   the speed openpilot is really heading for when speedadjust has lowered it (sign, camera, police): the MAX box
            says 107, not 127, while a 100 sign applies.
- limit_ms: the limit speedadjust follows: the lower of the map's and the one the Tesla shows. FREE = no limit.
- fleet_ms: what other Teslas usually drive here (median, from the Tesla's own map data), refreshed every 3 s.
Two small reads from memory twice a second, shared by the widgets.
"""
import math
import time

from openpilot.common.params import Params
from openpilot.selfdrive.controls.lib.teslalimit_se import (
  FREE_KPH,
  LimitMerge,
  parse,
  parse_fleet,
)

_READ_S, _FLEET_S, _STATUS_STALE_S = 0.5, 3.0, 1.5
FREE_MS = FREE_KPH / 3.6


class LimitsSE:
  def __init__(self, mem=None) -> None:
    self._mem = mem
    self._merge = LimitMerge()
    self._t = self._t_fleet = -1e9
    self.max_ms = self.limit_ms = self.fleet_ms = 0.0      # 0 = nothing to show

  def refresh(self, osm_ms: float, now: float | None = None) -> None:
    now = time.monotonic() if now is None else now
    if now - self._t < _READ_S:
      return
    self._t = now
    try:
      if self._mem is None:
        self._mem = Params("/dev/shm/params")
      raw, status = self._mem.get("TeslaSpeedLimit"), self._mem.get("SpeedAdjustStatus")
    except Exception:  # noqa: BLE001
      raw = status = None                                  # the plain set speed and the map's limit, as before
    self.limit_ms = self._merge(osm_ms if math.isfinite(osm_ms) else 0.0, parse(raw, now), now)
    if now - self._t_fleet >= _FLEET_S:
      self._t_fleet = now
      self.fleet_ms = parse_fleet(raw, now)
    self.max_ms = 0.0
    try:
      if -1.0 <= now - float(status["t"]) <= _STATUS_STALE_S and status["tgt"] is not None:
        self.max_ms = max(float(status["tgt"]), 0.0)
    except (TypeError, KeyError, ValueError):
      pass

  @property
  def free(self) -> bool:
    return self.limit_ms >= FREE_MS - 0.1


limits_se = LimitsSE()
