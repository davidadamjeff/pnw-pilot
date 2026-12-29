"""radarheight-se: which radar points hang above the road (bridge, tunnel roof, sign), told by the radar itself. LOG ONLY.

The Bosch radar sends a height for about half of its points (`dZ`, RadarPoint*_B). The opendbc submodule parses it but
leaves it out of RadarPoint, and that repo is not ours. So card.py reads it from the same parser and tells radard which
track ids are high: mem-param `RadarHigh`. Only the silent radar map (radarmap_shadow_se) uses it: no lead, gas, brake
or steering. On 567 logged segments the map's wrong things on our path went from 107 to 17 with it (2026-12-29)."""
import time

HIGH_M = 2.5                  # m: cars are ~0.8, what we drove under 4.5-6. No height given (raw 0 = -5 m) = not high
EVERY = 5                     # card runs at 100 Hz
BEAT_S = 1.0                  # sent when it changes, and at least this often
STALE_S = 3.0


class HighPoints:
  """card.py: {"t", "ids"} when there is something to send, else None."""

  def __init__(self) -> None:
    self._n, self._t, self._sent = 0, -1e9, None
    self._high: dict[int, int] = {}                      # slot -> track id

  def step(self, ri, now: float) -> dict | None:
    self._n += 1
    if self._n % EVERY or not getattr(ri, "bosch_radar", False) or ri.rcp is None:
      return None
    high = {}
    for i, p in ri.pts.items():
      b = ri.rcp.vl[f"RadarPoint{i}_B"]
      if ri.rcp.vl[f"RadarPoint{i}_A"]["Index"] != b["Index2"]:
        up = self._high.get(i) == p.trackId              # halves of two frames: what it was
      else:
        up = b["dZ"] > HIGH_M
      if up:
        high[i] = p.trackId
    self._high = high
    ids = sorted(high.values())
    if ids == self._sent and now - self._t < BEAT_S:
      return None
    self._sent, self._t = ids, now
    return {"t": now, "ids": ids}


class HighReader:
  """radard.py: the ids now. Nothing to read, old or broken = none, and the map works as without heights."""

  def __init__(self, mem=None) -> None:
    if mem is None:
      from openpilot.common.params import Params
      mem = Params("/dev/shm/params")
    self._mem = mem

  def ids(self, now: float | None = None) -> set[int]:
    try:
      s = self._mem.get("RadarHigh")
      now = time.monotonic() if now is None else now
      return set(s["ids"]) if s and 0.0 <= now - s["t"] < STALE_S else set()
    except Exception:
      return set()
