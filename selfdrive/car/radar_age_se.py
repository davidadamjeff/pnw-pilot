"""radarage-se: the Bosch interface hands out its last frame on every tick, so a radar that went silent looks alive.
A frame counts as new only when it is another object than the one before."""

STALE_S = 0.5      # s without a new Bosch frame (8 Hz)
FIRST_S = 5.0      # s from the start without any frame at all -> silent too (radarfirst-se)


class RadarAge:
  def __init__(self) -> None:
    self._last, self._t, self._t0 = None, 0.0, None

  def update(self, frame, now: float):
    """Returns (last frame or None, silent)."""
    if self._t0 is None:
      self._t0 = now
    if frame is not None and frame is not self._last:
      self._last, self._t = frame, now
    if self._last is None:
      return None, now - self._t0 > FIRST_S
    return self._last, now - self._t > STALE_S
