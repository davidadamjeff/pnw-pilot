"""radarage-se: the Bosch interface hands out its last frame on every tick, so a radar that went silent looks alive.
A frame counts as new only when it is another object than the one before."""

STALE_S = 0.5      # s without a new Bosch frame (8 Hz)


class RadarAge:
  def __init__(self) -> None:
    self._last, self._t = None, 0.0

  def update(self, frame, now: float):
    """Returns (last frame or None, silent)."""
    if frame is not None and frame is not self._last:
      self._last, self._t = frame, now
    return self._last, self._last is not None and now - self._t > STALE_S
