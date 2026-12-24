"""gasbrake-se: after the driver lets go of the gas, the Tesla code opens the limit for how fast braking may build up
(DAS_jerkMin) from 0 to -4.9 m/s^3 over 20 s. The logs of 2026-12-22 show the car obeys it: about 1 m/s^2 of braking took
1 to 2.4 s instead of 0.3 s. Here the limit opens faster, but only while openpilot asks for real braking and the gas is
released. Light braking, gas and everything sent while the driver presses the gas stay exactly as they were, and no value
goes beyond the one the car gets in normal driving."""

ASK = (0.5, 1.0, 3.0)        # m/s^2 of braking asked for
OPEN = (0.0, 1.5, 4.9)       # m/s^3 the limit is opened to
STEP = 0.5                   # m/s^3 per message (25 Hz): from closed to fully open in 0.4 s


def opened(accel: float) -> float:
  """The jerk limit (>= 0) the asked braking needs."""
  ask = -accel
  if not ask > ASK[0]:       # also NaN
    return 0.0
  for i in range(1, len(ASK)):
    if ask <= ASK[i]:
      return OPEN[i - 1] + (OPEN[i] - OPEN[i - 1]) * (ask - ASK[i - 1]) / (ASK[i] - ASK[i - 1])
  return OPEN[-1]


class BrakeAfterGas:
  """Wraps create_longitudinal_command of the car's message builder; the builder's own ramp goes on untouched."""

  def __init__(self, can) -> None:
    self._can, self._make = can, can.create_longitudinal_command
    self._extra = 0.0
    ccp = can.CCP
    self._min, self._ramp = float(ccp.JERK_LIMIT_MIN), float(ccp.JERK_RAMP_RATE)
    float(can.jerk_lower)    # raises here, not while driving, if the builder has no such limit
    can.create_longitudinal_command = self.create

  def create(self, acc_state, accel, counter, v_ego, active, gas_pressed):
    can, base = self._can, self._can.jerk_lower
    want = opened(accel) if active and not gas_pressed else 0.0
    self._extra = min(want, max(self._extra, -base) + STEP) if want > 0.0 else 0.0
    if self._extra <= self._ramp - base:                         # the normal ramp is already open enough
      return self._make(acc_state, accel, counter, v_ego, active, gas_pressed)
    try:
      can.jerk_lower = max(-self._extra + self._ramp, self._min)  # the builder takes one ramp step more itself
      return self._make(acc_state, accel, counter, v_ego, active, gas_pressed)
    finally:
      can.jerk_lower = max(base - self._ramp, self._min)          # and the normal ramp goes on where it was


def attach(controller):
  """The wrapper, or None if this car's message builder is not the one it was written for."""
  try:
    return BrakeAfterGas(controller.tesla_can)
  except (AttributeError, TypeError, ValueError):
    return None
