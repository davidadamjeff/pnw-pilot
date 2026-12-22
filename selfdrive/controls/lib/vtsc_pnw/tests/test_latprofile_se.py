"""latprofile-se: curve speed from the driver's speed-dependent lateral accel (curve log 2026-12-22)."""
from openpilot.selfdrive.controls.lib.vtsc_pnw.vtsc_pnw import lat_profile, v_safe_profile, rescale_curve_speed

KMH = 3.6


def test_profile_points():
  assert abs(lat_profile(30 / KMH) - 2.5) < 1e-9 and abs(lat_profile(70 / KMH) - 1.8) < 1e-9
  assert abs(lat_profile(150 / KMH) - 1.5) < 1e-9


def test_driver_curves():
  # (radius m, the driver's own speed km/h) from the 2026-12-22 log; the profile lands within ~10 km/h
  for r, v_drv in ((44, 43), (63, 48), (151, 63), (273, 75), (283, 74)):
    v = v_safe_profile(1.0 / r) * KMH
    assert abs(v - v_drv) < 11, (r, v, v_drv)
    k = 1.0 / r
    assert abs((v / KMH) ** 2 * k - lat_profile(v / KMH)) < 0.01      # on the profile


def test_slower_than_fixed_2p2_on_wide_curves_faster_on_tight():
  assert v_safe_profile(1 / 300.0) < (2.2 * 300.0) ** 0.5
  assert v_safe_profile(1 / 40.0) > (2.2 * 40.0) ** 0.5


def test_straight_and_rescale():
  assert v_safe_profile(0.0) == float('inf')
  v_old = (2.2 * 400.0) ** 0.5                       # a 400 m curve at 2.2 m/s^2
  assert abs(rescale_curve_speed(v_old, 2.2) - v_safe_profile(1 / 400.0)) < 1e-6
  assert rescale_curve_speed(0.0, 2.2) == 0.0
