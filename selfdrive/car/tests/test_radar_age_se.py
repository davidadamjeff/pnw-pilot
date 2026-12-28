from openpilot.selfdrive.car.radar_age_se import RadarAge


def test_the_kept_frame_goes_stale_and_a_new_one_revives_it():
  age, frame = RadarAge(), object()
  assert age.update(None, 0.0) == (None, False)
  assert age.update(frame, 1.0) == (frame, False)
  assert age.update(frame, 1.4) == (frame, False)     # 8 Hz: the same frame for a few ticks is normal
  assert age.update(frame, 1.6) == (frame, True)      # silent: radard goes to the camera
  assert age.update(None, 1.7) == (frame, True)
  fresh = object()
  assert age.update(fresh, 1.8) == (fresh, False)


def test_a_radar_at_8_hz_never_looks_silent():
  age, frame = RadarAge(), None
  for i in range(1000):
    if i % 13 == 0:
      frame = object()
    assert not age.update(frame, i * 0.01)[1]


def test_a_radar_silent_from_the_start_is_reported():
  # radarfirst-se
  age = RadarAge()
  assert age.update(None, 100.0) == (None, False)
  assert age.update(None, 104.0) == (None, False)      # it may take a while to wake up
  assert age.update(None, 105.1) == (None, True)
  frame = object()
  assert age.update(frame, 106.0) == (frame, False)
