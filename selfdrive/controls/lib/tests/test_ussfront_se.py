from openpilot.selfdrive.controls.lib.ussfront_se import UssFrontLead

RADAR = {"status": True, "radar": True, "dRel": 3.1, "vLead": 0.0}
CAM = {"status": True, "radar": False, "dRel": 6.0, "vLead": 0.0}
NONE = {"status": False}


def _feed(u, lead, v, prob, ds, dt=0.1):
  out, t = None, 100.0
  for d in ds:
    t += dt
    out = u.update(lead, v, prob, fc=d, now=t, t_fc=t)
  return out


def test_radar_first_when_it_agrees():
  u = UssFrontLead(mem=object())
  assert _feed(u, RADAR, 1.0, 0.9, [3.0] * 5) is RADAR and not u.active


def test_sensor_beats_camera_and_a_lost_radar():
  u = UssFrontLead(mem=object())
  out = _feed(u, CAM, 1.0, 0.9, [3.0] * 5)
  assert out["status"] and out["dRel"] == 3.0 and u.active
  out = _feed(UssFrontLead(mem=object()), NONE, 1.0, 0.9, [2.0] * 5)        # radar dropped the car, camera sure
  assert out["status"] and out["dRel"] == 2.0


def test_closing_speed_from_the_distance():
  out = _feed(UssFrontLead(mem=object()), NONE, 2.0, 0.9, [4.0 - 0.2 * i for i in range(15)])   # closing 2 m/s
  assert out["vLead"] < 0.6


def test_no_car_believed_or_too_fast_or_too_far():
  assert _feed(UssFrontLead(mem=object()), NONE, 1.0, 0.1, [2.0] * 5) is NONE  # kerb/wall, no car seen: ignored
  assert _feed(UssFrontLead(mem=object()), CAM, 10.0, 0.9, [2.0] * 5) is CAM   # 36 km/h: not used
  assert _feed(UssFrontLead(mem=object()), CAM, 1.0, 0.9, [5.0] * 5) is CAM    # out of range
