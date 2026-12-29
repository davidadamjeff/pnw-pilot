"""leadconfirm-se: no braking for a car the camera only believed in for a frame or two (2026-12-28 22:52)."""
import pytest

from openpilot.selfdrive.controls.lib.leadconfirm_se import LeadConfirm

V = 139 / 3.6
NONE = {"status": False}


def lead(d, dv_kmh, radar=False):
  return {"status": True, "dRel": d, "vRel": dv_kmh / 3.6, "vLead": V + dv_kmh / 3.6, "radar": radar}


def first(ticks, v=V):
  """Index of the first lead let through; ticks: (lead, prob, off_path, cnt)."""
  c = LeadConfirm()
  for i, (ld, p, off, cnt) in enumerate(ticks):
    if c.update(100.0 + i * 0.05, v, ld, p, off, cnt) and ld["status"]:
      return i
  return None


def test_bookmark_2252_truck_beside_us_and_camera_blips():
  truck, cam, no = lead(84.0, -58, True), lead(100.0, -19), NONE
  ticks = []
  for _ in range(6):                                            # 0.1 s of belief, then the filter's tail, then nothing
    ticks += [(truck, 0.6, 2.5, 200)] * 2 + [(truck, 0.2, 2.5, 200)] * 3 + [(no, 0.1, None, 0)] * 5 + [(cam, 0.55, None, 0)]
  assert first(ticks) is None


def test_a_real_car_far_ahead_waits_a_third_of_a_second():
  assert first([(lead(100.0, -25), 0.8, None, 0)] * 40) == 5
  assert first([(lead(100.0, -25, True), 0.8, 1.4, 200)] * 40) == 5


def test_radar_and_camera_together_on_our_path_do_not_wait():
  assert first([(lead(100.0, -40, True), 0.6, 0.3, 50)] * 5) == 0


def test_radar_car_beside_the_path_is_accepted_if_the_camera_insists():
  assert first([(lead(90.0, -30, True), 0.9, 2.5, 200)] * 40) == 19


@pytest.mark.parametrize("ld,v", [(lead(55.0, -10), V), (lead(90.0, -10), 60 / 3.6), (lead(110.0, -130), V)])
def test_near_slow_or_urgent_never_waits(ld, v):
  assert first([(ld, 0.55, None, 0)] * 5, v) == 0


def test_a_followed_car_is_kept_through_gaps_but_another_car_must_be_confirmed():
  c, t = LeadConfirm(), 0.0
  def run(ld, p, n, off=None):
    nonlocal t
    out = []
    for _ in range(n):
      t += 0.05
      out.append(c.update(t, V, ld, p, off, 200 if ld.get("radar") else 0))
    return out
  run(lead(95.0, -5), 0.9, 20)
  run(NONE, 0.2, 10)
  assert all(run(lead(94.0, -6), 0.55, 3))                       # the same car again
  assert not any(run(lead(84.0, -58, True), 0.6, 4, 2.5))        # the truck beside us is not it


def test_garbage_is_passed_on_untouched():
  assert LeadConfirm().update(0.0, V, lead(float("nan"), 0), 0.9, None, 0)
