"""mapcurve2-se: the map as an early hint for curves, checked by shape against the camera path."""
import math
from types import SimpleNamespace as NS

import pytest

from openpilot.selfdrive.controls.lib.vtsc_pnw import map_curve_se as MC

DT = 0.05
LAT, LON = 55.0, 12.0


def road(start, radius, angle=1.2, right=True, length=600.0, step=10.0):
  """Map points of a road going north, then a curve start m ahead of (LAT, LON), then straight on."""
  pts, e, n, h, s = [], 0.0, -100.0, 0.0, -100.0
  while s < length:
    in_c = start <= s and abs(h) < angle
    pts.append({"latitude": LAT + math.degrees(n / 6371000.0), "longitude": LON + math.degrees(e / 6371000.0 / math.cos(math.radians(LAT))),
                "velocity": math.sqrt(2.4 * radius) if in_c else 80.0})
    if in_c:
      h += (1 if right else -1) * step / radius
    e, n, s = e + step * math.sin(h), n + step * math.cos(h), s + step
  return pts


def model(v, start, radius, right=True, angle=1.2):
  """The camera path: the same curve start m ahead (radius None = straight)."""
  x = [v * t for t in MC.T_IDXS]
  end = 0.0 if radius is None else start + radius * angle
  z = [0.0 if radius is None or not start <= q <= end else (v / radius) * (1 if right else -1) for q in x]
  return NS(position=NS(x=x), orientationRate=NS(z=z))


def drive(start=300.0, radius=80.0, cam=lambda left, v: model(v, left, 80.0), v0=25.0, seconds=30.0, shift=0.0, **kw):
  """Closed loop: the car follows the cap (never faster than v0). Returns [(left to the curve, v, cap, say)]."""
  mc, x, v, out, pts = MC.MapCurve(), 0.0, v0, [], road(start + shift, radius)
  for _ in range(int(seconds / DT)):
    left = start - x
    if left < 0.0:
      break
    lat = LAT + math.degrees(x / 6371000.0)
    cap = mc.update(pts, lat, LON, 0.0, 0.0, cam(left, v), v, v0, DT, **kw)
    a = max(min((cap if cap is not None else v0) - v, 1.0 * DT), -1.5 * DT)
    v += a
    x += v * DT
    out.append((left, v, cap, mc.say))
  return out


@pytest.mark.parametrize("shift", [-25.0, 0.0, 25.0])
def test_a_real_curve_is_slowed_for_early_and_gently(shift):
  o = drive(shift=shift)
  vc = math.sqrt(2.4 * 80.0)
  assert o[-1][1] < vc + 2.5
  assert max((a[1] - b[1]) / DT for a, b in zip(o, o[1:], strict=False)) < MC.BRAKE_A + 0.1
  assert next(left for left, _, cap, _ in o if cap is not None) > 180.0


def test_a_curve_on_another_road_costs_little_and_is_dropped():
  o = drive(cam=lambda left, v: model(v, left, None))
  assert min(v for _, v, _, _ in o) > 25.0 - 8.0
  assert all(cap is None or cap > v for left, v, cap, _ in o if left < 45.0)
  assert max((a[1] - b[1]) / DT for a, b in zip(o, o[1:], strict=False)) < MC.EASE_A + 0.1


def test_the_camera_turning_the_other_way_is_no_agreement():
  assert MC.judge(MC.road_ahead(road(60.0, 80.0), LAT, LON, 0.0, 0.0), 80.0, MC.camera_heading(model(25.0, 60.0, 80.0, right=False))) == "no"
  assert MC.judge(MC.road_ahead(road(60.0, 80.0), LAT, LON, 0.0, 0.0), 80.0, MC.camera_heading(model(25.0, 60.0, 80.0))) == "agree"


@pytest.mark.parametrize("bad", ["empty", "nan"])
def test_a_broken_camera_path_is_not_proof_of_a_straight_road(bad):
  m = model(25.0, 60.0, 80.0)
  if bad == "empty":
    m.position.x = []
  else:
    m.orientationRate.z[5] = float("nan")
  assert MC.camera_heading(m) is None
  o = drive(cam=lambda left, v: m)
  assert o[-1][1] < 25.0 - 3.0
  assert max((a[1] - b[1]) / DT for a, b in zip(o, o[1:], strict=False)) < MC.EASE_A + 0.1


@pytest.mark.parametrize("age,bearing,east", [(9.0, 0.0, 0.0), (-3.0, 0.0, 0.0), (1.0, 90.0, 0.0), (1.0, 0.0, 40.0)])
def test_old_fix_or_another_road_says_nothing(age, bearing, east):
  mc = MC.MapCurve()
  lon = LON + math.degrees(east / 6371000.0 / math.cos(math.radians(LAT)))
  for _ in range(40):
    assert mc.update(road(150.0, 80.0), LAT, lon, bearing, age, model(25.0, 150.0, 80.0), 25.0, 25.0, DT) is None


def test_a_junction_turn_needs_the_blinker_or_the_camera():
  kw = dict(start=200.0, radius=20.0, cam=lambda left, v: model(v, left, None), v0=16.0)
  assert all(cap is None for left, _, cap, _ in drive(**kw))
  assert any(cap is not None for left, _, cap, _ in drive(blinker=True, **kw))
