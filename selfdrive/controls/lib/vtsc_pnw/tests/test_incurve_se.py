"""incurve-se: trim toward the camera curve speed while already inside a curve (apex only 0-30 m ahead)."""
import types
import time
import pytest
from openpilot.selfdrive.controls.lib.vtsc_pnw import vtsc_controller as VC
from openpilot.selfdrive.controls.lib.vtsc_pnw.tests import test_vtsc_pnw as T


@pytest.fixture(autouse=True)
def _apex_states(monkeypatch):
  monkeypatch.setattr(VC, "CURVE_PROFILE_ON", False)   # incurve-se belongs to the apex states (now the fallback)


def _model(k, apex_d, v, yaw):
  m = T._fake_model(k, apex_d, v)
  m.orientationRate.z[0] = yaw                 # the car's yaw rate now; later points carry the curve ahead
  return m


def _ctrl():
  c = T._make_ctrl()
  gb = c.params.get_bool
  c.params.get_bool = lambda k, *a, **kw: False if k == "DisableVtscVision" else gb(k, *a, **kw)
  return c


def _run(c, k, apex_d, v, yaw, n=40, v_cruise=25.0):
  out = None
  for _ in range(n):
    c._last_t = time.monotonic() - 0.05
    c.cap({'modelV2': _model(k, apex_d, v, yaw)}, v_cruise, v)
    out = c.msg["vTarget"]
  return out


def test_in_curve_trims_gently_toward_camera_speed():
  c = _ctrl()
  v, k = 25.0, 1.0 / 180.0                     # 90 km/h in a 180 m curve: camera ~ 72 km/h, apex 10 m ahead
  out = _run(c, k, 10.0, v, yaw=(v * v * k) / v)
  assert c._tele_incurve
  assert out < v - 1.0                          # it slows (2 s at <= 0.8 m/s^2 -> about 1.6 m/s)
  assert out >= v - 0.8 * 2.0 - 0.3             # but gently


def test_no_trim_when_not_actually_turning():
  c = _ctrl()
  v, k = 25.0, 1.0 / 180.0                     # camera sees a curve 10 m ahead but the car goes straight (ramp)
  out = _run(c, k, 10.0, v, yaw=0.0)
  assert not c._tele_incurve
  assert out >= 25.0 - VC.C.CONFIDENCE_CUT - 1e-3

