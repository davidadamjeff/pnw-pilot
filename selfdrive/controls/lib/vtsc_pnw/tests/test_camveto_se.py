"""camveto-se: a sharp map curve the camera clearly does not see (straight road well past it) is another road's."""
from openpilot.selfdrive.controls.lib.vtsc_pnw import vtsc_controller as VC

INF = float('inf')


class _C:
  _cam_veto = VC.VTSCController._cam_veto


def _c(pitch=0.0, blink=False):
  c = _C()
  c._tele_pitch, c._blinker = pitch, blink
  return c


def test_camera_straight_vetoes_a_sharp_map_curve():
  assert _c()._cam_veto(11.7, 62.0, 27.0, INF) is True          # A7 14:13: 42 km/h map curve at 62 m, camera straight
  assert _c()._cam_veto(11.7, 62.0, 27.0, 90.0) is True         # camera: gentle 324 km/h bend


def test_veto_keeps_real_curves():
  assert _c()._cam_veto(11.7, 62.0, 27.0, 15.0) is False        # camera sees it too
  assert _c()._cam_veto(11.7, 200.0, 27.0, INF) is False        # beyond what the camera can judge
  assert _c(pitch=0.04)._cam_veto(11.7, 62.0, 27.0, INF) is False   # climbing: a crest may hide it
  assert _c(pitch=None)._cam_veto(11.7, 62.0, 27.0, INF) is False   # no pitch reading: believe the map
  assert _c(blink=True)._cam_veto(11.7, 62.0, 27.0, INF) is False   # blinker: we may turn off
  assert _c()._cam_veto(11.7, 62.0, 10.0, INF) is False         # slow: town / junction
  assert _c()._cam_veto(25.0, 60.0, 33.0, 40.0) is False        # 90 km/h map curve, camera 144: not 2x + 40
