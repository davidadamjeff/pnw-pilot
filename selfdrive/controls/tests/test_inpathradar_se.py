"""inpathradar-se: a closer moving radar car in our path beats a camera lead that is too far away."""
from types import SimpleNamespace as NS
from openpilot.selfdrive.controls.radard import inpath_radar_track

PATH = ([0.0, 50.0, 100.0], [0.0, 0.0, 0.0])


def _t(d, y, vl, cnt=30):
  return NS(dRel=d, yRel=y, vLead=vl, cnt=cnt)


def test_bookmark_1428_camera_10m_too_far():
  # radar: car straight ahead at 28 m doing 20 m/s; camera lead at 40 m
  tracks = {25: _t(28.0, 0.1, 20.0), 31: _t(69.0, 0.6, 17.0)}
  assert inpath_radar_track(tracks, 20.5, PATH, 40.0) is tracks[25]


def test_no_override_for_neighbour_lane_static_new_or_not_closer():
  assert inpath_radar_track({1: _t(28.0, 3.5, 20.0)}, 20.0, PATH, 40.0) is None     # next lane
  assert inpath_radar_track({1: _t(28.0, 0.0, 0.5)}, 20.0, PATH, 40.0) is None      # static (bridge / sign)
  assert inpath_radar_track({1: _t(28.0, 0.0, 20.0, cnt=3)}, 20.0, PATH, 40.0) is None   # not established
  assert inpath_radar_track({1: _t(38.5, 0.0, 20.0)}, 20.0, PATH, 40.0) is None     # same car (within 3 m)
  assert inpath_radar_track({1: _t(28.0, 0.0, 20.0)}, 20.0, None, 40.0) is None     # no path


def test_follows_the_path_in_a_curve():
  curve = ([0.0, 30.0, 60.0], [0.0, 2.0, 8.0])            # path bends right (+y)
  assert inpath_radar_track({1: _t(30.0, -2.0, 20.0)}, 20.0, curve, 50.0) is not None   # on the path
  assert inpath_radar_track({1: _t(30.0, 0.5, 20.0)}, 20.0, curve, 50.0) is None        # straight ahead = off path
