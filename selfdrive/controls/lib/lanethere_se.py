"""lanethere-se: openpilot only starts a lane change by itself when the camera sees a lane to move into.

Idea from StarPilot (lateral/adjacent_lane_evidence.py): the median width between the two lines on that
side, compared with the road edge. Its limit (2.5 m wide) also accepts the hard shoulder and an oncoming
country-road lane (12 of 12 right-hand video samples were a shoulder), so this one also needs enough paved
road beyond our own line. Measured 2026-12-27 on 134 real lane changes, 21-24 December: the road edge was
at least 3.7 m (left) and 4.7 m (right) beyond our line in every one; a hard shoulder gives 2.5-3.5 m.

Only the automatic start is held back. A nudge on the wheel still starts the change, and nothing here can
start one. An oncoming lane on a WIDE two-way road can still look like a free lane: the driver decides.
"""
import numpy as np

MIN_WIDTH = 2.5       # m, our line -> next line
MIN_EDGE = 3.4        # m, our line -> road edge
LINE_PROB = 0.3       # the next line is clearly seen
FAR_EDGE = 5.3        # m, enough road even when the next line is not clearly seen
CONFIRM_FRAMES = 5    # consecutive model frames (0.25 s)


def lane_there(model, left: bool) -> bool:
  """One modelV2 frame. Anything missing or broken -> False (the driver can still nudge)."""
  try:
    inner, outer, edge = (1, 0, 0) if left else (2, 3, 1)
    side = -1.0 if left else 1.0     # model y is positive to the right
    x, y = np.array(model.laneLines[inner].x), np.array(model.laneLines[inner].y)
    out, far = model.laneLines[outer], model.roadEdges[edge]
    if len(x) < 2 or len(x) != len(y) or len(out.x) < 2 or len(far.x) < 2:
      return False
    width = float(np.median(side * (np.interp(x, out.x, out.y) - y)))
    road = float(np.median(side * (np.interp(x, far.x, far.y) - y)))
    prob = float(model.laneLineProbs[outer])
    # comparisons with nan are False
    return width >= MIN_WIDTH and road >= MIN_EDGE and (prob >= LINE_PROB or road >= FAR_EDGE)
  except Exception:
    return False


class LaneThere:
  """Confirms lane_there over CONFIRM_FRAMES frames for one blinker side."""
  def __init__(self):
    self.reset()

  def reset(self) -> None:
    self.left: bool | None = None
    self.frames = 0

  def update(self, model, left: bool) -> bool:
    if left != self.left:
      self.reset()
      self.left = left
    self.frames = self.frames + 1 if lane_there(model, left) else 0
    return self.frames >= CONFIRM_FRAMES
