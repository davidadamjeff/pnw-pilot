"""rgasse-se: Rettungsgasse (emergency corridor) in a standing queue.

When the car has been in a queue for a while (slow, a lead close ahead) on a road with more than one lane in
our direction, the onroad UI offers LEFT / RIGHT / OFF. The German rule is the suggestion: the leftmost lane
goes left, every other lane goes right. A tap picks the side; with no tap the suggestion applies after
AUTO_S (only when the lane could be told). The car then shifts up to OFFSET_M inside its lane, slowly, and
glides back once the queue dissolves.

Pure: controlsd feeds it, the UI reads `status` (mem param RgState) and writes the choice (mem param RgChoice).
"""
import numpy as np

QUEUE_V = 30 / 3.6          # m/s: below this ...
QUEUE_S = 10.0              # ... for this long, with a lead close ahead -> queue
LEAD_D = 40.0               # m: lead within this counts as a queue (or we are at a standstill)
EXIT_V = 40 / 3.6           # m/s: above this ...
EXIT_S = 3.0                # ... for this long -> the queue is over
AUTO_S = 6.0                # s: the suggestion applies by itself after this, if nobody tapped
OFFSET_M = 0.60             # m to the side (default step)
STEPS = [0.3, 0.4, 0.5, 0.6, 0.7, 0.8, 0.9, 1.0]   # m, the driver's +/- steps (saved in RgOffset)
LINE_MARGIN = -0.15         # m between the body and the lane line: negative = may cross it by up to 15 cm
SIDE_AUTO = 0.8             # m free on that side before it starts by itself
LIMIT_SLACK = 0.25          # m past line_limit: the outermost position is meant to be just over the line
SIDE_BACK = 0.22
SIDE_MIN = 0.3              # m: never move closer than this to anything the ultrasonics see on that side
RATE_IN = 0.10              # m/s
RATE_OUT = 0.10             # m/s
LANE_ROOM = 2.5             # m between our lane line and the road edge = there is a lane on that side
NO_LANE = 1.5               # m: less than this = no lane on that side
# rgpos-se (driver 2026-12-22): where the wheels on the corridor side go, relative to that lane line. Values are
# how far the BODY edge ends up outside the line (Model S: body half 0.98 m, tyre centre ~0.83 m, tyre ~0.25 m wide).
#   0 = "Innanför": wheels just inside the line   1 = "På linjen": wheels on the line   2 = "Över": wheels just over it
POS_BODY_OUT = (-0.05, 0.15, 0.35)   # rgstep-se: "På linjen", and 2 dm inside / outside of it
# rglatch-se (driver 2026-12-22): the offset is worked out ONCE from the lane width seen when the choice is made
# (tap, auto-pick or a new position), then held as a fixed lane offset -- it does not chase the line afterwards.
# POS_OFFSET is the fallback when no lane width is seen at that moment (= the formula for a 3.5 m lane).
POS_OFFSET = (0.70, 0.90, 1.10)
POS_NAMES = ("Innanför", "På linjen", "Utanför")
POS_SHOW_ORDER = (2, 1, 0)          # rgnames-se: buttons left to right as the driver named them
POS_DEFAULT = 1
CAR_HALF_WIDTH = 0.98       # m, Model S body
MAX_OFFSET = 1.3            # m, never further than this from the lane centre


def suggest_side(left_room, right_room):
  """German rule. left/right_room: m between our lane line and the road edge on that side (None = unknown).
  Returns ("L" | "R" | None, multi_lane: bool | None)."""
  left_lane = None if left_room is None else (True if left_room > LANE_ROOM else (False if left_room < NO_LANE else None))
  right_lane = None if right_room is None else (True if right_room > LANE_ROOM else (False if right_room < NO_LANE else None))
  if left_lane is False and right_lane is False:
    return None, False                  # single lane: no corridor to form
  if left_lane is True:
    return "R", True                    # a lane to our left -> we are not leftmost -> right
  if left_lane is False and right_lane is True:
    return "L", True                    # leftmost lane -> left
  return None, None                     # cannot tell


class Rettungsgasse:
  def __init__(self) -> None:
    self.state = "idle"                 # idle | suggest | active | off
    self.side = None
    self.sug = None
    self.offset = 0.0
    self.slow_s = 0.0
    self.fast_s = 0.0
    self.since = 0.0                    # monotonic time the queue started
    self.want = OFFSET_M                # target offset now (m), from the position and the lane width
    self.limit = OFFSET_M               # kept for the status/UI
    self.pos = POS_DEFAULT              # rgpos-se: 0 inside / 1 on / 2 over the line (RgPos)
    self.no_auto = False                # rgpos-se: reopened by the driver -> wait for a tap, no auto-pick
    self._latch = None                  # rglatch-se: (side, pos, from_width) the held offset was computed for

  def update(self, enabled: bool, v_ego: float, lead_d, left_room, right_room, choice, now: float,
             dt: float, line_limit: float = 2.0, side_dist: tuple = (5.0, 5.0), lane_width=None) -> float:
    """lead_d: m to the lead (None = no lead). choice: {"side": "L"|"R"|"X", "t": monotonic} or None.
    line_limit: the most the car may move inside its lane right now (m). Returns the offset (m, +right)."""
    if not enabled:
      self.state, self.side, self.sug = "idle", None, None
      self.slow_s = self.fast_s = 0.0
      self.no_auto = False
    else:
      queued = v_ego < QUEUE_V and (v_ego < 0.5 or (lead_d is not None and lead_d < LEAD_D))
      self.slow_s = self.slow_s + dt if queued else 0.0
      self.fast_s = self.fast_s + dt if v_ego > EXIT_V else 0.0
      if self.state == "idle":
        if self.slow_s >= QUEUE_S:
          sug, multi = suggest_side(left_room, right_room)
          if multi is not False:
            self.state, self.sug, self.side, self.since = "suggest", sug, None, now
      elif self.fast_s >= EXIT_S:
        self.state, self.side, self.sug = "idle", None, None
        self.no_auto = False
      if self.state in ("suggest", "active", "off"):
        c = choice if isinstance(choice, dict) else None
        if c is not None and float(c.get("t", 0.0)) >= self.since:
          s = c.get("side")
          if s in ("L", "R"):
            self.state, self.side = "active", s
          elif s == "X":
            self.state, self.side = "off", None
          elif s == "S" and self.state == "off":          # rgpos-se: reopened from the minimised card
            self.state, self.side, self.since, self.no_auto = "suggest", None, now, True
        elif self.state == "suggest" and self.sug is not None and not self.no_auto and now - self.since >= AUTO_S:
          # still a queue, still the same side, and nothing beside us there: else keep waiting (the driver can always tap)
          near = side_dist[0] if self.sug == "L" else side_dist[1]
          if queued and suggest_side(left_room, right_room)[0] == self.sug and near >= SIDE_AUTO:
            self.state, self.side = "active", self.sug
    target = 0.0
    if self.state != "active":
      self._latch = None
    self.limit = max(0.0, float(line_limit))
    if self.state == "active" and self.side is not None:
      # rglatch-se: compute once from the lane width of that moment, then hold
      p = self.pos if self.pos in (0, 1, 2) else POS_DEFAULT
      lw = float(lane_width) if lane_width is not None else None
      have_w = lw is not None and 2.5 < lw < 5.0
      lt = self._latch
      if lt is None or lt[0] != self.side or lt[1] != p or (not lt[2] and have_w):
        w = (0.5 * lw - CAR_HALF_WIDTH + POS_BODY_OUT[p]) if have_w else POS_OFFSET[p]
        self.want = float(np.clip(w, 0.0, MAX_OFFSET))
        self._latch = (self.side, p, have_w)
      self.limit = self.want
      m = self.want
      target = -m if self.side == "L" else m
      # ultrasonics: stop moving out once something on that side is within SIDE_MIN (hold, never pull further)
      d = side_dist[0] if self.side == "L" else side_dist[1]
      if d < SIDE_MIN:                                     # hold; much nearer (it moves in on us): back off as well
        back = abs(self.offset) if d >= SIDE_BACK else max(abs(self.offset) - (SIDE_MIN - d), 0.0)
        target = min(abs(target), back) * (-1.0 if self.side == "L" else 1.0)
      if have_w and abs(target) > line_limit + LIMIT_SLACK:   # the lane got narrower than when it was worked out
        target = max(line_limit + LIMIT_SLACK, 0.0) * (-1.0 if self.side == "L" else 1.0)
    rate = RATE_IN if abs(target) > abs(self.offset) else RATE_OUT
    self.offset += float(np.clip(target - self.offset, -rate * dt, rate * dt))
    return self.offset

  def status(self, now: float) -> dict:
    auto = None
    if self.state == "suggest" and self.sug is not None:
      auto = max(0.0, AUTO_S - (now - self.since))
    return {"st": self.state, "sug": self.sug, "side": self.side, "auto": None if auto is None else round(auto, 1),
            "off": round(self.offset, 2), "want": round(self.want, 2), "lim": round(self.limit, 2), "pos": self.pos,
            "since": self.since, "t": now}


def step(current: float, up: bool) -> float:
  """The next +/- step from the current saved distance."""
  if up:
    return next((s for s in STEPS if s > current + 1e-3), STEPS[-1])
  return next((s for s in reversed(STEPS) if s < current - 1e-3), STEPS[0])
