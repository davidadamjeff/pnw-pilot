from openpilot.selfdrive.controls.lib.rgasse_pnw import Rettungsgasse, suggest_side, step, POS_OFFSET, POS_DEFAULT

OFFSET_M = POS_OFFSET[POS_DEFAULT]   # rgfixed-se

DT = 0.01


def drive(rg, seconds, t0, v=2.0, lead=8.0, left=4.0, right=4.0, choice=None, enabled=True, limit=2.0, sd=(5.0, 5.0)):
  t, off = t0, 0.0
  for _ in range(int(seconds / DT)):
    t += DT
    off = rg.update(enabled, v, lead, left, right, choice, t, DT, limit, sd)
  return t, off


def test_suggestion_follows_the_german_rule():
  assert suggest_side(4.0, 0.3) == ("R", True)      # lane to the left -> right
  assert suggest_side(4.0, 4.0) == ("R", True)      # middle lane -> right
  assert suggest_side(0.4, 4.0) == ("L", True)      # leftmost -> left
  assert suggest_side(0.4, 0.4) == (None, False)    # single lane -> nothing
  assert suggest_side(None, None) == (None, None)   # unknown -> ask, no auto


def test_queue_suggests_and_never_moves_without_a_tap():
  rg = Rettungsgasse()
  t, off = drive(rg, 9.0, 0.0)
  assert rg.state == "idle" and off == 0.0
  t, off = drive(rg, 2.0, t)
  assert rg.state == "suggest" and rg.sug == "R"
  t, off = drive(rg, 600.0, t)                        # rgtap-se: ten minutes in the queue, nobody taps
  assert rg.state == "suggest" and rg.side is None and off == 0.0
  t, off = drive(rg, 10.0, t, choice={"side": "R", "t": t})
  assert rg.state == "active" and abs(off - OFFSET_M) < 1e-6


def test_red_light_without_a_lead_never_moves_the_car():
  rg = Rettungsgasse()
  t, off = drive(rg, 90.0, 0.0, v=0.0, lead=None)
  assert off == 0.0 and rg.side is None
  t, off = drive(rg, 5.0, t, v=8.0, lead=None)
  assert off == 0.0 and rg.side is None


def test_tap_overrides_and_cancels():
  rg = Rettungsgasse()
  t, _ = drive(rg, 11.0, 0.0)
  t, off = drive(rg, 10.0, t, choice={"side": "L", "t": t})
  assert rg.side == "L" and abs(off + OFFSET_M) < 1e-6
  t, off = drive(rg, 10.0, t, choice={"side": "X", "t": t})
  assert rg.state == "off" and off == 0.0


def test_old_tap_from_an_earlier_queue_is_ignored():
  rg = Rettungsgasse()
  t, _ = drive(rg, 11.0, 0.0, choice={"side": "L", "t": -5.0})
  assert rg.state == "suggest"


def test_unknown_lane_waits_for_a_tap():
  rg = Rettungsgasse()
  t, off = drive(rg, 30.0, 0.0, left=None, right=None)
  assert rg.state == "suggest" and rg.sug is None and off == 0.0


def test_single_lane_and_moving_traffic_do_nothing():
  rg = Rettungsgasse()
  drive(rg, 30.0, 0.0, left=0.3, right=0.3)
  assert rg.state == "idle"
  rg = Rettungsgasse()
  drive(rg, 30.0, 0.0, v=6.0, lead=None)            # slow but nobody ahead and moving
  assert rg.state == "idle"


def test_glides_back_when_the_queue_dissolves():
  rg = Rettungsgasse()
  t, _ = drive(rg, 11.0, 0.0)
  t, off = drive(rg, 20.0, t, limit=0.35, choice={"side": "R", "t": t})
  assert abs(off - OFFSET_M) < 1e-6                   # rgfixed-se: a fixed offset, the seen line does not move it
  t, off = drive(rg, 2.0, t, v=12.0, lead=None, limit=0.35)
  assert rg.state == "active"
  t, off = drive(rg, 1.5, t, v=12.0, lead=None, limit=0.35)
  assert rg.state == "idle"
  t, off = drive(rg, 12.0, t, v=12.0, lead=None)
  assert off == 0.0


def test_driver_steps_and_limits():
  assert step(0.6, True) == 0.7 and step(0.6, False) == 0.5
  assert step(1.0, True) == 1.0 and step(0.3, False) == 0.3


def test_stops_moving_out_near_an_object_on_that_side():
  rg = Rettungsgasse()
  t, _ = drive(rg, 11.0, 0.0)
  t, _ = drive(rg, 6.0, t, choice={"side": "R", "t": t})
  t, off = drive(rg, 2.0, t)
  t, off2 = drive(rg, 5.0, t, sd=(5.0, 0.25))
  assert abs(off2 - off) < 1e-6                       # held, not further out


# --- rgpos-se --------------------------------------------------------------------------------------------
def _active(rg, side="L"):
  from openpilot.selfdrive.controls.lib.rgasse_pnw import QUEUE_S
  t = 0.0
  for _ in range(int(QUEUE_S / 0.1) + 2):
    rg.update(True, 0.0, None, 1.0, 3.0, None, t, 0.1)
    t += 0.1
  rg.update(True, 0.0, None, 1.0, 3.0, {"side": side, "t": t}, t, 0.1)
  return t


def test_rglatch_from_the_width_at_the_tap_then_held():
  from openpilot.selfdrive.controls.lib.rgasse_pnw import Rettungsgasse
  for pos, body in ((0, -0.05), (1, 0.15), (2, 0.35)):
    rg = Rettungsgasse()
    rg.pos = pos
    t = _active(rg, "L")
    t += 0.1
    rg.update(True, 0.0, None, 1.0, 3.0, None, t, 0.1, lane_width=3.3)           # width at the moment of choice
    for _ in range(300):
      t += 0.1
      off = rg.update(True, 0.0, None, 1.0, 3.0, None, t, 0.1, lane_width=3.3 + 0.3 * ((t * 7) % 1))   # noisy later
    assert abs(off + (0.5 * 3.3 - 0.98 + body)) < 1e-6
  rg = Rettungsgasse()
  t = _active(rg, "L")
  for _ in range(300):
    t += 0.1
    off = rg.update(True, 0.0, None, 1.0, 3.0, None, t, 0.1)                       # no width seen: 3.5 m fallback
  assert abs(off + 0.90) < 1e-6


def test_rgpos_dismiss_then_reopen_waits_for_tap():
  from openpilot.selfdrive.controls.lib.rgasse_pnw import Rettungsgasse
  rg = Rettungsgasse()
  t = _active(rg, "X")
  assert rg.state == "off"
  t += 1.0
  rg.update(True, 0.0, None, 1.0, 3.0, {"side": "S", "t": t}, t, 0.1)
  assert rg.state == "suggest"
  for _ in range(80):
    t += 0.1
    rg.update(True, 0.0, None, 1.0, 3.0, {"side": "S", "t": t - 5}, t, 0.1)
  assert rg.state == "suggest" and rg.side is None          # still waiting after a reopen
