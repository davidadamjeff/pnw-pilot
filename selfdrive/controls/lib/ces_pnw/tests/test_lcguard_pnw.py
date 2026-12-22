"""lcguard-se + overtake-se."""
from types import SimpleNamespace as NS

from openpilot.selfdrive.controls.lib.lcguard_pnw import (LaneChangeLeadGuard, overtake_floor, LCG_A_CLAMP,
                                                          LCG_CONFIRM_S, OT_BASE)

DT = 0.05


def lead(d=60.0, vl=29.0, al=-3.0, status=True):
  return NS(status=status, dRel=d, vLead=vl, vLeadK=vl, aLeadK=al, aLeadTau=0.3, modelProb=0.95)


def rs(l1, l2=None):
  return NS(leadOne=l1, leadTwo=l2 if l2 is not None else lead(status=False), valid=True)


def test_spike_clamped_in_lane_change_only():
  g = LaneChangeLeadGuard()
  src = rs(lead())
  out = g.update(src, True, 35.0, DT)
  assert out is not src and out.leadOne.aLeadK == LCG_A_CLAMP
  assert out.leadOne.dRel == 60.0 and out.leadOne.vLead == 29.0 and out.leadOne.modelProb == 0.95
  assert out.valid is True
  g = LaneChangeLeadGuard()
  assert g.update(src, False, 35.0, DT) is src


def test_window_after_lane_change():
  g = LaneChangeLeadGuard()
  g.update(rs(lead(al=0.0)), True, 35.0, DT)
  for _ in range(int(1.9 / DT)):
    out = g.update(rs(lead(al=0.0)), False, 35.0, DT)
  assert g.update(rs(lead()), False, 35.0, DT).leadOne.aLeadK == LCG_A_CLAMP
  for _ in range(int(0.5 / DT)):
    g.update(rs(lead(al=0.0)), False, 35.0, DT)
  src = rs(lead())
  assert g.update(src, False, 35.0, DT) is src


def test_persistent_hard_brake_believed():
  g = LaneChangeLeadGuard()
  n = 0
  while True:
    src = rs(lead())
    out = g.update(src, True, 35.0, DT)
    if out is src:
      break
    n += 1
  assert abs(n * DT - LCG_CONFIRM_S) < 2 * DT


def test_close_or_fast_closing_not_clamped():
  g = LaneChangeLeadGuard()
  src = rs(lead(d=30.0))                      # gap 0.69 s at 35 m/s
  assert g.update(src, True, 35.0, DT) is src
  src = rs(lead(d=40.0, vl=25.0))             # ttc 3.4 s
  assert g.update(src, True, 35.0, DT) is src


def test_mild_decel_and_slow_speed_untouched():
  g = LaneChangeLeadGuard()
  src = rs(lead(al=-0.8))
  assert g.update(src, True, 35.0, DT) is src
  src = rs(lead())
  assert g.update(src, True, 10.0, DT) is src


def test_overtake_floor():
  l = lead(d=60.0, vl=29.0, al=-0.3)
  f = overtake_floor(l, 35.0, True, False, False, False)
  room = 60.0 - (0.8 * 29.0 + 6.0)
  assert abs(f + 1.3 * 36.0 / (2 * room)) < 1e-9
  assert overtake_floor(l, 35.0, False, False, False, False) is None
  assert overtake_floor(l, 35.0, True, True, False, False) is None      # hazards
  assert overtake_floor(l, 35.0, True, False, True, False) is None      # blind spot on that side
  assert overtake_floor(l, 35.0, False, True, True, False) is not None  # other side blocked: fine
  assert overtake_floor(lead(al=-1.5), 35.0, True, False, False, False) is None
  assert overtake_floor(lead(d=30.0), 35.0, True, False, False, False) is None
  assert overtake_floor(l, 12.0, True, False, False, False) is None
  assert overtake_floor(lead(d=80.0, vl=36.0, al=0.0), 35.0, True, False, False, False) == -OT_BASE
  assert overtake_floor(None, 35.0, True, False, False, False) is None


def test_otlc_no_braking_for_the_truck_being_left():
  l = lead(d=78.0, vl=26.7, al=-0.2)                          # A7 16:47:22: 133 km/h, truck 96 km/h at 78 m
  assert overtake_floor(l, 36.9, True, False, False, False) < -1.0               # blinker only: may brake -1.3
  assert overtake_floor(l, 36.9, True, False, False, False, changing=True) == -0.15
  near = lead(d=35.0, vl=26.7, al=-0.2)                        # reached within the change: normal floor
  assert overtake_floor(near, 36.9, True, False, False, False, changing=True) < -0.15
  assert overtake_floor(l, 36.9, False, False, False, False, changing=True) is None  # no direction: nothing
