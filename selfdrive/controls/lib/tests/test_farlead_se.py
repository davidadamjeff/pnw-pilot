"""farlead-se: a far lead whose distance is not shrinking is not braked for."""
from types import SimpleNamespace as NS
from openpilot.selfdrive.controls.lib.lcguard_pnw import FarLeadFilter

DT = 0.05
V = 36.0


def _rs(d, vl, status=True):
  lead = NS(status=status, dRel=d, vLead=vl, vRel=vl - V, aLeadK=0.0)
  return NS(leadOne=lead, leadTwo=NS(status=False))


def _run(f, seq):
  out = None
  for d, vl in seq:
    out = f.update(_rs(d, vl), V, DT)
  return out


def test_far_lead_pulling_away_but_model_says_closing():
  f = FarLeadFilter()
  seq = [(80 + 2.0 * i * DT, V - 5.0) for i in range(80)]       # gap grows 2 m/s, model says 5 m/s closing
  out = _run(f, seq)
  assert f.active and out.leadOne.vLead == V                     # no closing planned


def test_consistent_closing_far_lead_is_believed():
  f = FarLeadFilter()
  seq = [(110 - 4.0 * i * DT, V - 4.0) for i in range(80)]       # really closing 4 m/s
  out = _run(f, seq)
  assert abs(out.leadOne.vLead - (V - 4.0)) < 0.35


def test_near_lead_untouched():
  f = FarLeadFilter()
  out = _run(f, [(50 + 2.0 * i * DT, V - 5.0) for i in range(40)])
  assert not f.active and out.leadOne.vLead == V - 5.0


def test_short_ttc_untouched():
  f = FarLeadFilter()
  out = _run(f, [(75.0, V - 15.0)] * 5)                          # TTC 5 s
  assert not f.active and out.leadOne.vLead == V - 15.0


def test_new_far_lead_after_jump_not_braked_then_rate_decides():
  f = FarLeadFilter()
  _run(f, [(50.0, V)] * 20)
  out = _run(f, [(90.0, V - 5.5)] * 10)                          # jumped to a new car 0.5 s ago
  assert f.active and out.leadOne.vLead == V
  out = _run(f, [(90.0 - 1.0 * i * DT, V - 5.5) for i in range(60)])   # then closes 1 m/s
  assert abs(out.leadOne.vLead - (V - 5.5 / 1.5)) < 0.4         # farlead3: share = 1 m/s / 1.5 m/s of 5.5


def test_jittery_far_lead_that_really_closes_is_braked_for():
  # farlead2-se, 11:38: 110 m ahead, 15 km/h slower, the camera distance jumping 85 <-> 102 m
  f = FarLeadFilter()
  v, vl = 37.5, 33.3
  d0 = 115.0
  views = []
  for i in range(int(6.0 / DT)):
    d = d0 - (v - vl) * i * DT + (9.0 if (i // 3) % 2 else -9.0)    # +-9 m jitter
    rs = NS(leadOne=NS(status=True, dRel=d, vLead=vl, vLeadK=vl, vRel=vl - v, aLeadK=0.0), leadTwo=NS(status=False))
    views.append(f.update(rs, v, DT))
  late = [x.leadOne.vLead for x in views[int(3.0 / DT):]]
  assert all(abs(x - vl) < 1e-6 for x in late)        # believed as is after ~2.5 s (1 s new + ramp)
  steps = [abs(a.leadOne.vLead - b.leadOne.vLead) for a, b in zip(views, views[1:])]
  assert max(steps) <= 0.31                            # never a jump in the closing speed used (0.3 = hand-back)


# fargap-se: the model drops a far lead for a tick or two; that is still the same car
def test_flicker_does_not_hide_a_closing_far_lead():
  f = FarLeadFilter()
  out = None
  for i in range(120):
    ok = i % 10 != 9                                             # gone 1 tick in 10
    out = f.update(_rs(112 - 4.0 * i * DT, V - 4.0, status=ok), V, DT)
  assert out.leadOne.status is False
  out = f.update(_rs(112 - 4.0 * 120 * DT, V - 4.0), V, DT)
  assert abs(out.leadOne.vLead - (V - 4.0)) < 0.5


def test_a_lead_gone_for_a_second_is_a_new_car():
  f = FarLeadFilter()
  _run(f, [(110 - 4.0 * i * DT, V - 4.0) for i in range(60)])
  for _ in range(20):
    f.update(_rs(0.0, 0.0, status=False), V, DT)
  f.update(_rs(97.0, V - 4.0), V, DT)
  assert len(f.hist) == 1 and f.t < f.new_until
