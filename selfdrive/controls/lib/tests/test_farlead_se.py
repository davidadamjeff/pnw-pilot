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
  assert abs(out.leadOne.vLead - (V - 1.0)) < 0.35
