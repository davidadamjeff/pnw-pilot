"""calmfollow-se: brake pulses in steady close following are smoothed; firm braking passes at once."""
import math
from types import SimpleNamespace as NS
from openpilot.selfdrive.controls.lib.lcguard_pnw import CalmFollow

DT = 0.05
V = 36.0


def _lead(d=38.0, vl=V, al=0.0):
  return NS(status=True, dRel=d, vLead=vl, aLeadK=al)


def test_pulses_are_calmed():
  f = CalmFollow()
  raw, out = [], []
  for i in range(int(30 / DT)):
    a = -0.1 + 0.2 * math.sin(2 * math.pi * i * DT / 8.0) + 0.06 * (-1) ** (i // 3)   # slow swing + jitter
    raw.append(a)
    out.append(f.update(_lead(), V, a, 1.0, DT))
  def flips(x):
    return sum(1 for p, q in zip(x, x[1:]) if (p < 0) != (q < 0))
  assert min(out) > min(raw) + 0.05                                  # shallower braking
  assert flips(out) < flips(raw)
  assert all(o <= max(r, 0.0) + 1e-9 for o, r in zip(out, raw))     # never gas while asked to slow


def test_firm_braking_passes():
  f = CalmFollow()
  for _ in range(40):
    f.update(_lead(), V, 0.0, 1.0, DT)
  assert f.update(_lead(), V, -0.5, 1.0, DT) == -0.5                 # 0.5 below the smoothed 0 -> at once
  g = CalmFollow()
  for _ in range(40):
    g.update(_lead(), V, 0.0, 1.0, DT)
  assert g.update(_lead(al=-2.0), V, -0.2, 1.0, DT) == -0.2          # lead braking -> raw
  assert g.update(_lead(vl=V - 3.0), V, -0.2, 1.0, DT) == -0.2       # closing -> raw
  assert g.update(_lead(d=25.0), V, -0.2, 1.0, DT) == -0.2           # gap 0.7 s < 0.8 x 1.0 -> raw
  assert g.update(_lead(), V, -0.8, 1.0, DT) == -0.8                 # big request -> raw


def test_no_lead_untouched():
  f = CalmFollow()
  assert f.update(None, V, -0.2, 1.0, DT) == -0.2
  assert f.update(NS(status=False, dRel=0.0, vLead=0.0, aLeadK=0.0), V, 0.05, 1.0, DT) == 0.05
