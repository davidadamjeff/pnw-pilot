"""radarse: radar leads skip the vision-noise filter; radar errors switch radard to vision leads (no disengage)."""
from types import SimpleNamespace as NS
from openpilot.selfdrive.controls.lib.lcguard_pnw import FarLeadFilter


def _rs(radar, d=100.0, vl=30.0):
  return NS(leadOne=NS(status=True, dRel=d, vLead=vl, radar=radar), leadTwo=NS(status=False))


def test_farlead_passes_radar_lead():
  f = FarLeadFilter()
  rs = _rs(True)
  for _ in range(40):
    out = f.update(rs, 36.0, 0.05)
  assert out is rs and f.use is None


def test_farlead_still_filters_vision_lead():
  f = FarLeadFilter()
  out = f.update(_rs(False), 36.0, 0.05)
  assert out.leadOne.vLead > 30.0        # brand-new far vision lead: closing not trusted yet
