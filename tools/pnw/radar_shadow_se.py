"""radarse offline shadow: replay recorded rlogs (radar CAN on bus 1, modelV2, carState) through the Tesla radar
interface and radard, and compare the radar+camera lead with the camera-only lead that was published.

Reads files only. Do NOT subscribe to live services while driving: a live SubMaster shadow on 2026-12-22 left
radard without carState (msgq reader slots), so radarState was invalid for that drive.

  nice -n 19 python3 tools/pnw/radar_shadow_se.py <segment dir> [...]   ->  jsonl on stdout (4 Hz)
"""
import json, os, sys, zstandard
from cereal import log
from opendbc.car import structs
from opendbc.car.tesla.values import CAR
from opendbc.car.tesla.radar_interface import RadarInterface
from openpilot.selfdrive.controls import radard as RDM

USS_FRONT = 0x20E


class FakeSM:
  def __init__(self):
    self.msgs, self.logMonoTime, self.recv_frame, self.seen = {}, {}, {}, {}

  def put(self, w, msg, t):
    self.msgs[w] = msg
    self.logMonoTime[w] = t
    self.recv_frame[w] = self.recv_frame.get(w, 0) + 1
    self.seen[w] = True

  def __getitem__(self, w):
    return self.msgs[w]

  def all_checks(self, *a, **k):
    return True


def run(seg):
  CP = structs.CarParams(); CP.carFingerprint = CAR.TESLA_MODEL_S_HW2; CP.radarUnavailable = False
  ri, rd, sm = RadarInterface(CP), RDM.RadarD(0.0), FakeSM()
  last, uss, n = None, None, 0
  data = zstandard.ZstdDecompressor().stream_reader(open(os.path.join(seg, "rlog.zst"), "rb")).read()
  for e in log.Event.read_multiple_bytes(data, traversal_limit_in_words=2**62):
    w = e.which()
    if w == "can":
      fr = [(c.address, bytes(c.dat), c.src) for c in e.can]
      for a, dat, s in fr:
        if s == 0 and a == USS_FRONT and len(dat) >= 6:
          x = int.from_bytes(dat[:6], "little"); uss = [(x >> (9 * i)) & 511 for i in range(5)]
      r = ri.update([(e.logMonoTime, fr)])
      if r is not None:
        last = r
    elif w in ("carState", "modelV2"):
      sm.put(w, getattr(e, w), e.logMonoTime)
      if w == "modelV2" and last is not None and "carState" in sm.msgs:
        rd.update(sm, last)
    elif w == "radarState" and rd.radar_state is not None:
      n += 1
      if n % 5:
        continue
      a, b = rd.radar_state.leadOne, e.radarState.leadOne
      print(json.dumps({"seg": os.path.basename(seg), "t": round(e.logMonoTime / 1e9, 2), "v": round(sm["carState"].vEgo, 2),
                        "vo": rd.vision_only, "err": [k for k, v in last.errors.to_dict().items() if v], "uss": uss,
                        "r": [a.status, a.radar, round(a.dRel, 2), round(a.vLead, 2), round(a.aLeadK, 2)] if a.status else None,
                        "c": [b.status, round(b.dRel, 2), round(b.vLead, 2), round(b.aLeadK, 2)] if b.status else None}))


if __name__ == "__main__":
  for s in sys.argv[1:]:
    run(s)
