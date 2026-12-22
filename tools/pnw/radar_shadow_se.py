"""radarse shadow: compute radard's radar+camera lead next to the live (camera-only) one; log, never control."""
import json, os, sys, time
sys.path.insert(0, "/data/pnw/shadow")
import cereal.messaging as m
from cereal import car
from openpilot.selfdrive.pandad import can_capnp_to_list
from opendbc.car.tesla.values import CAR
from opendbc.car.tesla.radar_interface import RadarInterface
from opendbc.car import structs
import radard_new as RDM

os.nice(10)
CP = structs.CarParams(); CP.carFingerprint = CAR.TESLA_MODEL_S_HW2; CP.radarUnavailable = False
ri = RadarInterface(CP)
can = m.sub_sock("can", timeout=100)
sm = m.SubMaster(["modelV2", "carState", "liveTracks", "radarState", "selfdriveState", "carControl"])
RD = RDM.RadarD(0.0)
last = None; out = open("/data/pnw/shadow/radar_shadow.jsonl", "a"); nlog = 0; nmd = 0
end = time.time() + float(sys.argv[1] if len(sys.argv) > 1 else 1800)
while time.time() < end:
  r = ri.update(can_capnp_to_list(m.drain_sock_raw(can, wait_for_one=True)))
  if r is not None:
    last = r
  sm.update(0)
  if not sm.updated["modelV2"] or last is None:
    continue
  RD.update(sm, last)
  nmd += 1
  if nmd % 5:
    continue                                   # 4 Hz log
  a, b = RD.radar_state.leadOne, sm["radarState"].leadOne
  rec = {"t": round(time.time(), 2), "v": round(sm["carState"].vEgo, 2), "en": sm["selfdriveState"].enabled,
         "acc": round(sm["carControl"].actuators.accel, 2), "vo": RD.vision_only,
         "err": [k for k, v in last.errors.to_dict().items() if v], "np": len(last.points),
         "r": [a.status, a.radar, round(a.dRel, 2), round(a.vLead, 2), round(a.aLeadK, 2)] if a.status else None,
         "c": [b.status, round(b.dRel, 2), round(b.vLead, 2), round(b.aLeadK, 2)] if b.status else None}
  out.write(json.dumps(rec) + "\n"); nlog += 1
  if nlog % 40 == 0:
    out.flush()
