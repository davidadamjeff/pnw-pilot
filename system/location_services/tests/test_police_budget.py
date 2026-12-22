import os
import tempfile
from openpilot.system.location_services import police_budget as pb
KMH = 1 / 3.6
s = pb.settings({"monthly_cap": 50})
def run(seq, step=10):
  g = pb.DriveGate(s)
  t = 0
  polls = []
  for kmh, dur in seq:
    for _ in range(int(dur // step)):
      g.update(t, None if kmh is None else kmh * KMH)
      if g.due(t):
        g.mark_polled(t)
        polls.append(t)
      t += step
  return polls
# short 20-min city drive: never activates
assert run([(50, 1200)]) == []
# 31-min city drive: one poll at 30 min
p = run([(50, 1860)])
assert len(p) == 1 and 1795 <= p[0] <= 1810, p
# 10 min at 90 km/h: activates at ~10 min
p = run([(90, 700)])
assert len(p) == 1 and 595 <= p[0] <= 610, p
# 2.5 h motorway: polls at ~10 min, then hourly -> 3
p = run([(110, 9000)])
assert len(p) == 3, p
# 80+ streak broken at 8 min does not activate early
assert run([(90, 480), (60, 30), (90, 300)]) == []
# drive ends after 10 min parked; next drive starts fresh
p = run([(50, 1900), (0, 700), (50, 1200)])
assert len(p) == 1, p
# GPS loss for 10 min ends the drive too
p = run([(90, 700), (None, 650), (90, 300)])
assert len(p) == 1, p
# roadtrip-se: a 40-min charging stop keeps the window and the hourly clock: polls at 10 min, 70 min (after
# the stop), 130 min; a 2 h stop ends the drive (the next one waits 10 min at 80+ again)
p = run([(110, 3000), (0, 2400), (110, 5000)])
assert len(p) == 3 and abs(p[1] - 5400) <= 20, p
p = run([(110, 700), (0, 7300), (110, 500)])
assert len(p) == 1, p
# box: square in km, ahead of the car; edge trigger
bx = pb.box_for(51.0, 9.0, 90.0, s)                       # heading east at 51 N
assert bx[0] < 51.0 < bx[2] and bx[1] < 9.0 < bx[3]
assert (bx[3] - 9.0) > 2 * (9.0 - bx[1])                  # most of the box is ahead
assert abs((bx[3] - bx[1]) * 0.629 - (bx[2] - bx[0])) < 0.05   # square in km (cos 51 = 0.629)
assert not pb.near_edge(bx, 51.0, 9.0, 90.0, 30.0)
assert pb.near_edge(bx, 51.0, bx[3] - 0.3, 90.0, 30.0)     # 21 km from the east edge, heading east
assert not pb.near_edge(bx, 51.0, bx[3] - 0.3, 270.0, 30.0)  # same spot heading back west
g = pb.DriveGate(s)
for i in range(70):
  g.update(i * 10, 110 * KMH)
assert g.due(690, (51.0, 9.0), 90.0)
g.mark_polled(690, bx)
assert not g.due(700, (51.0, bx[3] - 0.3), 90.0)           # min gap 20 min
for i in range(70, 200):
  g.update(i * 10, 110 * KMH)
assert g.due(1990, (51.0, bx[3] - 0.3), 90.0)              # near the edge after 20 min: poll early
assert not g.due(1990, (51.0, 9.5), 90.0)                  # well inside: wait for the hour
# quota counter
d = tempfile.mkdtemp()
f = os.path.join(d, "u.json")
assert pb.quota_left(50, f, 1793000000) == 50
for _ in range(50):
  pb.record_use(f, 1793000000)
assert pb.quota_left(50, f, 1793000000) == 0
assert pb.quota_left(50, f, 1793000000 + 40*86400) == 50      # new month resets
open(f, "w").write("{bad")
assert pb.quota_left(45, f, 1793000000) == 0   # corrupt -> fail closed
assert pb.settings({"interval_s": -5, "monthly_cap": True})["interval_s"] == 3600
# wazetypes-se: labels, usage summary for Settings, toggle map
assert pb.type_label("ACCIDENT", None) == "Accident" and pb.type_label("ACCIDENT", "ACCIDENT_MAJOR") == "Major accident"
assert pb.type_label("ROAD_CLOSED", None) == "Road closed" and pb.type_label("HAZARD", "HAZARD_ON_ROAD_POT_HOLE") == "Pothole"
assert pb.type_label("HAZARD", "HAZARD_WEATHER_NEW") == "Weather" and pb.type_label("HAZARD", None) == "Hazard"
cfg = os.path.join(d, "cfg.json")
u2 = os.path.join(d, "u2.json")
open(cfg, "w").write('{"budget": {"monthly_cap": 50}}')
assert pb.usage_summary(cfg, u2, 1793000000) == (0, 50)
pb.record_use(u2, 1793000000)
pb.record_use(u2, 1793000000)
assert pb.usage_summary(cfg, u2, 1793000000) == (2, 50)
assert pb.usage_summary(os.path.join(d, "none.json"), f, 1793000000) == (None, 50)   # corrupt counter -> "?"
assert set(pb.WAZE_TYPES) == {"POLICE", "ACCIDENT", "HAZARD", "ROAD_CLOSED"}
print("all police_budget tests passed")

