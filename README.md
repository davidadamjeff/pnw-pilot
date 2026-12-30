# Tesla Model S openpilot, based on PNW Pilot

A personal, experimental [openpilot](https://github.com/commaai/openpilot) fork for one car: a **2016 Tesla Model S 75D**
(HW3 retrofit, Bosch radar, legacy CAN). It is built on top of [Dirk Petersen's PNW Pilot](https://github.com/dirkpetersen/pnw-pilot)
(`3testpnw`), which most of the code here comes from. Changes made here are marked `-se`. The Sweden-only parts (speed
cameras, navigation) are in [SWEDEN.md](SWEDEN.md).

### What this branch adds for the Tesla

Experimental, tuned on one car. "New" = in the car and checked against recorded drives or by tests, but not yet confirmed on the road.

| Feature | What it does | Status | Code |
|---|---|---|---|
| **Front ultrasonic sensor as a lead** | In a queue below 25 km/h the front sensor supplies the distance when radar and camera lose the car ahead, or see it clearly too far away. Within 0.1-0.2 m of the radar from 4.6 to 1.5 m. | Driven | `ussfront_se.py` |
| **The Tesla's own speed limit** | Reads the limit the car shows (its map corrected by the signs its cameras read) and the median speed of other Teslas, from CAN. Catches road works the map does not know. Read-only. | Driven | `teslalimit_se.py` |
| **View from above** | Draws the car and all 12 ultrasonic sensors while reversing or parking. | New | `parkview_se.py`, `parkview.py` |
| **Cut-in detection** | Follows radar cars in the lanes beside us. Lifts off early, brakes only when a car is within 0.5 m of our line. False brakings in 4.7 h of logs: 59 -> 5; all 12 real cut-ins still brake. | New | `adjlane_shadow_se.py` |
| **Lane changes** | Holds the speed when moving out to pass, rolls into a slower lane, and follows the lane line across even when the model is unsure of it. Crossing seen in 118 of 124 logged changes (before: 5). | Driven, line following new | `lcguard_pnw.py`, `adjlane_shadow_se.py` |
| **Softer following** | One rule for braking behind a lead: uses the gap as a buffer, aims to land 2 m behind a stopped car, and brakes hard only when it must. | Driven | `softfollow_se.py` |
| **Curve speeds from the driver** | One speed profile over the whole camera path, from the driver's own sideways acceleration at each speed. The map is only an early hint. No slowing for curves on the motorway. | Driven | `vtsc_pnw/` |
| **Emergency lane (Rettungsgasse)** | In a standing queue, offers to move to the side of the lane. Waits for a tap. | Driven | `rgasse_pnw.py` |
| **Leaning away from close cars** | Moves slightly within the lane when the side sensors see a car or a barrier close by. | Driven | `uss_pnw.py` |
| **Radar map with height** | Logs standing objects beside and on our path; the Bosch radar's height field sorts out bridges and signs. Does not affect driving. | Log only | `radarmap_shadow_se.py`, `radarheight_se.py` |

## Everything else comes from PNW Pilot

The rest is Dirk Petersen's work and the projects he builds on. Read about it in **[his README](https://github.com/dirkpetersen/pnw-pilot#readme)**,
which is always up to date. [CREDITS.md](CREDITS.md) lists the people behind each feature.

```
commaai/openpilot
  └─ xnor-tech/openpilot          legacy Tesla support
       └─ dirkpetersen/pnw-pilot  PNW Pilot
            └─ this fork          one Model S 75D
```

## Safety

**Use at your own risk.** This is a personal project, tuned and tested on one car. It is not a product and is not made or
approved by comma.ai, Tesla, xnor or Dirk Petersen. It is driver assistance: you watch the road and are responsible at all
times. It can brake or steer wrong. There is no warranty.

## License

openpilot is released under the MIT license. Some parts of the software are released under other licenses as specified.

Any user of this software shall indemnify and hold harmless Comma.ai, Inc. and its directors, officers, employees, agents, stockholders, affiliates, subcontractors and customers from and against all allegations, claims, actions, suits, demands, damages, liabilities, obligations, losses, settlements, judgments, costs and expenses (including without limitation attorneys’ fees and costs) which arise out of, relate to or result from any use of this software by user.

**THIS IS ALPHA QUALITY SOFTWARE FOR RESEARCH PURPOSES ONLY. THIS IS NOT A PRODUCT.
YOU ARE RESPONSIBLE FOR COMPLYING WITH LOCAL LAWS AND REGULATIONS.
NO WARRANTY EXPRESSED OR IMPLIED.**
