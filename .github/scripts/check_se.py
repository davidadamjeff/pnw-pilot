#!/usr/bin/env python3
# ruff: noqa: E501, E701, E702  (compact CI marker table)
"""Checks run after merging Dirk's branch into david/3testpnw-se (see workflows/sync-dirk.yaml).
Pure stdlib: no openpilot build needed. Exit 1 on any failure."""
import json
import math
import os
import py_compile
import subprocess
import sys
import types

fails = []
def fail(msg): fails.append(msg); print("FAIL:", msg)

old = sys.argv[1] if len(sys.argv) > 1 else "HEAD~1"
changed = subprocess.run(["git", "diff", "--name-only", "--diff-filter=AM", old, "HEAD"],
                         capture_output=True, text=True).stdout.split()

# 1. every changed Python file still compiles
for f in changed:
  if f.endswith(".py") and os.path.exists(f):
    try:
      py_compile.compile(f, doraise=True)
    except py_compile.PyCompileError as e:
      fail(f"syntax: {f}: {e.msg.strip()}")
if subprocess.run(["bash", "-n", "launch_env.sh"]).returncode != 0:
  fail("syntax: launch_env.sh")

# 2. our changes are still there
MARKERS = {
  "system/location_services/location_servicesd.py": ["class SpeedCameras", "class CameraRefresher", "def _line_camera", 'out["camera"]', "policebudget-se", "police_budget.DriveGate", "def _line_waze_other", 'out["waze"]', "enabled_types"],
  "system/location_services/police_budget.py": ["class DriveGate", "def record_use", "WAZE_TYPES", "def usage_summary"],
  "selfdrive/ui/onroad/location_services_status.py": ["def _compact_lines", "compactinfo-se"],
  "selfdrive/controls/lib/speedadjust_pnw/speedadjust_controller.py": ["LIMIT_MARGIN = 7.0 / 3.6", "self._merge_limit(sl, self._read_tesla_limit(now), now)", "def zone_target", "def _camera_cap", "cc = self._camera_cap(v_ego)", "def _nav_cap", "nc = self._nav_cap(v_ego)"],
  "common/connect_backend.py": ['BACKEND_COMMA = "comma"', "BACKEND_COMMA)", "def with_pairing_host"],
  "launch_env.sh": ['"$CONNECT_BACKEND" = "4"', "https://api.commadotai.com"],
  "system/loggerd/uploader.py": ["def _comma_backend", "if self._comma:", "def hotspot_abroad", "hotspot_abroad(params)"],
  "system/ui/widgets/network.py": ['tr("comma")'],
  "selfdrive/ui/widgets/prime.py": ["commabackend-se"],
  "selfdrive/haupload_se/hauploadd.py": ["def network_ok", "def candidates", "HOTSPOT_NETS"],
  "selfdrive/ui/onroad/nav_se_card.py": ["def handle_tap", "def _draw_cancel"],
  "selfdrive/ui/onroad/augmented_road_view.py": ["def _night_shade", "self.park_view.refresh()", "self.park_view.handle_tap(mouse_pos)", "self.nav_se_card.handle_tap(mouse_pos)", "NavSECard", "self.nav_se_card.handle_tap(mouse_pos)", "self.quick_bar.handle_tap(", "ui_state.screen_dark"],
  "selfdrive/navse/navd.py": ["class Navd", "NavStateSE"],
  "selfdrive/navse/route.py": ["class Route", "class Tracker", "def maneuver_target_speed"],
  "selfdrive/navse/web.py": ["def _authed", "store.web_token()", "/api/settings", "SETTINGS_PAGE", "STATUS_PAGE"],
  "selfdrive/navse/status_web.py": ["def collect"],
  "selfdrive/selfdrived/events.py": ["nolcbanner-se"],
  "system/loggerd/deleter.py": ["def ha_pending_dirs", "strip_hd_video("],
  "selfdrive/ui/onroad/uss_indicator.py": ["class UssIndicator"],
  "selfdrive/navse/settings_web.py": ["def parse_toggles", "def set_setting", "HIDDEN"],
  "selfdrive/controls/lib/desire_helper.py": ["def nav_desire_for", "nav_turn", "auto_lc_rearm", "chainlc-se", "self.lane_there.update("],
  "selfdrive/modeld/modeld.py": ["lane_change_prob, modelv2_send.modelV2)"],
  "selfdrive/controls/lib/lanethere_se.py": ["def lane_there", "class LaneThere", "FAR_EDGE"],
  "system/manager/process_config.py": ['"navd_se"', '"navweb_se"'],
  "selfdrive/controls/lib/softfollow_se.py": ["class SoftFollow", "class RawNeed", "GHOST_S", "ESC_NEED", "def needed_decel", "CRIT_KEEP", "GAS_FREE_DV"],
  "selfdrive/controls/lib/vtsc_pnw/vtsc_controller.py": ["def _cam_veto", "MWAY_FREE_ON = True", "exit_v=self._exit_v()", "CURVE_PROFILE_ON = True", "self._profile.update(", "LAT_PROFILE_ON", "INCURVE_A_DECEL", "self._tele_incurve = True", "v_safe_profile(k_apex", "def _path_log", "self._cam_veto(mv, md", "_ramp_skip_v", "MapHighwayClass", 'get("DisableVtsc")', "self._enabled = self._long_ok and not vtsc_off", "C.SE_PROFILE", "self.tune.get('MAP_SCALE'", "DisableVtscVision", "def _curve_log", "cur_bearing=self._cur_bearing"],
  "selfdrive/controls/lib/pnw_vehicle.py": ["between = lead_v is not None", "_XTRA_T_FOLLOW_HI", "_QS_RESTORE", "def side_radar_boost", "_SR_LC_START_DECEL", "def side_radar_cap", "_XTRA_STOP_SHIFT", "_QS_GAP_T_HI", "def queue_soft_floor", "_CHASE_LEAD_ACCEL_MAX", "citychase-se", "_CHASE_GAS_GAP_S", "_XTRA_T_FOLLOW", "xtra: bool = False", "def lane_change_t_follow", "def chase_accel_cap", "_CHASE_CLOSE_ACCEL", "def soft_approach_floor", "def match_speed_floor", "class LaneChangeLateral", "def lane_change_roll_floor"],
  "selfdrive/controls/lib/parkview_se.py": ["class ParkSensors", "class ParkMap", "class ParkViewState"],
  "selfdrive/ui/onroad/parkview.py": ["class ParkView"],
  "selfdrive/controls/lib/teslalimit_se.py": ["class TeslaLimit", "class LimitMerge", "STATUS_ADDR, STATUS_BUS = 0x399, 2"],
  "selfdrive/controls/lib/leadconfirm_se.py": ["class LeadConfirm", "NEED_OFF_S = 1.0"],
  "selfdrive/controls/lib/vtsc_pnw/map_curve_se.py": ["def _remember", "LATE_A = 2.0"],
  "selfdrive/controls/radard.py": ["self._confirmed_lead(0, lead_one", "self._confirmed_lead(1, lead_two", "def inpath_radar_track", "path=path,", "self._radarmap_shadow(sm, lead_tracks)", "self._adjlane_shadow(sm, lead_tracks)", "self._uss_front(lead_one)", "self._side_publish()", "laneChangeStarting", "_V_PRE_TAU", "self.v_pre.update(v_lead)", "def radar_fallback_reasons", "lead_tracks = {} if self.vision_only"],
  "selfdrive/controls/controlsd.py": ["self.lc_lateral.update(", "self.lean_steer.update(", "self._uss_lean(", "allow_left=self._one_way", "self.lean_steer.limits(width)", "self._one_line(", "and not self.lean_one.active", "self.curve_bias.update(", "DisableCurveLanePos", "self._rgasse_step(", "min_v=1.0 if rg_out"],
  "selfdrive/car/card.py": ["self._park_step(CS, RD)", "self._uss_step(can_list, CS)", "self._tesla_limit_step(can_list)", "self._radar_se_age.update(", "attach_brake_after_gas(self.CI.CC)", "def radar_se_wanted", "_radar_se_frame"],
  "selfdrive/controls/lib/rgasse_pnw.py": ["rglatch-se", "rgtap-se", "POS_OFFSET", "class Rettungsgasse", "def suggest_side"],
  "selfdrive/ui/onroad/ces_status.py": ["self._curves_only_layout()", "compactinfo-se"],
  "selfdrive/ui/soundd.py": ["def soft_chime", "SoftChimes"],
  "selfdrive/ui/onroad/quick_bar.py": ["NightDimSE", "_side_seen", "SideRadarSE", "CONFIRM_S", "COL_TOP", "class QuickBar", "OnroadCycleRequested", "VtscMapCurves", "DisableVtscVision", "TeslaRadarSE"],
  "selfdrive/controls/lib/vtsc_pnw/vtsc_pnw.py": ["min_raw_v", "def _behind", "behindmap-se"],
  "selfdrive/controls/lib/radarheight_se.py": ["class HighPoints", "class HighReader"],
  "selfdrive/controls/lib/radarmap_shadow_se.py": ["class RadarMap", "LOG_PATH = ", "_driven_over"],
  "selfdrive/controls/lib/adjlane_shadow_se.py": ["TRACE_PATH", "trace.append(", "self.lc_crossed", "loff", "CUTIN_EDGE_FAST_M", "CUTIN_SURE_M", "LC_FAINT_STEP", "live_risk", "self.live = ", "class AdjLaneShadow", "cutin_nowarn"],
  "selfdrive/controls/lib/longitudinal_mpc_lib/long_mpc.py": ["stop_shift=0.0", "sh0 = float(stop_shift)"],
  "selfdrive/controls/lib/ussfront_se.py": ["class UssFrontLead", "USS_MAX_V"],
  "selfdrive/controls/lib/uss_pnw.py": ["PER_BUMPER = 6", "\"fc\": r(USS_FRONT, 2)", "class UltrasonicSides", "class LeanAway", "class LeanSteer", "class CurveBias", "RELEASE_RATE", "def limits(", "class OneLineSteer"],
  "system/mapd/coverage.py": ["def country_at", "def region_name_for_gps", "euonly-se"],
  "system/mapd/europe_countries.json": ["\"DE\""],
  "selfdrive/selfdrived/selfdrived.py": ["radarse: with the opted-in Tesla radar", "XtraFollow", 'pers = "xtra"'],
  "selfdrive/ui/ui_state.py": ["self.screen_dark", "ui_state.screen_dark"],
  "selfdrive/ui/onroad/rgasse_card.py": ["class RettungsgasseCard", "RgChoice", "RgPos", "\"Rettungsgasse\""],
  "selfdrive/controls/lib/lcguard_pnw.py": ["OT_LC_T", "class RightLaneCoast", "def right_lane_free", "class LaneChangeLeadGuard", "LCG_DROP_V", "PH_KEEP_T", "def overtake_floor", "class FarLeadFilter", "def _slope", "FL_USE_DOWN", "class CalmFollow", "class PassHold", "PH_RAW_T"],
  "selfdrive/controls/lib/longitudinal_planner.py": ["SOFT_FOLLOW_ON = True", "self._pass_holding = SOFT_FOLLOW_ON and self._pass_hold(sm, radar_plan, v_ego)", "self.brake_guard.update(float(output_a_target_mpc)", "self.brake_guard.seen(lead_limits", "self._left_gas(sm, v_ego, v_cruise, force_slow_decel", "chase_cap = max(chase_cap, 0.0)", "cruise_brake(v_cruise, v_ego)", "self._soft_follow(radar_plan, v_ego, float(output_a_target_mpc), v_cruise)", "self._sf_idle(radar_plan)", "si.get(\"loff\")", "changing=moving", "side_radar_boost(", "side_radar_cap(", "queue_soft_floor(lead_plan, v_ego, ", "right_coast.update", "self.lc_guard.update(", "self.far_lead.update(", "self.calm_follow.update(", "rs_far.leadOne", "overtake_floor(lead_plan", "self.mpc.update(radar_plan", "XtraFollow", "xtra=xtra", "lane_change_t_follow(", "chase_accel_cap(", "soft_approach_floor(", "lane_change_roll_floor(", "match_speed_floor("],
  "common/params_keys.h": ['"DisableVtsc"', '"PoliceReports"', '"AccidentReports"', '"HazardReports"', '"RoadClosureReports"', '"NavigationSE"', '"NavStateSE"', '"NavTurnDesires"', '"XtraFollow"'],
  "selfdrive/ui/layouts/settings/toggles.py": ['"PoliceReports": (', '"HazardReports": (', "usage_summary", 'tr("Xtra")', "def _personality_button", '"UltrasonicAssist": (', "class GroupHeader", "grouped_items(self._toggles"],
  ".gitmodules": ["https://github.com/dirkpetersen/pnw-panda.git", "https://github.com/dirkpetersen/pnw-opendbc.git"],
}
for f, needles in MARKERS.items():
  try:
    text = open(f).read()
  except OSError:
    fail(f"missing file: {f}"); continue
  for n in needles:
    if n not in text:
      fail(f"lost change in {f}: {n!r}")

# 3. speed camera selection logic (synthetic cameras, no data file needed)
try:
  sys.path.insert(0, "system/location_services")
  import geo
  src = open("system/location_services/location_servicesd.py").read()
  helpers = src[src.index("# ----------------------------- speed cameras (speedcam-se)"):src.index("\n\ndef _line_camera")]
  line_cam = src[src.index("def _line_camera"):src.index("# ----------------------------- main")]
  ns = {"os": os, "json": json, "math": math, "geo": geo, "time": __import__("time"), "threading": __import__("threading"),
        "urllib": __import__("urllib.request"), "cloudlog": types.SimpleNamespace(info=lambda *a: None, warning=lambda *a: None, exception=print)}
  exec(helpers + "\n\n" + line_cam, ns)
  tmp = "/tmp/cams_ci.json"
  cams = [{"id": "A", "lat": 59.40, "lon": 17.95, "bearing": 180, "name": "north-bound", "road": "E4"},
          {"id": "B", "lat": 59.40, "lon": 17.95, "bearing": 0, "name": "south-bound", "road": "E4"}]
  json.dump({"cameras": cams}, open(tmp, "w"))
  ns["CAM_FILE"] = tmp
  sc = ns["SpeedCameras"](); sc.reload()
  south = (59.40 - 800 / 111320, 17.95)          # 800 m south of the cameras, driving north
  r = ns["_line_camera"](sc, south[0], south[1], 0.0, [])
  if r is None or r[0]["id"] != "A": fail(f"camera ahead not picked (got {r})")
  north = (59.40 + 800 / 111320, 17.95)          # 800 m north, driving south
  r = ns["_line_camera"](sc, north[0], north[1], 180.0, [])
  if r is None or r[0]["id"] != "B": fail(f"opposite-direction camera not picked (got {r})")
  r = ns["_line_camera"](sc, north[0], north[1], 0.0, [])   # driving away
  if r is not None: fail(f"camera behind us was picked ({r})")
except Exception as e:
  fail(f"camera logic test crashed: {type(e).__name__}: {e}")

print("OK" if not fails else f"{len(fails)} check(s) failed")
sys.exit(1 if fails else 0)
