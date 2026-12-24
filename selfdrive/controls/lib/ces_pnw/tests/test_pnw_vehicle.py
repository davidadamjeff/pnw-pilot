"""Capability-view tests — PnwVehicle maps cars to features (no fingerprint checks in feature code)."""
import json
import math
import types

import pytest

from cereal import log
from openpilot.selfdrive.controls.lib import pnw_vehicle as pv
from openpilot.selfdrive.controls.lib.pnw_vehicle import PnwVehicle

MPH = 0.44704
LIGHTNING = "FORD_F_150_LIGHTNING_MK1"


class FakeCP:
  def __init__(self, fp="", brand="", op_long=False, dashcam_only=False):
    self.carFingerprint = fp
    self.brand = brand
    self.openpilotLongitudinalControl = op_long
    self.dashcamOnly = dashcam_only


def test_lightning_stock_acc():
  v = PnwVehicle(FakeCP("FORD_F_150_LIGHTNING_MK1", "ford", op_long=False))
  assert v.stock_acc_buttons and v.ces_shadow and v.ces_capable and v.nudgeless and not v.op_long


def test_lightning_with_alpha_long():
  v = PnwVehicle(FakeCP("FORD_F_150_LIGHTNING_MK1", "ford", op_long=True))
  assert v.op_long and not v.ces_shadow and v.ces_capable  # planner actuates, ICBM inert


def test_tesla_raven():
  v = PnwVehicle(FakeCP("TESLA_MODEL_S_HW3", "tesla", op_long=True))
  assert v.op_long and not v.stock_acc_buttons and not v.ces_shadow and v.ces_capable and v.nudgeless


def test_unknown_car_and_none():
  v = PnwVehicle(FakeCP("SOME_OTHER_CAR", "hyundai", op_long=False))
  assert not (v.ces_shadow or v.ces_capable or v.nudgeless or v.stock_acc_buttons)
  n = PnwVehicle(None)
  assert not (n.op_long or n.ces_shadow or n.ces_capable or n.nudgeless)


# ---- curveslow-lightning: per-car curve-speed penalty ---------------------------------------------
def test_penalty_tesla_is_zero_at_all_speeds():
  v = PnwVehicle(FakeCP("TESLA_MODEL_S_HW3", "tesla", op_long=True))
  assert not v.lightning_curve_slow
  for mph in (10, 25, 40, 55, 60, 80):
    assert v.curve_speed_penalty_ms(mph * MPH) == 0.0


def test_penalty_other_cars_zero():
  assert PnwVehicle(FakeCP("SOME_OTHER_CAR", "hyundai")).curve_speed_penalty_ms(20 * MPH) == 0.0
  assert PnwVehicle(None).curve_speed_penalty_ms(20 * MPH) == 0.0


def test_penalty_lightning_hump_shape(tmp_path, monkeypatch):
  """Driver-calibrated 2026-07-11 iteration 3: a HUMP — small penalty on slow corners, full cut in
  the mid-speed washout zone (45-62), tapering off for long fast gentle sweepers."""
  monkeypatch.setattr(pv, "CURVE_CONFIG_PATH", str(tmp_path / "nope.json"))  # force defaults
  v = PnwVehicle(FakeCP(LIGHTNING, "ford", op_long=False))
  assert v.lightning_curve_slow
  assert abs(v.curve_speed_penalty_ms(20 * MPH) / MPH - 1.0) < 1e-6     # slow corner -> min
  assert abs(v.curve_speed_penalty_ms(30 * MPH) / MPH - 1.0) < 1e-6
  assert abs(v.curve_speed_penalty_ms(45 * MPH) / MPH - 5.0) < 1e-6     # peak plateau start
  assert abs(v.curve_speed_penalty_ms(55 * MPH) / MPH - 5.0) < 1e-6     # the washout zone
  assert abs(v.curve_speed_penalty_ms(62 * MPH) / MPH - 5.0) < 1e-6     # peak plateau end
  assert abs(v.curve_speed_penalty_ms(75 * MPH) / MPH - 1.5) < 1e-6     # fast sweeper -> taper
  assert abs(v.curve_speed_penalty_ms(85 * MPH) / MPH - 1.5) < 1e-6     # beyond taper stays small
  # rises between 30 and 45; falls between 62 and 75
  assert v.curve_speed_penalty_ms(40 * MPH) < v.curve_speed_penalty_ms(45 * MPH)
  assert v.curve_speed_penalty_ms(68 * MPH) < v.curve_speed_penalty_ms(62 * MPH)
  assert v.curve_speed_penalty_ms(68 * MPH) > v.curve_speed_penalty_ms(75 * MPH)


def test_penalty_lightning_nonnegative_everywhere(tmp_path, monkeypatch):
  monkeypatch.setattr(pv, "CURVE_CONFIG_PATH", str(tmp_path / "nope.json"))
  v = PnwVehicle(FakeCP(LIGHTNING, "ford"))
  for mph in range(5, 100):
    assert v.curve_speed_penalty_ms(mph * MPH) >= 0.0   # never a speed-up


def test_curve_json_override(tmp_path, monkeypatch):
  cfg = tmp_path / "curve.json"
  cfg.write_text(json.dumps({"lightning": {"penalty_min_mph": 3, "penalty_max_mph": 12,
                                           "penalty_taper_mph": 2,
                                           "low_v_mph": 25, "peak_lo_v_mph": 40,
                                           "peak_hi_v_mph": 60, "taper_v_mph": 72}}))
  monkeypatch.setattr(pv, "CURVE_CONFIG_PATH", str(cfg))
  v = PnwVehicle(FakeCP(LIGHTNING, "ford"))
  assert abs(v.curve_speed_penalty_ms(25 * MPH) / MPH - 3.0) < 1e-6     # at/below low_v -> min
  assert abs(v.curve_speed_penalty_ms(50 * MPH) / MPH - 12.0) < 1e-6    # in the peak band -> max
  assert abs(v.curve_speed_penalty_ms(80 * MPH) / MPH - 2.0) < 1e-6     # past taper -> taper value


def test_curve_json_out_of_bounds_clamped(tmp_path, monkeypatch):
  cfg = tmp_path / "curve.json"
  cfg.write_text(json.dumps({"lightning": {"penalty_min_mph": -5, "penalty_max_mph": 999,
                                           "penalty_taper_mph": -9,
                                           "low_v_mph": 2, "taper_v_mph": 500}}))
  monkeypatch.setattr(pv, "CURVE_CONFIG_PATH", str(cfg))
  v = PnwVehicle(FakeCP(LIGHTNING, "ford"))
  # penalties clamp to [0,15] -> never a speed-up, never absurd; speeds clamp to [10,80]
  assert v.curve_speed_penalty_ms(80 * MPH) / MPH <= 15.0 + 1e-6
  assert v.curve_speed_penalty_ms(10 * MPH) >= 0.0


def test_curve_json_malformed_falls_back_to_defaults(tmp_path, monkeypatch):
  cfg = tmp_path / "curve.json"
  cfg.write_text("{ this is not json ")
  monkeypatch.setattr(pv, "CURVE_CONFIG_PATH", str(cfg))
  v = PnwVehicle(FakeCP(LIGHTNING, "ford"))
  assert abs(v.curve_speed_penalty_ms(55 * MPH) / MPH - 5.0) < 1e-6    # default peak (washout zone)
  assert abs(v.curve_speed_penalty_ms(30 * MPH) / MPH - 1.0) < 1e-6    # default min (slow)


def test_curve_json_nan_ignored(tmp_path, monkeypatch):
  cfg = tmp_path / "curve.json"
  cfg.write_text('{"lightning": {"penalty_max_mph": NaN}}')   # json allows NaN; must be rejected
  monkeypatch.setattr(pv, "CURVE_CONFIG_PATH", str(cfg))
  v = PnwVehicle(FakeCP(LIGHTNING, "ford"))
  assert abs(v.curve_speed_penalty_ms(55 * MPH) / MPH - 5.0) < 1e-6    # NaN dropped -> default peak


# ---- descentcurve2pnw: descent guard / left factor / total cap / new accessors --------------------
def _lightning(tmp_path, monkeypatch, cfg=None):
  p = tmp_path / ("curve.json" if cfg is not None else "nope.json")
  if cfg is not None:
    p.write_text(json.dumps({"lightning": cfg}))
  monkeypatch.setattr(pv, "CURVE_CONFIG_PATH", str(p))
  return PnwVehicle(FakeCP(LIGHTNING, "ford"))


def test_descent_monotonic_in_pitch_and_capped(tmp_path, monkeypatch):
  v = _lightning(tmp_path, monkeypatch)
  t = 55 * MPH                                     # peak zone: base 5 mph
  pens = [v.curve_speed_penalty_ms(t, pitch_rad=-p) for p in (0.0, 0.02, 0.05, 0.08, 0.12, 0.2, 0.5)]
  for a, b in zip(pens, pens[1:], strict=False):
    assert b >= a - 1e-9                           # monotonic non-decreasing in |pitch|
  # 5% grade -> +40% at defaults (descent_gain 8.0)
  assert abs(v.curve_speed_penalty_ms(t, pitch_rad=-0.05) - v.curve_speed_penalty_ms(t) * 1.4) < 1e-9
  # capped at descent_pitch_cap (0.12): steeper adds nothing
  assert abs(pens[-1] - pens[-2]) < 1e-9 and abs(pens[-2] - pens[4]) < 1e-9


def test_descent_ignores_uphill_none_and_nan(tmp_path, monkeypatch):
  v = _lightning(tmp_path, monkeypatch)
  t = 55 * MPH
  base = v.curve_speed_penalty_ms(t)
  assert v.curve_speed_penalty_ms(t, pitch_rad=None) == base      # no pitch data -> no-op
  assert v.curve_speed_penalty_ms(t, pitch_rad=0.05) == base      # uphill -> no-op
  assert v.curve_speed_penalty_ms(t, pitch_rad=float('nan')) == base
  assert v.curve_speed_penalty_ms(t, pitch_rad="junk") == base    # never raises


def test_left_factor_neutral_by_default(tmp_path, monkeypatch):
  """Owner 2026-09-24: left and right curves get the SAME penalty. The 1.15 left factor rested on
  mislabelled washouts (tools/washouts.py had strAng < 0 = left; on this truck > 0 is LEFT)."""
  v = _lightning(tmp_path, monkeypatch)
  for mph in (25, 40, 55, 70, 85):
    t = mph * MPH
    assert v.curve_speed_penalty_ms(t) > 0.0
    assert v.curve_speed_penalty_ms(t, is_left=True) == v.curve_speed_penalty_ms(t, is_left=False)
    assert v.curve_speed_penalty_ms(t, pitch_rad=-0.05, is_left=True) == v.curve_speed_penalty_ms(t, pitch_rad=-0.05)


def test_left_factor_knob_still_applies_only_on_left(tmp_path, monkeypatch):
  """The knob is kept: a curve.json that sets it still scales LEFT curves only."""
  v = _lightning(tmp_path, monkeypatch, {"left_factor": 1.15})
  t = 55 * MPH
  assert abs(v.curve_speed_penalty_ms(t, is_left=True) - v.curve_speed_penalty_ms(t) * 1.15) < 1e-9
  assert v.curve_speed_penalty_ms(t, is_left=False) == v.curve_speed_penalty_ms(t)


def test_total_penalty_hard_capped_15mph(tmp_path, monkeypatch):
  # worst legal config + steep descent + left: the TOTAL can never exceed 15 mph
  v = _lightning(tmp_path, monkeypatch, {"penalty_max_mph": 15, "descent_gain": 20,
                                         "descent_pitch_cap": 0.2, "left_factor": 1.5})
  pen = v.curve_speed_penalty_ms(55 * MPH, pitch_rad=-0.3, is_left=True)
  assert pen <= 15.0 * MPH + 1e-9


def test_tesla_zero_with_all_new_args():
  v = PnwVehicle(FakeCP("TESLA_MODEL_S_HW3", "tesla", op_long=True))
  for mph in (30, 55, 75):
    assert v.curve_speed_penalty_ms(mph * MPH, pitch_rad=-0.1, is_left=True) == 0.0
  assert v.overspeed_margin_ms == 0.0
  assert v.icbm_map_scale == 1.0
  assert v.icbm_firm_decel == 0.0
  n = PnwVehicle(None)
  assert n.curve_speed_penalty_ms(20.0, pitch_rad=-0.1, is_left=True) == 0.0
  assert n.overspeed_margin_ms == 0.0 and n.icbm_map_scale == 1.0 and n.icbm_firm_decel == 0.0


def test_new_accessors_lightning_defaults(tmp_path, monkeypatch):
  v = _lightning(tmp_path, monkeypatch)
  assert abs(v.overspeed_margin_ms - 2.0 * MPH) < 1e-9
  assert v.icbm_map_scale == 0.92
  assert v.icbm_firm_decel == 1.4


def test_new_keys_tunable_and_clamped(tmp_path, monkeypatch):
  v = _lightning(tmp_path, monkeypatch, {"descent_gain": 4.0, "left_factor": 1.3,
                                         "overspeed_margin_mph": 3.0, "map_scale": 0.85,
                                         "icbm_firm_decel": 1.2})
  t = 55 * MPH
  assert abs(v.curve_speed_penalty_ms(t, pitch_rad=-0.05) - v.curve_speed_penalty_ms(t) * 1.2) < 1e-9
  assert abs(v.curve_speed_penalty_ms(t, is_left=True) - v.curve_speed_penalty_ms(t) * 1.3) < 1e-9
  assert abs(v.overspeed_margin_ms - 3.0 * MPH) < 1e-9
  assert v.icbm_map_scale == 0.85 and v.icbm_firm_decel == 1.2
  # out-of-bounds values clamp toward NEUTRAL, never invert (a bad config can't cause a speed-up
  # or an inflated map speed or an aggressive decel)
  w = _lightning(tmp_path, monkeypatch, {"descent_gain": -5, "left_factor": 0.2,
                                         "map_scale": 1.8, "icbm_firm_decel": 9.0})
  assert w.curve_speed_penalty_ms(t, pitch_rad=-0.1) == w.curve_speed_penalty_ms(t)  # gain -> 0
  assert w._curve_cfg["left_factor"] == 1.0                                          # factor -> 1.0
  assert w.curve_speed_penalty_ms(t, is_left=True) == w.curve_speed_penalty_ms(t)
  assert w.icbm_map_scale <= 1.0
  assert w.icbm_firm_decel <= 1.5


def test_existing_curve_json_keys_still_work_alongside_new(tmp_path, monkeypatch):
  # extend-the-schema requirement: every pre-descentcurve key keeps working in the same file
  v = _lightning(tmp_path, monkeypatch, {"penalty_max_mph": 8, "descent_gain": 10.0})
  t = 55 * MPH
  assert abs(v.curve_speed_penalty_ms(t) / MPH - 8.0) < 1e-6
  assert abs(v.curve_speed_penalty_ms(t, pitch_rad=-0.05) / MPH - 8.0 * 1.5) < 1e-6


# ---- rain2pnw: wet-weather curve margin (applies to BOTH cars, same reduction) --------------------
def test_rain_default_off_no_reduction():
  for v in (PnwVehicle(FakeCP(LIGHTNING, "ford")),
            PnwVehicle(FakeCP("TESLA_MODEL_S_HW3", "tesla", op_long=True))):
    assert v.rain_penalty_ms() == 0.0                 # tier defaults to None


def test_rain_tiers_both_cars_same_reduction(tmp_path, monkeypatch):
  # no rain.json -> hardcoded 3/5 mph defaults; the SAME reduction on Tesla and Lightning.
  monkeypatch.setattr(pv, "RAIN_CONFIG_PATH", str(tmp_path / "none.json"))
  light = PnwVehicle(FakeCP(LIGHTNING, "ford"))
  tesla = PnwVehicle(FakeCP("TESLA_MODEL_S_HW3", "tesla", op_long=True))
  for v in (light, tesla):
    v.set_rain_tier(1)
    assert abs(v.rain_penalty_ms() / MPH - 3.0) < 1e-6
    v.set_rain_tier(2)
    assert abs(v.rain_penalty_ms() / MPH - 5.0) < 1e-6
    v.set_rain_tier(0)
    assert v.rain_penalty_ms() == 0.0


def test_rain_set_tier_accepts_bytes_str_int_and_junk():
  v = PnwVehicle(FakeCP(LIGHTNING, "ford"))
  v.set_rain_tier(b"2")
  assert v._rain_tier == 2      # Params.get yields bytes
  v.set_rain_tier("1")
  assert v._rain_tier == 1
  v.set_rain_tier(2)
  assert v._rain_tier == 2
  for junk in (None, "x", b"", 3, -1, 99):
    v.set_rain_tier(junk)
    assert v._rain_tier == 0    # anything not 1/2 -> off


def test_rain_config_override_and_clamp(tmp_path, monkeypatch):
  cfg = tmp_path / "rain.json"
  cfg.write_text(json.dumps({"light_mph": 4.5, "heavy_mph": 99.0}))   # heavy clamps to 15
  monkeypatch.setattr(pv, "RAIN_CONFIG_PATH", str(cfg))
  v = PnwVehicle(FakeCP("TESLA_MODEL_S_HW3", "tesla", op_long=True))
  v.set_rain_tier(1)
  assert abs(v.rain_penalty_ms() / MPH - 4.5) < 1e-6
  v.set_rain_tier(2)
  assert abs(v.rain_penalty_ms() / MPH - 15.0) < 1e-6


def test_rain_config_malformed_falls_back(tmp_path, monkeypatch):
  cfg = tmp_path / "rain.json"
  cfg.write_text("{ not json")
  monkeypatch.setattr(pv, "RAIN_CONFIG_PATH", str(cfg))
  v = PnwVehicle(FakeCP(LIGHTNING, "ford"))
  v.set_rain_tier(2)
  assert abs(v.rain_penalty_ms() / MPH - 5.0) < 1e-6   # default heavy


def test_rain_is_separate_from_lightning_curve_penalty(tmp_path, monkeypatch):
  # rain does NOT touch curve_speed_penalty_ms (still Lightning-only + Tesla-zero); it is additive & separate.
  monkeypatch.setattr(pv, "RAIN_CONFIG_PATH", str(tmp_path / "none.json"))
  tesla = PnwVehicle(FakeCP("TESLA_MODEL_S_HW3", "tesla", op_long=True))
  tesla.set_rain_tier(2)
  assert tesla.curve_speed_penalty_ms(55 * MPH) == 0.0     # base curve penalty still zero on Tesla
  assert tesla.rain_penalty_ms() > 0.0                     # rain margin is delivered separately


# ---- standstillsoft2pnw: gentle standstill-launch accel cap ---------------------------------------
def test_gentle_launch_lightning_ramp():
  v = PnwVehicle(FakeCP(LIGHTNING, "ford", op_long=True))
  assert v.gentle_launch
  assert abs(v.gentle_launch_accel(0.0) - 0.6) < 1e-6            # soft floor at a dead stop
  v_lift = 9.0 * MPH
  assert math.isinf(v.gentle_launch_accel(v_lift))              # lifted by launch_v
  assert math.isinf(v.gentle_launch_accel(20.0))               # no cap at speed
  ramp = [v.gentle_launch_accel(x) for x in (0.0, 1.0, 2.0, 3.0)]
  assert all(ramp[i] <= ramp[i + 1] + 1e-9 for i in range(len(ramp) - 1))   # non-decreasing


def test_gentle_launch_tesla_uncapped():
  t = PnwVehicle(FakeCP("TESLA_MODEL_S_HW3", "tesla", op_long=True))
  assert not t.gentle_launch
  assert math.isinf(t.gentle_launch_accel(0.0)) and math.isinf(t.gentle_launch_accel(2.0))


def test_gentle_launch_reduce_only():
  # min(stock_max, cap) must never exceed the stock max -> can only soften, never speed up
  v = PnwVehicle(FakeCP(LIGHTNING, "ford", op_long=True))
  assert all(min(2.0, v.gentle_launch_accel(x * 0.2)) <= 2.0 + 1e-9 for x in range(30))


# ---- fpsidebar2pnw: fingerprint -> display name (offroad "last-known car" sidebar label) ----------
def test_display_name_known_cars():
  # code review 2026-07-18: "F-150 Lightning" overflowed the ~218px sidebar metric box (unclipped
  # text) -> shortened to "Lightning", which fits (see the width-budget comment on _DISPLAY_NAMES).
  assert pv.display_name(FakeCP(LIGHTNING, "ford")) == "Lightning"
  assert pv.display_name(FakeCP("TESLA_MODEL_S_HW3", "tesla")) == "Model S"


def test_display_name_never_shows_mock_or_raw_fingerprint():
  # MOCK must never be shown to the driver, and an unrecognized fingerprint falls back to None
  # (the caller's default text) rather than leaking the raw internal string.
  assert pv.display_name(FakeCP("MOCK", "mock")) is None
  assert pv.display_name(FakeCP("SOME_OTHER_CAR", "hyundai")) is None
  assert pv.display_name(FakeCP("", "")) is None


def test_display_name_dashcam_only_hidden_even_if_fingerprint_known():
  # a recognized fingerprint that's somehow flagged dashcamOnly must still show nothing (defense in
  # depth alongside the card.py MOCK-persist guard).
  assert pv.display_name(FakeCP(LIGHTNING, "ford", dashcam_only=True)) is None


def test_display_name_defensive_on_bad_input():
  # None CP, and any object missing the expected attributes, must never raise -> always None.
  assert pv.display_name(None) is None
  assert pv.display_name(object()) is None

  class Garbage:
    pass
  assert pv.display_name(Garbage()) is None


# --------------------------------------------------------------------------------------------------
# tightfollow2pnw v2 — stability-gated + slewed Aggressive T_FOLLOW (the v1 flat 1.0 was reverted)
# --------------------------------------------------------------------------------------------------
AGGRESSIVE = log.LongitudinalPersonality.aggressive
STANDARD = log.LongitudinalPersonality.standard
BASE = pv._TIGHT_AGGRESSIVE_BASELINE
TIGHT = pv._TIGHT_AGGRESSIVE_T_FOLLOW
DT = pv._TIGHT_DT_DEFAULT


class FakeLead:
  """Mimics a cereal radarState lead reader: only the fields aggressive_t_follow actually reads."""
  def __init__(self, d_rel=50.0, v_lead_k=20.0, a_lead_k=0.0, status=True):
    self.dRel = d_rel
    self.vLeadK = v_lead_k
    self.aLeadK = a_lead_k
    self.status = status
    self.vRel = 99.0        # deliberately garbage: v2 must NEVER read raw vRel (the v1 failure)


def _tight_lightning():
  return PnwVehicle(FakeCP(LIGHTNING, "ford", op_long=True))


def _settle(veh, lead, v_ego=20.0, ticks=400, baseline=BASE):
  """Run the gate for `ticks` planner ticks, returning the final override."""
  out = None
  for _ in range(ticks):
    out = veh.aggressive_t_follow(AGGRESSIVE, lead=lead, v_ego=v_ego, baseline=baseline, dt=DT)
  return out


def test_tight_follow_is_lightning_aggressive_only():
  tesla = PnwVehicle(FakeCP("TESLA_MODEL_S_HW3", "tesla", op_long=True))
  assert not tesla.tight_aggressive_follow
  assert _settle(tesla, FakeLead()) is None                      # Tesla Aggressive unchanged
  assert _tight_lightning().tight_aggressive_follow
  # right car, wrong personality -> untouched upstream path
  veh = _tight_lightning()
  assert veh.aggressive_t_follow(STANDARD, lead=FakeLead(), v_ego=20.0, baseline=1.45, dt=DT) is None


def test_calm_lead_reaches_the_tight_target():
  veh = _tight_lightning()
  assert _settle(veh, FakeLead(v_lead_k=20.0), v_ego=20.0) == TIGHT


def test_no_tightening_before_the_stability_window():
  """The clock must actually gate: one tick in, nothing has moved off baseline yet."""
  veh = _tight_lightning()
  lead = FakeLead(v_lead_k=20.0)
  assert veh.aggressive_t_follow(AGGRESSIVE, lead=lead, v_ego=20.0, baseline=BASE, dt=DT) is None
  # still inside the 5 s window -> still baseline (None)
  for _ in range(int(pv._TIGHT_STABLE_MIN_S / DT) - 2):
    out = veh.aggressive_t_follow(AGGRESSIVE, lead=lead, v_ego=20.0, baseline=BASE, dt=DT)
  assert out is None


def test_output_is_slewed_not_stepped():
  """Crossing the gate must not hand the MPC a discontinuity."""
  veh = _tight_lightning()
  lead = FakeLead(v_lead_k=20.0)
  prev = BASE
  seen_intermediate = False
  for _ in range(400):
    out = veh.aggressive_t_follow(AGGRESSIVE, lead=lead, v_ego=20.0, baseline=BASE, dt=DT)
    cur = BASE if out is None else out
    assert abs(cur - prev) <= pv._TIGHT_SLEW_S_PER_S * DT + 1e-9, "T_FOLLOW stepped"
    if TIGHT < cur < BASE:
      seen_intermediate = True
    prev = cur
  assert seen_intermediate, "never observed a partially-slewed value -- the slew is not engaged"


def test_never_exceeds_the_declared_envelope():
  """Whatever the lead does, the override stays inside [TIGHT, BASE] — never tighter, never looser."""
  veh = _tight_lightning()
  import random
  rng = random.Random(1234)
  for i in range(3000):
    lead = FakeLead(d_rel=rng.uniform(5.0, 90.0), v_lead_k=rng.uniform(0.0, 40.0),
                    a_lead_k=rng.uniform(-3.0, 3.0), status=rng.random() > 0.2)
    out = veh.aggressive_t_follow(AGGRESSIVE, lead=lead, v_ego=20.0, baseline=BASE, dt=DT)
    if out is not None:
      assert TIGHT - 1e-9 <= out <= BASE + 1e-9, f"escaped envelope at {i}: {out}"


def test_excursion_releases_back_toward_baseline():
  veh = _tight_lightning()
  assert _settle(veh, FakeLead(v_lead_k=20.0), v_ego=20.0) == TIGHT
  # lead brakes hard -> filtered aLeadK past the threshold -> must relax back to baseline
  hard = FakeLead(v_lead_k=20.0, a_lead_k=-2.0)
  out = None
  for _ in range(400):
    out = veh.aggressive_t_follow(AGGRESSIVE, lead=hard, v_ego=20.0, baseline=BASE, dt=DT)
  assert out is None, "did not return to baseline after a lead excursion"


def test_lead_swap_restarts_the_clock():
  """A cut-in is a NEW car: credit earned behind the previous lead must not transfer."""
  veh = _tight_lightning()
  assert _settle(veh, FakeLead(d_rel=60.0, v_lead_k=20.0), v_ego=20.0) == TIGHT
  cutin = FakeLead(d_rel=25.0, v_lead_k=20.0)          # 35 m step >> _TIGHT_LEAD_JUMP_M
  out = veh.aggressive_t_follow(AGGRESSIVE, lead=cutin, v_ego=20.0, baseline=BASE, dt=DT)
  assert out is not None and out > TIGHT, "cut-in did not start releasing"
  assert veh._tight_stable_s == 0.0


def test_lost_lead_and_malformed_lead_fail_closed():
  for bad in (None, FakeLead(status=False), FakeLead(v_lead_k=float('nan')),
              FakeLead(a_lead_k=float('inf'))):
    veh = _tight_lightning()
    assert _settle(veh, bad, v_ego=20.0) is None


def test_raw_vrel_is_never_consulted():
  """v1's failure was reading the UNFILTERED vRel. FakeLead.vRel is garbage (99 m/s) on every lead
  in this file; if the gate ever reads it, the calm-lead cases above cannot reach TIGHT."""
  veh = _tight_lightning()
  lead = FakeLead(v_lead_k=20.0)
  assert lead.vRel > pv._TIGHT_MAX_ABS_VREL          # the trap is armed
  assert _settle(veh, lead, v_ego=20.0) == TIGHT     # ...and the gate ignored it


def test_personality_switch_resets_state():
  veh = _tight_lightning()
  assert _settle(veh, FakeLead(v_lead_k=20.0), v_ego=20.0) == TIGHT
  assert veh.aggressive_t_follow(STANDARD, lead=FakeLead(), v_ego=20.0, baseline=1.45, dt=DT) is None
  assert veh._tight_t_follow is None and veh._tight_stable_s == 0.0
  # re-entering Aggressive starts from baseline again, not mid-slew
  out = veh.aggressive_t_follow(AGGRESSIVE, lead=FakeLead(v_lead_k=20.0), v_ego=20.0,
                                baseline=BASE, dt=DT)
  assert out is None


def test_envelope_holds_when_the_baseline_moves_mid_slew():
  """The clamps exist ONLY for a baseline that CHANGES between calls, and nothing else in this file
  varies it -- so without this test the clamps are unfalsifiable (Fable review: removing both clamp
  lines left all other tests passing, which made the commit's mutation claim false).

  Concretely: park `cur` mid-slew at ~1.20 with the 1.25 baseline, then hand in a baseline of 1.16.
  The declared envelope is now [1.15, 1.16], but `cur` is 1.20 -- above it. Unclamped, the override
  returns 1.20 and asks the MPC for a LOOSER gap than the caller's own baseline allows."""
  veh = _tight_lightning()
  lead = FakeLead(v_lead_k=20.0)
  ticks_to_open = int(pv._TIGHT_STABLE_MIN_S / DT)
  for _ in range(ticks_to_open + 20):                 # gate opens, then ~20 ticks of slew
    veh.aggressive_t_follow(AGGRESSIVE, lead=lead, v_ego=20.0, baseline=BASE, dt=DT)
  assert veh._tight_t_follow is not None and veh._tight_t_follow > 1.16, "fixture didn't park mid-slew"

  moved_base = 1.16
  out = veh.aggressive_t_follow(AGGRESSIVE, lead=lead, v_ego=20.0, baseline=moved_base, dt=DT)
  cur = moved_base if out is None else out
  assert TIGHT - 1e-9 <= cur <= moved_base + 1e-9, \
    f"escaped the envelope after a baseline move: {cur} not in [{TIGHT}, {moved_base}]"


def test_envelope_holds_when_the_baseline_drops_below_the_tight_target():
  """Degenerate but reachable if get_T_FOLLOW is ever retuned below 1.15: the envelope inverts
  (lo/hi swap), and the override must still never return something outside it."""
  veh = _tight_lightning()
  lead = FakeLead(v_lead_k=20.0)
  for _ in range(400):
    out = veh.aggressive_t_follow(AGGRESSIVE, lead=lead, v_ego=20.0, baseline=1.05, dt=DT)
    if out is not None:
      assert 1.05 - 1e-9 <= out <= TIGHT + 1e-9, f"escaped inverted envelope: {out}"


# --- xtra-se: the Xtra personality (Aggressive + param XtraFollow, any car) ----------------------
def _tesla():
  return PnwVehicle(FakeCP("TESLA_MODEL_S_HW3", "tesla", op_long=True))


def test_xtra_is_a_fixed_short_gap_at_any_speed():
  veh = _tesla()
  for v in (30 / 3.6, 80 / 3.6):
    for lead in (FakeLead(v_lead_k=v), FakeLead(v_lead_k=v - 5.0), None):
      assert veh.aggressive_t_follow(AGGRESSIVE, lead=lead, v_ego=v, baseline=BASE, dt=DT, xtra=True) == pv._XTRA_T_FOLLOW


def test_xtra_needs_the_aggressive_slot():
  assert _tesla().aggressive_t_follow(STANDARD, lead=FakeLead(), v_ego=28.0, baseline=1.45, dt=DT, xtra=True) is None


# --- lcmerge-se: soft gap after a lane change ------------------------------------------------------
def test_lcm_inactive_without_lane_change():
  veh = _tesla()
  for _ in range(100):
    assert veh.lane_change_t_follow(False, FakeLead(d_rel=20.0), 31.0, 1.25, dt=DT) is None


def test_lcm_accepts_the_short_new_lane_gap_then_recovers():
  veh, v = _tesla(), 31.4
  out = None
  for _ in range(40):                                   # 2 s of lane change, new car at 23 m
    out = veh.lane_change_t_follow(True, FakeLead(d_rel=23.0), v, 1.25, dt=DT)
  assert abs(out - (23.0 - 6.0) / v) < 0.01             # the gap that exists: (23-6)/31.4 = 0.54 s
  prev = out
  for _ in range(int(40 / DT)):                         # lane change over; gap may only grow, slowly
    out = veh.lane_change_t_follow(False, FakeLead(d_rel=23.0), v, 1.25, dt=DT)
    cur = 1.25 if out is None else out
    assert cur >= prev - 1e-9 or veh._lcm_hold > 0
    assert cur - prev <= pv._LCM_RECOVER_S_PER_S * DT + 2e-3   # +final snap to base (<1e-3 s from it)
    prev = cur
  assert out is None                                    # fully back to the normal gap


def test_lcm_never_below_floor_and_never_above_base():
  veh = _tesla()
  for d in (3.0, 8.0, 15.0, 60.0, 200.0):
    out = veh.lane_change_t_follow(True, FakeLead(d_rel=d), 30.0, 1.0, dt=DT)
    assert out is None or pv._LCM_MIN_T - 1e-9 <= out <= 1.0


def test_lcm_ignores_missing_or_bad_lead():
  veh = _tesla()
  assert veh.lane_change_t_follow(True, None, 30.0, 1.25, dt=DT) is None
  assert veh.lane_change_t_follow(True, FakeLead(status=False, d_rel=10.0), 30.0, 1.25, dt=DT) is None
  assert veh.lane_change_t_follow(True, FakeLead(d_rel=10.0), float("nan"), 1.25, dt=DT) is None


# --- nochase-se: no hard gas toward a slowing lead -------------------------------------------------
def test_chase_no_cap_without_close_lead():
  veh = _tesla()
  assert veh.chase_accel_cap(None, 30.0) is None
  assert veh.chase_accel_cap(FakeLead(d_rel=150.0, v_lead_k=30.0), 30.0) is None   # 5 s away


def test_chase_caps_gas_behind_a_steady_lead():
  assert _tesla().chase_accel_cap(FakeLead(d_rel=50.0, v_lead_k=31.0, a_lead_k=1.0), 30.0) == pv._CHASE_MAX_ACCEL
  assert _tesla().chase_accel_cap(FakeLead(d_rel=50.0, v_lead_k=30.0, a_lead_k=0.0), 30.0) == pv._CHASE_CLOSE_ACCEL
  # catchup-se: further back the cap opens up (1.8 -> 2.5 s: 0.2 -> 0.6), beyond 2.5 s no cap
  assert 0.4 < _tesla().chase_accel_cap(FakeLead(d_rel=70.0, v_lead_k=30.0, a_lead_k=0.0), 30.0) < 0.6
  assert _tesla().chase_accel_cap(FakeLead(d_rel=80.0, v_lead_k=30.0, a_lead_k=0.0), 30.0) is None


def test_chase_no_gas_while_lead_slows_with_hysteresis():
  veh = _tesla()
  assert veh.chase_accel_cap(FakeLead(d_rel=50.0, v_lead_k=31.0, a_lead_k=-0.5), 30.0) == 0.0   # not closing: no gas
  assert veh.chase_accel_cap(FakeLead(d_rel=50.0, v_lead_k=31.0, a_lead_k=-0.2), 30.0) == 0.0   # still held
  assert veh.chase_accel_cap(FakeLead(d_rel=50.0, v_lead_k=31.0, a_lead_k=0.0), 30.0) == pv._CHASE_MAX_ACCEL
  assert veh.chase_accel_cap(FakeLead(d_rel=80.0, v_lead_k=28.0, a_lead_k=0.0), 30.0) < 0.0      # slower lead: ease off


def test_chase_leaves_low_speed_launch_alone():
  assert _tesla().chase_accel_cap(FakeLead(d_rel=8.0, v_lead_k=3.0, a_lead_k=1.0), 2.0) is None


def test_chase_no_gas_early_when_closing_fast():
  v, vl = 138 / 3.6, 110 / 3.6
  out = _tesla().chase_accel_cap(FakeLead(d_rel=170.0, v_lead_k=vl), v)            # beyond 3.5 s, ease off early
  assert -0.5 < out < 0.0
  assert _tesla().chase_accel_cap(FakeLead(d_rel=170.0, v_lead_k=v), v) is None      # same speed: out of range


# --- softapproach-se --------------------------------------------------------------------------------
def test_soft_floor_on_a_long_approach():
  # 136 km/h onto a car at 120 km/h, 110 m ahead, Xtra 1.0 s: needs ~0.15 m/s^2 -> floor ~ -0.73
  out = _tesla().soft_approach_floor(FakeLead(d_rel=110.0, v_lead_k=120 / 3.6, a_lead_k=-1.2), 136 / 3.6, 1.0)
  assert -0.9 < out < -0.6


def test_soft_floor_off_when_close_braking_or_not_closing():
  veh = _tesla()
  assert veh.soft_approach_floor(FakeLead(d_rel=34.0, v_lead_k=30.0), 32.0, 1.0) is None          # no room
  assert veh.soft_approach_floor(FakeLead(d_rel=110.0, v_lead_k=30.0, a_lead_k=-3.0), 37.0, 1.0) is None  # lead brakes hard
  assert veh.soft_approach_floor(FakeLead(d_rel=110.0, v_lead_k=38.0), 37.0, 1.0) is None          # not closing
  assert veh.soft_approach_floor(None, 37.0, 1.0) is None


def test_soft_floor_relaxes_as_need_grows():
  veh = _tesla()
  far = veh.soft_approach_floor(FakeLead(d_rel=110.0, v_lead_k=30.0), 38.0, 1.0)
  near = veh.soft_approach_floor(FakeLead(d_rel=60.0, v_lead_k=30.0), 38.0, 1.0)
  assert near < far                                                                               # more braking allowed


# --- lcsmooth-se / lcroll-se -------------------------------------------------------------------------
def test_lane_change_lateral_caps_and_resets():
  lat, v = pv.LaneChangeLateral(), 33.0
  k = 0.0
  for _ in range(500):                                   # model asks for 3 m/s^2 sideways
    k = lat.update(True, v, 3.0 / v ** 2, k, 0.01, road=0.0)
  assert abs(k * v ** 2 - 0.9) < 1e-6
  k1 = lat.update(True, v, 0.0, k, 0.01, road=0.0)        # jerk limit: one 10 ms step
  assert abs((k - k1) * v ** 2 - 0.015) < 1e-6
  assert lat.update(False, v, 0.5, 0.0, 0.01) == 0.5 and lat.ref is None


@pytest.mark.parametrize("seen", [True, False])
def test_a_bend_in_the_road_is_followed_during_a_lane_change(seen):
  lat, v, k = pv.LaneChangeLateral(), 30.0, 2.0 / 900.0
  for i in range(300):                                    # the road swings from +2 to -2 m/s^2 within a second
    road = max(2.0 - 0.04 * i, -2.0) / v ** 2
    k = lat.update(True, v, road, k, 0.01, road=road if seen else None)
    if i == 200:
      assert k * v ** 2 < (-1.8 if seen else -1.0)
  assert k * v ** 2 < -1.8


def test_lane_curvature_from_the_lines():
  x = [i * 2.0 for i in range(33)]
  right = [types.SimpleNamespace(x=x, y=[o + 0.5 * q * q / 500.0 for q in x]) for o in (-5.4, -1.8, 1.8, 5.4)]
  assert abs(pv.lane_curvature(right, [0.9] * 4, 30.0) - 1 / 500.0) < 1e-6
  assert pv.lane_curvature(right, [0.9, 0.2, 0.2, 0.9], 30.0) is None
  assert pv.lane_curvature(None, None, 30.0) is None


def test_no_short_gap_is_accepted_behind_a_braking_lead():
  veh, v = _tesla(), 30.0
  lead = FakeLead(d_rel=24.0)
  t0 = veh.lane_change_t_follow(True, lead, v, 1.25, dt=0.05)
  assert t0 < 0.7
  t1 = t0
  for _ in range(40):
    t1 = veh.lane_change_t_follow(True, FakeLead(d_rel=20.0), v, 1.25, dt=0.05, a_lead=-3.0)
  assert t1 > t0 + 0.25
  veh.lane_change_t_reset()
  assert veh.lane_change_t_follow(False, lead, v, 1.25, dt=0.05) is None
  assert pv.PnwVehicle.stop_shift(True, 30.0) == 0.0


def test_lane_change_roll_floor():
  veh, v = _tesla(), 30.0
  lead = FakeLead(d_rel=26.0, v_lead_k=28.0)              # 0.87 s gap, 7 km/h slower
  assert veh.lane_change_roll_floor(lead, v) is None      # outside the window
  veh.lane_change_t_follow(True, lead, v, 1.0, 0.05)
  f = veh.lane_change_roll_floor(lead, v)
  assert f is not None and -1.0 < f <= -pv._LCR_BASE
  assert veh.lane_change_roll_floor(FakeLead(d_rel=26.0, v_lead_k=28.0, a_lead_k=-2.5), v) is None
  assert veh.lane_change_roll_floor(FakeLead(d_rel=15.0, v_lead_k=28.0), v) is None


# --- matchfloor-se -----------------------------------------------------------------------------------
def test_match_floor_stops_at_lead_speed():
  veh, v = _tesla(), 33.0
  f = veh.match_speed_floor(FakeLead(d_rel=6.0 + 0.85 * v, v_lead_k=v), v)
  assert abs(f + pv._MF_BASE) < 1e-9                       # same speed: only -0.1 allowed
  f2 = veh.match_speed_floor(FakeLead(d_rel=6.0 + 0.85 * v, v_lead_k=v - 2.0), v)
  assert abs(f2 + (pv._MF_BASE + 1.0)) < 1e-9               # 2 m/s faster: shed it in 2 s


def test_match_floor_fades_out():
  veh, v = _tesla(), 33.0
  assert veh.match_speed_floor(FakeLead(d_rel=6.0 + 0.5 * v, v_lead_k=v), v) is None       # too close
  assert veh.match_speed_floor(FakeLead(d_rel=6.0 + 0.85 * v, v_lead_k=v, a_lead_k=-1.5), v) is None
  assert veh.match_speed_floor(FakeLead(d_rel=6.0 + 0.85 * v, v_lead_k=v + 1.0), v) == 0.0   # already slower
  mid = veh.match_speed_floor(FakeLead(d_rel=6.0 + 0.625 * v, v_lead_k=v), v)
  assert -3.2 < mid < -1.5                                    # halfway: half of the 3 m/s^2 release


# citychase-se (2026-12-22 city drive) -------------------------------------------------------------
def test_citychase_matches_accelerating_lead_in_town():
  v = 12.5                                                                            # 45 km/h
  out = _tesla().chase_accel_cap(FakeLead(d_rel=14.0, v_lead_k=14.0, a_lead_k=1.2), v, 1.0)
  assert abs(out - 1.5) < 1e-6
  out = _tesla().chase_accel_cap(FakeLead(d_rel=14.0, v_lead_k=14.0, a_lead_k=0.0), v, 1.0)
  assert out == pv._CHASE_MAX_ACCEL


def test_citychase_highway_unchanged():
  out = _tesla().chase_accel_cap(FakeLead(d_rel=50.0, v_lead_k=31.0, a_lead_k=1.2), 30.0, 1.0)
  assert out == pv._CHASE_MAX_ACCEL


def test_citychase_slowing_hold_released_when_lead_faster_in_town():
  veh = _tesla()
  v = 5.4
  assert veh.chase_accel_cap(FakeLead(d_rel=17.0, v_lead_k=5.5, a_lead_k=-0.9), v, 1.0) <= 0.0
  out = veh.chase_accel_cap(FakeLead(d_rel=17.5, v_lead_k=6.2, a_lead_k=-0.2), v, 1.0)   # lead faster, aL still < -0.1
  assert out is None or out > 0.0


def test_citychase_town_gap_band_uses_t_follow():
  v = 13.9                                                                            # 50 km/h, Xtra t_follow 1.0
  out = _tesla().chase_accel_cap(FakeLead(d_rel=25.0, v_lead_k=13.9, a_lead_k=0.0), v, 1.0)   # 1.8 s: was 0.2
  assert out > 0.4
  assert _tesla().chase_accel_cap(FakeLead(d_rel=30.0, v_lead_k=13.9, a_lead_k=0.0), v, 1.0) is None  # 2.2 s: free
  out = _tesla().chase_accel_cap(FakeLead(d_rel=18.0, v_lead_k=13.9, a_lead_k=0.0), v, 1.0)   # 1.3 s: close cap
  assert out == pv._CHASE_CLOSE_ACCEL


# --- queuesoft-se ---------------------------------------------------------------------------------------------------
class _QL:
  def __init__(self, d, vl, al):
    self.status, self.dRel, self.vLeadK, self.aLeadK = True, d, vl, al


def _qs(v, d, vl, al):
  return PnwVehicle(FakeCP("TESLA_MODEL_S_HW3", "tesla", op_long=True)).queue_soft_floor(_QL(d, vl, al), v)


def test_queuesoft_bookmarks_softer_than_logged():
  # (v, d, vL, aL, logged MPC accel) from the 2026-12-22 A7 queue bookmarks
  for v, d, vl, al, logged in ((14.7, 20.9, 12.8, -1.4, -2.00), (11.7, 14.4, 8.9, -2.0, -2.50), (9.4, 19.0, 5.0, -2.7, -3.01)):
    f = _qs(v, d, vl, al)
    print(v, d, vl, al, f)
    assert f is not None and f > logged + 0.1


def test_queuesoft_keeps_a_gap_and_steps_aside_when_tight():
  v = PnwVehicle(FakeCP("TESLA_MODEL_S_HW3", "tesla", op_long=True))
  f = v.queue_soft_floor(_QL(19.0, 5.0, -2.7), 9.4)
  assert f > -2.5 and v._queue_min_gap(9.4, 19.0, 5.0, -2.7, -(f + 0.05)) >= 0.0     # the floor's own decel keeps >= 3.5 m
  assert _qs(10.0, 6.0, 2.0, -3.0) is None                            # too tight for 3 m/s^2: MPC unlimited
  assert -3.1 < _qs(25.0, 30.0, 20.0, -2.0) < -2.0                    # flow-se: highway too (we are 18 km/h faster)
  assert _qs(10.0, 30.0, 12.0, 0.5) > -0.3                            # lead faster: nothing to brake for


# --- flow-se ----------------------------------------------------------------------------------------------------------
def test_flow_highway_buffer_but_emergency_room():
  # 113 km/h, 46 m behind a lead easing at -1.1 (14:44:55 bookmark area): coast/regen, not -1.3 like the MPC did
  f = _qs(31.4, 46.0, 28.9, -1.1)
  assert f is not None and -1.0 < f < -0.3
  v = PnwVehicle(FakeCP("TESLA_MODEL_S_HW3", "tesla", op_long=True))
  # the closest gap the floor accepts at 100+ km/h is 2 m + 0.6 s: room to match a lead's emergency stop
  assert v._queue_min_gap(30.0, 2.0 + 0.6 * 30.0 + 0.01, 30.0, 0.0, 0.0) >= 0.0
  assert v._queue_min_gap(30.0, 2.0 + 0.6 * 30.0 - 0.5, 30.0, 0.0, 0.0) < 0.0
  # 82 km/h onto a lead braking -3.7 with 23 m (the real FCW 14:24:46): needs > 3 m/s^2 -> MPC brakes freely
  assert _qs(22.8, 23.0, 19.4, -3.7) is None


def test_flow_xtra_gap_and_stop_shift():
  assert pv._XTRA_T_FOLLOW == 1.5
  assert PnwVehicle.stop_shift(True) == 3.0 and PnwVehicle.stop_shift(False) == 0.0


# --- sideradar-se -----------------------------------------------------------------------------------------------------
def test_sideradar_cut_in_lifts_off_early():
  f = PnwVehicle.side_radar_cap
  now = 100.0
  # 110 km/h, a 90 km/h car 30 m ahead drifting in, no lead: lift off, but never more than -1.0
  c = f({"t": now, "cut": [30.0, 25.0], "lc": None}, 30.6, None, now)
  assert c is not None and -1.0 <= c <= -0.15
  # same speed: just roll (-0.15)
  assert f({"t": now, "cut": [30.0, 30.6], "lc": None}, 30.6, None, now) == -0.15
  # clearly faster car or the lead is closer anyway: nothing
  assert f({"t": now, "cut": [30.0, 33.0], "lc": None}, 30.6, None, now) is None
  assert f({"t": now, "cut": [30.0, 25.0], "lc": None}, 30.6, 15.0, now) is None
  # stale / slow: nothing
  assert f({"t": now - 1.0, "cut": [30.0, 25.0], "lc": None}, 30.6, None, now) is None
  assert f({"t": now, "cut": [10.0, 3.0], "lc": None}, 5.0, None, now) is None


def test_sideradar_lane_change_matches_the_target_lane():
  f = PnwVehicle.side_radar_cap
  now = 100.0
  c = f({"t": now, "cut": None, "lc": [40.0, 22.0, 2]}, 30.0, None, now)   # in the new lane: 108 -> 79 km/h, 40 m
  assert c is not None and -1.0 <= c < -0.3
  # driver: 120 km/h -> right lane with a 90 km/h truck 50 m ahead: no braking in the old lane
  assert f({"t": now, "cut": None, "lc": [50.0, 25.0, 0]}, 33.3, None, now) == 0.0    # blinker: no gas only
  assert f({"t": now, "cut": None, "lc": [50.0, 25.0, 1]}, 33.3, None, now) == -0.3   # moving over: lift-off
  assert f({"t": now, "cut": None, "lc": [50.0, 25.0, 2]}, 33.3, None, now) < -0.3    # in the new lane: match
  assert f({"t": now, "cut": None, "lc": [40.0, 33.0]}, 30.0, None, now) is None   # faster lane: free
  assert f({"t": now, "cut": None, "lc": [60.0, 29.0]}, 30.0, None, now) == 0.0     # a bit slower, far: no gas


def test_cutin2_risk_means_no_gas():
  assert PnwVehicle.side_radar_cap({"t": 1.0, "cut": None, "lc": None, "risk": [30.0, 30.0]}, 35.0, None, 1.0) == 0.0


def test_lcboost_gas_before_moving_out_left():
  f = PnwVehicle.side_radar_boost
  now = 5.0
  far = FakeLead(d_rel=60.0, v_lead_k=27.0, a_lead_k=0.0)                       # own-lane truck 60 m, 97 km/h
  a = f({"t": now, "dir": "left", "lcc": 0}, 27.0, 36.0, far, now)              # empty left lane, set 130
  assert a is not None and 0.2 <= a <= 0.6
  assert 0.2 <= f({"t": now, "dir": "left", "lc": [50.0, 33.0, 0]}, 27.0, 36.0, None, now) <= 0.6   # faster car
  assert f({"t": now, "dir": "left", "lc": [50.0, 26.0, 0]}, 27.0, 36.0, None, now) is None          # slower car
  assert f({"t": now, "dir": "right", "lcc": 0}, 27.0, 36.0, None, now) is None                       # right: never
  assert f({"t": now, "dir": "left", "lcc": 2}, 27.0, 36.0, None, now) is None                        # already over
  # A7 15:23:28: 114 km/h, own lead 30 m at 110, left car 24 m at 134 -> gas now (was blocked)
  a7 = FakeLead(d_rel=30.0, v_lead_k=30.6, a_lead_k=0.0)
  assert f({"t": now, "dir": "left", "lc": [23.8, 37.1, 0]}, 31.7, 38.9, a7, now) >= 0.5
  close = FakeLead(d_rel=18.0, v_lead_k=26.0, a_lead_k=0.0)                     # 0.55 s behind: no gas
  assert f({"t": now, "dir": "left", "lcc": 0}, 27.0, 36.0, close, now) is None
  braking = FakeLead(d_rel=60.0, v_lead_k=27.0, a_lead_k=-1.0)
  assert f({"t": now, "dir": "left", "lcc": 0}, 27.0, 36.0, braking, now) is None
  assert f({"t": now, "dir": "left", "lcc": 0}, 35.8, 36.0, None, now) is None   # at set speed already


def test_gaphi_closer_at_motorway_speed():
  veh = _tesla()
  t = lambda kmh: veh.aggressive_t_follow(AGGRESSIVE, lead=None, v_ego=kmh / 3.6, baseline=BASE, dt=DT, xtra=True)
  assert t(80) == 1.5 and abs(t(95) - 1.4) < 1e-6 and t(115) == 1.3
  # bookmark 15:25:28: 115 km/h -> 3 + 1.3 * 32 = 44.5 m instead of 49 m (one car length)
  assert 43.0 < 3.0 + t(115) * 115 / 3.6 < 46.0


def test_gaprestore_reopens_a_cut_short_gap():
  veh = _tesla()
  lead = FakeLead(d_rel=22.6, v_lead_k=33.3, a_lead_k=0.0)        # A7 15:23:47: 120 km/h at 22.6 m (0.7 s)
  assert veh.queue_soft_floor(lead, 33.6) > -0.2                    # old: hold -0.1
  assert veh.queue_soft_floor(lead, 33.6, 1.3) <= -0.35             # now: may brake gently to reopen it
  ok = FakeLead(d_rel=40.0, v_lead_k=33.3, a_lead_k=0.0)            # 0.75 of 46 m or more: unchanged
  assert veh.queue_soft_floor(ok, 33.6, 1.3) == veh.queue_soft_floor(ok, 33.6)


def test_cutbehind_counts_a_slower_car_moving_in_beside_the_lead():
  f = PnwVehicle.side_radar_cap
  now = 50.0
  info = {"t": now, "cut": [48.2, 31.14, 1], "lc": None}                 # A7 15:35:02
  assert f(info, 34.32, 46.2, now) is None                               # old: skipped (lead 46.2 m)
  c = f(info, 34.32, 46.2, now, 32.8)                                    # lead at 118 km/h, cut car 112
  assert c is not None and c <= -0.3
  assert f(info, 34.32, 46.2, now, 30.0) is None                         # cut car faster than the lead: no
