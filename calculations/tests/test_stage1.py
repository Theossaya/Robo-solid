"""Stage 1 calculation tests.

Physics tests use a synthetic parameter set with round numbers (g = 10, 30 deg slope)
so every expected value can be checked by hand. Design tests use config/robot_params.yaml.
"""
import copy
import math

import pytest

from calculations import architecture, battery, drivetrain, mass, stability
from calculations.params import load


@pytest.fixture
def hand():
    """Round-number parameters for hand checks."""
    p = copy.deepcopy(load())
    p["environment"]["gravity"]["value"] = 10.0
    p["environment"]["rolling_resistance_coeff"]["value"] = 0.03
    p["environment"]["lateral_friction_coeff"]["value"] = 0.5
    p["requirements"]["slope"]["value"] = 30.0
    p["requirements"]["max_acceleration"]["value"] = 0.5
    p["requirements"]["slope_start_acceleration"]["value"] = 0.5
    p["drivetrain"]["rotational_inertia_factor"] = 1.0
    p["geometry"].update(wheelbase=0.4, track_width=0.5)
    return p


@pytest.fixture
def design():
    return load()


# ---------------------------------------------------------------- physics (hand-checked)
def test_load_cases_hand(hand):
    c = drivetrain.load_cases(hand, m=40.0)
    # W = 400 N. Flat: 40*0.5 + 0.03*400 = 32 N total -> 8 N/wheel
    assert c["flat_accel"]["F_wheel"] == pytest.approx(8.0)
    # Slope 30 deg: 400*0.5 + 0.03*400*cos30 = 210.392 N -> 52.598 N/wheel
    assert c["slope_steady"]["F_wheel"] == pytest.approx(210.3923 / 4, rel=1e-5)
    # Slope start adds 40*0.5 = 20 N total -> +5 N/wheel
    assert c["slope_start"]["F_wheel"] == pytest.approx(210.3923 / 4 + 5.0, rel=1e-5)
    # Turn: M = 0.5*400*0.4/2 = 40 N*m; F_side = 40/0.5 + 0.03*400/2 = 86 N -> 43 N/wheel
    assert c["point_turn"]["turn_moment"] == pytest.approx(40.0)
    assert c["point_turn"]["F_wheel"] == pytest.approx(43.0)


def test_step_climb_limit_hand():
    # cos(2*atan(mu)) = (1-mu^2)/(1+mu^2)  ->  h/r = 2*mu^2/(1+mu^2) = 0.98/1.49 = 0.65772 for mu = 0.7
    assert drivetrain.step_climb_limit(0.7) == pytest.approx(0.98 / 1.49)
    # mu = 1: beta = 90 deg -> h/r = 1 (step equal to wheel radius)
    assert drivetrain.step_climb_limit(1.0) == pytest.approx(1.0)
    # More friction -> higher steps
    assert drivetrain.step_climb_limit(0.6) < drivetrain.step_climb_limit(0.7)


def test_tip_angles_hand(hand):
    t = stability.tip_analysis(hand, h=0.25)
    assert t["longitudinal"]["static_tip_angle_deg"] == pytest.approx(math.degrees(math.atan(0.2 / 0.25)))
    assert t["lateral"]["static_tip_angle_deg"] == pytest.approx(45.0)
    assert t["lateral"]["margin_on_design_slope_deg"] == pytest.approx(15.0)


def test_mass_breakdown_sums(design):
    items = mass.breakdown(design)
    assert mass.total(design) == pytest.approx(sum(items.values()))
    assert mass.check_payload_allocation(design)


def test_battery_formula(design):
    b = battery.budget(design, mass.total(design))
    expected = b["mission_energy_Wh"] / 0.75 / 0.90 / 0.85
    assert b["required_nominal_Wh"] == pytest.approx(expected)


def test_turning_dominates_wheel_force(design):
    """Skid-steer point turn, not the slope, is the torque-sizing case (key finding of Stage 1)."""
    c = drivetrain.load_cases(design, mass.total(design))
    assert c["point_turn"]["F_wheel"] > c["slope_start"]["F_wheel"] > c["slope_steady"]["F_wheel"]


# ---------------------------------------------------------------- selected design meets requirements
def test_design_motor(design):
    assert drivetrain.motor_checks(design, mass.total(design))["all_ok"]


def test_design_traction(design):
    t = drivetrain.traction_checks(design, mass.total(design))
    assert t["point_turn_ok"] and t["slope_start_ok"] and t["skid_steer_ratio_ok"]


def test_design_wheel_is_recommended(design):
    rec = [r for r in drivetrain.compare_wheels(design) if r["recommended"]]
    assert rec and rec[0]["diameter_m"] == pytest.approx(design["geometry"]["wheel_diameter"])


def test_design_battery(design):
    c = battery.check_selected(design)
    assert c["energy_ok"] and c["continuous_current_ok"] and c["transient_current_ok"]
    # Transient: 4 x (0.32 N*m * 314.16 rad/s = 100.5 W) / (0.85*0.95) + hotel, at 25.6 V
    expected_W = 4 * 0.32 * 3000 * 2 * math.pi / 60 / (0.85 * 0.95) + sum(design["power"]["hotel_loads"].values())
    assert c["transient_all_motors_rated_W"] == pytest.approx(expected_W)


def test_design_battery_matches_sizing(design):
    s = battery.size(design)
    assert s["recommended_standard_Ah"] == design["battery"]["capacity_ah"]


def test_design_stability(design):
    assert stability.tip_analysis(design)["all_ok"]


def test_design_envelope(design):
    g, r = design["geometry"], design["requirements"]
    width = g["track_width"] + g["wheel_width"]
    length = g["wheelbase"] + g["wheel_diameter"] + 2 * g["bumper_length"]
    assert width <= r["max_width"]["value"]
    assert length <= r["max_length"]["value"]
    assert g["ground_clearance"] >= r["min_ground_clearance"]["value"]
    side_gap = (g["track_width"] - g["wheel_width"] - g["chassis_width"]) / 2
    assert side_gap >= 0.015 - 1e-9   # running clearance between wheel and body, each side
    assert g["chassis_length"] <= length


def test_design_camera_height(design):
    assert stability.camera_height_check(design)["ok"]


def test_stability_with_cad_cg():
    """Stage 4 gate: rollover margins positive with the CAD CG, empty and fully loaded."""
    from calculations import stability_cad
    p = load()
    cs, _ = stability_cad.cases(p)
    for name, (m, cg) in cs.items():
        q = copy.deepcopy(p)
        q["cg_estimate"]["longitudinal_offset"] = cg["x"]
        q["cg_estimate"]["lateral_offset"] = cg["y"]
        assert stability.tip_analysis(q, h=cg["z"])["all_ok"], name


def test_architecture_weights():
    rows = architecture.evaluate()
    assert len(rows) == 3
