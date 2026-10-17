"""Static and braking stability of the rover from the CG estimate (later: CAD mass properties).

Support polygon = wheel contact points (+-L/2, +-B/2). On a slope theta, with CG height h and
horizontal CG offset e towards the downhill edge, the tip-over margin is the angle between the
gravity vector and the line from the downhill contact edge to the CG:
    tip_angle = atan((half_base - e) / h);  margin = tip_angle - theta
Braking downhill adds an inertial term: tipping occurs when
    (g*sin(theta) + a) * h > g*cos(theta) * (half_base - e)
"""
import math

from calculations import mass
from calculations.params import val


def reference_heights(p: dict) -> dict:
    geo = p["geometry"]
    bottom = geo["ground_clearance"]
    deck = bottom + geo["chassis_height"]
    pan = deck + geo["mast_height_above_deck"]
    return {
        "axle": geo["wheel_diameter"] / 2,
        "chassis_bottom": bottom,
        "chassis_mid": bottom + geo["chassis_height"] / 2,
        "deck": deck,
        "pan_axis": pan,
        "camera_axis": pan + geo["tilt_axis_above_pan"],
    }


def cg_height(p: dict, masses: dict | None = None) -> float:
    masses = masses or mass.breakdown(p)
    refs = reference_heights(p)
    heights = {k: refs[ref] + off for k, (ref, off) in p["cg_estimate"]["heights"].items()}
    missing = set(masses) - set(heights)
    if missing:
        raise KeyError(f"No CG height for mass items: {sorted(missing)}")
    return sum(m * heights[k] for k, m in masses.items()) / sum(masses.values())


def tip_analysis(p: dict, h: float | None = None) -> dict:
    geo, env = p["geometry"], p["environment"]
    g = val(env, "gravity")
    theta = math.radians(val(p["requirements"], "slope"))
    a_brake = p["stability"]["max_braking_deceleration"]
    h = cg_height(p) if h is None else h
    ex = abs(p["cg_estimate"]["longitudinal_offset"])
    ey = abs(p["cg_estimate"]["lateral_offset"])
    half = {"longitudinal": geo["wheelbase"] / 2 - ex, "lateral": geo["track_width"] / 2 - ey}
    out = {"cg_height_m": h}
    for axis, d in half.items():
        tip = math.degrees(math.atan(d / h))
        out[axis] = {"half_base_m": d, "static_tip_angle_deg": tip,
                     "margin_on_design_slope_deg": tip - math.degrees(theta)}
    # Braking while driving downhill on the design slope (longitudinal only).
    d = half["longitudinal"]
    overturn = (g * math.sin(theta) + a_brake) * h
    restore = g * math.cos(theta) * d
    out["braking_downhill"] = {"decel_mps2": a_brake, "overturning_ratio": overturn / restore,
                               "ok": overturn < restore,
                               "max_decel_before_tip_mps2": g * math.cos(theta) * d / h - g * math.sin(theta)}
    # Sliding happens before tipping if mu < half_base/h (good: robot slides instead of rolling).
    mu = val(env, "longitudinal_friction_coeff")
    out["slides_before_tipping"] = mu < min(half.values()) / h
    out["all_ok"] = (out["longitudinal"]["margin_on_design_slope_deg"] > 0
                     and out["lateral"]["margin_on_design_slope_deg"] > 0
                     and out["braking_downhill"]["ok"])
    return out


def camera_height_check(p: dict) -> dict:
    h = reference_heights(p)["camera_axis"]
    target = val(p["requirements"], "camera_axis_height")
    return {"camera_axis_m": h, "target_m": target, "ok": abs(h - target) <= 0.02}
