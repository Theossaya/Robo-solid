"""Drivetrain sizing for a 4-wheel skid-steer rover.

Load cases (per side / per wheel, quasi-static):
  flat_accel   F = k*m*a + Crr*m*g
  slope_steady F = m*g*sin(t) + Crr*m*g*cos(t)
  slope_start  slope_steady + k*m*a_start
  point_turn   skid-steer lateral friction moment M = mu_lat*W*L/2 must be
               overcome by opposite side forces: F_side = M/B + Crr*W/2
Continuous cases are checked against motor rated torque, intermittent ones against peak torque.
"""
import math

from calculations import mass
from calculations.params import val

RPM = 2 * math.pi / 60


def load_cases(p: dict, m: float, wheelbase: float | None = None, track: float | None = None) -> dict:
    """Required tractive force per wheel [N] for each load case, plus case metadata."""
    env, req, d, geo = p["environment"], p["requirements"], p["drivetrain"], p["geometry"]
    g = val(env, "gravity")
    crr = val(env, "rolling_resistance_coeff")
    mu_lat = val(env, "lateral_friction_coeff")
    k = d["rotational_inertia_factor"]
    n = d["driven_wheels"]
    L = geo["wheelbase"] if wheelbase is None else wheelbase
    B = geo["track_width"] if track is None else track
    t = math.radians(val(req, "slope"))
    W = m * g

    slope_steady = W * math.sin(t) + crr * W * math.cos(t)
    turn_moment = mu_lat * W * L / 2
    side_force_turn = turn_moment / B + crr * W / 2
    return {
        "flat_accel":   {"F_wheel": (k * m * val(req, "max_acceleration") + crr * W) / n,
                         "duty": "intermittent", "speed": val(req, "max_speed")},
        "slope_steady": {"F_wheel": slope_steady / n,
                         "duty": "continuous", "speed": val(req, "inspection_speed")},
        "slope_start":  {"F_wheel": (slope_steady + k * m * val(req, "slope_start_acceleration")) / n,
                         "duty": "intermittent", "speed": 0.0},
        "point_turn":   {"F_wheel": side_force_turn / (n / 2),
                         "duty": "intermittent+sustained", "turn_moment": turn_moment,
                         "speed": p["power"]["duty_profile"]["point_turn"]["yaw_rate"] * B / 2},
    }


def traction_checks(p: dict, m: float) -> dict:
    env, geo = p["environment"], p["geometry"]
    g = val(env, "gravity")
    mu = val(env, "longitudinal_friction_coeff")
    mu_lat = val(env, "lateral_friction_coeff")
    t = math.radians(val(p["requirements"], "slope"))
    n = p["drivetrain"]["driven_wheels"]
    cases = load_cases(p, m)
    avail_flat = mu * m * g / n
    avail_slope = mu * m * g * math.cos(t) / n
    return {
        "available_per_wheel_flat_N": avail_flat,
        "available_per_wheel_slope_N": avail_slope,
        "point_turn_ok": cases["point_turn"]["F_wheel"] <= avail_flat,
        "slope_start_ok": cases["slope_start"]["F_wheel"] <= avail_slope,
        "skid_steer_ratio_L_over_B": geo["wheelbase"] / geo["track_width"],
        "skid_steer_ratio_limit": mu / mu_lat,
        "skid_steer_ratio_ok": geo["wheelbase"] / geo["track_width"] <= mu / mu_lat,
    }


def step_climb_limit(mu: float) -> float:
    """Max step height / wheel radius a 4WD robot can climb quasi-statically.

    Front wheel at the step edge (contact angle beta from vertical), pushed by the
    rear axle at mu*N_rear and helped by its own edge friction mu*R_n. With equal
    axle loads, equilibrium gives tan(beta) <= 2*mu/(1-mu^2) = tan(2*atan(mu)),
    and h/r = 1 - cos(beta).
    """
    beta = min(2 * math.atan(mu), math.pi / 2)
    return 1 - math.cos(beta)


def motor_checks(p: dict, m: float) -> dict:
    d, req = p["drivetrain"], p["requirements"]
    r = p["geometry"]["wheel_diameter"] / 2
    G, eta_g = d["gear_ratio"], d["gearbox_efficiency"]
    mot = d["motor"]
    margin = d["torque_design_margin"]
    cases = load_cases(p, m)
    out = {"cases": {}}
    for name, c in cases.items():
        T_wheel = c["F_wheel"] * r
        T_motor = T_wheel / (G * eta_g)
        limit = mot["rated_torque"] if c["duty"] == "continuous" else mot["peak_torque"]
        P_mech = c["F_wheel"] * c["speed"]
        out["cases"][name] = {
            "F_wheel_N": c["F_wheel"], "T_wheel_Nm": T_wheel, "T_motor_Nm": T_motor,
            "T_motor_with_margin_Nm": T_motor * margin, "limit_Nm": limit,
            "ok": T_motor * margin <= limit,
            "P_wheel_mech_W": P_mech,
            "P_motor_elec_W": P_mech / (eta_g * d["motor_efficiency"]) if P_mech else 0.0,
        }
    # Point turns may be repeated back-to-back: unmargined torque must also sit within rated.
    pt = out["cases"]["point_turn"]
    out["point_turn_sustained_ok"] = pt["T_motor_Nm"] <= mot["rated_torque"]
    wheel_rpm_max = val(req, "max_speed") / r / RPM
    out["wheel_rpm_at_max_speed"] = wheel_rpm_max
    out["motor_rpm_at_max_speed"] = wheel_rpm_max * G
    out["top_speed_at_rated_rpm"] = mot["rated_speed_rpm"] * RPM / G * r
    out["speed_ok"] = out["top_speed_at_rated_rpm"] >= val(req, "max_speed")
    out["all_ok"] = (all(c["ok"] for c in out["cases"].values())
                     and out["point_turn_sustained_ok"] and out["speed_ok"])
    return out


def compare_wheels(p: dict, diameters=(0.125, 0.150, 0.175, 0.200), speed_headroom=1.15) -> list[dict]:
    """Compare candidate wheel diameters. Gear ratio is re-chosen per wheel for the same top speed,
    wheel mass scales with D^2 from the reference wheel. Selection rule: smallest wheel that climbs the
    design step with 15 % margin on DAMP floors (mu - 0.1) and fits the length limit."""
    env, req, geo, d = p["environment"], p["requirements"], p["geometry"], p["drivetrain"]
    mu = val(env, "longitudinal_friction_coeff")
    h = val(req, "step_height")
    D_ref, m_wheel_ref = d["wheel_mass_reference"]["diameter"], d["wheel_mass_reference"]["mass"]
    v_top = val(req, "max_speed") * speed_headroom
    rows = []
    for D in diameters:
        r = D / 2
        m_wheel = m_wheel_ref * (D / D_ref) ** 2
        q = {**p, "drivetrain": {**d, "wheel_mass": m_wheel}}
        m = mass.total(q)
        G = d["motor"]["rated_speed_rpm"] * RPM * r / v_top
        F_turn = load_cases(q, m)["point_turn"]["F_wheel"]
        T_motor = F_turn * r / (G * d["gearbox_efficiency"])
        length = geo["wheelbase"] + D + 2 * geo["bumper_length"]
        hr = h / r
        rows.append({
            "diameter_m": D, "wheel_mass_kg": m_wheel, "robot_mass_kg": m, "gear_ratio": G,
            "T_wheel_turn_Nm": F_turn * r, "T_motor_turn_Nm": T_motor,
            "step_h_over_r": hr,
            "step_ok_dry": hr <= 0.85 * step_climb_limit(mu),
            "step_ok_damp": hr <= 0.85 * step_climb_limit(mu - 0.1),
            "overall_length_m": length,
            "length_ok": length <= val(req, "max_length"),
        })
    ok = [row for row in rows if row["step_ok_damp"] and row["length_ok"]]
    rec = min(ok, key=lambda row: row["diameter_m"]) if ok else None
    for row in rows:
        row["recommended"] = row is rec
    return rows
