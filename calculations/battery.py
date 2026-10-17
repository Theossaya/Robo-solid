"""Power budget and battery sizing.

Drive power per duty phase (electrical, at the battery):
    P = P_wheels / (eta_gearbox * eta_motor * eta_controller) * power_design_margin
Required nominal pack energy:
    E_nom = E_mission / (1 - reserve) / usable_fraction / end_of_life_capacity
Battery mass and robot mass are coupled, so sizing iterates to a fixed point.
"""
from calculations import drivetrain, mass
from calculations.params import val

STANDARD_CAPACITIES_AH = (6, 8, 10, 12, 15, 20, 24, 30)


def drive_efficiency(p: dict) -> float:
    d = p["drivetrain"]
    return d["gearbox_efficiency"] * d["motor_efficiency"] * d["controller_efficiency"]


def drive_power_by_phase(p: dict, m: float) -> dict:
    env, d = p["environment"], p["drivetrain"]
    g, crr = val(env, "gravity"), val(env, "rolling_resistance_coeff")
    W = m * g
    n = d["driven_wheels"]
    cases = drivetrain.load_cases(p, m)
    k = d["power_design_margin"] / drive_efficiency(p)
    prof = p["power"]["duty_profile"]
    wheel_power = {
        "stationary_inspection": 0.0,
        "cruise_inspection_speed": crr * W * prof["cruise_inspection_speed"]["speed"],
        "cruise_max_speed": crr * W * prof["cruise_max_speed"]["speed"],
        "slope_climb": cases["slope_steady"]["F_wheel"] * n * prof["slope_climb"]["speed"],
        "point_turn": cases["point_turn"]["F_wheel"] * n * cases["point_turn"]["speed"],
    }
    return {ph: {"fraction": prof[ph]["fraction"], "P_wheels_W": pw, "P_elec_W": pw * k}
            for ph, pw in wheel_power.items()}


def budget(p: dict, m: float) -> dict:
    phases = drive_power_by_phase(p, m)
    frac = sum(ph["fraction"] for ph in phases.values())
    if abs(frac - 1.0) > 1e-6:
        raise ValueError(f"duty_profile fractions sum to {frac}, expected 1.0")
    hotel = sum(p["power"]["hotel_loads"].values())
    drive_avg = sum(ph["fraction"] * ph["P_elec_W"] for ph in phases.values())
    hours = val(p["requirements"], "runtime")
    e_mission = (hotel + drive_avg) * hours
    b = p["battery"]
    e_required = (e_mission / (1 - val(p["requirements"], "energy_reserve_fraction"))
                  / b["usable_fraction"] / b["end_of_life_capacity"])
    peak = hotel + max(ph["P_elec_W"] for ph in phases.values())
    return {"phases": phases, "hotel_W": hotel, "drive_avg_W": drive_avg,
            "total_avg_W": hotel + drive_avg, "mission_energy_Wh": e_mission,
            "required_nominal_Wh": e_required, "peak_mission_power_W": peak}


def size(p: dict, tol: float = 1e-4, max_iter: int = 50) -> dict:
    """Iterate battery energy <-> robot mass to convergence; pick the smallest standard pack."""
    b = p["battery"]
    batt_kg = mass.battery_mass(p)
    for i in range(max_iter):
        m = mass.total(p, batt_kg)
        e_req = budget(p, m)["required_nominal_Wh"]
        new_kg = e_req / b["pack_specific_energy"]
        if abs(new_kg - batt_kg) < tol:
            break
        batt_kg = new_kg
    ah_req = e_req / b["nominal_voltage"]
    ah_std = next((c for c in STANDARD_CAPACITIES_AH if c >= ah_req), None)
    return {"iterations": i + 1, "converged_robot_mass_kg": m, "required_nominal_Wh": e_req,
            "required_capacity_Ah": ah_req, "recommended_standard_Ah": ah_std}


def check_selected(p: dict) -> dict:
    """Check the pack in robot_params.yaml against the mission at the resulting robot mass."""
    b = p["battery"]
    m = mass.total(p)
    bud = budget(p, m)
    e_pack = b["nominal_voltage"] * b["capacity_ah"]
    end_soc = 1 - bud["mission_energy_Wh"] / (e_pack * b["usable_fraction"] * b["end_of_life_capacity"])
    # Worst transient: all motors at rated mechanical power at once (stall/turn/climb saturation) + hotel.
    d = p["drivetrain"]
    mot = d["motor"]
    motor_rated_W = mot["rated_torque"] * mot["rated_speed_rpm"] * 2 * 3.141592653589793 / 60
    transient_W = (d["driven_wheels"] * motor_rated_W / (d["motor_efficiency"] * d["controller_efficiency"])
                   + bud["hotel_W"])
    phase_A = bud["peak_mission_power_W"] / b["nominal_voltage"]
    transient_A = transient_W / b["nominal_voltage"]
    return {"robot_mass_kg": m, "pack_Wh": e_pack, "pack_mass_kg": mass.battery_mass(p),
            "budget": bud,
            "usable_energy_left_at_mission_end_aged": end_soc,
            "runtime_new_pack_h": e_pack * b["usable_fraction"] / bud["total_avg_W"],
            "max_phase_avg_current_A": phase_A,
            "max_phase_avg_C": phase_A / b["capacity_ah"],
            "transient_all_motors_rated_W": transient_W,
            "transient_current_A": transient_A,
            "transient_C": transient_A / b["capacity_ah"],
            "energy_ok": e_pack >= bud["required_nominal_Wh"],
            "continuous_current_ok": phase_A / b["capacity_ah"] <= b["max_continuous_c"],
            "transient_current_ok": transient_A / b["capacity_ah"] <= b["max_peak_c"],
            "ok": (e_pack >= bud["required_nominal_Wh"]
                   and phase_A / b["capacity_ah"] <= b["max_continuous_c"]
                   and transient_A / b["capacity_ah"] <= b["max_peak_c"])}
