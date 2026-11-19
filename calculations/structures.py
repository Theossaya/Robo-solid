"""Stage 8 load cases and hand calculations that cross-check the FEA studies (D-108).

Usage:  python -m calculations.structures   -> results/stage8/hand_calcs.json

Masses come from the CAD (cad/exports/mass_properties.json) plus the spare payload; dimensions from robot_params.yaml.
Every value of `fea:` in the YAML is an assumption (kind A); requirements are cited where they enter.

Load cases (all quasi-static; inertia of every mass, vertical and horizontal at the same time):
  LC1  step-down + braking:  n_z g down, horizontal_accel_g forward (inertia of a robot decelerating at the tyre limit)
  LC2  step-down + skid:     n_z g down, lateral_accel_g sideways
  LC3  stalled wheel:        gearmotor reaction torque (peak) with the LC1 wheel load, on the motor mount
Vertical factor n_z: a wheel pair rolls down requirements.step_height at requirements.inspection_speed. Below
v_max = sqrt(g R cos(phi)) the wheel stays on the edge and lands with v_z = v sin(phi), cos(phi) = 1 - h/R; the tyre
spring then adds v_z sqrt(k m_eff) to the static wheel load, m_eff = per-wheel effective mass of the robot pitching
about the other axle's contact points. Above v_max the wheel leaves the edge and falls freely (misuse case, reported).
"""
import json
import math

import yaml

from calculations.params import ROOT, load, val

CAD = ROOT / "cad" / "exports" / "mass_properties.json"
OUT = ROOT / "results" / "stage8" / "hand_calcs.json"
RHO_6061 = 2700.0      # kg/m^3 (both "6061 Alloy" and "6061-T6 (SS)" in the SolidWorks library)

# CAD components grouped by where their load enters the structure (names as in mass_properties.json, without "-n")
GROUPS = {
    "head": ["pan_housing", "pan_rotor", "tilt_yoke", "sensor_head", "pt_cable", "status_light", "antenna_mount"],
    "mast": ["mast_tube"],
    "lid": ["chassis_lid", "mast_doubler"],
    "deck_kit": ["lidar", "lidar_guard", "lidar_bulkhead", "cable_gland", "access_panel", "lid_doubler"],
    "interior": ["battery_pack", "electronics_box", "electronics_tray"],
    "tub_fittings": ["estop", "handles", "battery_hatch_cover", "battery_connector", "bumpers", "bumper_strips",
                     "ultrasonic_array", "charging_contacts", "imu"],
    "tub": ["chassis_tub"],
    "drive_modules": ["drive_module"],
}


def cad_masses() -> dict:
    d = json.loads(CAD.read_text())
    out = {g: 0.0 for g in GROUPS}
    for c in d["components"]:
        base = c["name"].rsplit("-", 1)[0]
        g = next((g for g, names in GROUPS.items() if base in names), None)
        if g is None:
            raise KeyError(f"CAD component {c['name']} has no load group")
        out[g] += c["mass_kg"]
    return {"groups_kg": out, "cad_total_kg": d["mass_kg"], "cg_m": d["cg_m"], "iyy_cg": d["inertia_about_cg_kgm2"]["iyy"]}


def heights(p: dict) -> dict:
    g, k = p["geometry"], p["packaging"]
    deck = g["ground_clearance"] + g["chassis_height"]
    lid_top = deck + k["lid_thickness"]
    pan = deck + g["mast_height_above_deck"]
    return {"deck": deck, "lid_top": lid_top, "pan": pan, "tilt": pan + g["tilt_axis_above_pan"],
            "floor": g["ground_clearance"] + k["chassis_wall_thickness"], "axle": g["wheel_diameter"] / 2}


def design_mass(p: dict, cm: dict | None = None) -> dict:
    cm = cm or cad_masses()
    spare = p["mass_budget"]["payload_allocation"]["spare_capacity"]
    h = heights(p)
    m_cad = cm["cad_total_kg"]
    m = m_cad + spare
    # payload on the deck at cg_estimate height (spare_capacity: [deck, offset]), centred
    z_pay = h["deck"] + p["cg_estimate"]["heights"]["spare_capacity"][1]
    cg = cm["cg_m"]
    x_cg = cg["x"] * m_cad / m
    z_cg = (cg["z"] * m_cad + z_pay * spare) / m
    iyy = cm["iyy_cg"] + m_cad * ((cg["x"] - x_cg) ** 2 + (cg["z"] - z_cg) ** 2) + spare * (x_cg ** 2 + (z_pay - z_cg) ** 2)
    return {"cad_kg": m_cad, "spare_payload_kg": spare, "design_kg": m, "x_cg_m": x_cg, "z_cg_m": z_cg,
            "iyy_cg_kgm2": iyy, "payload_z_m": z_pay}


def vertical_factor(p: dict, dm: dict, speed: float | None = None, eff_scale: float = 1.0, pivot: str = "contact",
                    k: float | None = None) -> dict:
    """pivot "contact": the other axle's tyre contact points are fixed (the CG height enters the pitch inertia: upper
    bound, used for design); "axle_free": only vertical support at the other axle (free-rolling wheels)."""
    g, req, geo = val(p["environment"], "gravity"), p["requirements"], p["geometry"]
    R, h = geo["wheel_diameter"] / 2, val(req, "step_height")
    v = val(req, "inspection_speed") if speed is None else speed
    k = k or p["drivetrain"]["tyre_radial_stiffness"]
    L = geo["wheelbase"]
    cos_phi = 1 - h / R
    v_edge = math.sqrt(g * R * cos_phi)
    v_z = v * math.sqrt(1 - cos_phi ** 2) if v <= v_edge else math.sqrt(2 * g * h)
    out = {"speed_mps": v, "edge_speed_limit_mps": v_edge, "leaves_edge": v > v_edge, "landing_vz_mps": v_z}
    for axle, x_axle in (("front", L / 2), ("rear", -L / 2)):
        x_pivot = -x_axle                                   # the other axle's contact points stay on the upper level
        d2 = (dm["x_cg_m"] - x_pivot) ** 2 + (dm["z_cg_m"] ** 2 if pivot == "contact" else 0.0)
        m_eff_axle = (dm["iyy_cg_kgm2"] + dm["design_kg"] * d2) / L ** 2 * eff_scale
        share = abs(dm["x_cg_m"] - x_pivot) / L             # static fraction of the weight on this axle
        f_static = dm["design_kg"] * g * share / 2
        f_peak = f_static + v_z * math.sqrt(k * m_eff_axle / 2)
        out[axle] = {"m_eff_per_wheel_kg": m_eff_axle / 2, "static_wheel_load_n": f_static,
                     "peak_wheel_load_n": f_peak, "factor": f_peak / f_static}
    out["n_z"] = max(out["front"]["factor"], out["rear"]["factor"])
    return out


def section_tube(od, wall):
    di = od - 2 * wall
    a = math.pi / 4 * (od ** 2 - di ** 2)
    i = math.pi / 64 * (od ** 4 - di ** 4)
    return {"area_m2": a, "i_m4": i, "z_m3": i / (od / 2), "j_m4": 2 * i}


def allowable(p: dict, material: str, welded: bool) -> float:
    a = p["fea"]["allowables_mpa"][material]
    return (a["welded"] if welded else a["yield"]) * 1e6


def mast(p: dict, cm: dict, n_z: float) -> dict:
    """Mast tube as a cantilever from its welded base flange: the head group as a lumped mass (as the FEA models it) and
    as distributed component heights (for information)."""
    g = val(p["environment"], "gravity")
    h, k = heights(p), p["packaging"]
    t = k["mast_tube"]
    sec = section_tube(t["od"], t["wall"])
    E = 69e9
    base = h["lid_top"] + t["base_flange_thickness"]       # tube root = top of the flange (weld toe)
    length = h["pan"] - base
    m_head = cm["groups_kg"]["head"]
    head_dz = p["fea"]["head_mass_height"] / 2             # lumped head group: CG at half the mass body's height
    m_tube = sec["area_m2"] * length * RHO_6061            # tube alone (the flange mass goes straight into the lid)
    out = {"tube_length_m": length, "section": sec, "head_kg": m_head, "tube_kg": m_tube, "cases": {}}
    for lc, a_g in (("LC1", p["fea"]["horizontal_accel_g"]), ("LC2", p["fea"]["lateral_accel_g"])):
        a_h = a_g * g
        arm_head = length + head_dz
        m_base = m_head * a_h * arm_head + m_tube * a_h * length / 2
        n_axial = (m_head + m_tube) * n_z * g
        sigma = m_base / sec["z_m3"] + n_axial / sec["area_m2"]
        f_head = m_head * a_h
        # tip deflection at the pan axis: point load at the head CG (moment-area, cantilever) + tube self-weight
        tip = f_head * arm_head ** 2 * (3 * length - arm_head) / (6 * E * sec["i_m4"]) if arm_head <= length else (
            f_head * length ** 2 * (3 * arm_head - length) / (6 * E * sec["i_m4"]))
        tip += m_tube * a_h / length * length ** 4 / (8 * E * sec["i_m4"])
        # read-out section of the FEA (fea.mast_readout_above_weld above the weld toe): statically determinate
        z_up = length - p["fea"]["mast_readout_above_weld"]
        m_up = sec["area_m2"] * z_up * RHO_6061
        m_sec = m_head * a_h * (z_up + head_dz) + m_up * a_h * z_up / 2
        bend_sec, ax_sec = m_sec / sec["z_m3"], (m_head + m_up) * n_z * g / sec["area_m2"]
        sig_sec = bend_sec + ax_sec
        out["cases"][lc] = {"horizontal_accel_mps2": a_h, "base_moment_nm": m_base, "axial_n": n_axial,
                            "root_stress_pa": sigma, "readout_section_moment_nm": m_sec,
                            "readout_section_stress_pa": sig_sec, "readout_section_bending_pa": bend_sec,
                            "readout_section_axial_pa": -ax_sec, "tip_deflection_m": tip,
                            "fos_welded_6061_t6": allowable(p, "6061-T6", True) / sigma}
    k_tip = 3 * E * sec["i_m4"] / (length + head_dz) ** 3
    out["f1_hz_rigid_base"] = math.sqrt(k_tip / (m_head + 0.24 * m_tube)) / (2 * math.pi)
    out["note"] = ("rigid base: the lid's flexibility under the flange lowers the real frequency and raises the tip "
                   "deflection (the FEA includes it)")
    return out


def drive_shaft_and_housing(p: dict, n_z: float, dm: dict) -> dict:
    """Overhung wheel on one 6202 bearing (in the housing boss) and the gearbox output (shaft engaged 20 mm in the
    gearmotor). Beam on two supports: wheel load at the wheel centre plane z = 0."""
    g = val(p["environment"], "gravity")
    geo, k, d = p["geometry"], p["packaging"], p["drivetrain"]
    gap = (geo["track_width"] - geo["wheel_width"] - geo["chassis_width"]) / 2
    z_wall = geo["wheel_width"] / 2 + gap
    z_brg = z_wall + k["bearing_seat_offset"] + k["bearing"]["width"] / 2   # bearing centre (build_drive.py, D-116)
    z_boss_end = z_wall + k["bearing_housing"]["boss_length"]
    z_gear = z_boss_end + p["fea"]["shaft_gearbox_support_offset"]
    f_w = dm["design_kg"] * g / 4 * n_z                      # design wheel load (static share x n_z)
    r_brg = f_w * z_gear / (z_gear - z_brg)                  # on the housing at the bearing (same sense as f_w)
    r_gear = f_w * z_brg / (z_gear - z_brg)                  # on the gearbox output (opposite sense)
    t_out = d["motor"]["peak_torque"] * d["gear_ratio"]
    m_shaft = f_w * z_brg                                     # bending at the bearing
    ds = k["shaft_diameter"]
    sig = 32 * m_shaft / (math.pi * ds ** 3)
    tau = 16 * t_out / (math.pi * ds ** 3)
    vm = math.sqrt(sig ** 2 + 3 * tau ** 2)
    # housing: boss (OD boss_diameter, ID bearing OD) from the flange to the boss end; flange plate into the wall
    bh = k["bearing_housing"]
    boss = section_tube(bh["boss_diameter"], (bh["boss_diameter"] - k["bearing"]["od"]) / 2)
    m_root = f_w * z_wall                                     # overhung moment carried into the wall through the flange
    tau_boss = t_out * (bh["boss_diameter"] / 2) / boss["j_m4"]
    sig_boss = m_root / boss["z_m3"]
    r_in, t_fl = bh["boss_diameter"] / 2, bh["flange_thickness"]
    # flange as a ring plate loaded by the boss moment, reacted at its rim: crude strip estimate 6 M / (2 pi r_in t^2)
    sig_flange = 6 * m_root / (2 * math.pi * r_in * t_fl ** 2)
    return {"z_m": {"wall": z_wall, "bearing": z_brg, "boss_end": z_boss_end, "gearbox_support": z_gear},
            "design_wheel_load_n": f_w, "bearing_load_n": r_brg, "gearbox_output_radial_n": r_gear,
            "bearing_load_ratio": r_brg / f_w, "gearbox_load_ratio": r_gear / f_w,
            "static_gearbox_output_radial_n": r_gear / n_z,
            "reaction_torque_nm": t_out,
            "shaft": {"bending_nm": m_shaft, "sigma_pa": sig, "tau_pa": tau, "von_mises_pa": vm,
                      "fos_plain_carbon_steel": 220.6e6 / vm,
                      "rotating_bending_normal_running_pa": sig / n_z},
            "housing": {"root_moment_nm": m_root, "boss_bending_pa": sig_boss, "boss_torsion_pa": tau_boss,
                        "flange_bending_estimate_pa": sig_flange,
                        "fos_flange_6061_t6": allowable(p, "6061-T6", False) / sig_flange},
            "bearing_6202_static_rating_n": 3750.0,
            "note": ("the gearbox output carries {:.1f}x the wheel load; its radial rating must be checked at gearmotor "
                     "selection").format(r_gear / f_w)}


def tub(p: dict, cm: dict, dm: dict, n_z: float) -> dict:
    """Tub as an open U-section beam between the axles under all sprung masses (global bending), and a bounding estimate
    of the side-wall bending where the bearing-housing flange brings in the overhung wheel moment."""
    g = val(p["environment"], "gravity")
    geo, k = p["geometry"], p["packaging"]
    t, cw, ch, cl = k["chassis_wall_thickness"], geo["chassis_width"], geo["chassis_height"], geo["chassis_length"]
    a_f, a_w = cw * t, 2 * (ch - t) * t
    y_f, y_w = t / 2, t + (ch - t) / 2
    ybar = (a_f * y_f + a_w * y_w) / (a_f + a_w)
    i = (cw * t ** 3 / 12 + a_f * (ybar - y_f) ** 2 + 2 * t * (ch - t) ** 3 / 12 + a_w * (y_w - ybar) ** 2)
    z_min = i / max(ybar, ch - ybar)
    sprung = dm["design_kg"] - cm["groups_kg"]["drive_modules"]
    q = n_z * sprung * g / cl
    span, over = geo["wheelbase"], (cl - geo["wheelbase"]) / 2
    m_mid = q * (span ** 2 / 8 - over ** 2 / 2)
    sig_global = m_mid / z_min
    gap = (geo["track_width"] - geo["wheel_width"] - cw) / 2
    m_wall = dm["design_kg"] * g / 4 * n_z * (geo["wheel_width"] / 2 + gap)
    b_eff = k["bearing_housing"]["flange_diameter"]
    sig_wall = 6 * m_wall / (b_eff * t ** 2)
    return {"section": {"i_m4": i, "neutral_axis_above_floor_m": ybar, "z_min_m3": z_min}, "sprung_kg": sprung,
            "midspan_moment_nm": m_mid, "global_bending_pa": sig_global,
            "fos_global_welded": allowable(p, "5052-H32", True) / sig_global,
            "wall_moment_per_wheel_nm": m_wall, "wall_bending_strip_estimate_pa": sig_wall,
            "fos_wall_strip_welded": allowable(p, "5052-H32", True) / sig_wall,
            "note": ("the strip estimate puts the whole overhung wheel moment into a {:.0f} mm wide strip of the "
                     "{:.1f} mm wall (no help from the floor below the flange or from the boss in the bore): an upper "
                     "bound; the FEA resolves it").format(b_eff * 1e3, t * 1e3)}


def gearmotor_requirement(p: dict, dm: dict, vf: dict, dr: dict) -> dict:
    """F2: radial and axial load the gearbox output must carry, per case, at the effective point where it supports the
    drive shaft (fea.shaft_gearbox_support_offset past the boss end = inside the gearmotor, 10 mm from its mounting
    face). Shaft as a beam on the 6202 bearing and the gearbox output (simple supports); tyre forces act at the contact
    patch, a wheel radius below the axle, so a lateral force adds a moment in the vertical plane."""
    g = val(p["environment"], "gravity")
    geo, d, req = p["geometry"], p["drivetrain"], p["fea"]["gearmotor_requirement"]
    R = geo["wheel_diameter"] / 2
    z = dr["z_m"]
    b = z["gearbox_support"] - z["bearing"]
    ratio = z["bearing"] / b                                   # gearbox reaction per unit wheel force at the wheel plane
    f_w = dr["design_wheel_load_n"]
    t_peak = d["motor"]["peak_torque"] * d["gear_ratio"]
    mu_x = val(p["environment"], "longitudinal_friction_coeff")
    mu_y = val(p["environment"], "lateral_friction_coeff")
    a_y = p["fea"]["lateral_accel_g"] * g
    dfy = dm["design_kg"] * a_y * dm["z_cg_m"] / geo["track_width"] / 2   # lateral load transfer per wheel (outer side)
    f_x = min(mu_x * f_w, t_peak / R)                          # longitudinal tyre force: friction- or torque-limited
    f_v2 = f_w + dfy
    f_y = mu_y * f_v2
    cases = {
        "LC1 braking (vertical + longitudinal)": {"vertical_n": ratio * f_w, "horizontal_n": ratio * f_x,
                                                  "axial_n": 0.0},
        "LC2 skid, outer wheel (vertical + lateral moment)": {
            "vertical_n": (f_v2 * z["bearing"] + f_y * R) / b, "horizontal_n": 0.0, "axial_n": f_y},
        "LC3 stall (vertical + stall tyre force)": {"vertical_n": ratio * f_w, "horizontal_n": ratio * t_peak / R,
                                                    "axial_n": 0.0},
    }
    for c in cases.values():
        c["radial_n"] = (c["vertical_n"] ** 2 + c["horizontal_n"] ** 2) ** 0.5
    worst = max(cases, key=lambda kk: cases[kk]["radial_n"])
    peak_r = cases[worst]["radial_n"]
    peak_a = max(c["axial_n"] for c in cases.values())
    f_static = max(vf["front"]["static_wheel_load_n"], vf["rear"]["static_wheel_load_n"])
    wheel_rpm = val(p["requirements"], "inspection_speed") / (math.pi * geo["wheel_diameter"]) * 60
    inside = z["gearbox_support"] - z["boss_end"]
    offsets = {}
    for off in (0.005, 0.010, 0.020):                         # where the gearbox really supports the shaft
        bb = z["boss_end"] + off - z["bearing"]
        offsets[f"{off * 1e3:.0f} mm"] = (f_v2 * z["bearing"] + f_y * R) / bb
    # the same cases on the shaft (bending at the bearing seat, torsion between wheel and gearbox) and the 6202 bearing
    ds = p["packaging"]["shaft_diameter"]
    c0 = dr["bearing_6202_static_rating_n"]
    shaft = {}
    for name, m_b, t, f_b in (
            ("LC1", z["bearing"] * math.hypot(f_w, f_x), f_x * R, (z["gearbox_support"] / b) * math.hypot(f_w, f_x)),
            ("LC2", f_v2 * z["bearing"] + f_y * R, 0.0, (f_v2 * z["gearbox_support"] + f_y * R) / b),
            ("LC3", z["bearing"] * math.hypot(f_w, t_peak / R), t_peak,
             (z["gearbox_support"] / b) * math.hypot(f_w, t_peak / R))):
        sig, tau = 32 * m_b / (math.pi * ds ** 3), 16 * t / (math.pi * ds ** 3)
        vm = math.sqrt(sig ** 2 + 3 * tau ** 2)
        shaft[name] = {"bending_nm": m_b, "torque_nm": t, "von_mises_pa": vm, "fos_plain_carbon_steel": 220.6e6 / vm,
                       "fos_specified_steel": p["fea"]["shaft_steel_min_yield_mpa"] * 1e6 / vm,
                       "bearing_radial_n": f_b, "bearing_static_safety_s0": c0 / f_b}
    # Decision support for the failed LC2 checks (D-112): what each fix must reach, for the governing case. Requirements
    # only, no part chosen. Inner support at z_bearing, outer support (gearbox, or a second bearing) at z_bearing + span.
    fos = p["fea"]["min_factor_of_safety"]
    lc2 = shaft["LC2"]
    m_b2 = lc2["bending_nm"]
    d_req = (32 * m_b2 * fos / (math.pi * 220.6e6)) ** (1 / 3)

    def inner_bearing(span):
        return (f_v2 * (z["bearing"] + span) + f_y * R) / span

    span_req = (f_v2 * z["bearing"] + f_y * R) / (c0 / fos - f_v2)        # inner_bearing(span) = c0 / fos, solved
    options = {
        "governing_case": "LC2",
        "shaft_yield_required_mpa": fos * lc2["von_mises_pa"] / 1e6,
        "plain_carbon_steel_shaft_diameter_required_mm": d_req * 1e3,
        "inner_bearing_c0_required_n": fos * lc2["bearing_radial_n"],
        "span_for_6202_s0_1p5_mm": span_req * 1e3,
        "inner_bearing_load_vs_span_n": {f"{s * 1e3:.1f} mm": inner_bearing(s) for s in (b, 0.030, 0.040, 0.050)},
        "note": ("the inner (6202) bearing load is set by the overhang ratio (z_bearing + span) / span, so a second "
                 "bearing at the present gearbox support point (span 20.5 mm) relieves the gearbox but not the 6202; "
                 "the 6202 needs a higher static rating or a wider span between the two supports. A higher-yield "
                 "shaft steel fixes the shaft only; a larger shaft also needs a larger-bore bearing")}
    return {"geometry_m": {"bearing": z["bearing"], "gearbox_support": z["gearbox_support"],
                           "support_inside_mounting_face": inside, "span_b": b},
            "shaft_and_bearing": shaft, "lc2_closure_options": options,
            "shaft_note": ("Ø15 'Plain Carbon Steel' (SolidWorks library, 220.6 MPa yield) at the bearing seat; LC2 "
                           "carries no drive torque (pure skid). 6202 static rating C0 3750 N; s0 >= 1.5 is usual "
                           "for shock loads (bearing makers' guidance)"),
            "inputs_n": {"design_wheel_load": f_w, "lateral_transfer_per_wheel": dfy, "longitudinal_tyre_force": f_x,
                         "lateral_tyre_force_outer_wheel": f_y, "static_wheel_load_max": f_static},
            "cases": cases, "worst_case": worst,
            "requirement": {
                "radial_load_n": req["design_margin"] * peak_r,
                "axial_load_n": req["design_margin"] * peak_a,
                "applied_at": f"{inside * 1e3:.0f} mm inside the gearmotor mounting face (centre of the 20 mm shaft "
                              "engagement in the output bore)",
                "equivalent_moment_at_mounting_face_nm": req["design_margin"] * peak_r * inside,
                "peak_output_torque_nm": t_peak,
                "continuous_radial_n": ratio * f_static,
                "life_h_at_continuous": req["service_life_h"], "wheel_speed_rpm": wheel_rpm,
                "design_margin": req["design_margin"]},
            "peak_radial_n": peak_r, "support_offset_sensitivity_lc2_radial_n": offsets,
            "status": ("requirement only: no gearmotor selected; verify against the manufacturer's rating for this "
                       "load point, load type (quasi-static peak, bearing life) and speed")}


def mast_weld(p: dict, ms: dict) -> dict:
    """Nominal check of the fillet weld joining the mast tube to its flange (F3): a ring of throat a = 0.707 x leg at
    radius od/2 + leg/3, carrying the base moment, the axial load and the shear at the flange top."""
    k = p["packaging"]["mast_tube"]
    leg = k.get("weld_leg")
    if not leg:
        return {"status": "no weld modelled (rev0)"}
    a = 0.707 * leg
    r = k["od"] / 2 + leg / 3
    s_w, a_w = math.pi * r * r * a, 2 * math.pi * r * a
    f_sw = p["fea"]["weld_filler"]["shear_strength_mpa"] * 1e6
    out = {"leg_m": leg, "throat_m": a, "radius_m": r, "section_modulus_m3": s_w, "area_m2": a_w, "cases": {}}
    for lc, c in ms["cases"].items():
        shear = (ms["head_kg"] + ms["tube_kg"]) * c["horizontal_accel_mps2"]
        normal = c["base_moment_nm"] / s_w + c["axial_n"] / a_w
        tau = 2 * shear / a_w                                  # peak shear of a thin ring = 2 V / A
        res = math.sqrt(normal ** 2 + tau ** 2)
        out["cases"][lc] = {"throat_normal_pa": normal, "throat_shear_pa": tau, "resultant_pa": res,
                            "fos_on_filler_shear_strength": f_sw / res}
    out["filler"] = p["fea"]["weld_filler"]
    out["note"] = ("nominal throat stress (all load through the weld, none through the root gap); the toe is assessed "
                   "by FEA hot-spot stress; weld procedure and qualification remain manufacturing requirements")
    return out


def wheel_loads(p: dict, dm: dict, vf: dict, n_z: float) -> dict:
    """Per-wheel vertical load (N) in LC1 / LC2: static share x n_z plus the load transfer of the horizontal factor
    (braking moves load to the front axle, the skid to the outer side). Whole design mass; the FEA model carries the
    sprung part only (fea_studies: seat reactions)."""
    g = val(p["environment"], "gravity")
    geo = p["geometry"]
    m, h = dm["design_kg"], dm["z_cg_m"]
    st = {"front": vf["front"]["static_wheel_load_n"], "rear": vf["rear"]["static_wheel_load_n"]}
    dx = m * p["fea"]["horizontal_accel_g"] * g * h / geo["wheelbase"] / 2
    dy = m * p["fea"]["lateral_accel_g"] * g * h / geo["track_width"] / 2
    out = {"LC1": {}, "LC2": {}}
    for w, axle, side in (("FL", "front", 1), ("FR", "front", -1), ("RL", "rear", 1), ("RR", "rear", -1)):
        out["LC1"][w] = st[axle] * n_z + (dx if axle == "front" else -dx)
        out["LC2"][w] = st[axle] * n_z + (dy if side > 0 else -dy)       # inertia towards robot +y (left)
    out["transfer_n"] = {"LC1_per_wheel": dx, "LC2_per_wheel": dy}
    out["note"] = "LC2 inertia acts to the robot's left (+y), as in fea_studies; the left wheels are the outer ones"
    return out


def camera_inputs(p: dict, dm: dict) -> dict:
    """Camera pixel angle and the rigid-body modes of the robot on its tyres (they also move the camera)."""
    cam = p["sensors"]["camera"]
    px_deg = cam["hfov_deg"] / cam["width"]
    k = p["drivetrain"]["tyre_radial_stiffness"]
    geo = p["geometry"]
    m = dm["design_kg"]
    d = json.loads(CAD.read_text())["inertia_about_cg_kgm2"]
    spare = p["mass_budget"]["payload_allocation"]["spare_capacity"]
    ixx = d["ixx"] + spare * (dm["payload_z_m"] - dm["z_cg_m"]) ** 2

    def f(kk, mm):
        return math.sqrt(kk / mm) / (2 * math.pi)
    return {"pixel_angle_deg": px_deg,
            "pixel_budget_deg": p["fea"]["camera_stability"]["pixel_budget_px"] * px_deg,
            "tyre_bounce_hz": f(4 * k, m), "tyre_pitch_hz": f(4 * k * (geo["wheelbase"] / 2) ** 2, dm["iyy_cg_kgm2"]),
            "tyre_roll_hz": f(4 * k * (geo["track_width"] / 2) ** 2, ixx),
            "aim_settle_s": 0.5,
            "aim_settle_source": "rover_perception/scripts/aim_server.py SETTLE_S (joints within 0.5 deg for 0.5 s)"}


def run(p: dict | None = None) -> dict:
    p = p or load()
    cm = cad_masses()
    dm = design_mass(p, cm)
    vf = vertical_factor(p, dm)
    n_z = vf["n_z"]
    out = {"design_mass": dm, "mass_groups_kg": cm["groups_kg"], "vertical_factor": vf,
           "sensitivity": {
               "free_rolling_pivot": vertical_factor(p, dm, pivot="axle_free")["n_z"],
               "effective_mass_x1.5": vertical_factor(p, dm, eff_scale=1.5)["n_z"],
               "max_speed_step_down_misuse": vertical_factor(p, dm, speed=val(p["requirements"], "max_speed"))},
           "load_cases": {
               "LC1": {"vertical_g": n_z, "horizontal_g": p["fea"]["horizontal_accel_g"], "direction": "forward"},
               "LC2": {"vertical_g": n_z, "horizontal_g": p["fea"]["lateral_accel_g"], "direction": "left"},
               "LC3": {"torque": "peak motor torque x gear ratio", "with": "LC1 wheel load"}},
           "mast": mast(p, cm, n_z), "drive": drive_shaft_and_housing(p, n_z, dm), "tub": tub(p, cm, dm, n_z),
           "min_factor_of_safety": p["fea"]["min_factor_of_safety"]}
    out["sensitivity"]["tyre_stiffness_n_per_m"] = {f"{kk / 1e3:.0f} kN/m": vertical_factor(p, dm, k=kk)["n_z"]
                                                    for kk in (20e3, 40e3, 60e3, 80e3)}
    out["step_crossing"] = {"max_speed_mps": val(p["requirements"], "step_crossing_max_speed"),
                            "edge_speed_limit_mps": vf["edge_speed_limit_mps"],
                            "n_z_at_max_speed": out["sensitivity"]["max_speed_step_down_misuse"]["n_z"]}
    # D-112: navigation tracks 0.4 m/s (RPP) but the velocity smoother allows more; n_z at that cap (read from the
    # generated Nav2 parameters, so it follows any change made through gen_params)
    nav = yaml.safe_load((ROOT / "ros2_ws/src/rover_navigation/config/nav2_params.yaml").read_text(encoding="utf-8"))
    cap = float(nav["velocity_smoother"]["ros__parameters"]["max_velocity"][0])
    vc = vertical_factor(p, dm, speed=cap)
    out["step_crossing"]["nav_smoother_cap"] = {"speed_mps": cap, "leaves_edge": vc["leaves_edge"],
                                                "landing_vz_mps": vc["landing_vz_mps"], "n_z": vc["n_z"]}
    out["gearmotor"] = gearmotor_requirement(p, dm, vf, out["drive"])
    # tyre-stiffness sensitivity of the drive checks (the LC2 shaft and 6202 are the smallest margins): same chain with
    # the vertical factor of a stiffer or softer tyre
    sens = {}
    for kk in (20e3, 60e3, 80e3):
        vk = vertical_factor(p, dm, k=kk)
        gk = gearmotor_requirement(p, dm, vk, drive_shaft_and_housing(p, vk["n_z"], dm))["shaft_and_bearing"]["LC2"]
        sens[f"{kk / 1e3:.0f} kN/m"] = {"n_z": vk["n_z"], "shaft_fos_specified_steel": gk["fos_specified_steel"],
                                        "bearing_static_safety_s0": gk["bearing_static_safety_s0"]}
    out["sensitivity"]["tyre_stiffness_drive_lc2"] = sens

    def lc2_at(vk):
        return gearmotor_requirement(p, dm, vk, drive_shaft_and_housing(p, vk["n_z"], dm))["shaft_and_bearing"]["LC2"]

    fos = p["fea"]["min_factor_of_safety"]
    limits = {}
    for key, name in (("fos_specified_steel", "shaft"), ("bearing_static_safety_s0", "bearing_6202")):
        lo, hi = 20e3, 200e3                                   # bisection on the tyre stiffness where the check = fos
        for _ in range(50):
            mid = (lo + hi) / 2
            lo, hi = (mid, hi) if lc2_at(vertical_factor(p, dm, k=mid))[key] > fos else (lo, mid)
        limits[name] = {"max_tyre_stiffness_n_per_m": lo, "n_z_at_limit": vertical_factor(p, dm, k=lo)["n_z"]}
    out["sensitivity"]["drive_lc2_limits"] = limits
    # D-117: the tyre requirement must sit inside the computed limits, and the design assumption inside the requirement
    k_req = val(p["requirements"], "tyre_radial_stiffness_max") * 1e3
    out["drive_conditions"] = {
        "tyre_radial_stiffness_max_n_per_m": k_req, "design_tyre_n_per_m": p["drivetrain"]["tyre_radial_stiffness"],
        "requirement_within_limits": all(v["max_tyre_stiffness_n_per_m"] >= k_req for v in limits.values()),
        "design_within_requirement": p["drivetrain"]["tyre_radial_stiffness"] <= k_req,
        "at_requirement": {kk: v for kk, v in lc2_at(vertical_factor(p, dm, k=k_req)).items()
                           if kk in ("fos_specified_steel", "bearing_static_safety_s0")},
        "step_crossing_max_speed_mps": val(p["requirements"], "step_crossing_max_speed")}
    cap = lc2_at(vertical_factor(p, dm, speed=out["step_crossing"]["nav_smoother_cap"]["speed_mps"]))
    out["step_crossing"]["nav_smoother_cap"].update({"shaft_fos_specified_steel": cap["fos_specified_steel"],
                                                     "bearing_static_safety_s0": cap["bearing_static_safety_s0"]})
    out["mast_weld"] = mast_weld(p, out["mast"])
    out["wheel_loads_n"] = wheel_loads(p, dm, vf, n_z)
    out["camera"] = camera_inputs(p, dm)
    return out


def main() -> int:
    out = run()
    OUT.parent.mkdir(parents=True, exist_ok=True)
    OUT.write_text(json.dumps(out, indent=2), encoding="utf-8", newline="\n")
    vf = out["vertical_factor"]
    print(f"design mass {out['design_mass']['design_kg']:.2f} kg; n_z {vf['n_z']:.2f} "
          f"(edge speed limit {vf['edge_speed_limit_mps']:.2f} m/s)")
    print(f"mast root {out['mast']['cases']['LC1']['root_stress_pa'] / 1e6:.1f} MPa, f1 {out['mast']['f1_hz_rigid_base']:.1f} Hz")
    dr = out["drive"]
    print(f"bearing {dr['bearing_load_n']:.0f} N, gearbox output {dr['gearbox_output_radial_n']:.0f} N, shaft vM "
          f"{dr['shaft']['von_mises_pa'] / 1e6:.0f} MPa, flange est. {dr['housing']['flange_bending_estimate_pa'] / 1e6:.1f} MPa")
    print(f"tub global {out['tub']['global_bending_pa'] / 1e6:.2f} MPa, wall strip bound "
          f"{out['tub']['wall_bending_strip_estimate_pa'] / 1e6:.0f} MPa")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
