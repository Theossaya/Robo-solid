"""Generate downstream parameter files from config/robot_params.yaml (single source of truth).

Outputs (all carry a DO-NOT-EDIT header):
  ros2_ws/src/rover_description/urdf/generated_params.xacro   link dims, masses, inertias, sensor poses
  ros2_ws/src/rover_control/config/controllers.yaml            ros2_control controllers
  cad/params/equations.txt                                     SolidWorks linked equations (mm)

Usage:  python tools/gen_params.py [--check]   (--check: fail if any output is out of date)
"""
import json
import math
import sys
from pathlib import Path

import yaml

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
sys.path.insert(0, str(ROOT / "tools"))

from calculations import mass, stability  # noqa: E402
from calculations.params import load, val  # noqa: E402

HEADER = "GENERATED from config/robot_params.yaml by tools/gen_params.py - DO NOT EDIT"
OUT_XACRO = ROOT / "ros2_ws/src/rover_description/urdf/generated_params.xacro"
OUT_CONTROLLERS = ROOT / "ros2_ws/src/rover_control/config/controllers.yaml"
OUT_EQUATIONS = ROOT / "cad/params/equations.txt"
OUT_CAD_JSON = ROOT / "cad/params/cad_params.json"
OUT_NAV2 = ROOT / "ros2_ws/src/rover_navigation/config/nav2_params.yaml"
OUT_BATTERY = ROOT / "ros2_ws/src/rover_gazebo/config/sim_battery.yaml"

# Mass items carried by links other than the chassis (fractions of each item).
LINK_SHARES = {
    "mast_link": {"mast_and_pan_tilt": 0.50},
    "pan_link": {"mast_and_pan_tilt": 0.25},
    "head_link": {"mast_and_pan_tilt": 0.25, "cameras_and_light": 1.0},
}


def box_inertia(m, x, y, z):
    return (m / 12 * (y * y + z * z), m / 12 * (x * x + z * z), m / 12 * (x * x + y * y))


def cyl_inertia(m, r, h):  # axis along local z
    i = m / 12 * (3 * r * r + h * h)
    return (i, i, m * r * r / 2)


def link_masses(p: dict) -> dict:
    """Split the design mass budget into URDF links; chassis gets everything else at its own CG."""
    items = mass.breakdown(p)
    n = p["drivetrain"]["driven_wheels"]
    refs = stability.reference_heights(p)
    heights = {k: refs[r] + off for k, (r, off) in p["cg_estimate"]["heights"].items()}

    remaining = dict(items)
    links = {"wheel": items["drive_modules_ex_motor"] / n}
    remaining.pop("drive_modules_ex_motor")
    for link, shares in LINK_SHARES.items():
        links[link] = sum(items[k] * f for k, f in shares.items())
        for k, f in shares.items():
            remaining[k] -= items[k] * f
    links["chassis"] = sum(remaining.values())
    links["chassis_cg_z"] = sum(m * heights[k] for k, m in remaining.items()) / links["chassis"]
    links["total"] = sum(items.values())
    return links


URDF_LINKS = ROOT / "cad/exports/urdf_links.json"
CAD_LINKS = ("base_link", "left_front_wheel", "left_rear_wheel", "right_front_wheel", "right_rear_wheel",
             "mast_link", "pan_link", "head_link")


def cad_inertials(p: dict) -> dict:
    """Per-link mass, COM and full inertia (about COM, link axes) + mesh names from the CAD export
    (cad/scripts/export_urdf_links.py). Stage 4: the URDF carries CAD mass properties, not budget estimates."""
    import json
    if not URDF_LINKS.exists():
        raise SystemExit(f"missing {URDF_LINKS}: run cad/scripts/export_urdf_links.py first")
    data = json.loads(URDF_LINKS.read_text())
    version = data["meta"]["params_version"]
    if version != p["meta"]["version"]:
        print(f"WARNING: {URDF_LINKS.name} is from params {version}, YAML is {p['meta']['version']} "
              "- rebuild the CAD and re-export (test_cad_consistency will fail until then)")
    out = {"inertia_source": f"cad-{version}", "cad_total_mass": data["total_mass"]}
    for name in CAD_LINKS:
        l = data["links"][name]
        out[f"{name}_mass"] = l["mass"]
        out.update({f"{name}_com_{a}": v for a, v in zip("xyz", l["com"])})
        out.update({f"{name}_{k}": v for k, v in l["inertia"].items()})
        out[f"{name}_mesh"] = l["mesh"]
    return out


def payload_props(p: dict, chassis_mid: float) -> dict:
    """Optional spare-payload ballast (xacro arg payload:=true): 11 kg box on the deck at the Stage 1 CG height."""
    m = p["mass_budget"]["payload_allocation"]["spare_capacity"]
    ref, off = p["cg_estimate"]["heights"]["spare_capacity"]
    assert ref == "deck"
    size = (0.30, 0.24, 2 * off - 0.02)
    return {"payload_mass": m, "payload_x": size[0], "payload_y": size[1], "payload_z": size[2],
            "payload_offset_z": p["geometry"]["chassis_height"] / 2 + off,     # same reference as the Stage 1 CG estimate
            **dict(zip(("payload_ixx", "payload_iyy", "payload_izz"), box_inertia(m, *size)))}


def xacro(p: dict) -> str:
    g, s, d = p["geometry"], p["sensors"], p["drivetrain"]
    refs = stability.reference_heights(p)
    r = g["wheel_diameter"] / 2
    chassis_mid = refs["chassis_mid"]
    pan_lo, pan_hi = (math.radians(a) for a in val(p["requirements"], "pan_range_deg"))
    tilt_lo, tilt_hi = (math.radians(a) for a in val(p["requirements"], "tilt_range_deg"))
    hx, hy, hz = s["head_size"]
    mast_h = g["mast_height_above_deck"]
    props = {
        # frames: base_footprint on the floor; base_link at chassis centre
        "base_link_z": chassis_mid,
        # F1: bumper collision boxes (bumper + ultrasonic depth), each end of base_link
        "bumper_coll_x": g["chassis_length"] / 2 + (p["packaging"]["bumper"]["depth"] + p["packaging"]["ultrasonic_envelope"][1]) / 2,
        "bumper_coll_depth": p["packaging"]["bumper"]["depth"] + p["packaging"]["ultrasonic_envelope"][1],
        "bumper_coll_height": p["packaging"]["bumper"]["height"],
        "bumper_coll_z": p["packaging"]["bumper"]["bottom_above_floor"] + p["packaging"]["bumper"]["height"] / 2 - chassis_mid,
        "chassis_length": g["chassis_length"], "chassis_width": g["chassis_width"],
        "chassis_height": g["chassis_height"],
        "wheel_radius": r, "wheel_width": g["wheel_width"],
        "wheel_x": g["wheelbase"] / 2, "wheel_y": g["track_width"] / 2, "wheel_z": r - chassis_mid,
        "wheel_mu": val(p["environment"], "longitudinal_friction_coeff"),
        "wheel_mu2": val(p["environment"], "lateral_friction_coeff"),
        "mast_x": g["mast_x"], "mast_height": mast_h, "mast_radius": s["mast_radius"],
        "deck_z": g["chassis_height"] / 2,
        "pan_lower": pan_lo, "pan_upper": pan_hi,
        "tilt_offset": g["tilt_axis_above_pan"], "tilt_lower": tilt_lo, "tilt_upper": tilt_hi,
        "head_x": hx, "head_y": hy, "head_z": hz,
        "camera_x": s["camera"]["x_on_head"], "camera_width": s["camera"]["width"],
        "camera_height_px": s["camera"]["height"], "camera_hfov": math.radians(s["camera"]["hfov_deg"]),
        "camera_rate": s["camera"]["rate"],
        "thermal_x": s["thermal"]["x_on_head"], "thermal_y": s["thermal"]["y_on_head"],
        "thermal_width": s["thermal"]["width"], "thermal_height_px": s["thermal"]["height"],
        "thermal_hfov": math.radians(s["thermal"]["hfov_deg"]), "thermal_rate": s["thermal"]["rate"],
        "lidar_x": s["lidar"]["x"], "lidar_y": s["lidar"]["y"],
        "lidar_z": g["chassis_height"] / 2 + s["lidar"]["z_above_deck"],
        "lidar_samples": s["lidar"]["samples"], "lidar_fov": math.radians(s["lidar"]["fov_deg"]),
        "lidar_range_min": s["lidar"]["range_min"], "lidar_range_max": s["lidar"]["range_max"],
        "lidar_rate": s["lidar"]["rate"], "lidar_noise": s["lidar"]["noise_std"],
        "imu_x": s["imu"]["x"], "imu_y": s["imu"]["y"],
        "imu_z": -g["chassis_height"] / 2 + s["imu"]["z_above_chassis_bottom"],
        "imu_rate": s["imu"]["rate"], "imu_gyro_noise": s["imu"]["gyro_noise_std"],
        "imu_accel_noise": s["imu"]["accel_noise_std"],
        **cad_inertials(p),
        **payload_props(p, chassis_mid),
    }
    lines = [f'<?xml version="1.0"?>', f"<!-- {HEADER} -->",
             f"<!-- params version {p['meta']['version']} -->",
             '<robot xmlns:xacro="http://www.ros.org/wiki/xacro">']
    for k, v in props.items():
        lines.append(f'  <xacro:property name="{k}" value="{v:.6g}"/>' if isinstance(v, float)
                     else f'  <xacro:property name="{k}" value="{v}"/>')
    lines.append("</robot>")
    return "\n".join(lines) + "\n"


def sim_battery(p: dict) -> str:
    """Simulated battery model (Stage 7, sim-only): pack from battery.*, hotel load from power.hotel_loads, drive power
    coefficients from the Stage 1 phase budget (calculations/results/stage1_results.json, itself generated from this
    YAML): electrical drive W per m/s from the max-speed cruise phase, W per rad/s from the point-turn phase."""
    b, pw = p["battery"], p["power"]
    pack_wh = b["nominal_voltage"] * b["capacity_ah"]
    hotel = sum(pw["hotel_loads"].values())
    st1 = json.loads((ROOT / "calculations/results/stage1_results.json").read_text())["battery_selected"]["budget"]["phases"]
    v_max = pw["duty_profile"]["cruise_max_speed"]["speed"]
    w_turn = pw["duty_profile"]["point_turn"]["yaw_rate"]
    params = {"capacity_wh": round(pack_wh, 2), "usable_fraction": b["usable_fraction"], "nominal_voltage": b["nominal_voltage"],
              "hotel_w": round(hotel, 2),
              "drive_w_per_mps": round(st1["cruise_max_speed"]["P_elec_W"] / v_max, 2),
              "turn_w_per_radps": round(st1["point_turn"]["P_elec_W"] / w_turn, 2),
              "charge_w": round(0.4 * b["nominal_voltage"] * b["capacity_ah"], 2)}   # 0.4 C charge (A)
    body = yaml.safe_dump({"sim_battery": {"ros__parameters": {"use_sim_time": True, **params}}}, sort_keys=False)
    return f"# {HEADER}\n# Sim-only battery model (Stage 7); see tools/gen_params.py sim_battery().\n" + body


def controllers(p: dict) -> str:
    g, sim, req = p["geometry"], p["simulation"], p["requirements"]
    vmax = val(req, "max_speed")
    return f"""# {HEADER}
controller_manager:
  ros__parameters:
    update_rate: {sim['controller_update_rate']}
    use_sim_time: true
    joint_state_broadcaster:
      type: joint_state_broadcaster/JointStateBroadcaster
    diff_drive_controller:
      type: diff_drive_controller/DiffDriveController
    pan_tilt_controller:
      type: position_controllers/JointGroupPositionController

diff_drive_controller:
  ros__parameters:
    use_sim_time: true
    left_wheel_names: [left_front_wheel_joint, left_rear_wheel_joint]
    right_wheel_names: [right_front_wheel_joint, right_rear_wheel_joint]
    wheel_separation: {g['track_width']}
    wheel_radius: {g['wheel_diameter'] / 2}
    wheel_separation_multiplier: {sim['wheel_separation_multiplier']}
    left_wheel_radius_multiplier: {sim['wheel_radius_multiplier']}
    right_wheel_radius_multiplier: {sim['wheel_radius_multiplier']}
    publish_rate: 50.0
    odom_frame_id: odom
    base_frame_id: base_footprint
    enable_odom_tf: false          # robot_localization EKF owns odom -> base_footprint
    open_loop: false
    # Velocity-based odometry: in gz_ros2_control the position-difference twist read ~2.4 % high
    # (results/stage2/ekf_diag notes in docs/decisions.md D-014), which biased the EKF.
    position_feedback: false
    cmd_vel_timeout: {sim['cmd_vel_timeout']}
    pose_covariance_diagonal: [0.001, 0.001, 1000000.0, 1000000.0, 1000000.0, 0.03]
    twist_covariance_diagonal: [0.002, 0.002, 1000000.0, 1000000.0, 1000000.0, 0.03]
    linear.x.max_velocity: {vmax}
    linear.x.min_velocity: {-vmax}
    linear.x.max_acceleration: {val(req, 'max_acceleration')}
    linear.x.max_deceleration: {-p['stability']['max_braking_deceleration']}
    angular.z.max_velocity: {sim['max_angular_speed']}
    angular.z.min_velocity: {-sim['max_angular_speed']}
    angular.z.max_acceleration: {sim['max_angular_acceleration']}
    angular.z.max_deceleration: {-sim['max_angular_acceleration']}

pan_tilt_controller:
  ros__parameters:
    use_sim_time: true
    joints: [pan_joint, tilt_joint]
"""


def flat_lengths(p: dict) -> dict:
    """Geometry + packaging + sensor envelopes flattened to {name: metres} (lists -> _x/_y/_z)."""
    out = {}

    def add(prefix, v):
        if isinstance(v, bool) or isinstance(v, str):
            return
        if isinstance(v, (int, float)):
            out[prefix] = float(v)
        elif isinstance(v, list) and len(v) == 3:
            for axis, x in zip("xyz", v):
                add(f"{prefix}_{axis}", x)
        elif isinstance(v, dict):
            for k, x in v.items():
                add(f"{prefix}_{k}", x)

    for k, v in p["geometry"].items():
        add(k, v)
    for k, v in p["packaging"].items():
        add(k, v)
    add("head_size", p["sensors"]["head_size"])
    s = p["sensors"]
    add("lidar_x", s["lidar"]["x"]); add("lidar_z_above_deck", s["lidar"]["z_above_deck"])
    add("imu_x", s["imu"]["x"]); add("imu_y", s["imu"]["y"])
    add("imu_z_above_chassis_bottom", s["imu"]["z_above_chassis_bottom"])
    add("camera_x_on_head", s["camera"]["x_on_head"])
    add("thermal_x_on_head", s["thermal"]["x_on_head"]); add("thermal_y_on_head", s["thermal"]["y_on_head"])
    g = p["geometry"]
    out["wheel_radius"] = g["wheel_diameter"] / 2
    out["wheel_running_gap"] = (g["track_width"] - g["wheel_width"] - g["chassis_width"]) / 2
    out["deck_height"] = g["ground_clearance"] + g["chassis_height"]
    return out


def equations(p: dict) -> str:
    """SolidWorks external equations file: "name" = value (mm / deg). Global variables only."""
    lines = [f'"{k}" = {v * 1000:.3f}mm' for k, v in flat_lengths(p).items()]
    pan = val(p["requirements"], "pan_range_deg")
    tilt = val(p["requirements"], "tilt_range_deg")
    lines += [f'"pan_min" = {pan[0]}deg', f'"pan_max" = {pan[1]}deg',
              f'"tilt_min" = {tilt[0]}deg', f'"tilt_max" = {tilt[1]}deg']
    return "\n".join(lines) + "\n"   # no comment line: SolidWorks external files are bare equations


def cad_params_json(p: dict) -> str:
    """Same values in metres for the CAD build scripts (cad/scripts read this, never the YAML)."""
    import json
    d, mb = p["drivetrain"], p["mass_budget"]
    # Physical (un-margined) masses for envelope parts; growth margin is a budget allowance, not hardware.
    masses = {
        "battery_pack": mass.battery_mass(p),
        "gearmotor": d["motor"]["mass"],
        "wheel": mass.wheel_mass(p),          # semi-pneumatic tyre + rim (envelope)
        "electronics": mb["items"]["electronics"],
        "lidar": 0.20, "imu": 0.02, "ultrasonic": 0.01,           # A: typical datasheet class
        "pan_tilt_drive": 1.2,                                    # A: pan + tilt servos, slew bearing (fixed part)
        "pan_rotor": 0.3,                                         # A: rotating ring + clock-spring cable wrap
        "battery_connector": 0.05, "pt_cable": 0.06,             # A: SB50-class connector; 8 mm harness + clips
        "lidar_bulkhead": 0.08,                                   # A: M12 receptacle + nut + right-angle plug
        "estop": 0.25, "status_light": 0.12, "antenna": 0.08,     # A: datasheet class (Stage 3 closure additions)
        "charging_contacts": 0.10, "cable_gland": 0.03,
        "cameras_and_light": mb["payload_allocation"]["cameras_and_light"],
        "payload_ballast": mb["payload_allocation"]["spare_capacity"],
    }
    return json.dumps({"_header": HEADER, "version": p["meta"]["version"],
                       "lengths_m": flat_lengths(p), "masses_kg": masses,
                       "budget_total_kg": mass.total(p),
                       "pan_range_deg": val(p["requirements"], "pan_range_deg"),
                       "tilt_range_deg": val(p["requirements"], "tilt_range_deg")}, indent=2) + "\n"


def main() -> int:
    p = load()
    import gen_nav
    outputs = {OUT_XACRO: xacro(p), OUT_CONTROLLERS: controllers(p), OUT_EQUATIONS: equations(p),
               OUT_CAD_JSON: cad_params_json(p), OUT_NAV2: gen_nav.nav2_params(p, HEADER),
               OUT_BATTERY: sim_battery(p),
               }
    mask_pgm, mask_yaml = gen_nav.keepout_mask(HEADER)
    outputs[gen_nav.MAPS / "keepout_mask.pgm"] = mask_pgm
    outputs[gen_nav.MAPS / "keepout_mask.yaml"] = mask_yaml
    check = "--check" in sys.argv
    stale = []
    for path, text in outputs.items():
        current = path.read_text(encoding="utf-8") if path.exists() else None
        if current != text:
            stale.append(path)
            if not check:
                path.parent.mkdir(parents=True, exist_ok=True)
                path.write_text(text, encoding="utf-8", newline="\n")
    for path in stale:
        print(("STALE " if check else "wrote ") + str(path.relative_to(ROOT)))
    if not stale:
        print("all generated files up to date")
    return 1 if (check and stale) else 0


if __name__ == "__main__":
    raise SystemExit(main())
