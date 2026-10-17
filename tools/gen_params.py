"""Generate downstream parameter files from config/robot_params.yaml (single source of truth).

Outputs (all carry a DO-NOT-EDIT header):
  ros2_ws/src/rover_description/urdf/generated_params.xacro   link dims, masses, inertias, sensor poses
  ros2_ws/src/rover_control/config/controllers.yaml            ros2_control controllers
  cad/params/equations.txt                                     SolidWorks linked equations (mm)

Usage:  python tools/gen_params.py [--check]   (--check: fail if any output is out of date)
"""
import math
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))

from calculations import mass, stability  # noqa: E402
from calculations.params import load, val  # noqa: E402

HEADER = "GENERATED from config/robot_params.yaml by tools/gen_params.py - DO NOT EDIT"
OUT_XACRO = ROOT / "ros2_ws/src/rover_description/urdf/generated_params.xacro"
OUT_CONTROLLERS = ROOT / "ros2_ws/src/rover_control/config/controllers.yaml"
OUT_EQUATIONS = ROOT / "cad/params/equations.txt"
OUT_CAD_JSON = ROOT / "cad/params/cad_params.json"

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


def xacro(p: dict) -> str:
    g, s, d = p["geometry"], p["sensors"], p["drivetrain"]
    refs = stability.reference_heights(p)
    lm = link_masses(p)
    r = g["wheel_diameter"] / 2
    chassis_mid = refs["chassis_mid"]
    pan_lo, pan_hi = (math.radians(a) for a in val(p["requirements"], "pan_range_deg"))
    tilt_lo, tilt_hi = (math.radians(a) for a in val(p["requirements"], "tilt_range_deg"))
    hx, hy, hz = s["head_size"]
    mast_h = g["mast_height_above_deck"]
    props = {
        # frames: base_footprint on the floor; base_link at chassis centre
        "base_link_z": chassis_mid,
        "chassis_length": g["chassis_length"], "chassis_width": g["chassis_width"],
        "chassis_height": g["chassis_height"],
        "chassis_mass": lm["chassis"],
        "chassis_cg_z": lm["chassis_cg_z"] - chassis_mid,
        **dict(zip(("chassis_ixx", "chassis_iyy", "chassis_izz"),
                   box_inertia(lm["chassis"], g["chassis_length"], g["chassis_width"], g["chassis_height"]))),
        "wheel_radius": r, "wheel_width": g["wheel_width"],
        "wheel_x": g["wheelbase"] / 2, "wheel_y": g["track_width"] / 2, "wheel_z": r - chassis_mid,
        "wheel_mass": lm["wheel"],
        **dict(zip(("wheel_ixx", "wheel_iyy", "wheel_izz"), cyl_inertia(lm["wheel"], r, g["wheel_width"]))),
        "wheel_mu": val(p["environment"], "longitudinal_friction_coeff"),
        "wheel_mu2": val(p["environment"], "lateral_friction_coeff"),
        "mast_x": g["mast_x"], "mast_height": mast_h, "mast_radius": s["mast_radius"],
        "deck_z": g["chassis_height"] / 2,
        "mast_mass": lm["mast_link"],
        **dict(zip(("mast_ixx", "mast_iyy", "mast_izz"), cyl_inertia(lm["mast_link"], s["mast_radius"], mast_h))),
        "pan_mass": lm["pan_link"], "pan_lower": pan_lo, "pan_upper": pan_hi,
        "tilt_offset": g["tilt_axis_above_pan"], "tilt_lower": tilt_lo, "tilt_upper": tilt_hi,
        "head_x": hx, "head_y": hy, "head_z": hz, "head_mass": lm["head_link"],
        **dict(zip(("head_ixx", "head_iyy", "head_izz"), box_inertia(lm["head_link"], hx, hy, hz))),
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
        "total_mass_check": lm["total"],
    }
    lines = [f'<?xml version="1.0"?>', f"<!-- {HEADER} -->",
             f"<!-- params version {p['meta']['version']} -->",
             '<robot xmlns:xacro="http://www.ros.org/wiki/xacro">']
    for k, v in props.items():
        lines.append(f'  <xacro:property name="{k}" value="{v:.6g}"/>' if isinstance(v, float)
                     else f'  <xacro:property name="{k}" value="{v}"/>')
    lines.append("</robot>")
    return "\n".join(lines) + "\n"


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
    outputs = {OUT_XACRO: xacro(p), OUT_CONTROLLERS: controllers(p), OUT_EQUATIONS: equations(p),
               OUT_CAD_JSON: cad_params_json(p)}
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
