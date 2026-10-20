"""Generate Nav2 and SLAM Toolbox parameter files (Stage 5) from robot_params.yaml + the CAD envelope.

Templates are the files shipped with ROS 2 Jazzy (copied verbatim into rover_navigation/config/templates/);
this module patches them, so every change against the stock configuration is explicit here.
Called from tools/gen_params.py.
"""
import copy
import json
import math
from pathlib import Path

import yaml

ROOT = Path(__file__).resolve().parents[1]
TPL = ROOT / "ros2_ws/src/rover_navigation/config/templates"
CAD = ROOT / "cad/exports/mass_properties.json"
STATIONS = ROOT / "ros2_ws/src/rover_navigation/config/stations.yaml"


def footprint(p: dict) -> list:
    """Rectangle around the CAD bounding box (x/y extents of the whole robot incl. bumpers and sensors) + padding (F2)."""
    b = json.loads(CAD.read_text())["bbox_m"]
    pad = p["navigation"]["footprint_padding"]
    x0, x1 = b["x"][0] - pad, b["x"][1] + pad
    y0, y1 = b["y"][0] - pad, b["y"][1] + pad
    return [[round(x1, 3), round(y1, 3)], [round(x1, 3), round(y0, 3)], [round(x0, 3), round(y0, 3)], [round(x0, 3), round(y1, 3)]]


def grow(poly, m):
    return [[round(x + (m if x > 0 else -m), 3), round(y + (m if y > 0 else -m), 3)] for x, y in poly]


def fp_str(poly):
    return "[" + ", ".join(f"[{x}, {y}]" for x, y in poly) + "]"


def nav2_params(p: dict, header: str) -> str:
    n, req, sim = p["navigation"], p["requirements"], p["simulation"]
    v_insp = req["inspection_speed"]["value"]
    fp = footprint(p)
    d = yaml.safe_load((TPL / "nav2_params_jazzy_1.3.13.yaml").read_text())
    for node in d.values():                                     # everything on sim time
        node.setdefault("ros__parameters", {})["use_sim_time"] = True
    for node in ("controller_server", "behavior_server", "velocity_smoother", "collision_monitor", "docking_server"):
        d[node]["ros__parameters"]["enable_stamped_cmd_vel"] = True    # diff_drive_controller takes TwistStamped

    a = d["amcl"]["ros__parameters"]
    a.update({"alpha1": 0.1, "alpha2": 0.1, "alpha3": 0.1, "alpha4": 0.1, "laser_max_range": p["sensors"]["lidar"]["range_max"],
              "laser_min_range": p["sensors"]["lidar"]["range_min"], "max_beams": n["amcl_max_beams"],
              "update_min_d": 0.10, "update_min_a": 0.10, "set_initial_pose": True,
              "initial_pose": {"x": 0.0, "y": 0.0, "z": 0.0, "yaw": 0.0}})    # map origin = home pose (SLAM started there)
    a.update({k: n["amcl_laser"][k] for k in ("sigma_hit", "z_hit", "z_rand")})
    if n["amcl_motion_model"] == "omni":
        # Omni model: alpha1 sets translation AND strafe noise from rotation, the diff model has no strafe term.
        # A skid-steer turning about an offset centre moves sideways by ~offset per radian (Stage 5 spin test).
        a.update({"robot_model_type": "nav2_amcl::OmniMotionModel", "alpha1": round(n["amcl_rot_to_trans_sd_per_rad"] ** 2, 4),
                  "alpha2": 0.1, "alpha3": 0.1, "alpha4": 0.1, "alpha5": 0.05})

    c = d["controller_server"]["ros__parameters"]
    # Not in the Jazzy template, so it defaulted to "odom" (no publisher): RPP then saw zero speed and its
    # accel-limited rotate-to-heading stayed at max_angular_accel * dt = 0.075 rad/s (smoke mission 3)
    c["odom_topic"] = "/odometry/filtered"
    # PoseProgressChecker also counts rotation: SimpleProgressChecker aborted legs that had arrived and were
    # rotating to the final heading (first Stage 5 mapping run)
    c["progress_checker"] = {"plugin": "nav2_controller::PoseProgressChecker", "required_movement_radius": 0.25,
                             "required_movement_angle": 0.5, "movement_time_allowance": n["progress_timeout"]}
    c["general_goal_checker"].update({"xy_goal_tolerance": n["goal_xy_tolerance"], "yaw_goal_tolerance": n["goal_yaw_tolerance"]})
    c["FollowPath"] = {
        "plugin": "nav2_regulated_pure_pursuit_controller::RegulatedPurePursuitController",
        "desired_linear_vel": v_insp, "lookahead_dist": 0.6, "min_lookahead_dist": 0.3, "max_lookahead_dist": 0.9,
        "lookahead_time": 1.5, "rotate_to_heading_angular_vel": n["rotate_to_heading_angular_vel"],
        "transform_tolerance": n["transform_tolerance"], "use_velocity_scaled_lookahead_dist": True,
        "min_approach_linear_velocity": 0.05, "approach_velocity_scaling_dist": 0.6,
        "use_collision_detection": True, "max_allowed_time_to_collision_up_to_carrot": 1.0,
        "use_regulated_linear_velocity_scaling": True, "use_cost_regulated_linear_velocity_scaling": True,
        "regulated_linear_scaling_min_radius": 0.9, "regulated_linear_scaling_min_speed": 0.15,
        "use_fixed_curvature_lookahead": False, "curvature_lookahead_dist": 0.6,
        "use_rotate_to_heading": True, "allow_reversing": False, "rotate_to_heading_min_angle": 0.785,
        "max_angular_accel": sim["max_angular_acceleration"], "max_robot_pose_search_dist": 10.0,
        "interpolate_curvature_after_goal": False, "cost_scaling_dist": 0.6, "cost_scaling_gain": 1.0,
        "inflation_cost_scaling_factor": n["cost_scaling_factor"]}

    for cm in ("local_costmap", "global_costmap"):
        cp = d[cm][cm]["ros__parameters"]
        cp.pop("robot_radius", None)
        cp["footprint"] = fp_str(fp)
        cp["footprint_padding"] = 0.0
        cp["resolution"] = n["costmap_resolution"]
        cp["robot_base_frame"] = "base_footprint"
        cp["transform_tolerance"] = n["transform_tolerance"]
        cp["inflation_layer"].update({"inflation_radius": n["inflation_radius"], "cost_scaling_factor": n["cost_scaling_factor"]})
        layer = "voxel_layer" if "voxel_layer" in cp else "obstacle_layer"
        if layer == "voxel_layer":                              # 2D lidar: a plain obstacle layer is enough
            cp["plugins"] = [x if x != "voxel_layer" else "obstacle_layer" for x in cp["plugins"]]
            cp.pop("voxel_layer")
        cp["obstacle_layer"] = {"plugin": "nav2_costmap_2d::ObstacleLayer", "enabled": True, "observation_sources": "scan",
                                "scan": {"topic": "/scan", "max_obstacle_height": 2.0, "clearing": True, "marking": True,
                                         "data_type": "LaserScan", "raytrace_max_range": 8.0, "raytrace_min_range": 0.0,
                                         "obstacle_max_range": 6.0, "obstacle_min_range": 0.0}}
    lc = d["local_costmap"]["local_costmap"]["ros__parameters"]
    size = int(round(n["local_costmap_size"]))      # Jazzy declares width/height as INTEGER metres (a float aborts the node)
    lc.update({"width": size, "height": size, "global_frame": "odom"})
    gc = d["global_costmap"]["global_costmap"]["ros__parameters"]
    gc["track_unknown_space"] = True
    # Keepout zones (D-084): mask published by filter_mask_server, described by costmap_filter_info_server (nav.launch.py)
    for cmp in (lc, gc):
        cmp["filters"] = ["keepout_filter"]
        cmp["keepout_filter"] = {"plugin": "nav2_costmap_2d::KeepoutFilter", "enabled": True,
                                 "filter_info_topic": "/costmap_filter_info"}
    d["costmap_filter_info_server"] = {"ros__parameters": {"use_sim_time": True, "type": 0, "filter_info_topic": "/costmap_filter_info",
                                                           "mask_topic": "/keepout_filter_mask", "base": 0.0, "multiplier": 1.0}}
    # yaml_filename is set (absolute, installed share path) by nav.launch.py only: a relative value here won
    d["filter_mask_server"] = {"ros__parameters": {"use_sim_time": True, "frame_id": "map", "topic_name": "/keepout_filter_mask"}}

    d["planner_server"]["ros__parameters"]["GridBased"].update({"allow_unknown": True, "tolerance": 0.25})
    d["bt_navigator"]["ros__parameters"]["robot_base_frame"] = "base_footprint"
    d["bt_navigator"]["ros__parameters"]["odom_topic"] = "/odometry/filtered"
    # 20 ms (template) expired while the planner acknowledged a replanning goal under load: IP-01 aborted (smoke 6)
    d["bt_navigator"]["ros__parameters"]["default_server_timeout"] = n["bt_server_timeout_ms"]
    # Lifecycle-manager bonds use the wall clock; a CPU stall of > 4 s (default) made both managers shut Nav2 down
    # (gate attempt 2). nav2_bringup does not pass this file to the managers, so nav.launch.py reads the value from
    # here and sets it with a scoped SetParameter.
    for lm in ("lifecycle_manager_navigation", "lifecycle_manager_localization"):
        d.setdefault(lm, {})["ros__parameters"] = {"use_sim_time": True, "bond_timeout": n["lifecycle_bond_timeout_s"]}

    vs = d["velocity_smoother"]["ros__parameters"]
    vs.update({"max_velocity": [n["max_linear_vel"], 0.0, n["max_angular_vel"]],
               "min_velocity": [-n["max_linear_vel"], 0.0, -n["max_angular_vel"]],
               "max_accel": [req["max_acceleration"]["value"], 0.0, sim["max_angular_acceleration"]],
               "max_decel": [-p["stability"]["max_braking_deceleration"], 0.0, -sim["max_angular_acceleration"]],
               "odom_topic": "/odometry/filtered"})

    cmn, mon = n["collision_monitor"], d["collision_monitor"]["ros__parameters"]
    mon.update({"base_frame_id": "base_footprint", "transform_tolerance": n["transform_tolerance"], "cmd_vel_in_topic": "cmd_vel_smoothed", "cmd_vel_out_topic": "cmd_vel",
                "polygons": ["StopZone", "SlowdownZone", "FootprintApproach"],
                "StopZone": {"type": "polygon", "action_type": "stop", "points": fp_str(grow(fp, cmn["stop_margin"])),
                             "min_points": 4, "visualize": True, "enabled": True},
                "SlowdownZone": {"type": "polygon", "action_type": "slowdown", "points": fp_str(grow(fp, cmn["slowdown_margin"])),
                                 "slowdown_ratio": cmn["slowdown_ratio"], "min_points": 4, "visualize": True, "enabled": True},
                "observation_sources": ["scan"],
                "scan": {"type": "scan", "topic": "/scan", "enabled": True}})
    mon["FootprintApproach"].update({"time_before_collision": cmn["approach_time"], "footprint_topic": "/local_costmap/published_footprint"})

    # Spin behaviour (used for recoveries and the pre-dock heading trim): ending a small spin at the 0.4 rad/s template
    # minimum overshot by ~5 deg (~0.2 s command latency at RTF ~0.45); 0.1 rad/s keeps it near 1 deg (D-083)
    d["behavior_server"]["ros__parameters"]["min_rotational_vel"] = n["spin_min_rotational_vel"]
    # ...and the real cause: Spin planned its stop at 3.2 rad/s^2 while the velocity smoother downstream allows only
    # 1.5, so every stop was stretched (+7..10 deg on a 3-6 deg trim). Keep Spin inside the smoother's limits.
    d["behavior_server"]["ros__parameters"].update({"rotational_acc_lim": n["spin_rotational_acc_lim"],
                                                    "max_rotational_vel": n["spin_max_rotational_vel"]})

    dk = d["docking_server"]["ros__parameters"]
    st = yaml.safe_load(STATIONS.read_text()) if STATIONS.exists() else None
    dk.update({"base_frame": "base_footprint", "dock_backwards": True,     # charging contacts are on the rear bumper
               # pushing against the dock for the 60 s default made the wheels slip and odometry drift by metres
               "dock_approach_timeout": n["dock_detection"]["approach_timeout_s"]})
    # Backward-docking convention (opennav_docking 1.3.13): the dock pose points from staging INTO the dock (robot
    # docked heading + pi). The server projects its control target 0.25 m along that yaw (past the plates) and flips the
    # target yaw back by pi. With the dock yaw = robot heading, the target landed 0.25 m in front of the dock and the
    # robot spun at the control-law singularity (isolated dock test, 3/3 failed). Staging stays 0.7 m out, robot facing out.
    dk["simple_charging_dock"].update({"staging_x_offset": -(st["home_dock"]["staging_offset"] if st else 0.7),
                                       "staging_yaw_offset": math.pi,
                                       "docking_threshold": n["dock_detection"]["docking_threshold_m"]})
    # F5: the dock pose comes from the LiDAR target (dock_detector.py), which already publishes it in the convention
    # above, so all detection offsets are zero. Without it, docking used the AMCL pose and stopped 0.19 m short
    # after a mission (Stage 5 gate).
    dk["simple_charging_dock"].update({"use_external_detection_pose": n["dock_detection"]["enabled"],
                                       "external_detection_timeout": n["dock_detection"]["timeout_s"],
                                       "external_detection_translation_x": 0.0, "external_detection_translation_y": 0.0,
                                       "external_detection_rotation_roll": 0.0, "external_detection_rotation_pitch": 0.0,
                                       "external_detection_rotation_yaw": 0.0,
                                       # docked = contacts closed: charging current on /battery_state (sim: sim_charger.py)
                                       "use_battery_status": n["dock_detection"]["use_charge_detection"],
                                       "charging_threshold": 0.5})
    if st:
        h = st["home_dock"]["map"]
        dk["docks"] = ["home_dock"]
        dk["home_dock"] = {"type": "simple_charging_dock", "frame": "map",
                           "pose": [h["x"], h["y"], round(math.atan2(math.sin(h["yaw"] + math.pi), math.cos(h["yaw"] + math.pi)), 6)]}
    dk["controller"].update({"v_linear_min": 0.08, "v_linear_max": 0.15,
                             # heading gain: final yaw at the pads <= ~1 deg in the offline replica (tools/dock_law_check.py)
                             "k_phi": n["dock_detection"]["controller_k_phi"]})

    # SLAM Toolbox reads its block from this same file (nav2_bringup slam_launch.py passes params_file through)
    d["slam_toolbox"] = yaml.safe_load(slam_params(p, header))["slam_toolbox"]

    return f"# {header}\n# Template: templates/nav2_params_jazzy_1.3.13.yaml (ROS 2 Jazzy). Changes are in tools/gen_nav.py.\n" + \
        yaml.safe_dump(d, sort_keys=False, default_flow_style=None, width=140)


def slam_params(p: dict, header: str) -> str:
    d = yaml.safe_load((TPL / "slam_online_async_jazzy.yaml").read_text())
    s = d["slam_toolbox"]["ros__parameters"]
    s.update({"use_sim_time": True, "base_frame": "base_footprint", "odom_frame": "odom", "map_frame": "map",
              "scan_topic": "/scan", "mode": "mapping", "resolution": p["navigation"]["slam_resolution"],
              "max_laser_range": p["sensors"]["lidar"]["range_max"], "minimum_travel_distance": 0.2,
              "minimum_travel_heading": 0.2, "map_update_interval": 5.0, "throttle_scans": 2,
              "transform_timeout": 0.5, "tf_buffer_duration": 30.0})
    return f"# {header}\n# Template: templates/slam_online_async_jazzy.yaml. Changes are in tools/gen_nav.py.\n" + \
        yaml.safe_dump(d, sort_keys=False, default_flow_style=None, width=140)


MAPS = ROOT / "ros2_ws/src/rover_navigation/maps"


def keepout_mask(header: str) -> tuple:
    """Nav2 KeepoutFilter mask on the SLAM map's grid: plain PGM (P2) text + map_server yaml text.
    Keepout zones come from stations.yaml (tools/gen_world.py KEEPOUT_W); black (0) = keep out, white (254) = free."""
    meta = yaml.safe_load((MAPS / "industrial_plant.yaml").read_text())
    raw = (MAPS / meta["image"]).read_bytes()
    fields, i = [], 0
    while len(fields) < 4:                                      # P5 header: magic, width, height, maxval
        while raw[i:i + 1].isspace():
            i += 1
        if raw[i:i + 1] == b"#":
            while raw[i:i + 1] != b"\n":
                i += 1
            continue
        j = i
        while not raw[j:j + 1].isspace():
            j += 1
        fields.append(raw[i:j].decode())
        i = j
    w, h = int(fields[1]), int(fields[2])
    res, (ox, oy, _) = meta["resolution"], meta["origin"]
    zones = (yaml.safe_load(STATIONS.read_text()) or {}).get("keepout_zones", []) if STATIONS.exists() else []
    rows = []
    for r in range(h):                                          # image row 0 = top (max y)
        y = oy + (h - 1 - r + 0.5) * res
        row = []
        for c in range(w):
            x = ox + (c + 0.5) * res
            inside = any(z["map"]["x"][0] <= x <= z["map"]["x"][1] and z["map"]["y"][0] <= y <= z["map"]["y"][1] for z in zones)
            row.append("0" if inside else "254")
        rows.append(" ".join(row))
    pgm = f"P2\n# {header}\n{w} {h}\n255\n" + "\n".join(rows) + "\n"
    yml = (f"# {header}\n# Keepout zones: stations.yaml keepout_zones (tools/gen_world.py). Same grid as industrial_plant.yaml.\n"
           f"image: keepout_mask.pgm\nmode: trinary\nresolution: {res}\norigin: [{ox}, {oy}, 0]\nnegate: 0\n"
           f"occupied_thresh: 0.65\nfree_thresh: 0.196\n")
    return pgm, yml
