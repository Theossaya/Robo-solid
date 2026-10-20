#!/usr/bin/env python3
"""Stage 5 gate tests on the saved map (AMCL).

  --runs N     N full missions: home -> IP-01..IP-05 -> home staging; arrival error vs ground truth
  --block      blocked-corridor test: a box is spawned across the corridor while heading to stations.blocked_path_goal;
               expect a reroute (or a clean failure), never contact
  --dock       DockRobot to the home dock at the end; docking error vs ground truth
  --dock-cycles N  isolated docking test from the docked start: drive to staging, dock, N times; logs the trajectory
Results: results/stage5/mission_<label>.json
"""
import argparse
import json
import math
import subprocess
import sys
import time
from pathlib import Path

import rclpy
import rclpy.parameter
import yaml
from nav2_simple_commander.robot_navigator import BasicNavigator, TaskResult
from rclpy.duration import Duration

sys.path.insert(0, str(Path(__file__).resolve().parent))
from nav_common import REPO, AmclPose, DockAligner, GroundTruth, dist_to_box, footprint_points, pose_stamped, stations, wrap  # noqa: E402

# Ground-truth contact check, per robot charging contact (robot_params packaging.charging_contacts, CAD): the contact must
# overlap its dock pad laterally and sit within DOCK_TRAVEL of its nominal docked position along the docking axis
# (spring travel of the dock pads, engineering assumption A, from stations.yaml home_dock.contact_pads.travel).
BLOCK = {"x": 5.0, "y": 3.55, "sx": 0.40, "sy": 1.30, "sz": 0.60}     # world; spans the corridor (y 2.925..4.2)


def spawn_block():
    sdf = (f"<sdf version='1.9'><model name='blocker'><static>true</static><link name='l'>"
           f"<collision name='c'><geometry><box><size>{BLOCK['sx']} {BLOCK['sy']} {BLOCK['sz']}</size></box></geometry></collision>"
           f"<visual name='v'><geometry><box><size>{BLOCK['sx']} {BLOCK['sy']} {BLOCK['sz']}</size></box></geometry>"
           f"<material><ambient>0.9 0.2 0.1 1</ambient><diffuse>0.9 0.2 0.1 1</diffuse></material></visual></link></model></sdf>")
    req = f'sdf: "{sdf}" pose: {{position: {{x: {BLOCK["x"]}, y: {BLOCK["y"]}, z: {BLOCK["sz"] / 2}}}}} name: "blocker"'
    r = subprocess.run(["gz", "service", "-s", "/world/industrial_plant/create", "--reqtype", "gz.msgs.EntityFactory",
                        "--reptype", "gz.msgs.Boolean", "--timeout", "5000", "--req", req], capture_output=True, text=True)
    return "true" in r.stdout


def loc_err(gt, amcl):
    g, a = gt.world(), amcl.world() if amcl else None
    return math.hypot(a[0] - g[0], a[1] - g[1]) if (g and a) else None


def go(nav, gt, goal_w, home, timeout_s=600, monitor=None, amcl=None):
    """Navigate to a world pose; return result dict with arrival error vs ground truth and AMCL error vs ground truth."""
    x, y, yaw = goal_w
    t0 = nav.get_clock().now()
    nav.goToPose(pose_stamped(nav, x - home["x"], y - home["y"], wrap(yaw - home["yaw"])))
    min_clear = float("inf")
    path = 0.0
    last = gt.world()
    max_loc = 0.0
    while not nav.isTaskComplete():
        rclpy.spin_once(nav, timeout_sec=0.1)
        e = loc_err(gt, amcl)
        if e is not None:
            max_loc = max(max_loc, e)
        w = gt.world()
        if w and last:
            path += math.hypot(w[0] - last[0], w[1] - last[1])
        last = w
        if monitor and w:
            min_clear = min(min_clear, monitor(w))
        if nav.get_clock().now() - t0 > Duration(seconds=timeout_s):
            nav.cancelTask()
    res = nav.getResult()
    w = gt.world()
    out = {"goal_world": [x, y, round(yaw, 4)], "result": str(res).split(".")[-1],
           "sim_time_s": round((nav.get_clock().now() - t0).nanoseconds * 1e-9, 1), "path_m": round(path, 2),
           "pos_err_m": round(math.hypot(w[0] - x, w[1] - y), 4), "yaw_err_deg": round(math.degrees(wrap(w[2] - yaw)), 2)}
    if amcl:
        e = loc_err(gt, amcl)
        out["amcl_err_end_m"] = None if e is None else round(e, 4)
        out["amcl_err_max_m"] = round(max_loc, 4)
    if monitor:
        out["min_footprint_clearance_m"] = round(min_clear, 3)
    return out


def dock_recorder(nav):
    """Latest command, dock detection, filtered dock pose and odometry, for the docking trajectory log."""
    from geometry_msgs.msg import PoseStamped, TwistStamped
    from nav_msgs.msg import Odometry
    rec = {}
    nav.create_subscription(TwistStamped, "/cmd_vel", lambda m: rec.__setitem__("m", m), 10)
    nav.create_subscription(PoseStamped, "/detected_dock_pose", lambda m: rec.__setitem__("det", m), 10)
    nav.create_subscription(PoseStamped, "/filtered_dock_pose", lambda m: rec.__setitem__("filt", m), 10)
    nav.create_subscription(Odometry, "/odometry/filtered", lambda m: rec.__setitem__("odom", m.pose), 10)
    return rec


def contact_check(ax, lat, dyaw):
    """Each robot contact (base frame (-cx, +-cy)) vs its pad, in the dock frame (x along the robot's docked heading)."""
    cc = yaml.safe_load((REPO / "config/robot_params.yaml").read_text())["packaging"]
    g = yaml.safe_load((REPO / "config/robot_params.yaml").read_text())["geometry"]
    c = cc["charging_contacts"]
    cx = g["chassis_length"] / 2 + cc["bumper"]["depth"] + c["protrusion"]
    pads = stations()["home_dock"]["contact_pads"]
    res = []
    for sy in (1, -1):
        px = ax + math.cos(dyaw) * -cx - math.sin(dyaw) * sy * c["y"]
        py = lat + math.sin(dyaw) * -cx + math.cos(dyaw) * sy * c["y"]
        d_ax, d_lat = px + cx, py - sy * pads["y"]
        ok = abs(d_ax) <= pads["travel"] and abs(d_lat) <= (c["width"] + pads["width"]) / 2
        res.append({"side": "left" if sy > 0 else "right", "axial_m": round(d_ax, 4), "lateral_m": round(d_lat, 4), "ok": ok})
    return res


def prealign(nav, aligner, tries=3):
    """Dock-relative staging: correct the staging pose from the dock detection until on the dock axis (D-080)."""
    log = []
    for _ in range(tries):
        t0 = nav.get_clock().now()
        while aligner.offset() is None and nav.get_clock().now() - t0 < Duration(seconds=3.0):
            rclpy.spin_once(nav, timeout_sec=0.1)
        o = aligner.offset()
        log.append(None if o is None else [round(o[0], 3), round(math.degrees(o[1]), 1), round(o[2], 3)])
        if o is None or aligner.aligned():
            break
        goal = aligner.staging_goal(nav)
        if goal is None:
            break
        nav.goToPose(goal)
        while not nav.isTaskComplete():
            rclpy.spin_once(nav, timeout_sec=0.1)
    # heading trim: a staging goal only gets within Nav2's yaw tolerance (5.7 deg), and the reversing approach does not
    # remove it; spin in place by the measured heading error (small spin -> ~0.21 m/rad sideways pivot drift, D-061)
    for _ in range(2):
        o = aligner.offset()
        if o is None or abs(o[1]) <= math.radians(2.0):
            break
        nav.spin(spin_dist=-o[1], time_allowance=20)
        while not nav.isTaskComplete():
            rclpy.spin_once(nav, timeout_sec=0.1)
        t0 = nav.get_clock().now()
        while nav.get_clock().now() - t0 < Duration(seconds=1.0):
            rclpy.spin_once(nav, timeout_sec=0.1)
        o2 = aligner.offset()
        log.append(["trim"] + (None if o2 is None else [round(o2[0], 3), round(math.degrees(o2[1]), 1), round(o2[2], 3)]))
    return log


def dock(nav, gt, home, dock_id="home_dock", nav_to_dock=True, amcl=None, cmd=None, aligner=None):
    """DockRobot (nav2_msgs in Jazzy) through BasicNavigator: navigate to staging, then reverse onto the dock.
    With an aligner, the staging pose is first corrected from the dock detection (prealign).
    With amcl/cmd given, the trajectory (ground truth, AMCL, command) is sampled every 0.5 s of sim time."""
    align_log = prealign(nav, aligner) if aligner else None
    t0 = nav.get_clock().now()
    nav.dockRobotByID(dock_id, nav_to_dock=nav_to_dock and not (align_log and align_log[-1] is not None))
    traj, next_t = [], 0.0
    while not nav.isTaskComplete():
        rclpy.spin_once(nav, timeout_sec=0.1)
        t = (nav.get_clock().now() - t0).nanoseconds * 1e-9
        if cmd is not None and t >= next_t:
            next_t = t + 0.5
            g, a, c = gt.world(), amcl.world() if amcl else None, cmd.get("m")
            pose2 = lambda m: [round(m.pose.position.x, 3), round(m.pose.position.y, 3),  # noqa: E731
                               round(2 * math.atan2(m.pose.orientation.z, m.pose.orientation.w), 3)]
            o = cmd.get("odom")
            traj.append({"t": round(t, 1), "gt": [round(v, 3) for v in g] if g else None,
                         "amcl": [round(v, 3) for v in a] if a else None,
                         "cmd": [round(c.twist.linear.x, 3), round(c.twist.angular.z, 3)] if c else None,
                         # detection in base_footprint, filtered dock pose and robot pose in odom (docking debug)
                         "det_base": pose2(cmd["det"]) if "det" in cmd else None,
                         "filt_odom": pose2(cmd["filt"]) if "filt" in cmd else None,
                         "odom": pose2(o) if o else None})
        if t > 900:
            nav.cancelTask()
    res = nav.getResult()
    w = gt.world()
    out = {"result": str(res).split(".")[-1], "sim_time_s": round((nav.get_clock().now() - t0).nanoseconds * 1e-9, 1),
           "pos_err_m": round(math.hypot(w[0] - home["x"], w[1] - home["y"]), 4),
           "yaw_err_deg": round(math.degrees(wrap(w[2] - home["yaw"])), 2)}
    ax = (w[0] - home["x"]) * math.cos(home["yaw"]) + (w[1] - home["y"]) * math.sin(home["yaw"])
    lat = -(w[0] - home["x"]) * math.sin(home["yaw"]) + (w[1] - home["y"]) * math.cos(home["yaw"])
    out["axial_err_m"], out["lateral_err_m"] = round(ax, 4), round(lat, 4)
    out["contacts"] = contact_check(ax, lat, wrap(w[2] - home["yaw"]))
    if align_log is not None:
        out["prealign_lat_hdg_dist"] = align_log
    out["contact_gt"] = all(c["ok"] for c in out["contacts"])
    if traj:
        out["trajectory"] = traj
    return out


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--runs", type=int, default=0)
    ap.add_argument("--block", action="store_true")
    ap.add_argument("--dock", action="store_true")
    ap.add_argument("--dock-cycles", type=int, default=0)
    ap.add_argument("--dock-each", action="store_true", help="dock at the end of every mission run")
    ap.add_argument("--label", default="gate")
    a, _ = ap.parse_known_args()
    rclpy.init()
    nav = BasicNavigator()
    # Sim time for every duration and timeout: BasicNavigator defaults to wall time, so the recorded "sim_time_s"
    # values before 2026-10-20 were wall-clock seconds, and a WSL clock jump (host sleep) broke a gate run (D-082)
    nav.set_parameters([rclpy.parameter.Parameter("use_sim_time", value=True)])
    st = stations()
    home = st["home"]["world"]
    gt = GroundTruth(nav, home)
    amcl = AmclPose(nav, home)
    aligner = DockAligner(nav, st["home_dock"].get("staging_offset", 0.7))
    nav.setInitialPose(pose_stamped(nav, 0.0, 0.0, 0.0))
    nav.waitUntilNav2Active()
    t_wall = time.time()
    out = {"label": a.label, "runs": []}
    so = st["home_dock"].get("staging_offset", 0.7)
    staging = (home["x"] + so * math.cos(home["yaw"]), home["y"] + so * math.sin(home["yaw"]), home["yaw"])
    for run in range(a.runs):
        legs = {}
        for sid in st["mission_order"]:
            w = st["stations"][sid]["world"]
            legs[sid] = go(nav, gt, (w["x"], w["y"], w["yaw"]), home, amcl=amcl)
            print(f"run {run + 1} {sid}: {legs[sid]['result']} err {legs[sid]['pos_err_m']} m / {legs[sid]['yaw_err_deg']} deg "
                  f"({legs[sid]['sim_time_s']} s) amcl err {legs[sid]['amcl_err_end_m']} m, max {legs[sid]['amcl_err_max_m']} m", flush=True)
        legs["HOME"] = go(nav, gt, staging, home, amcl=amcl)
        rec = {"run": run + 1, "legs": legs, "all_succeeded": all(l["result"] == "SUCCEEDED" for l in legs.values())}
        if a.dock_each:
            if "dock_rec" not in locals():
                dock_rec = dock_recorder(nav)
            rec["dock"] = dock(nav, gt, home, amcl=amcl, cmd=dock_rec, aligner=aligner)
            d = rec["dock"]
            print(f"dock after run {run + 1}: {d['result']} err {d['pos_err_m']} m / {d['yaw_err_deg']} deg (axial "
                  f"{d['axial_err_m']}, lateral {d['lateral_err_m']}, contact {d['contact_gt']}) ({d['sim_time_s']} s)", flush=True)
        out["runs"].append(rec)
    if a.block:
        tgt = st["stations"][st["blocked_path_goal"]]["world"]
        spawned = spawn_block()
        mon = lambda w: dist_to_box(footprint_points(*w), BLOCK["x"], BLOCK["y"], BLOCK["sx"], BLOCK["sy"])  # noqa: E731
        r = go(nav, gt, (tgt["x"], tgt["y"], tgt["yaw"]), home, monitor=mon, amcl=amcl)
        r["goal_station"] = st["blocked_path_goal"]
        r["blocker_spawned"] = spawned
        r["graceful"] = r["result"] in ("SUCCEEDED", "FAILED", "CANCELED") and r["min_footprint_clearance_m"] > 0
        out["blocked_path"] = r
        print(f"blocked path: {r}", flush=True)
        out["blocked_return"] = go(nav, gt, staging, home, amcl=amcl)
    if a.dock_cycles:
        cmd = dock_recorder(nav)
        out["dock_cycles"] = []
        for i in range(a.dock_cycles):
            stage = go(nav, gt, staging, home, amcl=amcl)
            d = dock(nav, gt, home, nav_to_dock=False, amcl=amcl, cmd=cmd, aligner=aligner)
            out["dock_cycles"].append({"cycle": i + 1, "to_staging": stage, "dock": d})
            print(f"dock cycle {i + 1}: staging {stage['result']} err {stage['pos_err_m']} m (amcl {stage['amcl_err_end_m']} m); "
                  f"dock {d['result']} err {d['pos_err_m']} m / {d['yaw_err_deg']} deg (axial {d['axial_err_m']}, lateral "
                  f"{d['lateral_err_m']}, contact {d['contact_gt']}) ({d['sim_time_s']} s)", flush=True)
    if a.dock:
        out["dock"] = dock(nav, gt, home, aligner=aligner)
        print(f"dock: {out['dock']}", flush=True)
    n_ok = sum(r["all_succeeded"] for r in out["runs"])
    out["summary"] = {"runs_all_succeeded": f"{n_ok}/{len(out['runs'])}", "wall_time_s": round(time.time() - t_wall)}
    docks = [r["dock"] for r in out["runs"] if "dock" in r] + [c["dock"] for c in out.get("dock_cycles", [])]
    if "dock" in out:
        docks.append(out["dock"])
    if docks:
        out["summary"]["dock_contact_gt"] = f"{sum(d['contact_gt'] for d in docks)}/{len(docks)}"
    res_dir = REPO / "results/stage5"
    res_dir.mkdir(parents=True, exist_ok=True)
    (res_dir / f"mission_{a.label}.json").write_text(json.dumps(out, indent=2))
    print(f"MISSION DONE {out['summary']}", flush=True)
    nav.destroy_node()
    rclpy.shutdown()


if __name__ == "__main__":
    main()
