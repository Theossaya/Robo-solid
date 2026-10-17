#!/usr/bin/env python3
"""Stage 5 gate tests on the saved map (AMCL).

  --runs N     N full missions: home -> IP-01..IP-05 -> home staging; arrival error vs ground truth
  --block      blocked-corridor test: a box is spawned across the corridor while heading to IP-01;
               expect a reroute (or a clean failure), never contact
  --dock       DockRobot to the home dock at the end; docking error vs ground truth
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
from nav2_simple_commander.robot_navigator import BasicNavigator, TaskResult
from rclpy.duration import Duration

sys.path.insert(0, str(Path(__file__).resolve().parent))
from nav_common import REPO, GroundTruth, dist_to_box, footprint_points, pose_stamped, stations, wrap  # noqa: E402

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


def go(nav, gt, goal_w, home, timeout_s=600, monitor=None):
    """Navigate to a world pose; return result dict with arrival error vs ground truth."""
    x, y, yaw = goal_w
    t0 = nav.get_clock().now()
    nav.goToPose(pose_stamped(nav, x - home["x"], y - home["y"], wrap(yaw - home["yaw"])))
    min_clear = float("inf")
    path = 0.0
    last = gt.world()
    while not nav.isTaskComplete():
        rclpy.spin_once(nav, timeout_sec=0.1)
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
    if monitor:
        out["min_footprint_clearance_m"] = round(min_clear, 3)
    return out


def dock(nav, gt, home, dock_id="home_dock"):
    """DockRobot (nav2_msgs in Jazzy) through BasicNavigator: navigate to staging, then reverse onto the dock."""
    t0 = nav.get_clock().now()
    nav.dockRobotByID(dock_id, nav_to_dock=True)
    while not nav.isTaskComplete():
        rclpy.spin_once(nav, timeout_sec=0.1)
        if nav.get_clock().now() - t0 > Duration(seconds=900):
            nav.cancelTask()
    res = nav.getResult()
    w = gt.world()
    return {"result": str(res).split(".")[-1], "sim_time_s": round((nav.get_clock().now() - t0).nanoseconds * 1e-9, 1),
            "pos_err_m": round(math.hypot(w[0] - home["x"], w[1] - home["y"]), 4),
            "yaw_err_deg": round(math.degrees(wrap(w[2] - home["yaw"])), 2)}


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--runs", type=int, default=0)
    ap.add_argument("--block", action="store_true")
    ap.add_argument("--dock", action="store_true")
    ap.add_argument("--label", default="gate")
    a, _ = ap.parse_known_args()
    rclpy.init()
    nav = BasicNavigator()
    st = stations()
    home = st["home"]["world"]
    gt = GroundTruth(nav, home)
    nav.setInitialPose(pose_stamped(nav, 0.0, 0.0, 0.0))
    nav.waitUntilNav2Active()
    t_wall = time.time()
    out = {"label": a.label, "runs": []}
    staging = (home["x"] + 0.7, home["y"], home["yaw"])
    for run in range(a.runs):
        legs = {}
        for sid, s in st["stations"].items():
            w = s["world"]
            legs[sid] = go(nav, gt, (w["x"], w["y"], w["yaw"]), home)
            print(f"run {run + 1} {sid}: {legs[sid]['result']} err {legs[sid]['pos_err_m']} m / {legs[sid]['yaw_err_deg']} deg "
                  f"({legs[sid]['sim_time_s']} s)", flush=True)
        legs["HOME"] = go(nav, gt, staging, home)
        out["runs"].append({"run": run + 1, "legs": legs,
                            "all_succeeded": all(l["result"] == "SUCCEEDED" for l in legs.values())})
    if a.block:
        ip1 = st["stations"]["IP-01"]["world"]
        spawned = spawn_block()
        mon = lambda w: dist_to_box(footprint_points(*w), BLOCK["x"], BLOCK["y"], BLOCK["sx"], BLOCK["sy"])  # noqa: E731
        r = go(nav, gt, (ip1["x"], ip1["y"], ip1["yaw"]), home, monitor=mon)
        r["blocker_spawned"] = spawned
        r["graceful"] = r["result"] in ("SUCCEEDED", "FAILED", "CANCELED") and r["min_footprint_clearance_m"] > 0
        out["blocked_path"] = r
        print(f"blocked path: {r}", flush=True)
        out["blocked_return"] = go(nav, gt, staging, home)
    if a.dock:
        out["dock"] = dock(nav, gt, home)
        print(f"dock: {out['dock']}", flush=True)
    n_ok = sum(r["all_succeeded"] for r in out["runs"])
    out["summary"] = {"runs_all_succeeded": f"{n_ok}/{len(out['runs'])}", "wall_time_s": round(time.time() - t_wall)}
    res_dir = REPO / "results/stage5"
    res_dir.mkdir(parents=True, exist_ok=True)
    (res_dir / f"mission_{a.label}.json").write_text(json.dumps(out, indent=2))
    print(f"MISSION DONE {out['summary']}", flush=True)
    nav.destroy_node()
    rclpy.shutdown()


if __name__ == "__main__":
    main()
