#!/usr/bin/env python3
"""Targeted keepout verification (D-105, rule 4). Needs nav.launch.py (amcl) running.

Zones: stations.yaml keepout_zones (equipment-cluster passages, tools/wsl/derive_keepouts.py).
1. Planner (compute_path_to_pose with an explicit start): for start/goal pairs whose shortest route crosses a zone,
   pass = a path exists (alternative route) and no path pose lies inside any zone.
2. Drives (ground truth): IP-03, then between the pumps (shortest route: the P101 / V201 passage), then north of the
   cluster (shortest route: the P102 / V201 passage), then back to IP-03; pass per drive = SUCCEEDED, the robot centre never inside a zone and the footprint never overlapping one.
   Records the minimum footprint clearance to the pumps / vessel and to the zones.
Writes results/stage7/keepout_test.json.
"""
import json
import math
import os
import sys
import time
from pathlib import Path

import rclpy
import rclpy.parameter
from geometry_msgs.msg import PoseStamped
from nav2_msgs.action import ComputePathToPose
from nav2_simple_commander.robot_navigator import BasicNavigator
from rclpy.action import ActionClient

sys.path.insert(0, str(Path(__file__).absolute().parent))
from mission_test import go  # noqa: E402
from nav_common import AmclPose, GroundTruth, dist_to_box, footprint_points, pose_stamped, stations, wait_nav2_ready, wrap  # noqa: E402

REPO = Path(os.environ.get("ROVER_REPO", "/mnt/c/Users/Blue/Robo-solid"))
OBST = {"pump_p101": (6.0, 6.5, 1.0, 0.6), "pump_p102": (6.0, 8.6, 1.0, 0.6)}
V201 = (8.0, 7.5, 0.6)
TIMEOUT = 300.0


def main():
    rclpy.init()
    nav = BasicNavigator("keepout_test")
    nav.set_parameters([rclpy.parameter.Parameter("use_sim_time", value=True)])
    st = stations()
    home = st["home"]["world"]
    zones = [(z["name"], z["world"]["x"], z["world"]["y"]) for z in st.get("keepout_zones", []) if "passage" in z["name"]]
    gt, amcl = GroundTruth(nav, home), AmclPose(nav, home)
    nav.setInitialPose(pose_stamped(nav, 0.0, 0.0, 0.0))
    wait_nav2_ready(nav, amcl, gt)       # not waitUntilNav2Active(): see nav_common.wait_nav2_ready

    def in_zone(x, y):
        return [n for n, zx, zy in zones if zx[0] <= x <= zx[1] and zy[0] <= y <= zy[1]]

    def zone_box(zx, zy):
        return ((zx[0] + zx[1]) / 2, (zy[0] + zy[1]) / 2, zx[1] - zx[0], zy[1] - zy[0])

    out = {"zones": [{"name": n, "x": zx, "y": zy} for n, zx, zy in zones], "planner": {}, "drives": {}}
    # 1. planner
    cli = ActionClient(nav, ComputePathToPose, "/compute_path_to_pose")
    cli.wait_for_server(timeout_sec=60)

    def ps(x, y, yaw):                                    # world -> map pose
        p = PoseStamped()
        p.header.frame_id = "map"
        p.pose.position.x, p.pose.position.y = x - home["x"], y - home["y"]
        p.pose.orientation.z, p.pose.orientation.w = math.sin(yaw / 2), math.cos(yaw / 2)
        return p

    # goals: between the pumps (6.0, 7.55), facing west, 0.46 m from both pumps; north of the cluster (7.5, 9.2), facing
    # east, 0.8 m from V201. Their shortest routes cross the P101 / V201 and P102 / V201 passages
    pairs = [("south of P101/V201 -> between the pumps", (7.0, 6.1, math.pi), (6.0, 7.55, math.pi), 1.76),
             ("between the pumps -> north of the cluster", (6.0, 7.55, math.pi), (7.5, 9.2, 0.0), 2.23),
             ("IP-03 -> north of the cluster", (8.0, 6.1, math.pi), (7.5, 9.2, 0.0), 3.14)]
    for name, s, g, straight in pairs:
        goal = ComputePathToPose.Goal()
        goal.start, goal.goal, goal.use_start, goal.planner_id = ps(*s), ps(*g), True, "GridBased"
        f = cli.send_goal_async(goal)
        rclpy.spin_until_future_complete(nav, f, timeout_sec=60)
        r = f.result().get_result_async()
        rclpy.spin_until_future_complete(nav, r, timeout_sec=120)
        res = r.result().result
        pts = [(q.pose.position.x + home["x"], q.pose.position.y + home["y"]) for q in res.path.poses]
        length = sum(math.hypot(b[0] - a[0], b[1] - a[1]) for a, b in zip(pts, pts[1:]))
        inside = sorted({z for x, y in pts for z in in_zone(x, y)})
        out["planner"][name] = {"error_code": res.error_code, "poses": len(pts), "length_m": round(length, 2),
                                "straight_line_m": straight, "poses_inside_zones": inside,
                                "pass": len(pts) > 0 and not inside}
        print(f"plan {name}: {out['planner'][name]}", flush=True)
    # 2. drives
    s3 = st["stations"]["IP-03"]["map"]
    legs = [("to IP-03", (s3["x"] + home["x"], s3["y"] + home["y"], wrap(s3["yaw"] + home["yaw"]))),
            ("IP-03 -> between the pumps", (6.0, 7.55, math.pi)),
            ("between the pumps -> north of the cluster", (7.5, 9.2, 0.0)),
            ("back to IP-03", (s3["x"] + home["x"], s3["y"] + home["y"], wrap(s3["yaw"] + home["yaw"])))]
    for name, goal_w in legs:
        rec = {"centre_in_zone": [], "fp_zone_min_m": float("inf"), "fp_obstacle_min_m": float("inf")}

        def monitor(w, rec=rec):
            pts = footprint_points(*w)
            rec["centre_in_zone"] += in_zone(w[0], w[1])
            rec["fp_zone_min_m"] = min([rec["fp_zone_min_m"]] + [dist_to_box(pts, *zone_box(zx, zy)) for _, zx, zy in zones])
            d_obst = [dist_to_box(pts, *b) for b in OBST.values()] + [min(math.hypot(px - V201[0], py - V201[1]) - V201[2]
                                                                           for px, py in pts)]
            rec["fp_obstacle_min_m"] = min([rec["fp_obstacle_min_m"]] + d_obst)
            return rec["fp_obstacle_min_m"]

        r = go(nav, gt, goal_w, home, timeout_s=TIMEOUT, monitor=monitor, amcl=amcl)
        r.update({"centre_entered_zone": sorted(set(rec["centre_in_zone"])), "min_footprint_zone_dist_m": round(rec["fp_zone_min_m"], 3),
                  "min_footprint_obstacle_clearance_m": round(rec["fp_obstacle_min_m"], 3)})
        r["pass"] = r["result"] == "SUCCEEDED" and not rec["centre_in_zone"] and rec["fp_zone_min_m"] >= 0.0
        out["drives"][name] = r
        print(f"drive {name}: {r}", flush=True)
        (REPO / "results/stage7/keepout_test.json").write_text(json.dumps({**out, "complete": False}, indent=2))  # partial
    out["pass"] = all(v["pass"] for v in list(out["planner"].values()) + list(out["drives"].values()))
    (REPO / "results/stage7/keepout_test.json").write_text(json.dumps({**out, "complete": True}, indent=2))
    print(f"KEEPOUT TEST DONE pass={out['pass']}", flush=True)
    rclpy.shutdown()


if __name__ == "__main__":
    main()
