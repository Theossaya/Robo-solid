#!/usr/bin/env python3
"""Isolated test of dock_detector.py (F5): drive to a set of poses near the dock and compare every /detected_dock_pose
with the true dock pose from Gazebo ground truth. Docking itself is not used.

Results: results/stage5/dock_detector_test.json
"""
import json
import math
import sys
from pathlib import Path

import rclpy
from geometry_msgs.msg import PoseStamped
from nav2_simple_commander.robot_navigator import BasicNavigator
from rclpy.duration import Duration

sys.path.insert(0, str(Path(__file__).resolve().parent))
from nav_common import REPO, GroundTruth, pose_stamped, stations, wrap  # noqa: E402

# test poses in the map frame (map origin = docked pose): start docked, staging, staging with lateral/yaw offsets
POSES = [("docked", None), ("staging", (0.7, 0.0, 0.0)), ("left_15cm_+9deg", (0.7, 0.15, 0.15)),
         ("right_15cm_-9deg", (0.7, -0.15, -0.15)), ("left_35cm", (0.7, 0.35, 0.0)), ("right_35cm", (0.7, -0.35, 0.0)),
         ("far_1.0m_+17deg", (1.0, 0.0, 0.3))]   # (a final 0.23 m backward goal needed a turn-around next to the dock)


def main():
    rclpy.init()
    nav = BasicNavigator()
    st = stations()
    home = st["home"]["world"]
    true_dock = (home["x"], home["y"], wrap(home["yaw"] + math.pi))
    gt = GroundTruth(nav, home)
    dets = []
    nav.create_subscription(PoseStamped, "detected_dock_pose", lambda m: dets.append((m, gt.world())), 10)
    nav.setInitialPose(pose_stamped(nav, 0.0, 0.0, 0.0))
    nav.waitUntilNav2Active()
    out = {"true_dock_world": true_dock, "poses": []}
    for name, p in POSES:
        if p:
            nav.goToPose(pose_stamped(nav, *p))
            t0 = nav.get_clock().now()
            while not nav.isTaskComplete():
                rclpy.spin_once(nav, timeout_sec=0.1)
                if nav.get_clock().now() - t0 > Duration(seconds=240):
                    nav.cancelTask()
        t0 = nav.get_clock().now()
        while nav.get_clock().now() - t0 < Duration(seconds=2.0):      # settle
            rclpy.spin_once(nav, timeout_sec=0.1)
        dets.clear()
        t0 = nav.get_clock().now()
        while nav.get_clock().now() - t0 < Duration(seconds=4.0):      # collect (scan 10 Hz -> ~40); spin fast so
            rclpy.spin_once(nav, timeout_sec=0.0)                       # no detection is dropped from the queue
        errs = []
        for m, w in dets:
            if not w:
                continue
            x, y = m.pose.position.x, m.pose.position.y
            q = m.pose.orientation
            yaw = math.atan2(2 * q.w * q.z, 1 - 2 * q.z * q.z)
            wx = w[0] + math.cos(w[2]) * x - math.sin(w[2]) * y
            wy = w[1] + math.sin(w[2]) * x + math.cos(w[2]) * y
            errs.append((math.hypot(wx - true_dock[0], wy - true_dock[1]), math.degrees(wrap(w[2] + yaw - true_dock[2]))))
        g = gt.world()
        rec = {"pose": name, "robot_world": [round(v, 3) for v in g], "detections": len(errs),
               "rate_hz": round(len(errs) / 4.0, 1)}
        if errs:
            rec.update({"pos_err_mean_m": round(sum(e[0] for e in errs) / len(errs), 4),
                        "pos_err_max_m": round(max(e[0] for e in errs), 4),
                        "yaw_err_mean_deg": round(sum(e[1] for e in errs) / len(errs), 2),
                        "yaw_err_maxabs_deg": round(max(abs(e[1]) for e in errs), 2)})
        out["poses"].append(rec)
        print(f"dockdet {rec}", flush=True)
    # error budget = half the docking threshold (0.05 m). The receive rate here is limited by this test node; the
    # detector's own publish rate is in its log ("scans N, published M").
    ok = all(r["detections"] >= 5 and r.get("pos_err_max_m", 9) <= 0.025 and r.get("yaw_err_maxabs_deg", 99) <= 2.0
             for r in out["poses"])
    out["pass"] = ok
    out["criteria"] = ">= 5 detections received in 4 s, position error <= 0.025 m, yaw error <= 2 deg at every pose"
    (REPO / "results/stage5/dock_detector_test.json").write_text(json.dumps(out, indent=2))
    print(f"DOCKDET DONE pass={ok}", flush=True)
    nav.destroy_node()
    rclpy.shutdown()


if __name__ == "__main__":
    main()
