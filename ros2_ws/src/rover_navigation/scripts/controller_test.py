#!/usr/bin/env python3
"""Isolated controller test in open floor near home (D-101, rule 4). Needs nav.launch.py (amcl) running.

Legs (map frame, from the docked home pose): 1 m straight ahead; an offset pose 2.5 m ahead / 0.8 m right; a 90 deg turn
on the spot; back to the dock staging pose. Pass per leg: SUCCEEDED within 120 s sim. Also records the controller's raw
command (/cmd_vel_nav) per leg: mean |v| while moving and the share of near-zero commands.
Writes results/stage7/controller_test.json.
"""
import json
import math
import os
import sys
from pathlib import Path

import rclpy
import rclpy.parameter
from geometry_msgs.msg import TwistStamped
from nav2_simple_commander.robot_navigator import BasicNavigator

sys.path.insert(0, str(Path(__file__).absolute().parent))
from mission_test import go  # noqa: E402
from nav_common import AmclPose, GroundTruth, pose_stamped, stations, wait_nav2_ready  # noqa: E402

REPO = Path(os.environ.get("ROVER_REPO", "/mnt/c/Users/Blue/Robo-solid"))
# offset/turn goals in open floor (1.2 m from the south wall, 1.55 m from rack R1); a first version used map (2.5, 0.5),
# where the footprint overlaps the end of R1 and Smac (correctly) found no path
LEGS = [("straight_1m", 1.0, 0.0, 0.0), ("offset", 2.5, -0.8, 0.0), ("turn_90", 2.5, -0.8, math.pi / 2),
        ("back_to_staging", 1.0, 0.0, 0.0)]


def main():
    rclpy.init()
    nav = BasicNavigator("controller_test")
    nav.set_parameters([rclpy.parameter.Parameter("use_sim_time", value=True)])
    home = stations()["home"]["world"]
    gt, amcl = GroundTruth(nav, home), AmclPose(nav, home)
    cmds = []
    nav.create_subscription(TwistStamped, "/cmd_vel_nav", lambda m: cmds.append((m.twist.linear.x, m.twist.angular.z)), 50)
    nav.setInitialPose(pose_stamped(nav, 0.0, 0.0, 0.0))
    wait_nav2_ready(nav, amcl, gt)       # not waitUntilNav2Active(): see nav_common.wait_nav2_ready
    out = {"legs": {}}
    for name, x, y, yaw in LEGS:
        cmds.clear()
        r = go(nav, gt, (x + home["x"], y + home["y"], yaw + home["yaw"]), home, timeout_s=120.0, amcl=amcl)
        v = [abs(c[0]) for c in cmds]
        r.update({"cmd_count": len(cmds), "cmd_mean_abs_v": round(sum(v) / len(v), 3) if v else None,
                  "cmd_near_zero_share": round(sum(1 for c in cmds if abs(c[0]) < 0.02 and abs(c[1]) < 0.05) / len(cmds), 3) if cmds else None,
                  "pass": r["result"] == "SUCCEEDED"})
        out["legs"][name] = r
        print(f"{name} {r}", flush=True)
    out["pass"] = all(l["pass"] for l in out["legs"].values())
    (REPO / "results/stage7/controller_test.json").write_text(json.dumps(out, indent=2))
    print(f"CONTROLLER TEST DONE pass={out['pass']}", flush=True)
    rclpy.shutdown()


if __name__ == "__main__":
    main()
