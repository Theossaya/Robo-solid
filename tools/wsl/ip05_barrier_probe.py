"""Diagnose the IP-04 -> IP-05 planning failure (D-105 regression): drive IP-01 -> IP-04 as a mission does, ask the
planner for IP-04 -> IP-05, and read the planner's own global costmap through its GetCost service (not the published
topic) along the IP-05 dead-end. Needs nav.launch.py (amcl) running. Prints a report; run via ip05_barrier_probe.sh.
"""
import math
import sys
from pathlib import Path

import rclpy
import rclpy.parameter
from geometry_msgs.msg import PoseStamped
from nav2_msgs.action import ComputePathToPose
from nav2_msgs.srv import GetCost, Toggle
from nav2_simple_commander.robot_navigator import BasicNavigator
from rclpy.action import ActionClient

sys.path.insert(0, "/home/blue/rover_ws/install/rover_navigation/lib/rover_navigation")
from mission_test import go  # noqa: E402
from nav_common import AmclPose, GroundTruth, pose_stamped, stations, wait_nav2_ready, wrap  # noqa: E402


def main():
    rclpy.init()
    nav = BasicNavigator("ip05_probe")
    nav.set_parameters([rclpy.parameter.Parameter("use_sim_time", value=True)])
    st = stations()
    home = st["home"]["world"]
    gt, amcl = GroundTruth(nav, home), AmclPose(nav, home)
    nav.setInitialPose(pose_stamped(nav, 0.0, 0.0, 0.0))
    wait_nav2_ready(nav, amcl, gt)
    cli = ActionClient(nav, ComputePathToPose, "/compute_path_to_pose")
    cli.wait_for_server(timeout_sec=60)
    cost = nav.create_client(GetCost, "/global_costmap/get_cost_global_costmap")
    if "filter_off" in sys.argv:              # diagnosis: is the keepout filter the source of the phantom line?
        for cm in ("global_costmap", "local_costmap"):
            t = nav.create_client(Toggle, f"/{cm}/keepout_filter/toggle_filter")
            t.wait_for_service(timeout_sec=30)
            f = t.call_async(Toggle.Request(enable=False))
            rclpy.spin_until_future_complete(nav, f, timeout_sec=10)
            print(f"keepout filter on {cm} disabled: {f.result().success if f.result() else None}", flush=True)
        nav.clearAllCostmaps()                # drop keepout cells already written
    cost.wait_for_service(timeout_sec=60)

    def ps(x, y, yaw):
        p = PoseStamped()
        p.header.frame_id = "map"
        p.pose.position.x, p.pose.position.y = x, y
        p.pose.orientation.z, p.pose.orientation.w = math.sin(yaw / 2), math.cos(yaw / 2)
        return p

    def plan(s, g):
        goal = ComputePathToPose.Goal()
        goal.start, goal.goal, goal.use_start, goal.planner_id = s, g, True, "GridBased"
        f = cli.send_goal_async(goal)
        rclpy.spin_until_future_complete(nav, f, timeout_sec=60)
        r = f.result().get_result_async()
        rclpy.spin_until_future_complete(nav, r, timeout_sec=60)
        res = r.result().result
        return res.error_code, len(res.path.poses)

    def c(x, y):
        f = cost.call_async(GetCost.Request(use_footprint=False, x=x, y=y, theta=0.0))
        rclpy.spin_until_future_complete(nav, f, timeout_sec=10)
        return int(f.result().cost) if f.result() else -1

    def report(tag):
        e, n = plan(ps(11.0, 3.0, 0.0), ps(13.85, -0.65, -math.pi / 2))
        e2, n2 = plan(ps(13.85, 0.3, -math.pi / 2), ps(13.85, 0.0, -math.pi / 2))
        print(f"[{tag}] plan IP-04 -> IP-05: error {e}, poses {n}; (13.85, 0.3) -> (13.85, 0.0): error {e2}, poses {n2}", flush=True)
        if e or e2:
            print(f"[{tag}] planner costmap (GetCost, raw 0-255) map x 13.20..14.70 step 0.1, rows y 1.0 .. -0.8 step 0.1", flush=True)
            for k in range(19):
                y = 1.0 - 0.1 * k
                print(f"  y {y:5.2f} " + " ".join(f"{c(13.2 + 0.1 * q, y):3d}" for q in range(16)), flush=True)
        return e == 0 and e2 == 0

    report("fresh")
    for sid in ("IP-01", "IP-04"):
        s = st["stations"][sid]["map"]
        r = go(nav, gt, (s["x"] + home["x"], s["y"] + home["y"], wrap(s["yaw"] + home["yaw"])), home, timeout_s=300.0, amcl=amcl)
        print(f"drove to {sid}: {r['result']}", flush=True)
        report(f"at {sid}")
    s = st["stations"]["IP-05"]["map"]                 # the real BT goal, as the mission sends it (D-106 check)
    r = go(nav, gt, (s["x"] + home["x"], s["y"] + home["y"], wrap(s["yaw"] + home["yaw"])), home, timeout_s=300.0, amcl=amcl)
    print(f"BT goal IP-04 -> IP-05: {r['result']} in {r['sim_time_s']} s sim, arrival error {r['pos_err_m']} m", flush=True)
    report("after IP-05 goal")
    print("IP05 PROBE DONE", flush=True)
    rclpy.shutdown()


if __name__ == "__main__":
    main()
