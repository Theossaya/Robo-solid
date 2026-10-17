#!/usr/bin/env python3
"""Stage 5 mapping run: Nav2 drives an exploration route while SLAM Toolbox builds the map, then the map is saved.
Records per-leg results and the SLAM pose error against Gazebo ground truth.
Launch first: ros2 launch rover_navigation nav.launch.py mode:=slam
"""
import json
import math
import subprocess
import sys
import time
from pathlib import Path

import rclpy
from nav2_simple_commander.robot_navigator import BasicNavigator, TaskResult
from rclpy.duration import Duration
from tf2_ros import Buffer, TransformListener

sys.path.insert(0, str(Path(__file__).resolve().parent))
from nav_common import REPO, GroundTruth, pose_stamped, stations, wrap  # noqa: E402

# exploration route in WORLD coordinates (covers the open bay, north aisle, east zone, dead-end, corridor)
ROUTE_W = [(2.5, 2.0, 1.57), (2.5, 5.2, 1.57), (2.0, 8.6, 0.0), (4.6, 9.45, 0.0), (7.2, 9.35, 0.0), (11.6, 9.3, -0.4),
           # the dead-end (1.7 x 3 m) is fully visible to the LiDAR from its entrance: no need to turn around inside
           (14.6, 9.0, -1.57), (14.6, 6.0, -1.57), (15.1, 3.6, -1.57),
           (14.6, 8.9, 3.14), (11.8, 8.6, -1.57), (11.8, 5.0, -1.57), (11.6, 3.55, 3.14), (7.0, 3.55, 3.14),
           (3.0, 3.55, 3.14), (1.9, 2.0, 0.0)]


def main():
    rclpy.init()
    nav = BasicNavigator()
    st = stations()
    home = st["home"]["world"]
    gt = GroundTruth(nav, home)
    tf = Buffer()
    TransformListener(tf, nav)
    nav.waitUntilNav2Active(localizer="bt_navigator")      # SLAM mode: no AMCL lifecycle node to wait for
    legs, drift = [], []
    t_start = time.time()
    for i, (x, y, yaw) in enumerate(ROUTE_W):
        goal = pose_stamped(nav, x - home["x"], y - home["y"], wrap(yaw - home["yaw"]))
        t0 = nav.get_clock().now()
        nav.goToPose(goal)
        while not nav.isTaskComplete():
            rclpy.spin_once(nav, timeout_sec=0.2)
            if nav.get_clock().now() - t0 > Duration(seconds=400):
                nav.cancelTask()
        res = nav.getResult()
        w = gt.world()
        try:
            tr = tf.lookup_transform("map", "base_footprint", rclpy.time.Time())
            sx, sy = tr.transform.translation.x + home["x"], tr.transform.translation.y + home["y"]
            err = math.hypot(sx - w[0], sy - w[1]) if w else None
        except Exception:  # noqa: BLE001
            err = None
        legs.append({"leg": i, "goal_world": [x, y, yaw], "result": str(res).split(".")[-1],
                     "sim_time_s": (nav.get_clock().now() - t0).nanoseconds * 1e-9,
                     "gt_world": list(w) if w else None, "slam_vs_gt_m": err})
        drift.append(err)
        print(f"leg {i:2d} -> {legs[-1]['result']:9s} slam-vs-gt {err if err is None else round(err, 3)} m", flush=True)

    maps = REPO / "ros2_ws/src/rover_navigation/maps"
    maps.mkdir(parents=True, exist_ok=True)
    rc = subprocess.run(["ros2", "run", "nav2_map_server", "map_saver_cli", "-f", str(maps / "industrial_plant"),
                         "--ros-args", "-p", "use_sim_time:=true", "-p", "save_map_timeout:=20.0"],
                        capture_output=True, text=True).returncode
    out = {"route_legs": len(ROUTE_W), "succeeded": sum(l["result"] == "SUCCEEDED" for l in legs), "legs": legs,
           "slam_vs_gt_max_m": max((d for d in drift if d is not None), default=None),
           "map_saved": rc == 0, "wall_time_s": time.time() - t_start}
    res_dir = REPO / "results/stage5"
    res_dir.mkdir(parents=True, exist_ok=True)
    (res_dir / "mapping_run.json").write_text(json.dumps(out, indent=2))
    print(f"MAPPING DONE: {out['succeeded']}/{len(ROUTE_W)} legs, max SLAM error {out['slam_vs_gt_max_m']}, map saved={rc == 0}")
    nav.destroy_node()
    rclpy.shutdown()


if __name__ == "__main__":
    main()
