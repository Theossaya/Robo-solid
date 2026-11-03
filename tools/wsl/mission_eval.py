"""Offline ground-truth evaluation of a full mission (Stage 7) from its rosbag: the executive never sees ground truth.

Usage (ROS sourced): mission_eval.py <run_dir>  -> <run_dir>/mission_eval.json
Per inspection: ground-truth pose at the record's sim time vs the station goal (arrival error) and vs the AMCL pose in
the record (localisation error). End of mission: ground-truth docked pose vs the dock pose and the pad contact check
used in Stage 5 (mission_test.contact_check). Also the ground-truth path length. All values are simulation results.
"""
import bisect
import json
import math
import sys
from pathlib import Path

import rosbag2_py
from ament_index_python.packages import get_package_prefix
from rclpy.serialization import deserialize_message
from rosidl_runtime_py.utilities import get_message

sys.path.insert(0, str(Path(get_package_prefix("rover_navigation")) / "lib" / "rover_navigation"))
from mission_test import contact_check  # noqa: E402
from nav_common import stations  # noqa: E402


def wrap(a):
    return math.atan2(math.sin(a), math.cos(a))


run = Path(sys.argv[1])
rep = json.loads((run / "mission_report.json").read_text())
st = stations()
home = st["home"]["world"]
reader = rosbag2_py.SequentialReader()
reader.open(rosbag2_py.StorageOptions(uri=str(run / "rosbag"), storage_id="mcap"), rosbag2_py.ConverterOptions("", ""))
types = {t.name: t.type for t in reader.get_all_topics_and_types()}
gt = []                                   # (sim t, world x, y, yaw)
while reader.has_next():
    topic, data, t = reader.read_next()
    if topic == "/ground_truth/odom":
        m = deserialize_message(data, get_message(types[topic]))
        q = m.pose.pose.orientation
        gt.append((m.header.stamp.sec + m.header.stamp.nanosec * 1e-9, m.pose.pose.position.x, m.pose.pose.position.y,
                   math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))))
ts = [g[0] for g in gt]


def gt_at(t):
    return gt[min(bisect.bisect_left(ts, t), len(gt) - 1)]


def to_map(g):                            # map frame = world shifted to the home pose (home yaw 0, as in stations.yaml)
    return g[1] - home["x"], g[2] - home["y"], g[3] - home["yaw"]


points = []
for p in rep["points"]:
    r = p.get("record")
    row = {"point_id": p["point_id"], "status": p["status"]}
    if r:
        g = to_map(gt_at(r["sim_time_s"]))
        s = st["stations"][p["point_id"]]["map"]
        a = r["robot_pose"]
        row.update({"sim_time_s": r["sim_time_s"],
                    "arrival_err_m": round(math.hypot(g[0] - s["x"], g[1] - s["y"]), 4),
                    "arrival_yaw_err_deg": round(math.degrees(wrap(g[2] - s["yaw"])), 2),
                    "amcl_err_m": round(math.hypot(g[0] - a["x"], g[1] - a["y"]), 4) if a else None,
                    "amcl_yaw_err_deg": round(math.degrees(wrap(math.radians(a["yaw_deg"]) - g[2])), 2) if a else None})
    points.append(row)
w = gt[-1]
ax = (w[1] - home["x"]) * math.cos(home["yaw"]) + (w[2] - home["y"]) * math.sin(home["yaw"])
lat = -(w[1] - home["x"]) * math.sin(home["yaw"]) + (w[2] - home["y"]) * math.cos(home["yaw"])
dyaw = wrap(w[3] - home["yaw"])
contacts = contact_check(ax, lat, dyaw)
out = {"run": run.name, "source": "rosbag /ground_truth/odom (Gazebo), sim time",
       "path_length_m": round(sum(math.hypot(b[1] - a[1], b[2] - a[2]) for a, b in zip(gt, gt[1:])), 2),
       "sim_span_s": round(gt[-1][0] - gt[0][0], 1), "points": points,
       "final_dock": {"axial_err_m": round(ax, 4), "lateral_err_m": round(lat, 4), "yaw_err_deg": round(math.degrees(dyaw), 2),
                      "contacts": contacts, "contact": all(c["ok"] for c in contacts),
                      "executive_reported": rep.get("dock")}}
(run / "mission_eval.json").write_text(json.dumps(out, indent=2))
print(json.dumps({k: v for k, v in out.items() if k != "points"}, default=str)[:600])
for row in points:
    print(row)
