"""Check /scan for isolated single-ray outliers by beam angle (gpu_lidar render-seam artifact, D-106 root cause).
A ray is an outlier when it differs from both neighbours by > 0.3 m while the neighbours agree within 0.1 m. NaN beams (scan_seam_filter.py) are counted separately.
Prints the angles with the most outliers over N scans and writes results/stage7/scan_seam_check_<topic>.json."""
import json
import sys
from collections import Counter

import numpy as np
import rclpy
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan

N = int(sys.argv[1]) if len(sys.argv) > 1 else 300
TOPIC = sys.argv[2] if len(sys.argv) > 2 else "/scan"
rclpy.init()
node = rclpy.create_node("scan_seam_check")
cnt, nan, seen, meta = Counter(), Counter(), [0], {}


def cb(s):
    r = np.asarray(s.ranges, dtype=float)
    for i in np.flatnonzero(np.isnan(r)):                  # blanked by scan_seam_filter.py: counted, not outliers
        nan[round(float(np.degrees(s.angle_min + i * s.angle_increment)), 2)] += 1
    r[np.isinf(r)] = s.range_max
    a, b, c = r[:-2], r[1:-1], r[2:]
    out = (np.abs(b - a) > 0.3) & (np.abs(b - c) > 0.3) & (np.abs(a - c) < 0.1)    # False wherever a NaN is involved
    for i in np.flatnonzero(out) + 1:
        cnt[round(float(np.degrees(s.angle_min + i * s.angle_increment)), 2)] += 1
    meta.update(angle_min_deg=float(np.degrees(s.angle_min)), increment_deg=float(np.degrees(s.angle_increment)), n=len(r))
    seen[0] += 1


node.create_subscription(LaserScan, TOPIC, cb, qos_profile_sensor_data)
while seen[0] < N:
    rclpy.spin_once(node, timeout_sec=1.0)
top = cnt.most_common(12)
res = {"topic": TOPIC, "scans": seen[0], "beam": meta, "outliers_total": sum(cnt.values()), "top_angles_deg": top, "nan_beams_deg": sorted(nan.items())}
open("/mnt/c/Users/Blue/Robo-solid/results/stage7/scan_seam_check" + TOPIC.replace("/", "_") + ".json", "w").write(json.dumps(res, indent=1))
print(json.dumps(res))
