#!/usr/bin/env python3
"""Isolated test of scan_seam_filter.py (rule 4): publishes synthetic 700-beam scans (350°, as the rover LiDAR) on
/scan_raw with spikes on the seam beams and checks /scan: seam beams NaN, every other beam and all header/metadata
fields unchanged, one output per input. Run without Gazebo (wall clock). Writes results/stage7/scan_seam_filter_test.json.
"""
import json
import math
import os
import struct
import time
from pathlib import Path

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from sensor_msgs.msg import LaserScan

REPO = Path(os.environ.get("ROVER_REPO", "/mnt/c/Users/Blue/Robo-solid"))
N, FOV = 700, math.radians(350.0)
SEAMS = (-135.0, -45.0)


def f32(x):
    """LaserScan scalars are float32 on the wire; the sent message still holds the Python double."""
    return struct.unpack("f", struct.pack("f", x))[0]


def main():
    rclpy.init()
    node = Node("scan_seam_filter_test")
    pub = node.create_publisher(LaserScan, "/scan_raw", qos_profile_sensor_data)
    got = []
    node.create_subscription(LaserScan, "/scan", got.append, QoSProfile(depth=50, reliability=ReliabilityPolicy.RELIABLE))
    t0 = time.monotonic()
    while pub.get_subscription_count() == 0 or node.count_publishers("/scan") == 0:
        rclpy.spin_once(node, timeout_sec=0.1)
        if time.monotonic() - t0 > 30:
            raise SystemExit("filter node not found")
    inc = FOV / (N - 1)
    seam_idx = [round((math.radians(a) + FOV / 2) / inc) for a in SEAMS]
    sent = []
    for k in range(20):
        s = LaserScan()
        s.header.frame_id = "lidar_link"
        s.header.stamp = node.get_clock().now().to_msg()
        s.angle_min, s.angle_max, s.angle_increment = -FOV / 2, FOV / 2, inc
        s.range_min, s.range_max, s.scan_time, s.time_increment = 0.12, 12.0, 0.1, 0.0
        r = [2.0 + 0.001 * i + 0.01 * k for i in range(N)]
        r[10] = math.inf                         # a genuine no-return beam must pass through unchanged
        for i in seam_idx:
            r[i] = 0.5                           # the seam spike
        s.ranges = r
        s.intensities = [1.0] * N
        sent.append(s)
        pub.publish(s)
        t1 = time.monotonic()
        while len(got) <= k and time.monotonic() - t1 < 5:
            rclpy.spin_once(node, timeout_sec=0.05)
    checks = {"one output per input": len(got) == len(sent)}
    pairs = list(zip(sent, got))
    checks["seam beams NaN"] = all(all(math.isnan(o.ranges[i]) for i in seam_idx) for _, o in pairs)
    checks["other beams unchanged"] = all(all((o.ranges[i] == s.ranges[i]) for i in range(N) if i not in seam_idx) for s, o in pairs)
    checks["header and metadata unchanged"] = all(
        o.header.frame_id == s.header.frame_id and o.header.stamp == s.header.stamp
        and all(getattr(o, f) == f32(getattr(s, f)) for f in ("angle_min", "angle_max", "angle_increment", "range_min",
                                                             "range_max", "scan_time"))
        for s, o in pairs)
    checks["blanked beams are the seam angles"] = all(
        abs(math.degrees(-FOV / 2 + i * inc) - a) <= math.degrees(inc) / 2 for i, a in zip(seam_idx, SEAMS))
    out = {"beams": N, "seam_angles_deg": SEAMS, "seam_indices": seam_idx, "scans": len(sent), "checks": checks,
           "pass": all(checks.values())}
    (REPO / "results/stage7/scan_seam_filter_test.json").write_text(json.dumps(out, indent=2))
    print(f"SEAM FILTER TEST {json.dumps(out)}", flush=True)
    rclpy.shutdown()


if __name__ == "__main__":
    main()
