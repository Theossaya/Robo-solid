#!/usr/bin/env python3
"""Simulation-only LiDAR fix (D-106): Gazebo's gpu_lidar returns bogus ranges on the beams at its render seams.

Measured on the rover's 350° / 700-beam LiDAR (results/stage7/scan_seam_check.json): every isolated single-beam outlier
in 300 scans was at -135° or -45°. One such beam left a lethal band across the IP-05 dead-end in the global costmap
(results/stage7/phantom_trace.json). The bridge publishes the raw scan on /scan_raw; this node republishes it on /scan
with the beams nearest the configured seam angles set to NaN (REP-117: erroneous measurement), which AMCL, the costmaps,
the collision monitor and the dock detector all skip. A real LiDAR driver publishes /scan directly, without this node.
"""
import math

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from sensor_msgs.msg import LaserScan


def seam_indices(n, angle_min, increment, seam_angles_deg, halfwidth):
    """Beam indices within `halfwidth` beams of the beam nearest each seam angle (seams outside the scan are ignored)."""
    out = set()
    for a in seam_angles_deg:
        i = round((math.radians(a) - angle_min) / increment)
        out.update(j for j in range(i - halfwidth, i + halfwidth + 1) if 0 <= j < n)
    return sorted(out)


class ScanSeamFilter(Node):
    def __init__(self):
        super().__init__("scan_seam_filter")
        self.seams = list(self.declare_parameter("seam_angles_deg", [-135.0, -45.0]).value)
        self.halfwidth = self.declare_parameter("halfwidth_beams", 0).value
        self.idx, self.key = [], None
        # reliable, like the bridge publisher it replaces: compatible with reliable and best-effort subscribers
        self.pub = self.create_publisher(LaserScan, "/scan", QoSProfile(depth=10, reliability=ReliabilityPolicy.RELIABLE))
        self.create_subscription(LaserScan, "/scan_raw", self.on_scan, qos_profile_sensor_data)
        self.get_logger().info(f"blanking beams at {self.seams} deg (+-{self.halfwidth} beams): /scan_raw -> /scan")

    def on_scan(self, s):
        key = (len(s.ranges), s.angle_min, s.angle_increment)
        if key != self.key:
            self.key, self.idx = key, seam_indices(*key, self.seams, self.halfwidth)
            self.get_logger().info(f"scan with {key[0]} beams: blanking indices {self.idx}")
        r = list(s.ranges)
        for i in self.idx:
            r[i] = math.nan
        s.ranges = r
        if len(s.intensities) == len(r):
            it = list(s.intensities)
            for i in self.idx:
                it[i] = 0.0
            s.intensities = it
        self.pub.publish(s)


def main():
    rclpy.init()
    n = ScanSeamFilter()
    try:
        rclpy.spin(n)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass


if __name__ == "__main__":
    main()
