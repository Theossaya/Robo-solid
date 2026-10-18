#!/usr/bin/env python3
"""Point-turn drift test: command pure rotation and measure how far the base origin (ground truth) wanders.

A symmetric skid-steer robot should turn about its centre; drift per radian is a sim-model check (Stage 5,
AMCL error grew ~0.2 m per in-place turn). Usage: spin_test.py [--rates 0.6 0.3] [--label name]
"""
import argparse
import json
import math
import os
from pathlib import Path

import rclpy
from geometry_msgs.msg import TwistStamped
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data

REPO = Path(os.environ.get("ROVER_REPO", "/mnt/c/Users/Blue/Robo-solid"))


class Spin(Node):
    def __init__(self):
        super().__init__("spin_test", parameter_overrides=[rclpy.parameter.Parameter("use_sim_time", value=True)])
        self.pub = self.create_publisher(TwistStamped, "/cmd_vel", 10)
        self.gt = None
        self.create_subscription(Odometry, "/ground_truth/odom", lambda m: setattr(self, "gt", m), qos_profile_sensor_data)

    def now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def pose(self):
        p, q = self.gt.pose.pose.position, self.gt.pose.pose.orientation
        return p.x, p.y, math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))

    def cmd(self, w):
        m = TwistStamped()
        m.header.stamp = self.get_clock().now().to_msg()
        m.header.frame_id = "base_footprint"
        m.twist.angular.z = float(w)
        self.pub.publish(m)

    def hold(self, w, seconds):
        """Publish w for `seconds` of sim time at 20 Hz (sim); return sampled ground-truth poses."""
        t_end, samples, next_t = self.now() + seconds, [], 0.0
        while self.now() < t_end:
            rclpy.spin_once(self, timeout_sec=0.01)
            if self.now() >= next_t:
                self.cmd(w)
                next_t = self.now() + 0.05
                if self.gt:
                    samples.append(self.pose())
        return samples


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--rates", type=float, nargs="+", default=[0.6, 0.3])
    ap.add_argument("--label", default="spin")
    a, _ = ap.parse_known_args()
    rclpy.init()
    n = Spin()
    while n.gt is None or n.now() < 5.0:
        rclpy.spin_once(n, timeout_sec=0.1)
    n.hold(0.0, 2.0)
    out = {"label": a.label, "tests": []}
    for w in a.rates:
        for sign in (1, -1):
            x0, y0, yaw0 = n.pose()
            s = n.hold(sign * w, 2 * math.pi / w + 1.0)       # one full turn plus spin-up
            n.hold(0.0, 2.0)
            x1, y1, yaw1 = n.pose()
            turned = 0.0
            for (_, _, a0), (_, _, a1) in zip(s, s[1:]):
                turned += math.atan2(math.sin(a1 - a0), math.cos(a1 - a0))
            dmax = max(math.hypot(x - x0, y - y0) for x, y, _ in s)
            r = {"cmd_rad_s": sign * w, "turned_deg": round(math.degrees(turned), 1),
                 "end_displacement_m": round(math.hypot(x1 - x0, y1 - y0), 4), "max_displacement_m": round(dmax, 4),
                 # turning about a point c from the origin traces a circle of diameter 2c over a full turn
                 "cor_offset_m": round(dmax / 2, 4)}
            out["tests"].append(r)
            print(f"spin {r}", flush=True)
    d = REPO / "results/stage5"
    d.mkdir(parents=True, exist_ok=True)
    (d / f"spin_{a.label}.json").write_text(json.dumps(out, indent=2))
    print("SPIN DONE", flush=True)
    rclpy.shutdown()


if __name__ == "__main__":
    main()
