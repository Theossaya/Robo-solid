"""EKF diagnostic: cruise at 0.4 m/s and compare EKF velocity, EKF position rate and message lag."""
import math
import time

import rclpy
from geometry_msgs.msg import TwistStamped
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.time import Time


class Diag(Node):
    def __init__(self):
        super().__init__("ekf_diag", parameter_overrides=[rclpy.parameter.Parameter("use_sim_time", value=True)])
        self.pub = self.create_publisher(TwistStamped, "/diff_drive_controller/cmd_vel", 10)
        self.samples = {"ekf": [], "wheel": [], "gt": []}
        for name, topic in (("ekf", "/odometry/filtered"), ("wheel", "/diff_drive_controller/odom"),
                            ("gt", "/ground_truth/odom")):
            self.create_subscription(Odometry, topic, lambda m, n=name: self.cb(n, m), 50)

    def cb(self, name, m):
        now = self.get_clock().now().nanoseconds * 1e-9
        stamp = Time.from_msg(m.header.stamp).nanoseconds * 1e-9
        self.samples[name].append((now, stamp, m.pose.pose.position.x, m.twist.twist.linear.x))

    def drive(self, v, secs):
        t_end = self.get_clock().now().nanoseconds * 1e-9 + secs
        while self.get_clock().now().nanoseconds * 1e-9 < t_end:
            msg = TwistStamped()
            msg.header.stamp = self.get_clock().now().to_msg()
            msg.twist.linear.x = v
            self.pub.publish(msg)
            t0 = time.time()
            while time.time() - t0 < 0.05:
                rclpy.spin_once(self, timeout_sec=0.01)


rclpy.init()
n = Diag()
while n.get_clock().now().nanoseconds == 0:
    rclpy.spin_once(n, timeout_sec=0.1)
n.drive(0.0, 1.0)
for k in n.samples:
    n.samples[k].clear()
n.drive(0.4, 6.0)
n.drive(0.0, 2.0)
for k, s in n.samples.items():
    if len(s) < 3:
        print(k, "no data"); continue
    lag = [now - st for now, st, _, _ in s]
    # steady window: samples with stamp between 2 s and 5 s after start
    t0 = s[0][1]
    win = [x for x in s if t0 + 2.0 <= x[1] <= t0 + 5.0]
    if len(win) > 2:
        dx = win[-1][2] - win[0][2]; dt = win[-1][1] - win[0][1]
        vmean = sum(x[3] for x in win) / len(win)
        rate = f"pos-rate {dx/dt:.4f} m/s vs mean twist {vmean:.4f} m/s"
    else:
        rate = "window empty"
    print(f"{k:5s} n={len(s):4d} total dx {s[-1][2]-s[0][2]:.4f} m | {rate} | "
          f"stamp lag mean {sum(lag)/len(lag)*1000:.1f} ms max {max(lag)*1000:.1f} ms | "
          f"stamp span {s[-1][1]-s[0][1]:.2f} s")
rclpy.shutdown()
