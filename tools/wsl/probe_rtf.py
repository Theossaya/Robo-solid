"""Measure real-time factor from /clock over ~10 s of wall time."""
import time

import rclpy
from rclpy.node import Node
from rosgraph_msgs.msg import Clock

rclpy.init()
n = Node("probe_rtf")
s = []
n.create_subscription(Clock, "/clock", lambda m: s.append((time.time(), m.clock.sec + m.clock.nanosec * 1e-9)), 10)
t0 = time.time()
while time.time() - t0 < 10:
    rclpy.spin_once(n, timeout_sec=0.1)
if len(s) > 2:
    print(f"RTF {(s[-1][1] - s[0][1]) / (s[-1][0] - s[0][0]):.3f}  sim t={s[-1][1]:.0f} s")
else:
    print("no /clock")
rclpy.shutdown()
