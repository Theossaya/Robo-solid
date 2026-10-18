"""Live probe (20 s): ground-truth pose, scan points inside the StopZone/SlowdownZone, commands in/out of the Collision Monitor."""
import math
import time

import rclpy
from geometry_msgs.msg import TwistStamped
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan

LX = 0.24
rclpy.init()
n = Node("probe_cm", parameter_overrides=[rclpy.parameter.Parameter("use_sim_time", value=True)])
d = {"in": None, "out": None}
n.create_subscription(Odometry, "/ground_truth/odom", lambda m: d.__setitem__("gt", m), qos_profile_sensor_data)
n.create_subscription(TwistStamped, "/cmd_vel_smoothed", lambda m: d.__setitem__("in", m), 10)
n.create_subscription(TwistStamped, "/cmd_vel", lambda m: d.__setitem__("out", m), 10)


def on_scan(s):
    stop, slow = [], []
    for i, r in enumerate(s.ranges):
        if s.range_min < r < s.range_max:
            a = s.angle_min + i * s.angle_increment
            x, y = LX + r * math.cos(a), r * math.sin(a)
            if abs(x) <= 0.43 and abs(y) <= 0.34:
                stop.append((round(x, 2), round(y, 2), round(math.degrees(a))))
            elif abs(x) <= 0.58 and abs(y) <= 0.49:
                slow.append(1)
    d["stop"], d["slow"] = stop, len(slow)


n.create_subscription(LaserScan, "/scan", on_scan, qos_profile_sensor_data)
t0 = time.time(); last = 0
while time.time() - t0 < 20:
    rclpy.spin_once(n, timeout_sec=0.05)
    if time.time() - last > 1.0 and "gt" in d and "stop" in d:
        last = time.time()
        p, q = d["gt"].pose.pose.position, d["gt"].pose.pose.orientation
        yaw = math.degrees(math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z)))
        f = lambda m: "none" if m is None else f"({m.twist.linear.x:+.2f},{m.twist.angular.z:+.2f})"
        print(f"gt=({p.x:.2f},{p.y:.2f},{yaw:.0f}) in={f(d['in'])} out={f(d['out'])} stop_pts={len(d['stop'])} {d['stop'][:4]} slow_pts={d['slow']}", flush=True)
rclpy.shutdown()
