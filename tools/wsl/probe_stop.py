"""Live probe: robot ground-truth pose, closest LiDAR returns (in base frame), collision-monitor state."""
import math

import rclpy
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan

rclpy.init()
n = Node("probe_stop", parameter_overrides=[rclpy.parameter.Parameter("use_sim_time", value=True)])
data = {}
n.create_subscription(Odometry, "/ground_truth/odom", lambda m: data.__setitem__("gt", m), qos_profile_sensor_data)
n.create_subscription(LaserScan, "/scan", lambda m: data.__setitem__("scan", m), qos_profile_sensor_data)
import time
t = time.time()
while time.time() - t < 15 and not ("gt" in data and "scan" in data):
    rclpy.spin_once(n, timeout_sec=0.2)
gt = data.get("gt")
if gt:
    p, q = gt.pose.pose.position, gt.pose.pose.orientation
    yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
    print(f"robot world pose: x={p.x:.3f} y={p.y:.3f} yaw={math.degrees(yaw):.1f} deg")
s = data.get("scan")
if s:
    LX = 0.24        # lidar x in base frame
    pts = []
    for i, r in enumerate(s.ranges):
        if s.range_min < r < s.range_max:
            a = s.angle_min + i * s.angle_increment
            pts.append((r, math.degrees(a), LX + r * math.cos(a), r * math.sin(a)))
    pts.sort()
    print("closest 10 returns (range, bearing deg, base x, base y):")
    for r, a, x, y in pts[:10]:
        inside_stop = abs(x) <= 0.43 and abs(y) <= 0.34
        print(f"  {r:.3f} m  {a:7.1f}  ({x:+.3f}, {y:+.3f}) {'IN STOP ZONE' if inside_stop else ''}")
    print("scan angle_min/max deg:", round(math.degrees(s.angle_min), 1), round(math.degrees(s.angle_max), 1), "n", len(s.ranges))
rclpy.shutdown()
