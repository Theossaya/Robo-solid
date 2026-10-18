"""Live probe (30 s): AMCL pose (world) vs ground truth, and AMCL covariance."""
import math
import time

import rclpy
from geometry_msgs.msg import PoseWithCovarianceStamped
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data

HOME = (1.2, 2.0)
rclpy.init()
n = Node("probe_amcl", parameter_overrides=[rclpy.parameter.Parameter("use_sim_time", value=True)])
d = {}
n.create_subscription(Odometry, "/ground_truth/odom", lambda m: d.__setitem__("gt", m), qos_profile_sensor_data)
n.create_subscription(PoseWithCovarianceStamped, "/amcl_pose", lambda m: d.__setitem__("amcl", (m, d.get("gt"))),
                      QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL, reliability=ReliabilityPolicy.RELIABLE))
yaw = lambda q: math.degrees(math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z)))
t0 = time.time(); seen = None
while time.time() - t0 < 30:
    rclpy.spin_once(n, timeout_sec=0.05)
    if "amcl" in d and d["amcl"][0] is not seen and d["amcl"][1] is not None:
        seen = d["amcl"][0]
        a, g = d["amcl"][0], d["amcl"][1]          # gt sampled when the AMCL update arrived
        ax, ay = a.pose.pose.position.x + HOME[0], a.pose.pose.position.y + HOME[1]
        gx, gy = g.pose.pose.position.x, g.pose.pose.position.y
        c = a.pose.covariance
        print(f"gt=({gx:.2f},{gy:.2f},{yaw(g.pose.pose.orientation):.0f}) amcl=({ax:.2f},{ay:.2f},{yaw(a.pose.pose.orientation):.0f}) "
              f"err dx={ax - gx:+.3f} dy={ay - gy:+.3f} |{math.hypot(ax - gx, ay - gy):.3f}| sd_xy=({math.sqrt(c[0]):.3f},{math.sqrt(c[7]):.3f}) sd_yaw={math.degrees(math.sqrt(c[35])):.1f}", flush=True)
rclpy.shutdown()
