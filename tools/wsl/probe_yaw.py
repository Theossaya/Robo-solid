"""Live probe (15 s): commanded yaw rate (/cmd_vel_nav, /cmd_vel) vs measured (EKF, wheel odom, ground truth)."""
import time

import rclpy
from geometry_msgs.msg import TwistStamped
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data

rclpy.init()
n = Node("probe_yaw", parameter_overrides=[rclpy.parameter.Parameter("use_sim_time", value=True)])
d = {}
for k, t, typ, q in [("nav", "/cmd_vel_nav", TwistStamped, 10), ("out", "/cmd_vel", TwistStamped, 10),
                     ("ekf", "/odometry/filtered", Odometry, 10), ("wheel", "/diff_drive_controller/odom", Odometry, 10),
                     ("gt", "/ground_truth/odom", Odometry, qos_profile_sensor_data)]:
    n.create_subscription(typ, t, (lambda k: lambda m: d.__setitem__(k, m))(k), q)
t0 = time.time(); last = 0
while time.time() - t0 < 15:
    rclpy.spin_once(n, timeout_sec=0.05)
    if time.time() - last > 0.5:
        last = time.time()
        w = lambda k: f"{d[k].twist.angular.z:+.3f}" if k in ("nav", "out") and k in d else (f"{d[k].twist.twist.angular.z:+.3f}" if k in d else "  -   ")
        vx = f"{d['gt'].twist.twist.linear.x:+.3f}" if "gt" in d else "-"
        print(f"wz cmd_nav={w('nav')} cmd_out={w('out')} | ekf={w('ekf')} wheel={w('wheel')} gt={w('gt')} gt_vx={vx}", flush=True)
rclpy.shutdown()
