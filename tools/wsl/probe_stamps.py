"""Live probe (15 s): age of cmd_vel header stamps (sim time) at each stage of the Nav2 velocity chain."""
import time

import rclpy
from geometry_msgs.msg import TwistStamped
from rclpy.node import Node

TOPICS = ["/cmd_vel_nav", "/cmd_vel_smoothed", "/cmd_vel"]
rclpy.init()
n = Node("probe_stamps", parameter_overrides=[rclpy.parameter.Parameter("use_sim_time", value=True)])
ages = {t: [] for t in TOPICS}
gaps = {t: [] for t in TOPICS}
last = {}


def cb(topic):
    def f(m):
        now = n.get_clock().now().nanoseconds * 1e-9
        ages[topic].append(now - (m.header.stamp.sec + m.header.stamp.nanosec * 1e-9))
        if topic in last:
            gaps[topic].append(now - last[topic])
        last[topic] = now
    return f


for t in TOPICS:
    n.create_subscription(TwistStamped, t, cb(t), 10)
t0 = time.time()
while time.time() - t0 < 15:
    rclpy.spin_once(n, timeout_sec=0.05)
for t in TOPICS:
    a, g = sorted(ages[t]), sorted(gaps[t])
    if a:
        print(f"{t}: n={len(a)} stamp age sim-s median={a[len(a)//2]:.3f} p95={a[int(len(a)*.95)]:.3f} max={a[-1]:.3f} | "
              f"arrival gap median={g[len(g)//2] if g else 0:.3f} max={g[-1] if g else 0:.3f} >0.25s: {sum(x > 0.25 for x in g)}")
    else:
        print(f"{t}: no messages")
rclpy.shutdown()
