"""Keepout check (D-084): global costmap cost inside the R2/dead-end channel and in the dead-end's north opening."""
import time

import rclpy
from nav_msgs.msg import OccupancyGrid
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy

HOME = (1.2, 2.0)
PTS = {"channel centre (13.6, 1.5)": (13.6, 1.5), "channel top (13.66, 2.9)": (13.66, 2.9),
       "dead-end opening (15.1, 3.6)": (15.1, 3.6), "east of R2, north (14.5, 6.0)": (14.5, 6.0)}
rclpy.init()
n = Node("check_keepout", parameter_overrides=[rclpy.parameter.Parameter("use_sim_time", value=True)])
d = {}
n.create_subscription(OccupancyGrid, "/global_costmap/costmap", lambda m: d.__setitem__("g", m),
                      QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL, reliability=ReliabilityPolicy.RELIABLE))
t0 = time.time()
while "g" not in d and time.time() - t0 < 30:
    rclpy.spin_once(n, timeout_sec=0.2)
g = d.get("g")
if not g:
    print("no global costmap")
else:
    info = g.info
    for name, (wx, wy) in PTS.items():
        c = int((wx - HOME[0] - info.origin.position.x) / info.resolution)
        r = int((wy - HOME[1] - info.origin.position.y) / info.resolution)
        print(f"{name}: cost {g.data[r * info.width + c]}")
rclpy.shutdown()
