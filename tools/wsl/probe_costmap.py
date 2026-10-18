"""Live probe: lethal / inscribed / unknown cells of the local costmap within 1 m of the robot (base frame)."""
import math
import time

import rclpy
from nav2_msgs.msg import Costmap
from rclpy.node import Node
from tf2_ros import Buffer, TransformListener

rclpy.init()
n = Node("probe_costmap", parameter_overrides=[rclpy.parameter.Parameter("use_sim_time", value=True)])
buf = Buffer(); TransformListener(buf, n)
d = {}
n.create_subscription(Costmap, "/local_costmap/costmap_raw", lambda m: d.__setitem__("cm", m), 1)
t0 = time.time()
while time.time() - t0 < 20 and "cm" not in d:
    rclpy.spin_once(n, timeout_sec=0.1)
cm = d["cm"]
for _ in range(30):
    rclpy.spin_once(n, timeout_sec=0.1)
tf = buf.lookup_transform(cm.header.frame_id, "base_footprint", rclpy.time.Time())
tx, ty = tf.transform.translation.x, tf.transform.translation.y
q = tf.transform.rotation
yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
md = cm.metadata
print(f"costmap frame {cm.header.frame_id} {md.size_x}x{md.size_y} res {md.resolution:.3f}; robot ({tx:.2f},{ty:.2f},{math.degrees(yaw):.0f} deg)")
hits = {}
for j in range(md.size_y):
    for i in range(md.size_x):
        c = cm.data[j * md.size_x + i]
        if c < 253:
            continue
        wx = md.origin.position.x + (i + 0.5) * md.resolution
        wy = md.origin.position.y + (j + 0.5) * md.resolution
        dx, dy = wx - tx, wy - ty
        bx, by = math.cos(-yaw) * dx - math.sin(-yaw) * dy, math.sin(-yaw) * dx + math.cos(-yaw) * dy
        r = math.hypot(bx, by)
        if r < 1.0:
            hits.setdefault(c, []).append((round(r, 2), round(bx, 2), round(by, 2)))
for c, pts in sorted(hits.items()):
    pts.sort()
    print(f"cost {c}: {len(pts)} cells within 1 m; nearest {pts[:8]}")
if not hits:
    print("no cells >= 253 within 1 m")
rclpy.shutdown()
