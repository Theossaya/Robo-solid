"""Pan/tilt step-response probe (Stage 6 debug): log joint positions at ~4 Hz (sim time) before and after an aim call."""
import math
import threading
import time

import rclpy
from rclpy.node import Node
from rover_interfaces.srv import Aim
from sensor_msgs.msg import JointState

rclpy.init()
n = Node("probe_pan", parameter_overrides=[rclpy.parameter.Parameter("use_sim_time", value=True)])
d = {}
n.create_subscription(JointState, "/joint_states",
                      lambda m: d.update({k: (v, w) for k, v, w in zip(m.name, m.position, m.velocity or [0] * len(m.name))
                                          if k in ("pan_joint", "tilt_joint")}), 50)
cli = n.create_client(Aim, "/pan_tilt/aim")
cli.wait_for_service(timeout_sec=60)
res = {}
t0 = time.time()
last = -1.0
called = False
while time.time() - t0 < 40:
    rclpy.spin_once(n, timeout_sec=0.02)
    st = n.get_clock().now().nanoseconds * 1e-9
    if not called and time.time() - t0 > 4:
        called = True
        fut = cli.call_async(Aim.Request(pan_deg=-30.0, tilt_deg=-10.0, timeout_s=10.0))
        fut.add_done_callback(lambda f: res.update(r=f.result(), t=n.get_clock().now().nanoseconds * 1e-9))
        print(f"t_sim {st:.2f}: aim(-30, -10) sent", flush=True)
    if "r" in res:
        print(f"t_sim {res['t']:.2f}: aim returned success={res['r'].success} pan_measured={res['r'].pan_measured_deg:.2f}", flush=True)
        res.clear()
        res["done"] = True
    if st - last >= 0.25 and "pan_joint" in d:
        last = st
        (p, pv), (t, tv) = d["pan_joint"], d["tilt_joint"]
        print(f"t_sim {st:.2f}: pan {math.degrees(p):7.2f} deg ({math.degrees(pv):6.1f} deg/s)  tilt {math.degrees(t):6.2f}", flush=True)
rclpy.shutdown()
