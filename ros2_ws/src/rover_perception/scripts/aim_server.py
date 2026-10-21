#!/usr/bin/env python3
"""Pan/tilt aim service (Stage 6): /pan_tilt/aim (rover_interfaces/srv/Aim).

Limits come from the URDF joint limits in /robot_description, which are generated from robot_params.yaml
(requirements.pan_range_deg / tilt_range_deg), so the YAML stays the only source. A request outside the limits is
clamped and reported. The setpoint is ramped at RAMP_RAD_S to the position controller (/pan_tilt_controller/commands);
"reached" = /joint_states within TOL_DEG of the target for SETTLE_S of sim time, before the request timeout.
"""
import math
import threading
import xml.etree.ElementTree as ET

import rclpy
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from rover_interfaces.srv import Aim
from sensor_msgs.msg import JointState
from std_msgs.msg import Float64MultiArray, String

JOINTS = ("pan_joint", "tilt_joint")
TOL_DEG = 0.5
RAMP_RAD_S = 0.6          # setpoint ramp speed (~34 deg/s), below the 1.5 rad/s joint velocity limit (URDF)
SETTLE_S = 0.5            # sim seconds the joints must stay within TOL_DEG to count as reached


class AimServer(Node):
    def __init__(self):
        super().__init__("pan_tilt_aim", parameter_overrides=[rclpy.parameter.Parameter("use_sim_time", value=True)])
        self.cb = ReentrantCallbackGroup()
        self.limits, self.pos = {}, {}
        self.settled = threading.Condition()
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL, reliability=ReliabilityPolicy.RELIABLE)
        self.create_subscription(String, "/robot_description", self.on_urdf, latched, callback_group=self.cb)
        self.create_subscription(JointState, "/joint_states", self.on_js, 20, callback_group=self.cb)
        self.pub = self.create_publisher(Float64MultiArray, "/pan_tilt_controller/commands", 10)
        self.srv = None          # advertised once the joint limits are known, so clients' wait_for_service covers it

    def on_urdf(self, msg):
        root = ET.fromstring(msg.data)
        for j in root.findall("joint"):
            lim = j.find("limit")
            if j.get("name") in JOINTS and lim is not None:
                self.limits[j.get("name")] = (float(lim.get("lower")), float(lim.get("upper")))
        self.get_logger().info("limits (deg): " + ", ".join(
            f"{k} {math.degrees(lo):.1f}..{math.degrees(hi):.1f}" for k, (lo, hi) in self.limits.items()))
        if self.srv is None and len(self.limits) == len(JOINTS):
            self.srv = self.create_service(Aim, "/pan_tilt/aim", self.on_aim, callback_group=self.cb)

    def on_js(self, msg):
        with self.settled:
            for n, p in zip(msg.name, msg.position):
                if n in JOINTS:
                    self.pos[n] = p
            self.settled.notify_all()

    def on_aim(self, req, res):
        if len(self.limits) < 2:
            res.success, res.message = False, "joint limits not received from /robot_description yet"
            return res
        want = {"pan_joint": math.radians(req.pan_deg), "tilt_joint": math.radians(req.tilt_deg)}
        cmd = {k: min(max(v, self.limits[k][0]), self.limits[k][1]) for k, v in want.items()}
        # URDF limits are rounded to 6 decimals (rad): ignore sub-0.006 deg differences when reporting a clamp
        res.clamped = any(abs(cmd[k] - want[k]) > 1e-4 for k in JOINTS)
        res.pan_cmd_deg, res.tilt_cmd_deg = math.degrees(cmd["pan_joint"]), math.degrees(cmd["tilt_joint"])
        timeout = req.timeout_s if req.timeout_s > 0 else 5.0
        now = lambda: self.get_clock().now().nanoseconds * 1e-9  # noqa: E731
        t0 = now()
        t_end = t0 + timeout
        # Ramp the setpoint at RAMP_RAD_S (sim time) like a servo profile. A single step made Gazebo's position
        # interface drive the joint at its velocity limit and it overshot by up to ~100 deg before settling (D-088).
        start = {k: self.pos.get(k, cmd[k]) for k in JOINTS}
        span = max(abs(cmd[k] - start[k]) for k in JOINTS)
        t_ramp = span / RAMP_RAD_S
        ok, inside_since = False, None
        while now() < t_end:
            f = 1.0 if t_ramp <= 0 else min((now() - t0) / t_ramp, 1.0)
            self.pub.publish(Float64MultiArray(data=[start[k] + f * (cmd[k] - start[k]) for k in JOINTS]))
            with self.settled:
                inside = f >= 1.0 and all(k in self.pos and abs(self.pos[k] - cmd[k]) < math.radians(TOL_DEG) for k in JOINTS)
                if inside:
                    inside_since = inside_since if inside_since is not None else now()
                    if now() - inside_since >= SETTLE_S:        # stayed within tolerance: settled, not passing through
                        ok = True
                        break
                else:
                    inside_since = None
                self.settled.wait(timeout=0.02)
        res.pan_measured_deg = math.degrees(self.pos.get("pan_joint", float("nan")))
        res.tilt_measured_deg = math.degrees(self.pos.get("tilt_joint", float("nan")))
        res.success = ok
        res.message = ("reached" if ok else f"not within {TOL_DEG} deg after {timeout} s") + (" (clamped to joint limits)" if res.clamped else "")
        return res


def main():
    rclpy.init()
    node = AimServer()
    ex = MultiThreadedExecutor(num_threads=4)
    ex.add_node(node)
    try:
        ex.spin()
    except KeyboardInterrupt:
        pass
    rclpy.shutdown()


if __name__ == "__main__":
    main()
