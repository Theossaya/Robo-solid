#!/usr/bin/env python3
"""Stage 2 drive tests: commanded vs ground-truth motion in Gazebo.

Ground truth (/ground_truth/odom) is used ONLY to evaluate; the robot is driven open-loop
or closed-loop on its own estimates (wheel odom / EKF), exactly as it would be for real.

Tests
  open_forward   v = 0.4 m/s for 5 s     -> wheel-odom distance scale error
  open_spin      w = 0.5 rad/s for 8 s   -> effective track (wheel_separation_multiplier)
  gate_forward   drive until EKF says 2 m      -> ground-truth error must be <= 5 %
  gate_turn      turn until EKF yaw = +90 deg  -> ground-truth error must be <= 5 deg
  arc            v 0.4, w 0.3 for 6 s    -> EKF pose error vs ground truth
  timeout_stop   stop publishing at 0.4 m/s -> robot must stop (cmd_vel_timeout)

Usage: ros2 run rover_bringup drive_test.py --ros-args -p label:=baseline -p use_sim_time:=true
"""
import json
import math
import os
import time
from pathlib import Path

import rclpy
from geometry_msgs.msg import TwistStamped
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data


def yaw_of(msg: Odometry) -> float:
    q = msg.pose.pose.orientation
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


def wrap(a: float) -> float:
    return math.atan2(math.sin(a), math.cos(a))


class Track:
    """Pose stream with unwrapped yaw."""

    def __init__(self):
        self.msg = None
        self.yaw_unwrapped = 0.0
        self._last_yaw = None

    def update(self, msg: Odometry):
        q = msg.pose.pose.orientation
        roll = math.degrees(math.atan2(2 * (q.w * q.x + q.y * q.z), 1 - 2 * (q.x * q.x + q.y * q.y)))
        pitch = math.degrees(math.asin(max(-1.0, min(1.0, 2 * (q.w * q.y - q.z * q.x)))))
        self.max_abs_roll = max(getattr(self, "max_abs_roll", 0.0), abs(roll))
        self.max_abs_pitch = max(getattr(self, "max_abs_pitch", 0.0), abs(pitch))
        y = yaw_of(msg)
        if self._last_yaw is not None:
            self.yaw_unwrapped += wrap(y - self._last_yaw)
        self._last_yaw = y
        self.msg = msg

    def xy(self):
        p = self.msg.pose.pose.position
        return p.x, p.y

    def snapshot(self):
        x, y = self.xy()
        return {"x": x, "y": y, "yaw": self.yaw_unwrapped}


def delta(a: dict, b: dict) -> dict:
    return {"dist": math.hypot(b["x"] - a["x"], b["y"] - a["y"]), "dyaw_deg": math.degrees(b["yaw"] - a["yaw"])}


class DriveTest(Node):
    def __init__(self):
        super().__init__("drive_test")
        self.declare_parameter("label", "run")
        self.declare_parameter("mode", "full")   # full | terrain
        self.declare_parameter("out_dir", os.environ.get("ROVER_REPO", ".") + "/results/stage2")
        self.pub = self.create_publisher(TwistStamped, "/cmd_vel", 10)   # controller input remapped to /cmd_vel
        self.gt, self.ekf, self.wheel = Track(), Track(), Track()
        self.create_subscription(Odometry, "/ground_truth/odom", self.gt.update, qos_profile_sensor_data)
        self.create_subscription(Odometry, "/odometry/filtered", self.ekf.update, 10)
        self.create_subscription(Odometry, "/diff_drive_controller/odom", self.wheel.update, 10)

    # ---------------------------------------------------------------- helpers
    def now(self) -> float:
        return self.get_clock().now().nanoseconds * 1e-9

    def spin_for(self, seconds: float, v: float | None = None, w: float = 0.0, until=None):
        """Spin (sim time); publish (v, w) at 20 Hz unless v is None. Optional early-exit predicate."""
        t_end = self.now() + seconds
        next_pub = 0.0
        while rclpy.ok() and self.now() < t_end:
            rclpy.spin_once(self, timeout_sec=0.01)
            if until is not None and until():
                break
            if v is not None and self.now() >= next_pub:
                self.send(v, w)
                next_pub = self.now() + 0.05

    def send(self, v: float, w: float):
        m = TwistStamped()
        m.header.stamp = self.get_clock().now().to_msg()
        m.header.frame_id = "base_footprint"
        m.twist.linear.x, m.twist.angular.z = float(v), float(w)
        self.pub.publish(m)

    def stop_and_settle(self, s: float = 2.0):
        self.spin_for(s, v=0.0, w=0.0)

    def snaps(self):
        return {"gt": self.gt.snapshot(), "ekf": self.ekf.snapshot(), "wheel": self.wheel.snapshot()}

    def wait_ready(self, timeout=120.0):
        t0 = time.time()
        while time.time() - t0 < timeout:
            rclpy.spin_once(self, timeout_sec=0.1)
            if all(t.msg is not None for t in (self.gt, self.ekf, self.wheel)) and self.now() > 0:
                # Real-time factor over 3 s of wall time
                s0, w0 = self.now(), time.time()
                while time.time() - w0 < 3.0:
                    rclpy.spin_once(self, timeout_sec=0.05)
                self.rtf = (self.now() - s0) / (time.time() - w0)
                return True
        return False

    # ---------------------------------------------------------------- tests
    def run_open(self, name, v, w, seconds):
        a = self.snaps()
        self.spin_for(seconds, v=v, w=w)
        self.stop_and_settle()
        b = self.snaps()
        return {k: delta(a[k], b[k]) for k in a} | {"cmd": {"v": v, "w": w, "t": seconds}}

    def steady_yaw_rate(self, w, seconds=8.0, skip=2.0):
        """Ground-truth yaw rate in steady state (after accel ramp) for commanded w."""
        self.spin_for(skip, v=0.0, w=w)
        y0, t0 = self.gt.yaw_unwrapped, self.now()
        self.spin_for(seconds - skip, v=0.0, w=w)
        rate = (self.gt.yaw_unwrapped - y0) / (self.now() - t0)
        self.stop_and_settle()
        return rate

    def gate_forward(self, target=2.0):
        a = self.snaps()
        sx, sy = self.ekf.xy()
        dist = lambda: math.hypot(self.ekf.xy()[0] - sx, self.ekf.xy()[1] - sy)  # noqa: E731
        t_end = self.now() + 30
        while rclpy.ok() and dist() < target and self.now() < t_end:
            rem = target - dist()
            self.spin_for(0.05, v=0.4 if rem > 0.3 else max(0.05, rem * 1.2), w=0.0)
        self.stop_and_settle()
        b = self.snaps()
        d = {k: delta(a[k], b[k]) for k in a}
        err = (d["gt"]["dist"] - target) / target * 100
        return d | {"target_m": target, "gt_error_pct": err, "pass": abs(err) <= 5.0}

    def gate_turn(self, target_deg=90.0):
        a = self.snaps()
        y0 = self.ekf.yaw_unwrapped
        target = math.radians(target_deg)
        t_end = self.now() + 30
        while rclpy.ok() and (self.ekf.yaw_unwrapped - y0) < target and self.now() < t_end:
            rem = target - (self.ekf.yaw_unwrapped - y0)
            self.spin_for(0.05, v=0.0, w=0.5 if rem > 0.3 else max(0.08, rem * 1.5))
        self.stop_and_settle()
        b = self.snaps()
        d = {k: delta(a[k], b[k]) for k in a}
        err = d["gt"]["dyaw_deg"] - target_deg
        return d | {"target_deg": target_deg, "gt_error_deg": err, "pass": abs(err) <= 5.0}

    def timeout_stop(self):
        self.spin_for(3.0, v=0.4, w=0.0)
        x0, y0 = self.gt.xy()
        t0 = self.now()
        moving = lambda: math.hypot(self.gt.msg.twist.twist.linear.x, self.gt.msg.twist.twist.linear.y) > 0.02  # noqa
        self.spin_for(5.0, v=None, until=lambda: not moving())
        t_stop = self.now() - t0
        x1, y1 = self.gt.xy()
        self.stop_and_settle()
        return {"time_to_stop_s": t_stop, "coast_distance_m": math.hypot(x1 - x0, y1 - y0),
                "pass": t_stop < 2.0}

    def terrain(self, target=2.5):
        """Closed-loop straight run on EKF over a terrain feature; report ground-truth tracking."""
        p0 = self.gt.msg.pose.pose.position
        yaw0 = self.gt.yaw_unwrapped
        self.gt.max_abs_roll = self.gt.max_abs_pitch = 0.0
        res = self.gate_forward(target)
        res["gt_max_abs_roll_deg"] = self.gt.max_abs_roll
        res["gt_max_abs_pitch_deg"] = self.gt.max_abs_pitch
        p1 = self.gt.msg.pose.pose.position
        dx, dy = p1.x - p0.x, p1.y - p0.y
        along = dx * math.cos(yaw0) + dy * math.sin(yaw0)
        res.update({
            "gt_horizontal_along_m": along,
            "gt_lateral_drift_m": -dx * math.sin(yaw0) + dy * math.cos(yaw0),
            "gt_yaw_drift_deg": math.degrees(self.gt.yaw_unwrapped - yaw0),
            "gt_z_gain_m": p1.z - p0.z,
            "wheel_vs_gt_dist_err_pct": (res["wheel"]["dist"] - res["gt"]["dist"]) / res["gt"]["dist"] * 100,
        })
        res["pass"] = abs(res["gt_error_pct"]) <= 5.0 and abs(res["gt_yaw_drift_deg"]) <= 5.0
        return res

    def run(self):
        if not self.wait_ready():
            raise RuntimeError("topics not available (gt / ekf / wheel odom)")
        self.stop_and_settle(3.0)
        res = {"label": self.get_parameter("label").value}
        if self.get_parameter("mode").value == "terrain":
            res["terrain"] = self.terrain()
            res["gate_pass"] = res["terrain"]["pass"]
            return self.save(res, f"terrain err {res['terrain']['gt_error_pct']:+.2f}% "
                                  f"yaw drift {res['terrain']['gt_yaw_drift_deg']:+.2f} deg "
                                  f"z gain {res['terrain']['gt_z_gain_m']:.3f} m "
                                  f"max roll {res['terrain']['gt_max_abs_roll_deg']:.1f} deg "
                                  f"max pitch {res['terrain']['gt_max_abs_pitch_deg']:.1f} deg "
                                  f"lateral {res['terrain']['gt_lateral_drift_m'] * 1000:+.0f} mm")

        res["open_forward"] = self.run_open("open_forward", 0.4, 0.0, 5.0)
        of = res["open_forward"]
        of["wheel_odom_scale_error_pct"] = (of["wheel"]["dist"] - of["gt"]["dist"]) / of["gt"]["dist"] * 100

        w_cmd = 0.5
        w_act = self.steady_yaw_rate(w_cmd)
        res["open_spin"] = {"w_cmd": w_cmd, "w_gt_steady": w_act,
                            "suggested_wheel_separation_multiplier_factor": w_cmd / w_act if w_act else None}
        res["open_spin_wheel_vs_gt"] = self.run_open("open_spin", 0.0, w_cmd, 2 * math.pi / w_cmd)

        res["gate_forward"] = self.gate_forward()
        res["gate_turn"] = self.gate_turn()
        res["arc"] = self.run_open("arc", 0.4, 0.3, 6.0)
        g, e = res["arc"]["gt"], res["arc"]["ekf"]
        res["arc"]["ekf_vs_gt_dist_err_m"] = e["dist"] - g["dist"]
        res["arc"]["ekf_vs_gt_yaw_err_deg"] = e["dyaw_deg"] - g["dyaw_deg"]
        res["timeout_stop"] = self.timeout_stop()
        res["gate_pass"] = res["gate_forward"]["pass"] and res["gate_turn"]["pass"] and res["timeout_stop"]["pass"]
        return self.save(res, f"forward gt err {res['gate_forward']['gt_error_pct']:+.2f}% | "
                              f"ekf-vs-gt fwd {res['gate_forward']['ekf']['dist'] - res['gate_forward']['gt']['dist']:+.3f} m | "
                              f"turn gt err {res['gate_turn']['gt_error_deg']:+.2f} deg | "
                              f"spin w_gt/w_cmd {w_act / w_cmd:.3f} | stop {res['timeout_stop']['time_to_stop_s']:.2f}s")

    def save(self, res, summary):
        res["rtf_estimate"] = self.rtf
        out = Path(self.get_parameter("out_dir").value)
        out.mkdir(parents=True, exist_ok=True)
        path = out / f"drive_test_{res['label']}.json"
        path.write_text(json.dumps(res, indent=2))
        self.get_logger().info(f"{summary} | RTF {self.rtf:.2f} | GATE {'PASS' if res['gate_pass'] else 'FAIL'} -> {path}")
        return res


def main():
    rclpy.init()
    node = DriveTest()
    try:
        node.run()
    finally:
        node.send(0.0, 0.0)
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
