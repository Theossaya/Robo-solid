"""Trace the source of the phantom lethal band across the IP-05 dead-end (D-106 root cause).

For every /scan, each ray endpoint is projected twice:
  costmap view  TF map <- lidar_link at the scan stamp, 2-D (what the global costmap's obstacle layer marks)
  truth view    ground-truth base_footprint pose incl. roll/pitch (map = world - home) + the static lidar mount, 3-D
Rays whose costmap-view endpoint falls in the band box, or whose truth-view endpoint is at floor level (z < 0.03 m)
within obstacle range, are logged with the robot's ground-truth roll/pitch and the AMCL (TF) vs truth error.
Writes results/stage7/phantom_trace.json every 30 s and on exit. Run next to nav.launch.py (ip05_barrier_probe.sh).
"""
import bisect
import json
import math
import signal

import numpy as np
import rclpy
import rclpy.parameter
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import LaserScan
from tf2_ros import Buffer, TransformListener

REPO = "/mnt/c/Users/Blue/Robo-solid"
HOME = (1.2, 2.0)                               # world pose of the map origin (stations.yaml home)
BAND = ((13.15, 14.75), (-0.05, 0.35))          # map frame, from results/stage7/ip05_barrier_probe.txt
OBST_MAX = 6.0                                  # obstacle layer obstacle_max_range


def rpy(q):
    x, y, z, w = q.x, q.y, q.z, q.w
    roll = math.atan2(2 * (w * x + y * z), 1 - 2 * (x * x + y * y))
    pitch = math.asin(max(-1.0, min(1.0, 2 * (w * y - z * x))))
    yaw = math.atan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z))
    return roll, pitch, yaw


def rot(r, p, y):
    cr, sr, cp, sp, cy, sy = math.cos(r), math.sin(r), math.cos(p), math.sin(p), math.cos(y), math.sin(y)
    return np.array([[cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
                     [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
                     [-sp, cp * sr, cp * cr]])


class Trace(Node):
    def __init__(self):
        super().__init__("phantom_trace")
        self.set_parameters([rclpy.parameter.Parameter("use_sim_time", value=True)])
        self.buf = Buffer()
        self.tl = TransformListener(self.buf, self)
        self.gt_t, self.gt = [], []
        self.mount = None
        self.out = {"band_box_map": BAND, "scans": 0, "tf_fail": 0, "band_scans": [], "floor_scans": [],
                    "tilt_max_deg": {"roll": 0.0, "pitch": 0.0}, "tilt_hist_deg": {}}
        self.create_subscription(Odometry, "/ground_truth/odom", self._gt, qos_profile_sensor_data)
        self.create_subscription(LaserScan, "/scan", self._scan, qos_profile_sensor_data)
        self.create_timer(30.0, self.save)

    def _gt(self, m):
        t = Time.from_msg(m.header.stamp).nanoseconds * 1e-9
        p, q = m.pose.pose.position, m.pose.pose.orientation
        r, pi, y = rpy(q)
        self.gt_t.append(t)
        self.gt.append((p.x - HOME[0], p.y - HOME[1], p.z, r, pi, y))
        if len(self.gt_t) > 4000:
            del self.gt_t[:2000], self.gt[:2000]
        tm = self.out["tilt_max_deg"]
        tm["roll"], tm["pitch"] = max(tm["roll"], abs(math.degrees(r))), max(tm["pitch"], abs(math.degrees(pi)))
        k = str(int(max(abs(math.degrees(r)), abs(math.degrees(pi)))))
        self.out["tilt_hist_deg"][k] = self.out["tilt_hist_deg"].get(k, 0) + 1

    def _gt_at(self, t):
        i = bisect.bisect_left(self.gt_t, t)
        cand = [j for j in (i - 1, i) if 0 <= j < len(self.gt_t)]
        if not cand:
            return None, None
        j = min(cand, key=lambda j: abs(self.gt_t[j] - t))
        return self.gt[j], self.gt_t[j] - t

    def _scan(self, s):
        self.out["scans"] += 1
        stamp = Time.from_msg(s.header.stamp)
        t = stamp.nanoseconds * 1e-9
        try:
            tf = self.buf.lookup_transform("map", s.header.frame_id, stamp)
            if self.mount is None:
                m = self.buf.lookup_transform("base_footprint", s.header.frame_id, Time()).transform.translation
                self.mount = np.array([m.x, m.y, m.z])
        except Exception:
            self.out["tf_fail"] += 1
            return
        tx, ty = tf.transform.translation.x, tf.transform.translation.y
        tyaw = rpy(tf.transform.rotation)[2]
        r = np.asarray(s.ranges, dtype=float)
        a = s.angle_min + np.arange(len(r)) * s.angle_increment
        ok = np.isfinite(r) & (r >= s.range_min) & (r < s.range_max) & (r <= OBST_MAX)
        ex, ey = tx + r * np.cos(a + tyaw), ty + r * np.sin(a + tyaw)
        in_band = ok & (ex >= BAND[0][0]) & (ex <= BAND[0][1]) & (ey >= BAND[1][0]) & (ey <= BAND[1][1])
        g, dt = self._gt_at(t)
        floor = np.zeros_like(ok)
        gz = None
        if g is not None and self.mount is not None:
            R = rot(g[3], g[4], g[5])
            o = np.array([g[0], g[1], g[2]]) + R @ self.mount
            d = R @ np.vstack([np.cos(a), np.sin(a), np.zeros_like(a)])
            gz = o[2] + r * d[2]
            floor = ok & (gz < 0.03)
        if not in_band.any() and not floor.any():
            return
        rec = {"t": round(t, 3), "tf_pose_map": [round(tx, 3), round(ty, 3), round(math.degrees(tyaw), 2)],
               "rays": int(in_band.sum()), "floor_rays": int(floor.sum())}
        if g is not None:
            rec.update({"gt_pose_map": [round(g[0], 3), round(g[1], 3), round(math.degrees(g[5]), 2)],
                        "gt_z": round(g[2], 4), "gt_roll_deg": round(math.degrees(g[3]), 2),
                        "gt_pitch_deg": round(math.degrees(g[4]), 2), "gt_dt_s": round(dt, 3),
                        "tf_vs_gt_err_m": round(math.hypot(tx - g[0], ty - g[1]), 3),
                        "tf_vs_gt_yaw_deg": round(math.degrees(math.atan2(math.sin(tyaw - g[5]), math.cos(tyaw - g[5]))), 2)})
        idx = np.flatnonzero(in_band if in_band.any() else floor)[:12]
        rec["sample"] = [{"ang_deg": round(math.degrees(a[i]), 1), "range": round(r[i], 3), "end_map": [round(ex[i], 2), round(ey[i], 2)],
                          "truth_end_z": None if gz is None else round(float(gz[i]), 3)} for i in idx]
        (self.out["band_scans"] if in_band.any() else self.out["floor_scans"]).append(rec)
        for k in ("band_scans", "floor_scans"):
            if len(self.out[k]) > 3000:
                del self.out[k][1000:2000]

    def save(self):
        with open(f"{REPO}/results/stage7/phantom_trace.json", "w") as f:
            json.dump(self.out, f, indent=1)


def main():
    rclpy.init()
    n = Trace()
    signal.signal(signal.SIGTERM, lambda *_: (_ for _ in ()).throw(KeyboardInterrupt()))
    try:
        rclpy.spin(n)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    n.save()
    print(f"PHANTOM TRACE: scans {n.out['scans']}, band scans {len(n.out['band_scans'])}, floor scans {len(n.out['floor_scans'])}, "
          f"tilt max {n.out['tilt_max_deg']}", flush=True)


if __name__ == "__main__":
    main()
