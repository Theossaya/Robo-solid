"""Shared helpers for the Stage 5 navigation scripts (stations, poses, ground truth)."""
import math
import os
from pathlib import Path

import yaml
from ament_index_python.packages import get_package_share_directory
from geometry_msgs.msg import PoseStamped, PoseWithCovarianceStamped
from nav_msgs.msg import Odometry
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data

REPO = Path(os.environ.get("ROVER_REPO", "/mnt/c/Users/Blue/Robo-solid"))
FOOTPRINT_HALF = (0.36, 0.27)    # CAD bounding box half-extents (x, y), without padding


def stations():
    return yaml.safe_load((Path(get_package_share_directory("rover_navigation")) / "config" / "stations.yaml").read_text())


def yaw_q(yaw):
    return math.sin(yaw / 2), math.cos(yaw / 2)


def pose_stamped(nav, x, y, yaw, frame="map"):
    p = PoseStamped()
    p.header.frame_id = frame
    p.header.stamp = nav.get_clock().now().to_msg()
    p.pose.position.x, p.pose.position.y = float(x), float(y)
    p.pose.orientation.z, p.pose.orientation.w = yaw_q(yaw)
    return p


def wrap(a):
    return math.atan2(math.sin(a), math.cos(a))


class GroundTruth:
    """World-frame robot pose from /ground_truth/odom. Verified in the first Stage 5 mapping run: the Gazebo
    OdometryPublisher reports WORLD coordinates (adding the spawn pose doubled it, a constant 2.33 m 'error')."""

    def __init__(self, node, spawn_world):
        self.spawn = spawn_world
        self.msg = None
        node.create_subscription(Odometry, "/ground_truth/odom", self._cb, qos_profile_sensor_data)

    def _cb(self, m):
        self.msg = m

    def world(self):
        if self.msg is None:
            return None
        p, q = self.msg.pose.pose.position, self.msg.pose.pose.orientation
        yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
        return (p.x, p.y, wrap(yaw))


class AmclPose:
    """Latest /amcl_pose converted to world coordinates (map = world - home, home yaw 0)."""

    def __init__(self, node, home_world):
        self.home = home_world
        self.msg = None
        qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL, reliability=ReliabilityPolicy.RELIABLE)
        node.create_subscription(PoseWithCovarianceStamped, "/amcl_pose", self._cb, qos)

    def _cb(self, m):
        self.msg = m

    def world(self):
        if self.msg is None:
            return None
        p, q = self.msg.pose.pose.position, self.msg.pose.pose.orientation
        yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
        return (p.x + self.home["x"], p.y + self.home["y"], wrap(yaw + self.home["yaw"]))


def footprint_points(x, y, yaw, n=12):
    hx, hy = FOOTPRINT_HALF
    pts = []
    for i in range(n):
        t = i / n
        for (ax, ay), (bx, by) in (((hx, hy), (hx, -hy)), ((hx, -hy), (-hx, -hy)), ((-hx, -hy), (-hx, hy)), ((-hx, hy), (hx, hy))):
            px, py = ax + t * (bx - ax), ay + t * (by - ay)
            pts.append((x + math.cos(yaw) * px - math.sin(yaw) * py, y + math.sin(yaw) * px + math.cos(yaw) * py))
    return pts


def dist_to_box(pts, cx, cy, sx, sy):
    """Min distance from points to an axis-aligned box (negative if any point is inside)."""
    best = float("inf")
    for px, py in pts:
        dx, dy = abs(px - cx) - sx / 2, abs(py - cy) - sy / 2
        d = math.hypot(max(dx, 0), max(dy, 0)) if (dx > 0 or dy > 0) else max(dx, dy)
        best = min(best, d)
    return best


def wait_nav2_ready(nav, amcl, gt, settle_s=3.0):
    """Wait until goals can be sent: the NavigateToPose action server is up, AMCL publishes a pose (map->odom exists)
    and ground truth arrives, then settle_s of sim time. Replaces BasicNavigator.waitUntilNav2Active() in the tests:
    on this loaded host a lost /amcl/get_state response left it waiting forever (D-106 verification, 2026-11-01)."""
    import rclpy
    nav.nav_to_pose_client.wait_for_server()
    while amcl.world() is None or gt.world() is None:
        rclpy.spin_once(nav, timeout_sec=0.1)
    t0 = nav.get_clock().now()
    while (nav.get_clock().now() - t0).nanoseconds < settle_s * 1e9:
        rclpy.spin_once(nav, timeout_sec=0.1)


class DockAligner:
    """Dock-relative staging (F5). After a mission AMCL can be ~0.15 m off, so a staging pose taken from the map leaves
    the robot up to ~0.2 m off the dock axis, and the reversing approach then reaches the pads 20 deg askew (sim point
    turns pivot about the rear axle, D-061). The LiDAR dock detection gives the robot's offset from the dock axis
    directly; when it is too large, navigate to a staging pose computed from the detection and check again."""

    def __init__(self, node, staging_offset, max_lateral=0.05, max_heading=math.radians(5.0)):
        from tf2_ros import Buffer, TransformListener
        self.node, self.so = node, staging_offset
        self.max_lat, self.max_hdg = max_lateral, max_heading
        self.det, self.t_rx = None, 0.0
        node.create_subscription(PoseStamped, "/detected_dock_pose", self._cb, 10)
        self.buf = Buffer()
        self.tl = TransformListener(self.buf, node)

    def _cb(self, m):
        import time
        self.det, self.t_rx = m, time.monotonic()

    def fresh(self, max_age=2.0):
        """Latest detection if received within max_age s of wall time (BasicNavigator runs on wall time, the
        detection stamps are sim time, so their ages cannot be compared directly)."""
        import time
        return self.det if self.det is not None and time.monotonic() - self.t_rx <= max_age else None

    def offset(self):
        """(lateral m, heading error rad, distance along the axis m) of the robot w.r.t. the dock axis, or None."""
        m = self.fresh()
        if m is None:
            return None
        dx, dy = m.pose.position.x, m.pose.position.y
        out = 2 * math.atan2(m.pose.orientation.z, m.pose.orientation.w) + math.pi    # docked heading, base frame
        rx = math.cos(-out) * -dx - math.sin(-out) * -dy
        ry = math.sin(-out) * -dx + math.cos(-out) * -dy
        return ry, wrap(-out), rx

    def aligned(self):
        o = self.offset()
        return o is not None and abs(o[0]) <= self.max_lat and abs(o[1]) <= self.max_hdg

    def staging_goal(self, nav):
        """Staging pose (map frame) computed from the latest detection, or None."""
        from rclpy.time import Time
        m = self.fresh()
        if m is None:
            return None
        try:
            t = self.buf.lookup_transform("map", "base_footprint", Time())
        except Exception:
            return None
        dx, dy = m.pose.position.x, m.pose.position.y
        out = 2 * math.atan2(m.pose.orientation.z, m.pose.orientation.w) + math.pi
        sx, sy = dx + self.so * math.cos(out), dy + self.so * math.sin(out)          # base frame
        q = t.transform.rotation
        ty = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
        mx = t.transform.translation.x + math.cos(ty) * sx - math.sin(ty) * sy
        my = t.transform.translation.y + math.sin(ty) * sx + math.cos(ty) * sy
        return pose_stamped(nav, mx, my, wrap(ty + out))


def _dur(seconds):
    from rclpy.duration import Duration
    return Duration(seconds=seconds)


def _spin(node, timeout_sec):
    import rclpy
    rclpy.spin_once(node, timeout_sec=timeout_sec)


def prealign(nav, aligner, tries=3):
    """Dock-relative staging: correct the staging pose from the dock detection until on the dock axis (D-080)."""
    log = []
    for _ in range(tries):
        t0 = nav.get_clock().now()
        while aligner.offset() is None and nav.get_clock().now() - t0 < _dur(3.0):
            _spin(nav, timeout_sec=0.1)
        o = aligner.offset()
        log.append(None if o is None else [round(o[0], 3), round(math.degrees(o[1]), 1), round(o[2], 3)])
        if o is None or aligner.aligned():
            break
        goal = aligner.staging_goal(nav)
        if goal is None:
            break
        nav.goToPose(goal)
        while not nav.isTaskComplete():
            _spin(nav, timeout_sec=0.1)
    # heading trim: a staging goal only gets within Nav2's yaw tolerance (5.7 deg), and the reversing approach does not
    # remove it; spin in place by the measured heading error (small spin -> ~0.21 m/rad sideways pivot drift, D-061)
    for _ in range(2):
        o = aligner.offset()
        if o is None or abs(o[1]) <= math.radians(2.0):
            break
        nav.spin(spin_dist=-o[1], time_allowance=20)
        while not nav.isTaskComplete():
            _spin(nav, timeout_sec=0.1)
        t0 = nav.get_clock().now()
        while nav.get_clock().now() - t0 < _dur(1.0):
            _spin(nav, timeout_sec=0.1)
        o2 = aligner.offset()
        log.append(["trim"] + (None if o2 is None else [round(o2[0], 3), round(math.degrees(o2[1]), 1), round(o2[2], 3)]))
    return log
