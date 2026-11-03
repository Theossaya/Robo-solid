#!/usr/bin/env python3
"""Inspection mission executive (Stage 7): ROS adapter around rover_mission_core.mission_core.Mission.

Points: stations.yaml (mission_order, map poses, camera_aim_deg, asset IDs). IO:
  navigate   Nav2 NavigateToPose via BasicNavigator (sim time), one attempt per call, `nav_timeout_s`
  aim        /pan_tilt/aim (rover_interfaces/Aim)
  inspect    /perception/inspect (rover_interfaces/Inspect), bounded by the inspection time left
  battery    /battery_state percentage (sim_battery.py in simulation)
  go_home    Nav2 to the dock staging pose; dock: dock-relative pre-alignment + opennav_docking (as in Stage 5)
State changes are published as JSON on /mission/state. The report goes to <output_dir>/mission_report.json.
No ground truth is used here; evaluation against ground truth is done offline from the rosbag.
"""
import json
import sys
from pathlib import Path

import rclpy
import rclpy.parameter
from ament_index_python.packages import get_package_prefix, get_package_share_directory
from nav2_simple_commander.robot_navigator import BasicNavigator, TaskResult
from rclpy.duration import Duration
from rover_interfaces.srv import Aim, Inspect
from sensor_msgs.msg import BatteryState, JointState
from std_msgs.msg import String

# rover_mission_core sits next to this script when installed (lib/rover_mission); with --symlink-install the script
# resolves to the source tree, where the core is one level up
sys.path.insert(0, str(Path(__file__).absolute().parent))
sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
sys.path.insert(0, str(Path(get_package_prefix("rover_navigation")) / "lib" / "rover_navigation"))
from nav_common import DockAligner, pose_stamped, prealign, stations  # noqa: E402
from rover_mission_core.mission_core import Config, Mission, Point  # noqa: E402


class RosIO:
    def __init__(self, nav, st, out_dir):
        self.nav, self.st, self.out = nav, st, out_dir
        g = lambda n: nav.get_parameter(n).value  # noqa: E731
        self.nav_timeout = g("nav_timeout_s")
        self.soc = None
        nav.create_subscription(BatteryState, "/battery_state", self._bat, 10)
        self.joints = set()
        nav.create_subscription(JointState, "/joint_states", lambda m: self.joints.update(m.name), 10)
        self.state_pub = nav.create_publisher(String, "/mission/state", 10)
        self.aim_cli = nav.create_client(Aim, "/pan_tilt/aim")
        self.ins_cli = nav.create_client(Inspect, "/perception/inspect")
        self.aligner = DockAligner(nav, st["home_dock"].get("staging_offset", 0.7))
        self.charging = False

    def _bat(self, m):
        self.soc = m.percentage
        self.charging = m.current > 0.0

    def now(self):
        return self.nav.get_clock().now().nanoseconds * 1e-9

    def preflight(self, timeout_s):
        """Bring-up check before the mission (D-097): pan/tilt joint states, battery state, aim and inspect services.
        A start-up failure (e.g. a controller left unconfigured under load) must not look like mission faults."""
        t0 = self.now()
        while True:
            rclpy.spin_once(self.nav, timeout_sec=0.1)
            chk = {"joint_states_pan_tilt": {"pan_joint", "tilt_joint"} <= self.joints,
                   "battery_state": self.soc is not None,
                   "aim_service": self.aim_cli.service_is_ready(),
                   "inspect_service": self.ins_cli.service_is_ready()}
            if all(chk.values()) or self.now() - t0 > timeout_s:
                return chk

    def battery_soc(self):
        rclpy.spin_once(self.nav, timeout_sec=0.05)
        return self.soc

    def _wait_task(self, timeout_s):
        t0 = self.nav.get_clock().now()
        while not self.nav.isTaskComplete():
            rclpy.spin_once(self.nav, timeout_sec=0.1)
            if self.nav.get_clock().now() - t0 > Duration(seconds=timeout_s):
                self.nav.cancelTask()
        return self.nav.getResult() == TaskResult.SUCCEEDED

    def navigate(self, p):
        self.nav.goToPose(pose_stamped(self.nav, p.x, p.y, p.yaw))
        return self._wait_task(self.nav_timeout)

    def _call(self, cli, req, timeout_s):
        if not cli.wait_for_service(timeout_sec=10.0):
            return None
        fut = cli.call_async(req)
        t0 = self.now()
        while not fut.done() and self.now() - t0 < timeout_s:
            rclpy.spin_once(self.nav, timeout_sec=0.05)
        if not fut.done():
            fut.cancel()
            return None
        return fut.result()

    def aim(self, pan, tilt):
        r = self._call(self.aim_cli, Aim.Request(pan_deg=float(pan), tilt_deg=float(tilt), timeout_s=15.0), 30.0)
        return bool(r and r.success)

    def inspect(self, pid, aid, timeout_s):
        r = self._call(self.ins_cli, Inspect.Request(point_id=pid, asset_id=aid), max(timeout_s, 0.0))
        if r is None:
            return False, None, "no response within the inspection time"
        return r.success, (json.loads(r.record_json) if r.success else None), r.message

    def go_home(self):
        h = self.st["home_dock"]
        so = h.get("staging_offset", 0.7)
        self.nav.goToPose(pose_stamped(self.nav, h["map"]["x"] + so, h["map"]["y"], h["map"]["yaw"]))
        return self._wait_task(self.nav_timeout)

    def dock(self):
        align_log = prealign(self.nav, self.aligner)
        self.nav.dockRobotByID("home_dock", nav_to_dock=False)
        ok = self._wait_task(300.0)
        t0 = self.now()
        while self.now() - t0 < 2.0:
            rclpy.spin_once(self.nav, timeout_sec=0.1)
        return {"ok": ok, "charging": self.charging, "prealign": align_log}

    def log(self, ev):
        self.state_pub.publish(String(data=json.dumps(ev)))
        self.nav.get_logger().info(f"[mission] {ev['state']} {ev.get('point') or ''} "
                                   f"{ {k: v for k, v in ev.items() if k not in ('t', 'state', 'point')} }")


def main():
    rclpy.init()
    nav = BasicNavigator("mission_executive")
    nav.set_parameters([rclpy.parameter.Parameter("use_sim_time", value=True)])
    for name, default in (("output_dir", str(Path.home() / "missions" / "latest")), ("nav_timeout_s", 300.0),
                          ("nav_attempts", 2), ("perception_attempts", 2), ("battery_abort_soc", 0.25),
                          ("inspection_timeout_s", 120.0), ("set_initial_pose", True)):
        nav.declare_parameter(name, default)
    g = lambda n: nav.get_parameter(n).value  # noqa: E731
    out = Path(g("output_dir"))
    out.mkdir(parents=True, exist_ok=True)
    st = stations()
    pts = [Point(sid, st["stations"][sid]["asset"], st["stations"][sid]["map"]["x"], st["stations"][sid]["map"]["y"],
                 st["stations"][sid]["map"]["yaw"], st["stations"][sid]["camera_aim_deg"]["pan"],
                 st["stations"][sid]["camera_aim_deg"]["tilt"]) for sid in st["mission_order"]]
    if g("set_initial_pose"):
        nav.setInitialPose(pose_stamped(nav, 0.0, 0.0, 0.0))
    nav.waitUntilNav2Active()
    io = RosIO(nav, st, out)
    t0 = io.now()
    pre = io.preflight(120.0)
    if not all(pre.values()):
        nav.get_logger().error(f"PREFLIGHT FAILED {pre}: mission not started")
        (out / "mission_report.json").write_text(json.dumps({"preflight": pre, "aborted": "preflight failed",
                                                             "points": [], "status_counts": {}}, indent=2))
        print(f"MISSION COMPLETE preflight failed {pre}", flush=True)
        rclpy.shutdown()
        return
    cfg = Config(nav_attempts=g("nav_attempts"), perception_attempts=g("perception_attempts"),
                 battery_abort_soc=g("battery_abort_soc"), inspection_timeout_s=g("inspection_timeout_s"))
    soc0 = io.soc
    rep = Mission(pts, io, cfg).run()
    rep.update({"preflight": pre, "battery_monitored": soc0 is not None and io.soc is not None,
                "battery_soc_start": soc0, "battery_soc_end": io.soc, "sim_duration_s": round(io.now() - t0, 1),
                "stations_file": str(Path(get_package_share_directory("rover_navigation")) / "config" / "stations.yaml")})
    (out / "mission_report.json").write_text(json.dumps(rep, indent=2))
    nav.get_logger().info(f"MISSION COMPLETE {rep['status_counts']} aborted={rep['aborted']} dock={rep['dock']}")
    print(f"MISSION COMPLETE {json.dumps(rep['status_counts'])} aborted={rep['aborted']}", flush=True)
    rclpy.shutdown()


if __name__ == "__main__":
    main()
