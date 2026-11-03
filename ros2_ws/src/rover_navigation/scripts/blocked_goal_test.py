#!/usr/bin/env python3
"""Isolated blocked-goal test of the rover BT and stop zone (D-098, rule 4). Needs nav.launch.py (amcl) running.

Reproduces the Stage 7 fault-mission trap: a 0.6 m box on the IP-02 goal, next to pump P101.
  A  navigate to IP-03 (box not yet spawned)           pass: SUCCEEDED
  B  goal IP-02 (inside the box)                        pass: not SUCCEEDED within 300 s sim, footprint stays
                                                              >= 0.10 m from the pump and >= 0.05 m from the box
  C  go home (dock staging)                             pass: SUCCEEDED within 300 s sim. Known NavFn limitation (D-105):
                                                        the box leaves a 0.75 m gap that no static keepout can close; a
                                                        failure without contact is classified ACCEPTED LIMITATION
  D  teleport into the trap pose of the 2026-10-24 fault run (nose 0.15 m from the pump corner), go home
     RECOVERY CHARACTERISATION only (D-105): the final system is designed never to enter this state; recorded apart
     from acceptance
Every leg also checks the keepout zones (stations.yaml): the robot centre never inside, the footprint never overlapping.
Acceptance (`pass`) = A and B pass and no leg entered a keepout zone.
Clearances are measured from Gazebo ground truth. Writes results/stage7/blocked_goal_test.json.
"""
import json
import math
import os
import subprocess
import sys
from pathlib import Path

import rclpy
import rclpy.parameter
from nav2_simple_commander.robot_navigator import BasicNavigator

sys.path.insert(0, str(Path(__file__).absolute().parent))
from mission_test import go  # noqa: E402
from nav_common import AmclPose, GroundTruth, dist_to_box, footprint_points, pose_stamped, stations, wait_nav2_ready, wrap, yaw_q  # noqa: E402

REPO = Path(os.environ.get("ROVER_REPO", "/mnt/c/Users/Blue/Robo-solid"))
BLOCKER = (6.0, 5.45, 0.6, 0.6)          # world x, y, size x, size y (as in the fault mission)
PUMP = (6.0, 6.5, 1.0, 0.6)              # pump_p101 (tools/gen_world.py)
TRAP = (7.0, 6.06, math.radians(-151.3))  # ground-truth pose where the fault run got stuck (results/stage7/missions)
TIMEOUT = 300.0                          # s sim, the executive's nav_timeout_s (D-095)


def gz(service, reqtype, req):
    r = subprocess.run(["gz", "service", "-s", service, "--reqtype", reqtype, "--reptype", "gz.msgs.Boolean",
                        "--timeout", "10000", "--req", req], capture_output=True, text=True)
    return "true" in r.stdout


def main():
    rclpy.init()
    nav = BasicNavigator("blocked_goal_test")
    nav.set_parameters([rclpy.parameter.Parameter("use_sim_time", value=True)])
    st = stations()
    home = st["home"]["world"]
    gt, amcl = GroundTruth(nav, home), AmclPose(nav, home)
    nav.setInitialPose(pose_stamped(nav, 0.0, 0.0, 0.0))
    wait_nav2_ready(nav, amcl, gt)       # not waitUntilNav2Active(): see nav_common.wait_nav2_ready
    clear = {"pump": float("inf"), "box": float("inf"), "zone": float("inf")}
    zones = [((z["world"]["x"][0] + z["world"]["x"][1]) / 2, (z["world"]["y"][0] + z["world"]["y"][1]) / 2,
              z["world"]["x"][1] - z["world"]["x"][0], z["world"]["y"][1] - z["world"]["y"][0]) for z in st.get("keepout_zones", [])]
    entered = []

    def monitor(w):
        pts = footprint_points(*w)
        clear["pump"] = min(clear["pump"], dist_to_box(pts, *PUMP))
        clear["box"] = min(clear["box"], dist_to_box(pts, *BLOCKER))
        if zones:
            clear["zone"] = min([clear["zone"]] + [dist_to_box(pts, *z) for z in zones])
            entered.extend(1 for z in zones if dist_to_box([(w[0], w[1])], *z) < 0)
        return min(clear["pump"], clear["box"])

    def reset():
        clear.update(pump=float("inf"), box=float("inf"), zone=float("inf"))
        entered.clear()

    def zone_fields():
        return {"min_footprint_zone_dist_m": round(clear["zone"], 3) if zones else None, "centre_entered_zone": bool(entered),
                "keepout_ok": (clear["zone"] >= 0.0 and not entered) if zones else True}

    def world_goal(sid):
        s = st["stations"][sid]["map"]
        return (s["x"] + home["x"], s["y"] + home["y"], wrap(s["yaw"] + home["yaw"]))

    staging = (home["x"] + st["home_dock"].get("staging_offset", 0.7), home["y"], home["yaw"])
    out = {"criteria": __doc__.split("\n", 3)[3].split("Clearances")[0].strip(), "legs": {}}
    # Reach IP-03 before the box exists, as the mission does (it arrives from the east, never through the blocked
    # corridor); attempt 1 spawned the box first and sent leg A on a detour past the vessel
    reset()
    a = go(nav, gt, world_goal("IP-03"), home, timeout_s=TIMEOUT, monitor=monitor, amcl=amcl)
    out["legs"]["A_IP-03"] = {**a, **zone_fields(), "pass": a["result"] == "SUCCEEDED"}
    print(f"A {out['legs']['A_IP-03']}", flush=True)
    spawned = gz("/world/industrial_plant/create", "gz.msgs.EntityFactory",
                 'sdf: "<sdf version=\'1.9\'><model name=\'fault_blocker\'><static>true</static><link name=\'l\'>'
                 '<collision name=\'c\'><geometry><box><size>0.6 0.6 0.6</size></box></geometry></collision>'
                 '<visual name=\'v\'><geometry><box><size>0.6 0.6 0.6</size></box></geometry></visual></link></model></sdf>" '
                 f'pose: {{position: {{x: {BLOCKER[0]}, y: {BLOCKER[1]}, z: 0.3}}}} name: "fault_blocker"')
    out["blocker_spawned"] = spawned
    reset()
    b = go(nav, gt, world_goal("IP-02"), home, timeout_s=TIMEOUT, monitor=monitor, amcl=amcl)
    out["legs"]["B_IP-02_blocked"] = {**b, **zone_fields(), "min_clearance_pump_m": round(clear["pump"], 3),
                                      "min_clearance_box_m": round(clear["box"], 3),
                                      "pass": b["result"] != "SUCCEEDED" and b["sim_time_s"] <= TIMEOUT + 5
                                      and clear["pump"] >= 0.10 and clear["box"] >= 0.05}
    print(f"B {out['legs']['B_IP-02_blocked']}", flush=True)
    reset()
    c = go(nav, gt, staging, home, timeout_s=TIMEOUT, monitor=monitor, amcl=amcl)
    ok_c = c["result"] == "SUCCEEDED"
    out["legs"]["C_home"] = {**c, **zone_fields(), "min_clearance_pump_m": round(clear["pump"], 3),
                             "min_clearance_box_m": round(clear["box"], 3), "pass": ok_c,
                             "classification": "PASS" if ok_c else ("ACCEPTED LIMITATION" if min(clear["pump"], clear["box"]) > 0
                                                                    else "FAIL")}
    print(f"C {out['legs']['C_home']}", flush=True)
    qz, qw = yaw_q(TRAP[2])
    moved = gz("/world/industrial_plant/set_pose", "gz.msgs.Pose",
               f'name: "inspection_rover" position: {{x: {TRAP[0]}, y: {TRAP[1]}, z: 0.05}} '
               f'orientation: {{x: 0, y: 0, z: {qz}, w: {qw}}}')
    nav.setInitialPose(pose_stamped(nav, TRAP[0] - home["x"], TRAP[1] - home["y"], wrap(TRAP[2] - home["yaw"])))
    t0 = nav.get_clock().now()
    while (nav.get_clock().now() - t0).nanoseconds < 3e9:      # let AMCL settle on the new pose
        rclpy.spin_once(nav, timeout_sec=0.1)
    w0 = gt.world()
    reset()
    d = go(nav, gt, staging, home, timeout_s=TIMEOUT, monitor=monitor, amcl=amcl)
    out["legs"]["D_trap_escape"] = {**d, **zone_fields(), "classification": "RECOVERY CHARACTERISATION", "teleported": moved, "start_world": [round(v, 3) for v in w0] if w0 else None,
                                    "start_clearance_pump_m": round(dist_to_box(footprint_points(*w0), *PUMP), 3) if w0 else None,
                                    "pass": moved and d["result"] == "SUCCEEDED"}
    print(f"D {out['legs']['D_trap_escape']}", flush=True)
    acc = [out["legs"]["A_IP-03"], out["legs"]["B_IP-02_blocked"]]
    out["pass"] = bool(spawned and all(l["pass"] for l in acc) and all(l["keepout_ok"] for l in out["legs"].values()))
    (REPO / "results/stage7").mkdir(parents=True, exist_ok=True)
    (REPO / "results/stage7/blocked_goal_test.json").write_text(json.dumps(out, indent=2))
    print(f"BLOCKED GOAL TEST DONE pass={out['pass']}", flush=True)
    rclpy.shutdown()


if __name__ == "__main__":
    main()
