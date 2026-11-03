#!/usr/bin/env python3
"""Isolated test of sim_battery.py (Stage 7, rule 4): drives /clock, /odometry/filtered and /dock/contact_l itself.

Phases (sim time): 60 s driving at 0.4 m/s, 30 s turning at 0.5 rad/s, 60 s parked on the dock (contacts closed).
Expected SoC change per phase from the generated parameters; pass if each is within 5 %.
Writes results/stage7/sim_battery_test.json.
"""
import json
import os
import time
from pathlib import Path

import rclpy
import yaml
from ament_index_python.packages import get_package_share_directory
from builtin_interfaces.msg import Time as TimeMsg
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rosgraph_msgs.msg import Clock
from ros_gz_interfaces.msg import Contact, Contacts
from sensor_msgs.msg import BatteryState

REPO = Path(os.environ.get("ROVER_REPO", "/mnt/c/Users/Blue/Robo-solid"))
P = yaml.safe_load((Path(get_package_share_directory("rover_gazebo")) / "config" / "sim_battery.yaml").read_text())
P = P["sim_battery"]["ros__parameters"]
USABLE = P["capacity_wh"] * P["usable_fraction"]


def main():
    rclpy.init()
    n = Node("sim_battery_test")
    clk = n.create_publisher(Clock, "/clock", 10)
    odo = n.create_publisher(Odometry, "/odometry/filtered", 10)
    con = n.create_publisher(Contacts, "/dock/contact_l", 10)
    soc = {}
    n.create_subscription(BatteryState, "/battery_state", lambda m: soc.__setitem__("v", m.percentage), 10)
    t = [0.0]

    def step(v, w, contact, seconds):
        end = t[0] + seconds
        while t[0] < end:
            t[0] += 0.01
            clk.publish(Clock(clock=TimeMsg(sec=int(t[0]), nanosec=int((t[0] % 1) * 1e9))))
            o = Odometry()
            o.twist.twist.linear.x, o.twist.twist.angular.z = float(v), float(w)
            odo.publish(o)
            if contact:
                c = Contact()
                c.collision1.name, c.collision2.name = "dock_plate_l::l::c", "inspection_rover::base_footprint::bumper"
                con.publish(Contacts(contacts=[c]))
            rclpy.spin_once(n, timeout_sec=0.0)
            time.sleep(0.002)
        t_wait = time.time()                         # let the last battery message arrive
        while time.time() - t_wait < 0.3:
            rclpy.spin_once(n, timeout_sec=0.02)
        return soc.get("v")

    step(0, 0, False, 2.0)
    s0 = soc.get("v")
    phases = [("drive 0.4 m/s 60 s", 0.4, 0.0, False, 60.0, -(P["hotel_w"] + P["drive_w_per_mps"] * 0.4)),
              ("turn 0.5 rad/s 30 s", 0.0, 0.5, False, 30.0, -(P["hotel_w"] + P["turn_w_per_radps"] * 0.5)),
              ("docked 60 s", 0.0, 0.0, True, 60.0, P["charge_w"] - P["hotel_w"])]
    rows, ok_all, prev = [], True, s0
    for name, v, w, c, sec, p_w in phases:
        s = step(v, w, c, sec)
        exp = p_w * sec / 3600.0 / USABLE
        got = s - prev
        ok = prev is not None and s is not None and abs(got - exp) <= 0.05 * abs(exp)
        ok_all &= ok
        rows.append({"phase": name, "expected_dsoc": round(exp, 6), "measured_dsoc": round(got, 6), "pass": ok})
        print(f"battery {rows[-1]}", flush=True)
        prev = s
    out = {"pass": ok_all, "params": P, "initial_soc": s0, "phases": rows}
    d = REPO / "results/stage7"
    d.mkdir(parents=True, exist_ok=True)
    (d / "sim_battery_test.json").write_text(json.dumps(out, indent=2))
    print(f"BATTERY TEST DONE pass={ok_all}", flush=True)
    rclpy.shutdown()


if __name__ == "__main__":
    main()
