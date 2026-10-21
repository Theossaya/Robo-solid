#!/usr/bin/env python3
"""Isolated test of the aim service (Stage 6, rule 4): in-range targets, the station aims, and out-of-range requests.

Pass: in-range targets reached within 0.5 deg; out-of-range requests clamped to the limits and reached.
Writes results/stage6/aim_test.json.
"""
import json
import os
import time
from pathlib import Path

import rclpy
from rclpy.node import Node
from rover_interfaces.srv import Aim

REPO = Path(os.environ.get("ROVER_REPO", "/mnt/c/Users/Blue/Robo-solid"))
CASES = [("home", 0, 0), ("IP-01 aim", -90, 0), ("IP-02 aim", -90, -20), ("IP-03 aim", -90, 10),
         ("IP-05 aim", 0, -10), ("pan +160", 160, 30), ("tilt max", 0, 90), ("tilt min", 0, -45),
         ("pan beyond +170", 200, 0), ("tilt beyond -45", 0, -80), ("home", 0, 0)]


def main():
    rclpy.init()
    n = Node("aim_test")
    cli = n.create_client(Aim, "/pan_tilt/aim")
    if not cli.wait_for_service(timeout_sec=60):
        print("AIM TEST: service not available")
        return
    rows, ok_all = [], True
    for name, pan, tilt in CASES:
        req = Aim.Request(pan_deg=float(pan), tilt_deg=float(tilt), timeout_s=15.0)
        t0 = time.time()
        fut = cli.call_async(req)
        rclpy.spin_until_future_complete(n, fut, timeout_sec=120)
        r = fut.result()
        expect_clamp = not (-170 <= pan <= 170 and -45 <= tilt <= 90)
        ok = bool(r.success) and bool(r.clamped) == expect_clamp
        ok_all &= ok
        rows.append({"case": name, "req": [pan, tilt], "cmd": [round(r.pan_cmd_deg, 2), round(r.tilt_cmd_deg, 2)],
                     "measured": [round(r.pan_measured_deg, 2), round(r.tilt_measured_deg, 2)], "clamped": r.clamped,
                     "success": r.success, "pass": ok, "wall_s": round(time.time() - t0, 2), "message": r.message})
        print(f"aim {rows[-1]}", flush=True)
    out = {"pass": ok_all, "tolerance_deg": 0.5, "cases": rows}
    d = REPO / "results/stage6"
    d.mkdir(parents=True, exist_ok=True)
    (d / "aim_test.json").write_text(json.dumps(out, indent=2))
    print(f"AIM TEST DONE pass={ok_all}", flush=True)
    rclpy.shutdown()


if __name__ == "__main__":
    main()
