#!/usr/bin/env python3
"""Isolated test of the perception node (Stage 6, rule 4), no simulator: image-replay of held-out real test photos.

Calls /perception/inspect for the five inspection points and checks each record (fields present, grade valid,
files written, inference time). Writes results/stage6/perception_node_test.json.
"""
import json
import os
import time
from pathlib import Path

import rclpy
from rclpy.node import Node
from rover_interfaces.srv import Inspect

REPO = Path(os.environ.get("ROVER_REPO", "/mnt/c/Users/Blue/Robo-solid"))
POINTS = [("IP-01", "PIPE-RACK-R1"), ("IP-02", "PUMP-P101"), ("IP-03", "VESSEL-V201"), ("IP-04", "PIPE-RACK-R2"),
          ("IP-05", "VALVE-XV305")]


def main():
    rclpy.init()
    n = Node("perception_test")
    cli = n.create_client(Inspect, "/perception/inspect")
    if not cli.wait_for_service(timeout_sec=60):
        print("PERCEPTION TEST: service not available")
        return
    out_dir = Path(os.environ.get("INSPECT_OUT", str(Path.home() / "inspections")))
    rows, ok_all = [], True
    for pid, aid in POINTS:
        t0 = time.time()
        fut = cli.call_async(Inspect.Request(point_id=pid, asset_id=aid))
        rclpy.spin_until_future_complete(n, fut, timeout_sec=60)
        r = fut.result()
        rec = json.loads(r.record_json) if r.success else {}
        files_ok = r.success and all((out_dir / f).exists() for f in rec["files"].values())
        ok = (r.success and rec["point_id"] == pid and rec["asset_id"] == aid and files_ok
              and rec["result"]["severity_grade"] in ("none", "mild", "moderate", "severe")
              and 0.0 <= rec["result"]["corroded_area_ratio"] <= 1.0 and 0.0 <= rec["result"]["confidence"] <= 1.0)
        ok_all &= ok
        rows.append({"point": pid, "pass": ok, "message": r.message, "service_wall_ms": round((time.time() - t0) * 1000, 1),
                     "inference_ms": rec.get("model", {}).get("inference_ms"), "source": rec.get("image_source"),
                     "result": rec.get("result")})
        print(f"inspect {rows[-1]}", flush=True)
    res = {"pass": ok_all, "mode": "image-replay of held-out real test photos, no simulator", "inspections": rows}
    d = REPO / "results/stage6"
    d.mkdir(parents=True, exist_ok=True)
    (d / "perception_node_test.json").write_text(json.dumps(res, indent=2))
    print(f"PERCEPTION TEST DONE pass={ok_all}", flush=True)
    rclpy.shutdown()


if __name__ == "__main__":
    main()
