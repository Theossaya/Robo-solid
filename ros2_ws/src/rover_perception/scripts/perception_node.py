#!/usr/bin/env python3
"""Corrosion perception node (Stage 6): /perception/inspect (rover_interfaces/srv/Inspect).

capture -> inference (OpenVINO IR of the DeepLabV3-MobileNetV3 severity segmenter, D-086) -> mask -> area-ratio
severity + confidence -> JSON record with robot pose, camera aim, inspection point ID and asset ID.

Image source (parameter `source`):
  camera  latest /camera/image_raw frame (must be newer than `max_image_age_s`, sim time)
  replay  a real photograph from `replay_dir` (sorted, picked by a hash of the point ID). Records are marked
          "image-replay on simulated assets": the robot pose and aim are real (simulated), the pixels are not.
Severity (A, engineering assumption): corroded ratio = pixels predicted mild/moderate/severe over all pixels;
  below `min_corroded_ratio` -> "none"; otherwise the area-weighted mean class (1 mild .. 3 severe) rounded to a grade.
Confidence: mean max-softmax probability over the predicted corroded pixels (over all pixels when none).
Outputs per inspection in `output_dir`: <stamp>_<point>.json, _image.jpg, _overlay.jpg.
OpenVINO comes from the perception venv (~/perception_venv); its site-packages are added to PYTHONPATH by the launch
file / test script, so this node still runs on the system Python with rclpy.
"""
import hashlib
import json
import math
import time
from datetime import datetime, timezone
from pathlib import Path

import cv2
import numpy as np
import rclpy
from cv_bridge import CvBridge
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from rover_interfaces.srv import Inspect
from sensor_msgs.msg import Image, JointState
from tf2_ros import Buffer, TransformException, TransformListener

CLASSES = ["background", "mild", "moderate", "severe"]
GRADES = ["none", "mild", "moderate", "severe"]
MEAN = np.array([0.485, 0.456, 0.406], np.float32)
STD = np.array([0.229, 0.224, 0.225], np.float32)
COL = np.array([(0, 0, 0), (0, 255, 255), (0, 140, 255), (0, 0, 255)], np.uint8)   # BGR overlay colours


class Perception(Node):
    def __init__(self):
        super().__init__("corrosion_perception")
        home = Path.home()
        self.declare_parameter("model_xml", str(home / "perception_models" / "corrosion_seg.xml"))
        self.declare_parameter("source", "camera")
        self.declare_parameter("replay_dir", "")
        self.declare_parameter("output_dir", str(home / "inspections"))
        self.declare_parameter("max_image_age_s", 2.0)
        self.declare_parameter("min_corroded_ratio", 0.01)
        # TEST-ONLY fault injection (Stage 7 fault tests), off by default: "IP-03:1,IP-04:2" = fail the next n
        # inspections at that point; "IP-05:200" = delay inspections at that point by that many sim seconds.
        self.declare_parameter("inject_fail", "")
        self.declare_parameter("inject_delay_s", "")
        g = lambda n: self.get_parameter(n).value  # noqa: E731
        parse = lambda s: {k: float(v) for k, v in (kv.split(":") for kv in s.split(",") if kv)}  # noqa: E731
        self.inj_fail = {k: int(v) for k, v in parse(g("inject_fail")).items()}
        self.inj_delay = parse(g("inject_delay_s"))
        import openvino as ov
        core = ov.Core()
        self.model_xml = g("model_xml")
        self.comp = core.compile_model(self.model_xml, "CPU")
        self.req = self.comp.create_infer_request()
        self.size = int(self.comp.input(0).get_partial_shape()[2].get_length())
        self.ov_version = ov.__version__
        self.out = Path(g("output_dir"))
        self.out.mkdir(parents=True, exist_ok=True)
        self.replay = sorted(Path(g("replay_dir")).glob("*.jpg")) if g("source") == "replay" else []
        if g("source") == "replay" and not self.replay:
            raise RuntimeError(f"source=replay but no .jpg images in replay_dir '{g('replay_dir')}'")
        self.bridge, self.img, self.joints = CvBridge(), None, {}
        self.buf = Buffer()
        self.tl = TransformListener(self.buf, self)
        cb = ReentrantCallbackGroup()
        self.create_subscription(Image, "/camera/image_raw", lambda m: setattr(self, "img", m), qos_profile_sensor_data,
                                 callback_group=cb)
        self.create_subscription(JointState, "/joint_states", self.on_js, 20, callback_group=cb)
        self.create_service(Inspect, "/perception/inspect", self.on_inspect, callback_group=cb)
        self.get_logger().info(f"model {self.model_xml} ({self.size} px), source={g('source')}, output {self.out}")

    def on_js(self, m):
        for n, p in zip(m.name, m.position):
            if n in ("pan_joint", "tilt_joint"):
                self.joints[n] = p

    def capture(self, point_id):
        if self.get_parameter("source").value == "replay":
            k = int(hashlib.sha1(point_id.encode()).hexdigest(), 16) % len(self.replay)
            return cv2.imread(str(self.replay[k])), {"kind": "image-replay on simulated assets",
                                                     "file": self.replay[k].name}
        m = self.img
        if m is None:
            raise RuntimeError("no camera image received")
        age = (self.get_clock().now() - Time.from_msg(m.header.stamp)).nanoseconds * 1e-9
        if age > self.get_parameter("max_image_age_s").value:
            raise RuntimeError(f"camera image too old ({age:.1f} s)")
        return self.bridge.imgmsg_to_cv2(m, "bgr8"), {"kind": "simulated camera", "frame_id": m.header.frame_id,
                                                       "image_age_s": round(age, 3)}

    def infer(self, bgr):
        rgb = cv2.cvtColor(cv2.resize(bgr, (self.size, self.size)), cv2.COLOR_BGR2RGB)
        x = ((rgb.astype(np.float32) / 255.0 - MEAN) / STD).transpose(2, 0, 1)[None]
        t0 = time.perf_counter()
        logits = self.req.infer({0: x})[self.comp.output(0)][0]
        dt = time.perf_counter() - t0
        e = np.exp(logits - logits.max(0, keepdims=True))
        prob = e / e.sum(0, keepdims=True)
        return prob.argmax(0).astype(np.uint8), prob.max(0), dt

    def robot_pose(self):
        try:
            t = self.buf.lookup_transform("map", "base_footprint", Time())
        except TransformException:
            return None
        q = t.transform.rotation
        yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
        return {"frame": "map", "x": round(t.transform.translation.x, 3), "y": round(t.transform.translation.y, 3),
                "yaw_deg": round(math.degrees(yaw), 2)}

    def on_inspect(self, req, res):
        if self.inj_delay.get(req.point_id):
            t_end = self.get_clock().now().nanoseconds * 1e-9 + self.inj_delay[req.point_id]
            while rclpy.ok() and self.get_clock().now().nanoseconds * 1e-9 < t_end:
                time.sleep(0.05)
        if self.inj_fail.get(req.point_id, 0) > 0:
            self.inj_fail[req.point_id] -= 1
            res.success, res.message = False, "injected failure (test)"
            return res
        try:
            img, src = self.capture(req.point_id)
            cls, pmax, dt = self.infer(img)
        except Exception as e:                       # noqa: BLE001  (reported to the caller, node keeps running)
            res.success, res.message = False, str(e)
            return res
        n = cls.size
        corroded = cls > 0
        ratio = float(corroded.sum() / n)
        shares = {CLASSES[c]: round(float((cls == c).sum() / n), 5) for c in range(1, 4)}
        if ratio < self.get_parameter("min_corroded_ratio").value:
            grade, index = "none", 0.0
        else:
            index = float(sum(c * (cls == c).sum() for c in range(1, 4)) / corroded.sum())
            grade = GRADES[int(round(index))]
        conf = float(pmax[corroded].mean()) if corroded.any() else float(pmax.mean())
        stamp = datetime.now(timezone.utc).strftime("%Y%m%dT%H%M%S%fZ")
        base = f"{stamp}_{req.point_id or 'unknown'}"
        overlay = cv2.resize(img, (self.size, self.size))
        col = overlay.copy()
        col[corroded] = COL[cls[corroded]]
        cv2.imwrite(str(self.out / f"{base}_image.jpg"), img)
        cv2.imwrite(str(self.out / f"{base}_overlay.jpg"), cv2.addWeighted(overlay, 0.55, col, 0.45, 0))
        rec = {"point_id": req.point_id, "asset_id": req.asset_id, "time_utc": stamp,
               "sim_time_s": round(self.get_clock().now().nanoseconds * 1e-9, 3),
               "robot_pose": self.robot_pose(),
               "camera_aim_deg": {k.replace("_joint", ""): round(math.degrees(v), 2) for k, v in self.joints.items()},
               "image_source": src,
               "result": {"corroded_area_ratio": round(ratio, 5), "class_area_ratio": shares,
                          "severity_index": round(index, 3), "severity_grade": grade, "confidence": round(conf, 4)},
               "model": {"file": Path(self.model_xml).name, "input_px": self.size, "runtime": f"OpenVINO {self.ov_version} CPU",
                         "inference_ms": round(dt * 1000, 1)},
               "files": {"image": f"{base}_image.jpg", "overlay": f"{base}_overlay.jpg"},
               "note": "Simulation output. Accuracy claims come only from the held-out real-image evaluation."}
        (self.out / f"{base}.json").write_text(json.dumps(rec, indent=2))
        res.success, res.record_json, res.message = True, json.dumps(rec), f"{grade} ({100 * ratio:.1f}% corroded)"
        return res


def main():
    rclpy.init()
    node = Perception()
    ex = MultiThreadedExecutor(num_threads=3)
    ex.add_node(node)
    try:
        ex.spin()
    except KeyboardInterrupt:
        pass
    rclpy.shutdown()


if __name__ == "__main__":
    main()
