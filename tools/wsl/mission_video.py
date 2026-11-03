"""Mission video from the rosbag (Stage 7): top-down SLAM map with the ground-truth path (green), AMCL estimate (blue),
stations, mission state, battery SoC and each inspection overlay as it is logged.

Usage (ROS sourced): mission_video.py <run_dir> [speedup=10] -> <run_dir>/mission_video.mp4
Simulation footage: rendered from recorded topics, not a camera of a real robot.
"""
import json
import math
import sys
from pathlib import Path

import cv2
import numpy as np
import rosbag2_py
import yaml
from rclpy.serialization import deserialize_message
from rosidl_runtime_py.utilities import get_message

run = Path(sys.argv[1])
speed = float(sys.argv[2]) if len(sys.argv) > 2 else 10.0
FPS = 10
share = Path("/home/blue/rover_ws/install/rover_navigation/share/rover_navigation")
meta = yaml.safe_load((share / "maps/industrial_plant.yaml").read_text())
st = yaml.safe_load((share / "config/stations.yaml").read_text())
home = st["home"]["world"]
gray = cv2.imread(str(share / "maps" / meta["image"]), cv2.IMREAD_GRAYSCALE)
res, (ox, oy, _) = meta["resolution"], meta["origin"]
H, W = gray.shape
SCALE = 2
base = cv2.cvtColor(cv2.resize(gray, (W * SCALE, H * SCALE), interpolation=cv2.INTER_NEAREST), cv2.COLOR_GRAY2BGR)


def px(mx, my):
    return int((mx - ox) / res * SCALE), int((H - (my - oy) / res) * SCALE)


for sid, s in st["stations"].items():
    cv2.circle(base, px(s["map"]["x"], s["map"]["y"]), 6, (0, 140, 255), -1)
    cv2.putText(base, sid, px(s["map"]["x"] + 0.15, s["map"]["y"] + 0.15), 0, 0.45, (0, 90, 200), 1)
cv2.putText(base, "HOME", px(0.1, 0.25), 0, 0.45, (120, 0, 120), 1)

reader = rosbag2_py.SequentialReader()
reader.open(rosbag2_py.StorageOptions(uri=str(run / "rosbag"), storage_id="mcap"), rosbag2_py.ConverterOptions("", ""))
types = {t.name: t.type for t in reader.get_all_topics_and_types()}
want = {"/ground_truth/odom", "/amcl_pose", "/mission/state", "/battery_state"}
gt, am, states, bat = [], [], [], []
while reader.has_next():
    topic, data, t = reader.read_next()
    if topic not in want:
        continue
    m = deserialize_message(data, get_message(types[topic]))
    ts = t * 1e-9
    if topic == "/ground_truth/odom":
        gt.append((ts, m.pose.pose.position.x - home["x"], m.pose.pose.position.y - home["y"]))
    elif topic == "/amcl_pose":
        am.append((ts, m.pose.pose.position.x, m.pose.pose.position.y))
    elif topic == "/mission/state":
        states.append((ts, json.loads(m.data)))
    else:
        bat.append((ts, m.percentage))
t0, t1 = min(x[0] for x in gt), max(x[0] for x in gt)
overlays = {p.stem.split("_", 1)[1].replace("_overlay", ""): cv2.imread(str(p)) for p in run.glob("*_overlay.jpg")}
frames_dt = speed / FPS
out = cv2.VideoWriter(str(run / "mission_video.mp4"), cv2.VideoWriter_fourcc(*"mp4v"), FPS, (base.shape[1] + 330, base.shape[0]))
t, i_gt, i_am, path_gt, path_am, shown = t0, 0, 0, [], [], []
while t <= t1:
    while i_gt < len(gt) and gt[i_gt][0] <= t:
        path_gt.append(px(gt[i_gt][1], gt[i_gt][2]))
        i_gt += 1
    while i_am < len(am) and am[i_am][0] <= t:
        path_am.append(px(am[i_am][1], am[i_am][2]))
        i_am += 1
    img = base.copy()
    if len(path_am) > 1:
        cv2.polylines(img, [np.array(path_am)], False, (255, 120, 0), 1)
    if len(path_gt) > 1:
        cv2.polylines(img, [np.array(path_gt)], False, (0, 170, 0), 2)
        cv2.circle(img, path_gt[-1], 7, (0, 120, 0), -1)
    cur = [s for ts, s in states if ts <= t]
    soc = [b for ts, b in bat if ts <= t]
    panel = np.full((img.shape[0], 330, 3), 255, np.uint8)
    lines = [f"sim t = {t - t0:6.0f} s  (x{speed:.0f})",
             f"state: {cur[-1]['state'] if cur else 'IDLE'} {cur[-1].get('point') or '' if cur else ''}",
             f"battery SoC: {100 * soc[-1]:.1f} %" if soc else "battery: -", "green: ground truth  blue: AMCL",
             "SIMULATION - not a physical robot"]
    for k, line in enumerate(lines):
        cv2.putText(panel, line, (8, 22 + 20 * k), 0, 0.45, (0, 0, 0) if k < 4 else (0, 0, 200), 1)
    logged = [s for s in cur if s["state"] == "LOG"]
    y = 130
    for s in logged[-3:]:
        ov = overlays.get(s["point"])
        if ov is not None:
            th = cv2.resize(ov, (150, 150))
            panel[y:y + 150, 8:158] = th
        cv2.putText(panel, f"{s['point']}: {s['grade']}", (165, y + 20), 0, 0.45, (0, 0, 0), 1)
        cv2.putText(panel, f"{100 * s['corroded_area_ratio']:.1f}% corroded", (165, y + 40), 0, 0.42, (0, 0, 0), 1)
        y += 160
        if y + 150 > panel.shape[0]:
            break
    out.write(np.hstack([img, panel]))
    t += frames_dt
out.release()
print(f"video {run / 'mission_video.mp4'}: {(t1 - t0) / speed:.0f} s at {FPS} fps, sim {t1 - t0:.0f} s")
