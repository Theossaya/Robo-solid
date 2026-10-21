# Stage 6 gate: pan/tilt + perception

**Result: PASSED 2026-10-21** (automated gate). The criteria are about recording, and everything below is recorded
data in `results/stage6/`. **Accuracy is measured on held-out real photographs only.** Simulator captures prove the
plumbing, not accuracy.

## Gate criteria (docs/PROJECT_PLAN.md)

| Criterion | Result | Evidence |
|---|---|---|
| Per-image inference latency recorded on held-out real images | OpenVINO CPU (i7-11370H, WSL2): **31.4 ms median / 51.5 ms p95** inference, 35.3 / 55.8 ms with preprocessing (PyTorch: 386 / 1654 ms), 58 images at 384 px | `eval_test.json` |
| Accuracy recorded on held-out real images | Corrosion vs background **IoU 0.545**; severity mIoU 0.25 (mild 0.07, moderate 0.18, severe 0.51); pixel accuracy 0.73 on pixels with a known class. Per set: subsea IoU 0.51 (severity mIoU 0.28), in-pipe IoU 0.64 | `eval_test.json`, `test_predictions.png` |
| Sim captures labelled clearly | Perception records carry `image_source.kind` = "image-replay on simulated assets" (real photo replayed at a simulated pose) or "simulated camera" (Gazebo render), plus a note that accuracy claims come only from the real-image evaluation | `perception_node_test.json`, `camera_mode_record.json` |

## What was built

- **Model (D-086, D-087):** torchvision DeepLabV3-MobileNetV3-Large (BSD), COCO-pretrained, 4 classes (background /
  mild / moderate / severe). Trained on the CPU for 35 epochs at 384 px on two CC BY 4.0 Roboflow sets
  (`perception/DATASETS.md`), using a partial-label loss so severity-unknown polygons still teach "corrosion". The best
  validation epoch was 15 (corrosion IoU 0.49, severity mIoU 0.22). Exported to ONNX (opset 17) and OpenVINO IR FP32:
  PyTorch ↔ OpenVINO max logit difference 1.4e-5, argmax agreement 100 %.
- **Pan/tilt aim service** `/pan_tilt/aim` (`rover_interfaces/srv/Aim`, `rover_perception/aim_server.py`): limits come
  from the URDF joint limits (generated from `robot_params.yaml`: pan ±170°, tilt −45…90°), requests are clamped and
  flagged, the setpoint is ramped at 0.6 rad/s, and "reached" means within 0.5° for 0.5 s (D-088). Isolated test: 11/11
  cases pass, including clamping at both limits (`aim_test.json`).
- **Perception node** `/perception/inspect` (`rover_interfaces/srv/Inspect`, `perception_node.py`): capture → OpenVINO
  → mask → corroded-area ratio, area-weighted severity grade, mean confidence → JSON record with map pose, camera aim,
  point ID and asset ID, plus the image and an overlay. Isolated test (image replay of held-out test photos, no
  simulator): 5/5 records valid, inference 21–35 ms (`perception_node_test.json`). Camera mode in the full stack (Nav2 +
  AMCL + cameras): record with map pose, aim (−30°, −10°), a 0.15 s-old frame and grade "none", correct because the
  world has no corrosion textures yet (`camera_mode_record.json`, `camera_mode_overlay.jpg`).
- **Toolchain:** `~/perception_venv` (PyTorch 2.14 CPU, torchvision 0.29, OpenVINO 2026.4, onnx 1.17), using the system
  NumPy 1.26 and OpenCV 4.6 (`tools/wsl/setup_perception.sh`). Model files live in `~/perception_models` (not
  committed).

## Disk budget (≤ 5 GB, user)

Inside WSL: venv 1.2 GB, extracted data 78 MB, models 127 MB (checkpoint, ONNX, IR), torch weight cache 64 MB,
inspection outputs < 1 MB: **≈ 1.47 GB**. The Ubuntu virtual disk grew from 20.01 to 21.33 GB (+1.32 GB). C: free
space went from 34.11 to 38.35 GB because of changes outside this project, so the virtual disk is the reliable measure.

## Limits and open items

- **Severity is weak.** Mild and moderate are 0.4 % and 1.1 % of training pixels; their test IoU is 0.07 and 0.18. The
  corrosion/no-corrosion mask is usable; the severity grade should be read as indicative only. Improving it needs more
  severity-labelled data, not more training.
- **Dataset quality** (`perception/DATASETS.md`): the "subsea" set is mostly stock photographs, and the 58 test images
  are a small sample. These numbers say nothing about field performance.
- **Corrosion textures in the world** (Stage 5 plan item, deferred) are still open. Until they exist, sim inspections use
  image replay (clearly labelled), and camera mode only checks the plumbing.
- OpenVINO sees only the CPU inside WSL; the Iris Xe iGPU was not used.
- From Stage 5: end-of-mission docking accuracy (D-085).

## Follow-up: real-photo corrosion textures in the world (2026-10-22, D-090)

The open item "corrosion textures in the world" is closed. Crops of held-out test photos (heavy / moderate / light /
clean, `perception/DATASETS.md`) sit on the surface each station camera views; station tilts were recomputed to frame
them. Camera-mode inspections in Gazebo (`results/stage6/texture_check/`, demonstration only): corrosion detected on
**4/4** corroded surfaces (13.9–17.8 % of the frame, masks follow the textured surfaces); the clean vessel band was
graded "none"; the severity grade matched the texture level at **1/5** stations (heavy read as moderate/mild, light as
moderate). That is consistent with the weak severity mIoU on real images.
