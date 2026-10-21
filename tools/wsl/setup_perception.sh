#!/usr/bin/env bash
# Stage 6 perception toolchain (D-086): WSL venv with system site packages (rclpy, numpy, cv2 from the system),
# PyTorch CPU + torchvision + OpenVINO + ONNX. No pip cache (disk budget).
set -e
VENV=~/perception_venv
[ -d $VENV ] || python3 -m venv --system-site-packages $VENV
$VENV/bin/pip install --no-cache-dir --upgrade pip -q
$VENV/bin/pip install --no-cache-dir torch torchvision --index-url https://download.pytorch.org/whl/cpu
$VENV/bin/pip install --no-cache-dir openvino 'onnx==1.17.0' 'ml-dtypes<0.5'
# pip pulls NumPy 2 as a dependency; the system cv2 and ROS packages are built against NumPy 1.x, so use the system one
$VENV/bin/pip uninstall -y numpy || true
source /opt/ros/jazzy/setup.bash
$VENV/bin/python -c "import rclpy, torch, torchvision, openvino, onnx, numpy, cv2; print('torch', torch.__version__, '| torchvision', torchvision.__version__, '| openvino', openvino.__version__, '| onnx', onnx.__version__, '| numpy', numpy.__version__, '| cv2', cv2.__version__)"
du -sh $VENV
