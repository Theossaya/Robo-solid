#!/usr/bin/env bash
# Make WSLg use the Intel GPU (Mesa d3d12) and verify Gazebo rendering sensors on it.
set -o pipefail
grep -q "GALLIUM_DRIVER=d3d12" ~/.bashrc || echo "export GALLIUM_DRIVER=d3d12" >> ~/.bashrc
export GALLIUM_DRIVER=d3d12
source /opt/ros/jazzy/setup.bash
OUT=/mnt/c/Users/Blue/Robo-solid/results/stage0/gpu_check.txt
: > "$OUT"
echo "renderer: $(glxinfo -B 2>/dev/null | grep 'OpenGL renderer' | sed 's/.*: //')" | tee -a "$OUT"

run_world() { # label, world, topic
  pkill -f "gz sim" 2>/dev/null; sleep 1
  timeout 60 gz sim -s -r --headless-rendering "$2" >/tmp/gz_$1.log 2>&1 &
  for i in $(seq 1 40); do sleep 1; gz topic -l 2>/dev/null | grep -qx "$3" && break; done
  t0=$(date +%s.%N)
  if timeout 15 gz topic -e -n 20 -t "$3" >/dev/null 2>&1; then
    dt=$(echo "$(date +%s.%N) - $t0" | bc)
    echo "PASS  $1 ($3): 20 msgs in ${dt}s" | tee -a "$OUT"
  else
    echo "FAIL  $1 ($3)" | tee -a "$OUT"; tail -5 /tmp/gz_$1.log | sed 's/^/      /' | tee -a "$OUT"
  fi
  grep -iE "ogre|render engine|d3d12|llvmpipe" /tmp/gz_$1.log | head -3 | sed 's/^/      log: /' | tee -a "$OUT"
  pkill -f "gz sim" 2>/dev/null
}
run_world gpu_lidar gpu_lidar_sensor.sdf /lidar
run_world thermal thermal_camera.sdf /thermal_camera
run_world rgb_camera sensors_demo.sdf /camera
