#!/usr/bin/env bash
# Stage 0 smoke tests for ROS 2 Jazzy + Gazebo Harmonic in WSL2.
# Usage: bash tools/wsl/smoke_test_ros.sh   (writes results/stage0/ros_smoke.txt)
set -o pipefail
source /opt/ros/jazzy/setup.bash   # not -u safe
set -u
REPO=/mnt/c/Users/Blue/Robo-solid
OUT=$REPO/results/stage0
mkdir -p "$OUT"
LOG=$OUT/ros_smoke.txt
: > "$LOG"
pass=0; fail=0
check() { # name, command...
  local name=$1; shift
  if out=$("$@" 2>&1); then echo "PASS  $name" | tee -a "$LOG"; pass=$((pass+1))
  else echo "FAIL  $name" | tee -a "$LOG"; echo "$out" | tail -5 | sed 's/^/      /' | tee -a "$LOG"; fail=$((fail+1)); fi
}

echo "date: $(date -Is)" >> "$LOG"
echo "ROS_DISTRO=$ROS_DISTRO" >> "$LOG"
echo "gz: $(gz sim --versions 2>/dev/null | head -1)" >> "$LOG"
echo "renderer: $(glxinfo -B 2>/dev/null | grep -E 'OpenGL renderer' | sed 's/.*: //')" >> "$LOG"

for pkg in ros_gz_sim ros_gz_bridge gz_ros2_control controller_manager diff_drive_controller \
           nav2_bringup nav2_simple_commander slam_toolbox robot_localization xacro \
           opennav_docking nav2_collision_monitor nav2_route foxglove_bridge rosbridge_server; do
  check "pkg $pkg" ros2 pkg prefix "$pkg"
done

check "talker/listener" bash -c 'timeout 8 ros2 run demo_nodes_cpp talker >/dev/null & timeout 6 ros2 topic echo --once /chatter std_msgs/msg/String'

# Headless Gazebo server with the bundled gpu_lidar world: confirms physics + rendering-based sensor.
check "gz headless gpu_lidar" bash -c '
  timeout 40 gz sim -s -r --headless-rendering gpu_lidar_sensor.sdf >/tmp/gz.log 2>&1 &
  for i in $(seq 1 30); do sleep 1; gz topic -l 2>/dev/null | grep -q "^/lidar$" && break; done
  timeout 10 gz topic -e -n 1 -t /lidar | grep -q ranges'
pkill -f "gz sim" 2>/dev/null

# Same world through the ROS bridge.
check "ros_gz_bridge LaserScan" bash -c '
  timeout 45 gz sim -s -r --headless-rendering gpu_lidar_sensor.sdf >/tmp/gz2.log 2>&1 &
  timeout 40 ros2 run ros_gz_bridge parameter_bridge /lidar@sensor_msgs/msg/LaserScan[gz.msgs.LaserScan >/dev/null 2>&1 &
  sleep 12; timeout 15 ros2 topic echo --once /lidar sensor_msgs/msg/LaserScan --field range_max'
pkill -f "gz sim" 2>/dev/null; pkill -f parameter_bridge 2>/dev/null

echo "summary: $pass passed, $fail failed" | tee -a "$LOG"
