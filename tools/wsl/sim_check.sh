#!/usr/bin/env bash
# Launch the headless sim, wait for controllers, report topic rates / TF / controller state.
# Leaves the sim running in the background when called with --keep (PID in /tmp/rover_sim.pid).
source /mnt/c/Users/Blue/Robo-solid/tools/wsl/env.sh
pkill -f "gz sim" 2>/dev/null; pkill -f ros2 2>/dev/null; sleep 2
ros2 launch rover_bringup sim.launch.py > /tmp/rover_sim.log 2>&1 &
echo $! > /tmp/rover_sim.pid
for i in $(seq 1 90); do
  sleep 2
  ros2 control list_controllers 2>/dev/null | grep -q "diff_drive_controller.*active" && break
done
echo "== controllers (after $((i*2)) s)"; ros2 control list_controllers 2>&1
echo "== topic rates"
for t in /clock /scan /imu /camera/image_raw /thermal/image_raw /diff_drive_controller/odom /odometry/filtered /ground_truth/odom /joint_states; do
  r=$(timeout 6 ros2 topic hz "$t" 2>/dev/null | grep -m1 "average rate" | awk '{print $3}')
  echo "$t: ${r:-NO DATA}"
done
echo "== TF chain"
timeout 8 ros2 run tf2_ros tf2_echo odom lidar_link 2>&1 | grep -m2 -E "Translation|Exception"
timeout 8 ros2 run tf2_ros tf2_echo base_footprint camera_optical_frame 2>&1 | grep -m1 -E "Translation|Exception"
echo "== real-time factor"
timeout 5 gz topic -e -n 1 -t /stats 2>/dev/null | grep -m1 real_time_factor
echo "== errors in log"; grep -iE "error|exception|fail" /tmp/rover_sim.log | grep -v "Failed to get" | head -10
if [ "$1" != "--keep" ]; then kill $(cat /tmp/rover_sim.pid); pkill -f "gz sim"; fi
