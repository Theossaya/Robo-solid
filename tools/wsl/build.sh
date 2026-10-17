#!/usr/bin/env bash
# Build the ROS workspace in ~/rover_ws (src symlinked to the repo; build output stays on ext4).
set -eo pipefail
source /mnt/c/Users/Blue/Robo-solid/tools/wsl/env.sh
mkdir -p ~/rover_ws
[ -L ~/rover_ws/src ] || ln -s "$ROVER_REPO/ros2_ws/src" ~/rover_ws/src
cd ~/rover_ws
colcon build --symlink-install --event-handlers console_direct- "$@" 2>&1 | tail -25
