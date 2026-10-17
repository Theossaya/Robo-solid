#!/usr/bin/env bash
# Stage 0: install ROS 2 Jazzy + Gazebo Harmonic + project stack on Ubuntu 24.04 (WSL2).
# Run once:  bash /mnt/c/Users/Blue/Robo-solid/tools/wsl/install_ros_jazzy.sh
# It asks for your sudo password once and keeps the sudo session alive while it runs.
set -euo pipefail
LOG=~/ros_install.log
exec > >(tee -a "$LOG") 2>&1

echo "== sudo =="
sudo -v
( while true; do sudo -n true; sleep 50; kill -0 "$$" 2>/dev/null || exit; done ) &

. /etc/os-release
[ "${VERSION_CODENAME}" = "noble" ] || { echo "Expected Ubuntu 24.04 (noble), got ${VERSION_CODENAME}"; exit 1; }

echo "== repair any interrupted dpkg/apt state =="
sudo dpkg --configure -a
sudo apt-get -f install -y

echo "== base packages =="
sudo apt-get update
sudo apt-get install -y software-properties-common curl locales
sudo add-apt-repository -y universe

echo "== ROS apt source =="
if ! dpkg -s ros2-apt-source >/dev/null 2>&1; then
  VER=$(curl -fsSL https://api.github.com/repos/ros-infrastructure/ros-apt-source/releases/latest | grep -F '"tag_name"' | awk -F'"' '{print $4}')
  curl -fL -o /tmp/ros2-apt-source.deb \
    "https://github.com/ros-infrastructure/ros-apt-source/releases/download/${VER}/ros2-apt-source_${VER}.${VERSION_CODENAME}_all.deb"
  sudo dpkg -i /tmp/ros2-apt-source.deb
fi
sudo apt-get update
sudo apt-get upgrade -y

echo "== core ROS 2 Jazzy + Gazebo Harmonic stack =="
sudo apt-get install -y \
  ros-jazzy-desktop ros-dev-tools \
  ros-jazzy-ros-gz ros-jazzy-gz-ros2-control \
  ros-jazzy-ros2-control ros-jazzy-ros2-controllers \
  ros-jazzy-navigation2 ros-jazzy-nav2-bringup ros-jazzy-nav2-simple-commander \
  ros-jazzy-slam-toolbox ros-jazzy-robot-localization \
  ros-jazzy-xacro ros-jazzy-joint-state-publisher-gui \
  ros-jazzy-rosbag2-storage-mcap \
  python3-pip python3-venv python3-pytest mesa-utils

echo "== optional packages (failures are logged, not fatal) =="
for p in ros-jazzy-opennav-docking ros-jazzy-nav2-collision-monitor ros-jazzy-nav2-route \
         ros-jazzy-foxglove-bridge ros-jazzy-rosbridge-server ros-jazzy-teleop-twist-keyboard; do
  sudo apt-get install -y "$p" && echo "OK $p" || echo "MISSING $p"
done

echo "== rosdep =="
[ -f /etc/ros/rosdep/sources.list.d/20-default.list ] || sudo rosdep init
rosdep update

echo "== shell setup =="
grep -q "/opt/ros/jazzy/setup.bash" ~/.bashrc || echo "source /opt/ros/jazzy/setup.bash" >> ~/.bashrc

echo "== done =="
echo "INSTALL_COMPLETE $(date -Is)"
