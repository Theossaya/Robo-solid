# Source in every non-interactive WSL command (~/.bashrc returns early for those):
#   source /mnt/c/Users/Blue/Robo-solid/tools/wsl/env.sh
export GALLIUM_DRIVER=d3d12
export ROVER_REPO=/mnt/c/Users/Blue/Robo-solid
source /opt/ros/jazzy/setup.bash
if [ -f ~/rover_ws/install/setup.bash ]; then source ~/rover_ws/install/setup.bash; fi
