#!/usr/bin/env bash
# Full simulation verification: Stage 2 drive suite + X-001 cross-axle runs (sequential; nothing else may use DDS).
D=/mnt/c/Users/Blue/Robo-solid/tools/wsl
bash $D/stage2_suite.sh
bash $D/cross_axle_suite.sh
echo FULL_SIM_DONE
