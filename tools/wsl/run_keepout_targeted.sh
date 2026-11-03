#!/usr/bin/env bash
# D-105 targeted verification: keepout test, then the blocked-goal test (Scenarios A-D) with keepout monitoring
R=/mnt/c/Users/Blue/Robo-solid/tools/wsl
bash $R/run_keepout_test.sh
bash $R/run_blocked_goal_test.sh
echo TARGETED_DONE
