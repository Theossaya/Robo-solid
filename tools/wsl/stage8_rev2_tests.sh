#!/usr/bin/env bash
# Stage 8 rev2 (D-116): rebuild the ROS workspace with the regenerated model and run the consistency/unit tests.
# Output: results/stage8/unit_tests_rev2.json (+ console in results/stage8/unit_tests_rev2_console.txt)
R=/mnt/c/Users/Blue/Robo-solid
bash $R/tools/wsl/build.sh
UNIT_TESTS_OUT=$R/results/stage8/unit_tests_rev2.json bash $R/tools/wsl/run_unit_tests.sh
