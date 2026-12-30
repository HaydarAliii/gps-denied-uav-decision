#!/bin/bash
# Builds the decision_node package and runs its unit tests (29.12.2026).
set -e
REPO=~/GP/gps-denied-uav-decision
rsync -a --delete "$REPO/ros2/decision_node/" ~/gp_ws/src/decision_node/
source ~/GP/tools/measurement/env.sh
cd ~/gp_ws
colcon build --packages-select decision_node --cmake-args -DCMAKE_BUILD_TYPE=Release 2>&1 | tail -15
colcon test --packages-select decision_node --ctest-args -R test > /dev/null 2>&1 || true
colcon test-result --test-result-base build/decision_node --verbose 2>&1 | grep -E "tests|FAIL|failure" | head -20
