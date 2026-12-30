#!/bin/bash
# Prepares the main environment (Ubuntu-24.04) for the experiments: links the models and worlds into PX4 and builds
# the ROS 2 packages.
# Usage: GP_WINDOWS_PATH=/mnt/c/<path to the GP folder> bash setup.sh   (only needed once, to create the ~/GP link)
set -e
[ -e ~/GP ] || ln -s "${GP_WINDOWS_PATH:?set GP_WINDOWS_PATH to the GP folder under /mnt/c}" ~/GP
REPO=~/GP/gps-denied-uav-decision
PX4=~/PX4-Autopilot
for m in "$REPO"/simulation/models/*/; do ln -sfn "${m%/}" "$PX4/Tools/simulation/gz/models/$(basename "$m")"; done
for d in "$REPO"/simulation/worlds/*.sdf; do ln -sfn "$d" "$PX4/Tools/simulation/gz/worlds/$(basename "$d")"; done
mkdir -p ~/gp_ws/src
for p in "$REPO"/ros2/*/; do rsync -a --delete "$p" ~/gp_ws/src/"$(basename "$p")"/; done
source ~/GP/tools/measurement/env.sh
cd ~/gp_ws && colcon build --packages-select $(ls "$REPO/ros2") --cmake-args -DCMAKE_BUILD_TYPE=Release
