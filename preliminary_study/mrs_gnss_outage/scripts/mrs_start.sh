#!/bin/bash
# Copies an MRS tmux session to ~/mrs/<name> and starts it.
# Usage: mrs_start.sh <source session folder> <name> [gui|headless]
#   e.g. mrs_start.sh /opt/ros/jazzy/share/mrs_uav_gazebo_simulator/tmux/one_drone_lidar lidar headless
set -e
SOURCE=$1
NAME=$2
MODE=${3:-headless}
TARGET=~/mrs/$NAME

~/gps-denied-uav-decision/preliminary_study/mrs_gnss_outage/scripts/mrs_stop.sh || true
# PX4 restores the parameters changed in the previous session (e.g. SIM_GPS_USED) from here. Every run starts with defaults.
rm -f /tmp/sitl_uav_*/parameters*.bson

if [ ! -d "$TARGET" ]; then
  mkdir -p ~/mrs
  cp -r "$SOURCE" "$TARGET"
fi
cd "$TARGET"

python3 - "$MODE" <<'EOF'
import re, sys
mode = sys.argv[1]
s = open("session.yml").read()
# the i3 window manager is not available in this environment
s = re.sub(r"  - layout:\n(?:      .*\n|        .*\n)*", "", s)
s = re.sub(r"gz_headless:=\w+", "gz_headless:=" + ("false" if mode == "gui" else "true"), s)
if mode != "gui":
    s = re.sub(r"  - rviz:\n(?:      .*\n|        .*\n)*", "", s)
# In the stock session the core starts at once. If Gazebo loads the world slowly the vehicle spawns late and the core
# shuts down when it cannot find the fcu->garmin transform within ~30 s. Wait for the PX4 connection first.
s = re.sub(r"- (?:waitForHwApi; )?ros2 launch mrs_uav_core core\.launch\.py",
           "- waitForHwApi; ros2 launch mrs_uav_core core.launch.py", s)
open("session.yml", "w").write(s)
EOF

source /opt/ros/jazzy/setup.bash
export TMUX_SESSION_NAME=simulation TMUX_SOCKET_NAME=mrs
tmuxinator start -p ./session.yml >/dev/null
tmux -L mrs ls
