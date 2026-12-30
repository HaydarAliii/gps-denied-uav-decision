#!/bin/bash
# Opens only the Gazebo server (no PX4, no vehicle) and measures its memory: memory cost of the world size (26.12.2026)
# Usage: [WAIT=s] gz_memory.sh <world.sdf path> ...   Measured every second, the peak and last value are printed.
source ~/GP/tools/measurement/env.sh
export GZ_SIM_RESOURCE_PATH=$HOME/gp_worlds/models:$HOME/GP/gps-denied-uav-decision/simulation/models:$HOME/PX4-Autopilot/Tools/simulation/gz/models
for d in "$@"; do
  gz sim -s -r --headless-rendering "$d" > /tmp/gz_memory.log 2>&1 &
  peak=0; last=0
  for i in $(seq ${WAIT:-90}); do
    last=$(ps -o rss= -p "$(pgrep -f 'gz sim' | paste -sd,)" 2>/dev/null | awk '{s+=$1} END {printf "%d", s/1024}')
    [ "${last:-0}" -gt $peak ] && { peak=$last; tp=$i; }
    sleep 1
  done
  echo "$(basename $d): peak $peak MB (second ${tp}), last $last MB"
  grep -i "error" /tmp/gz_memory.log | head -3
  pkill -f "gz sim"; sleep 5
done
