#!/bin/bash
# Prints the state of the running session: last lines of the tmux windows, active estimator, vehicle position.
source /opt/ros/jazzy/setup.bash
export RMW_IMPLEMENTATION=rmw_zenoh_cpp
for w in $(tmux -L mrs list-windows -F '#W' 2>/dev/null); do
  echo "=== $w"
  tmux -L mrs capture-pane -p -t "simulation:$w" | grep -v '^\s*$' | tail -${1:-4}
done
echo "=== estimator"
timeout 5 ros2 topic echo --once /uav1/estimation_manager/diagnostics 2>/dev/null | grep -E "current_state_estimator|running" | head -3
echo "=== position"
timeout 5 ros2 topic echo --once /uav1/estimation_manager/odom_main 2>/dev/null | sed -n '/position:/,/orientation:/p' | head -4
