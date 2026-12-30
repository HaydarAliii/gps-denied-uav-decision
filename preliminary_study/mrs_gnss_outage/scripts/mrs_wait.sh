#!/bin/bash
# Waits until the estimator publishes odometry (at most $1 seconds), then prints the state.
source /opt/ros/jazzy/setup.bash
export RMW_IMPLEMENTATION=rmw_zenoh_cpp
LIMIT=${1:-240}
START=$SECONDS
until timeout 4 ros2 topic echo --once /uav1/estimation_manager/odom_main >/dev/null 2>&1; do
  [ $((SECONDS - START)) -ge $LIMIT ] && { echo "TIMEOUT"; break; }
  sleep 3
done
echo "elapsed=$((SECONDS - START)) s"
echo "clock_errors=$(tmux -L mrs capture-pane -p -S -2000 -t simulation:core | grep -c 'exceeding delta')"
bash ~/gps-denied-uav-decision/preliminary_study/mrs_gnss_outage/scripts/mrs_status.sh 4
free -m | head -2
