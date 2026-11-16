#!/bin/bash
# PX4'te GPS'i keser (SIM_GPS_USED=0, gz_bridge fix_type=0 yayınlar) ve MRS'in tepkisini izler.
source /opt/ros/jazzy/setup.bash
P=/opt/ros/jazzy/lib/px4
cd /tmp/sitl_uav_1
echo "GPS_KESILDI $(date +%T.%N)"
$P/px4-param --instance 1 set SIM_GPS_USED 0
for i in 1 2 3 4; do
  sleep 4
  echo "--- $((i*4)) s"
  $P/px4-listener --instance 1 sensor_gps -n 1 | grep -E "fix_type"
  tmux -L mrs capture-pane -p -t simulation:status | grep -oE "(Odom|State:|Mode:|X |Z )[^x]*" | head -5
done
tmux -L mrs capture-pane -p -S -600 -t simulation:core | grep -iE "estimator|failsafe|eland|unhealthy|switch|landing" | cut -c1-200 | tail -20
