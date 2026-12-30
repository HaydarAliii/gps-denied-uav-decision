#!/bin/bash
# Stops the simulation processes left in the main environment.
pkill -x px4 2>/dev/null; sleep 1
pkill -9 -f 'gz sim' 2>/dev/null
pkill -x MicroXRCEAgent 2>/dev/null
pkill -f parameter_bridge 2>/dev/null
pkill -f 'ros2 topic' 2>/dev/null
pkill -x bridge 2>/dev/null
pkill -x corruptor 2>/dev/null
pkill -x decision 2>/dev/null
pkill -x icp_odometry 2>/dev/null
pkill -x px4_imu 2>/dev/null
# camera_odometry.sh processes (22.12: when they were not stopped, one more /camera_odom publisher piled up per flight)
pkill -f rgbd_odometry 2>/dev/null
pkill -f rgbd_sync 2>/dev/null
pkill -f 'image_transport republish' 2>/dev/null
pkill -f static_transform_publisher 2>/dev/null
pkill -f 'ros2 bag' 2>/dev/null
rm -f /tmp/px4_lock-* /tmp/px4-sock-*
sleep 1
exit 0
