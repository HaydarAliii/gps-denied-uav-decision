#!/bin/bash
# Starts the RTAB-Map LiDAR odometry (icp_odometry). Input is the LiDAR only, GNSS and the PX4 position are not used.
# Usage: odometry.sh <log folder>
source ~/GP/tools/measurement/env.sh
export FASTRTPS_DEFAULT_PROFILES_FILE=~/GP/tools/measurement/fastdds.xml
G=$1
ros2 run ros_gz_bridge parameter_bridge \
  '/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock' \
  '/lidar_3d/points@sensor_msgs/msg/PointCloud2[gz.msgs.PointCloudPacked' \
  '/ground_truth@nav_msgs/msg/Odometry[gz.msgs.Odometry' > "$G/gz_bridge.log" 2>&1 &
ros2 run tf2_ros static_transform_publisher --z 0.30 --frame-id base_link --child-frame-id lidar_3d_link \
  --ros-args -p use_sim_time:=true > "$G/tf.log" 2>&1 &
# IMU=1 (26.12.2026): the PX4 attitude estimate is given as IMU, ICP only estimates x, y, z and yaw (Icp/Force4DoF).
# Pure LiDAR odometry drifted in pitch on long routes (Sorunlar_Gunlugu.md).
IMU_ARGS=()
if [ "$IMU" = 1 ]; then
  ros2 run odometry_bridge px4_imu > "$G/px4_imu.log" 2>&1 &
  IMU_ARGS=(-r imu:=/px4_imu -p wait_imu_to_init:=true -p Icp/Force4DoF:="'true'")
fi
# Settings from the RTAB-Map 3D LiDAR example (rtabmap_examples/lidar3d), voxel size (VOXEL, m) large enough to keep up
# with 10 Hz
ros2 run rtabmap_odom icp_odometry --ros-args -p use_sim_time:=true \
  -r scan_cloud:=/lidar_3d/points -r odom:=/lidar_odom -r odom_info_lite:=/lidar_odom_info_lite \
  -p frame_id:=base_link -p odom_frame_id:=lidar_odom -p expected_update_rate:=15.0 \
  -p Icp/VoxelSize:="'${VOXEL:-0.3}'" -p Icp/PointToPlane:="'true'" -p Icp/PointToPlaneK:="'20'" -p Icp/PointToPlaneRadius:="'0'" \
  -p Icp/MaxTranslation:="'2'" -p Icp/MaxCorrespondenceDistance:="'1'" -p Icp/Epsilon:="'0.001'" -p Icp/Iterations:="'10'" \
  -p Icp/Strategy:="'1'" -p Icp/OutlierRatio:="'0.7'" -p Icp/CorrespondenceRatio:="'0.01'" \
  -p Odom/ScanKeyFrameThr:="'0.4'" -p OdomF2M/ScanSubtractRadius:="'0.2'" -p OdomF2M/ScanMaxSize:="'15000'" \
  -p OdomF2M/BundleAdjustment:="'false'" "${IMU_ARGS[@]}" > "$G/odometry.log" 2>&1 &
wait
