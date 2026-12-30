#!/bin/bash
# Starts the RTAB-Map visual odometry (rgbd_odometry). Input is the forward-looking depth camera only
# (x500_lidar_camera). A second position source independent of the LiDAR odometry: its own frame (camera_odom) and
# its own topic (/camera_odom). It publishes no TF, the LiDAR odometry stays the only parent of base_link.
# Usage: camera_odometry.sh <log folder>
source ~/GP/tools/measurement/env.sh
export FASTRTPS_DEFAULT_PROFILES_FILE=~/GP/tools/measurement/fastdds.xml
G=$1
# rgbd_camera topics: <topic>/image, <topic>/depth_image, <topic>/camera_info
ros2 run ros_gz_bridge parameter_bridge \
  '/camera/image@sensor_msgs/msg/Image[gz.msgs.Image' \
  '/camera/depth_image@sensor_msgs/msg/Image[gz.msgs.Image' \
  '/camera/camera_info@sensor_msgs/msg/CameraInfo[gz.msgs.CameraInfo' > "$G/camera_bridge.log" 2>&1 &
# Camera body: position from the x500_depth model, tilted 45 degrees down (same as camera_link in the model)
ros2 run tf2_ros static_transform_publisher --x 0.12 --y 0.03 --z 0.242 --pitch 0.785398 \
  --frame-id base_link --child-frame-id camera_link --ros-args -p use_sim_time:=true > "$G/camera_tf.log" 2>&1 &
# Optical frame (z forward, x right, y down), rotation as in rtabmap_drone_example
ros2 run tf2_ros static_transform_publisher --yaw -1.570796327 --roll -1.570796327 \
  --frame-id camera_link --child-frame-id camera_optical --ros-args -p use_sim_time:=true > "$G/camera_tf2.log" 2>&1 &
ros2 run rtabmap_sync rgbd_sync --ros-args -p use_sim_time:=true -p approx_sync:=false \
  -r rgb/image:=/camera/image -r depth/image:=/camera/depth_image -r rgb/camera_info:=/camera/camera_info \
  -r rgbd_image:=/camera/rgbd > "$G/camera_sync.log" 2>&1 &
# Default RTAB-Map visual odometry settings (F2M, GFTT features). The only change is ResetCountdown 1: it restarts on
# the first frame after a loss, with the default 0 it never recovers (22.12, Sorunlar_Gunlugu.md).
# After a restart the position counts from a new origin, reset_odom_to_pose would be needed to continue it.
ros2 run rtabmap_odom rgbd_odometry --ros-args -p use_sim_time:=true -p subscribe_rgbd:=true \
  -r rgbd_image:=/camera/rgbd -r odom:=/camera_odom -r odom_info:=/camera_odom_info -r odom_info_lite:=/camera_odom_info_lite \
  -p frame_id:=base_link -p odom_frame_id:=camera_odom -p publish_tf:=false -p wait_for_transform:=0.5 \
  -p expected_update_rate:=20.0 -p Odom/ResetCountdown:="'1'" > "$G/camera_odometry.log" 2>&1 &
# To see why the odometry was lost the image is compressed and recorded (/camera/image/compressed),
# only with IMAGES=1
[ "$IMAGES" = 1 ] && ros2 run image_transport republish --ros-args -p in_transport:=raw -p out_transport:=compressed \
  -r in:=/camera/image -r out/compressed:=/camera/image/compressed > "$G/camera_compression.log" 2>&1 &
wait
