# ROS 2, our workspace and the RTAB-Map packages unpacked into the home folder. Load with "source".
source /opt/ros/jazzy/setup.bash
source ~/gp_ws/install/setup.bash
ROS_ROOT=~/gp_packages/ros_root/opt/ros/jazzy
if [ -d $ROS_ROOT ] && [ ! -d /opt/ros/jazzy/lib/rtabmap_odom ]; then
  export CMAKE_PREFIX_PATH=$ROS_ROOT:$CMAKE_PREFIX_PATH
  export AMENT_PREFIX_PATH=$ROS_ROOT:$AMENT_PREFIX_PATH
  export LD_LIBRARY_PATH=$ROS_ROOT/lib:$ROS_ROOT/lib/x86_64-linux-gnu:$LD_LIBRARY_PATH
  export PYTHONPATH=$ROS_ROOT/lib/python3.12/site-packages:$PYTHONPATH
fi
export ROS_DOMAIN_ID=42
export GALLIUM_DRIVER=d3d12 MESA_D3D12_DEFAULT_ADAPTER_NAME=NVIDIA
