#!/bin/bash
# Installs ROS 2 Jazzy, the MRS UAV System and RTAB-Map into the Ubuntu-MRS distribution. Run as root:
#   wsl -d Ubuntu-MRS -u root -e bash <repo path>/preliminary_study/mrs_gnss_outage/scripts/setup.sh
set -e
export DEBIAN_FRONTEND=noninteractive

# user and default login
id user >/dev/null 2>&1 || useradd -m -s /bin/bash -G sudo user
echo "user ALL=(ALL) NOPASSWD:ALL" > /etc/sudoers.d/user
printf '[user]\ndefault=user\n[boot]\nsystemd=true\n' > /etc/wsl.conf

apt-get update
apt-get install -y curl locales software-properties-common tmux tmuxinator
locale-gen en_US.UTF-8
add-apt-repository -y universe

curl -s https://ctu-mrs.github.io/ppa2-stable/add_ros_ppa.sh | bash
apt-get install -y ros-jazzy-desktop-full ros-dev-tools

export ROS_DISTRO=jazzy
curl -s https://ctu-mrs.github.io/ppa2-stable/add_ppa.sh | bash
apt-get install -y ros-jazzy-mrs-uav-system-full ros-jazzy-rtabmap-ros

su - user -c "rosdep update" || true

grep -q "MRS environment" /home/user/.bashrc || cat >> /home/user/.bashrc <<'EOF'
# MRS environment
source /opt/ros/jazzy/setup.bash
export GALLIUM_DRIVER=d3d12
export MESA_D3D12_DEFAULT_ADAPTER_NAME=NVIDIA
EOF
echo SETUP_DONE
