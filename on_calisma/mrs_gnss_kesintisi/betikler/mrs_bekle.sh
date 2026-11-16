#!/bin/bash
# Tahmincinin odometri yayınlamasını bekler (en fazla $1 saniye), sonra durumu yazdırır.
source /opt/ros/jazzy/setup.bash
export RMW_IMPLEMENTATION=rmw_zenoh_cpp
SINIR=${1:-240}
BAS=$SECONDS
until timeout 4 ros2 topic echo --once /uav1/estimation_manager/odom_main >/dev/null 2>&1; do
  [ $((SECONDS - BAS)) -ge $SINIR ] && { echo "ZAMAN_ASIMI"; break; }
  sleep 3
done
echo "gecen_sure=$((SECONDS - BAS)) s"
echo "saat_hatasi=$(tmux -L mrs capture-pane -p -S -2000 -t simulation:core | grep -c 'exceeding delta')"
bash ~/gps-denied-uav-decision/on_calisma/mrs_gnss_kesintisi/betikler/mrs_kontrol.sh 4
free -m | head -2
