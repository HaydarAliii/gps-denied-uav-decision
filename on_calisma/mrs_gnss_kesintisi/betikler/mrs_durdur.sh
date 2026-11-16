#!/bin/bash
# Çalışan MRS oturumunu ve geride kalan süreçleri kapatır.
tmux -L mrs kill-server 2>/dev/null
pkill -f -9 "gz sim|gz-sim|px4|ros2|rmw_zenohd|component_container|rviz2|point_lio|mavros|ruby|/usr/bin/waitFor" 2>/dev/null
sleep 2
exit 0
