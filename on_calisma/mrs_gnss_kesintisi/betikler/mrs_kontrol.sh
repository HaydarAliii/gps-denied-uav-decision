#!/bin/bash
# Çalışan oturumun durumunu yazdırır: tmux pencerelerinin son satırları, aktif tahminci, araç konumu.
source /opt/ros/jazzy/setup.bash
export RMW_IMPLEMENTATION=rmw_zenoh_cpp
for w in $(tmux -L mrs list-windows -F '#W' 2>/dev/null); do
  echo "=== $w"
  tmux -L mrs capture-pane -p -t "simulation:$w" | grep -v '^\s*$' | tail -${1:-4}
done
echo "=== tahminci"
timeout 5 ros2 topic echo --once /uav1/estimation_manager/diagnostics 2>/dev/null | grep -E "current_state_estimator|running" | head -3
echo "=== konum"
timeout 5 ros2 topic echo --once /uav1/estimation_manager/odom_main 2>/dev/null | sed -n '/position:/,/orientation:/p' | head -4
