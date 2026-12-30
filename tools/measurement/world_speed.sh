#!/bin/bash
# Measures the Gazebo speed against real time in a world (stage 5b pilot, 26.12.2026).
# Usage: world_speed.sh <world> [model, default x500_lidar_camera]
# PX4 starts, the vehicle takes off and hovers. The RTAB-Map LiDAR and camera odometry run (the load of a flight).
# Start-up time and real_time_factor over 30 s are written. Output ~/gp_runs/speed_<world>/
WORLD=$1; MODEL=${2:-x500_lidar_camera}
TOOLS=~/GP/tools/measurement
B=~/PX4-Autopilot/build/px4_sitl_default
W=/tmp/gp_sitl; Y=~/gp_runs/speed_$WORLD
source $TOOLS/env.sh
# Worlds generated under ~/gp_worlds by strip_world.py are linked into the PX4 folders
G=~/gp_worlds; PXG=~/PX4-Autopilot/Tools/simulation/gz
[ -f $G/worlds/$WORLD.sdf ] && { ln -sfn $G/worlds/$WORLD.sdf $PXG/worlds/$WORLD.sdf; ln -sfn $G/models/${WORLD}_trees $PXG/models/${WORLD}_trees; }
bash $TOOLS/stop.sh
rm -rf $W "$Y"; mkdir -p $W "$Y"; ln -s $B/gz_env.sh $W/gz_env.sh
log() { echo "[$(date +%T)] $*" | tee -a "$Y/run.log"; }
px() { (cd $W && timeout 20 "$B/bin/px4-$1" "${@:2}" 2>/dev/null); }
field() { px listener "$1" -n 1 | awk -v a="$2" '$1 == a":" {print $2; exit}'; }
export HEADLESS=1 PX4_GZ_NO_FOLLOW=1 PX4_SYS_AUTOSTART=4001 PX4_SIM_MODEL=gz_$MODEL PX4_GZ_WORLD=$WORLD
export PX4_PARAM_NAV_DLL_ACT=0 PX4_PARAM_MIS_TAKEOFF_ALT=8 PX4_PARAM_SDLOG_MODE=-1
MicroXRCEAgent udp4 -p 8888 > "$Y/agent.log" 2>&1 &
START=$(cut -d' ' -f1 /proc/uptime)
(cd $W && exec "$B/bin/px4" -d "$B/etc" -w $W -s etc/init.d-posix/rcS) > "$Y/px4.log" 2>&1 &
log "$WORLD ($MODEL): waiting for PX4"
for _ in $(seq 600); do grep -q "Ready for takeoff" "$Y/px4.log" && break; sleep 1; done
log "ready, start-up $(awk -v b=$START '{printf "%.0f", $1 - b}' /proc/uptime) s"
bash $TOOLS/odometry.sh "$Y" &
[[ "$MODEL" == *camera* ]] && [ "${CAMERA_ODOM:-1}" = 1 ] && bash $TOOLS/camera_odometry.sh "$Y" &
sleep 10
px commander takeoff >/dev/null
sleep 25
log "height $(field vehicle_local_position_groundtruth z)"
timeout 40 gz topic -e -t /world/$WORLD/stats > "$Y/stats.txt" 2>/dev/null
awk '/real_time_factor/ {s += $2; n++; if (n == 1 || $2 < a) a = $2} END {printf "real_time_factor mean %.3f, min %.3f (%d samples)\n", s / n, a, n}' "$Y/stats.txt" | tee -a "$Y/run.log"
timeout 10 ros2 topic hz /lidar_odom 2>/dev/null | grep average | tail -1 | tee -a "$Y/run.log"
timeout 10 ros2 topic echo --once /lidar_odom_info_lite 2>/dev/null | grep -E "lost|icp_inliers_ratio|icp_structural_complexity|icp_correspondences" | tee -a "$Y/run.log"
log "memory: gz $(ps -o rss= -p $(pgrep -f 'gz sim' | paste -sd,) | awk '{s+=$1} END {printf "%.0f", s/1024}') MB, WSL free $(free -m | awk '/Mem/ {print $7}') MB"
px shutdown >/dev/null; sleep 3; bash $TOOLS/stop.sh
rm -f "$Y/stats.txt"
log "done"
