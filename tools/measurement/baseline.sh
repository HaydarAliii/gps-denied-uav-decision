#!/bin/bash
# Baseline: x500 with LiDAR, PX4 only. Records the PX4 default behaviour when GNSS is cut.
# Usage: baseline.sh <hover|route> <run number> [lidar]
#   route: from (0,0) 40 m east at 8 m height and 4 m/s, GNSS cut at 20 m
#   hover: GNSS cut while hovering at 8 m over the take-off point
#   lidar: also checks before takeoff that the point cloud reaches ROS 2
# Run names (PX4_asili_<n>, PX4_rota_<n>) are kept from the recorded data.
SCENARIO=$1; NO=$2; LIDAR=${3:-}
case $SCENARIO in route) ID=rota ;; hover) ID=asili ;; *) echo "scenario must be route or hover"; exit 1 ;; esac
EAST=40; ALTITUDE=8; CUT=20; DURATION=90

TOOLS=~/GP/tools/measurement
B=~/PX4-Autopilot/build/px4_sitl_default
W=/tmp/gp_sitl
NAME=PX4_${ID}_${NO}
Y=~/gp_runs/$NAME
H=~/GP/baseline/logs/$NAME

source /opt/ros/jazzy/setup.bash; source ~/gp_ws/install/setup.bash
bash $TOOLS/stop.sh
rm -rf $W "$Y"; mkdir -p $W "$Y"; ln -s $B/gz_env.sh $W/gz_env.sh
log() { echo "[$(date +%T)] $*" | tee -a "$Y/run.log"; }
px() { (cd $W && "$B/bin/px4-$1" "${@:2}" 2>/dev/null); }
field() { px listener "$1" -n 1 | awk -v a="$2" '$1 == a":" {print $2; exit}'; }
# The WSL wall clock can jump back, durations are measured from the uptime counter
uptime_s() { cut -d. -f1 /proc/uptime; }
at_least() { awk -v a="${1:-0}" -v b="$2" 'BEGIN {exit !(a + 0 >= b)}'; }
finish() { echo "$1" > "$Y/result.txt"; px shutdown >/dev/null; sleep 4; bash $TOOLS/stop.sh
           U=$(find $W -name '*.ulg' | sort | tail -1); [ -n "$U" ] && cp "$U" "$Y/flight.ulg"
           if [ "$1" != "no_takeoff" ]; then mkdir -p "$H"; cp -r "$Y"/. "$H"/; fi; log "done: $1"; }

# .bashrc is not read by scripts, without these the LiDAR is rendered on the CPU and the simulation slows down
export GALLIUM_DRIVER=d3d12 MESA_D3D12_DEFAULT_ADAPTER_NAME=NVIDIA
export HEADLESS=1 PX4_GZ_NO_FOLLOW=1 ROS_DOMAIN_ID=42
export PX4_SYS_AUTOSTART=4001 PX4_SIM_MODEL=gz_x500_lidar_3d PX4_GZ_WORLD=cam_ormani
# No ground station (NAV_DLL_ACT 0). The other safety settings are the PX4 defaults.
export PX4_PARAM_NAV_DLL_ACT=0 PX4_PARAM_MIS_TAKEOFF_ALT=$ALTITUDE PX4_PARAM_SDLOG_MODE=1

MicroXRCEAgent udp4 -p 8888 > "$Y/agent.log" 2>&1 &
(cd $W && exec "$B/bin/px4" -d "$B/etc" -w $W -s etc/init.d-posix/rcS) > "$Y/px4.log" 2>&1 &

log "$NAME: waiting for PX4"
for _ in $(seq 120); do grep -q "Ready for takeoff" "$Y/px4.log" && break; sleep 1; done
grep -q "Ready for takeoff" "$Y/px4.log" || { log "PX4 not ready"; finish no_takeoff; exit 1; }

if [ -n "$LIDAR" ]; then
  ros2 run ros_gz_bridge parameter_bridge /lidar_3d/points@sensor_msgs/msg/PointCloud2[gz.msgs.PointCloudPacked > "$Y/gz_bridge.log" 2>&1 &
  sleep 4
  timeout 12 ros2 topic hz /lidar_3d/points 2>&1 | tail -2 | tee "$Y/lidar.txt"
  timeout 10 ros2 topic echo /lidar_3d/points --once --no-arr 2>&1 | tee -a "$Y/lidar.txt"
  timeout 6 gz topic -e -n 1 -t /stats 2>/dev/null | grep real_time_factor | tee -a "$Y/lidar.txt"
fi

log "takeoff"
px commander takeoff >/dev/null
for _ in $(seq 40); do at_least "$(field vehicle_local_position_groundtruth z | tr -d -)" 7.5 && break; sleep 1; done
at_least "$(field vehicle_local_position_groundtruth z | tr -d -)" 7.5 || { log "could not climb to 8 m"; finish no_takeoff; exit 1; }
sleep 10

if [ "$SCENARIO" = route ]; then
  timeout 20 ros2 run flight_command go_to_target --ros-args -p east:=$EAST.0 -p altitude:=$ALTITUDE.0 -p speed:=4.0 2>&1 | tee -a "$Y/run.log"
  for _ in $(seq 150); do at_least "$(field vehicle_local_position_groundtruth y)" $CUT && break; sleep 0.1; done
  at_least "$(field vehicle_local_position_groundtruth y)" $CUT || { log "did not reach 20 m"; finish no_takeoff; exit 1; }
fi
px param set SIM_GPS_USED 0 >/dev/null
log "GNSS CUT, east $(field vehicle_local_position_groundtruth y) m"

START=$(uptime_s); S=timeout
while [ $(($(uptime_s) - START)) -lt $DURATION ]; do
  sleep 1
  case "$(field actuator_armed armed)" in False|0) S=disarmed; break ;; esac
done
log "$S, $(($(uptime_s) - START)) s after the cut, position east $(field vehicle_local_position_groundtruth y) north $(field vehicle_local_position_groundtruth x)"
sleep 2
finish $S
