#!/bin/bash
# Edge AI data flight (stage 5b, 26.12.2026): in a strip world the vehicle flies from the start to the waypoint and
# on to the target, GNSS is cut at the given share of the path. At the target (by the PX4 estimate) it lands.
# Usage: data_flight.sh <world> <cut ratio, 0-1> <run number>
#   The world must have been generated under ~/gp_worlds by tools/strip_world.py (<world>.json carries route and trees).
#   Default is forced continue (labelling run): the bridge tracks the camera but gives PX4 only the LiDAR, the
#   decision node does not run. If PX4 loses its position it starts its own landing (Descend), which means "land".
#   With a cut ratio above 1 GNSS is never cut (odometry measurement).
#   The LiDAR odometry uses the PX4 attitude as IMU (IMU=0 turns it off, 26.12.2026: pure LiDAR drifted on long routes).
#   METHOD (29.12.2026, stage 6): forced (default, the labelling run above). With the other methods the bridge runs
#   with its rules and the camera check, and the decision node with one of the three methods of 2209-A: rule (wide
#   limits), conservative, edge_ai.
# Logs go to ~/GP/data_collection/logs/<world>_k<ratio>_<n>/, or ~/GP/evaluation/logs/<method>/... if METHOD is not
# forced. The run name format (<world>_k<ratio>_<n>, imusuz_ without IMU) is kept from the recorded data.
WORLD=$1; RATIO=$2; NO=$3; ALTITUDE=8; SPEED=4
TOOLS=~/GP/tools/measurement
G=~/gp_worlds; WJ=$G/worlds/$WORLD.json; PXG=~/PX4-Autopilot/Tools/simulation/gz
B=~/PX4-Autopilot/build/px4_sitl_default
W=/tmp/gp_sitl; export IMU=${IMU:-1}; NAME=${WORLD}_k${RATIO}_$([ $IMU = 0 ] && echo imusuz_)$NO; METHOD=${METHOD:-forced}
Y=~/gp_runs/data_$NAME; H=~/GP/data_collection/logs/$NAME
[ "$METHOD" != forced ] && { Y=~/gp_runs/${METHOD}_$NAME; H=~/GP/evaluation/logs/$METHOD/$NAME; }
# LOG_DIR: keeps forced runs apart from the training data (the new test seeds of stage 6)
[ -n "$LOG_DIR" ] && H=$LOG_DIR/$NAME
MODEL=~/GP/data_collection/model_np/mlp.onnx
[ -f "$WJ" ] || { echo "$WJ missing"; exit 1; }
get() { python3 -c "import json,sys; print(json.load(open('$WJ'))['$1'])"; }
WP_E=$(get wp_east); WP_N=$(get wp_north); TG_E=$(get target_east); TG_N=$(get target_north); PATH_M=$(get path_m)
L1=$(awk -v a=$WP_E -v b=$WP_N 'BEGIN {printf "%.2f", sqrt(a * a + b * b)}')
CUT=$(awk -v y=$PATH_M -v o=$RATIO 'BEGIN {printf "%.1f", y * o}')
source $TOOLS/env.sh
ln -sfn $G/worlds/$WORLD.sdf $PXG/worlds/$WORLD.sdf; ln -sfn $G/models/${WORLD}_trees $PXG/models/${WORLD}_trees
bash $TOOLS/stop.sh
rm -rf $W "$Y"; mkdir -p $W "$Y"; ln -s $B/gz_env.sh $W/gz_env.sh
cp "$WJ" "$Y/world.json"
log() { echo "[$(date +%T)] $*" | tee -a "$Y/run.log"; }
px() { (cd $W && timeout 20 "$B/bin/px4-$1" "${@:2}" 2>/dev/null); }
field() { px listener "$1" -n 1 | awk -v a="$2" '$1 == a":" {print $2; exit}'; }
landed() { case "$(field actuator_armed armed)" in False|0) return 0 ;; esac; return 1; }
height() { field vehicle_local_position_groundtruth z | tr -d -; }
at_least() { awk -v a="${1:-0}" -v b="$2" 'BEGIN {exit !(a + 0 >= b)}'; }
# Progress of the true position along the route (m): first leg until near the waypoint, then the second
progress() {
  local n e; read -r n e < <(px listener vehicle_local_position_groundtruth -n 1 | awk '$1 == "x:" {x = $2} $1 == "y:" {y = $2} END {print x, y}')
  awk -v n="${n:-0}" -v e="${e:-0}" -v wn=$WP_N -v we=$WP_E -v l1=$L1 -v second=$SECOND 'BEGIN {
    if (second) printf "%.1f", l1 + sqrt((n - wn) ^ 2 + (e - we) ^ 2); else printf "%.1f", sqrt(n * n + e * e) }'
}
# Distance of the PX4 estimate to a point (the vehicle flies by this)
estimate_distance() {
  px listener vehicle_local_position -n 1 | awk -v n=$1 -v e=$2 '$1 == "x:" {x = $2} $1 == "y:" {y = $2} END {printf "%.1f", sqrt((x - n) ^ 2 + (y - e) ^ 2)}'
}
# While the decision node is landing (nav_state 18, AUTO_LAND) the script gives no new target, it would spoil the landing
landing() { [ "$(field vehicle_status nav_state)" = 18 ]; }
go_to() { landing && { log "vehicle landing, no target given"; return; }; timeout 20 ros2 run flight_command go_to_target --ros-args -p north:=$1 -p east:=$2 -p altitude:=$ALTITUDE.0 -p speed:=$SPEED.0 2>&1 | tee -a "$Y/run.log"; }

export HEADLESS=1 PX4_GZ_NO_FOLLOW=1 PX4_SYS_AUTOSTART=4001 PX4_SIM_MODEL=gz_x500_lidar_camera PX4_GZ_WORLD=$WORLD
export PX4_PARAM_NAV_DLL_ACT=0 PX4_PARAM_MIS_TAKEOFF_ALT=$ALTITUDE PX4_PARAM_SDLOG_MODE=1
# Same EKF2 settings as odometry_test.sh gnss_denied (explained there)
export PX4_PARAM_EKF2_EV_CTRL=1 PX4_PARAM_EKF2_DELAY_MAX=400 PX4_PARAM_UXRCE_DDS_SYNCT=0
export PX4_PARAM_EKF2_OF_POS_X=0.03 PX4_PARAM_EKF2_OF_POS_Z=0.1 PX4_PARAM_EKF2_RNG_POS_Z=0.079
MicroXRCEAgent udp4 -p 8888 > "$Y/agent.log" 2>&1 &
(cd $W && exec "$B/bin/px4" -d "$B/etc" -w $W -s etc/init.d-posix/rcS) > "$Y/px4.log" 2>&1 &
log "$NAME: path $PATH_M m, GNSS cut at ${CUT} m, IMU=$IMU. Waiting for PX4"
# 27.12: PX4 is normally ready within ~27 s. Sometimes the selector of the sensors module never starts (sensor_baro
# exists, vehicle_air_data does not), and waiting does not help. After 150 s the caller restarts PX4.
for _ in $(seq 150); do grep -q "Ready for takeoff" "$Y/px4.log" && break; sleep 1; done
# 26.12: once PX4 did not start its attitude estimate and was never ready. No flight, the caller retries.
grep -q "Ready for takeoff" "$Y/px4.log" || { log "PX4 NOT READY, no flight"; px shutdown >/dev/null; bash $TOOLS/stop.sh; exit 2; }

bash $TOOLS/odometry.sh "$Y" &
bash $TOOLS/camera_odometry.sh "$Y" &
TOPICS=(/lidar_odom /lidar_odom_info_lite /camera_odom /camera_odom_info_lite /ground_truth /clock /model_input /odometry_status)
if [ "$METHOD" = forced ]; then
  ros2 run odometry_bridge bridge --ros-args -p force_continue:=true > "$Y/odometry_bridge.log" 2>&1 &
else
  # Setup of the decision tests: PX4 gets the camera while LiDAR is lost or rejected, GNSS-free LiDAR that diverges
  # from the camera is rejected
  ros2 run odometry_bridge bridge --ros-args -p camera_fallback:=true > "$Y/odometry_bridge.log" 2>&1 &
  ros2 run decision_node decision --ros-args -p map_file:=$Y/ground_map.csv -p decision_method:=$METHOD -p model_file:=$MODEL \
    -p "route:=[$WP_N, $WP_E, $TG_N, $TG_E]" > "$Y/decision.log" 2>&1 &
  TOPICS+=(/model_decision)
fi
sleep 8
FASTRTPS_DEFAULT_PROFILES_FILE=$TOOLS/fastdds.xml ros2 bag record --use-sim-time -o "$Y/bag" "${TOPICS[@]}" > "$Y/bag.log" 2>&1 &
BAG=$!
( while kill -0 $BAG 2>/dev/null; do s=$(du -sm "$Y/bag" 2>/dev/null | cut -f1); if [ "${s:-0}" -gt 3000 ]; then log "RECORDING ABOVE 3 GB, stopped"; kill -INT $BAG; break; fi; sleep 5; done ) &
sleep 5
log "takeoff"
px commander takeoff >/dev/null
for _ in $(seq 60); do at_least "$(height)" 7.5 && break; sleep 1; done
pgrep -f "gz sim" >/dev/null || log "GAZEBO NOT RUNNING (crashed), flight invalid"
sleep 5

SECOND=0; CUT_DONE=0
cut_if_due() {
  [ $CUT_DONE = 1 ] && return
  at_least "$(progress)" $CUT || return
  px param set SIM_GPS_USED 0 >/dev/null; CUT_DONE=1
  log "GNSS CUT, progress $(progress) m"
}
# Time limit: twice the path at 4 m/s, enough even when the simulation is slow
LIMIT=$(awk -v y=$PATH_M -v h=$SPEED 'BEGIN {printf "%d", 2 * y / h + 60}')
START=$(cut -d' ' -f1 /proc/uptime)
elapsed() { awk -v b=$START '{printf "%d", $1 - b}' /proc/uptime; }
go_to $WP_N $WP_E
while [ "$(elapsed)" -lt $LIMIT ]; do
  cut_if_due; landed && break
  at_least 2 "$(estimate_distance $WP_N $WP_E)" && break
  sleep 0.3
done
log "waypoint (by the PX4 estimate), progress $(progress) m"
SECOND=1
go_to $TG_N $TG_E
RESULT=timeout
while [ "$(elapsed)" -lt $LIMIT ]; do
  cut_if_due
  landed && { RESULT=px4_landed; break; }
  at_least 1 "$(estimate_distance $TG_N $TG_E)" && { RESULT=at_target; break; }
  sleep 0.3
done
log "RESULT $RESULT, true position north $(field vehicle_local_position_groundtruth x) east $(field vehicle_local_position_groundtruth y)"
[ $RESULT = at_target ] && sleep 3
px commander land >/dev/null
for _ in $(seq 90); do landed && break; sleep 1; done
sleep 2
kill -TERM $BAG; for _ in $(seq 15); do kill -0 $BAG 2>/dev/null || break; sleep 1; done
px shutdown >/dev/null; sleep 3; bash $TOOLS/stop.sh
U=$(find $W -name '*.ulg' | sort | tail -1); [ -n "$U" ] && cp "$U" "$Y/flight.ulg"
python3 $TOOLS/odometry_measure.py "$Y" | tee -a "$Y/run.log"
python3 $TOOLS/odometry_measure.py "$Y" camera | tee -a "$Y/run.log"
mkdir -p "$H"; cp -r "$Y"/. "$H"/
log "done"
