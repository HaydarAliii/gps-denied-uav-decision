#!/bin/bash
# LiDAR odometry test: PX4 flies with GNSS from A (0,0) to B (40,0) and back, RTAB-Map computes a position from the
# LiDAR alone in the background.
# Usage: odometry_test.sh <run number> [gnss_denied] [cut]
#   gnss_denied: the odometry is also given to PX4 and GNSS is cut on the way out. The rest of the flight, the return
#     and the landing are without GNSS.
#   cut: at which metre on the way out (default 20), or hover (before the route, while hovering)
#   SHIFT=<metres> (environment variable, only with gnss_denied hover): no route is flown. 15 s after the GNSS cut
#     the odometry is shown lost for LOSS_TIME (3) s, then it returns healthy with a position shifted by SHIFT metres.
#     The vehicle is watched for 25 s and landed.
#   RETURN_CHECK=0: the return check of the bridge is off.
#   LOSS_TIME=<s>: loss duration (default 3), other than 3 adds kayip<s>_ to the run name.
#   MOVING_AT=<metres> (with SHIFT): the route is flown, the loss starts by itself at this distance without GNSS.
#   VELOCITY_ERROR=<m/s> (with SHIFT): after the return the odometry also drifts at this speed, adds hatali<m/s>_.
#   VELOCITY_FALLBACK=1 (with SHIFT): the bridge gives PX4 the velocity of the rejected odometry (EKF2_EV_CTRL 5),
#     adds hizli_.
#   FLOW=1: the vehicle also has a downward optical flow camera and range finder (x500_lidar_flow), adds akisli_.
#   CAMERA=1: the FLOW=1 vehicle plus a forward-looking depth camera (x500_lidar_camera), the RTAB-Map visual odometry
#     also runs (/camera_odom). Adds kamerali_.
#   WORLD=<name>: world under simulation/worlds (default cam_ormani), another world adds <name>_ to the run name.
#   DECISION=1 (with gnss_denied): the decision node also runs, logs go to decision_tests.
#   GROUND_CHECK, CLEARANCE: decision node parameters ground_check (default true, adds zeminli_) and clearance.
# The run names (rota_, gpssiz_, kayma_, hareketli_, zeminli_, akisli_, kamerali_, asili for hover) are kept from the
# recorded data, so that finished flights are recognised and skipped.
NO=$1; MODE=${2:-}; CUT=${3:-20}; EAST=40; ALTITUDE=8
CUT_ID=$CUT; [ "$CUT" = hover ] && CUT_ID=asili
TOOLS=~/GP/tools/measurement
B=~/PX4-Autopilot/build/px4_sitl_default
W=/tmp/gp_sitl; NAME=rota_$NO; Y=~/gp_runs/odom_$NAME; H=~/GP/lidar_odometry/logs/$NAME
[ "$MODE" = gnss_denied ] && { NAME=gpssiz_$NO; [ "$CUT" = 20 ] || NAME=gpssiz_${CUT_ID}_$NO; Y=~/gp_runs/$NAME; H=~/GP/gnss_denied_flight/logs/$NAME; }
if [ -n "$SHIFT" ]; then
  NAME=${MOVING_AT:+hareketli_}kayma_${SHIFT}_$NO
  [ -n "$MOVING_AT" ] && [ "$MOVING_AT" != 12 ] && NAME=hareketli${MOVING_AT}_kayma_${SHIFT}_$NO
  [ -n "$LOSS_TIME" ] && [ "$LOSS_TIME" != 3 ] && NAME=${NAME/kayma_/kayip${LOSS_TIME}_kayma_}
  Y=~/gp_runs/$NAME; P=protected; [ "$RETURN_CHECK" = 0 ] && P=unprotected; H=~/GP/bridge_tests/$P/$NAME
fi
[ -n "$VELOCITY_ERROR" ] && { NAME=${NAME/kayma_/hatali${VELOCITY_ERROR}_kayma_}; Y=~/gp_runs/$NAME; H=${H%/*}/$NAME; }
[ "$VELOCITY_FALLBACK" = 1 ] && { NAME=hizli_$NAME; Y=~/gp_runs/$NAME; H=${H%/*}/$NAME; }
[ "$DECISION" = 1 ] && { Y=~/gp_runs/decision_$NAME; H=~/GP/decision_tests/logs/$NAME; }
[ "$DECISION" = 1 ] && [ "${GROUND_CHECK:-true}" = true ] && { NAME=zeminli_$NAME; Y=~/gp_runs/decision_$NAME; H=~/GP/decision_tests/logs/$NAME; }
[ "$CAMERA" = 1 ] && FLOW=1
[ "$FLOW" = 1 ] && { NAME=akisli_$NAME; Y=${Y%/*}/akisli_${Y##*/}; H=${H%/*}/$NAME; }
[ "$CAMERA" = 1 ] && { NAME=kamerali_$NAME; Y=${Y%/*}/kamerali_${Y##*/}; H=${H%/*}/$NAME; }
[ -n "$WORLD" ] && [ "$WORLD" != cam_ormani ] && { NAME=${WORLD}_$NAME; Y=${Y%/*}/${WORLD}_${Y##*/}; H=${H%/*}/$NAME; }
source $TOOLS/env.sh
bash $TOOLS/stop.sh
rm -rf $W "$Y"; mkdir -p $W "$Y"; ln -s $B/gz_env.sh $W/gz_env.sh
log() { echo "[$(date +%T)] $*" | tee -a "$Y/run.log"; }
# If PX4 hangs (26.12: Gazebo lost the graphics device and crashed, the takeoff command waited an hour) the command
# is dropped after 20 s
px() { (cd $W && timeout 20 "$B/bin/px4-$1" "${@:2}" 2>/dev/null); }
field() { px listener "$1" -n 1 | awk -v a="$2" '$1 == a":" {print $2; exit}'; }
at_least() { awk -v a="${1:-0}" -v b="$2" 'BEGIN {exit !(a + 0 >= b)}'; }
landed() { case "$(field actuator_armed armed)" in False|0) return 0 ;; esac; return 1; }
height() { field vehicle_local_position_groundtruth z | tr -d -; }

export HEADLESS=1 PX4_GZ_NO_FOLLOW=1
MODEL=x500_lidar_3d; [ "$FLOW" = 1 ] && MODEL=x500_lidar_flow; [ "$CAMERA" = 1 ] && MODEL=x500_lidar_camera
export PX4_SYS_AUTOSTART=4001 PX4_SIM_MODEL=gz_$MODEL PX4_GZ_WORLD=${WORLD:-cam_ormani}
export PX4_PARAM_NAV_DLL_ACT=0 PX4_PARAM_MIS_TAKEOFF_ALT=$ALTITUDE PX4_PARAM_SDLOG_MODE=1
if [ "$MODE" = gnss_denied ]; then
  # EV_CTRL 1: only horizontal position from outside. 5 with VELOCITY_FALLBACK=1: horizontal position and velocity
  # (the velocity fallback of the bridge). DELAY_MAX: the odometry arrives ~0.2 s late, the default limit is 200 ms.
  # SYNCT 0: the PX4 clock already is the simulation clock, no conversion.
  export PX4_PARAM_EKF2_EV_CTRL=${EV_CTRL:-$([ "$VELOCITY_FALLBACK" = 1 ] && echo 5 || echo 1)} PX4_PARAM_EKF2_DELAY_MAX=${DELAY_MAX:-400} PX4_PARAM_UXRCE_DDS_SYNCT=0
  # Position of the flow camera and range finder on the body (x500_flow part, FRD). Without it tilting spoils the
  # velocity estimate (22.12)
  if [ "$FLOW" = 1 ]; then export PX4_PARAM_EKF2_OF_POS_X=0.03 PX4_PARAM_EKF2_OF_POS_Z=0.1 PX4_PARAM_EKF2_RNG_POS_Z=0.079; fi
fi
MicroXRCEAgent udp4 -p 8888 > "$Y/agent.log" 2>&1 &
(cd $W && exec "$B/bin/px4" -d "$B/etc" -w $W -s etc/init.d-posix/rcS) > "$Y/px4.log" 2>&1 &
log "$NAME: waiting for PX4"
for _ in $(seq 120); do grep -q "Ready for takeoff" "$Y/px4.log" && break; sleep 1; done

bash $TOOLS/odometry.sh "$Y" &
TOPICS=(/lidar_odom /lidar_odom_info_lite /ground_truth /clock)
# The compressed image is only recorded with IMAGES=1 (23.12: the same image was written hundreds of thousands of
# times, the bag grew to 118 GB)
if [ "$CAMERA" = 1 ]; then bash $TOOLS/camera_odometry.sh "$Y" & TOPICS+=(/camera_odom /camera_odom_info_lite); [ "$IMAGES" = 1 ] && TOPICS+=(/camera/image/compressed); fi
ARGS=()
if [ -n "$SHIFT" ]; then
  ros2 run odometry_corruptor corruptor --ros-args -p shift:=$SHIFT.0 -p loss_time:=${LOSS_TIME:-3}.0 -p corrupt_distance:=${MOVING_AT:-0}.0 -p velocity_error:=${VELOCITY_ERROR:-0.0} > "$Y/corruptor.log" 2>&1 &
  CHECK=true; [ "$RETURN_CHECK" = 0 ] && CHECK=false
  ARGS=(--ros-args -p return_check:=$CHECK -p velocity_fallback:=$([ "$VELOCITY_FALLBACK" = 1 ] && echo true || echo false) -r /lidar_odom:=/corrupted_odom -r /lidar_odom_info_lite:=/corrupted_odom_info)
fi
# CAMERA=1: while LiDAR is lost or rejected the bridge gives PX4 the camera position (only the LiDAR state goes to the
# decision node)
[ "$CAMERA" = 1 ] && { [ ${#ARGS[@]} -eq 0 ] && ARGS=(--ros-args); ARGS+=(-p camera_fallback:=true); }
[ "$MODE" = gnss_denied ] && ros2 run odometry_bridge bridge "${ARGS[@]}" > "$Y/odometry_bridge.log" 2>&1 &
[ "$DECISION" = 1 ] && ros2 run decision_node decision --ros-args -p map_file:=$Y/ground_map.csv -p ground_check:=${GROUND_CHECK:-true} ${CLEARANCE:+-p clearance:=$CLEARANCE} > "$Y/decision.log" 2>&1 &
sleep 8
FASTRTPS_DEFAULT_PROFILES_FILE=$TOOLS/fastdds.xml ros2 bag record --use-sim-time -o "$Y/bag" "${TOPICS[@]}" > "$Y/bag.log" 2>&1 &
BAG=$!
# The recording is stopped above 3 GB
( while kill -0 $BAG 2>/dev/null; do s=$(du -sm "$Y/bag" 2>/dev/null | cut -f1); if [ "${s:-0}" -gt 3000 ]; then log "RECORDING ABOVE 3 GB, stopped"; kill -INT $BAG; break; fi; sleep 5; done ) &
sleep 5
log "takeoff"
px commander takeoff >/dev/null
for _ in $(seq 60); do at_least "$(height)" 7.5 && break; sleep 1; done
pgrep -f "gz sim" >/dev/null || log "GAZEBO NOT RUNNING (crashed), flight invalid"
sleep 5
cut_gnss() { px param set SIM_GPS_USED 0 >/dev/null; log "GNSS CUT, east $(field vehicle_local_position_groundtruth y) m"; }
if [ "$MODE" = gnss_denied ] && [ "$CUT" = hover ]; then cut_gnss; sleep 15; fi
if [ -n "$SHIFT" ] && [ -z "$MOVING_AT" ]; then
  for _ in 1 2 3; do
    timeout 15 ros2 topic pub --once -w 1 /corrupt std_msgs/msg/Empty >/dev/null; sleep 1
    grep -q CORRUPTION "$Y/corruptor.log" && { log "odometry corrupted"; break; }
  done
  sleep 25
else
timeout 20 ros2 run flight_command go_to_target --ros-args -p east:=$EAST.0 -p altitude:=$ALTITUDE.0 -p speed:=4.0 2>&1 | tee -a "$Y/run.log"
if [ "$MODE" = gnss_denied ] && [ "$CUT" != hover ]; then
  for _ in $(seq 200); do at_least "$(field vehicle_local_position_groundtruth y)" $((CUT - 1)) && break; sleep 0.1; done
  cut_gnss
fi
# Times use the wall clock and get longer when the simulation is slow. If the decision node started a landing no
# return command is given (22.12: in a camera flight the return command went out before the landing was over, the
# vehicle took off again).
decision_landed() { [ "$DECISION" = 1 ] && grep -q "PX4 accepted: LAND" "$Y/decision.log"; }
for _ in $(seq 120); do at_least "$(field vehicle_local_position_groundtruth y)" 39 && break; landed && break; decision_landed && break; sleep 1; done
if decision_landed; then for _ in $(seq 180); do landed && break; sleep 1; done; fi
sleep 8
if landed; then log "PX4 landed by itself"; elif decision_landed; then log "decision node landed the vehicle, landing in progress"; else
log "point B: east $(field vehicle_local_position_groundtruth y), return"
# There is a tree under B, the vehicle returns to the free take-off point and lands
timeout 20 ros2 run flight_command go_to_target --ros-args -p east:=0.0 -p altitude:=$ALTITUDE.0 -p speed:=4.0 2>&1 | tee -a "$Y/run.log"
for _ in $(seq 60); do at_least "$(field vehicle_local_position_groundtruth y)" 0.5 || break; sleep 1; done
sleep 8
fi
fi
log "east $(field vehicle_local_position_groundtruth y), north $(field vehicle_local_position_groundtruth x), landing"
px commander land >/dev/null
for _ in $(seq 60); do case "$(field actuator_armed armed)" in False|0) break ;; esac; sleep 1; done
sleep 2
kill -TERM $BAG; for _ in $(seq 15); do kill -0 $BAG 2>/dev/null || break; sleep 1; done
px shutdown >/dev/null; sleep 3; bash $TOOLS/stop.sh
U=$(find $W -name '*.ulg' | sort | tail -1); [ -n "$U" ] && cp "$U" "$Y/flight.ulg"
python3 $TOOLS/odometry_measure.py "$Y" | tee -a "$Y/run.log"
[ "$CAMERA" = 1 ] && python3 $TOOLS/odometry_measure.py "$Y" camera | tee -a "$Y/run.log"
mkdir -p "$H"; cp -r "$Y"/. "$H"/
log "done"
