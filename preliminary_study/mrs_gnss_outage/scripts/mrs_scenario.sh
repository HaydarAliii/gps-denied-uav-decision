#!/bin/bash
# Flight from A to B, GNSS cut halfway, recording.
# Usage: mrs_scenario.sh <A|B> <run number> [gui]
#   A: MRS, estimators gps_baro + gps_garmin (stock one_drone_lidar setting)
#   B: MRS, gps_garmin + point_lio
source /opt/ros/jazzy/setup.bash
set -u
SCENARIO=$1
NO=$2
MODE=${3:-headless}

B_X=40; B_Y=0; ALTITUDE=8   # MRS world frame [m]
CUT_DISTANCE=20             # GNSS is cut this far from A [m]
TIME_LIMIT=90               # longest wait after the cut [s]

export RMW_IMPLEMENTATION=rmw_zenoh_cpp UAV_NAME=uav1
P=/opt/ros/jazzy/lib/px4
TOOLS=~/gps-denied-uav-decision/preliminary_study/mrs_gnss_outage/scripts
LOCAL=~/mrs/runs/${SCENARIO}_${NO}
TARGET=~/gps-denied-uav-decision/preliminary_study/mrs_gnss_outage/logs/${SCENARIO}_${NO}

log() { echo "[$(date +%T)] $*"; }

case $SCENARIO in
  A) bash $TOOLS/mrs_start.sh /opt/ros/jazzy/share/mrs_uav_gazebo_simulator/tmux/one_drone_lidar scenario_A "$MODE" ;;
  B) [ -d ~/mrs/scenario_B ] || cp -r /opt/ros/jazzy/share/mrs_point_lio_core/tmux/gazebo ~/mrs/scenario_B
     bash $TOOLS/scenario_B_config.sh ~/mrs/scenario_B
     bash $TOOLS/mrs_start.sh /opt/ros/jazzy/share/mrs_point_lio_core/tmux/gazebo scenario_B "$MODE" ;;
  *) echo "scenario must be A or B"; exit 1 ;;
esac

# Reads one field of one topic from the PX4 shell: px4_field <topic> <field>
px4_field() {
  (cd /tmp/sitl_uav_1 && $P/px4-listener --instance 1 "$1" -n 1 2>/dev/null) |
    awk -v a="$2" '$1 == a":" {print $2; exit}'
}
# Horizontal distance of the Gazebo ground truth from A (PX4 local frame, take-off point is the origin)
true_distance() {
  local x y
  x=$(px4_field vehicle_local_position_groundtruth x)
  y=$(px4_field vehicle_local_position_groundtruth y)
  [ -z "$x" ] && { echo -1; return; }
  awk -v x="$x" -v y="$y" 'BEGIN {printf "%.2f", sqrt(x*x + y*y)}'
}
go_to() {
  ros2 service call /uav1/control_manager/goto mrs_msgs/srv/Vec4 "{goal: [$1, $2, $3, 0.0]}" >/dev/null 2>&1
}

log "waiting for takeoff"
timeout 400 waitForTakeoff >/dev/null 2>&1 || { log "no takeoff"; exit 1; }
sleep 3

log "climbing to ${ALTITUDE} m at point A"
go_to 0.0 0.0 $ALTITUDE
sleep 15

mkdir -p "$LOCAL"
rm -rf "$LOCAL/bag"
ros2 bag record --use-sim-time -o "$LOCAL/bag" \
  /clock /uav1/estimation_manager/diagnostics /uav1/control_manager/diagnostics \
  /uav1/estimation_manager/odom_main /uav1/hw_api/gnss >/dev/null 2>&1 &
BAG=$!
sleep 3

log "flying to point B: ($B_X, $B_Y, $ALTITUDE)"
go_to $B_X $B_Y $ALTITUDE

START=$SECONDS
until awk -v d="$(true_distance)" -v s=$CUT_DISTANCE 'BEGIN {exit !(d >= s)}'; do
  [ $((SECONDS - START)) -gt 120 ] && { log "vehicle did not reach ${CUT_DISTANCE} m"; break; }
  sleep 0.2
done
(cd /tmp/sitl_uav_1 && $P/px4-param --instance 1 set SIM_GPS_USED 0 >/dev/null)
log "GNSS CUT, distance $(true_distance) m"

START=$SECONDS
RESULT="timeout"
while [ $((SECONDS - START)) -lt $TIME_LIMIT ]; do
  sleep 1
  if [ "$(px4_field actuator_armed armed)" = "False" ] || [ "$(px4_field actuator_armed armed)" = "0" ]; then
    RESULT="disarmed"; break
  fi
  d=$(true_distance)
  if awk -v d="$d" -v b=$B_X 'BEGIN {exit !(d > b - 1 && d < b + 1)}'; then
    RESULT="at_B"; sleep 5; break
  fi
done
log "result: $RESULT, last distance $(true_distance) m"

kill -INT $BAG; wait $BAG 2>/dev/null
for w in core gazebo px4_api; do
  tmux -L mrs capture-pane -J -p -S -30000 -t simulation:$w > "$LOCAL/$w.log" 2>/dev/null
done
ULOG=$(ls -t /tmp/sitl_uav_1/log/*/*.ulg | head -1)
cp "$ULOG" "$LOCAL/flight.ulg"
echo "$RESULT" > "$LOCAL/result.txt"

bash $TOOLS/mrs_stop.sh
mkdir -p "$TARGET"
cp -r "$LOCAL"/. "$TARGET"/
log "logs: $TARGET"
