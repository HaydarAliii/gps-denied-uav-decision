#!/bin/bash
# A'dan B'ye uçuş, yolun yarısında GPS kesintisi, kayıt.
# Kullanım: mrs_senaryo.sh <A|B> <deneme_no> [gui]
#   A: MRS, tahminciler gps_baro + gps_garmin (hazır one_drone_lidar ayarı)
#   B: MRS, gps_garmin + point_lio
source /opt/ros/jazzy/setup.bash
set -u
SEN=$1
NO=$2
MOD=${3:-headless}

B_X=40; B_Y=0; IRTIFA=8   # MRS dünya çerçevesi [m]
KESME_MESAFE=20           # A'dan bu kadar uzaklaşınca GPS kesilir [m]
SURE_SINIRI=90            # kesintiden sonra en fazla bekleme [s]

export RMW_IMPLEMENTATION=rmw_zenoh_cpp UAV_NAME=uav1
P=/opt/ros/jazzy/lib/px4
ARAC=~/gps-denied-uav-decision/on_calisma/mrs_gnss_kesintisi/betikler
YEREL=~/mrs/kayit/${SEN}_${NO}
HEDEF=~/gps-denied-uav-decision/on_calisma/mrs_gnss_kesintisi/kayitlar/${SEN}_${NO}

log() { echo "[$(date +%T)] $*"; }

case $SEN in
  A) bash $ARAC/mrs_baslat.sh /opt/ros/jazzy/share/mrs_uav_gazebo_simulator/tmux/one_drone_lidar senaryo_A "$MOD" ;;
  B) [ -d ~/mrs/senaryo_B ] || cp -r /opt/ros/jazzy/share/mrs_point_lio_core/tmux/gazebo ~/mrs/senaryo_B
     bash $ARAC/senaryo_B_ayar.sh ~/mrs/senaryo_B
     bash $ARAC/mrs_baslat.sh /opt/ros/jazzy/share/mrs_point_lio_core/tmux/gazebo senaryo_B "$MOD" ;;
  *) echo "senaryo A ya da B olmali"; exit 1 ;;
esac

# PX4 kabuğundan tek bir konunun alanını okur: px4_alan <konu> <alan>
px4_alan() {
  (cd /tmp/sitl_uav_1 && $P/px4-listener --instance 1 "$1" -n 1 2>/dev/null) |
    awk -v a="$2" '$1 == a":" {print $2; exit}'
}
# Gazebo'daki gerçek konumun A'ya yatay uzaklığı (PX4 yerel çerçevesi, kalkış noktası orijin)
gercek_uzaklik() {
  local x y
  x=$(px4_alan vehicle_local_position_groundtruth x)
  y=$(px4_alan vehicle_local_position_groundtruth y)
  [ -z "$x" ] && { echo -1; return; }
  awk -v x="$x" -v y="$y" 'BEGIN {printf "%.2f", sqrt(x*x + y*y)}'
}
hedef_ver() {
  ros2 service call /uav1/control_manager/goto mrs_msgs/srv/Vec4 "{goal: [$1, $2, $3, 0.0]}" >/dev/null 2>&1
}

log "kalkis bekleniyor"
timeout 400 waitForTakeoff >/dev/null 2>&1 || { log "kalkis olmadi"; exit 1; }
sleep 3

log "A noktasinda ${IRTIFA} m'ye cikiliyor"
hedef_ver 0.0 0.0 $IRTIFA
sleep 15

mkdir -p "$YEREL"
rm -rf "$YEREL/bag"
ros2 bag record --use-sim-time -o "$YEREL/bag" \
  /clock /uav1/estimation_manager/diagnostics /uav1/control_manager/diagnostics \
  /uav1/estimation_manager/odom_main /uav1/hw_api/gnss >/dev/null 2>&1 &
BAG=$!
sleep 3

log "B noktasina gidiliyor: ($B_X, $B_Y, $IRTIFA)"
hedef_ver $B_X $B_Y $IRTIFA

BAS=$SECONDS
until awk -v d="$(gercek_uzaklik)" -v s=$KESME_MESAFE 'BEGIN {exit !(d >= s)}'; do
  [ $((SECONDS - BAS)) -gt 120 ] && { log "arac ${KESME_MESAFE} m'ye ulasmadi"; break; }
  sleep 0.2
done
(cd /tmp/sitl_uav_1 && $P/px4-param --instance 1 set SIM_GPS_USED 0 >/dev/null)
log "GPS KESILDI, uzaklik $(gercek_uzaklik) m"

BAS=$SECONDS
SONUC="sure_doldu"
while [ $((SECONDS - BAS)) -lt $SURE_SINIRI ]; do
  sleep 1
  if [ "$(px4_alan actuator_armed armed)" = "False" ] || [ "$(px4_alan actuator_armed armed)" = "0" ]; then
    SONUC="motorlar_kapandi"; break
  fi
  d=$(gercek_uzaklik)
  if awk -v d="$d" -v b=$B_X 'BEGIN {exit !(d > b - 1 && d < b + 1)}'; then
    SONUC="B_noktasinda"; sleep 5; break
  fi
done
log "sonuc: $SONUC, son uzaklik $(gercek_uzaklik) m"

kill -INT $BAG; wait $BAG 2>/dev/null
for w in core gazebo px4_api; do
  tmux -L mrs capture-pane -J -p -S -30000 -t simulation:$w > "$YEREL/$w.log" 2>/dev/null
done
ULOG=$(ls -t /tmp/sitl_uav_1/log/*/*.ulg | head -1)
cp "$ULOG" "$YEREL/ucus.ulg"
echo "$SONUC" > "$YEREL/sonuc.txt"

bash $ARAC/mrs_durdur.sh
mkdir -p "$HEDEF"
cp -r "$YEREL"/. "$HEDEF"/
log "kayit: $HEDEF"
