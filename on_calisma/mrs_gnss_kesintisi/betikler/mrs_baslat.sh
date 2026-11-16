#!/bin/bash
# MRS tmux oturumunu ~/mrs/<ad> altına kopyalayıp başlatır.
# Kullanım: mrs_baslat.sh <kaynak oturum klasörü> <ad> [gui|headless]
#   ör. mrs_baslat.sh /opt/ros/jazzy/share/mrs_uav_gazebo_simulator/tmux/one_drone_lidar lidar headless
set -e
KAYNAK=$1
AD=$2
MOD=${3:-headless}
HEDEF=~/mrs/$AD

~/gps-denied-uav-decision/on_calisma/mrs_gnss_kesintisi/betikler/mrs_durdur.sh || true
# PX4 önceki oturumda değişen parametreleri (ör. SIM_GPS_USED) buradan geri yüklüyor. Her deneme varsayılanlarla başlasın.
rm -f /tmp/sitl_uav_*/parameters*.bson

if [ ! -d "$HEDEF" ]; then
  mkdir -p ~/mrs
  cp -r "$KAYNAK" "$HEDEF"
fi
cd "$HEDEF"

python3 - "$MOD" <<'EOF'
import re, sys
mod = sys.argv[1]
s = open("session.yml").read()
# i3 pencere yöneticisi bu ortamda yok
s = re.sub(r"  - layout:\n(?:      .*\n|        .*\n)*", "", s)
s = re.sub(r"gz_headless:=\w+", "gz_headless:=" + ("false" if mod == "gui" else "true"), s)
if mod != "gui":
    s = re.sub(r"  - rviz:\n(?:      .*\n|        .*\n)*", "", s)
# Hazır oturumda çekirdek hemen başlıyor. Gazebo dünyayı yavaş yüklerse araç geç yerleşiyor,
# çekirdek ~30 s içinde fcu->garmin dönüşümünü bulamayınca kapanıyor. Önce PX4 bağlantısını bekle.
s = re.sub(r"- (?:waitForHwApi; )?ros2 launch mrs_uav_core core\.launch\.py",
           "- waitForHwApi; ros2 launch mrs_uav_core core.launch.py", s)
open("session.yml", "w").write(s)
EOF

source /opt/ros/jazzy/setup.bash
export TMUX_SESSION_NAME=simulation TMUX_SOCKET_NAME=mrs
tmuxinator start -p ./session.yml >/dev/null
tmux -L mrs ls
