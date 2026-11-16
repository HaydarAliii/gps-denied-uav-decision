#!/bin/bash
# B senaryosu: Point-LIO oturumunun ayarını GPS ile başlayıp Point-LIO'ya geçecek şekilde değiştirir.
# Kullanım: senaryo_B_ayar.sh <oturum klasörü>   (mrs_baslat.sh oturumu başlatmadan önce çağrılır)
cd "$1" || exit 1
python3 - <<'EOF'
import re
import yaml

yol = "config/custom_config.yaml"
cfg = yaml.safe_load(open(yol))
m = cfg["mrs_uav_managers"]

# GPS ile kalk, GPS sağlıksız olunca listede sıradaki point_lio'ya geç
m["estimation_manager"]["state_estimators"] = ["gps_garmin", "point_lio"]
m["estimation_manager"]["initial_state_estimator"] = "gps_garmin"

# hazır ayar bu listeleri yalnız point_lio ile değiştiriyor, gps_garmin de kalmalı
m["constraint_manager"]["estimator_types"] = ["gps_garmin", "point_lio"]
m["gain_manager"]["estimator_types"] = ["gps_garmin", "point_lio"]
m["gain_manager"]["gains"] = ["supersoft", "soft"]

yaml.safe_dump(cfg, open(yol, "w"), sort_keys=False)

# octomap haritalama penceresi GPS kaybı davranışını etkilemiyor, yalnız işlemciyi yoruyor
s = open("session.yml").read()
s = re.sub(r"  - mapping:\n(?:      .*\n|        .*\n)*", "", s)
open("session.yml", "w").write(s)
EOF
