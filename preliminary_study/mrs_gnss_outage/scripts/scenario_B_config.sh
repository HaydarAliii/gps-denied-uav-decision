#!/bin/bash
# Scenario B: changes the Point-LIO session settings so that it starts on GNSS and switches to Point-LIO.
# Usage: scenario_B_config.sh <session folder>   (called before mrs_start.sh starts the session)
cd "$1" || exit 1
python3 - <<'EOF'
import re
import yaml

path = "config/custom_config.yaml"
cfg = yaml.safe_load(open(path))
m = cfg["mrs_uav_managers"]

# take off on GNSS, switch to the next one in the list (point_lio) when GNSS becomes unhealthy
m["estimation_manager"]["state_estimators"] = ["gps_garmin", "point_lio"]
m["estimation_manager"]["initial_state_estimator"] = "gps_garmin"

# the stock setting replaces these lists with point_lio only, gps_garmin must stay too
m["constraint_manager"]["estimator_types"] = ["gps_garmin", "point_lio"]
m["gain_manager"]["estimator_types"] = ["gps_garmin", "point_lio"]
m["gain_manager"]["gains"] = ["supersoft", "soft"]

yaml.safe_dump(cfg, open(path, "w"), sort_keys=False)

# the octomap mapping window does not affect the GNSS loss behaviour, it only loads the CPU
s = open("session.yml").read()
s = re.sub(r"  - mapping:\n(?:      .*\n|        .*\n)*", "", s)
open("session.yml", "w").write(s)
EOF
