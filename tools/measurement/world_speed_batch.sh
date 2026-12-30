#!/bin/bash
# Pilot: first a known world (for comparison), then the strip worlds
bash ~/GP/tools/measurement/setup.sh > /dev/null 2>&1 || echo "SETUP ERROR"
for d in cam_ormani serit_pilot_05 serit_pilot_tam; do bash ~/GP/tools/measurement/world_speed.sh $d; done
echo SPEED_DONE
