#!/bin/bash
# Stage 5b pilot (26.12.2026): full and 5% density, 1000 and 300 m, GNSS cut at different moments. Flights with a log
# are skipped.
# A flight counts as done if its log exists (flight.ulg, or ucus.ulg for flights recorded before 30.12.2026)
ran() { [ -f "$1/flight.ulg" ] || [ -f "$1/ucus.ulg" ]; }
cd ~/GP/tools
[ -f ~/gp_worlds/worlds/serit_kisa_tam.sdf ] || python3 strip_world.py serit_kisa_tam 1.0 2 ~/gp_worlds 300
[ -f ~/gp_worlds/worlds/serit_kisa_05.sdf ] || python3 strip_world.py serit_kisa_05 0.05 2 ~/gp_worlds 300
for u in "serit_pilot_tam 0.3" "serit_pilot_tam 0.7" "serit_pilot_05 0.3" "serit_pilot_05 0.7" "serit_kisa_tam 0.3" "serit_kisa_05 0.3"; do
  set -- $u
  ran ~/GP/data_collection/logs/${1}_k${2}_1 && continue
  bash ~/GP/tools/measurement/data_flight.sh $1 $2 1
done
python3 ~/GP/tools/measurement/label.py ~/GP/data_collection/logs/serit_*_k0.[37]_1
echo PILOT_DONE
