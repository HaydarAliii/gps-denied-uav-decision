#!/bin/bash
# Stage 5b data collection (26.12.2026, user approval): 5 densities x 6 seeds x 3 cut moments = 90 flights and 10 repeats.
# The seed sets the route, the target and the tree layout of the world. The same seed gives the same route at each
# density (the tree sets are nested). Seeds 105 and 106 are kept for the test. The cut moment (10-70% of the route) is
# derived from the world name and the index, so it can be reproduced.
# Flights with a log are skipped, the script can be restarted if it stops halfway.
# A flight counts as done if its log exists (flight.ulg, or ucus.ulg for flights recorded before 30.12.2026)
ran() { [ -f "$1/flight.ulg" ] || [ -f "$1/ucus.ulg" ]; }
cd ~/GP/tools
DENSITIES="tam:1.0 25:0.25 10:0.10 07:0.07 05:0.05"
cut() { python3 -c "import random; r = random.Random('$1-$2'); print(round(r.uniform(0.1, 0.7), 2))"; }
fly() {  # world, ratio, number. If PX4 is not ready it is tried once more
  local d=$1 o=$2 n=$3
  ran ~/GP/data_collection/logs/${d}_k${o}_$n && return
  bash ~/GP/tools/measurement/data_flight.sh $d $o $n || bash ~/GP/tools/measurement/data_flight.sh $d $o $n
}
for t in 101 102 103 104 105 106; do
  for s in $DENSITIES; do
    w=v_${s%%:*}_t$t
    [ -f ~/gp_worlds/worlds/$w.sdf ] || python3 strip_world.py $w ${s#*:} $t ~/gp_worlds | cut -c1-160
    for i in 1 2 3; do fly $w $(cut $w $i) 1; done
  done
done
# Repeat flights: same world and cut moment, to see how much the sensor noise changes the label
for t in 101 103; do for s in $DENSITIES; do w=v_${s%%:*}_t$t; fly $w $(cut $w 1) 2; done; done
python3 ~/GP/tools/measurement/label.py ~/GP/data_collection/logs/v_* > ~/GP/data_collection/labels.jsonl
echo BATCH_DONE
