#!/bin/bash
# Stage 5b test extra flights (28.12, user approval): on the test seeds (105-106) GNSS had only been cut at 10-70% of
# the route, none of the 30 flights was continue. Same setup as the training extra series: GNSS is cut at 75-95% of
# the route, one cut moment per world, 2 seeds x 5 densities = 10 flights.
# A flight counts as done if its log exists (flight.ulg, or ucus.ulg for flights recorded before 30.12.2026)
ran() { [ -f "$1/flight.ulg" ] || [ -f "$1/ucus.ulg" ]; }
cd ~/GP/tools
DENSITIES="tam 25 10 07 05"
cut() { python3 -c "import random; print(round(random.Random('$1-test').uniform(0.75, 0.95), 2))"; }
fly() {
  ran ~/GP/data_collection/logs/${1}_k${2}_1 && return
  for _ in 1 2 3; do bash ~/GP/tools/measurement/data_flight.sh $1 $2 1 && return; done  # if PX4 is not ready, retry after 150 s
}
for t in 105 106; do
  for s in $DENSITIES; do
    w=v_${s}_t$t
    fly $w $(cut $w)
  done
done
python3 ~/GP/tools/measurement/label.py ~/GP/data_collection/logs/v_* > ~/GP/data_collection/labels.jsonl
echo TEST_EXTRA_DONE
