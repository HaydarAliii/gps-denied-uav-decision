#!/bin/bash
# Stage 5b new seeds (28.12, user approval): the MLP passed the false-continue limit on the test seeds (105-106), new
# routes were needed to measure how the monotonic model generalises.
# First the clean test (111-112): one early (10-70% of the route) and one late (75-95%) cut per world, 10 worlds = 20
# flights. Then training (107-110): one early and two late cuts per world, 20 worlds = 60 flights. Late cuts give
# "continue" examples (6% of the early cuts in the first series were continue). Test first, so it is complete if the
# series stops halfway.
# The cut moments come from a new seed text ('-yeni'), without repeats. Flights with a log are skipped.
# A flight counts as done if its log exists (flight.ulg, or ucus.ulg for flights recorded before 30.12.2026)
ran() { [ -f "$1/flight.ulg" ] || [ -f "$1/ucus.ulg" ]; }
cd ~/GP/tools
DENSITIES="tam:1.0 25:0.25 10:0.10 07:0.07 05:0.05"
cuts() {  # world name, early count, late count
  python3 -c "
import random
r = random.Random('$1-yeni'); k = []
for a, b, n in ((0.1, 0.7, $2), (0.75, 0.95, $3)):
    i = 0
    while i < n:
        o = round(r.uniform(a, b), 2)
        if o not in k: k.append(o); i += 1
print(*k)"
}
fly() {
  ran ~/GP/data_collection/logs/${1}_k${2}_1 && return
  for _ in 1 2 3; do bash ~/GP/tools/measurement/data_flight.sh $1 $2 1 && return; done  # if PX4 is not ready, retry after 150 s
}
for t in 111 112 107 108 109 110; do
  late=2; [ $t -ge 111 ] && late=1
  for s in $DENSITIES; do
    w=v_${s%%:*}_t$t
    [ -f ~/gp_worlds/worlds/$w.sdf ] || python3 strip_world.py $w ${s#*:} $t ~/gp_worlds | cut -c1-160
    for o in $(cuts $w 1 $late); do fly $w $o; done
  done
done
python3 ~/GP/tools/measurement/label.py ~/GP/data_collection/logs/v_* > ~/GP/data_collection/labels.jsonl
echo NEW_DONE
