#!/bin/bash
# Stage 5b extra flights (27.12, user approval): the first series gave only 6 continue in 98 flights.
# Training seeds only (101-104), GNSS is cut at 75-95% of the route, the GNSS-free path is shorter.
# Two cut moments per world for seeds 101 and 102, one for 103 and 104: 20 + 10 = 30 flights.
# The same ratio cannot come up twice in a world (two flights of the first series were skipped because of this).
# A flight counts as done if its log exists (flight.ulg, or ucus.ulg for flights recorded before 30.12.2026)
ran() { [ -f "$1/flight.ulg" ] || [ -f "$1/ucus.ulg" ]; }
cd ~/GP/tools
DENSITIES="tam 25 10 07 05"
cuts() {  # world name, count. The seed text '<world>-son' is kept so the cut moments match the recorded flights
  python3 -c "
import random
r = random.Random('$1-son'); k = []
while len(k) < $2:
    o = round(r.uniform(0.75, 0.95), 2)
    if o not in k: k.append(o)
print(*k)"
}
fly() {
  ran ~/GP/data_collection/logs/${1}_k${2}_1 && return
  for _ in 1 2 3; do bash ~/GP/tools/measurement/data_flight.sh $1 $2 1 && return; done  # if PX4 is not ready, retry after 150 s
}
for t in 101 102 103 104; do
  n=1; [ $t -le 102 ] && n=2
  for s in $DENSITIES; do
    w=v_${s}_t$t
    for o in $(cuts $w $n); do fly $w $o; done
  done
done
python3 ~/GP/tools/measurement/label.py ~/GP/data_collection/logs/v_* > ~/GP/data_collection/labels.jsonl
echo EXTRA_DONE
