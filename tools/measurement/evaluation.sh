#!/bin/bash
# Stage 6 comparison (29.12.2026, 2209-A design): each scenario is flown with the three decision methods in a row
# (conservative, rule = wide limits, edge_ai). Scenario: world, route and GNSS cut moment.
#   111-112: clean test seeds the model never saw. Their forced-continue runs are under data_collection/logs.
#   113: new seed. First a forced-continue run (to tell necessary from unnecessary landings), logs under
#   evaluation/logs/forced, kept apart from the training data.
# One early (10-70% of the route) and one late (75-95%) cut per world, same rule and seed text as data_new.sh.
# Flights with a log are skipped, the series can be restarted.
# A flight counts as done if its log exists (flight.ulg, or ucus.ulg for flights recorded before 30.12.2026)
ran() { [ -f "$1/flight.ulg" ] || [ -f "$1/ucus.ulg" ]; }
cd ~/GP/tools
D=~/GP/evaluation
DENSITIES="tam:1.0 25:0.25 10:0.10 07:0.07 05:0.05"  # world name token : tree share
cuts() {  # the seed text '<world>-yeni' is kept so the cut moments match the recorded flights
  python3 -c "
import random
r = random.Random('$1-yeni'); k = []
for a, b, n in ((0.1, 0.7, 1), (0.75, 0.95, 1)):
    i = 0
    while i < n:
        o = round(r.uniform(a, b), 2)
        if o not in k: k.append(o); i += 1
print(*k)"
}
fly() {  # method world ratio
  local k=$D/logs/$1/${2}_k${3}_1
  ran $k && return
  for _ in 1 2 3; do
    if [ "$1" = forced ]; then LOG_DIR=$D/logs/forced bash measurement/data_flight.sh $2 $3 1 && return
    else METHOD=$1 bash measurement/data_flight.sh $2 $3 1 && return; fi
  done
}
for t in 111 112 113; do  # 29.12: seed 114 dropped by user decision, 30 scenarios, 100 flights
  for s in $DENSITIES; do
    w=v_${s%%:*}_t$t
    [ -f ~/gp_worlds/worlds/$w.sdf ] || python3 strip_world.py $w ${s#*:} $t ~/gp_worlds | cut -c1-160
    for o in $(cuts $w); do
      [ $t -ge 113 ] && fly forced $w $o
      for m in conservative rule edge_ai; do fly $m $w $o; done
    done
  done
done
for m in conservative rule edge_ai forced; do
  ls -d $D/logs/$m/v_* >/dev/null 2>&1 && python3 measurement/label.py $D/logs/$m/v_* > $D/labels_$m.jsonl
done
echo EVALUATION_DONE
