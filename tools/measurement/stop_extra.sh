#!/bin/bash
# Stops the extra series once the flight in the air is over (27.12, user request).
L=~/GP/data_collection/extra.log
n=$(grep -c '\] done' $L)
for _ in $(seq 900); do [ $(grep -c '\] done' $L) -gt $n ] && break; sleep 1; done
pkill -f 'measurement/data_extra.sh'; sleep 1; pkill -f 'measurement/data_flight.sh'
bash ~/GP/tools/measurement/stop.sh >/dev/null 2>&1
tail -3 $L | cut -c1-110
