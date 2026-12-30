#!/bin/bash
# Memory of a strip world without collision shapes, with merged meshes and the pilot world (26.12)
cd ~/GP/tools
COLLISION=0 python3 strip_world.py serit_carpismasiz_250 1.0 1 ~/gp_worlds 250 > /dev/null
WAIT=150 bash ~/GP/tools/measurement/gz_memory.sh ~/gp_worlds/worlds/serit_carpismasiz_250.sdf ~/gp_worlds/worlds/serit_bellek_250.sdf ~/gp_worlds/worlds/serit_pilot_tam.sdf
