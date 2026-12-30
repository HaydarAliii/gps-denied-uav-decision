"""Generates an open field or sparse forest world by removing trees from the cam_ormani world.

Usage: python tools/open_field_world.py <name> <minimum distance to the route, m> [share] [seed]
  name: name of the world to generate (file simulation/worlds/<name>.sdf)
  distance: trees closer than this to the route (east 0-40 m, north 0) are removed. 'all' removes every tree, 0
    removes none by distance. ('hepsi' is accepted as before 30.12.2026.)
  share: of the remaining trees this share is kept at random (0-1, default 1). For the sparse forest (26.12).
  seed: seed of the random choice (default 1), the same seed gives the same world.
The ground (forest_ground, patterned), the light and the geographic origin stay the same.
"""
import random
import re
import sys
from pathlib import Path

WORLDS = Path(__file__).resolve().parent.parent / 'gps-denied-uav-decision/simulation/worlds'


def distance_to_route(east: float, north: float) -> float:
    return ((min(max(east, 0.0), 40.0) - east) ** 2 + north ** 2) ** 0.5


def main() -> None:
    name, limit = sys.argv[1], sys.argv[2]
    remove_all = limit in ('all', 'hepsi')
    share = float(sys.argv[3]) if len(sys.argv) > 3 else 1.0
    rng = random.Random(int(sys.argv[4]) if len(sys.argv) > 4 else 1)
    source = (WORLDS / 'cam_ormani.sdf').read_text(encoding='utf-8')
    blocks = re.findall(r'\n *<include>.*?</include>\n', source, flags=re.S)
    kept = 0
    out = source
    for b in blocks:
        if 'Pine Tree' not in b:
            continue
        east, north = map(float, re.search(r'<pose>([^<]*)</pose>', b).group(1).split()[:2])
        keep = rng.random() < share  # drawn for every tree, so with the same seed the choice does not depend on the distance limit
        if remove_all or distance_to_route(east, north) < float(limit) or not keep:
            out = out.replace(b, '\n', 1)
        else:
            kept += 1
    out = out.replace('<world name="cam_ormani">', f'<world name="{name}">', 1)
    out = out.replace('<!-- Trees {-->', f'<!-- Trees: from cam_ormani, those closer than {limit} m to the route were removed, a share of {share} of the rest was kept {{-->', 1)
    (WORLDS / f'{name}.sdf').write_text(out, encoding='utf-8', newline='\n')
    print(f'{name}.sdf: {kept} trees left')


if __name__ == '__main__':
    main()
