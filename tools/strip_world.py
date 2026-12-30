"""Generates a long-route strip forest for the Edge AI data collection (stage 5b, 26.12.2026).

Usage: python3 strip_world.py <name> <density> <seed> <output folder> [distance, m]
  name: name of the world to generate
  density: share of the cam_ormani density (1 full forest, 0.05 keeps 5% of the trees)
  seed: sets the target, the waypoint and the trees. The same seed and density give the same world.
  output: writes <output>/worlds/<name>.sdf and .json, <output>/models/<name>_trees/.
  distance: target distance given by hand (for the pilot), otherwise 300-1000 m from the seed.
Runs in WSL: the tree mesh is read from the Pine Tree model in the Gazebo Fuel cache.

The route is two straight legs from the start (0, 0) to a waypoint and on to the target. Trees are planted on both
sides of the route in a STRIP m wide band, with the cam_ormani density (500 trees / 84 x 84 m, uniform random).
There are no trees around the start and the target. The area around the target is the landing area.

The trees are merged into one mesh per TILE m square. Gazebo keeps a separate visual and collision copy of every
model, ~3 MB per tree: in the 1000 m strip (6834 trees) the 10 GB memory of WSL filled up (26.12.2026,
Sorunlar_Gunlugu.md). In the merged mesh each tree keeps its shape, texture and collision mesh, only the object count
drops.
The run names and world names keep their original tokens (v_tam_t101, serit_pilot_05) because the recorded data use
them.
"""
import json
import math
import os
import random
import re
import sys
from pathlib import Path

SOURCE_WORLD = Path(__file__).resolve().parent.parent / 'gps-denied-uav-decision/simulation/worlds/cam_ormani.sdf'
TREE_DAE = Path.home() / '.gz/fuel/fuel.gazebosim.org/openrobotics/models/pine tree/6/meshes/pine_tree.dae'
FUEL = 'https://fuel.gazebosim.org/1.0/openrobotics/models/pine tree/6/files'
DENSITY = 500 / (83.75 * 83.43)  # tree count / area in cam_ormani, trees/m²
STRIP = 40.0                     # on each side of the route, m
TILE = float(os.environ.get('TILE', 100.0))  # merge square, m
START_CLEARANCE = 3.0            # in cam_ormani the nearest tree to the start is 3.0 m away
TARGET_CLEARANCE = 6.0           # landing area (3 m radius) and the reach of the branches (~3 m)
SCALE = 0.0254                   # scale of the pine_tree.dae nodes (inch)


def distance_to_segment(p, a, b) -> float:
    ax, ay = b[0] - a[0], b[1] - a[1]
    t = max(0.0, min(1.0, ((p[0] - a[0]) * ax + (p[1] - a[1]) * ay) / (ax * ax + ay * ay)))
    return math.hypot(p[0] - a[0] - t * ax, p[1] - a[1] - t * ay)


def choose_route(rng: random.Random, distance: float):
    """Waypoint and target as east-north (Gazebo x-y)."""
    heading = rng.uniform(0, 2 * math.pi)
    target = (distance * math.cos(heading), distance * math.sin(heading))
    share = rng.uniform(0.3, 0.7)          # where along the path the waypoint is
    side = rng.uniform(0.1, 0.3) * distance * rng.choice((-1, 1))
    wp = (target[0] * share - math.sin(heading) * side, target[1] * share + math.cos(heading) * side)
    return wp, target


def tree_mesh():
    """The two parts of pine_tree.dae (Branch, Bark): positions, normals, texture coordinates, triangle indices."""
    s = TREE_DAE.read_text(encoding='utf-8')
    parts = {}
    for gid, node in (('Cylinder002-mesh', 'Branch'), ('Cylinder002_001-mesh', 'Bark')):
        g = s[s.index(f'<geometry id="{gid}"'):]
        g = g[:g.index('</geometry>')]
        array = lambda name: list(map(float, re.search(rf'id="{gid}-{name}-array"[^>]*>([^<]*)<', g).group(1).split()))
        material = re.search(r'<triangles material="([^"]*)"', g).group(1)
        p = list(map(int, re.search(r'<p>([^<]*)</p>', g).group(1).split()))
        parts[node] = dict(position=array('positions'), normal=array('normals'), uv=array('map-0'), p=p,
                           material=material)
    return s, parts


def tile_dae(template: str, parts: dict, trees) -> str:
    """Merges the trees of one tile into a single COLLADA file. The node names (Branch, Bark) stay the same."""
    geo = []
    for node, gid in (('Branch', 'B'), ('Bark', 'K')):
        a = parts[node]
        nk, nn, nd = len(a['position']) // 3, len(a['normal']) // 3, len(a['uv']) // 2
        position, normal, index = [], [], []
        for j, ((x, y), angle) in enumerate(trees):
            c, s_ = math.cos(angle), math.sin(angle)
            for i in range(nk):
                px, py, pz = (SCALE * v for v in a['position'][3 * i:3 * i + 3])
                position.append(f'{c * px - s_ * py + x:.3f} {s_ * px + c * py + y:.3f} {pz:.3f}')
            for i in range(nn):
                qx, qy, qz = a['normal'][3 * i:3 * i + 3]
                normal.append(f'{c * qx - s_ * qy:.3f} {s_ * qx + c * qy:.3f} {qz:.3f}')
            p = a['p']
            index.append(' '.join(str(p[k] + (j * nk, j * nn, j * nd)[k % 3]) for k in range(len(p))))
        uv = ' '.join(f'{v:.4f}' for v in a['uv']) + ' '
        uvs = (uv * len(trees)).strip()
        n = len(trees)
        geo.append(f'''    <geometry id="{gid}-mesh" name="{node}">
      <mesh>
        <source id="{gid}-position"><float_array id="{gid}-position-array" count="{3 * nk * n}">{' '.join(position)}</float_array>
          <technique_common><accessor source="#{gid}-position-array" count="{nk * n}" stride="3"><param name="X" type="float"/><param name="Y" type="float"/><param name="Z" type="float"/></accessor></technique_common></source>
        <source id="{gid}-normal"><float_array id="{gid}-normal-array" count="{3 * nn * n}">{' '.join(normal)}</float_array>
          <technique_common><accessor source="#{gid}-normal-array" count="{nn * n}" stride="3"><param name="X" type="float"/><param name="Y" type="float"/><param name="Z" type="float"/></accessor></technique_common></source>
        <source id="{gid}-uv"><float_array id="{gid}-uv-array" count="{2 * nd * n}">{uvs}</float_array>
          <technique_common><accessor source="#{gid}-uv-array" count="{nd * n}" stride="2"><param name="S" type="float"/><param name="T" type="float"/></accessor></technique_common></source>
        <vertices id="{gid}-vertex"><input semantic="POSITION" source="#{gid}-position"/></vertices>
        <triangles material="{a['material']}" count="{len(a['p']) // 9 * n}">
          <input semantic="VERTEX" source="#{gid}-vertex" offset="0"/>
          <input semantic="NORMAL" source="#{gid}-normal" offset="1"/>
          <input semantic="TEXCOORD" source="#{gid}-uv" offset="2" set="0"/>
          <p>{' '.join(index)}</p>
        </triangles>
      </mesh>
    </geometry>
''')
    head = template[:template.index('<library_lights>')]
    effects = template[template.index('<library_effects>'):template.index('<library_geometries>')]
    scene = ''.join(f'''      <node id="{d}" name="{d}" type="NODE">
        <matrix sid="transform">1 0 0 0 0 1 0 0 0 0 1 0 0 0 0 1</matrix>
        <instance_geometry url="#{g}-mesh" name="{d}"><bind_material><technique_common>
          <instance_material symbol="{parts[d]['material']}" target="#{parts[d]['material']}"/>
        </technique_common></bind_material></instance_geometry>
      </node>
''' for d, g in (('Branch', 'B'), ('Bark', 'K')))
    return (head + effects + '<library_geometries>\n' + ''.join(geo) + '  </library_geometries>\n'
            + '  <library_visual_scenes>\n    <visual_scene id="Scene" name="Scene">\n' + scene
            + '    </visual_scene>\n  </library_visual_scenes>\n  <scene><instance_visual_scene url="#Scene"/></scene>\n</COLLADA>\n')


def material(branch: bool) -> str:
    texture = 'branch_2_diffuse.png' if branch else 'bark_diffuse.png'
    return (f'<material>{"<double_sided>true</double_sided>" if branch else ""}<diffuse>1.0 1.0 1.0</diffuse>'
            f'<script><uri>{FUEL}/materials/scripts/</uri><uri>{FUEL}/materials/textures/</uri>'
            f'<name>PineTree/{"Branch" if branch else "Bark"}</name></script>'
            f'<pbr><metal><albedo_map>{FUEL}/materials/textures/{texture}</albedo_map></metal></pbr></material>')


def main() -> None:
    name, density, seed, out = sys.argv[1], float(sys.argv[2]), int(sys.argv[3]), Path(sys.argv[4]).expanduser()
    rng = random.Random(seed)
    distance = float(sys.argv[5]) if len(sys.argv) > 5 else rng.uniform(300, 1000)
    wp, target = choose_route(rng, distance)
    route = [(0.0, 0.0), wp, target]

    # Trees are planted uniformly in the box around the route, the ones outside the strip are dropped
    xs, ys = [p[0] for p in route], [p[1] for p in route]
    x0, x1, y0, y1 = min(xs) - STRIP, max(xs) + STRIP, min(ys) - STRIP, max(ys) + STRIP
    tree_rng = random.Random(seed * 1000 + 7)  # same tree positions at every density, the density only selects
    tiles = {}
    count = 0
    for _ in range(round(DENSITY * (x1 - x0) * (y1 - y0))):
        p = (tree_rng.uniform(x0, x1), tree_rng.uniform(y0, y1))
        angle = tree_rng.uniform(-math.pi, math.pi)
        keep = tree_rng.random() < density
        if not keep or min(distance_to_segment(p, route[i], route[i + 1]) for i in range(2)) > STRIP:
            continue
        if math.hypot(*p) < START_CLEARANCE or math.dist(p, target) < TARGET_CLEARANCE:
            continue
        tiles.setdefault((math.floor(p[0] / TILE), math.floor(p[1] / TILE)), []).append((p, angle))
        count += 1

    model = f'{name}_trees'
    md = out / 'models' / model
    (md / 'meshes').mkdir(parents=True, exist_ok=True)
    for old in (md / 'meshes').glob('*.dae'):
        old.unlink()
    template, parts = tree_mesh()
    visuals = []
    for i, (_, trees) in enumerate(sorted(tiles.items())):
        (md / 'meshes' / f'tile{i}.dae').write_text(tile_dae(template, parts, trees), encoding='utf-8', newline='\n')
        uri = f'model://{model}/meshes/tile{i}.dae'
        collision = f'      <collision name="c{i}"><geometry><mesh><uri>{uri}</uri></mesh></geometry></collision>\n'
        visuals.append(
            (collision if os.environ.get('COLLISION', '1') == '1' else '') +
            f'      <visual name="branch{i}"><geometry><mesh><uri>{uri}</uri><submesh><name>Branch</name></submesh></mesh></geometry>{material(True)}</visual>\n'
            f'      <visual name="bark{i}"><geometry><mesh><uri>{uri}</uri><submesh><name>Bark</name></submesh></mesh></geometry>{material(False)}</visual>\n')
    (md / 'model.sdf').write_text(
        f'<?xml version="1.0"?>\n<sdf version="1.7">\n  <model name="{model}">\n    <static>true</static>\n'
        f'    <link name="link">\n{"".join(visuals)}    </link>\n  </model>\n</sdf>\n', encoding='utf-8', newline='\n')
    (md / 'model.config').write_text(
        f'<?xml version="1.0"?>\n<model><name>{model}</name><version>1.0</version><sdf version="1.7">model.sdf</sdf>'
        f'<description>generated by strip_world.py: {count} pines, {len(tiles)} tiles</description></model>\n',
        encoding='utf-8', newline='\n')

    source = SOURCE_WORLD.read_text(encoding='utf-8')
    head = source[:source.index('    <!-- Trees {-->')]
    tail = source[source.index('    <!-- Static ground plane {-->'):]
    tail = re.sub(r'<!-- Plain green plane until 22\.12\.2026.*?-->', '<!-- 3 x 3 km patterned ground for long routes -->',
                  tail, flags=re.S)
    tail = tail.replace('model://forest_ground', 'model://wide_ground')
    route_text = [tuple(round(c, 1) for c in p) for p in route]
    world = (head.replace('<world name="cam_ormani">', f'<world name="{name}">', 1)
             + f'    <!-- Trees: strip_world.py, density {density}, seed {seed}, route {route_text} -->\n'
             + f'    <include>\n      <uri>model://{model}</uri>\n      <name>trees</name>\n    </include>\n\n' + tail)
    (out / 'worlds').mkdir(parents=True, exist_ok=True)
    (out / 'worlds' / f'{name}.sdf').write_text(world, encoding='utf-8', newline='\n')
    info = {'name': name, 'density': density, 'seed': seed, 'distance_m': round(distance, 1),
            'wp_east': round(wp[0], 2), 'wp_north': round(wp[1], 2),
            'target_east': round(target[0], 2), 'target_north': round(target[1], 2),
            'path_m': round(math.dist(route[0], wp) + math.dist(wp, target), 1), 'tree_count': count,
            'tile_count': len(tiles),
            'trees': [[round(p[0], 3), round(p[1], 3)] for k in sorted(tiles) for p, _ in tiles[k]]}
    (out / 'worlds' / f'{name}.json').write_text(json.dumps(info), encoding='utf-8', newline='\n')
    print(json.dumps({k: v for k, v in info.items() if k != 'trees'}))


if __name__ == '__main__':
    main()
