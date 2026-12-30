"""Reading flight logs recorded before the code was translated to English (30.12.2026).

Flights recorded until 30.12.2026 keep their original Turkish file names, JSON keys, ROS topic names and log
lines. The analysis scripts only use the English names. This module maps the old names to the new ones, so the
results can be reproduced from the recorded logs without changing them.
"""
import json
import re
from pathlib import Path

# File names inside a flight folder: new name -> name used before 30.12.2026
FILES = {
    'flight.ulg': 'ucus.ulg', 'run.log': 'akis.log', 'world.json': 'dunya.json', 'label.json': 'etiket.json',
    'decision.log': 'karar.log', 'odometry_bridge.log': 'odometri_koprusu.log', 'gz_bridge.log': 'kopru.log',
    'odometry.log': 'odometri.log', 'corruptor.log': 'bozucu.log', 'ground_map.csv': 'zemin_haritasi.csv',
    'odometry.json': 'odometri.json', 'camera_odometry.json': 'kamera_odometri.json',
    'camera_segments.json': 'kamera_bolumler.json', 'result.txt': 'sonuc.txt',
}

# ROS topics: new name -> name used before 30.12.2026
TOPICS = {
    '/model_input': '/model_girdisi', '/model_decision': '/model_karari', '/odometry_status': '/odometri_durumu',
    '/camera_odom': '/kamera_odom', '/camera_odom_info_lite': '/kamera_odom_info_lite', '/ground_truth': '/gercek_konum',
    '/camera/image/compressed': '/kamera/image/compressed',
}

# Order of the /model_input array (odometry_bridge.cpp INPUT_NAMES). The old bridge published the same values in
# the same order under Turkish names.
INPUT_NAMES = ('t,state,lost,inlier_ratio,variance,structural_complexity,structural_distribution,icp_correspondences,'
               'local_map,camera_diff,camera_ok,gnss_ok,gnss_lost_time,eph,speed').split(',')

WORLD_KEYS = {
    'ad': 'name', 'oran': 'density', 'tohum': 'seed', 'uzaklik_m': 'distance_m', 'ara_dogu': 'wp_east',
    'ara_kuzey': 'wp_north', 'hedef_dogu': 'target_east', 'hedef_kuzey': 'target_north', 'yol_m': 'path_m',
    'agac': 'tree_count', 'kare': 'tile_count', 'agaclar': 'trees',
}
LABEL_KEYS = {
    'ucus': 'flight', 'dunya': 'world', 'oran': 'density', 'tohum': 'seed', 'yol_m': 'path_m', 'sonuc': 'outcome',
    'kesme_t': 'cut_t', 'inis_t': 'landing_t', 'hedefe_m': 'to_target_m', 'govdeye_m': 'to_trunk_m',
    'egim_en_cok': 'max_tilt_deg', 'carpti': 'crashed', 'descend': 'descend', 'etiket': 'label',
}
ODOMETRY_KEYS = {'ozet': 'summary', 'gercek': 'truth', 'kovaryans': 'covariance', 'bilgi': 'info'}
OUTCOMES = {'hedefte': 'at_target', 'px4_indi': 'px4_landed', 'sure_doldu': 'timeout', 'yok': 'none'}
LABELS = {'devam': 'continue', 'in': 'land'}
METHODS = {'kural': 'rule', 'temkinli': 'conservative', 'zorla': 'forced', 'edge_ai': 'edge_ai'}

# Log lines of the C++ nodes and the flight scripts: Turkish text before 30.12.2026 -> English text now.
# Applied in this order, longer phrases first.
LOG_LINES = [
    ('[karar_dugumu]', '[decision_node]'), ('[odometri_koprusu]', '[odometry_bridge]'),
    ('[odometri_bozucu]', '[odometry_corruptor]'),
    ('GPS_KAYBI', 'GNSS_LOSS'), ('BELIRSIZ', 'UNCERTAIN'), ('GUVENLI', 'SAFE'),
    ('DURUM ', 'STATE '),
    (' karar DEVAM p=', ' decision CONTINUE p='), (' karar IN p=', ' decision LAND p='),
    ('temkinli decision', 'conservative decision'), ('temkinli:', 'conservative:'),
    ('in karari uygulandi', 'land decision applied'),
    ('PX4 kabul etti: DUR', 'PX4 accepted: STOP'), ('PX4 kabul etti: DEVAM', 'PX4 accepted: CONTINUE'),
    ('PX4 kabul etti: IN', 'PX4 accepted: LAND'),
    ('LiDAR kameradan ', 'LiDAR diverged '), (' m ayristi', ' m from the camera'),
    ('GPS donene kadar REDDEDILDI', 'REJECTED until GNSS returns'),
    ('donen odometri REDDEDILDI', 'returning odometry REJECTED'), ('donen odometri kabul', 'returning odometry accepted'),
    (' s kayip, PX4 tahminiyle fark ', ' s lost, PX4 estimate difference '),
    ('REDDEDILDI', 'REJECTED'),
    ('BOZULMA basladi', 'CORRUPTION started'), (' kayip=', ' loss='), (' kayma=', ' shift='),
    (' hiz_hatasi=', ' velocity_error='),
    ('SONUC ', 'RESULT '), ('GPS KESILDI', 'GNSS CUT'), ('PX4 HAZIR OLMADI', 'PX4 NOT READY'),
]


def path(folder, name):
    """Path of a file in a flight folder under its current name, or under its old name if only that exists."""
    p = Path(folder) / name
    if not p.exists() and name in FILES and (Path(folder) / FILES[name]).exists():
        return Path(folder) / FILES[name]
    return p


def exists(folder, name):
    return path(folder, name).exists()


def read_text(folder, name):
    p = path(folder, name)
    return log_text(p.read_text(encoding='utf-8', errors='ignore')) if p.exists() else ''


def log_text(text):
    """Old log text in the English wording, with ANSI colour codes removed."""
    text = re.sub(r'\x1b\[[\d;]*m', '', text)
    for old, new in LOG_LINES:
        text = text.replace(old, new)
    for old, new in OUTCOMES.items():
        text = text.replace(f'RESULT {old}', f'RESULT {new}')
    return text


def _keys(d, table):
    return {table.get(k, k): v for k, v in d.items()}


def world(d):
    """World description (strip_world.py output, copied to each flight as world.json) with English keys."""
    return _keys(d, WORLD_KEYS)


def label(d):
    """Flight label (label.py output) with English keys and values."""
    d = _keys(d, LABEL_KEYS)
    d['outcome'] = OUTCOMES.get(d.get('outcome'), d.get('outcome'))
    d['label'] = LABELS.get(d.get('label'), d.get('label'))
    return d


def load_world(folder):
    return world(json.loads(path(folder, 'world.json').read_text(encoding='utf-8')))


def load_label(folder):
    return label(json.loads(path(folder, 'label.json').read_text(encoding='utf-8')))


def load_odometry(folder, name='odometry.json'):
    """odometry_measure.py output (odometry.json or camera_odometry.json) with English keys."""
    return _keys(json.loads(path(folder, name).read_text(encoding='utf-8')), ODOMETRY_KEYS)


def topic(bag_topics, name):
    """The topic name a bag actually contains: the new one, or the old one in older recordings."""
    return name if name in bag_topics or TOPICS.get(name) not in bag_topics else TOPICS[name]


def method_dir(root, method):
    """Log folder of a method, under its English name or its name before 30.12.2026."""
    p = Path(root) / method
    old = {v: k for k, v in METHODS.items()}.get(method)
    return p if p.exists() or not old or not (Path(root) / old).exists() else Path(root) / old
