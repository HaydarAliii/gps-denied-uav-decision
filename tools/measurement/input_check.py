"""Check of the C++ input computation and the ONNX model against Python (stage 5b, 29.12.2026).

1) export (system python3, env.sh loaded): writes the bridge /model_input rows and the remaining path of each flight.
   python3 input_check.py export <rows.csv> <flight folder> ...
2) C++: input_check <mlp.onnx> < rows.csv > cpp.csv
3) compare (~/gp_ml): compares the C++ inputs and probability with the dataset and the scikit-learn model.
   ~/gp_ml/bin/python input_check.py compare <cpp.csv> <features.csv> <mlp.pkl> <result.json>
"""
import json
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).parent))
import compat  # noqa: E402


def export(out, flights):
    import numpy as np
    import dataset as ds
    n = 0
    with open(out, 'w') as f:
        for k in sorted(map(Path, flights)):
            if not compat.exists(k, 'label.json'):
                continue
            lb = compat.load_label(k)
            world = compat.load_world(k)
            if lb['cut_t'] is None:
                continue
            g = ds.read_inputs(k)
            remaining = ds.remaining_path(world, *ds.px4_position(k, lb['cut_t']))
            for r in g.itertuples(index=False):
                f.write(k.name + ',' + repr(remaining) + ',' +
                        ','.join('nan' if np.isnan(v) else repr(float(v)) for v in r) + '\n')
            n += 1
    print(f'{n} flights written')


def compare(cpp_csv, features_csv, pkl, out):
    import pickle
    import numpy as np
    import pandas as pd
    d = pickle.load(open(pkl, 'rb'))
    names = list(d['features'])
    cpp = pd.read_csv(cpp_csv, header=None, names=['flight'] + names + ['p_cpp'])
    feat = pd.read_csv(features_csv)
    m = feat.merge(cpp, on='flight', suffixes=('', '_cpp'), how='left')
    missing = m[m['p_cpp'].isna()]['flight'].tolist()
    m = m[m['p_cpp'].notna()]
    p_py = d['model'].predict_proba(m[names].to_numpy())[:, 1]
    # features.csv was written with 5 significant digits (float_format %.5g), the input difference is relative
    relative = {a: float(np.max(np.abs(m[a + '_cpp'] - m[a]) / np.maximum(np.abs(m[a]), 1e-9))) for a in names}
    dec_py, dec_cpp = p_py >= d['threshold'], m['p_cpp'].to_numpy() >= d['threshold']
    result = {
        'flights': int(len(m)), 'cpp_no_decision': missing,
        'max_relative_input_difference': relative,
        'max_probability_difference': float(np.max(np.abs(p_py - m['p_cpp'].to_numpy()))),
        'different_decision': m['flight'][dec_py != dec_cpp].tolist(),
        'continue_python': int(dec_py.sum()), 'continue_cpp': int(dec_cpp.sum()),
    }
    Path(out).write_text(json.dumps(result, indent=2), encoding='utf-8')
    print(json.dumps(result, indent=2))


if __name__ == '__main__':
    if sys.argv[1] == 'export':
        export(sys.argv[2], sys.argv[3:])
    else:
        compare(*sys.argv[2:6])
