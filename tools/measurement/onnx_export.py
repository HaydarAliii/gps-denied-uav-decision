"""Exports the chosen model (MLP, 8 inputs, NP threshold) to ONNX and compares its outputs with scikit-learn
(29.12.2026).

Usage: ~/gp_ml/bin/python tools/measurement/onnx_export.py data_collection/model_np data_collection/dataset/features.csv
Output: <model folder>/mlp.onnx and mlp_info.json (input order, threshold). Scaling (StandardScaler) is inside the
ONNX graph. The C++ side passes the inputs in this order as float32 and compares the "continue probability" output
with the threshold.
"""
import json
import pickle
import sys
from pathlib import Path

import numpy as np
import onnxruntime as ort
import pandas as pd
from skl2onnx import to_onnx
from skl2onnx.common.data_types import FloatTensorType


def main():
    folder, csv = Path(sys.argv[1]), sys.argv[2]
    d = pickle.load(open(folder / 'mlp.pkl', 'rb'))
    model, threshold, inputs = d['model'], float(d['threshold']), list(d['features'])

    onx = to_onnx(model, initial_types=[('input', FloatTensorType([None, len(inputs)]))],
                  options={id(model): {'zipmap': False}}, target_opset=17)
    (folder / 'mlp.onnx').write_bytes(onx.SerializeToString())

    df = pd.read_csv(csv)
    X = df[inputs].to_numpy(dtype=np.float64)
    p_sk = model.predict_proba(X)[:, 1]
    session = ort.InferenceSession(str(folder / 'mlp.onnx'), providers=['CPUExecutionProvider'])
    output_names = [o.name for o in session.get_outputs()]
    p_onnx = session.run(None, {'input': X.astype(np.float32)})[output_names.index('probabilities')][:, 1]

    diff = np.abs(p_sk - p_onnx)
    dec_sk, dec_onnx = p_sk >= threshold, p_onnx >= threshold
    different = np.flatnonzero(dec_sk != dec_onnx)
    close = np.flatnonzero(np.abs(p_sk - threshold) < 1e-4)
    info = {
        'inputs': inputs, 'threshold': threshold, 'threshold_method': d.get('threshold_method'),
        'input_name': 'input', 'output_name': 'probabilities', 'continue_column': 1,
        'comparison': {
            'flights': int(len(X)), 'max_probability_difference': float(diff.max()),
            'flights_with_different_decision': [str(df['flight'].iloc[i]) for i in different] if 'flight' in df
            else different.tolist(),
            'flights_within_1e4_of_threshold': int(len(close)), 'continue_count': int(dec_sk.sum()),
        },
    }
    (folder / 'mlp_info.json').write_text(json.dumps(info, indent=2), encoding='utf-8')
    print(json.dumps(info['comparison'], indent=2))
    print('onnx size', (folder / 'mlp.onnx').stat().st_size, 'bytes, outputs', output_names)


if __name__ == '__main__':
    main()
