"""Load and run every shipped ONNX with synthetic inputs; no devices or network."""
from pathlib import Path
import numpy as np
import onnxruntime as ort

ROOT = Path(__file__).resolve().parents[1]


def main():
    files = sorted((ROOT / 'policies').rglob('*.onnx'))
    files.append(ROOT / 'controller/duck-control/src/stall-gated-transition.onnx')
    types = {'tensor(float)': np.float32, 'tensor(double)': np.float64,
             'tensor(bool)': np.bool_, 'tensor(int64)': np.int64, 'tensor(int32)': np.int32}
    for path in files:
        options = ort.SessionOptions()
        options.intra_op_num_threads = 1
        options.log_severity_level = 3
        session = ort.InferenceSession(str(path), options, providers=['CPUExecutionProvider'])
        inputs = {x.name: np.zeros([d if isinstance(d, int) and d > 0 else 1 for d in x.shape],
                                  dtype=types[x.type]) for x in session.get_inputs()}
        for output in session.run(None, inputs):
            if np.issubdtype(output.dtype, np.number) and not np.isfinite(output).all():
                raise ValueError(f'Nonfinite synthetic output: {path.relative_to(ROOT)}')
    print(f'PASS: loaded and inferred {len(files)} shipped ONNX models with synthetic inputs')


if __name__ == '__main__':
    main()
