"""Standalone CPU model smoke/parity probe. No robot sockets or actuator access.

Inputs are synthetic numerical probes, NOT live robot observations. This checks
loading, dimensions, finite results and execution time, never physical behavior.
"""
import argparse
import hashlib
import json
from pathlib import Path
import time

import numpy as np
import onnxruntime as ort


def probe(path, width, outputs):
    options = ort.SessionOptions()
    options.intra_op_num_threads = options.inter_op_num_threads = 1
    session = ort.InferenceSession(str(path), options, providers=['CPUExecutionProvider'])
    inp, out = session.get_inputs(), session.get_outputs()
    if len(inp) != 1 or inp[0].shape != [1, width] or inp[0].type != 'tensor(float)':
        raise ValueError('Unexpected model input: ' + str(path))
    if len(out) != 1 or out[0].shape != [1, outputs]:
        raise ValueError('Unexpected model output: ' + str(path))
    rng = np.random.default_rng(927411)
    xs = rng.uniform(-.1, .1, (64, 1, width)).astype(np.float32)
    xs[0] = 0
    session.run(None, {inp[0].name: xs[0]})
    durations, values = [], []
    for x in xs:
        start = time.perf_counter()
        value = session.run(None, {inp[0].name: x})[0]
        durations.append(1000*(time.perf_counter()-start))
        if value.shape != (1, outputs) or not np.isfinite(value).all():
            raise ValueError('Invalid inference result')
        values.append(value[0].tolist())
    return dict(path=str(path), sha256=hashlib.sha256(path.read_bytes()).hexdigest(),
                input_shape=inp[0].shape, output_shape=out[0].shape, cases=len(xs),
                finite=True, median_ms=float(np.median(durations)),
                p95_ms=float(np.percentile(durations, 95)), maximum_ms=max(durations),
                outputs=values)


def main():
    p = argparse.ArgumentParser()
    p.add_argument('--walker', required=True, type=Path)
    p.add_argument('--stand', required=True, type=Path)
    p.add_argument('--navigation', required=True, type=Path)
    p.add_argument('--out', required=True, type=Path)
    a = p.parse_args()
    result = dict(kind='synthetic numerical probe only', ort_version=ort.__version__,
                  motor_commands_sent=0, live_sensor_validation=False,
                  models={'walker': probe(a.walker, 61, 14),
                          'stand': probe(a.stand, 61, 14),
                          'navigation': probe(a.navigation, 1343, 3)})
    a.out.write_text(json.dumps(result, indent=2), encoding='utf-8')
    print(json.dumps({k: {f: v[f] for f in ('cases','finite','median_ms','p95_ms')}
                      for k, v in result['models'].items()}))


if __name__ == '__main__':
    main()
