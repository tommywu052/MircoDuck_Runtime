"""Export the exact simulated two-actor handoff, retaining audit hashes."""
import argparse
import hashlib
import json
from pathlib import Path

import numpy as np
import onnxruntime as ort
import torch


def main():
    p = argparse.ArgumentParser()
    p.add_argument('--source', type=Path, required=True)
    p.add_argument('--out', type=Path, required=True)
    args = p.parse_args()
    evidence = json.loads(args.source.with_suffix('.json').read_text())
    sha = lambda path: hashlib.sha256(path.read_bytes()).hexdigest()
    if sha(args.source) != evidence['output_sha256']:
        raise ValueError('Simulated handoff checksum mismatch')
    torch.set_num_threads(1)
    actor = torch.jit.load(str(args.source), map_location='cpu').eval()
    args.out.mkdir(exist_ok=False, parents=True)
    dest = args.out/'policy.onnx'
    torch.onnx.export(actor, (torch.zeros(1,61),), str(dest), export_params=True,
                      input_names=['obs'], output_names=['actions'], opset_version=18, dynamo=False)
    opts = ort.SessionOptions(); opts.intra_op_num_threads = opts.inter_op_num_threads = 1
    session = ort.InferenceSession(str(dest), opts, providers=['CPUExecutionProvider'])
    assert session.get_inputs()[0].shape == [1,61]
    assert session.get_outputs()[0].shape == [1,14]
    rng = np.random.default_rng(5274)
    maximum = 0.
    with torch.inference_mode():
        for i in range(256):
            x = rng.normal(0,.2,(1,61)).astype(np.float32)
            x[:,3:6] = [0,0,-1]
            if i % 2 == 0: x[:,48:51] = 0
            ref = actor(torch.from_numpy(x)).numpy()
            out = session.run(None, {'obs':x})[0]
            np.testing.assert_allclose(out, ref, atol=5e-5, rtol=2e-5)
            maximum = max(maximum, float(np.abs(out-ref).max()))
    (args.out/'policy.pt').write_bytes(args.source.read_bytes())
    result = dict(source_evidence=evidence, export_probes=256,
                  maximum_absolute_error=maximum, policy_sha256=sha(dest),
                  native_sha256=sha(args.source), deployment_ready=False,
                  scope='Numeric equivalence of exact simulated walk/stand actor; not physical qualification')
    (args.out/'export.json').write_text(json.dumps(result,indent=2))
    print(json.dumps(result,indent=2))


if __name__=='__main__':main()
