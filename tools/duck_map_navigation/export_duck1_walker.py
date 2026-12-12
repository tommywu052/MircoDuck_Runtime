"""Convert the saved 61-input ONNX MLP to frozen TorchScript for Isaac training.

Only accepts the explicitly checked normalizer + four-Gemm/ELU graph. This is
format conversion of existing weights, never training or a replacement walker.
"""
import argparse
import hashlib
import json
from pathlib import Path

import numpy as np
import onnx
from onnx import numpy_helper, helper
import onnxruntime as ort
import torch


class Walker(torch.nn.Module):
    def __init__(self, weights, normalizer):
        super().__init__()
        self.register_buffer('mean', torch.from_numpy(weights['obs_normalizer._mean'].copy()))
        self.register_buffer('divisor', torch.from_numpy(weights[normalizer].copy()))
        layers = []
        for index in (0, 2, 4, 6):
            w, b = weights[f'mlp.{index}.weight'], weights[f'mlp.{index}.bias']
            layer = torch.nn.Linear(w.shape[1], w.shape[0])
            layer.weight.data.copy_(torch.from_numpy(w.copy()))
            layer.bias.data.copy_(torch.from_numpy(b.copy()))
            layers.append(layer)
            if index != 6:
                layers.append(torch.nn.ELU())
        self.mlp = torch.nn.Sequential(*layers)

    def forward(self, x):
        return self.mlp((x-self.mean)/self.divisor)


def convert(source, target):
    graph = onnx.load(str(source))
    onnx.checker.check_model(graph)
    nodes = list(graph.graph.node)
    if [n.op_type for n in nodes] != ['Sub', 'Div', 'Gemm', 'Elu', 'Gemm', 'Elu', 'Gemm', 'Elu', 'Gemm']:
        raise ValueError('Unsupported walker graph; conversion requires explicit review')
    previous = graph.graph.input[0].name
    for i, node in enumerate(nodes):
        if node.input[0] != previous:
            raise ValueError('Walker graph is not the expected serial MLP')
        previous = node.output[0]
        attrs = {a.name: helper.get_attribute_value(a) for a in node.attribute}
        if node.op_type == 'Gemm':
            index = (i-2)//2*2
            if list(node.input[1:]) != [f'mlp.{index}.weight', f'mlp.{index}.bias']:
                raise ValueError('Unexpected MLP tensor ordering')
            if attrs.get('transB', 0) != 1 or attrs.get('transA', 0) != 0 or attrs.get('alpha', 1.) != 1. or attrs.get('beta', 1.) != 1.:
                raise ValueError('Unsupported Gemm transform')
        if node.op_type == 'Elu' and attrs.get('alpha', 1.) != 1.:
            raise ValueError('Unsupported ELU alpha')
    if nodes[0].input[1] != 'obs_normalizer._mean' or previous != graph.graph.output[0].name:
        raise ValueError('Unexpected normalization or output')
    weights = {t.name:numpy_helper.to_array(t) for t in graph.graph.initializer}
    normalizer = nodes[1].input[1]
    if weights['obs_normalizer._mean'].shape != (1, 61) or weights[normalizer].shape != (1, 61):
        raise ValueError('Expected saved Duck 1 61-input walker')
    if not np.all(weights[normalizer] > 0):
        raise ValueError('Invalid normalization')
    torch.set_num_threads(1)
    actor = Walker(weights, normalizer).eval().requires_grad_(False)
    scripted = torch.jit.script(actor)
    options = ort.SessionOptions()
    options.intra_op_num_threads = options.inter_op_num_threads = 1
    reference = ort.InferenceSession(str(source), options, providers=['CPUExecutionProvider'])
    rng = np.random.default_rng(20261125)
    # Normalize-space probes span ordinary inputs and outliers; compare each
    # observation because the source ONNX declares a fixed batch size of one.
    maximum = 0.
    for i in range(1024):
        normalized = rng.normal(size=(1,61)).astype(np.float32)*(1 if i < 768 else 5)
        x = weights['obs_normalizer._mean']+normalized*weights[normalizer]
        expected = reference.run(None, {reference.get_inputs()[0].name:x})[0]
        actual = scripted(torch.from_numpy(x)).detach().numpy()
        np.testing.assert_allclose(actual, expected, atol=5e-5, rtol=2e-5)
        maximum = max(maximum, float(np.max(np.abs(actual-expected))))
    target.parent.mkdir(parents=True, exist_ok=True)
    scripted.save(str(target))
    reloaded = torch.jit.load(str(target))
    np.testing.assert_allclose(reloaded(torch.from_numpy(x)).numpy(), expected, atol=5e-5, rtol=2e-5)
    report = dict(source=str(source), source_sha256=hashlib.sha256(source.read_bytes()).hexdigest(),
                  torchscript_sha256=hashlib.sha256(target.read_bytes()).hexdigest(), probes=1024,
                  maximum_absolute_error=maximum, weights_retrained=False,
                  qualification='Numerical graph equivalence only; simulator dynamics require separate validation')
    target.with_suffix('.json').write_text(json.dumps(report, indent=2), encoding='utf-8')
    return report


if __name__ == '__main__':
    p = argparse.ArgumentParser()
    p.add_argument('--source', type=Path, required=True)
    p.add_argument('--out', type=Path, required=True)
    a = p.parse_args()
    print(json.dumps(convert(a.source, a.out), indent=2))
