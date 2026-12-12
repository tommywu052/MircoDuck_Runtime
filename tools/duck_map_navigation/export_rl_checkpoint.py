"""Export this task's RSL checkpoint using the upstream actor/distribution.

Run inside the pinned Isaac Lab environment. No model substitution or synthetic
weights. The manifest remains NOT READY until independent full-stack evaluation.
"""
import argparse
import hashlib
import json
from pathlib import Path

import numpy as np
import onnxruntime as ort
import torch
from tensordict import TensorDict
from rsl_rl.models import MLPModel
from isaaclab_tasks.contrib.microduck_obstacle.agents.rsl_rl_ppo_cfg import MicroDuckObstacleAvoidancePPORunnerCfg


def export(checkpoint, out, walker, slow_distance=.08, native_profile=None):
    if not np.isfinite(slow_distance) or slow_distance <= 0:
        raise ValueError('slow_distance must be positive')
    binding = None
    if native_profile is not None:
        binding = json.loads(native_profile.read_text())
        if (binding.get('version') != 3 or binding.get('weights_frozen') is not True
                or binding.get('walker_sha256') != hashlib.sha256(walker.read_bytes()).hexdigest()):
            raise ValueError('Original-gait profile does not match the walker export')
    torch.set_num_threads(1)
    cfg = MicroDuckObstacleAvoidancePPORunnerCfg().actor.to_dict()
    cfg.pop('class_name')
    obs = TensorDict(dict(policy=torch.zeros(1,53), tof=torch.zeros(1,1290)), batch_size=[1])
    actor = MLPModel(obs, {'actor':['policy','tof']}, 'actor', 3, **cfg).eval()
    # This is our own locally trained checkpoint, never an arbitrary downloaded pickle.
    saved = torch.load(checkpoint, map_location='cpu', weights_only=False)
    actor.load_state_dict(saved['actor_state_dict'], strict=True)
    module = actor.as_onnx(verbose=False).cpu().eval()
    out.mkdir(parents=True, exist_ok=False)
    model = out/'policy.onnx'
    torch.onnx.export(module, module.get_dummy_inputs(), str(model), export_params=True,
                      input_names=module.input_names, output_names=module.output_names,
                      opset_version=18, dynamo=False)
    options = ort.SessionOptions()
    options.intra_op_num_threads = options.inter_op_num_threads = 1
    session = ort.InferenceSession(str(model), options, providers=['CPUExecutionProvider'])
    assert session.get_inputs()[0].shape == [1,1343]
    assert session.get_outputs()[0].shape == [1,3]
    maximum = 0.
    rng = np.random.default_rng(20261125)
    for _ in range(256):
        normalized = torch.from_numpy(rng.normal(size=(1,1343)).astype(np.float32))
        x = actor.obs_normalizer._mean+normalized*actor.obs_normalizer._std
        reference = actor(TensorDict(dict(policy=x[:,:53], tof=x[:,53:]), batch_size=[1])).detach().numpy()
        actual = session.run(None,{session.get_inputs()[0].name:x.numpy()})[0]
        np.testing.assert_allclose(actual, reference, atol=2e-5, rtol=2e-5)
        maximum = max(maximum,float(np.max(np.abs(actual-reference))))
    manifest = dict(schema=1, upstream='802b8d5daa12b42c48ee205de506a07b08d412c1',
                    checkpoint=str(checkpoint), checkpoint_sha256=hashlib.sha256(checkpoint.read_bytes()).hexdigest(),
                    iteration=saved['iter'], navigation_sha256=hashlib.sha256(model.read_bytes()).hexdigest(),
                    walker_sha256=hashlib.sha256(walker.read_bytes()).hexdigest(),
                    actor_config=cfg, observation_shape=[1,1343], action_shape=[1,3],
                    goal_controller=dict(slow_distance=slow_distance),
                    numerical_export=dict(probes=256, maximum_absolute_error=maximum),
                    validation=dict(deployment_ready=False, reason='Full-stack validation pending'))
    if binding is not None:
        manifest['low_level_contract'] = binding
        manifest['goal_controller'] = dict(speed=.15, slow_distance=.5, minimum_forward_speed=.15)
        manifest['native_profile_sha256'] = hashlib.sha256(native_profile.read_bytes()).hexdigest()
    (out/'manifest.json').write_text(json.dumps(manifest,indent=2),encoding='utf-8')
    print(json.dumps(manifest,indent=2))


if __name__ == '__main__':
    p = argparse.ArgumentParser()
    p.add_argument('--checkpoint',type=Path,required=True)
    p.add_argument('--out',type=Path,required=True)
    p.add_argument('--walker',type=Path,required=True)
    p.add_argument('--goal-slow-distance',type=float,default=.08,
                   help='Explicit runtime goal contract; use .5 for the official task')
    p.add_argument('--native-profile',type=Path,
                   help='Bind a newly trained frozen-original-gait candidate; remains NOT READY')
    a = p.parse_args()
    export(a.checkpoint,a.out,a.walker,a.goal_slow_distance,a.native_profile)
