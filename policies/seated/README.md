# Seated stick-follow runtime bundle

Set `DUCK1_SEATED_TRIAL` to this directory's absolute `policy.onnx` path for robotd.
The loader also reads `turn.onnx` and `reverse.onnx` from the same directory.
`cycles.json` matches the coefficients embedded in robotd/src/omni_constants.rs.

The original source-package documentation and notices are preserved as `UPSTREAM-*` and `licenses/`.
Those documents describe their original standalone package layout, including a firmware patch.
In this repository the integration already lives in controller/robotd; applying that patch is unnecessary.

See [current feature and control instructions](../../docs/FEATURES.zh-TW.md#坐姿移動stick_follow).
`../manifest.json` contains the release digests. The public reverse export removes local training-path
metadata without changing the inference graph or weights; the daemon's reported reverse identifier
matches this public file. The original field digest remains documented in UPSTREAM-NOTICE.md.
