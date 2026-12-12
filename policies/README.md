# Runtime policies

`manifest.json` records each published model/reference file's size and SHA-256.
`docs/source-map.json` records its local export lineage and distinguishes release edits from source copies.

| Directory / file | Purpose |
| --- | --- |
| `base/` | Upstream alpha/roller policy family and original provenance README |
| `repaired/` | Duck 1 walk, stand, sitstand, ground pick, right kick and roll variants |
| `seated/` | Seated stick-follow translation, reverse and turn actors, matching gait coefficients, source notes and licenses |
| `hop/original.onnx`, `hop/c1.onnx`, `hop/c7.onnx` | Original hop and fine-tuned candidates; the daemon enforces exact digests |
| `headstand/` | Transition133, handstand donor, roll and crown residuals |
| `flamingo/` | Exact R8.3 settle actor and Joy actor required by the native catch controller |
| `soma-r23/` | Stand/bow/step actors, training reference trajectories and bundle settings |
| `march.onnx`, `tumble.onnx` | Manual march and side-tumble actors |

The additional shell-capture ONNX lives at
`controller/duck-control/src/stall-gated-transition.onnx` because the Rust source embeds it at build time.
P15's trajectory constants are embedded in `controller/robotd/src/p15_hop_constants.rs`.

The alpha family uses 61 observations / 14 actions; residual actors can have different input contracts.
Use the matching daemon loader, not a filename alone, to select a model. Do not interchange generic,
residual, capture or hop policies. Shape, digest and load checks are part of the runtime.

SOMA bundle home/reference values are retained as part of the trained policy contract. They are not
installation calibration for another robot. Per-unit servo zero, directions, limits and gain settings
must be determined and preserved separately. Experimental policy availability is not a guarantee of
stability on different hardware, payloads or surfaces.

The published seated reverse actor removes local training-path metadata; its graph and weights are
unchanged from the field artifact. `omni_constants.rs` reports this public file's digest, while the
preserved seated source notice records the historical field digest. Seated motion is enabled through
`DUCK1_SEATED_TRIAL`; see the root feature guide for controls and entry conditions.

Training pipelines and datasets are outside this runtime release. See root NOTICE for attribution
and the limits of available model provenance.
