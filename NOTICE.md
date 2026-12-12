# Attribution and scope

This is an independent OpenMicroDuck runtime source collection maintained by tommywu052.
It is not an official Pollen Robotics or JoyandAI release and does not imply their endorsement.

| Component | Source / attribution |
| --- | --- |
| Rust controller base, drivers and services | JoyandAI/microduck, derived from pollen-robotics/microduck; Apache-2.0 source notices retained |
| Controller local extensions | Local Duck 1 runtime source snapshot 2026-12-12, including SOMA, Flamingo, headstand capture and P15 |
| Basic ONNX policy family | apirrone/microduck_runtime; original provenance table retained in policies/base/README.md |
| Local policy variants / references | Local exported runtime artifacts; exact source mapping and checksums in docs/source-map.json and policies/manifest.json |
| Seated stick-follow actors and gait coefficients | Adapted from rocPAI-Forge/microduck_rl_unilab Scoot round 4 at 5e5650520a1491f02f628819b81cc150aaa44503; source attribution, modification notes and licenses retained under policies/seated/ |
| Voice / media / browser adapters | Local OpenMicroDuck integration source snapshot |
| bisync and sensor vendor code | Retain the individual upstream source headers and licenses; not relicensed by this notice |
| Kinematic MJCF under `controller/kinematics/assets/` and the native adapters' kinematics assets | Derived from the Pollen MicroDuck simulation model; retain CC-BY-NC-SA-4.0 model terms from the source project; license copy included |

Source software is distributed under Apache-2.0 (LICENSE), subject to individual third-party notices.
No claim is made that the software license grants rights to external datasets, model training inputs,
trademarks, cloud services or excluded hardware designs. Model artifact lineage is documented to the
extent available locally; training-data license documentation is not included in the source snapshots.

The hardware CAD / mesh assets from the separate OpenMicroDuck hardware repository are excluded.
The embedded kinematic MJCF remains necessary to the controller and is excepted from the software license.
The ST sensor files offer a BSD-3-Clause alternative in their file headers; that alternative is used here.
The vendored bisync crate offers MIT OR Apache-2.0; its Apache-2.0 option is used here.
That repository's hardware license must not be replaced by this software license.

Links: https://github.com/JoyandAI/microduck ; https://github.com/pollen-robotics/microduck ;
https://github.com/apirrone/microduck_runtime
