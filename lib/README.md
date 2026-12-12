# Native libraries

Native library source shipped here:

- `controller/robotd/native-catch/`: C++17 Flamingo catch implementation and frozen data, compiled by build.rs.
- `controller/vendor/bisync/`: vendored crate needed for a yanked transitive dependency.
- `controller/duck-control/`: motor bus, IMU, ONNX wrapper and embedded shell-capture policy.
- `controller/tof/vendor/`: sensor vendor files with their own notices/licenses where provided.

External libraries to install for the target OS/architecture:

| Dependency | Requirement |
| --- | --- |
| ONNX Runtime shared library | Source workspace floor 1.23, target 1.28.0; set ORT_DYLIB_PATH |
| ALSA, libudev, D-Bus | Linux runtime and development packages for builds |
| Rockchip camera/ISP stack | Matching board OS/vendor image; optional camera integration |
| GStreamer/RKNN | Optional upstream media/detection services; see controller metadata and scripts |

No arbitrary `.so`, OS-driver binaries, or private build-host sysroots are copied from the robot.
Use `controller/Cargo.lock` for Rust packages, root requirements for Python, and the source workspace
metadata for native-library pins. Python onnxruntime is separate from Rust's dynamically loaded library.
Upstream setup scripts are reference material: review them before running on a configured robot.
