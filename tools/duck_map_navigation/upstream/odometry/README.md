# Pinned odometry source excerpt

This directory preserves the upstream Rust module used by official_core's sim-sensors binary via
an explicit source path. It is not an independent Cargo workspace. Compile the parent official_core
crate; its manifest supplies the matching IPC and kinematics dependencies. Upstream revision and
license are recorded in ../REVISION.json and ../LICENSE.
