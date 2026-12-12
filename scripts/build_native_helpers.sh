#!/usr/bin/env bash
# Build only: does not install, restart services, open devices or issue motion.
set -euo pipefail
root=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)
out="$root/build/native"
mkdir -p "$out"
cc -O2 -Wall -Wextra "$root/tools/radxa_media/capture_rgb_stream.c" -o "$out/capture_rgb_stream"
driver="$root/tools/radxa_media/tof_count_driver"
cc -O2 -fPIC -shared -DTOF_PLATFORM=VL53L5CX_Platform -I "$driver" "$driver/vl53l5cx_api.c" "$driver/platform.c" "$driver/shim.c" -o "$out/libtof_counts.so"
cargo build --locked --release --manifest-path "$root/tools/radxa_media/native_laser/Cargo.toml"
target=${CARGO_TARGET_DIR:-$root/tools/radxa_media/native_laser/target}
cp "$target/release/duck-laser-native" "$out/duck-laser-native"
cargo build --locked --release --manifest-path "$root/tools/duck_map_navigation/official_core/Cargo.toml" --bin duck-official-core
target=${CARGO_TARGET_DIR:-$root/tools/duck_map_navigation/official_core/target}
cp "$target/release/duck-official-core" "$out/duck-official-core"
cargo build --locked --release --manifest-path "$root/tools/duck_autod/native/Cargo.toml"
target=${CARGO_TARGET_DIR:-$root/tools/duck_autod/native/target}
cp "$target/release/duck-autod-brain" "$out/duck-autod-brain"
cargo build --locked --release --manifest-path "$root/tools/duck_map_navigation/navigation_core/Cargo.toml" --bin duck-nav-core
target=${CARGO_TARGET_DIR:-$root/tools/duck_map_navigation/navigation_core/target}
cp "$target/release/duck-nav-core" "$out/duck-nav-core"
printf 'Built helpers for the current host architecture in %s\n' "$out"
