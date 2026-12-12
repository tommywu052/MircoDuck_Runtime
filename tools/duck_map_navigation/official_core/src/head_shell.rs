use kinematics::Pose;

// Hull of the closed shell meshes, in metres relative to the CAD ToF site.
// Regenerate with build_head_shell.py and the Pollen full-visual MJCF.
const HULL: &[u8] = include_bytes!("../head-shell-hull.bin");

pub fn reach(mount: Pose, direction: [f64; 3]) -> f64 {
    let dot = |a: [f64; 3], b: [f64; 3]| a[0]*b[0] + a[1]*b[1] + a[2]*b[2];
    let axis = mount.quat.conjugate().rotate(direction);
    let offset = HULL.chunks_exact(12).map(|vertex| {
        let point = std::array::from_fn(|i| f32::from_le_bytes(vertex[4*i..4*i+4].try_into().unwrap()) as f64);
        dot(point, axis)
    }).fold(f64::NEG_INFINITY, f64::max);
    dot(mount.pos, direction) + offset
}
