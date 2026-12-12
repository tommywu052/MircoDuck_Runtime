//! One manual tumble. The user's existing Roulade has its own network and lifecycle.
pub static LOADED: std::sync::atomic::AtomicBool = std::sync::atomic::AtomicBool::new(false);
#[derive(Default)]
pub struct Tumble {
    ticks: usize,
    inverted: bool,
    transfer: usize,
}

impl Tumble {
    /// Weight of the native Stand network for this observation. The first
    /// observation is the standing entry, subsequent samples follow a policy tick.
    pub fn next(&mut self, gravity_z: f64) -> Option<f32> {
        if !gravity_z.is_finite() || self.ticks >= 150 {
            return None;
        }
        if self.ticks > 0 {
            self.inverted |= gravity_z > 0.35;
            if self.transfer > 0 || (self.inverted && self.ticks >= 20 && -gravity_z >= 0.35) {
                self.transfer += 1;
            }
            if self.transfer > 8 {
                return None;
            }
        }
        self.ticks += 1;
        Some(self.transfer as f32 / 8.0)
    }
}

#[cfg(test)]
mod tests {
    use super::Tumble;

    #[test]
    fn requires_inversion_then_recovery_and_completes_one_handoff() {
        let mut motion=Tumble::default();
        for _ in 0..20 { assert_eq!(motion.next(-1.), Some(0.)); }
        assert_eq!(motion.next(0.8), Some(0.));
        for k in 1..=8 { assert_eq!(motion.next(-0.40),Some(k as f32/8.0)); }
        assert_eq!(motion.next(-1.),None);
    }

    #[test]
    fn missed_rotation_expires() {
        let mut motion=Tumble::default();
        for _ in 0..150 { assert_eq!(motion.next(-1.),Some(0.)); }
        assert_eq!(motion.next(-1.),None);
    }
}
