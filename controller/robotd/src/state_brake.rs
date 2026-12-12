/// Causal controller frozen by the four-start MuJoCo stall study (50 Hz).
#[derive(Default)]
pub struct Brake {
    prior: [f32; 2],
    history: usize,
    trend: f32,
    pub strength: f32,
}

fn unit(x: f32) -> f32 { x.clamp(0., 1.) }
fn mix(a: f32, b: f32, weight: f32) -> f32 { a + (b - a) * weight }

impl Brake {
    pub fn observe(&mut self, pitch_rate: f32) {
        self.prior = [self.prior[1], pitch_rate];
        self.history = (self.history + 1).min(2);
    }

    pub fn correct(&mut self, tick: u16, obs: &[f32], native: &[f32; 14], action: &mut [f32; 14]) {
        debug_assert!(self.history == 2);
        if tick == 0 { self.trend = (self.prior[1] - self.prior[0]) / 0.02; }
        let w = obs[1];
        let theta = obs[3].atan2(obs[5]);
        self.trend = 0.55 * self.trend + 0.45 * ((w - self.prior[1]) / 0.02).clamp(-120., 120.);
        self.observe(w);
        let horizon = (w.max(0.) / (-self.trend).max(0.01)).min(0.151);
        let travel = w.max(0.) * horizon + 0.5 * self.trend.clamp(-90., 50.) * horizon * horizon;
        let risk = unit((travel - theta + 0.09) / 0.254 + 0.5) * unit(w - 0.15);
        let t = f32::from(tick);
        self.strength = risk * unit((t - 2.) / 2.) * unit((17. - t) / 4.) * 0.916;
        let remaining = unit((12. - t) / 4.) * unit((theta + 0.04) / 0.722);
        action[5] = mix(action[5], native[5], 0.933 * 0.462 * remaining);
        action[6] = mix(action[6], native[6], 0.693 * 0.606 * remaining);
        let assist = 0.081 * (1. - risk) * unit((11. - t) / 3.) * unit(theta / 0.4);
        for j in (0..5).chain(9..14) { action[j] = mix(action[j], native[j], assist); }
        let fade = unit((t - 9.) / 5.);
        let early = [-1.037, 1.4, -1.212, 0.497, 0.363];
        let late = [0.302, 0.681, -0.68, -0.724, -0.557];
        for (i, j) in [5, 6, 2, 3, 4].into_iter().enumerate() {
            let offset = mix(early[i], late[i], fade) * self.strength;
            action[j] += offset;
            if i >= 2 { action[j + 9] -= offset; }
        }
        tracing::info!(tick, w, theta, trend=self.trend, risk, brake=self.strength, "hs state brake");
    }
}

pub fn filter_targets(home: &[f64; 15], previous: &[f64; 15], action: &[f32; 14]) -> [f64; 15] {
    let offsets = duck_control::obs::Observation::scatter_action(action);
    std::array::from_fn(|j| {
        if j == duck_control::model::MOUTH_INDEX { return home[j]; }
        let alpha = if (5..9).contains(&j) { 0.5 } else { 0.7 };
        alpha * (home[j] + offsets[j]) + (1. - alpha) * previous[j]
    })
}
