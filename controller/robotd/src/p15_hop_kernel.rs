//! Timer-based P15 motion kernel for offline parity checks.

const AXES: usize = 14;
const KNOTS: usize = 21;
pub type Targets = [f64; AXES];

pub struct HopKernel {
    pub params: [f64; 12],
    pub heading: [f64; 9],
    pub grid: [f64; KNOTS],
    pub deltas: [Targets; KNOTS],
    pub touchdown_s: f64,
    anchor: Targets,
    rotation: [f64; 9],
    return_start: Option<f64>,
    contact_yaw: Option<f64>,
}

fn smooth(x: f64) -> f64 {
    let t = x.clamp(0., 1.);
    t * t * t * (10. + t * (-15. + 6. * t))
}

fn wrap(a: f64) -> f64 {
    a.sin().atan2(a.cos())
}

impl HopKernel {
    pub fn new(
        params: [f64; 12],
        heading: [f64; 9],
        grid: [f64; KNOTS],
        deltas: [Targets; KNOTS],
        touchdown_s: f64,
        anchor: Targets,
        rotation: [f64; 9],
    ) -> Self {
        Self { params, heading, grid, deltas, touchdown_s, anchor, rotation,
               return_start: None, contact_yaw: None }
    }

    fn crouch(&self, amount: f64) -> Targets {
        let u = amount.clamp(0., 1.);
        let index = self.grid.partition_point(|&x| x <= u).saturating_sub(1).min(KNOTS-2);
        let weight = (u - self.grid[index]) / (self.grid[index+1] - self.grid[index]);
        std::array::from_fn(|i| self.anchor[i] + self.deltas[index][i]
            + weight * (self.deltas[index+1][i] - self.deltas[index][i]))
    }

    pub fn step(
        &mut self, time: f64, stand: Targets, rotation: [f64; 9], gyro: [f64; 3],
    ) -> (Targets, u16) {
        let [depth, push, dwell, ankle, hip, knee, catch, mut hold, mut blend, kp, kd, kr] = self.params;
        let [yaw_kp, yaw_kd, horizon, hold_extra, blend_extra, ramp, roll_kd, yaw_blend, pitch_kd] = self.heading;
        let yaw = rotation[3].atan2(rotation[0]) - self.rotation[3].atan2(self.rotation[0]);
        if self.contact_yaw.is_none() && time + 1e-9 >= self.touchdown_s {
            self.contact_yaw = Some(wrap(yaw));
        }
        if self.contact_yaw.is_some() {
            hold = (hold + hold_extra).clamp(0., 0.25);
            blend = (blend + blend_extra).clamp(0.10, 0.65);
        }
        let launch = 0.70 + push;
        let mut target = if time < 0.70 {
            self.crouch(depth / 0.045 * smooth(time / 0.62))
        } else if time < launch + dwell && self.contact_yaw.is_none() {
            let extension = smooth((time - 0.70) / push);
            let mut q = self.crouch(depth / 0.045 * (1. - extension));
            for (joint, pulse) in [(2, hip), (3, knee), (4, ankle)] {
                q[joint] += extension * pulse;
                q[joint+9] -= extension * pulse;
            }
            q
        } else {
            let since = time - *self.return_start.get_or_insert(time);
            let tuck = catch * smooth(since / 0.04).min(smooth((hold + blend - since) / blend));
            let mix = smooth((since - hold) / blend);
            let flex = self.crouch(tuck);
            std::array::from_fn(|i| (1. - mix) * flex[i] + mix * stand[i])
        };
        let recovering = self.return_start.is_some_and(|start| time < start + hold + blend);
        if (0.62..launch + 0.20).contains(&time) || recovering {
            let pitch = (kp * (rotation[6] - self.rotation[6]) + kd * gyro[1]).clamp(-0.18, 0.18);
            let roll = (kr * (rotation[7] - self.rotation[7])).clamp(-0.10, 0.10);
            target[4] += pitch;
            target[13] -= pitch;
            target[1] += roll;
            target[10] += roll;
        }
        if let Some(contact_yaw) = self.contact_yaw {
            let age = (time - self.touchdown_s).max(0.);
            let fade = smooth(age / ramp) * smooth((horizon - age) / 0.30);
            let yaw_error = wrap(yaw - yaw_blend * contact_yaw);
            let steer = fade * (-yaw_kp * yaw_error - yaw_kd * gyro[2]).clamp(-0.16, 0.16);
            let roll = fade * (roll_kd * gyro[0]).clamp(-0.09, 0.09);
            let pitch = fade * (pitch_kd * gyro[1]).clamp(-0.10, 0.10);
            target[0] += steer;
            target[9] += steer;
            target[1] += roll;
            target[10] += roll;
            target[4] += pitch;
            target[13] -= pitch;
        }
        (target, if (0.70..0.97).contains(&time) { 15 } else { 6 })
    }
}
