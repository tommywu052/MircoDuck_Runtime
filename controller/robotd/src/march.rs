//! Continuous, manually triggered 63-D XGO experiment. No hardware access.
use duck_control::{Sensors, model::NUM_JOINTS, policy::{ClockPolicy, PolicyError}};
pub static LOADED: std::sync::atomic::AtomicBool = std::sync::atomic::AtomicBool::new(false);
pub static ACTIVE: std::sync::atomic::AtomicBool = std::sync::atomic::AtomicBool::new(false);
pub const MODEL: &str = "ab35348485001b046db79cfbfab52fbb0b8dda103e7604d33de8b4f2767c38c6";
pub const HZ: f64 = 5.0 / 3.0;
pub const HOME: [f64; 14] = [0.,-0.087,-0.384,-0.005,0.384,0.349,0.349,0.,0.,0.,0.087,0.384,0.005,-0.384];
pub fn slot(i: usize) -> usize { if i < 9 { i } else { i + 1 } }

#[derive(serde::Deserialize)]
struct Weights {
    trim: [f32; 24],
    gain: [[f32; 24]; 3],
    od_bias: [f32; 2],
    od_gain: [[f32; 2]; 24],
}

#[derive(Default)]
struct Station {
    reference: Option<(f64, [f64; 2])>,
    position: [f64; 2],
    filtered: [f64; 3],
    feedback: [f32; 3],
}

impl Station {
    fn update(&mut self, [x, y, yaw]: [f64; 3], w: &Weights) -> Result<[f32; 3], PolicyError> {
        if ![x, y, yaw].iter().all(|v| v.is_finite()) {
            return Err(PolicyError::Inference("march: invalid odometry".into()));
        }
        let Some((initial_yaw, last)) = self.reference else {
            self.reference = Some((yaw, [x, y]));
            return Ok(self.feedback);
        };
        // The exported model applies the residual. Here its previous coefficient
        // is used only to estimate the bias in the preceding odometry interval.
        let mut correction = [0f32; 2];
        for j in 0..24 {
            let u = w.trim[j] + (0..3).map(|i| self.feedback[i] * w.gain[i][j]).sum::<f32>();
            for (axis, v) in correction.iter_mut().enumerate() {
                *v += u * w.od_gain[j][axis];
            }
        }
        let bx = f64::from(w.od_bias[0] + correction[0]);
        let by = f64::from(w.od_bias[1] + correction[1]);
        let (s, c) = yaw.sin_cos();
        self.position[0] += x - last[0] - (c * bx - s * by) / 50.;
        self.position[1] += y - last[1] - (s * bx + c * by) / 50.;
        self.reference = Some((initial_yaw, [x, y]));
        let [dx, dy] = self.position;
        let angle = yaw - initial_yaw;
        let error = [c * dx + s * dy, -s * dx + c * dy, angle.sin().atan2(angle.cos())];
        for (i, scale) in [0.07, 0.07, 0.32].into_iter().enumerate() {
            self.filtered[i] += 0.065 * (error[i] - self.filtered[i]);
            self.feedback[i] = (self.filtered[i] / scale).tanh() as f32;
        }
        Ok(self.feedback)
    }
}

pub struct March {
    policy: ClockPolicy,
    pub active: bool,
    raw: [f32;14],
    filtered: [f64;NUM_JOINTS],
    phase_tick: u8,
    weights: Weights,
    station: Station,
}

impl March {
    pub fn load(path: &std::path::Path) -> Result<Self,PolicyError> {
        Ok(Self { policy: ClockPolicy::load(path)?, active:false,
            raw:[0.;14], filtered:[0.;NUM_JOINTS], phase_tick:0,
            station: Station::default(),
            weights: serde_json::from_str(include_str!("march_weights.json"))
                .map_err(|e| PolicyError::Inference(format!("march weights: {e}")))? })
    }
    pub fn clear(&mut self) {
        self.active=false;
        ACTIVE.store(false,std::sync::atomic::Ordering::Relaxed);
    }
    pub fn last_action(&self) -> [f32;14] { self.raw }
    pub fn feedback(&self) -> [f32; 3] { self.station.feedback }
    pub fn start(&mut self, from:[f64;NUM_JOINTS], raw:[f32;14]) {
        self.raw=raw;
        self.filtered=from;
        self.phase_tick=0;
        self.station=Station::default();
        self.active=true;
        ACTIVE.store(true,std::sync::atomic::Ordering::Relaxed);
    }
    pub fn tick(&mut self, sensors:&Sensors, odom:[f64;3]) -> Result<[f64;NUM_JOINTS],PolicyError> {
        let mut obs=observation(sensors, &self.raw, f64::from(self.phase_tick)/50.);
        obs[48..51].copy_from_slice(&self.station.update(odom, &self.weights)?);
        if !obs.iter().all(|v| v.is_finite()) {
            return Err(PolicyError::Inference("march: invalid sensor input".into()));
        }
        let raw=self.policy.infer(&obs)?;
        for i in 0..14 {
            let joint=slot(i);
            let alpha=if (5..9).contains(&joint) {0.5} else {0.7};
            let target=HOME[i]+f64::from(raw[i]);
            self.filtered[joint]=alpha*target+(1.-alpha)*self.filtered[joint];
        }
        self.raw=raw;
        // 50 Hz control and a 0.60 s gait give exactly 30 ticks per cycle.
        self.phase_tick=(self.phase_tick+1)%30;
        Ok(self.filtered)
    }
}
pub fn observation(s:&Sensors,raw:&[f32;14],t:f64)->[f32;63] {
    let mut x=[0f32;63];
    for i in 0..3 {x[i]=s.imu.gyro[i] as f32;x[3+i]=s.imu.gravity[i] as f32;}
    for i in 0..14 {let j=slot(i);x[6+i]=(s.positions[j]-HOME[i]) as f32;x[20+i]=s.velocities[j] as f32;x[34+i]=raw[i];}
    // Twist, head and body commands are zero in this in-place experiment.
    let angle=std::f64::consts::TAU*HZ*t;
    x[61]=angle.sin() as f32;x[62]=angle.cos() as f32;x
}
#[cfg(test)]
mod tests {
 use super::*;
 #[test] fn rotated_displacement_and_heading_wrap_match_training_reference() {
    let weights: Weights = serde_json::from_str(include_str!("march_weights.json")).unwrap();
    let mut station = Station::default();
    let trace = [
        ([2., -1., 3.12], [0., 0., 0.]),
        ([2.02, -0.99, -3.13], [-0.0187666, -0.00906634, 0.00674066]),
        ([2.07, -1.03, -3.01], [-0.07835426, 0.02768038, 0.03740093]),
        ([1.96, -1.01, 3.07], [-0.03729552, 0.03777508, 0.02482484]),
    ];
    for (odom, expected) in trace {
        let actual = station.update(odom, &weights).unwrap();
        assert!(actual.iter().zip(expected).all(|(a, e)| (a-e).abs() < 1e-6));
    }
    assert!(station.update([0., 0., f64::NAN], &weights).is_err());
 }
 #[test] fn model_home_and_mouth_mapping_are_exact() {
    let mut s=Sensors::default();for i in 0..14{s.positions[slot(i)]=HOME[i];s.velocities[slot(i)]=i as f64;}
    s.positions[9]=99.;let x=observation(&s,&[0.25;14],0.);
    assert!(x[6..20].iter().all(|v|*v==0.));assert_eq!(&x[34..48],&[0.25;14]);
    assert_eq!(x[20+9],9.);assert_eq!(&x[48..61],&[0.;13]);assert_eq!(&x[61..],&[0.,1.]);
 }
 #[test] fn full_cycle_and_quarter_cycle_match_selected_hypothesis() {
    let s=Sensors::default();let a=observation(&s,&[0.;14],0.15);let b=observation(&s,&[0.;14],0.6);
    assert!((a[61]-1.).abs()<1e-6&&a[62].abs()<1e-6);assert!(b[61].abs()<1e-6&&(b[62]-1.).abs()<1e-6);
 }
 #[test] fn raw_encoder_is_visible_outside_provisional_model_range() {
    let mut s=Sensors::default();
    s.positions[1]=-1.0;
    assert!((observation(&s,&[0.;14],0.)[7] as f64 - (-1.0-HOME[1])).abs()<1e-6);
 }
}
