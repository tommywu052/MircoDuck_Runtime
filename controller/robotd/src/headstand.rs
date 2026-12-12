use duck_control::obs::Observation;
use duck_control::policy::{Net, Policy, PolicyError, PolicyPaths};
use std::{path::Path, sync::atomic::AtomicBool, time::Instant};

#[path="sustain_guard.rs"] pub mod sustain_guard;

pub static LOADED: AtomicBool = AtomicBool::new(false);

pub static CAPTURE_LOADED: AtomicBool = AtomicBool::new(false);

pub struct Headstand {
    capture: Option<duck_control::policy::shell_capture::Capture>,
    use_capture: bool,
    actors: Policy,
    crown: crate::crown_board::Crown,
    use_crown: bool,
    sustain: Option<sustain_guard::Guard>,
    brake: Option<crate::state_brake::Brake>,
    started: Option<Instant>,
    tick: u16,
    handoff: Option<u16>,
}

impl Headstand {
    pub fn load(dir: &Path) -> Result<Self, PolicyError> {
        let paths = PolicyPaths {
            walk: dir.join("transition133.onnx"),
            stand: Some(dir.join("handstand_db_5000.onnx")),
            roulade: Some(dir.join("roulade.onnx")),
            ..Default::default()
        };
        let capture = duck_control::policy::shell_capture::Capture::load()
            .map_err(|err| tracing::warn!(%err, "headstand capture unavailable")).ok();
        let model = Self { capture, use_capture: false, crown:crate::crown_board::Crown::load(dir)?,use_crown:false,sustain:None,brake: None, actors: Policy::load(&paths, 0.)?, started: None, tick: 0, handoff: None };
        CAPTURE_LOADED.store(model.capture.is_some(), std::sync::atomic::Ordering::Relaxed);
        Ok(model)
    }

    pub fn start(&mut self, brake: bool, crown:bool) {
        self.sustain=None;
        self.use_capture=false;
        self.use_crown=crown; self.crown.reset();
        self.brake = brake.then(Default::default);
        self.started = Some(Instant::now());
        self.tick = 0;
        self.handoff = None;
    }

    pub fn start_sustain(&mut self) {
        self.start(true,true);
        self.sustain = Some(Default::default());
    }
    pub fn start_capture(&mut self) -> Result<(), &'static str> {
        self.capture.as_mut().ok_or("headstand capture unavailable")?.reset();
        self.start_sustain();
        self.use_capture = true;
        Ok(())
    }
    pub fn observe_support(&mut self, ns: u64, g: [f64;3], gyro: [f64;3], q: &[f64;15], imu_fresh: bool) {
        if let (Some(guard),Some(entry)) = (&mut self.sustain,self.handoff) {
            let k = self.tick-entry;
            if k >= 200 {
                let joints = std::array::from_fn(|i| q[if i<9 {i} else {i+1}]);
                guard.observe(k, ns, g, gyro, &joints, imu_fresh);
            }
        }
    }
    pub fn brake_strength(&self) -> f32 { self.brake.as_ref().map_or(0., |b| b.strength) }

    pub fn active(&self) -> bool { self.started.is_some() }
    pub fn clear(&mut self) {
        if let Some(guard) = self.sustain.take() {
            tracing::info!(extended=guard.extended,after_five_s=?guard.after_five_s(),
                           guard_reason=?guard.reason,"headstand_sustain ended");
        }
        self.started = None;
    }

    pub fn end_reason(&self) -> Option<&'static str> {
        if let Some(guard) = &self.sustain {
            if guard.reason.is_some() { return guard.reason; }
            if guard.extended { return None; }
        }
        if (self.sustain.is_none() && self.use_crown && self.handoff.is_some_and(|first|self.tick-first>=250)) || (!self.use_crown && self.tick>=275) { Some("trial complete") }
        else if self.handoff.is_none() && self.tick >= 100 { Some("native roll missed capture window") }
        else if self.started.is_some_and(|s| s.elapsed().as_secs_f32() > (if self.use_crown {7.5} else {5.8})) { Some("control deadline") }
        else { None }
    }

    pub fn step(&mut self, obs: &Observation, stand: &mut Policy) -> Result<([f32; 14], &'static str), PolicyError> {
        self.step_with_previous(obs, stand, None)
    }
    pub fn step_with_previous(&mut self, obs: &Observation, stand: &mut Policy, previous: Option<&[f64; 15]>)
        -> Result<([f32; 14], &'static str), PolicyError> {
        let x = obs.as_slice();
        let speed = x[..3].iter().map(|v| v*v).sum::<f32>().sqrt();
        let mut native_for_capture = None;
        let mut output = if self.tick < 50 {
            if self.tick >= 40 && (x[5] >= -0.9 || speed >= 1.5) {
                return Err(PolicyError::Inference("headstand: unstable before launch".into()));
            }
            (stand.infer(obs, Net::Stand)?, "hs_ready")
        } else {
            // Same forward crossing as eval_early133. At 50 Hz the minimum angle is
            // 131 degrees; a native roll normally crosses it on a sample around 133.
            if self.handoff.is_none() && self.tick < 100 && x[5] >= 0.656059 && x[5] < 0.94
                && x[3] > 0.12 && x[4].abs() < 0.42 && x[1] >= 1.5 {
                self.handoff = Some(self.tick);
                tracing::info!(tick=self.tick, angle_deg=(-x[5]).clamp(-1.,1.).acos().to_degrees(),
                    pitch=x[1], speed, "hs133 early handoff");
            }
            if let Some(first) = self.handoff {
                let beat = self.tick - first + 1;
                let mut action = self.actors.infer(obs, Net::Stand)?;
                if beat < 3 {
                    let transition = self.actors.infer(obs, Net::Walk)?;
                    let w = f32::from(beat) / 3.;
                    for (a, t) in action.iter_mut().zip(transition) { *a = t * (1.-w) + *a * w; }
                    (action, "hs_handoff")
                } else {
                    if (self.brake.is_none() && beat == 3) || (!self.use_crown && self.brake.is_some() && beat == 18) || (self.use_crown && !self.use_capture && beat == 27) { tracing::info!(tick=self.tick, "hs133 full donor control"); }
                    (action, "hs_balance")
                }
            } else {
                (self.actors.infer(obs, Net::Roulade)?, "hs_roll")
            }
        };
        if let Some(brake) = self.brake.as_mut() {
            if let Some(first) = self.handoff {
                let tick = self.tick - first;
                if tick < 17 {
                    let native = self.actors.infer(obs, Net::Roulade)?;
                    native_for_capture = Some(native);
                    brake.correct(tick, x, &native, &mut output.0);
                } else {
                    brake.strength = 0.;
                }
                output.1 = if tick < 2 { "hs_brake_mix" } else if tick < 17 { "hs_brake_support" } else { "hs_brake_balance" };
            } else {
                brake.observe(x[1]);
                output.1 = if self.tick < 50 { "hs_brake_ready" } else { "hs_brake_roll" };
            }
        }
        if self.use_crown {
            if let Some(first)=self.handoff {
                let t=self.tick-first;
                self.crown.correct(t,obs,&mut self.actors,&mut output.0)?;
                output.1=if t<17 {"hs_crown_entry"} else if t<26 {"hs_crown_late"} else {"hs_crown_balance"};
            } else {output.1=if self.tick<50 {"hs_crown_ready"} else {"hs_crown_roll"};}
        }
        if self.use_capture && let Some(entry) = self.handoff {
            let t = self.tick - entry;
            if (8..=40).contains(&t) {
                let target = previous.ok_or_else(|| PolicyError::Inference("capture missing prior target".into()))?;
                let prior = std::array::from_fn(|i| target[if i < 9 { i } else { i + 1 }] as f32);
                let native = match native_for_capture {
                    Some(a) => a,
                    None => self.actors.infer(obs, Net::Roulade)?,
                };
                let capture = self.capture.as_mut().ok_or_else(|| PolicyError::Inference("capture missing".into()))?;
                output.0 = capture.apply(t, x, &native, &output.0, &prior)?;
                if t == 8 {
                    tracing::info!(tick=t, armed=capture.armed, side_deg=x[4].clamp(-0.995,0.995).asin().to_degrees(),
                                   forward_rad_s=x[1], "headstand_capture gate");
                } else if t == 26 {
                    tracing::info!(tick=t, armed=capture.armed, "headstand_capture author base");
                }
            } else if t == 41 {
                tracing::info!(tick=t, "headstand_capture author only");
            }
        }
        if !output.0.iter().all(|v| v.is_finite()) {
            return Err(PolicyError::Inference("headstand: invalid action".into()));
        }
        if let Some(guard) = &self.sustain {
            output.1 = match (self.handoff, guard.extended) {
                (_, true) => "hs_sustain_extended",
                (Some(e), _) if self.tick-e < 17 => "hs_sustain_entry",
                (Some(e), _) if self.tick-e < 26 => "hs_sustain_late",
                (Some(_), _) => "hs_sustain_balance",
                (None, _) if self.tick < 50 => "hs_sustain_ready",
                _ => "hs_sustain_roll",
            };
        }
        if self.use_capture {
            output.1 = match self.handoff {
                None if self.tick < 50 => "hs_capture_ready",
                None => "hs_capture_roll",
                Some(_) if self.sustain.as_ref().is_some_and(|g| g.extended) => "hs_capture_extended",
                Some(e) if self.tick - e < 8 => "hs_capture_entry",
                Some(e) if self.tick - e <= 40 && self.capture.as_ref().is_some_and(|c| c.armed) => "hs_capture_correct",
                Some(e) if self.tick - e <= 40 => "hs_capture_passthrough",
                Some(_) => "hs_capture_balance",
            };
        }
        // Extended donor inference runs indefinitely. All transition windows have ended.
        self.tick = self.tick.saturating_add(1);
        Ok(output)
    }
}
