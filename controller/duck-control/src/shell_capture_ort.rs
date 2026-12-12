use super::{catching_ort_panics, ensure_runtime, GraphOptimizationLevel, PolicyError, Session, Value};

type Action = [f32; 14];

pub struct Capture {
    session: Session,
    delta: Action,
    pub armed: bool,
}

impl Capture {
    pub fn load() -> Result<Self, PolicyError> {
        ensure_runtime()?;
        catching_ort_panics(|| {
            let session = Session::builder()
                .and_then(|b| b.with_optimization_level(GraphOptimizationLevel::Level3))
                .and_then(|b| b.with_intra_threads(1))
                .and_then(|b| b.commit_from_memory(include_bytes!("stall-gated-transition.onnx")))
                .map_err(|e| PolicyError::Inference(format!("loading headstand capture: {e}")))?;
            let mut capture = Self { session, delta: [0.; 14], armed: false };
            let zero = [0.; 14];
            let mut obs = [0.; 61];
            obs[5] = -1.;
            capture.apply(8, &obs, &zero, &zero, &zero)?;
            capture.reset();
            Ok(capture)
        })
    }

    pub fn reset(&mut self) {
        self.delta = [0.; 14];
        self.armed = false;
    }

    pub fn apply(&mut self, tick: u16, obs: &[f32], native: &Action, base: &Action,
                 previous: &Action) -> Result<Action, PolicyError> {
        let err = |e| PolicyError::Inference(format!("headstand capture inference: {e}"));
        let vector = |v: &[f32]| Value::from_array(([1, v.len()], v.to_vec())).map_err(err);
        let x = vector(obs)?;
        let native = vector(native)?;
        let base = vector(base)?;
        let previous = vector(previous)?;
        let memory = vector(&self.delta)?;
        let time = vector(&[f32::from(tick)])?;
        let latch = Value::from_array(([1usize, 1], vec![self.armed])).map_err(err)?;
        let out = self.session.run(ort::inputs![
            "observation" => &x, "native_roll_action" => &native, "installed_action" => &base,
            "previous_filtered_target" => &previous, "previous_delta" => &memory,
            "tick" => &time, "previous_armed" => &latch
        ]).map_err(err)?;
        let invalid = || PolicyError::Inference("invalid headstand capture output".into());
        let action = |key: &str| -> Result<Action, PolicyError> {
            let value = out.get(key).ok_or_else(invalid)?;
            let (shape, data) = value.try_extract_tensor::<f32>().map_err(err)?;
            if shape.as_ref() != [1, 14] || !data.iter().all(|v| v.is_finite()) {
                return Err(invalid());
            }
            data.try_into().map_err(|_| invalid())
        };
        let next = action("action")?;
        let delta = action("next_delta")?;
        let (shape, armed) = out.get("next_armed").ok_or_else(invalid)?
            .try_extract_tensor::<bool>().map_err(err)?;
        if shape.as_ref() != [1, 1] || armed.len() != 1 {
            return Err(invalid());
        }
        self.delta = delta;
        self.armed = armed[0];
        Ok(next)
    }
}
