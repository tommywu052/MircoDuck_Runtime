use duck_control::model::{MOUTH_INDEX, NUM_JOINTS};
use duck_control::obs::Observation;
use duck_control::policy::{Net, Policy, PolicyError, PolicyPaths};
use sha2::{Digest, Sha256};
use std::ffi::{c_int, c_void};
use std::path::{Path, PathBuf};
use std::ptr::NonNull;
use std::sync::atomic::{AtomicUsize, Ordering};
pub const PROFILE: &str = "30be67e208cedd12ed2f0a0d6a1c5efc00ddbe8d22f581a328f39b6ad502eec0";
const HOME: [f64; 14] = [
    -0.007669903939428124,
    -0.07823302018216749,
    -0.45866025557780654,
    -0.003067961575771161,
    0.45405831321414963,
    0.3558835427894689,
    0.3436116964863838,
    0.0015339807878858025,
    0.003067961575771161,
    0.009203884727313927,
    0.08283496254582445,
    0.45866025557780654,
    0.003067961575771161,
    -0.4525243324262642,
];
pub const SUPPORT_SIDE: &str = "right";
pub const LIFT_SIDE: &str = "left";
static LOADED: AtomicUsize = AtomicUsize::new(0);
pub fn loaded() -> bool {
    LOADED.load(Ordering::Acquire) > 0
}
type Callback = unsafe extern "C" fn(*mut c_void, *const f64, *mut f64) -> c_int;
unsafe extern "C" {
    fn catch_create(side: c_int) -> *mut c_void;
    fn catch_destroy(p: *mut c_void);
    fn catch_lower(p: *mut c_void);
    fn catch_step(
        p: *mut c_void,
        age: c_int,
        sensors: *const f64,
        joy: *const f64,
        previous: *const f64,
        infer: Callback,
        context: *mut c_void,
        out: *mut f64,
        phases: *mut c_int,
    ) -> c_int;
}
unsafe extern "C" fn infer(context: *mut c_void, x: *const f64, y: *mut f64) -> c_int {
    let result = std::panic::catch_unwind(std::panic::AssertUnwindSafe(|| {
        let data = unsafe { std::slice::from_raw_parts(x, 61) };
        let obs = Observation::from_raw(std::array::from_fn(|i| data[i] as f32))?;
        let actor = unsafe { &mut *context.cast::<Policy>() };
        let raw = actor.infer(&obs, Net::Walk).ok()?;
        if !raw.iter().all(|v| v.is_finite()) {
            return None;
        }
        for (o, v) in unsafe { std::slice::from_raw_parts_mut(y, 14) }
            .iter_mut()
            .zip(raw)
        {
            *o = f64::from(v);
        }
        Some(())
    }));
    if matches!(result, Ok(Some(()))) { 0 } else { 1 }
}
fn actor(dir: &Path, name: &str, hash: &str) -> Result<Policy, String> {
    let path = dir.join(name);
    let data = std::fs::read(&path).map_err(|e| e.to_string())?;
    if Sha256::digest(data)
        .iter()
        .map(|b| format!("{b:02x}"))
        .collect::<String>()
        != hash
    {
        return Err(format!("invalid {name} SHA-256"));
    }
    Policy::load(
        &PolicyPaths {
            walk: path,
            ..Default::default()
        },
        0.,
    )
    .map_err(|e| e.to_string())
}
struct Session(NonNull<c_void>);
// One controller owns the state. The control loop serializes every call.
unsafe impl Send for Session {}
impl Drop for Session {
    fn drop(&mut self) {
        unsafe { catch_destroy(self.0.as_ptr()) }
    }
}
pub struct Catch {
    pub last_phase: Option<[i32; 4]>,
    flame: Policy,
    joy: Policy,
    state: Option<Session>,
    joy_raw: [f32; 14],
    side: usize,
    age: i32,
}
impl Drop for Catch {
    fn drop(&mut self) {
        LOADED.fetch_sub(1, Ordering::AcqRel);
    }
}
impl Catch {
    pub fn load() -> Option<Self> {
        let dir = PathBuf::from(std::env::var_os("DUCK1_CATCH_PROFILE")?);
        let loaded = (|| {
            Ok::<_, String>((
                actor(
                    &dir,
                    "settle.onnx",
                    "9f7e3bcb30cff9b9e000fbe06d5d18e7fe1063d3017fb93cdf6335c34b0b7715",
                )?,
                actor(
                    &dir,
                    "joy.onnx",
                    "783951c98a745a80994abad3dc18681916648c7012a51dc0fe34732edc3d48c4",
                )?,
            ))
        })();
        match loaded {
            Ok((flame, joy)) => {
                LOADED.fetch_add(1, Ordering::AcqRel);
                Some(Self {
                    last_phase: None,
                    flame,
                    joy,
                    state: None,
                    joy_raw: [0.; 14],
                    side: 0,
                    age: 0,
                })
            }
            Err(error) => {
                tracing::error!(%error,"Flamingo candidate unavailable");
                None
            }
        }
    }
    pub fn active(&self) -> bool {
        self.state.is_some()
    }
    pub fn reset(&mut self) {
        self.state = None;
        self.age = 0;
    }
    pub fn lower(&mut self) {
        if let Some(ref s) = self.state {
            unsafe { catch_lower(s.0.as_ptr()) }
        }
    }
    pub fn start(&mut self, last: [f32; 14]) -> Result<(), &'static str> {
        if self.active() {
            return Err("already active");
        }
        self.state = Some(Session(
            NonNull::new(unsafe { catch_create(0) })
                .ok_or("cannot initialize Flamingo")?,
        ));
        self.last_phase = None;
        self.side = 0;
        self.age = 0;
        self.joy_raw = last;
        Ok(())
    }
    pub fn tick(
        &mut self,
        s: &duck_control::Sensors,
        previous: [f64; NUM_JOINTS],
    ) -> Result<([f64; NUM_JOINTS], [f32; 14], &'static str), PolicyError> {
        let err = |m: &str| PolicyError::Inference(m.to_owned());
        let handle = self
            .state
            .as_ref()
            .ok_or_else(|| err("inactive Flamingo"))?
            .0;
        let mut obs = [0.; 61];
        obs[..3].copy_from_slice(&s.imu.gyro);
        obs[3..6].copy_from_slice(&s.imu.gravity);
        let mut prev = [0.; 14];
        for j in 0..14 {
            let k = if j < MOUTH_INDEX { j } else { j + 1 };
            obs[6 + j] = s.positions[k] - HOME[j];
            obs[20 + j] = s.velocities[k];
            prev[j] = previous[k];
            obs[34 + j] = f64::from(self.joy_raw[j]);
        }
        let input = Observation::from_raw(obs.map(|v| v as f32))
            .ok_or_else(|| err("invalid Joy observation"))?;
        let raw = self.joy.infer(&input, Net::Walk)?;
        let jt: [f64; 14] = std::array::from_fn(|j| {
            let a = if (5..9).contains(&j) { 0.5 } else { 0.7 };
            a * (HOME[j] + f64::from(raw[j])) + (1. - a) * prev[j]
        });
        let mut out = [0.; 14];
        let mut phase = [0; 4];
        let age = self.age;
        let code = unsafe {
            catch_step(
                handle.as_ptr(),
                age,
                obs.as_ptr(),
                jt.as_ptr(),
                prev.as_ptr(),
                infer,
                (&mut self.flame as *mut Policy).cast(),
                out.as_mut_ptr(),
                phase.as_mut_ptr(),
            )
        };
        if code != 0 {
            self.reset();
            return Err(err("Flamingo rejected tick"));
        }
        self.last_phase = Some(phase);
        self.age += 1;
        self.joy_raw = raw;
        let left = self.side == 0;
        let label = if age >= phase[1] {
            self.reset();
            "stand"
        } else if age >= phase[0] {
            if left {
                "flamingo_lower_left"
            } else {
                "flamingo_lower_right"
            }
        } else if age < 27 {
            "flamingo_prepare"
        } else if left {
            "flamingo_lift_left"
        } else {
            "flamingo_lift_right"
        };
        let mut target = previous;
        for j in 0..14 {
            target[if j < MOUTH_INDEX { j } else { j + 1 }] = out[j];
        }
        Ok((target, raw, label))
    }
}
