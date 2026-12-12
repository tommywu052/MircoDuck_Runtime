//! Offline entry point to the actual daemon scheduler. No hardware IO.
#[path = "../src/control.rs"]
mod control;
#[path = "../src/flamingo_catch.rs"]
mod flamingo_catch;
use duck_control::policy::{Policy, PolicyPaths};
use duck_control::{Command, ImuData, Sensors};
use serde::Deserialize;
use std::{
    io::{self, BufRead, Write},
    path::PathBuf,
};

#[derive(Deserialize)]
struct Config {
    bundle: Option<PathBuf>,
    walk: PathBuf,
    stand: Option<PathBuf>,
    sitstand: Option<PathBuf>,
    ground_pick: Option<PathBuf>,
    kick_right: Option<PathBuf>,
    roulade: Option<PathBuf>,
    home: [f64; 15],
}
#[derive(Deserialize)]
struct Input {
    q: [f64; 15],
    qd: [f64; 15],
    gyro: [f64; 3],
    gravity: [f64; 3],
    #[serde(default)]
    twist: [f64; 3],
    #[serde(default)]
    head: [f64; 4],
    #[serde(default)]
    body: [f64; 3],
    #[serde(default)]
    body_active: bool,
    dt: f64,
    request: Option<String>,
}
fn main() -> Result<(), Box<dyn std::error::Error>> {
    let path = std::env::args().nth(1).ok_or("config JSON required")?;
    let config: Config = serde_json::from_slice(&std::fs::read(path)?)?;
    let paths = PolicyPaths {
        walk: config.walk,
        stand: config.stand,
        sitstand: config.sitstand,
        ground_pick: config.ground_pick,
        kick_right: config.kick_right,
        roulade: config.roulade,
        ..Default::default()
    };
    let policy = Policy::load(&paths, 0.05)?;
    let mut controller = control::Controller::new(
        policy,
        control::Tuning {
            gain: 6,
            action_scale: 0.7,
            standing_gain_ratio: 1.0,
            ..Default::default()
        },
        control::SkillTuning::default(),
    );
    controller.set_home(config.home);
    if let Some(bundle) = config.bundle {
        controller.load_soma(&bundle)?;
    }
    for line in io::stdin().lock().lines() {
        let i: Input = serde_json::from_str(&line?)?;
        let requested = match i.request.as_deref() {
            Some("flamingo_catch") => controller.start_catch(),
            Some("lower") => {
                controller.lower_catch();
                Ok(())
            }
            Some("bow") => controller.request_soma(Some(duck_control::soma::Motion::Bow)),
            Some("step") => controller.request_soma(Some(duck_control::soma::Motion::Step)),
            Some("stop") => controller.request_soma(None),
            Some("sit") => controller.sit_toggle().map(|_| ()),
            Some("pick") => controller.start_ground_pick(),
            Some("kick") => controller.start_kick(false),
            Some("roll") => controller.request_roulade().map(|_| ()),
            Some("reset") => {
                controller.reset();
                Ok(())
            }
            None => Ok(()),
            _ => return Err("unknown request".into()),
        };
        let s = Sensors {
            positions: i.q,
            velocities: i.qd,
            imu: ImuData {
                gyro: i.gyro,
                gravity: i.gravity,
                ..Default::default()
            },
            ..Default::default()
        };
        let command = Command {
            twist: i.twist,
            head: i.head,
            body: duck_control::obs::BodyPose {
                z: i.body[0],
                roll: i.body[1],
                pitch: i.body[2],
            },
        };
        let out = controller.step(&s, &command, i.body_active, i.dt, 1.0)?;
        println!(
            "{}",
            serde_json::json!({ "targets": out.targets, "label": out.label,
            "timing":controller.catch_timing(), "gain": out.gain, "busy": out.busy, "soma": controller.soma_telemetry(),
            "request_error": requested.err() })
        );
        io::stdout().flush()?;
    }
    Ok(())
}
