//! Native Controller + actual ONNX models; no RobotIo or IPC motor connection.
use duck_control::{io::Sensors, obs::Command, policy::{Policy, PolicyPaths}};

fn main() {
    let args: Vec<_> = std::env::args().collect();
    let policy = Policy::load(&PolicyPaths {
        walk: args[1].clone().into(), stand: Some(args[2].clone().into()),
        ..Default::default()
    }, 0.05).expect("load and warm candidate walker + saved stand");
    let mut controller = control::Controller::new(policy, control::Tuning {
        action_scale: 0.7, standing_action_scale: 1.0, standing_gain_ratio: 1.0,
        gain: 6, ..Default::default()
    }, control::SkillTuning::default());
    let mut sensors = Sensors::default();
    sensors.positions = duck_control::model::DEFAULT_POSITION;
    let cases = [
        (None, [0., 0., 0.], false, "stand"),
        (Some(false), [0.01, 0., 0.], false, "walk"),
        (Some(false), [0., 0., 0.], false, "walk"),
        (Some(true), [0.013, 0., 0.03], false, "stand"),
        (None, [0.1, 0., 0.], false, "walk"),
        (None, [0., 0., 0.], false, "stand"),
        (Some(false), [0.1, 0., 0.], true, "stand"),
    ];
    for (capture, twist, body, expected) in cases {
        controller.set_navigation_capture(capture);
        let step = controller.step(&sensors, &Command { twist, ..Default::default() }, body, 0.02, 1.).unwrap();
        assert_eq!(step.label, expected);
        assert!(step.targets.iter().all(|v| v.is_finite()));
        assert_eq!(step.gain, 6);
    }
    controller.set_navigation_capture(Some(false));
    controller.reset();
    assert_eq!(controller.step(&sensors, &Command::default(), false, 0.02, 1.).unwrap().label, "stand");
    println!("{{\"passed\":true,\"actual_native_controller\":true,\"actual_onnx_models\":true,\"cases\":8,\"motor_commands_sent\":0,\"physics_simulation\":false}}");
}
