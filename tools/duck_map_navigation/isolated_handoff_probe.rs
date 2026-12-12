//! Run the production Controller and all three real models without physical IO.
use duck_control::{io::Sensors, obs::{Command, Observation, ACTION_LEN},
    policy::{Policy, PolicyPaths, Net}, model::{DEFAULT_POSITION, MOUTH_INDEX}};

const HEAD_JOINTS:std::ops::Range<usize>=5..9;
fn load(walk: &str, stand: &str, navigation: Option<&str>) -> Policy {
    let mut p=Policy::load(&PolicyPaths {walk:walk.into(),stand:Some(stand.into()),..Default::default()},0.05).unwrap();
    if let Some(path)=navigation {p.load_navigation(std::path::Path::new(path)).unwrap();}
    p
}
fn controller(p:Policy)->control::Controller {
    control::Controller::new(p,control::Tuning {action_scale:0.7, standing_action_scale:1.,
        standing_gain_ratio:1., gain:6, head_lowpass:Some(0.5),legs_lowpass:Some(0.7),
        ..Default::default()},control::SkillTuning::default())
}
fn main(){
    let args:Vec<_>=std::env::args().collect();
    let (manual,stand,nav)=(&args[1],&args[2],&args[3]);
    let mut dual=controller(load(manual,stand,Some(nav)));
    let mut reference=controller(load(manual,stand,None));
    let mut sensors=Sensors::default();sensors.positions=DEFAULT_POSITION;
    let mut maximum:f64=0.;
    for i in 0..300 {
        let command=Command {twist:match i%5 {0=>[0.;3],1=>[0.1,0.,0.],2=>[0.1,0.02,0.3],3=>[-0.1,0.,-0.3],_=>[0.,0.,0.7]},..Default::default()};
        sensors.imu.gyro=[0.01*(i as f64).sin(),0.02,0.];
        dual.set_navigation_capture(None);
        let a=dual.step(&sensors,&command,false,0.02,1.).unwrap();
        let b=reference.step(&sensors,&command,false,0.02,1.).unwrap();
        assert_eq!(a.label,b.label);assert_eq!(a.gain,b.gain);
        for j in 0..15 {maximum=maximum.max((a.targets[j]-b.targets[j]).abs());}
        assert!(!dual.navigation_model_active());
    }
    assert_eq!(maximum,0.,"manual commands must remain numerically identical");
    let command=Command{twist:[0.1,0.,0.2],..Default::default()};
    dual.set_navigation_capture(Some(false));
    let nav_step=dual.step(&sensors,&command,false,0.02,1.).unwrap();
    assert!(dual.navigation_model_active());assert_eq!(nav_step.label,"walk");
    let observation=Observation::build(&sensors.imu,&sensors.positions,&sensors.velocities,
        &DEFAULT_POSITION,&[0.;ACTION_LEN],&command);
    let mut nav_reference=load(manual,stand,Some(nav));
    let offsets=Observation::scatter_action(&nav_reference.infer_navigation(&observation).unwrap());
    for j in 0..15 {
        let alpha=if HEAD_JOINTS.contains(&j){0.5}else if j==MOUTH_INDEX{1.}else{0.7};
        let expected=alpha*(DEFAULT_POSITION[j]+0.7*offsets[j])+(1.-alpha)*sensors.positions[j];
        assert!((nav_step.targets[j]-expected).abs()<1e-10);
    }
    // A manual command atomically clears the flag; its first tick must use the
    // original model with reset action feedback and measured filter anchor.
    dual.set_navigation_capture(None);
    let take=dual.step(&sensors,&command,false,0.02,1.).unwrap();
    assert!(!dual.navigation_model_active());
    let mut manual_reference=load(manual,stand,None);
    let offsets=Observation::scatter_action(&manual_reference.infer(&observation,Net::Walk).unwrap());
    for j in 0..15 {
        let alpha=if HEAD_JOINTS.contains(&j){0.5}else if j==MOUTH_INDEX{1.}else{0.7};
        let expected=alpha*(DEFAULT_POSITION[j]+0.7*offsets[j])+(1.-alpha)*sensors.positions[j];
        assert!((take.targets[j]-expected).abs()<1e-10);
    }
    dual.set_navigation_capture(Some(false));
    assert_eq!(dual.step(&sensors,&Command::default(),false,0.02,1.).unwrap().label,"walk");
    dual.set_navigation_capture(Some(true));
    assert_eq!(dual.step(&sensors,&command,false,0.02,1.).unwrap().label,"stand");
    assert!(!dual.navigation_model_active());
    dual.set_navigation_capture(Some(false));
    assert_eq!(dual.step(&sensors,&command,true,0.02,1.).unwrap().label,"stand");
    assert!(!dual.navigation_model_active());
    dual.reset();assert!(!dual.navigation_model_active());
    let mut absent=controller(load(manual,stand,None));absent.set_navigation_capture(Some(false));
    assert_eq!(absent.step(&sensors,&Command::default(),false,0.02,1.).unwrap().label,"stand");
    assert!(!absent.navigation_model_active());
    println!("{{\"passed\":true,\"manual_comparison_ticks\":300,\"manual_maximum_target_difference\":{maximum},\"real_models\":true,\"candidate_selection_verified\":true,\"manual_takeover_verified\":true,\"motor_commands_sent\":0,\"physics_simulation\":false}}");
}
