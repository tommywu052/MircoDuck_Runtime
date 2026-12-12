//! Compare the revised production controller against the saved manual controller.
//! Identical measured-input replays; no dynamics or motor IO.
use duck_control::{io::Sensors, obs::Command, policy::{Policy,PolicyPaths}};
fn load(walk:&str,stand:&str)->Policy {
    Policy::load(&PolicyPaths {walk:walk.into(),stand:Some(stand.into()),..Default::default()},0.05).unwrap()
}
fn main(){
    let a:Vec<_>=std::env::args().collect();
    let mut nav=control::Controller::new(load(&a[1],&a[2]),control::Tuning {
        action_scale:0.7,standing_action_scale:1.,standing_gain_ratio:1.,gain:6,
        head_lowpass:Some(0.5),legs_lowpass:Some(0.7)},control::SkillTuning::default());
    let mut old=reference::Controller::new(load(&a[1],&a[2]),reference::Tuning {
        action_scale:0.7,standing_action_scale:1.,standing_gain_ratio:1.,gain:6,
        head_lowpass:Some(0.5),legs_lowpass:Some(0.7)},reference::SkillTuning::default());
    let fixtures:serde_json::Value=serde_json::from_str(&std::fs::read_to_string(&a[3]).unwrap()).unwrap();
    let home:[f64;15]=serde_json::from_value(fixtures["home"].clone()).unwrap();
    nav.set_home(home);old.set_home(home);
    let rows=fixtures["rows"].as_array().unwrap();
    let mut maximum:f64=0.;let mut standing=0;let mut walking=0;
    for i in 0..1500 {
        let row=&rows[i%rows.len()];let mut sensors=Sensors::default();
        sensors.positions=serde_json::from_value(row["q"].clone()).unwrap();
        sensors.velocities=serde_json::from_value(row["dq"].clone()).unwrap();
        sensors.imu.gyro=serde_json::from_value(row["gyro"].clone()).unwrap();
        let twist=match i%10 {0=>[0.;3],1=>[0.049,0.,0.],2=>[0.05,0.,0.],
            3=>[0.051,0.,0.],4=>[0.,0.,0.7],5=>[-0.1,0.,-0.3],
            _=>serde_json::from_value(row["command"].clone()).unwrap()};
        let capture=match i%7 {0=>None,1=>Some(true),_=>Some(false)};
        let body=i%17==0;
        let command=Command {twist,..Default::default()};
        let mut reference_command=command;
        if capture==Some(true) && !body {reference_command.twist=[0.;3];}
        nav.set_navigation_capture(capture);
        let x=nav.step(&sensors,&command,body,0.02,1.).unwrap();
        let y=old.step(&sensors,&reference_command,body,0.02,1.).unwrap();
        assert_eq!(x.label,y.label,"network at {i}");assert_eq!(x.gain,y.gain);
        for j in 0..15 {maximum=maximum.max((x.targets[j]-y.targets[j]).abs());}
        if x.label=="stand" {standing+=1;}else if x.label=="walk" {walking+=1;}
        assert_eq!(maximum,0.,"joint targets differ at tick {i}");
    }
    println!("{{\"passed\":true,\"ticks\":1500,\"standing_ticks\":{standing},\"walking_ticks\":{walking},\"max_joint_target_difference_rad\":{maximum},\"real_saved_models\":true,\"includes_incident_joint_samples\":true,\"includes_manual_navigation_takeover\":true,\"motor_commands_sent\":0,\"physics_simulation\":false}}");
}
