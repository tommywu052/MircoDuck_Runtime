//! JSON-lines offline/stdio adapter. It cannot connect to or command a robot.
use std::io::{self, BufRead, Write};
use duck_point_trial::{Sample, Trial};
use odometry::Odometry;
use serde::Deserialize;

#[derive(Deserialize)]
struct Packet {
    t:f64, now:f64, q:Option<[f64;15]>, quat_wxyz:Option<[f64;4]>,
    position:Option<[f64;3]>, yaw:Option<f64>,
    healthy:bool, ready:bool, manual_override:bool,
}
fn main()->Result<(),Box<dyn std::error::Error>> {
    let args:Vec<_>=std::env::args().collect();
    let distance=args.get(1).map(|s|s.parse()).transpose()?.unwrap_or(0.5);
    let anchors=args.get(2).map(String::as_str).unwrap_or("alpha16");
    let mut odom=match anchors {"alpha16"=>Odometry::alpha(),"v15"=>Odometry::alpha_with(&odometry::V15),_=>return Err("Unknown anchors".into())};
    let speed=args.get(3).map(|s|s.parse()).transpose()?.unwrap_or(0.12);
    let mut trial=Trial::with_speed(distance,speed)?;
    let mut stdout=io::stdout().lock();
    if args.get(4).map(String::as_str)==Some("hello") {
        writeln!(stdout,"{{\"event\":\"ready\"}}")?;stdout.flush()?;
    }
    for line in io::stdin().lock().lines() {
        let p:Packet=serde_json::from_str(&line?)?;
        let (position,yaw)=if let (Some(q),Some(quat))=(p.q,p.quat_wxyz) {
            if !q.iter().chain(quat.iter()).all(|v|v.is_finite()) || (quat.iter().map(|x|x*x).sum::<f64>()-1.).abs()>0.02 {return Err("Invalid sensor input".into());}
            odom.update(&q,quat);(odom.position(),odom.yaw())
        } else {(p.position.ok_or("Missing position")?,p.yaw.ok_or("Missing yaw")?)};
        let result=trial.step(Sample{t:p.t,now:p.now,position,yaw,healthy:p.healthy,ready:p.ready,manual_override:p.manual_override});
        writeln!(stdout,"{}",serde_json::json!({"position":position,"yaw":yaw,"control":result}))?;
        stdout.flush()?;
    }
    Ok(())
}
