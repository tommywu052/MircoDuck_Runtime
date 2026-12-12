//! Hardware-free JSONL adapter. Positions already use the selected UI origin.
use std::io::{self,BufRead,Write};
use duck_point_trial::{Sample,point::Point};
use serde::Deserialize;
#[derive(Deserialize)] struct Packet {
    t:f64, now:f64, position:[f64;3], yaw:f64, healthy:bool, ready:bool, manual_override:bool,
}
fn main()->Result<(),Box<dyn std::error::Error>> {
    let a:Vec<String>=std::env::args().collect();
    let mut nav=Point::new([a.get(1).ok_or("x")?.parse()?,a.get(2).ok_or("y")?.parse()?],0.2)?;
    let mut out=io::stdout().lock();writeln!(out,"{{\"event\":\"ready\"}}")?;out.flush()?;
    for line in io::stdin().lock().lines() {
        let p:Packet=serde_json::from_str(&line?)?;
        let result=nav.step(Sample{t:p.t,now:p.now,position:p.position,yaw:p.yaw,healthy:p.healthy,ready:p.ready,manual_override:p.manual_override});
        writeln!(out,"{}",serde_json::to_string(&result)?)?;out.flush()?;
    }
    Ok(())
}
