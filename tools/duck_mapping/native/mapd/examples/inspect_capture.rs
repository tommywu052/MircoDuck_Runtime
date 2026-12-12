//! Offline projection diagnostics for received raw logs; no robot I/O.
#[path = "../src/stationary.rs"]
#[allow(dead_code)]
mod stationary;
use std::{fs::File,io::{BufRead,BufReader}};
use kinematics::tof::Reprojector;
use maploc::input::DepthFrame;
use serde_json::{Value,json};
fn median(v:&mut [f64])->Option<f64>{if v.is_empty(){None}else{v.sort_by(f64::total_cmp);Some(v[v.len()/2])}}
fn main()->Result<(),Box<dyn std::error::Error>>{
    let path=std::env::args().nth(1).ok_or("capture.jsonl")?;
    let pitch_offset_deg: f64=std::env::args().nth(3).map(|v|v.parse()).transpose()?.unwrap_or(0.);
    if !pitch_offset_deg.is_finite() || pitch_offset_deg.abs()>90. {return Err("invalid pitch offset".into());}
    let mut adapter=stationary::Adapter::new();let mut d=stationary::Diagnostics::default();
    if let Some(zones)=std::env::args().nth(2) {
        d.excluded_zones=zones.split(',').map(str::parse::<u8>).collect::<Result<Vec<_>,_>>()?;
        if d.excluded_zones.iter().any(|i|*i>=64){return Err("zone must be in 0..64".into());}
        d.excluded_zones.sort_unstable();d.excluded_zones.dedup();
    }
    let rays=*Reprojector::alpha().beams();let mut heights:Vec<Vec<f64>>=vec![vec![];64];let mut ranges=heights.clone();
    let mut floor=0;let mut obstacle=0;let mut overhead=0;let mut depths=0;let mut sensor_pitch=vec![];let mut sensor_z=vec![];
    for line in BufReader::new(File::open(path)?).lines(){
        let row:Value=serde_json::from_str(&line?)?;let now=row["received_ns"].as_u64().ok_or("received_ns")?;let value=&row["value"];
        if row["kind"]=="robot" {
            let s:duck_ipc_proto::RobotState=serde_json::from_value(value.clone())?;
            adapter.convert(&s,now,value["safety"]["stand_recovery"].as_bool().unwrap_or(false),&mut d);
        } else if row["kind"]=="tof" {
            let mut frame=DepthFrame{t_ns:value["t_ns"].as_u64().ok_or("t_ns")?,
                distance_mm:serde_json::from_value(value["distance_mm"].clone())?,status:serde_json::from_value(value["status"].clone())?};
            depths+=1;if !d.accept_depth(frame.t_ns,now){continue;}
            d.mask_depth(&mut frame);
            let s=d.sample.ok_or("no state")?;let mut sensor=s.trunk_pose()*s.tof_in_trunk;
            sensor.quat=sensor.quat*kinematics::Quat::from_axis_angle([0.,1.,0.],pitch_offset_deg.to_radians());
            let aim=sensor.quat.rotate([1.,0.,0.]);sensor_pitch.push((-aim[2]).atan2(aim[0].hypot(aim[1])).to_degrees());sensor_z.push(sensor.pos[2]);
            for i in 0..64 {
                if ![5,9].contains(&frame.status[i])||frame.distance_mm[i]<=0 {continue;}
                let r=frame.distance_mm[i] as f64/1000./rays[i][0];if !(0.08..=2.).contains(&r){continue;}
                let beam=sensor.quat.rotate(rays[i]);let p=[sensor.pos[0]+r*beam[0],sensor.pos[1]+r*beam[1],sensor.pos[2]+r*beam[2]];
                let h=(p[0]-sensor.pos[0]).hypot(p[1]-sensor.pos[1]);
                heights[i].push(p[2]);ranges[i].push(frame.distance_mm[i] as f64);
                if p[2]>0.40 {overhead+=1;} else if p[2]<0.03+0.03*h {floor+=1;} else {obstacle+=1;}
            }
        }
    }
    let zones:Vec<Value>=(0..64).map(|i|json!({"row":i/8,"col":i%8,"valid":heights[i].len(),
        "median_height_m":median(&mut heights[i]),"median_distance_mm":median(&mut ranges[i])})).collect();
    println!("{}",serde_json::to_string_pretty(&json!({"note":"Offline reception-time projection with prior received state; not exact live worker replay or calibration truth",
        "pitch_offset_deg":pitch_offset_deg,"excluded_zones":d.excluded_zones,"frames":depths,"accepted_stationary_frames":d.depth_accepted,"floor_returns":floor,"obstacle_returns":obstacle,
        "overhead_returns":overhead,"median_sensor_height_m":median(&mut sensor_z),"median_sensor_down_pitch_deg":median(&mut sensor_pitch),"zones":zones}))?);
    Ok(())
}
