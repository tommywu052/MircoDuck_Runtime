//! Offline boundary test: MuJoCo rays enter the deployed adapter and official projector.
//! Ground-truth hit labels are used only for scoring, never for classification.
#[path = "../src/stationary.rs"]
#[allow(dead_code)]
mod stationary;
use std::{fs::File, io::{BufRead, BufReader}};
use kinematics::Quat;
use maploc::{input::DepthFrame, project::{ProjectConfig, Projector}};
use serde_json::{Value,json};

fn main() -> Result<(),Box<dyn std::error::Error>> {
    let path=std::env::args().nth(1).ok_or("cases.jsonl")?;
    for line in BufReader::new(File::open(path)?).lines() {
        let v:Value=serde_json::from_str(&line?)?;
        let mut state:duck_ipc_proto::RobotState=serde_json::from_value(v["state"].clone())?;
        let mut adapter=stationary::Adapter::new();
        let mut d=stationary::Diagnostics { excluded_zones:serde_json::from_value(v["excluded_zones"].clone())?, ..Default::default() };
        let mut sample=None;
        for i in 0..40 {
            state.t=1.0+i as f64*0.02;
            sample=adapter.convert(&state,1_000_000_000+i*20_000_000,false,&mut d);
        }
        let sample=sample.ok_or("adapter rejected state")?;
        if !d.ready {return Err(format!("case {} did not settle",v["id"]).into());}
        let mut frame=DepthFrame { t_ns:1_790_000_000,
            distance_mm:serde_json::from_value(v["distance_mm"].clone())?,
            status:serde_json::from_value(v["status"].clone())? };
        if !d.accept_depth(frame.t_ns,1_800_000_000){return Err("depth rejected".into());}
        d.mask_depth(&mut frame);
        let offset=v["estimate_pitch_offset_deg"].as_f64().unwrap_or(0.).to_radians();
        let projector=Projector::new(ProjectConfig { pitch_offset_rad:offset,..Default::default() });
        let sensor=sample.trunk_pose()*sample.tof_in_trunk;
        let true_pos:[f64;3]=serde_json::from_value(v["nominal_sensor_pos"].clone())?;
        let true_q:[f64;4]=serde_json::from_value(v["nominal_sensor_quat"].clone())?;
        let mq=Quat::new(true_q[0],true_q[1],true_q[2],true_q[3]);
        let pos_err=sensor.pos.iter().zip(true_pos).map(|(a,b)|(a-b).abs()).fold(0.,f64::max);
        let axis_err=[[1.,0.,0.],[0.,1.,0.],[0.,0.,1.]].iter().flat_map(|axis|sensor.quat.rotate(*axis).into_iter().zip(mq.rotate(*axis)).map(|(a,b)|(a-b).abs())).fold(0.,f64::max);
        let mut rows=Vec::new();
        for zone in 0..64 {
            let mut isolated=frame.clone();isolated.status.fill(0);isolated.status[zone]=frame.status[zone];
            let out=projector.project(&isolated,&sample);
            let label=if !out.hits.is_empty(){"obstacle"}else if out.n_used>0{"floor"}else{"excluded"};
            rows.push(json!({"zone":zone,"label":label,"hit_xy":out.hits.first(),"free_runs":out.free.len()}));
        }
        let out=projector.project(&frame,&sample);
        println!("{}",json!({"id":v["id"],"group":v["group"],"scene":v["scene"],
            "sensor_position_parity_m":pos_err,"sensor_axis_parity":axis_err,
            "sensor_pos":sensor.pos,"floor":out.n_used-out.hits.len(),"obstacles":out.hits.len(),"zones":rows}));
    }
    Ok(())
}
