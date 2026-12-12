//! Offline replay of recorded visual candidates through the production fuser.
//! No robot IO, no ground truth, no counterfactual claim about physical motion.
use std::io::{self, BufRead, Write};
use serde::Deserialize;
use maploc::{mapper::{Mapper, MapperConfig, MetricObservation}, input::{StateSample, Activity}, se2::Pose2};
use kinematics::{Pose, Quat};

#[derive(Deserialize)]
struct Row { t_ns:u64, odom:Pose2, metric:Option<MetricObservation> }

fn main() {
    let path=std::env::args().nth(1).expect("saved map path required");
    let saved=serde_json::from_str(&std::fs::read_to_string(path).unwrap()).unwrap();
    let mut mapper=Mapper::resume(MapperConfig::default(),saved);
    mapper.set_localization_only(true);
    let mut session=None;
    let mut out=io::BufWriter::new(io::stdout());
    for line in io::stdin().lock().lines() {
        let row:Row=serde_json::from_str(&line.unwrap()).unwrap();
        mapper.on_state(StateSample{t_ns:row.t_ns,trunk_pos:[row.odom.x,row.odom.y,0.12],
            odom_yaw:row.odom.yaw,trunk_quat:Quat::IDENTITY,tof_in_trunk:Pose::IDENTITY,
            activity:Activity::default()});
        if session.is_none() {
            mapper.set_known_pose(Pose2::IDENTITY,row.t_ns).unwrap();
            mapper.set_localization_only(true);
            session=Some(mapper.begin_metric(row.t_ns,row.t_ns).unwrap()["session"].as_u64().unwrap());
        }
        let result=row.metric.map(|mut o|{
            o.session=session.unwrap();
            mapper.offer_metric(o,row.t_ns).unwrap_or_else(|e|serde_json::json!({"error":e}))
        });
        writeln!(out,"{}",serde_json::json!({"t_ns":row.t_ns,"pose":mapper.pose(),"result":result})).unwrap();
        out.flush().unwrap();
    }
}
