//! Offline sensor adapter: joints + ideal IMU orientation -> contact odometry.
//! No simulator position/velocity is accepted by this protocol.
#![allow(dead_code)]
#[path = "../../../upstream/odometry/src/lib.rs"] mod odometry;
use std::io::{self, BufRead, Write};
use serde::Deserialize;
use serde_json::json;
use maploc::{mapper::{Mapper,MapperConfig}, input::{Activity,StateSample,DepthFrame}, se2::Pose2,
    sim::{World,Prism,Robot,Drift,Step,Out}};
#[derive(Deserialize)]
struct Input {
    joints:[f64;15], quat:[f64;4],
    #[serde(default)] t_ns:u64,
    #[serde(default)] commanded:bool,
    #[serde(default)] initialize:bool,
    #[serde(default)] odom_bias:[f64;3],
    frame:Option<duck_ipc_proto::TofFrame>,
    #[serde(default)] metric_begin:bool,
    metric:Option<maploc::mapper::MetricObservation>,
}
fn prior_map(extent:f64,furniture:bool)->Mapper {
    // Independent survey fixture. No current simulator position is read.
    let mut world=World { prisms:vec![
        Prism::rect(-extent-0.04,-extent-0.04,extent+0.04,-extent+0.04,0.,1.),
        Prism::rect(-extent-0.04,extent-0.04,extent+0.04,extent+0.04,0.,1.),
        Prism::rect(-extent-0.04,-extent+0.04,-extent+0.04,extent-0.04,0.,1.),
        Prism::rect(extent-0.04,-extent+0.04,extent+0.04,extent-0.04,0.,1.)] };
    if furniture {
        world.prisms.push(Prism::rect(0.54,-0.27,0.86,0.27,0.,0.60));
        world.prisms.push(Prism::rect(-1.025,0.525,-0.375,1.075,0.40,0.46));
        for x in [-0.96,-0.44] {
            for y in [0.59,1.01] {
                world.prisms.push(Prism::rect(x-0.03,y-0.03,x+0.03,y+0.03,0.,0.42));
            }
        }
    }
    let mut cfg=MapperConfig::default();cfg.project.pitch_offset_rad=0.;
    let mut mapper=Mapper::new(cfg.clone());
    let mut robot=Robot::new(world,Pose2::new(0.,0.,0.),Drift::NONE);
    robot.tof_pitch_error_rad=0.;robot.range_noise_m=0.003;
    let mut steps=vec![];
    for yaw in [0.,1.57,3.14,-1.57,0.] {
        steps.push(Step::Turn{yaw});steps.push(Step::Stop{secs:5.,sweep:true});
    }
    steps.push(Step::Walk{to:[0.05,0.]});
    robot.run(&steps,&mut |x|match x {Out::State(s)=>mapper.on_state(s),Out::Depth(f)=>mapper.on_depth(f)});
    cfg.continuous_localization=true;
    cfg.robust_partial_matches=true;
    Mapper::resume(cfg,mapper.session())
}
fn main() {
    let mut odom=odometry::Odometry::alpha();
    let projection=kinematics::tof::Reprojector::alpha();
    let extent=std::env::args().nth(1).map(|s|s.parse::<f64>().unwrap()).unwrap_or(2.1);
    let furniture=std::env::args().nth(2).as_deref()==Some("furniture");
    let mut mapper=prior_map(extent,furniture);
    mapper.set_localization_only(true);
    let mut baseline=prior_map(extent,furniture);baseline.set_localization_only(true);
    let mut metric_anchor=serde_json::Value::Null;
    let mut tracking=serde_json::Value::Null;
    let mut out=io::BufWriter::new(io::stdout());
    for line in io::stdin().lock().lines() {
        let i:Input=serde_json::from_str(&line.unwrap()).unwrap();
        odom.update(&i.joints,i.quat);
        // Explicit fault injection only, used by the offline restraint fixture.
        let mut position=odom.position();
        for n in 0..3 {position[n]+=i.odom_bias[n];}
        let pose=projection.sensor_in_trunk(i.joints[5..9].try_into().unwrap());
        let q=kinematics::Quat::new(i.quat[0],i.quat[1],i.quat[2],i.quat[3]);
        let sample=StateSample{t_ns:i.t_ns,trunk_pos:position,odom_yaw:odom.yaw(),
            trunk_quat:q,tof_in_trunk:pose,activity:Activity{commanded:i.commanded,..Default::default()}};
        mapper.on_state(sample);baseline.on_state(sample);
        // The surveyed room is in the simulation's fixed sensor world frame.
        // Use measured encoder/IMU motion during settling to initialize in that
        // SAME frame. Forcing yaw=0 after the robot has turned during settling
        // misaligns the native prior and makes RGB ablation unfair.
        if i.initialize {
            let p=Pose2::new(position[0],position[1],odom.yaw());
            mapper.set_known_pose(p,i.t_ns).unwrap();baseline.set_known_pose(p,i.t_ns).unwrap();
        }
        if i.metric_begin {metric_anchor=mapper.begin_metric(i.t_ns,i.t_ns).map(|v|v).unwrap_or_else(|e|json!({"error":e}));}
        if let Some(f)=i.frame {if let Some(depth)=DepthFrame::from_proto(&f){mapper.on_depth(depth.clone());baseline.on_depth(depth)}}
        let metric_result=i.metric.map(|m|mapper.offer_metric(m,i.t_ns).unwrap_or_else(|e|json!({"error":e})));
        baseline.take_events();
        let raw_events=mapper.take_events();
        for event in &raw_events {
            use maploc::mapper::Event;
            let matched=match event {
                Event::Keyframe{matched,..}|Event::Covered{matched,..}=>matched.as_ref(), _=>None
            };
            if let Some(m)=matched {
                tracking=json!({"accepted":m.accepted,"rank":m.rank,"last_match_ns":i.t_ns});
            }
        }
        let events:Vec<_>=raw_events.iter().map(|e|format!("{e:?}")).collect();
        tracking["visual"]=mapper.visual_status();
        let dirs:Vec<_>=projection.beams().iter().map(|b|pose.quat.rotate(*b)).collect();
        writeln!(out,"{}",json!({"position":position,"yaw":odom.yaw(),
            "sensor_position":pose.pos,"directions":dirs,"sensor_beams":projection.beams().to_vec(),
            "map_pose":mapper.pose(),"map_lost":mapper.lost(),"map_nodes":mapper.graph().nodes.len(),
            "baseline_map_pose":baseline.pose(),"metric_anchor":metric_anchor,"metric_result":metric_result,
            "map_pose_frame":"simulation_world",
            "map_events":events,"tracking":tracking})).unwrap();
        out.flush().unwrap();
    }
}
