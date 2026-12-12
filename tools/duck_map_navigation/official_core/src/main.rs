//! JSON transport around the pinned Pollen core with local calibration and near-return handling. No robot IPC.
#![allow(dead_code)]
use std::io::{self, BufRead, Write};
use serde::Deserialize;
use serde_json::json;
mod brain { pub fn wrap_angle(a:f64)->f64 { a.sin().atan2(a.cos()) } }
#[path = "../../upstream/autod__src__obstacle.rs"] mod obstacle;
#[path = "../../upstream/autod__src__map.rs"] mod map;

#[derive(Deserialize)]
struct Sample { t_ns:u64, head:[f64;4], gravity:[f64;3], trunk_height_m:Option<f64>, pose:[f64;3] }
impl Sample {
    fn convert(&self)->obstacle::Sample { obstacle::Sample {
        t_ns:self.t_ns, head:self.head, gravity:self.gravity,
        trunk_height_m:self.trunk_height_m, pose:self.pose,
    }}
    fn valid(&self)->bool {
        self.head.iter().chain(&self.gravity).chain(&self.pose).all(|v|v.is_finite())
            && self.gravity.iter().map(|v|v*v).sum::<f64>()>0.64
            && self.trunk_height_m.is_none_or(|z|z.is_finite() && z>0.02)
    }
}
#[derive(Deserialize)]
struct Request {
    #[serde(default)] samples:Vec<Sample>,
    frame:Option<duck_ipc_proto::TofFrame>,
    current:Sample,
    #[serde(default)] restored_zones:Vec<usize>,
    map_pair:Option<[[f64;3];2]>,
    goal:Option<[f64;2]>,
    #[serde(default)] reset:bool,
    calibration:Option<Calibration>,
    #[serde(default)] model_front:bool,
}
#[derive(Deserialize,Clone,PartialEq)]
struct Calibration { name:String, pitch_deg:f64, roll_deg:f64, height_offset_m:f64, range_is_axial:bool }
impl Calibration {
    fn valid(&self)->bool { !self.name.is_empty() && self.pitch_deg.is_finite() && self.pitch_deg.abs()<=15.
        && self.roll_deg.is_finite() && self.roll_deg.abs()<=15.
        && self.height_offset_m.is_finite() && self.height_offset_m.abs()<=0.05 }
    fn model(&self)->obstacle::Model { obstacle::Model::with_reprojector(kinematics::tof::Reprojector::alpha()
        .calibrated(self.pitch_deg.to_radians(),self.roll_deg.to_radians(),self.height_offset_m,self.range_is_axial)) }
}
fn finite(v:f64)->Option<f64> { v.is_finite().then_some(v) }
fn turn_envelope_radius(tip:[f64;3],model_front:bool)->f64 {
    if model_front {tip[0].hypot(tip[1]).max(0.10)} else {obstacle::BEAK_M}
}
fn main() {
    let mut history=obstacle::History::default();
    let mut model=obstacle::Model::default();
    let mut last_state=0; let mut last_frame=0;
    let mut calibration:Option<Calibration>=None;
    let mut out=io::BufWriter::new(io::stdout());
    for line in io::stdin().lock().lines() {
        let answer=(||->Result<serde_json::Value,String> {
            let q:Request=serde_json::from_str(&line.map_err(|e|e.to_string())?).map_err(|e|e.to_string())?;
            if !q.current.valid() || q.samples.iter().any(|s|!s.valid()) {return Err("invalid pose".into())}
            let changed=q.calibration.as_ref().is_some_and(|c|Some(c)!=calibration.as_ref());
            if let Some(c)=q.calibration {if !c.valid(){return Err("invalid calibration".into())} calibration=Some(c);}
            if q.reset || changed {history=obstacle::History::default();model=calibration.as_ref().map(|c|c.model()).unwrap_or_default();last_state=0;last_frame=0;}
            for s in &q.samples {if s.t_ns>last_state {history.push(s.convert());last_state=s.t_ns;}}
            let mut paired=None; let mut accepted=false; let mut released=Vec::new();
            if let Some(f)=&q.frame {
                if f.distance_mm.len()!=64 || f.status.len()!=64 {return Err("expected 8x8 frame".into())}
                if f.t_ns>last_frame && f.t_ns<=q.current.t_ns+20_000_000 {
                    if let Some(s)=history.nearest(f.t_ns) {
                        let delta=s.t_ns.abs_diff(f.t_ns); paired=Some(delta as f64/1e9);
                        // Explicit bound: never reinterpret a distant sample as synchronized.
                        if delta<=60_000_000 {
                            model.observe(f,&s);
                            released=model.clear_returned_background(f,&s,&q.restored_zones);
                            last_frame=f.t_ns;accepted=true;
                        }
                    }
                }
            }
            // Duck route planner already uses a 10 cm circumscribed body
            // radius. Keep that envelope even when the head is retracted.
            let mouth=kinematics::head::HeadFk::alpha().mouth_tip_in_trunk(q.current.head);
            let front=if q.model_front {
                mouth.ok_or("model lacks mouth_tip")?.pos[0].max(0.10)
            } else { obstacle::BEAK_M };
            // Use the planner's body radius and the measured head's radial
            // reach. A fixed legacy 18 cm circle incorrectly trapped a duck
            // whose retracted beak was 8 cm away from a frontal obstacle.
            let turn_radius=turn_envelope_radius(mouth.ok_or("model lacks mouth_tip")?.pos,q.model_front);
            let summary=model.summary_with_front(&q.current.convert(),front);
            let transform=q.map_pair.map(|p|map::offset(p[0],p[1]));
            let target=transform.zip(q.goal).map(|(t,g)| {
                let (s,c)=t[2].sin_cos();let x=g[0]-t[0];let y=g[1]-t[1];
                [c*x+s*y,-s*x+c*y]
            });
            Ok(json!({"ahead_m":summary.and_then(|s|finite(s.ahead_m)),
                "age_s":summary.and_then(|s|finite(s.age_s)),"away":summary.map(|s|s.away).unwrap_or(1.),
                "observed":summary.is_some(),"pair_delta_s":paired,"frame_accepted":accepted,
                "calibration":calibration.as_ref().map(|c|&c.name),
                "nearby_clearance_m":model.nearby_clearance(&q.current.convert(),turn_radius),
                "turn_envelope_radius_m":turn_radius,
                "roll_floor_25cm":model.roll_floor_clear(&q.current.convert(),front,0.25),
                "roll_floor_50cm":model.roll_floor_50cm(&q.current.convert(),front),
                "front_extent_m":front,"model_front":q.model_front,
                "mouth_tip_trunk":mouth.map(|p|p.pos),
                "released_background_rays":released,"confirmation_revision":"image-background-v5",
                "supported_ray_releases":model.supported_ray_releases,
                "near_cross_zone_rejections":model.near_cross_zone_rejections(),
                "map_from_odom":transform,"goal_odom":target}))
        })().unwrap_or_else(|e|json!({"error":e}));
        writeln!(out,"{answer}").unwrap();out.flush().unwrap();
    }
}

#[cfg(test)]
mod turn_tests {
    use super::*;
    #[test]
    fn recorded_retracted_head_does_not_consume_eight_cm_front_gap() {
        let radius=turn_envelope_radius([0.07653056357565138,0.004491888196624,0.09118875989051764],true);
        let obstacle_x=0.10+0.07616895087794731;
        assert!(obstacle_x-radius>0.02);
        assert!(obstacle_x-0.18<0.02); // previous false turn stop
    }
    #[test]
    fn sideways_head_still_enlarges_turn_envelope_and_legacy_is_preserved() {
        assert!(turn_envelope_radius([0.04,0.17,0.09],true)>0.17);
        assert_eq!(turn_envelope_radius([0.04,0.17,0.09],false),obstacle::BEAK_M);
    }
}
