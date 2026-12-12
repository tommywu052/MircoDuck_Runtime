//! Replay recorded alpha telemetry through the real maploc core. No robot I/O.
#[path = "../src/stationary.rs"]
#[allow(dead_code)]
mod stationary;
use std::{fs, io::{BufRead, BufReader}};
use maploc::{mapper::{Mapper, MapperConfig, Event}, input::DepthFrame};
use serde_json::{Value, json};
fn main() -> Result<(), Box<dyn std::error::Error>> {
    let args: Vec<String> = std::env::args().collect();
    if args.len() != 4 && args.len()!=5 { return Err("usage: replay_alpha capture.jsonl floor-profile.json output.json [frozen-map.json]".into()); }
    let mut adapter = stationary::Adapter::new();
    let mut d = stationary::Diagnostics::default();
    let profile: stationary::FloorProfile = serde_json::from_str(&fs::read_to_string(&args[2])?)?;
    profile.validate()?; d.floor_profile = Some(profile);
    let mut cfg = MapperConfig::default();
    cfg.tof_latency_ms = 0.; cfg.project.pitch_offset_rad = 0.;
    let resume=args.len()==5;
    let frozen=resume && std::env::var("REPLAY_MAPPING").as_deref()!=Ok("1");
    cfg.continuous_localization=resume;
    cfg.robust_partial_matches=resume;
    let state_offset_ms:f64=std::env::var("REPLAY_STATE_OFFSET_MS").unwrap_or_else(|_|"0".into()).parse()?;
    let mut anchor=None;
    let mut mapper = if resume {
        d.excluded_zones=vec![7,15,23];
        for line in BufReader::new(fs::File::open(&args[1])?).lines() {
            let r:Value=serde_json::from_str(&line?)?;
            if r["kind"]=="map_anchor" {
                let p=&r["value"]["p"];
                anchor=Some(maploc::se2::Pose2::new(p[0].as_f64().ok_or("anchor x")?,p[1].as_f64().ok_or("anchor y")?,p[2].as_f64().ok_or("anchor yaw")?));break;
            }
        }
        if anchor.is_none(){return Err("frozen replay needs the recorded initial map_anchor".into());}
        let mut m=Mapper::resume(cfg,serde_json::from_str(&fs::read_to_string(&args[4])?)?);
        m.set_localization_only(frozen);m
    } else {Mapper::new(cfg)};
    let mut events = vec![]; let mut poses = vec![]; let mut matched = 0; let mut collected = 0;
    for line in BufReader::new(fs::File::open(&args[1])?).lines() {
        let row: Value = serde_json::from_str(&line?)?;
        let now = row["received_ns"].as_u64().ok_or("received_ns")?;
        let v = &row["value"];
        match row["kind"].as_str() {
            Some("robot") => {
                let state = serde_json::from_value(v.clone())?;
                if let Some(mut s) = adapter.convert(&state, now, v["safety"]["stand_recovery"].as_bool().unwrap_or(false), &mut d) {
                    s.t_ns=(s.t_ns as i128+(state_offset_ms*1e6) as i128).max(0) as u64;
                    mapper.on_state(s);
                    if let Some(p)=anchor.take(){mapper.set_known_pose(p,s.t_ns)?;}
                    poses.push(json!({"t_ns":now,"pose":mapper.pose(),"collecting":mapper.collecting()}));
                }
            },
            Some("tof") => {
                let mut f = DepthFrame {t_ns:v["t_ns"].as_u64().ok_or("t_ns")?, distance_mm:serde_json::from_value(v["distance_mm"].clone())?,status:serde_json::from_value(v["status"].clone())?};
                if d.accept_depth(f.t_ns, now) { d.mask_depth(&mut f); mapper.on_depth(f); }
            }, _ => {}
        }
        for ev in mapper.take_events() {
            if let Event::Keyframe { frames, ref matched, .. } = ev { collected += frames; if matched.as_ref().is_some_and(|m|m.accepted) { /* counted below */ } }
            match &ev { Event::Keyframe { matched:Some(m), .. } | Event::Covered { matched:Some(m), .. } if m.accepted => matched += 1, _ => {} }
            events.push(json!({"t_ns":now,"event":format!("{ev:?}")}));
        }
    }
    let summary = json!({"profile":d.profile,"depth_seen":d.depth_seen,"depth_forwarded":d.depth_accepted,"depth_skipped":d.depth_skipped,"keyframes":mapper.keyframes().len(),"matched_stops":matched,"frames_in_keyframe_events":collected,"collecting_at_end":mapper.collecting(),"lost":format!("{:?}",mapper.lost()),"frozen":frozen,"final_pose":mapper.pose(),"note":"Recorded observer reception times approximate the independent mapper subscription times. No final scan flush or endpoint correction. Frozen mode uses only the recorded departure anchor, never the return position."});
    fs::write(&args[3],serde_json::to_vec_pretty(&json!({"summary":summary,"events":events,"poses":poses,"session":mapper.session()}))?)?;
    println!("{}",serde_json::to_string_pretty(&summary)?); Ok(())
}
