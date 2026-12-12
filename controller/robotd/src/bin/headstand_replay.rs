#[path="../headstand.rs"]
mod headstand;
#[path="../state_brake.rs"]
mod state_brake;
#[path="../crown_board.rs"] mod crown_board;
use duck_control::{obs::Observation,policy::{Policy,PolicyPaths}};
use std::path::Path;

fn main() {
    let arg=std::env::args_os().nth(1).unwrap();
    let dir=Path::new(&arg);
    let paths=PolicyPaths {walk:dir.join("../stand.onnx"),stand:Some(dir.join("../stand.onnx")),
        roulade:Some(dir.join("../roulade.onnx")),..Default::default()};
    let mut stand=Policy::load(&paths,0.).unwrap();
    let mut skill=headstand::Headstand::load(dir).unwrap();
    let cases:Vec<serde_json::Value>=serde_json::from_slice(&std::fs::read(dir.join("firmware-replay.json")).unwrap()).unwrap();
    let mut max=0f32; let mut ticks=0;
    for case in &cases {
        let rows=case["rows"].as_array().unwrap();
        skill.start(false,false);
        for (tick,row) in rows.iter().enumerate() {
            let x=std::array::from_fn(|i|row["x"][i].as_f64().unwrap() as f32);
            let (action,label)=skill.step(&Observation::from_raw(x).unwrap(),&mut stand).unwrap();
            assert_eq!(label,row["phase"].as_str().unwrap(),"tick {tick}");
            for (i,v) in action.iter().enumerate(){
                let err=(v-row["y"][i].as_f64().unwrap() as f32).abs();
                assert!(err<0.0001,"tick {tick} joint {i} phase {label} diff {err}");
                max=max.max(err);
            }
            ticks+=1;
        }
        let reason=case["reason"].as_str();
        assert_eq!(skill.end_reason(),reason);
    }
    println!("{{\"cases\":{},\"ticks\":{},\"max_action_difference\":{},\"phase_mismatches\":0}}",cases.len(),ticks,max);
}
