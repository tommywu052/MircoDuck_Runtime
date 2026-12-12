#[path="../headstand.rs"]
mod headstand;
#[path="../state_brake.rs"]
mod state_brake;
#[path="../crown_board.rs"] mod crown_board;
use duck_control::{obs::Observation,policy::{Policy,PolicyPaths}};
use serde_json::{Value,json};
use std::path::PathBuf;

fn array<const N: usize>(row: &Value) -> [f64; N] {
    assert_eq!(row.as_array().unwrap().len(), N);
    std::array::from_fn(|i| row[i].as_f64().unwrap())
}

fn main() {
    let dir=PathBuf::from(std::env::args_os().nth(1).unwrap());
    let paths=PolicyPaths{walk:dir.join("../stand.onnx"),stand:Some(dir.join("../stand.onnx")),..Default::default()};
    let mut stand=Policy::load(&paths,0.).unwrap();
    let mut skill=headstand::Headstand::load(&dir).unwrap();
    let cases:Vec<Value>=serde_json::from_slice(&std::fs::read(dir.join("../gate-fixtures.json")).unwrap()).unwrap();
    let mut results=Vec::new();
    for case in cases {
        let mut last=array::<14>(&case["last"]).map(|v|v as f32);
        let mut previous=array::<15>(&case["previous"]);
        let home=array::<15>(&case["home"]);
        let mut errors=[0f64;3];
        let mut trace=Vec::new();
        skill.start(true,false);
        for row in case["rows"].as_array().unwrap() {
            let mut x=array::<61>(&row["x"]).map(|v|v as f32);
            x[34..48].copy_from_slice(&last);
            let (action,label)=skill.step(&Observation::from_raw(x).unwrap(),&mut stand).unwrap();
            assert_eq!(label,row["phase"].as_str().unwrap());
            let filtered=state_brake::filter_targets(&home,&previous,&action);
            let targets=filtered.map(|v|v.clamp(-std::f64::consts::PI,std::f64::consts::PI));
            let brake=f64::from(skill.brake_strength());
            errors[0]=errors[0].max((brake-row["brake"].as_f64().unwrap()).abs());
            for (actual,expected) in action.into_iter().zip(array::<14>(&row["y"])) {
                errors[1]=errors[1].max((f64::from(actual)-expected).abs());
            }
            for (actual,expected) in targets.into_iter().zip(array::<15>(&row["targets"])) {
                errors[2]=errors[2].max((actual-expected).abs());
            }
            trace.push(json!({"tick":row["tick"],"dt":row["dt"],"brake":brake,"sim_brake":row["brake"]}));
            last=action;previous=filtered;
        }
        assert_eq!(skill.end_reason(),Some("trial complete"));
        assert_eq!(trace.len(),275);
        assert!(errors[0]<2e-6 && errors[1]<1e-4 && errors[2]<1e-4,"{errors:?}");
        results.push(json!({"max_brake_difference":errors[0],"max_action_difference":errors[1],
                "max_target_difference_rad":errors[2],"rows":trace}));
    }
    assert_eq!(results.len(),4);
    println!("{}",json!({"ticks":1100,"phase_mismatches":0,"cases":results}));
}
