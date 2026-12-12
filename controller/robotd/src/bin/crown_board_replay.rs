#[path="../headstand.rs"] mod headstand;
#[path="../state_brake.rs"] mod state_brake;
#[path="../crown_board.rs"] mod crown_board;
use duck_control::{obs::Observation,policy::{Policy,PolicyPaths}};
use serde_json::{Value,json};
use std::path::PathBuf;
fn values<const N:usize>(v:&Value)->[f64;N] {assert_eq!(v.as_array().unwrap().len(),N);std::array::from_fn(|i|v[i].as_f64().unwrap())}
fn main(){
    let dir=PathBuf::from(std::env::args_os().nth(1).unwrap());
    let standpath=dir.join("../stand.onnx");
    let mut stand=Policy::load(&PolicyPaths{walk:standpath.clone(),stand:Some(standpath),..Default::default()},0.).unwrap();
    let mut skill=headstand::Headstand::load(&dir).unwrap();
    let cases:Vec<Value>=serde_json::from_slice(&std::fs::read(dir.join("eight-fixtures.json")).unwrap()).unwrap();
    let mut results=vec![];
    for case in cases {
        skill.start(true,true);
        let home14=values::<14>(&case["home"]);
        let mut worst=0f64; let mut target_error=0f64;
        let mut count=0;let mut suffix=0;
        for row in case["rows"].as_array().unwrap(){
            let x=values::<61>(&row["x"]).map(|v|v as f32);
            let (a,phase)=skill.step(&Observation::from_raw(x).unwrap(),&mut stand).unwrap();
            assert_eq!(phase,row["phase"].as_str().unwrap());
            let wanted=values::<14>(&row["y"]);
            let before=values::<14>(&row["previous"]);
            let targets=values::<14>(&row["targets"]);
            let expand=|q:&[f64;14]|std::array::from_fn(|j|if j==9 {0.}else{q[if j<9{j}else{j-1}]});
            let filtered=state_brake::filter_targets(&expand(&home14),&expand(&before),&a);
            for j in 0..14 {
                worst=worst.max((f64::from(a[j])-wanted[j]).abs());
                target_error=target_error.max((filtered[if j<9{j}else{j+1}].clamp(-std::f64::consts::PI,std::f64::consts::PI)-targets[j]).abs());
            }
            if phase=="hs_crown_late"{suffix+=1;} count+=1;
        }
        assert!(worst<1e-4 && target_error<1e-4 && suffix==9,"{worst} {target_error} {suffix}");
        results.push(json!({"ticks":count,"suffix_ticks":suffix,"max_action_error":worst,"max_target_error_rad":target_error,"severe":case["severe"]}));
    }
    assert_eq!(results.len(),8);
    println!("{}",json!({"cases":results,"phase_mismatches":0}));
}
