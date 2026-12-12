//! Offline per-zone diagnostics using the exact official geometry, no robot IPC.
use std::io::{self, BufRead, Write};
use serde::Deserialize;
use serde_json::json;
use kinematics::tof::{Reprojector,Posture,Zone};
#[path = "../head_shell.rs"] mod head_shell;
#[derive(Deserialize)]
struct Input { head:[f64;4], gravity:[f64;3], trunk_height_m:Option<f64>,
    distance_mm:Vec<f64>, status:Vec<u8>, #[serde(default)] axial:bool,
    calibration:Option<Calibration> }
#[derive(Deserialize)]
struct Calibration { pitch_deg:f64, roll_deg:f64, height_offset_m:f64, range_is_axial:bool }
fn main() {
    let mut out=io::BufWriter::new(io::stdout());
    for line in io::stdin().lock().lines() {
        let i:Input=serde_json::from_str(&line.unwrap()).unwrap();
        let p=if let Some(c)=&i.calibration { Reprojector::alpha().calibrated(
            c.pitch_deg.to_radians(),c.roll_deg.to_radians(),c.height_offset_m,c.range_is_axial)
        } else { Reprojector::alpha() };
        let ranges=std::array::from_fn(|n| if [4,5,6,9,10,12,13].contains(&i.status[n]) && i.distance_mm[n]>0. {
            Some(i.distance_mm[n]/1000./if i.axial && i.calibration.is_none() {p.beams()[n][0]} else {1.})
        } else {None});
        let posture=Posture{gravity:i.gravity,trunk_height_m:i.trunk_height_m};
        let zones=p.project(&ranges,i.head,&posture);
        let rows:Vec<_>=zones.iter().enumerate().map(|(n,z)|match z {
            Zone::Hit{point,range,height}=>json!({"i":n,"kind":"hit","point":point,"range":range,"height":height,"gap":point[0]-0.18,"corridor":point[0]>0. && point[1].abs()<0.12}),
            Zone::Floor{point}=>json!({"i":n,"kind":"floor","point":point}),
            _=>json!({"i":n,"kind":format!("{z:?}")})}).collect();
        let sensor=p.sensor_in_trunk(i.head);
        let mount=kinematics::head::HeadFk::alpha().tof_in_trunk(i.head);
        let [gx,gy,gz]=i.gravity;
        let g2=gx*gx+gy*gy+gz*gz;
        let h=[1.-gx*gx/g2,-gx*gy/g2,-gx*gz/g2];
        let norm=h[0].hypot(h[1]).hypot(h[2]);
        let axis=h.map(|v|v/norm);
        writeln!(out,"{}",json!({"sensor":sensor.pos,"zones":rows,
            "shell_front_horizontal_m":head_shell::reach(mount,axis),
            "shell_front_trunk_m":head_shell::reach(mount,[1.,0.,0.])})).unwrap();out.flush().unwrap();
    }
}
