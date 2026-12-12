//! JSON adapter around the unmodified pinned Pollen autonomous brain. No robot IO.
#![allow(dead_code)]
use std::io::{self, BufRead, Write};
use serde::Deserialize;
use serde_json::json;
#[path = "../brain_instrumented.rs"] mod brain;
#[path = "../../../duck_map_navigation/upstream/autod__src__obstacle.rs"] mod obstacle;
#[path = "../../../duck_map_navigation/upstream/autod__src__map.rs"] mod map;

#[derive(Deserialize)]
struct Obstacle { ahead_m: Option<f64>, age_s: f64, away: f64 }
#[derive(Deserialize)]
struct Request {
    dt: f64,
    #[serde(default)] pose: [f64; 3],
    #[serde(default)] busy: bool,
    #[serde(default)] can_ground_pick: bool,
    #[serde(default)] can_sit_stand: bool,
    #[serde(default)] sitting: bool,
    #[serde(default)] petting: bool,
    heard: Option<String>,
    obstacle: Option<Obstacle>,
    reset_seed: Option<u64>,
    grid: Option<duck_ipc_proto::MapGridResult>,
    #[serde(default)] map_lost: bool,
    #[serde(default)] map_off: bool,
    exercise_state: Option<String>,
    display_state: Option<String>,
    return_to: Option<[f64; 2]>,
}
fn main() {
    let mut b=brain::Brain::new(0.15,0.65,7);
    let exercises=std::env::args().any(|s|s=="--enable-offline-exercises");
    let mut output=io::BufWriter::new(io::stdout());
    for line in io::stdin().lock().lines() {
        let result=(||->Result<serde_json::Value,String> {
            let q:Request=serde_json::from_str(&line.map_err(|e|e.to_string())?).map_err(|e|e.to_string())?;
            if !q.dt.is_finite() || q.dt<=0. || q.dt>0.1 || !q.pose.iter().all(|v|v.is_finite()) {
                return Err("invalid dt or pose".into());
            }
            if let Some(seed)=q.reset_seed { b=brain::Brain::new(0.15,0.65,seed); }
            if let Some(name)=q.display_state {
                // Existing personality states only. Wander still runs the official
                // goal picker and obstacle gate; native skills have a separate path.
                let state=match name.as_str() {
                    "Stretch"=>brain::State::Stretch,"Ruffle"=>brain::State::Ruffle,
                    "Dance"=>brain::State::Dance,"Sneeze"=>brain::State::Sneeze,
                    "LookAround"=>brain::State::LookAround,"Chill"=>brain::State::Chill,
                    "Wander"=>brain::State::Wander,
                    _=>return Err("unsupported display pose".into()),
                };
                b.exercise_state(state);
            }
            if let Some(name)=q.exercise_state {
                if !exercises { return Err("offline exercises disabled".into()); }
                let state=match name.as_str() {
                    "Stretch"=>brain::State::Stretch,"Ruffle"=>brain::State::Ruffle,
                    "Dance"=>brain::State::Dance,"Sneeze"=>brain::State::Sneeze,
                    "LookAround"=>brain::State::LookAround,"Chill"=>brain::State::Chill,
                    "Nap" if q.can_sit_stand=>brain::State::Nap,
                    "GroundPick" if q.can_ground_pick=>brain::State::GroundPick,
                    _=>return Err("unsupported offline exercise".into()),
                };
                b.exercise_state(state);
            }
            if let Some(g)=q.grid { b.set_grid(std::sync::Arc::new(map::Grid::of(&g).ok_or("invalid grid")?)); }
            if let Some(goal)=q.return_to {
                if !goal.iter().all(|v|v.is_finite()) { return Err("invalid return goal".into()); }
                b.explore_toward(goal);
            }
            if q.obstacle.as_ref().is_some_and(|o|!o.age_s.is_finite() || o.age_s<0. || !o.away.is_finite() || o.ahead_m.is_some_and(|d|!d.is_finite())) {
                return Err("invalid obstacle".into());
            }
            let w=brain::World {
                busy:q.busy,petting:q.petting,
                heard:match q.heard.as_deref() { Some("voice")=>Some(brain::Heard::Voice),Some("noise")=>Some(brain::Heard::Noise),_=>None },
                can_ground_pick:q.can_ground_pick,can_sit_stand:q.can_sit_stand,sitting:q.sitting,
                obstacle:q.obstacle.map(|o|obstacle::Obstacle {ahead_m:o.ahead_m.unwrap_or(f64::INFINITY),age_s:o.age_s,away:o.away}),
                pose:q.pose,laser:brain::Laser::default(),ball:brain::Ball::default(),
                map:if q.map_off {brain::MapFix::Off} else if q.map_lost {brain::MapFix::Lost} else {brain::MapFix::Known([0.;3])},
            };
            let mut s=b.step(q.dt,&w);
            // Optional external controllers are absent on this Duck package.
            // Cancel their request through the official reset entry point.
            let unavailable=matches!(b.state(),brain::State::BallPlay | brain::State::Laser);
            if unavailable {b.reset();s=b.step(q.dt,&w);}
            Ok(json!({"state":format!("{:?}",b.state()),"command":s.cmd,"head":[s.head[0],-s.head[1],s.head[2],s.head[3]],
                "head_alpha":s.head_alpha,"body":s.body,"body_active":s.body_active,"mouth":s.mouth,
                "sound":s.sound.map(|x|match x {brain::Sound::Chirp=>"chirp",brain::Sound::Coo=>"coo"}),
                "wheee":s.wheee,"ground_pick":s.ground_pick,"sit_toggle":s.sit_toggle,
                "hands_off":s.hands_off,"unsupported_request_cancelled":unavailable,
                "capabilities":{"ground_pick":q.can_ground_pick,"sit_stand":q.can_sit_stand,"laser":false,"soccer":false}}))
        })();
        let answer=result.unwrap_or_else(|e|json!({"error":e}));
        writeln!(output,"{}",answer).unwrap();output.flush().unwrap();
    }
}
