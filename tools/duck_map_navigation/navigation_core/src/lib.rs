//! Bounded first straight-line trial. Inputs must be fresh body odometry.
//! No robot sockets, autonomous retries, reverse motion, or VIO fallback.
use serde::Serialize;
pub mod point;

#[derive(Clone, Copy, Debug)]
pub struct Sample {
    pub t: f64,
    pub now: f64,
    pub position: [f64; 3],
    pub yaw: f64,
    pub healthy: bool,
    pub ready: bool,
    pub manual_override: bool,
}

#[derive(Debug, Serialize)]
pub struct Output {
    pub command: [f64; 3],
    pub state: String,
    pub relative: [f64; 3],
    pub yaw: f64,
    pub terminal: bool,
}

pub struct Trial {
    distance: f64,
    origin: Option<Sample>,
    previous: Option<Sample>,
    terminal: Option<&'static str>,
    settling: Option<f64>,
    speed: f64,
    progress: Option<(f64,f64)>,
}

fn wrap(x: f64) -> f64 { x.sin().atan2(x.cos()) }

impl Trial {
    pub fn new(distance: f64) -> Result<Self, &'static str> {
        Self::with_speed(distance,0.12)
    }
    pub fn with_speed(distance:f64,speed:f64)->Result<Self,&'static str> {
        if !distance.is_finite() || !(0.1..=0.5).contains(&distance) {
            return Err("First trial supports straight forward 0.1..0.5 m only");
        }
        if !speed.is_finite() || !(0.06..=0.2).contains(&speed) {return Err("Speed must be 0.06..0.20 m/s");}
        Ok(Self { distance, origin: None, previous: None, terminal: None, settling: None, speed, progress:None })
    }

    pub fn step(&mut self, s: Sample) -> Output {
        let mut out = Output { command: [0.; 3], state: "waiting".into(), relative: [0.; 3], yaw: 0., terminal: false };
        let mut failure = None;
        if ![s.t,s.now,s.yaw,s.position[0],s.position[1],s.position[2]].iter().all(|v| v.is_finite()) {
            failure = Some("nonfinite");
        } else if s.manual_override { failure = Some("manual_override");
        } else if !s.healthy { failure = Some("unhealthy");
        } else if !s.ready { failure = Some("odometry_not_ready");
        } else if s.now < s.t || s.now-s.t > 0.12 { failure = Some("stale_sample"); }
        if let Some(p) = self.previous {
            let dt = s.t-p.t;
            let dp = (s.position[0]-p.position[0]).hypot(s.position[1]-p.position[1]);
            if dt <= 0. || dt > 0.12 { failure = Some("telemetry_gap"); }
            else if dp > 0.8*dt + 0.015 { failure = Some("pose_jump"); }
        }
        if self.terminal.is_none() { self.terminal = failure; }
        if self.terminal.is_some() {
            out.state = self.terminal.unwrap().into(); out.terminal = true; return out;
        }
        let start = *self.origin.get_or_insert(s);
        let dx=s.position[0]-start.position[0]; let dy=s.position[1]-start.position[1];
        out.relative = [start.yaw.cos()*dx+start.yaw.sin()*dy, -start.yaw.sin()*dx+start.yaw.cos()*dy, s.position[2]-start.position[2]];
        out.yaw = wrap(s.yaw-start.yaw);
        self.previous = Some(s);
        let elapsed=s.t-start.t; let remaining=self.distance-out.relative[0];
        if elapsed>=1. && self.settling.is_none() {
            let (t,x)=*self.progress.get_or_insert((s.t,out.relative[0]));
            if out.relative[0]-x >=0.01 {self.progress=Some((s.t,out.relative[0]));}
            else if s.t-t>8. {self.terminal=Some("no_progress");}
        }
        if elapsed > 61. { self.terminal=Some("timeout"); }
        else if out.relative[0] < -0.08 || out.relative[0] > self.distance+0.15 || out.relative[1].abs()>0.12 || out.yaw.abs()>0.50 {
            self.terminal=Some("path_bound");
        } else if elapsed<1. { out.state="arming_quiet".into(); }
        else if self.settling.is_some() || (remaining <= 0.010 && out.relative[1].abs() <= 0.04) {
            let stopped=*self.settling.get_or_insert(s.t);
            out.state="settling".into();
            if s.t-stopped>=2. {
                self.terminal=Some(if remaining.abs() <= 0.05 && out.relative[1].abs()<=0.04 { "complete" } else { "stop_outside_tolerance" });
            }
        } else if remaining < 0. { self.terminal=Some("overshoot"); }
        else {
            // Constant short-trial command: tapering below the gait's dead zone
            // caused stalls in simulation. Stopping is latched near the target.
            let vx=self.speed;
            let desired=(-out.relative[1]).atan2(0.15).clamp(-0.3,0.3);
            out.command=[vx,0.,(1.5*wrap(desired-out.yaw)).clamp(-0.4,0.4)];
            out.state="moving".into();
        }
        if let Some(reason)=self.terminal {
            out.command=[0.;3]; out.state=reason.into(); out.terminal=true;
        }
        out
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    fn sample(t:f64,x:f64)->Sample { Sample {t,now:t,position:[x,0.,0.12],yaw:0.,healthy:true,ready:true,manual_override:false} }
    #[test] fn reaches_and_stops_without_restart() {
        let mut c=Trial::new(0.5).unwrap(); let mut out=c.step(sample(0.,0.));
        for i in 1..800 { let t=i as f64*0.02; out=c.step(sample(t,((t-1.).max(0.)*0.06).min(0.495))); if out.terminal {break;} }
        assert_eq!(out.state,"complete"); assert_eq!(out.command,[0.;3]);
        assert_eq!(c.step(sample(20.,0.)).command,[0.;3]);
    }
    #[test] fn faults_latch_zero_and_do_not_restart() {
        for fault in ["stale_sample","telemetry_gap","pose_jump","manual_override","unhealthy","nonfinite","odometry_not_ready","path_bound"] {
            let mut c=Trial::new(0.5).unwrap();c.step(sample(0.,0.));let mut s=sample(0.02,0.);
            match fault {
                "stale_sample"=>s.now=1., "telemetry_gap"=>{s.t=0.3;s.now=0.3;},
                "pose_jump"=>s.position[0]=5.,"manual_override"=>s.manual_override=true,
                "unhealthy"=>s.healthy=false,"nonfinite"=>s.position[0]=f64::NAN,
                "odometry_not_ready"=>s.ready=false,"path_bound"=>s.yaw=0.8,_=>unreachable!(),
            }
            let out=c.step(s);assert_eq!(out.state,fault);assert!(out.terminal);assert_eq!(out.command,[0.;3]);
            assert_eq!(c.step(sample(0.04,0.)).command,[0.;3]);
        }
    }
    #[test] fn timeout_and_missing_progress_stop() {
        let mut c=Trial::new(0.5).unwrap();let mut out=c.step(sample(0.,0.));
        for i in 1..3100 {out=c.step(sample(i as f64*0.02,0.));if out.terminal {break;}}
        assert_eq!(out.state,"no_progress");assert_eq!(out.command,[0.;3]);
    }
    #[test] fn invalid_goals_are_rejected() {for d in [0.,-0.5,1.,f64::NAN] {assert!(Trial::new(d).is_err());}}
}
