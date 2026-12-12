//! A single goal in an explicitly chosen planar odometry frame (metres/radians).
//! Rotate, walk, latch a stop. Never commands sideways motion or reverse.
use crate::{Output, Sample};

fn wrap(a: f64) -> f64 { a.sin().atan2(a.cos()) }
pub struct Point {
    goal: [f64; 2], speed: f64, first: Option<Sample>, previous: Option<Sample>,
    state: &'static str, terminal: bool, settling: Option<f64>,
    progress: Option<(f64, f64)>,
    walk_start: Option<Sample>, turn_started: Option<f64>,
    quiet_started: Option<f64>, quiet_anchor: Option<Sample>,
    turn_pulse: Option<(f64, f64, f64)>, yaw_rate: f64,
}
impl Point {
    pub fn new(goal: [f64; 2], speed: f64) -> Result<Self, &'static str> {
        if !goal.iter().all(|v| v.is_finite()) || goal[0].hypot(goal[1]) > 1.0 {
            return Err("Goal must be within 1 metre of the chosen origin");
        }
        if !speed.is_finite() || !(0.12..=0.20).contains(&speed) { return Err("Speed outside 0.12..0.20"); }
        Ok(Self { goal, speed, first: None, previous: None, state: "arming_quiet", terminal: false,
            settling: None, progress: None, walk_start: None, turn_started: None,
            quiet_started: None, quiet_anchor: None, turn_pulse: None, yaw_rate: 0. })
    }
    fn stop(&mut self, reason: &'static str) { self.terminal=true; self.state=reason; }
    fn realign(&mut self, t:f64) {
        self.state="realigning";self.walk_start=None;self.progress=None;
        self.settling=None;self.quiet_started=None;self.quiet_anchor=None;self.turn_started=Some(t);
        self.turn_pulse=None;
    }
    fn settle_turn(&mut self, s:Sample) {
        self.state="turn_settling";self.quiet_started=Some(s.t);self.quiet_anchor=Some(s);
        self.turn_pulse=None;
    }
    pub fn step(&mut self, s: Sample) -> Output {
        let mut command=[0.;3];
        if !self.terminal {
            if ![s.t,s.now,s.yaw,s.position[0],s.position[1],s.position[2]].iter().all(|v| v.is_finite()) { self.stop("nonfinite"); }
            else if s.manual_override { self.stop("manual_override"); }
            else if !s.healthy { self.stop("unhealthy"); }
            else if !s.ready { self.stop("odometry_not_ready"); }
            else if s.now<s.t || s.now-s.t>0.12 { self.stop("stale_sample"); }
            if let Some(p)=self.previous {
                let dt=s.t-p.t;
                if dt<=0. || dt>0.12 { self.stop("telemetry_gap"); }
                else if (s.position[0]-p.position[0]).hypot(s.position[1]-p.position[1])>0.8*dt+0.015 { self.stop("pose_jump"); }
                else if wrap(s.yaw-p.yaw).abs()>2.5*dt+0.04 { self.stop("heading_jump"); }
                else { self.yaw_rate+=(dt/(0.10+dt))*(wrap(s.yaw-p.yaw)/dt-self.yaw_rate); }
            }
        }
        if !self.terminal {
            let first=*self.first.get_or_insert(s);
            self.previous=Some(s);
            let initial=(self.goal[0]-first.position[0]).hypot(self.goal[1]-first.position[1]);
            let dx=self.goal[0]-s.position[0]; let dy=self.goal[1]-s.position[1];
            let distance=dx.hypot(dy); let heading=wrap(dy.atan2(dx)-s.yaw);
            // This gait translates while turning. The walking segment starts
            // where alignment finishes, while the operator's goal stays fixed.
            let walk=self.walk_start.unwrap_or(first);
            let leg_length=(self.goal[0]-walk.position[0]).hypot(self.goal[1]-walk.position[1]);
            let path=(self.goal[1]-walk.position[1]).atan2(self.goal[0]-walk.position[0]);
            let cross=-(s.position[0]-walk.position[0])*path.sin()+(s.position[1]-walk.position[1])*path.cos();
            let along=(s.position[0]-walk.position[0])*path.cos()+(s.position[1]-walk.position[1])*path.sin();
            // Continue aiming along the path near its end; aiming at the exact
            // point makes small lateral noise demand a sharp last-second turn.
            let walk_heading=wrap(path+(-cross).atan2(0.15).clamp(-0.3,0.3)-s.yaw);
            if initial>1.0 || initial<0.08 { self.stop("goal_distance"); }
            else if s.t-first.t>90. { self.stop("timeout"); }
            else if s.t-first.t<1.0 { self.state="arming_quiet"; }
            else if self.settling.is_some() || distance<=0.015 || (self.walk_start.is_some() && leg_length-along<=0.010 && cross.abs()<=0.04) {
                self.state="settling";
                let at=*self.settling.get_or_insert(s.t);
                if s.t-at>=2. {
                    if distance<=0.05 {self.stop("complete");} else {self.realign(s.t);}
                }
            } else {
                if self.state=="arming_quiet" { self.state="turning"; self.progress=None; self.turn_started=Some(s.t); }
                if self.state=="realigning" {
                    // A correction is part of this run, with the same goal,
                    // origin, browser lease and 90 s overall deadline.
                    // First release forward motion before turning again.
                    if s.t-self.turn_started.unwrap_or(s.t)>=0.5 {self.state="turning";}
                } else if self.state=="turn_settling" {
                    // A zero request does not instantly stop the gait. Do not
                    // reverse or resume walking while its measured pose coasts.
                    let anchor=*self.quiet_anchor.get_or_insert(s);
                    if wrap(s.yaw-anchor.yaw).abs()>0.035 ||
                        (s.position[0]-anchor.position[0]).hypot(s.position[1]-anchor.position[1])>0.015 {
                        self.quiet_anchor=Some(s);
                    } else if s.t-self.quiet_started.unwrap_or(s.t)>=1.0 && s.t-anchor.t>=0.5 {
                        if heading.abs()<=0.18 {
                            self.state="walking";self.progress=None;self.walk_start=Some(s);
                        } else {
                            self.state="turning";self.quiet_started=None;self.quiet_anchor=None;
                        }
                    }
                } else if self.state=="turning" {
                    if self.turn_pulse.is_none() && heading.abs()<0.12 {
                        self.settle_turn(s);
                    } else {
                        let (at,direction,yaw)=*self.turn_pulse.get_or_insert((s.t,heading.signum(),s.yaw));
                        let elapsed=s.t-at;
                        let travelled=direction*wrap(s.yaw-yaw);
                        // Real 0.6 s pulses at 1.0 rad/s turned both ways;
                        // measured coasting added up to ~14 degrees. Predict
                        // a bounded lead from the observed rate, then recheck
                        // after settling instead of treating time as an angle.
                        let lead=(0.04+0.30*(direction*self.yaw_rate).max(0.)).min(0.24);
                        let early=elapsed>=0.20 && travelled>=0.035 && heading.abs()<=0.12+lead;
                        if elapsed>=0.60 || direction*heading<=0. || early {
                            self.settle_turn(s);
                        } else {command[2]=direction;}
                    }
                } else if self.state=="walking" {
                    // Route errors request another alignment, not a terminal
                    // stop. Rebase the walking segment when alignment settles.
                    if cross.abs()>0.15 || walk_heading.abs()>0.70 || along>leg_length+0.03 {self.realign(s.t);}
                    else {
                        command=[self.speed,0.,(1.5*walk_heading).clamp(-0.4,0.4)];
                        let (at,best)=*self.progress.get_or_insert((s.t,distance));
                        if best-distance>0.01 {self.progress=Some((s.t,distance));}
                        else if s.t-at>8. {self.realign(s.t);command=[0.;3];}
                    }
                }
            }
        }
        if self.terminal { command=[0.;3]; }
        Output {command,state:self.state.into(),relative:s.position,yaw:s.yaw,terminal:self.terminal}
    }
}

#[cfg(test)] mod tests {
    use super::*;
    fn s(t:f64,p:[f64;3],yaw:f64)->Sample {Sample{t,now:t,position:p,yaw,healthy:true,ready:true,manual_override:false}}
    #[test] fn all_quadrants_from_offset_origins() {
        for goal in [[0.2,0.], [0.,0.3],[-0.3,0.], [0.,-0.3], [0.5,0.5],[-0.2,-0.2]] {
            for initial_yaw in [0.,2.8,-2.8] {
                let mut c=Point::new(goal,0.2).unwrap(); let mut p=[0.03,-0.04,0.12]; let mut yaw=initial_yaw;
                let mut result=c.step(s(0.,p,yaw));
                for i in 1..4500 {
                    let v=result.command; yaw=wrap(yaw+v[2]*0.02);
                    p[0]+=v[0]*yaw.cos()*0.02; p[1]+=v[0]*yaw.sin()*0.02;
                    result=c.step(s(i as f64*0.02,p,yaw)); if result.terminal {break;}
                }
                assert_eq!(result.state,"complete","goal={goal:?} yaw={initial_yaw} pos={p:?}");
                assert!((p[0]-goal[0]).hypot(p[1]-goal[1])<0.05);
                assert_eq!(c.step(s(100.,[0.;3],0.)).command,[0.;3]);
            }
        }
    }
    #[test] fn stop_on_lost_data_and_stalls() {
        let mut c=Point::new([0.2,0.],0.2).unwrap(); c.step(s(0.,[0.;3],0.));
        assert_eq!(c.step(s(0.2,[0.;3],0.)).state,"telemetry_gap");
        for goal in [[0.2,0.],[0.,0.3]] {
            let mut c=Point::new(goal,0.2).unwrap(); let mut out=c.step(s(0.,[0.;3],0.));
            for i in 1..4600 {out=c.step(s(i as f64*0.02,[0.;3],0.)); if out.terminal {break;} }
            assert_eq!(out.state,"timeout");assert_eq!(out.command,[0.;3]);
        }
    }
    #[test] fn measured_turn_translation_replans_from_alignment_position() {
        // Response estimated from the real right-turn odometry log. This is a
        // regression plant, not a claim that its position is physical truth.
        let mut c=Point::new([0.13,-0.8],0.2).unwrap();
        let mut p=[0.,0.,0.12];let mut yaw:f64=0.;let mut out=c.step(s(0.,p,yaw));
        let mut walk_start=None;
        for i in 1..4500 {
            let v=out.command;
            let (vx,vy)=if v[0]>0. {(0.08,0.)} else if v[2]!=0. {(0.0198808,0.0133037)} else {(0.,0.)};
            yaw=wrap(yaw+v[2]*0.2638587*0.02);
            p[0]+=(vx*yaw.cos()-vy*yaw.sin())*0.02;
            p[1]+=(vx*yaw.sin()+vy*yaw.cos())*0.02;
            out=c.step(s(i as f64*0.02,p,yaw));
            if out.state=="walking" && walk_start.is_none() {walk_start=Some(p);}
            if out.terminal {break;}
        }
        let aligned=walk_start.unwrap();
        assert!(aligned[0].hypot(aligned[1])>0.05);
        // Faster turns reduce the drift distance; the invariant is that the
        // first walking segment starts at the displaced alignment position.
        assert_ne!(aligned,[0.,0.,0.12]);
        assert_eq!(out.state,"complete");
        assert!((p[0]-0.13).hypot(p[1]+0.8)<0.05);
    }
    #[test] fn translating_turn_does_not_trigger_old_workspace_limits() {
        let mut c=Point::new([0.,-0.8],0.2).unwrap();let mut out=c.step(s(0.,[0.;3],0.));
        for i in 1..1000 {
            let t=i as f64*0.02;let moving=(t-1.).max(0.);
            out=c.step(s(t,[moving*0.10,0.,0.],-moving*0.10));if out.terminal {break;}
        }
        assert!(!out.terminal);assert_ne!(out.state,"turn_workspace_bound");
        assert_ne!(out.state,"workspace_bound");
        let mut interrupted=s(20.,[1.9,0.,0.],-1.9);interrupted.manual_override=true;
        assert!(c.step(interrupted).terminal);
        assert_eq!(c.step(s(30.,[0.;3],0.)).command,[0.;3]);
    }
    #[test] fn heading_and_path_disturbances_realign_in_the_same_run() {
        for disturbance in ["heading","cross","overshoot"] {
            let goal=[0.5,0.];let mut c=Point::new(goal,0.2).unwrap();
            let mut p=[0.,0.,0.];let mut yaw:f64=0.;let mut out=c.step(s(0.,p,yaw));
            let mut disturbed=0;let mut corrected=false;
            for i in 1..4500 {
                let v=out.command;
                yaw=wrap(yaw+v[2]*0.02);
                p[0]+=v[0]*yaw.cos()*0.02;p[1]+=v[0]*yaw.sin()*0.02;
                if i>110 && disturbed<40 {
                    match disturbance {
                        "heading"=>yaw=wrap(yaw+0.04),
                        "cross"=>p[1]+=0.012,
                        _=>p[0]+=0.014,
                    }
                    disturbed+=1;
                }
                out=c.step(s(i as f64*0.02,p,yaw));
                if out.state=="realigning" {corrected=true;assert_eq!(out.command,[0.;3]);}
                if out.terminal {break;}
            }
            assert!(corrected,"{disturbance}");
            assert_eq!(out.state,"complete","{disturbance}: pos={p:?}");
            assert!((p[0]-goal[0]).hypot(p[1]-goal[1])<=0.05);
        }
    }
    #[test] fn moving_through_heading_tolerance_does_not_start_walking() {
        let mut c=Point::new([0.8,0.],0.2).unwrap();
        for i in 0..=50 {c.step(s(i as f64*0.02,[0.;3],-0.13));}
        for i in 51..=86 {
            let out=c.step(s(i as f64*0.02,[0.;3],-0.11+(i-51) as f64*0.006));
            assert_eq!(out.command[0],0.);assert_ne!(out.state,"walking");
        }
        let mut out=c.step(s(1.74,[0.;3],0.1));
        for i in 88..=140 {out=c.step(s(i as f64*0.02,[0.;3],0.1));}
        assert_eq!(out.state,"walking");
    }
    #[test] fn quiet_turn_accepts_both_sides_of_hysteresis_band() {
        for heading in [-0.18,-0.15,-0.12,0.12,0.15,0.18] {
            let mut c=Point::new([0.8,0.],0.2).unwrap();
            for i in 0..=50 {c.step(s(i as f64*0.02,[0.;3],0.));}
            // Coast gently into the band between the turn-entry and exit
            // tolerances, then hold still. Both signs and the boundary must
            // progress without waiting for the overall deadline.
            let mut out=c.step(s(1.02,[0.;3],heading/10.));
            for i in 52..=60 {out=c.step(s(i as f64*0.02,[0.;3],heading*(i-50) as f64/10.));}
            assert_eq!(out.state,"turn_settling");
            for i in 61..=105 {out=c.step(s(i as f64*0.02,[0.;3],heading));}
            assert_eq!(out.state,"walking","heading={heading}");
            assert!(out.command[0]>0.);
        }
    }
    #[test] fn stalled_turn_pulses_are_bounded_and_manual_stop_latches() {
        let mut c=Point::new([0.,0.8],0.2).unwrap();let mut start=None;let mut pulses=0;
        for i in 0..500 {
            let t=i as f64*0.02;let out=c.step(s(t,[0.;3],0.));
            if out.command[2]!=0. {
                assert_eq!(out.command,[0.,0.,1.]);
                let at=*start.get_or_insert_with(|| {pulses+=1;t});
                assert!(t-at<0.61);
            } else {start=None;}
        }
        assert!(pulses>=3);assert!(!c.terminal);
        let mut stop=s(10.,[0.;3],0.);stop.manual_override=true;
        assert_eq!(c.step(stop).state,"manual_override");
        assert_eq!(c.step(s(10.02,[0.;3],0.)).command,[0.;3]);
    }
    #[test] fn early_brake_then_wait_through_heading_overshoot() {
        let mut c=Point::new([0.2,0.1],0.2).unwrap();let mut yaw=0.;let mut braking=None;
        for i in 0..100 {
            let t=i as f64*0.02;
            if t>1. {yaw+=0.02;}
            let out=c.step(s(t,[0.;3],yaw));
            if out.state=="turn_settling" {braking=Some(t);break;}
        }
        let at=braking.unwrap();
        assert!(at<1.6);assert!(yaw<0.1_f64.atan2(0.2));
        // Coast far past the target. An error outside the heading tolerance
        // must not cause an immediate reverse command before settling.
        for i in 1..=45 {
            yaw+=0.02;
            let out=c.step(s(at+i as f64*0.02,[0.;3],yaw));
            assert_eq!(out.command,[0.;3]);assert_eq!(out.state,"turn_settling");
        }
        let mut out=c.step(s(at+0.92,[0.;3],yaw));
        for i in 47..=80 {out=c.step(s(at+i as f64*0.02,[0.;3],yaw));}
        assert_eq!(out.command,[0.,0.,-1.]);
    }
    #[test] fn delayed_asymmetric_turn_response_reaches_left_front_goal() {
        // Synthetic response envelope around the measured short-turn data.
        // It exercises delayed gait onset and coasting, not sim-real accuracy.
        for gain in [0.5,0.9,1.2] {
            let mut c=Point::new([0.2,0.1],0.2).unwrap();let mut p=[0.;3];let mut yaw=0.;let mut rate=0.;
            let mut delay=std::collections::VecDeque::from(vec![[0.;3];10]);
            let mut out=c.step(s(0.,p,yaw));
            for i in 1..4500 {
                delay.push_back(out.command);let v=delay.pop_front().unwrap();
                let asymmetry=if v[2]>=0. {gain} else {gain*0.8};
                rate+=(v[2]*asymmetry-rate)*0.02/0.20;
                yaw=wrap(yaw+rate*0.02);
                let vx=v[0]*0.6+0.02*rate.abs();
                p[0]+=vx*yaw.cos()*0.02;p[1]+=vx*yaw.sin()*0.02;
                out=c.step(s(i as f64*0.02,p,yaw));if out.terminal {break;}
            }
            assert_eq!(out.state,"complete","gain={gain}, p={p:?}");
            assert!((p[0]-0.2).hypot(p[1]-0.1)<=0.05);
        }
    }
}
