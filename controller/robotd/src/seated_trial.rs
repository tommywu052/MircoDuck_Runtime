//! Manual seated trial. Inference uses the two trained networks and the gait bank.
use std::f32::consts::TAU;
mod bank { include!("omni_constants.rs"); }
pub use bank::{ACTOR, TURN, CYCLES, REVERSE};
pub static LOADED: std::sync::atomic::AtomicBool=std::sync::atomic::AtomicBool::new(false);
pub type Twist=[f32;3];
const LEG:[usize;10]=[0,1,2,3,4,9,10,11,12,13];
const LIMIT:[f32;5]=[0.38,0.43,0.55,0.65,0.72];
const DIRECTION_TRANSFER:u16=1024;
fn smooth(x:f32)->f32 {let u=x.clamp(0.,1.);u*u*(3.-2.*u)}
fn norm(a:Twist)->f32 {a.iter().map(|v|v*v).sum::<f32>().sqrt()}
fn scaled(c:Twist)->Twist {[c[0]/0.05,c[1]/0.05,c[2]/0.30]}
pub fn gait(c:Twist,phase:f32)->([f32;10],f32) {
    let axis=scaled(c);let mag=norm(axis);let mut near=[(f32::INFINITY,0usize);3];
    for (j,point) in bank::DIRECTIONS.iter().enumerate() {
        let dist=(0..3).map(|k|(axis[k]/mag.max(1e-7)-point[k]).powi(2)).sum::<f32>();
        let mut pair=(dist,j);
        for entry in &mut near {if pair.0<entry.0 {std::mem::swap(entry,&mut pair);}}
    }
    let weights=near.map(|(d,_)|1./d.max(1e-7).powi(2));let sum=weights.iter().sum::<f32>();
    let mut leg=[0.;10];let mut freq=0.;let mut scale=0.;
    let (sin,cos)=phase.sin_cos();
    for ((_,id),w) in near.into_iter().zip(weights) {
        let w=w/sum;freq+=w*bank::HZ[id];scale+=w*bank::LENGTHS[id];
        for (j,a) in leg.iter_mut().enumerate() {
            let [dc,s,c]=bank::COEFF[id][j];*a+=w*(0.6*dc+s*sin+c*cos)*LIMIT[j%5];
        }
    }
    let amp=(mag/scale).min(1.6);(leg.map(|a|a*amp),freq)
}

#[cfg(test)]
mod stop_tests {
    use super::*;

    fn tick(trial:&mut Trial,volts:f64,stick:f64,live:bool,pitch:f64,rate:f64)->Option<Route> {
        trial.tick(0.02,[0.1;14],[0.2;14],0,volts,live,true,[stick,0.,0.],[stick,0.,0.],
            [0.,rate,0.],[-pitch.sin(),0.,-pitch.cos()])
    }
    #[test]
    fn a_held_reversal_resumes_from_measured_support_without_another_release() {
        let mut trial=Trial::default();
        for _ in 0..310 {tick(&mut trial,6.94,0.,true,0.,0.);}
        for _ in 0..50 {tick(&mut trial,6.94,0.18,true,0.,0.);}
        let first=tick(&mut trial,6.94,-0.18,true,0.,0.).unwrap();
        assert!(!first.moving);assert_eq!(trial.gate.unwrap().0,DIRECTION_TRANSFER);
        let anchor=trial.mix(&first,[0.;14],[0.;14],[0.;14],[0.;14],[0.;14]);
        assert!((anchor[0]-0.2).abs()<1e-4);
        for _ in 0..70 {tick(&mut trial,6.94,-0.18,true,0.,0.);}
        assert_eq!(tick(&mut trial,6.94,-0.18,true,0.,0.).unwrap().label,"scoot_back");
    }
    #[test]
    fn accepts_a_new_live_press_after_a_short_release_but_not_after_signal_loss() {
        for normal_release in [true,false] {
            let mut trial=Trial::default();
            for _ in 0..310 {tick(&mut trial,7.16,0.,true,0.,0.);}
            assert!(tick(&mut trial,7.16,-0.20,true,0.,0.).unwrap().moving);
            for _ in 0..20 {
                tick(&mut trial,7.16,if normal_release {0.} else {-0.20},normal_release,0.,0.);
            }
            let mut resumed=false;
            for _ in 0..90 {
                resumed|=tick(&mut trial,7.16,0.18,true,0.,0.).is_some_and(|r|r.moving);
            }
            assert_eq!(resumed,normal_release);
        }
    }
    #[test]
    fn loaded_voltage_and_qualified_handoff() {
        let mut trial=Trial::default();
        for _ in 0..320 {assert!(tick(&mut trial,6.90,0.,true,0.,0.).is_none());}
        for i in 0..3000 {
            let voltage=[6.90,7.16,6.94,6.99,6.80,6.61][i%6];
            let route=tick(&mut trial,voltage,-0.2,true,0.,0.).unwrap();
            assert!(route.moving);
            assert!((route.command[0]+0.2/6.).abs()<1e-5);
        }
        let stop=tick(&mut trial,bank::EMPTY_V,-0.2,true,0.,0.).unwrap();
        assert!(!stop.moving);assert_eq!(trial.gate.unwrap().0,32);
        let first=trial.mix(&stop,[0.;14],[0.;14],[0.;14],[0.;14],[0.;14]);
        assert!((first[0]-0.2).abs()<1e-4);
        for _ in 0..100 {
            assert_eq!(tick(&mut trial,7.35,-0.2,true,0.21,-0.6).unwrap().label,"scoot_return");
        }
        for _ in 0..100 {tick(&mut trial,7.35,-0.2,true,0.,0.);}
        assert!(!trial.active());
        assert!(tick(&mut trial,7.35,-0.2,true,0.,0.).is_none());
        tick(&mut trial,7.35,0.,true,0.,0.);
        assert!(tick(&mut trial,7.35,-0.2,true,0.,0.).unwrap().moving);
        assert!(!tick(&mut trial,7.35,-0.2,false,0.,0.).unwrap().moving);
        assert_eq!(trial.gate.unwrap().0,512);
    }
}
#[derive(Copy,Clone,Default,PartialEq)]
enum State {#[default] Hold, Move, Stop, Return}
#[derive(Default)]
pub struct Trial {
    state:State, seated:f32, armed:bool, elapsed:f32, phase:f32, integral:f32, yaw:f32,
    recovery:f32, anchor:[f32;14], ref_direction:Twist,
    pub telemetry:Option<[f32;9]>,pub gate:Option<(u16,f64)>,exit_reason:u16,turn_phase:f32,
    support:[f32;14],stop_pose:[f32;14],settle_age:f32,quiet:f32,sit_mix:f32,
    rear_motion:bool,brace_risk:f32,brace_entry:f32,resume_after_handoff:bool,
    pub balance:Option<[f32;4]>,
}
pub struct Route {pub command:Twist,pub drive:Twist,pub moving:bool,pub label:&'static str,
    pub turn_phase:f32,pub turn_weight:f32,pub reverse_weight:f32,leg:[f32;10],recovery:f32,entry:f32}
pub fn blend(mut a:[f32;14],b:[f32;14],w:f32)->[f32;14]{
    for (v,x) in a.iter_mut().zip(b){*v+=w*(x-*v);}a
}
impl Trial {
    pub fn active(&self)->bool {self.state!=State::Hold}
    fn enter(&mut self,state:State,previous:[f32;14]) {
        self.state=state;self.elapsed=0.;self.anchor=previous;self.integral=0.;self.armed=false;
        if state==State::Move {self.phase=0.;self.turn_phase=0.;self.recovery=0.;self.exit_reason=0;self.rear_motion=false;self.resume_after_handoff=false;}
    }
    pub fn tick(&mut self,dt:f64,previous:[f32;14],measured:[f32;14],permit_bits:u16,volts:f64,live:bool,folded:bool,requested:[f64;3],
                applied:[f64;3],gyro:[f64;3],gravity:[f64;3])->Option<Route>{
        self.telemetry=None;
        self.balance=None;
        let dt=(dt as f32).clamp(0.,0.04);
        let [_,_,gravity_z]=gravity;
        let valid=requested.into_iter().chain(applied).chain(gyro).chain(gravity).all(f64::is_finite)
            && measured.iter().all(|q|q.is_finite());
        let fault=permit_bits | if valid {0} else {64} | if gravity_z < -0.93969262 {0} else {128}
            | if volts.is_finite() && volts>bank::EMPTY_V {0} else {32};
        let safe=fault==0;
        let neutral=requested[0].hypot(requested[1])<0.015 && requested[2].abs()<0.045;
        self.gate=Some((fault,volts));
        // The handheld's full stick is 0.30 m/s or 1.50 rad/s. Preserve its
        // speed slider and the upstream limiter across the entire stick travel.
        let mut cmd=applied.map(|v|v as f32);
        let r=cmd[0].hypot(cmd[1]);
        let scale=0.05/r.max(0.30);cmd[0]*=scale;cmd[1]*=scale;cmd[2]=(cmd[2]*0.2).clamp(-0.30,0.30);
        let engaged=!neutral&&(r>=0.015 || applied[2].abs()>=0.045);
        if valid {self.yaw+=0.08*((gyro[2] as f32)-self.yaw);}
        let was_moving=self.state==State::Move;
        let stable=gravity_z < -0.984807753 && gyro[0].hypot(gyro[1])<0.40;
        let direction=scaled(requested.map(|v|v as f32));
        let dot:f32=direction.iter().zip(self.ref_direction).map(|(a,b)|a*b).sum();
        let sharp_change=dot<0.70*norm(direction)*norm(self.ref_direction);
        match self.state {
            State::Hold=>{
                self.seated=(self.seated+dt).min(6.);
                if !safe||!folded||self.seated<5.999 {self.armed=false;return None;}
                if neutral {self.armed=true;return None;}
                if !self.armed||!engaged||!live {return None;}
                self.support=previous;
                self.enter(State::Move,previous);
            }
            State::Move if !safe=>{self.exit_reason=fault;self.enter(State::Return,previous);}
            State::Move if neutral||!live=>{self.exit_reason=if !live {512} else {256};self.enter(State::Stop,previous);}
            State::Move if sharp_change=>{self.exit_reason=DIRECTION_TRANSFER;self.enter(State::Stop,previous);}
            State::Stop if !safe||self.settle_age>=0.4=>self.enter(State::Return,previous),
            State::Return if self.sit_mix>=1. && stable=>{
                self.enter(State::Hold,previous);
                self.armed=safe && live && (neutral || self.resume_after_handoff);
                return None;
            }
            _=>{}
        }
        let moving=self.state==State::Move;
        if !moving {
            // The gait's last command may lead the loaded ankles by tens of degrees.
            // Anchor the stop at the encoders, then regain the pre-move seated support.
            if was_moving {
                self.stop_pose=measured;self.settle_age=0.;self.quiet=0.;self.sit_mix=0.;
                self.resume_after_handoff=matches!(self.exit_reason,256|DIRECTION_TRANSFER);
            }
            // A normal release or a deliberate sharp turn may resume after settling.
            self.resume_after_handoff &= safe && (live || neutral);
            // Give hard faults straight back to the native handler.
            if permit_bits!=0 || !valid {
                self.enter(State::Hold,previous);self.gate=Some((fault|self.exit_reason,volts));return None;
            }
            self.quiet=if stable {self.quiet+dt} else {0.};
            let rate=if self.quiet>=0.20 && self.settle_age>=0.40 {1./0.40} else {-1./0.12};
            self.sit_mix=(self.sit_mix+dt*rate).clamp(0.,1.);
            let pitch=(-gravity[0] as f32).clamp(-1.,1.).asin();
            let nose_up_rate=-gyro[1] as f32;
            self.brace_risk=if self.rear_motion {
                smooth((pitch-0.060)/0.070)*(pitch+0.15*nose_up_rate.max(0.)-0.035).clamp(0.,0.35)
            } else {0.};
            self.balance=Some([pitch,nose_up_rate,self.quiet,self.sit_mix]);
            self.brace_entry=smooth(self.settle_age/0.10);
            self.settle_age+=dt;
        }
        if !moving {cmd=[0.;3];}
        self.gate=Some((fault|self.exit_reason,volts));
        let mut drive=cmd;let mut leg=[0.;10];let mut turn_weight=0.;let mut reverse_weight=0.;
        if moving {
            self.ref_direction=direction;
            let err=cmd[2]-self.yaw;self.integral=(self.integral+dt*0.48*0.14*err).clamp(-0.13,0.13);
            drive[2]=(cmd[2]+0.14*err+self.integral).clamp(-0.46,0.46);
            let xy=cmd[0].hypot(cmd[1]);
            let rear_cos=-cmd[0]/xy.max(1e-6);
            if xy>0.002 {self.rear_motion=rear_cos>0.65;}
            reverse_weight=smooth((rear_cos-0.77)/(0.96-0.77))*smooth((0.16-cmd[2].abs())/0.12);
            if xy>0. {
                // The previous rear gait needs a larger input to overcome static friction.
                let compensation=0.020+0.012*reverse_weight;
                let effort=xy+compensation*(1.-(xy/0.05).min(1.))*(-(-xy/0.004).exp_m1());
                drive[0]=cmd[0]*effort/xy;drive[1]=cmd[1]*effort/xy;
            }
            let (shift,hz)=gait(drive,self.phase);leg=shift;
            self.phase=(self.phase+TAU*hz*dt)%TAU;
            turn_weight=smooth(((0.018-xy)/0.012).clamp(0.,1.)*((cmd[2].abs()-0.06)/0.10).clamp(0.,1.));
            let tilt=(-(gravity_z as f32)).clamp(-1.,1.).acos().to_degrees();
            let weight=((tilt-10.)/7.).clamp(0.,1.);self.recovery+=(weight-self.recovery)*if weight>self.recovery {0.35} else {0.055};
        }
        let label=match self.state {
            State::Move if turn_weight>0.99=>if cmd[2]>0. {"scoot_ccw"} else {"scoot_cw"},
            State::Move if cmd[2].abs()>0.06=>"scoot_curve",
            State::Move if cmd[0].abs()>0.017 && cmd[1].abs()>0.017=>"scoot_diag",
            State::Move if cmd[1].abs()>cmd[0].abs()=>if cmd[1]>0. {"scoot_left"} else {"scoot_right"},
            State::Move=>if cmd[0]>0. {"scoot_fwd"} else {"scoot_back"},
            State::Stop=>"scoot_stop",_=>"scoot_return"};
        let entry=smooth(self.elapsed/if self.state==State::Stop {0.4} else {0.6});
        let route=Route{command:cmd,drive,moving,label,turn_phase:self.turn_phase,
            turn_weight,reverse_weight,leg,recovery:self.recovery,entry};
        if moving {self.turn_phase=(self.turn_phase+TAU*1.65*dt)%TAU;}
        self.telemetry=Some([cmd[0],cmd[1],cmd[2],drive[0],drive[1],drive[2],self.recovery,turn_weight,self.elapsed]);
        self.elapsed+=dt;
        Some(route)
    }
    pub fn mix(&self,r:&Route,mut base:[f32;14],turn:[f32;14],reverse:[f32;14],sit:[f32;14],previous:[f32;14])->[f32;14]{
        if !r.moving {
            let mut brace=blend(self.stop_pose,self.support,self.brace_entry);
            let risk=self.brace_risk;
            for (left,right,gain,limit) in [(2,11,-4.75,0.55),(3,12,-0.20,0.65),(4,13,-1.95,0.65)] {
                let offset=(gain*risk).clamp(-limit,limit);
                brace[left]+=offset;brace[right]-=offset;
            }
            brace[5]+=(-3.5*risk).clamp(-0.60,0.);
            brace[6]+=(-0.25*risk).clamp(-0.60,0.);
            return blend(brace,sit,smooth(self.sit_mix));
        }
        for (i,d) in LEG.into_iter().zip(r.leg) {base[i]+=d;}
        let rear=blend(previous,reverse,bank::REVERSE_ALPHA);
        let motion=blend(blend(blend(base,turn,r.turn_weight),rear,r.reverse_weight),sit,r.recovery);
        blend(self.anchor,motion,r.entry)
    }
}
