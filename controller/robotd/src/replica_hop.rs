//! Bounded, operator-triggered trial of the unmodified replica hop ONNX.
//! No device access. The normal daemon safety path still owns every motor write.
use duck_control::obs::Observation;
use duck_control::policy::{Net, Policy, PolicyError, PolicyPaths, HopResidualPolicy};
use std::{path::Path, sync::atomic::{AtomicBool, Ordering}, time::Instant};
use sha2::{Digest,Sha256};
pub static C7_LOADED: AtomicBool = AtomicBool::new(false);
pub const C7_MODEL: &str = "e12d5893340878ff654e4e127b690d834cf55d72a79158628001108b42b16b00";
pub static C1_LOADED: AtomicBool = AtomicBool::new(false);
pub const C1_MODEL: &str = "056af887e4723b0321d816c81903d62338549d9f39064957153d9aa19fcd6e92";
pub static LOADED: AtomicBool = AtomicBool::new(false);
pub static AVAILABLE: AtomicBool = AtomicBool::new(false);
pub const MODEL: &str = "ddc7f7a0221b5c3e0cfa1d7cc392bba3e270a348b9cf21d66bef3cd7eff37bca";
pub const END: u16 = 215; // 1 s walk entry + 1 s trigger + .3 s unwind + 2 s walk recovery.

pub fn phase(tick: u16) -> Option<(&'static str, bool, f32)> {
    match tick {
        0..50 => Some(("replica_hop_ready", false, 0.)),
        50..100 => Some(("replica_hop_trigger", true, 1.)),
        100..115 => Some(("replica_hop_unwind", true, 0.)),
        115..END => Some(("replica_hop_recover", false, 0.)),
        _ => None,
    }
}
pub struct Hop { policy: Policy, c1_policy: Option<Policy>, c1: bool, c7_policy: Option<HopResidualPolicy>, c7: bool, memory: [f32;3], started: Option<Instant>, tick: u16 }
impl Hop {
    pub fn load(path: &Path) -> Result<Self, PolicyError> {
        let bytes=std::fs::read(path).map_err(|e|PolicyError::Inference(e.to_string()))?;
        let hash:String=Sha256::digest(&bytes).iter().map(|b|format!("{b:02x}")).collect();
        if hash!=MODEL{return Err(PolicyError::Inference("replica hop model hash mismatch".into()));}
        let policy=Policy::load(&PolicyPaths{walk:path.into(),..Default::default()},0.)?;
        AVAILABLE.store(true,Ordering::Relaxed);
        Ok(Self{policy,c1_policy:None,c1:false,c7_policy:None,c7:false,memory:[0.;3],started:None,tick:0})
    }
    pub fn load_c1(&mut self,path:&Path)->Result<(),PolicyError>{
        let bytes=std::fs::read(path).map_err(|e|PolicyError::Inference(e.to_string()))?;
        let hash:String=Sha256::digest(&bytes).iter().map(|b|format!("{b:02x}")).collect();
        if hash!=C1_MODEL{return Err(PolicyError::Inference("C1 model hash mismatch".into()));}
        self.c1_policy=Some(Policy::load(&PolicyPaths{walk:path.into(),..Default::default()},0.)?);
        C1_LOADED.store(true,Ordering::Relaxed);Ok(())
    }
    pub fn load_c7(&mut self,path:&Path)->Result<(),PolicyError>{
        let bytes=std::fs::read(path).map_err(|e|PolicyError::Inference(e.to_string()))?;
        let hash:String=Sha256::digest(&bytes).iter().map(|b|format!("{b:02x}")).collect();
        if hash!=C7_MODEL{return Err(PolicyError::Inference("C7 model hash mismatch".into()));}
        self.c7_policy=Some(HopResidualPolicy::load(path)?);
        C7_LOADED.store(true,Ordering::Relaxed);Ok(())
    }
    pub fn active(&self)->bool {self.started.is_some()}
    pub fn clear(&mut self){self.started=None;self.memory=[0.;3]; AVAILABLE.store(true,Ordering::Relaxed);}
    pub fn start(&mut self,c1:bool,c7:bool)->Result<(),&'static str>{
        if self.active(){return Err("hop already running");}
        if c1 && self.c1_policy.is_none(){return Err("C1 policy not loaded");}
        if c7 && self.c7_policy.is_none(){return Err("C7 policy not loaded");}
        if c1 && c7{return Err("choose one hop model");}
        self.c1=c1;self.c7=c7;self.memory=[0.;3];
        AVAILABLE.store(false,Ordering::Relaxed);
        self.tick=0; self.started=Some(Instant::now()); Ok(())
    }
    pub fn complete(&self)->bool {self.tick>=if self.c7{315}else{END}}
    pub fn step(&mut self,obs:&Observation,walk:&mut Policy,dt:f64)->Result<([f32;14],&'static str,bool),PolicyError>{
        let fail=|s:&str|PolicyError::Inference(format!("replica hop: {s}"));
        if self.started.is_none() || self.started.is_some_and(|t|t.elapsed().as_secs_f64()>if self.c7{7.5}else{5.})
            || !dt.is_finite() || dt<=0. || dt>0.05 {return Err(fail("control deadline"));}
        let phase_tick=if self.c7{self.tick.saturating_sub(100)}else{self.tick};
        let (label,is_hop,trigger)=phase(phase_tick).ok_or_else(||fail("trial complete"))?;
        let label=if self.c7 {match label {
            "replica_hop_ready"=>"replica_hop_c7_ready",
            "replica_hop_trigger"=>"replica_hop_c7_trigger",
            "replica_hop_unwind"=>"replica_hop_c7_unwind",
            _=>"replica_hop_c7_recover",
        }} else if self.c1 {match label {
            "replica_hop_ready"=>"replica_hop_c1_ready",
            "replica_hop_trigger"=>"replica_hop_c1_trigger",
            "replica_hop_unwind"=>"replica_hop_c1_unwind",
            _=>"replica_hop_c1_recover",
        }} else {label};
        let mut x=[0f32;61];x.copy_from_slice(obs.as_slice());x[48..].fill(0.);x[48]=trigger;
        let speed=x[..3].iter().map(|v|v*v).sum::<f32>().sqrt();
        if x[5]>-0.5 {return Err(fail("tilt exceeded 60 degrees"));}
        if (40..=50).contains(&phase_tick) && (x[5]>-0.94 || speed>1.5){return Err(fail("walk entry unstable"));}
        let input=Observation::from_raw(x).ok_or_else(||fail("nonfinite observation"))?;
        let residual_action=if self.c7 {
            let ph=if self.tick<150{0.}else if self.tick<215{1.}else{2.};
            let (a,m)=self.c7_policy.as_mut().ok_or_else(||fail("C7 unavailable"))?.infer(&x,&self.memory,ph)?;
            self.memory=m;Some(a)
        }else{None};
        let action=if is_hop {if let Some(a)=residual_action {a} else if self.c1 {self.c1_policy.as_mut().ok_or_else(||fail("C1 unavailable"))?.infer(&input,Net::Walk)?} else {self.policy.infer(&input,Net::Walk)?}} else {walk.infer(&input,Net::Walk)?};
        if !action.iter().all(|v|v.is_finite()){return Err(fail("nonfinite action"));}
        tracing::info!(tick=self.tick,phase=label,model=if self.c7 {C7_MODEL}else if self.c1 {C1_MODEL}else{MODEL},memory=?self.memory,action=?action,"replica hop tick");
        self.tick+=1;
        Ok((action,label,is_hop))
    }
}

pub fn filter_targets(home:&[f64;15],previous:&[f64;15],action:&[f32;14],scale:f64,leg_alpha:f64)->[f64;15]{
    let offsets=Observation::scatter_action(action);
    std::array::from_fn(|j|{
        if j==9{return home[j];}
        let alpha=if (5..9).contains(&j){0.5}else{leg_alpha};
        alpha*(home[j]+scale*offsets[j])+(1.-alpha)*previous[j]
    })
}

#[cfg(test)] mod tests {
    use super::*;
    #[test] fn exact_trigger_and_unwind_boundaries(){
        let p:Vec<_>=(0..END).map(|i|phase(i).unwrap()).collect();
        assert_eq!(p.iter().filter(|p|p.2==1.).count(),50);
        assert_eq!(p.iter().filter(|p|p.0=="replica_hop_unwind").count(),15);
        assert_eq!(p[49],("replica_hop_ready",false,0.));
        assert_eq!(p[50],("replica_hop_trigger",true,1.));
        assert_eq!(p[114],("replica_hop_unwind",true,0.));
        assert_eq!(p[115],("replica_hop_recover",false,0.));
        assert!(phase(END).is_none());
    }
}
