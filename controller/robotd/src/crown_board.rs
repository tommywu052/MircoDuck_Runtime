use duck_control::{obs::Observation, policy::{Net, Policy, PolicyError, PolicyPaths}};
use std::path::Path;

mod params { include!("crown_params.rs"); }
type Action = [f32; 14];
fn unit(x: f32) -> f32 { x.clamp(0.,1.) }

#[derive(Default)]
struct Memory {
    entry: f32, severe: bool, start: Action, trend: f32, prev: f32,
    quiet: u8, released: bool, filtered: Action, lateral: Action, late: Action,
}

pub struct Crown { networks: Policy, state: Memory }

impl Crown {
    pub fn load(dir: &Path) -> Result<Self,PolicyError> {
        let networks = Policy::load(&PolicyPaths {
            walk: dir.join("transition159-delta.onnx"),
            stand: Some(dir.join("crown159-delta.onnx")), ..Default::default()
        },0.)?;
        Ok(Self {networks,state:Memory::default()})
    }
    pub fn reset(&mut self) { self.state=Memory::default(); }
    pub fn correct(&mut self, tick:u16, obs:&Observation, actors:&mut Policy, a:&mut Action)
        -> Result<(),PolicyError> {
        if tick>=26 {return Ok(());}
        let x=obs.as_slice();
        let side=x[4].clamp(-0.999,0.999).asin();
        let rate=(x[0]*x[5]-x[2]*x[3])/side.cos().max(0.25);
        let pitch=x[3].atan2(x[5]);
        let w=x[1];
        let t=f32::from(tick);
        let s=&mut self.state;
        if tick==0 {
            let projected=(side+0.075*rate).to_degrees().abs();
            s.entry=unit((projected-8.5)/6.);
            s.severe=projected>15.5;
            s.start.copy_from_slice(&x[6..20]); s.prev=w;
        }
        s.trend=0.55*s.trend+0.45*((w-s.prev)/0.02).clamp(-120.,120.);
        s.prev=w;
        let horizon=(w.max(0.)/(-s.trend).max(0.01)).min(0.1);
        let travel=w.max(0.)*horizon+0.5*s.trend.clamp(-90.,50.)*horizon*horizon;
        let fast=unit((w-1.)/1.5)*unit((travel-pitch+0.08)/0.18);
        let speed=x[..3].iter().map(|v|v*v).sum::<f32>().sqrt();
        let quiet=x[5]>0.9 && side.abs()<(if s.severe {0.11} else {0.10}) && speed<1.8;
        s.quiet=if quiet {s.quiet+1} else {0};
        s.released |= s.quiet>=3;
        let base=*a;
        if !s.released && (s.severe || (s.entry>0. && tick<25)) {
            let bound=if s.severe {1.35} else {1.10};
            let blend=if s.severe {0.55} else {0.5};
            let raw=self.networks.infer(obs,if s.severe {Net::Stand} else {Net::Walk})?;
            for j in 0..14 {s.filtered[j]=blend*raw[j].clamp(-bound,bound)+(1.-blend)*s.filtered[j];}
            let mut u=s.filtered;
            for j in 2..5 {
                let common=(u[j]+u[j+9])/2.; let diff=(u[j]-u[j+9])*0.5*fast;
                u[j]=common+diff; u[j+9]=common-diff;
            }
            let rise=unit((t+1.)/2.);
            if !s.severe {
                let env=s.entry*rise*unit((25.-t)/6.);
                for j in 0..14 {a[j]+=env*u[j];}
            } else {
                let native=actors.infer(obs,Net::Roulade)?;
                let env=rise*unit((26.-t)/6.);
                let advance=unit((0.70-pitch)/0.55);
                let carry=(1.-fast)*unit((3.3-w)/2.3);
                let continuation=(1.-fast)*unit((pitch+0.04)/0.45)*unit((26.-t)/8.);
                let lateral_side=x[4].clamp(-0.995,0.995).asin();
                let lateral_rate=(x[0]*x[5]-x[2]*x[3])/lateral_side.cos().max(0.25);
                let mut features=[0.;7];
                for (i,(time,width)) in [(0.025,0.065),(0.09,0.075),(0.17,0.10),(0.28,0.14),(0.42,0.14)].into_iter().enumerate(){
                    features[i]=unit(1.-(time-0.02*t).abs()/width);
                }
                features[5]=((lateral_side+0.065*lateral_rate)/0.75).clamp(-1.5,1.5);
                features[6]=((pitch-0.06*w)/0.7).clamp(-1.5,1.5);
                for j in 0..14 {
                    let posture=s.start[j]+advance*(params::REFERENCE[j]-s.start[j]);
                    if matches!(j,0|1|7|8|9|10) {u[j]+=(posture-base[j]).clamp(-1.9,1.9);}
                    else {
                        u[j]+=0.75*carry*(posture-base[j]).clamp(-1.3,1.3);
                        u[j]+=continuation*(native[j]-base[j]).clamp(-2.2,2.2);
                    }
                    let group=[1,1,0,0,0,2,2,1,1,1,1,0,0,0][j];
                    let scale=(1.+(params::GAINS[0][group]+unit(pitch/0.75)*params::GAINS[1][group]+unit((3.-w)/5.)*params::GAINS[2][group])).clamp(0.,1.5);
                    let lateral:f32=(0..7).map(|i|features[i]*params::LATERAL[i][j]).sum();
                    s.lateral[j]=0.48*s.lateral[j]+0.52*lateral.clamp(-3.,3.);
                    a[j]+=((base[j]+env*u[j])-base[j])*scale+env*s.lateral[j];
                }
                if tick>=17 {
                    let p=(t-17.)/8.;
                    let feat=[unit(1.-2.*p),1.-(2.*p-1.).abs(),unit(2.*p-1.),
                        (side/0.65).clamp(-1.7,1.7),(pitch/0.7).clamp(-1.7,1.7),
                        (rate/5.).clamp(-1.7,1.7),(w/5.).clamp(-1.7,1.7),
                        ((side+0.09*rate)/0.45).clamp(-1.,1.),((pitch-0.09*w)/0.45).clamp(-1.,1.)];
                    let out:[f32;15]=std::array::from_fn(|j|(0..9).map(|i|feat[i]*params::LATE[i][j]).sum());
                    let gate=unit((t-16.)/2.)*unit((26.-t)/2.);
                    for j in 0..14 {
                        s.late[j]=0.32*s.late[j]+0.68*out[j].clamp(-3.2,3.2);
                        a[j]+=gate*(s.late[j]+out[14].clamp(-1.,1.)*(a[j]-base[j]));
                    }
                }
            }
        }
        let max_delta=(0..14).map(|j|(a[j]-base[j]).abs()).fold(0.,f32::max);
        tracing::info!(tick,severe=s.severe,released=s.released,entry=s.entry,max_delta,w,pitch,side,"hs crown");
        Ok(())
    }
}
