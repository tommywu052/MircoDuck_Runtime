//! Read-only audit of a saved session. Uses final graph poses, not a live replay.
use maploc::{mapper::{Session,MapperConfig}, field::Field,
    matcher::{match_wide,Window,eigen_sym3,MatchResult}};
use serde_json::json;
fn refusal(c:&MapperConfig,m:&MatchResult,margin:f64,span:f64,half_yaw:f64)->Option<String> {
    if span<c.wide_min_span_rad {return Some(format!("span {:.0} < {:.0} deg",span.to_degrees(),c.wide_min_span_rad.to_degrees()))}
    if m.n_points<c.min_match_points {return Some("too few points".into())}
    let (v,_)=eigen_sym3([[m.cov[0][0],m.cov[0][1],0.],[m.cov[1][0],m.cov[1][1],0.],[0.,0.,0.]]);
    let sigma=v.into_iter().fold(0.,f64::max).sqrt();
    if sigma>c.reloc_max_sigma_xy_m {return Some(format!("position sigma {sigma:.3} > {:.3} m",c.reloc_max_sigma_xy_m))}
    if m.cov[2][2].sqrt()>c.reloc_max_sigma_yaw_rad && half_yaw>c.reloc_yaw_prior_rad {return Some("heading uncertainty".into())}
    if m.hit_frac<c.wide_min_hit_frac {return Some("poor wall fit".into())}
    if m.known_frac<c.min_known_frac {return Some("mostly unknown".into())}
    if m.conflict_frac>c.max_conflict {return Some("free space conflict".into())}
    if margin<c.wide_min_margin {return Some(format!("ambiguous margin {margin:.3} < {:.3}",c.wide_min_margin))}
    None
}
fn main() {
    let path=std::env::args().nth(1).expect("session.json");
    let s:Session=serde_json::from_slice(&std::fs::read(path).unwrap()).unwrap();
    let c=MapperConfig::default();
    // This inversion is valid only for the default isotropic noise model.
    assert_eq!(c.odometry.along_per_m,c.odometry.across_per_m);
    let mut paths=vec![0.;s.keyframes.len()];
    for e in &s.graph.edges {
        if format!("{:?}",e.kind)=="Odometry" {
            assert!((e.info[0][0]-e.info[1][1]).abs()<1e-6);
            paths[e.to]=paths[e.from]+(1./e.info[0][0].sqrt()-c.odometry.base_xy_m)/c.odometry.along_per_m;
        }
    }
    let mut rows=vec![];
    for n in 1..s.keyframes.len() {
        let p=s.graph.nodes[n];
        let mut near:Vec<_>=(0..n).filter(|&i| !s.keyframes[i].occ.is_empty())
            .map(|i|(p.dist(s.graph.nodes[i]),i)).filter(|&(d,_)|d<=c.local_radius_m).collect();
        near.sort_by(|a,b|a.0.total_cmp(&b.0).then(a.1.cmp(&b.1)));near.truncate(c.local_max_keyframes);
        let local:Vec<_>=near.iter().map(|x|x.1).collect();
        let radius=(c.loop_base_m+c.loop_per_m*paths[n]).min(c.loop_max_m);
        let mut candidates:Vec<_>=(0..n).filter(|&i| paths[n]-paths[i]>=c.loop_min_path_m
            && !local.contains(&i) && !s.keyframes[i].occ.is_empty()
            && p.dist(s.graph.nodes[i])<=radius+1.5).collect();
        candidates.sort_by(|&a,&b|p.dist(s.graph.nodes[a]).total_cmp(&p.dist(s.graph.nodes[b])).then(a.cmp(&b)));
        candidates.truncate(24);
        let others:Vec<_>=(0..n).rev().filter(|&i|s.island[i]==s.island[n])
            .take(c.composite_keyframes-1).map(|i|(p.between(s.graph.nodes[i]),&s.keyframes[i])).collect();
        let scan=s.keyframes[n].composite(&others);
        let trial=if candidates.is_empty() {json!({"refusal":"no candidate"})} else {
            let set:Vec<_>=candidates.iter().map(|&i|(s.graph.nodes[i],&s.keyframes[i])).collect();
            Field::build(&c.field,&set,0.5).and_then(|f|match_wide(&f,&scan,Window{center:p,half_xy:radius,half_yaw:c.loop_half_yaw_rad,step_yaw:2f64.to_radians()},&c.matcher))
                .map(|w|json!({"refusal":refusal(&c,&w.best,w.margin,scan.span_rad,c.loop_half_yaw_rad),"rank":w.best.rank,"hit":w.best.hit_frac,"margin":w.margin,"pose":w.best.pose}))
                .unwrap_or(json!({"refusal":"no field or match"}))
        };
        rows.push(json!({"node":n,"path_m":paths[n],"local":local,"loop_candidates":candidates,"loop_trial":trial,
            "composite_span_deg":scan.span_rad.to_degrees(),"individual_span_deg":s.keyframes[n].span_rad.to_degrees(),
            "radius_m":radius}));
    }
    let n=s.keyframes.len()-1;
    // Compare the return scan against ONLY pre-movement start scans. Never include itself.
    let start:Vec<_>=(0..n).filter(|&i|s.keyframes[i].odom.dist(s.keyframes[0].odom)<0.01)
        .take_while(|&i|i<10).map(|i|(s.graph.nodes[i],&s.keyframes[i])).collect();
    let field=Field::build(&c.field,&start,0.5).unwrap();
    let p=s.graph.nodes[n];
    let others:Vec<_>=(0..n).rev().take(2).map(|i|(p.between(s.graph.nodes[i]),&s.keyframes[i])).collect();
    let scan=s.keyframes[n].composite(&others);
    let mut matches=vec![];
    for (name,center) in [("estimate",p),("user_start_hypothesis",s.graph.nodes[0])] {
        if let Some(w)=match_wide(&field,&scan,Window{center,half_xy:0.8,half_yaw:15f64.to_radians(),step_yaw:1f64.to_radians()},&c.matcher) {
            let b=w.best;matches.push(json!({"center":name,"pose":b.pose,"rank":b.rank,"hit":b.hit_frac,
                "known":b.known_frac,"conflict":b.conflict_frac,"points":b.n_points,"margin":w.margin,
                "sigma_xy":[b.cov[0][0].sqrt(),b.cov[1][1].sqrt()],"sigma_yaw_deg":b.cov[2][2].sqrt().to_degrees(),
                "distance_to_start":b.pose.dist(s.graph.nodes[0])}));
        }
    }
    println!("{}",serde_json::to_string_pretty(&json!({"basis":"final saved poses; path reconstructed from default isotropic odometry edge weights; not exact online candidate replay", "rows":rows,"return_vs_initial_only":matches})).unwrap());
}
