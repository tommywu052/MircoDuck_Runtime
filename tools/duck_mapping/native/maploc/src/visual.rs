//! RGB proposes a place; independent depth windows must confirm metric geometry.
//! No image score is converted into a pose measurement or operator origin reset.
use super::*;

#[derive(Debug, Clone, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct VisualHint {
    pub reference_node: usize,
    pub reference_end_ns: u64,
    pub relative: Pose2,
    pub t_ns: u64,
    pub image_id: String,
    pub inliers: usize,
    pub inlier_ratio: f64,
    pub coverage: f64,
    pub reprojection_px: f64,
}

impl Mapper {
    pub fn visual_status(&self) -> serde_json::Value { self.visual_status.clone() }

    /// Bind image references to graph nodes, not cached world coordinates that move
    /// when the graph is optimized. Empty operator-anchor nodes are never selected.
    pub fn visual_nodes(&self) -> serde_json::Value {
        serde_json::json!({"nodes":self.keyframes.iter().enumerate()
            .filter(|(i,k)|self.island[*i]==self.main_island() && !k.occ.is_empty())
            .map(|(i,k)|serde_json::json!({"id":i,"pose":self.graph.nodes[i],
                "odom":k.odom,"t_start_ns":k.t_start_ns,"t_end_ns":k.t_end_ns}))
            .collect::<Vec<_>>()})
    }

    pub fn offer_visual(&mut self, hint: VisualHint, now: u64) -> Result<(), String> {
        if hint.reference_node>=self.keyframes.len() ||
            self.keyframes[hint.reference_node].occ.is_empty() ||
            self.island[hint.reference_node]!=self.main_island() { return Err("invalid RGB reference node".into()); }
        let k=&self.keyframes[hint.reference_node];
        if hint.reference_end_ns!=k.t_end_ns {return Err("RGB reference node has been replaced".into());}
        if hint.t_ns>now || now-hint.t_ns>2_000_000_000 ||
            hint.t_ns.saturating_sub(k.t_end_ns)<15_000_000_000 {
            return Err("stale RGB frame or temporally adjacent reference".into());
        }
        if ![hint.relative.x,hint.relative.y,hint.relative.yaw,hint.inlier_ratio,
            hint.coverage,hint.reprojection_px].iter().all(|v|v.is_finite()) ||
            hint.relative.x.hypot(hint.relative.y)>0.4 || hint.relative.yaw.abs()>0.35 ||
            hint.inliers<16 || hint.inlier_ratio<0.65 || hint.inlier_ratio>1. ||
            hint.coverage<0.12 || hint.coverage>1. || hint.reprojection_px<0. || hint.reprojection_px>2.5 ||
            hint.image_id.is_empty() || hint.image_id.len()>128 {
            return Err("RGB evidence does not meet geometric validation".into());
        }
        if let Some(old)=&self.visual_hint {
            if hint.t_ns<=old.t_ns || hint.image_id==old.image_id { return Err("duplicate RGB observation".into()); }
            if old.reference_node!=hint.reference_node {self.visual_pending=None;}
        }
        self.visual_hint=Some(hint);
        Ok(())
    }

    pub(super) fn try_visual(&mut self, scan: &Keyframe) -> bool {
        let Some(h)=self.visual_hint.clone() else{return false;};
        if scan.t_end_ns.abs_diff(h.t_ns)>3_000_000_000 {return false;}
        let reference=h.reference_node;
        if reference>=self.keyframes.len() {return false;}
        let cutoff=self.keyframes[reference].t_end_ns;
        // Never validate against scans just added during this revisit.
        let center=self.graph.nodes[reference].compose(h.relative);
        let nodes=self.nearby(self.main_island(),center,1.0,24,
            &|i|self.keyframes[i].t_end_ns>cutoff);
        let mut status=serde_json::json!({"image_id":h.image_id,"reference_node":reference,
            "t_ns":scan.t_end_ns,"rgb_inliers":h.inliers,"accepted":false,
            "outcome":"no_depth_match"});
        let Some(field)=self.field_of(&nodes) else{self.visual_status=status;return false;};
        let Some(w)=match_wide(&field,scan,Window{center,half_xy:0.4,
            half_yaw:20f64.to_radians(),step_yaw:2f64.to_radians()},&self.cfg.matcher)
            else{self.visual_status=status;return false;};
        let m=w.best;
        status["rank"]=serde_json::json!(m.rank);
        status["points"]=serde_json::json!(m.n_points);
        status["margin"]=serde_json::json!(w.margin);
        status["hit_frac"]=serde_json::json!(m.hit_frac);
        // RGB supplies recognition, not metric constraints along an unobserved wall.
        let refusal=self.wide_refusal(&m,w.margin,self.cfg.wide_min_span_rad,20f64.to_radians());
        if m.rank<3 || m.hit_frac<0.8 || m.known_frac<0.8 || m.conflict_frac>0.05 || refusal.is_some() {
            status["outcome"]=serde_json::json!(refusal.unwrap_or_else(||"depth geometry not fully constrained".into()));
            self.visual_pending=None;self.visual_status=status;return false;
        }
        let implied=m.pose.compose(scan.odom.inverse());
        let confirmed=self.visual_pending.is_some_and(|(old,t,r)|r==reference && scan.t_start_ns>=t &&
            scan.t_end_ns.saturating_sub(t)<=30_000_000_000 && old.dist(implied)<=0.05 &&
            wrap(old.yaw-implied.yaw).abs()<=3f64.to_radians());
        self.visual_pending=Some((implied,scan.t_end_ns,reference));
        if !confirmed {status["outcome"]=serde_json::json!("awaiting_independent_depth_window");self.visual_status=status;return false;}
        let Some(predicted)=self.pose().map(|p|self.history.latest().map(|s|p.compose(s.odom_pose().inverse()).compose(scan.odom)).unwrap_or(p)) else {
            status["outcome"]=serde_json::json!("lost_pose_requires_relocalization");self.visual_status=status;return false;
        };
        if self.localization_only {
            let mut delta=predicted.between(m.pose);
            let scale=(0.10/delta.x.hypot(delta.y).max(1e-9)).min(3f64.to_radians()/delta.yaw.abs().max(1e-9)).min(1.);
            delta.x*=scale;delta.y*=scale;delta.yaw*=scale;
            self.loc=Loc::Tracking{map_from_odom:predicted.compose(delta).compose(scan.odom.inverse())};
            self.stationary_match_anchor=None;
            status["applied_correction"]=serde_json::json!(delta);
        } else {
            let node=self.add_node(scan.clone(),predicted,self.main_island(),false);
            self.link(node);self.chain=Some(node);
            self.graph.add_edge(Edge{from:reference,to:node,z:self.graph.nodes[reference].between(m.pose),
                info:info_in_frame(&m.info,m.pose.yaw),kind:EdgeKind::Loop});
            self.optimize();
            if let Loc::Tracking{..}=self.loc {
                self.loc=Loc::Tracking{map_from_odom:self.graph.nodes[node].compose(scan.odom.inverse())};
            }
            if !self.graph.edges.iter().any(|e|e.kind==EdgeKind::Loop && e.from==reference && e.to==node) {
                status["outcome"]=serde_json::json!("graph_rejected_visual_depth_constraint");
                self.visual_pending=None;self.visual_status=status;return true;
            }
            self.events.push(Event::LoopClosed{from:reference,to:node,correction:predicted.between(self.graph.nodes[node])});
            status["applied_correction"]=serde_json::json!(predicted.between(self.graph.nodes[node]));
        }
        self.note_pinned(&m.info,scan.t_end_ns);
        self.visual_pending=None;
        status["accepted"]=serde_json::json!(true);
        status["outcome"]=serde_json::json!("rgb_candidate_depth_confirmed");
        self.visual_status=status;
        true
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::input::{StateSample,Activity};
    use kinematics::{Pose,Quat};
    fn scan(corner:bool,start:u64,end:u64)->Keyframe {
        let mut occ:Vec<_>=(-32..32).map(|y|[40,y]).collect();
        if corner {occ.extend((0..40).map(|x|[x,32]));}
        Keyframe{id:0,odom:Pose2::IDENTITY,t_start_ns:start,t_end_ns:end,res_m:0.025,
            occ,free:vec![],n_frames:30,span_rad:1.5}
    }
    fn setup(corner:bool,frozen:bool)->Mapper {
        let mut m=Mapper::new(MapperConfig::default());
        m.add_node(scan(corner,0,1_000_000_000),Pose2::IDENTITY,0,true);
        m.localization_only=frozen;
        m.loc=Loc::Tracking{map_from_odom:Pose2::new(0.18,0.04,0.02)};
        m.history.push(StateSample{t_ns:20_000_000_000,trunk_pos:[0.,0.,0.2],
            odom_yaw:0.,trunk_quat:Quat::IDENTITY,tof_in_trunk:Pose::IDENTITY,activity:Activity::default()});
        m
    }
    fn hint(t:u64)->VisualHint {VisualHint{reference_node:0,reference_end_ns:1_000_000_000,relative:Pose2::IDENTITY,t_ns:t,
        image_id:format!("image-{t}"),inliers:40,inlier_ratio:0.9,coverage:0.5,reprojection_px:0.5}}
    #[test]
    fn stale_duplicate_and_weak_visual_evidence_cannot_change_pose() {
        let mut m=setup(true,true);let before=m.pose();
        assert!(m.offer_visual(hint(20_000_000_000),23_000_000_000).is_err());
        let mut weak=hint(20_000_000_000);weak.inliers=3;
        assert!(m.offer_visual(weak,20_000_000_000).is_err());
        m.offer_visual(hint(20_000_000_000),20_000_000_000).unwrap();
        assert!(m.offer_visual(hint(20_000_000_000),20_000_000_000).is_err());
        assert_eq!(m.pose(),before);
    }
    #[test]
    fn visually_similar_single_wall_does_not_invent_along_wall_position() {
        let mut m=setup(false,true);let before=m.pose();
        for t in [20_000_000_000,22_000_000_000] {
            m.offer_visual(hint(t),t).unwrap();
            assert!(!m.try_visual(&scan(false,t-1_000_000_000,t)));
        }
        assert_eq!(m.pose(),before);
    }
    #[test]
    fn independent_corner_windows_correct_pose_without_changing_fixed_map() {
        let mut m=setup(true,true);let base=m.session();let before=m.pose().unwrap();
        m.offer_visual(hint(20_000_000_000),20_000_000_000).unwrap();
        assert!(!m.try_visual(&scan(true,19_000_000_000,20_000_000_000)),"first window cannot correct");
        m.offer_visual(hint(22_000_000_000),22_000_000_000).unwrap();
        assert!(m.try_visual(&scan(true,21_000_000_000,22_000_000_000)),"{:?}",m.visual_status);
        assert!(m.pose().unwrap().dist(Pose2::IDENTITY)<before.dist(Pose2::IDENTITY));
        assert!(m.pose().unwrap().dist(before)<=0.10000001);
        assert_eq!(m.session().graph,base.graph);assert_eq!(m.session().keyframes,base.keyframes);
    }
    #[test]
    fn mapping_corner_confirmation_adds_a_loop_constraint() {
        let mut m=setup(true,false);
        m.offer_visual(hint(20_000_000_000),20_000_000_000).unwrap();
        m.try_visual(&scan(true,19_000_000_000,20_000_000_000));
        m.offer_visual(hint(22_000_000_000),22_000_000_000).unwrap();
        assert!(m.try_visual(&scan(true,21_000_000_000,22_000_000_000)),"{:?}",m.visual_status);
        assert!(m.graph.edges.iter().any(|e|e.kind==EdgeKind::Loop));
    }
}
