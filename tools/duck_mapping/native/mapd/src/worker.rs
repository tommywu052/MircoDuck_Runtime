//! The thread that owns the mapper.
//!
//! Everything the mapper does is CPU and none of it is cancellation-safe: a stop is placed in a
//! few milliseconds, but a relocalization search over a whole house is a second or two on an A55.
//! So it gets a plain thread, fed through a bounded channel, and publishes what the sockets serve
//! into a [`Shared`] snapshot that is only ever locked for a copy. A search in progress delays the
//! map; it never delays an answer to `map.status`.

use std::path::PathBuf;
use std::sync::mpsc::{Receiver, RecvTimeoutError, SyncSender};
use std::sync::{Arc, Mutex};
use std::time::{Duration, Instant};

use duck_ipc_proto as proto;
use maploc::grid::Cell;
use maploc::input::{DepthFrame, StateSample};
use maploc::mapper::{Event, LostCause, Mapper, MapperConfig};
use maploc::se2::Pose2;

use crate::store;

/// What the worker is sent.
pub enum Input {
    State(Box<StateSample>),
    Depth(DepthFrame),
    /// Render the grid at this resolution.
    Grid(f64, SyncSender<Option<proto::MapGridResult>>),
    SetMode(String, SyncSender<Result<String, String>>),
    SetPose(Pose2, SyncSender<Result<proto::MapPose, String>>),
    VisualNodes(SyncSender<serde_json::Value>),
    VisualHint(String, maploc::mapper::VisualHint, SyncSender<Result<(), String>>),
    MetricBegin(String,u64,SyncSender<Result<serde_json::Value,String>>),
    MetricPose(String,maploc::mapper::MetricObservation,SyncSender<Result<serde_json::Value,String>>),
    /// Forget the map; answered with how many stops were forgotten.
    Wipe(SyncSender<u32>),
    /// Save and stop.
    Shutdown(SyncSender<()>),
}

/// What the sockets read.
#[derive(Debug, Default, Clone)]
pub struct Shared {
    pub tracking: serde_json::Value,
    pub mode: String,
    pub integration: Option<crate::stationary::Diagnostics>,
    pub status: proto::MapStatusResult,
    /// Why each input is not flowing, when it is not.
    pub robot_down: Option<String>,
    pub tof_down: Option<String>,
}

impl Shared {
    /// The status, with the inputs' health folded into `unavailable`.
    pub fn status(&self) -> proto::MapStatusResult {
        let mut s = self.status.clone();
        if s.unavailable.is_none() {
            s.unavailable = match (&self.robot_down, &self.tof_down) {
                (Some(r), Some(t)) => Some(format!("{r}; {t}")),
                (Some(r), None) => Some(r.clone()),
                (None, Some(t)) => Some(t.clone()),
                (None, None) => None,
            };
        }
        s
    }
}

pub struct Worker {
    mapper: Mapper,
    cfg: MapperConfig,
    path: PathBuf,
    autosave: Duration,
    shared: Arc<Mutex<Shared>>,
    dirty: bool,
    last_save: Instant,
    saved_pose: Option<Pose2>,
    loops: u32,
    relocalizations: u32,
}

/// The map moves on its own as the robot walks; a saved pose further than this from the current
/// one makes the file stale enough to rewrite, so the boot hint after a power cut is close.
const POSE_STALE_M: f64 = 0.3;

pub fn lost_name(c: LostCause) -> &'static str {
    match c {
        LostCause::Boot => "boot",
        LostCause::Carried => "carried",
        LostCause::Bumped => "bumped",
        LostCause::Sat => "sat",
        LostCause::Fell => "fell",
        LostCause::Contradiction => "contradiction",
    }
}

fn to_pose(p: Pose2) -> proto::MapPose {
    proto::MapPose {
        x: p.x,
        y: p.y,
        yaw: p.yaw,
    }
}

impl Worker {
    pub fn new(
        cfg: MapperConfig,
        path: PathBuf,
        autosave: Duration,
        shared: Arc<Mutex<Shared>>,
    ) -> Self {
        let persisted: serde_json::Value = std::fs::read(path.with_extension("mode.json"))
            .ok().and_then(|b|serde_json::from_slice(&b).ok()).unwrap_or_default();
        let navigation = persisted.get("mode").and_then(|m|m.as_str()) == Some("navigation");
        let mut mapper = match store::load(&path) {
            store::Loaded::Map(mut s) => {
                if navigation {
                    if let Some(p) = persisted.get("last_pose").and_then(|v|serde_json::from_value(v.clone()).ok()) { s.last_pose = Some(p); }
                }
                tracing::info!(path = %path.display(), keyframes = s.keyframes.len(), "resuming the saved map; lost until a stop recognises it");
                Mapper::resume(cfg.clone(), *s)
            }
            store::Loaded::Nothing => {
                tracing::info!(path = %path.display(), "no saved map; starting a new one at the first stop");
                Mapper::new(cfg.clone())
            }
            store::Loaded::SetAside { reason, moved_to } => {
                tracing::error!(%reason, kept = %moved_to.display(), "the saved map could not be used; it is kept aside and a new map starts");
                Mapper::new(cfg.clone())
            }
        };
        mapper.set_localization_only(navigation);
        let mut w = Self {
            mapper,
            cfg,
            path,
            autosave,
            shared,
            dirty: false,
            last_save: Instant::now(),
            saved_pose: None,
            loops: 0,
            relocalizations: 0,
        };
        w.publish();
        w
    }

    pub fn run(mut self, rx: Receiver<Input>) {
        loop {
            match rx.recv_timeout(Duration::from_secs(1)) {
                Ok(Input::State(s)) => {
                    let t_ns = s.t_ns;
                    let t0 = Instant::now();
                    self.mapper.on_state(*s);
                    self.after_input(t_ns, t0.elapsed());
                }
                Ok(Input::Depth(f)) => {
                    let t_ns = f.t_ns;
                    let t0 = Instant::now();
                    self.mapper.on_depth(f);
                    self.after_input(t_ns, t0.elapsed());
                }
                Ok(Input::Grid(res, reply)) => {
                    let _ = reply.send(self.grid(res));
                }
                Ok(Input::SetMode(mode, reply)) => {
                    let result = self.set_mode(&mode);
                    let _ = reply.send(result.map(|()| mode));
                }
                Ok(Input::VisualNodes(reply)) => {
                    let mut nodes=self.mapper.visual_nodes();
                    nodes["map_id"]=serde_json::json!(self.path);
                    let _=reply.send(nodes);
                }
                Ok(Input::VisualHint(path,hint,reply)) => {
                    let result=if PathBuf::from(path)!=self.path {Err("RGB reference belongs to another map".into())}
                        else {self.mapper.offer_visual(hint,proto::clock::monotonic_ns())};
                    let _=reply.send(result);
                }
                Ok(Input::MetricBegin(path,t_ns,reply)) => {
                    let result=if PathBuf::from(path)!=self.path {Err("metric belongs to another map".into())}
                        else {self.mapper.begin_metric(t_ns,proto::clock::monotonic_ns())};
                    let _=reply.send(result);
                }
                Ok(Input::MetricPose(path,observation,reply)) => {
                    let result=if PathBuf::from(path)!=self.path {Err("metric belongs to another map".into())}
                        else {self.mapper.offer_metric(observation,proto::clock::monotonic_ns())};
                    if result.as_ref().is_ok_and(|v|v["applied"]==true) {self.dirty=true;self.publish();}
                    let _=reply.send(result);
                }
                Ok(Input::SetPose(pose, reply)) => {
                    let result = self.mapper.set_known_pose(pose, proto::clock::monotonic_ns());
                    if result.is_ok() {
                        self.dirty = true;
                        self.save("operator supplied position after carry");
                        self.publish();
                        tracing::info!(x=pose.x, y=pose.y, yaw=pose.yaw, "manual pose anchor; heading supplied, not scan validated");
                    }
                    let _ = reply.send(result.map(|()| to_pose(pose)));
                }
                Ok(Input::Wipe(reply)) => {
                    if self.mapper.localization_only() { let _ = reply.send(0); continue; }
                    let (n, _) = self.mapper.counts();
                    self.mapper = Mapper::new(self.cfg.clone());
                    if let Err(e) = store::remove(&self.path) {
                        tracing::error!(error = %e, path = %self.path.display(), "could not delete the map file");
                    }
                    self.dirty = false;
                    self.saved_pose = None;
                    tracing::warn!(
                        keyframes = n,
                        "map wiped; a new one starts at the next stop"
                    );
                    self.publish();
                    let _ = reply.send(n as u32);
                }
                Ok(Input::Shutdown(reply)) => {
                    self.save("shutdown");
                    let _ = reply.send(());
                    return;
                }
                Err(RecvTimeoutError::Timeout) => {}
                Err(RecvTimeoutError::Disconnected) => {
                    self.save("inputs closed");
                    return;
                }
            }
            if self.dirty && self.last_save.elapsed() >= self.autosave {
                self.save("autosave");
            }
        }
    }

    fn after_input(&mut self, t_ns: u64, took: Duration) {
        let events = self.mapper.take_events();
        let changed = !events.is_empty();
        // What a stop costs, and how big the map has grown: the number to watch if the map ever
        // makes the robot slow to know where it is.
        if events
            .iter()
            .any(|e| matches!(e, Event::Keyframe { .. } | Event::Covered { .. }))
        {
            let (in_map, islands) = self.mapper.counts();
            tracing::info!(
                ms = format!("{:.1}", took.as_secs_f64() * 1e3),
                keyframes = in_map,
                island_keyframes = islands,
                "stop processed"
            );
        }
        for e in events {
            log_event(&e);
            if let Ok(mut s) = self.shared.lock() {
                match &e {
                    Event::Covered { matched:Some(m), .. } => {
                        let last = s.tracking.get("last_match_ns").cloned().unwrap_or(serde_json::Value::Null);
                        let count = s.tracking.get("accepted_count").and_then(|v|v.as_u64()).unwrap_or(0);
                        s.tracking = serde_json::json!({"last_attempt_ns":t_ns,
                            "last_match_ns":if m.accepted {serde_json::json!(t_ns)} else {last},
                            "accepted_count":count+u64::from(m.accepted),"accepted":m.accepted,
                            "rank":m.rank,"hit_frac":m.hit_frac,"known_frac":m.known_frac,
                            "conflict_frac":m.conflict_frac,"points":m.n_points,
                            "raw_match_correction":[m.correction.x,m.correction.y,m.correction.yaw],
                            "applied_correction":m.applied_correction.map(|p|[p.x,p.y,p.yaw]),
                            "sigma":m.sigma,
                            "outcome":if m.accepted {"matched"} else {"unconfirmed"}});
                    },
                    Event::Searched {outcome,..} => {
                        if s.tracking.is_null() {s.tracking=serde_json::json!({});}
                        s.tracking["last_attempt_ns"]=serde_json::json!(t_ns);
                        s.tracking["accepted"]=serde_json::json!(false);
                        s.tracking["outcome"]=serde_json::json!(outcome);
                    },
                    Event::Covered {matched:None,..} | Event::Discarded {..} => {
                        if s.tracking.is_null() {s.tracking=serde_json::json!({});}
                        s.tracking["last_attempt_ns"]=serde_json::json!(t_ns);
                        s.tracking["accepted"]=serde_json::json!(false);
                        s.tracking["outcome"]=serde_json::json!("insufficient_geometry");
                    },
                    Event::Relocalized {..} => {
                        if s.tracking.is_null() {s.tracking=serde_json::json!({});}
                        s.tracking["last_match_ns"]=serde_json::json!(t_ns);
                        s.tracking["accepted"]=serde_json::json!(true);
                        s.tracking["rank"]=serde_json::json!(3);
                        s.tracking["outcome"]=serde_json::json!("relocalized");
                    },
                    Event::Lost {..} => {
                        if s.tracking.is_null() {s.tracking=serde_json::json!({});}
                        s.tracking["accepted"]=serde_json::json!(false);
                        s.tracking["outcome"]=serde_json::json!("lost");
                    },
                    _ => {}
                }
            }
            match e {
                Event::LoopClosed { .. } => self.loops += 1,
                Event::Relocalized { .. } => self.relocalizations += 1,
                _ => {}
            }
            self.dirty = true;
        }
        if let (Some(p), Some(s)) = (self.mapper.pose(), self.saved_pose) {
            if p.dist(s) > POSE_STALE_M {
                self.dirty = true;
            }
        } else if self.mapper.pose().is_some() && self.saved_pose.is_none() {
            self.dirty = true;
        }
        self.publish_state(t_ns, changed);
    }

    fn publish_state(&mut self, t_ns: u64, full: bool) {
        if full {
            self.publish();
        }
        let state = self.state(t_ns);
        if let Ok(mut s) = self.shared.lock() {
            if s.tracking.is_null() {s.tracking=serde_json::json!({});}
            s.tracking["continuous"]=serde_json::json!(self.cfg.continuous_localization && self.mapper.localization_only());
            s.tracking["robust_partial_matches"]=serde_json::json!(self.cfg.robust_partial_matches);
            s.tracking["visual"]=self.mapper.visual_status();
            s.status.state = state;
        }
    }

    fn state(&self, t_ns: u64) -> proto::MapState {
        let (in_map, _) = self.mapper.counts();
        proto::MapState {
            t_ns,
            pose: self.mapper.pose().map(to_pose),
            lost: self.mapper.lost().map(|c| lost_name(c).to_owned()),
            collecting: self.mapper.collecting(),
            keyframes: in_map as u32,
        }
    }

    fn publish(&mut self) {
        let (_, islands) = self.mapper.counts();
        let t = self.shared.lock().map(|s| s.status.state.t_ns).unwrap_or(0);
        let state = self.state(t);
        let path = self.path.display().to_string();
        if let Ok(mut s) = self.shared.lock() {
            s.mode = if self.mapper.localization_only() { "navigation" } else { "mapping" }.into();
            s.status.state = state;
            s.status.loops = self.loops;
            s.status.relocalizations = self.relocalizations;
            s.status.island_keyframes = islands as u32;
            s.status.path = path;
        }
    }

    fn save(&mut self, why: &str) {
        if !self.dirty {
            return;
        }
        let t0 = Instant::now();
        if self.mapper.localization_only() {
            match self.persist_mode("navigation") {
                Ok(()) => { self.dirty=false; self.last_save=Instant::now(); self.saved_pose=self.mapper.pose(); },
                Err(e) => { tracing::error!(%e,"could not save navigation pose hint"); self.last_save=Instant::now(); }
            }
            return;
        }
        let session = self.mapper.session();
        match store::save(&self.path, &session) {
            Ok(()) => {
                if let Err(e) = crate::share_with_robot_group(&self.path) {
                    tracing::debug!(error = %e, "the map file stays private to mapd");
                }
                self.dirty = false;
                self.last_save = Instant::now();
                self.saved_pose = self.mapper.pose();
                let secs = std::time::SystemTime::now()
                    .duration_since(std::time::UNIX_EPOCH)
                    .map_or(0, |d| d.as_secs());
                if let Ok(mut s) = self.shared.lock() {
                    s.status.saved_at = Some(secs);
                }
                tracing::info!(
                    why,
                    keyframes = session.keyframes.len(),
                    ms = format!("{:.0}", t0.elapsed().as_secs_f64() * 1e3),
                    path = %self.path.display(),
                    "map saved"
                );
            }
            Err(e) => {
                // Keep it dirty: the next autosave tries again.
                self.last_save = Instant::now();
                tracing::error!(error = %e, path = %self.path.display(), "could not save the map");
            }
        }
    }

    fn persist_mode(&self, mode: &str) -> Result<(), String> {
        use std::io::Write;
        let path = self.path.with_extension("mode.json");
        let temp = path.with_extension("json.tmp");
        let bytes = serde_json::to_vec(&serde_json::json!({"mode":mode,"last_pose":self.mapper.pose()})).map_err(|e|e.to_string())?;
        let mut f = std::fs::File::create(&temp).map_err(|e|e.to_string())?;
        f.write_all(&bytes).and_then(|()|f.sync_all()).map_err(|e|e.to_string())?;
        std::fs::rename(&temp,&path).map_err(|e|e.to_string())?;
        std::fs::File::open(path.parent().unwrap()).and_then(|d|d.sync_all()).map_err(|e|e.to_string())
    }

    fn set_mode(&mut self, mode: &str) -> Result<(), String> {
        if mode != "navigation" && mode != "mapping" { return Err("mode must be mapping or navigation".into()); }
        if mode == "navigation" && self.mapper.counts().0 == 0 { return Err("map is empty; map first".into()); }
        if !self.mapper.localization_only() {
            self.mapper.finish_stop();
            self.dirty=true;
            self.save("freeze map for navigation");
            if self.dirty { return Err("could not save map; mode unchanged".into()); }
        }
        self.persist_mode(mode)?;
        self.mapper.set_localization_only(mode == "navigation");
        self.dirty=mode == "mapping";
        self.save("mode switch");
        self.publish();
        tracing::info!(mode,"map mode changed and persisted");
        Ok(())
    }

    fn grid(&self, res: f64) -> Option<proto::MapGridResult> {
        let g = self.mapper.grid(res)?;
        let cells = g
            .cells
            .iter()
            .map(|c| match c {
                Cell::Unknown => '?',
                Cell::Free => '.',
                Cell::Occupied => '#',
            })
            .collect();
        Some(proto::MapGridResult {
            res_m: g.res,
            origin: g.origin,
            width: g.w as u32,
            height: g.h as u32,
            cells,
            keyframes: self
                .mapper
                .map_keyframes()
                .map(|(p, _)| to_pose(p))
                .collect(),
            pose: self.mapper.pose().map(to_pose),
        })
    }
}

fn log_event(e: &Event) {
    match e {
        Event::Keyframe {
            id,
            frames,
            occ,
            free,
            matched,
        } => match matched {
            Some(m) => tracing::info!(
                id,
                frames,
                occ,
                free,
                accepted = m.accepted,
                rank = m.rank,
                dx = format!("{:.3}", m.correction.x),
                dy = format!("{:.3}", m.correction.y),
                dyaw_deg = format!("{:.1}", m.correction.yaw.to_degrees()),
                hit = format!("{:.2}", m.hit_frac),
                "stop placed"
            ),
            None => tracing::info!(
                id,
                frames,
                occ,
                free,
                "stop placed, nothing to match against"
            ),
        },
        Event::Discarded { frames } => tracing::debug!(frames, "stop too short to keep"),
        Event::Covered {
            by,
            frames,
            matched: Some(m),
        } if m.accepted => tracing::info!(
            by,
            frames,
            dx = format!("{:.3}", m.correction.x),
            dy = format!("{:.3}", m.correction.y),
            dyaw_deg = format!("{:.1}", m.correction.yaw.to_degrees()),
            hit = format!("{:.2}", m.hit_frac),
            "stop covered by keyframes already in the map: pose kept, scan not"
        ),
        Event::Covered { by, frames, .. } => tracing::info!(
            by,
            frames,
            "stop covered by keyframes already in the map, match not believed: dropped"
        ),
        Event::MapRestarted { dropped, kept } => tracing::warn!(
            dropped,
            kept,
            "map restarted: too little of it to search for, or the robot is somewhere it does not know"
        ),
        Event::LoopClosed {
            from,
            to,
            correction,
        } => tracing::info!(
            from,
            to,
            dx = format!("{:.3}", correction.x),
            dy = format!("{:.3}", correction.y),
            "loop closed"
        ),
        Event::Lost { cause } => tracing::warn!(cause = lost_name(*cause), "lost"),
        Event::Bumped { xy_tol, yaw_tol } => tracing::info!(
            xy_tol,
            yaw_tol_deg = yaw_tol.to_degrees(),
            "bumped: still tracking, the next stop is matched wider"
        ),
        Event::Relocalized {
            node,
            pose,
            after_keyframes,
        } => tracing::warn!(
            node,
            after_keyframes,
            x = format!("{:.2}", pose.x),
            y = format!("{:.2}", pose.y),
            yaw_deg = format!("{:.0}", pose.yaw.to_degrees()),
            "relocalized"
        ),
        Event::Searched {
            node,
            scope,
            half_xy,
            half_yaw,
            found,
            outcome,
        } => tracing::info!(
            node,
            scope,
            window = format!("±{:.2} m ±{:.0}°", half_xy, half_yaw.to_degrees()),
            found = found
                .map(|p| format!("{:.2} {:.2} {:.0}°", p.x, p.y, p.yaw.to_degrees()))
                .unwrap_or_default(),
            "relocalization search: {outcome}"
        ),
        Event::EdgeRejected { kind, from, to } => {
            tracing::info!(?kind, from, to, "edge rejected by the optimized map")
        }
    }
}
