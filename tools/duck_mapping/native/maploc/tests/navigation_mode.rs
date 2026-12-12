use maploc::mapper::{Event, Mapper, MapperConfig};
use maploc::se2::Pose2;
use maploc::sim::{Drift, Out, Robot, Step, World};

fn feed(m: &mut Mapper, r: &mut Robot, steps: &[Step]) -> usize {
    let mut matches = 0;
    r.run(steps, &mut |o| {
        match o { Out::State(s) => m.on_state(s), Out::Depth(d) => m.on_depth(d) }
        for e in m.take_events() {
            if let Event::Covered { matched: Some(s), .. } = e {
                if s.accepted { matches += 1; }
            }
        }
    });
    matches
}

fn stop() -> Step { Step::Stop { secs: 4.0, sweep: true } }

#[test]
fn navigation_matches_and_moves_without_changing_base_then_mapping_resumes() {
    let mut m = Mapper::new(MapperConfig::default());
    let mut r = Robot::new(World::room(3.0, 2.5).with_table(2.2,1.7,2.8,2.3),
        Pose2::new(1.0,1.0,0.0), Drift::NONE);
    feed(&mut m,&mut r,&[stop(),Step::Walk{to:[1.6,1.0]},stop(),
        Step::Walk{to:[1.8,1.4]},stop(),Step::Walk{to:[1.0,1.0]},stop()]);
    m.finish_stop();
    assert!(m.counts().0 >= 3);
    m.set_localization_only(true);
    let base = m.session();
    let grid = m.grid(0.05).unwrap();
    let start = m.pose().unwrap();
    let accepted = feed(&mut m,&mut r,&[Step::Walk{to:[1.6,1.0]},stop(),
        Step::Walk{to:[1.8,1.4]},stop(),Step::Walk{to:[1.4,1.4]},stop()]);
    m.finish_stop();
    assert!(accepted > 0, "must actually match the frozen map");
    assert!(m.pose().unwrap().dist(start) > 0.3);
    let after = m.session();
    assert_eq!(after.graph,base.graph);
    assert_eq!(after.keyframes,base.keyframes);
    assert_eq!(after.island,base.island);
    assert_eq!(m.grid(0.05).unwrap().cells,grid.cells);
    let pose=m.pose().unwrap();
    m.set_known_pose(pose,r.t_ns).unwrap();
    assert_eq!(m.session().graph,base.graph,"manual origin must not add a map node");
    feed(&mut m,&mut r,&[Step::Carry{to:Pose2::new(1.2,1.1,0.3)},stop()]);
    m.finish_stop();
    assert_eq!(m.session().graph,base.graph,"lost search must not mutate map");
    assert_eq!(m.session().keyframes,base.keyframes);
    m.set_known_pose(pose,r.t_ns).unwrap();
    m.set_localization_only(false);
    feed(&mut m,&mut r,&[Step::Walk{to:[1.6,1.2]},stop()]);
    m.finish_stop();
    assert!(m.session().keyframes.len()>base.keyframes.len());
}

#[test]
fn frozen_empty_map_cannot_silently_start_mapping() {
    let mut m=Mapper::new(MapperConfig::default());
    m.set_localization_only(true);
    let mut r=Robot::new(World::room(3.0,2.5),Pose2::new(1.0,1.0,0.0),Drift::NONE);
    feed(&mut m,&mut r,&[stop(),Step::Walk{to:[1.5,1.0]},stop()]);
    m.finish_stop();
    assert_eq!(m.counts().0,0);
}

#[test]
fn continuous_tracking_matches_during_steering_and_returns_without_editing_map() {
    continuous_loop(false);
}

#[test]
fn robust_partial_tracking_reduces_path_error_and_bounds_corrections() {
    continuous_loop(true);
}

fn continuous_loop(robust:bool) {
    let cfg=MapperConfig { continuous_localization:true, robust_partial_matches:robust, ..Default::default() };
    let mut m=Mapper::new(cfg);
    let mut r=Robot::new(World::room(3.0,2.5).with_table(2.2,1.7,2.8,2.3),
        Pose2::new(1.0,1.0,0.0),Drift::NONE);
    let points=[[1.6,1.0],[1.8,1.4],[1.0,1.4],[1.0,1.0]];
    feed(&mut m,&mut r,&[stop()]);
    for to in points {feed(&mut m,&mut r,&[Step::Walk{to},stop()]);}
    m.finish_stop();
    m.set_localization_only(true);
    let base=m.session();
    r.drift=Drift {scale:0.12,slip_per_m:0.10,yaw_bias:0.0003,yaw_scale:0.02};
    let mut moving_matches=0;
    let mut commanded=false;
    let mut path=Vec::new();
    // No stationary stops or artificial pose reset in this lap.
    let steps:Vec<_>=points.into_iter().map(|to|Step::Walk{to}).collect();
    r.run(&steps,&mut |o| {
        match o {Out::State(s)=>{commanded=s.activity.commanded;m.on_state(s);
            if let Some(p)=m.pose(){path.push((s.t_ns,p,s.odom_pose()));}
        },Out::Depth(d)=>m.on_depth(d)}
        for e in m.take_events() {
            if matches!(e,Event::Covered{matched:Some(ref s),..} if s.accepted) && commanded {moving_matches+=1;}
            if robust && let Event::Covered{matched:Some(s),..}=e && let Some(p)=s.applied_correction {
                assert!(p.x.hypot(p.y)<=0.100001);
                assert!(p.yaw.abs()<=3f64.to_radians()+1e-8);
            }
        }
    });
    feed(&mut m,&mut r,&[Step::Turn{yaw:0.},Step::Stop{secs:3.,sweep:true}]);
    let map_error=m.pose().expect("tracking after lap").dist(r.truth);
    let odom_error=r.odom.dist(r.truth);
    eprintln!("moving matches={moving_matches}, map_error={map_error:.4}, odom_error={odom_error:.4}");
    assert!(moving_matches>0,"must use depth while commanded, not just odometry");
    if !robust {assert!(map_error<odom_error,"must improve the actual pose, not only report matching");}
    let errors:Vec<_>=path.iter().filter_map(|(t,p,o)|r.truth_at(*t).map(|truth|(p.dist(truth).powi(2),o.dist(truth).powi(2)))).collect();
    let mse=errors.iter().fold((0.,0.),|a,b|(a.0+b.0,a.1+b.1));
    eprintln!("robust={robust} path RMSE map={:.4}, odom={:.4}",(mse.0/errors.len() as f64).sqrt(),(mse.1/errors.len() as f64).sqrt());
    assert!(mse.0<mse.1,"map feedback must reduce trajectory error");
    assert!(map_error<0.20);
    assert_eq!(m.session().graph,base.graph);
    assert_eq!(m.session().keyframes,base.keyframes);
}

#[test]
fn continuous_stationary_tracking_attempts_before_long_stop_closes() {
    let mut m=Mapper::new(MapperConfig{continuous_localization:true,..Default::default()});
    let mut r=Robot::new(World::room(3.,2.5),Pose2::new(1.,1.,0.),Drift::NONE);
    feed(&mut m,&mut r,&[stop(),Step::Walk{to:[1.6,1.]},stop()]);m.finish_stop();
    m.set_localization_only(true);
    let matches=feed(&mut m,&mut r,&[Step::Stop{secs:3.2,sweep:true}]);
    assert!(matches>0,"match without requiring the user to move again or wait 150 frames");
}

#[test]
fn continuous_tracking_does_not_invent_a_return_pose_from_ambiguous_walls() {
    let mut m=Mapper::new(MapperConfig{continuous_localization:true,..Default::default()});
    let mut r=Robot::new(World::room(3.,2.5).with_table(2.2,1.7,2.8,2.3),
        Pose2::new(1.,1.,0.),Drift::NONE);
    feed(&mut m,&mut r,&[stop(),Step::Walk{to:[1.6,1.]},stop(),
        Step::Walk{to:[1.8,1.4]},stop(),Step::Walk{to:[1.,1.]},stop()]);
    m.finish_stop();m.set_localization_only(true);
    let base=m.session();
    let mut relocalized=false;
    r.run(&[Step::Carry{to:Pose2::new(1.,1.,0.)},Step::Stop{secs:12.,sweep:true}],&mut |o|{
        match o {Out::State(s)=>m.on_state(s),Out::Depth(d)=>m.on_depth(d)}
        for e in m.take_events(){
            if matches!(e,Event::Relocalized{..}) {relocalized=true;}
        }
    });
    assert!(!relocalized,"a repetitive wall must not manufacture a unique position");
    assert!(m.pose().is_none());
    assert_eq!(m.session().graph,base.graph);
    assert_eq!(m.session().keyframes,base.keyframes);
}
