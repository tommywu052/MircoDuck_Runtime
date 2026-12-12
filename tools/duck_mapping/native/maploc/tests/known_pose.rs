use maploc::mapper::{Mapper, MapperConfig};
use maploc::se2::Pose2;
use maploc::sim::{Drift, Out, Robot, Step, World};

#[test]
fn manual_anchor_preserves_map_and_propagates_from_current_odometry() {
    let mut m = Mapper::new(MapperConfig::default());
    let mut robot = Robot::new(World::room(3.0,2.5), Pose2::new(1.0,1.0,0.0), Drift::NONE);
    let mut last = None;
    robot.run(&[Step::Stop{secs:4.0,sweep:true},Step::Walk{to:[1.3,1.0]},Step::Stop{secs:4.0,sweep:true}], &mut |o| match o {
        Out::State(s) => { last=Some(s); m.on_state(s); },
        Out::Depth(f) => m.on_depth(f),
    });
    let mut s = last.unwrap();
    let before=m.session();
    assert!(!before.keyframes.is_empty());
    let known=Pose2::new(0.44,0.25,-0.7);
    assert!(m.set_known_pose(known,s.t_ns+400_000_000).is_err());
    assert!(m.set_known_pose(Pose2::new(f64::NAN,0.0,0.0),s.t_ns).is_err());
    m.set_known_pose(known,s.t_ns).unwrap();
    let after=m.session();
    assert_eq!(&after.keyframes[..before.keyframes.len()],&before.keyframes);
    assert_eq!(&after.graph.nodes[..before.graph.nodes.len()],&before.graph.nodes);
    assert_eq!(after.graph.edges,before.graph.edges);
    assert!(after.keyframes.last().unwrap().occ.is_empty());
    assert!((m.pose().unwrap().x-known.x).abs()<1e-9);
    assert!((m.pose().unwrap().y-known.y).abs()<1e-9);
    let old=s.odom_pose();
    s.t_ns+=20_000_000;s.trunk_pos[0]+=0.03;s.odom_yaw+=0.02;
    m.on_state(s);
    let expected=known.compose(old.inverse()).compose(s.odom_pose());
    assert!(m.pose().unwrap().dist(expected)<1e-9);
    assert!((m.pose().unwrap().yaw-expected.yaw).abs()<1e-9);
    s.t_ns+=20_000_000;s.activity.commanded=true;m.on_state(s);
    assert!(m.set_known_pose(known,s.t_ns).is_err());
}
