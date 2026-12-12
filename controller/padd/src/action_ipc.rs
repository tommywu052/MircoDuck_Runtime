//! Requests existing robot policies through the existing padd/voice arbitration socket.
//! The second socket is read-only telemetry; no policy, calibration or motor writes here.
use std::io::{BufRead, BufReader, Write};
use std::os::unix::net::UnixStream;
use std::path::Path;
use std::time::Duration;
use serde_json::{json, Value};
use crate::gestures::Action;

fn exchange(stream: &mut UnixStream, id: u64, method: &str, params: Value) -> std::io::Result<Value> {
    writeln!(stream,"{}",json!({"jsonrpc":"2.0","id":id,"method":method,"params":params}))?;
    let mut reader=BufReader::new(stream.try_clone()?);
    for _ in 0..16 {
        let mut line=String::new();
        if reader.read_line(&mut line)?==0 { return Err(std::io::Error::other("robot connection closed")); }
        let reply: Value=serde_json::from_str(&line)?;
        if reply["id"]!=id { continue; }
        if !reply["error"].is_null() { return Err(std::io::Error::other(reply["error"].to_string())); }
        return Ok(reply["result"].clone());
    }
    Err(std::io::Error::other("no matching reply; action not retried"))
}

fn snapshot(path: &Path) -> std::io::Result<(Value,Value)> {
    let mut socket=UnixStream::connect(path)?;
    socket.set_read_timeout(Some(Duration::from_millis(600)))?;
    socket.set_write_timeout(Some(Duration::from_millis(600)))?;
    let health=exchange(&mut socket,1,"robot.health",json!({}))?;
    writeln!(socket,"{}",json!({"jsonrpc":"2.0","id":2,"method":"robot.subscribe","params":{"hz":5}}))?;
    let mut reader=BufReader::new(socket);
    // Bound the total number of frames as well as individual read timeouts.
    for _ in 0..4 {
        let mut line=String::new();
        if reader.read_line(&mut line)?==0 { break; }
        let frame: Value=serde_json::from_str(&line)?;
        if frame["method"]=="robot.state" { return Ok((health,frame["params"].clone())); }
    }
    Err(std::io::Error::other("no fresh robot state; action discarded"))
}

fn plan(action:Action, health:&Value, state:&Value) -> Result<(&'static str,Value),String> {
    let policy=state["policy"].as_str().unwrap_or("");
    if (action==Action::March && policy=="march") || (action==Action::Flamingo && policy.starts_with("flamingo_")) {
        return Ok(("robot.stop",json!({})));
    }
    if health["healthy"]!=true || health["imu"]["ready"]!=true { return Err("controller or IMU not healthy".into()); }
    if state["safety"]["fallen"]!=false || state["safety"]["limp"]!=false { return Err("robot is fallen or limp".into()); }
    if !["stand","walk"].contains(&policy) { return Err("stand first; action discarded".into()); }
    if !matches!(action,Action::Soma|Action::Pick|Action::Roll) && policy!="stand" {
        return Err("this action requires a stable stand".into());
    }
    for key in ["requested","applied"] {
        let stationary=state["move"][key].as_array().is_some_and(|v| v.len()==3 && v.iter().all(|x|x.as_f64().is_some_and(|n|n.is_finite() && n.abs()<0.01)));
        if !stationary { return Err("release sticks and wait for zero speed".into()); }
    }
    if action==Action::Flamingo {
        let upright=state["safety"]["gravity"][2].as_f64().is_some_and(|z|z < -0.9781476);
        let still=state["imu"]["gyro"].as_array().is_some_and(|v| v.len()==3 && v.iter().all(|x|x.as_f64().is_some_and(f64::is_finite)) && v.iter().map(|x|x.as_f64().unwrap().powi(2)).sum::<f64>() < 0.64);
        if !upright || !still { return Err("stand upright and steady before flamingo".into()); }
    }
    Ok(("robot.do",json!({"skill":action.skill()})))
}

pub fn dispatch(stream:&mut UnixStream,next_id:&mut u64,state_socket:&Path,action:Action) -> std::io::Result<()> {
    let (health,state)=snapshot(state_socket)?;
    let (method,params)=plan(action,&health,&state).map_err(std::io::Error::other)?;
    // Do not refresh any nonzero twist while starting a discrete action.
    writeln!(stream,"{}",json!({"jsonrpc":"2.0","method":"robot.move","params":{"vx":0.,"vy":0.,"vyaw":0.}}))?;
    let id=*next_id;*next_id+=1;
    let result=exchange(stream,id,method,params)?;
    if result["accepted"]!=true {
        return Err(std::io::Error::other(result.to_string()));
    }
    Ok(())
}

#[cfg(test)]
mod tests {
    use super::*;
    fn fixture()->(Value,Value){(json!({"healthy":true,"imu":{"ready":true}}),json!({"policy":"stand","safety":{"fallen":false,"limp":false,"gravity":[0,0,-1]},"imu":{"gyro":[0,0,0]},"move":{"requested":[0,0,0],"applied":[0,0,0]}}))}
    #[test] fn all_actions_use_existing_policy_names(){let(h,s)=fixture();for a in [Action::March,Action::HopC1,Action::Soma,Action::Flamingo,Action::Headstand,Action::Tumble]{let(m,p)=plan(a,&h,&s).unwrap();assert_eq!(m,"robot.do");assert_eq!(p["skill"],a.skill());}}
    #[test] fn active_march_and_flamingo_toggle_stop(){let(h,mut s)=fixture();for (p,a) in [("march",Action::March),("flamingo_hold_left",Action::Flamingo)]{s["policy"]=json!(p);assert_eq!(plan(a,&h,&s).unwrap().0,"robot.stop");}}
    #[test] fn unsafe_state_is_rejected(){let(h,mut s)=fixture();s["move"]["applied"]=json!([0.2,0,0]);assert!(plan(Action::HopC1,&h,&s).is_err());s["move"]["applied"]=json!([0,0,0]);s["safety"]["fallen"]=json!(true);assert!(plan(Action::Headstand,&h,&s).is_err());assert!(plan(Action::Soma,&json!({}),&s).is_err());}
    #[test] fn flamingo_requires_upright_and_still(){let(h,mut s)=fixture();s["safety"]["gravity"][2]=json!(-0.5);assert!(plan(Action::Flamingo,&h,&s).is_err());let(h,mut s)=fixture();s["imu"]["gyro"]=json!([1,0,0]);assert!(plan(Action::Flamingo,&h,&s).is_err());}
    #[test] fn unsupported_state_never_becomes_motion(){let(h,s)=fixture();assert!(plan(Action::March,&h,&json!({})).is_err());assert!(plan(Action::Tumble,&json!({"healthy":false}),&s).is_err());}

    fn telemetry(h:Value,s:Value)->(std::path::PathBuf,std::thread::JoinHandle<()>) {
        use std::sync::atomic::{AtomicU64,Ordering};
        static SERIAL:AtomicU64=AtomicU64::new(0);
        let path=std::env::temp_dir().join(format!("duck-pad-test-{}-{}.sock",std::process::id(),SERIAL.fetch_add(1,Ordering::Relaxed)));
        let listener=std::os::unix::net::UnixListener::bind(&path).unwrap();
        let worker=std::thread::spawn(move||{
            let(mut socket,_)=listener.accept().unwrap();socket.set_read_timeout(Some(Duration::from_secs(2))).unwrap();
            let mut reader=BufReader::new(socket.try_clone().unwrap());
            let mut line=String::new();reader.read_line(&mut line).unwrap();
            assert_eq!(serde_json::from_str::<Value>(&line).unwrap()["method"],"robot.health");
            writeln!(socket,"{}",json!({"jsonrpc":"2.0","id":1,"result":h})).unwrap();
            line.clear();reader.read_line(&mut line).unwrap();
            assert_eq!(serde_json::from_str::<Value>(&line).unwrap()["method"],"robot.subscribe");
            writeln!(socket,"{}",json!({"jsonrpc":"2.0","id":2,"result":{}})).unwrap();
            writeln!(socket,"{}",json!({"jsonrpc":"2.0","method":"robot.state","params":s})).unwrap();
        });(path,worker)
    }
    fn transport(result:Value)->bool {
        let(h,s)=fixture();let(path,telemetry)=telemetry(h,s);
        let(mut client,mut server)=UnixStream::pair().unwrap();
        client.set_read_timeout(Some(Duration::from_secs(2))).unwrap();
        let worker=std::thread::spawn(move||{
            let mut reader=BufReader::new(server.try_clone().unwrap());
            let mut line=String::new();reader.read_line(&mut line).unwrap();
            let zero:Value=serde_json::from_str(&line).unwrap();
            assert_eq!(zero["method"],"robot.move");assert_eq!(zero["params"],json!({"vx":0.,"vy":0.,"vyaw":0.}));
            line.clear();reader.read_line(&mut line).unwrap();let action:Value=serde_json::from_str(&line).unwrap();
            assert_eq!(action["id"],7);assert_eq!(action["method"],"robot.do");assert_eq!(action["params"]["skill"],"replica_hop_c1");
            writeln!(server,"{}",json!({"jsonrpc":"2.0","id":7,"result":result})).unwrap();
            server.set_read_timeout(Some(Duration::from_millis(50))).unwrap();line.clear();
            assert!(reader.read_line(&mut line).is_err()); // no retries after acknowledgement/refusal
        });
        let mut id=7;let ok=dispatch(&mut client,&mut id,&path,Action::HopC1).is_ok();assert_eq!(id,8);
        worker.join().unwrap();telemetry.join().unwrap();std::fs::remove_file(path).unwrap();ok
    }
    #[test] fn ipc_zero_then_existing_skill_on_control_socket(){assert!(transport(json!({"accepted":true})));}
    #[test] fn ipc_refusal_and_malformed_ack_are_not_success(){assert!(!transport(json!({"accepted":false,"reason":"busy"})));assert!(!transport(json!({})));}
    #[test] fn unhealthy_telemetry_sends_no_control_command(){
        let(_,s)=fixture();let(path,worker)=telemetry(json!({"healthy":false}),s);
        let(mut client,server)=UnixStream::pair().unwrap();server.set_read_timeout(Some(Duration::from_millis(50))).unwrap();
        let mut id=1;assert!(dispatch(&mut client,&mut id,&path,Action::March).is_err());assert_eq!(id,1);
        assert!(BufReader::new(server).read_line(&mut String::new()).is_err());
        worker.join().unwrap();std::fs::remove_file(path).unwrap();
    }
}
