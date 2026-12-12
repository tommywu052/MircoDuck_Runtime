#![allow(dead_code)]
mod compact;
mod legacy_detect;
mod tracker;
mod types;
use legacy_detect::Geometry;
use serde::Deserialize;
use serde_json::{Value, json};
use std::io::{self, BufRead, Read, Write};
use std::time::Instant;
use types::{LaserDetectParams, LaserParams, Turn};

#[derive(Deserialize)]
struct Input {
    head: [f64; 4],
    imu: [f64; 4],
    odom: [f64; 3],
    yaw: f64,
    #[serde(default)]
    reset_laser_target: bool,
}

fn geometry() -> Result<Geometry, Box<dyn std::error::Error>> {
    let path = std::env::var("DUCK_LASER_CALIBRATION")
        .unwrap_or_else(|_| "/var/lib/radxa-conversation/rgbd-calibration.json".into());
    let config: Value = serde_json::from_slice(&std::fs::read(path)?)?;
    let turn = match config
        .get("image_rotate_cw")
        .and_then(Value::as_u64)
        .unwrap_or(90)
    {
        0 => Turn::None,
        90 => Turn::Right,
        180 => Turn::Half,
        270 => Turn::Left,
        _ => return Err("invalid mount turn".into()),
    };
    let hfov = config
        .get("hfov_deg")
        .and_then(Value::as_f64)
        .unwrap_or(70.);
    if !hfov.is_finite() || !(30.0..=140.).contains(&hfov) {
        return Err("invalid HFOV".into());
    }
    let focal = 640. / (2. * (hfov.to_radians() / 2.).tan());
    let mut g = Geometry {
        fx: focal,
        fy: focal,
        cx: 319.5,
        cy: 179.5,
        distortion: vec![],
        turn,
    };
    if let Some(k) = config.get("camera_matrix") {
        let number = |r: usize, c: usize| -> Result<f64, Box<dyn std::error::Error>> {
            k.get(r)
                .and_then(|row| row.get(c))
                .and_then(Value::as_f64)
                .filter(|v| v.is_finite())
                .ok_or_else(|| "invalid camera matrix".into())
        };
        g.fx = number(0, 0)?;
        g.fy = number(1, 1)?;
        g.cx = number(0, 2)?;
        g.cy = number(1, 2)?;
        if g.fx <= 0. || g.fy <= 0. {
            return Err("invalid focal length".into());
        }
    }
    if let Some(d) = config.get("distortion").and_then(Value::as_array) {
        g.distortion = d
            .iter()
            .map(|v| {
                v.as_f64()
                    .filter(|x| x.is_finite())
                    .ok_or("invalid distortion")
            })
            .collect::<Result<Vec<_>, _>>()?;
    }
    Ok(g)
}

fn main() -> Result<(), Box<dyn std::error::Error>> {
    let args: Vec<_> = std::env::args().collect();
    if args.get(1).map(String::as_str) != Some("laser") {
        return Err("expected laser".into());
    }
    let g = geometry()?;
    let params = LaserParams::default();
    let stop = params.stop_m;
    let mut laser = tracker::Laser::new(params);
    let legacy_only = args.iter().any(|a| a == "--legacy-detector");
    let mut compact = compact::Compact::default();
    let mut input = io::BufReader::new(io::stdin().lock());
    let mut output = io::BufWriter::new(io::stdout().lock());
    let mut line = String::new();
    let mut frame = vec![0u8; 640 * 360 * 2];
    loop {
        line.clear();
        let mut header = (&mut input).take(8193);
        let read = header.read_line(&mut line)?;
        drop(header);
        if read == 0 {
            break;
        }
        if line.len() > 8192 {
            return Err("input header too large".into());
        }
        let p: Input = serde_json::from_str(&line)?;
        if !p
            .head
            .iter()
            .chain(p.imu.iter())
            .chain(p.odom.iter())
            .chain([p.yaw].iter())
            .all(|v| v.is_finite())
        {
            return Err("non-finite pose".into());
        }
        input.read_exact(&mut frame)?;
        let started = Instant::now();
        if p.reset_laser_target {
            compact.reset();
        }
        let legacy = legacy_detect::find(&frame, 640, 360, &LaserDetectParams::default());
        let (found, diagnostic) = if legacy_only || legacy.at.is_some() {
            compact.reset();
            let source = if legacy.at.is_some() {
                "legacy_bright"
            } else {
                "none"
            };
            (
                legacy,
                compact::Diagnostic {
                    source,
                    ..Default::default()
                },
            )
        } else {
            let (found, info) = compact.find(&frame, 640, 360, Instant::now());
            (found.unwrap_or(legacy), info)
        };
        let ms = started.elapsed().as_secs_f64() * 1e3;
        let dot = legacy_detect::dot(&found, &g, 640, 360, 15., ms);
        let seen = dot.seen;
        let px = dot.px;
        let now = Instant::now();
        if p.reset_laser_target {
            laser.reset_target();
        }
        laser.observe(dot, now);
        let pose = tracker::Pose {
            head: p.head,
            imu: p.imu,
            odom: p.odom,
            yaw: p.yaw,
        };
        let drive = laser.tick(&pose, 0., now).ok_or("inactive tracker")?;
        let xy = drive.state.target_m;
        writeln!(
            output,
            "{}",
            json!({"seen":seen,"px":px,"detect_ms":ms,"phase":"laser","detector":diagnostic,
            "head":drive.head,"twist":drive.twist,"kick":null,
            "target":{"xy_m":xy,"distance_m":xy.map(|v|v[0].hypot(v[1])),"age_ms":drive.state.age_ms,"stop_m":stop}})
        )?;
        output.flush()?;
    }
    Ok(())
}
