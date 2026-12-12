//! Finding a laser dot in the frames already on the tee, without touching the picture.
//!
//! The prototype runtime did this with a 2 ms manual shutter, which makes a dot the only bright
//! thing in a black frame — and makes the video useless. Here the stream keeps its own
//! auto-exposure and this module only *reads* frames the tee hands out on request, so watching the
//! camera and following a laser are not alternatives. The price is that a dot at normal exposure
//! is a saturated white core with a red rim, sitting in a lit room, so it is found as "bright, red
//! and not blue, and small" rather than "bright". Those four are `[laser]`'s thresholds, and every
//! answer carries the colour of the best candidate whether it passed or not, because that number is
//! the whole of tuning them.
//!
//! **Features, not frames** (`architecture.md` §2.4): what leaves this module is a *direction* — a
//! ray in the upright camera's cv2 frame, with the lens's intrinsics and the board's mount (a
//! quarter turn on the Zero 3W, none on the beta boards) already undone. `robotd` turns that into a place on the floor with the head FK and odometry it
//! already has, and needs to know nothing about pixels.
//!
//! **Cost.** A look is one frame copied out of the tee (the rendezvous in
//! [`crate::pipeline::Frames`] — read in place, never cloned again) and one scan of every other row
//! and column of it: about 230 k samples at 720p, a couple of milliseconds on the board. Paced at
//! `search_hz` until something is seen and `track_hz` while it is — so a tracker left on all day
//! costs a few looks a second.

use crate::types::Turn;
use crate::types::{LaserDetectParams, LaserDot};

/// Every other row and every other pixel. A dot at any distance worth walking to covers more than
/// a 2×2 block, and halving both axes is a quarter of the work.
const STEP: usize = 2;

/// How long after the last sighting the detector stays at its tracking rate. Long enough to ride
/// over a dot that blinks out for a frame or two, short enough that a laser put away stops costing.
pub const TRACK_HOLD: std::time::Duration = std::time::Duration::from_secs(1);

/// What turns a pixel of the frame the camera delivered into a direction.
#[derive(Debug, Clone, PartialEq)]
pub struct Geometry {
    pub fx: f64,
    pub fy: f64,
    pub cx: f64,
    pub cy: f64,
    /// OpenCV's `k1 k2 p1 p2 k3`, or empty.
    pub distortion: Vec<f64>,
    /// How far the picture has to turn to be upright — the same turn the duck detector and the
    /// JPEG streamer use. `None` when the pipeline already flipped it.
    pub turn: Turn,
}

impl Geometry {
    /// The ray `[x, y]` (of `[x, y, 1]`) for a pixel of the delivered frame, in the upright
    /// camera's cv2 axes: +x right, +y down.
    pub fn ray(&self, u: f64, v: f64) -> [f64; 2] {
        let (x, y) = self.undistort((u - self.cx) / self.fx, (v - self.cy) / self.fy);
        // The turn that makes the picture upright, applied to a direction. `uyvy::Turn` maps an
        // upright pixel back to the source one; this is the forward map — a quarter turn clockwise
        // sends source (x, y) to upright (-y, x) about the centre.
        match self.turn {
            Turn::None => [x, y],
            Turn::Right => [-y, x],
            Turn::Half => [-x, -y],
            Turn::Left => [y, -x],
        }
    }

    /// Where a pixel of the delivered frame lands in the upright picture, for a readout.
    pub fn upright_px(&self, u: f64, v: f64, width: usize, height: usize) -> [f64; 2] {
        let (w, h) = (width as f64 - 1.0, height as f64 - 1.0);
        match self.turn {
            Turn::None => [u, v],
            Turn::Right => [h - v, u],
            Turn::Half => [w - u, h - v],
            Turn::Left => [v, w - u],
        }
    }

    /// Normalised distorted coordinates back to undistorted ones, by fixed-point iteration —
    /// what OpenCV's `undistortPoints` does. A handful of rounds is plenty at this lens's
    /// distortion, and the answer feeds a tracker, not a map.
    fn undistort(&self, xd: f64, yd: f64) -> (f64, f64) {
        let d = &self.distortion;
        if d.len() < 4 {
            return (xd, yd);
        }
        let (k1, k2, p1, p2) = (d[0], d[1], d[2], d[3]);
        let k3 = d.get(4).copied().unwrap_or(0.0);
        let (mut x, mut y) = (xd, yd);
        for _ in 0..8 {
            let r2 = x * x + y * y;
            let radial = 1.0 + r2 * (k1 + r2 * (k2 + r2 * k3));
            let dx = 2.0 * p1 * x * y + p2 * (r2 + 2.0 * x * x);
            let dy = p1 * (r2 + 2.0 * y * y) + 2.0 * p2 * x * y;
            x = (xd - dx) / radial;
            y = (yd - dy) / radial;
        }
        (x, y)
    }
}

/// One scan's answer, in the delivered frame's pixels.
#[derive(Debug, Clone, PartialEq)]
pub struct Found {
    /// The dot's centre, when one passed.
    pub at: Option<[f64; 2]>,
    /// The brightest hit, passed or not — where a rejected candidate was.
    pub candidate: Option<[f64; 2]>,
    /// Sampled pixels in the dot (or in the rejected candidate).
    pub pixels: u32,
    /// The reddest bright sample in the frame, `[Y, U, V]`, passed or not.
    pub peak: Option<[u8; 3]>,
    pub rejected: Option<&'static str>,
}

/// One sample of a `UYVY` frame: the brighter of the macropixel's two lumas, and its shared chroma.
#[inline]
fn sample(row: &[u8], macro_px: usize) -> (u8, u8, u8) {
    let i = macro_px * 4;
    // U Y0 V Y1
    (row[i + 1].max(row[i + 3]), row[i], row[i + 2])
}

/// How red-and-bright a sample is, for picking the candidate: luma, plus red chroma counted
/// double, minus blue. Only ever compared, never thresholded.
#[inline]
fn score(y: u8, u: u8, v: u8) -> i32 {
    i32::from(y) + 2 * (i32::from(v) - 128) - (i32::from(u) - 128)
}

#[inline]
fn hit(y: u8, u: u8, v: u8, p: &LaserDetectParams) -> bool {
    y >= p.y_min && v >= p.v_min && u <= p.u_max
}

/// Find the dot in one `UYVY` frame, `width × height`, tightly packed.
///
/// Two passes. The first finds the highest-scoring sample that passes the thresholds, and the
/// reddest bright one for the report. The second counts and averages the passing samples within
/// `radius_px` of that best one — so a stray hit across the room neither moves the centre nor
/// inflates the count, which a frame-wide centroid would let it do.
pub fn find(data: &[u8], width: usize, height: usize, p: &LaserDetectParams) -> Found {
    let stride = width * 2;
    let none = Found {
        at: None,
        candidate: None,
        pixels: 0,
        peak: None,
        rejected: None,
    };
    if width < 2 || height == 0 || data.len() < stride * height {
        return none;
    }
    let macros = width / 2;

    let mut peak: Option<(i32, [u8; 3])> = None;
    let mut best: Option<(i32, usize, usize)> = None;
    for py in (0..height).step_by(STEP) {
        let row = &data[py * stride..(py + 1) * stride];
        // One sample per macropixel is every other pixel, which is the column step.
        for m in 0..macros {
            let (y, u, v) = sample(row, m);
            let s = score(y, u, v);
            if peak.is_none_or(|(ps, _)| s > ps) {
                peak = Some((s, [y, u, v]));
            }
            if hit(y, u, v, p) && best.is_none_or(|(bs, _, _)| s > bs) {
                best = Some((s, m * 2, py));
            }
        }
    }
    let peak = peak.map(|(_, yuv)| yuv);
    let Some((_, bx, by)) = best else {
        return Found { peak, ..none };
    };

    let r = p.radius_px as usize;
    let (x0, x1) = (bx.saturating_sub(r), (bx + r).min(width - 1));
    let (y0, y1) = (by.saturating_sub(r), (by + r).min(height - 1));
    let (mut n, mut sx, mut sy) = (0u32, 0u64, 0u64);
    // Rows on the same grid as the first pass, so the count means the same thing in both.
    let first_row = y0.div_ceil(STEP) * STEP;
    for py in (first_row..=y1).step_by(STEP) {
        let row = &data[py * stride..(py + 1) * stride];
        for m in (x0 / 2)..=(x1 / 2) {
            let (y, u, v) = sample(row, m);
            if hit(y, u, v, p) {
                n += 1;
                // The macropixel's centre: between its two pixels.
                sx += (m * 2) as u64 + 1;
                sy += py as u64;
            }
        }
    }
    let rejected = if n < p.min_pixels {
        Some("too small")
    } else if n > p.max_pixels {
        Some("too big")
    } else {
        None
    };
    // Two horizontal samples per macropixel were folded into one, so the centre is at the pair's
    // middle — the `+ 1` above — and the vertical at the sampled row.
    let at = rejected
        .is_none()
        .then(|| [sx as f64 / f64::from(n) - 0.5, sy as f64 / f64::from(n)]);
    Found {
        at,
        candidate: Some([bx as f64 + 0.5, by as f64]),
        pixels: n,
        peak,
        rejected,
    }
}

/// [`find`]'s answer, as the wire carries it.
pub fn dot(
    found: &Found,
    geometry: &Geometry,
    width: usize,
    height: usize,
    hz: f64,
    took_ms: f64,
) -> LaserDot {
    LaserDot {
        seen: found.at.is_some(),
        ray: found.at.map(|[u, v]| geometry.ray(u, v)),
        px: found
            .at
            .map(|[u, v]| geometry.upright_px(u, v, width, height)),
        frame: Some({
            let (w, h) = geometry.turn.upright(width, height);
            [w as u32, h as u32]
        }),
        candidate_px: found
            .rejected
            .and(found.candidate)
            .map(|[u, v]| geometry.upright_px(u, v, width, height)),
        pixels: found.pixels,
        peak_yuv: found.peak,
        rejected: found.rejected.map(str::to_owned),
        hz,
        took_ms,
    }
}
