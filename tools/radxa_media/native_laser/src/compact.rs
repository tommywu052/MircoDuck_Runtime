//! Dim-dot recovery on borrowed UYVY samples. No RGB conversion, OpenCV or
//! rewritten image: the result is a sensor pixel, passed directly to Geometry.
use crate::legacy_detect::Found;
use serde::Serialize;
use std::time::{Duration, Instant};

#[derive(Clone, Copy, Debug)]
struct Spot {
    at: [f64; 2],
    pixels: u32,
    contrast: f64,
}

#[derive(Default, Debug, Serialize)]
pub struct Diagnostic {
    pub source: &'static str,
    pub candidates: u32,
    pub pixels: u32,
    pub contrast: Option<f64>,
    pub consecutive: u8,
}

#[derive(Default)]
pub struct Compact {
    // One byte per UYVY macropixel, reused between frames. Bit 0 is unvisited
    // support; bit 1 is a stronger red core. The flood stack is also reused.
    mask: Vec<u8>,
    stack: Vec<usize>,
    previous: Option<(Spot, Instant, u8)>,
}

#[inline]
fn sample(data: &[u8], w: usize, x: usize, y: usize) -> (i32, i32, i32) {
    let i = (y * (w / 2) + x) * 4;
    (
        data[i + 1].max(data[i + 3]) as i32,
        data[i] as i32,
        data[i + 2] as i32,
    )
}

fn median_v(data: &[u8], w: usize, x0: usize, x1: usize, y0: usize, y1: usize) -> f64 {
    let mut hist = [0u32; 256];
    let mut n = 0u32;
    for y in y0..y1 {
        for x in x0..x1 {
            hist[sample(data, w, x, y).2 as usize] += 1;
            n += 1;
        }
    }
    let (lo, hi) = ((n - 1) / 2, n / 2);
    let mut count = 0;
    let mut low = None;
    for (v, amount) in hist.into_iter().enumerate() {
        count += amount;
        if low.is_none() && count > lo {
            low = Some(v);
        }
        if count > hi {
            return (low.unwrap() + v) as f64 / 2.;
        }
    }
    unreachable!()
}

impl Compact {
    pub fn reset(&mut self) {
        self.previous = None;
    }

    pub fn find(
        &mut self,
        data: &[u8],
        w: usize,
        h: usize,
        now: Instant,
    ) -> (Option<Found>, Diagnostic) {
        let mut diag = Diagnostic {
            source: "none",
            ..Default::default()
        };
        if w < 2
            || w % 2 != 0
            || h == 0
            || w.checked_mul(h).and_then(|n| n.checked_mul(2)) != Some(data.len())
        {
            self.reset();
            return (None, diag);
        }
        let mw = w / 2;
        let n = mw * h;
        self.mask.resize(n, 0);
        for y in 0..h {
            for x in 0..mw {
                let (l, u, v) = sample(data, w, x, y);
                let support = v >= 138 && u <= 152 && v - u >= 10 && l >= 25;
                let core = v >= 146
                    && u <= 148
                    && v - u >= 18
                    && l >= 35
                    && 2 * (v - 128) >= 3 * (128 - u);
                self.mask[y * mw + x] = u8::from(support) | (u8::from(core) << 1);
            }
        }
        let mut best: Option<Spot> = None;
        let mut second: Option<Spot> = None;
        for start in 0..n {
            if self.mask[start] & 1 == 0 {
                continue;
            }
            self.stack.clear();
            self.stack.push(start);
            self.mask[start] &= !1;
            let (mut x0, mut x1, mut y0, mut y1) = (mw, 0, h, 0);
            let (mut area, mut pixels) = (0u32, 0u32);
            let (mut red, mut weights, mut wx, mut wy) = (0f64, 0f64, 0f64, 0f64);
            while let Some(index) = self.stack.pop() {
                let (x, y) = (index % mw, index / mw);
                area += 1;
                x0 = x0.min(x);
                x1 = x1.max(x);
                y0 = y0.min(y);
                y1 = y1.max(y);
                if self.mask[index] & 2 != 0 {
                    let v = sample(data, w, x, y).2 as f64;
                    let weight = v - 128.;
                    pixels += 1;
                    red += v;
                    weights += weight;
                    wx += (x as f64 * 2. + 0.5) * weight;
                    wy += y as f64 * weight;
                }
                for ny in y.saturating_sub(1)..=(y + 1).min(h - 1) {
                    for nx in x.saturating_sub(1)..=(x + 1).min(mw - 1) {
                        let next = ny * mw + nx;
                        if self.mask[next] & 1 != 0 {
                            self.mask[next] &= !1;
                            self.stack.push(next);
                        }
                    }
                }
            }
            let (bw, bh) = (x1 - x0 + 1, y1 - y0 + 1);
            let bwp = bw * 2;
            if !(5..=100).contains(&area)
                || !(3..=20).contains(&bwp)
                || !(3..=20).contains(&bh)
                || pixels < 4
            {
                continue;
            }
            if (bwp as f64 / bh as f64).max(bh as f64 / bwp as f64) > 2.5
                || (area as f64) / ((bw * bh) as f64) < 0.28
            {
                continue;
            }
            if x0 < 3 || y0 < 6 || x1 + 1 + 3 > mw || y1 + 1 + 6 > h {
                continue;
            }
            let beyond = [
                median_v(data, w, x0 - 3, x1 + 4, y0 - 6, y0),
                median_v(data, w, x0 - 3, x1 + 4, y1 + 1, y1 + 7),
                median_v(data, w, x0 - 3, x0, y0, y1 + 1),
                median_v(data, w, x1 + 1, x1 + 4, y0, y1 + 1),
            ]
            .into_iter()
            .fold(f64::NEG_INFINITY, f64::max);
            let contrast = red / pixels as f64 - beyond;
            if contrast < 14. {
                continue;
            }
            let spot = Spot {
                at: [wx / weights, wy / weights],
                pixels,
                contrast,
            };
            diag.candidates += 1;
            if best.is_none_or(|b| spot.contrast > b.contrast) {
                second = best;
                best = Some(spot);
            } else if second.is_none_or(|s| spot.contrast > s.contrast) {
                second = Some(spot);
            }
        }
        let Some(spot) = best else {
            self.reset();
            return (None, diag);
        };
        if second.is_some_and(|s| spot.contrast - s.contrast < 6.) {
            diag.source = "ambiguous";
            self.reset();
            return (None, diag);
        }
        let hits = match self.previous {
            Some((last, at, hits))
                if now > at
                    && now.duration_since(at) < Duration::from_millis(250)
                    && (spot.at[0] - last.at[0]).hypot(spot.at[1] - last.at[1]) <= 24. =>
            {
                hits.saturating_add(1)
            }
            _ => 1,
        };
        self.previous = Some((spot, now, hits));
        diag.source = if hits >= 2 {
            "compact_confirmed"
        } else {
            "compact_pending"
        };
        diag.pixels = spot.pixels;
        diag.contrast = Some(spot.contrast);
        diag.consecutive = hits;
        let found = (hits >= 2).then_some(Found {
            at: Some(spot.at),
            candidate: None,
            pixels: spot.pixels,
            peak: None,
            rejected: None,
        });
        (found, diag)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    fn frame() -> Vec<u8> {
        [128, 95, 128, 95].repeat(320 * 360)
    }
    fn paint(frame: &mut [u8], x: usize, y: usize, w: usize, h: usize, color: [u8; 4]) {
        for row in y..y + h {
            for col in x..x + w {
                let i = (row * 320 + col) * 4;
                frame[i..i + 4].copy_from_slice(&color);
            }
        }
    }
    #[test]
    fn compact_dot_needs_fresh_consecutive_frames() {
        let mut f = frame();
        paint(&mut f, 100, 170, 4, 6, [120, 110, 154, 110]);
        let before = f.clone();
        let mut d = Compact::default();
        let t = Instant::now();
        assert!(d.find(&f, 640, 360, t).0.is_none());
        let hit = d
            .find(&f, 640, 360, t + Duration::from_millis(67))
            .0
            .unwrap();
        assert_eq!(hit.at, Some([203.5, 172.5]));
        assert_eq!(f, before);
    }
    #[test]
    fn rejects_decoys() {
        for (x, y, w, h, color) in [
            (100, 170, 4, 6, [128, 240, 128, 240]),
            (100, 170, 30, 25, [120, 110, 154, 110]),
            (100, 170, 1, 1, [120, 110, 154, 110]),
            (100, 170, 2, 18, [120, 110, 154, 110]),
            (0, 170, 4, 6, [120, 110, 154, 110]),
            (100, 170, 4, 6, [100, 120, 148, 120]),
            (100, 170, 4, 6, [160, 100, 150, 100]),
        ] {
            let mut f = frame();
            paint(&mut f, x, y, w, h, color);
            let mut d = Compact::default();
            let t = Instant::now();
            assert!(d.find(&f, 640, 360, t).0.is_none());
            assert!(
                d.find(&f, 640, 360, t + Duration::from_millis(67))
                    .0
                    .is_none()
            );
        }
    }
    #[test]
    fn rejects_red_fragment_within_large_object() {
        let mut f = frame();
        paint(&mut f, 100, 170, 30, 25, [125, 90, 141, 90]);
        paint(&mut f, 107, 178, 4, 6, [120, 110, 154, 110]);
        let mut d = Compact::default();
        let t = Instant::now();
        assert!(d.find(&f, 640, 360, t).0.is_none());
        assert!(
            d.find(&f, 640, 360, t + Duration::from_millis(67))
                .0
                .is_none()
        );
    }
    #[test]
    fn ambiguous_candidates_do_not_acquire() {
        let mut f = frame();
        paint(&mut f, 100, 170, 4, 6, [120, 110, 154, 110]);
        paint(&mut f, 200, 170, 4, 6, [120, 110, 154, 110]);
        let mut d = Compact::default();
        let t = Instant::now();
        assert_eq!(d.find(&f, 640, 360, t).1.source, "ambiguous");
        assert!(
            d.find(&f, 640, 360, t + Duration::from_millis(67))
                .0
                .is_none()
        );
    }
    #[test]
    fn loss_gap_duplicate_backwards_reset_and_jump_require_reacquisition() {
        let mut f = frame();
        paint(&mut f, 100, 170, 4, 6, [120, 110, 154, 110]);
        let t = Instant::now();
        for dt in [0, 250, 1000] {
            let mut d = Compact::default();
            d.find(&f, 640, 360, t);
            assert!(
                d.find(&f, 640, 360, t + Duration::from_millis(dt))
                    .0
                    .is_none()
            );
        }
        let mut d = Compact::default();
        d.find(&f, 640, 360, t + Duration::from_millis(20));
        assert!(d.find(&f, 640, 360, t).0.is_none());
        d.reset();
        assert!(
            d.find(&f, 640, 360, t + Duration::from_millis(67))
                .0
                .is_none()
        );
        d.find(&frame(), 640, 360, t + Duration::from_millis(100));
        assert!(
            d.find(&f, 640, 360, t + Duration::from_millis(134))
                .0
                .is_none()
        );
        let mut other = frame();
        paint(&mut other, 150, 170, 4, 6, [120, 110, 154, 110]);
        assert!(
            d.find(&other, 640, 360, t + Duration::from_millis(200))
                .0
                .is_none()
        );
    }
    #[test]
    fn malformed_frames_are_ignored() {
        let mut d = Compact::default();
        let t = Instant::now();
        assert!(d.find(&[], 640, 360, t).0.is_none());
        assert!(d.find(&frame(), 639, 360, t).0.is_none());
    }
}
