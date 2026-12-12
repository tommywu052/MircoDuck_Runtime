#[derive(Debug, Clone, Copy, PartialEq)]
pub enum Turn {
    None,
    Right,
    Half,
    Left,
}
impl Turn {
    pub fn upright(self, w: usize, h: usize) -> (usize, usize) {
        match self {
            Self::Right | Self::Left => (h, w),
            _ => (w, h),
        }
    }
}
pub struct LaserDetectParams {
    pub y_min: u8,
    pub v_min: u8,
    pub u_max: u8,
    pub min_pixels: u32,
    pub max_pixels: u32,
    pub radius_px: u32,
}
impl Default for LaserDetectParams {
    fn default() -> Self {
        Self {
            y_min: 150,
            v_min: 165,
            u_max: 140,
            min_pixels: 3,
            max_pixels: 600,
            radius_px: 24,
        }
    }
}
#[derive(Debug, Clone, Default, PartialEq)]
pub struct LaserDot {
    pub seen: bool,
    pub ray: Option<[f64; 2]>,
    pub px: Option<[f64; 2]>,
    pub frame: Option<[u32; 2]>,
    pub candidate_px: Option<[f64; 2]>,
    pub pixels: u32,
    pub peak_yuv: Option<[u8; 3]>,
    pub rejected: Option<String>,
    pub hz: f64,
    pub took_ms: f64,
}
#[derive(Debug, Clone, Default, PartialEq)]
pub struct LaserTrackState {
    pub camera: String,
    pub dot: Option<LaserDot>,
    pub age_ms: Option<u64>,
    pub target_m: Option<[f64; 2]>,
    pub twist: Option<[f64; 3]>,
}
pub struct LaserParams {
    pub enabled: bool,
    pub head: bool,
    pub walk: bool,
    pub memory_ms: u64,
    pub stop_m: f64,
    pub max_range_m: f64,
    pub k_dist: f64,
    pub k_yaw: f64,
    pub vx_max: f64,
    pub vyaw_max: f64,
    pub floor_offset_m: f64,
}
impl Default for LaserParams {
    fn default() -> Self {
        Self {
            enabled: true,
            head: true,
            walk: true,
            memory_ms: 1000,
            stop_m: 0.25,
            max_range_m: 2.5,
            k_dist: 1.,
            k_yaw: 1.5,
            vx_max: 0.25,
            vyaw_max: 0.8,
            floor_offset_m: 0.,
        }
    }
}
