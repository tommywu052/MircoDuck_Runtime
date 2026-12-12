//! Estimate support from absolute encoder angles and trunk gravity in each fresh frame.
type V = [f64; 3];
type M = [V; 3];
struct Body { id: usize, parent: usize, pos: V, rot: M, joint: Option<(usize, V, V, f64)> }
#[allow(dead_code)]
enum Shape { Points(&'static [V]), Sphere(V,M,V), Capsule(V,M,V), Cylinder(V,M,V), Ellipsoid(V,M,V) }
struct Surface { head: bool, body: usize, shape: Shape }
include!("sustain_geometry.rs");

fn dot(a: V, b: V) -> f64 { a[0]*b[0] + a[1]*b[1] + a[2]*b[2] }
fn local(n: V, r: M) -> V {
    std::array::from_fn(|i| n[0]*r[0][i]+n[1]*r[1][i]+n[2]*r[2][i])
}
pub fn geometry(g: V, q: &[f64;14]) -> Option<(f64, f64)> {
    let norm = dot(g,g).sqrt();
    if !norm.is_finite() || !(0.90..=1.10).contains(&norm) || !q.iter().all(|v| v.is_finite()) { return None; }
    let mut frames = [([0.;3],0.); BODY_COUNT];
    frames[BASE] = (g.map(|v| -v/norm), 0.);
    for b in BODIES {
        let (up,z) = frames[b.parent];
        let mut origin = z + dot(up,b.pos);
        let mut n = local(up,b.rot);
        if let Some((j,a,p,zero)) = b.joint {
            let (sin,cos) = (q[j]-zero).sin_cos();
            let cross = [a[1]*n[2]-a[2]*n[1],a[2]*n[0]-a[0]*n[2],a[0]*n[1]-a[1]*n[0]];
            let parallel = dot(n,a)*(1.-cos);
            let rotated = std::array::from_fn(|i| n[i]*cos-cross[i]*sin+a[i]*parallel);
            origin += dot(std::array::from_fn(|i| n[i]-rotated[i]),p);
            n = rotated;
        }
        frames[b.id] = (n,origin);
    }
    let mut low = [f64::INFINITY;2];
    for s in SURFACES {
        let (n,z) = frames[s.body];
        let v = match &s.shape {
            Shape::Points(points) => points.iter().map(|p| dot(n,*p)).fold(f64::INFINITY, f64::min),
            Shape::Sphere(p,_,size) => dot(n,*p)-size[0],
            Shape::Capsule(p,r,size) => dot(n,*p)-size[0]-local(n,*r)[2].abs()*size[1],
            Shape::Cylinder(p,r,size) => {
                let a = local(n,*r);
                dot(n,*p) - a[0].hypot(a[1])*size[0]-a[2].abs()*size[1]
            }
            Shape::Ellipsoid(p,r,size) => {
                let a = local(n,*r);
                let scaled = std::array::from_fn(|i| a[i]*size[i]);
                dot(n,*p)-dot(scaled,scaled).sqrt()
            }
        };
        let i = usize::from(s.head);
        low[i] = low[i].min(z+v);
    }
    Some((-low[0].min(low[1]),low[0]-low[1]))
}

#[derive(Default)]
pub struct Guard {
    pub extended: bool,
    pub good: u8,
    pub reason: Option<&'static str>,
    bad: u8,
    previous_ns: Option<u64>,
    extended_ns: Option<u64>,
}
impl Guard {
    pub fn after_five_s(&self) -> Option<f64> {
        Some(self.previous_ns?.saturating_sub(self.extended_ns?) as f64 * 1e-9)
    }
    pub fn observe(&mut self, k: u16, ns: u64, g: V, gyro: V, q: &[f64;14], fresh_imu: bool) {
        if k < 200 || self.reason.is_some() { return; }
        let interval = self.previous_ns.and_then(|p| ns.checked_sub(p));
        self.previous_ns = Some(ns);
        if k == 200 { return; }
        let fresh = fresh_imu && interval.is_some_and(|dt| (1..35_000_000).contains(&dt));
        let support = geometry(g,q);
        let omega = dot(gyro,gyro).sqrt();
        let valid = fresh && support.is_some() && omega.is_finite();
        let (z,gap) = support.unwrap_or((0.,0.));
        if !self.extended {
            let steady = valid && z >= 0.100 && gap > 0.010 && g[2] >= 30f64.to_radians().cos() && omega <= 1.5;
            self.good = if steady {self.good.saturating_add(1)} else {0};
            if k == 250 {
                self.extended = self.good == 50;
                if self.extended { self.extended_ns = Some(ns); }
                else { self.reason = Some("five-second support window failed"); }
                tracing::info!(accepted=self.extended,good=self.good,sensor_ns=ns,height_m=z,gap_m=gap,
                               gravity_z=g[2],omega,"headstand_sustain five-second gate");
            }
        } else if !valid {
            self.reason = Some("extended balance feedback stale or invalid");
        } else {
            let lost = z < 0.095 || gap <= 0.004 || g[2] < 42f64.to_radians().cos() || omega > 3.;
            self.bad = if lost {self.bad.saturating_add(1)} else {0};
            if self.bad >= 3 {
                self.reason = Some("extended balance lost support");
                tracing::info!(sensor_ns=ns,height_m=z,gap_m=gap,gravity_z=g[2],omega,"headstand_sustain support lost");
            }
        }
    }
}
