use kernel_math::{DVec2, DVec3};

/// Cutting tool geometry for 2.5D & 3-axis CNC machining.
#[derive(Debug, Clone, Copy, PartialEq)]
pub enum ToolGeometry {
    /// Cylindrical flat-bottom end mill (`radius` > 0).
    FlatEndMill { radius: f64, flute_length: f64 },
    /// Hemispherical ball-nose end mill (`radius` > 0).
    BallEndMill { radius: f64, flute_length: f64 },
    /// Toroidal bull-nose end mill (`radius` > `corner_radius` > 0).
    BullNoseMill {
        radius: f64,
        corner_radius: f64,
        flute_length: f64,
    },
}

impl ToolGeometry {
    /// Outer cutting radius of the tool.
    #[inline]
    pub const fn radius(&self) -> f64 {
        match *self {
            Self::FlatEndMill { radius, .. }
            | Self::BallEndMill { radius, .. }
            | Self::BullNoseMill { radius, .. } => radius,
        }
    }

    /// Evaluates the exact tool-tip Z height required for this cutter centered horizontally at
    /// `(cx, cy)` to touch a single 3D point `p` without gouging it (`None` if `p` lies strictly
    /// outside the cutter cylinder footprint `d_xy > R`).
    #[inline]
    pub fn drop_height_point(&self, cx: f64, cy: f64, p: DVec3) -> Option<f64> {
        let dx = p.x - cx;
        let dy = p.y - cy;
        let d2 = dx * dx + dy * dy;
        let r = self.radius();
        if d2 > r * r + 1e-12 {
            return None;
        }
        match *self {
            Self::FlatEndMill { .. } => Some(p.z),
            Self::BallEndMill { radius, .. } => {
                let dz = (radius * radius - d2).max(0.0).sqrt();
                Some(p.z + dz - radius)
            }
            Self::BullNoseMill {
                radius,
                corner_radius,
                ..
            } => {
                let r_flat = (radius - corner_radius).max(0.0);
                let d = d2.sqrt();
                if d <= r_flat {
                    Some(p.z)
                } else {
                    let dr = d - r_flat;
                    let dz = (corner_radius * corner_radius - dr * dr).max(0.0).sqrt();
                    Some(p.z + dz - corner_radius)
                }
            }
        }
    }

    /// Computes the exact maximum gouge-free tool-tip Z height when this cutter descends vertically
    /// at `(cx, cy)` onto triangle `tri = [a, b, c]`. Returns `None` if the cutter's XY cylinder
    /// does not overlap the triangle's XY projection.
    pub fn drop_height_triangle(&self, cx: f64, cy: f64, tri: [DVec3; 3]) -> Option<f64> {
        let r = self.radius();
        let min_x = tri[0].x.min(tri[1].x).min(tri[2].x);
        let max_x = tri[0].x.max(tri[1].x).max(tri[2].x);
        let min_y = tri[0].y.min(tri[1].y).min(tri[2].y);
        let max_y = tri[0].y.max(tri[1].y).max(tri[2].y);
        if cx + r < min_x - 1e-12
            || cx - r > max_x + 1e-12
            || cy + r < min_y - 1e-12
            || cy - r > max_y + 1e-12
        {
            return None;
        }

        let mut best_z = f64::NEG_INFINITY;
        let c2 = DVec2::new(cx, cy);

        // 1. All 3 vertices
        for &v in &tri {
            if let Some(z) = self.drop_height_point(cx, cy, v) {
                best_z = best_z.max(z);
            }
        }

        // 2. Interior facet contact
        let e1 = tri[1] - tri[0];
        let e2 = tri[2] - tri[0];
        let mut n = e1.cross(e2);
        if n.z < 0.0 {
            n = -n;
        }
        let n_len = n.length();
        if n_len > 1e-14 && n.z > 1e-12 {
            let nu = n / n_len;
            match *self {
                Self::BallEndMill { radius, .. } => {
                    // Ball touches upward plane at contact point `q` where `(c - q) = R * nu`,
                    // so `q_xy = c_xy - R * nu_xy`!
                    let q_xy = DVec2::new(cx - radius * nu.x, cy - radius * nu.y);
                    if let Some(qz) = eval_triangle_z_at_xy(q_xy, tri) {
                        let z_tip = qz + radius * nu.z - radius;
                        best_z = best_z.max(z_tip);
                    }
                }
                Self::FlatEndMill { radius, .. } => {
                    // Highest point on a sloped plane inside disk (cx, cy, R) is in the uphill
                    // direction `(-nu.x, -nu.y)` (or anywhere if horizontal)
                    if let Some(qz) = eval_triangle_z_at_xy(c2, tri) {
                        best_z = best_z.max(qz);
                    }
                    let grad_xy = DVec2::new(-nu.x, -nu.y);
                    let gl = grad_xy.length();
                    if gl > 1e-12 {
                        let rim_pt = c2 + (grad_xy / gl) * radius;
                        if let Some(qz) = eval_triangle_z_at_xy(rim_pt, tri) {
                            best_z = best_z.max(qz);
                        }
                    }
                }
                Self::BullNoseMill {
                    radius,
                    corner_radius,
                    ..
                } => {
                    let r_flat = (radius - corner_radius).max(0.0);
                    if let Some(qz) = eval_triangle_z_at_xy(c2, tri) {
                        best_z = best_z.max(qz);
                    }
                    let horiz = DVec2::new(-nu.x, -nu.y);
                    let hl = horiz.length();
                    if hl > 1e-12 {
                        let dir_up = horiz / hl;
                        // Torus contact point shifts by r_flat along uphill + corner_radius * (-nu_xy)
                        let shift = r_flat + corner_radius * hl;
                        let q_xy = c2 + dir_up * shift;
                        if let Some(qz) = eval_triangle_z_at_xy(q_xy, tri) {
                            let z_tip = qz + corner_radius * nu.z - corner_radius;
                            best_z = best_z.max(z_tip);
                        }
                    }
                }
            }
        }

        // 3. All 3 triangle edges (exact closed-form circle intersection + golden-section max)
        for k in 0..3 {
            let p0 = tri[k];
            let p1 = tri[(k + 1) % 3];
            if let Some(z_edge) = self.drop_height_segment(cx, cy, p0, p1) {
                best_z = best_z.max(z_edge);
            }
        }

        if best_z.is_finite() {
            Some(best_z)
        } else {
            None
        }
    }

    fn drop_height_segment(&self, cx: f64, cy: f64, p0: DVec3, p1: DVec3) -> Option<f64> {
        let r = self.radius();
        let d0 = DVec2::new(p0.x - cx, p0.y - cy);
        let dv = DVec2::new(p1.x - p0.x, p1.y - p0.y);
        let a = dv.dot(dv);
        if a < 1e-20 {
            return self.drop_height_point(cx, cy, p0);
        }
        let b = 2.0 * d0.dot(dv);
        let c = d0.dot(d0) - r * r;
        let disc = b * b - 4.0 * a * c;
        if disc < 0.0 {
            return None;
        }
        let sdisc = disc.sqrt();
        let t_lo = ((-b - sdisc) / (2.0 * a)).clamp(0.0, 1.0);
        let t_hi = ((-b + sdisc) / (2.0 * a)).clamp(0.0, 1.0);
        if t_hi < t_lo {
            return None;
        }

        let eval_t = |t: f64| -> f64 {
            let p = p0 + (p1 - p0) * t;
            self.drop_height_point(cx, cy, p).unwrap_or(f64::NEG_INFINITY)
        };

        let mut best = eval_t(t_lo).max(eval_t(t_hi));
        // Flat end mill achieves exact edge maximum at interval endpoints [t_lo, t_hi]
        if matches!(self, Self::FlatEndMill { .. }) {
            return if best.is_finite() { Some(best) } else { None };
        }

        // Concave unimodal drop function on [t_lo, t_hi] for ball/bull-nose -> exact golden-section search
        let mut lo = t_lo;
        let mut hi = t_hi;
        const INV_PHI: f64 = 0.618_033_988_749_894_9;
        let mut x1 = hi - (hi - lo) * INV_PHI;
        let mut x2 = lo + (hi - lo) * INV_PHI;
        let mut f1 = eval_t(x1);
        let mut f2 = eval_t(x2);
        for _ in 0..24 {
            if f1 < f2 {
                lo = x1;
                x1 = x2;
                f1 = f2;
                x2 = lo + (hi - lo) * INV_PHI;
                f2 = eval_t(x2);
            } else {
                hi = x2;
                x2 = x1;
                f2 = f1;
                x1 = hi - (hi - lo) * INV_PHI;
                f1 = eval_t(x1);
            }
        }
        best = best.max(f1).max(f2).max(eval_t(0.5 * (lo + hi)));
        if best.is_finite() { Some(best) } else { None }
    }
}

/// Evaluates triangle plane Z at 2D point `q` if `q` lies inside the triangle's XY projection.
fn eval_triangle_z_at_xy(q: DVec2, tri: [DVec3; 3]) -> Option<f64> {
    let a = DVec2::new(tri[0].x, tri[0].y);
    let b = DVec2::new(tri[1].x, tri[1].y);
    let c = DVec2::new(tri[2].x, tri[2].y);
    let v0 = b - a;
    let v1 = c - a;
    let v2 = q - a;
    let det = v0.x * v1.y - v0.y * v1.x;
    if det.abs() < 1e-14 {
        return None;
    }
    let inv = 1.0 / det;
    let u = (v2.x * v1.y - v2.y * v1.x) * inv;
    let v = (v0.x * v2.y - v0.y * v2.x) * inv;
    let w = 1.0 - u - v;
    if u >= -1e-9 && v >= -1e-9 && w >= -1e-9 {
        Some(w * tri[0].z + u * tri[1].z + v * tri[2].z)
    } else {
        None
    }
}

/// Computes the exact analytical ball-end-mill stepover required to achieve a target surface
/// scallop (cusp) height `h`: `stepover = 2 * sqrt(2*R*h - h^2)`.
#[inline]
pub fn stepover_for_scallop_height(ball_radius: f64, max_scallop_height: f64) -> f64 {
    let r = ball_radius.max(1e-6);
    let h = max_scallop_height.clamp(1e-7, r);
    2.0 * (2.0 * r * h - h * h).max(0.0).sqrt()
}

/// Machining parameters for 2.5D & 3-axis toolpath planning and RS-274 G-code export.
#[derive(Debug, Clone, Copy)]
pub struct CamConfig {
    pub feed_rate_mm_min: f64,
    pub plunge_rate_mm_min: f64,
    pub spindle_rpm: u32,
    pub safe_z: f64,
    pub rapid_clearance_z: f64,
    pub stepdown: f64,
    pub stepover: f64,
}

impl Default for CamConfig {
    fn default() -> Self {
        Self {
            feed_rate_mm_min: 1200.0,
            plunge_rate_mm_min: 300.0,
            spindle_rpm: 12000,
            safe_z: 15.0,
            rapid_clearance_z: 5.0,
            stepdown: 2.0,
            stepover: 2.5,
        }
    }
}
