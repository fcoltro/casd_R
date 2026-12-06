//! 2D Analytical CAD Sketch Curves & Profile Constructors:
//! - Rotated `EllipseArc2D` with exact analytical tangent & Gauss-Legendre arc length
//! - Straight stadium slots (`create_straight_slot_2d`) & concentric curved arc slots (`create_arc_slot_2d`)
//! - Exact tangent-arc filleted polygon offsetting (`offset_polygon_filleted_2d`)

use std::f64::consts::{FRAC_PI_2, PI, TAU};

use kernel_math::DVec2;

use crate::features::offset_polygon_2d;

/// Exact 2D rotated elliptical arc parameterized on `t ∈ [0, 1]`.
#[derive(Debug, Clone, Copy)]
pub struct EllipseArc2D {
    pub center: DVec2,
    pub rx: f64,
    pub ry: f64,
    pub rotation_rad: f64,
    pub start_angle: f64,
    pub end_angle: f64,
}

impl EllipseArc2D {
    pub fn new(
        center: DVec2,
        rx: f64,
        ry: f64,
        rotation_rad: f64,
        start_angle: f64,
        end_angle: f64,
    ) -> Self {
        Self {
            center,
            rx: rx.abs().max(1e-9),
            ry: ry.abs().max(1e-9),
            rotation_rad,
            start_angle,
            end_angle,
        }
    }

    /// Creates a complete closed ellipse (`[0, 2π]`).
    pub fn full(center: DVec2, rx: f64, ry: f64, rotation_rad: f64) -> Self {
        Self::new(center, rx, ry, rotation_rad, 0.0, TAU)
    }

    /// Evaluates the 2D point on the elliptical arc at `t ∈ [0, 1]`.
    pub fn evaluate(&self, t: f64) -> DVec2 {
        let theta = self.start_angle + t * (self.end_angle - self.start_angle);
        let lx = self.rx * theta.cos();
        let ly = self.ry * theta.sin();
        let (s, c) = self.rotation_rad.sin_cos();
        DVec2::new(
            self.center.x + c * lx - s * ly,
            self.center.y + s * lx + c * ly,
        )
    }

    /// Exact analytical derivative `dP/dt` on the elliptical arc at `t ∈ [0, 1]`.
    pub fn tangent(&self, t: f64) -> DVec2 {
        let dtheta = self.end_angle - self.start_angle;
        let theta = self.start_angle + t * dtheta;
        let dlx = -self.rx * theta.sin() * dtheta;
        let dly = self.ry * theta.cos() * dtheta;
        let (s, c) = self.rotation_rad.sin_cos();
        DVec2::new(c * dlx - s * dly, s * dlx + c * dly)
    }

    /// Uniformly samples `segments + 1` points along `t ∈ [0, 1]`.
    pub fn sample(&self, segments: usize) -> Vec<DVec2> {
        let n = segments.max(1);
        (0..=n)
            .map(|i| self.evaluate(i as f64 / n as f64))
            .collect()
    }

    /// Samples a closed polygon (without duplicating the final closure vertex) for full ellipses.
    pub fn sample_closed_polygon(&self, segments: usize) -> Vec<DVec2> {
        let n = segments.max(6);
        (0..n)
            .map(|i| self.evaluate(i as f64 / n as f64))
            .collect()
    }

    /// High-accuracy 4-point composite Gauss-Legendre numerical integration of arc length.
    pub fn arc_length_approx(&self, sub_intervals: usize) -> f64 {
        // 4-point Gauss-Legendre nodes & weights on [-1, 1]
        const NODES: [f64; 4] = [
            -0.861_136_311_594_052_6,
            -0.339_981_043_584_856_26,
            0.339_981_043_584_856_26,
            0.861_136_311_594_052_6,
        ];
        const WEIGHTS: [f64; 4] = [
            0.347_854_845_137_453_85,
            0.652_145_154_862_546_1,
            0.652_145_154_862_546_1,
            0.347_854_845_137_453_85,
        ];
        let n = sub_intervals.max(4);
        let h = 1.0 / (n as f64);
        let half_h = 0.5 * h;
        let mut total = 0.0;
        for i in 0..n {
            let mid = (i as f64 + 0.5) * h;
            for k in 0..4 {
                let t = mid + half_h * NODES[k];
                total += WEIGHTS[k] * self.tangent(t).length();
            }
        }
        total * half_h
    }
}

/// Computes the signed area of a 2D closed polygon via the shoelace formula (`> 0` for CCW).
pub fn polygon_signed_area_2d(poly: &[DVec2]) -> f64 {
    if poly.len() < 3 {
        return 0.0;
    }
    let mut sum = 0.0;
    for i in 0..poly.len() {
        let a = poly[i];
        let b = poly[(i + 1) % poly.len()];
        sum += a.x * b.y - b.x * a.y;
    }
    0.5 * sum
}

/// Constructs a clean CCW 2D straight **stadium slot** profile along segment `p0 -> p1` with
/// total width `width` (`radius = width / 2`).
/// Analytical enclosed area is `|p1 - p0| * width + π * (width / 2)²`.
pub fn create_straight_slot_2d(p0: DVec2, p1: DVec2, width: f64, arc_segs: usize) -> Vec<DVec2> {
    let r = (width * 0.5).max(1e-6);
    let segs = arc_segs.max(4);
    let delta = p1 - p0;
    let len = delta.length();
    if len < 1e-10 {
        // Degenerate zero-length slot -> circle of radius r
        return (0..(segs * 2))
            .map(|k| {
                let a = TAU * (k as f64) / ((segs * 2) as f64);
                DVec2::new(p0.x + r * a.cos(), p0.y + r * a.sin())
            })
            .collect();
    }
    let axis = delta / len;
    let perp = DVec2::new(-axis.y, axis.x);
    let mut out = Vec::with_capacity((segs + 1) * 2);

    // Semicircle around p1 sweeping CCW from -PI/2 to +PI/2 in (axis, perp) basis
    for k in 0..=segs {
        let phi = -FRAC_PI_2 + PI * (k as f64 / segs as f64);
        let dir = axis * phi.cos() + perp * phi.sin();
        out.push(p1 + dir * r);
    }
    // Semicircle around p0 sweeping CCW from +PI/2 to 3*PI/2 in (axis, perp) basis
    for k in 0..=segs {
        let phi = FRAC_PI_2 + PI * (k as f64 / segs as f64);
        let dir = axis * phi.cos() + perp * phi.sin();
        out.push(p0 + dir * r);
    }
    out
}

/// Constructs a clean CCW 2D concentric **curved arc slot** centered at `center` along arc radius
/// `radius` spanning `[start_rad, end_rad]` with total slot width `width`.
/// By Pappus's theorem, exact analytical enclosed area is `radius * |end - start| * width + π * (width / 2)²`.
pub fn create_arc_slot_2d(
    center: DVec2,
    radius: f64,
    start_rad: f64,
    end_rad: f64,
    width: f64,
    arc_segs: usize,
) -> Vec<DVec2> {
    let r_arc = radius.abs().max(1e-4);
    let r_half = (width * 0.5).clamp(1e-6, r_arc * 0.95);
    let (a0, a1) = if end_rad >= start_rad {
        (start_rad, end_rad)
    } else {
        (end_rad, start_rad)
    };
    let span = (a1 - a0).max(1e-6);
    let body_segs = arc_segs.max(4);
    let cap_segs = (arc_segs / 2).max(4);

    let r_out = r_arc + r_half;
    let r_in = r_arc - r_half;
    let mut out = Vec::with_capacity(body_segs * 2 + cap_segs * 2 + 4);

    // 1. Outer concentric arc (a0 -> a1, excluding a1 because end cap begins at a1)
    for k in 0..body_segs {
        let a = a0 + span * (k as f64 / body_segs as f64);
        out.push(DVec2::new(
            center.x + r_out * a.cos(),
            center.y + r_out * a.sin(),
        ));
    }

    // 2. Semicircle cap around arc end center (sweeping CCW from a1 to a1 + PI)
    let c_end = DVec2::new(
        center.x + r_arc * a1.cos(),
        center.y + r_arc * a1.sin(),
    );
    for k in 0..cap_segs {
        let phi = a1 + PI * (k as f64 / cap_segs as f64);
        out.push(DVec2::new(
            c_end.x + r_half * phi.cos(),
            c_end.y + r_half * phi.sin(),
        ));
    }

    // 3. Inner concentric arc (a1 -> a0, excluding a0 because start cap begins at a0 + PI)
    for k in 0..body_segs {
        let a = a1 - span * (k as f64 / body_segs as f64);
        out.push(DVec2::new(
            center.x + r_in * a.cos(),
            center.y + r_in * a.sin(),
        ));
    }

    // 4. Semicircle cap around arc start center (sweeping CCW from a0 + PI to a0 + 2*PI)
    let c_start = DVec2::new(
        center.x + r_arc * a0.cos(),
        center.y + r_arc * a0.sin(),
    );
    for k in 0..cap_segs {
        let phi = a0 + PI + PI * (k as f64 / cap_segs as f64);
        out.push(DVec2::new(
            c_start.x + r_half * phi.cos(),
            c_start.y + r_half * phi.sin(),
        ));
    }

    out
}

/// Offsets a closed CCW 2D polygon (`offset_dist > 0` shrinks inward, `offset_dist < 0` expands
/// outward) and rounds every vertex corner with an exact tangent circular arc of radius
/// `corner_radius` (`arc_segs` segments per corner fillet).
/// Returns `None` if the offset collapses the polygon.
pub fn offset_polygon_filleted_2d(
    poly_ccw: &[DVec2],
    offset_dist: f64,
    corner_radius: f64,
    arc_segs: usize,
) -> Option<Vec<DVec2>> {
    if poly_ccw.len() < 3 {
        return None;
    }
    let base = if offset_dist.abs() > 1e-12 {
        offset_polygon_2d(poly_ccw, offset_dist).ok()?
    } else {
        poly_ccw.to_vec()
    };
    if polygon_signed_area_2d(&base) <= 1e-10 {
        return None;
    }
    if corner_radius <= 1e-12 {
        return Some(base);
    }

    let m = base.len();
    let segs = arc_segs.max(2);
    let mut out: Vec<DVec2> = Vec::with_capacity(m * (segs + 1));

    let push_dedup = |pts: &mut Vec<DVec2>, p: DVec2| {
        if let Some(&last) = pts.last()
            && (last - p).length() < 1e-10
        {
            return;
        }
        pts.push(p);
    };

    for i in 0..m {
        let prev = base[(i + m - 1) % m];
        let curr = base[i];
        let next = base[(i + 1) % m];
        let v1 = prev - curr;
        let v2 = next - curr;
        let l1 = v1.length();
        let l2 = v2.length();
        if l1 < 1e-11 || l2 < 1e-11 {
            continue;
        }
        let u1 = v1 / l1;
        let u2 = v2 / l2;
        let dot = u1.dot(u2).clamp(-1.0, 1.0);
        let alpha = dot.acos(); // interior corner angle in [0, PI]
        if alpha < 1e-5 || (PI - alpha).abs() < 1e-5 {
            push_dedup(&mut out, curr);
            continue;
        }
        let half = 0.5 * alpha;
        let tan_half = half.tan();
        let sin_half = half.sin();
        if tan_half < 1e-9 || sin_half < 1e-9 {
            push_dedup(&mut out, curr);
            continue;
        }

        // Tangent setback along each incident edge, safely clamped to prevent adjacent fillet overlap
        let max_d = 0.49 * l1.min(l2);
        let d = (corner_radius / tan_half).min(max_d);
        let r_eff = d * tan_half;
        if r_eff < 1e-10 {
            push_dedup(&mut out, curr);
            continue;
        }

        let t1 = curr + u1 * d;
        let t2 = curr + u2 * d;
        let bis_raw = u1 + u2;
        let bis_len = bis_raw.length();
        if bis_len < 1e-11 {
            push_dedup(&mut out, curr);
            continue;
        }
        let center = curr + (bis_raw / bis_len) * (r_eff / sin_half);

        let a1 = (t1.y - center.y).atan2(t1.x - center.x);
        let a2 = (t2.y - center.y).atan2(t2.x - center.x);
        let mut da = (a2 - a1).rem_euclid(TAU);
        if da > PI {
            da -= TAU;
        }

        for k in 0..=segs {
            let ang = a1 + da * (k as f64 / segs as f64);
            let pt = DVec2::new(center.x + r_eff * ang.cos(), center.y + r_eff * ang.sin());
            push_dedup(&mut out, pt);
        }
    }

    if out.len() >= 2 && (out[0] - *out.last().unwrap()).length() < 1e-10 {
        out.pop();
    }
    if out.len() < 3 || polygon_signed_area_2d(&out) <= 1e-10 {
        return None;
    }
    Some(out)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn ellipse_arc_slots_and_filleted_offset_match_exact_analytical_geometry() {
        // 1. EllipseArc2D exact circumference via Ramanujan & point/tangent consistency
        let ell = EllipseArc2D::full(DVec2::new(1.0, -2.0), 5.0, 3.0, 0.35);
        let len = ell.arc_length_approx(32);
        // Exact complete elliptic integral perimeter for a=5, b=3 is 25.52699886339813...
        assert!(
            (len - 25.526_998_863).abs() < 1e-5,
            "Ellipse perimeter mismatch: got {len}"
        );
        let p0 = ell.evaluate(0.25);
        let p_eps = ell.evaluate(0.25 + 1e-6);
        let fd = (p_eps - p0) / 1e-6;
        let tang = ell.tangent(0.25);
        assert!((fd - tang).length() < 1e-3);

        // 2. Straight stadium slot exact analytical area: L * W + PI * (W/2)^2
        let slot = create_straight_slot_2d(DVec2::new(0.0, 0.0), DVec2::new(10.0, 0.0), 4.0, 32);
        let area_slot = polygon_signed_area_2d(&slot);
        let exact_slot = 10.0 * 4.0 + PI * 4.0;
        assert!(
            (area_slot - exact_slot).abs() / exact_slot < 0.005,
            "Straight slot area: got {area_slot:.4}, expected {exact_slot:.4}"
        );

        // 3. Curved arc slot exact Pappus area: R * dtheta * W + PI * (W/2)^2
        let arc_slot = create_arc_slot_2d(DVec2::ZERO, 10.0, 0.0, FRAC_PI_2, 2.0, 32);
        let area_arc = polygon_signed_area_2d(&arc_slot);
        let exact_arc = 10.0 * FRAC_PI_2 * 2.0 + PI * 1.0;
        assert!(
            (area_arc - exact_arc).abs() / exact_arc < 0.005,
            "Arc slot area: got {area_arc:.4}, expected {exact_arc:.4}"
        );

        // 4. Filleted inward-offset rectangle: exact area = (W - 2d)*(H - 2d) - (4 - PI)*R^2
        let rect = vec![
            DVec2::new(0.0, 0.0),
            DVec2::new(20.0, 0.0),
            DVec2::new(20.0, 12.0),
            DVec2::new(0.0, 12.0),
        ];
        let filleted = offset_polygon_filleted_2d(&rect, 1.0, 2.0, 24).unwrap();
        let area_f = polygon_signed_area_2d(&filleted);
        let exact_f = 18.0 * 10.0 - (4.0 - PI) * 4.0;
        assert!(
            (area_f - exact_f).abs() / exact_f < 0.002,
            "Filleted offset rect area: got {area_f:.4}, expected {exact_f:.4}"
        );
    }
}
