//! The combs that show the curvature, and the net of the control points.

use kernel_geom::{NurbsSurface, ParametricCurve, ParametricSurface};
use kernel_math::DVec3;

/// Computes Auto-Scale 3D analytical Frenet curvature combs (spikes + smooth envelope) on any curve.
pub(crate) fn compute_curve_combs<C: ParametricCurve>(
    curve: &C,
    max_height: f64,
    out: &mut Vec<[DVec3; 2]>,
) {
    let (t0, t1) = curve.domain();
    let n = 48usize;
    let mut samples: Vec<(DVec3, DVec3)> = Vec::with_capacity(n + 1);
    let mut max_k = 0.0_f64;
    for i in 0..=n {
        let t = t0 + (t1 - t0) * (i as f64 / n as f64);
        let e = curve.evaluate(t);
        let d1_len2 = e.d1.length_squared();
        if d1_len2 > 1e-14 {
            // Curvature vector k_vec = ((d1 × d2) × d1) / |d1|^4 (points toward center of osculating circle)
            let k_vec = e.d1.cross(e.d2).cross(e.d1) / (d1_len2 * d1_len2);
            let km = k_vec.length();
            if km.is_finite() {
                max_k = max_k.max(km);
                samples.push((e.point, -k_vec)); // point outward like classic CAD combs
            } else {
                samples.push((e.point, DVec3::ZERO));
            }
        } else {
            samples.push((e.point, DVec3::ZERO));
        }
    }
    if max_k < 1e-6 {
        return;
    }
    let scale = max_height / max_k;
    let mut prev_tip: Option<DVec3> = None;
    for (p, kv) in samples {
        let tip = p + kv * scale;
        out.push([p, tip]);
        if let Some(pt) = prev_tip {
            out.push([pt, tip]);
        }
        prev_tip = Some(tip);
    }
}

/// Computes Auto-Scale 3D normal-curvature combs along `u=0, 0.5, 1` and `v=0, 0.5, 1` isoparametric curves.
pub(crate) fn compute_surface_combs<S: ParametricSurface>(
    surf: &S,
    max_height: f64,
    out: &mut Vec<[DVec3; 2]>,
) {
    let (u0, u1) = surf.domain_u();
    let (v0, v1) = surf.domain_v();
    let steps = 28usize;
    let mut curves_data: Vec<Vec<(DVec3, DVec3, f64)>> = Vec::with_capacity(6);
    let mut max_k = 0.0_f64;

    // 3 u-iso curves (fixed v = 0, 0.5, 1) and 3 v-iso curves (fixed u = 0, 0.5, 1)
    for iso in 0..6 {
        let mut pts = Vec::with_capacity(steps + 1);
        for k in 0..=steps {
            let s = k as f64 / steps as f64;
            let (u, v, along_u) = match iso {
                0 => (u0 + (u1 - u0) * s, v0, true),
                1 => (u0 + (u1 - u0) * s, 0.5 * (v0 + v1), true),
                2 => (u0 + (u1 - u0) * s, v1, true),
                3 => (u0, v0 + (v1 - v0) * s, false),
                4 => (0.5 * (u0 + u1), v0 + (v1 - v0) * s, false),
                _ => (u1, v0 + (v1 - v0) * s, false),
            };
            let e = surf.evaluate(u, v);
            let n = e.normal().unwrap_or(DVec3::Z);
            let kn = if along_u {
                let d2 = e.du.length_squared();
                if d2 > 1e-12 { e.duu.dot(n) / d2 } else { 0.0 }
            } else {
                let d2 = e.dv.length_squared();
                if d2 > 1e-12 { e.dvv.dot(n) / d2 } else { 0.0 }
            };
            let kn = if kn.is_finite() { kn } else { 0.0 };
            max_k = max_k.max(kn.abs());
            pts.push((e.point, n, kn));
        }
        curves_data.push(pts);
    }
    if max_k < 1e-6 {
        return;
    }
    let scale = max_height / max_k;
    for curve_pts in curves_data {
        let mut prev_tip: Option<DVec3> = None;
        for (p, n, kn) in curve_pts {
            let tip = p + n * (kn * scale);
            out.push([p, tip]);
            if let Some(pt) = prev_tip {
                out.push([pt, tip]);
            }
            prev_tip = Some(tip);
        }
    }
}

/// Control points of a surface, and the lines between them.
pub(crate) fn control_net(s: &NurbsSurface) -> (Vec<DVec3>, Vec<[DVec3; 2]>) {
    let points: Vec<DVec3> = s
        .control_points_hom()
        .iter()
        .map(|h| h.truncate() / h.w)
        .collect();
    let mut lines = Vec::new();
    for i in 0..s.nu() {
        for j in 0..s.nv() {
            let at = i * s.nv() + j;
            if i + 1 < s.nu() {
                lines.push([points[at], points[at + s.nv()]]);
            }
            if j + 1 < s.nv() {
                lines.push([points[at], points[at + 1]]);
            }
        }
    }
    (points, lines)
}
