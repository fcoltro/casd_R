//! Curvature and normals of surfaces, also where the derivatives vanish.

use kernel_math::DVec3;

use crate::traits::{GeomError, ParametricSurface, SurfaceEval};

#[inline]
pub(super) fn angle_deg(a: DVec3, b: DVec3) -> f64 {
    a.cross(b).length().atan2(a.dot(b)).to_degrees()
}

#[inline]
pub(super) fn unoriented_angle_deg(a: DVec3, b: DVec3) -> f64 {
    a.cross(b).length().atan2(a.dot(b).abs()).to_degrees()
}

/// Principal curvatures `(κ₁, κ₂)`, `κ₁ >= κ₂`, signed w.r.t. the unit normal `du × dv`, computed from
/// the First & Second Fundamental Forms through the symmetric shape operator expressed in the
/// orthonormal tangent frame `(e₁ = du/|du|, e₂)` (no `H² − K` cancellation: umbilics are exact).
/// Returns `None` at singular/degenerate points or collapsed parametric poles.
pub fn principal_curvatures(e: &SurfaceEval) -> Option<(f64, f64)> {
    let a = e.du.length();
    let dv_len = e.dv.length();
    let nvec = e.du.cross(e.dv);
    let nl = nvec.length();
    if !a.is_finite()
        || a <= 1e-300
        || !dv_len.is_finite()
        || dv_len <= 1e-300
        || a <= 1e-10 * dv_len
        || dv_len <= 1e-10 * a
        || !nl.is_finite()
        || nl <= 1e-300
        || nl <= 1e-12 * a * dv_len
    {
        return None;
    }
    let nh = nvec / nl;
    // Guard against collapsed coordinate poles (e.g. sphere poles / cone apex) where `|du|` or
    // `|dv|` vanishes while the tangential component of `duv` stays O(R), amplifying roundoff in
    // `duu / |du|²` as O(eps / v²).
    let duv_tan = (e.duv - nh * e.duv.dot(nh)).length();
    if a <= 1e-3 * duv_tan || dv_len <= 1e-3 * duv_tan {
        return None;
    }
    let e1 = e.du / a;
    let alpha = e.dv.dot(e1);
    let beta = nl / a;
    let l2 = nh.dot(e.duu);
    let m2 = nh.dot(e.duv);
    let n2 = nh.dot(e.dvv);
    // J⁻¹ = [[p, q], [0, r]] maps orthonormal-frame coordinates to parameter increments.
    let p = 1.0 / a;
    let q = -alpha / (a * beta);
    let r = 1.0 / beta;
    let s11 = l2 * p * p;
    let s12 = p * (l2 * q + m2 * r);
    let s22 = l2 * q * q + 2.0 * m2 * q * r + n2 * r * r;
    let mean = 0.5 * (s11 + s22);
    let rad = (0.5 * (s11 - s22)).hypot(s12);
    if !mean.is_finite() || !rad.is_finite() {
        return None;
    }
    Some((mean + rad, mean - rad))
}

/// Minimum principal radius of curvature `R_min = 1 / max |κ_i|` over the whole surface, located by
/// a `samples_per_dir × samples_per_dir` grid search followed by a shrinking pattern-search refinement
/// of the worst point. Returns `f64::INFINITY` for a developable-flat (plane) surface.
pub fn min_principal_radius<S: ParametricSurface + ?Sized>(
    surface: &S,
    samples_per_dir: usize,
) -> f64 {
    let m = samples_per_dir.max(3);
    let (u0, u1) = surface.domain_u();
    let (v0, v1) = surface.domain_v();
    let kabs = |u: f64, v: f64| -> f64 {
        principal_curvatures(&surface.evaluate(u, v))
            .map(|(a, b)| a.abs().max(b.abs()))
            .unwrap_or(0.0)
    };
    let mut best = (0.0_f64, 0.5 * (u0 + u1), 0.5 * (v0 + v1));
    for iu in 0..m {
        let u = u0 + (u1 - u0) * (iu as f64) / ((m - 1) as f64);
        for iv in 0..m {
            let v = v0 + (v1 - v0) * (iv as f64) / ((m - 1) as f64);
            let k = kabs(u, v);
            if k > best.0 {
                best = (k, u, v);
            }
        }
    }
    let mut step_u = (u1 - u0) / ((m - 1) as f64);
    let mut step_v = (v1 - v0) / ((m - 1) as f64);
    let min_step_u = 1e-13 * (u1 - u0).abs().max(1e-300);
    let min_step_v = 1e-13 * (v1 - v0).abs().max(1e-300);
    for _ in 0..200 {
        if step_u < min_step_u && step_v < min_step_v {
            break;
        }
        let mut improved = false;
        for (du, dv) in [
            (1.0, 0.0),
            (-1.0, 0.0),
            (0.0, 1.0),
            (0.0, -1.0),
            (1.0, 1.0),
            (1.0, -1.0),
            (-1.0, 1.0),
            (-1.0, -1.0),
        ] {
            let u = (best.1 + du * step_u).clamp(u0, u1);
            let v = (best.2 + dv * step_v).clamp(v0, v1);
            let k = kabs(u, v);
            if k > best.0 * (1.0 + 1e-15) {
                best = (k, u, v);
                improved = true;
            }
        }
        if !improved {
            step_u *= 0.5;
            step_v *= 0.5;
        }
    }
    if best.0 > 1e-300 {
        1.0 / best.0
    } else {
        f64::INFINITY
    }
}

/// Unit normal with exact first-order limits on degenerate (pole/collapsed) edges.
pub(super) fn robust_normal<S: ParametricSurface + ?Sized>(s: &S, u: f64, v: f64) -> Option<DVec3> {
    let e = s.evaluate(u, v);
    let n = e.du.cross(e.dv);
    let du_len = e.du.length();
    let dv_len = e.dv.length();
    if du_len > 1e-10 * dv_len
        && dv_len > 1e-10 * du_len
        && n.length() > 1e-12 * du_len * dv_len
        && n.length() > 1e-300
    {
        return Some(n.normalize());
    }
    let (u0, u1) = s.domain_u();
    let (v0, v1) = s.domain_v();
    if du_len <= 1e-10 * dv_len {
        // `du ≈ (v − v_edge) · duv` near a collapsed `v = const` row.
        let sgn = if v - v0 <= v1 - v { 1.0 } else { -1.0 };
        let n = e.duv.cross(e.dv) * sgn;
        if n.length() > 1e-12 * e.duv.length() * dv_len && n.length() > 1e-300 {
            return Some(n.normalize());
        }
    } else if dv_len <= 1e-10 * du_len {
        let sgn = if u - u0 <= u1 - u { 1.0 } else { -1.0 };
        let n = e.du.cross(e.duv) * sgn;
        if n.length() > 1e-12 * e.duv.length() * du_len && n.length() > 1e-300 {
            return Some(n.normalize());
        }
    }
    let (uc, vc) = (0.5 * (u0 + u1), 0.5 * (v0 + v1));
    for k in [1e-9, 1e-7, 1e-5, 1e-3] {
        let ee = s.evaluate(u + (uc - u) * k, v + (vc - v) * k);
        if let Some(n) = ee.normal() {
            return Some(n);
        }
    }
    None
}

pub(super) fn no_normal() -> GeomError {
    GeomError::InvalidParameter("surface normal is undefined (degenerate surface point)")
}
