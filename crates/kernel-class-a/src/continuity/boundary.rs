//! How far a surface is from the continuity asked for at one point of its boundary.

use kernel_math::{DVec2, DVec3};

/// Evaluates normal curvature `κ_n(dir)` of a surface along unit tangent vector `dir`
/// using the exact First & Second Fundamental Forms (relative to unit normal `n_ref`).
pub fn directional_normal_curvature(
    e: &kernel_geom::SurfaceEval,
    n_ref: DVec3,
    dir: DVec3,
) -> Option<f64> {
    let e1 = e.du.dot(e.du);
    let f1 = e.du.dot(e.dv);
    let g1 = e.dv.dot(e.dv);
    let det = e1 * g1 - f1 * f1;
    if det.abs() < 1e-22 {
        return None;
    }
    let ru = e.du.dot(dir);
    let rv = e.dv.dot(dir);
    let du_c = (g1 * ru - f1 * rv) / det;
    let dv_c = (-f1 * ru + e1 * rv) / det;
    let l = e.duu.dot(n_ref);
    let m = e.duv.dot(n_ref);
    let n2 = e.dvv.dot(n_ref);
    let num = l * du_c * du_c + 2.0 * m * du_c * dv_c + n2 * dv_c * dv_c;
    let den = e1 * du_c * du_c + 2.0 * f1 * du_c * dv_c + g1 * dv_c * dv_c;
    if den > 1e-22 { Some(num / den) } else { None }
}

/// Normal components of the first three derivatives of a path lying on the surface `t`, given the
/// path's own first and second derivatives `s1` and `s2`.
///
/// A surface that crosses the boundary of `t` with derivatives `s1, s2, s3` joins it with `G1`,
/// `G2` or `G3` continuity exactly when `n · sₖ` equals these values up to that order.
pub fn path_normal_derivs(
    t: &kernel_geom::SurfaceEval,
    n: DVec3,
    s1: DVec3,
    s2: DVec3,
) -> [f64; 3] {
    let (e, f, g) = (t.du.dot(t.du), t.du.dot(t.dv), t.dv.dot(t.dv));
    let det = e * g - f * f;
    let solve = |x: DVec3| -> (f64, f64) {
        let (a, b) = (x.dot(t.du), x.dot(t.dv));
        ((g * a - f * b) / det, (e * b - f * a) / det)
    };
    let second = |a: (f64, f64), b: (f64, f64)| {
        t.duu * (a.0 * b.0) + t.duv * (a.0 * b.1 + a.1 * b.0) + t.dvv * (a.1 * b.1)
    };
    let q1 = solve(s1);
    let t11 = second(q1, q1);
    let q2 = solve(s2 - t11);
    let third = t.duuu * q1.0.powi(3)
        + t.duuv * (3.0 * q1.0 * q1.0 * q1.1)
        + t.duvv * (3.0 * q1.0 * q1.1 * q1.1)
        + t.dvvv * q1.1.powi(3)
        + second(q1, q2) * 3.0;
    [0.0, n.dot(t11), n.dot(third)]
}

/// How far a surface is from joining a target at one boundary point.
#[derive(Debug, Clone, Copy, Default)]
pub struct BoundaryMismatch {
    /// Angle between the tangent planes.
    pub normal_angle_deg: f64,
    /// Angle between the crossing direction and the target's tangent plane.
    pub cross_tangent_angle_deg: f64,
    /// Normal curvature difference along the crossing direction.
    pub cross_curvature: f64,
    /// Largest normal curvature difference over all directions.
    pub normal_curvature: f64,
    /// Difference in the rate of normal curvature along the crossing direction.
    pub curvature_rate: f64,
}

/// Compares `f`, crossed in its parameter direction `w`, with the target `t` of unit normal `n` at
/// the same point. Unlike a comparison of cross-boundary derivatives, this does not depend on how
/// either surface is parameterized.
pub fn measure_boundary_mismatch(
    f: &kernel_geom::SurfaceEval,
    w: DVec2,
    t: &kernel_geom::SurfaceEval,
    n: DVec3,
) -> BoundaryMismatch {
    let line_angle = |a: DVec3, b: DVec3| a.cross(b).length().atan2(a.dot(b).abs()).to_degrees();
    let mut out = BoundaryMismatch {
        // A surface without a normal is as far from tangent as it can be.
        normal_angle_deg: f.normal().map_or(90.0, |m| line_angle(m, n)),
        ..BoundaryMismatch::default()
    };
    let w = w.normalize();
    let s1 = f.du * w.x + f.dv * w.y;
    let speed = s1.length();
    if !(speed > 1e-9 && w.length() > 0.5) {
        return out;
    }
    let s2 = f.duu * (w.x * w.x) + f.duv * (2.0 * w.x * w.y) + f.dvv * (w.y * w.y);
    let s3 = f.duuu * w.x.powi(3)
        + f.duuv * (3.0 * w.x * w.x * w.y)
        + f.duvv * (3.0 * w.x * w.y * w.y)
        + f.dvvv * w.y.powi(3);
    let want = path_normal_derivs(t, n, s1, s2);
    out.cross_tangent_angle_deg = 90.0 - line_angle(n, s1);
    out.cross_curvature = (n.dot(s2) - want[1]).abs() / speed.powi(2);
    out.curvature_rate = (n.dot(s3) - want[2]).abs() / speed.powi(3);
    out.normal_curvature = out.cross_curvature;
    let t0 = t.du.normalize();
    let t1 = n.cross(t0);
    for a in 0..4 {
        let a = f64::from(a) * std::f64::consts::FRAC_PI_4;
        let dir = t0 * a.cos() + t1 * a.sin();
        if let (Some(x), Some(y)) = (
            directional_normal_curvature(f, n, dir),
            directional_normal_curvature(t, n, dir),
        ) {
            out.normal_curvature = out.normal_curvature.max((x - y).abs());
        }
    }
    out
}

#[cfg(test)]
mod tests {
    use kernel_geom::Axis3;

    use super::*;
    use kernel_geom::NurbsSurface;
    use kernel_geom::ParametricSurface;

    /// A curve drawn on the target must satisfy the boundary conditions exactly, whatever its
    /// speed. Its derivatives are taken by finite differences, independently of the formula.
    #[test]
    fn path_normal_derivs_match_a_curve_on_the_target() {
        let t = NurbsSurface::torus(Axis3::world(DVec3::ZERO), 3.0, 1.0).unwrap();
        let path = |s: f64| t.evaluate(0.13 + 0.3 * s - 0.2 * s * s, 0.08 + 0.2 * s + 0.4 * s * s);
        let e = path(0.0);
        let n = e.normal().unwrap();
        let h = 2e-3;
        let p: Vec<DVec3> = (-3..=3).map(|k| path(f64::from(k) * h).point).collect();
        let s1 = ((p[4] - p[2]) * 45.0 - (p[5] - p[1]) * 9.0 + (p[6] - p[0])) / (60.0 * h);
        let s2 = ((p[4] + p[2]) * 270.0 - (p[5] + p[1]) * 27.0 + (p[6] + p[0]) * 2.0
            - p[3] * 490.0)
            / (180.0 * h * h);
        let s3 = ((p[2] - p[4]) * 13.0 + (p[5] - p[1]) * 8.0 - (p[6] - p[0])) / (8.0 * h.powi(3));
        let got = path_normal_derivs(&e, n, s1, s2);
        assert!(n.dot(s1).abs() < 1e-8);
        assert!((got[1] - n.dot(s2)).abs() < 1e-6 * n.dot(s2).abs().max(1.0));
        assert!(
            n.dot(s3).abs() > 1.0,
            "the check needs a third derivative to compare"
        );
        assert!((got[2] - n.dot(s3)).abs() < 1e-3 * n.dot(s3).abs());
    }
}
