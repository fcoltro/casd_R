//! Tangent, curvature and torsion of curves.

use kernel_geom::CurveEval;
use kernel_math::DVec3;

/// Analytical Frenet-Serret differential invariants of a 3D curve at a point.
#[derive(Debug, Clone, Copy)]
pub struct CurveDiffGeom {
    pub point: DVec3,
    pub tangent: DVec3,
    pub normal: DVec3,
    pub binormal: DVec3,
    pub curvature: f64,
    pub torsion: f64,
    pub curvature_rate_ds: f64,
}

/// Evaluates exact curvature, torsion, Frenet frame, and arc-length curvature rate `dκ/ds`.
pub fn analyze_curve_eval(eval: &CurveEval) -> CurveDiffGeom {
    let v2 = eval.d1.length_squared();
    if v2 < 1e-28 {
        return CurveDiffGeom {
            point: eval.point,
            tangent: DVec3::X,
            normal: DVec3::Y,
            binormal: DVec3::Z,
            curvature: 0.0,
            torsion: 0.0,
            curvature_rate_ds: 0.0,
        };
    }
    let v = v2.sqrt();
    let v3 = v2 * v;
    let v4 = v2 * v2;
    let v5 = v4 * v;
    let v7 = v5 * v2;

    let tangent = eval.d1 / v;
    let d2_dot_d1 = eval.d2.dot(eval.d1);
    let kappa_vec = eval.d2 / v2 - (d2_dot_d1 / v4) * eval.d1;
    let curvature = kappa_vec.length();

    let cross = eval.d1.cross(eval.d2);
    let cross_sq = cross.length_squared();

    let (normal, binormal, torsion) = if curvature > 1e-13 && cross_sq > 1e-26 {
        let n = kappa_vec / curvature;
        let b = tangent.cross(n);
        let tau = cross.dot(eval.d3) / cross_sq;
        (n, b, tau)
    } else {
        (DVec3::ZERO, DVec3::ZERO, 0.0)
    };

    let dkappa_ds = eval.d3 / v3 - (3.0 * d2_dot_d1 / v5) * eval.d2
        + ((4.0 * d2_dot_d1 * d2_dot_d1 - v2 * (eval.d3.dot(eval.d1) + eval.d2.length_squared()))
            / v7)
            * eval.d1;

    // Scalar rate of change of curvature: dκ/ds = (dκ_vec/ds) · N
    let curvature_rate_ds = if curvature > 1e-13 {
        dkappa_ds.dot(normal)
    } else {
        0.0
    };

    CurveDiffGeom {
        point: eval.point,
        tangent,
        normal,
        binormal,
        curvature,
        torsion,
        curvature_rate_ds,
    }
}

/// Single sample along a Class-A curvature comb.
#[derive(Debug, Clone, Copy)]
pub struct CurvatureCombSample {
    pub t: f64,
    pub point: DVec3,
    pub comb_tip: DVec3,
    pub curvature: f64,
    pub torsion: f64,
    pub curvature_rate_ds: f64,
}
