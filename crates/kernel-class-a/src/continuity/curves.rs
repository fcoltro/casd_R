//! Continuity of two curves.

use kernel_geom::numeric::angle_deg;
use kernel_geom::{CurveEnd, CurveEval, ParametricCurve};
use kernel_math::DVec3;

use crate::continuity::order::Continuity;

/// Computes exact curvature vector `κ` and arc-length derivative `dκ/ds` (3D G3 invariant)
/// from a `CurveEval`. If `flip_direction` is true, evaluates along reversed parameterization.
pub fn curve_invariants(eval: &CurveEval, flip_direction: bool) -> (DVec3, DVec3, DVec3) {
    let d1 = if flip_direction { -eval.d1 } else { eval.d1 };
    let d2 = eval.d2;
    let d3 = if flip_direction { -eval.d3 } else { eval.d3 };

    let v2 = d1.length_squared();
    if v2 < 1e-28 {
        return (DVec3::ZERO, DVec3::ZERO, DVec3::ZERO);
    }
    let v = v2.sqrt();
    let v3 = v2 * v;
    let v4 = v2 * v2;
    let v5 = v4 * v;
    let v7 = v5 * v2;

    let tangent = d1 / v;
    let d2_dot_d1 = d2.dot(d1);
    let kappa = d2 / v2 - (d2_dot_d1 / v4) * d1;

    let dkappa_ds = d3 / v3 - (3.0 * d2_dot_d1 / v5) * d2
        + ((4.0 * d2_dot_d1 * d2_dot_d1 - v2 * (d3.dot(d1) + d2.length_squared())) / v7) * d1;

    (tangent, kappa, dkappa_ds)
}

/// Exact geometric continuity report at a curve-to-curve junction.
#[derive(Debug, Clone, Copy)]
pub struct CurveContinuityReport {
    pub position_gap: f64,
    pub tangent_angle_deg: f64,
    pub curvature_diff: f64,
    pub curvature_rate_diff: f64,
}

impl CurveContinuityReport {
    pub fn satisfies(&self, level: Continuity) -> bool {
        match level {
            Continuity::G0 => self.position_gap < 1e-8,
            Continuity::G1 => self.position_gap < 1e-8 && self.tangent_angle_deg < 1e-6,
            Continuity::G2 => {
                self.position_gap < 1e-8
                    && self.tangent_angle_deg < 1e-6
                    && self.curvature_diff < 1e-6
            }
            Continuity::G3 => {
                self.position_gap < 1e-8
                    && self.tangent_angle_deg < 1e-6
                    && self.curvature_diff < 1e-6
                    && self.curvature_rate_diff < 1e-5
            }
        }
    }
}

/// Measures exact G0/G1/G2/G3 continuity between `curve_a` at `end_a` and `curve_b` at `end_b`.
/// Assumes the flow goes *out* of `curve_a` at `end_a` and *into* `curve_b` at `end_b`.
pub fn measure_curve_continuity<C1: ParametricCurve, C2: ParametricCurve>(
    curve_a: &C1,
    end_a: CurveEnd,
    curve_b: &C2,
    end_b: CurveEnd,
) -> CurveContinuityReport {
    let (ta0, ta1) = curve_a.domain();
    let (tb0, tb1) = curve_b.domain();
    let ta = match end_a {
        CurveEnd::Start => ta0,
        CurveEnd::End => ta1,
    };
    let tb = match end_b {
        CurveEnd::Start => tb0,
        CurveEnd::End => tb1,
    };

    let ea = curve_a.evaluate(ta);
    let eb = curve_b.evaluate(tb);

    // Direction leaving A at end_a: forward if End, reversed if Start
    let flip_a = matches!(end_a, CurveEnd::Start);
    // Direction entering B at end_b: forward if Start, reversed if End
    let flip_b = matches!(end_b, CurveEnd::End);

    let (tan_a, kap_a, dkap_a) = curve_invariants(&ea, flip_a);
    let (tan_b, kap_b, dkap_b) = curve_invariants(&eb, flip_b);

    let position_gap = (ea.point - eb.point).length();
    let tangent_angle_deg = angle_deg(tan_a, tan_b);
    let curvature_diff = (kap_a - kap_b).length();
    let curvature_rate_diff = (dkap_a - dkap_b).length();

    CurveContinuityReport {
        position_gap,
        tangent_angle_deg,
        curvature_diff,
        curvature_rate_diff,
    }
}
