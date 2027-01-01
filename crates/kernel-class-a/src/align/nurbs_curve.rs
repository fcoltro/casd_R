//! Aligning a NURBS curve to another curve or to a surface.

use kernel_geom::numeric::angle_deg;
use kernel_geom::numeric::h_from;
use kernel_geom::numeric::h_proj;
use kernel_geom::{CurveEnd, CurveEval, GeomError, NurbsCurve, ParametricCurve};
use kernel_math::{DVec3, DVec4, bspline_basis_derivs, find_knot_span};

use crate::ClassAError;
use crate::align::rows::{
    continuity_order, smoothstep_decay, validate_common_options, validate_cross_structure,
};
use crate::continuity::curves::{CurveContinuityReport, curve_invariants};
use crate::continuity::order::Continuity;

/// Anchor on the target curve for [`align_nurbs_curve`].
#[derive(Debug, Clone, Copy, PartialEq)]
pub enum NurbsCurveTarget {
    /// Align to an endpoint of the target curve (`Start` or `End`).
    End(CurveEnd),
    /// Align to an interior or boundary parameter `t` on the target curve.
    /// When `reverse_flow` is `false`, target flow leaves in `+t`; when `true`, in `-t`.
    Parameter { t: f64, reverse_flow: bool },
}

/// Options controlling native multi-span rational [`align_nurbs_curve`].
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct NurbsCurveAlignOptions {
    pub continuity: Continuity,
    pub source_end: CurveEnd,
    pub target: NurbsCurveTarget,
    /// Smooth interior CV displacement blending (`0.0..=1.0`, default `0.0`).
    pub position_influence: f64,
    /// Optional continuity lock on the opposite end of `source` (leaves opposite CVs bitwise intact).
    pub opposite_lock: Option<Continuity>,
    /// Multiplier on the natural tangent speed ratio (`> 0.0`; `None` preserves natural ratio).
    pub tangent_scale: Option<f64>,
    /// G2 shape parameter `β₂` (default `0.0`).
    pub beta2: f64,
    /// G3 shape parameter `β₃` (default `0.0`).
    pub beta3: f64,
}

impl Default for NurbsCurveAlignOptions {
    fn default() -> Self {
        Self {
            continuity: Continuity::G2,
            source_end: CurveEnd::Start,
            target: NurbsCurveTarget::End(CurveEnd::End),
            position_influence: 0.0,
            opposite_lock: None,
            tangent_scale: None,
            beta2: 0.0,
            beta3: 0.0,
        }
    }
}

/// Result of [`align_nurbs_curve`].
#[derive(Debug, Clone)]
pub struct NurbsCurveAlignResult {
    pub curve: NurbsCurve,
    pub report: CurveContinuityReport,
    /// Largest Euclidean CV displacement applied to `source`.
    pub max_cv_displacement: f64,
}

/// Validates that `knots` is clamped at the start `u_0 = ... = u_p` with a non-degenerate first
/// span, and returns the lower-triangular derivative table `ders[k][r] = N_r^{(k)}(u_p)` for
/// `0 <= k <= max_d` and `0 <= r <= p`.
pub(super) fn clamped_start_deriv_table(
    n_ctrl: usize,
    deg: usize,
    knots: &[f64],
    max_d: usize,
) -> Result<Vec<Vec<f64>>, ClassAError> {
    let t0 = knots[deg];
    let t1 = knots[n_ctrl];
    let span = (t1 - t0).abs().max(1e-300);
    let tol = 1e-12 * span;
    if knots[..=deg].iter().any(|&k| (k - t0).abs() > tol) {
        return Err(ClassAError::Geom(GeomError::InvalidParameter(
            "alignment requires a clamped knot vector at the aligned boundary",
        )));
    }
    if knots[deg + 1] <= t0 + 1e-14 * span {
        return Err(ClassAError::Geom(GeomError::InvalidParameter(
            "degenerate boundary knot span at the aligned end",
        )));
    }
    let span_idx = find_knot_span(n_ctrl, deg, t0, knots);
    let ders = bspline_basis_derivs(span_idx, t0, deg, max_d, knots);
    for (k, row) in ders.iter().enumerate().take(max_d + 1) {
        if !row[k].is_finite() || row[k].abs() <= 1e-15 {
            return Err(ClassAError::Geom(GeomError::InvalidParameter(
                "singular boundary B-spline derivative matrix",
            )));
        }
    }
    Ok(ders)
}

/// Alias **Align Curve** for native multi-span rational [`NurbsCurve`] (`G0`–`G3`).
///
/// Strictly preserves `source`'s exact degree, knot vector, span count, and rational weights
/// (Explicit Control). Supports endpoint or arbitrary target parameter `t`, smooth interior CV
/// blending via `position_influence`, and `opposite_lock` to keep the opposite end bitwise intact.
pub fn align_nurbs_curve(
    target: &NurbsCurve,
    source: &NurbsCurve,
    options: &NurbsCurveAlignOptions,
) -> Result<NurbsCurveAlignResult, ClassAError> {
    let scale = validate_common_options(
        options.position_influence,
        options.tangent_scale,
        options.beta2,
        options.beta3,
    )?;
    let n = source.control_points_hom().len();
    let p = source.degree();
    let (k_src, k_opp) = validate_cross_structure(p, n, options.continuity, options.opposite_lock)?;

    // Resolve target parameter & outgoing derivatives.
    let (td0, td1) = target.domain();
    let t_span = (td1 - td0).abs().max(1e-300);
    let (t_tgt, flip_tgt) = match options.target {
        NurbsCurveTarget::End(CurveEnd::End) => (td1, false),
        NurbsCurveTarget::End(CurveEnd::Start) => (td0, true),
        NurbsCurveTarget::Parameter { t, reverse_flow } => {
            if !t.is_finite() || t < td0 - 1e-9 * t_span || t > td1 + 1e-9 * t_span {
                return Err(ClassAError::Geom(GeomError::InvalidParameter(
                    "target parameter t lies outside target curve domain",
                )));
            }
            (t.clamp(td0, td1), reverse_flow)
        }
    };
    let ea_raw = target.evaluate(t_tgt);
    let ea = if flip_tgt {
        CurveEval {
            point: ea_raw.point,
            d1: -ea_raw.d1,
            d2: ea_raw.d2,
            d3: -ea_raw.d3,
        }
    } else {
        ea_raw
    };
    let speed_a = ea.d1.length();
    if options.continuity >= Continuity::G1 && (!speed_a.is_finite() || speed_a < 1e-12) {
        return Err(ClassAError::DegenerateTangent);
    }

    // Build canonical knot vector & homogeneous CPs where aligned end is Start (`i = 0`).
    let (sd0, sd1) = source.domain();
    let rev_src = matches!(options.source_end, CurveEnd::End);
    let canon_knots: Vec<f64> = if rev_src {
        source
            .knots()
            .iter()
            .rev()
            .map(|&k| sd0 + sd1 - k)
            .collect()
    } else {
        source.knots().to_vec()
    };
    let mut canon_hom: Vec<DVec4> = if rev_src {
        source.control_points_hom().iter().rev().copied().collect()
    } else {
        source.control_points_hom().to_vec()
    };

    let order = continuity_order(options.continuity);
    let ders = clamped_start_deriv_table(n, p, &canon_knots, order)?;

    let eb_orig = {
        let e = source.evaluate(if rev_src { sd1 } else { sd0 });
        if rev_src { -e.d1 } else { e.d1 }
    };
    let natural_beta1 = if speed_a > 1e-12 {
        (eb_orig.length() / speed_a).max(0.1)
    } else {
        1.0
    };
    let beta1 = natural_beta1 * scale;
    let beta2 = options.beta2;
    let beta3 = options.beta3;

    // Desired Cartesian derivatives C_0..=C_3 at canonical Start.
    let c = [
        ea.point,
        beta1 * ea.d1,
        (beta1 * beta1) * ea.d2 + beta2 * ea.d1,
        (beta1 * beta1 * beta1) * ea.d3 + (3.0 * beta1 * beta2) * ea.d2 + beta3 * ea.d1,
    ];

    // Exact weight derivatives W_k = Σ_{r=0}^k ders[k][r] * w_r (weights strictly preserved).
    let mut big_w = [0.0_f64; 4];
    for (k, w_slot) in big_w.iter_mut().enumerate().take(order + 1) {
        let mut acc = 0.0;
        for r in 0..=k {
            acc += ders[k][r] * canon_hom[r].w;
        }
        *w_slot = acc;
    }

    const BINOM: [[f64; 4]; 4] = [
        [1.0, 0.0, 0.0, 0.0],
        [1.0, 1.0, 0.0, 0.0],
        [1.0, 2.0, 1.0, 0.0],
        [1.0, 3.0, 3.0, 1.0],
    ];

    let anchor_orig = h_proj(canon_hom[k_src - 1]);
    let mut q_solved = [DVec3::ZERO; 4];
    for k in 0..=order {
        let mut a_k = DVec3::ZERO;
        for m in 0..=k {
            a_k += BINOM[k][m] * big_w[k - m] * c[m];
        }
        let mut lower = DVec3::ZERO;
        for r in 0..k {
            lower += ders[k][r] * q_solved[r];
        }
        let q_k = (a_k - lower) / ders[k][k];
        q_solved[k] = q_k;
        let w = canon_hom[k].w;
        canon_hom[k] = DVec4::new(q_k.x, q_k.y, q_k.z, w);
    }

    // Apply Position Influence across free interior CVs `k_src..(n - k_opp)`.
    let free_start = k_src;
    let free_end = n - k_opp;
    if options.position_influence > 0.0 && free_start < free_end {
        let delta = h_proj(canon_hom[k_src - 1]) - anchor_orig;
        let denom = (free_end - (k_src - 1)) as f64;
        for (i, slot) in canon_hom
            .iter_mut()
            .enumerate()
            .take(free_end)
            .skip(free_start)
        {
            let s = (i - (k_src - 1)) as f64 / denom;
            let blend = options.position_influence * smoothstep_decay(s);
            let p_new = h_proj(*slot) + delta * blend;
            *slot = h_from(p_new, slot.w);
        }
    }

    // Write back into a clone of `source` preserving knots and weights bitwise.
    let mut out = source.clone();
    let dst = out.control_points_hom_mut();
    let mut max_disp = 0.0_f64;
    for (ci, &h_new) in canon_hom.iter().enumerate() {
        let oi = if rev_src { n - 1 - ci } else { ci };
        let h_orig = dst[oi];
        let p_new = h_proj(h_new);
        let disp = (p_new - h_proj(h_orig)).length();
        if disp > 0.0 {
            max_disp = max_disp.max(disp);
            dst[oi] = h_from(p_new, h_orig.w);
        }
    }

    // Certify continuity report directly at the aligned junction.
    let eb_aligned_raw = out.evaluate(if rev_src { sd1 } else { sd0 });
    let (tan_a, kap_a, dkap_a) = curve_invariants(&ea, false);
    let (tan_b, kap_b, dkap_b) = curve_invariants(&eb_aligned_raw, rev_src);
    let report = CurveContinuityReport {
        position_gap: (ea.point - eb_aligned_raw.point).length(),
        tangent_angle_deg: angle_deg(tan_a, tan_b),
        curvature_diff: (kap_a - kap_b).length(),
        curvature_rate_diff: (dkap_a - dkap_b).length(),
    };

    Ok(NurbsCurveAlignResult {
        curve: out,
        report,
        max_cv_displacement: max_disp,
    })
}
