//! Aligning an edge of a NURBS surface to an edge of another one.

use kernel_geom::numeric::linspace;
use kernel_geom::numeric::span_samples;
use kernel_geom::numeric::unoriented_angle_deg;
use kernel_geom::surfaces::curvature::robust_normal;
use kernel_geom::{CurveEval, EdgeSide, NurbsSurface, ParametricSurface, SurfaceEval};

use crate::ClassAError;
use crate::align::on_surface::eval_surface_edge_inward_norm;
use crate::align::rows::{
    CanonicalSurface, continuity_order, dupin_curvature_diff, validate_common_options,
    validate_cross_structure, validate_sub_range,
};
use crate::continuity::curves::curve_invariants;
use crate::continuity::order::Continuity;

/// Options controlling native multi-span rational [`align_nurbs_surface`].
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct NurbsSurfaceAlignOptions {
    pub continuity: Continuity,
    pub source_edge: EdgeSide,
    pub target_edge: EdgeSide,
    /// Reverse the target seam direction when pairing stations along the edge.
    pub flip_target: bool,
    /// Optional parameter sub-range `(t0, t1)` along `target_edge` for Partial / Skew alignment.
    pub target_range: Option<(f64, f64)>,
    /// Smooth interior CV displacement blending across free CV rows (`0.0..=1.0`, default `0.0`).
    pub position_influence: f64,
    /// Optional continuity lock on the opposite edge of `source` (leaves opposite CV rows bitwise intact).
    pub opposite_lock: Option<Continuity>,
    /// Multiplier on the natural cross-tangent speed ratio (`> 0.0`).
    pub tangent_scale: Option<f64>,
    /// G2 cross-boundary shape parameter `β₂` (default `0.0`).
    pub beta2: f64,
    /// G3 cross-boundary shape parameter `β₃` (default `0.0`).
    pub beta3: f64,
}

impl Default for NurbsSurfaceAlignOptions {
    fn default() -> Self {
        Self {
            continuity: Continuity::G2,
            source_edge: EdgeSide::U0,
            target_edge: EdgeSide::U1,
            flip_target: false,
            target_range: None,
            position_influence: 0.0,
            opposite_lock: None,
            tangent_scale: None,
            beta2: 0.0,
            beta3: 0.0,
        }
    }
}

/// Result of [`align_nurbs_surface`], [`align_surface_to_cos`], and [`align_surface_symmetry`].
#[derive(Debug, Clone)]
pub struct NurbsSurfaceAlignResult {
    pub surface: NurbsSurface,
    pub max_position_gap: f64,
    pub max_normal_angle_deg: f64,
    /// Worst-case curvature mismatch across the seam (including Dupin-indicatrix normal curvature).
    pub max_curvature_diff: f64,
    /// Worst-case `G3` cross-curvature rate (`dκ/ds`) mismatch (`0.0` for CoS alignment).
    pub max_curvature_rate_diff: f64,
    /// Largest Euclidean CV displacement applied to `source`.
    pub max_cv_displacement: f64,
}

/// Evaluates outgoing cross-boundary derivatives `(P, A1, A2, A3)` and full `SurfaceEval` of
/// `surface` at edge `edge` and edge parameter `t_edge`.
fn eval_surface_edge_outgoing(
    surface: &NurbsSurface,
    edge: EdgeSide,
    t_edge: f64,
) -> (CurveEval, SurfaceEval, (f64, f64)) {
    let (u0, u1) = surface.domain_u();
    let (v0, v1) = surface.domain_v();
    let (u, v) = match edge {
        EdgeSide::U0 => (u0, t_edge.clamp(v0, v1)),
        EdgeSide::U1 => (u1, t_edge.clamp(v0, v1)),
        EdgeSide::V0 => (t_edge.clamp(u0, u1), v0),
        EdgeSide::V1 => (t_edge.clamp(u0, u1), v1),
    };
    let e = surface.evaluate(u, v);
    let ce = match edge {
        EdgeSide::U1 => CurveEval {
            point: e.point,
            d1: e.du,
            d2: e.duu,
            d3: e.duuu,
        },
        EdgeSide::U0 => CurveEval {
            point: e.point,
            d1: -e.du,
            d2: e.duu,
            d3: -e.duuu,
        },
        EdgeSide::V1 => CurveEval {
            point: e.point,
            d1: e.dv,
            d2: e.dvv,
            d3: e.dvvv,
        },
        EdgeSide::V0 => CurveEval {
            point: e.point,
            d1: -e.dv,
            d2: e.dvv,
            d3: -e.dvvv,
        },
    };
    (ce, e, (u, v))
}

/// Alias **Align Surface (Edge-to-Edge)** for native multi-span rational [`NurbsSurface`] (`G0`–`G3`).
///
/// Strictly preserves `source`'s exact `(deg_u, deg_v, knots_u, knots_v)` and rational weights.
/// Supports Partial / Skew sub-range alignment (`target_range`), smooth interior CV blending
/// (`position_influence`), and `opposite_lock`.
pub fn align_nurbs_surface(
    target: &NurbsSurface,
    source: &NurbsSurface,
    options: &NurbsSurfaceAlignOptions,
) -> Result<NurbsSurfaceAlignResult, ClassAError> {
    let scale = validate_common_options(
        options.position_influence,
        options.tangent_scale,
        options.beta2,
        options.beta3,
    )?;
    let mut canon = CanonicalSurface::from_source(source, options.source_edge);
    let order = continuity_order(options.continuity);
    let _ = validate_cross_structure(
        canon.deg_u,
        canon.nu,
        options.continuity,
        options.opposite_lock,
    )?;

    let tgt_edge_dom = match options.target_edge {
        EdgeSide::U0 | EdgeSide::U1 => target.domain_v(),
        EdgeSide::V0 | EdgeSide::V1 => target.domain_u(),
    };
    let (r0, r1) = validate_sub_range(tgt_edge_dom, options.target_range)?;

    let (v0, v1) = (canon.knots_v[canon.deg_v], canon.knots_v[canon.nv]);
    let v_span = (v1 - v0).abs().max(1e-300);
    let canon_orig_surf = canon.to_nurbs()?;
    let (u0, _) = canon_orig_surf.domain_u();

    // Estimate uniform scalar β₁ from mean cross-boundary derivative magnitudes along the seam.
    let probes = linspace(v0, v1, 17);
    let mut sum_a = 0.0;
    let mut sum_b = 0.0;
    for &v in &probes {
        let s = (v - v0) / v_span;
        let s_t = if options.flip_target { 1.0 - s } else { s };
        let t_tgt = r0 + s_t * (r1 - r0);
        let (ce_a, _, _) = eval_surface_edge_outgoing(target, options.target_edge, t_tgt);
        sum_a += ce_a.d1.length();
        sum_b += canon_orig_surf.evaluate(u0, v).du.length();
    }
    let mean_a = sum_a / (probes.len() as f64);
    let mean_b = sum_b / (probes.len() as f64);
    if options.continuity >= Continuity::G1 && (!mean_a.is_finite() || mean_a < 1e-12) {
        return Err(ClassAError::DegenerateTangent);
    }
    let natural_beta1 = if mean_a > 1e-12 {
        (mean_b / mean_a).max(0.1)
    } else {
        1.0
    };
    let beta1 = natural_beta1 * scale;
    let beta2 = options.beta2;
    let beta3 = options.beta3;

    // Sample target cross-boundary derivatives on every knot span of `canon.knots_v`.
    let params_v = span_samples(
        &canon.knots_v,
        canon.deg_v,
        canon.nv,
        (2 * canon.deg_v + 4).max(12),
    );
    let mut targets = vec![Vec::with_capacity(params_v.len()); order + 1];
    for &v in &params_v {
        let s = (v - v0) / v_span;
        let s_t = if options.flip_target { 1.0 - s } else { s };
        let t_tgt = r0 + s_t * (r1 - r0);
        let (ea, _, _) = eval_surface_edge_outgoing(target, options.target_edge, t_tgt);
        let c_vals = [
            ea.point,
            beta1 * ea.d1,
            (beta1 * beta1) * ea.d2 + beta2 * ea.d1,
            (beta1 * beta1 * beta1) * ea.d3 + (3.0 * beta1 * beta2) * ea.d2 + beta3 * ea.d1,
        ];
        for (k, slot) in targets.iter_mut().enumerate().take(order + 1) {
            slot.push(c_vals[k]);
        }
    }

    canon.solve_boundary_rows_and_blend(
        options.continuity,
        options.opposite_lock,
        options.position_influence,
        &params_v,
        &targets,
    )?;

    let (aligned, max_disp) = canon.apply_back(source);

    // Certify seam continuity across dense stations (respecting `target_range` and `flip_target`).
    let chk_n = (4 * canon.nv + 1).clamp(33, 129);
    let mut max_pos = 0.0_f64;
    let mut max_norm = 0.0_f64;
    let mut max_kap = 0.0_f64;
    let mut max_dkap = 0.0_f64;
    for &s in &linspace(0.0, 1.0, chk_n) {
        let s_t = if options.flip_target { 1.0 - s } else { s };
        let t_tgt = r0 + s_t * (r1 - r0);
        let (ea, sea, (tu, tv)) = eval_surface_edge_outgoing(target, options.target_edge, t_tgt);
        let (eb, seb, (su, sv)) = eval_surface_edge_inward_norm(&aligned, options.source_edge, s);
        max_pos = max_pos.max((ea.point - eb.point).length());
        if let (Some(na), Some(nb)) = (
            robust_normal(target, tu, tv),
            robust_normal(&aligned, su, sv),
        ) {
            max_norm = max_norm.max(unoriented_angle_deg(na, nb));
            max_kap = max_kap.max(dupin_curvature_diff(&sea, &seb, na));
        }
        let (_, ka, dka) = curve_invariants(&ea, false);
        let (_, kb, dkb) = curve_invariants(&eb, false);
        max_kap = max_kap.max((ka - kb).length());
        max_dkap = max_dkap.max((dka - dkb).length());
    }

    Ok(NurbsSurfaceAlignResult {
        surface: aligned,
        max_position_gap: max_pos,
        max_normal_angle_deg: max_norm,
        max_curvature_diff: max_kap,
        max_curvature_rate_diff: max_dkap,
        max_cv_displacement: max_disp,
    })
}
