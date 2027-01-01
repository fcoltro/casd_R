//! Aligning an edge of a surface to a curve that lies on another one.

use kernel_geom::numeric::linspace;
use kernel_geom::numeric::span_samples;
use kernel_geom::numeric::unoriented_angle_deg;
use kernel_geom::surfaces::curvature::robust_normal;
use kernel_geom::{
    CurveEval, EdgeSide, GeomError, NurbsCurve, NurbsSurface, ParametricCurve, ParametricSurface,
    SurfaceEval,
};
use kernel_math::DVec3;

use crate::ClassAError;
use crate::align::nurbs_surface::NurbsSurfaceAlignResult;
use crate::align::rows::{
    CanonicalSurface, continuity_order, dupin_curvature_diff, validate_common_options,
    validate_cross_structure, validate_sub_range,
};
use crate::continuity::boundary::directional_normal_curvature;
use crate::continuity::order::Continuity;

/// Options controlling Alias *Align (Project / Edge-to-CoS)* via [`align_surface_to_cos`].
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct SurfaceCosAlignOptions {
    /// Requested continuity against the target surface along the CoS (`G0`, `G1`, or `G2`).
    pub continuity: Continuity,
    pub source_edge: EdgeSide,
    /// Optional parameter sub-range `(t0, t1)` along the CoS curve.
    pub cos_range: Option<(f64, f64)>,
    /// Reverse the CoS traversal direction relative to `source_edge`.
    pub flip_cos: bool,
    /// Flip which side of the CoS the aligned surface leaves toward (default `false` auto-matches `source`).
    pub flip_cross_dir: bool,
    /// Smooth interior CV displacement blending across free CV rows (`0.0..=1.0`, default `0.0`).
    pub position_influence: f64,
    /// Optional continuity lock on the opposite edge of `source`.
    pub opposite_lock: Option<Continuity>,
    /// Multiplier on the source cross-tangent magnitude (`> 0.0`).
    pub tangent_scale: Option<f64>,
}

impl Default for SurfaceCosAlignOptions {
    fn default() -> Self {
        Self {
            continuity: Continuity::G2,
            source_edge: EdgeSide::U0,
            cos_range: None,
            flip_cos: false,
            flip_cross_dir: false,
            position_influence: 0.0,
            opposite_lock: None,
            tangent_scale: None,
        }
    }
}

/// Evaluates inward cross-boundary derivatives `(P, B1, B2, B3)` and full `SurfaceEval` of
/// `surface` at edge `edge` and normalized `s ∈ [0, 1]`.
pub(super) fn eval_surface_edge_inward_norm(
    surface: &NurbsSurface,
    edge: EdgeSide,
    s: f64,
) -> (CurveEval, SurfaceEval, (f64, f64)) {
    let (u0, u1) = surface.domain_u();
    let (v0, v1) = surface.domain_v();
    let sc = s.clamp(0.0, 1.0);
    let (u, v) = match edge {
        EdgeSide::U0 => (u0, v0 + sc * (v1 - v0)),
        EdgeSide::U1 => (u1, v0 + sc * (v1 - v0)),
        EdgeSide::V0 => (u0 + sc * (u1 - u0), v0),
        EdgeSide::V1 => (u0 + sc * (u1 - u0), v1),
    };
    let e = surface.evaluate(u, v);
    let ce = match edge {
        EdgeSide::U0 => CurveEval {
            point: e.point,
            d1: e.du,
            d2: e.duu,
            d3: e.duuu,
        },
        EdgeSide::U1 => CurveEval {
            point: e.point,
            d1: -e.du,
            d2: e.duu,
            d3: -e.duuu,
        },
        EdgeSide::V0 => CurveEval {
            point: e.point,
            d1: e.dv,
            d2: e.dvv,
            d3: e.dvvv,
        },
        EdgeSide::V1 => CurveEval {
            point: e.point,
            d1: -e.dv,
            d2: e.dvv,
            d3: -e.dvvv,
        },
    };
    (ce, e, (u, v))
}

/// Alias **Align Surface to Curve-on-Surface** (`G0`, `G1`, or `G2`).
///
/// Aligns `options.source_edge` of multi-span rational `source` directly onto `cos` lying on (or
/// projected onto) `target`, preserving `source`'s exact degree, knot vectors, and rational weights.
/// For `G1`, matches `target`'s tangent plane along the CoS; for `G2`, matches `target`'s exact
/// directional normal curvature (and hence full Dupin indicatrix via the Weingarten identity).
pub fn align_surface_to_cos(
    target: &NurbsSurface,
    cos: &NurbsCurve,
    source: &NurbsSurface,
    options: &SurfaceCosAlignOptions,
) -> Result<NurbsSurfaceAlignResult, ClassAError> {
    if options.continuity > Continuity::G2 {
        return Err(ClassAError::Geom(GeomError::InvalidParameter(
            "align_surface_to_cos supports G0, G1, or G2 continuity",
        )));
    }
    let scale =
        validate_common_options(options.position_influence, options.tangent_scale, 0.0, 0.0)?;
    let mut canon = CanonicalSurface::from_source(source, options.source_edge);
    let order = continuity_order(options.continuity);
    let _ = validate_cross_structure(
        canon.deg_u,
        canon.nu,
        options.continuity,
        options.opposite_lock,
    )?;

    let (r0, r1) = validate_sub_range(cos.domain(), options.cos_range)?;
    let (v0, v1) = (canon.knots_v[canon.deg_v], canon.knots_v[canon.nv]);
    let v_span = (v1 - v0).abs().max(1e-300);
    let canon_orig_surf = canon.to_nurbs()?;
    let (u0, u1) = canon_orig_surf.domain_u();
    let u_probe = u0 + 0.25 * (u1 - u0);

    let params_v = span_samples(
        &canon.knots_v,
        canon.deg_v,
        canon.nv,
        (2 * canon.deg_v + 4).max(12),
    );

    // Pre-sample CoS projections, target normals, and determine consistent cross-tangent side sign.
    struct CosStation {
        p_proj: DVec3,
        nt: DVec3,
        b_raw: DVec3,
        te: SurfaceEval,
    }
    let mut stations = Vec::with_capacity(params_v.len());
    let mut mean_src_speed = 0.0_f64;
    let mut side_vote = 0.0_f64;

    for &v in &params_v {
        let s = (v - v0) / v_span;
        let s_c = if options.flip_cos { 1.0 - s } else { s };
        let t_cos = r0 + s_c * (r1 - r0);
        let ce = cos.evaluate(t_cos);
        let (tu, tv, p_proj, _) = target.closest_point(ce.point);
        let te = target.evaluate(tu, tv);
        let nt = robust_normal(target, tu, tv).ok_or(ClassAError::DegenerateTangent)?;

        let tc_raw = if options.flip_cos { -ce.d1 } else { ce.d1 };
        let t_tan = tc_raw - nt * tc_raw.dot(nt);
        let t_len = t_tan.length();
        let b_raw = if options.continuity >= Continuity::G1 {
            if !t_len.is_finite() || t_len <= 1e-12 {
                return Err(ClassAError::DegenerateTangent);
            }
            nt.cross(t_tan / t_len).normalize()
        } else {
            DVec3::ZERO
        };

        let src_e = canon_orig_surf.evaluate(u0, v);
        mean_src_speed += src_e.du.length();
        let inw_hint = canon_orig_surf.evaluate(u_probe, v).point - src_e.point;
        let hint_tan = inw_hint - nt * inw_hint.dot(nt);
        side_vote += b_raw.dot(hint_tan);

        stations.push(CosStation {
            p_proj,
            nt,
            b_raw,
            te,
        });
    }
    mean_src_speed /= params_v.len() as f64;
    let sigma = mean_src_speed.max(1e-3) * scale;
    let mut cross_sign = if side_vote < 0.0 { -1.0 } else { 1.0 };
    if options.flip_cross_dir {
        cross_sign = -cross_sign;
    }

    let mut targets = vec![Vec::with_capacity(params_v.len()); order + 1];
    for st in &stations {
        targets[0].push(st.p_proj);
        if order >= 1 {
            let d_unit = cross_sign * st.b_raw;
            targets[1].push(sigma * d_unit);
            if order >= 2 {
                let kappa_n = directional_normal_curvature(&st.te, st.nt, d_unit).unwrap_or(0.0);
                targets[2].push((sigma * sigma * kappa_n) * st.nt);
            }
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

    // Certify Edge-to-CoS G0/G1/G2 metrics against `target` along the CoS.
    let chk_n = (4 * canon.nv + 1).clamp(33, 129);
    let mut max_pos = 0.0_f64;
    let mut max_norm = 0.0_f64;
    let mut max_kap = 0.0_f64;
    for &s in &linspace(0.0, 1.0, chk_n) {
        let s_c = if options.flip_cos { 1.0 - s } else { s };
        let t_cos = r0 + s_c * (r1 - r0);
        let ce = cos.evaluate(t_cos);
        let (tu, tv, p_proj, _) = target.closest_point(ce.point);
        let te = target.evaluate(tu, tv);
        let (_, seb, (su, sv)) = eval_surface_edge_inward_norm(&aligned, options.source_edge, s);
        max_pos = max_pos.max((seb.point - p_proj).length());
        if let (Some(nt), Some(ns)) = (
            robust_normal(target, tu, tv),
            robust_normal(&aligned, su, sv),
        ) {
            max_norm = max_norm.max(unoriented_angle_deg(nt, ns));
            max_kap = max_kap.max(dupin_curvature_diff(&te, &seb, nt));
        }
    }

    Ok(NurbsSurfaceAlignResult {
        surface: aligned,
        max_position_gap: max_pos,
        max_normal_angle_deg: max_norm,
        max_curvature_diff: max_kap,
        max_curvature_rate_diff: 0.0,
        max_cv_displacement: max_disp,
    })
}
