//! Mirror images, and surfaces that continue smoothly into theirs.

use kernel_geom::numeric::h_from;
use kernel_geom::numeric::h_proj;
use kernel_geom::numeric::is_finite_vec3;
use kernel_geom::numeric::linspace;
use kernel_geom::numeric::span_samples;
use kernel_geom::numeric::unoriented_angle_deg;
use kernel_geom::surfaces::curvature::robust_normal;
use kernel_geom::{CurveEval, EdgeSide, GeomError, NurbsSurface, ParametricSurface, SurfaceEval};
use kernel_math::DVec3;

use crate::ClassAError;
use crate::align::nurbs_surface::NurbsSurfaceAlignResult;
use crate::align::on_surface::eval_surface_edge_inward_norm;
use crate::align::rows::{
    CanonicalSurface, continuity_order, dupin_curvature_diff, validate_common_options,
    validate_cross_structure,
};
use crate::continuity::curves::curve_invariants;
use crate::continuity::order::Continuity;

/// Mirror symmetry plane `{(X - origin) · normal = 0}` for Alias **Symmetry Plane Alignment**.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct SymmetryPlane {
    pub origin: DVec3,
    pub normal: DVec3,
}

impl SymmetryPlane {
    /// Constructs a validated symmetry plane with unit normal.
    pub fn new(origin: DVec3, normal: DVec3) -> Result<Self, ClassAError> {
        let len = normal.length();
        if !is_finite_vec3(origin) || !is_finite_vec3(normal) || !len.is_finite() || len <= 1e-12 {
            return Err(ClassAError::Geom(GeomError::InvalidParameter(
                "symmetry plane requires finite origin and non-zero normal",
            )));
        }
        Ok(Self {
            origin,
            normal: normal / len,
        })
    }

    /// Standard automotive centerline symmetry plane `Y = 0` (`XZ` plane, normal `+Y`).
    #[inline]
    pub const fn xz() -> Self {
        Self {
            origin: DVec3::ZERO,
            normal: DVec3::Y,
        }
    }

    /// `X = 0` (`YZ` plane, normal `+X`).
    #[inline]
    pub const fn yz() -> Self {
        Self {
            origin: DVec3::ZERO,
            normal: DVec3::X,
        }
    }

    /// `Z = 0` (`XY` plane, normal `+Z`).
    #[inline]
    pub const fn xy() -> Self {
        Self {
            origin: DVec3::ZERO,
            normal: DVec3::Z,
        }
    }

    /// Validated unit normal of this symmetry plane.
    fn unit_normal(&self) -> Result<DVec3, ClassAError> {
        let len = self.normal.length();
        if !is_finite_vec3(self.origin)
            || !is_finite_vec3(self.normal)
            || !len.is_finite()
            || len <= 1e-12
        {
            return Err(ClassAError::Geom(GeomError::InvalidParameter(
                "symmetry plane requires finite origin and non-zero normal",
            )));
        }
        Ok(self.normal / len)
    }

    /// Reflects a 3D point across the symmetry plane.
    #[inline]
    pub fn reflect_point(&self, p: DVec3) -> DVec3 {
        let n = self.normal.normalize();
        p - (2.0 * (p - self.origin).dot(n)) * n
    }

    /// Reflects a 3D direction vector across the symmetry plane.
    #[inline]
    pub fn reflect_vec(&self, v: DVec3) -> DVec3 {
        let n = self.normal.normalize();
        v - (2.0 * v.dot(n)) * n
    }
}

/// Options controlling Alias **Symmetry Plane Alignment** via [`align_surface_symmetry`].
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct SurfaceSymmetryOptions {
    pub continuity: Continuity,
    pub edge: EdgeSide,
    pub plane: SymmetryPlane,
    /// Smooth interior CV displacement blending across free CV rows (`0.0..=1.0`, default `0.0`).
    pub position_influence: f64,
    /// Optional continuity lock on the opposite edge of `source`.
    pub opposite_lock: Option<Continuity>,
    /// Multiplier on the cross-boundary normal tangent magnitude (`> 0.0`).
    pub tangent_scale: Option<f64>,
}

impl Default for SurfaceSymmetryOptions {
    fn default() -> Self {
        Self {
            continuity: Continuity::G2,
            edge: EdgeSide::U0,
            plane: SymmetryPlane::xz(),
            position_influence: 0.0,
            opposite_lock: None,
            tangent_scale: None,
        }
    }
}

/// Reflects a rational [`NurbsSurface`] across `plane`, preserving exact degrees, knot vectors,
/// and rational weights.
pub fn mirror_nurbs_surface(
    surface: &NurbsSurface,
    plane: SymmetryPlane,
) -> Result<NurbsSurface, ClassAError> {
    let n = plane.unit_normal()?;
    let o = plane.origin;
    let mut out = surface.clone();
    for h in out.control_points_hom_mut() {
        let p = h_proj(*h);
        let p_ref = p - (2.0 * (p - o).dot(n)) * n;
        *h = h_from(p_ref, h.w);
    }
    Ok(out)
}

/// Alias **Symmetry Plane Alignment** (`G0`–`G3`) for native multi-span rational [`NurbsSurface`].
///
/// Enforces exact mirror symmetry across `options.plane` along `options.edge` while strictly
/// preserving `source`'s degree, knot vectors, and rational weights:
/// - `G0`: edge lies on the symmetry plane (`(S - O) · n̂ = 0`)
/// - `G1`: cross-boundary tangent is strictly perpendicular to the plane (`S_u ∥ n̂`)
/// - `G2`: second cross-derivative lies strictly in the plane (`S_uu · n̂ = 0`)
/// - `G3`: third cross-derivative is strictly perpendicular to the plane (`S_uuu ∥ n̂`, eliminating
///   all curvature-rate `dκ/ds` jumps across the mirrored centerline)
pub fn align_surface_symmetry(
    source: &NurbsSurface,
    options: &SurfaceSymmetryOptions,
) -> Result<NurbsSurfaceAlignResult, ClassAError> {
    let scale =
        validate_common_options(options.position_influence, options.tangent_scale, 0.0, 0.0)?;
    let n_hat = options.plane.unit_normal()?;
    let o = options.plane.origin;

    let mut canon = CanonicalSurface::from_source(source, options.edge);
    let order = continuity_order(options.continuity);
    let _ = validate_cross_structure(
        canon.deg_u,
        canon.nu,
        options.continuity,
        options.opposite_lock,
    )?;

    let (v0, v1) = (canon.knots_v[canon.deg_v], canon.knots_v[canon.nv]);
    let canon_orig_surf = canon.to_nurbs()?;
    let (u0, u1) = canon_orig_surf.domain_u();

    // Determine which side of the symmetry plane the surface body lies on.
    let probes = linspace(v0, v1, 17);
    let mean_side: f64 = probes
        .iter()
        .map(|&v| (canon_orig_surf.evaluate(u1, v).point - o).dot(n_hat))
        .sum::<f64>()
        / (probes.len() as f64);
    let side_sign = if mean_side.abs() > 1e-12 {
        mean_side.signum()
    } else {
        let mean_du_n: f64 = probes
            .iter()
            .map(|&v| canon_orig_surf.evaluate(u0, v).du.dot(n_hat))
            .sum::<f64>()
            / (probes.len() as f64);
        if mean_du_n < 0.0 { -1.0 } else { 1.0 }
    };

    let params_v = span_samples(
        &canon.knots_v,
        canon.deg_v,
        canon.nv,
        (2 * canon.deg_v + 4).max(12),
    );
    let evals: Vec<SurfaceEval> = params_v
        .iter()
        .map(|&v| canon_orig_surf.evaluate(u0, v))
        .collect();
    let mean_du_len = evals.iter().map(|e| e.du.length()).sum::<f64>() / (evals.len() as f64);
    let all_well_aligned = evals.iter().all(|e| {
        let len = e.du.length();
        len > 1e-12 && e.du.dot(n_hat) * side_sign >= 0.05 * len
    });

    let mut targets = vec![Vec::with_capacity(params_v.len()); order + 1];
    for e in &evals {
        // G0: orthogonal projection onto symmetry plane
        let c0 = e.point - ((e.point - o).dot(n_hat)) * n_hat;
        targets[0].push(c0);

        if order >= 1 {
            // G1: strictly normal to symmetry plane on `side_sign` side (globally smooth!)
            let mag = if all_well_aligned {
                e.du.dot(n_hat) * side_sign
            } else {
                mean_du_len.max(1e-3)
            };
            targets[1].push((side_sign * mag * scale) * n_hat);
        }
        if order >= 2 {
            // G2: second cross-derivative strictly parallel to symmetry plane (`S_uu · n̂ = 0`)
            let c2 = e.duu - e.duu.dot(n_hat) * n_hat;
            targets[2].push(c2);
        }
        if order >= 3 {
            // G3: third cross-derivative strictly perpendicular to symmetry plane (`S_uuu ∥ n̂`)
            let c3 = e.duuu.dot(n_hat) * n_hat;
            targets[3].push(c3);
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
    let mirrored = mirror_nurbs_surface(&aligned, options.plane)?;

    // Certify continuity against the exact mirrored half along `options.edge`.
    let chk_n = (4 * canon.nv + 1).clamp(33, 129);
    let mut max_pos = 0.0_f64;
    let mut max_norm = 0.0_f64;
    let mut max_kap = 0.0_f64;
    let mut max_dkap = 0.0_f64;
    for &s in &linspace(0.0, 1.0, chk_n) {
        let (eb, seb, (su, sv)) = eval_surface_edge_inward_norm(&aligned, options.edge, s);
        let (em_inw, sem, (mu, mv)) = eval_surface_edge_inward_norm(&mirrored, options.edge, s);
        // Flow leaves mirrored half across `options.edge` into `aligned` (reverse cross flow on mirrored).
        let ea = CurveEval {
            point: em_inw.point,
            d1: -em_inw.d1,
            d2: em_inw.d2,
            d3: -em_inw.d3,
        };
        max_pos = max_pos.max((ea.point - eb.point).length());
        if let (Some(na), Some(nb)) = (
            robust_normal(&mirrored, mu, mv),
            robust_normal(&aligned, su, sv),
        ) {
            max_norm = max_norm.max(unoriented_angle_deg(na, nb));
            max_kap = max_kap.max(dupin_curvature_diff(&sem, &seb, na));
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
