//! Native multi-span rational NURBS Alias AutoStudio **Align** & **Symmetry** tools:
//! - [`align_nurbs_curve`]: `G0`–`G3` curve-to-curve alignment (endpoint or interior parameter target)
//!   strictly preserving exact degree, knot vector, span count, and rational weights
//! - [`align_nurbs_surface`]: `G0`–`G3` edge-to-edge surface alignment with Partial/Skew sub-range
//!   `target_range`, `Position Influence` smooth interior CV blending, and `opposite_lock`
//! - [`align_surface_to_cos`]: Alias *Align (Project / Edge-to-CoS)* `G0`–`G2` alignment onto a
//!   Curve-on-Surface matching target surface position, tangent plane, and full Dupin-indicatrix
//!   normal curvature
//! - [`align_surface_symmetry`]: Alias *Symmetry Plane Alignment* enforcing exact `G0`–`G3` mirror
//!   continuity across an arbitrary symmetry plane (`SymmetryPlane`)
//! - [`mirror_nurbs_surface`]: exact affine mirror reflection of a rational `NurbsSurface`

use kernel_geom::{
    CurveEnd, CurveEval, EdgeSide, GeomError, NurbsCurve, NurbsSurface, ParametricCurve,
    ParametricSurface, SurfaceEval,
};
use kernel_math::{DVec3, DVec4, bspline_basis_derivs, find_knot_span, solve_spd_multi_rhs};

use crate::ClassAError;
use crate::continuity::{Continuity, CurveContinuityReport, curve_invariants};

// =====================================================================================
// Public configuration & result types
// =====================================================================================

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

// =====================================================================================
// Shared internal helpers
// =====================================================================================

#[inline]
fn is_finite_vec3(v: DVec3) -> bool {
    v.x.is_finite() && v.y.is_finite() && v.z.is_finite()
}

#[inline]
fn h_proj(h: DVec4) -> DVec3 {
    h.truncate() / h.w
}

#[inline]
fn h_from(p: DVec3, w: f64) -> DVec4 {
    DVec4::new(p.x * w, p.y * w, p.z * w, w)
}

#[inline]
fn continuity_order(c: Continuity) -> usize {
    match c {
        Continuity::G0 => 0,
        Continuity::G1 => 1,
        Continuity::G2 => 2,
        Continuity::G3 => 3,
    }
}

#[inline]
fn unit_angle_deg(a: DVec3, b: DVec3) -> f64 {
    a.cross(b).length().atan2(a.dot(b)).to_degrees()
}

#[inline]
fn unoriented_angle_deg(a: DVec3, b: DVec3) -> f64 {
    a.cross(b).length().atan2(a.dot(b).abs()).to_degrees()
}

/// Smooth S-curve falloff `1 - 3 s² + 2 s³` on `s ∈ [0, 1]`.
#[inline]
fn smoothstep_decay(s: f64) -> f64 {
    let u = s.clamp(0.0, 1.0);
    1.0 - u * u * (3.0 - 2.0 * u)
}

fn validate_common_options(
    position_influence: f64,
    tangent_scale: Option<f64>,
    beta2: f64,
    beta3: f64,
) -> Result<f64, ClassAError> {
    if !position_influence.is_finite() || !(0.0..=1.0).contains(&position_influence) {
        return Err(ClassAError::Geom(GeomError::InvalidParameter(
            "position_influence must lie in 0.0..=1.0",
        )));
    }
    let scale = tangent_scale.unwrap_or(1.0);
    if !scale.is_finite() || scale <= 0.0 {
        return Err(ClassAError::Geom(GeomError::InvalidParameter(
            "tangent_scale must be finite and strictly positive",
        )));
    }
    if !beta2.is_finite() || !beta3.is_finite() {
        return Err(ClassAError::Geom(GeomError::InvalidParameter(
            "beta2 and beta3 shape parameters must be finite",
        )));
    }
    Ok(scale)
}

fn validate_cross_structure(
    deg: usize,
    n_ctrl: usize,
    continuity: Continuity,
    opposite_lock: Option<Continuity>,
) -> Result<(usize, usize), ClassAError> {
    let order = continuity_order(continuity);
    let min_deg = order.max(1);
    if deg < min_deg {
        return Err(ClassAError::InsufficientDegree {
            continuity,
            actual: deg,
            required: min_deg,
        });
    }
    let k_src = continuity.locked_rows();
    let k_opp = opposite_lock.map_or(0, Continuity::locked_rows);
    if k_src + k_opp > n_ctrl {
        return Err(ClassAError::InsufficientDegree {
            continuity,
            actual: n_ctrl.saturating_sub(1),
            required: (k_src + k_opp).saturating_sub(1),
        });
    }
    Ok((k_src, k_opp))
}

/// Validates that `knots` is clamped at the start `u_0 = ... = u_p` with a non-degenerate first
/// span, and returns the lower-triangular derivative table `ders[k][r] = N_r^{(k)}(u_p)` for
/// `0 <= k <= max_d` and `0 <= r <= p`.
fn clamped_start_deriv_table(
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

/// Generates `per_span` samples in every non-degenerate knot span plus the right domain endpoint.
fn span_samples(knots: &[f64], deg: usize, n: usize, per_span: usize) -> Vec<f64> {
    let per = per_span.max(2);
    let spans: Vec<(f64, f64)> = knots[deg..=n]
        .windows(2)
        .filter(|w| w[1] > w[0])
        .map(|w| (w[0], w[1]))
        .collect();
    if spans.is_empty() {
        let a = knots[deg];
        let b = knots[n];
        let mut out: Vec<f64> = (0..=per)
            .map(|k| a + (b - a) * (k as f64) / (per as f64))
            .collect();
        out[per] = b;
        return out;
    }
    let mut out = Vec::with_capacity(spans.len() * per + 1);
    for &(a, b) in &spans {
        for k in 0..per {
            out.push(a + (b - a) * (k as f64) / (per as f64));
        }
    }
    out.push(knots[n]);
    out
}

fn linspace(a: f64, b: f64, n: usize) -> Vec<f64> {
    let n = n.max(2);
    let mut out: Vec<f64> = (0..n)
        .map(|k| a + (b - a) * (k as f64) / ((n - 1) as f64))
        .collect();
    out[n - 1] = b;
    out
}

/// Dense row-major B-spline basis collocation matrix `B[k, j] = M_j(v_k)` (`ns × n`).
struct BasisMatrix {
    b: Vec<f64>,
    ns: usize,
    n: usize,
}

impl BasisMatrix {
    fn new(deg: usize, knots: &[f64], n: usize, params: &[f64]) -> Self {
        let ns = params.len();
        let mut b = vec![0.0; ns * n];
        for (k, &v) in params.iter().enumerate() {
            let span = find_knot_span(n, deg, v, knots);
            let vals = bspline_basis_derivs(span, v, deg, 0, knots);
            let row = &mut b[k * n..(k + 1) * n];
            for (r, &val) in vals[0].iter().enumerate().take(deg + 1) {
                row[span - deg + r] = val;
            }
        }
        Self { b, ns, n }
    }

    #[inline]
    fn row(&self, k: usize) -> &[f64] {
        &self.b[k * self.n..(k + 1) * self.n]
    }

    fn eval_scalar(&self, k: usize, coeffs: &[f64]) -> f64 {
        self.row(k)
            .iter()
            .zip(coeffs.iter())
            .map(|(&b, &c)| b * c)
            .sum()
    }

    fn eval_vec3(&self, k: usize, ctrl: &[DVec3]) -> DVec3 {
        self.row(k)
            .iter()
            .zip(ctrl.iter())
            .filter(|(b, _)| **b != 0.0)
            .fold(DVec3::ZERO, |acc, (&b, &p)| acc + p * b)
    }

    /// Least-squares fit `min Σ_k |Σ_j B[k, j] Q_j - Y_k|²`, locking endpoints when clamped.
    fn fit_endpoint_locked(
        &self,
        targets: &[DVec3],
        lock_start: bool,
        lock_end: bool,
    ) -> Result<Vec<DVec3>, ClassAError> {
        let n = self.n;
        let mut out = vec![DVec3::ZERO; n];
        let mut locked = vec![false; n];
        if lock_start {
            out[0] = targets[0];
            locked[0] = true;
        }
        if lock_end && n > 1 {
            out[n - 1] = targets[targets.len() - 1];
            locked[n - 1] = true;
        }
        let free: Vec<usize> = (0..n).filter(|&j| !locked[j]).collect();
        if free.is_empty() {
            return Ok(out);
        }
        let mut slot = vec![usize::MAX; n];
        for (f, &j) in free.iter().enumerate() {
            slot[j] = f;
        }
        let m = free.len();
        let mut ata = vec![0.0; m * m];
        let mut atb = vec![0.0; m * 3];
        let mut nz: Vec<(usize, f64)> = Vec::with_capacity(n);
        for (k, &tg) in targets.iter().enumerate().take(self.ns) {
            let row = self.row(k);
            let mut r = tg;
            nz.clear();
            for (j, &bv) in row.iter().enumerate() {
                if bv == 0.0 {
                    continue;
                }
                if locked[j] {
                    r -= out[j] * bv;
                } else {
                    nz.push((slot[j], bv));
                }
            }
            for &(fa, ba) in &nz {
                atb[fa * 3] += ba * r.x;
                atb[fa * 3 + 1] += ba * r.y;
                atb[fa * 3 + 2] += ba * r.z;
                for &(fc, bc) in &nz {
                    ata[fa * m + fc] += ba * bc;
                }
            }
        }
        let max_diag = (0..m).map(|i| ata[i * m + i]).fold(0.0_f64, f64::max);
        let ridge = 1e-14 * max_diag.max(1e-300);
        for i in 0..m {
            ata[i * m + i] += ridge;
        }
        let sol = solve_spd_multi_rhs(m, 3, &ata, &atb).map_err(ClassAError::SolverFailed)?;
        for (f, &j) in free.iter().enumerate() {
            out[j] = DVec3::new(sol[f * 3], sol[f * 3 + 1], sol[f * 3 + 2]);
        }
        Ok(out)
    }
}

/// Evaluates surface normal curvature `κ_n(dir)` along unit tangent vector `dir` relative to `n_ref`.
fn directional_normal_curvature(e: &SurfaceEval, n_ref: DVec3, dir: DVec3) -> Option<f64> {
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

/// Pole-safe unit surface normal (falls back to L'Hôpital `duv × dv` limit at collapsed edges).
fn robust_normal(s: &NurbsSurface, u: f64, v: f64) -> Option<DVec3> {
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
        let sgn = if v - v0 <= v1 - v { 1.0 } else { -1.0 };
        let nl = e.duv.cross(e.dv) * sgn;
        if nl.length() > 1e-12 * e.duv.length() * dv_len && nl.length() > 1e-300 {
            return Some(nl.normalize());
        }
    } else if dv_len <= 1e-10 * du_len {
        let sgn = if u - u0 <= u1 - u { 1.0 } else { -1.0 };
        let nl = e.du.cross(e.duv) * sgn;
        if nl.length() > 1e-12 * e.duv.length() * du_len && nl.length() > 1e-300 {
            return Some(nl.normalize());
        }
    }
    let (uc, vc) = (0.5 * (u0 + u1), 0.5 * (v0 + v1));
    for k in [1e-9, 1e-7, 1e-5, 1e-3] {
        if let Some(nn) = s.evaluate(u + (uc - u) * k, v + (vc - v) * k).normal() {
            return Some(nn);
        }
    }
    None
}

/// Worst-case directional normal curvature difference across 4 tangent angles in `[0, π)`.
fn dupin_curvature_diff(ea: &SurfaceEval, eb: &SurfaceEval, n_ref: DVec3) -> f64 {
    let ref_v = if n_ref.x.abs() < 0.9 {
        DVec3::X
    } else {
        DVec3::Y
    };
    let t0 = ref_v.cross(n_ref).normalize();
    let t1 = n_ref.cross(t0);
    let mut max_diff = 0.0_f64;
    for k in 0..4 {
        let ang = (k as f64) * std::f64::consts::FRAC_PI_4;
        let dir = ang.cos() * t0 + ang.sin() * t1;
        if let (Some(ka), Some(kb)) = (
            directional_normal_curvature(ea, n_ref, dir),
            directional_normal_curvature(eb, n_ref, dir),
        ) {
            max_diff = max_diff.max((ka - kb).abs());
        }
    }
    max_diff
}

/// Canonical view of a `NurbsSurface` with `source_edge` mapped to `U0` (`i = 0`), preserving
/// the seam edge's original increasing parameter orientation (`j = 0..nv`).
struct CanonicalSurface {
    deg_u: usize,
    deg_v: usize,
    knots_u: Vec<f64>,
    knots_v: Vec<f64>,
    nu: usize,
    nv: usize,
    /// Row-major `nu × nv` homogeneous control points `(w*x, w*y, w*z, w)`.
    hom: Vec<DVec4>,
    edge: EdgeSide,
    orig_nu: usize,
    orig_nv: usize,
}

impl CanonicalSurface {
    fn from_source(source: &NurbsSurface, edge: EdgeSide) -> Self {
        let orig_nu = source.nu();
        let orig_nv = source.nv();
        let (u0, u1) = source.domain_u();
        let (v0, v1) = source.domain_v();
        let (deg_u, deg_v, knots_u, knots_v, nu, nv) = match edge {
            EdgeSide::U0 => (
                source.deg_u(),
                source.deg_v(),
                source.knots_u().to_vec(),
                source.knots_v().to_vec(),
                orig_nu,
                orig_nv,
            ),
            EdgeSide::U1 => (
                source.deg_u(),
                source.deg_v(),
                source.knots_u().iter().rev().map(|&k| u0 + u1 - k).collect(),
                source.knots_v().to_vec(),
                orig_nu,
                orig_nv,
            ),
            EdgeSide::V0 => (
                source.deg_v(),
                source.deg_u(),
                source.knots_v().to_vec(),
                source.knots_u().to_vec(),
                orig_nv,
                orig_nu,
            ),
            EdgeSide::V1 => (
                source.deg_v(),
                source.deg_u(),
                source.knots_v().iter().rev().map(|&k| v0 + v1 - k).collect(),
                source.knots_u().to_vec(),
                orig_nv,
                orig_nu,
            ),
        };
        let mut hom = vec![DVec4::ZERO; nu * nv];
        for i in 0..nu {
            for j in 0..nv {
                let (oi, oj) = Self::map_to_orig(edge, i, j, orig_nu, orig_nv);
                hom[i * nv + j] = source.cp_hom(oi, oj);
            }
        }
        Self {
            deg_u,
            deg_v,
            knots_u,
            knots_v,
            nu,
            nv,
            hom,
            edge,
            orig_nu,
            orig_nv,
        }
    }

    #[inline]
    fn map_to_orig(
        edge: EdgeSide,
        i: usize,
        j: usize,
        orig_nu: usize,
        orig_nv: usize,
    ) -> (usize, usize) {
        match edge {
            EdgeSide::U0 => (i, j),
            EdgeSide::U1 => (orig_nu - 1 - i, j),
            EdgeSide::V0 => (j, i),
            EdgeSide::V1 => (j, orig_nv - 1 - i),
        }
    }

    fn to_nurbs(&self) -> Result<NurbsSurface, ClassAError> {
        let pts: Vec<DVec3> = self.hom.iter().map(|&h| h_proj(h)).collect();
        let wts: Vec<f64> = self.hom.iter().map(|h| h.w).collect();
        Ok(NurbsSurface::new(
            self.deg_u,
            self.deg_v,
            self.knots_u.clone(),
            self.knots_v.clone(),
            self.nu,
            self.nv,
            &pts,
            &wts,
        )?)
    }

    /// Writes updated canonical control points back into a clone of `orig`, keeping `orig`'s exact
    /// degrees, knot vectors, and rational weights bitwise intact, and returns `(aligned, max_disp)`.
    fn apply_back(&self, orig: &NurbsSurface) -> (NurbsSurface, f64) {
        let mut out = orig.clone();
        let dst = out.control_points_hom_mut();
        let mut max_disp = 0.0_f64;
        for i in 0..self.nu {
            for j in 0..self.nv {
                let (oi, oj) = Self::map_to_orig(self.edge, i, j, self.orig_nu, self.orig_nv);
                let idx = oi * self.orig_nv + oj;
                let h_orig = dst[idx];
                let h_new = self.hom[i * self.nv + j];
                let p_new = h_proj(h_new);
                let p_orig = h_proj(h_orig);
                let disp = (p_new - p_orig).length();
                if disp > 0.0 {
                    max_disp = max_disp.max(disp);
                    // Preserve original weight bitwise!
                    dst[idx] = h_from(p_new, h_orig.w);
                }
            }
        }
        (out, max_disp)
    }

    /// Solves rows `0..=order` of `self.hom` sequentially using exact rational Leibniz
    /// back-substitution over `params_v`, strictly preserving all weights `w_{i, j}`, then blends
    /// interior rows `k_src..(nu - k_opp)` according to `position_influence`.
    ///
    /// `targets[k][s]` supplies the desired Cartesian cross-derivative `∂^k S / ∂u^k(u0, params_v[s])`
    /// for `k = 0..=order`.
    fn solve_boundary_rows_and_blend(
        &mut self,
        continuity: Continuity,
        opposite_lock: Option<Continuity>,
        position_influence: f64,
        params_v: &[f64],
        targets: &[Vec<DVec3>],
    ) -> Result<(), ClassAError> {
        let order = continuity_order(continuity);
        let (k_src, k_opp) = validate_cross_structure(self.deg_u, self.nu, continuity, opposite_lock)?;
        let ders_u = clamped_start_deriv_table(self.nu, self.deg_u, &self.knots_u, order)?;
        let basis_v = BasisMatrix::new(self.deg_v, &self.knots_v, self.nv, params_v);

        let (v0, v1) = (self.knots_v[self.deg_v], self.knots_v[self.nv]);
        let v_tol = 1e-12 * (v1 - v0).abs().max(1e-300);
        let lock_v0 = self.knots_v[..=self.deg_v]
            .iter()
            .all(|&k| (k - v0).abs() <= v_tol);
        let lock_v1 = self.knots_v[self.nv..]
            .iter()
            .all(|&k| (k - v1).abs() <= v_tol);

        // Save original Euclidean positions of the last constrained row for Position Influence.
        let last_row_orig: Vec<DVec3> = (0..self.nv)
            .map(|j| h_proj(self.hom[(k_src - 1) * self.nv + j]))
            .collect();

        // Precompute exact weight functions W_k(v_s) = ∂^k W / ∂u^k(u0, v_s) for k = 0..=order.
        let ns = params_v.len();
        let row_w_eval: Vec<Vec<f64>> = (0..=order)
            .map(|r| {
                let w_row: Vec<f64> = (0..self.nv).map(|j| self.hom[r * self.nv + j].w).collect();
                (0..ns).map(|s| basis_v.eval_scalar(s, &w_row)).collect()
            })
            .collect();
        let mut big_w = vec![vec![0.0_f64; ns]; order + 1];
        for k in 0..=order {
            for s in 0..ns {
                let mut acc = 0.0;
                for r in 0..=k {
                    acc += ders_u[k][r] * row_w_eval[r][s];
                }
                big_w[k][s] = acc;
            }
        }

        // Solved homogeneous numerator rows Q_r[j] = w_{r, j} * P_{r, j} and their evaluations A_row[r][s].
        let mut q_rows: Vec<Vec<DVec3>> = Vec::with_capacity(order + 1);
        let mut q_eval: Vec<Vec<DVec3>> = Vec::with_capacity(order + 1);
        // Actual fitted Cartesian derivatives C_fit[k][s] (decouples small G0 residuals in rational Leibniz!).
        let mut c_fit: Vec<Vec<DVec3>> = Vec::with_capacity(order + 1);

        const BINOM: [[f64; 4]; 4] = [
            [1.0, 0.0, 0.0, 0.0],
            [1.0, 1.0, 0.0, 0.0],
            [1.0, 2.0, 1.0, 0.0],
            [1.0, 3.0, 3.0, 1.0],
        ];

        for k in 0..=order {
            let mut y_k = Vec::with_capacity(ns);
            for s in 0..ns {
                // Desired numerator derivative A_k(v_s) = Σ_{m=0}^k C(k, m) W_{k-m} C_m.
                let mut a_k = big_w[0][s] * targets[k][s];
                for m in 0..k {
                    a_k += BINOM[k][m] * big_w[k - m][s] * c_fit[m][s];
                }
                let mut lower = DVec3::ZERO;
                for r in 0..k {
                    lower += ders_u[k][r] * q_eval[r][s];
                }
                y_k.push((a_k - lower) / ders_u[k][k]);
            }
            let q_k = basis_v.fit_endpoint_locked(&y_k, lock_v0, lock_v1)?;
            let eval_k: Vec<DVec3> = (0..ns).map(|s| basis_v.eval_vec3(s, &q_k)).collect();

            // Write new Euclidean positions back to row k keeping exact original weights.
            for (j, &qj) in q_k.iter().enumerate() {
                let w = self.hom[k * self.nv + j].w;
                self.hom[k * self.nv + j] = DVec4::new(qj.x, qj.y, qj.z, w);
            }

            // Compute actual fitted Cartesian derivative C_fit[k][s] for subsequent higher-order rows.
            let mut ck = Vec::with_capacity(ns);
            for s in 0..ns {
                let mut a_act = ders_u[k][k] * eval_k[s];
                for r in 0..k {
                    a_act += ders_u[k][r] * q_eval[r][s];
                }
                for m in 0..k {
                    a_act -= BINOM[k][m] * big_w[k - m][s] * c_fit[m][s];
                }
                ck.push(a_act / big_w[0][s]);
            }

            q_rows.push(q_k);
            q_eval.push(eval_k);
            c_fit.push(ck);
        }

        // Apply Position Influence smooth blending across free interior rows `k_src..(nu - k_opp)`.
        let free_start = k_src;
        let free_end = self.nu - k_opp;
        if position_influence > 0.0 && free_start < free_end {
            let denom = (free_end - (k_src - 1)) as f64;
            for j in 0..self.nv {
                let p_new_anchor = h_proj(self.hom[(k_src - 1) * self.nv + j]);
                let delta = p_new_anchor - last_row_orig[j];
                for i in free_start..free_end {
                    let s = (i - (k_src - 1)) as f64 / denom;
                    let blend = position_influence * smoothstep_decay(s);
                    let idx = i * self.nv + j;
                    let h = self.hom[idx];
                    let p = h_proj(h) + delta * blend;
                    self.hom[idx] = h_from(p, h.w);
                }
            }
        }
        Ok(())
    }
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

/// Evaluates inward cross-boundary derivatives `(P, B1, B2, B3)` and full `SurfaceEval` of
/// `surface` at edge `edge` and normalized `s ∈ [0, 1]`.
fn eval_surface_edge_inward_norm(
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

fn validate_sub_range(
    domain: (f64, f64),
    range: Option<(f64, f64)>,
) -> Result<(f64, f64), ClassAError> {
    let (d0, d1) = domain;
    let span = (d1 - d0).abs().max(1e-300);
    let tol = 1e-9 * span;
    match range {
        None => Ok((d0, d1)),
        Some((r0, r1)) => {
            if !r0.is_finite()
                || !r1.is_finite()
                || r1 <= r0 + 1e-14 * span
                || r0 < d0 - tol
                || r1 > d1 + tol
            {
                return Err(ClassAError::Geom(GeomError::InvalidParameter(
                    "alignment sub-range must satisfy d0 <= t0 < t1 <= d1",
                )));
            }
            Ok((r0.clamp(d0, d1), r1.clamp(d0, d1)))
        }
    }
}

// =====================================================================================
// 1. Native Multi-Span Rational NURBS Curve Alignment
// =====================================================================================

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
    let (k_src, k_opp) =
        validate_cross_structure(p, n, options.continuity, options.opposite_lock)?;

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
        source.knots().iter().rev().map(|&k| sd0 + sd1 - k).collect()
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
        tangent_angle_deg: unit_angle_deg(tan_a, tan_b),
        curvature_diff: (kap_a - kap_b).length(),
        curvature_rate_diff: (dkap_a - dkap_b).length(),
    };

    Ok(NurbsCurveAlignResult {
        curve: out,
        report,
        max_cv_displacement: max_disp,
    })
}

// =====================================================================================
// 2. Native Multi-Span Rational NURBS Surface Edge-to-Edge Alignment
// =====================================================================================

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
    let _ = validate_cross_structure(canon.deg_u, canon.nu, options.continuity, options.opposite_lock)?;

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
    let params_v = span_samples(&canon.knots_v, canon.deg_v, canon.nv, (2 * canon.deg_v + 4).max(12));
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
        if let (Some(na), Some(nb)) = (robust_normal(target, tu, tv), robust_normal(&aligned, su, sv))
        {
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

// =====================================================================================
// 3. Alias Align (Project / Edge-to-CoS)
// =====================================================================================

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
    let scale = validate_common_options(options.position_influence, options.tangent_scale, 0.0, 0.0)?;
    let mut canon = CanonicalSurface::from_source(source, options.source_edge);
    let order = continuity_order(options.continuity);
    let _ = validate_cross_structure(canon.deg_u, canon.nu, options.continuity, options.opposite_lock)?;

    let (r0, r1) = validate_sub_range(cos.domain(), options.cos_range)?;
    let (v0, v1) = (canon.knots_v[canon.deg_v], canon.knots_v[canon.nv]);
    let v_span = (v1 - v0).abs().max(1e-300);
    let canon_orig_surf = canon.to_nurbs()?;
    let (u0, u1) = canon_orig_surf.domain_u();
    let u_probe = u0 + 0.25 * (u1 - u0);

    let params_v = span_samples(&canon.knots_v, canon.deg_v, canon.nv, (2 * canon.deg_v + 4).max(12));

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
                let kappa_n =
                    directional_normal_curvature(&st.te, st.nt, d_unit).unwrap_or(0.0);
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
        if let (Some(nt), Some(ns)) = (robust_normal(target, tu, tv), robust_normal(&aligned, su, sv))
        {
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

// =====================================================================================
// 4. Alias Symmetry Plane Alignment & Exact Rational Mirror
// =====================================================================================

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
    let scale = validate_common_options(options.position_influence, options.tangent_scale, 0.0, 0.0)?;
    let n_hat = options.plane.unit_normal()?;
    let o = options.plane.origin;

    let mut canon = CanonicalSurface::from_source(source, options.edge);
    let order = continuity_order(options.continuity);
    let _ = validate_cross_structure(canon.deg_u, canon.nu, options.continuity, options.opposite_lock)?;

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

    let params_v = span_samples(&canon.knots_v, canon.deg_v, canon.nv, (2 * canon.deg_v + 4).max(12));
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
