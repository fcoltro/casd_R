//! Alias AutoStudio-style pure-NURBS **Primary Surfaces** & **Surface Edit** toolset (zero B-Rep):
//! - **Square** (`square_surface`): 4-sided Class-A surface from 4 boundary curves with per-edge
//!   `Free` / `G0` / `G1` / `G2` continuity to an adjacent surface or an explicit cross-tangent
//!   (+ normal curvature), under Alias *Explicit Control* `(deg_u, deg_v, spans_u, spans_v)`
//! - **Draft** (`draft_surface`): ruled (optionally crowned) surface leaving a curve at an exact draft
//!   angle relative to a pull direction
//! - **Flange** (`flange_surface`): ruled (optionally crowned) surface leaving a base surface edge or
//!   curve-on-surface at a given angle relative to the base tangent plane
//! - **Surface Extend** (`extend_surface`): `Linear` (exact `G1` straight), `Circular` (`G2` constant
//!   normal-curvature arcs of exact arc length) and `Natural` (exact polynomial/rational analytic
//!   continuation of the boundary span)
//! - **Explicit Control Surface Rebuild** (`rebuild_surface`): separable tensor-product least-squares
//!   refit of any `ParametricSurface` with locked corners and boundaries
//! - **Surface Offset** (`offset_surface_nurbs`): adaptive NURBS offset fit with certified parametric
//!   deviation and First/Second Fundamental Form curvature validity (`R_min`) readout
//! - **Principal curvature analysis** (`principal_curvatures`, `min_principal_radius`) via a
//!   numerically stable symmetric shape operator in an orthonormal tangent frame

use kernel_math::{
    DVec3, DVec4, MAX_BEZIER_DEGREE, bspline_basis_derivs, find_knot_span, solve_spd_multi_rhs,
};

use crate::bezier::EdgeSide;
use crate::nurbs::{NurbsCurve, NurbsSurface};
use crate::traits::{CurveEval, GeomError, ParametricCurve, ParametricSurface, SurfaceEval};

/// Maximum number of uniform spans accepted per direction by Explicit Control tools.
const MAX_EXPLICIT_SPANS: usize = 256;

// =====================================================================================
// Public configuration & result types
// =====================================================================================

/// Alias **Explicit Control** target: exact polynomial degrees and uniform span counts per direction.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub struct SurfaceExplicitControl {
    pub deg_u: usize,
    pub deg_v: usize,
    pub spans_u: usize,
    pub spans_v: usize,
}

impl SurfaceExplicitControl {
    #[inline]
    pub const fn new(deg_u: usize, deg_v: usize, spans_u: usize, spans_v: usize) -> Self {
        Self {
            deg_u,
            deg_v,
            spans_u,
            spans_v,
        }
    }

    /// Number of control points in `u` (`deg_u + spans_u`).
    #[inline]
    pub const fn nu(&self) -> usize {
        self.deg_u + self.spans_u
    }

    /// Number of control points in `v` (`deg_v + spans_v`).
    #[inline]
    pub const fn nv(&self) -> usize {
        self.deg_v + self.spans_v
    }

    fn validate(&self) -> Result<(), GeomError> {
        for d in [self.deg_u, self.deg_v] {
            if d == 0 || d > MAX_BEZIER_DEGREE {
                return Err(GeomError::InvalidDegree(d, MAX_BEZIER_DEGREE));
            }
        }
        if self.spans_u == 0
            || self.spans_v == 0
            || self.spans_u > MAX_EXPLICIT_SPANS
            || self.spans_v > MAX_EXPLICIT_SPANS
        {
            return Err(GeomError::InvalidParameter(
                "explicit control spans must lie in 1..=256",
            ));
        }
        Ok(())
    }
}

/// Boundary continuity requested on one edge of an Alias **Square** surface.
#[derive(Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord, Hash)]
pub enum BoundaryContinuity {
    /// The edge is only approximated (least squares) together with the interior.
    Free,
    /// The surface edge interpolates/fits the boundary curve exactly (locked boundary row).
    G0,
    /// `G0` + tangent-plane continuity with the cross-boundary source.
    G1,
    /// `G1` + normal-curvature continuity with the cross-boundary source.
    G2,
}

impl BoundaryContinuity {
    /// Number of control-point rows locked from the boundary side.
    #[inline]
    const fn locked_rows(self) -> usize {
        match self {
            Self::Free => 0,
            Self::G0 => 1,
            Self::G1 => 2,
            Self::G2 => 3,
        }
    }
}

/// Source of cross-boundary tangent/curvature data for a `G1`/`G2` Square edge.
#[derive(Debug, Clone, PartialEq)]
pub enum CrossBoundarySource {
    /// Continue an adjacent surface whose `edge` coincides with this boundary curve.
    Adjacent { surface: NurbsSurface, edge: EdgeSide },
    /// Prescribed constant cross-boundary tangent direction (e.g. a symmetry-plane normal) and the
    /// prescribed normal curvature across the edge (signed w.r.t. the result normal `S_u × S_v`).
    CrossTangent {
        direction: DVec3,
        normal_curvature: f64,
    },
}

/// Per-edge constraint of an Alias **Square** surface.
#[derive(Debug, Clone, PartialEq)]
pub struct SquareEdgeConstraint {
    pub continuity: BoundaryContinuity,
    /// Required for `G1`/`G2`; ignored for `Free`/`G0`.
    pub source: Option<CrossBoundarySource>,
    /// Multiplier on the automatically chosen cross-boundary tangent magnitude (Alias "tangent scale").
    pub tangent_scale: f64,
}

impl Default for SquareEdgeConstraint {
    fn default() -> Self {
        Self::g0()
    }
}

impl SquareEdgeConstraint {
    /// Free (approximated) edge.
    pub fn free() -> Self {
        Self {
            continuity: BoundaryContinuity::Free,
            source: None,
            tangent_scale: 1.0,
        }
    }

    /// Positional (`G0`) edge.
    pub fn g0() -> Self {
        Self {
            continuity: BoundaryContinuity::G0,
            source: None,
            tangent_scale: 1.0,
        }
    }

    /// `continuity` to an adjacent surface whose `edge` coincides with this boundary curve.
    pub fn adjacent(surface: NurbsSurface, edge: EdgeSide, continuity: BoundaryContinuity) -> Self {
        Self {
            continuity,
            source: Some(CrossBoundarySource::Adjacent { surface, edge }),
            tangent_scale: 1.0,
        }
    }

    /// `continuity` to a prescribed constant cross-tangent `direction` and `normal_curvature`.
    pub fn cross_tangent(
        direction: DVec3,
        normal_curvature: f64,
        continuity: BoundaryContinuity,
    ) -> Self {
        Self {
            continuity,
            source: Some(CrossBoundarySource::CrossTangent {
                direction,
                normal_curvature,
            }),
            tangent_scale: 1.0,
        }
    }

    /// Returns the constraint with a new tangent scale factor.
    pub fn with_tangent_scale(mut self, tangent_scale: f64) -> Self {
        self.tangent_scale = tangent_scale;
        self
    }
}

/// Output of Alias **Square** (`square_surface`).
#[derive(Debug, Clone)]
pub struct SquareSurfaceResult {
    pub surface: NurbsSurface,
    /// Worst parametric distance between each surface edge and its input boundary curve.
    pub max_boundary_gap: f64,
    /// Worst tangent-plane deviation (degrees) along `G1`/`G2` edges (0 if none).
    pub max_g1_deg: f64,
    /// Worst absolute cross-boundary normal-curvature mismatch along `G2` edges (0 if none).
    pub max_g2_err: f64,
}

/// Alias **Surface Extend** extrapolation mode.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub enum SurfaceExtendMode {
    /// Straight ruled extension along the cross-boundary derivative (exact parametric `C1` / `G1`).
    Linear,
    /// Circular arcs of constant normal curvature and exact arc length `distance` (`G2`).
    Circular,
    /// Exact analytic continuation of the boundary span polynomial/rational (`G∞` at the joint).
    Natural,
}

/// Base entity of an Alias **Flange**.
#[derive(Debug, Clone, Copy)]
pub enum FlangeEdge<'a> {
    /// A boundary of the base surface.
    Boundary(EdgeSide),
    /// A 3D curve lying on the base surface.
    CurveOnSurface(&'a NurbsCurve),
}

/// Output of Alias **Explicit Control Surface Rebuild** (`rebuild_surface`).
#[derive(Debug, Clone)]
pub struct RebuildSurfaceResult {
    pub surface: NurbsSurface,
    /// Worst parametric position deviation `|S_new(u, v) − S(u, v)|` (upper-bounds the Hausdorff gap).
    pub max_position_deviation: f64,
    /// Worst normal deviation in degrees.
    pub max_normal_deviation_deg: f64,
}

/// Output of Alias **Surface Offset** (`offset_surface_nurbs`).
#[derive(Debug, Clone)]
pub struct OffsetSurfaceResult {
    pub surface: NurbsSurface,
    /// Worst parametric deviation from the exact offset `S(u, v) + d · N(u, v)`.
    pub max_deviation: f64,
    /// Minimum principal radius of curvature of the input surface (`∞` for a plane).
    pub min_radius_of_curvature: f64,
    /// Conservative validity flag: `|d| >= min_radius_of_curvature` (offset may cusp/self-intersect).
    pub has_self_intersection_risk: bool,
}

// =====================================================================================
// Small homogeneous / sampling helpers
// =====================================================================================

#[inline]
fn h_from(p: DVec3, w: f64) -> DVec4 {
    DVec4::new(p.x * w, p.y * w, p.z * w, w)
}

#[inline]
fn h_proj(h: DVec4) -> DVec3 {
    h.truncate() / h.w
}

fn linspace(a: f64, b: f64, n: usize) -> Vec<f64> {
    let n = n.max(2);
    let mut out: Vec<f64> = (0..n)
        .map(|k| a + (b - a) * (k as f64) / ((n - 1) as f64))
        .collect();
    out[n - 1] = b;
    out
}

fn uniform_knots(deg: usize, spans: usize, a: f64, b: f64) -> Vec<f64> {
    let mut k = vec![a; deg + 1];
    for i in 1..spans {
        k.push(a + (b - a) * (i as f64) / (spans as f64));
    }
    k.extend(std::iter::repeat_n(b, deg + 1));
    k
}

fn bezier_knots(deg: usize) -> Vec<f64> {
    uniform_knots(deg, 1, 0.0, 1.0)
}

/// Number of non-degenerate knot spans inside the domain.
fn span_count(knots: &[f64], deg: usize, n: usize) -> usize {
    knots[deg..=n]
        .windows(2)
        .filter(|w| w[1] > w[0])
        .count()
        .max(1)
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
        return linspace(knots[deg], knots[n], per + 1);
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

/// Composite 4 × 8-point Gauss–Legendre quadrature of `f` over `[0, 1]`.
fn gauss_01<F: FnMut(f64) -> f64>(mut f: F) -> f64 {
    const X: [f64; 4] = [
        0.183_434_642_495_649_8,
        0.525_532_409_916_329,
        0.796_666_477_413_626_7,
        0.960_289_856_497_536_3,
    ];
    const W: [f64; 4] = [
        0.362_683_783_378_362,
        0.313_706_645_877_887_3,
        0.222_381_034_453_374_5,
        0.101_228_536_290_376_3,
    ];
    let pieces = 4usize;
    let h = 1.0 / pieces as f64;
    let mut total = 0.0;
    for k in 0..pieces {
        let c = (k as f64 + 0.5) * h;
        for (x, w) in X.iter().zip(W.iter()) {
            total += w * (f(c - 0.5 * h * x) + f(c + 0.5 * h * x));
        }
    }
    0.5 * h * total
}

// =====================================================================================
// Least-squares machinery
// =====================================================================================

/// Dense row-major collocation matrix (`params.len() × n`) of a B-spline basis, optionally
/// rationalised by per-control-point `weights` (`R_j = w_j N_j / Σ w_k N_k`).
#[derive(Debug, Clone)]
struct Collocation {
    a: Vec<f64>,
    ns: usize,
    n: usize,
}

impl Collocation {
    fn new(deg: usize, knots: &[f64], n: usize, params: &[f64], weights: Option<&[f64]>) -> Self {
        let ns = params.len();
        let mut a = vec![0.0; ns * n];
        for (k, &t) in params.iter().enumerate() {
            let span = find_knot_span(n, deg, t, knots);
            let basis = bspline_basis_derivs(span, t, deg, 0, knots);
            let row = &mut a[k * n..(k + 1) * n];
            for (r, &b) in basis[0].iter().enumerate().take(deg + 1) {
                row[span - deg + r] = b;
            }
            if let Some(w) = weights {
                let mut sum = 0.0;
                for (x, &wj) in row.iter_mut().zip(w.iter()) {
                    *x *= wj;
                    sum += *x;
                }
                if sum > 0.0 {
                    for x in row.iter_mut() {
                        *x /= sum;
                    }
                }
            }
        }
        Self { a, ns, n }
    }

    #[inline]
    fn row(&self, k: usize) -> &[f64] {
        &self.a[k * self.n..(k + 1) * self.n]
    }

    fn combine(&self, k: usize, ctrl: &[DVec3]) -> DVec3 {
        self.row(k)
            .iter()
            .zip(ctrl.iter())
            .filter(|(b, _)| **b != 0.0)
            .fold(DVec3::ZERO, |acc, (&b, &p)| acc + p * b)
    }

    /// Gram matrix `A_S^T A_S` restricted to the contiguous column range `lo..hi`.
    fn gram(&self, lo: usize, hi: usize) -> Vec<f64> {
        let m = hi - lo;
        let mut g = vec![0.0; m * m];
        for k in 0..self.ns {
            let row = &self.row(k)[lo..hi];
            for (a, &ba) in row.iter().enumerate() {
                if ba == 0.0 {
                    continue;
                }
                for (c, &bc) in row.iter().enumerate() {
                    g[a * m + c] += ba * bc;
                }
            }
        }
        regularize(&mut g, m);
        g
    }
}

/// Adds a tiny relative Tikhonov ridge so rank-deficient sample layouts stay SPD.
fn regularize(g: &mut [f64], m: usize) {
    let max_diag = (0..m).map(|i| g[i * m + i]).fold(0.0_f64, f64::max);
    let eps = 1e-14 * max_diag.max(1e-300);
    for i in 0..m {
        g[i * m + i] += eps;
    }
}

fn singular_fit() -> GeomError {
    GeomError::InvalidParameter("singular least-squares surface fitting system")
}

/// 1D least squares `min Σ_k |Σ_i A[k, i] X_i − b_k|²` over unlocked entries (locked ones fixed).
fn ls_fit_locked(
    basis: &Collocation,
    targets: &[DVec3],
    locked: &[Option<DVec3>],
) -> Result<Vec<DVec3>, GeomError> {
    let n = basis.n;
    let mut out: Vec<DVec3> = locked.iter().map(|l| l.unwrap_or(DVec3::ZERO)).collect();
    let free: Vec<usize> = (0..n).filter(|&i| locked[i].is_none()).collect();
    if free.is_empty() {
        return Ok(out);
    }
    let mut slot = vec![usize::MAX; n];
    for (f, &i) in free.iter().enumerate() {
        slot[i] = f;
    }
    let m = free.len();
    let mut ata = vec![0.0; m * m];
    let mut atb = vec![0.0; m * 3];
    let mut nz: Vec<(usize, f64)> = Vec::with_capacity(n);
    for (k, &target) in targets.iter().enumerate().take(basis.ns) {
        let row = basis.row(k);
        let mut r = target;
        nz.clear();
        for (i, &b) in row.iter().enumerate() {
            if b == 0.0 {
                continue;
            }
            if let Some(p) = locked[i] {
                r -= p * b;
            } else {
                nz.push((slot[i], b));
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
    regularize(&mut ata, m);
    let sol = solve_spd_multi_rhs(m, 3, &ata, &atb).map_err(|_| singular_fit())?;
    for (f, &i) in free.iter().enumerate() {
        out[i] = DVec3::new(sol[f * 3], sol[f * 3 + 1], sol[f * 3 + 2]);
    }
    Ok(out)
}

/// Exact separable tensor-product least squares for the free rectangle `ir × jr` (half-open
/// index ranges) of a control grid whose remaining entries are locked to their current values.
///
/// Because the restricted design matrix is the Kronecker product `A_u[:, I] ⊗ A_v[:, J]` over a
/// full sample grid, the normal equations factor as `P = G_u⁻¹ A_uᵀ R A_v G_v⁻¹`, which is solved
/// exactly in two 1D stages (rows, then columns).
fn tensor_fit_rect(
    bu: &Collocation,
    bv: &Collocation,
    targets: &[DVec3],
    ctrl: &mut [DVec3],
    ir: (usize, usize),
    jr: (usize, usize),
) -> Result<(), GeomError> {
    let (nu, nv) = (bu.n, bv.n);
    let (i0, i1) = ir;
    let (j0, j1) = jr;
    if i0 >= i1 || j0 >= j1 {
        return Ok(());
    }
    let (mi, mj) = (i1 - i0, j1 - j0);
    let (nsu, nsv) = (bu.ns, bv.ns);
    let is_free = |i: usize, j: usize| (i0..i1).contains(&i) && (j0..j1).contains(&j);

    // Locked-frame contribution: tmp[i][l] = Σ_j A_v[l, j] P_ij over locked (i, j).
    let mut tmp = vec![DVec3::ZERO; nu * nsv];
    for i in 0..nu {
        for l in 0..nsv {
            let mut acc = DVec3::ZERO;
            for (j, &b) in bv.row(l).iter().enumerate() {
                if b != 0.0 && !is_free(i, j) {
                    acc += ctrl[i * nv + j] * b;
                }
            }
            tmp[i * nsv + l] = acc;
        }
    }
    let mut resid = targets.to_vec();
    for k in 0..nsu {
        for (i, &a) in bu.row(k).iter().enumerate() {
            if a == 0.0 {
                continue;
            }
            for l in 0..nsv {
                resid[k * nsv + l] -= tmp[i * nsv + l] * a;
            }
        }
    }

    // Stage 1 (u): X = G_u⁻¹ A_u[:, I]ᵀ R
    let gu = bu.gram(i0, i1);
    let cols1 = 3 * nsv;
    let mut rhs1 = vec![0.0; mi * cols1];
    for k in 0..nsu {
        let row = &bu.row(k)[i0..i1];
        for (a, &b) in row.iter().enumerate() {
            if b == 0.0 {
                continue;
            }
            for l in 0..nsv {
                let r = resid[k * nsv + l];
                let base = a * cols1 + 3 * l;
                rhs1[base] += b * r.x;
                rhs1[base + 1] += b * r.y;
                rhs1[base + 2] += b * r.z;
            }
        }
    }
    let x = solve_spd_multi_rhs(mi, cols1, &gu, &rhs1).map_err(|_| singular_fit())?;

    // Stage 2 (v): P = X A_v[:, J] G_v⁻¹
    let gv = bv.gram(j0, j1);
    let cols2 = 3 * mi;
    let mut rhs2 = vec![0.0; mj * cols2];
    for l in 0..nsv {
        let row = &bv.row(l)[j0..j1];
        for (b, &c) in row.iter().enumerate() {
            if c == 0.0 {
                continue;
            }
            for a in 0..mi {
                let src = a * cols1 + 3 * l;
                let dst = b * cols2 + 3 * a;
                rhs2[dst] += c * x[src];
                rhs2[dst + 1] += c * x[src + 1];
                rhs2[dst + 2] += c * x[src + 2];
            }
        }
    }
    let y = solve_spd_multi_rhs(mj, cols2, &gv, &rhs2).map_err(|_| singular_fit())?;
    for a in 0..mi {
        for b in 0..mj {
            let src = b * cols2 + 3 * a;
            ctrl[(i0 + a) * nv + j0 + b] = DVec3::new(y[src], y[src + 1], y[src + 2]);
        }
    }
    Ok(())
}

// =====================================================================================
// Differential geometry helpers
// =====================================================================================

#[inline]
fn angle_deg(a: DVec3, b: DVec3) -> f64 {
    a.cross(b).length().atan2(a.dot(b)).to_degrees()
}

#[inline]
fn unoriented_angle_deg(a: DVec3, b: DVec3) -> f64 {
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
fn robust_normal<S: ParametricSurface + ?Sized>(s: &S, u: f64, v: f64) -> Option<DVec3> {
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

fn no_normal() -> GeomError {
    GeomError::InvalidParameter("surface normal is undefined (degenerate surface point)")
}

// =====================================================================================
// NURBS surface plumbing
// =====================================================================================

#[allow(clippy::too_many_arguments)]
fn surface_from_hom(
    deg_u: usize,
    deg_v: usize,
    knots_u: Vec<f64>,
    knots_v: Vec<f64>,
    nu: usize,
    nv: usize,
    hom: &[DVec4],
) -> Result<NurbsSurface, GeomError> {
    if hom.iter().any(|h| !(h.w > 0.0 && h.w.is_finite())) {
        return Err(GeomError::NonPositiveWeight);
    }
    let pts: Vec<DVec3> = hom.iter().map(|&h| h_proj(h)).collect();
    let wts: Vec<f64> = hom.iter().map(|h| h.w).collect();
    NurbsSurface::new(deg_u, deg_v, knots_u, knots_v, nu, nv, &pts, &wts)
}

/// Swaps the `u` and `v` parameter directions.
fn transpose(s: &NurbsSurface) -> Result<NurbsSurface, GeomError> {
    let (nu, nv) = (s.nu(), s.nv());
    let h = s.control_points_hom();
    let mut t = vec![DVec4::ZERO; nu * nv];
    for i in 0..nu {
        for j in 0..nv {
            t[j * nu + i] = h[i * nv + j];
        }
    }
    surface_from_hom(
        s.deg_v(),
        s.deg_u(),
        s.knots_v().to_vec(),
        s.knots_u().to_vec(),
        nv,
        nu,
        &t,
    )
}

/// Translates the `u` knot vector by `delta` (pure reparameterization).
fn shift_u(s: &NurbsSurface, delta: f64) -> Result<NurbsSurface, GeomError> {
    surface_from_hom(
        s.deg_u(),
        s.deg_v(),
        s.knots_u().iter().map(|&k| k + delta).collect(),
        s.knots_v().to_vec(),
        s.nu(),
        s.nv(),
        s.control_points_hom(),
    )
}

/// Appends a strip (rows over `t ∈ [0, 1]`, degree `orig.deg_u()`, knots `strip_knots`) beyond
/// `u = u_max` of `orig`, mapping the strip onto `[u_max, u_max + delta]`. Row 0 of the strip
/// must equal the last control row of `orig`.
fn join_strip_u1(
    orig: &NurbsSurface,
    rows: &[Vec<DVec4>],
    strip_knots: &[f64],
    delta: f64,
) -> Result<NurbsSurface, GeomError> {
    let p = orig.deg_u();
    let (nu, nv) = (orig.nu(), orig.nv());
    let (_, u_max) = orig.domain_u();
    let mut knots: Vec<f64> = orig.knots_u()[..nu].to_vec();
    knots.extend(std::iter::repeat_n(u_max, p));
    knots.extend(strip_knots[p + 1..].iter().map(|&t| u_max + delta * t));
    let mut hom = orig.control_points_hom().to_vec();
    for r in rows.iter().skip(1) {
        hom.extend_from_slice(r);
    }
    surface_from_hom(
        p,
        orig.deg_v(),
        knots,
        orig.knots_v().to_vec(),
        nu + rows.len() - 1,
        nv,
        &hom,
    )
}

/// Finds `x > 0` with `f(x) = target` for a monotonically increasing `f` (bracketing + bisection),
/// never evaluating at or beyond `upper`.
fn solve_increasing<F: FnMut(f64) -> Result<f64, GeomError>>(
    mut f: F,
    target: f64,
    guess: f64,
    upper: f64,
) -> Result<f64, GeomError> {
    let mut lo = 0.0_f64;
    let mut hi = if upper.is_finite() {
        guess.min(0.5 * upper)
    } else {
        guess
    };
    if !(hi > 0.0 && hi.is_finite()) {
        return Err(GeomError::InvalidParameter(
            "cannot bracket the extension parameter",
        ));
    }
    let mut it = 0;
    while f(hi)? < target {
        lo = hi;
        hi = if upper.is_finite() {
            hi + 0.5 * (upper - hi)
        } else {
            hi * 2.0
        };
        it += 1;
        if it > 200 || !hi.is_finite() {
            return Err(GeomError::InvalidParameter(
                "cannot bracket the extension parameter",
            ));
        }
    }
    for _ in 0..200 {
        let mid = 0.5 * (lo + hi);
        if f(mid)? < target {
            lo = mid;
        } else {
            hi = mid;
        }
        if hi - lo <= 4.0 * f64::EPSILON * hi {
            break;
        }
    }
    Ok(0.5 * (lo + hi))
}

// =====================================================================================
// Square
// =====================================================================================

/// A boundary curve reparameterized onto `s ∈ [0, 1]`, optionally reversed.
#[derive(Clone, Copy)]
struct OrientedCurve<'a> {
    curve: &'a dyn ParametricCurve,
    reversed: bool,
}

impl OrientedCurve<'_> {
    /// `(point, d/ds)` at normalized parameter `s`.
    fn eval(&self, s: f64) -> (DVec3, DVec3) {
        let (t0, t1) = self.curve.domain();
        let ss = if self.reversed { 1.0 - s } else { s };
        let e = self.curve.evaluate(t0 + ss * (t1 - t0));
        let sign = if self.reversed { -1.0 } else { 1.0 };
        (e.point, e.d1 * ((t1 - t0) * sign))
    }

    fn point(&self, s: f64) -> DVec3 {
        self.eval(s).0
    }
}

/// Side indices follow `[U0, U1, V0, V1]`.
#[inline]
fn opposite_side(side: usize) -> usize {
    side ^ 1
}

/// Control-grid index of the entry at `depth` rows inside `side`, `a` along the edge.
#[inline]
fn side_entry(side: usize, depth: usize, a: usize, nu: usize, nv: usize) -> usize {
    match side {
        0 => depth * nv + a,
        1 => (nu - 1 - depth) * nv + a,
        2 => a * nv + depth,
        _ => a * nv + (nv - 1 - depth),
    }
}

#[inline]
fn entry_depth(side: usize, i: usize, j: usize, nu: usize, nv: usize) -> usize {
    match side {
        0 => i,
        1 => nu - 1 - i,
        2 => j,
        _ => nv - 1 - j,
    }
}

/// Smallest depth at which any side other than `exclude` locks entry `(i, j)`.
fn owner_depth(
    i: usize,
    j: usize,
    locked: &[usize; 4],
    nu: usize,
    nv: usize,
    exclude: usize,
) -> Option<usize> {
    (0..4)
        .filter(|&s| s != exclude)
        .filter_map(|s| {
            let d = entry_depth(s, i, j, nu, nv);
            (d < locked[s]).then_some(d)
        })
        .min()
}

/// `(u, v)` on the unit square of normalized edge parameter `s` on `side`.
#[inline]
fn side_uv(side: usize, s: f64) -> (f64, f64) {
    match side {
        0 => (0.0, s),
        1 => (1.0, s),
        2 => (s, 0.0),
        _ => (s, 1.0),
    }
}

/// Inward cross-boundary derivative of order `d` at the boundary: coefficients of depth rows `0..=d`.
fn inward_coeffs(side: usize, d: usize, deg: usize, knots: &[f64], n: usize) -> Vec<f64> {
    let at_end = side == 1 || side == 3;
    let t = if at_end { knots[n] } else { knots[deg] };
    let span = find_knot_span(n, deg, t, knots);
    let ders = bspline_basis_derivs(span, t, deg, d, knots);
    let sign = if at_end && d % 2 == 1 { -1.0 } else { 1.0 };
    (0..=d)
        .map(|k| {
            let r = if at_end { deg - k } else { k };
            sign * ders[d][r]
        })
        .collect()
}

/// Inward cross derivatives `(first, second)` of a surface evaluation on `side`.
#[inline]
fn inward_derivs(side: usize, e: &SurfaceEval) -> (DVec3, DVec3) {
    match side {
        0 => (e.du, e.duu),
        1 => (-e.du, e.duu),
        2 => (e.dv, e.dvv),
        _ => (-e.dv, e.dvv),
    }
}

/// Unit normal `S_u × S_v` built from an inward cross derivative and the edge tangent.
fn normal_from_cross(side: usize, cross: DVec3, edge_tan: DVec3) -> Option<DVec3> {
    let (su, sv) = match side {
        0 => (cross, edge_tan),
        1 => (-cross, edge_tan),
        2 => (edge_tan, cross),
        _ => (edge_tan, -cross),
    };
    let n = su.cross(sv);
    (n.length() > 1e-300).then(|| n.normalize())
}

enum PreparedSource<'a> {
    Adjacent {
        surface: &'a NurbsSurface,
        edge: EdgeSide,
        iso: NurbsCurve,
        alpha0: f64,
        alpha1: f64,
    },
    Tangent {
        dir: DVec3,
        mag0: f64,
        mag1: f64,
        kappa: f64,
    },
}

/// Cross-boundary target data at one edge station.
struct CrossSample {
    b1: DVec3,
    b2: DVec3,
    /// Reference unit normal (adjacent surface normal), if any.
    ref_normal: Option<DVec3>,
    /// Reference normal curvature across the edge (w.r.t. `ref_normal`, or the result normal).
    ref_kappa: f64,
}

fn adjacent_eval(
    surface: &NurbsSurface,
    edge: EdgeSide,
    iso: &NurbsCurve,
    point: DVec3,
) -> (f64, f64, SurfaceEval) {
    let (t, _, _) = iso.closest_point(point);
    let (u0, u1) = surface.domain_u();
    let (v0, v1) = surface.domain_v();
    let (u, v) = match edge {
        EdgeSide::U0 => (u0, t),
        EdgeSide::U1 => (u1, t),
        EdgeSide::V0 => (t, v0),
        EdgeSide::V1 => (t, v1),
    };
    (u, v, surface.evaluate(u, v))
}

#[inline]
fn adjacent_inward(edge: EdgeSide, e: &SurfaceEval) -> (DVec3, DVec3) {
    match edge {
        EdgeSide::U0 => (e.du, e.duu),
        EdgeSide::U1 => (-e.du, e.duu),
        EdgeSide::V0 => (e.dv, e.dvv),
        EdgeSide::V1 => (-e.dv, e.dvv),
    }
}

fn iso_of_edge(surface: &NurbsSurface, edge: EdgeSide) -> Result<NurbsCurve, GeomError> {
    let (u0, u1) = surface.domain_u();
    let (v0, v1) = surface.domain_v();
    match edge {
        EdgeSide::U0 => surface.extract_iso_u(u0),
        EdgeSide::U1 => surface.extract_iso_u(u1),
        EdgeSide::V0 => surface.extract_iso_v(v0),
        EdgeSide::V1 => surface.extract_iso_v(v1),
    }
}

fn cross_sample(
    src: &PreparedSource<'_>,
    side: usize,
    t: f64,
    point: DVec3,
    edge_tan: DVec3,
) -> Result<CrossSample, GeomError> {
    match src {
        PreparedSource::Adjacent {
            surface,
            edge,
            iso,
            alpha0,
            alpha1,
        } => {
            let alpha = (1.0 - t) * alpha0 + t * alpha1;
            let (u, v, e) = adjacent_eval(surface, *edge, iso, point);
            let (ac, acc) = adjacent_inward(*edge, &e);
            let n = robust_normal(*surface, u, v);
            let l2 = ac.length_squared();
            if l2 < 1e-300 {
                return Err(GeomError::InvalidParameter(
                    "adjacent surface has a vanishing cross-boundary derivative",
                ));
            }
            Ok(CrossSample {
                b1: ac * (-alpha),
                b2: acc * (alpha * alpha),
                ref_normal: n,
                ref_kappa: n.map(|n| n.dot(acc) / l2).unwrap_or(0.0),
            })
        }
        PreparedSource::Tangent {
            dir,
            mag0,
            mag1,
            kappa,
        } => {
            let mag = (1.0 - t) * mag0 + t * mag1;
            let b1 = *dir * mag;
            let n = normal_from_cross(side, b1, edge_tan).ok_or(GeomError::InvalidParameter(
                "cross-tangent direction is parallel to the boundary curve",
            ))?;
            Ok(CrossSample {
                b1,
                b2: n * (kappa * mag * mag),
                ref_normal: None,
                ref_kappa: *kappa,
            })
        }
    }
}

/// Inward corner tangents of the two boundary curves touching `side` at `t = 0` and `t = 1`,
/// present only when the corresponding adjacent edge is locked (`G0`/`G1`/`G2`).
fn corner_inward_tangents(
    side: usize,
    oriented: &[OrientedCurve<'_>; 4],
    locked: &[usize; 4],
) -> [Option<DVec3>; 2] {
    let (adj0, adj1, at_end) = match side {
        0 => (2, 3, false),
        1 => (2, 3, true),
        2 => (0, 1, false),
        _ => (0, 1, true),
    };
    let s_eval = if at_end { 1.0 } else { 0.0 };
    let sign = if at_end { -1.0 } else { 1.0 };
    [adj0, adj1].map(|adj| (locked[adj] > 0).then(|| oriented[adj].eval(s_eval).1 * sign))
}

fn prepare_source<'a>(
    c: &'a SquareEdgeConstraint,
    side: usize,
    oriented: &[OrientedCurve<'_>; 4],
    locked: &[usize; 4],
) -> Result<Option<PreparedSource<'a>>, GeomError> {
    if c.continuity < BoundaryContinuity::G1 {
        return Ok(None);
    }
    let Some(src) = &c.source else {
        return Err(GeomError::InvalidParameter(
            "G1/G2 square edges require a cross-boundary source",
        ));
    };
    let this = &oriented[side];
    let opp = &oriented[opposite_side(side)];
    let stations = linspace(0.0, 1.0, 17);
    let mean_cross: f64 = stations
        .iter()
        .map(|&s| (opp.point(s) - this.point(s)).length())
        .sum::<f64>()
        / stations.len() as f64;
    if !mean_cross.is_finite() || mean_cross <= 1e-300 {
        return Err(GeomError::InvalidParameter(
            "opposite square boundaries coincide",
        ));
    }
    let corner_inw = corner_inward_tangents(side, oriented, locked);
    match src {
        CrossBoundarySource::Adjacent { surface, edge } => {
            let iso = iso_of_edge(surface, *edge)?;
            let mut mean_ac = 0.0;
            for &s in &stations {
                let (_, _, e) = adjacent_eval(surface, *edge, &iso, this.point(s));
                mean_ac += adjacent_inward(*edge, &e).0.length();
            }
            mean_ac /= stations.len() as f64;
            if !mean_ac.is_finite() || mean_ac <= 1e-300 {
                return Err(GeomError::InvalidParameter(
                    "adjacent surface has a vanishing cross-boundary derivative",
                ));
            }
            let base_alpha = mean_cross / mean_ac;
            let corner_alpha = |idx: usize, t_end: f64| -> f64 {
                if let Some(inw) = corner_inw[idx] {
                    let (_, _, e) = adjacent_eval(surface, *edge, &iso, this.point(t_end));
                    let ac = adjacent_inward(*edge, &e).0;
                    let l2 = ac.length_squared();
                    if l2 > 1e-300 {
                        let a = inw.dot(-ac) / l2;
                        if a.is_finite() && a > 1e-6 * base_alpha && a < 1e3 * base_alpha {
                            return c.tangent_scale * a;
                        }
                    }
                }
                c.tangent_scale * base_alpha
            };
            let alpha0 = corner_alpha(0, 0.0);
            let alpha1 = corner_alpha(1, 1.0);
            Ok(Some(PreparedSource::Adjacent {
                surface,
                edge: *edge,
                iso,
                alpha0,
                alpha1,
            }))
        }
        CrossBoundarySource::CrossTangent {
            direction,
            normal_curvature,
        } => {
            let dlen = direction.length();
            if !dlen.is_finite() || dlen <= 1e-300 || !normal_curvature.is_finite() {
                return Err(GeomError::InvalidParameter(
                    "cross-tangent direction must be non-zero and curvature finite",
                ));
            }
            let mut dir = direction.normalize();
            if dir.dot(opp.point(0.5) - this.point(0.5)) < 0.0 {
                dir = -dir;
            }
            let corner_mag = |idx: usize| -> f64 {
                if let Some(inw) = corner_inw[idx] {
                    let m = inw.dot(dir);
                    if m.is_finite() && m > 1e-6 * mean_cross && m < 1e3 * mean_cross {
                        return c.tangent_scale * m;
                    }
                }
                c.tangent_scale * mean_cross
            };
            Ok(Some(PreparedSource::Tangent {
                dir,
                mag0: corner_mag(0),
                mag1: corner_mag(1),
                kappa: *normal_curvature,
            }))
        }
    }
}

fn orient_square<'a>(curves: [&'a dyn ParametricCurve; 4]) -> [OrientedCurve<'a>; 4] {
    let mut best_cost = f64::INFINITY;
    let mut best_mask = 0usize;
    for mask in 0..16usize {
        let oc = |k: usize| OrientedCurve {
            curve: curves[k],
            reversed: mask & (1 << k) != 0,
        };
        let (cu0, cu1, cv0, cv1) = (oc(0), oc(1), oc(2), oc(3));
        let cost = (cu0.point(0.0) - cv0.point(0.0)).length()
            + (cu0.point(1.0) - cv1.point(0.0)).length()
            + (cu1.point(0.0) - cv0.point(1.0)).length()
            + (cu1.point(1.0) - cv1.point(1.0)).length();
        if cost < best_cost {
            best_cost = cost;
            best_mask = mask;
        }
    }
    std::array::from_fn(|k| OrientedCurve {
        curve: curves[k],
        reversed: best_mask & (1 << k) != 0,
    })
}

/// Alias **Square**: builds a 4-sided Class-A `NurbsSurface` of exact Explicit Control
/// `(deg_u, deg_v, spans_u, spans_v)` from boundary `curves` ordered `[U0, U1, V0, V1]`
/// (`U0`/`U1` run along `v`, `V0`/`V1` run along `u`; orientation is detected automatically).
///
/// Each edge carries a [`SquareEdgeConstraint`]: `Free` edges are least-squares approximated,
/// `G0` edges lock the boundary control row to a corner-locked fit of the curve, and `G1`/`G2`
/// edges additionally lock the first/second inner rows from the cross-boundary tangent and
/// second-derivative field of the source (adjacent surface continuation `B' = −α A_c`,
/// `B'' = α² A_cc`, or an explicit cross tangent with prescribed normal curvature). Rows shared by
/// two constrained edges at a corner are averaged (twist compatibility). The interior is fitted to
/// the bilinearly blended Coons patch of the boundary by exact separable least squares.
pub fn square_surface(
    curves: [&dyn ParametricCurve; 4],
    constraints: &[SquareEdgeConstraint; 4],
    control: SurfaceExplicitControl,
) -> Result<SquareSurfaceResult, GeomError> {
    control.validate()?;
    let (deg_u, deg_v) = (control.deg_u, control.deg_v);
    let (nu, nv) = (control.nu(), control.nv());
    let locked: [usize; 4] = std::array::from_fn(|s| constraints[s].continuity.locked_rows());
    for (s, c) in constraints.iter().enumerate() {
        if !(c.tangent_scale > 0.0 && c.tangent_scale.is_finite()) {
            return Err(GeomError::InvalidParameter(
                "square edge tangent_scale must be positive",
            ));
        }
        let deg_cross = if s < 2 { deg_u } else { deg_v };
        if locked[s] > deg_cross + 1 {
            return Err(GeomError::InvalidParameter(
                "degree across the edge is too low for the requested boundary continuity",
            ));
        }
    }
    if locked[0] + locked[1] > nu || locked[2] + locked[3] > nv {
        return Err(GeomError::InvalidParameter(
            "not enough control rows for the requested boundary continuity: raise degree or spans",
        ));
    }

    let oriented = orient_square(curves);
    let c00 = 0.5 * (oriented[0].point(0.0) + oriented[2].point(0.0));
    let c01 = 0.5 * (oriented[0].point(1.0) + oriented[3].point(0.0));
    let c10 = 0.5 * (oriented[1].point(0.0) + oriented[2].point(1.0));
    let c11 = 0.5 * (oriented[1].point(1.0) + oriented[3].point(1.0));
    let side_corners = [[c00, c01], [c10, c11], [c00, c10], [c01, c11]];

    let knots_u = uniform_knots(deg_u, control.spans_u, 0.0, 1.0);
    let knots_v = uniform_knots(deg_v, control.spans_v, 0.0, 1.0);

    let mut prepared: Vec<Option<PreparedSource<'_>>> = Vec::with_capacity(4);
    for (s, c) in constraints.iter().enumerate() {
        prepared.push(prepare_source(c, s, &oriented, &locked)?);
    }

    let mut ctrl = vec![DVec3::ZERO; nu * nv];
    for d in 0..3 {
        let mut acc = vec![DVec3::ZERO; nu * nv];
        let mut cnt = vec![0u32; nu * nv];
        for s in 0..4 {
            if locked[s] <= d {
                continue;
            }
            let along_u = s >= 2;
            let (deg_a, knots_a, n_a) = if along_u {
                (deg_u, &knots_u, nu)
            } else {
                (deg_v, &knots_v, nv)
            };
            let (deg_c, knots_c, n_c) = if along_u {
                (deg_v, &knots_v, nv)
            } else {
                (deg_u, &knots_u, nu)
            };
            let coeffs = inward_coeffs(s, d, deg_c, knots_c, n_c);
            let params = linspace(0.0, 1.0, (6 * n_a).max(40));
            let basis = Collocation::new(deg_a, knots_a, n_a, &params, None);
            let mut targets = Vec::with_capacity(params.len());
            for &t in &params {
                let (p, tan) = oriented[s].eval(t);
                let target = match (d, &prepared[s]) {
                    (0, _) => p,
                    (_, Some(src)) => {
                        let cs = cross_sample(src, s, t, p, tan)?;
                        if d == 1 { cs.b1 } else { cs.b2 }
                    }
                    (_, None) => unreachable!("G1/G2 edges always carry a prepared source"),
                };
                targets.push(target);
            }
            let mut locked_y: Vec<Option<DVec3>> = vec![None; n_a];
            for (a, slot) in locked_y.iter_mut().enumerate() {
                let e = side_entry(s, d, a, nu, nv);
                let (i, j) = (e / nv, e % nv);
                if d == 0 && (a == 0 || a == n_a - 1) {
                    ctrl[e] = side_corners[s][usize::from(a != 0)];
                    *slot = Some(ctrl[e]);
                    continue;
                }
                if matches!(owner_depth(i, j, &locked, nu, nv, s), Some(o) if o < d) {
                    let y = (0..=d).fold(DVec3::ZERO, |acc, k| {
                        acc + ctrl[side_entry(s, k, a, nu, nv)] * coeffs[k]
                    });
                    *slot = Some(y);
                }
            }
            let y = ls_fit_locked(&basis, &targets, &locked_y)?;
            for a in 0..n_a {
                if locked_y[a].is_some() {
                    continue;
                }
                let lower = (0..d).fold(DVec3::ZERO, |acc, k| {
                    acc + ctrl[side_entry(s, k, a, nu, nv)] * coeffs[k]
                });
                let e = side_entry(s, d, a, nu, nv);
                acc[e] += (y[a] - lower) / coeffs[d];
                cnt[e] += 1;
            }
        }
        for e in 0..nu * nv {
            if cnt[e] > 0 {
                ctrl[e] = acc[e] / f64::from(cnt[e]);
            }
        }
    }

    // Interior: exact separable least squares against the bilinear Coons patch.
    let ir = (locked[0], nu - locked[1]);
    let jr = (locked[2], nv - locked[3]);
    if ir.0 < ir.1 && jr.0 < jr.1 {
        let pu = linspace(0.0, 1.0, (4 * nu).max(24));
        let pv = linspace(0.0, 1.0, (4 * nv).max(24));
        let bu = Collocation::new(deg_u, &knots_u, nu, &pu, None);
        let bv = Collocation::new(deg_v, &knots_v, nv, &pv, None);
        let cu0: Vec<DVec3> = pv.iter().map(|&v| oriented[0].point(v)).collect();
        let cu1: Vec<DVec3> = pv.iter().map(|&v| oriented[1].point(v)).collect();
        let mut targets = Vec::with_capacity(pu.len() * pv.len());
        for &u in &pu {
            let cv0 = oriented[2].point(u);
            let cv1 = oriented[3].point(u);
            for (l, &v) in pv.iter().enumerate() {
                let bil = c00 * ((1.0 - u) * (1.0 - v))
                    + c10 * (u * (1.0 - v))
                    + c01 * ((1.0 - u) * v)
                    + c11 * (u * v);
                targets.push(
                    cv0 * (1.0 - v) + cv1 * v + cu0[l] * (1.0 - u) + cu1[l] * u - bil,
                );
            }
        }
        tensor_fit_rect(&bu, &bv, &targets, &mut ctrl, ir, jr)?;
    }

    let surface = NurbsSurface::new(
        deg_u,
        deg_v,
        knots_u,
        knots_v,
        nu,
        nv,
        &ctrl,
        &vec![1.0; nu * nv],
    )?;

    // Certification metrics.
    let mut max_gap = 0.0_f64;
    let mut max_g1 = 0.0_f64;
    let mut max_g2 = 0.0_f64;
    for s in 0..4 {
        for &t in &linspace(0.0, 1.0, 65) {
            let (p, tan) = oriented[s].eval(t);
            let (u, v) = side_uv(s, t);
            let e = surface.evaluate(u, v);
            max_gap = max_gap.max((e.point - p).length());
            let Some(src) = &prepared[s] else {
                continue;
            };
            let Some(n) = robust_normal(&surface, u, v) else {
                continue;
            };
            let (b1, b2) = inward_derivs(s, &e);
            let cs = cross_sample(src, s, t, p, tan)?;
            let (g1, kref) = match (src, cs.ref_normal) {
                (PreparedSource::Adjacent { .. }, Some(rn)) => {
                    let dot = n.dot(rn);
                    let k = if dot < 0.0 { -cs.ref_kappa } else { cs.ref_kappa };
                    (unoriented_angle_deg(n, rn), k)
                }
                (PreparedSource::Tangent { dir, .. }, _) => (
                    n.dot(*dir).abs().clamp(0.0, 1.0).asin().to_degrees(),
                    cs.ref_kappa,
                ),
                _ => continue,
            };
            max_g1 = max_g1.max(g1);
            if constraints[s].continuity == BoundaryContinuity::G2 && b1.length_squared() > 1e-300
            {
                let k_ours = n.dot(b2) / b1.length_squared();
                max_g2 = max_g2.max((k_ours - kref).abs());
            }
        }
    }
    Ok(SquareSurfaceResult {
        surface,
        max_boundary_gap: max_gap,
        max_g1_deg: max_g1,
        max_g2_err: max_g2,
    })
}

// =====================================================================================
// Draft & Flange
// =====================================================================================

/// Builds the ruled (`crown == 0`, degree 1 across) or crowned (degree 2 across) strip
/// `S(t, s)` whose `s = 0` row is *exactly* `curve`, whose `s = 1` row follows `C(t) + L·D(t)`,
/// and whose mid-station bulges by `crown · N(t)`. The offset rows share the curve's (knot-refined)
/// rational basis and are fitted by corner-locked least squares until the certified station
/// deviation drops below `1e-9 · max(1, L, |crown|)`.
fn direction_field_strip<F>(
    curve: &NurbsCurve,
    length: f64,
    crown: f64,
    field: F,
) -> Result<NurbsSurface, GeomError>
where
    F: Fn(f64, &CurveEval) -> Result<(DVec3, DVec3), GeomError>,
{
    if !(length > 0.0 && length.is_finite()) || !crown.is_finite() {
        return Err(GeomError::InvalidParameter(
            "length must be positive and crown finite",
        ));
    }
    let tol = 1e-9 * length.max(crown.abs()).max(1.0);
    let crowned = crown != 0.0;
    let mut base = curve.clone();
    let mut best: Option<(NurbsCurve, Vec<DVec3>, Vec<DVec3>, f64)> = None;
    for _level in 0..7 {
        let p = base.degree();
        let knots = base.knots().to_vec();
        let hom = base.control_points_hom().to_vec();
        let n = hom.len();
        let w: Vec<f64> = hom.iter().map(|h| h.w).collect();
        let (d0, d1) = base.domain();
        let spans: Vec<(f64, f64)> = knots[p..=n]
            .windows(2)
            .filter(|s| s[1] > s[0])
            .map(|s| (s[0], s[1]))
            .collect();
        let per = 2 * p + 4;
        let mut params = Vec::with_capacity(spans.len() * per + 1);
        for &(a, b) in &spans {
            for k in 0..per {
                params.push(a + (b - a) * (k as f64) / (per as f64));
            }
        }
        params.push(d1);
        let checks: Vec<f64> = params.windows(2).map(|s| 0.5 * (s[0] + s[1])).collect();

        let targets_at = |t: f64| -> Result<(DVec3, DVec3), GeomError> {
            let e = base.evaluate(t);
            let (dir, nrm) = field(t, &e)?;
            Ok((
                e.point + dir * length,
                e.point + dir * (0.5 * length) + nrm * (2.0 * crown),
            ))
        };
        let mut far_t = Vec::with_capacity(params.len());
        let mut mid_t = Vec::with_capacity(params.len());
        for &t in &params {
            let (f, m) = targets_at(t)?;
            far_t.push(f);
            mid_t.push(m);
        }
        let basis = Collocation::new(p, &knots, n, &params, Some(&w));
        let clamped_start = knots[..=p].iter().all(|&k| k == knots[0]);
        let clamped_end = knots[n..].iter().all(|&k| k == knots[n + p]);
        let lock_for = |tg: &[DVec3]| -> Vec<Option<DVec3>> {
            let mut l = vec![None; n];
            if clamped_start {
                l[0] = Some(tg[0]);
            }
            if clamped_end {
                l[n - 1] = Some(tg[tg.len() - 1]);
            }
            l
        };
        let far = ls_fit_locked(&basis, &far_t, &lock_for(&far_t))?;
        let mid = if crowned {
            ls_fit_locked(&basis, &mid_t, &lock_for(&mid_t))?
        } else {
            Vec::new()
        };
        let check_basis = Collocation::new(p, &knots, n, &checks, Some(&w));
        let mut dev = 0.0_f64;
        for (k, &t) in checks.iter().enumerate() {
            let (f, m) = targets_at(t)?;
            dev = dev.max((check_basis.combine(k, &far) - f).length());
            if crowned {
                dev = dev.max((check_basis.combine(k, &mid) - m).length());
            }
        }
        let _ = d0;
        let better = best.as_ref().is_none_or(|b| dev < b.3);
        if better {
            best = Some((base.clone(), far, mid, dev));
        }
        if dev <= tol || n > 2048 {
            break;
        }
        let mids: Vec<f64> = spans.iter().map(|&(a, b)| 0.5 * (a + b)).collect();
        base = base.refine_knots(&mids)?;
    }
    let (base, far, mid, _) = best.ok_or(GeomError::InvalidParameter("strip fit failed"))?;
    let p = base.degree();
    let hom = base.control_points_hom();
    let n = hom.len();
    let nv = if crowned { 3 } else { 2 };
    let mut pts = Vec::with_capacity(n * nv);
    let mut wts = Vec::with_capacity(n * nv);
    for (i, &h) in hom.iter().enumerate() {
        pts.push(h_proj(h));
        if crowned {
            pts.push(mid[i]);
        }
        pts.push(far[i]);
        wts.extend(std::iter::repeat_n(h.w, nv));
    }
    NurbsSurface::new(
        p,
        nv - 1,
        base.knots().to_vec(),
        bezier_knots(nv - 1),
        n,
        nv,
        &pts,
        &wts,
    )
}

/// Alias **Draft**: sweeps `curve` (parameter `u`) along rulings `D(u)` (parameter `v ∈ [0, 1]`) of
/// length `length`, where every ruling is perpendicular to the curve tangent `T` and the surface
/// tangent plane `span(T, D)` makes *exactly* `draft_angle` (radians, `|θ| < π/2`) with
/// `pull_direction` (positive angles tilt toward `T × ẑ⊥`). `crown` adds a quadratic mid-span bulge
/// along the surface normal. The `v = 0` edge is the exact input curve (including rational weights).
pub fn draft_surface(
    curve: &NurbsCurve,
    pull_direction: DVec3,
    draft_angle: f64,
    length: f64,
    crown: f64,
) -> Result<NurbsSurface, GeomError> {
    let plen = pull_direction.length();
    if !plen.is_finite() || plen <= 1e-300 {
        return Err(GeomError::InvalidParameter("pull_direction cannot be zero"));
    }
    if !(draft_angle.is_finite() && draft_angle.abs() < std::f64::consts::FRAC_PI_2) {
        return Err(GeomError::InvalidParameter(
            "draft_angle must satisfy |angle| < pi/2",
        ));
    }
    let z = pull_direction.normalize();
    let sin_t = draft_angle.sin();
    direction_field_strip(curve, length, crown, |_, e| {
        let sp = e.d1.length();
        if !sp.is_finite() || sp <= 1e-300 {
            return Err(GeomError::InvalidParameter(
                "draft curve has a vanishing tangent",
            ));
        }
        let t = e.d1 / sp;
        let zp = z - t * z.dot(t);
        let zl = zp.length();
        if zl < 1e-9 {
            return Err(GeomError::InvalidParameter(
                "draft curve tangent is parallel to the pull direction",
            ));
        }
        let zh = zp / zl;
        let m = t.cross(zh);
        let sb = sin_t / zl;
        if sb.abs() > 1.0 {
            return Err(GeomError::InvalidParameter(
                "draft angle unreachable for this curve / pull configuration",
            ));
        }
        let cb = (1.0 - sb * sb).sqrt();
        let d = zh * cb + m * sb;
        Ok((d, t.cross(d).normalize()))
    })
}

fn flange_dir(
    nb: DVec3,
    d1: DVec3,
    outward: Option<DVec3>,
    ca: f64,
    sa: f64,
) -> Result<(DVec3, DVec3), GeomError> {
    let sp = d1.length();
    if !sp.is_finite() || sp <= 1e-300 {
        return Err(GeomError::InvalidParameter(
            "flange base curve has a vanishing tangent",
        ));
    }
    let t = d1 / sp;
    let x = nb.cross(t);
    let xlen = x.length();
    if !xlen.is_finite() || xlen <= 1e-12 {
        return Err(GeomError::InvalidParameter(
            "flange base curve is parallel to the surface normal",
        ));
    }
    let mut x = x.normalize();
    if let Some(o) = outward
        && x.dot(o) < 0.0
    {
        x = -x;
    }
    let d = x * ca + nb * sa;
    Ok((d, t.cross(d).normalize()))
}

/// Alias **Flange**: ruled (optionally crowned) surface of `length` leaving `base` along a boundary
/// edge or a curve-on-surface. The ruling `D = cos(angle)·X + sin(angle)·N_b` is perpendicular to
/// the base curve, where `N_b` is the base unit normal (`S_u × S_v`) and `X` the in-surface
/// direction perpendicular to the curve (pointing *out of* the surface for `Boundary`, and
/// `N_b × T` for `CurveOnSurface`). `angle = 0` continues the base tangent plane, `±π/2` is
/// perpendicular (flip side by sign). The `v = 0` edge is the exact base iso-curve / input curve.
pub fn flange_surface(
    base: &NurbsSurface,
    along: FlangeEdge<'_>,
    angle: f64,
    length: f64,
    crown: f64,
) -> Result<NurbsSurface, GeomError> {
    if !(angle.is_finite() && angle.abs() <= std::f64::consts::PI) {
        return Err(GeomError::InvalidParameter(
            "flange angle must lie in [-pi, pi]",
        ));
    }
    let (ca, sa) = (angle.cos(), angle.sin());
    match along {
        FlangeEdge::Boundary(edge) => {
            let (u0, u1) = base.domain_u();
            let (v0, v1) = base.domain_v();
            let curve = iso_of_edge(base, edge)?;
            direction_field_strip(&curve, length, crown, |t, e| {
                let (u, v) = match edge {
                    EdgeSide::U0 => (u0, t),
                    EdgeSide::U1 => (u1, t),
                    EdgeSide::V0 => (t, v0),
                    EdgeSide::V1 => (t, v1),
                };
                let se = base.evaluate(u, v);
                let nb = robust_normal(base, u, v).ok_or_else(no_normal)?;
                let outward = match edge {
                    EdgeSide::U0 => -se.du,
                    EdgeSide::U1 => se.du,
                    EdgeSide::V0 => -se.dv,
                    EdgeSide::V1 => se.dv,
                };
                flange_dir(nb, e.d1, Some(outward), ca, sa)
            })
        }
        FlangeEdge::CurveOnSurface(c) => direction_field_strip(c, length, crown, |_, e| {
            let (u, v, _, _) = base.closest_point(e.point);
            let nb = robust_normal(base, u, v).ok_or_else(no_normal)?;
            flange_dir(nb, e.d1, None, ca, sa)
        }),
    }
}

// =====================================================================================
// Surface Extend
// =====================================================================================

/// Alias **Surface Extend**: extends `surface` beyond `edge` so that the extension iso-curves have
/// (mean) arc length `distance`, and returns the single joined `NurbsSurface` (original parameters
/// are preserved; the extension occupies new parameter range beyond the edge).
///
/// - `Linear`: homogeneous first-order Taylor strip `Hʷ + λ(Hʷ_{n−1} − Hʷ_{n−2})` — straight rulings,
///   exact parametric `C1` (hence `G1`) for rational and polynomial surfaces.
/// - `Circular`: every extension iso-curve is fitted to the circular arc tangent to `S_u` with the
///   surface normal curvature `κ_n = N·S_uu / |S_u|²` and exact arc length `distance` (`G2`).
/// - `Natural`: exact analytic continuation of the boundary span (homogeneous de Casteljau
///   extrapolation), i.e. the same polynomial/rational patch continued (`G∞`).
pub fn extend_surface(
    surface: &NurbsSurface,
    edge: EdgeSide,
    distance: f64,
    mode: SurfaceExtendMode,
) -> Result<NurbsSurface, GeomError> {
    if !(distance > 0.0 && distance.is_finite()) {
        return Err(GeomError::InvalidParameter(
            "extension distance must be positive",
        ));
    }
    let work = match edge {
        EdgeSide::U1 => surface.clone(),
        EdgeSide::U0 => surface.reverse_u(),
        EdgeSide::V1 => transpose(surface)?,
        EdgeSide::V0 => transpose(surface)?.reverse_u(),
    };
    let (w0, w1) = work.domain_u();
    let ext = extend_u1(&work, distance, mode)?;
    let (e0, e1) = ext.domain_u();
    let delta = (e1 - e0) - (w1 - w0);
    match edge {
        EdgeSide::U1 => Ok(ext),
        EdgeSide::U0 => shift_u(&ext.reverse_u(), -delta),
        EdgeSide::V1 => transpose(&ext),
        EdgeSide::V0 => transpose(&shift_u(&ext.reverse_u(), -delta)?),
    }
}

fn extend_u1(
    s: &NurbsSurface,
    dist: f64,
    mode: SurfaceExtendMode,
) -> Result<NurbsSurface, GeomError> {
    let p = s.deg_u();
    let (nu, nv) = (s.nu(), s.nv());
    let ku = s.knots_u();
    let (_, u_max) = s.domain_u();
    if ku[nu..].iter().any(|&k| k != u_max) {
        return Err(GeomError::InvalidParameter(
            "surface extension requires a clamped knot vector at the extended edge",
        ));
    }
    let u_prev = ku[nu - 1];
    let span_len = u_max - u_prev;
    if !span_len.is_finite() || span_len <= 0.0 {
        return Err(GeomError::InvalidParameter(
            "degenerate last knot span at the extended edge",
        ));
    }
    let (v0, v1) = s.domain_v();
    let (deg_v, kv) = (s.deg_v(), s.knots_v());
    let stations = linspace(v0, v1, 33);
    let mean_su = stations
        .iter()
        .map(|&v| s.evaluate(u_max, v).du.length())
        .sum::<f64>()
        / stations.len() as f64;
    if !mean_su.is_finite() || mean_su <= 1e-300 {
        return Err(GeomError::InvalidParameter(
            "cannot extend across a collapsed edge (vanishing cross derivative)",
        ));
    }
    let h = s.control_points_hom();

    match mode {
        SurfaceExtendMode::Linear => {
            // Keep extension weights constant along `t` (`w_{k,j} = w_{last,j}`) so every iso-curve
            // is an exact Euclidean straight line with zero projective horizon or weight pole for
            // any `dist in (0, +inf)`, while matching `S_u(u_max, v)` exactly (C1/G1).
            let h_last: Vec<DVec4> = (0..nv).map(|j| h[(nu - 1) * nv + j]).collect();
            let h_prev: Vec<DVec4> = (0..nv).map(|j| h[(nu - 2) * nv + j]).collect();
            let p0: Vec<DVec3> = h_last.iter().map(|&q| h_proj(q)).collect();
            let w0: Vec<f64> = h_last.iter().map(|q| q.w).collect();

            let c0 = h_prev[0].w / h_last[0].w;
            let separable = h_prev
                .iter()
                .zip(h_last.iter())
                .all(|(hp, hl)| ((hp.w / hl.w) - c0).abs() <= 1e-12 * c0.abs().max(1.0));

            let d_ctrl: Vec<DVec3> = if separable {
                let fac = (p as f64 / span_len) * c0;
                (0..nv)
                    .map(|j| (p0[j] - h_proj(h_prev[j])) * fac)
                    .collect()
            } else {
                let pv = span_samples(kv, deg_v, nv, 2 * deg_v + 4);
                let bv = Collocation::new(deg_v, kv, nv, &pv, Some(&w0));
                let su_t: Vec<DVec3> = pv.iter().map(|&v| s.evaluate(u_max, v).du).collect();
                let mut locked = vec![None; nv];
                if kv[..=deg_v].iter().all(|&k| k == kv[0]) {
                    locked[0] = Some(su_t[0]);
                }
                if kv[nv..].iter().all(|&k| k == kv[nv + deg_v]) {
                    locked[nv - 1] = Some(su_t[su_t.len() - 1]);
                }
                ls_fit_locked(&bv, &su_t, &locked)?
            };

            let st_basis = Collocation::new(deg_v, kv, nv, &stations, Some(&w0));
            let mean_d = (0..stations.len())
                .map(|k| st_basis.combine(k, &d_ctrl).length())
                .sum::<f64>()
                / stations.len() as f64;
            if !mean_d.is_finite() || mean_d <= 1e-300 {
                return Err(GeomError::InvalidParameter(
                    "cannot extend across a collapsed edge (vanishing cross derivative)",
                ));
            }
            let delta = dist / mean_d;
            let mut rows: Vec<Vec<DVec4>> = (0..=p)
                .map(|k| {
                    let frac = (k as f64) / (p as f64) * delta;
                    (0..nv)
                        .map(|j| h_from(p0[j] + d_ctrl[j] * frac, w0[j]))
                        .collect()
                })
                .collect();
            rows[0] = h_last;
            join_strip_u1(s, &rows, &bezier_knots(p), delta)
        }
        SurfaceExtendMode::Natural => {
            let mult = ku.iter().filter(|&&k| k == u_prev).count();
            let mut bz = s.clone();
            for _ in mult..p {
                bz = bz.insert_knot_u(u_prev)?;
            }
            let nb = bz.nu();
            let hb = bz.control_points_hom();
            let bez: Vec<Vec<DVec4>> = (0..=p)
                .map(|r| (0..nv).map(|j| hb[(nb - 1 - p + r) * nv + j]).collect())
                .collect();
            let ext_rows = |delta: f64| -> Vec<Vec<DVec4>> {
                let tau = 1.0 + delta / span_len;
                let mut rows = vec![vec![DVec4::ZERO; nv]; p + 1];
                for j in 0..nv {
                    let mut tri: Vec<DVec4> = (0..=p).map(|r| bez[r][j]).collect();
                    rows[0][j] = tri[p];
                    for k in 1..=p {
                        for i in 0..=(p - k) {
                            tri[i] = (1.0 - tau) * tri[i] + tau * tri[i + 1];
                        }
                        rows[k][j] = tri[p - k];
                    }
                }
                rows
            };
            let arc = |delta: f64| -> Result<f64, GeomError> {
                let rows = ext_rows(delta);
                if rows.iter().flatten().any(|h| !h.w.is_finite() || h.w <= 0.0) {
                    // Signal bracket overshoot past a rational weight pole so bisection backs off.
                    return Ok(f64::INFINITY);
                }
                let flat: Vec<DVec4> = rows.concat();
                let strip =
                    surface_from_hom(p, deg_v, bezier_knots(p), kv.to_vec(), p + 1, nv, &flat)?;
                let len = stations
                    .iter()
                    .map(|&v| gauss_01(|t| strip.evaluate(t, v).du.length()))
                    .sum::<f64>()
                    / stations.len() as f64;
                if !len.is_finite() {
                    return Ok(f64::INFINITY);
                }
                Ok(len)
            };
            let delta = solve_increasing(arc, dist, dist / mean_su, f64::INFINITY)?;
            let final_rows = ext_rows(delta);
            if final_rows
                .iter()
                .flatten()
                .any(|h| !h.w.is_finite() || h.w <= 0.0)
            {
                return Err(GeomError::InvalidParameter(
                    "natural extension produces non-positive weights; reduce distance",
                ));
            }
            join_strip_u1(s, &final_rows, &bezier_knots(p), delta)
        }
        SurfaceExtendMode::Circular => extend_u1_circular(s, dist, mean_su),
    }
}

/// Circular-arc point at arc length `s` from `e` with unit tangent `t`, unit normal `n`, curvature `k`.
fn arc_point(e: DVec3, t: DVec3, n: DVec3, k: f64, s: f64) -> DVec3 {
    let ks = k * s;
    let (a, b) = if ks.abs() < 1e-4 {
        let s2 = s * s;
        (s - k * k * s2 * s / 6.0, 0.5 * k * s2 - k * k * k * s2 * s2 / 24.0)
    } else {
        (ks.sin() / k, (1.0 - ks.cos()) / k)
    };
    e + t * a + n * b
}

fn extend_u1_circular(s: &NurbsSurface, dist: f64, mean_su: f64) -> Result<NurbsSurface, GeomError> {
    let mut work = s.clone();
    while work.deg_u() < 3 {
        work = work.elevate_u()?;
    }
    let p = work.deg_u();
    let (nu, nv) = (work.nu(), work.nv());
    let (_, u_max) = work.domain_u();
    let (deg_v, kv) = (work.deg_v(), work.knots_v().to_vec());
    let h = work.control_points_hom();
    let q0: Vec<DVec3> = (0..nv).map(|j| h_proj(h[(nu - 1) * nv + j])).collect();
    let wj: Vec<f64> = (0..nv).map(|j| h[(nu - 1) * nv + j].w).collect();

    let pv = span_samples(&kv, deg_v, nv, (2 * deg_v + 4).max(12));
    let bv = Collocation::new(deg_v, &kv, nv, &pv, Some(&wj));
    let c = dist / mean_su;
    struct Station {
        e: DVec3,
        t: DVec3,
        n: DVec3,
        k: f64,
        sigma: f64,
    }
    let mut st = Vec::with_capacity(pv.len());
    let mut kmax = 0.0_f64;
    for &v in &pv {
        let ev = work.evaluate(u_max, v);
        let sl = ev.du.length();
        if !sl.is_finite() || sl <= 1e-300 {
            return Err(GeomError::InvalidParameter(
                "cannot extend across a collapsed edge (vanishing cross derivative)",
            ));
        }
        let n = robust_normal(&work, u_max, v).ok_or_else(no_normal)?;
        let k = n.dot(ev.duu) / (sl * sl);
        kmax = kmax.max(k.abs());
        st.push(Station {
            e: ev.point,
            t: ev.du / sl,
            n,
            k,
            sigma: (c * sl).clamp(0.05 * dist, 1.95 * dist),
        });
    }
    let spans_t = ((kmax * dist / (std::f64::consts::PI / 6.0)).ceil() as usize).clamp(2, 32);
    let n_t = p + spans_t;
    let kt = uniform_knots(p, spans_t, 0.0, 1.0);
    let span0 = find_knot_span(n_t, p, 0.0, &kt);
    let ders = bspline_basis_derivs(span0, 0.0, p, 2, &kt);
    let (b1, b2) = (&ders[1], &ders[2]);

    // Arc parameterization s(t) = σ t + (L − σ) t²: s'(0) = σ (≈ c|S_u|, parametric C1), s(1) = L.
    let mut ctrl = vec![DVec3::ZERO; n_t * nv];
    ctrl[..nv].copy_from_slice(&q0);
    let t1: Vec<DVec3> = st.iter().map(|x| x.t * x.sigma).collect();
    let free = vec![None; nv];
    let z1 = ls_fit_locked(&bv, &t1, &free)?;
    for j in 0..nv {
        ctrl[nv + j] = (z1[j] - q0[j] * b1[0]) / b1[1];
    }
    let t2: Vec<DVec3> = st
        .iter()
        .map(|x| x.t * (2.0 * (dist - x.sigma)) + x.n * (x.sigma * x.sigma * x.k))
        .collect();
    let z2 = ls_fit_locked(&bv, &t2, &free)?;
    for j in 0..nv {
        ctrl[2 * nv + j] = (z2[j] - q0[j] * b2[0] - ctrl[nv + j] * b2[1]) / b2[2];
    }
    let pt = linspace(0.0, 1.0, (8 * n_t).max(32));
    let bt = Collocation::new(p, &kt, n_t, &pt, None);
    let mut targets = Vec::with_capacity(pt.len() * pv.len());
    for &t in &pt {
        for x in &st {
            let sarc = x.sigma * t + (dist - x.sigma) * t * t;
            targets.push(arc_point(x.e, x.t, x.n, x.k, sarc));
        }
    }
    tensor_fit_rect(&bt, &bv, &targets, &mut ctrl, (3, n_t), (0, nv))?;
    let mut rows: Vec<Vec<DVec4>> = (0..n_t)
        .map(|i| (0..nv).map(|j| h_from(ctrl[i * nv + j], wj[j])).collect())
        .collect();
    rows[0] = (0..nv).map(|j| h[(nu - 1) * nv + j]).collect();
    join_strip_u1(&work, &rows, &kt, c)
}

// =====================================================================================
// Rebuild & Offset
// =====================================================================================

/// Builds a clamped knot vector of degree `target_deg` over `orig_knots`'s domain by subdividing
/// each non-degenerate original span `subdiv` times and preserving reduced (`C¹`) continuity at
/// interior breakpoints whose original multiplicity exceeded 1 (e.g., rational circle/sphere seams).
fn offset_knots(
    orig_knots: &[f64],
    orig_deg: usize,
    orig_n: usize,
    target_deg: usize,
    subdiv: usize,
) -> Vec<f64> {
    let subdiv = subdiv.max(1);
    let d0 = orig_knots[orig_deg];
    let d1 = orig_knots[orig_n];
    let tol = 1e-12 * (d1 - d0).abs().max(1e-300);

    let mut breaks: Vec<(f64, usize)> = Vec::new();
    for &k in &orig_knots[orig_deg..=orig_n] {
        if k <= d0 + tol || k >= d1 - tol {
            continue;
        }
        if let Some(last) = breaks.last_mut()
            && (last.0 - k).abs() <= tol
        {
            last.1 += 1;
        } else {
            breaks.push((k, 1));
        }
    }

    let mut out = vec![d0; target_deg + 1];
    let mut prev = d0;
    for &(bk, orig_mult) in &breaks {
        for r in 1..subdiv {
            out.push(prev + (bk - prev) * (r as f64) / (subdiv as f64));
        }
        let mult = if orig_mult >= 2 || orig_deg.saturating_sub(orig_mult) <= 1 {
            target_deg.saturating_sub(1).max(1)
        } else {
            1
        };
        out.extend(std::iter::repeat_n(bk, mult));
        prev = bk;
    }
    for r in 1..subdiv {
        out.push(prev + (d1 - prev) * (r as f64) / (subdiv as f64));
    }
    out.extend(std::iter::repeat_n(d1, target_deg + 1));
    out
}

/// Fits a non-rational tensor-product B-spline with arbitrary clamped knot vectors `(ku, kv)` to
/// `f` with exactly interpolated corners, corner-locked boundary-curve fits, and an exact separable
/// least-squares interior.
fn fit_surface_sampler_knots<F>(
    f: F,
    deg_u: usize,
    deg_v: usize,
    ku: Vec<f64>,
    kv: Vec<f64>,
) -> Result<NurbsSurface, GeomError>
where
    F: Fn(f64, f64) -> Result<DVec3, GeomError>,
{
    let nu = ku.len() - deg_u - 1;
    let nv = kv.len() - deg_v - 1;
    let su = span_count(&ku, deg_u, nu);
    let sv = span_count(&kv, deg_v, nv);
    let per_u = ((4 * nu).max(24).div_ceil(su)).max(deg_u + 2);
    let per_v = ((4 * nv).max(24).div_ceil(sv)).max(deg_v + 2);
    let pu = span_samples(&ku, deg_u, nu, per_u);
    let pv = span_samples(&kv, deg_v, nv, per_v);
    let (nsu, nsv) = (pu.len(), pv.len());
    let mut grid = Vec::with_capacity(nsu * nsv);
    for &u in &pu {
        for &v in &pv {
            grid.push(f(u, v)?);
        }
    }
    let bu = Collocation::new(deg_u, &ku, nu, &pu, None);
    let bv = Collocation::new(deg_v, &kv, nv, &pv, None);
    let mut ctrl = vec![DVec3::ZERO; nu * nv];

    let fit_edge = |basis: &Collocation, tg: Vec<DVec3>| -> Result<Vec<DVec3>, GeomError> {
        let n = basis.n;
        let mut locked = vec![None; n];
        locked[0] = Some(tg[0]);
        locked[n - 1] = Some(tg[tg.len() - 1]);
        ls_fit_locked(basis, &tg, &locked)
    };
    let row_v0 = fit_edge(&bu, (0..nsu).map(|k| grid[k * nsv]).collect())?;
    let row_v1 = fit_edge(&bu, (0..nsu).map(|k| grid[k * nsv + nsv - 1]).collect())?;
    let col_u0 = fit_edge(&bv, (0..nsv).map(|l| grid[l]).collect())?;
    let col_u1 = fit_edge(&bv, (0..nsv).map(|l| grid[(nsu - 1) * nsv + l]).collect())?;
    for i in 0..nu {
        ctrl[i * nv] = row_v0[i];
        ctrl[i * nv + nv - 1] = row_v1[i];
    }
    for j in 0..nv {
        ctrl[j] = col_u0[j];
        ctrl[(nu - 1) * nv + j] = col_u1[j];
    }
    tensor_fit_rect(&bu, &bv, &grid, &mut ctrl, (1, nu - 1), (1, nv - 1))?;
    NurbsSurface::new(deg_u, deg_v, ku, kv, nu, nv, &ctrl, &vec![1.0; nu * nv])
}

/// Fits a non-rational tensor-product B-spline of Explicit Control `control` over `du × dv` to the
/// point sampler `f` with exactly interpolated corners, corner-locked boundary-curve fits, and an
/// exact separable least-squares interior.
fn fit_surface_sampler<F>(
    f: F,
    du: (f64, f64),
    dv: (f64, f64),
    control: SurfaceExplicitControl,
) -> Result<NurbsSurface, GeomError>
where
    F: Fn(f64, f64) -> Result<DVec3, GeomError>,
{
    let ku = uniform_knots(control.deg_u, control.spans_u, du.0, du.1);
    let kv = uniform_knots(control.deg_v, control.spans_v, dv.0, dv.1);
    fit_surface_sampler_knots(f, control.deg_u, control.deg_v, ku, kv)
}

/// Alias **Explicit Control Surface Rebuild**: refits any `ParametricSurface` to a non-rational
/// B-spline of exact `(deg_u, deg_v, spans_u, spans_v)` over the same parameter domain, with exactly
/// interpolated corners and locked (corner-constrained least-squares) boundary curves. Reports the
/// worst parametric position deviation and normal deviation over a dense validation grid.
pub fn rebuild_surface<S: ParametricSurface + ?Sized>(
    surface: &S,
    control: SurfaceExplicitControl,
) -> Result<RebuildSurfaceResult, GeomError> {
    control.validate()?;
    let du = surface.domain_u();
    let dv = surface.domain_v();
    let rebuilt = fit_surface_sampler(|u, v| Ok(surface.evaluate(u, v).point), du, dv, control)?;
    let mu = (4 * control.nu() + 1).clamp(41, 241);
    let mv = (4 * control.nv() + 1).clamp(41, 241);
    let mut max_pos = 0.0_f64;
    let mut max_ang = 0.0_f64;
    for &u in &linspace(du.0, du.1, mu) {
        for &v in &linspace(dv.0, dv.1, mv) {
            let a = surface.evaluate(u, v).point;
            let b = rebuilt.evaluate(u, v).point;
            max_pos = max_pos.max((a - b).length());
            if let (Some(na), Some(nb)) = (robust_normal(surface, u, v), robust_normal(&rebuilt, u, v))
            {
                max_ang = max_ang.max(angle_deg(na, nb));
            }
        }
    }
    Ok(RebuildSurfaceResult {
        surface: rebuilt,
        max_position_deviation: max_pos,
        max_normal_deviation_deg: max_ang,
    })
}

/// Alias **Surface Offset**: fits a NURBS approximation of the offset `S(u, v) + d·N(u, v)`.
///
/// - Planar inputs are offset *exactly* by translating the (rational) control net.
/// - With `explicit = Some(control)` the offset is fitted at that Explicit Control.
/// - Otherwise degrees `(max(p, 3), max(q, 3))` are used, reduced-continuity (`C¹`) interior
///   breakpoints of `surface` are preserved, and spans are refined selectively per direction (up to
///   64 spans per direction) until the certified deviation is `<= tol`.
///
/// Validity: `R_min` is the minimum principal radius of curvature of the input (First & Second
/// Fundamental Forms); `has_self_intersection_risk = |d| >= R_min`.
pub fn offset_surface_nurbs(
    surface: &NurbsSurface,
    distance: f64,
    tol: f64,
    explicit: Option<SurfaceExplicitControl>,
) -> Result<OffsetSurfaceResult, GeomError> {
    if !distance.is_finite() {
        return Err(GeomError::InvalidParameter("offset distance must be finite"));
    }
    if explicit.is_none() && !(tol > 0.0 && tol.is_finite()) {
        return Err(GeomError::InvalidParameter("offset tolerance must be positive"));
    }
    if let Some(c) = explicit {
        c.validate()?;
    }
    let samples = (8 * surface.nu().max(surface.nv())).clamp(33, 129);
    let r_min = min_principal_radius(surface, samples);
    let risk = distance.abs() >= r_min;
    let du = surface.domain_u();
    let dv = surface.domain_v();
    let exact = |u: f64, v: f64| -> Result<DVec3, GeomError> {
        let p = surface.evaluate(u, v).point;
        let n = robust_normal(surface, u, v).ok_or_else(no_normal)?;
        Ok(p + n * distance)
    };
    let measure_directional =
        |cand: &NurbsSurface, mu: usize, mv: usize| -> Result<(f64, f64, f64), GeomError> {
            let us = linspace(du.0, du.1, mu);
            let vs = linspace(dv.0, dv.1, mv);
            let mut errs = Vec::with_capacity(mu * mv);
            let mut dev = 0.0_f64;
            for &u in &us {
                for &v in &vs {
                    let e = cand.evaluate(u, v).point - exact(u, v)?;
                    dev = dev.max(e.length());
                    errs.push(e);
                }
            }
            let mut err_u = 0.0_f64;
            for iv in 0..mv {
                let mut mean = DVec3::ZERO;
                for iu in 0..mu {
                    mean += errs[iu * mv + iv];
                }
                mean = mean / (mu as f64);
                for iu in 0..mu {
                    err_u = err_u.max((errs[iu * mv + iv] - mean).length());
                }
            }
            let mut err_v = 0.0_f64;
            for iu in 0..mu {
                let mut mean = DVec3::ZERO;
                for iv in 0..mv {
                    mean += errs[iu * mv + iv];
                }
                mean = mean / (mv as f64);
                for iv in 0..mv {
                    err_v = err_v.max((errs[iu * mv + iv] - mean).length());
                }
            }
            Ok((dev, err_u, err_v))
        };

    // Exact planar path.
    let grid = linspace(0.0, 1.0, 17);
    let n0 = robust_normal(surface, du.0, dv.0).ok_or_else(no_normal)?;
    let mut planar = true;
    'outer: for &a in &grid {
        for &b in &grid {
            let n = robust_normal(surface, du.0 + a * (du.1 - du.0), dv.0 + b * (dv.1 - dv.0))
                .ok_or_else(no_normal)?;
            if (n - n0).length() > 1e-13 {
                planar = false;
                break 'outer;
            }
        }
    }
    if planar && explicit.is_none() {
        let hom: Vec<DVec4> = surface
            .control_points_hom()
            .iter()
            .map(|&h| h + h.w * DVec4::new(n0.x * distance, n0.y * distance, n0.z * distance, 0.0))
            .collect();
        let off = surface_from_hom(
            surface.deg_u(),
            surface.deg_v(),
            surface.knots_u().to_vec(),
            surface.knots_v().to_vec(),
            surface.nu(),
            surface.nv(),
            &hom,
        )?;
        let (dev, _, _) = measure_directional(&off, 33, 33)?;
        return Ok(OffsetSurfaceResult {
            surface: off,
            max_deviation: dev,
            min_radius_of_curvature: r_min,
            has_self_intersection_risk: risk,
        });
    }

    let check = |cand: &NurbsSurface| {
        (
            (2 * cand.nu() + 1).clamp(33, 129),
            (2 * cand.nv() + 1).clamp(33, 129),
        )
    };
    if let Some(c) = explicit {
        let off = fit_surface_sampler(exact, du, dv, c)?;
        let (mu, mv) = check(&off);
        let (dev, _, _) = measure_directional(&off, mu, mv)?;
        return Ok(OffsetSurfaceResult {
            surface: off,
            max_deviation: dev,
            min_radius_of_curvature: r_min,
            has_self_intersection_risk: risk,
        });
    }
    const MAX_ADAPTIVE_SPANS: usize = 64;
    let deg_u = surface.deg_u().clamp(3, MAX_BEZIER_DEGREE);
    let deg_v = surface.deg_v().clamp(3, MAX_BEZIER_DEGREE);
    let base_su = span_count(surface.knots_u(), surface.deg_u(), surface.nu());
    let base_sv = span_count(surface.knots_v(), surface.deg_v(), surface.nv());
    let max_sub_u = (MAX_ADAPTIVE_SPANS / base_su).max(1);
    let max_sub_v = (MAX_ADAPTIVE_SPANS / base_sv).max(1);
    let mut sub_u = if base_su == 1 && surface.deg_u() > 1 {
        2
    } else {
        1
    }
    .min(max_sub_u);
    let mut sub_v = if base_sv == 1 && surface.deg_v() > 1 {
        2
    } else {
        1
    }
    .min(max_sub_v);
    let mut best: Option<(NurbsSurface, f64)> = None;
    loop {
        let ku = offset_knots(surface.knots_u(), surface.deg_u(), surface.nu(), deg_u, sub_u);
        let kv = offset_knots(surface.knots_v(), surface.deg_v(), surface.nv(), deg_v, sub_v);
        let off = fit_surface_sampler_knots(exact, deg_u, deg_v, ku, kv)?;
        let (mu, mv) = check(&off);
        let (dev, err_u, err_v) = measure_directional(&off, mu, mv)?;
        if best.as_ref().is_none_or(|b| dev < b.1) {
            best = Some((off, dev));
        }
        if dev <= tol {
            break;
        }
        let need_u = err_u > 0.25 * tol || err_v <= 0.25 * tol;
        let need_v = err_v > 0.25 * tol || err_u <= 0.25 * tol;
        let next_u = if need_u {
            (sub_u * 2).min(max_sub_u)
        } else {
            sub_u
        };
        let next_v = if need_v {
            (sub_v * 2).min(max_sub_v)
        } else {
            sub_v
        };
        if next_u == sub_u && next_v == sub_v {
            break;
        }
        sub_u = next_u;
        sub_v = next_v;
    }
    let (off, dev) = best.ok_or(GeomError::InvalidParameter("offset fit failed"))?;
    Ok(OffsetSurfaceResult {
        surface: off,
        max_deviation: dev,
        min_radius_of_curvature: r_min,
        has_self_intersection_risk: risk,
    })
}
