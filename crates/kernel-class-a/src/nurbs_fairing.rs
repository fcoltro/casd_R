//! Native multi-span rational NURBS **Fairing** (Alias AutoStudio thin-plate & curve smoothing):
//! - [`nurbs_thin_plate_energy`]: per-knot-span Gauss–Legendre thin-plate bending energy
//!   `∫∫ (‖S_uu‖² + 2‖S_uv‖² + ‖S_vv‖²) du dv` exact over arbitrary multi-span polynomial & rational NURBS
//! - [`fair_nurbs_surface`]: multi-span NURBS thin-plate + optional membrane stretch + soft fidelity
//!   fairing with independent per-edge lock levels (`Free`, `G0`, `G1`, `G2`, `G3`), preserving exact
//!   degrees, knot vectors, and rational weights (Explicit Control)
//! - [`nurbs_curve_bending_energy`] and [`fair_nurbs_curve`]: multi-span NURBS curve bending
//!   (`∫ ‖C''(t)‖² dt`) + curvature-variation (`∫ ‖C'''(t)‖² dt`) smoothing with independent
//!   `start_lock` / `end_lock` (`Free`..`G3`), preserving exact degree, knots, and rational weights

use kernel_geom::{GeomError, NurbsCurve, NurbsSurface, ParametricCurve, ParametricSurface};
use kernel_math::{
    DVec3, DVec4, SparseTripletBuilder, bspline_basis_derivs, find_knot_span, solve_spd_multi_rhs,
};

use crate::ClassAError;
use crate::continuity::Continuity;

/// 6-point Gauss–Legendre quadrature on `[0, 1]` (exact for polynomials up to degree 11).
const GL6_NODES: [f64; 6] = [
    0.033_765_242_898_423_97,
    0.169_395_306_766_867_7,
    0.380_690_406_958_401_5,
    0.619_309_593_041_598_5,
    0.830_604_693_233_132_4,
    0.966_234_757_101_576,
];

const GL6_WEIGHTS: [f64; 6] = [
    0.085_662_246_189_585_25,
    0.180_380_786_524_069_3,
    0.233_956_967_286_345_52,
    0.233_956_967_286_345_52,
    0.180_380_786_524_069_3,
    0.085_662_246_189_585_25,
];

/// 8-point Gauss–Legendre quadrature on `[0, 1]` (exact for polynomials up to degree 15).
const GL8_NODES: [f64; 8] = [
    0.019_855_071_751_231_86,
    0.101_666_761_293_186_58,
    0.237_233_795_041_835_5,
    0.408_282_678_752_175_1,
    0.591_717_321_247_825,
    0.762_766_204_958_164_5,
    0.898_333_238_706_813_5,
    0.980_144_928_248_768_2,
];

const GL8_WEIGHTS: [f64; 8] = [
    0.050_614_268_145_188_09,
    0.111_190_517_226_687_23,
    0.156_853_322_938_943_7,
    0.181_341_891_689_181,
    0.181_341_891_689_181,
    0.156_853_322_938_943_7,
    0.111_190_517_226_687_23,
    0.050_614_268_145_188_09,
];

/// 12-point Gauss–Legendre quadrature on `[0, 1]` (exact for polynomials up to degree 23).
const GL12_NODES: [f64; 12] = [
    0.009_219_682_876_640_38,
    0.047_941_371_814_762_6,
    0.115_048_662_902_847_65,
    0.206_341_022_856_691_26,
    0.316_084_250_500_909_94,
    0.437_383_295_744_265_54,
    0.562_616_704_255_734_4,
    0.683_915_749_499_090_1,
    0.793_658_977_143_308_7,
    0.884_951_337_097_152_4,
    0.952_058_628_185_237_4,
    0.990_780_317_123_359_6,
];

const GL12_WEIGHTS: [f64; 12] = [
    0.023_587_668_193_255_92,
    0.053_469_662_997_659_28,
    0.080_039_164_271_673_17,
    0.101_583_713_361_532_92,
    0.116_746_268_269_177_39,
    0.124_573_522_906_701_44,
    0.124_573_522_906_701_44,
    0.116_746_268_269_177_39,
    0.101_583_713_361_532_92,
    0.080_039_164_271_673_17,
    0.053_469_662_997_659_28,
    0.023_587_668_193_255_92,
];

/// Threshold above which the SPD fairing system switches from dense Cholesky to sparse IC(0)-PCG.
const DENSE_SOLVE_THRESHOLD: usize = 300;

/// Per-edge (or curve-end) continuity lock level during multi-span NURBS fairing.
#[derive(Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord, Hash)]
pub enum NurbsEdgeLock {
    /// Boundary control points are free to move.
    Free,
    /// Locks 1 boundary CV layer (preserves exact G0 position).
    G0,
    /// Locks 2 boundary CV layers (preserves exact G1 tangent / tangent plane).
    G1,
    /// Locks 3 boundary CV layers (preserves exact G2 curvature).
    G2,
    /// Locks 4 boundary CV layers (preserves exact G3 curvature rate).
    G3,
}

impl NurbsEdgeLock {
    /// Number of boundary CV rows/columns locked by this constraint (`0..=4`).
    #[inline]
    pub const fn locked_rows(self) -> usize {
        match self {
            Self::Free => 0,
            Self::G0 => 1,
            Self::G1 => 2,
            Self::G2 => 3,
            Self::G3 => 4,
        }
    }
}

impl From<Continuity> for NurbsEdgeLock {
    #[inline]
    fn from(c: Continuity) -> Self {
        match c {
            Continuity::G0 => Self::G0,
            Continuity::G1 => Self::G1,
            Continuity::G2 => Self::G2,
            Continuity::G3 => Self::G3,
        }
    }
}

/// Configuration for multi-span rational NURBS surface fairing ([`fair_nurbs_surface`]).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct NurbsFairingOptions {
    pub lock_u0: NurbsEdgeLock,
    pub lock_u1: NurbsEdgeLock,
    pub lock_v0: NurbsEdgeLock,
    pub lock_v1: NurbsEdgeLock,
    /// Soft quadratic attraction `fidelity_weight * Σ ‖P_ij − P_ij^orig‖²` preventing collapse.
    pub fidelity_weight: f64,
    /// Optional membrane stretch energy weight `stretch_weight * ∫∫ (‖S_u‖² + ‖S_v‖²) du dv`.
    pub stretch_weight: f64,
}

impl Default for NurbsFairingOptions {
    fn default() -> Self {
        Self {
            lock_u0: NurbsEdgeLock::G1,
            lock_u1: NurbsEdgeLock::G1,
            lock_v0: NurbsEdgeLock::G1,
            lock_v1: NurbsEdgeLock::G1,
            fidelity_weight: 1e-6,
            stretch_weight: 0.0,
        }
    }
}

impl NurbsFairingOptions {
    /// Creates options locking all four boundaries to `lock`, with default fidelity and zero stretch.
    pub const fn all_edges(lock: NurbsEdgeLock) -> Self {
        Self {
            lock_u0: lock,
            lock_u1: lock,
            lock_v0: lock,
            lock_v1: lock,
            fidelity_weight: 1e-6,
            stretch_weight: 0.0,
        }
    }

    #[inline]
    fn is_locked(&self, i: usize, j: usize, nu: usize, nv: usize) -> bool {
        i < self.lock_u0.locked_rows()
            || i + self.lock_u1.locked_rows() >= nu
            || j < self.lock_v0.locked_rows()
            || j + self.lock_v1.locked_rows() >= nv
    }
}

/// Output of multi-span rational NURBS surface fairing ([`fair_nurbs_surface`]).
#[derive(Debug, Clone)]
pub struct NurbsFairingResult {
    pub surface: NurbsSurface,
    pub energy_before: f64,
    pub energy_after: f64,
    /// Maximum 3D Euclidean movement of any control point.
    pub max_cv_displacement: f64,
    /// Maximum 3D Euclidean drift along all four boundary edges (`0` when all edges are locked `>= G0`).
    pub max_boundary_drift: f64,
}

/// Configuration for multi-span rational NURBS curve fairing ([`fair_nurbs_curve`]).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct NurbsCurveFairingOptions {
    pub start_lock: NurbsEdgeLock,
    pub end_lock: NurbsEdgeLock,
    /// Soft quadratic attraction `fidelity_weight * Σ ‖P_i − P_i^orig‖²`.
    pub fidelity_weight: f64,
    /// Optional 3rd-derivative variation weight `variation_weight * ∫ ‖C'''(t)‖² dt`.
    pub variation_weight: f64,
}

impl Default for NurbsCurveFairingOptions {
    fn default() -> Self {
        Self {
            start_lock: NurbsEdgeLock::G1,
            end_lock: NurbsEdgeLock::G1,
            fidelity_weight: 1e-6,
            variation_weight: 0.0,
        }
    }
}

/// Output of multi-span rational NURBS curve fairing ([`fair_nurbs_curve`]).
#[derive(Debug, Clone)]
pub struct NurbsCurveFairingResult {
    pub curve: NurbsCurve,
    pub energy_before: f64,
    pub energy_after: f64,
    /// Maximum 3D Euclidean movement of any control point.
    pub max_cv_displacement: f64,
}

#[inline]
fn gl_rule(deg: usize, rational: bool) -> (&'static [f64], &'static [f64]) {
    if rational {
        if deg <= 4 {
            (&GL8_NODES, &GL8_WEIGHTS)
        } else {
            (&GL12_NODES, &GL12_WEIGHTS)
        }
    } else if deg <= 4 {
        (&GL6_NODES, &GL6_WEIGHTS)
    } else if deg <= 6 {
        (&GL8_NODES, &GL8_WEIGHTS)
    } else {
        (&GL12_NODES, &GL12_WEIGHTS)
    }
}

/// Extracts all non-empty knot spans `(t_a, t_b)` inside `[knots[deg], knots[n]]`.
fn knot_spans(knots: &[f64], deg: usize, n: usize) -> Vec<(f64, f64)> {
    let mut spans = Vec::new();
    for w in knots[deg..=n].windows(2) {
        if w[1] > w[0] {
            spans.push((w[0], w[1]));
        }
    }
    spans
}

fn is_uniform_weight(hom: &[DVec4]) -> bool {
    let Some(first) = hom.first() else {
        return true;
    };
    let w0 = first.w;
    let tol = 1e-13 * w0.abs().max(1.0);
    hom.iter().all(|h| (h.w - w0).abs() <= tol)
}

/// Computes the exact thin-plate bending energy
/// `E(S) = ∫∫ (‖S_uu‖² + 2‖S_uv‖² + ‖S_vv‖²) du dv`
/// over every non-empty knot span of a multi-span rational or polynomial [`NurbsSurface`] via
/// composite Gauss–Legendre quadrature.
pub fn nurbs_thin_plate_energy(surface: &NurbsSurface) -> f64 {
    let rational = !is_uniform_weight(surface.control_points_hom());
    let spans_u = knot_spans(surface.knots_u(), surface.deg_u(), surface.nu());
    let spans_v = knot_spans(surface.knots_v(), surface.deg_v(), surface.nv());
    let (nu_nodes, nu_wts) = gl_rule(surface.deg_u(), rational);
    let (nv_nodes, nv_wts) = gl_rule(surface.deg_v(), rational);

    let mut energy = 0.0_f64;
    for &(ua, ub) in &spans_u {
        let du = ub - ua;
        for (&tu, &wu) in nu_nodes.iter().zip(nu_wts.iter()) {
            let u = ua + du * tu;
            let w_u = du * wu;
            for &(va, vb) in &spans_v {
                let dv = vb - va;
                for (&tv, &wv) in nv_nodes.iter().zip(nv_wts.iter()) {
                    let v = va + dv * tv;
                    let ev = surface.evaluate(u, v);
                    let integrand = ev.duu.length_squared()
                        + 2.0 * ev.duv.length_squared()
                        + ev.dvv.length_squared();
                    energy += w_u * dv * wv * integrand;
                }
            }
        }
    }
    energy
}

/// Computes the exact multi-span curve bending + optional curvature-variation energy
/// `E(C) = ∫ (‖C''(t)‖² + variation_weight * ‖C'''(t)‖²) dt`
/// over every non-empty knot span of a rational or polynomial [`NurbsCurve`].
pub fn nurbs_curve_bending_energy(curve: &NurbsCurve, variation_weight: f64) -> f64 {
    let var_w = variation_weight.max(0.0);
    let rational = !is_uniform_weight(curve.control_points_hom());
    let spans = knot_spans(curve.knots(), curve.degree(), curve.control_points_hom().len());
    let (nodes, wts) = gl_rule(curve.degree(), rational);

    let mut energy = 0.0_f64;
    for &(ta, tb) in &spans {
        let dt = tb - ta;
        for (&s, &w) in nodes.iter().zip(wts.iter()) {
            let t = ta + dt * s;
            let ev = curve.evaluate(t);
            let mut val = ev.d2.length_squared();
            if var_w > 0.0 {
                val += var_w * ev.d3.length_squared();
            }
            energy += dt * w * val;
        }
    }
    energy
}

/// Computes 1D B-spline Gram matrices `(G0, G1, G2)` of size `n × n` where
/// `Gk[i * n + j] = ∫ N_i^{(k)}(t) N_j^{(k)}(t) dt` via per-knot-span Gauss–Legendre quadrature.
fn bspline_gram_1d(deg: usize, knots: &[f64], n: usize) -> (Vec<f64>, Vec<f64>, Vec<f64>) {
    let spans = knot_spans(knots, deg, n);
    let (nodes, wts) = gl_rule(deg, false);
    let max_d = 2usize.min(deg);
    let mut g0 = vec![0.0_f64; n * n];
    let mut g1 = vec![0.0_f64; n * n];
    let mut g2 = vec![0.0_f64; n * n];

    for &(ta, tb) in &spans {
        let dt = tb - ta;
        let mid = 0.5 * (ta + tb);
        let span = find_knot_span(n, deg, mid, knots);
        let base = span - deg;
        for (&s, &w) in nodes.iter().zip(wts.iter()) {
            let t = ta + dt * s;
            let wt = dt * w;
            let ders = bspline_basis_derivs(span, t, deg, max_d, knots);
            for a in 0..=deg {
                let ia = base + a;
                let b0a = ders[0][a];
                let b1a = if max_d >= 1 { ders[1][a] } else { 0.0 };
                let b2a = if max_d >= 2 { ders[2][a] } else { 0.0 };
                for c in a..=deg {
                    let ic = base + c;
                    let idx = ia * n + ic;
                    g0[idx] += wt * b0a * ders[0][c];
                    if max_d >= 1 {
                        g1[idx] += wt * b1a * ders[1][c];
                    }
                    if max_d >= 2 {
                        g2[idx] += wt * b2a * ders[2][c];
                    }
                }
            }
        }
    }

    for i in 0..n {
        for j in 0..i {
            g0[i * n + j] = g0[j * n + i];
            g1[i * n + j] = g1[j * n + i];
            g2[i * n + j] = g2[j * n + i];
        }
    }
    (g0, g1, g2)
}

/// Solves a symmetric positive-definite `nf × nf` system for 3D displacements (`Δx, Δy, Δz`) using
/// exact Cholesky when `nf <= DENSE_SOLVE_THRESHOLD`, and sparse `IC(0)`-PCG with an exact skyline
/// Cholesky fallback for larger grids.
fn solve_fairing_spd_3d(
    nf: usize,
    triplets: &[(usize, usize, f64)],
    rhs: &[DVec3],
) -> Result<Vec<DVec3>, ClassAError> {
    if nf == 0 {
        return Ok(Vec::new());
    }
    if nf <= DENSE_SOLVE_THRESHOLD {
        let mut mat = vec![0.0_f64; nf * nf];
        for &(r, c, v) in triplets {
            mat[r * nf + c] += v;
        }
        let mut rhs_flat = Vec::with_capacity(nf * 3);
        for &b in rhs {
            rhs_flat.push(b.x);
            rhs_flat.push(b.y);
            rhs_flat.push(b.z);
        }
        let sol = solve_spd_multi_rhs(nf, 3, &mat, &rhs_flat).map_err(ClassAError::SolverFailed)?;
        let mut out = Vec::with_capacity(nf);
        for i in 0..nf {
            out.push(DVec3::new(sol[i * 3], sol[i * 3 + 1], sol[i * 3 + 2]));
        }
        return Ok(out);
    }

    let mut builder = SparseTripletBuilder::with_capacity(nf, triplets.len());
    for &(r, c, v) in triplets {
        builder.add(r, c, v);
    }
    let csr = builder.build();
    let rx: Vec<f64> = rhs.iter().map(|b| b.x).collect();
    let ry: Vec<f64> = rhs.iter().map(|b| b.y).collect();
    let rz: Vec<f64> = rhs.iter().map(|b| b.z).collect();

    // Thin-plate systems have condition number O(h⁻⁴), so PCG can stall on fine grids. Fall back to
    // the exact skyline factorization whenever it does not reach the tolerance.
    let solve = |b: &[f64]| -> Result<Vec<f64>, ClassAError> {
        match csr.solve_pcg_ic0(b, 1e-12, 2000) {
            Ok(r) if r.converged => Ok(r.solution),
            _ => csr.solve_skyline_cholesky(b).map_err(ClassAError::SolverFailed),
        }
    };
    let (sx, sy, sz) = (solve(&rx)?, solve(&ry)?, solve(&rz)?);

    let mut out = Vec::with_capacity(nf);
    for i in 0..nf {
        out.push(DVec3::new(sx[i], sy[i], sz[i]));
    }
    Ok(out)
}

/// Variational multi-span rational NURBS surface fairing minimizing thin-plate bending energy
/// plus optional membrane stretch and soft CV fidelity while preserving exact degrees, knot
/// vectors, rational weights (Explicit Control), and per-edge continuity locks (`Free`..`G3`).
///
/// With rational weights held fixed, `S(u, v) = Σ R_ij(u, v) P_ij` is strictly linear in the
/// Euclidean control points `P_ij`, yielding an exact convex quadratic solve in displacement form
/// `ΔP = P − P_orig` (translation-invariant and immune to large-coordinate cancellation).
pub fn fair_nurbs_surface(
    surface: &NurbsSurface,
    options: &NurbsFairingOptions,
) -> Result<NurbsFairingResult, ClassAError> {
    if !options.fidelity_weight.is_finite() || options.fidelity_weight < 0.0 {
        return Err(ClassAError::Geom(GeomError::InvalidParameter(
            "fidelity_weight must be finite and non-negative",
        )));
    }
    if !options.stretch_weight.is_finite() || options.stretch_weight < 0.0 {
        return Err(ClassAError::Geom(GeomError::InvalidParameter(
            "stretch_weight must be finite and non-negative",
        )));
    }

    let nu = surface.nu();
    let nv = surface.nv();
    let deg_u = surface.deg_u();
    let deg_v = surface.deg_v();
    let n_total = nu * nv;

    let energy_before = nurbs_thin_plate_energy(surface);

    let mut slot = vec![usize::MAX; n_total];
    let mut free_coords = Vec::new();
    for i in 0..nu {
        for j in 0..nv {
            if !options.is_locked(i, j, nu, nv) {
                slot[i * nv + j] = free_coords.len();
                free_coords.push((i, j));
            }
        }
    }
    let nf = free_coords.len();
    if nf == 0 {
        return Ok(NurbsFairingResult {
            surface: surface.clone(),
            energy_before,
            energy_after: energy_before,
            max_cv_displacement: 0.0,
            max_boundary_drift: 0.0,
        });
    }

    // Extract Euclidean control points and shift by centroid so H * Q_0 avoids 1e6 cancellation.
    let hom = surface.control_points_hom();
    let mut orig_pts = Vec::with_capacity(n_total);
    let mut weights = Vec::with_capacity(n_total);
    let mut centroid = DVec3::ZERO;
    for &h in hom {
        let p = h.truncate() / h.w;
        orig_pts.push(p);
        weights.push(h.w);
        centroid += p;
    }
    centroid = centroid / (n_total as f64);
    let shifted: Vec<DVec3> = orig_pts.iter().map(|&p| p - centroid).collect();

    let rational = !is_uniform_weight(hom);
    let stretch = options.stretch_weight;
    let mut rhs = vec![DVec3::ZERO; nf];
    let mut triplets: Vec<(usize, usize, f64)> = Vec::new();
    let mut diag_acc = vec![0.0_f64; nf];

    if !rational {
        // Fast separable polynomial path via exact 1D B-spline Gram matrices.
        let (gu0, gu1, gu2) = bspline_gram_1d(deg_u, surface.knots_u(), nu);
        let (gv0, gv1, gv2) = bspline_gram_1d(deg_v, surface.knots_v(), nv);

        let h_entry = |i1: usize, j1: usize, i2: usize, j2: usize| -> f64 {
            let u0 = gu0[i1 * nu + i2];
            let u1 = gu1[i1 * nu + i2];
            let u2 = gu2[i1 * nu + i2];
            let v0 = gv0[j1 * nv + j2];
            let v1 = gv1[j1 * nv + j2];
            let v2 = gv2[j1 * nv + j2];
            let mut val = u2 * v0 + 2.0 * u1 * v1 + u0 * v2;
            if stretch > 0.0 {
                val += stretch * (u1 * v0 + u0 * v1);
            }
            val
        };

        for (r, &(i1, j1)) in free_coords.iter().enumerate() {
            let mut grad = DVec3::ZERO;
            let i_lo = i1.saturating_sub(deg_u);
            let i_hi = (i1 + deg_u).min(nu - 1);
            let j_lo = j1.saturating_sub(deg_v);
            let j_hi = (j1 + deg_v).min(nv - 1);
            for i2 in i_lo..=i_hi {
                for j2 in j_lo..=j_hi {
                    let val = h_entry(i1, j1, i2, j2);
                    if val == 0.0 {
                        continue;
                    }
                    let idx2 = i2 * nv + j2;
                    grad += val * shifted[idx2];
                    let c = slot[idx2];
                    if c != usize::MAX {
                        triplets.push((r, c, val));
                        if r == c {
                            diag_acc[r] += val;
                        }
                    }
                }
            }
            rhs[r] = -grad;
        }
    } else {
        // Exact rational NURBS path: assemble rational basis derivatives R_ij^{(a,b)} per knot span.
        let spans_u = knot_spans(surface.knots_u(), deg_u, nu);
        let spans_v = knot_spans(surface.knots_v(), deg_v, nv);
        let (nu_nodes, nu_wts) = gl_rule(deg_u, true);
        let (nv_nodes, nv_wts) = gl_rule(deg_v, true);
        let max_du = 2usize.min(deg_u);
        let max_dv = 2usize.min(deg_v);
        let local_n = (deg_u + 1) * (deg_v + 1);

        let mut act_idx = vec![0usize; local_n];
        let mut r0 = vec![0.0_f64; local_n];
        let mut ru = vec![0.0_f64; local_n];
        let mut rv = vec![0.0_f64; local_n];
        let mut ruu = vec![0.0_f64; local_n];
        let mut ruv = vec![0.0_f64; local_n];
        let mut rvv = vec![0.0_f64; local_n];

        for &(ua, ub) in &spans_u {
            let du = ub - ua;
            let span_u = find_knot_span(nu, deg_u, 0.5 * (ua + ub), surface.knots_u());
            let base_u = span_u - deg_u;
            for &(va, vb) in &spans_v {
                let dv = vb - va;
                let span_v = find_knot_span(nv, deg_v, 0.5 * (va + vb), surface.knots_v());
                let base_v = span_v - deg_v;

                for a in 0..=deg_u {
                    for b in 0..=deg_v {
                        act_idx[a * (deg_v + 1) + b] = (base_u + a) * nv + (base_v + b);
                    }
                }

                // Accumulate local span Hessian block to keep triplet list compact.
                let mut loc_h = vec![0.0_f64; local_n * local_n];

                for (&tu, &wu) in nu_nodes.iter().zip(nu_wts.iter()) {
                    let u = ua + du * tu;
                    let ders_u = bspline_basis_derivs(span_u, u, deg_u, max_du, surface.knots_u());
                    for (&tv, &wv) in nv_nodes.iter().zip(nv_wts.iter()) {
                        let v = va + dv * tv;
                        let ders_v =
                            bspline_basis_derivs(span_v, v, deg_v, max_dv, surface.knots_v());
                        let wt = du * wu * dv * wv;

                        let mut w_sum = 0.0;
                        let mut wu_sum = 0.0;
                        let mut wv_sum = 0.0;
                        let mut wuu_sum = 0.0;
                        let mut wuv_sum = 0.0;
                        let mut wvv_sum = 0.0;

                        for a in 0..=deg_u {
                            let bu0 = ders_u[0][a];
                            let bu1 = if max_du >= 1 { ders_u[1][a] } else { 0.0 };
                            let bu2 = if max_du >= 2 { ders_u[2][a] } else { 0.0 };
                            for b in 0..=deg_v {
                                let bv0 = ders_v[0][b];
                                let bv1 = if max_dv >= 1 { ders_v[1][b] } else { 0.0 };
                                let bv2 = if max_dv >= 2 { ders_v[2][b] } else { 0.0 };
                                let k = a * (deg_v + 1) + b;
                                let w_ab = weights[act_idx[k]];

                                let p0 = w_ab * bu0 * bv0;
                                let pu = w_ab * bu1 * bv0;
                                let pv = w_ab * bu0 * bv1;
                                let puu = w_ab * bu2 * bv0;
                                let puv = w_ab * bu1 * bv1;
                                let pvv = w_ab * bu0 * bv2;

                                r0[k] = p0;
                                ru[k] = pu;
                                rv[k] = pv;
                                ruu[k] = puu;
                                ruv[k] = puv;
                                rvv[k] = pvv;

                                w_sum += p0;
                                wu_sum += pu;
                                wv_sum += pv;
                                wuu_sum += puu;
                                wuv_sum += puv;
                                wvv_sum += pvv;
                            }
                        }

                        let inv_w = 1.0 / w_sum;
                        for k in 0..local_n {
                            let rk = r0[k] * inv_w;
                            let rku = (ru[k] - rk * wu_sum) * inv_w;
                            let rkv = (rv[k] - rk * wv_sum) * inv_w;
                            let rkuu = (ruu[k] - 2.0 * rku * wu_sum - rk * wuu_sum) * inv_w;
                            let rkuv =
                                (ruv[k] - rku * wv_sum - rkv * wu_sum - rk * wuv_sum) * inv_w;
                            let rkvv = (rvv[k] - 2.0 * rkv * wv_sum - rk * wvv_sum) * inv_w;
                            r0[k] = rk;
                            ru[k] = rku;
                            rv[k] = rkv;
                            ruu[k] = rkuu;
                            ruv[k] = rkuv;
                            rvv[k] = rkvv;
                        }

                        for p in 0..local_n {
                            for q in p..local_n {
                                let mut c = ruu[p] * ruu[q]
                                    + 2.0 * ruv[p] * ruv[q]
                                    + rvv[p] * rvv[q];
                                if stretch > 0.0 {
                                    c += stretch * (ru[p] * ru[q] + rv[p] * rv[q]);
                                }
                                loc_h[p * local_n + q] += wt * c;
                            }
                        }
                    }
                }

                for p in 0..local_n {
                    for q in 0..p {
                        loc_h[p * local_n + q] = loc_h[q * local_n + p];
                    }
                }

                for p in 0..local_n {
                    let g_p = act_idx[p];
                    let r_slot = slot[g_p];
                    if r_slot == usize::MAX {
                        continue;
                    }
                    let mut grad = DVec3::ZERO;
                    for q in 0..local_n {
                        let val = loc_h[p * local_n + q];
                        if val == 0.0 {
                            continue;
                        }
                        let g_q = act_idx[q];
                        grad += val * shifted[g_q];
                        let c_slot = slot[g_q];
                        if c_slot != usize::MAX {
                            triplets.push((r_slot, c_slot, val));
                            if r_slot == c_slot {
                                diag_acc[r_slot] += val;
                            }
                        }
                    }
                    rhs[r_slot] -= grad;
                }
            }
        }
    }

    // Add user fidelity weight + tiny relative SPD ridge (in displacement form, so it tethers
    // toward P_orig rather than toward the world origin).
    let max_diag = diag_acc.iter().copied().fold(0.0_f64, f64::max);
    let diag_add = options.fidelity_weight.max(1e-13 * max_diag.max(1e-300));
    for r in 0..nf {
        triplets.push((r, r, diag_add));
    }

    let delta = solve_fairing_spd_3d(nf, &triplets, &rhs)?;

    let mut faired = surface.clone();
    let dst = faired.control_points_hom_mut();
    let mut max_disp = 0.0_f64;
    for (r, &(i, j)) in free_coords.iter().enumerate() {
        let d = delta[r];
        max_disp = max_disp.max(d.length());
        let idx = i * nv + j;
        let w = weights[idx];
        let p = orig_pts[idx] + d;
        dst[idx] = DVec4::new(p.x * w, p.y * w, p.z * w, w);
    }

    let energy_after = nurbs_thin_plate_energy(&faired);
    let max_boundary_drift = measure_boundary_drift(surface, &faired);

    Ok(NurbsFairingResult {
        surface: faired,
        energy_before,
        energy_after,
        max_cv_displacement: max_disp,
        max_boundary_drift,
    })
}

fn measure_boundary_drift(orig: &NurbsSurface, faired: &NurbsSurface) -> f64 {
    let (u0, u1) = orig.domain_u();
    let (v0, v1) = orig.domain_v();
    let n = 33usize;
    let mut max_drift = 0.0_f64;
    for k in 0..n {
        let s = (k as f64) / ((n - 1) as f64);
        let u = u0 + s * (u1 - u0);
        let v = v0 + s * (v1 - v0);
        for &(eu, ev) in &[(u0, v), (u1, v), (u, v0), (u, v1)] {
            let d = (orig.evaluate(eu, ev).point - faired.evaluate(eu, ev).point).length();
            max_drift = max_drift.max(d);
        }
    }
    max_drift
}

/// Variational multi-span rational NURBS curve fairing minimizing bending energy
/// `∫ (‖C''(t)‖² + variation_weight * ‖C'''(t)‖²) dt + fidelity_weight * Σ ‖P_i − P_i^orig‖²`
/// with independent `start_lock` and `end_lock` (`Free`..`G3`), preserving exact degree, knot
/// vector, and rational weights (Explicit Control).
pub fn fair_nurbs_curve(
    curve: &NurbsCurve,
    options: &NurbsCurveFairingOptions,
) -> Result<NurbsCurveFairingResult, ClassAError> {
    if !options.fidelity_weight.is_finite() || options.fidelity_weight < 0.0 {
        return Err(ClassAError::Geom(GeomError::InvalidParameter(
            "fidelity_weight must be finite and non-negative",
        )));
    }
    if !options.variation_weight.is_finite() || options.variation_weight < 0.0 {
        return Err(ClassAError::Geom(GeomError::InvalidParameter(
            "variation_weight must be finite and non-negative",
        )));
    }

    let deg = curve.degree();
    let hom = curve.control_points_hom();
    let n = hom.len();
    let energy_before = nurbs_curve_bending_energy(curve, options.variation_weight);

    let lock_start = options.start_lock.locked_rows();
    let lock_end = options.end_lock.locked_rows();
    let mut slot = vec![usize::MAX; n];
    let mut free_idx = Vec::new();
    for (i, s) in slot.iter_mut().enumerate() {
        if i >= lock_start && i + lock_end < n {
            *s = free_idx.len();
            free_idx.push(i);
        }
    }
    let nf = free_idx.len();
    if nf == 0 || deg < 2 {
        return Ok(NurbsCurveFairingResult {
            curve: curve.clone(),
            energy_before,
            energy_after: energy_before,
            max_cv_displacement: 0.0,
        });
    }

    let mut orig_pts = Vec::with_capacity(n);
    let mut weights = Vec::with_capacity(n);
    let mut centroid = DVec3::ZERO;
    for &h in hom {
        let p = h.truncate() / h.w;
        orig_pts.push(p);
        weights.push(h.w);
        centroid += p;
    }
    centroid = centroid / (n as f64);
    let shifted: Vec<DVec3> = orig_pts.iter().map(|&p| p - centroid).collect();

    let rational = !is_uniform_weight(hom);
    let var_w = options.variation_weight;
    let need_d3 = var_w > 0.0 && deg >= 3;
    let max_d = if need_d3 { 3 } else { 2 };
    let spans = knot_spans(curve.knots(), deg, n);
    let (nodes, wts) = gl_rule(deg, rational);

    let local_n = deg + 1;
    let mut r0 = vec![0.0_f64; local_n];
    let mut r1 = vec![0.0_f64; local_n];
    let mut r2 = vec![0.0_f64; local_n];
    let mut r3 = vec![0.0_f64; local_n];

    let mut rhs = vec![DVec3::ZERO; nf];
    let mut triplets: Vec<(usize, usize, f64)> = Vec::new();
    let mut diag_acc = vec![0.0_f64; nf];

    for &(ta, tb) in &spans {
        let dt = tb - ta;
        let span = find_knot_span(n, deg, 0.5 * (ta + tb), curve.knots());
        let base = span - deg;
        let mut loc_h = vec![0.0_f64; local_n * local_n];

        for (&s, &w) in nodes.iter().zip(wts.iter()) {
            let t = ta + dt * s;
            let wt = dt * w;
            let ders = bspline_basis_derivs(span, t, deg, max_d, curve.knots());

            if !rational {
                for a in 0..local_n {
                    r2[a] = ders[2][a];
                    if need_d3 {
                        r3[a] = ders[3][a];
                    }
                }
            } else {
                let mut w0 = 0.0;
                let mut w1 = 0.0;
                let mut w2 = 0.0;
                let mut w3 = 0.0;
                for a in 0..local_n {
                    let wa = weights[base + a];
                    let p0 = wa * ders[0][a];
                    let p1 = wa * ders[1][a];
                    let p2 = wa * ders[2][a];
                    let p3 = if need_d3 { wa * ders[3][a] } else { 0.0 };
                    r0[a] = p0;
                    r1[a] = p1;
                    r2[a] = p2;
                    r3[a] = p3;
                    w0 += p0;
                    w1 += p1;
                    w2 += p2;
                    w3 += p3;
                }
                let inv_w = 1.0 / w0;
                for a in 0..local_n {
                    let ra0 = r0[a] * inv_w;
                    let ra1 = (r1[a] - ra0 * w1) * inv_w;
                    let ra2 = (r2[a] - 2.0 * ra1 * w1 - ra0 * w2) * inv_w;
                    let ra3 = if need_d3 {
                        (r3[a] - 3.0 * ra2 * w1 - 3.0 * ra1 * w2 - ra0 * w3) * inv_w
                    } else {
                        0.0
                    };
                    r0[a] = ra0;
                    r1[a] = ra1;
                    r2[a] = ra2;
                    r3[a] = ra3;
                }
            }

            for a in 0..local_n {
                for b in a..local_n {
                    let mut c = r2[a] * r2[b];
                    if need_d3 {
                        c += var_w * r3[a] * r3[b];
                    }
                    loc_h[a * local_n + b] += wt * c;
                }
            }
        }

        for a in 0..local_n {
            for b in 0..a {
                loc_h[a * local_n + b] = loc_h[b * local_n + a];
            }
        }

        for a in 0..local_n {
            let ga = base + a;
            let ra = slot[ga];
            if ra == usize::MAX {
                continue;
            }
            let mut grad = DVec3::ZERO;
            for b in 0..local_n {
                let val = loc_h[a * local_n + b];
                if val == 0.0 {
                    continue;
                }
                let gb = base + b;
                grad += val * shifted[gb];
                let cb = slot[gb];
                if cb != usize::MAX {
                    triplets.push((ra, cb, val));
                    if ra == cb {
                        diag_acc[ra] += val;
                    }
                }
            }
            rhs[ra] -= grad;
        }
    }

    let max_diag = diag_acc.iter().copied().fold(0.0_f64, f64::max);
    let diag_add = options.fidelity_weight.max(1e-13 * max_diag.max(1e-300));
    for r in 0..nf {
        triplets.push((r, r, diag_add));
    }

    let delta = solve_fairing_spd_3d(nf, &triplets, &rhs)?;
    let mut faired = curve.clone();
    let dst = faired.control_points_hom_mut();
    let mut max_disp = 0.0_f64;
    for (r, &idx) in free_idx.iter().enumerate() {
        let d = delta[r];
        max_disp = max_disp.max(d.length());
        let w = weights[idx];
        let p = orig_pts[idx] + d;
        dst[idx] = DVec4::new(p.x * w, p.y * w, p.z * w, w);
    }
    let energy_after = nurbs_curve_bending_energy(&faired, options.variation_weight);

    Ok(NurbsCurveFairingResult {
        curve: faired,
        energy_before,
        energy_after,
        max_cv_displacement: max_disp,
    })
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::fairing::thin_plate_energy;
    use kernel_geom::BezierSurface;

    #[test]
    fn nurbs_thin_plate_energy_matches_bezier_exact_and_knot_insertion_invariant() {
        let mut grid = Vec::new();
        for i in 0..=4 {
            let u = i as f64 / 4.0;
            for j in 0..=4 {
                let v = j as f64 / 4.0;
                let z = 0.5 * u * u - 0.3 * v * v + 0.4 * u * v * (1.0 - u) + 0.2 * u * u * v;
                grid.push(DVec3::new(3.0 * u, 2.0 * v, z));
            }
        }
        let bz = BezierSurface::new(4, 4, grid).unwrap();
        let e_bz = thin_plate_energy(&bz);
        let ns = bz.to_nurbs();
        let e_ns = nurbs_thin_plate_energy(&ns);
        assert!(
            (e_bz - e_ns).abs() < 1e-11 * e_bz.max(1.0),
            "single-span energy mismatch: bz={e_bz}, ns={e_ns}"
        );

        // Knot insertion must leave thin-plate energy invariant to machine precision
        let refined = ns
            .insert_knot_u(0.35)
            .unwrap()
            .insert_knot_u(0.72)
            .unwrap()
            .insert_knot_v(0.45)
            .unwrap();
        let e_ref = nurbs_thin_plate_energy(&refined);
        assert!(
            (e_ref - e_bz).abs() < 1e-11 * e_bz.max(1.0),
            "multi-span energy mismatch: bz={e_bz}, ref={e_ref}"
        );
    }

    #[test]
    fn fair_nurbs_surface_multi_span_rational_reduces_energy_and_preserves_locks() {
        let deg = 3;
        let nu = 8;
        let nv = 8;
        let knots = vec![
            0.0, 0.0, 0.0, 0.0, 0.2, 0.4, 0.6, 0.8, 1.0, 1.0, 1.0, 1.0,
        ];
        let grev: Vec<f64> = (0..nu)
            .map(|i| (knots[i + 1] + knots[i + 2] + knots[i + 3]) / 3.0)
            .collect();
        let mut pts_clean = Vec::with_capacity(nu * nv);
        let mut pts_dented = Vec::with_capacity(nu * nv);
        let mut wts = Vec::with_capacity(nu * nv);
        for (i, &u) in grev.iter().enumerate() {
            for (j, &v) in grev.iter().enumerate() {
                let z_clean = 0.25 * u + 0.15 * v;
                let mut z = z_clean;
                // Add an ugly oscillation inside the free interior CVs
                if (3..=4).contains(&i) && (3..=4).contains(&j) {
                    z += if (i + j) % 2 == 0 { 2.5 } else { -2.4 };
                }
                pts_clean.push(DVec3::new(1000.0 + 8.0 * u, -500.0 + 6.0 * v, z_clean));
                pts_dented.push(DVec3::new(1000.0 + 8.0 * u, -500.0 + 6.0 * v, z));
                // Smoothly varying non-uniform rational weights!
                let w = 1.0
                    + 0.2
                        * (std::f64::consts::PI * u).sin()
                        * (std::f64::consts::PI * v).sin();
                wts.push(w);
            }
        }

        // 1. Polynomial multi-span plane with dent restores exact zero bending energy
        let poly_dented = NurbsSurface::new(
            deg,
            deg,
            knots.clone(),
            knots.clone(),
            nu,
            nv,
            &pts_dented,
            &vec![1.0; nu * nv],
        )
        .unwrap();
        let opts = NurbsFairingOptions {
            lock_u0: NurbsEdgeLock::G2,
            lock_u1: NurbsEdgeLock::G2,
            lock_v0: NurbsEdgeLock::G2,
            lock_v1: NurbsEdgeLock::G2,
            fidelity_weight: 0.0,
            stretch_weight: 0.0,
        };
        let poly_res = fair_nurbs_surface(&poly_dented, &opts).unwrap();
        assert!(poly_res.energy_before > 100.0);
        assert!(
            poly_res.energy_after < 1e-10,
            "polynomial plane dent must fair to ~0 energy, got {}",
            poly_res.energy_after
        );
        assert!(poly_res.max_boundary_drift < 1e-12);

        // 2. Rational multi-span surface with non-uniform weights
        let surf_clean =
            NurbsSurface::new(deg, deg, knots.clone(), knots.clone(), nu, nv, &pts_clean, &wts)
                .unwrap();
        let e_clean = nurbs_thin_plate_energy(&surf_clean);
        let surf =
            NurbsSurface::new(deg, deg, knots.clone(), knots, nu, nv, &pts_dented, &wts).unwrap();

        let res = fair_nurbs_surface(&surf, &opts).unwrap();
        assert!(
            res.energy_after <= e_clean + 1e-6 && res.energy_after < res.energy_before * 0.6,
            "expected energy <= undented baseline ({e_clean}): before={}, after={}",
            res.energy_before,
            res.energy_after
        );
        assert!(res.max_boundary_drift < 1e-12);
        assert!(res.max_cv_displacement > 1.5);
        // Exact structure & weights preserved
        assert_eq!(res.surface.deg_u(), deg);
        assert_eq!(res.surface.deg_v(), deg);
        assert_eq!(res.surface.knots_u(), surf.knots_u());
        assert_eq!(res.surface.knots_v(), surf.knots_v());
        for (h0, h1) in surf
            .control_points_hom()
            .iter()
            .zip(res.surface.control_points_hom().iter())
        {
            assert!((h0.w - h1.w).abs() < 1e-14);
        }
        // Locked G2 layers untouched
        for i in 0..nu {
            for j in 0..nv {
                if opts.is_locked(i, j, nu, nv) {
                    assert_eq!(surf.cp_hom(i, j), res.surface.cp_hom(i, j));
                }
            }
        }
        // Certify exact global optimality on the rational surface: perturbing any free CV strictly
        // increases the true rational thin-plate energy!
        let eps = 1e-3;
        for &(i, j) in &[(3, 3), (3, 4), (4, 3), (4, 4)] {
            for dir in [DVec3::X, -DVec3::X, DVec3::Y, -DVec3::Y, DVec3::Z, -DVec3::Z] {
                let mut pert = res.surface.clone();
                let h = pert.cp_hom(i, j);
                let p = h.truncate() / h.w + eps * dir;
                pert.control_points_hom_mut()[i * nv + j] =
                    DVec4::new(p.x * h.w, p.y * h.w, p.z * h.w, h.w);
                let e_pert = nurbs_thin_plate_energy(&pert);
                assert!(
                    e_pert > res.energy_after,
                    "rational fairing not optimal at ({i},{j}) {dir:?}: after={}, pert={}",
                    res.energy_after,
                    e_pert
                );
            }
        }
    }

    #[test]
    fn fair_nurbs_curve_multi_span_rational_reduces_energy_and_respects_locks() {
        let deg = 3;
        let knots = vec![0.0, 0.0, 0.0, 0.0, 0.25, 0.5, 0.75, 1.0, 1.0, 1.0, 1.0];
        let mut pts_clean = Vec::new();
        let mut pts = Vec::new();
        let mut wts = Vec::new();
        for i in 0..7 {
            let u = i as f64 / 6.0;
            let x = i as f64;
            let y_clean = 0.2 * x;
            let mut y = y_clean;
            if i == 3 {
                y += 3.0; // sharp kink in middle CV
            }
            pts_clean.push(DVec3::new(x, y_clean, 0.1 * (i as f64)));
            pts.push(DVec3::new(x, y, 0.1 * (i as f64)));
            wts.push(1.0 + 0.3 * (std::f64::consts::PI * u).sin());
        }
        let curve_clean = NurbsCurve::new(deg, knots.clone(), &pts_clean, &wts).unwrap();
        let curve = NurbsCurve::new(deg, knots, &pts, &wts).unwrap();
        let opts = NurbsCurveFairingOptions {
            start_lock: NurbsEdgeLock::G1,
            end_lock: NurbsEdgeLock::G1,
            fidelity_weight: 0.0,
            variation_weight: 0.05,
        };
        let e_clean = nurbs_curve_bending_energy(&curve_clean, opts.variation_weight);
        let res = fair_nurbs_curve(&curve, &opts).unwrap();
        assert!(
            res.energy_after <= e_clean + 1e-6 && res.energy_after < res.energy_before * 0.2,
            "expected curve energy <= undented ({e_clean}) and <20%: before={}, after={}",
            res.energy_before,
            res.energy_after
        );
        assert!(res.max_cv_displacement > 2.0);
        // Locked G1 CVs at start (0, 1) and end (5, 6) preserved identically
        for &idx in &[0usize, 1, 5, 6] {
            assert_eq!(
                curve.control_points_hom()[idx],
                res.curve.control_points_hom()[idx]
            );
        }
        // Weights preserved
        for (h0, h1) in curve
            .control_points_hom()
            .iter()
            .zip(res.curve.control_points_hom().iter())
        {
            assert!((h0.w - h1.w).abs() < 1e-14);
        }
        // Certify exact global optimality on the rational curve (with variation_weight > 0!)
        let eps = 1e-3;
        for idx in 2..=4 {
            for dir in [DVec3::X, -DVec3::X, DVec3::Y, -DVec3::Y, DVec3::Z, -DVec3::Z] {
                let mut pert = res.curve.clone();
                let h = pert.control_points_hom()[idx];
                let p = h.truncate() / h.w + eps * dir;
                pert.control_points_hom_mut()[idx] =
                    DVec4::new(p.x * h.w, p.y * h.w, p.z * h.w, h.w);
                let e_pert = nurbs_curve_bending_energy(&pert, opts.variation_weight);
                assert!(
                    e_pert > res.energy_after,
                    "rational curve fairing not optimal at {idx} {dir:?}: after={}, pert={}",
                    res.energy_after,
                    e_pert
                );
            }
        }
    }
}
