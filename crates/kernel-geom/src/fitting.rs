//! Parameters, knots and equations of curves and surfaces that go through points.

use kernel_math::{
    DVec3, DVec4, MAX_BEZIER_DEGREE, bspline_basis_derivs, bspline_basis_derivs_stack,
    find_knot_span, solve_dense, solve_spd_multi_rhs,
};

use crate::surfaces::nurbs::NurbsSurface;
use crate::traits::GeomError;

/// Computes chord-length normalized parameters in `[0, 1]` for a sequence of 3D points.
pub(crate) fn chord_length_params(pts: &[DVec3]) -> Vec<f64> {
    let n = pts.len();
    if n <= 1 {
        return vec![0.0; n];
    }
    let mut params = vec![0.0; n];
    let mut total = 0.0;
    for i in 1..n {
        total += (pts[i] - pts[i - 1]).length();
        params[i] = total;
    }
    if total > 1e-14 {
        for p in &mut params {
            *p /= total;
        }
        params[n - 1] = 1.0;
    } else {
        for (i, p) in params.iter_mut().enumerate() {
            *p = (i as f64) / ((n - 1) as f64);
        }
    }
    params
}

/// Builds a Piegl & Tiller (Eq. 9.8) averaged clamped B-spline knot vector for interpolating
/// `n` data points at parameters `params` with polynomial degree `deg`.
pub(crate) fn averaging_knot_vector(deg: usize, params: &[f64]) -> Vec<f64> {
    let n = params.len();
    let mut knots = vec![0.0; deg + 1];
    if n > deg + 1 {
        for j in 1..(n - deg) {
            let sum: f64 = params[j..(j + deg)].iter().sum();
            knots.push(sum / (deg as f64));
        }
    }
    knots.extend(std::iter::repeat_n(1.0, deg + 1));
    knots
}

/// Solves the system of an interpolation, with `cols` values for each of the `n` points.
pub(crate) fn solve_interpolation(
    n: usize,
    cols: usize,
    a: &[f64],
    b: &[f64],
) -> Result<Vec<f64>, GeomError> {
    let (mut a, mut b) = (a.to_vec(), b.to_vec());
    if solve_dense(n, &mut a, &mut b, cols, 1e-14) {
        Ok(b)
    } else {
        Err(GeomError::InvalidParameter(
            "singular B-spline interpolation matrix",
        ))
    }
}

/// Globally interpolates an `(nu x nv)` grid of 3D points `grid[i * nv + j]` into an exact
/// clamped polynomial `NurbsSurface` of degrees `(deg_u, deg_v)` (Piegl & Tiller Algorithm A9.4).
pub fn interpolate_surface_grid(
    nu: usize,
    nv: usize,
    deg_u: usize,
    deg_v: usize,
    params_u: &[f64],
    params_v: &[f64],
    grid: &[DVec3],
) -> Result<NurbsSurface, GeomError> {
    if nu < 2 || nv < 2 || grid.len() != nu * nv || params_u.len() != nu || params_v.len() != nv {
        return Err(GeomError::GridMismatch {
            expected: nu * nv,
            actual: grid.len(),
        });
    }
    let du = deg_u.min(nu - 1).max(1);
    let dv = deg_v.min(nv - 1).max(1);
    let knots_u = averaging_knot_vector(du, params_u);
    let knots_v = averaging_knot_vector(dv, params_v);

    // 1. Build U-direction collocation matrix (nu x nu) and solve for intermediate control points R
    let mut mat_u = vec![0.0; nu * nu];
    for (row, &u) in params_u.iter().enumerate() {
        let span = find_knot_span(nu, du, u, &knots_u);
        let basis = bspline_basis_derivs_stack(span, u, du, &knots_u)[0];
        for (k, &bk) in basis.iter().enumerate().take(du + 1) {
            mat_u[row * nu + (span - du + k)] = bk;
        }
    }
    let mut rhs_u = vec![0.0; nu * (3 * nv)];
    for i in 0..nu {
        for j in 0..nv {
            let p = grid[i * nv + j];
            rhs_u[i * (3 * nv) + 3 * j] = p.x;
            rhs_u[i * (3 * nv) + 3 * j + 1] = p.y;
            rhs_u[i * (3 * nv) + 3 * j + 2] = p.z;
        }
    }
    let r_flat = solve_interpolation(nu, 3 * nv, &mat_u, &rhs_u)?;

    // 2. Build V-direction collocation matrix (nv x nv) and solve for final control points P
    let mut mat_v = vec![0.0; nv * nv];
    for (row, &v) in params_v.iter().enumerate() {
        let span = find_knot_span(nv, dv, v, &knots_v);
        let basis = bspline_basis_derivs_stack(span, v, dv, &knots_v)[0];
        for (k, &bk) in basis.iter().enumerate().take(dv + 1) {
            mat_v[row * nv + (span - dv + k)] = bk;
        }
    }
    let mut rhs_v = vec![0.0; nv * (3 * nu)];
    for j in 0..nv {
        for i in 0..nu {
            rhs_v[j * (3 * nu) + 3 * i] = r_flat[i * (3 * nv) + 3 * j];
            rhs_v[j * (3 * nu) + 3 * i + 1] = r_flat[i * (3 * nv) + 3 * j + 1];
            rhs_v[j * (3 * nu) + 3 * i + 2] = r_flat[i * (3 * nv) + 3 * j + 2];
        }
    }
    let p_flat = solve_interpolation(nv, 3 * nu, &mat_v, &rhs_v)?;

    let mut ctrl_pts = Vec::with_capacity(nu * nv);
    for i in 0..nu {
        for j in 0..nv {
            ctrl_pts.push(DVec3::new(
                p_flat[j * (3 * nu) + 3 * i],
                p_flat[j * (3 * nu) + 3 * i + 1],
                p_flat[j * (3 * nu) + 3 * i + 2],
            ));
        }
    }
    let weights = vec![1.0; nu * nv];
    NurbsSurface::new(du, dv, knots_u, knots_v, nu, nv, &ctrl_pts, &weights)
}

/// Maximum number of uniform spans accepted per direction by Explicit Control tools.
const MAX_EXPLICIT_SPANS: usize = 256;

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

    pub(crate) fn validate(&self) -> Result<(), GeomError> {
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

#[inline]
pub(crate) fn h_from(p: DVec3, w: f64) -> DVec4 {
    DVec4::new(p.x * w, p.y * w, p.z * w, w)
}

#[inline]
pub(crate) fn h_proj(h: DVec4) -> DVec3 {
    h.truncate() / h.w
}

pub(crate) fn linspace(a: f64, b: f64, n: usize) -> Vec<f64> {
    let n = n.max(2);
    let mut out: Vec<f64> = (0..n)
        .map(|k| a + (b - a) * (k as f64) / ((n - 1) as f64))
        .collect();
    out[n - 1] = b;
    out
}

pub(crate) fn uniform_knots(deg: usize, spans: usize, a: f64, b: f64) -> Vec<f64> {
    let mut k = vec![a; deg + 1];
    for i in 1..spans {
        k.push(a + (b - a) * (i as f64) / (spans as f64));
    }
    k.extend(std::iter::repeat_n(b, deg + 1));
    k
}

pub(crate) fn bezier_knots(deg: usize) -> Vec<f64> {
    uniform_knots(deg, 1, 0.0, 1.0)
}

/// Number of non-degenerate knot spans inside the domain.
pub(crate) fn span_count(knots: &[f64], deg: usize, n: usize) -> usize {
    knots[deg..=n]
        .windows(2)
        .filter(|w| w[1] > w[0])
        .count()
        .max(1)
}

/// Generates `per_span` samples in every non-degenerate knot span plus the right domain endpoint.
pub(crate) fn span_samples(knots: &[f64], deg: usize, n: usize, per_span: usize) -> Vec<f64> {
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
pub(crate) fn gauss_01<F: FnMut(f64) -> f64>(mut f: F) -> f64 {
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

/// Dense row-major collocation matrix (`params.len() × n`) of a B-spline basis, optionally
/// rationalised by per-control-point `weights` (`R_j = w_j N_j / Σ w_k N_k`).
#[derive(Debug, Clone)]
pub(crate) struct Collocation {
    a: Vec<f64>,
    ns: usize,
    n: usize,
}

impl Collocation {
    pub(crate) fn new(
        deg: usize,
        knots: &[f64],
        n: usize,
        params: &[f64],
        weights: Option<&[f64]>,
    ) -> Self {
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

    pub(crate) fn combine(&self, k: usize, ctrl: &[DVec3]) -> DVec3 {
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
pub(crate) fn ls_fit_locked(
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
pub(crate) fn tensor_fit_rect(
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

/// Fits a non-rational tensor-product B-spline with arbitrary clamped knot vectors `(ku, kv)` to
/// `f` with exactly interpolated corners, corner-locked boundary-curve fits, and an exact separable
/// least-squares interior.
pub(crate) fn fit_surface_sampler_knots<F>(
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
pub(crate) fn fit_surface_sampler<F>(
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
