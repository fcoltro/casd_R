//! What all alignments of NURBS surfaces share: the rows of control points next to an edge, and the systems they solve.

use crate::continuity::boundary::directional_normal_curvature;
use kernel_geom::numeric::h_from;
use kernel_geom::numeric::h_proj;
use kernel_geom::{EdgeSide, GeomError, NurbsSurface, ParametricSurface, SurfaceEval};
use kernel_math::{DVec3, DVec4, bspline_basis_derivs, find_knot_span, solve_spd_multi_rhs};

use crate::ClassAError;
use crate::align::nurbs_curve::clamped_start_deriv_table;
use crate::continuity::order::Continuity;

#[inline]
pub(super) fn continuity_order(c: Continuity) -> usize {
    match c {
        Continuity::G0 => 0,
        Continuity::G1 => 1,
        Continuity::G2 => 2,
        Continuity::G3 => 3,
    }
}

/// Smooth S-curve falloff `1 - 3 s² + 2 s³` on `s ∈ [0, 1]`.
#[inline]
pub(super) fn smoothstep_decay(s: f64) -> f64 {
    let u = s.clamp(0.0, 1.0);
    1.0 - u * u * (3.0 - 2.0 * u)
}

pub(super) fn validate_common_options(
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

pub(super) fn validate_cross_structure(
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

/// Worst-case directional normal curvature difference across 4 tangent angles in `[0, π)`.
pub(super) fn dupin_curvature_diff(ea: &SurfaceEval, eb: &SurfaceEval, n_ref: DVec3) -> f64 {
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
pub(super) struct CanonicalSurface {
    pub(super) deg_u: usize,
    pub(super) deg_v: usize,
    knots_u: Vec<f64>,
    pub(super) knots_v: Vec<f64>,
    pub(super) nu: usize,
    pub(super) nv: usize,
    /// Row-major `nu × nv` homogeneous control points `(w*x, w*y, w*z, w)`.
    hom: Vec<DVec4>,
    edge: EdgeSide,
    orig_nu: usize,
    orig_nv: usize,
}

impl CanonicalSurface {
    pub(super) fn from_source(source: &NurbsSurface, edge: EdgeSide) -> Self {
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
                source
                    .knots_u()
                    .iter()
                    .rev()
                    .map(|&k| u0 + u1 - k)
                    .collect(),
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
                source
                    .knots_v()
                    .iter()
                    .rev()
                    .map(|&k| v0 + v1 - k)
                    .collect(),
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

    pub(super) fn to_nurbs(&self) -> Result<NurbsSurface, ClassAError> {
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
    pub(super) fn apply_back(&self, orig: &NurbsSurface) -> (NurbsSurface, f64) {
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
    pub(super) fn solve_boundary_rows_and_blend(
        &mut self,
        continuity: Continuity,
        opposite_lock: Option<Continuity>,
        position_influence: f64,
        params_v: &[f64],
        targets: &[Vec<DVec3>],
    ) -> Result<(), ClassAError> {
        let order = continuity_order(continuity);
        let (k_src, k_opp) =
            validate_cross_structure(self.deg_u, self.nu, continuity, opposite_lock)?;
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

pub(super) fn validate_sub_range(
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
