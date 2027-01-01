//! A trimmed part with four sides as a surface of its own without trims.

use kernel_math::{DVec2, DVec3, bspline_basis_derivs, find_knot_span, solve_spd_multi_rhs};

use crate::surfaces::nurbs::NurbsSurface;
use crate::traits::{GeomError, ParametricSurface};

/// Output of Alias **Trim Convert** (`trim_convert_four_sided`): an untrimmed natural 4-sided
/// [`NurbsSurface`] of explicit `(deg_u, deg_v, spans_u, spans_v)` with certified 3D deviation metrics.
#[derive(Debug, Clone)]
pub struct TrimConvertResult {
    /// Clean untrimmed natural 4-sided NURBS surface refit to the trimmed region.
    pub surface: NurbsSurface,
    /// Maximum 3D Euclidean deviation between the refit surface and the original trimmed surface
    /// across interior and boundary checkpoints.
    pub max_surface_deviation: f64,
    /// Maximum 3D Euclidean deviation along all 4 trim boundaries.
    pub max_boundary_deviation: f64,
}

/// Alias **Trim Convert**: refits a 4-sided trimmed UV region on `surface` bounded by four ordered
/// UV boundary polylines `[u0_v, u1_v, v0_u, v1_u]` (`s = 0`, `s = 1`, `t = 0`, `t = 1`) into a
/// clean untrimmed natural 4-sided [`NurbsSurface`] with explicit `(deg_u, deg_v, spans_u, spans_v)`.
///
/// Method:
/// 1. Auto-orients and verifies corner closure of the 4 UV boundary polylines.
/// 2. Maps `(s, t) ∈ [0, 1]^2` into surface UV space via a bilinearly-blended Coons UV patch.
/// 3. Evaluates `P(s, t) = S(u(s, t), v(s, t))` over a dense tensor-product grid.
/// 4. Fits the 4 boundaries with exact corner locking and solves the interior control points via
///    exact separable tensor-product SPD least squares.
/// 5. Certifies `max_surface_deviation` and `max_boundary_deviation` in 3D Euclidean space.
pub fn trim_convert_four_sided(
    surface: &NurbsSurface,
    boundaries_uv: [&[DVec2]; 4],
    deg_u: usize,
    deg_v: usize,
    spans_u: usize,
    spans_v: usize,
) -> Result<TrimConvertResult, GeomError> {
    if deg_u == 0 || deg_u > 11 {
        return Err(GeomError::InvalidDegree(deg_u, 11));
    }
    if deg_v == 0 || deg_v > 11 {
        return Err(GeomError::InvalidDegree(deg_v, 11));
    }
    if spans_u == 0 || spans_v == 0 {
        return Err(GeomError::InvalidParameter(
            "trim_convert_four_sided requires spans_u >= 1 and spans_v >= 1",
        ));
    }

    for boundary in &boundaries_uv {
        if boundary.len() < 2 {
            return Err(GeomError::InvalidParameter(
                "each UV trim boundary requires at least 2 points",
            ));
        }
        if boundary
            .iter()
            .any(|p| !p.x.is_finite() || !p.y.is_finite())
        {
            return Err(GeomError::InvalidParameter(
                "UV trim boundary coordinates must be finite",
            ));
        }
    }

    let (u_min, u_max) = surface.domain_u();
    let (v_min, v_max) = surface.domain_v();
    let u_span = (u_max - u_min).abs().max(1.0);
    let v_span = (v_max - v_min).abs().max(1.0);
    let dom_tol_u = 1e-6 * u_span;
    let dom_tol_v = 1e-6 * v_span;
    for boundary in &boundaries_uv {
        for &p in *boundary {
            if p.x < u_min - dom_tol_u
                || p.x > u_max + dom_tol_u
                || p.y < v_min - dom_tol_v
                || p.y > v_max + dom_tol_v
            {
                return Err(GeomError::InvalidParameter(
                    "UV trim boundary lies outside surface parameter domain",
                ));
            }
        }
    }

    // Orient [u0_v, u1_v, v0_u, v1_u] consistently so:
    //   c00 = u0_v[0] == v0_u[0],  c10 = u1_v[0] == v0_u[last],
    //   c01 = u0_v[last] == v1_u[0], c11 = u1_v[last] == v1_u[last].
    let mut u0_v = boundaries_uv[0].to_vec();
    let mut u1_v = boundaries_uv[1].to_vec();
    let mut v0_u = boundaries_uv[2].to_vec();
    let mut v1_u = boundaries_uv[3].to_vec();

    let v0_start = v0_u[0];
    let v0_end = *v0_u.last().unwrap();
    let d_no_flip = min_end_dist(v0_start, &u0_v) + min_end_dist(v0_end, &u1_v);
    let d_flip = min_end_dist(v0_end, &u0_v) + min_end_dist(v0_start, &u1_v);
    if d_flip < d_no_flip {
        v0_u.reverse();
    }

    let p00 = v0_u[0];
    let p10 = *v0_u.last().unwrap();
    if (*u0_v.last().unwrap() - p00).length_squared() < (u0_v[0] - p00).length_squared() {
        u0_v.reverse();
    }
    if (*u1_v.last().unwrap() - p10).length_squared() < (u1_v[0] - p10).length_squared() {
        u1_v.reverse();
    }

    let p01 = *u0_v.last().unwrap();
    let p11 = *u1_v.last().unwrap();
    let v1_fwd = (v1_u[0] - p01).length() + (*v1_u.last().unwrap() - p11).length();
    let v1_rev = (*v1_u.last().unwrap() - p01).length() + (v1_u[0] - p11).length();
    if v1_rev < v1_fwd {
        v1_u.reverse();
    }

    let uv_diag = u_span.hypot(v_span);
    let corner_tol = 1e-3 * uv_diag;
    let gaps = [
        (u0_v[0] - v0_u[0]).length(),
        (u1_v[0] - *v0_u.last().unwrap()).length(),
        (*u0_v.last().unwrap() - v1_u[0]).length(),
        (*u1_v.last().unwrap() - *v1_u.last().unwrap()).length(),
    ];
    if gaps.iter().any(|&g| g > corner_tol) {
        return Err(GeomError::InvalidParameter(
            "4 UV boundary polylines do not meet cleanly at 4 corners",
        ));
    }

    // Snap corners to exact midpoints so the bilinearly-blended Coons UV map is exact at edges.
    let c00 = 0.5 * (u0_v[0] + v0_u[0]);
    let c10 = 0.5 * (u1_v[0] + *v0_u.last().unwrap());
    let c01 = 0.5 * (*u0_v.last().unwrap() + v1_u[0]);
    let c11 = 0.5 * (*u1_v.last().unwrap() + *v1_u.last().unwrap());
    u0_v[0] = c00;
    v0_u[0] = c00;
    u1_v[0] = c10;
    *v0_u.last_mut().unwrap() = c10;
    *u0_v.last_mut().unwrap() = c01;
    v1_u[0] = c01;
    *u1_v.last_mut().unwrap() = c11;
    *v1_u.last_mut().unwrap() = c11;

    // Verify non-degenerate quad area in UV space
    let diag_a = c11 - c00;
    let diag_b = c01 - c10;
    let approx_area = 0.5 * (diag_a.x * diag_b.y - diag_a.y * diag_b.x).abs();
    if approx_area <= 1e-14 * u_span * v_span {
        return Err(GeomError::InvalidParameter(
            "4-sided UV trim region has degenerate area",
        ));
    }

    let poly_u0 = Polyline2D::new_on_surface(u0_v, surface);
    let poly_u1 = Polyline2D::new_on_surface(u1_v, surface);
    let poly_v0 = Polyline2D::new_on_surface(v0_u, surface);
    let poly_v1 = Polyline2D::new_on_surface(v1_u, surface);

    let eval_coons_uv = |s: f64, t: f64| -> DVec2 {
        let cu0 = poly_u0.eval(t);
        let cu1 = poly_u1.eval(t);
        let cv0 = poly_v0.eval(s);
        let cv1 = poly_v1.eval(s);
        let bilin =
            (1.0 - s) * (1.0 - t) * c00 + s * (1.0 - t) * c10 + (1.0 - s) * t * c01 + s * t * c11;
        let raw = (1.0 - s) * cu0 + s * cu1 + (1.0 - t) * cv0 + t * cv1 - bilin;
        DVec2::new(raw.x.clamp(u_min, u_max), raw.y.clamp(v_min, v_max))
    };

    let nu = deg_u + spans_u;
    let nv = deg_v + spans_v;
    let knots_u = uniform_clamped_knots(deg_u, spans_u);
    let knots_v = uniform_clamped_knots(deg_v, spans_v);

    let ms = (nu * 4).max(25);
    let mt = (nv * 4).max(25);
    let s_vals: Vec<f64> = (0..ms).map(|a| (a as f64) / ((ms - 1) as f64)).collect();
    let t_vals: Vec<f64> = (0..mt).map(|b| (b as f64) / ((mt - 1) as f64)).collect();

    let mut grid = vec![DVec3::ZERO; ms * mt];
    for (a, &s) in s_vals.iter().enumerate() {
        for (b, &t) in t_vals.iter().enumerate() {
            let uv = eval_coons_uv(s, t);
            grid[a * mt + b] = surface.evaluate(uv.x, uv.y).point;
        }
    }

    let bu = build_basis_matrix(nu, deg_u, &knots_u, &s_vals);
    let bv = build_basis_matrix(nv, deg_v, &knots_v, &t_vals);

    let mut ctrl = vec![DVec3::ZERO; nu * nv];

    // Fit the 4 boundary curves with exact corner locking
    let edge_u0: Vec<DVec3> = (0..mt).map(|b| grid[b]).collect();
    let edge_u1: Vec<DVec3> = (0..mt).map(|b| grid[(ms - 1) * mt + b]).collect();
    let edge_v0: Vec<DVec3> = (0..ms).map(|a| grid[a * mt]).collect();
    let edge_v1: Vec<DVec3> = (0..ms).map(|a| grid[a * mt + (mt - 1)]).collect();

    let ctrl_u0 = fit_locked_1d(nv, mt, &bv, &edge_u0)?;
    let ctrl_u1 = fit_locked_1d(nv, mt, &bv, &edge_u1)?;
    let ctrl_v0 = fit_locked_1d(nu, ms, &bu, &edge_v0)?;
    let ctrl_v1 = fit_locked_1d(nu, ms, &bu, &edge_v1)?;

    for j in 0..nv {
        ctrl[j] = ctrl_u0[j];
        ctrl[(nu - 1) * nv + j] = ctrl_u1[j];
    }
    for i in 0..nu {
        ctrl[i * nv] = ctrl_v0[i];
        ctrl[i * nv + (nv - 1)] = ctrl_v1[i];
    }

    // Solve interior control points via exact separable tensor-product least squares
    let iu_cnt = nu.saturating_sub(2);
    let iv_cnt = nv.saturating_sub(2);
    if iu_cnt > 0 && iv_cnt > 0 {
        let mut c_row0 = vec![DVec3::ZERO; mt];
        let mut c_rown = vec![DVec3::ZERO; mt];
        for b in 0..mt {
            let mut acc0 = DVec3::ZERO;
            let mut accn = DVec3::ZERO;
            for j in 0..nv {
                let w = bv[b * nv + j];
                if w != 0.0 {
                    acc0 += w * ctrl[j];
                    accn += w * ctrl[(nu - 1) * nv + j];
                }
            }
            c_row0[b] = acc0;
            c_rown[b] = accn;
        }

        let mut c_col0 = vec![DVec3::ZERO; ms];
        let mut c_coln = vec![DVec3::ZERO; ms];
        for a in 0..ms {
            let mut acc0 = DVec3::ZERO;
            let mut accn = DVec3::ZERO;
            for i in 1..(nu - 1) {
                let w = bu[a * nu + i];
                if w != 0.0 {
                    acc0 += w * ctrl[i * nv];
                    accn += w * ctrl[i * nv + (nv - 1)];
                }
            }
            c_col0[a] = acc0;
            c_coln[a] = accn;
        }

        let mut rem = vec![DVec3::ZERO; ms * mt];
        for a in 0..ms {
            let bu0 = bu[a * nu];
            let bun = bu[a * nu + (nu - 1)];
            for b in 0..mt {
                let bv0 = bv[b * nv];
                let bvn = bv[b * nv + (nv - 1)];
                rem[a * mt + b] = grid[a * mt + b]
                    - bu0 * c_row0[b]
                    - bun * c_rown[b]
                    - bv0 * c_col0[a]
                    - bvn * c_coln[a];
            }
        }

        // Step A: (B_u_int^T B_u_int) Y = B_u_int^T R
        let mut gram_u = vec![0.0_f64; iu_cnt * iu_cnt];
        let mut rhs_u = vec![0.0_f64; iu_cnt * (3 * mt)];
        for a in 0..ms {
            for p in 0..iu_cnt {
                let bp = bu[a * nu + (p + 1)];
                if bp == 0.0 {
                    continue;
                }
                for q in 0..iu_cnt {
                    gram_u[p * iu_cnt + q] += bp * bu[a * nu + (q + 1)];
                }
                let row_off = p * (3 * mt);
                for b in 0..mt {
                    let r = rem[a * mt + b];
                    rhs_u[row_off + 3 * b] += bp * r.x;
                    rhs_u[row_off + 3 * b + 1] += bp * r.y;
                    rhs_u[row_off + 3 * b + 2] += bp * r.z;
                }
            }
        }
        for p in 0..iu_cnt {
            gram_u[p * iu_cnt + p] += 1e-13;
        }
        let y_flat = solve_spd_multi_rhs(iu_cnt, 3 * mt, &gram_u, &rhs_u)
            .map_err(|_| GeomError::InvalidParameter("singular u-direction trim convert fit"))?;

        // Step B: (B_v_int^T B_v_int) C_int^T = B_v_int^T Y^T
        let mut gram_v = vec![0.0_f64; iv_cnt * iv_cnt];
        let mut rhs_v = vec![0.0_f64; iv_cnt * (3 * iu_cnt)];
        for b in 0..mt {
            for p in 0..iv_cnt {
                let bp = bv[b * nv + (p + 1)];
                if bp == 0.0 {
                    continue;
                }
                for q in 0..iv_cnt {
                    gram_v[p * iv_cnt + q] += bp * bv[b * nv + (q + 1)];
                }
                let row_off = p * (3 * iu_cnt);
                for i_int in 0..iu_cnt {
                    let y_off = i_int * (3 * mt) + 3 * b;
                    rhs_v[row_off + 3 * i_int] += bp * y_flat[y_off];
                    rhs_v[row_off + 3 * i_int + 1] += bp * y_flat[y_off + 1];
                    rhs_v[row_off + 3 * i_int + 2] += bp * y_flat[y_off + 2];
                }
            }
        }
        for p in 0..iv_cnt {
            gram_v[p * iv_cnt + p] += 1e-13;
        }
        let c_flat = solve_spd_multi_rhs(iv_cnt, 3 * iu_cnt, &gram_v, &rhs_v)
            .map_err(|_| GeomError::InvalidParameter("singular v-direction trim convert fit"))?;

        for i_int in 0..iu_cnt {
            for j_int in 0..iv_cnt {
                let off = j_int * (3 * iu_cnt) + 3 * i_int;
                ctrl[(i_int + 1) * nv + (j_int + 1)] =
                    DVec3::new(c_flat[off], c_flat[off + 1], c_flat[off + 2]);
            }
        }
    }

    let weights = vec![1.0; nu * nv];
    let refit = NurbsSurface::new(deg_u, deg_v, knots_u, knots_v, nu, nv, &ctrl, &weights)?;

    // Certify worst-case boundary and interior 3D Euclidean deviations off the fit sample grid
    let mut max_boundary_deviation = 0.0_f64;
    let nb = (nu.max(nv) * 6 + 1).max(49);
    for k in 0..=nb {
        let p = (k as f64) / (nb as f64);
        for &(s, t) in &[(0.0, p), (1.0, p), (p, 0.0), (p, 1.0)] {
            let uv = eval_coons_uv(s, t);
            let orig_pt = surface.evaluate(uv.x, uv.y).point;
            let fit_pt = refit.evaluate(s, t).point;
            max_boundary_deviation = max_boundary_deviation.max((fit_pt - orig_pt).length());
        }
    }

    let mut max_surface_deviation = max_boundary_deviation;
    let ns_chk_u = (nu * 4 + 1).max(33);
    let ns_chk_v = (nv * 4 + 1).max(33);
    for iu in 0..=ns_chk_u {
        let s = (iu as f64) / (ns_chk_u as f64);
        for iv in 0..=ns_chk_v {
            let t = (iv as f64) / (ns_chk_v as f64);
            let uv = eval_coons_uv(s, t);
            let orig_pt = surface.evaluate(uv.x, uv.y).point;
            let fit_pt = refit.evaluate(s, t).point;
            max_surface_deviation = max_surface_deviation.max((fit_pt - orig_pt).length());
        }
    }

    Ok(TrimConvertResult {
        surface: refit,
        max_surface_deviation,
        max_boundary_deviation,
    })
}

#[inline]
fn min_end_dist(pt: DVec2, poly: &[DVec2]) -> f64 {
    let d0 = (pt - poly[0]).length();
    let d1 = (pt - *poly.last().unwrap()).length();
    d0.min(d1)
}

/// Chord-length parameterized 2D UV polyline over `[0, 1]`.
struct Polyline2D {
    pts: Vec<DVec2>,
    params: Vec<f64>,
}

impl Polyline2D {
    /// Parameterizes the UV polyline by 3D chord length along `surface` (`||S(p_i) - S(p_{i-1})||`),
    /// eliminating UV-metric aspect-ratio distortion on anisotropic surfaces (cylinders, spheres,
    /// toruses) while keeping 2-point straight UV edges exactly affine (`params = [0.0, 1.0]`).
    fn new_on_surface(pts: Vec<DVec2>, surface: &NurbsSurface) -> Self {
        let (u_min, u_max) = surface.domain_u();
        let (v_min, v_max) = surface.domain_v();
        let n = pts.len();
        let mut params = vec![0.0; n];
        let mut total_3d = 0.0;
        if n >= 2 {
            let mut prev_3d = surface
                .evaluate(pts[0].x.clamp(u_min, u_max), pts[0].y.clamp(v_min, v_max))
                .point;
            for i in 1..n {
                let cur_3d = surface
                    .evaluate(pts[i].x.clamp(u_min, u_max), pts[i].y.clamp(v_min, v_max))
                    .point;
                total_3d += (cur_3d - prev_3d).length();
                params[i] = total_3d;
                prev_3d = cur_3d;
            }
        }
        if total_3d > 1e-15 {
            for p in &mut params {
                *p /= total_3d;
            }
            params[n - 1] = 1.0;
        } else {
            let mut total = 0.0;
            for i in 1..n {
                total += (pts[i] - pts[i - 1]).length();
                params[i] = total;
            }
            if total > 1e-15 {
                for p in &mut params {
                    *p /= total;
                }
                params[n - 1] = 1.0;
            } else if n > 1 {
                for (i, p) in params.iter_mut().enumerate() {
                    *p = (i as f64) / ((n - 1) as f64);
                }
            }
        }
        Self { pts, params }
    }

    fn eval(&self, s: f64) -> DVec2 {
        let u = s.clamp(0.0, 1.0);
        let n = self.pts.len();
        if n == 1 || u <= 0.0 {
            return self.pts[0];
        }
        if u >= 1.0 {
            return self.pts[n - 1];
        }
        let mut lo = 0usize;
        let mut hi = n - 1;
        while lo + 1 < hi {
            let mid = (lo + hi) / 2;
            if self.params[mid] <= u {
                lo = mid;
            } else {
                hi = mid;
            }
        }
        let span = self.params[hi] - self.params[lo];
        if span <= 1e-15 {
            return self.pts[lo];
        }
        let alpha = ((u - self.params[lo]) / span).clamp(0.0, 1.0);
        (1.0 - alpha) * self.pts[lo] + alpha * self.pts[hi]
    }
}

fn uniform_clamped_knots(deg: usize, spans: usize) -> Vec<f64> {
    let mut knots = Vec::with_capacity(deg + spans + deg + 1);
    knots.extend(std::iter::repeat_n(0.0, deg + 1));
    for i in 1..spans {
        knots.push((i as f64) / (spans as f64));
    }
    knots.extend(std::iter::repeat_n(1.0, deg + 1));
    knots
}

fn build_basis_matrix(n_ctrl: usize, deg: usize, knots: &[f64], params: &[f64]) -> Vec<f64> {
    let m = params.len();
    let mut mat = vec![0.0_f64; m * n_ctrl];
    for (row, &u) in params.iter().enumerate() {
        let span = find_knot_span(n_ctrl, deg, u, knots);
        let basis = bspline_basis_derivs(span, u, deg, 0, knots);
        for (r, &bv) in basis[0].iter().enumerate().take(deg + 1) {
            mat[row * n_ctrl + (span - deg + r)] = bv;
        }
    }
    mat
}

fn fit_locked_1d(
    n_ctrl: usize,
    n_samples: usize,
    basis: &[f64],
    samples: &[DVec3],
) -> Result<Vec<DVec3>, GeomError> {
    let mut out = vec![DVec3::ZERO; n_ctrl];
    out[0] = samples[0];
    out[n_ctrl - 1] = samples[n_samples - 1];
    let inner = n_ctrl.saturating_sub(2);
    if inner == 0 {
        return Ok(out);
    }

    let mut ata = vec![0.0_f64; inner * inner];
    let mut atb = vec![0.0_f64; inner * 3];
    for (s_idx, &sample) in samples.iter().enumerate().take(n_samples) {
        let row_off = s_idx * n_ctrl;
        let rhs = sample - basis[row_off] * out[0] - basis[row_off + n_ctrl - 1] * out[n_ctrl - 1];
        for i in 0..inner {
            let bi = basis[row_off + i + 1];
            if bi == 0.0 {
                continue;
            }
            atb[i * 3] += bi * rhs.x;
            atb[i * 3 + 1] += bi * rhs.y;
            atb[i * 3 + 2] += bi * rhs.z;
            for j in 0..inner {
                ata[i * inner + j] += bi * basis[row_off + j + 1];
            }
        }
    }
    for i in 0..inner {
        ata[i * inner + i] += 1e-13;
    }
    let sol = solve_spd_multi_rhs(inner, 3, &ata, &atb)
        .map_err(|_| GeomError::InvalidParameter("singular boundary trim convert fit"))?;
    for i in 0..inner {
        out[i + 1] = DVec3::new(sol[i * 3], sol[i * 3 + 1], sol[i * 3 + 2]);
    }
    Ok(out)
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::frame::Axis3;

    #[test]
    fn trim_convert_four_sided_exact_plane_and_curved_sphere_patch() {
        // 1. Sub-region on a plane reproduces exact 3D points to machine precision
        let plane =
            NurbsSurface::plane(DVec3::ZERO, DVec3::X, DVec3::Y, (0.0, 10.0), (0.0, 10.0)).unwrap();
        let u0 = [DVec2::new(2.0, 1.0), DVec2::new(2.5, 6.0)];
        let u1 = [DVec2::new(7.0, 1.5), DVec2::new(8.0, 7.0)];
        let v0 = [DVec2::new(2.0, 1.0), DVec2::new(7.0, 1.5)];
        let v1 = [DVec2::new(2.5, 6.0), DVec2::new(8.0, 7.0)];
        let res = trim_convert_four_sided(&plane, [&u0, &u1, &v0, &v1], 1, 1, 1, 1).unwrap();
        assert!(res.max_boundary_deviation < 1e-12);
        assert!(res.max_surface_deviation < 1e-12);
        assert!(
            (res.surface.evaluate(0.0, 0.0).point - DVec3::new(2.0, 1.0, 0.0)).length() < 1e-12
        );
        assert!(
            (res.surface.evaluate(1.0, 1.0).point - DVec3::new(8.0, 7.0, 0.0)).length() < 1e-12
        );

        // 1b. Exact bicubic polynomial patch sub-region reproduces to machine precision (< 1e-11)
        let mut bicubic_pts = Vec::with_capacity(16);
        for i in 0..4 {
            let x = i as f64;
            for j in 0..4 {
                let y = j as f64;
                let z = 0.2 * x * x - 0.15 * y * y + 0.08 * x * y * (x - 1.5);
                bicubic_pts.push(DVec3::new(x, y, z));
            }
        }
        let bicubic = NurbsSurface::new(
            3,
            3,
            vec![0.0, 0.0, 0.0, 0.0, 1.0, 1.0, 1.0, 1.0],
            vec![0.0, 0.0, 0.0, 0.0, 1.0, 1.0, 1.0, 1.0],
            4,
            4,
            &bicubic_pts,
            &[1.0; 16],
        )
        .unwrap();
        let bu0 = [DVec2::new(0.2, 0.15), DVec2::new(0.2, 0.85)];
        let bu1 = [DVec2::new(0.8, 0.15), DVec2::new(0.8, 0.85)];
        let bv0 = [DVec2::new(0.2, 0.15), DVec2::new(0.8, 0.15)];
        let bv1 = [DVec2::new(0.2, 0.85), DVec2::new(0.8, 0.85)];
        let bicubic_conv =
            trim_convert_four_sided(&bicubic, [&bu0, &bu1, &bv0, &bv1], 3, 3, 1, 1).unwrap();
        assert!(
            bicubic_conv.max_boundary_deviation < 1e-12,
            "bicubic boundary dev: {:e}",
            bicubic_conv.max_boundary_deviation
        );
        assert!(
            bicubic_conv.max_surface_deviation < 1e-12,
            "bicubic surface dev: {:e}",
            bicubic_conv.max_surface_deviation
        );

        // 2. Curved 4-sided trimmed patch on a smooth sphere quadrant refits to < 5e-4
        let sphere = NurbsSurface::sphere(Axis3::world(DVec3::ZERO), 3.0).unwrap();
        let n = 49usize;
        let u0_s: Vec<DVec2> = (0..n)
            .map(|k| {
                let t = k as f64 / (n - 1) as f64;
                DVec2::new(
                    0.03 + 0.015 * (std::f64::consts::PI * t).sin(),
                    0.55 + 0.30 * t,
                )
            })
            .collect();
        let u1_s: Vec<DVec2> = (0..n)
            .map(|k| {
                let t = k as f64 / (n - 1) as f64;
                DVec2::new(
                    0.22 - 0.015 * (std::f64::consts::PI * t).sin(),
                    0.55 + 0.30 * t,
                )
            })
            .collect();
        let v0_s: Vec<DVec2> = (0..n)
            .map(|k| {
                let s = k as f64 / (n - 1) as f64;
                DVec2::new(
                    0.03 + 0.19 * s,
                    0.55 + 0.015 * (std::f64::consts::PI * s).sin(),
                )
            })
            .collect();
        // Deliberately reverse v1_s to verify auto-orientation!
        let v1_s_rev: Vec<DVec2> = (0..n)
            .rev()
            .map(|k| {
                let s = k as f64 / (n - 1) as f64;
                DVec2::new(
                    0.03 + 0.19 * s,
                    0.85 - 0.015 * (std::f64::consts::PI * s).sin(),
                )
            })
            .collect();
        let conv_coarse =
            trim_convert_four_sided(&sphere, [&u0_s, &u1_s, &v0_s, &v1_s_rev], 3, 3, 2, 2).unwrap();
        assert_eq!(conv_coarse.surface.deg_u(), 3);
        assert_eq!(conv_coarse.surface.deg_v(), 3);
        assert_eq!(conv_coarse.surface.nu(), 5);
        assert_eq!(conv_coarse.surface.nv(), 5);

        let conv_fine =
            trim_convert_four_sided(&sphere, [&u0_s, &u1_s, &v0_s, &v1_s_rev], 3, 3, 4, 4).unwrap();
        assert_eq!(conv_fine.surface.nu(), 7);
        assert_eq!(conv_fine.surface.nv(), 7);
        assert!(
            conv_fine.max_boundary_deviation < 5e-4,
            "fine boundary dev too high: {:e}",
            conv_fine.max_boundary_deviation
        );
        assert!(
            conv_fine.max_surface_deviation < 5e-4,
            "fine surface dev too high: {:e}",
            conv_fine.max_surface_deviation
        );
        assert!(conv_fine.max_surface_deviation < conv_coarse.max_surface_deviation);
        // Verify refit points genuinely sit on the radius-3 sphere
        for iu in 0..=8 {
            let s = iu as f64 / 8.0;
            for iv in 0..=8 {
                let t = iv as f64 / 8.0;
                let r = conv_fine.surface.evaluate(s, t).point.length();
                assert!((r - 3.0).abs() < 5e-4, "sphere radius error {r}");
            }
        }
    }
}
