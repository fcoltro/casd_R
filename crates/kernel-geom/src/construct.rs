use kernel_math::{
    DVec2, DVec3, bspline_basis_derivs_stack, find_knot_span, solve_spd_multi_rhs,
};

use crate::nurbs::{NurbsCurve, NurbsSurface};
use crate::traits::{GeomError, ParametricCurve, ParametricSurface};

/// Result of projecting a 3D curve orthogonally onto a `ParametricSurface` (Curve-on-Surface / CoS).
#[derive(Debug, Clone)]
pub struct CurveOnSurface {
    /// Synchronized 2D parametric `(u, v)` coordinates on the target surface.
    pub pcurve_uv: Vec<DVec2>,
    /// Exact 3D points evaluated on the target surface `S(u_k, v_k)`.
    pub points_3d: Vec<DVec3>,
    /// Maximum orthogonal projection distance `||S(u, v) - C(t)||` across all samples.
    pub max_distance: f64,
    /// Maximum tangential orthogonality error `|((S - C) · S_u)| / (||S - C|| ||S_u||)`.
    pub max_orthogonality_err: f64,
}

/// Computes chord-length normalized parameters in `[0, 1]` for a sequence of 3D points.
fn chord_length_params(pts: &[DVec3]) -> Vec<f64> {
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
fn averaging_knot_vector(deg: usize, params: &[f64]) -> Vec<f64> {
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

/// Solves a dense `n x n` linear system `A * X = B` for `rhs_cols` columns via Gaussian elimination
/// with partial pivoting (exact for non-symmetric B-spline collocation matrices).
fn solve_dense_multi_rhs(
    n: usize,
    rhs_cols: usize,
    a_in: &[f64],
    b_in: &[f64],
) -> Result<Vec<f64>, GeomError> {
    let mut a = a_in.to_vec();
    let mut b = b_in.to_vec();

    for col in 0..n {
        let mut pivot_row = col;
        let mut best = a[col * n + col].abs();
        for row in (col + 1)..n {
            let v = a[row * n + col].abs();
            if v > best {
                best = v;
                pivot_row = row;
            }
        }
        if best < 1e-14 {
            return Err(GeomError::InvalidParameter(
                "singular B-spline interpolation matrix",
            ));
        }
        if pivot_row != col {
            for k in col..n {
                a.swap(col * n + k, pivot_row * n + k);
            }
            for c in 0..rhs_cols {
                b.swap(col * rhs_cols + c, pivot_row * rhs_cols + c);
            }
        }
        let diag = a[col * n + col];
        for row in (col + 1)..n {
            let factor = a[row * n + col] / diag;
            if factor == 0.0 {
                continue;
            }
            for k in (col + 1)..n {
                a[row * n + k] -= factor * a[col * n + k];
            }
            for c in 0..rhs_cols {
                b[row * rhs_cols + c] -= factor * b[col * rhs_cols + c];
            }
        }
    }

    let mut x = vec![0.0; n * rhs_cols];
    for row in (0..n).rev() {
        let diag = a[row * n + row];
        for c in 0..rhs_cols {
            let mut sum = b[row * rhs_cols + c];
            for k in (row + 1)..n {
                sum -= a[row * n + k] * x[k * rhs_cols + c];
            }
            x[row * rhs_cols + c] = sum / diag;
        }
    }
    Ok(x)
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
    let r_flat = solve_dense_multi_rhs(nu, 3 * nv, &mat_u, &rhs_u)?;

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
    let p_flat = solve_dense_multi_rhs(nv, 3 * nu, &mat_v, &rhs_v)?;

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

/// Lofts section curves at explicitly specified loft parameters `params_v` (used by Gordon surfaces).
fn loft_curves_at_params<C: ParametricCurve>(
    sections: &[&C],
    params_v: &[f64],
    u_samples: usize,
    u_degree: usize,
    v_degree: usize,
) -> Result<NurbsSurface, GeomError> {
    let nv = sections.len();
    if nv < 2 || params_v.len() != nv {
        return Err(GeomError::InvalidParameter(
            "loft requires at least 2 section curves with matching parameters",
        ));
    }
    let nu = u_samples.max(4);
    let params_u: Vec<f64> = (0..nu).map(|i| i as f64 / (nu - 1) as f64).collect();
    let mut grid = vec![DVec3::ZERO; nu * nv];
    for (j, sec) in sections.iter().enumerate() {
        let (t0, t1) = sec.domain();
        for (i, &u) in params_u.iter().enumerate() {
            let t = t0 + u * (t1 - t0);
            grid[i * nv + j] = sec.evaluate(t).point;
        }
    }
    interpolate_surface_grid(nu, nv, u_degree, v_degree, &params_u, params_v, &grid)
}

/// Exact **Global NURBS Loft / Skinning** (Piegl & Tiller Algorithm A10.1):
/// constructs a smooth `NurbsSurface` interpolating all input section curves `sections[0..k]`
/// along the `v` loft direction with polynomial degree `v_degree` (clamped to `k - 1`).
pub fn loft_curves<C: ParametricCurve>(
    sections: &[&C],
    u_samples: usize,
    u_degree: usize,
    v_degree: usize,
) -> Result<NurbsSurface, GeomError> {
    let nv = sections.len();
    if nv < 2 {
        return Err(GeomError::InvalidParameter("loft requires at least 2 section curves"));
    }
    let nu = u_samples.max(4);
    let params_u: Vec<f64> = (0..nu).map(|i| i as f64 / (nu - 1) as f64).collect();

    // Sample all section curves along normalized u in [0, 1], automatically aligning each
    // consecutive section's orientation (and closed-loop seam shift) to prevent loft twists!
    let mut grid = vec![DVec3::ZERO; nu * nv];
    for (j, sec) in sections.iter().enumerate() {
        let (t0, t1) = sec.domain();
        let mut row: Vec<DVec3> = params_u
            .iter()
            .map(|&u| sec.evaluate(t0 + u * (t1 - t0)).point)
            .collect();
        if j > 0 {
            let prev_row: Vec<DVec3> = (0..nu).map(|i| grid[i * nv + (j - 1)]).collect();
            let is_closed = (row[0] - row[nu - 1]).length() < 1e-4;
            if is_closed {
                // Find best cyclic seam shift & orientation (forward vs reversed) minimizing distance
                let m = nu - 1;
                let mut best_cost = f64::INFINITY;
                let mut best_shift = 0usize;
                let mut best_rev = false;
                for rev in [false, true] {
                    for shift in 0..m {
                        let mut cost = 0.0;
                        for (i, &pp) in prev_row.iter().enumerate().take(m) {
                            let idx = if rev {
                                (m + shift - (i % m)) % m
                            } else {
                                (shift + i) % m
                            };
                            cost += (row[idx] - pp).length_squared();
                        }
                        if cost < best_cost {
                            best_cost = cost;
                            best_shift = shift;
                            best_rev = rev;
                        }
                    }
                }
                if best_rev || best_shift != 0 {
                    let orig = row.clone();
                    for (i, slot) in row.iter_mut().enumerate().take(m) {
                        let idx = if best_rev {
                            (m + best_shift - (i % m)) % m
                        } else {
                            (best_shift + i) % m
                        };
                        *slot = orig[idx];
                    }
                    row[m] = row[0];
                }
            } else {
                let fwd_cost: f64 = row
                    .iter()
                    .zip(prev_row.iter())
                    .map(|(&a, &b)| (a - b).length_squared())
                    .sum();
                let rev_cost: f64 = row
                    .iter()
                    .rev()
                    .zip(prev_row.iter())
                    .map(|(&a, &b)| (a - b).length_squared())
                    .sum();
                if rev_cost + 1e-9 < fwd_cost {
                    row.reverse();
                }
            }
        }
        for (i, &pt) in row.iter().enumerate() {
            grid[i * nv + j] = pt;
        }
    }

    // Compute averaged chord-length parameters along the loft direction v (Piegl & Tiller Eq. 10.6)
    let mut params_v = vec![0.0; nv];
    let mut col = vec![DVec3::ZERO; nv];
    for i in 0..nu {
        for j in 0..nv {
            col[j] = grid[i * nv + j];
        }
        let cp = chord_length_params(&col);
        for j in 0..nv {
            params_v[j] += cp[j] / (nu as f64);
        }
    }
    params_v[0] = 0.0;
    params_v[nv - 1] = 1.0;

    interpolate_surface_grid(nu, nv, u_degree, v_degree, &params_u, &params_v, &grid)
}

/// Orthogonal frame `(origin, tangent, r_axis, s_axis)` along a sweep rail curve.
#[derive(Debug, Clone, Copy)]
pub struct BishopFrame {
    pub origin: DVec3,
    pub tangent: DVec3,
    pub r_axis: DVec3,
    pub s_axis: DVec3,
}

/// Computes exact **Double-Reflection Rotation-Minimizing Frames (RMF / Bishop Frames)**
/// along any 3D curve (Wang, Jüttler, Zheng & Liu, ACM TOG 27(1), 2008).
/// Eliminates Frenet-frame 180° flips at inflection points and straight segments.
pub fn compute_bishop_frames<C: ParametricCurve>(
    rail: &C,
    stations: usize,
) -> Result<Vec<BishopFrame>, GeomError> {
    let n = stations.max(2);
    let (t0, t1) = rail.domain();
    let mut pts = Vec::with_capacity(n);
    let mut tangents = Vec::with_capacity(n);
    for k in 0..n {
        let t = t0 + (t1 - t0) * (k as f64) / ((n - 1) as f64);
        let e = rail.evaluate(t);
        let tan = e.d1.normalize();
        if tan.length_squared() < 0.25 {
            return Err(GeomError::InvalidParameter("degenerate zero-tangent rail curve"));
        }
        pts.push(e.point);
        tangents.push(tan);
    }

    // Initial orthonormal reference vector r0 orthogonal to t0
    let t_init = tangents[0];
    let hint = if t_init.z.abs() < 0.9 { DVec3::Z } else { DVec3::X };
    let r0 = (hint - hint.dot(t_init) * t_init).normalize();
    let s0 = t_init.cross(r0).normalize();

    let mut frames = Vec::with_capacity(n);
    frames.push(BishopFrame {
        origin: pts[0],
        tangent: t_init,
        r_axis: r0,
        s_axis: s0,
    });

    // Double-reflection method (Wang et al. 2008, Eq. 5-8): 4th-order accurate RMF propagation
    for i in 0..(n - 1) {
        let prev = frames[i];
        let v1 = pts[i + 1] - pts[i];
        let c1 = v1.length_squared();
        let (r_l, t_l) = if c1 > 1e-24 {
            let r_l = prev.r_axis - (2.0 / c1) * v1.dot(prev.r_axis) * v1;
            let t_l = prev.tangent - (2.0 / c1) * v1.dot(prev.tangent) * v1;
            (r_l, t_l)
        } else {
            (prev.r_axis, prev.tangent)
        };

        let v2 = tangents[i + 1] - t_l;
        let c2 = v2.length_squared();
        let r_next_raw = if c2 > 1e-24 {
            r_l - (2.0 / c2) * v2.dot(r_l) * v2
        } else {
            r_l
        };
        let t_next = tangents[i + 1];
        let r_next = (r_next_raw - r_next_raw.dot(t_next) * t_next).normalize();
        let s_next = t_next.cross(r_next).normalize();
        frames.push(BishopFrame {
            origin: pts[i + 1],
            tangent: t_next,
            r_axis: r_next,
            s_axis: s_next,
        });
    }

    Ok(frames)
}

/// **1-Rail Sweep** along `rail` using exact **Rotation-Minimizing Bishop Frames**:
/// maps the 2D profile curve `profile(u) = (x(u), y(u))` (embedded in the XY plane of `profile`)
/// into each station frame `origin + x * r_axis + y * s_axis` and interpolates a smooth `NurbsSurface`.
pub fn sweep_one_rail<R: ParametricCurve, P: ParametricCurve>(
    rail: &R,
    profile: &P,
    u_samples: usize,
    v_stations: usize,
) -> Result<NurbsSurface, GeomError> {
    let nu = u_samples.max(5);
    let nv = v_stations.max(5);
    let frames = compute_bishop_frames(rail, nv)?;

    let (pu0, pu1) = profile.domain();
    let params_u: Vec<f64> = (0..nu).map(|i| i as f64 / (nu - 1) as f64).collect();
    let prof_pts: Vec<DVec3> = params_u
        .iter()
        .map(|&u| profile.evaluate(pu0 + u * (pu1 - pu0)).point)
        .collect();

    let mut grid = vec![DVec3::ZERO; nu * nv];
    for (j, f) in frames.iter().enumerate() {
        for (i, &pp) in prof_pts.iter().enumerate() {
            grid[i * nv + j] = f.origin + pp.x * f.r_axis + pp.y * f.s_axis + pp.z * f.tangent;
        }
    }

    let rail_pts: Vec<DVec3> = frames.iter().map(|f| f.origin).collect();
    let params_v = chord_length_params(&rail_pts);
    interpolate_surface_grid(nu, nv, 3, 3, &params_u, &params_v, &grid)
}

/// **Positioned 1-Rail Sweep** along `rail` using Bishop RMF frames:
/// automatically centers and projects an arbitrary 3D world-space `profile` curve (located anywhere
/// in 3D space or on any construction plane) into its own local 2D cross-section frame before
/// sweeping along `rail`. Prevents off-origin user profiles from flying away from the rail!
pub fn sweep_one_rail_positioned<R: ParametricCurve, P: ParametricCurve>(
    rail: &R,
    profile: &P,
    u_samples: usize,
    v_stations: usize,
) -> Result<NurbsSurface, GeomError> {
    let nu = u_samples.max(5);
    let nv = v_stations.max(5);
    let frames = compute_bishop_frames(rail, nv)?;

    let (pu0, pu1) = profile.domain();
    let params_u: Vec<f64> = (0..nu).map(|i| i as f64 / (nu - 1) as f64).collect();
    let prof_pts: Vec<DVec3> = params_u
        .iter()
        .map(|&u| profile.evaluate(pu0 + u * (pu1 - pu0)).point)
        .collect();

    // Compute profile centroid (excluding duplicated closing endpoint if closed)
    let is_closed = (prof_pts[0] - prof_pts[nu - 1]).length() < 1e-4;
    let count = if is_closed { nu - 1 } else { nu };
    let centroid = prof_pts.iter().take(count).copied().fold(DVec3::ZERO, |a, b| a + b)
        / (count.max(1) as f64);

    // Estimate profile best-fit plane normal via Newell's method / largest non-collinear pair
    let mut n_acc = DVec3::ZERO;
    for i in 0..count {
        let a = prof_pts[i] - centroid;
        let b = prof_pts[(i + 1) % count] - centroid;
        n_acc += a.cross(b);
    }
    let prof_n = if n_acc.length_squared() > 1e-12 {
        n_acc.normalize()
    } else {
        // Straight line profile: pick normal perpendicular to chord
        let chord = (prof_pts[nu - 1] - prof_pts[0]).normalize();
        let hint = if chord.z.abs() < 0.9 { DVec3::Z } else { DVec3::Y };
        let u = chord.cross(hint).normalize();
        chord.cross(u).normalize()
    };
    let ref_v = if prof_n.x.abs() < 0.9 { DVec3::X } else { DVec3::Y };
    let prof_u = (ref_v - ref_v.dot(prof_n) * prof_n).normalize();
    let prof_v = prof_n.cross(prof_u).normalize();

    let local_pts: Vec<DVec3> = prof_pts
        .iter()
        .map(|&p| {
            let d = p - centroid;
            DVec3::new(d.dot(prof_u), d.dot(prof_v), d.dot(prof_n))
        })
        .collect();

    let mut grid = vec![DVec3::ZERO; nu * nv];
    for (j, f) in frames.iter().enumerate() {
        for (i, &lp) in local_pts.iter().enumerate() {
            grid[i * nv + j] = f.origin + lp.x * f.r_axis + lp.y * f.s_axis + lp.z * f.tangent;
        }
    }

    let rail_pts: Vec<DVec3> = frames.iter().map(|f| f.origin).collect();
    let params_v = chord_length_params(&rail_pts);
    interpolate_surface_grid(nu, nv, 3, 3, &params_u, &params_v, &grid)
}

/// **Exact Rational NURBS Linear Extrusion** of any open or closed 3D `NurbsCurve` along
/// `direction` by `distance`, producing an exact degree-`(p, 1)` rational `NurbsSurface` sheet
/// that preserves exact curve weights (e.g., exact circular arcs extrude to exact cylindrical sheets).
pub fn extrude_curve_to_nurbs(
    curve: &NurbsCurve,
    direction: DVec3,
    distance: f64,
) -> Result<NurbsSurface, GeomError> {
    if direction.length_squared() < 1e-14 || distance.abs() < 1e-12 {
        return Err(GeomError::InvalidParameter(
            "extrude direction must be non-zero and distance must be non-zero",
        ));
    }
    let delta = direction.normalize() * distance;
    let ctrl = curve.control_points_hom();
    let nu = ctrl.len();
    let mut points = Vec::with_capacity(nu * 2);
    let mut weights = Vec::with_capacity(nu * 2);
    for &h in ctrl {
        let p = h.truncate() / h.w;
        points.push(p);
        weights.push(h.w);
        points.push(p + delta);
        weights.push(h.w);
    }
    NurbsSurface::new(
        curve.degree(),
        1,
        curve.knots().to_vec(),
        vec![0.0, 0.0, 1.0, 1.0],
        nu,
        2,
        &points,
        &weights,
    )
}

/// Joins 2 or more touching 3D `NurbsCurve` segments into a single continuous 3D `NurbsCurve`,
/// automatically ordering & flipping segments whose endpoints meet within `tol`.
pub fn join_nurbs_curves(curves: &[&NurbsCurve], tol: f64) -> Result<NurbsCurve, GeomError> {
    if curves.len() < 2 {
        return Err(GeomError::InvalidParameter(
            "join_nurbs_curves requires at least 2 curves",
        ));
    }
    let mut remaining: Vec<NurbsCurve> = curves.iter().map(|c| (*c).clone()).collect();
    let mut chain: Vec<NurbsCurve> = vec![remaining.remove(0)];

    while !remaining.is_empty() {
        let chain_start = {
            let c = &chain[0];
            c.evaluate(c.domain().0).point
        };
        let chain_end = {
            let c = chain.last().unwrap();
            c.evaluate(c.domain().1).point
        };
        let mut best: Option<(usize, bool, bool, f64)> = None; // (idx, append_end, flip, dist)
        for (i, cand) in remaining.iter().enumerate() {
            let (t0, t1) = cand.domain();
            let s = cand.evaluate(t0).point;
            let e = cand.evaluate(t1).point;
            let opts = [
                (true, false, (chain_end - s).length()),
                (true, true, (chain_end - e).length()),
                (false, true, (chain_start - s).length()),
                (false, false, (chain_start - e).length()),
            ];
            for (append_end, flip, d) in opts {
                if d <= tol && best.is_none_or(|b| d < b.3) {
                    best = Some((i, append_end, flip, d));
                }
            }
        }
        let Some((idx, append_end, flip, _)) = best else {
            return Err(GeomError::InvalidParameter(
                "curves do not meet at endpoints within join tolerance",
            ));
        };
        let mut seg = remaining.remove(idx);
        if flip {
            seg = seg.reverse();
        }
        if append_end {
            chain.push(seg);
        } else {
            chain.insert(0, seg);
        }
    }

    // If all segments share degree 1, build an exact degree-1 composite polyline NURBS
    if chain.iter().all(|c| c.degree() == 1) {
        let mut pts = Vec::new();
        for (si, seg) in chain.iter().enumerate() {
            for (ci, &h) in seg.control_points_hom().iter().enumerate() {
                if si > 0 && ci == 0 {
                    continue;
                }
                pts.push(h.truncate() / h.w);
            }
        }
        let params = chord_length_params(&pts);
        let mut knots = Vec::with_capacity(pts.len() + 2);
        knots.push(0.0);
        knots.extend_from_slice(&params);
        knots.push(1.0);
        let weights = vec![1.0; pts.len()];
        return NurbsCurve::new(1, knots, &pts, &weights);
    }

    // General smooth/mixed curves: sample dense chord points preserving exact corner junctions
    let mut sample_pts = Vec::new();
    for (si, seg) in chain.iter().enumerate() {
        let (t0, t1) = seg.domain();
        let n_seg = (seg.control_points_hom().len() * 6).clamp(12, 48);
        let start_k = usize::from(si > 0);
        for k in start_k..=n_seg {
            let t = t0 + (t1 - t0) * (k as f64) / (n_seg as f64);
            sample_pts.push(seg.evaluate(t).point);
        }
    }
    let m = sample_pts.len();
    let deg = 3.min(m - 1).max(1);
    let params = chord_length_params(&sample_pts);
    let knots = averaging_knot_vector(deg, &params);
    let mut mat = vec![0.0; m * m];
    for (row, &u) in params.iter().enumerate() {
        let span = find_knot_span(m, deg, u, &knots);
        let basis = bspline_basis_derivs_stack(span, u, deg, &knots)[0];
        for (k, &bk) in basis.iter().enumerate().take(deg + 1) {
            mat[row * m + (span - deg + k)] = bk;
        }
    }
    let mut rhs = vec![0.0; m * 3];
    for (i, &p) in sample_pts.iter().enumerate() {
        rhs[3 * i] = p.x;
        rhs[3 * i + 1] = p.y;
        rhs[3 * i + 2] = p.z;
    }
    let sol = solve_dense_multi_rhs(m, 3, &mat, &rhs)?;
    let ctrl: Vec<DVec3> = (0..m)
        .map(|i| DVec3::new(sol[3 * i], sol[3 * i + 1], sol[3 * i + 2]))
        .collect();
    let weights = vec![1.0; ctrl.len()];
    NurbsCurve::new(deg, knots, &ctrl, &weights)
}

/// **2-Rail Sweep** smoothly scaling and orienting `profile` between `rail_a(v)` (`u = 0`)
/// and `rail_b(v)` (`u = 1`) at every station along `v in [0, 1]`.
pub fn sweep_two_rails<RA: ParametricCurve, RB: ParametricCurve, P: ParametricCurve>(
    rail_a: &RA,
    rail_b: &RB,
    profile: &P,
    u_samples: usize,
    v_stations: usize,
) -> Result<NurbsSurface, GeomError> {
    let nu = u_samples.max(5);
    let nv = v_stations.max(5);
    let (a0, a1) = rail_a.domain();
    let (b0, b1) = rail_b.domain();
    let (p0, p1) = profile.domain();

    let params_u: Vec<f64> = (0..nu).map(|i| i as f64 / (nu - 1) as f64).collect();
    let prof_start = profile.evaluate(p0).point;
    let prof_end = profile.evaluate(p1).point;
    let prof_chord = prof_end - prof_start;
    let prof_len = prof_chord.length();
    if prof_len < 1e-12 {
        return Err(GeomError::InvalidParameter(
            "2-rail profile start and end points coincide",
        ));
    }
    let prof_x = prof_chord / prof_len;
    // Decompose profile into normalized chord coordinate alpha in [0, 1] + transverse offset vector
    let prof_local: Vec<(f64, f64, f64)> = {
        let hint = if prof_x.z.abs() < 0.9 { DVec3::Z } else { DVec3::Y };
        let prof_z = (hint - hint.dot(prof_x) * prof_x).normalize();
        let prof_y = prof_z.cross(prof_x).normalize();
        params_u
            .iter()
            .map(|&u| {
                let d = profile.evaluate(p0 + u * (p1 - p0)).point - prof_start;
                (d.dot(prof_x) / prof_len, d.dot(prof_y) / prof_len, d.dot(prof_z) / prof_len)
            })
            .collect()
    };

    let mut grid = vec![DVec3::ZERO; nu * nv];
    let mut mid_spine = Vec::with_capacity(nv);
    let mut prev_up: Option<DVec3> = None;

    for j in 0..nv {
        let s = j as f64 / (nv - 1) as f64;
        let ea = rail_a.evaluate(a0 + s * (a1 - a0));
        let eb = rail_b.evaluate(b0 + s * (b1 - b0));
        let span_vec = eb.point - ea.point;
        let span_len = span_vec.length();
        if span_len < 1e-12 {
            return Err(GeomError::InvalidParameter("2-rail curves intersect/collapse"));
        }
        let x_ax = span_vec / span_len;
        let tan_avg = (ea.d1.normalize() + eb.d1.normalize()).normalize();
        let mut z_ax = x_ax.cross(tan_avg);
        if z_ax.length_squared() < 1e-10 {
            let hint = prev_up.unwrap_or(DVec3::Z);
            z_ax = hint - hint.dot(x_ax) * x_ax;
        }
        z_ax = z_ax.normalize();
        if let Some(pu) = prev_up
            && z_ax.dot(pu) < 0.0
        {
            z_ax = -z_ax;
        }
        prev_up = Some(z_ax);
        let y_ax = z_ax.cross(x_ax).normalize();
        mid_spine.push((ea.point + eb.point) * 0.5);

        for (i, &(lx, ly, lz)) in prof_local.iter().enumerate() {
            grid[i * nv + j] = ea.point + span_len * (lx * x_ax + ly * y_ax + lz * z_ax);
        }
    }

    let params_v = chord_length_params(&mid_spine);
    interpolate_surface_grid(nu, nv, 3, 3, &params_u, &params_v, &grid)
}

/// Exact **Bilinear Coons Patch** (Boolean Sum `L_u + L_v - B`) interpolating 4 compatible
/// boundary curves `c_v0(u)` (`v=0`), `c_v1(u)` (`v=1`), `d_u0(v)` (`u=0`), `d_u1(v)` (`u=1`)
/// into a smooth `NurbsSurface`.
pub fn coons_patch<C: ParametricCurve>(
    c_v0: &C,
    c_v1: &C,
    d_u0: &C,
    d_u1: &C,
    samples_u: usize,
    samples_v: usize,
) -> Result<NurbsSurface, GeomError> {
    let nu = samples_u.max(5);
    let nv = samples_v.max(5);
    let params_u: Vec<f64> = (0..nu).map(|i| i as f64 / (nu - 1) as f64).collect();
    let params_v: Vec<f64> = (0..nv).map(|j| j as f64 / (nv - 1) as f64).collect();

    let eval_norm = |c: &C, s: f64| -> DVec3 {
        let (t0, t1) = c.domain();
        c.evaluate(t0 + s * (t1 - t0)).point
    };

    let p00 = (eval_norm(c_v0, 0.0) + eval_norm(d_u0, 0.0)) * 0.5;
    let p10 = (eval_norm(c_v0, 1.0) + eval_norm(d_u1, 0.0)) * 0.5;
    let p01 = (eval_norm(c_v1, 0.0) + eval_norm(d_u0, 1.0)) * 0.5;
    let p11 = (eval_norm(c_v1, 1.0) + eval_norm(d_u1, 1.0)) * 0.5;

    let mut grid = vec![DVec3::ZERO; nu * nv];
    for (i, &u) in params_u.iter().enumerate() {
        let cu0 = eval_norm(c_v0, u);
        let cu1 = eval_norm(c_v1, u);
        for (j, &v) in params_v.iter().enumerate() {
            let dv0 = eval_norm(d_u0, v);
            let dv1 = eval_norm(d_u1, v);
            let lu = (1.0 - v) * cu0 + v * cu1;
            let lv = (1.0 - u) * dv0 + u * dv1;
            let bilin = (1.0 - u) * (1.0 - v) * p00
                + u * (1.0 - v) * p10
                + (1.0 - u) * v * p01
                + u * v * p11;
            grid[i * nv + j] = lu + lv - bilin;
        }
    }

    interpolate_surface_grid(nu, nv, 3, 3, &params_u, &params_v, &grid)
}

/// Exact **Gordon Curve-Network Surface** (Piegl & Tiller Section 10.5):
/// Boolean sum `S(u, v) = L_u(u, v) + L_v(u, v) - T(u, v)` interpolating an arbitrary `M x N`
/// intersecting network of `u_curves` (at parameters `v_vals`) and `v_curves` (at parameters `u_vals`).
pub fn gordon_surface<C: ParametricCurve>(
    u_curves: &[&C],
    v_vals: &[f64],
    v_curves: &[&C],
    u_vals: &[f64],
    samples_u: usize,
    samples_v: usize,
) -> Result<NurbsSurface, GeomError> {
    let m_v = u_curves.len();
    let m_u = v_curves.len();
    if m_v < 2 || m_u < 2 || v_vals.len() != m_v || u_vals.len() != m_u {
        return Err(GeomError::InvalidParameter(
            "Gordon surface requires >= 2 u-curves and >= 2 v-curves with matching parameters",
        ));
    }

    // 1. Loft u_curves at EXACT v_vals -> L_u(u, v)
    let lu_surf = loft_curves_at_params(u_curves, v_vals, samples_u.max(8), 3, 3)?;

    // 2. Loft v_curves at EXACT u_vals -> L_v(u, v) (transposed u/v roles)
    let lv_transposed = loft_curves_at_params(v_curves, u_vals, samples_v.max(8), 3, 3)?;

    // 3. Tensor-product intersection-point interpolant T(u, v) at (u_vals[i], v_vals[j])
    let mut inter_grid = vec![DVec3::ZERO; m_u * m_v];
    for (i, &u) in u_vals.iter().enumerate() {
        for (j, &v) in v_vals.iter().enumerate() {
            let (ta0, ta1) = u_curves[j].domain();
            let (tb0, tb1) = v_curves[i].domain();
            let pa = u_curves[j].evaluate(ta0 + u * (ta1 - ta0)).point;
            let pb = v_curves[i].evaluate(tb0 + v * (tb1 - tb0)).point;
            inter_grid[i * m_v + j] = (pa + pb) * 0.5;
        }
    }
    let t_surf = interpolate_surface_grid(m_u, m_v, 3, 3, u_vals, v_vals, &inter_grid)?;

    // 4. Sample Boolean sum S(u, v) = L_u(u, v) + L_v(u, v) - T(u, v) on dense grid -> single NURBS
    let nu = samples_u.max(9);
    let nv = samples_v.max(9);
    let params_u: Vec<f64> = (0..nu).map(|i| i as f64 / (nu - 1) as f64).collect();
    let params_v: Vec<f64> = (0..nv).map(|j| j as f64 / (nv - 1) as f64).collect();
    let mut grid = vec![DVec3::ZERO; nu * nv];
    for (i, &u) in params_u.iter().enumerate() {
        for (j, &v) in params_v.iter().enumerate() {
            let p_lu = lu_surf.evaluate(u, v).point;
            let p_lv = lv_transposed.evaluate(v, u).point;
            let p_t = t_surf.evaluate(u, v).point;
            grid[i * nv + j] = p_lu + p_lv - p_t;
        }
    }

    interpolate_surface_grid(nu, nv, 3, 3, &params_u, &params_v, &grid)
}

/// Projects a single 3D point orthogonally onto `surf` starting from `(u_init, v_init)` via damped
/// Gauss–Newton minimization of `0.5 * ||S(u, v) - target||^2`.
fn project_point_newton<S: ParametricSurface>(
    surf: &S,
    target: DVec3,
    u_init: f64,
    v_init: f64,
) -> (f64, f64, DVec3) {
    let (u0, u1) = surf.domain_u();
    let (v0, v1) = surf.domain_v();
    let mut u = u_init.clamp(u0, u1);
    let mut v = v_init.clamp(v0, v1);

    for _ in 0..24 {
        let e = surf.evaluate(u, v);
        let r = e.point - target;
        let g0 = r.dot(e.du);
        let g1 = r.dot(e.dv);
        if g0.abs() < 1e-12 && g1.abs() < 1e-12 {
            return (u, v, e.point);
        }
        // Full Gauss–Newton + second-order curvature Hessian with Levenberg damping for SPD guarantee
        let j00 = e.du.dot(e.du) + r.dot(e.duu).max(-0.5 * e.du.dot(e.du)) + 1e-10;
        let j01 = e.du.dot(e.dv) + r.dot(e.duv);
        let j11 = e.dv.dot(e.dv) + r.dot(e.dvv).max(-0.5 * e.dv.dot(e.dv)) + 1e-10;
        let a = [j00, j01, j01, j11];
        let b = [-g0, -g1];

        let step = if let Ok(sol) = solve_spd_multi_rhs(2, 1, &a, &b) {
            (sol[0], sol[1])
        } else {
            // Pure Gauss–Newton fallback (always SPD!)
            let gn = [
                e.du.dot(e.du) + 1e-9,
                e.du.dot(e.dv),
                e.du.dot(e.dv),
                e.dv.dot(e.dv) + 1e-9,
            ];
            match solve_spd_multi_rhs(2, 1, &gn, &b) {
                Ok(sol) => (sol[0], sol[1]),
                Err(_) => break,
            }
        };

        let cur_err2 = r.length_squared();
        let mut alpha = 1.0;
        let mut accepted = false;
        for _ in 0..8 {
            let un = (u + alpha * step.0).clamp(u0, u1);
            let vn = (v + alpha * step.1).clamp(v0, v1);
            let en = surf.evaluate(un, vn);
            if (en.point - target).length_squared() <= cur_err2 + 1e-15 {
                u = un;
                v = vn;
                accepted = true;
                break;
            }
            alpha *= 0.5;
        }
        if !accepted || (step.0 * step.0 + step.1 * step.1).sqrt() * alpha < 1e-13 {
            break;
        }
    }

    let pt = surf.evaluate(u, v).point;
    (u, v, pt)
}

/// Projects any 3D styling curve `curve` orthogonally onto any `ParametricSurface` `surf`
/// (**Curve-on-Surface / CoS**), using coarse grid seeding + warm-started damped Newton refinement.
pub fn project_curve_onto_surface<C: ParametricCurve, S: ParametricSurface>(
    curve: &C,
    surf: &S,
    samples: usize,
) -> CurveOnSurface {
    let n = samples.max(4);
    let (t0, t1) = curve.domain();
    let (u0, u1) = surf.domain_u();
    let (v0, v1) = surf.domain_v();

    // Precompute coarse 17x17 surface seed table for reliable global closest-point initialization
    const SEED_N: usize = 17;
    let mut seed_uv = Vec::with_capacity(SEED_N * SEED_N);
    let mut seed_pt = Vec::with_capacity(SEED_N * SEED_N);
    for i in 0..SEED_N {
        let u = u0 + (u1 - u0) * (i as f64) / ((SEED_N - 1) as f64);
        for j in 0..SEED_N {
            let v = v0 + (v1 - v0) * (j as f64) / ((SEED_N - 1) as f64);
            seed_uv.push((u, v));
            seed_pt.push(surf.evaluate(u, v).point);
        }
    }

    let mut pcurve_uv = Vec::with_capacity(n);
    let mut points_3d = Vec::with_capacity(n);
    let mut max_dist = 0.0_f64;
    let mut max_ortho_err = 0.0_f64;
    let mut prev_uv: Option<(f64, f64)> = None;

    for k in 0..n {
        let t = t0 + (t1 - t0) * (k as f64) / ((n - 1) as f64);
        let target = curve.evaluate(t).point;

        // Best coarse grid seed
        let mut best_seed = seed_uv[0];
        let mut best_d2 = f64::INFINITY;
        for (&uv, &sp) in seed_uv.iter().zip(seed_pt.iter()) {
            let d2 = (sp - target).length_squared();
            if d2 < best_d2 {
                best_d2 = d2;
                best_seed = uv;
            }
        }
        // Also try warm-start from previous point and pick whichever converges closer
        let cand_grid = project_point_newton(surf, target, best_seed.0, best_seed.1);
        let (u, v, pt) = if let Some((pu, pv)) = prev_uv {
            let cand_warm = project_point_newton(surf, target, pu, pv);
            if (cand_warm.2 - target).length_squared() <= (cand_grid.2 - target).length_squared() {
                cand_warm
            } else {
                cand_grid
            }
        } else {
            cand_grid
        };
        prev_uv = Some((u, v));

        let dist = (pt - target).length();
        max_dist = max_dist.max(dist);

        // Check orthogonality condition when point is strictly interior and off-surface
        if dist > 1e-9 && u > u0 + 1e-6 && u < u1 - 1e-6 && v > v0 + 1e-6 && v < v1 - 1e-6 {
            let e = surf.evaluate(u, v);
            let r = (pt - target) / dist;
            let ou = r.dot(e.du.normalize()).abs();
            let ov = r.dot(e.dv.normalize()).abs();
            max_ortho_err = max_ortho_err.max(ou).max(ov);
        }

        pcurve_uv.push(DVec2::new(u, v));
        points_3d.push(pt);
    }

    CurveOnSurface {
        pcurve_uv,
        points_3d,
        max_distance: max_dist,
        max_orthogonality_err: max_ortho_err,
    }
}

#[cfg(test)]
mod tests {
    use std::f64::consts::PI;

    use crate::analytic::Sphere;
    use crate::bezier::BezierCurve;

    use super::*;

    #[test]
    fn loft_interpolates_all_section_curves_exactly() {
        let s0 = BezierCurve::new(vec![
            DVec3::new(0.0, 0.0, 0.0),
            DVec3::new(1.5, 0.0, 0.8),
            DVec3::new(3.0, 0.0, 0.0),
        ])
        .unwrap();
        let s1 = BezierCurve::new(vec![
            DVec3::new(0.0, 2.0, 0.3),
            DVec3::new(1.5, 2.0, 1.4),
            DVec3::new(3.0, 2.0, 0.3),
        ])
        .unwrap();
        let s2 = BezierCurve::new(vec![
            DVec3::new(0.0, 4.0, 0.0),
            DVec3::new(1.5, 4.0, 0.5),
            DVec3::new(3.0, 4.0, 0.0),
        ])
        .unwrap();
        let s3 = BezierCurve::new(vec![
            DVec3::new(0.0, 6.0, 0.2),
            DVec3::new(1.5, 6.0, 1.1),
            DVec3::new(3.0, 6.0, 0.2),
        ])
        .unwrap();

        let surf = loft_curves(&[&s0, &s1, &s2, &s3], 9, 3, 3).unwrap();
        // Boundary sections s0 (v=0) and s3 (v=1) must match to machine precision!
        for k in 0..=8 {
            let u = k as f64 / 8.0;
            assert!((surf.evaluate(u, 0.0).point - s0.evaluate(u).point).length() < 1e-10);
            assert!((surf.evaluate(u, 1.0).point - s3.evaluate(u).point).length() < 1e-10);
        }
    }

    #[test]
    fn bishop_rmf_sweep_has_zero_twist_flip_through_inflection_curve() {
        // S-shaped inflection rail where classical Frenet frame flips 180 degrees at t = 0.5!
        let rail = BezierCurve::new(vec![
            DVec3::new(0.0, 0.0, 0.0),
            DVec3::new(2.0, 2.5, 0.4),
            DVec3::new(4.0, -2.5, 0.4),
            DVec3::new(6.0, 0.0, 0.0),
        ])
        .unwrap();
        let frames = compute_bishop_frames(&rail, 25).unwrap();
        // Verify smooth non-flipping RMF: adjacent r_axis dot products must stay > 0.9!
        for w in frames.windows(2) {
            assert!(
                w[0].r_axis.dot(w[1].r_axis) > 0.9,
                "Bishop RMF unexpectedly twisted: dot={}",
                w[0].r_axis.dot(w[1].r_axis)
            );
        }
        let profile = BezierCurve::new(vec![
            DVec3::new(-0.3, 0.0, 0.0),
            DVec3::new(0.0, 0.4, 0.0),
            DVec3::new(0.3, 0.0, 0.0),
        ])
        .unwrap();
        let swept = sweep_one_rail(&rail, &profile, 7, 15).unwrap();
        assert!(swept.evaluate(0.5, 0.5).normal().is_some());
    }

    #[test]
    fn two_rail_sweep_and_coons_gordon_interpolate_boundary_network() {
        let rail_a = BezierCurve::new(vec![
            DVec3::new(0.0, 0.0, 0.0),
            DVec3::new(0.0, 2.5, 0.5),
            DVec3::new(0.0, 5.0, 0.0),
        ])
        .unwrap();
        let rail_b = BezierCurve::new(vec![
            DVec3::new(4.0, 0.0, 0.0),
            DVec3::new(4.5, 2.5, 0.3),
            DVec3::new(4.0, 5.0, 0.0),
        ])
        .unwrap();
        let prof = BezierCurve::new(vec![
            DVec3::new(0.0, 0.0, 0.0),
            DVec3::new(2.0, 0.0, 0.9),
            DVec3::new(4.0, 0.0, 0.0),
        ])
        .unwrap();

        let sw2 = sweep_two_rails(&rail_a, &rail_b, &prof, 9, 9).unwrap();
        // Check u=0 matches rail_a and u=1 matches rail_b at endpoints
        assert!((sw2.evaluate(0.0, 0.0).point - rail_a.evaluate(0.0).point).length() < 1e-10);
        assert!((sw2.evaluate(1.0, 1.0).point - rail_b.evaluate(1.0).point).length() < 1e-10);

        // Coons patch interpolating 4 boundary curves
        let c_v0 = BezierCurve::new(vec![
            DVec3::new(0.0, 0.0, 0.0),
            DVec3::new(2.0, 0.0, 0.4),
            DVec3::new(4.0, 0.0, 0.0),
        ])
        .unwrap();
        let c_v1 = BezierCurve::new(vec![
            DVec3::new(0.0, 5.0, 0.0),
            DVec3::new(2.0, 5.0, 0.6),
            DVec3::new(4.0, 5.0, 0.0),
        ])
        .unwrap();
        let coons = coons_patch(&c_v0, &c_v1, &rail_a, &rail_b, 9, 9).unwrap();
        for k in 0..=8 {
            let s = k as f64 / 8.0;
            assert!((coons.evaluate(s, 0.0).point - c_v0.evaluate(s).point).length() < 1e-10);
            assert!((coons.evaluate(s, 1.0).point - c_v1.evaluate(s).point).length() < 1e-10);
            assert!((coons.evaluate(0.0, s).point - rail_a.evaluate(s).point).length() < 1e-10);
            assert!((coons.evaluate(1.0, s).point - rail_b.evaluate(s).point).length() < 1e-10);
        }

        // 3x3 Gordon network with interior rib curves
        let c_mid = BezierCurve::new(vec![
            rail_a.evaluate(0.5).point,
            DVec3::new(2.1, 2.5, 1.1),
            rail_b.evaluate(0.5).point,
        ])
        .unwrap();
        let p_v0_mid = c_v0.evaluate(0.5).point;
        let p_v1_mid = c_v1.evaluate(0.5).point;
        let p_center = c_mid.evaluate(0.5).point;
        // Quadratic Bezier passing exactly through p_center at v = 0.5: P1 = 2*M - 0.5*(P0 + P2)
        let d_mid = BezierCurve::new(vec![
            p_v0_mid,
            2.0 * p_center - 0.5 * (p_v0_mid + p_v1_mid),
            p_v1_mid,
        ])
        .unwrap();
        let gordon = gordon_surface(
            &[&c_v0, &c_mid, &c_v1],
            &[0.0, 0.5, 1.0],
            &[&rail_a, &d_mid, &rail_b],
            &[0.0, 0.5, 1.0],
            9,
            9,
        )
        .unwrap();
        // Verify interior intersection point matches exactly!
        assert!((gordon.evaluate(0.5, 0.5).point - c_mid.evaluate(0.5).point).length() < 1e-8);
    }

    #[test]
    fn curve_on_surface_projects_orthogonally_onto_sphere() {
        let sph = Sphere::new(DVec3::ZERO, 2.0).unwrap();
        let arc_outside = BezierCurve::new(vec![
            DVec3::new(3.0, 0.0, -0.5),
            DVec3::new(2.5, 2.5, 0.5),
            DVec3::new(0.0, 3.0, 0.8),
        ])
        .unwrap();
        let cos = project_curve_onto_surface(&arc_outside, &sph, 25);
        assert_eq!(cos.points_3d.len(), 25);
        assert!(
            cos.max_orthogonality_err < 1e-8,
            "CoS orthogonality error too high: {}",
            cos.max_orthogonality_err
        );
        for &p in &cos.points_3d {
            assert!((p.length() - 2.0).abs() < 1e-11);
        }
        // Check projection hits exact radial direction on sphere
        let mid_c = arc_outside.evaluate(0.5).point;
        let expected_mid = mid_c.normalize() * 2.0;
        assert!((cos.points_3d[12] - expected_mid).length() < 1e-8);
        let _ = PI;
    }

    #[test]
    fn loft_auto_aligns_reversed_sections_and_extrude_join_positioned_sweep() {
        // 1. Lofting two parallel curves where the second is REVERSED must NOT twist into a bowtie!
        let c0 = BezierCurve::new(vec![
            DVec3::new(0.0, 0.0, 0.0),
            DVec3::new(2.0, 0.0, 0.0),
            DVec3::new(4.0, 0.0, 0.0),
        ])
        .unwrap();
        let c1_rev = BezierCurve::new(vec![
            DVec3::new(4.0, 3.0, 0.0),
            DVec3::new(2.0, 3.0, 0.0),
            DVec3::new(0.0, 3.0, 0.0),
        ])
        .unwrap();
        let lofted = loft_curves(&[&c0, &c1_rev], 9, 2, 1).unwrap();
        // If twisted, u=0, v=0.5 would collapse to (2, 1.5, 0) instead of staying at x=0!
        let p_left_mid = lofted.evaluate(0.0, 0.5).point;
        assert!(
            (p_left_mid - DVec3::new(0.0, 1.5, 0.0)).length() < 1e-8,
            "Loft twisted! got {p_left_mid:?}"
        );

        // 2. Exact rational linear extrusion of quarter-circle produces exact cylinder radius everywhere
        let w = std::f64::consts::FRAC_1_SQRT_2;
        let arc = NurbsCurve::new(
            2,
            vec![0.0, 0.0, 0.0, 1.0, 1.0, 1.0],
            &[
                DVec3::new(2.0, 0.0, 0.0),
                DVec3::new(2.0, 2.0, 0.0),
                DVec3::new(0.0, 2.0, 0.0),
            ],
            &[1.0, w, 1.0],
        )
        .unwrap();
        let sheet = extrude_curve_to_nurbs(&arc, DVec3::Z, 3.0).unwrap();
        for iu in 0..=6 {
            for iv in 0..=4 {
                let p = sheet.evaluate(iu as f64 / 6.0, iv as f64 / 4.0).point;
                let r = (p.x * p.x + p.y * p.y).sqrt();
                assert!((r - 2.0).abs() < 1e-11, "extruded arc radius mismatch: {r}");
                assert!((p.z - 3.0 * (iv as f64 / 4.0)).abs() < 1e-11);
            }
        }

        // 3. Positioned 1-Rail Sweep centers an off-origin user profile cleanly around the rail!
        let rail = BezierCurve::new(vec![
            DVec3::new(0.0, 0.0, 0.0),
            DVec3::new(0.0, 0.0, 4.0),
        ])
        .unwrap();
        let off_origin_prof = BezierCurve::new(vec![
            DVec3::new(10.0, -5.0, 3.0),
            DVec3::new(10.5, -4.5, 3.0),
            DVec3::new(11.0, -5.0, 3.0),
        ])
        .unwrap();
        let swept = sweep_one_rail_positioned(&rail, &off_origin_prof, 7, 7).unwrap();
        let mid = swept.evaluate(0.5, 0.5).point;
        assert!(
            (mid.x.hypot(mid.y)) < 1.0 && (mid.z - 2.0).abs() < 0.5,
            "Positioned sweep flew off rail! mid={mid:?}"
        );

        // 4. join_nurbs_curves auto-reverses touching middle segment and joins 3 segments cleanly
        let s1 = NurbsCurve::new(
            1,
            vec![0.0, 0.0, 1.0, 1.0],
            &[DVec3::new(0.0, 0.0, 0.0), DVec3::new(2.0, 0.0, 0.0)],
            &[1.0, 1.0],
        )
        .unwrap();
        let s2_rev = NurbsCurve::new(
            1,
            vec![0.0, 0.0, 1.0, 1.0],
            &[DVec3::new(2.0, 3.0, 0.0), DVec3::new(2.0, 0.0, 0.0)],
            &[1.0, 1.0],
        )
        .unwrap();
        let s3 = NurbsCurve::new(
            1,
            vec![0.0, 0.0, 1.0, 1.0],
            &[DVec3::new(2.0, 3.0, 0.0), DVec3::new(0.0, 3.0, 0.0)],
            &[1.0, 1.0],
        )
        .unwrap();
        let joined = join_nurbs_curves(&[&s1, &s2_rev, &s3], 1e-4).unwrap();
        assert!((joined.arc_length(16) - 7.0).abs() < 1e-4);
    }
}
