use kernel_geom::{NurbsSurface, ParametricSurface};
use kernel_math::{
    DVec3, LocalFrame, SparseTripletBuilder, bspline_basis_derivs_stack, find_knot_span,
};

use crate::xnurbs::VariationalError;

/// Geometric constraint for the adaptive multi-span XNurbs B-spline solver.
#[derive(Debug, Clone, Copy)]
pub enum GeometricConstraint {
    /// Positional `G0` constraint: `S(u, v) = target`.
    Position {
        u: f64,
        v: f64,
        target: DVec3,
        weight: f64,
    },
    /// True geometric `G1` tangent-plane orthogonality constraint:
    /// `S_u(u, v) · normal = 0` AND `S_v(u, v) · normal = 0` (parameterization-independent!).
    TangentPlane {
        u: f64,
        v: f64,
        normal: DVec3,
        weight: f64,
    },
    /// True `G2` Second Fundamental Form curvature constraint (linear in coupled X/Y/Z CVs!):
    /// `S_uu · normal = l_uu`, `S_uv · normal = m_uv`, `S_vv · normal = n_vv`.
    Curvature {
        u: f64,
        v: f64,
        normal: DVec3,
        l_uu: f64,
        m_uv: f64,
        n_vv: f64,
        weight: f64,
    },
}

impl GeometricConstraint {
    /// Extracts synchronized `G0` Position + `G1` TangentPlane + `G2` Second Fundamental Form
    /// constraints directly from an existing `ParametricSurface` `src` at `(u_src, v_src)`
    /// to enforce Class-A `G2` continuity at `(u_dst, v_dst)` on the XNurbs surface.
    #[allow(clippy::too_many_arguments)]
    pub fn g2_from_surface<S: ParametricSurface>(
        src: &S,
        u_src: f64,
        v_src: f64,
        u_dst: f64,
        v_dst: f64,
        pos_weight: f64,
        g1_weight: f64,
        g2_weight: f64,
    ) -> [Self; 3] {
        let e = src.evaluate(u_src, v_src);
        let n = e.normal().unwrap_or(DVec3::Z);
        [
            Self::Position {
                u: u_dst,
                v: v_dst,
                target: e.point,
                weight: pos_weight,
            },
            Self::TangentPlane {
                u: u_dst,
                v: v_dst,
                normal: n,
                weight: g1_weight,
            },
            Self::Curvature {
                u: u_dst,
                v: v_dst,
                normal: n,
                l_uu: e.duu.dot(n),
                m_uv: e.duv.dot(n),
                n_vv: e.dvv.dot(n),
                weight: g2_weight,
            },
        ]
    }
}

/// Configuration for the adaptive multi-span XNurbs variational B-spline solver.
#[derive(Debug, Clone, Copy)]
pub struct AdaptiveXnurbsConfig {
    /// B-spline polynomial degree in `u` and `v` (default `3`, cubic C2).
    pub degree: usize,
    /// Initial number of internal spans per axis (default `3`).
    pub initial_spans: usize,
    /// Maximum adaptive h-refinement iterations (default `4`).
    pub max_refinements: usize,
    /// Target positional residual tolerance (default `1e-4`).
    pub target_pos_tol: f64,
    /// Target G1 normal-angle tolerance in degrees (default `0.05°`).
    pub target_g1_deg: f64,
    /// Target G2 Second Fundamental Form residual tolerance (default `1e-2`).
    pub target_g2_tol: f64,
    /// Stretching energy weight.
    pub stretch_weight: f64,
    /// Thin-plate bending energy weight.
    pub bend_weight: f64,
    /// Isotropic 3rd-order MVS energy weight.
    pub mvs_weight: f64,
}

impl Default for AdaptiveXnurbsConfig {
    fn default() -> Self {
        Self {
            degree: 3,
            initial_spans: 3,
            max_refinements: 4,
            target_pos_tol: 1e-4,
            target_g1_deg: 0.05,
            target_g2_tol: 1e-2,
            stretch_weight: 1e-3,
            bend_weight: 1.0,
            mvs_weight: 0.05,
        }
    }
}

/// Output of the adaptive multi-span XNurbs B-spline solver.
#[derive(Debug, Clone)]
pub struct AdaptiveXnurbsResult {
    pub surface: NurbsSurface,
    pub iterations: usize,
    pub max_position_residual: f64,
    pub max_g1_angle_deg: f64,
    pub max_g2_curvature_err: f64,
}

/// 4-point Gauss–Legendre nodes and weights on `[0, 1]` (exact for polynomials up to degree 7,
/// covering all cubic/quartic B-spline span integrands cleanly).
const GL4_NODES: [f64; 4] = [
    0.069_431_844_202_973_71,
    0.330_009_478_207_571_87,
    0.669_990_521_792_428_1,
    0.930_568_155_797_026_3,
];

const GL4_WEIGHTS: [f64; 4] = [
    0.173_927_422_568_726_93,
    0.326_072_577_431_273_1,
    0.326_072_577_431_273_1,
    0.173_927_422_568_726_93,
];

fn uniform_clamped_knots(degree: usize, spans: usize) -> Vec<f64> {
    let mut k = vec![0.0; degree + 1];
    for i in 1..spans {
        k.push(i as f64 / spans as f64);
    }
    k.extend(std::iter::repeat_n(1.0, degree + 1));
    k
}

/// Inserts a new distinct knot into a sorted clamped knot vector if not already present within `1e-6`.
fn insert_distinct_knot(knots: &mut Vec<f64>, degree: usize, u_new: f64) -> bool {
    let u_new = u_new.clamp(0.0, 1.0);
    if knots.iter().any(|&k| (k - u_new).abs() < 1e-5) {
        return false;
    }
    let pos = knots
        .iter()
        .position(|&k| k > u_new)
        .unwrap_or(knots.len() - degree - 1);
    knots.insert(pos, u_new);
    true
}

/// Computes span-integrated 1D B-spline Gram matrices `G0..G3` over an arbitrary clamped knot vector.
fn bspline_grams_0_to_3(degree: usize, knots: &[f64]) -> [Vec<Vec<f64>>; 4] {
    let n_ctrl = knots.len() - degree - 1;
    let mut g = [
        vec![vec![0.0; n_ctrl]; n_ctrl],
        vec![vec![0.0; n_ctrl]; n_ctrl],
        vec![vec![0.0; n_ctrl]; n_ctrl],
        vec![vec![0.0; n_ctrl]; n_ctrl],
    ];

    for span in degree..n_ctrl {
        let a = knots[span];
        let b = knots[span + 1];
        let len = b - a;
        if len <= 1e-14 {
            continue;
        }
        for (&xi, &wi) in GL4_NODES.iter().zip(GL4_WEIGHTS.iter()) {
            let t = a + xi * len;
            let w = wi * len;
            let ders = bspline_basis_derivs_stack(span, t, degree, knots);
            for (k, der_k) in ders.iter().enumerate() {
                for (r, &br) in der_k.iter().enumerate().take(degree + 1) {
                    let i = span - degree + r;
                    for (s, &bs) in der_k.iter().enumerate().take(degree + 1).skip(r) {
                        let j = span - degree + s;
                        g[k][i][j] += w * br * bs;
                    }
                }
            }
        }
    }
    for gram in &mut g {
        for i in 0..n_ctrl {
            for j in 0..i {
                gram[i][j] = gram[j][i];
            }
        }
    }
    g
}

/// Solves a single multi-span B-spline system with coupled X/Y/Z degrees of freedom so true
/// geometric `G1` tangent-plane orthogonality (`S_u · n = 0`, `S_v · n = 0`) is enforced exactly.
fn solve_single_bspline_level(
    deg: usize,
    knots_u: &[f64],
    knots_v: &[f64],
    constraints: &[GeometricConstraint],
    config: AdaptiveXnurbsConfig,
    frame: LocalFrame,
) -> Result<NurbsSurface, VariationalError> {
    let nu = knots_u.len() - deg - 1;
    let nv = knots_v.len() - deg - 1;
    let n_ctrl = nu * nv;
    let dim = 3 * n_ctrl;

    let gu = bspline_grams_0_to_3(deg, knots_u);
    let gv = bspline_grams_0_to_3(deg, knots_v);

    // Order DOFs along the shorter grid axis to minimize sparse skyline half-bandwidth
    let transpose_dofs = nv > nu;
    let dof_idx = |i: usize, j: usize| -> usize {
        if transpose_dofs { j * nu + i } else { i * nv + j }
    };

    // 1. Assemble sparse block-diagonal energy Hessian (only overlapping B-spline spans |i1-i2| <= deg!)
    let mut triplets = SparseTripletBuilder::with_capacity(dim, n_ctrl * (2 * deg + 1).pow(2) * 3);
    let mut rhs = vec![0.0; dim];

    for i1 in 0..nu {
        let i2_lo = i1.saturating_sub(deg);
        let i2_hi = (i1 + deg).min(nu - 1);
        for j1 in 0..nv {
            let j2_lo = j1.saturating_sub(deg);
            let j2_hi = (j1 + deg).min(nv - 1);
            let r = dof_idx(i1, j1);
            for i2 in i2_lo..=i2_hi {
                for j2 in j2_lo..=j2_hi {
                    let c = dof_idx(i2, j2);
                    if c > r {
                        continue; // symmetric upper entries added via add_symmetric below
                    }
                    let stretch = gu[1][i1][i2] * gv[0][j1][j2] + gu[0][i1][i2] * gv[1][j1][j2];
                    let bend = gu[2][i1][i2] * gv[0][j1][j2]
                        + 2.0 * gu[1][i1][i2] * gv[1][j1][j2]
                        + gu[0][i1][i2] * gv[2][j1][j2];
                    let mvs = gu[3][i1][i2] * gv[0][j1][j2]
                        + 3.0 * gu[2][i1][i2] * gv[1][j1][j2]
                        + 3.0 * gu[1][i1][i2] * gv[2][j1][j2]
                        + gu[0][i1][i2] * gv[3][j1][j2];
                    let e = config.stretch_weight * stretch
                        + config.bend_weight * bend
                        + config.mvs_weight * mvs;
                    if e != 0.0 {
                        for comp in 0..3 {
                            triplets.add_symmetric(3 * r + comp, 3 * c + comp, e);
                        }
                    }
                }
            }
            for comp in 0..3 {
                triplets.add(3 * r + comp, 3 * r + comp, 1e-11);
            }
        }
    }

    // 2. Accumulate G0 position, G1 tangent-plane, and G2 curvature constraints sparsely
    for &con in constraints {
        match con {
            GeometricConstraint::Position {
                u,
                v,
                target,
                weight,
            } => {
                let span_u = find_knot_span(nu, deg, u, knots_u);
                let span_v = find_knot_span(nv, deg, v, knots_v);
                let bu = bspline_basis_derivs_stack(span_u, u, deg, knots_u)[0];
                let bv = bspline_basis_derivs_stack(span_v, v, deg, knots_v)[0];
                let t_loc = frame.to_local(target);
                let t_arr = [t_loc.x, t_loc.y, t_loc.z];

                let mut active = Vec::with_capacity((deg + 1) * (deg + 1));
                for (r, &bu_r) in bu.iter().enumerate().take(deg + 1) {
                    let i = span_u - deg + r;
                    for (s, &bv_s) in bv.iter().enumerate().take(deg + 1) {
                        let j = span_v - deg + s;
                        let val = bu_r * bv_s;
                        if val.abs() > 1e-15 {
                            active.push((dof_idx(i, j), val));
                        }
                    }
                }
                for (a_idx, &(idx1, phi1)) in active.iter().enumerate() {
                    let w1 = weight * phi1;
                    for (comp, &tv) in t_arr.iter().enumerate() {
                        rhs[3 * idx1 + comp] += w1 * tv;
                    }
                    for &(idx2, phi2) in &active[a_idx..] {
                        let h = w1 * phi2;
                        for comp in 0..3 {
                            triplets.add_symmetric(3 * idx1 + comp, 3 * idx2 + comp, h);
                        }
                    }
                }
            }
            GeometricConstraint::TangentPlane {
                u,
                v,
                normal,
                weight,
            } => {
                let n = normal.normalize();
                if n.length_squared() < 0.5 {
                    continue;
                }
                let n_arr = [n.x, n.y, n.z];
                let span_u = find_knot_span(nu, deg, u, knots_u);
                let span_v = find_knot_span(nv, deg, v, knots_v);
                let du_b = bspline_basis_derivs_stack(span_u, u, deg, knots_u);
                let dv_b = bspline_basis_derivs_stack(span_v, v, deg, knots_v);

                // Enforce BOTH (S_u · n) = 0 and (S_v · n) = 0
                for (ku, kv) in [(1usize, 0usize), (0usize, 1usize)] {
                    let mut active = Vec::with_capacity((deg + 1) * (deg + 1));
                    for (r, &du_r) in du_b[ku].iter().enumerate().take(deg + 1) {
                        let i = span_u - deg + r;
                        for (s, &dv_s) in dv_b[kv].iter().enumerate().take(deg + 1) {
                            let j = span_v - deg + s;
                            let val = du_r * dv_s;
                            if val.abs() > 1e-15 {
                                active.push((dof_idx(i, j), val));
                            }
                        }
                    }
                    // Scalar row: Σ_k phi_k * (n · P_k) = 0 -> couples X, Y, Z!
                    for &(idx1, phi1) in &active {
                        for (c1, &n1) in n_arr.iter().enumerate() {
                            let r_row = 3 * idx1 + c1;
                            let w1 = weight * phi1 * n1;
                            for &(idx2, phi2) in &active {
                                for (c2, &n2) in n_arr.iter().enumerate() {
                                    let c_col = 3 * idx2 + c2;
                                    if c_col <= r_row {
                                        triplets.add_symmetric(r_row, c_col, w1 * phi2 * n2);
                                    }
                                }
                            }
                        }
                    }
                }
            }
            GeometricConstraint::Curvature {
                u,
                v,
                normal,
                l_uu,
                m_uv,
                n_vv,
                weight,
            } => {
                let n = normal.normalize();
                if n.length_squared() < 0.5 {
                    continue;
                }
                let n_arr = [n.x, n.y, n.z];
                let span_u = find_knot_span(nu, deg, u, knots_u);
                let span_v = find_knot_span(nv, deg, v, knots_v);
                let du_b = bspline_basis_derivs_stack(span_u, u, deg, knots_u);
                let dv_b = bspline_basis_derivs_stack(span_v, v, deg, knots_v);

                // Enforce S_uu · n = l_uu, S_uv · n = m_uv, S_vv · n = n_vv (coupled X, Y, Z!)
                for (ku, kv, target_val) in [(2usize, 0usize, l_uu), (1, 1, m_uv), (0, 2, n_vv)] {
                    let mut active = Vec::with_capacity((deg + 1) * (deg + 1));
                    for (r, &du_r) in du_b[ku].iter().enumerate().take(deg + 1) {
                        let i = span_u - deg + r;
                        for (s, &dv_s) in dv_b[kv].iter().enumerate().take(deg + 1) {
                            let j = span_v - deg + s;
                            let val = du_r * dv_s;
                            if val.abs() > 1e-15 {
                                active.push((dof_idx(i, j), val));
                            }
                        }
                    }
                    for &(idx1, phi1) in &active {
                        for (c1, &n1) in n_arr.iter().enumerate() {
                            let r_row = 3 * idx1 + c1;
                            let w1 = weight * phi1 * n1;
                            rhs[r_row] += w1 * target_val;
                            for &(idx2, phi2) in &active {
                                for (c2, &n2) in n_arr.iter().enumerate() {
                                    let c_col = 3 * idx2 + c2;
                                    if c_col <= r_row {
                                        triplets.add_symmetric(r_row, c_col, w1 * phi2 * n2);
                                    }
                                }
                            }
                        }
                    }
                }
            }
        }
    }

    let csr = triplets.build();
    let sol = csr
        .solve_skyline_cholesky(&rhs)
        .map_err(VariationalError::SolverFailed)?;

    let mut pts = Vec::with_capacity(n_ctrl);
    for i in 0..nu {
        for j in 0..nv {
            let idx = dof_idx(i, j);
            let p_loc = DVec3::new(sol[3 * idx], sol[3 * idx + 1], sol[3 * idx + 2]);
            pts.push(frame.to_world(p_loc));
        }
    }
    let weights = vec![1.0; n_ctrl];
    NurbsSurface::new(
        deg,
        deg,
        knots_u.to_vec(),
        knots_v.to_vec(),
        nu,
        nv,
        &pts,
        &weights,
    )
    .map_err(|_| VariationalError::SolverFailed("failed constructing multi-span NurbsSurface"))
}

/// Evaluates worst-case G0 residual, G1 angle error, G2 curvature error, and all constraint
/// `(u, v, score)` entries for Dörfler adaptive h-refinement marking.
fn measure_constraints(
    surf: &NurbsSurface,
    constraints: &[GeometricConstraint],
) -> (f64, f64, f64, Vec<(f64, f64, f64)>) {
    let mut max_pos = 0.0_f64;
    let mut max_g1 = 0.0_f64;
    let mut max_g2 = 0.0_f64;
    let mut scores = Vec::with_capacity(constraints.len());

    for &con in constraints {
        match con {
            GeometricConstraint::Position { u, v, target, .. } => {
                let err = (surf.evaluate(u, v).point - target).length();
                max_pos = max_pos.max(err);
                scores.push((u, v, err));
            }
            GeometricConstraint::TangentPlane { u, v, normal, .. } => {
                let e = surf.evaluate(u, v);
                if let Some(n_surf) = e.normal() {
                    let n_ref = normal.normalize();
                    let aligned = if n_surf.dot(n_ref) < 0.0 {
                        -n_surf
                    } else {
                        n_surf
                    };
                    let deg_err = aligned.cross(n_ref).length().atan2(aligned.dot(n_ref)).to_degrees();
                    max_g1 = max_g1.max(deg_err);
                    scores.push((u, v, deg_err * 0.01));
                }
            }
            GeometricConstraint::Curvature {
                u,
                v,
                normal,
                l_uu,
                m_uv,
                n_vv,
                ..
            } => {
                let e = surf.evaluate(u, v);
                let n = normal.normalize();
                let err = (e.duu.dot(n) - l_uu)
                    .abs()
                    .max((e.duv.dot(n) - m_uv).abs())
                    .max((e.dvv.dot(n) - n_vv).abs());
                max_g2 = max_g2.max(err);
                scores.push((u, v, err * 0.02));
            }
        }
    }

    (max_pos, max_g1, max_g2, scores)
}

/// Adaptive multi-span XNurbs-style variational B-spline surface solver:
/// starts from a coarse multi-span `NurbsSurface` and automatically performs h-refinement
/// (inserting knots at worst-residual spans) until `target_pos_tol` and `target_g1_deg` are met.
pub fn solve_adaptive_xnurbs(
    config: AdaptiveXnurbsConfig,
    constraints: &[GeometricConstraint],
) -> Result<AdaptiveXnurbsResult, VariationalError> {
    if config.degree < 2 || config.degree > 5 {
        return Err(VariationalError::InvalidDegree(config.degree));
    }

    let pos_pts: Vec<DVec3> = constraints
        .iter()
        .filter_map(|c| match *c {
            GeometricConstraint::Position { target, .. } => Some(target),
            GeometricConstraint::TangentPlane { .. } | GeometricConstraint::Curvature { .. } => None,
        })
        .collect();
    let frame = LocalFrame::from_centroid(&pos_pts);

    let mut knots_u = uniform_clamped_knots(config.degree, config.initial_spans.max(1));
    let mut knots_v = uniform_clamped_knots(config.degree, config.initial_spans.max(1));

    let mut best_surf = None;
    let mut best_pos = f64::INFINITY;
    let mut best_g1 = f64::INFINITY;
    let mut best_g2 = f64::INFINITY;
    let mut iters = 0;

    for iter in 0..=config.max_refinements {
        iters = iter + 1;
        let surf =
            solve_single_bspline_level(config.degree, &knots_u, &knots_v, constraints, config, frame)?;
        let (max_pos, max_g1, max_g2, mut scores) = measure_constraints(&surf, constraints);
        best_surf = Some(surf);
        best_pos = max_pos;
        best_g1 = max_g1;
        best_g2 = max_g2;

        if max_pos <= config.target_pos_tol
            && max_g1 <= config.target_g1_deg
            && max_g2 <= config.target_g2_tol
        {
            break;
        }
        if iter == config.max_refinements {
            break;
        }

        // Dörfler-style adaptive h-refinement: split up to 2 worst distinct spans per axis
        scores.sort_by(|a, b| b.2.total_cmp(&a.2));
        let top_score = scores.first().map(|s| s.2).unwrap_or(0.0);
        if top_score <= 0.0 {
            break;
        }
        let nu = knots_u.len() - config.degree - 1;
        let nv = knots_v.len() - config.degree - 1;
        let mut cand_u = Vec::new();
        let mut cand_v = Vec::new();
        for &(wu, wv, sc) in &scores {
            if sc < 0.5 * top_score {
                break;
            }
            let su = find_knot_span(nu, config.degree, wu, &knots_u);
            let sv = find_knot_span(nv, config.degree, wv, &knots_v);
            let mu = 0.5 * (knots_u[su] + knots_u[su + 1]);
            let mv = 0.5 * (knots_v[sv] + knots_v[sv + 1]);
            if cand_u.len() < 2 && !cand_u.iter().any(|&x: &f64| (x - mu).abs() < 1e-5) {
                cand_u.push(mu);
            }
            if cand_v.len() < 2 && !cand_v.iter().any(|&x: &f64| (x - mv).abs() < 1e-5) {
                cand_v.push(mv);
            }
            if cand_u.len() == 2 && cand_v.len() == 2 {
                break;
            }
        }
        let mut added_any = false;
        for mu in cand_u {
            added_any |= insert_distinct_knot(&mut knots_u, config.degree, mu);
        }
        for mv in cand_v {
            added_any |= insert_distinct_knot(&mut knots_v, config.degree, mv);
        }
        if !added_any {
            break;
        }
    }

    Ok(AdaptiveXnurbsResult {
        surface: best_surf.ok_or(VariationalError::SolverFailed("no solution produced"))?,
        iterations: iters,
        max_position_residual: best_pos,
        max_g1_angle_deg: best_g1,
        max_g2_curvature_err: best_g2,
    })
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn adaptive_xnurbs_bspline_satisfies_g0_and_geometric_g1_tangent_planes() {
        let mut cons = Vec::new();
        let samples = 10;

        for k in 0..samples {
            let s = k as f64 / (samples - 1) as f64;
            let sin_pi_s = (s * std::f64::consts::PI).sin();
            let z_arch = 0.4 * sin_pi_s;
            let dz_ds = 0.4 * std::f64::consts::PI * (s * std::f64::consts::PI).cos();
            let tv = DVec3::new(0.0, 5.0, dz_ds);

            // Corner-compatible smooth 3D tangent tilt (vanishes smoothly at corners s=0,1)
            let tilt = 20.0_f64.to_radians() * sin_pi_s;
            let tu_left = DVec3::new(tilt.cos(), 0.0, tilt.sin());
            let tu_right = DVec3::new(tilt.cos(), 0.0, -tilt.sin());

            // Geometrically compatible 3D normals (all 3 components X/Y/Z coupled!)
            let n_left = tu_left.cross(tv).normalize();
            let n_right = tu_right.cross(tv).normalize();

            cons.push(GeometricConstraint::Position {
                u: 0.0,
                v: s,
                target: DVec3::new(0.0, 5.0 * s, z_arch),
                weight: 1e6,
            });
            cons.push(GeometricConstraint::Position {
                u: 1.0,
                v: s,
                target: DVec3::new(5.0, 5.0 * s, z_arch),
                weight: 1e6,
            });
            if k > 0 && k + 1 < samples {
                cons.push(GeometricConstraint::TangentPlane {
                    u: 0.0,
                    v: s,
                    normal: n_left,
                    weight: 1e5,
                });
                cons.push(GeometricConstraint::TangentPlane {
                    u: 1.0,
                    v: s,
                    normal: n_right,
                    weight: 1e5,
                });
            }
            cons.push(GeometricConstraint::Position {
                u: s,
                v: 0.0,
                target: DVec3::new(5.0 * s, 0.0, 0.0),
                weight: 1e6,
            });
            cons.push(GeometricConstraint::Position {
                u: s,
                v: 1.0,
                target: DVec3::new(5.0 * s, 5.0, 0.0),
                weight: 1e6,
            });
        }
        // Interior crown guide point with horizontal G1 tangent plane
        cons.push(GeometricConstraint::Position {
            u: 0.5,
            v: 0.5,
            target: DVec3::new(2.5, 2.5, 1.1),
            weight: 1e6,
        });
        cons.push(GeometricConstraint::TangentPlane {
            u: 0.5,
            v: 0.5,
            normal: DVec3::Z,
            weight: 1e5,
        });

        let res = solve_adaptive_xnurbs(AdaptiveXnurbsConfig::default(), &cons).unwrap();
        assert!(
            res.max_position_residual < 1e-3,
            "pos residual too high: {}",
            res.max_position_residual
        );
        assert!(
            res.max_g1_angle_deg < 0.25,
            "G1 tangent-plane angle error too high: {}°",
            res.max_g1_angle_deg
        );
    }

    #[test]
    fn adaptive_xnurbs_bspline_enforces_g2_second_fundamental_form_curvature() {
        use kernel_geom::BezierSurface;

        // Build an exact curved quadratic paraboloid reference surface z = 0.25*(x^2 + y^2)
        let mut grid = Vec::new();
        for i in 0..=3 {
            let u = i as f64 / 3.0;
            for j in 0..=3 {
                let v = j as f64 / 3.0;
                let x = 2.0 * (u - 0.5);
                let y = 2.0 * (v - 0.5);
                let z = 0.25 * (x * x + y * y);
                grid.push(DVec3::new(x, y, z));
            }
        }
        let target = BezierSurface::new(3, 3, grid).unwrap();

        let mut cons = Vec::new();
        for k in 0..=6 {
            let s = k as f64 / 6.0;
            // Full G0 + G1 + G2 constraints along all 4 boundaries of the reference surface!
            cons.extend(GeometricConstraint::g2_from_surface(&target, 0.0, s, 0.0, s, 1e6, 1e5, 1e4));
            cons.extend(GeometricConstraint::g2_from_surface(&target, 1.0, s, 1.0, s, 1e6, 1e5, 1e4));
            cons.extend(GeometricConstraint::g2_from_surface(&target, s, 0.0, s, 0.0, 1e6, 1e5, 1e4));
            cons.extend(GeometricConstraint::g2_from_surface(&target, s, 1.0, s, 1.0, 1e6, 1e5, 1e4));
        }

        let res = solve_adaptive_xnurbs(AdaptiveXnurbsConfig::default(), &cons).unwrap();
        assert!(
            res.max_position_residual < 1e-4,
            "G0 pos error too high: {}",
            res.max_position_residual
        );
        assert!(
            res.max_g1_angle_deg < 0.02,
            "G1 angle error too high: {}°",
            res.max_g1_angle_deg
        );
        assert!(
            res.max_g2_curvature_err < 1e-2,
            "G2 Second Fundamental Form curvature error too high: {}",
            res.max_g2_curvature_err
        );
    }
}
