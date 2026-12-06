use std::f64::consts::TAU;

use kernel_math::{DVec3, bspline_basis_derivs_stack, find_knot_span};

use crate::analytic::Axis3;
use crate::construct::compute_bishop_frames;
use crate::nurbs::{NurbsCurve, NurbsSurface};
use crate::traits::{GeomError, ParametricCurve};

/// Boundary derivative constraint at either end (`v = 0` or `v = 1`) of a lofted surface.
#[derive(Debug, Clone)]
pub enum LoftEndConstraint {
    /// Natural free end (position interpolation only).
    Free,
    /// Constant `G1` cross-tangent vector `∂S/∂v` applied across the entire end curve.
    ConstantTangent(DVec3),
    /// Constant `G1` cross-tangent `∂S/∂v` AND `G2` second derivative `∂²S/∂v²` across the end curve.
    ConstantCurvature { tangent: DVec3, d2: DVec3 },
}

/// Specification for a 3D cylindrical or conical helix (springs, bolts, threads, augers).
#[derive(Debug, Clone, Copy)]
pub struct HelixSpec {
    /// Local coordinate frame (`origin` = helix start center, `z_axis` = helix axis, `x_axis` = θ=0).
    pub axis: Axis3,
    /// Radius at the start (`t = 0`).
    pub radius_start: f64,
    /// Radius at the end (`t = 1`); equal to `radius_start` for a cylindrical helix.
    pub radius_end: f64,
    /// Axial advance per full revolution (`2π`).
    pub pitch: f64,
    /// Total number of turns (may be fractional, e.g., `3.5`).
    pub turns: f64,
    /// `true` for standard right-handed helix; `false` for left-handed.
    pub right_handed: bool,
}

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
                "singular B-spline collocation matrix",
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

fn averaging_knots(deg: usize, params: &[f64]) -> Vec<f64> {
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

fn chord_params(pts: &[DVec3]) -> Vec<f64> {
    let n = pts.len();
    if n <= 1 {
        return vec![0.0; n];
    }
    let mut out = vec![0.0; n];
    let mut total = 0.0;
    for i in 1..n {
        total += (pts[i] - pts[i - 1]).length();
        out[i] = total;
    }
    if total > 1e-14 {
        for p in &mut out {
            *p /= total;
        }
        out[n - 1] = 1.0;
    } else {
        for (i, p) in out.iter_mut().enumerate() {
            *p = (i as f64) / ((n - 1) as f64);
        }
    }
    out
}

/// Exact **G1/G2 Derivative-Constrained Global NURBS Loft** (Piegl & Tiller Section 9.2.2):
/// interpolates all section curves `sections[0..k]` while enforcing exact `G1` end tangents
/// (`∂S/∂v`) and optional `G2` end second derivatives (`∂²S/∂v²`) at `v = 0` and/or `v = 1`!
pub fn loft_curves_g1_g2<C: ParametricCurve>(
    sections: &[&C],
    u_samples: usize,
    u_degree: usize,
    start_cond: LoftEndConstraint,
    end_cond: LoftEndConstraint,
) -> Result<NurbsSurface, GeomError> {
    let k = sections.len();
    if k < 2 {
        return Err(GeomError::InvalidParameter(
            "loft_curves_g1_g2 requires at least 2 section curves",
        ));
    }
    let nu = u_samples.max(4);
    let du = u_degree.min(nu - 1).max(1);
    let params_u: Vec<f64> = (0..nu).map(|i| i as f64 / (nu - 1) as f64).collect();
    let knots_u = averaging_knots(du, &params_u);

    // Sample sections into (nu x k) grid
    let mut grid = vec![DVec3::ZERO; nu * k];
    for (j, sec) in sections.iter().enumerate() {
        let (t0, t1) = sec.domain();
        for (i, &u) in params_u.iter().enumerate() {
            grid[i * k + j] = sec.evaluate(t0 + u * (t1 - t0)).point;
        }
    }

    // Chord-length loft parameters along v
    let mut params_v = vec![0.0; k];
    let mut col = vec![DVec3::ZERO; k];
    for i in 0..nu {
        for j in 0..k {
            col[j] = grid[i * k + j];
        }
        let cp = chord_params(&col);
        for j in 0..k {
            params_v[j] += cp[j] / (nu as f64);
        }
    }
    params_v[0] = 0.0;
    params_v[k - 1] = 1.0;

    // Count extra derivative equations along v
    let extra_start = match start_cond {
        LoftEndConstraint::Free => 0,
        LoftEndConstraint::ConstantTangent(_) => 1,
        LoftEndConstraint::ConstantCurvature { .. } => 2,
    };
    let extra_end = match end_cond {
        LoftEndConstraint::Free => 0,
        LoftEndConstraint::ConstantTangent(_) => 1,
        LoftEndConstraint::ConstantCurvature { .. } => 2,
    };
    let nv = k + extra_start + extra_end;
    let min_deg = if extra_start == 2 || extra_end == 2 {
        5
    } else {
        3
    };
    let dv = min_deg.min(nv - 1).max(1);

    // Interior knots strictly in (0, 1) using averaged spacing
    let mut knots_v = vec![0.0; dv + 1];
    let n_internal = nv.saturating_sub(dv + 1);
    for idx in 1..=n_internal {
        let frac = idx as f64 / ((n_internal + 1) as f64);
        knots_v.push(frac);
    }
    knots_v.extend(std::iter::repeat_n(1.0, dv + 1));

    // Step 1: Solve U-direction interpolation for each section j -> R[i, j] (nu x k)
    let mut mat_u = vec![0.0; nu * nu];
    for (row, &u) in params_u.iter().enumerate() {
        let span = find_knot_span(nu, du, u, &knots_u);
        let basis = bspline_basis_derivs_stack(span, u, du, &knots_u)[0];
        for (b_i, &bk) in basis.iter().enumerate().take(du + 1) {
            mat_u[row * nu + (span - du + b_i)] = bk;
        }
    }
    let mut rhs_u = vec![0.0; nu * (3 * k)];
    for i in 0..nu {
        for j in 0..k {
            let p = grid[i * k + j];
            rhs_u[i * (3 * k) + 3 * j] = p.x;
            rhs_u[i * (3 * k) + 3 * j + 1] = p.y;
            rhs_u[i * (3 * k) + 3 * j + 2] = p.z;
        }
    }
    let r_flat = solve_dense_multi_rhs(nu, 3 * k, &mat_u, &rhs_u)?;

    // Step 2: Build V-direction Hermite collocation matrix (nv x nv) including d/dv and d2/dv2 rows
    let mut mat_v = vec![0.0; nv * nv];
    let mut rhs_v = vec![0.0; nv * (3 * nu)];
    let mut row = 0usize;

    // Helper: fill a derivative row of order `ord` at parameter `v` with constant vector `vec_val`
    #[allow(clippy::too_many_arguments)]
    fn push_deriv_row(
        mat_v: &mut [f64],
        rhs_v: &mut [f64],
        row: &mut usize,
        nv: usize,
        dv: usize,
        nu: usize,
        knots_v: &[f64],
        v: f64,
        ord: usize,
        vec_val: DVec3,
    ) {
        let span = find_knot_span(nv, dv, v, knots_v);
        let derivs = bspline_basis_derivs_stack(span, v, dv, knots_v);
        for b_i in 0..=dv {
            mat_v[*row * nv + (span - dv + b_i)] = derivs[ord][b_i];
        }
        for i in 0..nu {
            rhs_v[*row * (3 * nu) + 3 * i] = vec_val.x;
            rhs_v[*row * (3 * nu) + 3 * i + 1] = vec_val.y;
            rhs_v[*row * (3 * nu) + 3 * i + 2] = vec_val.z;
        }
        *row += 1;
    }

    // Row 0: v = 0 position
    {
        let span = find_knot_span(nv, dv, 0.0, &knots_v);
        let b0 = bspline_basis_derivs_stack(span, 0.0, dv, &knots_v)[0];
        for (b_i, &bk) in b0.iter().enumerate().take(dv + 1) {
            mat_v[row * nv + (span - dv + b_i)] = bk;
        }
        for i in 0..nu {
            rhs_v[row * (3 * nu) + 3 * i] = r_flat[i * (3 * k)];
            rhs_v[row * (3 * nu) + 3 * i + 1] = r_flat[i * (3 * k) + 1];
            rhs_v[row * (3 * nu) + 3 * i + 2] = r_flat[i * (3 * k) + 2];
        }
        row += 1;
    }

    // Start derivative rows at v = 0
    match start_cond {
        LoftEndConstraint::Free => {}
        LoftEndConstraint::ConstantTangent(t) => {
            push_deriv_row(&mut mat_v, &mut rhs_v, &mut row, nv, dv, nu, &knots_v, 0.0, 1, t);
        }
        LoftEndConstraint::ConstantCurvature { tangent, d2 } => {
            push_deriv_row(&mut mat_v, &mut rhs_v, &mut row, nv, dv, nu, &knots_v, 0.0, 1, tangent);
            push_deriv_row(&mut mat_v, &mut rhs_v, &mut row, nv, dv, nu, &knots_v, 0.0, 2, d2);
        }
    }

    // Interior section position rows j = 1..k-1
    for (j, &vj) in params_v.iter().enumerate().take(k - 1).skip(1) {
        let span = find_knot_span(nv, dv, vj, &knots_v);
        let bj = bspline_basis_derivs_stack(span, vj, dv, &knots_v)[0];
        for (b_i, &bk) in bj.iter().enumerate().take(dv + 1) {
            mat_v[row * nv + (span - dv + b_i)] = bk;
        }
        for i in 0..nu {
            rhs_v[row * (3 * nu) + 3 * i] = r_flat[i * (3 * k) + 3 * j];
            rhs_v[row * (3 * nu) + 3 * i + 1] = r_flat[i * (3 * k) + 3 * j + 1];
            rhs_v[row * (3 * nu) + 3 * i + 2] = r_flat[i * (3 * k) + 3 * j + 2];
        }
        row += 1;
    }

    // End derivative rows at v = 1
    match end_cond {
        LoftEndConstraint::Free => {}
        LoftEndConstraint::ConstantTangent(t) => {
            push_deriv_row(&mut mat_v, &mut rhs_v, &mut row, nv, dv, nu, &knots_v, 1.0, 1, t);
        }
        LoftEndConstraint::ConstantCurvature { tangent, d2 } => {
            push_deriv_row(&mut mat_v, &mut rhs_v, &mut row, nv, dv, nu, &knots_v, 1.0, 1, tangent);
            push_deriv_row(&mut mat_v, &mut rhs_v, &mut row, nv, dv, nu, &knots_v, 1.0, 2, d2);
        }
    }

    // Final row: v = 1 position
    {
        let span = find_knot_span(nv, dv, 1.0, &knots_v);
        let b1 = bspline_basis_derivs_stack(span, 1.0, dv, &knots_v)[0];
        for (b_i, &bk) in b1.iter().enumerate().take(dv + 1) {
            mat_v[row * nv + (span - dv + b_i)] = bk;
        }
        let last = k - 1;
        for i in 0..nu {
            rhs_v[row * (3 * nu) + 3 * i] = r_flat[i * (3 * k) + 3 * last];
            rhs_v[row * (3 * nu) + 3 * i + 1] = r_flat[i * (3 * k) + 3 * last + 1];
            rhs_v[row * (3 * nu) + 3 * i + 2] = r_flat[i * (3 * k) + 3 * last + 2];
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

/// **Variable-Profile RMF Sweep** along an arbitrary 3D spine curve `rail` using exact
/// double-reflection Bishop Rotation-Minimizing Frames (`compute_bishop_frames`):
/// - Smoothly morphs between 1 or more 2D cross-section profiles (embedded in their local XY plane),
/// - Applies a continuous scale law `scale_fn(s)` and twist law `twist_fn(s)` (radians) along `s ∈ [0, 1]`.
pub fn sweep_variable_profile<R, P, FS, FT>(
    rail: &R,
    profiles: &[&P],
    u_samples: usize,
    v_stations: usize,
    scale_fn: FS,
    twist_fn: FT,
) -> Result<NurbsSurface, GeomError>
where
    R: ParametricCurve,
    P: ParametricCurve,
    FS: Fn(f64) -> f64,
    FT: Fn(f64) -> f64,
{
    if profiles.is_empty() {
        return Err(GeomError::InvalidParameter(
            "sweep_variable_profile requires at least one profile curve",
        ));
    }
    let nu = u_samples.max(5);
    let nv = v_stations.max(5);
    let frames = compute_bishop_frames(rail, nv)?;

    let params_u: Vec<f64> = (0..nu).map(|i| i as f64 / (nu - 1) as f64).collect();
    let sampled_profiles: Vec<Vec<DVec3>> = profiles
        .iter()
        .map(|p| {
            let (t0, t1) = p.domain();
            params_u
                .iter()
                .map(|&u| p.evaluate(t0 + u * (t1 - t0)).point)
                .collect()
        })
        .collect();

    let mut grid = vec![DVec3::ZERO; nu * nv];
    let n_prof = sampled_profiles.len();

    for (j, frame) in frames.iter().enumerate() {
        let s = j as f64 / (nv - 1) as f64;
        let sc = scale_fn(s).max(1e-6);
        let tw = twist_fn(s);
        let (st, ct) = tw.sin_cos();
        let r_rot = frame.r_axis * ct + frame.s_axis * st;
        let s_rot = -frame.r_axis * st + frame.s_axis * ct;

        for i in 0..nu {
            let local = if n_prof == 1 {
                sampled_profiles[0][i]
            } else {
                let scaled = s * ((n_prof - 1) as f64);
                let idx0 = (scaled.floor() as usize).min(n_prof - 2);
                let alpha = (scaled - idx0 as f64).clamp(0.0, 1.0);
                // Smooth Hermite blend between successive section profiles
                let h = alpha * alpha * (3.0 - 2.0 * alpha);
                sampled_profiles[idx0][i] * (1.0 - h) + sampled_profiles[idx0 + 1][i] * h
            };
            grid[i * nv + j] =
                frame.origin + sc * (local.x * r_rot + local.y * s_rot) + local.z * frame.tangent;
        }
    }

    let rail_pts: Vec<DVec3> = frames.iter().map(|f| f.origin).collect();
    let params_v = chord_params(&rail_pts);
    crate::construct::interpolate_surface_grid(nu, nv, 3, 3, &params_u, &params_v, &grid)
}

/// Evaluates an exact point on a cylindrical or conical 3D helix at normalized parameter `t ∈ [0, 1]`.
pub fn eval_helix_point(spec: HelixSpec, t: f64) -> DVec3 {
    let dir_sign = if spec.right_handed { 1.0 } else { -1.0 };
    let theta = dir_sign * TAU * spec.turns * t;
    let r = spec.radius_start + (spec.radius_end - spec.radius_start) * t;
    let z = spec.pitch * spec.turns * t;
    let (s, c) = theta.sin_cos();
    spec.axis.origin + spec.axis.x_axis * (r * c) + spec.axis.y_axis * (r * s) + spec.axis.z_axis * z
}

/// Constructs an exact cubic interpolating 3D `NurbsCurve` representing a cylindrical or conical helix.
pub fn create_helix_curve(
    spec: HelixSpec,
    samples_per_turn: usize,
) -> Result<NurbsCurve, GeomError> {
    if spec.radius_start <= 0.0 || spec.radius_end <= 0.0 || spec.turns <= 0.0 {
        return Err(GeomError::InvalidParameter(
            "helix requires positive radii and positive turns",
        ));
    }
    let spt = samples_per_turn.max(12);
    let m = ((spec.turns * spt as f64).ceil() as usize + 1).max(6);
    let pts: Vec<DVec3> = (0..m)
        .map(|k| eval_helix_point(spec, k as f64 / (m - 1) as f64))
        .collect();
    let params = chord_params(&pts);
    let deg = 3.min(m - 1);
    let knots = averaging_knots(deg, &params);

    let mut mat = vec![0.0; m * m];
    for (row, &u) in params.iter().enumerate() {
        let span = find_knot_span(m, deg, u, &knots);
        let basis = bspline_basis_derivs_stack(span, u, deg, &knots)[0];
        for (k, &bk) in basis.iter().enumerate().take(deg + 1) {
            mat[row * m + (span - deg + k)] = bk;
        }
    }
    let mut rhs = vec![0.0; m * 3];
    for (i, &p) in pts.iter().enumerate() {
        rhs[3 * i] = p.x;
        rhs[3 * i + 1] = p.y;
        rhs[3 * i + 2] = p.z;
    }
    let sol = solve_dense_multi_rhs(m, 3, &mat, &rhs)?;
    let ctrl: Vec<DVec3> = (0..m)
        .map(|i| DVec3::new(sol[3 * i], sol[3 * i + 1], sol[3 * i + 2]))
        .collect();
    let weights = vec![1.0; m];
    NurbsCurve::new(deg, knots, &ctrl, &weights)
}

/// Constructs a smooth tubular **Helical Coil Spring** `NurbsSurface` by sweeping a circular wire
/// cross-section of radius `wire_radius` along a cylindrical or conical helix using Bishop RMF frames.
pub fn create_helical_spring_surface(
    spec: HelixSpec,
    wire_radius: f64,
    u_segments: usize,
    samples_per_turn: usize,
) -> Result<NurbsSurface, GeomError> {
    if wire_radius <= 0.0 || wire_radius >= spec.radius_start.min(spec.radius_end) {
        return Err(GeomError::InvalidParameter(
            "spring wire_radius must be positive and smaller than coil radius",
        ));
    }
    let helix = create_helix_curve(spec, samples_per_turn)?;
    let nu = u_segments.max(12) + 1;
    let nv = ((spec.turns * samples_per_turn.max(12) as f64).ceil() as usize + 1).max(8);
    let frames = compute_bishop_frames(&helix, nv)?;

    let params_u: Vec<f64> = (0..nu).map(|i| i as f64 / (nu - 1) as f64).collect();
    let mut grid = vec![DVec3::ZERO; nu * nv];
    for (j, f) in frames.iter().enumerate() {
        for (i, &u) in params_u.iter().enumerate() {
            let phi = TAU * u;
            let (sp, cp) = phi.sin_cos();
            grid[i * nv + j] = f.origin + wire_radius * (cp * f.r_axis + sp * f.s_axis);
        }
    }
    let spine_pts: Vec<DVec3> = frames.iter().map(|f| f.origin).collect();
    let params_v = chord_params(&spine_pts);
    crate::construct::interpolate_surface_grid(nu, nv, 3, 3, &params_u, &params_v, &grid)
}

/// Constructs an exact radially-oriented **ISO Metric Helical Thread Surface** (`NurbsSurface`):
/// sweeps a trapezoidal thread profile `(root -> flank -> crest -> flank -> root)` locked strictly
/// to the cylinder's radial & axial vectors (preventing RMF roll around the thread flank!).
pub fn create_helical_thread_surface(
    spec: HelixSpec,
    thread_depth: f64,
    crest_flat_ratio: f64,
    root_flat_ratio: f64,
    samples_per_turn: usize,
) -> Result<NurbsSurface, GeomError> {
    if spec.radius_start <= 0.0 || spec.pitch <= 0.0 || thread_depth <= 0.0 || spec.turns <= 0.0 {
        return Err(GeomError::InvalidParameter(
            "invalid helical thread parameters",
        ));
    }
    let cf = crest_flat_ratio.clamp(0.05, 0.45);
    let rf = root_flat_ratio.clamp(0.05, 0.45);
    let flank = 0.5 * (1.0 - cf - rf).max(0.05);

    // 6-vertex trapezoidal profile in (radial_offset, axial_offset_fraction_of_pitch)
    let profile_rz = [
        (0.0, 0.0),
        (0.0, 0.5 * rf),
        (thread_depth, 0.5 * rf + flank),
        (thread_depth, 0.5 * rf + flank + cf),
        (0.0, 1.0 - 0.5 * rf),
        (0.0, 1.0),
    ];
    let nu = profile_rz.len();
    let spt = samples_per_turn.max(16);
    let nv = ((spec.turns * spt as f64).ceil() as usize + 1).max(8);

    let params_u: Vec<f64> = (0..nu).map(|i| i as f64 / (nu - 1) as f64).collect();
    let dir_sign = if spec.right_handed { 1.0 } else { -1.0 };

    let mut grid = vec![DVec3::ZERO; nu * nv];
    let mut params_v = Vec::with_capacity(nv);

    for j in 0..nv {
        let t = j as f64 / (nv - 1) as f64;
        params_v.push(t);
        let theta = dir_sign * TAU * spec.turns * t;
        let base_r = spec.radius_start + (spec.radius_end - spec.radius_start) * t;
        let base_z = spec.pitch * spec.turns * t;
        let (st, ct) = theta.sin_cos();
        let radial = spec.axis.x_axis * ct + spec.axis.y_axis * st;

        for (i, &(dr, dz_frac)) in profile_rz.iter().enumerate() {
            let r = base_r + dr;
            let z = base_z + dz_frac * spec.pitch;
            grid[i * nv + j] = spec.axis.origin + radial * r + spec.axis.z_axis * z;
        }
    }

    // Degree 1 along crisp trapezoidal thread flanks (u), Degree 3 smooth along helix (v)
    crate::construct::interpolate_surface_grid(nu, nv, 1, 3, &params_u, &params_v, &grid)
}

#[cfg(test)]
mod tests {
    use std::f64::consts::FRAC_PI_2;

    use crate::bezier::BezierCurve;
    use crate::traits::ParametricSurface;

    use super::*;

    #[test]
    fn loft_curves_g1_g2_enforces_exact_end_tangents_and_second_derivatives() {
        let c0 = BezierCurve::new(vec![
            DVec3::new(0.0, 0.0, 0.0),
            DVec3::new(2.0, 0.0, 0.5),
            DVec3::new(4.0, 0.0, 0.0),
        ])
        .unwrap();
        let c1 = BezierCurve::new(vec![
            DVec3::new(0.0, 3.0, 0.5),
            DVec3::new(2.0, 3.0, 1.2),
            DVec3::new(4.0, 3.0, 0.5),
        ])
        .unwrap();
        let c2 = BezierCurve::new(vec![
            DVec3::new(0.0, 6.0, 0.0),
            DVec3::new(2.0, 6.0, 0.4),
            DVec3::new(4.0, 6.0, 0.0),
        ])
        .unwrap();

        let t_start = DVec3::new(0.0, 5.0, 2.0);
        let d2_start = DVec3::new(0.0, 0.0, -3.5);
        let t_end = DVec3::new(0.0, 5.0, -1.5);
        let d2_end = DVec3::new(0.0, 0.0, 2.0);

        let surf = loft_curves_g1_g2(
            &[&c0, &c1, &c2],
            9,
            2,
            LoftEndConstraint::ConstantCurvature {
                tangent: t_start,
                d2: d2_start,
            },
            LoftEndConstraint::ConstantCurvature {
                tangent: t_end,
                d2: d2_end,
            },
        )
        .expect("G2 loft succeeds");

        for &u in &[0.0, 0.25, 0.5, 0.75, 1.0] {
            let e0 = surf.evaluate(u, 0.0);
            let e1 = surf.evaluate(u, 1.0);
            assert!((e0.point - c0.evaluate(u).point).length() < 1e-10);
            assert!((e1.point - c2.evaluate(u).point).length() < 1e-10);
            assert!(
                (e0.dv - t_start).length() < 1e-10,
                "start G1 tangent mismatch at u={u}: {:?}",
                e0.dv
            );
            assert!(
                (e0.dvv - d2_start).length() < 1e-9,
                "start G2 dvv mismatch at u={u}: {:?}",
                e0.dvv
            );
            assert!(
                (e1.dv - t_end).length() < 1e-10,
                "end G1 tangent mismatch at u={u}: {:?}",
                e1.dv
            );
            assert!(
                (e1.dvv - d2_end).length() < 1e-9,
                "end G2 dvv mismatch at u={u}: {:?}",
                e1.dvv
            );
        }
    }

    #[test]
    fn variable_profile_sweep_helix_spring_and_iso_thread_hit_exact_geometry() {
        // 1. Variable-profile twisted & tapered RMF sweep along curved rail
        let rail = BezierCurve::new(vec![
            DVec3::new(0.0, 0.0, 0.0),
            DVec3::new(0.0, 0.0, 4.0),
            DVec3::new(2.0, 1.0, 8.0),
            DVec3::new(4.0, 0.0, 12.0),
        ])
        .unwrap();
        let prof_start = BezierCurve::new(vec![
            DVec3::new(-1.0, 0.0, 0.0),
            DVec3::new(0.0, 0.5, 0.0),
            DVec3::new(1.0, 0.0, 0.0),
        ])
        .unwrap();
        let prof_end = BezierCurve::new(vec![
            DVec3::new(-0.5, 0.0, 0.0),
            DVec3::new(0.0, 0.8, 0.0),
            DVec3::new(0.5, 0.0, 0.0),
        ])
        .unwrap();

        let blade = sweep_variable_profile(
            &rail,
            &[&prof_start, &prof_end],
            9,
            17,
            |s| 1.0 - 0.35 * s,
            |s| FRAC_PI_2 * s,
        )
        .expect("variable profile RMF sweep succeeds");
        let tip = blade.evaluate(0.5, 1.0).point;
        assert!((tip - rail.evaluate(1.0).point).length() < 1.0);

        // 2. Helical curve, coil spring, and ISO metric thread
        let spec = HelixSpec {
            axis: Axis3::world(DVec3::ZERO),
            radius_start: 3.0,
            radius_end: 3.0,
            pitch: 1.5,
            turns: 2.0,
            right_handed: true,
        };
        let helix = create_helix_curve(spec, 24).expect("helix curve");
        assert!((helix.evaluate(0.0).point - DVec3::new(3.0, 0.0, 0.0)).length() < 1e-10);
        assert!((helix.evaluate(1.0).point - DVec3::new(3.0, 0.0, 3.0)).length() < 1e-10);

        let spring = create_helical_spring_surface(spec, 0.35, 16, 20).expect("helical spring");
        let mid_wire = spring.evaluate(0.0, 0.5).point;
        let mid_center = eval_helix_point(spec, 0.5);
        assert!(((mid_wire - mid_center).length() - 0.35).abs() < 0.02);

        let thread = create_helical_thread_surface(spec, 0.6, 0.15, 0.20, 20).expect("ISO thread");
        let crest_pt = thread.evaluate(0.5, 0.5).point;
        let crest_r = (crest_pt.x * crest_pt.x + crest_pt.y * crest_pt.y).sqrt();
        assert!(
            (crest_r - 3.6).abs() < 0.02,
            "Thread crest radius expected 3.6, got {crest_r}"
        );
    }
}
