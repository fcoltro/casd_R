//! Curves through points.

use kernel_math::{DVec3, bspline_basis_derivs, find_knot_span};

use crate::curves::nurbs::NurbsCurve;
use crate::fitting::solve_interpolation;
use crate::traits::GeomError;

/// Knot/data parameterization strategy (Alias EP Curve / Rebuild Curve options).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub enum Parameterization {
    Uniform,
    ChordLength,
    Centripetal,
}

/// Computes normalized parameters in `[0, 1]` for a sequence of 3D edit points.
pub fn compute_curve_params(pts: &[DVec3], mode: Parameterization) -> Vec<f64> {
    let n = pts.len();
    if n <= 1 {
        return vec![0.0; n];
    }
    if matches!(mode, Parameterization::Uniform) {
        return (0..n).map(|i| (i as f64) / ((n - 1) as f64)).collect();
    }
    let exp = match mode {
        Parameterization::ChordLength => 1.0,
        Parameterization::Centripetal => 0.5,
        Parameterization::Uniform => unreachable!(),
    };
    let mut params = vec![0.0_f64; n];
    let mut total = 0.0_f64;
    for i in 1..n {
        total += (pts[i] - pts[i - 1]).length().powf(exp);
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

/// Alias **EP Curve**: globally interpolates Edit Points `points` with polynomial `degree`
/// and chosen [`Parameterization`] (`Uniform`, `ChordLength`, or `Centripetal`).
pub fn interpolate_ep_curve(
    points: &[DVec3],
    degree: usize,
    param: Parameterization,
) -> Result<NurbsCurve, GeomError> {
    let m = points.len();
    if m < 2 {
        return Err(GeomError::InvalidParameter(
            "EP curve interpolation requires at least 2 points",
        ));
    }
    let p = degree.clamp(1, m - 1);
    let params = compute_curve_params(points, param);

    let mut knots = vec![0.0; p + 1];
    for j in 1..(m - p) {
        let sum: f64 = params[j..(j + p)].iter().sum();
        knots.push(sum / (p as f64));
    }
    knots.extend(std::iter::repeat_n(1.0, p + 1));

    // Collocation matrix A * Q = P
    let mut mat = vec![0.0; m * m];
    for (row, &u) in params.iter().enumerate() {
        let span = find_knot_span(m, p, u, &knots);
        let basis = bspline_basis_derivs(span, u, p, 0, &knots);
        for (r, &bv) in basis[0].iter().enumerate().take(p + 1) {
            mat[row * m + (span - p + r)] = bv;
        }
    }
    let flat: Vec<f64> = points.iter().flat_map(|p| [p.x, p.y, p.z]).collect();
    let solved = solve_interpolation(m, 3, &mat, &flat)?;
    let ctrl: Vec<DVec3> = solved
        .chunks(3)
        .map(|c| DVec3::new(c[0], c[1], c[2]))
        .collect();
    let weights = vec![1.0; m];
    NurbsCurve::new(p, knots, &ctrl, &weights)
}
