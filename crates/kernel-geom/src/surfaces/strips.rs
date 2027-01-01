//! Parts of surfaces as rows of control points, for what is added at an edge.

use kernel_math::{DVec3, DVec4};

use crate::numeric::h_proj;
use crate::surfaces::nurbs::NurbsSurface;
use crate::traits::{GeomError, ParametricSurface};

#[allow(clippy::too_many_arguments)]
pub(super) fn surface_from_hom(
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
pub(super) fn transpose(s: &NurbsSurface) -> Result<NurbsSurface, GeomError> {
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
pub(super) fn shift_u(s: &NurbsSurface, delta: f64) -> Result<NurbsSurface, GeomError> {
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
pub(super) fn join_strip_u1(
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
pub(super) fn solve_increasing<F: FnMut(f64) -> Result<f64, GeomError>>(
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
