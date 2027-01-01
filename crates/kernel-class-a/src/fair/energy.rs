//! The bending energy of NURBS curves and surfaces.

use kernel_geom::{NurbsCurve, NurbsSurface, ParametricCurve, ParametricSurface};
use kernel_math::{DVec4, bspline_basis_derivs, find_knot_span};

use crate::fair::quadrature::gl_rule;

/// Extracts all non-empty knot spans `(t_a, t_b)` inside `[knots[deg], knots[n]]`.
pub(super) fn knot_spans(knots: &[f64], deg: usize, n: usize) -> Vec<(f64, f64)> {
    let mut spans = Vec::new();
    for w in knots[deg..=n].windows(2) {
        if w[1] > w[0] {
            spans.push((w[0], w[1]));
        }
    }
    spans
}

pub(super) fn is_uniform_weight(hom: &[DVec4]) -> bool {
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
    let spans = knot_spans(
        curve.knots(),
        curve.degree(),
        curve.control_points_hom().len(),
    );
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
pub(super) fn bspline_gram_1d(
    deg: usize,
    knots: &[f64],
    n: usize,
) -> (Vec<f64>, Vec<f64>, Vec<f64>) {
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

#[cfg(test)]
mod tests {
    use super::*;
    use crate::fair::bezier::thin_plate_energy;
    use kernel_geom::BezierSurface;
    use kernel_math::DVec3;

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
}
