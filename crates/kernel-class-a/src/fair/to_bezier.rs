//! A NURBS surface as one Bézier span.

use kernel_geom::{BezierSurface, NurbsSurface, ParametricSurface};
use kernel_math::{DVec3, bernstein_all_derivs, solve_spd_multi_rhs};

use crate::ClassAError;

/// Solves a 1D weighted least-squares degree-`deg` Bernstein curve fit through `samples`
/// evaluated at normalized parameters `ts` with weights `ws`.
fn fit_bernstein_1d(
    deg: usize,
    ts: &[f64],
    ws: &[f64],
    pts: &[DVec3],
) -> Result<Vec<DVec3>, ClassAError> {
    let n = deg + 1;
    let mut ata = vec![0.0_f64; n * n];
    let mut atb = vec![0.0_f64; n * 3];

    for ((&t, &w), &p) in ts.iter().zip(ws.iter()).zip(pts.iter()) {
        let b = bernstein_all_derivs(deg, t);
        let basis = &b[0];
        for r in 0..n {
            let wr = w * basis[r];
            atb[r * 3] += wr * p.x;
            atb[r * 3 + 1] += wr * p.y;
            atb[r * 3 + 2] += wr * p.z;
            for c in r..n {
                ata[r * n + c] += wr * basis[c];
            }
        }
    }
    for r in 0..n {
        ata[r * n + r] += 1e-12;
        for c in 0..r {
            ata[r * n + c] = ata[c * n + r];
        }
    }

    let sol = solve_spd_multi_rhs(n, 3, &ata, &atb).map_err(ClassAError::SolverFailed)?;
    let mut out = Vec::with_capacity(n);
    for i in 0..n {
        out.push(DVec3::new(sol[i * 3], sol[i * 3 + 1], sol[i * 3 + 2]));
    }
    Ok(out)
}

/// Promotes any general `NurbsSurface` (Loft, Sweep, Coons, Revolve, multi-span or rational)
/// into a single-span Class-A `BezierSurface` of degree `target_deg_u × target_deg_v`
/// (exact lossless extraction when already single-span polynomial; fast separable weighted
/// least-squares Bernstein projection with boundary-corner pinning otherwise).
pub fn nurbs_to_single_span_bezier(
    surf: &NurbsSurface,
    target_deg_u: usize,
    target_deg_v: usize,
) -> Result<BezierSurface, ClassAError> {
    let du = target_deg_u.clamp(2, 9);
    let dv = target_deg_v.clamp(2, 9);

    let is_single_span_poly = surf.nu() == surf.deg_u() + 1
        && surf.nv() == surf.deg_v() + 1
        && surf
            .control_points_hom()
            .iter()
            .all(|h| (h.w - 1.0).abs() < 1e-9);

    if is_single_span_poly {
        let mut grid = Vec::with_capacity(surf.nu() * surf.nv());
        for i in 0..surf.nu() {
            for j in 0..surf.nv() {
                let h = surf.cp_hom(i, j);
                grid.push(DVec3::new(h.x / h.w, h.y / h.w, h.z / h.w));
            }
        }
        let bz = BezierSurface::new(surf.deg_u(), surf.deg_v(), grid)?;
        let out_u = du.max(bz.deg_u());
        let out_v = dv.max(bz.deg_v());
        return if out_u > bz.deg_u() || out_v > bz.deg_v() {
            Ok(bz.elevate_to(out_u, out_v)?)
        } else {
            Ok(bz)
        };
    }

    let (u0, u1) = surf.domain_u();
    let (v0, v1) = surf.domain_v();
    let su = du * 3 + 5;
    let sv = dv * 3 + 5;

    let ts_u: Vec<f64> = (0..su).map(|k| k as f64 / (su - 1) as f64).collect();
    let ws_u: Vec<f64> = (0..su)
        .map(|k| if k == 0 || k + 1 == su { 10.0 } else { 1.0 })
        .collect();
    let ts_v: Vec<f64> = (0..sv).map(|k| k as f64 / (sv - 1) as f64).collect();
    let ws_v: Vec<f64> = (0..sv)
        .map(|k| if k == 0 || k + 1 == sv { 10.0 } else { 1.0 })
        .collect();

    // Pass 1: Fit 1D u-Bézier curve for each sampled v station
    let nu = du + 1;
    let nv = dv + 1;
    let mut inter = vec![DVec3::ZERO; nu * sv];
    let mut row_pts = vec![DVec3::ZERO; su];
    for (kv, &tv) in ts_v.iter().enumerate() {
        let v = v0 + tv * (v1 - v0);
        for (ku, &tu) in ts_u.iter().enumerate() {
            let u = u0 + tu * (u1 - u0);
            row_pts[ku] = surf.evaluate(u, v).point;
        }
        let fitted = fit_bernstein_1d(du, &ts_u, &ws_u, &row_pts)?;
        for i in 0..nu {
            inter[i * sv + kv] = fitted[i];
        }
    }

    // Pass 2: Fit 1D v-Bézier curve for each u control row
    let mut grid = vec![DVec3::ZERO; nu * nv];
    let mut col_pts = vec![DVec3::ZERO; sv];
    for i in 0..nu {
        for kv in 0..sv {
            col_pts[kv] = inter[i * sv + kv];
        }
        let fitted = fit_bernstein_1d(dv, &ts_v, &ws_v, &col_pts)?;
        for j in 0..nv {
            grid[i * nv + j] = fitted[j];
        }
    }

    // Pin the 4 corners exactly to the source NURBS corners
    grid[0] = surf.evaluate(u0, v0).point;
    grid[nv - 1] = surf.evaluate(u0, v1).point;
    grid[(nu - 1) * nv] = surf.evaluate(u1, v0).point;
    grid[(nu - 1) * nv + (nv - 1)] = surf.evaluate(u1, v1).point;

    Ok(BezierSurface::new(du, dv, grid)?)
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::continuity::seams::{detect_closest_surface_seam, measure_parametric_seam};
    use kernel_geom::EdgeSide;

    #[test]
    fn nurbs_promotion_and_closest_seam_detection_are_accurate() {
        let deg = 3;
        let mut grid_a = Vec::new();
        let mut grid_b = Vec::new();
        for i in 0..=deg {
            let u = i as f64 / deg as f64;
            for j in 0..=deg {
                let v = j as f64 / deg as f64;
                let xa = 4.0 * u;
                let ya = 3.0 * v;
                let za = 0.4 * (u * std::f64::consts::PI).sin() + 0.2 * v * (1.0 - v);
                grid_a.push(DVec3::new(xa, ya, za));

                let xb = 4.0 + 4.0 * u;
                let yb = 3.0 * (1.0 - v); // Intentionally flipped seam direction!
                let zb = 0.4 * ((1.0 - u) * std::f64::consts::PI).sin() + 0.2 * (1.0 - v) * v;
                grid_b.push(DVec3::new(xb, yb, zb));
            }
        }
        let bz_a = BezierSurface::new(deg, deg, grid_a).unwrap();
        let bz_b = BezierSurface::new(deg, deg, grid_b).unwrap();

        // Subdivide B into a multi-span NURBS surface and promote back to Deg 5x5 Class-A Bézier
        let nurbs_b = bz_b
            .to_nurbs()
            .insert_knot_u(0.5)
            .unwrap()
            .insert_knot_v(0.5)
            .unwrap();
        let promoted = nurbs_to_single_span_bezier(&nurbs_b, 5, 5).unwrap();
        assert_eq!(promoted.deg_u(), 5);
        assert_eq!(promoted.deg_v(), 5);
        for k in 0..=6 {
            let u = k as f64 / 6.0;
            for l in 0..=6 {
                let v = l as f64 / 6.0;
                let err = (promoted.evaluate(u, v).point - nurbs_b.evaluate(u, v).point).length();
                assert!(err < 1e-4, "Promotion error too large at ({u},{v}): {err}");
            }
        }

        // Auto-detect closest seam between bz_a and multi-span nurbs_b (with flipped v!)
        let (ea, eb, flip, avg_gap) = detect_closest_surface_seam(&bz_a, &nurbs_b);
        assert_eq!(ea, EdgeSide::U1);
        assert_eq!(eb, EdgeSide::U0);
        assert!(flip, "Must detect flipped seam orientation");
        assert!(avg_gap < 1e-9, "avg_gap={avg_gap}");

        let rep = measure_parametric_seam(&bz_a, ea, &nurbs_b, eb, flip, 21);
        assert_eq!(rep.stations.len(), 21);
        assert!(rep.summary.max_position_gap < 1e-9);
    }
}
