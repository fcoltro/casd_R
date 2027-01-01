//! Surfaces through a net of curves: Coons patches and Gordon surfaces.

use kernel_math::DVec3;

use crate::fitting::interpolate_surface_grid;
use crate::surfaces::loft::loft_curves_at_params;
use crate::surfaces::nurbs::NurbsSurface;
use crate::traits::{GeomError, ParametricCurve, ParametricSurface};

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

#[cfg(test)]
mod tests {

    use super::*;
    use crate::curves::bezier::BezierCurve;
    use crate::surfaces::sweep::sweep_two_rails;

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
}
