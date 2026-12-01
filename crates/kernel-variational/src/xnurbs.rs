use std::fmt;

use kernel_class_a::{Continuity, thin_plate_energy};
use kernel_geom::{BezierSurface, EdgeSide, ParametricSurface};
use kernel_math::{DVec3, LocalFrame, MAX_BEZIER_DEGREE, bernstein_all_derivs, solve_spd_multi_rhs};

#[derive(Debug, Clone, PartialEq)]
pub enum VariationalError {
    InvalidDegree(usize),
    SolverFailed(&'static str),
}

impl fmt::Display for VariationalError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::InvalidDegree(d) => write!(f, "invalid variational degree {d} (must be in 2..={MAX_BEZIER_DEGREE})"),
            Self::SolverFailed(msg) => write!(f, "variational solver failed: {msg}"),
        }
    }
}

impl std::error::Error for VariationalError {}

/// Arbitrary point or derivative constraint on `[0, 1] x [0, 1]` (XNurbs-style constraint).
#[derive(Debug, Clone, Copy)]
pub struct PointConstraint {
    pub u: f64,
    pub v: f64,
    /// Derivative order in `(u, v)`: `(0,0)` = position, `(1,0)` = `du`, `(0,1)` = `dv`, `(2,0)` = `duu`, etc.
    pub deriv_order: (usize, usize),
    pub target: DVec3,
    pub weight: f64,
}

impl PointConstraint {
    pub fn position(u: f64, v: f64, target: DVec3, weight: f64) -> Self {
        Self {
            u,
            v,
            deriv_order: (0, 0),
            target,
            weight,
        }
    }

    pub fn derivative(u: f64, v: f64, order: (usize, usize), target: DVec3, weight: f64) -> Self {
        Self {
            u,
            v,
            deriv_order: order,
            target,
            weight,
        }
    }
}

/// Configuration for XNurbs-style constrained variational energy minimization.
#[derive(Debug, Clone, Copy)]
pub struct VariationalConfig {
    pub deg_u: usize,
    pub deg_v: usize,
    /// Stretching energy weight `∫∫ (‖S_u‖² + ‖S_v‖²) du dv`.
    pub stretch_weight: f64,
    /// Thin-plate bending energy weight `∫∫ (‖S_uu‖² + 2‖S_uv‖² + ‖S_vv‖²) du dv`.
    pub bend_weight: f64,
    /// Minimum Variation Surface (3rd-derivative) energy weight `∫∫ (‖S_uuu‖² + ‖S_vvv‖²) du dv`.
    pub mvs_weight: f64,
}

impl Default for VariationalConfig {
    fn default() -> Self {
        Self {
            deg_u: 7,
            deg_v: 7,
            stretch_weight: 0.02,
            bend_weight: 1.0,
            mvs_weight: 0.15,
        }
    }
}

/// Result returned by `solve_variational_surface`.
#[derive(Debug, Clone)]
pub struct VariationalResult {
    pub surface: BezierSurface,
    pub thin_plate_energy: f64,
    pub max_position_residual: f64,
    pub max_derivative_residual: f64,
}

const GL12_NODES: [f64; 12] = [
    0.009_219_682_876_640_374,
    0.047_941_371_814_762_57,
    0.115_048_662_902_847_66,
    0.206_341_022_856_691_3,
    0.316_084_250_500_909_9,
    0.437_383_295_744_265_55,
    0.562_616_704_255_734_4,
    0.683_915_749_499_090_1,
    0.793_658_977_143_308_7,
    0.884_951_337_097_152_3,
    0.952_058_628_185_237_4,
    0.990_780_317_123_359_6,
];

const GL12_WEIGHTS: [f64; 12] = [
    0.023_587_668_193_255_914,
    0.053_469_662_997_659_21,
    0.080_039_164_271_673_11,
    0.101_583_713_361_532_96,
    0.116_746_268_269_177_4,
    0.124_573_522_906_701_39,
    0.124_573_522_906_701_39,
    0.116_746_268_269_177_4,
    0.101_583_713_361_532_96,
    0.080_039_164_271_673_11,
    0.053_469_662_997_659_21,
    0.023_587_668_193_255_914,
];

fn bernstein_grams_0_to_3(deg: usize) -> [Vec<Vec<f64>>; 4] {
    let n = deg + 1;
    let mut g = [
        vec![vec![0.0; n]; n],
        vec![vec![0.0; n]; n],
        vec![vec![0.0; n]; n],
        vec![vec![0.0; n]; n],
    ];
    for (&t, &w) in GL12_NODES.iter().zip(GL12_WEIGHTS.iter()) {
        let b = bernstein_all_derivs(deg, t);
        for k in 0..4 {
            for a in 0..n {
                for c in a..n {
                    g[k][a][c] += w * b[k][a] * b[k][c];
                }
            }
        }
    }
    for gram in &mut g {
        for a in 0..n {
            for c in 0..a {
                gram[a][c] = gram[c][a];
            }
        }
    }
    g
}

/// Samples an adjacent surface's boundary edge into `PointConstraint`s (`G0`, `G1`, or `G2`)
/// targeting the specified `target_edge` of the variational surface being solved.
pub fn sample_edge_constraints(
    adjacent: &BezierSurface,
    adj_edge: EdgeSide,
    target_edge: EdgeSide,
    level: Continuity,
    samples: usize,
    pos_weight: f64,
    deriv_weight: f64,
) -> Vec<PointConstraint> {
    let samples = samples.max(4);
    let mut out = Vec::new();
    for k in 0..samples {
        let s = k as f64 / (samples - 1) as f64;
        let (au, av) = match adj_edge {
            EdgeSide::U0 => (0.0, s),
            EdgeSide::U1 => (1.0, s),
            EdgeSide::V0 => (s, 0.0),
            EdgeSide::V1 => (s, 1.0),
        };
        let (tu, tv) = match target_edge {
            EdgeSide::U0 => (0.0, s),
            EdgeSide::U1 => (1.0, s),
            EdgeSide::V0 => (s, 0.0),
            EdgeSide::V1 => (s, 1.0),
        };
        let e = adjacent.evaluate(au, av);
        out.push(PointConstraint::position(tu, tv, e.point, pos_weight));

        // Cross-boundary derivative sign convention: match outward derivative of adjacent into target
        if level >= Continuity::G1 {
            let d1_out = match adj_edge {
                EdgeSide::U1 => e.du,
                EdgeSide::U0 => -e.du,
                EdgeSide::V1 => e.dv,
                EdgeSide::V0 => -e.dv,
            };
            let (order, sign) = match target_edge {
                EdgeSide::U0 => ((1, 0), 1.0),
                EdgeSide::U1 => ((1, 0), -1.0),
                EdgeSide::V0 => ((0, 1), 1.0),
                EdgeSide::V1 => ((0, 1), -1.0),
            };
            out.push(PointConstraint::derivative(
                tu,
                tv,
                order,
                d1_out * sign,
                deriv_weight,
            ));
        }

        if level >= Continuity::G2 {
            let d2_out = match adj_edge {
                EdgeSide::U1 | EdgeSide::U0 => e.duu,
                EdgeSide::V1 | EdgeSide::V0 => e.dvv,
            };
            let order = match target_edge {
                EdgeSide::U0 | EdgeSide::U1 => (2, 0),
                EdgeSide::V0 | EdgeSide::V1 => (0, 2),
            };
            out.push(PointConstraint::derivative(
                tu,
                tv,
                order,
                d2_out,
                deriv_weight * 0.25,
            ));
        }
    }
    out
}

/// Solves the XNurbs-style constrained variational surface optimization:
/// `min_P  α E_stretch(P) + β E_bend(P) + γ E_MVS(P) + Σ w_m ‖D_m(P) - g_m‖²`
/// via exact Cholesky (`LL^T`) factorization in a single pass for X, Y, Z.
pub fn solve_variational_surface(
    config: VariationalConfig,
    constraints: &[PointConstraint],
) -> Result<VariationalResult, VariationalError> {
    if config.deg_u < 2 || config.deg_u > MAX_BEZIER_DEGREE {
        return Err(VariationalError::InvalidDegree(config.deg_u));
    }
    if config.deg_v < 2 || config.deg_v > MAX_BEZIER_DEGREE {
        return Err(VariationalError::InvalidDegree(config.deg_v));
    }

    let nu = config.deg_u + 1;
    let nv = config.deg_v + 1;
    let total = nu * nv;

    // Shift position constraints into a translation-only LocalFrame to eliminate cancellation at large coords
    let pos_pts: Vec<DVec3> = constraints
        .iter()
        .filter(|c| c.deriv_order == (0, 0))
        .map(|c| c.target)
        .collect();
    let frame = LocalFrame::from_centroid(&pos_pts);

    let gu = bernstein_grams_0_to_3(config.deg_u);
    let gv = bernstein_grams_0_to_3(config.deg_v);

    // 1. Assemble rotationally-invariant variational energy Hessian H_energy
    //    Includes full isotropic 3rd-order MVS terms: ‖S_uuu‖² + 3‖S_uuv‖² + 3‖S_uvv‖² + ‖S_vvv‖²
    let mut a = vec![0.0; total * total];
    for i1 in 0..nu {
        for j1 in 0..nv {
            let r = i1 * nv + j1;
            for i2 in 0..nu {
                for j2 in 0..nv {
                    let c = i2 * nv + j2;
                    let stretch = gu[1][i1][i2] * gv[0][j1][j2] + gu[0][i1][i2] * gv[1][j1][j2];
                    let bend = gu[2][i1][i2] * gv[0][j1][j2]
                        + 2.0 * gu[1][i1][i2] * gv[1][j1][j2]
                        + gu[0][i1][i2] * gv[2][j1][j2];
                    let mvs = gu[3][i1][i2] * gv[0][j1][j2]
                        + 3.0 * gu[2][i1][i2] * gv[1][j1][j2]
                        + 3.0 * gu[1][i1][i2] * gv[2][j1][j2]
                        + gu[0][i1][i2] * gv[3][j1][j2];
                    a[r * total + c] = config.stretch_weight * stretch
                        + config.bend_weight * bend
                        + config.mvs_weight * mvs;
                }
            }
            // Tiny ridge for guaranteed numerical positive definiteness
            a[r * total + r] += 1e-12;
        }
    }

    // 2. Accumulate normal equations from all G0/G1/G2 & interior guide constraints
    let mut rhs = vec![0.0; total * 3];
    let mut phi = vec![0.0; total];
    for con in constraints {
        let bu = bernstein_all_derivs(config.deg_u, con.u);
        let bv = bernstein_all_derivs(config.deg_v, con.v);
        let (ku, kv) = con.deriv_order;
        debug_assert!(ku <= 3 && kv <= 3);

        for i in 0..nu {
            for j in 0..nv {
                phi[i * nv + j] = bu[ku][i] * bv[kv][j];
            }
        }

        let target_local = if con.deriv_order == (0, 0) {
            frame.to_local(con.target)
        } else {
            con.target
        };

        let w = con.weight;
        for r in 0..total {
            let wr = w * phi[r];
            if wr == 0.0 {
                continue;
            }
            rhs[r * 3] += wr * target_local.x;
            rhs[r * 3 + 1] += wr * target_local.y;
            rhs[r * 3 + 2] += wr * target_local.z;
            for c in 0..total {
                a[r * total + c] += wr * phi[c];
            }
        }
    }

    // 3. Solve A * P = RHS via exact Cholesky and transform back to world space
    let sol = solve_spd_multi_rhs(total, 3, &a, &rhs).map_err(VariationalError::SolverFailed)?;

    let mut grid = Vec::with_capacity(total);
    for r in 0..total {
        let local_p = DVec3::new(sol[r * 3], sol[r * 3 + 1], sol[r * 3 + 2]);
        grid.push(frame.to_world(local_p));
    }
    let surface = BezierSurface::new(config.deg_u, config.deg_v, grid)
        .map_err(|_| VariationalError::SolverFailed("invalid generated BezierSurface"))?;

    // 4. Measure constraint residuals
    let mut max_pos_res = 0.0_f64;
    let mut max_der_res = 0.0_f64;
    for con in constraints {
        let e = surface.evaluate(con.u, con.v);
        let actual = match con.deriv_order {
            (0, 0) => e.point,
            (1, 0) => e.du,
            (0, 1) => e.dv,
            (2, 0) => e.duu,
            (1, 1) => e.duv,
            (0, 2) => e.dvv,
            (3, 0) => e.duuu,
            (0, 3) => e.dvvv,
            _ => e.point,
        };
        let err = (actual - con.target).length();
        if con.deriv_order == (0, 0) {
            max_pos_res = max_pos_res.max(err);
        } else {
            max_der_res = max_der_res.max(err);
        }
    }

    Ok(VariationalResult {
        thin_plate_energy: thin_plate_energy(&surface),
        surface,
        max_position_residual: max_pos_res,
        max_derivative_residual: max_der_res,
    })
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn xnurbs_solver_fits_boundary_and_interior_guide_point() {
        // 4 curved boundary edges + 1 raised interior sculpting point (classic XNurbs test)
        let mut constraints = Vec::new();
        let samples = 12;
        for k in 0..samples {
            let s = k as f64 / (samples - 1) as f64;
            let z_arch = 0.4 * (s * std::f64::consts::PI).sin();
            constraints.push(PointConstraint::position(0.0, s, DVec3::new(0.0, 5.0 * s, z_arch), 1e7));
            constraints.push(PointConstraint::position(1.0, s, DVec3::new(5.0, 5.0 * s, z_arch), 1e7));
            constraints.push(PointConstraint::position(s, 0.0, DVec3::new(5.0 * s, 0.0, 0.2 * (s * std::f64::consts::PI).sin()), 1e7));
            constraints.push(PointConstraint::position(s, 1.0, DVec3::new(5.0 * s, 5.0, 0.2 * (s * std::f64::consts::PI).sin()), 1e7));
        }
        // Sculpted interior crown point at (0.5, 0.5)
        let crown = DVec3::new(2.5, 2.5, 1.35);
        constraints.push(PointConstraint::position(0.5, 0.5, crown, 1e7));

        let res = solve_variational_surface(VariationalConfig::default(), &constraints).unwrap();
        assert!(
            res.max_position_residual < 1e-4,
            "residual too large: {}",
            res.max_position_residual
        );
        let center_eval = res.surface.evaluate(0.5, 0.5).point;
        assert!((center_eval - crown).length() < 1e-4);
    }
}
