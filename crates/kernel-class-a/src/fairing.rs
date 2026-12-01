use kernel_geom::BezierSurface;
use kernel_math::{DVec3, bernstein_all_derivs, solve_spd_multi_rhs};

use crate::ClassAError;

/// 12-point Gauss–Legendre quadrature nodes and weights on `[0, 1]`
/// (exact for polynomials up to degree 23, covering all single-span Bézier surfaces up to degree 11).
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

/// Specifies how many boundary control-point rows/columns are locked during variational fairing.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct FairingLockMask {
    pub lock_u0_rows: usize,
    pub lock_u1_rows: usize,
    pub lock_v0_cols: usize,
    pub lock_v1_cols: usize,
}

impl FairingLockMask {
    /// Locks `rows` layers on all 4 boundaries (e.g., `rows = 1` preserves G0, `2` preserves G1, `3` preserves G2).
    pub const fn all_boundaries(rows: usize) -> Self {
        Self {
            lock_u0_rows: rows,
            lock_u1_rows: rows,
            lock_v0_cols: rows,
            lock_v1_cols: rows,
        }
    }

    #[inline]
    pub fn is_locked(&self, i: usize, j: usize, nu: usize, nv: usize) -> bool {
        i < self.lock_u0_rows
            || i + self.lock_u1_rows >= nu
            || j < self.lock_v0_cols
            || j + self.lock_v1_cols >= nv
    }
}

/// Output of variational thin-plate surface fairing.
#[derive(Debug, Clone)]
pub struct FairingResult {
    pub surface: BezierSurface,
    pub energy_before: f64,
    pub energy_after: f64,
    pub free_cv_count: usize,
}

type GramTriple = (Vec<Vec<f64>>, Vec<Vec<f64>>, Vec<Vec<f64>>);

/// Computes the 1D Gram matrices `G0`, `G1`, `G2` where `Gk[a][b] = ∫ B_{a,deg}^{(k)}(t) B_{b,deg}^{(k)}(t) dt`.
fn bernstein_gram_1d(deg: usize) -> GramTriple {
    let n = deg + 1;
    let mut g0 = vec![vec![0.0; n]; n];
    let mut g1 = vec![vec![0.0; n]; n];
    let mut g2 = vec![vec![0.0; n]; n];

    for (&t, &w) in GL12_NODES.iter().zip(GL12_WEIGHTS.iter()) {
        let b = bernstein_all_derivs(deg, t);
        for a in 0..n {
            for c in a..n {
                g0[a][c] += w * b[0][a] * b[0][c];
                g1[a][c] += w * b[1][a] * b[1][c];
                g2[a][c] += w * b[2][a] * b[2][c];
            }
        }
    }
    for a in 0..n {
        for c in 0..a {
            g0[a][c] = g0[c][a];
            g1[a][c] = g1[c][a];
            g2[a][c] = g2[c][a];
        }
    }
    (g0, g1, g2)
}

/// Evaluates the exact thin-plate bending energy:
/// `E(S) = ∫∫ (‖S_uu‖² + 2‖S_uv‖² + ‖S_vv‖²) du dv`.
pub fn thin_plate_energy(surface: &BezierSurface) -> f64 {
    let nu = surface.deg_u() + 1;
    let nv = surface.deg_v() + 1;
    let (gu0, gu1, gu2) = bernstein_gram_1d(surface.deg_u());
    let (gv0, gv1, gv2) = bernstein_gram_1d(surface.deg_v());

    let mut energy = 0.0;
    for i1 in 0..nu {
        for j1 in 0..nv {
            let p1 = surface.cp(i1, j1);
            for i2 in 0..nu {
                let uu = gu2[i1][i2];
                let u1 = gu1[i1][i2];
                let u0 = gu0[i1][i2];
                for j2 in 0..nv {
                    let h = uu * gv0[j1][j2] + 2.0 * u1 * gv1[j1][j2] + u0 * gv2[j1][j2];
                    energy += h * p1.dot(surface.cp(i2, j2));
                }
            }
        }
    }
    energy
}

/// Minimizes the thin-plate bending energy of a `BezierSurface` subject to locked boundary CV rows
/// via exact Cholesky solve (`faer`).
///
/// `regularization` adds a small quadratic tether `λ ‖P - P_orig‖²` (e.g. `1e-10`) to ensure
/// strict positive-definiteness even when few boundaries are locked.
pub fn fair_bezier_surface(
    surface: &BezierSurface,
    mask: FairingLockMask,
    regularization: f64,
) -> Result<FairingResult, ClassAError> {
    let nu = surface.deg_u() + 1;
    let nv = surface.deg_v() + 1;
    let energy_before = thin_plate_energy(surface);

    let mut free_idx = Vec::new();
    let mut locked_idx = Vec::new();
    for i in 0..nu {
        for j in 0..nv {
            if mask.is_locked(i, j, nu, nv) {
                locked_idx.push((i, j));
            } else {
                free_idx.push((i, j));
            }
        }
    }

    if free_idx.is_empty() {
        return Ok(FairingResult {
            surface: surface.clone(),
            energy_before,
            energy_after: energy_before,
            free_cv_count: 0,
        });
    }

    let (gu0, gu1, gu2) = bernstein_gram_1d(surface.deg_u());
    let (gv0, gv1, gv2) = bernstein_gram_1d(surface.deg_v());
    let nf = free_idx.len();

    let h_entry = |(i1, j1): (usize, usize), (i2, j2): (usize, usize)| -> f64 {
        gu2[i1][i2] * gv0[j1][j2] + 2.0 * gu1[i1][i2] * gv1[j1][j2] + gu0[i1][i2] * gv2[j1][j2]
    };

    let mut h_ff = vec![0.0; nf * nf];
    let mut rhs = vec![0.0; nf * 3];

    for (r, &f1) in free_idx.iter().enumerate() {
        for (c, &f2) in free_idx.iter().enumerate() {
            let mut val = h_entry(f1, f2);
            if r == c {
                val += regularization;
            }
            h_ff[r * nf + c] = val;
        }

        let orig = surface.cp(f1.0, f1.1);
        let mut b = regularization * orig;
        for &lk in &locked_idx {
            let w = h_entry(f1, lk);
            b -= w * surface.cp(lk.0, lk.1);
        }
        rhs[r * 3] = b.x;
        rhs[r * 3 + 1] = b.y;
        rhs[r * 3 + 2] = b.z;
    }

    let sol = solve_spd_multi_rhs(nf, 3, &h_ff, &rhs).map_err(ClassAError::SolverFailed)?;

    let mut result_surf = surface.clone();
    for (r, &(i, j)) in free_idx.iter().enumerate() {
        *result_surf.cp_mut(i, j) = DVec3::new(sol[r * 3], sol[r * 3 + 1], sol[r * 3 + 2]);
    }

    let energy_after = thin_plate_energy(&result_surf);
    Ok(FairingResult {
        surface: result_surf,
        energy_before,
        energy_after,
        free_cv_count: nf,
    })
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn variational_fairing_reduces_energy_and_preserves_locked_g2_boundaries() {
        let deg = 7;
        let mut grid = Vec::new();
        for i in 0..=deg {
            let u = i as f64 / deg as f64;
            for j in 0..=deg {
                let v = j as f64 / deg as f64;
                let mut z = 0.2 * u + 0.1 * v;
                // Add an ugly interior dent in the free CVs
                if i == 3 && j == 4 {
                    z += 1.5;
                }
                if i == 4 && j == 3 {
                    z -= 1.2;
                }
                grid.push(DVec3::new(10.0 * u, 10.0 * v, z));
            }
        }
        let surf = BezierSurface::new(deg, deg, grid).unwrap();
        let mask = FairingLockMask::all_boundaries(3); // Lock G2 boundaries on all 4 sides
        let res = fair_bezier_surface(&surf, mask, 1e-12).unwrap();

        assert!(res.free_cv_count == 4);
        assert!(
            res.energy_after < res.energy_before * 0.2,
            "Expected major energy reduction: before={}, after={}",
            res.energy_before,
            res.energy_after
        );
        // Verify locked boundary CVs are untouched
        for i in 0..=deg {
            for j in 0..=deg {
                if mask.is_locked(i, j, deg + 1, deg + 1) {
                    assert_eq!(surf.cp(i, j), res.surface.cp(i, j));
                }
            }
        }
    }
}
