//! Bézier surfaces of one span, the Class A kind.

use kernel_math::{DVec3, Interval, IntervalBox3, MAX_BEZIER_DEGREE, bernstein_all_derivs};

use crate::curves::bezier::BezierCurve;
use crate::surfaces::nurbs::NurbsSurface;
use crate::traits::{CertifiedPatchBounds, GeomError, ParametricSurface, SurfaceEval};

/// Boundary edge selector for a tensor-product surface patch.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub enum EdgeSide {
    /// Constant `u = 0`, parameterized along `v in [0, 1]`.
    U0,
    /// Constant `u = 1`, parameterized along `v in [0, 1]`.
    U1,
    /// Constant `v = 0`, parameterized along `u in [0, 1]`.
    V0,
    /// Constant `v = 1`, parameterized along `u in [0, 1]`.
    V1,
}

/// First-class Class-A Single-Span Bézier surface patch (non-rational, Degrees 1..=11).
/// Control points are stored in row-major order: `grid[i * (deg_v + 1) + j]` = $P_{i,j}$
/// where `i in 0..=deg_u` and `j in 0..=deg_v`.
#[derive(Debug, Clone, PartialEq)]
pub struct BezierSurface {
    deg_u: usize,
    deg_v: usize,
    grid: Vec<DVec3>,
}

impl BezierSurface {
    pub fn new(deg_u: usize, deg_v: usize, grid: Vec<DVec3>) -> Result<Self, GeomError> {
        if deg_u == 0 || deg_u > MAX_BEZIER_DEGREE {
            return Err(GeomError::InvalidDegree(deg_u, MAX_BEZIER_DEGREE));
        }
        if deg_v == 0 || deg_v > MAX_BEZIER_DEGREE {
            return Err(GeomError::InvalidDegree(deg_v, MAX_BEZIER_DEGREE));
        }
        let expected = (deg_u + 1) * (deg_v + 1);
        if grid.len() != expected {
            return Err(GeomError::GridMismatch {
                expected,
                actual: grid.len(),
            });
        }
        Ok(Self { deg_u, deg_v, grid })
    }

    #[inline]
    pub fn deg_u(&self) -> usize {
        self.deg_u
    }

    #[inline]
    pub fn deg_v(&self) -> usize {
        self.deg_v
    }

    #[inline]
    pub fn grid(&self) -> &[DVec3] {
        &self.grid
    }

    #[inline]
    pub fn cp(&self, i: usize, j: usize) -> DVec3 {
        self.grid[i * (self.deg_v + 1) + j]
    }

    #[inline]
    pub fn cp_mut(&mut self, i: usize, j: usize) -> &mut DVec3 {
        &mut self.grid[i * (self.deg_v + 1) + j]
    }

    /// Reverses the `u` parameterization (`u -> 1 - u`).
    pub fn reversed_u(&self) -> Self {
        let nu = self.deg_u + 1;
        let nv = self.deg_v + 1;
        let mut grid = vec![DVec3::ZERO; nu * nv];
        for i in 0..nu {
            for j in 0..nv {
                grid[i * nv + j] = self.cp(self.deg_u - i, j);
            }
        }
        Self {
            deg_u: self.deg_u,
            deg_v: self.deg_v,
            grid,
        }
    }

    /// Reverses the `v` parameterization (`v -> 1 - v`).
    pub fn reversed_v(&self) -> Self {
        let nu = self.deg_u + 1;
        let nv = self.deg_v + 1;
        let mut grid = vec![DVec3::ZERO; nu * nv];
        for i in 0..nu {
            for j in 0..nv {
                grid[i * nv + j] = self.cp(i, self.deg_v - j);
            }
        }
        Self {
            deg_u: self.deg_u,
            deg_v: self.deg_v,
            grid,
        }
    }

    /// Swaps the `u` and `v` parameter directions.
    pub fn transposed(&self) -> Self {
        let nu = self.deg_u + 1;
        let nv = self.deg_v + 1;
        let mut grid = vec![DVec3::ZERO; nu * nv];
        for i in 0..nu {
            for j in 0..nv {
                grid[j * nu + i] = self.cp(i, j);
            }
        }
        Self {
            deg_u: self.deg_v,
            deg_v: self.deg_u,
            grid,
        }
    }

    /// Elevates surface degree in `u` by +1.
    pub fn elevate_u(&self) -> Result<Self, GeomError> {
        let new_du = self.deg_u + 1;
        if new_du > MAX_BEZIER_DEGREE {
            return Err(GeomError::InvalidDegree(new_du, MAX_BEZIER_DEGREE));
        }
        let nv = self.deg_v + 1;
        let mut grid = vec![DVec3::ZERO; (new_du + 1) * nv];
        for j in 0..nv {
            let col: Vec<DVec3> = (0..=self.deg_u).map(|i| self.cp(i, j)).collect();
            let elevated = BezierCurve::new(col)?.elevate_degree()?;
            for (i, &p) in elevated.control_points().iter().enumerate() {
                grid[i * nv + j] = p;
            }
        }
        Ok(Self {
            deg_u: new_du,
            deg_v: self.deg_v,
            grid,
        })
    }

    /// Elevates surface degree in `v` by +1.
    pub fn elevate_v(&self) -> Result<Self, GeomError> {
        let new_dv = self.deg_v + 1;
        if new_dv > MAX_BEZIER_DEGREE {
            return Err(GeomError::InvalidDegree(new_dv, MAX_BEZIER_DEGREE));
        }
        let nu = self.deg_u + 1;
        let mut grid = vec![DVec3::ZERO; nu * (new_dv + 1)];
        for i in 0..nu {
            let row: Vec<DVec3> = (0..=self.deg_v).map(|j| self.cp(i, j)).collect();
            let elevated = BezierCurve::new(row)?.elevate_degree()?;
            for (j, &p) in elevated.control_points().iter().enumerate() {
                grid[i * (new_dv + 1) + j] = p;
            }
        }
        Ok(Self {
            deg_u: self.deg_u,
            deg_v: new_dv,
            grid,
        })
    }

    /// Elevates `(deg_u, deg_v)` to `(target_u, target_v)`.
    pub fn elevate_to(&self, target_u: usize, target_v: usize) -> Result<Self, GeomError> {
        if target_u < self.deg_u || target_u > MAX_BEZIER_DEGREE {
            return Err(GeomError::InvalidDegree(target_u, MAX_BEZIER_DEGREE));
        }
        if target_v < self.deg_v || target_v > MAX_BEZIER_DEGREE {
            return Err(GeomError::InvalidDegree(target_v, MAX_BEZIER_DEGREE));
        }
        let mut s = self.clone();
        while s.deg_u < target_u {
            s = s.elevate_u()?;
        }
        while s.deg_v < target_v {
            s = s.elevate_v()?;
        }
        Ok(s)
    }

    /// Extracts the exact Bézier sub-patch over `[u0, u1] × [v0, v1] ⊆ [0, 1]^2` via tensor-product
    /// de Casteljau subdivision.
    pub fn sub_patch(&self, u0: f64, u1: f64, v0: f64, v1: f64) -> Self {
        let nu = self.deg_u + 1;
        let nv = self.deg_v + 1;
        let mut mid_grid = vec![DVec3::ZERO; nu * nv];
        // Crop each row along v
        for i in 0..nu {
            let row = BezierCurve {
                control_points: (0..nv).map(|j| self.cp(i, j)).collect(),
            };
            let cropped = row.sub_curve(v0, v1);
            for (j, &p) in cropped.control_points().iter().enumerate() {
                mid_grid[i * nv + j] = p;
            }
        }
        // Crop each column along u
        let mut final_grid = vec![DVec3::ZERO; nu * nv];
        for j in 0..nv {
            let col = BezierCurve {
                control_points: (0..nu).map(|i| mid_grid[i * nv + j]).collect(),
            };
            let cropped = col.sub_curve(u0, u1);
            for (i, &p) in cropped.control_points().iter().enumerate() {
                final_grid[i * nv + j] = p;
            }
        }
        Self {
            deg_u: self.deg_u,
            deg_v: self.deg_v,
            grid: final_grid,
        }
    }

    /// Converts this single-span Bézier surface into an equivalent clamped NURBS surface.
    pub fn to_nurbs(&self) -> NurbsSurface {
        NurbsSurface::from_bezier(self)
    }
}

impl ParametricSurface for BezierSurface {
    #[inline]
    fn domain_u(&self) -> (f64, f64) {
        (0.0, 1.0)
    }

    #[inline]
    fn domain_v(&self) -> (f64, f64) {
        (0.0, 1.0)
    }

    fn evaluate(&self, u: f64, v: f64) -> SurfaceEval {
        let bu = bernstein_all_derivs(self.deg_u, u);
        let bv = bernstein_all_derivs(self.deg_v, v);

        // Contract along v first: temp[l][i] = sum_j B_{j,q}^{(l)}(v) * P_{i,j}
        let mut temp = [[DVec3::ZERO; MAX_BEZIER_DEGREE + 1]; 4];
        for i in 0..=self.deg_u {
            for j in 0..=self.deg_v {
                let p = self.cp(i, j);
                temp[0][i] += bv[0][j] * p;
                temp[1][i] += bv[1][j] * p;
                temp[2][i] += bv[2][j] * p;
                temp[3][i] += bv[3][j] * p;
            }
        }

        let mut s = [[DVec3::ZERO; 4]; 4];
        for k in 0..4 {
            for l in 0..(4 - k) {
                let mut acc = DVec3::ZERO;
                for i in 0..=self.deg_u {
                    acc += bu[k][i] * temp[l][i];
                }
                s[k][l] = acc;
            }
        }

        SurfaceEval {
            point: s[0][0],
            du: s[1][0],
            dv: s[0][1],
            duu: s[2][0],
            duv: s[1][1],
            dvv: s[0][2],
            duuu: s[3][0],
            duuv: s[2][1],
            duvv: s[1][2],
            dvvv: s[0][3],
        }
    }

    fn bounding_box(&self) -> IntervalBox3 {
        IntervalBox3::from_points(&self.grid)
    }

    fn sub_bounds(&self, u: Interval, v: Interval) -> CertifiedPatchBounds {
        let sub = self.sub_patch(u.min, u.max, v.min, v.max);
        let raw_bb = IntervalBox3::from_points(&sub.grid);
        let scale = raw_bb.max().length().max(raw_bb.min().length()).max(1.0);
        let bbox = raw_bb.inflate(64.0 * f64::EPSILON * scale);

        let mut du_pts = Vec::with_capacity(self.deg_u * (self.deg_v + 1));
        let su_scale = self.deg_u as f64;
        for i in 0..self.deg_u {
            for j in 0..=self.deg_v {
                du_pts.push(su_scale * (sub.cp(i + 1, j) - sub.cp(i, j)));
            }
        }
        let du_raw = IntervalBox3::from_points(&du_pts);
        let du_eps =
            64.0 * f64::EPSILON * du_raw.max().length().max(du_raw.min().length()).max(1.0);
        let du_box = du_raw.inflate(du_eps);

        let mut dv_pts = Vec::with_capacity((self.deg_u + 1) * self.deg_v);
        let sv_scale = self.deg_v as f64;
        for i in 0..=self.deg_u {
            for j in 0..self.deg_v {
                dv_pts.push(sv_scale * (sub.cp(i, j + 1) - sub.cp(i, j)));
            }
        }
        let dv_raw = IntervalBox3::from_points(&dv_pts);
        let dv_eps =
            64.0 * f64::EPSILON * dv_raw.max().length().max(dv_raw.min().length()).max(1.0);
        let dv_box = dv_raw.inflate(dv_eps);

        let normal_box = du_box.cross_box(&dv_box);
        CertifiedPatchBounds::from_boxes(bbox, normal_box, true)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn bezier_surface_derivatives_match_finite_diff() {
        let mut grid = Vec::new();
        for i in 0..=3 {
            for j in 0..=3 {
                let x = i as f64;
                let y = j as f64;
                let z = 0.2 * (x * x - y * y) + 0.1 * x * y;
                grid.push(DVec3::new(x, y, z));
            }
        }
        let s = BezierSurface::new(3, 3, grid).unwrap();
        let u = 0.43;
        let v = 0.61;
        let h = 1e-5;
        let e = s.evaluate(u, v);
        let eu_p = s.evaluate(u + h, v);
        let eu_m = s.evaluate(u - h, v);
        let ev_p = s.evaluate(u, v + h);
        let ev_m = s.evaluate(u, v - h);

        assert!((e.du - (eu_p.point - eu_m.point) / (2.0 * h)).length() < 1e-7);
        assert!((e.dv - (ev_p.point - ev_m.point) / (2.0 * h)).length() < 1e-7);
        assert!((e.duu - (eu_p.du - eu_m.du) / (2.0 * h)).length() < 1e-7);
        assert!((e.duv - (eu_p.dv - eu_m.dv) / (2.0 * h)).length() < 1e-7);
        assert!((e.dvv - (ev_p.dv - ev_m.dv) / (2.0 * h)).length() < 1e-7);
        assert!((e.duuu - (eu_p.duu - eu_m.duu) / (2.0 * h)).length() < 1e-6);
        assert!((e.duuv - (eu_p.duv - eu_m.duv) / (2.0 * h)).length() < 1e-6);
        assert!((e.duvv - (ev_p.duv - ev_m.duv) / (2.0 * h)).length() < 1e-6);
        assert!((e.dvvv - (ev_p.dvv - ev_m.dvv) / (2.0 * h)).length() < 1e-6);
    }
}
