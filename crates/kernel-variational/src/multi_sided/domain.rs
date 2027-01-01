use std::f64::consts::TAU;

use kernel_math::DVec2;

/// Canonical regular `N`-gon parametric domain inscribed in the unit circle (`N >= 3`).
///
/// Vertex `i` is at angle `2π * i / N`.
/// Side `i` runs from vertex `(i + N - 1) % N` (`s_i = 0`) to vertex `i` (`s_i = 1`).
#[derive(Debug, Clone)]
pub struct PolygonDomain {
    sides: usize,
    vertices: Vec<DVec2>,
}

impl PolygonDomain {
    /// Creates a regular `sides`-gon domain (`sides >= 3`).
    pub fn new(sides: usize) -> Option<Self> {
        if sides < 3 {
            return None;
        }
        let mut vertices = Vec::with_capacity(sides);
        for i in 0..sides {
            let theta = TAU * (i as f64) / (sides as f64);
            vertices.push(DVec2::new(theta.cos(), theta.sin()));
        }
        Some(Self { sides, vertices })
    }

    #[inline]
    pub fn sides(&self) -> usize {
        self.sides
    }

    #[inline]
    pub fn vertices(&self) -> &[DVec2] {
        &self.vertices
    }

    /// Returns the start and end 2D vertices of side `i`.
    #[inline]
    pub fn edge_vertices(&self, side: usize) -> (DVec2, DVec2) {
        let prev = (side + self.sides - 1) % self.sides;
        (self.vertices[prev], self.vertices[side])
    }

    /// Evaluates a point on boundary side `i` at local parameter `s in [0, 1]`.
    #[inline]
    pub fn edge_point(&self, side: usize, s: f64) -> DVec2 {
        let (a, b) = self.edge_vertices(side);
        DVec2::new(a.x * (1.0 - s) + b.x * s, a.y * (1.0 - s) + b.y * s)
    }

    /// Computes Floater's smooth Mean-Value Coordinates `λ_0..λ_{N-1}` for any point `p`
    /// inside or on the boundary of the `N`-gon (`sum λ_i = 1`, `λ_i >= 0`).
    pub fn mean_value_coords(&self, p: DVec2) -> Vec<f64> {
        let n = self.sides;
        let mut d = Vec::with_capacity(n);
        let mut r = Vec::with_capacity(n);

        for (i, &v) in self.vertices.iter().enumerate() {
            let dx = v.x - p.x;
            let dy = v.y - p.y;
            let dist = (dx * dx + dy * dy).sqrt();
            if dist < 1e-13 {
                let mut exact = vec![0.0; n];
                exact[i] = 1.0;
                return exact;
            }
            d.push(DVec2::new(dx, dy));
            r.push(dist);
        }

        // Check if `p` lies directly on an edge `(v_i, v_{i+1})`
        let mut tan_half = vec![0.0; n];
        for i in 0..n {
            let j = (i + 1) % n;
            let dot = d[i].x * d[j].x + d[i].y * d[j].y;
            let cross = d[i].x * d[j].y - d[i].y * d[j].x;
            let r_prod = r[i] * r[j];
            if cross.abs() < 1e-13 * r_prod && dot < 0.0 {
                // Point is on edge between vertex `i` and vertex `j`
                let mut exact = vec![0.0; n];
                let total = r[i] + r[j];
                exact[i] = r[j] / total;
                exact[j] = r[i] / total;
                return exact;
            }
            // tan(α_i / 2) = (r_i * r_j - d_i · d_j) / cross(d_i, d_j)
            tan_half[i] = (r_prod - dot) / cross;
        }

        let mut weights = vec![0.0; n];
        let mut w_sum = 0.0;
        for i in 0..n {
            let prev = (i + n - 1) % n;
            let w = (tan_half[prev] + tan_half[i]) / r[i];
            weights[i] = w;
            w_sum += w;
        }

        let inv = 1.0 / w_sum;
        for w in &mut weights {
            *w *= inv;
        }
        weights
    }

    /// Computes local ribbon parameters `(s_i, h_i)` for all sides `i in 0..N` from point `p`:
    /// - `s_i in [0, 1]` runs along side `i` from corner `i-1` to corner `i`
    /// - `h_i in [0, 1]` is the normalized distance inward from side `i` (`h_i = 0` on side `i`)
    pub fn ribbon_params(&self, p: DVec2) -> Vec<(f64, f64)> {
        let n = self.sides;
        let lam = self.mean_value_coords(p);
        let mut out = Vec::with_capacity(n);
        for i in 0..n {
            let prev = (i + n - 1) % n;
            let denom = lam[prev] + lam[i];
            let s_i = if denom > 1e-13 {
                (lam[i] / denom).clamp(0.0, 1.0)
            } else {
                0.5
            };
            let h_i = (1.0 - denom).clamp(0.0, 1.0);
            out.push((s_i, h_i));
        }
        out
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn mean_value_coords_reproduce_points_and_boundaries() {
        for sides in [3, 5, 6, 7] {
            let dom = PolygonDomain::new(sides).unwrap();
            // Center of polygon
            let c_lam = dom.mean_value_coords(DVec2::ZERO);
            for &l in &c_lam {
                assert!((l - 1.0 / sides as f64).abs() < 1e-12);
            }
            // Arbitrary interior point
            let p = DVec2::new(0.23, -0.31);
            let lam = dom.mean_value_coords(p);
            let mut recon = DVec2::ZERO;
            for (l, &v) in lam.iter().zip(dom.vertices()) {
                recon.x += l * v.x;
                recon.y += l * v.y;
            }
            assert!((recon.x - p.x).abs() < 1e-12);
            assert!((recon.y - p.y).abs() < 1e-12);

            // Boundary edge check: h_i == 0 and s_i == s
            let ep = dom.edge_point(2, 0.37);
            let rp = dom.ribbon_params(ep);
            assert!(rp[2].1.abs() < 1e-12);
            assert!((rp[2].0 - 0.37).abs() < 1e-12);
        }
    }
}
