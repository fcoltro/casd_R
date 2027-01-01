//! The result as patches with four sides each.

use kernel_geom::{NurbsSurface, ParametricSurface, interpolate_surface_grid};
use kernel_math::DVec2;

use crate::fill::error::FillError;
use crate::fill::surface::FillResult;

/// Four-sided patch network from [`FillResult::to_patches`].
#[derive(Debug, Clone)]
pub struct FillPatchNetwork {
    /// One patch per side, each with its `(0, 0)` corner at the start of that side. The `U1` edge
    /// of patch `i` is the `V1` edge of patch `i + 1`, with identical control points.
    pub patches: Vec<NurbsSurface>,
    /// Largest distance measured between the patches and the original fill.
    pub max_deviation: f64,
}

impl FillResult {
    /// Converts the fill to one untrimmed four-sided patch per side, meeting at the middle of the
    /// loop. Neighbouring patches share their common edge exactly and are refined until they are
    /// within `tol` of the fill.
    pub fn to_patches(&self, tol: f64) -> Result<FillPatchNetwork, FillError> {
        if !(tol.is_finite() && tol > 0.0) {
            return Err(FillError::InvalidInput("tolerance must be positive"));
        }
        let b = &self.boundary;
        let n = b.sides.len();
        let p = self.surface.surface.deg_u();
        let corners: Vec<DVec2> = (0..n).map(|i| b.uv_at(i, 0.0)).collect();
        let mids: Vec<DVec2> = (0..n).map(|i| b.uv_at(i, 0.5)).collect();
        let center = corners.iter().chain(&mids).fold(DVec2::ZERO, |a, &q| a + q) / (2 * n) as f64;

        // Coons map of the quad at corner `i`: `a` runs along side `i`, `c` back along side `i - 1`.
        let quad = |i: usize, a: f64, c: f64| -> DVec2 {
            let prev = (i + n - 1) % n;
            let (v, m, l) = (corners[i], mids[i], mids[prev]);
            let bottom = b.uv_at(i, 0.5 * a);
            let left = b.uv_at(prev, 1.0 - 0.5 * c);
            let top = l + (center - l) * a;
            let right = m + (center - m) * c;
            bottom * (1.0 - c) + top * c + left * (1.0 - a) + right * a
                - (v * ((1.0 - a) * (1.0 - c))
                    + m * (a * (1.0 - c))
                    + l * ((1.0 - a) * c)
                    + center * (a * c))
        };
        const CHECK: usize = 12;
        let h = 1.0 / CHECK as f64;
        for i in 0..n {
            for a in 0..CHECK {
                for c in 0..CHECK {
                    let (x, y) = (a as f64 * h, c as f64 * h);
                    let o = quad(i, x, y);
                    let (du, dv) = (quad(i, x + h, y) - o, quad(i, x, y + h) - o);
                    if du.x * dv.y - du.y * dv.x <= 0.0 {
                        return Err(FillError::InvalidInput(
                            "the loop is too concave to split from its middle: keep the trimmed fill",
                        ));
                    }
                }
            }
        }

        let fill = &self.surface.surface;
        let at = |q: DVec2| fill.evaluate(q.x, q.y).point;
        let mut count = p + 5;
        loop {
            let params: Vec<f64> = (0..count).map(|k| k as f64 / (count - 1) as f64).collect();
            let mut patches = Vec::with_capacity(n);
            let mut dev = 0.0_f64;
            for i in 0..n {
                let mut pts = Vec::with_capacity(count * count);
                for &a in &params {
                    pts.extend(params.iter().map(|&c| at(quad(i, a, c))));
                }
                let s = interpolate_surface_grid(count, count, p, p, &params, &params, &pts)?;
                for x in params.windows(2).map(|w| 0.5 * (w[0] + w[1])) {
                    for y in params.windows(2).map(|w| 0.5 * (w[0] + w[1])) {
                        for (x, y) in [(x, y), (x, 0.0), (0.0, y), (x, 1.0), (1.0, y)] {
                            let d = (s.evaluate(x, y).point - at(quad(i, x, y))).length();
                            dev = dev.max(d);
                        }
                    }
                }
                patches.push(s);
            }
            if dev <= tol || count >= 48 {
                return Ok(FillPatchNetwork {
                    patches,
                    max_deviation: dev,
                });
            }
            count = (count * 3 / 2).min(48);
        }
    }
}
