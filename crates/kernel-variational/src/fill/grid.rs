//! The control points of the surface and the energy of its bending.

use kernel_geom::{GeomError, NurbsSurface, TrimLoop2D};
use kernel_math::{DVec2, DVec3, bspline_basis_derivs_stack, find_knot_span};

use crate::band::BandMatrix;

/// Six-point Gauss–Legendre rule on `[0, 1]`, exact to degree 11 (products of quintic bases).
const GAUSS: [(f64, f64); 6] = [
    (0.033_765_242_898_423_97, 0.085_662_246_189_585_25),
    (0.169_395_306_766_867_7, 0.180_380_786_524_069_3),
    (0.380_690_406_958_401_5, 0.233_956_967_286_345_52),
    (0.619_309_593_041_598_5, 0.233_956_967_286_345_52),
    (0.830_604_693_233_132_4, 0.180_380_786_524_069_3),
    (0.966_234_757_101_576, 0.085_662_246_189_585_25),
];

#[derive(Debug, Clone)]
pub(super) struct Grid {
    pub(super) deg: usize,
    pub(super) ku: Vec<f64>,
    pub(super) kv: Vec<f64>,
}

/// Basis values for `D_wᵏ S`, `k = 0..=3`, at one parameter point.
#[derive(Debug, Clone)]
pub(super) struct Jet {
    pub(super) nodes: Vec<usize>,
    pub(super) phi: [Vec<f64>; 4],
}

impl Jet {
    pub(super) fn eval(&self, k: usize, ctrl: &[DVec3]) -> DVec3 {
        self.nodes
            .iter()
            .zip(&self.phi[k])
            .fold(DVec3::ZERO, |a, (&n, &f)| a + ctrl[n] * f)
    }
}

impl Grid {
    pub(super) fn nu(&self) -> usize {
        self.ku.len() - self.deg - 1
    }

    pub(super) fn nv(&self) -> usize {
        self.kv.len() - self.deg - 1
    }

    /// Node numbering runs fastest along the shorter direction to keep the band narrow.
    pub(super) fn node(&self, i: usize, j: usize) -> usize {
        if self.nv() <= self.nu() {
            i * self.nv() + j
        } else {
            j * self.nu() + i
        }
    }

    fn half_band(&self) -> usize {
        3 * (self.deg * self.nu().min(self.nv()) + self.deg) + 2
    }

    /// Size of the knot cell containing `uv`.
    pub(super) fn cell(&self, uv: DVec2) -> f64 {
        let su = find_knot_span(self.nu(), self.deg, uv.x, &self.ku);
        let sv = find_knot_span(self.nv(), self.deg, uv.y, &self.kv);
        (self.ku[su + 1] - self.ku[su]).max(self.kv[sv + 1] - self.kv[sv])
    }

    pub(super) fn min_cell(&self) -> f64 {
        self.ku
            .windows(2)
            .chain(self.kv.windows(2))
            .map(|w| w[1] - w[0])
            .filter(|d| *d > 0.0)
            .fold(f64::INFINITY, f64::min)
    }

    pub(super) fn jet(&self, uv: DVec2, w: DVec2) -> Jet {
        let p = self.deg;
        let su = find_knot_span(self.nu(), p, uv.x, &self.ku);
        let sv = find_knot_span(self.nv(), p, uv.y, &self.kv);
        let bu = bspline_basis_derivs_stack(su, uv.x, p, &self.ku);
        let bv = bspline_basis_derivs_stack(sv, uv.y, p, &self.kv);
        let mut nodes = Vec::with_capacity((p + 1) * (p + 1));
        let mut phi: [Vec<f64>; 4] = Default::default();
        for (r, s) in (0..=p).flat_map(|r| (0..=p).map(move |s| (r, s))) {
            nodes.push(self.node(su - p + r, sv - p + s));
            let d = |a: usize, b: usize| bu[a][r] * bv[b][s];
            phi[0].push(d(0, 0));
            phi[1].push(w.x * d(1, 0) + w.y * d(0, 1));
            phi[2].push(w.x * w.x * d(2, 0) + 2.0 * w.x * w.y * d(1, 1) + w.y * w.y * d(0, 2));
            phi[3].push(
                w.x.powi(3) * d(3, 0)
                    + 3.0 * w.x * w.x * w.y * d(2, 1)
                    + 3.0 * w.x * w.y * w.y * d(1, 2)
                    + w.y.powi(3) * d(0, 3),
            );
        }
        Jet { nodes, phi }
    }

    /// Thin-plate energy with a small third-order term, plus optional membrane tension. Dividing
    /// by the total weight keeps the boundary penalty dominant at any tension.
    ///
    /// Cells count by how much of them lies inside `trim`. The part that is trimmed away would
    /// otherwise pull on the visible part across the boundary; it keeps a small weight so that the
    /// system stays well posed.
    pub(super) fn energy(&self, tension: f64, trim: &TrimLoop2D) -> BandMatrix {
        const OUTSIDE: f64 = 1e-2;
        const PROBE: usize = 5;
        let (nu, nv, p) = (self.nu(), self.nv(), self.deg);
        let gu = span_grams(p, &self.ku);
        let gv = span_grams(p, &self.kv);
        let m = p + 1;
        let mut a = BandMatrix::zeros(3 * nu * nv, self.half_band());
        for (su, u) in &gu {
            for (sv, v) in &gv {
                let at = |k: &[f64], s: usize, i: usize| {
                    k[s] + (k[s + 1] - k[s]) * (i as f64 + 0.5) / PROBE as f64
                };
                let inside = (0..PROBE * PROBE)
                    .map(|q| DVec2::new(at(&self.ku, *su, q / PROBE), at(&self.kv, *sv, q % PROBE)))
                    .filter(|&uv| trim.contains_point(uv))
                    .count();
                let weight =
                    (inside as f64 / (PROBE * PROBE) as f64).max(OUTSIDE) / (1.0 + tension);
                for x in 0..m * m {
                    let r = self.node(su - p + x / m, sv - p + x % m);
                    for y in 0..m * m {
                        let c = self.node(su - p + y / m, sv - p + y % m);
                        if c > r {
                            continue;
                        }
                        let u: [f64; 4] = std::array::from_fn(|k| u[k][(x / m) * m + y / m]);
                        let v: [f64; 4] = std::array::from_fn(|k| v[k][(x % m) * m + y % m]);
                        let e = tension * (u[1] * v[0] + u[0] * v[1])
                            + u[2] * v[0]
                            + 2.0 * u[1] * v[1]
                            + u[0] * v[2]
                            + 1e-3
                                * (u[3] * v[0] + 3.0 * (u[2] * v[1] + u[1] * v[2]) + u[0] * v[3]);
                        for comp in 0..3 {
                            a.add(3 * r + comp, 3 * c + comp, e * weight);
                        }
                    }
                }
            }
        }
        a
    }

    pub(super) fn surface(&self, ctrl: &[DVec3]) -> Result<NurbsSurface, GeomError> {
        let (nu, nv) = (self.nu(), self.nv());
        let pts: Vec<DVec3> = (0..nu)
            .flat_map(|i| (0..nv).map(move |j| (i, j)))
            .map(|(i, j)| ctrl[self.node(i, j)])
            .collect();
        NurbsSurface::new(
            self.deg,
            self.deg,
            self.ku.clone(),
            self.kv.clone(),
            nu,
            nv,
            &pts,
            &vec![1.0; nu * nv],
        )
    }
}

/// For each non-empty span, `∫ Nᵢ⁽ᵏ⁾ Nⱼ⁽ᵏ⁾` over it for its `p + 1` active functions and `k = 0..=3`.
fn span_grams(p: usize, knots: &[f64]) -> Vec<(usize, [Vec<f64>; 4])> {
    let n = knots.len() - p - 1;
    let m = p + 1;
    (p..n)
        .filter(|&span| knots[span + 1] > knots[span])
        .map(|span| {
            let (a, len) = (knots[span], knots[span + 1] - knots[span]);
            let mut g: [Vec<f64>; 4] = std::array::from_fn(|_| vec![0.0; m * m]);
            for (x, w) in GAUSS {
                let d = bspline_basis_derivs_stack(span, a + x * len, p, knots);
                for (gk, dk) in g.iter_mut().zip(&d) {
                    for r in 0..m {
                        for s in 0..m {
                            gk[r * m + s] += w * len * dk[r] * dk[s];
                        }
                    }
                }
            }
            (span, g)
        })
        .collect()
}
