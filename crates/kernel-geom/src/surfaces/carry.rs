//! A curve that is carried along: the surface that it leaves has its control points, and along the
//! way as few as will do.

use kernel_math::{DVec3, bspline_basis_derivs_stack, find_knot_span};

use crate::curves::nurbs::NurbsCurve;
use crate::fitting::solve_interpolation;
use crate::surfaces::nurbs::NurbsSurface;
use crate::traits::GeomError;

/// One place on the way: where the middle of the carried curve is, and its three directions.
pub(crate) type Place = [DVec3; 4];

/// The most spans along the way.
const MOST_SPANS: usize = 160;

/// Places between `0` and `1` as the control points of a spline.
pub(crate) struct Way {
    degree: usize,
    knots: Vec<f64>,
    control: Vec<Place>,
    /// How far a carried point is off at most.
    pub(crate) deviation: f64,
}

/// Knots of a spline with these inner ones.
fn clamped(degree: usize, inner: &[f64]) -> Vec<f64> {
    let mut knots = vec![0.0; degree + 1];
    knots.extend(inner);
    knots.extend(std::iter::repeat_n(1.0, degree + 1));
    knots
}

fn even(spans: usize) -> Vec<f64> {
    (1..spans).map(|i| i as f64 / spans as f64).collect()
}

impl Way {
    /// A spline that goes through the places of `at`.
    fn through(
        at: &dyn Fn(f64) -> Place,
        degree: usize,
        knots: Vec<f64>,
    ) -> Result<Self, GeomError> {
        let n = knots.len() - degree - 1;
        let (mut matrix, mut rows) = (vec![0.0; n * n], Vec::with_capacity(12 * n));
        for i in 0..n {
            let t: f64 = knots[i + 1..=i + degree].iter().sum::<f64>() / degree as f64;
            let span = find_knot_span(n, degree, t, &knots);
            let basis = bspline_basis_derivs_stack(span, t, degree, &knots)[0];
            matrix[i * n + span - degree..=i * n + span].copy_from_slice(&basis[..=degree]);
            rows.extend(at(t).iter().flat_map(|p| [p.x, p.y, p.z]));
        }
        let solved = solve_interpolation(n, 12, &matrix, &rows)?;
        let control = (solved.as_chunks::<12>().0.iter())
            .map(|c| [0, 3, 6, 9].map(|k| DVec3::new(c[k], c[k + 1], c[k + 2])))
            .collect();
        Ok(Self {
            degree,
            knots,
            control,
            deviation: 0.0,
        })
    }

    fn at(&self, t: f64) -> Place {
        let span = find_knot_span(self.control.len(), self.degree, t, &self.knots);
        let basis = bspline_basis_derivs_stack(span, t, self.degree, &self.knots)[0];
        let mut out = [DVec3::ZERO; 4];
        for (k, b) in basis.iter().enumerate().take(self.degree + 1) {
            for (o, c) in out.iter_mut().zip(&self.control[span - self.degree + k]) {
                *o += *c * *b;
            }
        }
        out
    }

    /// The spans with what a carried point is off in each of them.
    fn misses(&self, at: &dyn Fn(f64) -> Place, reach: [f64; 3]) -> Vec<(f64, f64, f64)> {
        let spans = self.knots.windows(2).filter(|w| w[1] - w[0] > 1e-12);
        spans
            .map(|w| {
                let off = (1..8).map(|k| {
                    let t = w[0] + (w[1] - w[0]) * f64::from(k) / 8.0;
                    let (is, should) = (self.at(t), at(t));
                    let d = |k: usize| (is[k] - should[k]).length();
                    d(0) + d(1) * reach[0] + d(2) * reach[1] + d(3) * reach[2]
                });
                (w[0], w[1], off.fold(0.0, f64::max))
            })
            .collect()
    }

    /// The lightest spline that stays within `tolerance` of `at`, for points up to `reach` away in
    /// each direction. `like` has the degree and the inner knots of what the places go along.
    pub(crate) fn fit(
        at: &dyn Fn(f64) -> Place,
        like: (usize, &[f64]),
        reach: [f64; 3],
        tolerance: f64,
    ) -> Result<Self, GeomError> {
        let worst = |way: &Self| {
            let misses = way.misses(at, reach).into_iter();
            misses.map(|m| m.2).fold(0.0, f64::max)
        };
        let mut tries = vec![(1, Vec::new())];
        let light = (1..=4).flat_map(|spans| [(3, even(spans)), (5, even(spans))]);
        tries.extend(light);
        tries.push((like.0, like.1.to_vec()));
        tries.sort_by_key(|(degree, inner)| degree + inner.len());
        for (degree, inner) in tries {
            let mut way = Self::through(at, degree, clamped(degree, &inner))?;
            way.deviation = worst(&way);
            if way.deviation <= tolerance {
                return Ok(way);
            }
        }
        // More of them only where they are needed.
        let ways = [3, 5].map(|degree| {
            let mut inner = like.1.to_vec();
            inner.dedup_by(|a, b| (*a - *b).abs() < 1e-9);
            loop {
                let mut way = Self::through(at, degree, clamped(degree, &inner))?;
                let misses = way.misses(at, reach);
                way.deviation = misses.iter().map(|m| m.2).fold(0.0, f64::max);
                let more = (misses.iter())
                    .filter(|m| m.2 > tolerance && m.1 - m.0 > 1e-4)
                    .map(|m| 0.5 * (m.0 + m.1));
                let before = inner.len();
                inner.extend(more);
                if inner.len() == before || before >= MOST_SPANS {
                    return Ok(way);
                }
                inner.sort_by(f64::total_cmp);
            }
        });
        let [cubic, higher]: [Result<Self, GeomError>; 2] = ways;
        let (cubic, higher) = (cubic?, higher?);
        let rank = |w: &Self| (w.deviation > tolerance, w.control.len());
        Ok(if rank(&higher) < rank(&cubic) {
            higher
        } else {
            cubic
        })
    }

    /// The curve of the middles of the places.
    pub(crate) fn middles(&self) -> Result<NurbsCurve, GeomError> {
        let points: Vec<DVec3> = self.control.iter().map(|c| c[0]).collect();
        let weights = vec![1.0; points.len()];
        NurbsCurve::new(self.degree, self.knots.clone(), &points, &weights)
    }

    /// The surface of a curve whose points say how far it goes in each direction of the places.
    pub(crate) fn carry(&self, curve: &NurbsCurve) -> Result<NurbsSurface, GeomError> {
        let n = curve.control_points_hom().len() * self.control.len();
        let (mut points, mut weights) = (Vec::with_capacity(n), Vec::with_capacity(n));
        for h in curve.control_points_hom() {
            let p = h.truncate() / h.w;
            for [o, x, y, z] in &self.control {
                points.push(*o + *x * p.x + *y * p.y + *z * p.z);
                weights.push(h.w);
            }
        }
        NurbsSurface::new(
            curve.degree(),
            self.degree,
            curve.knots().to_vec(),
            self.knots.clone(),
            curve.control_points_hom().len(),
            self.control.len(),
            &points,
            &weights,
        )
    }
}
