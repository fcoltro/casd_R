//! Interpolation along the rail.

use kernel_geom::{NurbsCurve, ParametricCurve};
use kernel_math::{DVec3, DVec4, bspline_basis_derivs_stack, find_knot_span, solve_dense};

use crate::error::FilletError;

/// Splines of one degree on `[0, 1]`, optionally periodic. Their spans are uniform, unless they
/// have `stops`.
#[derive(Debug, Clone)]
pub(crate) struct RailSpace {
    pub(super) deg: usize,
    pub(super) spans: usize,
    closed: bool,
    /// The knots inside, each with how often it is there.
    stops: Vec<(f64, usize)>,
}

impl RailSpace {
    /// Spaces that are only as smooth as surfaces of degree three at `breaks`, in order.
    pub fn with_breaks(closed: bool, max_spans: usize, breaks: &[f64]) -> Vec<Self> {
        const DEG: usize = 5;
        if breaks.is_empty() {
            return Self::candidates(closed, max_spans);
        }
        let mut ends = vec![0.0];
        ends.extend(breaks);
        ends.push(1.0);
        let with = |even: usize| {
            let mut stops = Vec::new();
            for w in ends.windows(2) {
                if w[0] > 0.0 {
                    stops.push((w[0], DEG - 2));
                }
                let parts = ((w[1] - w[0]) * even as f64).ceil().max(1.0);
                let inner = (1..parts as usize).map(|k| k as f64 / parts);
                stops.extend(inner.map(|f| (w[0] + (w[1] - w[0]) * f, 1)));
            }
            Self {
                deg: DEG,
                spans: stops.iter().map(|s| s.1).sum::<usize>() + 1,
                closed,
                stops,
            }
        };
        let mut all: Vec<Self> = [6, 12, 24, 48, 64, 96, 128]
            .into_iter()
            .filter(|n| *n <= max_spans.max(6))
            .map(with)
            .collect();
        all.dedup_by_key(|s| s.spans);
        all
    }

    /// Spaces to try in order. Single spans come first, so a blend is no heavier than it has to be.
    pub fn candidates(closed: bool, max_spans: usize) -> Vec<Self> {
        let space = |deg, spans| Self {
            deg,
            spans,
            closed,
            stops: Vec::new(),
        };
        let (mut out, first) = if closed {
            (Vec::new(), 6)
        } else {
            (vec![space(1, 1), space(3, 1), space(5, 1), space(7, 1)], 2)
        };
        let mut spans = first;
        while spans < max_spans {
            out.push(space(5, spans));
            // Beyond some size each step is large, so that one in between can save many points.
            spans = match spans {
                48 => 64,
                64 => 96,
                _ => 2 * spans,
            };
        }
        if closed || max_spans > 1 {
            out.push(space(5, max_spans.max(first)));
        }
        out
    }

    pub(super) fn knots(&self) -> Vec<f64> {
        let mut k = vec![0.0; self.deg];
        if !self.stops.is_empty() {
            k.push(0.0);
            k.extend(
                self.stops
                    .iter()
                    .flat_map(|(t, n)| std::iter::repeat_n(*t, *n)),
            );
            k.extend(vec![1.0; self.deg + 1]);
            return k;
        }
        k.extend((0..=self.spans).map(|i| i as f64 / self.spans as f64));
        k.extend(std::iter::repeat_n(1.0, self.deg));
        k
    }

    fn greville(&self, knots: &[f64]) -> Vec<f64> {
        (0..self.spans + self.deg)
            .map(|i| knots[i + 1..=i + self.deg].iter().sum::<f64>() / self.deg as f64)
            .collect()
    }

    /// Rail parameters at which the spline is made exact.
    pub(super) fn sites(&self) -> Vec<f64> {
        if self.closed && self.stops.is_empty() {
            (0..self.spans)
                .map(|i| i as f64 / self.spans as f64)
                .collect()
        } else {
            self.greville(&self.knots())
        }
    }

    /// Control points `[row][column]` of the spline through `values[site][row]`.
    pub(super) fn interpolate(&self, values: &[Vec<DVec4>]) -> Option<Vec<Vec<DVec4>>> {
        if !self.closed || !self.stops.is_empty() {
            return self.interpolate_open(values);
        }
        // Interpolate with the periodic basis, then express the same piecewise polynomial on the
        // clamped knots: it lies in that space, so interpolating it there is exact.
        let (n, p, rows) = (self.spans, self.deg, values[0].len());
        let knots: Vec<f64> = (0..=n + 2 * p)
            .map(|i| (i as f64 - p as f64) / n as f64)
            .collect();
        let mut a = vec![0.0; n * n];
        for j in 0..n {
            let b = bspline_basis_derivs_stack(j + p, knots[j + p], p, &knots);
            for (r, x) in b[0].iter().enumerate().take(p + 1) {
                a[j * n + (j + r) % n] += x;
            }
        }
        let mut rhs: Vec<f64> = values
            .iter()
            .flatten()
            .flat_map(|q| [q.x, q.y, q.z, q.w])
            .collect();
        if !solve_dense(n, &mut a, &mut rhs, 4 * rows, 1e-300) {
            return None;
        }
        let resampled: Vec<Vec<DVec4>> = self
            .greville(&self.knots())
            .into_iter()
            .map(|t| {
                let s = ((t * n as f64) as usize).min(n - 1);
                let b = bspline_basis_derivs_stack(s + p, t, p, &knots);
                (0..rows)
                    .map(|row| {
                        (0..=p).fold(DVec4::ZERO, |acc, r| {
                            let at = ((s + r) % n) * 4 * rows + 4 * row;
                            acc + b[0][r]
                                * DVec4::new(rhs[at], rhs[at + 1], rhs[at + 2], rhs[at + 3])
                        })
                    })
                    .collect()
            })
            .collect();
        self.interpolate_open(&resampled)
    }

    fn interpolate_open(&self, values: &[Vec<DVec4>]) -> Option<Vec<Vec<DVec4>>> {
        let (n, p, rows) = (self.spans + self.deg, self.deg, values[0].len());
        let knots = self.knots();
        let mut a = vec![0.0; n * n];
        let mut row = |j: usize, t: f64, order: usize, sign: f64| {
            let s = find_knot_span(n, p, t, &knots);
            let b = bspline_basis_derivs_stack(s, t, p, &knots);
            for (r, x) in b[order].iter().enumerate().take(p + 1) {
                a[j * n + s - p + r] += sign * x;
            }
        };
        // A closed one goes on in the same way instead of keeping to the sites next to its ends.
        let joined = self.closed && !self.stops.is_empty();
        let goes_on = |j: usize| match j {
            1 if joined => Some(1),
            _ if joined && j + 2 == n => Some(2),
            _ => None,
        };
        for (j, t) in self.greville(&knots).into_iter().enumerate() {
            match goes_on(j) {
                Some(order) => {
                    row(j, 0.0, order, 1.0);
                    row(j, 1.0, order, -1.0);
                }
                None => row(j, t, 0, 1.0),
            }
        }
        let mut x: Vec<f64> = (values.iter().enumerate())
            .flat_map(|(j, v)| {
                let on = if goes_on(j).is_some() { 0.0 } else { 1.0 };
                v.iter()
                    .flat_map(move |q| [q.x, q.y, q.z, q.w].map(|c| c * on))
            })
            .collect();
        if !solve_dense(n, &mut a, &mut x, 4 * rows, 1e-300) {
            return None;
        }
        Some(
            (0..rows)
                .map(|row| {
                    (0..n)
                        .map(|j| {
                            let at = j * 4 * rows + 4 * row;
                            DVec4::new(x[at], x[at + 1], x[at + 2], x[at + 3])
                        })
                        .collect()
                })
                .collect(),
        )
    }

    /// Check parameters, which fall between the interpolation sites.
    pub fn checks(&self) -> Vec<f64> {
        let n = (4 * self.spans).max(64);
        (0..=n).map(|i| i as f64 / n as f64).collect()
    }
}

/// Homogeneous control point.
pub(crate) fn lift(p: DVec3, w: f64) -> DVec4 {
    DVec4::new(p.x * w, p.y * w, p.z * w, w)
}

pub(super) fn split_weights(ctrl: &[Vec<DVec4>]) -> (Vec<DVec3>, Vec<f64>) {
    ctrl.iter()
        .flatten()
        .map(|h| (h.truncate() / h.w, h.w))
        .unzip()
}

/// Interpolates points given at any parameter in `[0, 1]` to within `tol`. The flag says whether the
/// tolerance was met.
pub(crate) fn fit_curve(
    point: &dyn Fn(f64) -> Result<DVec3, FilletError>,
    closed: bool,
    tol: f64,
    max_spans: usize,
) -> Result<(NurbsCurve, bool), FilletError> {
    let mut best: Option<(NurbsCurve, f64)> = None;
    for space in RailSpace::candidates(closed, max_spans) {
        let values = space
            .sites()
            .into_iter()
            .map(|t| Ok(vec![lift(point(t)?, 1.0)]))
            .collect::<Result<Vec<_>, FilletError>>()?;
        let Some(ctrl) = space.interpolate(&values) else {
            continue;
        };
        let (points, weights) = split_weights(&ctrl);
        let curve = NurbsCurve::new(space.deg, space.knots(), &points, &weights)?;
        let mut err = 0.0_f64;
        for t in space.checks() {
            err = err.max((curve.evaluate(t).point - point(t)?).length());
        }
        if best.as_ref().is_none_or(|b| err < b.1) {
            best = Some((curve, err));
        }
        if err <= tol {
            break;
        }
    }
    best.map(|(c, e)| (c, e <= tol))
        .ok_or(FilletError::InvalidParameter("rail could not be fitted"))
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn periodic_interpolation_closes_smoothly() {
        let circle = |t: f64| {
            let a = std::f64::consts::TAU * t;
            Ok(DVec3::new(a.cos(), a.sin(), (2.0 * a).sin()))
        };
        let (c, ok) = fit_curve(&circle, true, 1e-7, 64).unwrap();
        assert!(ok);
        let (a, b) = (c.evaluate(0.0), c.evaluate(1.0));
        assert!((a.point - b.point).length() < 1e-12);
        assert!((a.d1 - b.d1).length() < 1e-9);
        assert!((a.d2 - b.d2).length() < 1e-6);
    }
}
