//! Bézier curves of one span.

use kernel_math::{
    DVec3, Interval, IntervalBox3, MAX_BEZIER_DEGREE, bernstein_all_derivs, bernstein_values,
    solve_dense,
};

use crate::curves::nurbs::NurbsCurve;
use crate::traits::{CurveEval, GeomError, ParametricCurve};

/// Endpoint selector for a parametric curve.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub enum CurveEnd {
    Start,
    End,
}

/// First-class Class-A Single-Span Bézier curve (non-rational, Degree 1..=11).
#[derive(Debug, Clone, PartialEq)]
pub struct BezierCurve {
    pub(crate) control_points: Vec<DVec3>,
}

impl BezierCurve {
    /// Creates a new single-span Bézier curve from `degree + 1` control points.
    pub fn new(control_points: Vec<DVec3>) -> Result<Self, GeomError> {
        if control_points.len() < 2 || control_points.len() - 1 > MAX_BEZIER_DEGREE {
            return Err(GeomError::InvalidDegree(
                control_points.len().saturating_sub(1),
                MAX_BEZIER_DEGREE,
            ));
        }
        Ok(Self { control_points })
    }

    /// The curve of the lowest degree from 3 up that follows another one as closely as `tolerance`,
    /// or the closest one there is, and how far it is off.
    pub fn following<C: ParametricCurve>(
        curve: &C,
        tolerance: f64,
    ) -> Result<(Self, f64), GeomError> {
        const CHECKS: u32 = 128;
        let (t0, t1) = curve.domain();
        let on = |t: f64| curve.evaluate(t0 + (t1 - t0) * t).point;
        let mut best: Option<(Self, f64)> = None;
        for degree in 3..=MAX_BEZIER_DEGREE {
            // Through points that lie closer together at the ends, so that it does not swing.
            let n = degree + 1;
            let (mut a, mut b) = (Vec::with_capacity(n * n), Vec::with_capacity(3 * n));
            for k in 0..n {
                let t = 0.5 - 0.5 * (std::f64::consts::PI * k as f64 / degree as f64).cos();
                a.extend_from_slice(&bernstein_values(degree, t)[..n]);
                let p = on(t);
                b.extend([p.x, p.y, p.z]);
            }
            if !solve_dense(n, &mut a, &mut b, 3, 1e-14) {
                break;
            }
            let points = b.chunks(3).map(|p| DVec3::new(p[0], p[1], p[2])).collect();
            let found = Self::new(points)?;
            let off = (0..=CHECKS)
                .map(|k| f64::from(k) / f64::from(CHECKS))
                .map(|t| (found.evaluate(t).point - on(t)).length())
                .fold(0.0, f64::max);
            if best.as_ref().is_none_or(|b| off < b.1) {
                best = Some((found, off));
            }
            if off <= tolerance {
                break;
            }
        }
        best.ok_or(GeomError::InvalidParameter("no curve follows this one"))
    }

    #[inline]
    pub fn degree(&self) -> usize {
        self.control_points.len() - 1
    }

    #[inline]
    pub fn control_points(&self) -> &[DVec3] {
        &self.control_points
    }

    #[inline]
    pub fn control_points_mut(&mut self) -> &mut [DVec3] {
        &mut self.control_points
    }

    /// Reverses the curve parameterization (`t -> 1 - t`).
    pub fn reversed(&self) -> Self {
        let mut pts = self.control_points.clone();
        pts.reverse();
        Self {
            control_points: pts,
        }
    }

    /// Exact degree elevation by +1 (preserves geometry identically).
    pub fn elevate_degree(&self) -> Result<Self, GeomError> {
        let n = self.degree();
        if n >= MAX_BEZIER_DEGREE {
            return Err(GeomError::InvalidDegree(n + 1, MAX_BEZIER_DEGREE));
        }
        let mut next = Vec::with_capacity(n + 2);
        next.push(self.control_points[0]);
        for i in 1..=n {
            let alpha = (i as f64) / ((n + 1) as f64);
            let p = alpha * self.control_points[i - 1] + (1.0 - alpha) * self.control_points[i];
            next.push(p);
        }
        next.push(self.control_points[n]);
        Ok(Self {
            control_points: next,
        })
    }

    /// Elevates the curve degree until it reaches `target_degree`.
    pub fn elevate_to(&self, target_degree: usize) -> Result<Self, GeomError> {
        if target_degree < self.degree() || target_degree > MAX_BEZIER_DEGREE {
            return Err(GeomError::InvalidDegree(target_degree, MAX_BEZIER_DEGREE));
        }
        let mut c = self.clone();
        while c.degree() < target_degree {
            c = c.elevate_degree()?;
        }
        Ok(c)
    }

    /// Exact de Casteljau subdivision at `t in (0, 1)`.
    pub fn split(&self, t: f64) -> (Self, Self) {
        let n = self.degree();
        let mut work = self.control_points.clone();
        let mut left = Vec::with_capacity(n + 1);
        let mut right = vec![DVec3::ZERO; n + 1];

        left.push(work[0]);
        right[n] = work[n];
        for r in 1..=n {
            for i in 0..=(n - r) {
                work[i] = (1.0 - t) * work[i] + t * work[i + 1];
            }
            left.push(work[0]);
            right[n - r] = work[n - r];
        }
        (
            Self {
                control_points: left,
            },
            Self {
                control_points: right,
            },
        )
    }

    /// Extracts the exact sub-curve on `[t0, t1] ⊆ [0, 1]` via de Casteljau subdivision.
    pub fn sub_curve(&self, t0: f64, t1: f64) -> Self {
        let a = t0.clamp(0.0, 1.0);
        let b = t1.clamp(0.0, 1.0);
        let (lo, hi) = if a <= b { (a, b) } else { (b, a) };
        if lo <= 0.0 && hi >= 1.0 {
            return self.clone();
        }
        if (hi - lo) <= 1e-15 {
            let p = self.evaluate(0.5 * (lo + hi)).point;
            return Self {
                control_points: vec![p; self.control_points.len()],
            };
        }
        let left = if hi < 1.0 {
            self.split(hi).0
        } else {
            self.clone()
        };
        if lo > 0.0 {
            left.split((lo / hi).clamp(0.0, 1.0)).1
        } else {
            left
        }
    }

    /// Converts this single-span Bézier curve into an equivalent clamped NURBS curve.
    pub fn to_nurbs(&self) -> NurbsCurve {
        NurbsCurve::from_bezier(self)
    }
}

impl ParametricCurve for BezierCurve {
    #[inline]
    fn domain(&self) -> (f64, f64) {
        (0.0, 1.0)
    }

    fn evaluate(&self, t: f64) -> CurveEval {
        let n = self.degree();
        let b = bernstein_all_derivs(n, t);
        let mut point = DVec3::ZERO;
        let mut d1 = DVec3::ZERO;
        let mut d2 = DVec3::ZERO;
        let mut d3 = DVec3::ZERO;
        for (i, &p) in self.control_points.iter().enumerate() {
            point += b[0][i] * p;
            d1 += b[1][i] * p;
            d2 += b[2][i] * p;
            d3 += b[3][i] * p;
        }
        CurveEval { point, d1, d2, d3 }
    }

    fn bounding_box(&self) -> IntervalBox3 {
        IntervalBox3::from_points(&self.control_points)
    }

    fn sub_bounding_box(&self, t: Interval) -> IntervalBox3 {
        let sub = self.sub_curve(t.min, t.max);
        let bb = IntervalBox3::from_points(&sub.control_points);
        let scale = bb.max().length().max(bb.min().length()).max(1.0);
        bb.inflate(64.0 * f64::EPSILON * scale)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn bezier_curve_elevation_and_split_invariance() {
        let c = BezierCurve::new(vec![
            DVec3::new(0.0, 0.0, 0.0),
            DVec3::new(1.0, 2.0, 0.5),
            DVec3::new(3.0, 1.5, -1.0),
            DVec3::new(5.0, 0.0, 0.2),
        ])
        .unwrap();

        let elevated = c.elevate_to(7).unwrap();
        for k in 0..=10 {
            let t = k as f64 / 10.0;
            let e1 = c.evaluate(t);
            let e2 = elevated.evaluate(t);
            assert!((e1.point - e2.point).length() < 1e-12);
            assert!((e1.d1 - e2.d1).length() < 1e-11);
            assert!((e1.d2 - e2.d2).length() < 1e-10);
            assert!((e1.d3 - e2.d3).length() < 1e-9);
        }

        let (left, right) = c.split(0.4);
        assert!((left.evaluate(1.0).point - c.evaluate(0.4).point).length() < 1e-12);
        assert!((right.evaluate(0.0).point - c.evaluate(0.4).point).length() < 1e-12);
    }
}
