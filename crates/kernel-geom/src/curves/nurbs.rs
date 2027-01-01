//! NURBS curves.

use kernel_math::{
    DVec3, DVec4, Interval, IntervalBox3, MAX_BEZIER_DEGREE, bspline_basis_derivs,
    bspline_basis_derivs_stack, find_knot_span, rational_curve_derivs,
};

use crate::curves::bezier::BezierCurve;
use crate::traits::{CurveEval, GeomError, ParametricCurve};

/// General rational Non-Uniform B-Spline (NURBS) curve.
/// Control points are stored in homogeneous weighted form `(w*x, w*y, w*z, w)`.
#[derive(Debug, Clone, PartialEq)]
pub struct NurbsCurve {
    pub(super) degree: usize,
    pub(super) knots: Vec<f64>,
    pub(super) ctrl_hom: Vec<DVec4>,
}

impl NurbsCurve {
    /// Creates a NURBS curve from Euclidean control points, positive weights, and knot vector.
    #[allow(clippy::too_many_arguments)]
    pub fn new(
        degree: usize,
        knots: Vec<f64>,
        points: &[DVec3],
        weights: &[f64],
    ) -> Result<Self, GeomError> {
        if degree == 0 {
            return Err(GeomError::InvalidDegree(0, 32));
        }
        if points.len() != weights.len() || points.len() <= degree {
            return Err(GeomError::GridMismatch {
                expected: points.len(),
                actual: weights.len(),
            });
        }
        let expected_knots = points.len() + degree + 1;
        if knots.len() != expected_knots {
            return Err(GeomError::InvalidKnotVectorLength {
                expected: expected_knots,
                actual: knots.len(),
            });
        }
        if knots.windows(2).any(|w| w[1] < w[0]) {
            return Err(GeomError::NonMonotonicKnots);
        }
        if weights.iter().any(|&w| w <= 0.0 || !w.is_finite()) {
            return Err(GeomError::NonPositiveWeight);
        }
        let ctrl_hom = points
            .iter()
            .zip(weights.iter())
            .map(|(&p, &w)| DVec4::new(p.x * w, p.y * w, p.z * w, w))
            .collect();
        Ok(Self {
            degree,
            knots,
            ctrl_hom,
        })
    }

    /// Creates a clamped single-span NURBS curve from a `BezierCurve`.
    pub fn from_bezier(bezier: &BezierCurve) -> Self {
        let p = bezier.degree();
        let mut knots = vec![0.0; p + 1];
        knots.extend(std::iter::repeat_n(1.0, p + 1));
        let ctrl_hom = bezier
            .control_points()
            .iter()
            .map(|&pt| DVec4::new(pt.x, pt.y, pt.z, 1.0))
            .collect();
        Self {
            degree: p,
            knots,
            ctrl_hom,
        }
    }

    #[inline]
    pub fn degree(&self) -> usize {
        self.degree
    }

    #[inline]
    pub fn knots(&self) -> &[f64] {
        &self.knots
    }

    #[inline]
    pub fn control_points_hom(&self) -> &[DVec4] {
        &self.ctrl_hom
    }

    #[inline]
    pub fn control_points_hom_mut(&mut self) -> &mut [DVec4] {
        &mut self.ctrl_hom
    }

    /// Reverses the curve direction while preserving its exact 3D shape and domain `[u_min, u_max]`.
    pub fn reverse(&self) -> Self {
        let (u_min, u_max) = self.domain();
        let sum = u_min + u_max;
        let knots: Vec<f64> = self.knots.iter().rev().map(|&k| sum - k).collect();
        let ctrl_hom: Vec<DVec4> = self.ctrl_hom.iter().rev().copied().collect();
        Self {
            degree: self.degree,
            knots,
            ctrl_hom,
        }
    }

    /// Computes accurate curve arc length via composite 3-point Gauss–Legendre quadrature, with
    /// at least `intervals` steps. No step goes across a knot, where the speed may jump.
    pub fn arc_length(&self, intervals: usize) -> f64 {
        let (t0, t1) = self.domain();
        let n = intervals.max(8) as f64;
        // 3-point Gauss-Legendre nodes & weights on [-1, 1]
        const NODES: [f64; 3] = [-0.774_596_669_241_483_4, 0.0, 0.774_596_669_241_483_4];
        const WEIGHTS: [f64; 3] = [5.0 / 9.0, 8.0 / 9.0, 5.0 / 9.0];
        let mut total = 0.0;
        for span in self.knots[self.degree..=self.ctrl_hom.len()].windows(2) {
            let width = span[1] - span[0];
            if width <= 0.0 {
                continue;
            }
            let steps = (n * width / (t1 - t0)).ceil().max(1.0);
            let half = 0.5 * width / steps;
            for i in 0..steps as usize {
                let mid = span[0] + (2 * i + 1) as f64 * half;
                for (&xi, &w) in NODES.iter().zip(WEIGHTS.iter()) {
                    total += half * w * self.evaluate(mid + half * xi).d1.length();
                }
            }
        }
        total
    }

    /// Projects a 3D point onto the curve via coarse search + damped Newton–Raphson refinement.
    /// Returns `(best_t, closest_point, distance)`.
    pub fn closest_point(&self, query: DVec3) -> (f64, DVec3, f64) {
        let (t0, t1) = self.domain();
        let coarse = (self.ctrl_hom.len() * 8).clamp(32, 256);
        let mut best_t = t0;
        let mut best_pt = self.evaluate(t0).point;
        let mut best_d2 = (best_pt - query).length_squared();
        for i in 1..=coarse {
            let t = t0 + (t1 - t0) * (i as f64) / (coarse as f64);
            let p = self.evaluate(t).point;
            let d2 = (p - query).length_squared();
            if d2 < best_d2 {
                best_d2 = d2;
                best_t = t;
                best_pt = p;
            }
        }
        let mut t = best_t;
        for _ in 0..12 {
            let ev = self.evaluate(t);
            let diff = ev.point - query;
            let f = diff.dot(ev.d1);
            let df = ev.d1.length_squared() + diff.dot(ev.d2);
            if df.abs() < 1e-14 {
                break;
            }
            let step = (f / df).clamp(-0.15 * (t1 - t0), 0.15 * (t1 - t0));
            let t_next = (t - step).clamp(t0, t1);
            let ev_next = self.evaluate(t_next);
            let d2_next = (ev_next.point - query).length_squared();
            if d2_next <= best_d2 + 1e-15 {
                t = t_next;
                if d2_next < best_d2 {
                    best_d2 = d2_next;
                    best_t = t_next;
                    best_pt = ev_next.point;
                }
                if step.abs() < 1e-12 * (t1 - t0).max(1.0) {
                    break;
                }
            } else {
                break;
            }
        }
        (best_t, best_pt, best_d2.sqrt())
    }
}

impl ParametricCurve for NurbsCurve {
    #[inline]
    fn domain(&self) -> (f64, f64) {
        (self.knots[self.degree], self.knots[self.ctrl_hom.len()])
    }

    fn evaluate(&self, t: f64) -> CurveEval {
        let span = find_knot_span(self.ctrl_hom.len(), self.degree, t, &self.knots);
        let mut hom = [DVec4::ZERO; 4];
        if self.degree <= MAX_BEZIER_DEGREE {
            let ders = bspline_basis_derivs_stack(span, t, self.degree, &self.knots);
            for k in 0..4 {
                let mut acc = DVec4::ZERO;
                for j in 0..=self.degree {
                    acc += ders[k][j] * self.ctrl_hom[span - self.degree + j];
                }
                hom[k] = acc;
            }
        } else {
            let ders = bspline_basis_derivs(span, t, self.degree, 3, &self.knots);
            for k in 0..4 {
                let mut acc = DVec4::ZERO;
                for j in 0..=self.degree {
                    acc += ders[k][j] * self.ctrl_hom[span - self.degree + j];
                }
                hom[k] = acc;
            }
        }
        let c = rational_curve_derivs(hom);
        CurveEval {
            point: c[0],
            d1: c[1],
            d2: c[2],
            d3: c[3],
        }
    }

    fn bounding_box(&self) -> IntervalBox3 {
        let pts: Vec<DVec3> = self.ctrl_hom.iter().map(|h| h.truncate() / h.w).collect();
        IntervalBox3::from_points(&pts)
    }

    fn sub_bounding_box(&self, t: Interval) -> IntervalBox3 {
        let sub = self.sub_curve(t.min, t.max);
        let bb = sub.bounding_box();
        let scale = bb.max().length().max(bb.min().length()).max(1.0);
        bb.inflate(64.0 * f64::EPSILON * scale)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::surfaces::nurbs::NurbsSurface;
    use crate::traits::ParametricSurface;

    #[test]
    fn nurbs_exact_quarter_circle_and_knot_insertion() {
        let w = std::f64::consts::FRAC_1_SQRT_2;
        let arc = NurbsCurve::new(
            2,
            vec![0.0, 0.0, 0.0, 1.0, 1.0, 1.0],
            &[
                DVec3::new(1.0, 0.0, 0.0),
                DVec3::new(1.0, 1.0, 0.0),
                DVec3::new(0.0, 1.0, 0.0),
            ],
            &[1.0, w, 1.0],
        )
        .unwrap();

        let refined = arc.insert_knot(0.5).unwrap();
        for k in 0..=10 {
            let t = k as f64 / 10.0;
            let e1 = arc.evaluate(t);
            let e2 = refined.evaluate(t);
            assert!((e1.point.length() - 1.0).abs() < 1e-12);
            assert!((e1.point - e2.point).length() < 1e-12);
            assert!((e1.d1 - e2.d1).length() < 1e-11);
            assert!((e1.d2 - e2.d2).length() < 1e-10);
        }
    }

    #[test]
    fn nurbs_curve_reverse_split_arc_length_closest_point_and_surface_reverse_exact() {
        let w = std::f64::consts::FRAC_1_SQRT_2;
        let r = 2.0;
        let arc = NurbsCurve::new(
            2,
            vec![0.0, 0.0, 0.0, 1.0, 1.0, 1.0],
            &[
                DVec3::new(r, 0.0, 0.0),
                DVec3::new(r, r, 0.0),
                DVec3::new(0.0, r, 0.0),
            ],
            &[1.0, w, 1.0],
        )
        .unwrap();

        // Exact arc length of quarter circle radius 2 is pi
        let len = arc.arc_length(32);
        assert!(
            (len - std::f64::consts::PI).abs() < 1e-6,
            "arc_length expected pi, got {len}"
        );

        // Reverse reproduces curve identically in reversed direction
        let rev = arc.reverse();
        for k in 0..=10 {
            let t = k as f64 / 10.0;
            let p1 = arc.evaluate(t).point;
            let p2 = rev.evaluate(1.0 - t).point;
            assert!((p1 - p2).length() < 1e-12);
        }

        // Split at u = 0.35 preserves exact points & total arc length
        let (left, right) = arc.split(0.35).unwrap();
        for k in 0..=5 {
            let t = 0.35 * (k as f64) / 5.0;
            assert!((arc.evaluate(t).point - left.evaluate(t).point).length() < 1e-12);
        }
        for k in 0..=5 {
            let t = 0.35 + 0.65 * (k as f64) / 5.0;
            assert!((arc.evaluate(t).point - right.evaluate(t).point).length() < 1e-12);
        }
        let sum_len = left.arc_length(24) + right.arc_length(24);
        assert!((sum_len - len).abs() < 1e-6);

        // Closest point from (3, 3, 0) must land on 45° midpoint (sqrt(2), sqrt(2), 0)
        let (_, cp, dist) = arc.closest_point(DVec3::new(3.0, 3.0, 0.0));
        let expected = DVec3::new(std::f64::consts::SQRT_2, std::f64::consts::SQRT_2, 0.0);
        assert!((cp - expected).length() < 1e-8);
        assert!((dist - (DVec3::new(3.0, 3.0, 0.0) - expected).length()).abs() < 1e-8);

        // Surface reverse_u preserves exact shape and flips normal
        let pts = vec![
            DVec3::new(0.0, 0.0, 0.0),
            DVec3::new(0.0, 2.0, 0.0),
            DVec3::new(3.0, 0.0, 0.5),
            DVec3::new(3.0, 2.0, 0.5),
        ];
        let surf = NurbsSurface::new(
            1,
            1,
            vec![0.0, 0.0, 1.0, 1.0],
            vec![0.0, 0.0, 1.0, 1.0],
            2,
            2,
            &pts,
            &[1.0; 4],
        )
        .unwrap();
        let surf_rev = surf.reverse_u();
        let e1 = surf.evaluate(0.25, 0.5);
        let e2 = surf_rev.evaluate(0.75, 0.5);
        assert!((e1.point - e2.point).length() < 1e-12);
        assert!(e1.normal().unwrap().dot(e2.normal().unwrap()) < -0.999999);
    }
}
