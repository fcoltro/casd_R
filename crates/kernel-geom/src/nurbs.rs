use kernel_math::{
    DVec3, DVec4, IntervalBox3, MAX_BEZIER_DEGREE, bspline_basis_derivs,
    bspline_basis_derivs_stack, find_knot_span, rational_curve_derivs, rational_surface_derivs,
};

use crate::bezier::{BezierCurve, BezierSurface};
use crate::traits::{CurveEval, GeomError, ParametricCurve, ParametricSurface, SurfaceEval};

/// General rational Non-Uniform B-Spline (NURBS) curve.
/// Control points are stored in homogeneous weighted form `(w*x, w*y, w*z, w)`.
#[derive(Debug, Clone, PartialEq)]
pub struct NurbsCurve {
    degree: usize,
    knots: Vec<f64>,
    ctrl_hom: Vec<DVec4>,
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

    /// Boehm knot insertion: inserts knot `u` once without altering the curve geometry.
    pub fn insert_knot(&self, u: f64) -> Result<Self, GeomError> {
        let (u_min, u_max) = self.domain();
        if u < u_min || u > u_max {
            return Err(GeomError::InvalidParameter("knot outside curve domain"));
        }
        let p = self.degree;
        let existing_mult = self
            .knots
            .iter()
            .filter(|&&kv| (kv - u).abs() <= 1e-13)
            .count();
        if existing_mult >= p {
            return Err(GeomError::InvalidParameter(
                "inserting knot would exceed maximum multiplicity p",
            ));
        }
        let k = find_knot_span(self.ctrl_hom.len(), p, u, &self.knots);
        let n = self.ctrl_hom.len();

        let mut new_knots = Vec::with_capacity(self.knots.len() + 1);
        new_knots.extend_from_slice(&self.knots[..=k]);
        new_knots.push(u);
        new_knots.extend_from_slice(&self.knots[(k + 1)..]);

        let mut new_ctrl = vec![DVec4::ZERO; n + 1];
        for (i, slot) in new_ctrl.iter_mut().enumerate().take(k - p + 1) {
            *slot = self.ctrl_hom[i];
        }
        for i in (k - p + 1)..=k {
            let denom = self.knots[i + p] - self.knots[i];
            let alpha = if denom.abs() > 1e-15 {
                (u - self.knots[i]) / denom
            } else {
                0.0
            };
            new_ctrl[i] = alpha * self.ctrl_hom[i] + (1.0 - alpha) * self.ctrl_hom[i - 1];
        }
        new_ctrl[(k + 1)..=n].copy_from_slice(&self.ctrl_hom[k..n]);

        Ok(Self {
            degree: p,
            knots: new_knots,
            ctrl_hom: new_ctrl,
        })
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

    /// Exact curve splitting at interior parameter `u` via repeated Boehm knot insertion.
    /// Returns `(left, right)` sub-curves whose union reproduces `self` identically.
    pub fn split(&self, u: f64) -> Result<(Self, Self), GeomError> {
        let (u_min, u_max) = self.domain();
        if u <= u_min + 1e-12 || u >= u_max - 1e-12 {
            return Err(GeomError::InvalidParameter(
                "split parameter must lie strictly inside the curve domain",
            ));
        }
        let p = self.degree;
        let mut cur = self.clone();
        loop {
            let mult = cur
                .knots
                .iter()
                .filter(|&&kv| (kv - u).abs() <= 1e-12)
                .count();
            if mult >= p {
                break;
            }
            cur = cur.insert_knot(u)?;
        }
        let first_idx = cur
            .knots
            .iter()
            .position(|&kv| (kv - u).abs() <= 1e-12)
            .ok_or(GeomError::InvalidParameter("split knot missing after insertion"))?;
        if first_idx == 0 || first_idx + p > cur.knots.len() {
            return Err(GeomError::InvalidParameter("degenerate knot split index"));
        }

        let mut left_knots = Vec::with_capacity(first_idx + p + 1);
        left_knots.extend_from_slice(&cur.knots[..first_idx + p]);
        left_knots.push(u);
        let left_ctrl = cur.ctrl_hom[..first_idx].to_vec();

        let mut right_knots = Vec::with_capacity(cur.knots.len() - first_idx + 1);
        right_knots.push(u);
        right_knots.extend_from_slice(&cur.knots[first_idx..]);
        let right_ctrl = cur.ctrl_hom[(first_idx - 1)..].to_vec();

        Ok((
            Self {
                degree: p,
                knots: left_knots,
                ctrl_hom: left_ctrl,
            },
            Self {
                degree: p,
                knots: right_knots,
                ctrl_hom: right_ctrl,
            },
        ))
    }

    /// Computes accurate curve arc length via composite 3-point Gauss–Legendre quadrature.
    pub fn arc_length(&self, intervals: usize) -> f64 {
        let (t0, t1) = self.domain();
        let n = intervals.max(8);
        let dt = (t1 - t0) / (n as f64);
        // 3-point Gauss-Legendre nodes & weights on [-1, 1]
        const NODES: [f64; 3] = [-0.774_596_669_241_483_4, 0.0, 0.774_596_669_241_483_4];
        const WEIGHTS: [f64; 3] = [5.0 / 9.0, 8.0 / 9.0, 5.0 / 9.0];
        let mut total = 0.0;
        for i in 0..n {
            let a = t0 + (i as f64) * dt;
            let mid = a + 0.5 * dt;
            let half = 0.5 * dt;
            let mut seg = 0.0;
            for (&xi, &w) in NODES.iter().zip(WEIGHTS.iter()) {
                let t = (mid + half * xi).clamp(t0, t1);
                seg += w * self.evaluate(t).d1.length();
            }
            total += half * seg;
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
        (
            self.knots[self.degree],
            self.knots[self.ctrl_hom.len()],
        )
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
        let pts: Vec<DVec3> = self
            .ctrl_hom
            .iter()
            .map(|h| h.truncate() / h.w)
            .collect();
        IntervalBox3::from_points(&pts)
    }
}

/// General rational Non-Uniform B-Spline (NURBS) tensor-product surface.
#[derive(Debug, Clone, PartialEq)]
pub struct NurbsSurface {
    deg_u: usize,
    deg_v: usize,
    knots_u: Vec<f64>,
    knots_v: Vec<f64>,
    nu: usize,
    nv: usize,
    ctrl_hom: Vec<DVec4>,
}

impl NurbsSurface {
    #[allow(clippy::too_many_arguments)]
    pub fn new(
        deg_u: usize,
        deg_v: usize,
        knots_u: Vec<f64>,
        knots_v: Vec<f64>,
        nu: usize,
        nv: usize,
        points: &[DVec3],
        weights: &[f64],
    ) -> Result<Self, GeomError> {
        if deg_u == 0 || deg_v == 0 {
            return Err(GeomError::InvalidDegree(0, 32));
        }
        if nu <= deg_u || nv <= deg_v {
            return Err(GeomError::InvalidParameter(
                "control grid dimensions (nu, nv) must exceed (deg_u, deg_v)",
            ));
        }
        if points.len() != nu * nv || weights.len() != nu * nv {
            return Err(GeomError::GridMismatch {
                expected: nu * nv,
                actual: points.len(),
            });
        }
        if knots_u.len() != nu + deg_u + 1 {
            return Err(GeomError::InvalidKnotVectorLength {
                expected: nu + deg_u + 1,
                actual: knots_u.len(),
            });
        }
        if knots_v.len() != nv + deg_v + 1 {
            return Err(GeomError::InvalidKnotVectorLength {
                expected: nv + deg_v + 1,
                actual: knots_v.len(),
            });
        }
        if knots_u.windows(2).any(|w| w[1] < w[0]) || knots_v.windows(2).any(|w| w[1] < w[0]) {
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
            deg_u,
            deg_v,
            knots_u,
            knots_v,
            nu,
            nv,
            ctrl_hom,
        })
    }

    pub fn from_bezier(bezier: &BezierSurface) -> Self {
        let du = bezier.deg_u();
        let dv = bezier.deg_v();
        let mut knots_u = vec![0.0; du + 1];
        knots_u.extend(std::iter::repeat_n(1.0, du + 1));
        let mut knots_v = vec![0.0; dv + 1];
        knots_v.extend(std::iter::repeat_n(1.0, dv + 1));
        let ctrl_hom = bezier
            .grid()
            .iter()
            .map(|&p| DVec4::new(p.x, p.y, p.z, 1.0))
            .collect();
        Self {
            deg_u: du,
            deg_v: dv,
            knots_u,
            knots_v,
            nu: du + 1,
            nv: dv + 1,
            ctrl_hom,
        }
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
    pub fn nu(&self) -> usize {
        self.nu
    }

    #[inline]
    pub fn nv(&self) -> usize {
        self.nv
    }

    #[inline]
    pub fn knots_u(&self) -> &[f64] {
        &self.knots_u
    }

    #[inline]
    pub fn knots_v(&self) -> &[f64] {
        &self.knots_v
    }

    #[inline]
    pub fn control_points_hom(&self) -> &[DVec4] {
        &self.ctrl_hom
    }

    #[inline]
    pub fn control_points_hom_mut(&mut self) -> &mut [DVec4] {
        &mut self.ctrl_hom
    }

    #[inline]
    pub fn cp_hom(&self, i: usize, j: usize) -> DVec4 {
        self.ctrl_hom[i * self.nv + j]
    }

    /// Reverses the `u` parameter direction (flips surface orientation / outward normal `du × dv`).
    pub fn reverse_u(&self) -> Self {
        let (u0, u1) = self.domain_u();
        let sum = u0 + u1;
        let knots_u: Vec<f64> = self.knots_u.iter().rev().map(|&k| sum - k).collect();
        let mut ctrl_hom = vec![DVec4::ZERO; self.ctrl_hom.len()];
        for i in 0..self.nu {
            let src_i = self.nu - 1 - i;
            for j in 0..self.nv {
                ctrl_hom[i * self.nv + j] = self.ctrl_hom[src_i * self.nv + j];
            }
        }
        Self {
            deg_u: self.deg_u,
            deg_v: self.deg_v,
            knots_u,
            knots_v: self.knots_v.clone(),
            nu: self.nu,
            nv: self.nv,
            ctrl_hom,
        }
    }

    /// Reverses the `v` parameter direction (flips surface orientation / outward normal `du × dv`).
    pub fn reverse_v(&self) -> Self {
        let (v0, v1) = self.domain_v();
        let sum = v0 + v1;
        let knots_v: Vec<f64> = self.knots_v.iter().rev().map(|&k| sum - k).collect();
        let mut ctrl_hom = vec![DVec4::ZERO; self.ctrl_hom.len()];
        for i in 0..self.nu {
            for j in 0..self.nv {
                let src_j = self.nv - 1 - j;
                ctrl_hom[i * self.nv + j] = self.ctrl_hom[i * self.nv + src_j];
            }
        }
        Self {
            deg_u: self.deg_u,
            deg_v: self.deg_v,
            knots_u: self.knots_u.clone(),
            knots_v,
            nu: self.nu,
            nv: self.nv,
            ctrl_hom,
        }
    }
}

impl ParametricSurface for NurbsSurface {
    #[inline]
    fn domain_u(&self) -> (f64, f64) {
        (self.knots_u[self.deg_u], self.knots_u[self.nu])
    }

    #[inline]
    fn domain_v(&self) -> (f64, f64) {
        (self.knots_v[self.deg_v], self.knots_v[self.nv])
    }

    fn evaluate(&self, u: f64, v: f64) -> SurfaceEval {
        let span_u = find_knot_span(self.nu, self.deg_u, u, &self.knots_u);
        let span_v = find_knot_span(self.nv, self.deg_v, v, &self.knots_v);

        let mut hom = [[DVec4::ZERO; 4]; 4];
        if self.deg_u <= MAX_BEZIER_DEGREE && self.deg_v <= MAX_BEZIER_DEGREE {
            let nu_ders = bspline_basis_derivs_stack(span_u, u, self.deg_u, &self.knots_u);
            let nv_ders = bspline_basis_derivs_stack(span_v, v, self.deg_v, &self.knots_v);
            for (k, nu_row) in nu_ders.iter().enumerate() {
                for (l, nv_row) in nv_ders.iter().enumerate().take(4 - k) {
                    let mut acc = DVec4::ZERO;
                    for (r, &wu) in nu_row.iter().enumerate().take(self.deg_u + 1) {
                        let i = span_u - self.deg_u + r;
                        let mut inner = DVec4::ZERO;
                        for (s, &wv) in nv_row.iter().enumerate().take(self.deg_v + 1) {
                            let j = span_v - self.deg_v + s;
                            inner += wv * self.ctrl_hom[i * self.nv + j];
                        }
                        acc += wu * inner;
                    }
                    hom[k][l] = acc;
                }
            }
        } else {
            let nu_ders = bspline_basis_derivs(span_u, u, self.deg_u, 3, &self.knots_u);
            let nv_ders = bspline_basis_derivs(span_v, v, self.deg_v, 3, &self.knots_v);
            for (k, nu_row) in nu_ders.iter().enumerate().take(4) {
                for (l, nv_row) in nv_ders.iter().enumerate().take(4 - k) {
                    let mut acc = DVec4::ZERO;
                    for (r, &wu) in nu_row.iter().enumerate().take(self.deg_u + 1) {
                        let i = span_u - self.deg_u + r;
                        let mut inner = DVec4::ZERO;
                        for (s, &wv) in nv_row.iter().enumerate().take(self.deg_v + 1) {
                            let j = span_v - self.deg_v + s;
                            inner += wv * self.ctrl_hom[i * self.nv + j];
                        }
                        acc += wu * inner;
                    }
                    hom[k][l] = acc;
                }
            }
        }

        let s = rational_surface_derivs(&hom);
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
        let pts: Vec<DVec3> = self
            .ctrl_hom
            .iter()
            .map(|h| h.truncate() / h.w)
            .collect();
        IntervalBox3::from_points(&pts)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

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
