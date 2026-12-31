use kernel_math::{
    DVec3, DVec4, Interval, IntervalBox3, MAX_BEZIER_DEGREE, bspline_basis_derivs,
    bspline_basis_derivs_stack, find_knot_span, rational_curve_derivs, rational_surface_derivs,
};

use crate::bezier::{BezierCurve, BezierSurface};
use crate::traits::{
    CertifiedPatchBounds, CurveEval, GeomError, ParametricCurve, ParametricSurface, SurfaceEval,
};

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

    /// Computes a planar offset curve at signed distance `offset` along `normalize(plane_normal × tangent(t))`,
    /// returning a smooth clamped cubic B-spline `NurbsCurve` interpolating `samples` offset stations.
    pub fn offset_planar(
        &self,
        plane_normal: DVec3,
        offset: f64,
        samples: usize,
    ) -> Result<Self, GeomError> {
        if plane_normal.length_squared() < 1e-18 {
            return Err(GeomError::InvalidParameter("plane_normal cannot be zero"));
        }
        let n = plane_normal.normalize();
        let m = samples.max(4);
        let (t0, t1) = self.domain();
        let mut pts = Vec::with_capacity(m);
        for k in 0..m {
            let t = t0 + (t1 - t0) * (k as f64) / ((m - 1) as f64);
            let e = self.evaluate(t);
            let tang = if e.d1.length_squared() > 1e-18 {
                e.d1.normalize()
            } else {
                DVec3::X
            };
            let side = n.cross(tang);
            let dir = if side.length_squared() > 1e-18 {
                side.normalize()
            } else {
                DVec3::Y
            };
            pts.push(e.point + dir * offset);
        }

        let deg = 3.min(m - 1);
        let mut chord = vec![0.0_f64; m];
        for i in 1..m {
            chord[i] = chord[i - 1] + (pts[i] - pts[i - 1]).length().max(1e-9);
        }
        let total = chord[m - 1].max(1e-9);
        for c in &mut chord {
            *c /= total;
        }
        let mut knots = vec![0.0; deg + 1];
        for j in 1..(m - deg) {
            let sum: f64 = chord[j..(j + deg)].iter().sum();
            knots.push(sum / (deg as f64));
        }
        knots.extend(std::iter::repeat_n(1.0, deg + 1));

        let mut mat = vec![0.0_f64; m * m];
        for row in 0..m {
            let u = chord[row];
            let span = find_knot_span(m, deg, u, &knots);
            let basis = bspline_basis_derivs(span, u, deg, 0, &knots);
            for (r, &bval) in basis[0].iter().enumerate().take(deg + 1) {
                let col = span - deg + r;
                mat[row * m + col] = bval;
            }
        }
        let mut rhs_x: Vec<f64> = pts.iter().map(|p| p.x).collect();
        let mut rhs_y: Vec<f64> = pts.iter().map(|p| p.y).collect();
        let mut rhs_z: Vec<f64> = pts.iter().map(|p| p.z).collect();

        for col in 0..m {
            let mut piv = col;
            let mut best = mat[col * m + col].abs();
            for row in (col + 1)..m {
                let v = mat[row * m + col].abs();
                if v > best {
                    best = v;
                    piv = row;
                }
            }
            if best < 1e-14 {
                return Err(GeomError::InvalidParameter("singular offset interpolation matrix"));
            }
            if piv != col {
                for c in col..m {
                    mat.swap(col * m + c, piv * m + c);
                }
                rhs_x.swap(col, piv);
                rhs_y.swap(col, piv);
                rhs_z.swap(col, piv);
            }
            let diag = mat[col * m + col];
            for row in (col + 1)..m {
                let factor = mat[row * m + col] / diag;
                if factor.abs() < 1e-18 {
                    continue;
                }
                for c in col..m {
                    mat[row * m + c] -= factor * mat[col * m + c];
                }
                rhs_x[row] -= factor * rhs_x[col];
                rhs_y[row] -= factor * rhs_y[col];
                rhs_z[row] -= factor * rhs_z[col];
            }
        }
        let mut cx = vec![0.0; m];
        let mut cy = vec![0.0; m];
        let mut cz = vec![0.0; m];
        for row in (0..m).rev() {
            let mut sx = rhs_x[row];
            let mut sy = rhs_y[row];
            let mut sz = rhs_z[row];
            for c in (row + 1)..m {
                let a = mat[row * m + c];
                sx -= a * cx[c];
                sy -= a * cy[c];
                sz -= a * cz[c];
            }
            let diag = mat[row * m + row];
            cx[row] = sx / diag;
            cy[row] = sy / diag;
            cz[row] = sz / diag;
        }

        let ctrl: Vec<DVec3> = (0..m).map(|i| DVec3::new(cx[i], cy[i], cz[i])).collect();
        let wts = vec![1.0; m];
        Self::new(deg, knots, &ctrl, &wts)
    }

    /// Extracts the exact NURBS sub-curve on `[t0, t1]` via lossless Boehm knot insertion.
    pub fn sub_curve(&self, t0: f64, t1: f64) -> Self {
        let (d0, d1) = self.domain();
        let lo = t0.min(t1).clamp(d0, d1);
        let hi = t0.max(t1).clamp(d0, d1);
        let mut cur = self.clone();
        if hi < d1 - 1e-12
            && hi > d0 + 1e-12
            && let Ok((left, _)) = cur.split(hi)
        {
            cur = left;
        }
        let (c0, c1) = cur.domain();
        if lo > c0 + 1e-12
            && lo < c1 - 1e-12
            && let Ok((_, right)) = cur.split(lo)
        {
            cur = right;
        }
        cur
    }

    /// Exact degree-1 NURBS line segment from `start` to `end`.
    pub fn line(start: DVec3, end: DVec3) -> Result<Self, GeomError> {
        Self::new(1, vec![0.0, 0.0, 1.0, 1.0], &[start, end], &[1.0, 1.0])
    }

    /// Exact Alias-style rational quadratic conic section through `p0` and `p2` with tangent
    /// intersection `p1` and shoulder shape factor `rho ∈ (0, 1)` (`rho = 0.5` parabola,
    /// `< 0.5` ellipse, `> 0.5` hyperbola).
    pub fn conic(p0: DVec3, p1: DVec3, p2: DVec3, rho: f64) -> Result<Self, GeomError> {
        if !(rho > 0.0 && rho < 1.0 && rho.is_finite()) {
            return Err(GeomError::InvalidParameter(
                "conic rho must lie strictly in (0, 1)",
            ));
        }
        let w1 = rho / (1.0 - rho);
        Self::new(
            2,
            vec![0.0, 0.0, 0.0, 1.0, 1.0, 1.0],
            &[p0, p1, p2],
            &[1.0, w1, 1.0],
        )
    }

    /// Exact rational quadratic NURBS circular arc in `frame`'s XY plane (Piegl & Tiller A7.1).
    pub fn arc(
        frame: crate::analytic::Axis3,
        radius: f64,
        start_angle: f64,
        sweep_angle: f64,
    ) -> Result<Self, GeomError> {
        use std::f64::consts::{FRAC_PI_2, TAU};

        if !(radius > 0.0 && radius.is_finite()) {
            return Err(GeomError::InvalidParameter("arc radius must be positive"));
        }
        if !(sweep_angle.is_finite()
            && sweep_angle.abs() > 1e-12
            && sweep_angle.abs() <= TAU + 1e-12)
        {
            return Err(GeomError::InvalidParameter(
                "arc sweep_angle must lie in (0, 2π]",
            ));
        }

        let narcs = ((sweep_angle.abs() / FRAC_PI_2).ceil() as usize).clamp(1, 4);
        let dtheta = sweep_angle / (narcs as f64);
        let w1 = (0.5 * dtheta).cos();

        let mut pts = Vec::with_capacity(2 * narcs + 1);
        let mut wts = Vec::with_capacity(2 * narcs + 1);
        let pt_at = |ang: f64, rad: f64| {
            let (s, c) = ang.sin_cos();
            frame.to_world_point(DVec3::new(rad * c, rad * s, 0.0))
        };

        pts.push(pt_at(start_angle, radius));
        wts.push(1.0);
        for i in 0..narcs {
            let a0 = start_angle + (i as f64) * dtheta;
            let am = a0 + 0.5 * dtheta;
            let a2 = a0 + dtheta;
            pts.push(pt_at(am, radius / w1));
            wts.push(w1);
            pts.push(pt_at(a2, radius));
            wts.push(1.0);
        }

        let mut knots = Vec::with_capacity(2 * narcs + 4);
        knots.extend_from_slice(&[0.0, 0.0, 0.0]);
        for i in 1..narcs {
            let u = (i as f64) / (narcs as f64);
            knots.push(u);
            knots.push(u);
        }
        knots.extend_from_slice(&[1.0, 1.0, 1.0]);

        Self::new(2, knots, &pts, &wts)
    }

    /// Exact 4-span rational quadratic NURBS full circle in `frame`'s XY plane.
    pub fn circle(frame: crate::analytic::Axis3, radius: f64) -> Result<Self, GeomError> {
        Self::arc(frame, radius, 0.0, std::f64::consts::TAU)
    }

    /// Exact affine knot reparameterization mapping the curve domain onto `[t0, t1]` (`t0 < t1`).
    pub fn reparameterize(&self, t0: f64, t1: f64) -> Result<Self, GeomError> {
        if !(t0.is_finite() && t1.is_finite() && t1 > t0) {
            return Err(GeomError::InvalidParameter(
                "target domain must satisfy t0 < t1",
            ));
        }
        let (a, b) = self.domain();
        let span = (b - a).max(1e-15);
        let scale = (t1 - t0) / span;
        let knots: Vec<f64> = self
            .knots
            .iter()
            .map(|&k| t0 + (k - a) * scale)
            .collect();
        Ok(Self {
            degree: self.degree,
            knots,
            ctrl_hom: self.ctrl_hom.clone(),
        })
    }

    /// Batch Boehm knot refinement inserting all interior knots in `new_knots`.
    pub fn refine_knots(&self, new_knots: &[f64]) -> Result<Self, GeomError> {
        let mut cur = self.clone();
        for &u in new_knots {
            cur = cur.insert_knot(u)?;
        }
        Ok(cur)
    }

    /// Piegl & Tiller Algorithm A5.8: attempts to remove interior knot `u` up to `num` times while
    /// keeping the Euclidean curve deviation strictly within `tol`. Returns `(updated_curve, removed)`.
    pub fn remove_knot(&self, u: f64, num: usize, tol: f64) -> Result<(Self, usize), GeomError> {
        if num == 0 {
            return Ok((self.clone(), 0));
        }
        let (d0, d1) = self.domain();
        if u <= d0 + 1e-13 || u >= d1 - 1e-13 {
            return Err(GeomError::InvalidParameter(
                "only strictly interior knots can be removed",
            ));
        }
        let p = self.degree;
        let mut cur = self.clone();
        let mut removed = 0usize;

        // Rational 4D tolerance bound (Piegl & Tiller Eq. 5.30)
        let mut max_p = 0.0_f64;
        let mut min_w = f64::INFINITY;
        for &h in &self.ctrl_hom {
            max_p = max_p.max((h.truncate() / h.w).length());
            min_w = min_w.min(h.w);
        }
        let tol_4d = tol * min_w / (1.0 + max_p);

        for _ in 0..num {
            let Some(r) = cur.knots.iter().rposition(|&k| (k - u).abs() <= 1e-12) else {
                break;
            };
            let first_u = cur.knots.iter().position(|&k| (k - u).abs() <= 1e-12).unwrap();
            let s = r - first_u + 1;
            if s == 0 || r < p + 1 || r >= cur.ctrl_hom.len() {
                break;
            }
            let n = cur.ctrl_hom.len();
            let ord = p + 1;
            let fout = (2 * r - s - p) / 2;
            let mut last = r - s;
            let mut first = r - p;
            let off = first - 1;
            let mut temp = vec![DVec4::ZERO; 2 * p + 1];
            temp[0] = cur.ctrl_hom[off];
            temp[last + 1 - off] = cur.ctrl_hom[last + 1];

            let mut i = first;
            let mut j = last;
            let mut ii = 1usize;
            let mut jj = last - off;
            let mut remflag = false;

            let sub4 = |a: DVec4, b: DVec4| DVec4::new(a.x - b.x, a.y - b.y, a.z - b.z, a.w - b.w);
            let scale4 = |a: DVec4, s: f64| DVec4::new(a.x * s, a.y * s, a.z * s, a.w * s);

            while j >= i && (j - i) > 0 {
                let alfi = (u - cur.knots[i]) / (cur.knots[i + ord] - cur.knots[i]);
                let alfj = (u - cur.knots[j]) / (cur.knots[j + ord] - cur.knots[j]);
                temp[ii] = scale4(sub4(cur.ctrl_hom[i], (1.0 - alfi) * temp[ii - 1]), 1.0 / alfi);
                temp[jj] = scale4(sub4(cur.ctrl_hom[j], alfj * temp[jj + 1]), 1.0 / (1.0 - alfj));
                i += 1;
                ii += 1;
                if j == 0 {
                    break;
                }
                j -= 1;
                jj -= 1;
            }

            let dist4 = |a: DVec4, b: DVec4| -> f64 {
                let d = sub4(a, b);
                (d.x * d.x + d.y * d.y + d.z * d.z + d.w * d.w).sqrt()
            };

            if j < i {
                if dist4(temp[ii - 1], temp[jj + 1]) <= tol_4d {
                    remflag = true;
                }
            } else {
                let alfi = (u - cur.knots[i]) / (cur.knots[i + ord] - cur.knots[i]);
                let interp = alfi * temp[ii + 1] + (1.0 - alfi) * temp[ii - 1];
                if dist4(cur.ctrl_hom[i], interp) <= tol_4d {
                    remflag = true;
                }
            }

            if !remflag {
                break;
            }

            // Apply updated control points and splice out one knot and one CV
            let mut new_ctrl = cur.ctrl_hom.clone();
            let mut ci = first;
            let mut cj = last;
            while cj > ci {
                new_ctrl[ci] = temp[ci - off];
                new_ctrl[cj] = temp[cj - off];
                ci += 1;
                cj -= 1;
            }
            // Shift down after fout
            new_ctrl.remove(fout);
            let mut new_knots = cur.knots.clone();
            new_knots.remove(r);

            // Verify all weights stay strictly positive and Euclidean error stays within tol
            if new_ctrl.iter().any(|h| h.w <= 1e-14) {
                break;
            }
            let candidate = Self {
                degree: p,
                knots: new_knots,
                ctrl_hom: new_ctrl,
            };
            // Check local span Euclidean deviation against original curve
            let mut max_err = 0.0_f64;
            let chk_n = 24usize;
            for k in 0..=chk_n {
                let t = d0 + (d1 - d0) * (k as f64) / (chk_n as f64);
                let e = (candidate.evaluate(t).point - self.evaluate(t).point).length();
                max_err = max_err.max(e);
            }
            if max_err > tol {
                break;
            }

            cur = candidate;
            removed += 1;
            first = first.saturating_sub(1);
            last = last.min(n.saturating_sub(2));
            let _ = (first, last);
        }

        Ok((cur, removed))
    }

    /// Exact lossless degree elevation by `+1` for arbitrary multi-span rational NURBS curves.
    /// Decomposes into Bézier spans, elevates each homogeneous span, and removes excess interior
    /// knots to preserve the original continuity order.
    pub fn elevate_degree(&self) -> Result<Self, GeomError> {
        let p = self.degree;
        let new_p = p + 1;
        let (d0, d1) = self.domain();

        // Record unique interior knots and their original multiplicities
        let mut interior: Vec<(f64, usize)> = Vec::new();
        for &k in &self.knots {
            if k <= d0 + 1e-13 || k >= d1 - 1e-13 {
                continue;
            }
            if let Some(last) = interior.last_mut()
                && (last.0 - k).abs() <= 1e-12
            {
                last.1 += 1;
            } else {
                interior.push((k, 1));
            }
        }

        // 1. Decompose to C^0 Bézier segments (multiplicity p at every interior breakpoint)
        let mut decomp = self.clone();
        for &(u, mult) in &interior {
            for _ in mult..p {
                decomp = decomp.insert_knot(u)?;
            }
        }

        // 2. Elevate each degree-p homogeneous Bézier span to degree p+1
        let num_spans = interior.len() + 1;
        let mut elev_ctrl = Vec::with_capacity(num_spans * new_p + 1);
        for s in 0..num_spans {
            let seg = &decomp.ctrl_hom[(s * p)..=(s * p + p)];
            if s == 0 {
                elev_ctrl.push(seg[0]);
            }
            for i in 1..=p {
                let alpha = (i as f64) / (new_p as f64);
                elev_ctrl.push(alpha * seg[i - 1] + (1.0 - alpha) * seg[i]);
            }
            elev_ctrl.push(seg[p]);
        }

        let mut elev_knots = Vec::with_capacity(elev_ctrl.len() + new_p + 1);
        elev_knots.extend(std::iter::repeat_n(d0, new_p + 1));
        for &(u, _) in &interior {
            elev_knots.extend(std::iter::repeat_n(u, new_p));
        }
        elev_knots.extend(std::iter::repeat_n(d1, new_p + 1));

        let mut res = Self {
            degree: new_p,
            knots: elev_knots,
            ctrl_hom: elev_ctrl,
        };

        // 3. Remove excess interior knots to restore exact original C^{p - mult} continuity
        let bb = self.bounding_box();
        let scale = bb.diagonal_len().max(1.0);
        let tol = 1e-10 * scale;
        for &(u, orig_mult) in &interior {
            let to_remove = p.saturating_sub(orig_mult);
            if to_remove > 0
                && let Ok((trimmed, _)) = res.remove_knot(u, to_remove, tol)
            {
                res = trimmed;
            }
        }
        Ok(res)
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

    fn sub_bounding_box(&self, t: Interval) -> IntervalBox3 {
        let sub = self.sub_curve(t.min, t.max);
        let bb = sub.bounding_box();
        let scale = bb.max().length().max(bb.min().length()).max(1.0);
        bb.inflate(64.0 * f64::EPSILON * scale)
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

    /// Exact Boehm knot insertion along the `u` direction at `u_new` (preserves geometry identically).
    pub fn insert_knot_u(&self, u_new: f64) -> Result<Self, GeomError> {
        let (u0, u1) = self.domain_u();
        if u_new < u0 || u_new > u1 {
            return Err(GeomError::InvalidParameter("u_new outside surface domain_u"));
        }
        let p = self.deg_u;
        let k = find_knot_span(self.nu, p, u_new, &self.knots_u);
        let new_nu = self.nu + 1;
        let mut new_knots_u = Vec::with_capacity(self.knots_u.len() + 1);
        new_knots_u.extend_from_slice(&self.knots_u[..=k]);
        new_knots_u.push(u_new);
        new_knots_u.extend_from_slice(&self.knots_u[(k + 1)..]);

        let mut new_ctrl = vec![DVec4::ZERO; new_nu * self.nv];
        for j in 0..self.nv {
            for i in 0..new_nu {
                let val = if i <= k.saturating_sub(p) {
                    self.ctrl_hom[i * self.nv + j]
                } else if i > k {
                    self.ctrl_hom[(i - 1) * self.nv + j]
                } else {
                    let denom = self.knots_u[i + p] - self.knots_u[i];
                    let alpha = if denom.abs() > 1e-15 {
                        (u_new - self.knots_u[i]) / denom
                    } else {
                        0.0
                    };
                    (1.0 - alpha) * self.ctrl_hom[(i - 1) * self.nv + j]
                        + alpha * self.ctrl_hom[i * self.nv + j]
                };
                new_ctrl[i * self.nv + j] = val;
            }
        }
        Ok(Self {
            deg_u: self.deg_u,
            deg_v: self.deg_v,
            knots_u: new_knots_u,
            knots_v: self.knots_v.clone(),
            nu: new_nu,
            nv: self.nv,
            ctrl_hom: new_ctrl,
        })
    }

    /// Exact Boehm knot insertion along the `v` direction at `v_new` (preserves geometry identically).
    pub fn insert_knot_v(&self, v_new: f64) -> Result<Self, GeomError> {
        let (v0, v1) = self.domain_v();
        if v_new < v0 || v_new > v1 {
            return Err(GeomError::InvalidParameter("v_new outside surface domain_v"));
        }
        let q = self.deg_v;
        let k = find_knot_span(self.nv, q, v_new, &self.knots_v);
        let new_nv = self.nv + 1;
        let mut new_knots_v = Vec::with_capacity(self.knots_v.len() + 1);
        new_knots_v.extend_from_slice(&self.knots_v[..=k]);
        new_knots_v.push(v_new);
        new_knots_v.extend_from_slice(&self.knots_v[(k + 1)..]);

        let mut new_ctrl = vec![DVec4::ZERO; self.nu * new_nv];
        for i in 0..self.nu {
            for j in 0..new_nv {
                let val = if j <= k.saturating_sub(q) {
                    self.ctrl_hom[i * self.nv + j]
                } else if j > k {
                    self.ctrl_hom[i * self.nv + (j - 1)]
                } else {
                    let denom = self.knots_v[j + q] - self.knots_v[j];
                    let alpha = if denom.abs() > 1e-15 {
                        (v_new - self.knots_v[j]) / denom
                    } else {
                        0.0
                    };
                    (1.0 - alpha) * self.ctrl_hom[i * self.nv + (j - 1)]
                        + alpha * self.ctrl_hom[i * self.nv + j]
                };
                new_ctrl[i * new_nv + j] = val;
            }
        }
        Ok(Self {
            deg_u: self.deg_u,
            deg_v: self.deg_v,
            knots_u: self.knots_u.clone(),
            knots_v: new_knots_v,
            nu: self.nu,
            nv: new_nv,
            ctrl_hom: new_ctrl,
        })
    }

    /// Splits the NURBS surface losslessly at interior parameter `u_split` into `(left, right)`
    /// via exact Boehm knot insertion up to multiplicity `deg_u`.
    pub fn split_u(&self, u_split: f64) -> Result<(Self, Self), GeomError> {
        let (u0, u1) = self.domain_u();
        if u_split <= u0 + 1e-12 || u_split >= u1 - 1e-12 {
            return Err(GeomError::InvalidParameter(
                "u_split must lie strictly inside domain_u",
            ));
        }
        let p = self.deg_u;
        let existing = self
            .knots_u
            .iter()
            .filter(|&&k| (k - u_split).abs() < 1e-12)
            .count();
        let mut refined = self.clone();
        for _ in existing..p {
            refined = refined.insert_knot_u(u_split)?;
        }
        let first_idx = refined
            .knots_u
            .iter()
            .position(|&k| (k - u_split).abs() < 1e-12)
            .ok_or(GeomError::InvalidParameter("split knot missing"))?;
        let last_idx = refined
            .knots_u
            .iter()
            .rposition(|&k| (k - u_split).abs() < 1e-12)
            .ok_or(GeomError::InvalidParameter("split knot missing"))?;

        let left_nu = first_idx;
        let mut left_knots_u = Vec::with_capacity(left_nu + p + 1);
        left_knots_u.extend_from_slice(&refined.knots_u[..first_idx]);
        left_knots_u.extend(std::iter::repeat_n(u_split, p + 1));
        let mut left_ctrl = Vec::with_capacity(left_nu * refined.nv);
        for i in 0..left_nu {
            left_ctrl.extend_from_slice(&refined.ctrl_hom[i * refined.nv..(i + 1) * refined.nv]);
        }

        let right_start_row = last_idx - p;
        let right_nu = refined.nu - right_start_row;
        let mut right_knots_u = Vec::with_capacity(right_nu + p + 1);
        right_knots_u.extend(std::iter::repeat_n(u_split, p + 1));
        right_knots_u.extend_from_slice(&refined.knots_u[(last_idx + 1)..]);
        let mut right_ctrl = Vec::with_capacity(right_nu * refined.nv);
        for i in right_start_row..refined.nu {
            right_ctrl.extend_from_slice(&refined.ctrl_hom[i * refined.nv..(i + 1) * refined.nv]);
        }

        Ok((
            Self {
                deg_u: p,
                deg_v: refined.deg_v,
                knots_u: left_knots_u,
                knots_v: refined.knots_v.clone(),
                nu: left_nu,
                nv: refined.nv,
                ctrl_hom: left_ctrl,
            },
            Self {
                deg_u: p,
                deg_v: refined.deg_v,
                knots_u: right_knots_u,
                knots_v: refined.knots_v,
                nu: right_nu,
                nv: refined.nv,
                ctrl_hom: right_ctrl,
            },
        ))
    }

    /// Splits the NURBS surface losslessly at interior parameter `v_split` into `(bottom, top)`
    /// via exact Boehm knot insertion up to multiplicity `deg_v`.
    pub fn split_v(&self, v_split: f64) -> Result<(Self, Self), GeomError> {
        let (v0, v1) = self.domain_v();
        if v_split <= v0 + 1e-12 || v_split >= v1 - 1e-12 {
            return Err(GeomError::InvalidParameter(
                "v_split must lie strictly inside domain_v",
            ));
        }
        let q = self.deg_v;
        let existing = self
            .knots_v
            .iter()
            .filter(|&&k| (k - v_split).abs() < 1e-12)
            .count();
        let mut refined = self.clone();
        for _ in existing..q {
            refined = refined.insert_knot_v(v_split)?;
        }
        let first_idx = refined
            .knots_v
            .iter()
            .position(|&k| (k - v_split).abs() < 1e-12)
            .ok_or(GeomError::InvalidParameter("split knot missing"))?;
        let last_idx = refined
            .knots_v
            .iter()
            .rposition(|&k| (k - v_split).abs() < 1e-12)
            .ok_or(GeomError::InvalidParameter("split knot missing"))?;

        let bot_nv = first_idx;
        let mut bot_knots_v = Vec::with_capacity(bot_nv + q + 1);
        bot_knots_v.extend_from_slice(&refined.knots_v[..first_idx]);
        bot_knots_v.extend(std::iter::repeat_n(v_split, q + 1));
        let mut bot_ctrl = Vec::with_capacity(refined.nu * bot_nv);
        for i in 0..refined.nu {
            for j in 0..bot_nv {
                bot_ctrl.push(refined.ctrl_hom[i * refined.nv + j]);
            }
        }

        let top_start_col = last_idx - q;
        let top_nv = refined.nv - top_start_col;
        let mut top_knots_v = Vec::with_capacity(top_nv + q + 1);
        top_knots_v.extend(std::iter::repeat_n(v_split, q + 1));
        top_knots_v.extend_from_slice(&refined.knots_v[(last_idx + 1)..]);
        let mut top_ctrl = Vec::with_capacity(refined.nu * top_nv);
        for i in 0..refined.nu {
            for j in top_start_col..refined.nv {
                top_ctrl.push(refined.ctrl_hom[i * refined.nv + j]);
            }
        }

        Ok((
            Self {
                deg_u: refined.deg_u,
                deg_v: q,
                knots_u: refined.knots_u.clone(),
                knots_v: bot_knots_v,
                nu: refined.nu,
                nv: bot_nv,
                ctrl_hom: bot_ctrl,
            },
            Self {
                deg_u: refined.deg_u,
                deg_v: q,
                knots_u: refined.knots_u,
                knots_v: top_knots_v,
                nu: refined.nu,
                nv: top_nv,
                ctrl_hom: top_ctrl,
            },
        ))
    }

    /// Extracts the exact rational isoparametric curve `C(v) = S(u_const, v)` as a `NurbsCurve`.
    pub fn extract_iso_u(&self, u_const: f64) -> Result<NurbsCurve, GeomError> {
        let (u0, u1) = self.domain_u();
        if u_const < u0 - 1e-12 || u_const > u1 + 1e-12 {
            return Err(GeomError::InvalidParameter("u_const outside domain_u"));
        }
        let u = u_const.clamp(u0, u1);
        let span_u = find_knot_span(self.nu, self.deg_u, u, &self.knots_u);
        let basis_u = bspline_basis_derivs(span_u, u, self.deg_u, 0, &self.knots_u);
        let mut pts = Vec::with_capacity(self.nv);
        let mut wts = Vec::with_capacity(self.nv);
        for j in 0..self.nv {
            let mut h = DVec4::ZERO;
            for (r, &bu) in basis_u[0].iter().enumerate().take(self.deg_u + 1) {
                let i = span_u - self.deg_u + r;
                h += bu * self.ctrl_hom[i * self.nv + j];
            }
            if h.w <= 1e-15 {
                return Err(GeomError::NonPositiveWeight);
            }
            pts.push(h.truncate() / h.w);
            wts.push(h.w);
        }
        NurbsCurve::new(self.deg_v, self.knots_v.clone(), &pts, &wts)
    }

    /// Extracts the exact rational isoparametric curve `C(u) = S(u, v_const)` as a `NurbsCurve`.
    pub fn extract_iso_v(&self, v_const: f64) -> Result<NurbsCurve, GeomError> {
        let (v0, v1) = self.domain_v();
        if v_const < v0 - 1e-12 || v_const > v1 + 1e-12 {
            return Err(GeomError::InvalidParameter("v_const outside domain_v"));
        }
        let v = v_const.clamp(v0, v1);
        let span_v = find_knot_span(self.nv, self.deg_v, v, &self.knots_v);
        let basis_v = bspline_basis_derivs(span_v, v, self.deg_v, 0, &self.knots_v);
        let mut pts = Vec::with_capacity(self.nu);
        let mut wts = Vec::with_capacity(self.nu);
        for i in 0..self.nu {
            let mut h = DVec4::ZERO;
            for (s, &bv) in basis_v[0].iter().enumerate().take(self.deg_v + 1) {
                let j = span_v - self.deg_v + s;
                h += bv * self.ctrl_hom[i * self.nv + j];
            }
            if h.w <= 1e-15 {
                return Err(GeomError::NonPositiveWeight);
            }
            pts.push(h.truncate() / h.w);
            wts.push(h.w);
        }
        NurbsCurve::new(self.deg_u, self.knots_u.clone(), &pts, &wts)
    }

    /// Finds the closest point on the NURBS surface to `target` via coarse grid seeding +
    /// damped 2D Gauss-Newton refinement. Returns `(u, v, closest_point, distance)`.
    pub fn closest_point(&self, target: DVec3) -> (f64, f64, DVec3, f64) {
        let (u0, u1) = self.domain_u();
        let (v0, v1) = self.domain_v();
        let mut best_u = 0.5 * (u0 + u1);
        let mut best_v = 0.5 * (v0 + v1);
        let mut best_d2 = f64::INFINITY;
        let nu_g = 12usize;
        let nv_g = 12usize;
        for iu in 0..=nu_g {
            let u = u0 + (u1 - u0) * (iu as f64) / (nu_g as f64);
            for iv in 0..=nv_g {
                let v = v0 + (v1 - v0) * (iv as f64) / (nv_g as f64);
                let d2 = (self.evaluate(u, v).point - target).length_squared();
                if d2 < best_d2 {
                    best_d2 = d2;
                    best_u = u;
                    best_v = v;
                }
            }
        }
        let mut u = best_u;
        let mut v = best_v;
        for _ in 0..24 {
            let e = self.evaluate(u, v);
            let r = e.point - target;
            let a = e.du.dot(e.du) + r.dot(e.duu) + 1e-12;
            let b = e.du.dot(e.dv) + r.dot(e.duv);
            let c = e.dv.dot(e.dv) + r.dot(e.dvv) + 1e-12;
            let (h00, h01, h11) = if a > 0.0 && c > 0.0 && a * c - b * b > 1e-16 {
                (a, b, c)
            } else {
                (e.du.dot(e.du) + 1e-12, e.du.dot(e.dv), e.dv.dot(e.dv) + 1e-12)
            };
            let det = h00 * h11 - h01 * h01;
            if det.abs() < 1e-24 {
                break;
            }
            let gu = -e.du.dot(r);
            let gv = -e.dv.dot(r);
            let du = ((h11 * gu - h01 * gv) / det).clamp(-0.2 * (u1 - u0), 0.2 * (u1 - u0));
            let dv = ((-h01 * gu + h00 * gv) / det).clamp(-0.2 * (v1 - v0), 0.2 * (v1 - v0));
            let nu_try = (u + du).clamp(u0, u1);
            let nv_try = (v + dv).clamp(v0, v1);
            let new_d2 = (self.evaluate(nu_try, nv_try).point - target).length_squared();
            if new_d2 <= r.length_squared() + 1e-16 {
                u = nu_try;
                v = nv_try;
            } else {
                let mut alpha = 0.5;
                let mut accepted = false;
                for _ in 0..6 {
                    let ut = (u + alpha * du).clamp(u0, u1);
                    let vt = (v + alpha * dv).clamp(v0, v1);
                    if (self.evaluate(ut, vt).point - target).length_squared() < r.length_squared() {
                        u = ut;
                        v = vt;
                        accepted = true;
                        break;
                    }
                    alpha *= 0.5;
                }
                if !accepted {
                    break;
                }
            }
            if du.hypot(dv) < 1e-12 {
                break;
            }
        }
        let pt = self.evaluate(u, v).point;
        (u, v, pt, (pt - target).length())
    }

    /// Extracts the exact NURBS sub-patch over `[u0, u1] × [v0, v1]` via lossless Boehm knot insertion.
    pub fn sub_patch(&self, u0: f64, u1: f64, v0: f64, v1: f64) -> Self {
        let (du0, du1) = self.domain_u();
        let (dv0, dv1) = self.domain_v();
        let u_lo = u0.min(u1).clamp(du0, du1);
        let u_hi = u0.max(u1).clamp(du0, du1);
        let v_lo = v0.min(v1).clamp(dv0, dv1);
        let v_hi = v0.max(v1).clamp(dv0, dv1);

        let mut cur = self.clone();
        if u_hi < du1 - 1e-12
            && u_hi > du0 + 1e-12
            && let Ok((left, _)) = cur.split_u(u_hi)
        {
            cur = left;
        }
        let (cur_u0, cur_u1) = cur.domain_u();
        if u_lo > cur_u0 + 1e-12
            && u_lo < cur_u1 - 1e-12
            && let Ok((_, right)) = cur.split_u(u_lo)
        {
            cur = right;
        }
        if v_hi < dv1 - 1e-12
            && v_hi > dv0 + 1e-12
            && let Ok((bot, _)) = cur.split_v(v_hi)
        {
            cur = bot;
        }
        let (cur_v0, cur_v1) = cur.domain_v();
        if v_lo > cur_v0 + 1e-12
            && v_lo < cur_v1 - 1e-12
            && let Ok((_, top)) = cur.split_v(v_lo)
        {
            cur = top;
        }
        cur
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

    fn sub_bounds(&self, u: Interval, v: Interval) -> CertifiedPatchBounds {
        let sub = self.sub_patch(u.min, u.max, v.min, v.max);
        let pts: Vec<DVec3> = sub.ctrl_hom.iter().map(|h| h.truncate() / h.w).collect();
        let raw_bb = IntervalBox3::from_points(&pts);
        let scale = raw_bb.max().length().max(raw_bb.min().length()).max(1.0);
        let bbox = raw_bb.inflate(64.0 * f64::EPSILON * scale);

        // Shift homogeneous coordinates by sub-patch center to preserve precision at 1e6 coordinates:
        // A'(u, v) = A(u, v) - c * w(u, v)  ==>  A'_u w - A' w_u == A_u w - A w_u identically.
        let center = raw_bb.center();
        let mut a_pts = Vec::with_capacity(sub.ctrl_hom.len());
        let mut w_min = f64::INFINITY;
        let mut w_max = f64::NEG_INFINITY;
        for &h in &sub.ctrl_hom {
            a_pts.push(h.truncate() - center * h.w);
            w_min = w_min.min(h.w);
            w_max = w_max.max(h.w);
        }
        let a_box = IntervalBox3::from_points(&a_pts).inflate(64.0 * f64::EPSILON * scale);
        let w_iv = Interval::new(w_min, w_max).inflate(64.0 * f64::EPSILON * w_max.max(1.0));

        let p = sub.deg_u;
        let q = sub.deg_v;
        let mut au_pts = Vec::new();
        let mut wu_min = f64::INFINITY;
        let mut wu_max = f64::NEG_INFINITY;
        for i in 0..sub.nu.saturating_sub(1) {
            let dk = sub.knots_u[i + p + 1] - sub.knots_u[i + 1];
            if dk <= 1e-15 {
                continue;
            }
            let fac = (p as f64) / dk;
            for j in 0..sub.nv {
                let h0 = sub.ctrl_hom[i * sub.nv + j];
                let h1 = sub.ctrl_hom[(i + 1) * sub.nv + j];
                let a0 = h0.truncate() - center * h0.w;
                let a1 = h1.truncate() - center * h1.w;
                au_pts.push(fac * (a1 - a0));
                let dw = fac * (h1.w - h0.w);
                wu_min = wu_min.min(dw);
                wu_max = wu_max.max(dw);
            }
        }

        let mut av_pts = Vec::new();
        let mut wv_min = f64::INFINITY;
        let mut wv_max = f64::NEG_INFINITY;
        for j in 0..sub.nv.saturating_sub(1) {
            let dk = sub.knots_v[j + q + 1] - sub.knots_v[j + 1];
            if dk <= 1e-15 {
                continue;
            }
            let fac = (q as f64) / dk;
            for i in 0..sub.nu {
                let h0 = sub.ctrl_hom[i * sub.nv + j];
                let h1 = sub.ctrl_hom[i * sub.nv + (j + 1)];
                let a0 = h0.truncate() - center * h0.w;
                let a1 = h1.truncate() - center * h1.w;
                av_pts.push(fac * (a1 - a0));
                let dw = fac * (h1.w - h0.w);
                wv_min = wv_min.min(dw);
                wv_max = wv_max.max(dw);
            }
        }

        if au_pts.is_empty() || av_pts.is_empty() {
            return CertifiedPatchBounds::from_boxes(
                bbox,
                IntervalBox3::from_intervals(Interval::ENTIRE, Interval::ENTIRE, Interval::ENTIRE),
                true,
            );
        }

        let au_raw = IntervalBox3::from_points(&au_pts);
        let au_eps = 64.0 * f64::EPSILON * au_raw.max().length().max(au_raw.min().length()).max(1.0);
        let au_box = au_raw.inflate(au_eps);
        let wu_iv = Interval::new(wu_min, wu_max)
            .inflate(64.0 * f64::EPSILON * wu_min.abs().max(wu_max.abs()).max(1.0));

        let av_raw = IntervalBox3::from_points(&av_pts);
        let av_eps = 64.0 * f64::EPSILON * av_raw.max().length().max(av_raw.min().length()).max(1.0);
        let av_box = av_raw.inflate(av_eps);
        let wv_iv = Interval::new(wv_min, wv_max)
            .inflate(64.0 * f64::EPSILON * wv_min.abs().max(wv_max.abs()).max(1.0));

        // w^2 * S_u = A'_u * w - A' * w_u,  w^2 * S_v = A'_v * w - A' * w_v  (w > 0 everywhere)
        let su_scaled = au_box.scale_interval(w_iv).sub_box(&a_box.scale_interval(wu_iv));
        let sv_scaled = av_box.scale_interval(w_iv).sub_box(&a_box.scale_interval(wv_iv));
        let normal_box = su_scaled.cross_box(&sv_scaled);
        CertifiedPatchBounds::from_boxes(bbox, normal_box, true)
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

    #[test]
    fn nurbs_surface_split_uv_isocurves_closest_point_and_planar_curve_offset() {
        let w = std::f64::consts::FRAC_1_SQRT_2;
        let pts = vec![
            DVec3::new(2.0, 0.0, 0.0),
            DVec3::new(2.0, 0.0, 3.0),
            DVec3::new(2.0, 2.0, 0.0),
            DVec3::new(2.0, 2.0, 3.0),
            DVec3::new(0.0, 2.0, 0.0),
            DVec3::new(0.0, 2.0, 3.0),
        ];
        let wts = vec![1.0, 1.0, w, w, 1.0, 1.0];
        let cyl = NurbsSurface::new(
            2,
            1,
            vec![0.0, 0.0, 0.0, 1.0, 1.0, 1.0],
            vec![0.0, 0.0, 1.0, 1.0],
            3,
            2,
            &pts,
            &wts,
        )
        .unwrap();

        let (left, right) = cyl.split_u(0.4).unwrap();
        for k in 0..=5 {
            let u = 0.4 * (k as f64) / 5.0;
            for l in 0..=4 {
                let v = (l as f64) / 4.0;
                assert!((cyl.evaluate(u, v).point - left.evaluate(u, v).point).length() < 1e-12);
            }
        }
        for k in 0..=5 {
            let u = 0.4 + 0.6 * (k as f64) / 5.0;
            for l in 0..=4 {
                let v = (l as f64) / 4.0;
                assert!((cyl.evaluate(u, v).point - right.evaluate(u, v).point).length() < 1e-12);
            }
        }

        let (bot, top) = cyl.split_v(0.6).unwrap();
        assert!((cyl.evaluate(0.5, 0.3).point - bot.evaluate(0.5, 0.3).point).length() < 1e-12);
        assert!((cyl.evaluate(0.5, 0.85).point - top.evaluate(0.5, 0.85).point).length() < 1e-12);

        let iso_u = cyl.extract_iso_u(0.5).unwrap();
        let iso_v = cyl.extract_iso_v(0.5).unwrap();
        for k in 0..=8 {
            let t = k as f64 / 8.0;
            assert!((iso_u.evaluate(t).point - cyl.evaluate(0.5, t).point).length() < 1e-12);
            assert!((iso_v.evaluate(t).point - cyl.evaluate(t, 0.5).point).length() < 1e-12);
        }

        let (_, _, cp, dist) = cyl.closest_point(DVec3::new(3.0, 3.0, 1.5));
        let expected = DVec3::new(std::f64::consts::SQRT_2, std::f64::consts::SQRT_2, 1.5);
        assert!((cp - expected).length() < 1e-8);
        assert!((dist - (DVec3::new(3.0, 3.0, 1.5) - expected).length()).abs() < 1e-8);

        let off = iso_v.offset_planar(DVec3::Z, -0.5, 16).unwrap();
        for k in 0..=16 {
            let t = k as f64 / 16.0;
            let p = off.evaluate(t).point;
            assert!((p.x.hypot(p.y) - 2.5).abs() < 1e-3, "r={}", p.x.hypot(p.y));
        }
    }
}
