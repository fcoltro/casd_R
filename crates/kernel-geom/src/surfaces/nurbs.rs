//! NURBS surfaces.

use kernel_math::{
    DVec3, DVec4, Interval, IntervalBox3, MAX_BEZIER_DEGREE, bspline_basis_derivs,
    bspline_basis_derivs_stack, find_knot_span, rational_surface_derivs,
};

use crate::surfaces::bezier::BezierSurface;
use crate::traits::{CertifiedPatchBounds, GeomError, ParametricSurface, SurfaceEval};

/// General rational Non-Uniform B-Spline (NURBS) tensor-product surface.
#[derive(Debug, Clone, PartialEq)]
pub struct NurbsSurface {
    pub(super) deg_u: usize,
    pub(super) deg_v: usize,
    pub(super) knots_u: Vec<f64>,
    pub(super) knots_v: Vec<f64>,
    pub(super) nu: usize,
    pub(super) nv: usize,
    pub(super) ctrl_hom: Vec<DVec4>,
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

    /// Finds the closest point on the NURBS surface to `target` via adaptive grid seeding +
    /// periodic seam-aware damped 2D Newton/Gauss-Newton refinement.
    /// Returns `(u, v, closest_point, distance)`.
    pub fn closest_point(&self, target: DVec3) -> (f64, f64, DVec3, f64) {
        let (u0, u1) = self.domain_u();
        let (v0, v1) = self.domain_v();
        let u_span = (u1 - u0).abs();
        let v_span = (v1 - v0).abs();
        let param_scale = u_span.hypot(v_span).max(1.0);
        let geom_scale = self.bounding_box().diagonal_len().max(1.0);
        let seam_tol2 = (1e-8 * geom_scale) * (1e-8 * geom_scale);

        let u_mid = 0.5 * (u0 + u1);
        let v_mid = 0.5 * (v0 + v1);
        let closed_u = (self.evaluate(u0, v_mid).point - self.evaluate(u1, v_mid).point)
            .length_squared()
            <= seam_tol2;
        let closed_v = (self.evaluate(u_mid, v0).point - self.evaluate(u_mid, v1).point)
            .length_squared()
            <= seam_tol2;

        let nu_g = (self.nu * 2).clamp(16, 48);
        let nv_g = (self.nv * 2).clamp(16, 48);
        let mut best_u = u_mid;
        let mut best_v = v_mid;
        let mut best_d2 = f64::INFINITY;
        // The next ones too: from the best it can go down the wrong side of a crest.
        let mut close: [Option<(f64, f64, f64)>; 6] = [None; 6];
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
                if let Some(k) = close.iter().position(|c| c.is_none_or(|c| d2 < c.0)) {
                    close[k..].rotate_right(1);
                    close[k] = Some((d2, u, v));
                }
            }
        }

        let mut seeds = Vec::with_capacity(4);
        seeds.push((best_u, best_v));
        let du_step = u_span / (nu_g as f64);
        let dv_step = v_span / (nv_g as f64);
        let near_u_seam =
            closed_u && (best_u <= u0 + 1.5 * du_step || best_u >= u1 - 1.5 * du_step);
        let near_v_seam =
            closed_v && (best_v <= v0 + 1.5 * dv_step || best_v >= v1 - 1.5 * dv_step);
        if near_u_seam {
            seeds.push((if best_u <= u_mid { u1 } else { u0 }, best_v));
        }
        if near_v_seam {
            seeds.push((best_u, if best_v <= v_mid { v1 } else { v0 }));
        }
        if near_u_seam && near_v_seam {
            seeds.push((
                if best_u <= u_mid { u1 } else { u0 },
                if best_v <= v_mid { v1 } else { v0 },
            ));
        }

        let step_param = |val: f64, lo: f64, hi: f64, closed: bool| -> f64 {
            if closed {
                let span = hi - lo;
                if span <= 0.0 {
                    lo
                } else {
                    lo + (val - lo).rem_euclid(span)
                }
            } else {
                val.clamp(lo, hi)
            }
        };

        let mut final_u = best_u;
        let mut final_v = best_v;
        let mut final_pt = self.evaluate(best_u, best_v).point;
        let mut final_d2 = best_d2;

        let first = seeds.len();
        seeds.extend(close.iter().skip(1).flatten().map(|c| (c.1, c.2)));
        for (k, (seed_u, seed_v)) in seeds.into_iter().enumerate() {
            if k >= first && final_d2 <= 1e-20 * geom_scale * geom_scale {
                break;
            }
            let mut u = seed_u;
            let mut v = seed_v;
            for _ in 0..32 {
                let e = self.evaluate(u, v);
                let r = e.point - target;
                let r_d2 = r.length_squared();
                if r_d2 <= 1e-28 * geom_scale * geom_scale {
                    break;
                }
                let a = e.du.dot(e.du) + r.dot(e.duu) + 1e-12;
                let b = e.du.dot(e.dv) + r.dot(e.duv);
                let c = e.dv.dot(e.dv) + r.dot(e.dvv) + 1e-12;
                let (h00, h01, h11) = if a > 0.0 && c > 0.0 && a * c - b * b > 1e-16 {
                    (a, b, c)
                } else {
                    (
                        e.du.dot(e.du) + 1e-12,
                        e.du.dot(e.dv),
                        e.dv.dot(e.dv) + 1e-12,
                    )
                };
                let det = h00 * h11 - h01 * h01;
                if det.abs() < 1e-24 {
                    break;
                }
                let gu = -e.du.dot(r);
                let gv = -e.dv.dot(r);
                let du = ((h11 * gu - h01 * gv) / det).clamp(-0.2 * u_span, 0.2 * u_span);
                let dv = ((-h01 * gu + h00 * gv) / det).clamp(-0.2 * v_span, 0.2 * v_span);
                let nu_try = step_param(u + du, u0, u1, closed_u);
                let nv_try = step_param(v + dv, v0, v1, closed_v);
                let new_d2 = (self.evaluate(nu_try, nv_try).point - target).length_squared();
                if new_d2 <= r_d2 * (1.0 + 1e-12) {
                    u = nu_try;
                    v = nv_try;
                } else {
                    let mut alpha = 0.5;
                    let mut accepted = false;
                    for _ in 0..8 {
                        let ut = step_param(u + alpha * du, u0, u1, closed_u);
                        let vt = step_param(v + alpha * dv, v0, v1, closed_v);
                        if (self.evaluate(ut, vt).point - target).length_squared() < r_d2 {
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
                if du.hypot(dv) < 1e-13 * param_scale {
                    break;
                }
            }
            let pt = self.evaluate(u, v).point;
            let d2 = (pt - target).length_squared();
            // The further ones only count if they are really nearer.
            let least = if k < first { 1.0 } else { 1.0 - 1e-9 };
            if d2 < final_d2 * least {
                final_d2 = d2;
                final_u = u;
                final_v = v;
                final_pt = pt;
            }
        }
        (final_u, final_v, final_pt, final_d2.sqrt())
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
        let pts: Vec<DVec3> = self.ctrl_hom.iter().map(|h| h.truncate() / h.w).collect();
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
        let au_eps =
            64.0 * f64::EPSILON * au_raw.max().length().max(au_raw.min().length()).max(1.0);
        let au_box = au_raw.inflate(au_eps);
        let wu_iv = Interval::new(wu_min, wu_max)
            .inflate(64.0 * f64::EPSILON * wu_min.abs().max(wu_max.abs()).max(1.0));

        let av_raw = IntervalBox3::from_points(&av_pts);
        let av_eps =
            64.0 * f64::EPSILON * av_raw.max().length().max(av_raw.min().length()).max(1.0);
        let av_box = av_raw.inflate(av_eps);
        let wv_iv = Interval::new(wv_min, wv_max)
            .inflate(64.0 * f64::EPSILON * wv_min.abs().max(wv_max.abs()).max(1.0));

        // w^2 * S_u = A'_u * w - A' * w_u,  w^2 * S_v = A'_v * w - A' * w_v  (w > 0 everywhere)
        let su_scaled = au_box
            .scale_interval(w_iv)
            .sub_box(&a_box.scale_interval(wu_iv));
        let sv_scaled = av_box
            .scale_interval(w_iv)
            .sub_box(&a_box.scale_interval(wv_iv));
        let normal_box = su_scaled.cross_box(&sv_scaled);
        CertifiedPatchBounds::from_boxes(bbox, normal_box, true)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::curves::nurbs::NurbsCurve;
    use crate::frame::Axis3;
    use crate::traits::ParametricCurve;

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

    #[test]
    fn nurbs_surface_revolve_reparameterize_and_degree_elevation() {
        use std::f64::consts::{FRAC_PI_2, PI, TAU};

        // 1. Revolve a rational circular arc meridian by 2π -> exact sphere radius < 1e-12
        let meridian_frame = Axis3 {
            origin: DVec3::new(0.0, 0.0, 2.0),
            x_axis: DVec3::X,
            y_axis: DVec3::Z,
            z_axis: -DVec3::Y,
        };
        let meridian = NurbsCurve::arc(meridian_frame, 3.0, -FRAC_PI_2, PI).unwrap();
        let rev_sphere =
            NurbsSurface::revolve(&meridian, DVec3::new(0.0, 0.0, 2.0), DVec3::Z, TAU).unwrap();
        for iu in 0..=12 {
            let u = (iu as f64) / 12.0;
            for iv in 0..=12 {
                let v = (iv as f64) / 12.0;
                let p = rev_sphere.evaluate(u, v).point;
                assert!(((p - DVec3::new(0.0, 0.0, 2.0)).length() - 3.0).abs() < 1e-12);
            }
        }

        // 2. Partial negative revolution of a skew 3D cubic profile
        let skew = NurbsCurve::new(
            3,
            vec![0.0, 0.0, 0.0, 0.0, 1.0, 1.0, 1.0, 1.0],
            &[
                DVec3::new(2.0, 0.0, 0.0),
                DVec3::new(2.5, 0.5, 1.0),
                DVec3::new(1.5, -0.4, 2.0),
                DVec3::new(3.0, 0.2, 3.0),
            ],
            &[1.0, 1.2, 0.8, 1.0],
        )
        .unwrap();
        let partial = NurbsSurface::revolve(&skew, DVec3::ZERO, DVec3::Z, -PI).unwrap();
        for iv in 0..=10 {
            let v = (iv as f64) / 10.0;
            let p_prof = skew.evaluate(v).point;
            // u = 0 matches profile identically; u = 1 rotates by -π around Z
            assert!((partial.evaluate(0.0, v).point - p_prof).length() < 1e-12);
            let p_end = partial.evaluate(1.0, v).point;
            let expected_end = DVec3::new(-p_prof.x, -p_prof.y, p_prof.z);
            assert!((p_end - expected_end).length() < 1e-12);
            // Constant radial distance and Z at u = 0.5 (-π/2 rotation)
            let p_mid = partial.evaluate(0.5, v).point;
            let expected_mid = DVec3::new(p_prof.y, -p_prof.x, p_prof.z);
            assert!((p_mid - expected_mid).length() < 1e-12);
        }

        // 3. Reparameterize preserves exact geometry on arbitrary domains
        let rep = rev_sphere.reparameterize(-2.0, 6.0, 10.0, 20.0).unwrap();
        assert_eq!(rep.domain_u(), (-2.0, 6.0));
        assert_eq!(rep.domain_v(), (10.0, 20.0));
        for iu in 0..=8 {
            let s = (iu as f64) / 8.0;
            for iv in 0..=8 {
                let t = (iv as f64) / 8.0;
                let p0 = rev_sphere.evaluate(s, t).point;
                let p1 = rep.evaluate(-2.0 + 8.0 * s, 10.0 + 10.0 * t).point;
                assert!((p0 - p1).length() < 1e-12);
            }
        }

        // 4. Exact lossless degree elevation in U and V on multi-span rational sphere & torus
        let torus = NurbsSurface::torus(Axis3::world(DVec3::ZERO), 4.0, 1.2).unwrap();
        let elev_u = torus.elevate_u().unwrap();
        let elev_uv = elev_u.elevate_v().unwrap();
        assert_eq!(elev_u.deg_u(), 3);
        assert_eq!(elev_u.deg_v(), 2);
        assert_eq!(elev_uv.deg_u(), 3);
        assert_eq!(elev_uv.deg_v(), 3);
        for iu in 0..=12 {
            let u = (iu as f64) / 12.0;
            for iv in 0..=12 {
                let v = (iv as f64) / 12.0;
                let e0 = torus.evaluate(u, v);
                let e1 = elev_uv.evaluate(u, v);
                assert!((e0.point - e1.point).length() < 1e-11);
                assert!((e0.du - e1.du).length() < 1e-9);
                assert!((e0.dv - e1.dv).length() < 1e-9);
            }
        }
    }

    #[test]
    fn nurbs_surface_closest_point_across_closed_seams() {
        let cyl = NurbsSurface::cylinder(Axis3::world(DVec3::ZERO), 2.5, 6.0).unwrap();
        for &u in &[0.0, 0.005, 0.25, 0.5, 0.75, 0.9625, 0.995, 1.0] {
            let p = cyl.evaluate(u, 0.5).point;
            let (_, _, cp, dist) = cyl.closest_point(p);
            assert!(
                dist < 1e-12 && (cp - p).length() < 1e-12,
                "cylinder closest_point missed seam at u={u}: dist={dist:e}"
            );
        }

        let torus = NurbsSurface::torus(Axis3::world(DVec3::ZERO), 4.0, 1.2).unwrap();
        for &u in &[0.005, 0.9625, 0.995] {
            for &v in &[0.005, 0.9625, 0.995] {
                let p = torus.evaluate(u, v).point;
                let (_, _, cp, dist) = torus.closest_point(p);
                assert!(
                    dist < 1e-11 && (cp - p).length() < 1e-11,
                    "torus closest_point missed seam at ({u},{v}): dist={dist:e}"
                );
            }
        }
    }
}
