//! Knots of surfaces: adding them, splitting, curves along them, and raising the degrees.

use kernel_math::{DVec4, bspline_basis_derivs, find_knot_span};

use crate::curves::knots::{remap_knots, unify_curve_knots};
use crate::curves::nurbs::NurbsCurve;
use crate::surfaces::nurbs::NurbsSurface;
use crate::traits::{GeomError, ParametricSurface};

impl NurbsSurface {
    /// Exact Boehm knot insertion along the `u` direction at `u_new` (preserves geometry identically).
    pub fn insert_knot_u(&self, u_new: f64) -> Result<Self, GeomError> {
        let (u0, u1) = self.domain_u();
        if u_new < u0 || u_new > u1 {
            return Err(GeomError::InvalidParameter(
                "u_new outside surface domain_u",
            ));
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
            return Err(GeomError::InvalidParameter(
                "v_new outside surface domain_v",
            ));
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

    /// Exact affine knot reparameterization mapping `domain_u` onto `[u0, u1]` and `domain_v`
    /// onto `[v0, v1]` without altering the 3D surface geometry.
    pub fn reparameterize(&self, u0: f64, u1: f64, v0: f64, v1: f64) -> Result<Self, GeomError> {
        if !(u0.is_finite() && u1.is_finite() && u1 > u0) {
            return Err(GeomError::InvalidParameter(
                "target u domain must satisfy u0 < u1",
            ));
        }
        if !(v0.is_finite() && v1.is_finite() && v1 > v0) {
            return Err(GeomError::InvalidParameter(
                "target v domain must satisfy v0 < v1",
            ));
        }
        let (au, bu) = self.domain_u();
        let (av, bv) = self.domain_v();
        let knots_u = remap_knots(&self.knots_u, au, bu, u0, u1);
        let knots_v = remap_knots(&self.knots_v, av, bv, v0, v1);
        Ok(Self {
            deg_u: self.deg_u,
            deg_v: self.deg_v,
            knots_u,
            knots_v,
            nu: self.nu,
            nv: self.nv,
            ctrl_hom: self.ctrl_hom.clone(),
        })
    }

    /// Exact lossless degree elevation by `+1` in the `u` direction for arbitrary multi-span
    /// rational NURBS surfaces, reusing [`NurbsCurve::elevate_degree`] column-wise and unifying
    /// knot vectors across all `v` columns.
    pub fn elevate_u(&self) -> Result<Self, GeomError> {
        let mut cols = Vec::with_capacity(self.nv);
        let mut pts = Vec::with_capacity(self.nu);
        let mut wts = Vec::with_capacity(self.nu);
        for j in 0..self.nv {
            pts.clear();
            wts.clear();
            for i in 0..self.nu {
                let h = self.ctrl_hom[i * self.nv + j];
                pts.push(h.truncate() / h.w);
                wts.push(h.w);
            }
            let curve = NurbsCurve::new(self.deg_u, self.knots_u.clone(), &pts, &wts)?;
            cols.push(curve.elevate_degree()?);
        }
        unify_curve_knots(&mut cols)?;

        let new_deg_u = self.deg_u + 1;
        let new_nu = cols[0].control_points_hom().len();
        let new_knots_u = cols[0].knots().to_vec();
        let mut new_ctrl = vec![DVec4::ZERO; new_nu * self.nv];
        for (j, col) in cols.iter().enumerate() {
            for (i, &h) in col.control_points_hom().iter().enumerate() {
                new_ctrl[i * self.nv + j] = h;
            }
        }
        Ok(Self {
            deg_u: new_deg_u,
            deg_v: self.deg_v,
            knots_u: new_knots_u,
            knots_v: self.knots_v.clone(),
            nu: new_nu,
            nv: self.nv,
            ctrl_hom: new_ctrl,
        })
    }

    /// Exact lossless degree elevation by `+1` in the `v` direction for arbitrary multi-span
    /// rational NURBS surfaces, reusing [`NurbsCurve::elevate_degree`] row-wise and unifying
    /// knot vectors across all `u` rows.
    pub fn elevate_v(&self) -> Result<Self, GeomError> {
        let mut rows = Vec::with_capacity(self.nu);
        let mut pts = Vec::with_capacity(self.nv);
        let mut wts = Vec::with_capacity(self.nv);
        for i in 0..self.nu {
            pts.clear();
            wts.clear();
            for j in 0..self.nv {
                let h = self.ctrl_hom[i * self.nv + j];
                pts.push(h.truncate() / h.w);
                wts.push(h.w);
            }
            let curve = NurbsCurve::new(self.deg_v, self.knots_v.clone(), &pts, &wts)?;
            rows.push(curve.elevate_degree()?);
        }
        unify_curve_knots(&mut rows)?;

        let new_deg_v = self.deg_v + 1;
        let new_nv = rows[0].control_points_hom().len();
        let new_knots_v = rows[0].knots().to_vec();
        let mut new_ctrl = vec![DVec4::ZERO; self.nu * new_nv];
        for (i, row) in rows.iter().enumerate() {
            for (j, &h) in row.control_points_hom().iter().enumerate() {
                new_ctrl[i * new_nv + j] = h;
            }
        }
        Ok(Self {
            deg_u: self.deg_u,
            deg_v: new_deg_v,
            knots_u: self.knots_u.clone(),
            knots_v: new_knots_v,
            nu: self.nu,
            nv: new_nv,
            ctrl_hom: new_ctrl,
        })
    }
}
