//! Knots of curves: adding and removing them, splitting, raising the degree, and making several curves alike.

use kernel_math::{DVec4, find_knot_span};

use crate::curves::nurbs::NurbsCurve;
use crate::traits::{GeomError, ParametricCurve};

impl NurbsCurve {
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
            .ok_or(GeomError::InvalidParameter(
                "split knot missing after insertion",
            ))?;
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
        let knots: Vec<f64> = self.knots.iter().map(|&k| t0 + (k - a) * scale).collect();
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
            let first_u = cur
                .knots
                .iter()
                .position(|&k| (k - u).abs() <= 1e-12)
                .unwrap();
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
                temp[ii] = scale4(
                    sub4(cur.ctrl_hom[i], (1.0 - alfi) * temp[ii - 1]),
                    1.0 / alfi,
                );
                temp[jj] = scale4(
                    sub4(cur.ctrl_hom[j], alfj * temp[jj + 1]),
                    1.0 / (1.0 - alfj),
                );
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

pub(crate) fn remap_knots(
    knots: &[f64],
    old_lo: f64,
    old_hi: f64,
    new_lo: f64,
    new_hi: f64,
) -> Vec<f64> {
    let span = (old_hi - old_lo).abs().max(1e-300);
    let scale = (new_hi - new_lo) / span;
    let end_tol = 1e-13 * span;
    let mut out: Vec<f64> = knots
        .iter()
        .map(|&k| {
            if (k - old_lo).abs() <= end_tol {
                new_lo
            } else if (k - old_hi).abs() <= end_tol {
                new_hi
            } else {
                new_lo + (k - old_lo) * scale
            }
        })
        .collect();
    for i in 1..out.len() {
        if out[i] < out[i - 1] {
            out[i] = out[i - 1];
        }
    }
    out
}

/// Ensures all curves in `curves` (same degree and domain) share an identical knot vector by
/// inserting any missing interior knot multiplicities via lossless Boehm knot insertion.
pub(crate) fn unify_curve_knots(curves: &mut [NurbsCurve]) -> Result<(), GeomError> {
    if curves.len() <= 1 {
        return Ok(());
    }
    let (d0, d1) = curves[0].domain();
    let span = (d1 - d0).abs().max(1e-300);
    let eq_tol = 1e-12 * span;
    let knot_tol = 1e-11 * span;

    let ref_knots = curves[0].knots();
    let all_same = curves[1..].iter().all(|c| {
        c.knots().len() == ref_knots.len()
            && c.knots()
                .iter()
                .zip(ref_knots.iter())
                .all(|(&a, &b)| (a - b).abs() <= eq_tol)
    });
    if all_same {
        return Ok(());
    }

    let mut target: Vec<(f64, usize)> = Vec::new();
    for c in curves.iter() {
        let mut local: Vec<(f64, usize)> = Vec::new();
        for &k in c.knots() {
            if k <= d0 + eq_tol || k >= d1 - eq_tol {
                continue;
            }
            if let Some(last) = local.last_mut()
                && (last.0 - k).abs() <= knot_tol
            {
                last.1 += 1;
            } else {
                local.push((k, 1));
            }
        }
        for (u, m) in local {
            if let Some(entry) = target
                .iter_mut()
                .find(|(tu, _)| (*tu - u).abs() <= knot_tol)
            {
                entry.1 = entry.1.max(m);
            } else {
                target.push((u, m));
            }
        }
    }
    target.sort_by(|a, b| a.0.total_cmp(&b.0));

    for c in curves.iter_mut() {
        for &(u, mult) in &target {
            let cur_mult = c
                .knots()
                .iter()
                .filter(|&&kv| (kv - u).abs() <= knot_tol)
                .count();
            for _ in cur_mult..mult {
                *c = c.insert_knot(u)?;
            }
        }
    }
    Ok(())
}
