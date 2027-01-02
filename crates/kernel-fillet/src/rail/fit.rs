//! The blend surface through its sections.

use kernel_class_a::{SurfaceSeamReport, measure_boundary_mismatch};
use kernel_geom::{NurbsSurface, ParametricSurface};
use kernel_math::{DVec2, DVec3, DVec4};

use crate::error::FilletError;
use crate::rail::space::{RailSpace, split_weights};
use crate::rail::tolerances::BlendTolerances;
use crate::rail::trim::{BlendRail, Joint};

/// Unit component of `v` perpendicular to `axis`, or zero.
pub(crate) fn reject(v: DVec3, axis: DVec3) -> DVec3 {
    let a2 = axis.length_squared();
    let r = if a2 > 0.0 {
        v - axis * (v.dot(axis) / a2)
    } else {
        v
    };
    if r.length() > 1e-9 * v.length() {
        r.normalize()
    } else {
        DVec3::ZERO
    }
}

/// Exact cross-section at one rail parameter.
#[derive(Debug, Clone)]
pub(crate) struct Section {
    /// Homogeneous Bézier control points across the blend, from side A to side B.
    pub rows: Vec<DVec4>,
    /// Contact parameters on the two joined surfaces (ignored for free curves).
    pub uv: [DVec2; 2],
}

impl Section {
    fn point(&self, u: f64) -> DVec3 {
        let mut q = self.rows.clone();
        while q.len() > 1 {
            for i in 0..q.len() - 1 {
                q[i] = (1.0 - u) * q[i] + u * q[i + 1];
            }
            q.pop();
        }
        q[0].truncate() / q[0].w
    }
}

/// A fitted blend with its measurements.
#[derive(Debug, Clone)]
pub(crate) struct BlendFit {
    pub surface: NurbsSurface,
    /// Contact curves, for the sides that lie on a surface.
    pub rails: [Option<BlendRail>; 2],
    pub reports: [SurfaceSeamReport; 2],
    /// Largest distance between the surface and the exact sections.
    pub max_section_deviation: f64,
    pub converged: bool,
}

/// Surface through the rows of homogeneous control points that `rows` gives at any rail parameter,
/// or `None` if this space cannot represent them.
pub(crate) fn fit_rows(
    space: &RailSpace,
    rows: &dyn Fn(f64) -> Result<Vec<DVec4>, FilletError>,
    deg_u: usize,
    knots_u: Vec<f64>,
) -> Result<Option<NurbsSurface>, FilletError> {
    let values = space
        .sites()
        .into_iter()
        .map(rows)
        .collect::<Result<Vec<_>, _>>()?;
    let Some(ctrl) = space.interpolate(&values) else {
        return Ok(None);
    };
    if ctrl.iter().flatten().any(|h| h.w.is_nan() || h.w <= 0.0) {
        return Ok(None);
    }
    let (points, weights) = split_weights(&ctrl);
    Ok(Some(NurbsSurface::new(
        deg_u,
        space.deg,
        knots_u,
        space.knots(),
        ctrl.len(),
        space.spans + space.deg,
        &points,
        &weights,
    )?))
}

/// Interpolates `section`, defined on `[0, 1]`, by a surface with `u` across and `v` along the
/// blend, adding spans until every tolerance is met between the interpolated sections too. It can
/// be less smooth at `breaks`, where the surfaces are.
pub(crate) fn fit_blend(
    section: &dyn Fn(f64) -> Result<Section, FilletError>,
    joints: [Joint; 2],
    (closed, breaks): (bool, &[f64]),
    size: f64,
    tol: &BlendTolerances,
) -> Result<BlendFit, FilletError> {
    let deg_u = section(0.0)?.rows.len() - 1;
    let mut knots_u = vec![0.0; deg_u + 1];
    knots_u.extend(std::iter::repeat_n(1.0, deg_u + 1));
    let mut best: Option<(BlendFit, f64)> = None;
    for space in RailSpace::with_breaks(closed, tol.max_spans, breaks) {
        let Some(surface) = fit_rows(
            &space,
            &|t| section(t).map(|s| s.rows),
            deg_u,
            knots_u.clone(),
        )?
        else {
            continue;
        };

        let checks = space.checks();
        let mut reports = [SurfaceSeamReport::empty(checks.len()); 2];
        let mut uv = [Vec::new(), Vec::new()];
        let mut deviation = 0.0_f64;
        for &v in &checks {
            let s = section(v)?;
            for k in 0..=4 {
                let u = f64::from(k) / 4.0;
                // Only off the surface: along it, the same shape can have other parameters.
                let f = surface.evaluate(u, v);
                let d = f.point - s.point(u);
                let off = f.normal().map_or(d.length(), |n| d.dot(n).abs());
                deviation = deviation.max(off);
            }
            for (i, joint) in joints.iter().enumerate() {
                let Some(host) = joint.host else { continue };
                let f = surface.evaluate(i as f64, v);
                let q = host.foot_or_search(f.point, s.uv[i]);
                uv[i].push(q);
                let t = host.evaluate(q.x, q.y);
                let r = &mut reports[i];
                r.max_position_gap = r.max_position_gap.max((f.point - t.point).length());
                let n = t.normal().ok_or(FilletError::DegenerateCorner)?;
                r.include(&measure_boundary_mismatch(&f, DVec2::new(1.0, 0.0), &t, n));
            }
        }
        let score = (0..2)
            .map(|i| tol.score(&reports[i], joints[i].continuity, size))
            .fold(deviation / tol.position, f64::max);
        if best.as_ref().is_none_or(|b| score < b.1) {
            let mut rails = [None, None];
            for (i, uv) in uv.iter().enumerate() {
                if let Some(host) = &joints[i].host {
                    let end = i as f64;
                    let sign = 1.0 - 2.0 * end;
                    rails[i] = Some(BlendRail::new(
                        surface.extract_iso_u(end)?,
                        checks.clone(),
                        uv,
                        host,
                        closed,
                        |v| surface.evaluate(end, v).du * sign,
                    ));
                }
            }
            let fit = BlendFit {
                surface,
                rails,
                reports,
                max_section_deviation: deviation,
                converged: score <= 1.0,
            };
            best = Some((fit, score));
        }
        if score <= 1.0 {
            break;
        }
    }
    best.map(|b| b.0)
        .ok_or(FilletError::InvalidParameter("blend could not be fitted"))
}

/// Longest run of parameters in `[0, 1]` where `ok` holds, with its ends located by bisection, or
/// `None` if it holds nowhere. A closed rail comes back whole or, when interrupted, as the longest
/// piece that does not cross the start.
///
/// The ends found by bisection are drawn in a little: right at the limit, rounding alone decides
/// whether `ok` holds when the same place is worked out again.
pub(crate) fn valid_range(ok: &dyn Fn(f64) -> bool) -> Option<(f64, f64)> {
    const N: usize = 64;
    let at = |i: usize| i as f64 / N as f64;
    let good = (0..=N).map(|i| ok(at(i))).chain([false]);
    let mut best: Option<(usize, usize)> = None;
    let mut start = None;
    for (i, g) in good.enumerate() {
        match (g, start) {
            (true, None) => start = Some(i),
            (false, Some(s)) => {
                if best.is_none_or(|(a, b)| i - 1 - s > b - a) {
                    best = Some((s, i - 1));
                }
                start = None;
            }
            _ => {}
        }
    }
    let (a, b) = best?;
    let edge = |mut inside: f64, mut outside: f64| {
        for _ in 0..50 {
            let m = 0.5 * (inside + outside);
            if ok(m) {
                inside = m;
            } else {
                outside = m;
            }
        }
        inside
    };
    let lo = if a == 0 { 0.0 } else { edge(at(a), at(a - 1)) };
    let hi = if b == N { 1.0 } else { edge(at(b), at(b + 1)) };
    let inset = 1e-10 * (hi - lo);
    let (lo, hi) = (
        if a == 0 { lo } else { lo + inset },
        if b == N { hi } else { hi - inset },
    );
    (hi > lo).then_some((lo, hi))
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn valid_range_finds_the_ends_of_the_longest_run() {
        let ok = |t: f64| (0.1..0.2).contains(&t) || (0.43..0.9).contains(&t);
        let (a, b) = valid_range(&ok).unwrap();
        assert!((a - 0.43).abs() < 1e-9 && (b - 0.9).abs() < 1e-9);
        // Off the limit by more than rounding, so that the ends hold when worked out again.
        assert!(a - 0.43 > 1e-12 && 0.9 - b > 1e-12);
        assert_eq!(valid_range(&|_| true), Some((0.0, 1.0)));
        assert_eq!(valid_range(&|_| false), None);
    }
}
