//! Curves on surfaces: the nearest one, or one along a direction.

use kernel_math::{DVec2, DVec3, solve_spd_multi_rhs};

use crate::traits::{GeomError, ParametricCurve, ParametricSurface};

/// Result of projecting a 3D curve orthogonally onto a `ParametricSurface` (Curve-on-Surface / CoS).
#[derive(Debug, Clone)]
pub struct CurveOnSurface {
    /// Synchronized 2D parametric `(u, v)` coordinates on the target surface.
    pub pcurve_uv: Vec<DVec2>,
    /// Exact 3D points evaluated on the target surface `S(u_k, v_k)`.
    pub points_3d: Vec<DVec3>,
    /// Maximum orthogonal projection distance `||S(u, v) - C(t)||` across all samples.
    pub max_distance: f64,
    /// Maximum tangential orthogonality error `|((S - C) · S_u)| / (||S - C|| ||S_u||)`.
    pub max_orthogonality_err: f64,
}

/// Projects a single 3D point orthogonally onto `surf` starting from `(u_init, v_init)` via damped
/// Gauss–Newton minimization of `0.5 * ||S(u, v) - target||^2`.
fn project_point_newton<S: ParametricSurface>(
    surf: &S,
    target: DVec3,
    u_init: f64,
    v_init: f64,
) -> (f64, f64, DVec3) {
    let (u0, u1) = surf.domain_u();
    let (v0, v1) = surf.domain_v();
    let mut u = u_init.clamp(u0, u1);
    let mut v = v_init.clamp(v0, v1);

    for _ in 0..24 {
        let e = surf.evaluate(u, v);
        let r = e.point - target;
        let g0 = r.dot(e.du);
        let g1 = r.dot(e.dv);
        if g0.abs() < 1e-12 && g1.abs() < 1e-12 {
            return (u, v, e.point);
        }
        // Full Gauss–Newton + second-order curvature Hessian with Levenberg damping for SPD guarantee
        let j00 = e.du.dot(e.du) + r.dot(e.duu).max(-0.5 * e.du.dot(e.du)) + 1e-10;
        let j01 = e.du.dot(e.dv) + r.dot(e.duv);
        let j11 = e.dv.dot(e.dv) + r.dot(e.dvv).max(-0.5 * e.dv.dot(e.dv)) + 1e-10;
        let a = [j00, j01, j01, j11];
        let b = [-g0, -g1];

        let step = if let Ok(sol) = solve_spd_multi_rhs(2, 1, &a, &b) {
            (sol[0], sol[1])
        } else {
            // Pure Gauss–Newton fallback (always SPD!)
            let gn = [
                e.du.dot(e.du) + 1e-9,
                e.du.dot(e.dv),
                e.du.dot(e.dv),
                e.dv.dot(e.dv) + 1e-9,
            ];
            match solve_spd_multi_rhs(2, 1, &gn, &b) {
                Ok(sol) => (sol[0], sol[1]),
                Err(_) => break,
            }
        };

        let cur_err2 = r.length_squared();
        let mut alpha = 1.0;
        let mut accepted = false;
        for _ in 0..8 {
            let un = (u + alpha * step.0).clamp(u0, u1);
            let vn = (v + alpha * step.1).clamp(v0, v1);
            let en = surf.evaluate(un, vn);
            if (en.point - target).length_squared() <= cur_err2 + 1e-15 {
                u = un;
                v = vn;
                accepted = true;
                break;
            }
            alpha *= 0.5;
        }
        if !accepted || (step.0 * step.0 + step.1 * step.1).sqrt() * alpha < 1e-13 {
            break;
        }
    }

    let pt = surf.evaluate(u, v).point;
    (u, v, pt)
}

/// Projects any 3D styling curve `curve` orthogonally onto any `ParametricSurface` `surf`
/// (**Curve-on-Surface / CoS**), using coarse grid seeding + warm-started damped Newton refinement.
pub fn project_curve_onto_surface<C: ParametricCurve, S: ParametricSurface>(
    curve: &C,
    surf: &S,
    samples: usize,
) -> CurveOnSurface {
    let n = samples.max(4);
    let (t0, t1) = curve.domain();
    let (u0, u1) = surf.domain_u();
    let (v0, v1) = surf.domain_v();

    let seeds = seeds(surf);
    let mut pcurve_uv = Vec::with_capacity(n);
    let mut points_3d = Vec::with_capacity(n);
    let mut max_dist = 0.0_f64;
    let mut max_ortho_err = 0.0_f64;
    let mut before = None;

    for k in 0..n {
        let t = t0 + (t1 - t0) * (k as f64) / ((n - 1) as f64);
        let target = curve.evaluate(t).point;

        let (uv, pt) = nearest_from(surf, &seeds, before, target);
        let (u, v) = (uv.x, uv.y);
        before = Some(uv);

        let dist = (pt - target).length();
        max_dist = max_dist.max(dist);

        // Check orthogonality condition when point is strictly interior and off-surface
        if dist > 1e-9 && u > u0 + 1e-6 && u < u1 - 1e-6 && v > v0 + 1e-6 && v < v1 - 1e-6 {
            let e = surf.evaluate(u, v);
            let r = (pt - target) / dist;
            let ou = r.dot(e.du.normalize()).abs();
            let ov = r.dot(e.dv.normalize()).abs();
            max_ortho_err = max_ortho_err.max(ou).max(ov);
        }

        pcurve_uv.push(uv);
        points_3d.push(pt);
    }

    CurveOnSurface {
        pcurve_uv,
        points_3d,
        max_distance: max_dist,
        max_orthogonality_err: max_ortho_err,
    }
}

/// Steps across a surface for the points to start from.
const SEEDS: u32 = 24;

/// Points all over a surface, to start from.
fn seeds<S: ParametricSurface>(surf: &S) -> Vec<(DVec2, DVec3)> {
    let (u, v) = (surf.domain_u(), surf.domain_v());
    let at = |d: (f64, f64), k: u32| d.0 + (d.1 - d.0) * f64::from(k) / f64::from(SEEDS);
    (0..=SEEDS)
        .flat_map(|i| (0..=SEEDS).map(move |j| (i, j)))
        .map(|(i, j)| DVec2::new(at(u, i), at(v, j)))
        .map(|q| (q, surf.evaluate(q.x, q.y).point))
        .collect()
}

fn nearest_from<S: ParametricSurface>(
    surf: &S,
    seeds: &[(DVec2, DVec3)],
    before: Option<DVec2>,
    target: DVec3,
) -> (DVec2, DVec3) {
    let far = |p: DVec3| (p - target).length_squared();
    let of = |from: &mut dyn Iterator<Item = DVec2>| {
        from.map(|q| project_point_newton(surf, target, q.x, q.y))
            .map(|(u, v, p)| (DVec2::new(u, v), p))
            .min_by(|a, b| far(a.1).total_cmp(&far(b.1)))
    };
    let best = |keep: &dyn Fn(DVec2) -> bool| {
        (seeds.iter().filter(|s| keep(s.0)))
            .min_by(|a, b| far(a.1).total_cmp(&far(b.1)))
            .map(|s| s.0)
    };
    let Some(mut found) = of(&mut best(&|_| true).into_iter().chain(before)) else {
        return (DVec2::ZERO, target);
    };
    // From the nearest place it can go down the wrong side of a crest, so that the next ones count
    // too, unless the point is on the surface anyway.
    if far(found.1) > 1e-20 {
        let mut close: [Option<(f64, DVec2)>; 6] = [None; 6];
        for (q, p) in seeds {
            let d = far(*p);
            let at = close.iter().position(|c| c.is_none_or(|c| d < c.0));
            if let Some(k) = at {
                close[k..].rotate_right(1);
                close[k] = Some((d, *q));
            }
        }
        let others = close.iter().skip(1).flatten().map(|c| c.1);
        if let Some(other) = of(&mut others.into_iter())
            && far(other.1) < far(found.1) * (1.0 - 1e-9)
        {
            found = other;
        }
    }
    // The search ends at a side, but the surface may go on behind it: at a seam on the other side,
    // and at a pole in another direction. So it starts again from the lines beside those sides.
    let (u, v) = (surf.domain_u(), surf.domain_v());
    let on = |x: f64, d: (f64, f64)| (x - d.0).min(d.1 - x) <= 1e-9 * (d.1 - d.0);
    let beside = |x: f64, d: (f64, f64), side: f64| {
        let step = (d.1 - d.0) / f64::from(SEEDS);
        (x - (side + if side == d.0 { step } else { -step })).abs() < 0.5 * step
    };
    let (in_u, in_v) = (on(found.0.x, u), on(found.0.y, v));
    if (in_u || in_v) && far(found.1) > 1e-20 {
        let lines = [
            in_u.then(|| best(&|q| beside(q.x, u, u.0))),
            in_u.then(|| best(&|q| beside(q.x, u, u.1))),
            in_v.then(|| best(&|q| beside(q.y, v, v.0))),
            in_v.then(|| best(&|q| beside(q.y, v, v.1))),
        ];
        if let Some(other) = of(&mut lines.into_iter().flatten().flatten())
            && far(other.1) < far(found.1) * (1.0 - 1e-9)
        {
            found = other;
        }
    }
    found
}

/// The parameters of the point of a surface that is nearest to `target`, and the point.
pub fn nearest_on_surface<S: ParametricSurface>(surf: &S, target: DVec3) -> (DVec2, DVec3) {
    NearestOn::new(surf).find(target)
}

/// Finds the nearest points of one surface for many others.
#[derive(Debug, Clone)]
pub struct NearestOn<'a, S: ParametricSurface> {
    surface: &'a S,
    seeds: Vec<(DVec2, DVec3)>,
}

impl<'a, S: ParametricSurface> NearestOn<'a, S> {
    pub fn new(surface: &'a S) -> Self {
        let seeds = seeds(surface);
        Self { surface, seeds }
    }

    /// The parameters of the nearest point, and the point.
    pub fn find(&self, target: DVec3) -> (DVec2, DVec3) {
        nearest_from(self.surface, &self.seeds, None, target)
    }

    pub fn distance(&self, target: DVec3) -> f64 {
        (self.find(target).1 - target).length()
    }
}

/// The parts of a smooth curve that lie over a surface, each point moved to the nearest one on it.
/// Where the curve goes over an edge its part ends on that edge.
pub fn curve_over_surface<C: ParametricCurve, S: ParametricSurface>(
    curve: &C,
    surf: &S,
) -> Vec<Vec<DVec2>> {
    const N: u32 = 240;
    let seeds = seeds(surf);
    let (t0, t1) = curve.domain();
    let (u, v) = (surf.domain_u(), surf.domain_v());
    let size = {
        let b = surf.bounding_box();
        (b.max() - b.min()).length()
    };
    let at = |t: f64, before: Option<DVec2>| {
        let target = curve.evaluate(t).point;
        let (q, p) = nearest_from(surf, &seeds, before, target);
        let on = |x: f64, d: (f64, f64)| (x - d.0).min(d.1 - x) <= 1e-9 * (d.1 - d.0);
        // Beside the surface if the way there leans over an edge.
        let way = target - p;
        let e = surf.evaluate(q.x, q.y);
        let lean = |d: DVec3| way.dot(d).abs() > 1e-3 * way.length() * d.length();
        let beside = way.length() > 1e-6 * size
            && ((on(q.x, u) && lean(e.du)) || (on(q.y, v) && lean(e.dv)));
        (q, !beside)
    };
    let mut parts: Vec<Vec<DVec2>> = Vec::new();
    let mut last: Option<(f64, DVec2, bool)> = None;
    for k in 0..=N {
        let t = t0 + (t1 - t0) * f64::from(k) / f64::from(N);
        let (q, over) = at(t, last.map(|l| l.1));
        // The place where it goes over the edge.
        let edge = last.filter(|l| l.2 != over).map(|(mut a, from, was)| {
            let (mut b, mut q) = (t, if was { from } else { q });
            for _ in 0..40 {
                let mid = 0.5 * (a + b);
                let (m, o) = at(mid, Some(q));
                if o {
                    q = m;
                }
                if o == was { a = mid } else { b = mid }
            }
            at(if was { b } else { a }, Some(q)).0
        });
        if over && last.is_none_or(|l| !l.2) {
            parts.push(Vec::new());
        }
        if let Some(part) = parts.last_mut()
            && (over || edge.is_some())
        {
            part.extend(edge);
            if over {
                part.push(q);
            }
        }
        last = Some((t, q, over));
    }
    parts.retain(|p| p.len() > 1);
    parts
}

/// Alias **Project Curve (Curve-on-Surface)** projection mode.
#[derive(Debug, Clone, Copy, PartialEq)]
pub enum ProjectMode {
    /// Orthogonal closest-point projection along the surface normal.
    Normal,
    /// Parallel ray projection along an arbitrary 3D vector (e.g. view axis).
    Direction(DVec3),
}

/// Alias **Project Curve (CoS)**: projects `curve` onto `surface` either orthogonally (`Normal`)
/// or along a parallel vector (`Direction`), returning synchronized UV pcurves and 3D points.
pub fn project_curve_onto_surface_directed<C: ParametricCurve, S: ParametricSurface>(
    curve: &C,
    surface: &S,
    mode: ProjectMode,
    samples: usize,
) -> Result<CurveOnSurface, GeomError> {
    match mode {
        ProjectMode::Normal => Ok(project_curve_onto_surface(curve, surface, samples)),
        ProjectMode::Direction(dir_raw) => {
            if dir_raw.length_squared() < 1e-18 {
                return Err(GeomError::InvalidParameter(
                    "projection direction cannot be zero",
                ));
            }
            let dir = dir_raw.normalize();
            let n = samples.max(4);
            let (t0, t1) = curve.domain();
            let (u0, u1) = surface.domain_u();
            let (v0, v1) = surface.domain_v();
            let per_u = surface.is_periodic_u();
            let per_v = surface.is_periodic_v();

            let mut pcurve_uv = Vec::with_capacity(n);
            let mut points_3d = Vec::with_capacity(n);
            let mut max_dist = 0.0_f64;

            // Coarse 12x12 seed grid for first ray hit
            let seed_uv = |origin: DVec3, hint: Option<DVec2>| -> (f64, f64, f64) {
                let mut best_u = hint.map_or(0.5 * (u0 + u1), |h| h.x);
                let mut best_v = hint.map_or(0.5 * (v0 + v1), |h| h.y);
                let mut best_perp2 = f64::INFINITY;
                let mut best_lam = 0.0_f64;
                let check =
                    |u: f64, v: f64, bu: &mut f64, bv: &mut f64, bp2: &mut f64, bl: &mut f64| {
                        let p = surface.evaluate(u, v).point;
                        let w = p - origin;
                        let lam = w.dot(dir);
                        let perp = w - dir * lam;
                        let p2 = perp.length_squared();
                        if p2 < *bp2 {
                            *bp2 = p2;
                            *bu = u;
                            *bv = v;
                            *bl = lam;
                        }
                    };
                if let Some(h) = hint {
                    check(
                        h.x,
                        h.y,
                        &mut best_u,
                        &mut best_v,
                        &mut best_perp2,
                        &mut best_lam,
                    );
                }
                if best_perp2 > 1e-4 {
                    for iu in 0..=12 {
                        let u = u0 + (u1 - u0) * (iu as f64) / 12.0;
                        for iv in 0..=12 {
                            let v = v0 + (v1 - v0) * (iv as f64) / 12.0;
                            check(
                                u,
                                v,
                                &mut best_u,
                                &mut best_v,
                                &mut best_perp2,
                                &mut best_lam,
                            );
                        }
                    }
                }
                (best_u, best_v, best_lam)
            };

            let mut prev_uv: Option<DVec2> = None;
            for k in 0..n {
                let t = t0 + (t1 - t0) * (k as f64) / ((n - 1) as f64);
                let c_pt = curve.evaluate(t).point;
                let (mut u, mut v, mut lam) = seed_uv(c_pt, prev_uv);

                // Exact 3x3 Newton on S(u, v) - (c_pt + lam * dir) = 0
                for _ in 0..24 {
                    let e = surface.evaluate(u, v);
                    let r = e.point - (c_pt + dir * lam);
                    if r.length() < 1e-12 {
                        break;
                    }
                    let c0 = e.du;
                    let c1 = e.dv;
                    let c2 = -dir;
                    let det = c0.dot(c1.cross(c2));
                    if det.abs() < 1e-18 {
                        break;
                    }
                    let inv = 1.0 / det;
                    let du = (-r).dot(c1.cross(c2)) * inv;
                    let dv = c0.dot((-r).cross(c2)) * inv;
                    let dlam = c0.dot(c1.cross(-r)) * inv;
                    let u_next = if per_u {
                        u0 + (u + du - u0).rem_euclid(u1 - u0)
                    } else {
                        (u + du).clamp(u0, u1)
                    };
                    let v_next = if per_v {
                        v0 + (v + dv - v0).rem_euclid(v1 - v0)
                    } else {
                        (v + dv).clamp(v0, v1)
                    };
                    u = u_next;
                    v = v_next;
                    lam += dlam;
                    if du.abs() + dv.abs() < 1e-13 {
                        break;
                    }
                }
                let sp = surface.evaluate(u, v).point;
                let ray_err = (sp - (c_pt + dir * lam)).length();
                max_dist = max_dist.max(ray_err);
                pcurve_uv.push(DVec2::new(u, v));
                points_3d.push(sp);
                prev_uv = Some(DVec2::new(u, v));
            }

            Ok(CurveOnSurface {
                pcurve_uv,
                points_3d,
                max_distance: max_dist,
                max_orthogonality_err: 0.0,
            })
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::curves::bezier::BezierCurve;
    use crate::surfaces::analytic::Sphere;
    use std::f64::consts::PI;

    #[test]
    fn curve_on_surface_projects_orthogonally_onto_sphere() {
        let sph = Sphere::new(DVec3::ZERO, 2.0).unwrap();
        let arc_outside = BezierCurve::new(vec![
            DVec3::new(3.0, 0.0, -0.5),
            DVec3::new(2.5, 2.5, 0.5),
            DVec3::new(0.0, 3.0, 0.8),
        ])
        .unwrap();
        let cos = project_curve_onto_surface(&arc_outside, &sph, 25);
        assert_eq!(cos.points_3d.len(), 25);
        assert!(
            cos.max_orthogonality_err < 1e-8,
            "CoS orthogonality error too high: {}",
            cos.max_orthogonality_err
        );
        for &p in &cos.points_3d {
            assert!((p.length() - 2.0).abs() < 1e-11);
        }
        // Check projection hits exact radial direction on sphere
        let mid_c = arc_outside.evaluate(0.5).point;
        let expected_mid = mid_c.normalize() * 2.0;
        assert!((cos.points_3d[12] - expected_mid).length() < 1e-8);
        let _ = PI;
    }
}
