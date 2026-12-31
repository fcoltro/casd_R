use kernel_geom::{
    GeomError, NurbsCurve, Parameterization, ParametricSurface, interpolate_ep_curve,
};
use kernel_math::{DVec3, LocalFrame, solve_spd_multi_rhs};

use crate::singular::{SingularKind, SingularPoint, isolate_singular_points};
use crate::subdivide::{OverlapCell, find_intersection_seeds};

/// Configuration for certified Surface-Surface Intersection (SSI).
#[derive(Debug, Clone, Copy)]
pub struct SsiConfig {
    /// Maximum subdivision depth for certified seed isolation (default `8`).
    pub max_subdivision_depth: usize,
    /// Target 3D intersection residual tolerance (default `1e-10`).
    pub tolerance: f64,
    /// Nominal 3D step size during predictor-corrector marching (default `0.08`).
    pub step_size: f64,
    /// Maximum points per marched intersection branch.
    pub max_steps_per_branch: usize,
}

impl Default for SsiConfig {
    fn default() -> Self {
        Self {
            max_subdivision_depth: 8,
            tolerance: 1e-10,
            step_size: 0.08,
            max_steps_per_branch: 2000,
        }
    }
}

/// Synchronized intersection sample holding exact 3D position and both 2D parameter coordinates.
#[derive(Debug, Clone, Copy)]
pub struct IntersectionPoint {
    pub point: DVec3,
    pub ua: f64,
    pub va: f64,
    pub ub: f64,
    pub vb: f64,
}

/// A traced intersection curve branch between two surfaces.
#[derive(Debug, Clone)]
pub struct IntersectionCurve {
    pub points: Vec<IntersectionPoint>,
    pub is_closed: bool,
}

impl IntersectionCurve {
    /// Fits an Alias-ready smooth 3D `NurbsCurve` interpolating the marched intersection samples.
    pub fn to_nurbs_curve(&self) -> Result<NurbsCurve, GeomError> {
        if self.points.len() < 2 {
            return Err(GeomError::InvalidParameter(
                "intersection curve needs at least 2 points",
            ));
        }
        let mut pts: Vec<DVec3> = self.points.iter().map(|p| p.point).collect();
        if self.is_closed
            && (pts[0] - *pts.last().unwrap()).length() > 1e-9
        {
            pts.push(pts[0]);
        }
        // Filter duplicate consecutive points so the interpolation matrix is strictly non-singular
        let mut clean = Vec::with_capacity(pts.len());
        for p in pts {
            if clean
                .last()
                .is_none_or(|&prev: &DVec3| (p - prev).length() > 1e-9)
            {
                clean.push(p);
            }
        }
        if clean.len() < 2 {
            return Err(GeomError::InvalidParameter(
                "degenerate intersection curve",
            ));
        }
        let deg = 3.min(clean.len() - 1);
        interpolate_ep_curve(&clean, deg, Parameterization::ChordLength)
    }
}

/// Complete output of `intersect_surfaces`.
#[derive(Debug, Clone)]
pub struct SsiResult {
    pub curves: Vec<IntersectionCurve>,
    pub overlap_cells: Vec<OverlapCell>,
    /// Isolated and differentially classified singular/tangent points (deflated Newton + ΔII).
    pub singular_points: Vec<SingularPoint>,
    pub max_residual: f64,
}

#[inline]
fn wrap_periodic(x: f64, dom: (f64, f64), periodic: bool) -> f64 {
    if !periodic {
        return x;
    }
    let span = dom.1 - dom.0;
    if span <= 0.0 {
        return x;
    }
    dom.0 + (x - dom.0).rem_euclid(span)
}

#[inline]
fn param_in_domain(x: f64, dom: (f64, f64), periodic: bool, eps: f64) -> bool {
    periodic || (x >= dom.0 - eps && x <= dom.1 + eps)
}

/// Projects `(ua, va, ub, vb)` onto the exact intersection manifold `S_A(ua, va) = S_B(ub, vb)`
/// inside a translation-only `LocalFrame` via damped 4-variable Newton–Raphson,
/// handling periodic parameters seamlessly.
#[allow(clippy::too_many_arguments)]
fn newton_project<SA: ParametricSurface, SB: ParametricSurface>(
    surf_a: &SA,
    surf_b: &SB,
    frame: LocalFrame,
    mut ua: f64,
    mut va: f64,
    mut ub: f64,
    mut vb: f64,
    tol: f64,
) -> Option<(IntersectionPoint, f64)> {
    let dua = surf_a.domain_u();
    let dva = surf_a.domain_v();
    let dub = surf_b.domain_u();
    let dvb = surf_b.domain_v();
    let pua = surf_a.is_periodic_u();
    let pva = surf_a.is_periodic_v();
    let pub_ = surf_b.is_periodic_u();
    let pvb = surf_b.is_periodic_v();

    let span_a = (dua.1 - dua.0).max(dva.1 - dva.0);
    let span_b = (dub.1 - dub.0).max(dvb.1 - dvb.0);
    let max_step_a = 0.25 * span_a;
    let max_step_b = 0.25 * span_b;

    for _ in 0..40 {
        ua = wrap_periodic(ua, dua, pua);
        va = wrap_periodic(va, dva, pva);
        ub = wrap_periodic(ub, dub, pub_);
        vb = wrap_periodic(vb, dvb, pvb);

        let ea = surf_a.evaluate(ua, va);
        let eb = surf_b.evaluate(ub, vb);
        let pa = frame.to_local(ea.point);
        let pb = frame.to_local(eb.point);
        let r = pa - pb;
        let err = r.length();
        if err < tol {
            if param_in_domain(ua, dua, pua, 1e-7)
                && param_in_domain(va, dva, pva, 1e-7)
                && param_in_domain(ub, dub, pub_, 1e-7)
                && param_in_domain(vb, dvb, pvb, 1e-7)
            {
                return Some((
                    IntersectionPoint {
                        point: frame.to_world(0.5 * (pa + pb)),
                        ua: if pua { ua } else { ua.clamp(dua.0, dua.1) },
                        va: if pva { va } else { va.clamp(dva.0, dva.1) },
                        ub: if pub_ { ub } else { ub.clamp(dub.0, dub.1) },
                        vb: if pvb { vb } else { vb.clamp(dvb.0, dvb.1) },
                    },
                    err,
                ));
            }
            return None;
        }

        // 3x4 Jacobian columns: [Au, Av, -Bu, -Bv]
        let j = [ea.du, ea.dv, -eb.du, -eb.dv];
        let mut g = [0.0; 9];
        for col in &j {
            let c = [col.x, col.y, col.z];
            for row_i in 0..3 {
                for col_j in 0..3 {
                    g[row_i * 3 + col_j] += c[row_i] * c[col_j];
                }
            }
        }
        g[0] += 1e-12;
        g[4] += 1e-12;
        g[8] += 1e-12;

        let rhs = [r.x, r.y, r.z];
        let lam = solve_spd_multi_rhs(3, 1, &g, &rhs).ok()?;
        let lam_v = DVec3::new(lam[0], lam[1], lam[2]);

        let dq0 = -j[0].dot(lam_v);
        let dq1 = -j[1].dot(lam_v);
        let dq2 = -j[2].dot(lam_v);
        let dq3 = -j[3].dot(lam_v);

        let step_a = (dq0 * dq0 + dq1 * dq1).sqrt();
        let step_b = (dq2 * dq2 + dq3 * dq3).sqrt();
        let scale = (max_step_a / step_a.max(max_step_a)).min(max_step_b / step_b.max(max_step_b));

        ua += dq0 * scale;
        va += dq1 * scale;
        ub += dq2 * scale;
        vb += dq3 * scale;

        if !param_in_domain(ua, dua, pua, 0.5 * span_a)
            || !param_in_domain(va, dva, pva, 0.5 * span_a)
            || !param_in_domain(ub, dub, pub_, 0.5 * span_b)
            || !param_in_domain(vb, dvb, pvb, 0.5 * span_b)
        {
            return None;
        }
    }

    ua = wrap_periodic(ua, dua, pua);
    va = wrap_periodic(va, dva, pva);
    ub = wrap_periodic(ub, dub, pub_);
    vb = wrap_periodic(vb, dvb, pvb);
    let ea = surf_a.evaluate(ua, va);
    let eb = surf_b.evaluate(ub, vb);
    let pa = frame.to_local(ea.point);
    let pb = frame.to_local(eb.point);
    let err = (pa - pb).length();
    if err < tol * 100.0
        && param_in_domain(ua, dua, pua, 1e-6)
        && param_in_domain(va, dva, pva, 1e-6)
        && param_in_domain(ub, dub, pub_, 1e-6)
        && param_in_domain(vb, dvb, pvb, 1e-6)
    {
        Some((
            IntersectionPoint {
                point: frame.to_world(0.5 * (pa + pb)),
                ua: if pua { ua } else { ua.clamp(dua.0, dua.1) },
                va: if pva { va } else { va.clamp(dva.0, dva.1) },
                ub: if pub_ { ub } else { ub.clamp(dub.0, dub.1) },
                vb: if pvb { vb } else { vb.clamp(dvb.0, dvb.1) },
            },
            err,
        ))
    } else {
        None
    }
}

/// Refines an intersection branch right onto the exact domain boundary edge via bisection
/// when a full march step exits a non-periodic surface boundary (eliminating boundary gaps).
#[allow(clippy::too_many_arguments)]
fn refine_boundary_hit<SA: ParametricSurface, SB: ParametricSurface>(
    surf_a: &SA,
    surf_b: &SB,
    frame: LocalFrame,
    cur: IntersectionPoint,
    dua: f64,
    dva: f64,
    dub: f64,
    dvb: f64,
    tol: f64,
) -> Option<(IntersectionPoint, f64)> {
    let mut lo = 0.0_f64;
    let mut hi = 1.0_f64;
    let mut best: Option<(IntersectionPoint, f64)> = None;
    for _ in 0..24 {
        let mid = 0.5 * (lo + hi);
        if let Some(hit) = newton_project(
            surf_a,
            surf_b,
            frame,
            cur.ua + mid * dua,
            cur.va + mid * dva,
            cur.ub + mid * dub,
            cur.vb + mid * dvb,
            tol,
        ) {
            best = Some(hit);
            lo = mid;
        } else {
            hi = mid;
        }
    }
    best
}

/// Maps a 3D tangent step `dir` into local surface parameter increments `(du, dv)` via First Fundamental Form.
fn tangent_to_param_step(du_vec: DVec3, dv_vec: DVec3, dir: DVec3) -> Option<(f64, f64)> {
    let e = du_vec.dot(du_vec);
    let f = du_vec.dot(dv_vec);
    let g = dv_vec.dot(dv_vec);
    let det = e * g - f * f;
    if det.abs() < 1e-22 {
        return None;
    }
    let rhs_u = du_vec.dot(dir);
    let rhs_v = dv_vec.dot(dir);
    let du = (g * rhs_u - f * rhs_v) / det;
    let dv = (-f * rhs_u + e * rhs_v) / det;
    Some((du, dv))
}

/// Estimates a curvature-adapted initial step size so small closed loops (e.g. radius 0.01)
/// are traced smoothly without stepping across the loop diameter.
fn initial_adaptive_step<SA: ParametricSurface, SB: ParametricSurface>(
    surf_a: &SA,
    surf_b: &SB,
    pt: IntersectionPoint,
    nominal_step: f64,
) -> f64 {
    let ea = surf_a.evaluate(pt.ua, pt.va);
    let eb = surf_b.evaluate(pt.ub, pt.vb);
    let (Some(na), Some(nb)) = (ea.normal(), eb.normal()) else {
        return nominal_step;
    };
    let cross = na.cross(nb);
    let sin_theta = cross.length();
    if sin_theta < 1e-5 {
        return nominal_step;
    }
    let tang = cross / sin_theta;
    let normal_curv = |e: &kernel_geom::SurfaceEval, n: DVec3| -> f64 {
        let Some((du, dv)) = tangent_to_param_step(e.du, e.dv, tang) else {
            return 0.0;
        };
        let d2 = e.duu * (du * du) + e.duv * (2.0 * du * dv) + e.dvv * (dv * dv);
        d2.dot(n).abs()
    };
    let ka = normal_curv(&ea, na);
    let kb = normal_curv(&eb, nb);
    // Curve curvature vector projection bound: kappa_curve <= (|ka| + |kb|) / sin(theta)
    let kappa_est = (ka + kb) / sin_theta.max(1e-3);
    if kappa_est > 1e-6 {
        let r_est = 1.0 / kappa_est;
        (0.28 * r_est).clamp(nominal_step * 0.01, nominal_step)
    } else {
        nominal_step
    }
}

/// Marches along the intersection curve in `sign` (`+1.0` or `-1.0`) direction from `start`
/// using curvature-adaptive step control and step-halving backtracking.
fn march_direction<SA: ParametricSurface, SB: ParametricSurface>(
    surf_a: &SA,
    surf_b: &SB,
    frame: LocalFrame,
    start: IntersectionPoint,
    sign: f64,
    init_tangent: Option<DVec3>,
    config: SsiConfig,
) -> (Vec<IntersectionPoint>, bool, f64) {
    let mut pts = Vec::new();
    let mut cur = start;
    let mut max_err = 0.0_f64;
    let mut prev_tangent: Option<DVec3> = init_tangent;
    let mut local_step = initial_adaptive_step(surf_a, surf_b, start, config.step_size);
    let min_step = (config.step_size * 0.005).max(1e-5);
    let mut arc_len = 0.0_f64;

    for step_idx in 0..config.max_steps_per_branch {
        let ea = surf_a.evaluate(cur.ua, cur.va);
        let eb = surf_b.evaluate(cur.ub, cur.vb);
        let (Some(na), Some(nb)) = (ea.normal(), eb.normal()) else {
            break;
        };
        let mut tang = na.cross(nb);
        let mut step_mult = 1.0_f64;
        if tang.length_squared() < 1e-12 {
            // Isolated singular / saddle crossing point: continue smoothly along previous tangent
            if let Some(prev) = prev_tangent {
                tang = prev;
                step_mult = 1.5;
            } else {
                break;
            }
        } else {
            tang = tang.normalize() * sign;
            if let Some(prev) = prev_tangent
                && tang.dot(prev) < 0.0
            {
                tang = -tang;
            }
        }

        // Adapt step size downward when tangent bends sharply (protects tight loops)
        if let Some(prev) = prev_tangent {
            let turn = prev.dot(tang).clamp(-1.0, 1.0).acos();
            if turn > 0.35 {
                local_step = (local_step * 0.6).max(min_step);
            } else if turn < 0.12 && local_step < config.step_size {
                local_step = (local_step * 1.15).min(config.step_size);
            }
        }
        prev_tangent = Some(tang);

        // Predictor-corrector with step-halving backtracking for high-curvature / tight loops
        let mut try_step = local_step * step_mult;
        let mut stepped: Option<(IntersectionPoint, f64)> = None;
        let mut last_param_step: Option<(f64, f64, f64, f64)> = None;

        for attempt in 0..4 {
            let step_vec = tang * try_step;
            let (Some((dua, dva)), Some((dub, dvb))) = (
                tangent_to_param_step(ea.du, ea.dv, step_vec),
                tangent_to_param_step(eb.du, eb.dv, step_vec),
            ) else {
                break;
            };
            last_param_step = Some((dua, dva, dub, dvb));
            if let Some((next, err)) = newton_project(
                surf_a,
                surf_b,
                frame,
                cur.ua + dua,
                cur.va + dva,
                cur.ub + dub,
                cur.vb + dvb,
                config.tolerance,
            ) {
                let jump = (next.point - cur.point).length();
                if jump > 1e-10 && jump < try_step * 3.5 {
                    stepped = Some((next, err));
                    if attempt > 0 {
                        local_step = try_step.max(min_step);
                    }
                    break;
                }
            }
            try_step *= 0.5;
            if try_step < min_step {
                break;
            }
        }

        if let Some((next, err)) = stepped {
            let seg = (next.point - cur.point).length();
            arc_len += seg;
            max_err = max_err.max(err);
            pts.push(next);
            cur = next;

            // Loop closure detection scaled to local_step (works for both large & tiny loops!)
            let close_dist = (cur.point - start.point).length();
            let close_thresh = (local_step * 1.15).max(seg * 1.15);
            if step_idx >= 3 && arc_len > close_thresh * 2.2 && close_dist < close_thresh {
                return (pts, true, max_err);
            }
        } else {
            if let Some((dua, dva, dub, dvb)) = last_param_step
                && let Some((b_pt, b_err)) =
                    refine_boundary_hit(surf_a, surf_b, frame, cur, dua, dva, dub, dvb, config.tolerance)
                && (b_pt.point - cur.point).length() > 1e-9
            {
                max_err = max_err.max(b_err);
                pts.push(b_pt);
            }
            break;
        }
    }

    (pts, false, max_err)
}

/// Computes certified intersection curves, isolated singular/tangent points, and overlap regions
/// between any two `ParametricSurface`s, operating inside a shared `LocalFrame` with certified
/// convex-hull/interval subdivision, deflated singularity classification, curvature-adaptive
/// small-loop marching, periodic wrap, and exact boundary-edge endpoint refinement.
pub fn intersect_surfaces<SA: ParametricSurface, SB: ParametricSurface>(
    surf_a: &SA,
    surf_b: &SB,
    config: SsiConfig,
) -> SsiResult {
    let bb = surf_a.bounding_box().union(&surf_b.bounding_box());
    let frame = LocalFrame::new(0.5 * (bb.min() + bb.max()));

    let (mut seeds, overlap_cells) =
        find_intersection_seeds(surf_a, surf_b, config.max_subdivision_depth);

    // Isolate and classify singular/tangent points via deflated Newton + ΔII
    let singular_points = isolate_singular_points(
        surf_a,
        surf_b,
        frame,
        &overlap_cells,
        config.tolerance,
        (config.step_size * 0.25).max(1e-4),
    );

    // For every detected hyperbolic Saddle singularity, explicitly launch seeds along both
    // analytical asymptotic branch tangents ±v_+, ±v_- so every crossing branch is traced!
    let mut saddle_hints: Vec<(crate::subdivide::SeedPair, DVec3)> = Vec::new();
    for sp in &singular_points {
        if sp.kind == SingularKind::Saddle {
            let ea = surf_a.evaluate(sp.ua, sp.va);
            let eb = surf_b.evaluate(sp.ub, sp.vb);
            let eps_step = (config.step_size * 0.25).max(1e-3);
            for &vt in &sp.branch_tangents {
                for dir_sign in [1.0_f64, -1.0_f64] {
                    let step_v = vt * (eps_step * dir_sign);
                    if let (Some((dua, dva)), Some((dub, dvb))) = (
                        tangent_to_param_step(ea.du, ea.dv, step_v),
                        tangent_to_param_step(eb.du, eb.dv, step_v),
                    ) {
                        saddle_hints.push((
                            crate::subdivide::SeedPair {
                                ua: sp.ua + dua,
                                va: sp.va + dva,
                                ub: sp.ub + dub,
                                vb: sp.vb + dvb,
                            },
                            vt * dir_sign,
                        ));
                    }
                }
            }
        }
    }

    let mut curves: Vec<IntersectionCurve> = Vec::new();
    let mut max_residual = singular_points
        .iter()
        .map(|s| s.residual)
        .fold(0.0_f64, f64::max);

    let pt_near_curve = |p: DVec3, curve: &IntersectionCurve, thresh_sq: f64| -> bool {
        let pts = &curve.points;
        if pts.is_empty() {
            return false;
        }
        if pts.len() == 1 {
            return (p - pts[0].point).length_squared() < thresh_sq;
        }
        let segs = if curve.is_closed {
            pts.len()
        } else {
            pts.len() - 1
        };
        for i in 0..segs {
            let a = pts[i].point;
            let b = pts[(i + 1) % pts.len()].point;
            let ab = b - a;
            let l2 = ab.length_squared();
            let d2 = if l2 < 1e-24 {
                (p - a).length_squared()
            } else {
                let t = ((p - a).dot(ab) / l2).clamp(0.0, 1.0);
                (p - (a + ab * t)).length_squared()
            };
            if d2 < thresh_sq {
                return true;
            }
        }
        false
    };

    // Process saddle-launched seeds first, then regular subdivision seeds
    let mut all_seeds: Vec<(crate::subdivide::SeedPair, Option<DVec3>)> = saddle_hints
        .into_iter()
        .map(|(s, t)| (s, Some(t)))
        .collect();
    all_seeds.extend(seeds.drain(..).map(|s| (s, None)));

    for (seed, hint_tangent) in all_seeds {
        let Some((start, err0)) = newton_project(
            surf_a,
            surf_b,
            frame,
            seed.ua,
            seed.va,
            seed.ub,
            seed.vb,
            config.tolerance,
        ) else {
            continue;
        };

        // Scale deduplication radius to local adaptive step so tiny loops aren't wrongly merged
        let local_step = initial_adaptive_step(surf_a, surf_b, start, config.step_size);
        let dedup_r = (local_step * 0.6).min(config.step_size * 0.6);
        let dedup_r_sq = dedup_r * dedup_r;

        let already_covered = curves.iter().any(|c| pt_near_curve(start.point, c, dedup_r_sq));
        if already_covered {
            continue;
        }

        max_residual = max_residual.max(err0);
        let (fwd, closed, err_f) =
            march_direction(surf_a, surf_b, frame, start, 1.0, hint_tangent, config);
        max_residual = max_residual.max(err_f);

        if closed {
            let mut pts = Vec::with_capacity(fwd.len() + 1);
            pts.push(start);
            pts.extend(fwd);
            curves.push(IntersectionCurve {
                points: pts,
                is_closed: true,
            });
        } else {
            let rev_hint = hint_tangent.map(|t| -t);
            let (mut bwd, _, err_b) =
                march_direction(surf_a, surf_b, frame, start, -1.0, rev_hint, config);
            max_residual = max_residual.max(err_b);
            bwd.reverse();
            bwd.push(start);
            bwd.extend(fwd);
            if bwd.len() >= 2 {
                curves.push(IntersectionCurve {
                    points: bwd,
                    is_closed: false,
                });
            }
        }
    }

    SsiResult {
        curves,
        overlap_cells,
        singular_points,
        max_residual,
    }
}

#[cfg(test)]
mod tests {
    use kernel_geom::{BezierSurface, Cylinder, Plane, Sphere};

    use super::*;

    #[test]
    fn certified_ssi_sphere_plane_produces_exact_closed_circle() {
        let sphere = Sphere::new(DVec3::ZERO, 2.0).unwrap();
        let plane = Plane::from_origin_normal(DVec3::new(0.0, 0.0, 1.0), DVec3::Z)
            .unwrap()
            .with_bounds((-3.0, 3.0), (-3.0, 3.0));
        let res = intersect_surfaces(&sphere, &plane, SsiConfig::default());
        assert_eq!(res.curves.len(), 1);
        assert!(res.curves[0].is_closed, "Sphere ∩ Plane circle must wrap periodically and close!");
        assert!(res.max_residual < 1e-10, "residual = {}", res.max_residual);
        let expected_r = (3.0_f64).sqrt();
        for pt in &res.curves[0].points {
            assert!((pt.point.z - 1.0).abs() < 1e-9);
            let r_xy = (pt.point.x * pt.point.x + pt.point.y * pt.point.y).sqrt();
            assert!((r_xy - expected_r).abs() < 1e-9);
        }
    }

    #[test]
    fn certified_ssi_two_curved_bezier_surfaces_hit_exact_boundaries() {
        let make_patch = |flip_z: bool| {
            let mut grid = Vec::new();
            for i in 0..=4 {
                let u = i as f64 / 4.0;
                for j in 0..=4 {
                    let v = j as f64 / 4.0;
                    let x = 4.0 * (u - 0.5);
                    let y = 4.0 * (v - 0.5);
                    let z = if flip_z {
                        0.3 * (y * y - x * x) + 0.45
                    } else {
                        0.25 * (x * x + y * y) - 0.35
                    };
                    grid.push(DVec3::new(x, y, z));
                }
            }
            BezierSurface::new(4, 4, grid).unwrap()
        };
        let s1 = make_patch(false);
        let s2 = make_patch(true);
        let res = intersect_surfaces(&s1, &s2, SsiConfig::default());
        assert!(!res.curves.is_empty());
        assert!(res.max_residual < 1e-10, "residual = {}", res.max_residual);
        for c in &res.curves {
            if !c.is_closed {
                for &ep in &[c.points[0], *c.points.last().unwrap()] {
                    let dist_to_edge = ep
                        .ua
                        .min(1.0 - ep.ua)
                        .min(ep.va)
                        .min(1.0 - ep.va)
                        .min(ep.ub)
                        .min(1.0 - ep.ub)
                        .min(ep.vb)
                        .min(1.0 - ep.vb);
                    assert!(
                        dist_to_edge < 1e-5,
                        "Open SSI branch stopped short of boundary by {dist_to_edge}"
                    );
                }
            }
        }
    }

    #[test]
    fn certified_ssi_cylinder_plane_closed_ellipse() {
        let cyl = Cylinder::new(DVec3::ZERO, 1.5, 4.0).unwrap();
        let plane = Plane::from_origin_normal(
            DVec3::new(0.0, 0.0, 2.0),
            DVec3::new(-0.2, 0.0, 1.0),
        )
        .unwrap()
        .with_bounds((-3.0, 3.0), (-3.0, 3.0));
        let res = intersect_surfaces(&cyl, &plane, SsiConfig::default());
        assert_eq!(res.curves.len(), 1);
        assert!(res.curves[0].is_closed);
        assert!(res.max_residual < 1e-10);
    }

    #[test]
    fn certified_ssi_cone_and_torus_with_plane_hit_exact_curves() {
        use kernel_geom::{Cone, Torus};

        let cone = Cone::new(DVec3::ZERO, 0.4, 4.0).unwrap();
        let plane_z = Plane::from_origin_normal(DVec3::new(0.0, 0.0, 2.0), DVec3::Z)
            .unwrap()
            .with_bounds((-4.0, 4.0), (-4.0, 4.0));
        let res_cone = intersect_surfaces(&cone, &plane_z, SsiConfig::default());
        assert_eq!(res_cone.curves.len(), 1);
        assert!(res_cone.curves[0].is_closed);
        assert!(res_cone.max_residual < 1e-9);
        let expected_r = 2.0 * 0.4_f64.tan();
        for pt in &res_cone.curves[0].points {
            assert!((pt.point.z - 2.0).abs() < 1e-8);
            assert!((pt.point.x.hypot(pt.point.y) - expected_r).abs() < 1e-8);
        }

        let torus = Torus::new(DVec3::ZERO, 3.0, 0.8).unwrap();
        let plane_mid = Plane::from_origin_normal(DVec3::ZERO, DVec3::Z)
            .unwrap()
            .with_bounds((-5.0, 5.0), (-5.0, 5.0));
        let res_torus = intersect_surfaces(&torus, &plane_mid, SsiConfig::default());
        assert_eq!(res_torus.curves.len(), 2);
        assert!(res_torus.curves.iter().all(|c| c.is_closed));
        assert!(res_torus.max_residual < 1e-9);
    }

    #[test]
    fn certified_ssi_steinmetz_equal_radius_cylinders_march_through_singular_saddle() {
        use kernel_geom::Axis3;

        let cyl_z = Cylinder::new(DVec3::new(0.0, 0.0, -2.0), 1.0, 4.0).unwrap();
        let cyl_x = Cylinder::with_frame(
            Axis3 {
                origin: DVec3::new(-2.0, 0.0, 0.0),
                x_axis: DVec3::Y,
                y_axis: DVec3::Z,
                z_axis: DVec3::X,
            },
            1.0,
            4.0,
        )
        .unwrap();
        let res = intersect_surfaces(
            &cyl_z,
            &cyl_x,
            SsiConfig {
                step_size: 0.09,
                ..SsiConfig::default()
            },
        );
        assert_eq!(
            res.curves.len(),
            2,
            "Steinmetz equal-radius cylinders should yield 2 closed ellipses, got {}",
            res.curves.len()
        );
        assert!(res.curves.iter().all(|c| c.is_closed));
        assert!(res.max_residual < 1e-8);
        for c in &res.curves {
            for pt in &c.points {
                assert!((pt.point.x.abs() - pt.point.z.abs()).abs() < 1e-6);
                assert!((pt.point.x * pt.point.x + pt.point.y * pt.point.y - 1.0).abs() < 1e-6);
            }
        }
    }
}
