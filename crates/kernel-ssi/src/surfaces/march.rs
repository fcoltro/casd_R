//! Following the curve along which two surfaces meet.

use kernel_geom::ParametricSurface;
use kernel_math::{DVec3, LocalFrame};

use crate::surfaces::intersect::{IntersectionPoint, SsiConfig};
use crate::surfaces::newton::newton_project;

#[inline]
pub(super) fn wrap_periodic(x: f64, dom: (f64, f64), periodic: bool) -> f64 {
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
pub(super) fn param_in_domain(x: f64, dom: (f64, f64), periodic: bool, eps: f64) -> bool {
    periodic || (x >= dom.0 - eps && x <= dom.1 + eps)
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
pub(super) fn tangent_to_param_step(
    du_vec: DVec3,
    dv_vec: DVec3,
    dir: DVec3,
) -> Option<(f64, f64)> {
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
pub(super) fn initial_adaptive_step<SA: ParametricSurface, SB: ParametricSurface>(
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
pub(super) fn march_direction<SA: ParametricSurface, SB: ParametricSurface>(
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
                && let Some((b_pt, b_err)) = refine_boundary_hit(
                    surf_a,
                    surf_b,
                    frame,
                    cur,
                    dua,
                    dva,
                    dub,
                    dvb,
                    config.tolerance,
                )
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
