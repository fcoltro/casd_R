//! Where a curve meets a surface.

use kernel_geom::{ParametricCurve, ParametricSurface};
use kernel_math::{DVec3, Interval, IntervalBox3};

use crate::curve_curve::curve_sub_bbox;

/// Exact piercing point between a 3D parametric curve and a parametric surface `C(t) = S(u, v)`.
#[derive(Debug, Clone, Copy)]
pub struct CurveSurfaceHit {
    pub t: f64,
    pub u: f64,
    pub v: f64,
    pub point: DVec3,
    pub distance: f64,
}

#[inline]
fn surf_sub_bbox<S: ParametricSurface>(surf: &S, iu: Interval, iv: Interval) -> IntervalBox3 {
    surf.sub_bounds(iu, iv).bbox
}

#[inline]
fn wrap_periodic(x: f64, dom: (f64, f64), periodic: bool) -> f64 {
    if !periodic {
        return x.clamp(dom.0, dom.1);
    }
    let span = dom.1 - dom.0;
    if span <= 0.0 {
        return x;
    }
    dom.0 + (x - dom.0).rem_euclid(span)
}

/// Solves a 3x3 linear system `M x = b` via exact Cramer / cofactor inversion.
fn solve_3x3(c0: DVec3, c1: DVec3, c2: DVec3, rhs: DVec3) -> Option<[f64; 3]> {
    let det = c0.dot(c1.cross(c2));
    if det.abs() < 1e-20 {
        return None;
    }
    let inv = 1.0 / det;
    let x0 = rhs.dot(c1.cross(c2)) * inv;
    let x1 = c0.dot(rhs.cross(c2)) * inv;
    let x2 = c0.dot(c1.cross(rhs)) * inv;
    Some([x0, x1, x2])
}

/// Computes ALL exact Curve-Surface Intersections (CSI) `C(t) = S(u, v)` between any 3D
/// `ParametricCurve` and any `ParametricSurface` (`Plane`, `Cylinder`, `Sphere`, `Cone`, `Torus`,
/// `BezierSurface`, `NurbsSurface`) within `tol`.
pub fn intersect_curve_surface<C: ParametricCurve, S: ParametricSurface>(
    curve: &C,
    surf: &S,
    tol: f64,
) -> Vec<CurveSurfaceHit> {
    let (t0, t1) = curve.domain();
    let (u0, u1) = surf.domain_u();
    let (v0, v1) = surf.domain_v();
    let per_u = surf.is_periodic_u();
    let per_v = surf.is_periodic_v();

    let mut stack = vec![(
        Interval::new(t0, t1),
        Interval::new(u0, u1),
        Interval::new(v0, v1),
        0usize,
    )];
    let mut seeds = Vec::new();
    let max_depth = 10usize;

    while let Some((it, iu, iv, depth)) = stack.pop() {
        let bc = curve_sub_bbox(curve, it);
        let bs = surf_sub_bbox(surf, iu, iv);
        if !bc.overlaps(&bs) {
            continue;
        }
        if depth >= max_depth {
            seeds.push((it.mid(), iu.mid(), iv.mid()));
            continue;
        }
        let wt = it.width();
        let wu = iu.width();
        let wv = iv.width();
        if wt >= wu && wt >= wv {
            let (l, r) = it.bisect();
            stack.push((l, iu, iv, depth + 1));
            stack.push((r, iu, iv, depth + 1));
        } else if wu >= wv {
            let (l, r) = iu.bisect();
            stack.push((it, l, iv, depth + 1));
            stack.push((it, r, iv, depth + 1));
        } else {
            let (l, r) = iv.bisect();
            stack.push((it, iu, l, depth + 1));
            stack.push((it, iu, r, depth + 1));
        }
    }

    let mut hits: Vec<CurveSurfaceHit> = Vec::new();
    let span_t = (t1 - t0).max(1e-9);
    let span_u = (u1 - u0).max(1e-9);
    let span_v = (v1 - v0).max(1e-9);

    for (mut t, mut u, mut v) in seeds {
        for _ in 0..32 {
            let ec = curve.evaluate(t);
            let es = surf.evaluate(u, v);
            let r = ec.point - es.point;
            if r.length() < tol * 0.1 {
                break;
            }
            // Solve exact 3x3 Newton system: C'(t)*dt - Su*du - Sv*dv = -(C - S)
            let Some([dt, du, dv]) = solve_3x3(ec.d1, -es.du, -es.dv, -r) else {
                break;
            };
            let dt = dt.clamp(-0.25 * span_t, 0.25 * span_t);
            let du = du.clamp(-0.25 * span_u, 0.25 * span_u);
            let dv = dv.clamp(-0.25 * span_v, 0.25 * span_v);
            t = (t + dt).clamp(t0, t1);
            u = wrap_periodic(u + du, (u0, u1), per_u);
            v = wrap_periodic(v + dv, (v0, v1), per_v);
            if dt.abs() + du.abs() + dv.abs() < 1e-13 {
                break;
            }
        }
        let pc = curve.evaluate(t).point;
        let ps = surf.evaluate(u, v).point;
        let dist = (pc - ps).length();
        if dist <= tol {
            let pt = 0.5 * (pc + ps);
            let dup = hits
                .iter()
                .any(|h| (h.point - pt).length() < tol.max(1e-5) * 20.0);
            if !dup {
                hits.push(CurveSurfaceHit {
                    t,
                    u,
                    v,
                    point: pt,
                    distance: dist,
                });
            }
        }
    }
    hits.sort_by(|a, b| a.t.total_cmp(&b.t));
    hits
}

#[cfg(test)]
mod tests {
    use kernel_geom::{BezierCurve, NurbsCurve, Sphere, Torus};

    use super::*;
    use crate::curve_curve::intersect_curves_3d;

    #[test]
    fn curve_curve_and_curve_surface_intersections_hit_machine_precision() {
        // 1. CCI: Line segment intersecting rational quarter circle of radius 2.0 at 45°
        let w = std::f64::consts::FRAC_1_SQRT_2;
        let arc = NurbsCurve::new(
            2,
            vec![0.0, 0.0, 0.0, 1.0, 1.0, 1.0],
            &[
                DVec3::new(2.0, 0.0, 0.0),
                DVec3::new(2.0, 2.0, 0.0),
                DVec3::new(0.0, 2.0, 0.0),
            ],
            &[1.0, w, 1.0],
        )
        .unwrap();
        let line = BezierCurve::new(vec![DVec3::ZERO, DVec3::new(3.0, 3.0, 0.0)]).unwrap();
        let cci = intersect_curves_3d(&line, &arc, 1e-9);
        assert_eq!(cci.len(), 1);
        let expected = DVec3::new(std::f64::consts::SQRT_2, std::f64::consts::SQRT_2, 0.0);
        assert!((cci[0].point - expected).length() < 1e-9);
        assert!(cci[0].distance < 1e-9);

        // 2. CSI: Line piercing a Torus (R = 3.0, r = 0.8) along X axis -> EXACTLY 4 hits at x = ±3.8, ±2.2!
        let torus = Torus::new(DVec3::ZERO, 3.0, 0.8).unwrap();
        let x_ray =
            BezierCurve::new(vec![DVec3::new(-5.0, 0.0, 0.0), DVec3::new(5.0, 0.0, 0.0)]).unwrap();
        let hits = intersect_curve_surface(&x_ray, &torus, 1e-9);
        assert_eq!(
            hits.len(),
            4,
            "Line through torus equator must produce 4 hits, got {}",
            hits.len()
        );
        let xs: Vec<f64> = hits.iter().map(|h| h.point.x).collect();
        let expected_xs = [-3.8, -2.2, 2.2, 3.8];
        for (got, exp) in xs.iter().zip(expected_xs.iter()) {
            assert!((got - exp).abs() < 1e-8, "got {got}, expected {exp}");
        }

        // 3. CSI: Curved Bezier piercing a Sphere of radius 2.0 at 2 exact points
        let sph = Sphere::new(DVec3::ZERO, 2.0).unwrap();
        let bow = BezierCurve::new(vec![
            DVec3::new(-4.0, 0.0, 0.0),
            DVec3::new(0.0, 1.0, 0.5),
            DVec3::new(4.0, 0.0, 0.0),
        ])
        .unwrap();
        let sph_hits = intersect_curve_surface(&bow, &sph, 1e-9);
        assert_eq!(sph_hits.len(), 2);
        for h in &sph_hits {
            assert!((h.point.length() - 2.0).abs() < 1e-9);
            assert!(h.distance < 1e-9);
        }
    }
}
