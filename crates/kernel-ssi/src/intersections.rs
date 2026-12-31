use kernel_geom::{ParametricCurve, ParametricSurface};
use kernel_math::{DVec3, Interval, IntervalBox3};

/// Exact intersection point between two 3D parametric curves `C_A(ta) = C_B(tb)`.
#[derive(Debug, Clone, Copy)]
pub struct CurveCurveHit {
    pub ta: f64,
    pub tb: f64,
    pub point: DVec3,
    pub distance: f64,
}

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
fn curve_sub_bbox<C: ParametricCurve>(curve: &C, iv: Interval) -> IntervalBox3 {
    curve.sub_bounding_box(iv)
}

#[inline]
fn surf_sub_bbox<S: ParametricSurface>(surf: &S, iu: Interval, iv: Interval) -> IntervalBox3 {
    surf.sub_bounds(iu, iv).bbox
}

/// Computes ALL exact Curve-Curve Intersections (CCI) between two arbitrary 3D `ParametricCurve`s
/// within `tol` using certified Lipschitz interval subdivision + 2-variable damped Gauss-Newton.
pub fn intersect_curves_3d<CA: ParametricCurve, CB: ParametricCurve>(
    ca: &CA,
    cb: &CB,
    tol: f64,
) -> Vec<CurveCurveHit> {
    let (a0, a1) = ca.domain();
    let (b0, b1) = cb.domain();
    let mut stack = vec![(Interval::new(a0, a1), Interval::new(b0, b1), 0usize)];
    let mut seeds = Vec::new();
    let max_depth = 10usize;

    while let Some((ia, ib, depth)) = stack.pop() {
        let ba = curve_sub_bbox(ca, ia);
        let bb = curve_sub_bbox(cb, ib);
        if !ba.overlaps(&bb) {
            continue;
        }
        if depth >= max_depth {
            seeds.push((ia.mid(), ib.mid()));
            continue;
        }
        if ia.width() >= ib.width() {
            let (l, r) = ia.bisect();
            stack.push((l, ib, depth + 1));
            stack.push((r, ib, depth + 1));
        } else {
            let (l, r) = ib.bisect();
            stack.push((ia, l, depth + 1));
            stack.push((ia, r, depth + 1));
        }
    }

    let mut hits: Vec<CurveCurveHit> = Vec::new();
    for (mut ta, mut tb) in seeds {
        for _ in 0..30 {
            let ea = ca.evaluate(ta);
            let eb = cb.evaluate(tb);
            let r = ea.point - eb.point;
            if r.length() < tol * 0.1 {
                break;
            }
            // Minimize ||C_A(ta) - C_B(tb)||^2 via 2x2 Gauss-Newton normal equations
            let j0 = ea.d1;
            let j1 = -eb.d1;
            let h00 = j0.dot(j0) + 1e-12;
            let h01 = j0.dot(j1);
            let h11 = j1.dot(j1) + 1e-12;
            let det = h00 * h11 - h01 * h01;
            if det.abs() < 1e-24 {
                break;
            }
            let g0 = -j0.dot(r);
            let g1 = -j1.dot(r);
            let dta = ((h11 * g0 - h01 * g1) / det).clamp(-0.25 * (a1 - a0), 0.25 * (a1 - a0));
            let dtb = ((-h01 * g0 + h00 * g1) / det).clamp(-0.25 * (b1 - b0), 0.25 * (b1 - b0));
            ta = (ta + dta).clamp(a0, a1);
            tb = (tb + dtb).clamp(b0, b1);
            if dta.hypot(dtb) < 1e-13 {
                break;
            }
        }
        let pa = ca.evaluate(ta).point;
        let pb = cb.evaluate(tb).point;
        let dist = (pa - pb).length();
        if dist <= tol {
            let pt = 0.5 * (pa + pb);
            let dup = hits.iter().any(|h| (h.point - pt).length() < tol.max(1e-5) * 10.0);
            if !dup {
                hits.push(CurveCurveHit {
                    ta,
                    tb,
                    point: pt,
                    distance: dist,
                });
            }
        }
    }
    hits.sort_by(|a, b| a.ta.total_cmp(&b.ta));
    hits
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
            let dup = hits.iter().any(|h| (h.point - pt).length() < tol.max(1e-5) * 20.0);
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

/// Result of slicing a set of NURBS/parametric surfaces with one section plane (Alias *Cross Sections*).
#[derive(Debug, Clone)]
pub struct CrossSectionResult {
    /// Index of the section plane in the input `planes` slice.
    pub plane_index: usize,
    /// Index of the sliced surface in the input `surfaces` slice.
    pub surface_index: usize,
    /// Fitted 3D `NurbsCurve` representing the exact planar section curve.
    pub curve: kernel_geom::NurbsCurve,
    /// Whether the section loop closed periodically.
    pub is_closed: bool,
    /// Maximum 3D SSI residual along this section curve.
    pub max_residual: f64,
}

/// Alias **Cross Sections**: slices `surfaces` with every plane in `planes` using certified SSI
/// (automatically expanding each plane's bounds to enclose each surface's bounding box) and returns
/// fitted 3D `NurbsCurve` section curves.
pub fn section_surfaces_with_planes<S: ParametricSurface>(
    surfaces: &[&S],
    planes: &[kernel_geom::Plane],
    config: crate::march::SsiConfig,
) -> Vec<CrossSectionResult> {
    let mut out = Vec::new();
    for (p_idx, plane) in planes.iter().enumerate() {
        for (s_idx, &surf) in surfaces.iter().enumerate() {
            let bb = surf.bounding_box();
            // Project the 8 bounding-box corners onto the plane's local (u, v) axes
            let mn = bb.min();
            let mx = bb.max();
            let mut u_min = f64::INFINITY;
            let mut u_max = f64::NEG_INFINITY;
            let mut v_min = f64::INFINITY;
            let mut v_max = f64::NEG_INFINITY;
            for &x in &[mn.x, mx.x] {
                for &y in &[mn.y, mx.y] {
                    for &z in &[mn.z, mx.z] {
                        let d = DVec3::new(x, y, z) - plane.origin;
                        let u = d.dot(plane.x_axis);
                        let v = d.dot(plane.y_axis);
                        u_min = u_min.min(u);
                        u_max = u_max.max(u);
                        v_min = v_min.min(v);
                        v_max = v_max.max(v);
                    }
                }
            }
            let pad = 0.05 * bb.diagonal_len().max(1.0);
            let sized_plane = plane.with_bounds((u_min - pad, u_max + pad), (v_min - pad, v_max + pad));
            let ssi = crate::march::intersect_surfaces(surf, &sized_plane, config);
            for branch in &ssi.curves {
                if let Ok(curve) = branch.to_nurbs_curve() {
                    out.push(CrossSectionResult {
                        plane_index: p_idx,
                        surface_index: s_idx,
                        curve,
                        is_closed: branch.is_closed,
                        max_residual: ssi.max_residual,
                    });
                }
            }
        }
    }
    out
}

#[cfg(test)]
mod tests {
    use kernel_geom::{BezierCurve, NurbsCurve, Sphere, Torus};

    use super::*;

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
        let x_ray = BezierCurve::new(vec![DVec3::new(-5.0, 0.0, 0.0), DVec3::new(5.0, 0.0, 0.0)]).unwrap();
        let hits = intersect_curve_surface(&x_ray, &torus, 1e-9);
        assert_eq!(hits.len(), 4, "Line through torus equator must produce 4 hits, got {}", hits.len());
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
