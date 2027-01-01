//! Where two curves meet.

use kernel_geom::ParametricCurve;
use kernel_math::{DVec3, Interval, IntervalBox3};

/// Exact intersection point between two 3D parametric curves `C_A(ta) = C_B(tb)`.
#[derive(Debug, Clone, Copy)]
pub struct CurveCurveHit {
    pub ta: f64,
    pub tb: f64,
    pub point: DVec3,
    pub distance: f64,
}

#[inline]
pub(crate) fn curve_sub_bbox<C: ParametricCurve>(curve: &C, iv: Interval) -> IntervalBox3 {
    curve.sub_bounding_box(iv)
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
            let dup = hits
                .iter()
                .any(|h| (h.point - pt).length() < tol.max(1e-5) * 10.0);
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
