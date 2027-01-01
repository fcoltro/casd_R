//! Conversions between `(u, v)` trim loops and the 3D boundary curves of the exchange formats.

use kernel_geom::{
    GeomError, NurbsCurve, NurbsSurface, ParametricCurve, ParametricSurface, TrimLoop2D,
    TrimmedNurbsSurface,
};
use kernel_math::{DVec2, DVec3};

/// The geometry of a pure NURBS model, by reference, as the exporters take it.
#[derive(Debug, Clone, Copy, Default)]
pub struct NurbsModelRef<'a> {
    /// Surfaces with their natural boundary.
    pub surfaces: &'a [&'a NurbsSurface],
    /// Trimmed surfaces.
    pub trimmed: &'a [&'a TrimmedNurbsSurface],
    /// Free 3D curves.
    pub curves: &'a [&'a NurbsCurve],
}

/// Largest distance between a flattened trim curve and the original, as a fraction of the surface
/// domain.
const UV_CHORD: f64 = 2e-6;

/// Largest distance between an exported 3D boundary curve and the exact image of the trim loop, as
/// a fraction of the surface size.
const IMAGE_CHORD: f64 = 1e-8;

pub(crate) fn surface_size(s: &NurbsSurface) -> f64 {
    let (mut lo, mut hi) = (DVec3::splat(f64::INFINITY), DVec3::splat(f64::NEG_INFINITY));
    for h in s.control_points_hom() {
        let p = h.truncate() / h.w;
        lo = DVec3::new(lo.x.min(p.x), lo.y.min(p.y), lo.z.min(p.z));
        hi = DVec3::new(hi.x.max(p.x), hi.y.max(p.y), hi.z.max(p.z));
    }
    (hi - lo).length().max(1e-300)
}

/// Distinct knots strictly inside `(a, b)`, with both ends added.
fn breaks(knots: &[f64], (a, b): (f64, f64)) -> Vec<f64> {
    let eps = 1e-12 * (b - a);
    let mut out = vec![a];
    for &k in knots {
        if k > out[out.len() - 1] + eps && k < b - eps {
            out.push(k);
        }
    }
    out.push(b);
    out
}

/// Parameters at which the chords of `f` stay within `tol` of it.
fn flatten(f: &dyn Fn(f64) -> DVec3, breaks: &[f64], tol: f64) -> Vec<f64> {
    fn split(f: &dyn Fn(f64) -> DVec3, a: f64, b: f64, tol: f64, depth: u32, out: &mut Vec<f64>) {
        let (pa, pb) = (f(a), f(b));
        let chord = pb - pa;
        let off = |s: f64| {
            let d = f(a + (b - a) * s) - pa;
            let along = (d.dot(chord) / chord.length_squared().max(1e-300)).clamp(0.0, 1.0);
            (d - chord * along).length()
        };
        if depth > 0 && [0.25, 0.5, 0.75].into_iter().any(|s| off(s) > tol) {
            let m = 0.5 * (a + b);
            split(f, a, m, tol, depth - 1, out);
            split(f, m, b, tol, depth - 1, out);
        } else {
            out.push(b);
        }
    }
    let mut out = vec![breaks[0]];
    for w in breaks.windows(2) {
        split(f, w[0], w[1], tol, 14, &mut out);
    }
    out
}

/// Points of a 3D curve whose chords stay within `tol` of it.
pub(crate) fn flatten_curve(c: &NurbsCurve, tol: f64) -> Vec<DVec3> {
    let f = |t: f64| c.evaluate(t).point;
    let ts = flatten(&f, &breaks(c.knots(), c.domain()), tol);
    ts.into_iter().map(f).collect()
}

/// Polyline of a parameter-space curve `(u, v, 0)` on `s`. Degree 1 curves come back exactly.
pub(crate) fn flatten_uv(c: &NurbsCurve, s: &NurbsSurface) -> Vec<DVec2> {
    let ((u0, u1), (v0, v1)) = (s.domain_u(), s.domain_v());
    let f = |t: f64| {
        let p = c.evaluate(t).point;
        DVec3::new(p.x / (u1 - u0), p.y / (v1 - v0), 0.0)
    };
    let ts = flatten(&f, &breaks(c.knots(), c.domain()), UV_CHORD);
    ts.into_iter()
        .map(|t| c.evaluate(t).point)
        .map(|p| DVec2::new(p.x, p.y))
        .collect()
}

/// Moves points that lie outside the domain by no more than rounding back onto its border.
/// `None` if any point is further out.
pub(crate) fn clamp_to_domain(s: &NurbsSurface, uv: &[DVec2]) -> Option<Vec<DVec2>> {
    let ((u0, u1), (v0, v1)) = (s.domain_u(), s.domain_v());
    let (tu, tv) = (1e-5 * (u1 - u0), 1e-5 * (v1 - v0));
    let inside = |p: &DVec2| p.x >= u0 - tu && p.x <= u1 + tu && p.y >= v0 - tv && p.y <= v1 + tv;
    let snap = |p: &DVec2| DVec2::new(p.x.clamp(u0, u1), p.y.clamp(v0, v1));
    uv.iter().all(inside).then(|| uv.iter().map(snap).collect())
}

/// Builds a trimmed surface. Without a marked outer loop, the loop with the largest area is it.
pub(crate) fn trimmed_surface(
    surface: NurbsSurface,
    outer: Option<Vec<DVec2>>,
    mut inner: Vec<Vec<DVec2>>,
) -> Result<TrimmedNurbsSurface, GeomError> {
    let outer = match outer {
        Some(l) => TrimLoop2D::new(l, true)?,
        None => {
            let loops = inner.iter().map(|l| TrimLoop2D::new(l.clone(), true));
            let areas = loops
                .map(|l| l.map(|l| l.signed_area()))
                .collect::<Result<Vec<_>, _>>()?;
            let largest = (0..areas.len()).max_by(|&a, &b| areas[a].total_cmp(&areas[b]));
            let i = largest.ok_or(GeomError::InvalidParameter("trimmed surface has no loops"))?;
            TrimLoop2D::new(inner.remove(i), true)?
        }
    };
    let inner = inner.into_iter().map(|l| TrimLoop2D::new(l, false));
    TrimmedNurbsSurface::with_trim_loops(surface, outer, inner.collect::<Result<_, _>>()?)
}

/// A run of a trim loop as two curves with the same parameter: on the surface and in 3D.
pub(crate) struct BoundaryCurves {
    /// Degree 1 curve through `(u, v, 0)`.
    pub(crate) uv: NurbsCurve,
    /// Cubic curve that follows the surface.
    pub(crate) space: NurbsCurve,
}

/// The image of the polyline `uv` on the surface. Returns `None` if it has no length.
pub(crate) fn boundary_curves(s: &NurbsSurface, uv: &[DVec2]) -> Option<BoundaryCurves> {
    let tol = IMAGE_CHORD * surface_size(s);
    let (bu, bv) = (
        breaks(s.knots_u(), s.domain_u()),
        breaks(s.knots_v(), s.domain_v()),
    );
    let mut path = vec![uv[0]];
    let mut params = vec![0.0];
    let mut ctrl = vec![s.evaluate(uv[0].x, uv[0].y).point];
    for w in uv.windows(2) {
        let (a, d) = (w[0], w[1] - w[0]);
        let start = params[params.len() - 1];
        // The image is smooth between the knot lines of the surface.
        let mut cuts = vec![0.0, 1.0];
        cuts.extend(bu.iter().filter(|_| d.x != 0.0).map(|k| (k - a.x) / d.x));
        cuts.extend(bv.iter().filter(|_| d.y != 0.0).map(|k| (k - a.y) / d.y));
        cuts.retain(|t| (0.0..=1.0).contains(t));
        cuts.sort_by(f64::total_cmp);
        cuts.dedup_by(|x, y| (*x - *y).abs() < 1e-9);
        let last = cuts.len() - 1;
        cuts[last] = 1.0;
        for c in cuts.windows(2) {
            image_segment(s, a, d, (c[0], c[1]), tol, 12, &mut |t, c1, c2, p| {
                path.push(a + t * d);
                params.push(start + t);
                ctrl.extend([c1, c2, p]);
            });
        }
    }
    if ctrl.iter().all(|&p| (p - ctrl[0]).length() <= tol) {
        return None;
    }
    let clamped = |deg: usize, mult: usize| -> Vec<f64> {
        let n = params.len();
        let inside = params[1..n - 1]
            .iter()
            .flat_map(|&t| std::iter::repeat_n(t, mult));
        let ends = |t: f64| std::iter::repeat_n(t, deg + 1);
        ends(params[0])
            .chain(inside)
            .chain(ends(params[n - 1]))
            .collect()
    };
    let flat: Vec<DVec3> = path.iter().map(|p| DVec3::new(p.x, p.y, 0.0)).collect();
    Some(BoundaryCurves {
        uv: NurbsCurve::new(1, clamped(1, 1), &flat, &vec![1.0; flat.len()]).ok()?,
        space: NurbsCurve::new(3, clamped(3, 3), &ctrl, &vec![1.0; ctrl.len()]).ok()?,
    })
}

/// Emits cubic pieces `(end parameter, control points)` for the image of `a + t·d`.
fn image_segment(
    s: &NurbsSurface,
    a: DVec2,
    d: DVec2,
    (t0, t1): (f64, f64),
    tol: f64,
    depth: u32,
    emit: &mut dyn FnMut(f64, DVec3, DVec3, DVec3),
) {
    let h = t1 - t0;
    let at = |t: f64| s.evaluate(a.x + t * d.x, a.y + t * d.y);
    // Derivatives are taken just inside, on this side of any knot line.
    let slope = |t: f64| {
        let e = at(t);
        (e.du * d.x + e.dv * d.y) * (h / 3.0)
    };
    let (p0, p3) = (at(t0).point, at(t1).point);
    let (p1, p2) = (p0 + slope(t0 + 1e-9 * h), p3 - slope(t1 - 1e-9 * h));
    let off = |x: f64| {
        let y = 1.0 - x;
        let p =
            p0 * (y * y * y) + p1 * (3.0 * y * y * x) + p2 * (3.0 * y * x * x) + p3 * (x * x * x);
        (p - at(t0 + x * h).point).length()
    };
    if depth > 0 && [0.25, 0.5, 0.75].into_iter().any(|x| off(x) > tol) {
        let m = 0.5 * (t0 + t1);
        image_segment(s, a, d, (t0, m), tol, depth - 1, emit);
        image_segment(s, a, d, (m, t1), tol, depth - 1, emit);
    } else {
        emit(t1, p1, p2, p3);
    }
}

/// Splits a closed loop into runs at its corners in 3D. A smooth loop gives one closed run.
pub(crate) fn split_at_corners(s: &NurbsSurface, lp: &TrimLoop2D) -> Vec<Vec<DVec2>> {
    let p = &lp.points_uv;
    let n = p.len();
    let corner = |i: usize| {
        let (a, b, c) = (p[(i + n - 1) % n], p[i], p[(i + 1) % n]);
        // Directions come from short steps, as the sides themselves may be strongly curved.
        let at = |q: DVec2| s.evaluate(q.x, q.y).point;
        let o = at(b);
        let (d0, d1) = (o - at(b + 1e-4 * (a - b)), at(b + 1e-4 * (c - b)) - o);
        d0.cross(d1).length().atan2(d0.dot(d1)) > 20_f64.to_radians()
            || d0.length().min(d1.length()) < 1e-9 * surface_size(s) * 1e-4
    };
    let corners: Vec<usize> = (0..n).filter(|&i| corner(i)).collect();
    let run = |a: usize, b: usize| (a..=b).map(|i| p[i % n]).collect::<Vec<_>>();
    if corners.is_empty() {
        return vec![run(0, n)];
    }
    let next = |k: usize| corners.get(k + 1).copied().unwrap_or(corners[0] + n);
    (0..corners.len())
        .map(|k| run(corners[k], next(k)))
        .collect()
}

/// Projects an ordered closed loop of 3D points onto `s`. `None` if a point is further than `tol`
/// from the surface or the loop passes through the seam of a closed surface.
pub(crate) fn project_loop(s: &NurbsSurface, pts: &[DVec3], tol: f64) -> Option<Vec<DVec2>> {
    #[derive(Clone, Copy)]
    struct Hit {
        uv: DVec2,
        seam: (bool, bool),
        pole: (bool, bool),
    }
    let ((u0, u1), (v0, v1)) = (s.domain_u(), s.domain_v());
    let (su, sv) = (u1 - u0, v1 - v0);
    let size = surface_size(s);
    let closed = |across_u: bool| {
        (0..=8).all(|i| {
            let x = f64::from(i) / 8.0;
            let (a, b) = if across_u {
                (s.evaluate(u0, v0 + x * sv), s.evaluate(u1, v0 + x * sv))
            } else {
                (s.evaluate(u0 + x * su, v0), s.evaluate(u0 + x * su, v1))
            };
            (a.point - b.point).length() < 1e-7 * size
        })
    };
    let (closed_u, closed_v) = (closed(true), closed(false));

    let mut hits: Vec<Hit> = Vec::with_capacity(pts.len());
    for &p in pts {
        let near = hits.last().and_then(|h| refine_from(s, h.uv, p, tol));
        let uv = match near {
            Some(uv) => uv,
            None => {
                let (u, v, _, d) = s.closest_point(p);
                if d > tol {
                    return None;
                }
                DVec2::new(u, v)
            }
        };
        let e = s.evaluate(uv.x, uv.y);
        let at_end = |x: f64, a: f64, b: f64| (x - a).min(b - x) < 1e-6 * (b - a);
        let (lu, lv) = (e.du.length() * su, e.dv.length() * sv);
        hits.push(Hit {
            uv,
            seam: (
                closed_u && at_end(uv.x, u0, u1),
                closed_v && at_end(uv.y, v0, v1),
            ),
            pole: (lu < 1e-5 * size && lu < lv, lv < 1e-5 * size && lv < lu),
        });
    }
    let first = (0..hits.len())
        .min_by_key(|&i| {
            let h = hits[i];
            4 * usize::from(h.pole.0 || h.pole.1) + usize::from(h.seam.0) + usize::from(h.seam.1)
        })
        .filter(|&i| !(hits[i].pole.0 || hits[i].pole.1))?;
    hits.rotate_left(first);

    // On a seam both ends of the domain are the same point; follow the previous one.
    let walk = |start: DVec2| {
        let mut prev = start;
        let mut out = vec![start];
        for (i, h) in hits.iter().enumerate().skip(1) {
            let next = hits[(i + 1)..]
                .iter()
                .chain(&hits[..1])
                .find(|n| !(n.pole.0 || n.pole.1));
            let next = next.map_or(start, |n| n.uv);
            let side = |on: bool, x: f64, from: f64, a: f64, b: f64| match on {
                true if from - a < b - from => a,
                true => b,
                false => x,
            };
            let mut p = DVec2::new(
                side(h.seam.0 && !h.pole.0, h.uv.x, prev.x, u0, u1),
                side(h.seam.1 && !h.pole.1, h.uv.y, prev.y, v0, v1),
            );
            // A pole is a whole side of the domain: arrive and leave at the neighbours' parameter.
            if h.pole.0 {
                p.x = prev.x;
                out.push(p);
                p.x = next.x;
            } else if h.pole.1 {
                p.y = prev.y;
                out.push(p);
                p.y = next.y;
            }
            out.push(p);
            prev = p;
        }
        out
    };
    let h = hits[0];
    let us = if h.seam.0 { vec![u0, u1] } else { vec![h.uv.x] };
    let vs = if h.seam.1 { vec![v0, v1] } else { vec![h.uv.y] };
    let jump = |l: &[DVec2]| {
        let step = |i: usize| {
            let (a, b) = (l[i], l[(i + 1) % l.len()]);
            // Moving along a collapsed side is not a jump in space.
            let m = 0.5 * (a + b);
            let mid = s.evaluate(m.x, m.y).point;
            let (pa, pb) = (s.evaluate(a.x, a.y).point, s.evaluate(b.x, b.y).point);
            (mid - 0.5 * (pa + pb)).length()
        };
        (0..l.len()).map(step).fold(0.0, f64::max)
    };
    let starts = us
        .iter()
        .flat_map(|&u| vs.iter().map(move |&v| DVec2::new(u, v)));
    let walks = starts.map(walk).map(|l| (jump(&l), l));
    let (_, best) = walks.min_by(|a, b| a.0.total_cmp(&b.0))?;
    // A loop that runs through a seam has a side that crosses the whole domain.
    let crosses = (0..best.len()).any(|i| {
        let (a, b) = (best[i], best[(i + 1) % best.len()]);
        let long = (closed_u && (b.x - a.x).abs() > 0.5 * su)
            || (closed_v && (b.y - a.y).abs() > 0.5 * sv);
        let m = 0.5 * (a + b);
        let (pa, pb) = (s.evaluate(a.x, a.y).point, s.evaluate(b.x, b.y).point);
        long && (s.evaluate(m.x, m.y).point - 0.5 * (pa + pb)).length() > 0.1 * size
    });
    (!crosses).then_some(best)
}

/// Gauss-Newton search for the surface point nearest to `p`, accepted only if it is within `tol`.
fn refine_from(s: &NurbsSurface, from: DVec2, p: DVec3, tol: f64) -> Option<DVec2> {
    let ((u0, u1), (v0, v1)) = (s.domain_u(), s.domain_v());
    let mut uv = from;
    for _ in 0..12 {
        let e = s.evaluate(uv.x, uv.y);
        let r = p - e.point;
        let (a, b, c) = (e.du.dot(e.du), e.du.dot(e.dv), e.dv.dot(e.dv));
        let det = a * c - b * b;
        if det <= 1e-10 * a * c {
            return None;
        }
        let (x, y) = (r.dot(e.du), r.dot(e.dv));
        let step = DVec2::new((c * x - b * y) / det, (a * y - b * x) / det);
        let next = DVec2::new((uv.x + step.x).clamp(u0, u1), (uv.y + step.y).clamp(v0, v1));
        let moved = next - uv;
        uv = next;
        if moved.x.abs() < 1e-13 * (u1 - u0) && moved.y.abs() < 1e-13 * (v1 - v0) {
            break;
        }
    }
    let e = s.evaluate(uv.x, uv.y);
    let r = p - e.point;
    // Off the surface only along the normal, and close.
    let tangential = r.dot(e.du).abs() / e.du.length() + r.dot(e.dv).abs() / e.dv.length();
    (r.length() <= tol && tangential <= 1e-3 * tol).then_some(uv)
}
