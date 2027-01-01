//! Continuity where surfaces join, and where one closes on itself.

use kernel_class_a::{Continuity, path_normal_derivs};
use kernel_geom::{NurbsSurface, ParametricSurface, SurfaceEval};
use kernel_math::{DVec2, DVec3};

use crate::continuity::readout::{ContinuityOptions, ContinuityReadout, Reading};
use crate::face::EvalFace;

/// A stretch of boundary along which two faces meet.
#[derive(Debug, Clone)]
pub struct SurfaceSeam {
    /// Indices of the two faces.
    pub a: usize,
    pub b: usize,
    pub readout: ContinuityReadout,
    pub level: Option<Continuity>,
    /// Points on the boundary of `a` that were measured.
    pub points: Vec<DVec3>,
}

/// One side of a boundary loop.
pub(crate) struct Side {
    from: DVec2,
    to: DVec2,
    /// Points along the side, for a first estimate of distance.
    coarse: Vec<DVec3>,
}

const COARSE: usize = 16;

pub(crate) fn sides(f: &EvalFace<'_>) -> Vec<Side> {
    let mut out = Vec::new();
    for l in f.loops() {
        for i in 0..l.len() {
            let (from, to) = (l[i], l[(i + 1) % l.len()]);
            let long = DVec2::new(
                (to.x - from.x) / (f.surface.domain_u().1 - f.surface.domain_u().0),
                (to.y - from.y) / (f.surface.domain_v().1 - f.surface.domain_v().0),
            );
            // Short pieces of a curved loop need no subdivision.
            let n = ((long.length() * COARSE as f64).ceil() as usize).clamp(1, 4 * COARSE);
            let at = |k: usize| f.eval(from + (k as f64 / n as f64) * (to - from)).point;
            out.push(Side {
                from,
                to,
                coarse: (0..=n).map(at).collect(),
            });
        }
    }
    out
}

/// Nearest point to `q` on the boundary: `(u, v)`, distance, and direction of the boundary there.
pub(crate) fn nearest_on_boundary(
    f: &EvalFace<'_>,
    sides: &[Side],
    q: DVec3,
) -> Option<(DVec2, f64, DVec3)> {
    let near = |s: &Side| {
        let d = |w: &[DVec3]| {
            let c = w[1] - w[0];
            let x = ((q - w[0]).dot(c) / c.length_squared().max(1e-300)).clamp(0.0, 1.0);
            ((q - w[0] - c * x).length(), x)
        };
        let all = s.coarse.windows(2).map(d).enumerate();
        let (k, (dist, x)) = all.min_by(|a, b| a.1.0.total_cmp(&b.1.0))?;
        Some((dist, (k as f64 + x) / (s.coarse.len() - 1) as f64))
    };
    let mut ranked: Vec<(f64, f64, &Side)> = sides
        .iter()
        .filter_map(|s| near(s).map(|(d, t)| (d, t, s)))
        .collect();
    ranked.sort_by(|a, b| a.0.total_cmp(&b.0));
    let mut best: Option<(DVec2, f64, DVec3)> = None;
    for &(_, start, side) in ranked.iter().take(3) {
        let d = side.to - side.from;
        let slope = |e: &SurfaceEval| e.du * d.x + e.dv * d.y;
        let mut t = start;
        for _ in 0..20 {
            let e = f.eval(side.from + t * d);
            let w = slope(&e);
            let next = (t + (q - e.point).dot(w) / w.length_squared().max(1e-300)).clamp(0.0, 1.0);
            let moved = (next - t).abs();
            t = next;
            if moved < 1e-14 {
                break;
            }
        }
        let uv = side.from + t * d;
        let e = f.eval(uv);
        let dist = (e.point - q).length();
        if best.is_none_or(|b| dist < b.1) {
            best = Some((uv, dist, slope(&e)));
        }
    }
    best
}

/// Curvature, and its change per length, of the cut by the plane of `n` and the unit tangent `d`.
fn normal_section(e: &SurfaceEval, n: DVec3, d: DVec3) -> (f64, f64) {
    let k = path_normal_derivs(e, n, d, DVec3::ZERO)[1];
    (k, path_normal_derivs(e, n, d, k * n)[2])
}

/// Compares two sides at a seam. `along_a` and `along_b` are the directions in which the boundaries
/// run with their face on the left.
fn read_seam(
    ea: &SurfaceEval,
    eb: &SurfaceEval,
    along_a: DVec3,
    along_b: DVec3,
) -> Option<Reading> {
    let (na, nb) = (ea.normal()?, eb.normal()?);
    let fold = na.cross(along_a).dot(nb.cross(along_b)) > 0.0;
    let (along, nb) = (along_a, if na.dot(nb) < 0.0 { -nb } else { nb });
    let angle = na.cross(nb).length().atan2(na.dot(nb)).to_degrees();
    // Two sheets that lie on top of each other share a tangent plane but turn back sharply.
    let angle_deg = if fold { 180.0 - angle } else { angle };
    // Both sides are cut by the same planes, across the seam and at steps of 45 degrees.
    let n = (na + nb).normalize();
    let t = (along - n * along.dot(n)).normalize();
    let across = n.cross(t);
    let (mut curvature, mut rate) = ((0.0_f64, 0.0_f64), (0.0, 0.0));
    for i in 0..4 {
        let a = f64::from(i) * std::f64::consts::FRAC_PI_4;
        let d = across * a.cos() + t * a.sin();
        let cut = |e: &SurfaceEval, m: DVec3| normal_section(e, m, (d - m * d.dot(m)).normalize());
        let (a, b) = (cut(ea, na), cut(eb, nb));
        curvature.0 = curvature.0.max((a.0 - b.0).abs());
        curvature.1 = curvature.1.max(a.0.abs()).max(b.0.abs());
        if i == 0 {
            rate = ((a.1 - b.1).abs(), a.1.abs().max(b.1.abs()));
        }
    }
    let gap = (ea.point - eb.point).length();
    let finite = curvature.1.is_finite() && rate.1.is_finite();
    finite.then_some(Reading {
        gap,
        angle_deg,
        curvature,
        rate,
    })
}

/// Finds every stretch of boundary where two faces lie within the search distance, and measures it.
///
/// Edges may have different lengths and parameterizations, and a seam may cover only part of an
/// edge. Faces that only touch at a corner are not reported.
pub fn locate_surface_continuity(
    faces: &[EvalFace<'_>],
    options: &ContinuityOptions,
) -> Vec<SurfaceSeam> {
    let all_sides: Vec<Vec<Side>> = faces.iter().map(sides).collect();
    let boxes: Vec<(DVec3, DVec3)> = all_sides.iter().map(|s| bounds(s)).collect();
    let mut out = Vec::new();
    for i in 0..faces.len() {
        for j in i + 1..faces.len() {
            if apart(boxes[i], boxes[j], options.search_distance) {
                continue;
            }
            let side = |a: usize, b: usize| {
                seam_from(&faces[a], &all_sides[a], &faces[b], &all_sides[b], options)
            };
            // A short edge may fall between the stations of a long one, so look from both.
            let (ab, ba) = (side(i, j), side(j, i));
            let best = if ab.1.len() >= ba.1.len() { ab } else { ba };
            if best.1.len() < 3 {
                continue;
            }
            out.push(SurfaceSeam {
                a: i,
                b: j,
                readout: best.0,
                level: best.0.level(options),
                points: best.1,
            });
        }
    }
    out
}

fn bounds(sides: &[Side]) -> (DVec3, DVec3) {
    let big = f64::INFINITY;
    let (mut lo, mut hi) = (DVec3::splat(big), DVec3::splat(-big));
    for p in sides.iter().flat_map(|s| &s.coarse) {
        lo = DVec3::new(lo.x.min(p.x), lo.y.min(p.y), lo.z.min(p.z));
        hi = DVec3::new(hi.x.max(p.x), hi.y.max(p.y), hi.z.max(p.z));
    }
    // Curved sides bulge a little beyond their points.
    let m = DVec3::splat(0.1 * (hi - lo).length());
    (lo - m, hi + m)
}

fn apart(a: (DVec3, DVec3), b: (DVec3, DVec3), d: f64) -> bool {
    a.0.x > b.1.x + d
        || b.0.x > a.1.x + d
        || a.0.y > b.1.y + d
        || b.0.y > a.1.y + d
        || a.0.z > b.1.z + d
        || b.0.z > a.1.z + d
}

fn seam_from(
    a: &EvalFace<'_>,
    sides_a: &[Side],
    b: &EvalFace<'_>,
    sides_b: &[Side],
    o: &ContinuityOptions,
) -> (ContinuityReadout, Vec<DVec3>) {
    let (mut readout, mut points) = (ContinuityReadout::default(), Vec::new());
    let n = o.stations.max(3);
    for s in sides_a {
        // Long sides get all stations, and the pieces of a polyline loop at least one.
        let share = (s.coarse.len() - 1) as f64 / COARSE as f64;
        let n = ((n as f64 * share).ceil() as usize).clamp(1, n);
        for k in 0..n {
            let t = (k as f64 + 0.5) / n as f64;
            // Towards the ends as far as possible without entering the corner itself.
            let t = if n >= 3 {
                ((t - 0.5) * n as f64 / (n as f64 - 1.0)) + 0.5
            } else {
                t
            };
            let t = t.clamp(1e-6, 1.0 - 1e-6);
            let d = s.to - s.from;
            let ea = a.eval(s.from + t * d);
            let along = ea.du * d.x + ea.dv * d.y;
            let Some((uv, gap, other)) = nearest_on_boundary(b, sides_b, ea.point) else {
                continue;
            };
            if gap > o.search_distance || along.length() == 0.0 || other.length() == 0.0 {
                continue;
            }
            // Boundaries that cross, or meet end to end, touch without forming a seam.
            let (along, other) = (along.normalize(), other.normalize());
            let eb = b.eval(uv);
            let overrun = (eb.point - ea.point).dot(along).abs();
            if along.dot(other).abs() < 0.94 || overrun > 0.5 * gap.max(1e-9 * a.size()) {
                continue;
            }
            if let Some(r) = read_seam(&ea, &eb, along, other) {
                readout.include(o, ea.point, &r);
                points.push(ea.point);
            }
        }
    }
    (readout, points)
}

/// Whether the two natural edges of a surface that is closed in `u` or `v` join at some level.
pub fn closure_continuity(
    s: &NurbsSurface,
    in_u: bool,
    o: &ContinuityOptions,
) -> ContinuityReadout {
    let ((u0, u1), (v0, v1)) = (s.domain_u(), s.domain_v());
    let mut out = ContinuityReadout::default();
    for k in 0..o.stations.max(3) {
        let x = k as f64 / (o.stations.max(3) - 1) as f64;
        let (ea, eb) = if in_u {
            let v = v0 + x * (v1 - v0);
            (s.evaluate(u0, v), s.evaluate(u1, v))
        } else {
            let u = u0 + x * (u1 - u0);
            (s.evaluate(u, v0), s.evaluate(u, v1))
        };
        let along = if in_u { ea.dv } else { ea.du };
        if let Some(r) = read_seam(&ea, &eb, along, -along) {
            out.include(o, ea.point, &r);
        }
    }
    out
}
