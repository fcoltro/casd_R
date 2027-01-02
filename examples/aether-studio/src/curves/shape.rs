//! Splines through points, and the plane, circle and pieces of a curve.

use kernel_geom::{Axis3, NurbsCurve, Parameterization, ParametricCurve, interpolate_ep_curve};
use kernel_math::{DVec3, DVec4};

/// How far the ends of a closed curve may be apart.
const CLOSE: f64 = 1e-6;

pub(crate) fn failed(e: impl std::fmt::Display) -> String {
    e.to_string()
}

/// A smooth curve through points, or straight lines between them with the degree 1.
pub fn through(points: &[DVec3], degree: usize) -> Result<NurbsCurve, String> {
    if points.len() < 2 {
        return Err("A curve needs at least 2 points".into());
    }
    if degree <= 1 || points.len() == 2 {
        return NurbsCurve::polyline(points).map_err(failed);
    }
    interpolate_ep_curve(
        points,
        degree.min(points.len() - 1),
        Parameterization::ChordLength,
    )
    .map_err(failed)
}

/// A wave along the x axis of a frame.
pub fn wave(frame: Axis3, span: f64, height: f64) -> Result<NurbsCurve, String> {
    let h = 0.5 * span;
    let at = |x: f64, y: f64, z: f64| frame.to_world_point(DVec3::new(x, y, z));
    let points = [
        at(-h, 0.0, 0.0),
        at(-0.5 * h, height, 0.35 * height),
        at(0.0, 0.0, 0.6 * height),
        at(0.5 * h, -height, 0.35 * height),
        at(h, 0.0, 0.0),
    ];
    NurbsCurve::new(
        3,
        vec![0.0, 0.0, 0.0, 0.0, 0.5, 1.0, 1.0, 1.0, 1.0],
        &points,
        &[1.0; 5],
    )
    .map_err(failed)
}

pub fn ends(curve: &NurbsCurve) -> [DVec3; 2] {
    let (a, b) = curve.domain();
    [curve.evaluate(a).point, curve.evaluate(b).point]
}

pub fn is_closed(curve: &NurbsCurve) -> bool {
    let [a, b] = ends(curve);
    (a - b).length() < CLOSE
}

/// Curves in the order and direction in which each goes on where the one before it ends, and the
/// largest gap between two of them.
pub fn around(curves: &[NurbsCurve]) -> (Vec<NurbsCurve>, f64) {
    let mut left = curves.to_vec();
    let mut out: Vec<NurbsCurve> = left.drain(..left.len().min(1)).collect();
    let mut gap = 0.0_f64;
    while let Some(end) = out.last().map(|c| ends(c)[1]) {
        let far = |c: &NurbsCurve| ends(c).map(|p| (p - end).length());
        let near = |c: &NurbsCurve| far(c)[0].min(far(c)[1]);
        let next = (0..left.len()).min_by(|a, b| near(&left[*a]).total_cmp(&near(&left[*b])));
        let Some(k) = next else {
            gap = gap.max((ends(&out[0])[0] - end).length());
            break;
        };
        let c = left.swap_remove(k);
        let [first, last] = far(&c);
        gap = gap.max(first.min(last));
        out.push(if last < first { c.reverse() } else { c });
    }
    (out, gap)
}

/// Changes all control points, which changes the exact curve as they say.
pub fn mapped(curve: &NurbsCurve, map: impl Fn(DVec3) -> DVec3) -> NurbsCurve {
    let mut out = curve.clone();
    for h in out.control_points_hom_mut() {
        let p = map(h.truncate() / h.w) * h.w;
        *h = DVec4::new(p.x, p.y, p.z, h.w);
    }
    out
}

/// The normal of the plane that points lie closest to. They go round it against the clock.
pub fn plane_normal(points: &[DVec3]) -> DVec3 {
    if points.len() < 2 {
        return DVec3::Z;
    }
    let middle = points.iter().copied().fold(DVec3::ZERO, |a, b| a + b) / points.len() as f64;
    let size = points
        .iter()
        .map(|p| (*p - middle).length())
        .fold(0.0, f64::max);
    let least = 1e-6 * size * size;
    let turn = (0..points.len()).fold(DVec3::ZERO, |n, i| {
        n + (points[i] - middle).cross(points[(i + 1) % points.len()] - middle)
    });
    if turn.length() > least {
        return turn.normalize();
    }
    // A curve that turns as much to the left as to the right.
    let mut bend = DVec3::ZERO;
    for w in points.windows(3) {
        let c = (w[1] - w[0]).cross(w[2] - w[1]);
        bend += if c.dot(bend) < 0.0 { -c } else { c };
    }
    if bend.length() > least {
        return bend.normalize();
    }
    let along = points[points.len() - 1] - points[0];
    let along = if along.length_squared() > 0.0 {
        along.normalize()
    } else {
        DVec3::X
    };
    let up = if along.z.abs() < 0.92 {
        DVec3::Z
    } else {
        DVec3::Y
    };
    (up - along * up.dot(along)).normalize()
}

/// The plane normal of a curve.
pub(crate) fn normal_of(curve: &NurbsCurve) -> DVec3 {
    plane_normal(&curve.outline())
}

/// Where a curve is pulled to if nothing else is asked for.
pub fn natural_way(curve: &NurbsCurve) -> DVec3 {
    let n = normal_of(curve);
    if n.z < -0.5 { -n } else { n }
}

/// The middle and the radius, if all of a curve is part of a circle.
pub(crate) fn circle_of(curve: &NurbsCurve) -> Option<(DVec3, f64)> {
    let (t0, t1) = curve.domain();
    let at = |k: u32| curve.evaluate(t0 + (t1 - t0) * f64::from(k) / 32.0).point;
    let (a, b, c) = (at(0), at(11), at(22));
    let (ab, ac) = (b - a, c - a);
    let n = ab.cross(ac);
    if n.length() < 1e-9 * ab.length() * ac.length() {
        return None;
    }
    let to = (n.cross(ab) * ac.length_squared() + ac.cross(n) * ab.length_squared())
        / (2.0 * n.length_squared());
    let (middle, r) = (a + to, to.length());
    let n = n.normalize();
    let fits = |p: DVec3| {
        ((p - middle).length() - r).abs() < 1e-9 * r && (p - middle).dot(n).abs() < 1e-9 * r
    };
    (0..=32).all(|k| fits(at(k))).then_some((middle, r))
}

/// The pieces of a curve between corners and between lines and arcs.
pub(crate) fn plain_pieces(curve: &NurbsCurve) -> Vec<NurbsCurve> {
    let bend = |t: f64| {
        let e = curve.evaluate(t);
        e.d1.cross(e.d2) / e.d1.length().powi(3).max(1e-300)
    };
    let size = curve.domain().1 - curve.domain().0;
    let mut out = Vec::new();
    for mut rest in curve.smooth_pieces() {
        let degree = rest.degree();
        let inner = rest.knots()[degree + 1..rest.control_points_hom().len()].to_vec();
        let mut cuts: Vec<f64> = inner
            .windows(degree)
            .filter(|w| w[degree - 1] - w[0] < 1e-9)
            .map(|w| w[0])
            .collect();
        cuts.dedup();
        for t in cuts {
            let (before, after) = (bend(t - 1e-6 * size), bend(t + 1e-6 * size));
            if (before - after).length() < 1e-3 * (before.length() + after.length()) {
                continue;
            }
            if let Ok((piece, more)) = rest.split(t) {
                out.push(piece);
                rest = more;
            }
        }
        out.push(rest);
    }
    out
}
