//! Shapes the curve commands work with: splines, offsets, trims, extensions and rounded corners.

use kernel_geom::{
    Axis3, BlendCurveConfig, CurveContinuity, CurveEnd, CurveFilletMode, NurbsCurve,
    Parameterization, ParametricCurve, blend_curves, fillet_curves, interpolate_ep_curve,
    join_exact, offset_curve_nurbs,
};
use kernel_math::{DVec3, DVec4};
use kernel_ssi::intersect_curves_3d;

/// How far the ends of a closed curve may be apart.
const CLOSE: f64 = 1e-6;

fn failed(e: impl std::fmt::Display) -> String {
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
fn normal_of(curve: &NurbsCurve) -> DVec3 {
    plane_normal(&curve.outline())
}

/// Where a curve is pulled to if nothing else is asked for.
pub fn natural_way(curve: &NurbsCurve) -> DVec3 {
    let n = normal_of(curve);
    if n.z < -0.5 { -n } else { n }
}

/// The middle and the radius, if all of a curve is part of a circle.
fn circle_of(curve: &NurbsCurve) -> Option<(DVec3, f64)> {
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
fn plain_pieces(curve: &NurbsCurve) -> Vec<NurbsCurve> {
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

/// An offset in the pieces it is made of.
pub struct OffsetSteps {
    /// The pieces of the curve, one for each of `parts`.
    pub from: Vec<NurbsCurve>,
    /// The pieces at the distance.
    pub parts: Vec<NurbsCurve>,
    /// Lines that lead around the corner after each part.
    pub corners: Vec<Vec<NurbsCurve>>,
}

impl OffsetSteps {
    pub fn of(curve: &NurbsCurve, distance: f64) -> Result<Self, String> {
        let normal = normal_of(curve);
        let closed = is_closed(curve);
        let straight = |c: &NurbsCurve| c.degree() == 1 && c.control_points_hom().len() == 2;
        let too_far = || Err("The distance is larger than a part of the curve".to_owned());
        let from = plain_pieces(curve);
        let mut parts: Vec<NurbsCurve> = Vec::new();
        for c in &from {
            let [a, b] = ends(c);
            let out = |t: f64| c.evaluate(t).d1.cross(normal).normalize() * distance;
            parts.push(if straight(c) {
                let side = (b - a).cross(normal).normalize() * distance;
                NurbsCurve::line(a + side, b + side).map_err(failed)?
            } else if let Some((middle, r)) = circle_of(c) {
                let grown = r + out(c.domain().0).dot((a - middle) / r);
                if grown < 1e-9 * r {
                    return too_far();
                }
                mapped(c, |p| middle + (p - middle) * (grown / r))
            } else {
                let tolerance = 1e-4 * distance.abs().max(0.01);
                offset_curve_nurbs(c, normal, -distance, tolerance, None)
                    .map(|r| r.curve)
                    .map_err(failed)?
            });
        }
        let n = parts.len();
        let mut corners: Vec<Vec<NurbsCurve>> = vec![Vec::new(); n];
        for i in 0..if closed { n } else { n - 1 } {
            let next = (i + 1) % n;
            if next == i {
                break;
            }
            let (a, b) = (parts[i].clone(), parts[next].clone());
            let ([start, from], [to, stop]) = (ends(&a), ends(&b));
            if (from - to).length() < 1e-9 {
                continue;
            }
            // Inside a corner they cross each other, outside they have to become longer.
            let cross = intersect_curves_3d(&a, &b, 1e-7)
                .into_iter()
                .min_by(|x, y| {
                    (x.point - from)
                        .length()
                        .total_cmp(&(y.point - from).length())
                });
            if let Some(hit) = cross {
                let ((a0, a1), (b0, b1)) = (a.domain(), b.domain());
                if hit.ta - a0 < 1e-9 * (a1 - a0) || b1 - hit.tb < 1e-9 * (b1 - b0) {
                    return too_far();
                }
                parts[i] = a.sub_curve(a0, hit.ta);
                parts[next] = b.sub_curve(hit.tb, b1);
                continue;
            }
            let (da, db) = (
                a.evaluate(a.domain().1).d1.normalize(),
                b.evaluate(b.domain().0).d1.normalize(),
            );
            let turn = da.cross(db);
            let tip =
                from + da * ((to - from).cross(db).dot(turn) / turn.length_squared().max(1e-12));
            if (tip - from).dot(da) < 0.0 {
                return too_far();
            }
            // A very sharp corner is cut off.
            if (tip - from).length() > 10.0 * distance.abs() {
                corners[i].push(NurbsCurve::line(from, to).map_err(failed)?);
                continue;
            }
            if straight(&a) {
                parts[i] = NurbsCurve::line(start, tip).map_err(failed)?;
            } else {
                corners[i].push(NurbsCurve::line(from, tip).map_err(failed)?);
            }
            if straight(&b) {
                parts[next] = NurbsCurve::line(tip, stop).map_err(failed)?;
            } else {
                corners[i].push(NurbsCurve::line(tip, to).map_err(failed)?);
            }
        }
        Ok(Self {
            from,
            parts,
            corners,
        })
    }

    pub fn joined(&self) -> Result<NurbsCurve, String> {
        let chain = self.parts.iter().zip(&self.corners);
        joined(
            chain
                .flat_map(|(part, corner)| std::iter::once(part).chain(corner))
                .cloned()
                .collect(),
        )
    }
}

/// The curve at a distance in its plane. Around a closed one, a positive distance is outside.
/// Corners stay corners.
pub fn offset(curve: &NurbsCurve, distance: f64) -> Result<NurbsCurve, String> {
    OffsetSteps::of(curve, distance)?.joined()
}

/// One curve out of several that follow one another. Lines in the same direction become one.
fn joined(chain: Vec<NurbsCurve>) -> Result<NurbsCurve, String> {
    if chain.iter().all(|c| c.degree() == 1) {
        let mut points: Vec<DVec3> = Vec::new();
        for c in &chain {
            let skip = usize::from(!points.is_empty());
            points.extend(
                c.control_points_hom()
                    .iter()
                    .skip(skip)
                    .map(|h| h.truncate() / h.w),
            );
        }
        let mut k = 1;
        while k + 1 < points.len() {
            let (a, b) = (points[k] - points[k - 1], points[k + 1] - points[k]);
            if a.cross(b).length() < 1e-9 * (a.length() * b.length()).max(1e-12) {
                points.remove(k);
            } else {
                k += 1;
            }
        }
        return NurbsCurve::polyline(&points).map_err(failed);
    }
    match <[NurbsCurve; 1]>::try_from(chain) {
        Ok([one]) => Ok(one),
        Err(many) => join_exact(&many).map_err(failed),
    }
}

/// A smooth curve between the ends of two curves that are closest to each other.
pub fn bridge(
    a: &NurbsCurve,
    b: &NurbsCurve,
    level: CurveContinuity,
    strength: f64,
) -> Result<NurbsCurve, String> {
    let (ea, eb) = (ends(a), ends(b));
    let (i, j) = [(1, 0), (1, 1), (0, 0), (0, 1)]
        .into_iter()
        .min_by(|x, y| {
            (ea[x.0] - eb[x.1])
                .length()
                .total_cmp(&(ea[y.0] - eb[y.1]).length())
        })
        .unwrap_or((1, 0));
    let end = |k: usize| {
        if k == 0 {
            CurveEnd::Start
        } else {
            CurveEnd::End
        }
    };
    let config = BlendCurveConfig {
        end_a: end(i),
        end_b: end(j),
        continuity_a: level,
        continuity_b: level,
        scale_a: strength,
        scale_b: strength,
        ..Default::default()
    };
    blend_curves(a, b, config).map_err(failed)
}

/// Takes the part around the share `at` out of a curve, up to where the others cross it. What is
/// left is one curve or two.
pub fn trim(curve: &NurbsCurve, others: &[NurbsCurve], at: f64) -> Result<Vec<NurbsCurve>, String> {
    let (t0, t1) = curve.domain();
    let (size, least) = (t1 - t0, 1e-6 * (t1 - t0));
    let at = t0 + size * at;
    let mut cuts: Vec<f64> = others
        .iter()
        .flat_map(|o| intersect_curves_3d(curve, o, 1e-6))
        .filter(|h| h.distance < 1e-4)
        .map(|h| h.ta)
        .collect();
    cuts.retain(|t| *t > t0 + least && *t < t1 - least);
    cuts.sort_by(f64::total_cmp);
    if cuts.is_empty() {
        return Err("No other curve crosses this one".into());
    }
    let low = cuts.iter().copied().rfind(|t| *t < at);
    let high = cuts.iter().copied().find(|t| *t > at);
    if is_closed(curve) {
        if cuts.len() < 2 {
            return Err("A closed curve has to be crossed twice".into());
        }
        let (first, last) = (cuts[0], cuts[cuts.len() - 1]);
        return match (low, high) {
            (Some(a), Some(b)) => {
                joined(vec![curve.sub_curve(b, t1), curve.sub_curve(t0, a)]).map(|c| vec![c])
            }
            // The part goes over the start of the curve.
            _ => Ok(vec![curve.sub_curve(first, last)]),
        };
    }
    Ok(low
        .map(|t| curve.sub_curve(t0, t))
        .into_iter()
        .chain(high.map(|t| curve.sub_curve(t, t1)))
        .collect())
}

/// Two curves that meet in a corner, cut back, and the round between them.
pub fn round_between(
    a: &NurbsCurve,
    b: &NurbsCurve,
    mode: CurveFilletMode,
) -> Result<[NurbsCurve; 3], String> {
    let r = fillet_curves(a, b, mode).map_err(failed)?;
    Ok([r.trimmed_a, r.fillet, r.trimmed_b])
}

/// Rounds all corners of a curve, and says how many there are.
pub fn round_corners(
    curve: &NurbsCurve,
    mode: CurveFilletMode,
) -> Result<(NurbsCurve, usize), String> {
    let mut parts = curve.smooth_pieces();
    let n = parts.len();
    let corners = if is_closed(curve) && n > 1 { n } else { n - 1 };
    if corners == 0 {
        return Err("The curve has no corners".into());
    }
    let mut rounds = vec![None; n];
    for i in 0..corners {
        let next = (i + 1) % n;
        let from = ends(&parts[i])[1];
        let r = fillet_curves(&parts[i], &parts[next], mode).map_err(failed)?;
        // Cut back at the corner, and not at the other end.
        let whole = (r.corner_point - from).length() < 1e-3 * from.length().max(1.0);
        if !whole || (ends(&r.trimmed_a)[0] - ends(&parts[i])[0]).length() > 1e-9 {
            return Err("The radius is too large for the curve".into());
        }
        let round = if (ends(&r.fillet)[0] - ends(&r.trimmed_a)[1]).length() < 1e-6 {
            r.fillet
        } else {
            r.fillet.reverse()
        };
        (parts[i], parts[next], rounds[i]) = (r.trimmed_a, r.trimmed_b, Some(round));
    }
    let chain = parts
        .into_iter()
        .zip(rounds)
        .flat_map(|(p, r)| std::iter::once(p).chain(r))
        .collect();
    Ok((joined(chain)?, corners))
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::f64::consts::TAU;

    fn v(x: f64, y: f64) -> DVec3 {
        DVec3::new(x, y, 0.0)
    }

    fn square() -> NurbsCurve {
        NurbsCurve::rectangle(Axis3::world(DVec3::ZERO), 4.0, 2.0, 0.0).unwrap()
    }

    fn size(c: &NurbsCurve) -> DVec3 {
        let p = c.outline();
        let (lo, hi) = p
            .iter()
            .fold((p[0], p[0]), |(lo, hi), p| (lo.min(*p), hi.max(*p)));
        hi - lo
    }

    #[test]
    fn an_offset_goes_outside_and_keeps_corners() {
        for (d, x, y) in [(0.5, 5.0, 3.0), (-0.5, 3.0, 1.0)] {
            let c = offset(&square(), d).unwrap();
            assert!((size(&c) - v(x, y)).length() < 1e-6, "{d}: {:?}", size(&c));
            assert_eq!(
                (is_closed(&c), c.degree(), c.smooth_pieces().len()),
                (true, 1, 4),
                "{c:?}"
            );
        }
        assert!(offset(&square(), -1.5).is_err(), "nothing is left");
        let circle = NurbsCurve::circle(Axis3::world(DVec3::ZERO), 1.0).unwrap();
        let c = offset(&circle, 0.5).unwrap();
        assert!(c.outline().iter().all(|p| (p.length() - 1.5).abs() < 1e-12));
        assert!(offset(&circle, -1.0).is_err(), "nothing is left");
        // A half circle closed by a line has both: a crossing inside and a longer line outside.
        let half = NurbsCurve::arc(Axis3::world(DVec3::ZERO), 2.0, 0.0, TAU / 2.0).unwrap();
        let closed =
            join_exact(&[half, NurbsCurve::line(v(-2.0, 0.0), v(2.0, 0.0)).unwrap()]).unwrap();
        for (d, high) in [(0.5, 3.0), (-0.5, 1.0)] {
            let c = offset(&closed, d).unwrap();
            assert!(
                is_closed(&c) && (size(&c).y - high).abs() < 1e-3,
                "{d}: {:?}",
                size(&c)
            );
        }
    }

    #[test]
    fn trimming_takes_out_the_part_between_two_others() {
        let line = NurbsCurve::line(v(0.0, 0.0), v(10.0, 0.0)).unwrap();
        let across = |x: f64| NurbsCurve::line(v(x, -1.0), v(x, 1.0)).unwrap();
        let others = [across(3.0), across(7.0)];
        let left = trim(&line, &others, 0.5).unwrap();
        assert_eq!(
            left.iter()
                .map(|c| ends(c).map(|p| p.x.round()))
                .collect::<Vec<_>>(),
            [[0.0, 3.0], [7.0, 10.0]]
        );
        assert_eq!(trim(&line, &others, 0.1).unwrap().len(), 1);
        assert!(trim(&line, &[], 0.5).is_err());
        let circle = NurbsCurve::circle(Axis3::world(DVec3::ZERO), 2.0).unwrap();
        let cut = [NurbsCurve::line(v(0.0, -3.0), v(0.0, 3.0)).unwrap()];
        for (at, side) in [(0.01, -1.0), (0.5, 1.0)] {
            let left = trim(&circle, &cut, at).unwrap();
            assert!(
                left.len() == 1 && left[0].outline().iter().all(|p| p.x * side > -1e-5),
                "{at}"
            );
        }
    }

    #[test]
    fn corners_become_round() {
        for mode in [
            CurveFilletMode::CircularG1 { radius: 0.5 },
            CurveFilletMode::CurvatureG2 {
                radius: 0.4,
                form_factor: 1.0,
            },
        ] {
            let (c, n) = round_corners(&square(), mode).unwrap();
            assert!(n == 4 && is_closed(&c) && c.smooth_pieces().len() == 1);
            assert!((size(&c) - v(4.0, 2.0)).length() < 1e-9);
        }
        assert!(round_corners(&square(), CurveFilletMode::CircularG1 { radius: 1.5 }).is_err());
    }
}
