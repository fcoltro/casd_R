//! Curves at a distance, with their corners.

use kernel_geom::{
    CurveFilletMode, NurbsCurve, ParametricCurve, fillet_curves, offset_curve_nurbs,
};
use kernel_ssi::intersect_curves_3d;

use crate::curves::edit::joined;
use crate::curves::shape::{circle_of, ends, failed, is_closed, mapped, normal_of, plain_pieces};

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
        let mut from = plain_pieces(curve);
        // One that closes with a corner needs another end for that to be between two parts.
        if let ([one], true) = (&from[..], closed) {
            let (a, b) = one.domain();
            let [start, end] = [a, b].map(|t| one.evaluate(t).d1.normalize());
            if start.dot(end) < 1.0 - 1e-12 {
                let middle = 0.5 * (a + b);
                from = vec![one.sub_curve(a, middle), one.sub_curve(middle, b)];
            }
        }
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

/// Two curves that meet in a corner, cut back, and the round between them.
pub fn round_between(
    a: &NurbsCurve,
    b: &NurbsCurve,
    mode: CurveFilletMode,
) -> Result<[NurbsCurve; 3], String> {
    let r = fillet_curves(a, b, mode).map_err(failed)?;
    Ok([r.trimmed_a, r.fillet, r.trimmed_b])
}

#[cfg(test)]
mod tests {
    use super::*;
    use kernel_geom::{Axis3, join_exact};
    use kernel_math::DVec3;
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
}
