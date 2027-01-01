//! Trimming, extending, joining and bridging curves, and rounding their corners.

use kernel_geom::{
    BlendCurveConfig, CurveContinuity, CurveEnd, CurveFilletMode, NurbsCurve, ParametricCurve,
    blend_curves, fillet_curves, join_exact,
};
use kernel_math::DVec3;
use kernel_ssi::intersect_curves_3d;

use crate::curves::shape::{ends, failed, is_closed};

/// One curve out of several that follow one another. Lines in the same direction become one.
pub(crate) fn joined(chain: Vec<NurbsCurve>) -> Result<NurbsCurve, String> {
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
    use kernel_geom::Axis3;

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
