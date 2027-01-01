//! Several curves as one.

use kernel_math::DVec4;

use crate::curves::nurbs::NurbsCurve;
use crate::curves::shapes::homogeneous;
use crate::fitting::chord_length_params;
use crate::traits::{GeomError, ParametricCurve};

/// Joins 2 or more touching 3D `NurbsCurve` segments into a single continuous 3D `NurbsCurve`,
/// automatically ordering & flipping segments whose endpoints meet within `tol`.
pub fn join_nurbs_curves(curves: &[&NurbsCurve], tol: f64) -> Result<NurbsCurve, GeomError> {
    if curves.len() < 2 {
        return Err(GeomError::InvalidParameter(
            "join_nurbs_curves requires at least 2 curves",
        ));
    }
    let mut remaining: Vec<NurbsCurve> = curves.iter().map(|c| (*c).clone()).collect();
    let mut chain: Vec<NurbsCurve> = vec![remaining.remove(0)];

    while !remaining.is_empty() {
        let chain_start = {
            let c = &chain[0];
            c.evaluate(c.domain().0).point
        };
        let chain_end = {
            let c = chain.last().unwrap();
            c.evaluate(c.domain().1).point
        };
        let mut best: Option<(usize, bool, bool, f64)> = None; // (idx, append_end, flip, dist)
        for (i, cand) in remaining.iter().enumerate() {
            let (t0, t1) = cand.domain();
            let s = cand.evaluate(t0).point;
            let e = cand.evaluate(t1).point;
            let opts = [
                (true, false, (chain_end - s).length()),
                (true, true, (chain_end - e).length()),
                (false, true, (chain_start - s).length()),
                (false, false, (chain_start - e).length()),
            ];
            for (append_end, flip, d) in opts {
                if d <= tol && best.is_none_or(|b| d < b.3) {
                    best = Some((i, append_end, flip, d));
                }
            }
        }
        let Some((idx, append_end, flip, _)) = best else {
            return Err(GeomError::InvalidParameter(
                "curves do not meet at endpoints within join tolerance",
            ));
        };
        let mut seg = remaining.remove(idx);
        if flip {
            seg = seg.reverse();
        }
        if append_end {
            chain.push(seg);
        } else {
            chain.insert(0, seg);
        }
    }

    // If all segments share degree 1, build an exact degree-1 composite polyline NURBS
    if chain.iter().all(|c| c.degree() == 1) {
        let mut pts = Vec::new();
        for (si, seg) in chain.iter().enumerate() {
            for (ci, &h) in seg.control_points_hom().iter().enumerate() {
                if si > 0 && ci == 0 {
                    continue;
                }
                pts.push(h.truncate() / h.w);
            }
        }
        let params = chord_length_params(&pts);
        let mut knots = Vec::with_capacity(pts.len() + 2);
        knots.push(0.0);
        knots.extend_from_slice(&params);
        knots.push(1.0);
        let weights = vec![1.0; pts.len()];
        return NurbsCurve::new(1, knots, &pts, &weights);
    }

    crate::curves::join::join_exact(&chain)
}

/// Joins curves that follow one another into one, without changing the shape of any of them.
/// Gaps between them are closed in the middle.
pub fn join_exact(chain: &[NurbsCurve]) -> Result<NurbsCurve, GeomError> {
    let degree = chain
        .iter()
        .map(NurbsCurve::degree)
        .max()
        .ok_or(GeomError::InvalidParameter("nothing to join"))?;
    let mut knots = vec![0.0; degree + 1];
    let mut hom: Vec<DVec4> = Vec::new();
    let mut from = 0.0;
    for curve in chain {
        let mut curve = curve.clamped()?;
        while curve.degree() < degree {
            curve = curve.elevate_degree()?;
        }
        let length = curve.arc_length(16).max(1e-12);
        let curve = curve.reparameterize(from, from + length)?;
        from += length;
        let pts = curve.control_points_hom();
        match hom.last_mut() {
            None => hom.extend_from_slice(pts),
            Some(last) => {
                let scale = last.w / pts[0].w;
                let middle = 0.5 * (last.truncate() / last.w + pts[0].truncate() / pts[0].w);
                *last = homogeneous(middle, last.w);
                hom.extend(pts[1..].iter().map(|&h| scale * h));
            }
        }
        let inner = &curve.knots()[degree + 1..pts.len()];
        knots.extend_from_slice(inner);
        knots.extend(std::iter::repeat_n(from, degree));
    }
    knots.push(from);
    for k in &mut knots {
        *k /= from;
    }
    NurbsCurve::from_hom(degree, knots, &hom)
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::f64::consts::TAU;

    use kernel_math::DVec3;

    use crate::frame::Axis3;

    fn samples(c: &NurbsCurve, n: usize) -> Vec<DVec3> {
        let (a, b) = c.domain();
        (0..=n)
            .map(|i| c.evaluate(a + (b - a) * i as f64 / n as f64).point)
            .collect()
    }

    #[test]
    fn joining_keeps_every_shape() {
        let at = |x: f64, y: f64| DVec3::new(x, y, 0.0);
        let turned = Axis3 {
            origin: at(2.0, 1.0),
            ..Axis3::world(DVec3::ZERO)
        };
        let line = NurbsCurve::line(at(0.0, 0.0), at(2.0, 0.0)).unwrap();
        let arc = NurbsCurve::arc(turned, 1.0, -TAU / 4.0, TAU / 2.0).unwrap();
        // A cubic without control points on its ends, scaled as a whole by its weights.
        let pts = [
            at(4.0, 2.0),
            at(1.0, 1.5),
            at(1.0, 2.5),
            at(0.0, 5.0),
            at(-2.0, 3.0),
        ];
        let loose = NurbsCurve::new(
            3,
            (0..9).map(f64::from).collect(),
            &pts,
            &[2.0, 3.0, 2.0, 5.0, 2.0],
        )
        .unwrap();
        let clamped = loose.clamped().unwrap();
        assert!(
            (samples(&loose, 50)
                .iter()
                .zip(samples(&clamped, 50))
                .all(|(a, b)| (*a - b).length() < 1e-12))
        );
        let start = clamped.evaluate(clamped.domain().0).point;
        assert!(
            (start
                - clamped.control_points_hom()[0].truncate() / clamped.control_points_hom()[0].w)
                .length()
                < 1e-12
        );
        let bridge = NurbsCurve::line(at(2.0, 2.0), start).unwrap();

        let parts = [line, arc, bridge, loose];
        let joined = join_exact(&parts).unwrap();
        assert_eq!(joined.degree(), 3);
        for part in &parts {
            for p in samples(part, 40) {
                let (_, _, off) = joined.closest_point(p);
                assert!(off < 1e-9, "{off:e}");
            }
        }
        let total: f64 = parts.iter().map(|c| c.arc_length(256)).sum();
        assert!((joined.arc_length(1024) - total).abs() < 1e-6);
    }
}
