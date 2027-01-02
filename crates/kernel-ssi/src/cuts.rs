//! Curves in the parameter plane of a surface along which something else cuts it.

use kernel_geom::{
    GeomError, NurbsCurve, NurbsSurface, ParametricCurve, ParametricSurface, TrimmedNurbsSurface,
    curve_over_surface, extrude_curve_to_nurbs,
};
use kernel_math::{DVec2, DVec3, LocalFrame};

use crate::surfaces::intersect::{IntersectionPoint, SsiConfig, intersect_surfaces};
use crate::surfaces::newton::newton_project;

fn extent(s: &NurbsSurface) -> f64 {
    let b = s.bounding_box();
    (b.max() - b.min()).length()
}

/// Puts points between `a` and `b` until the line between them is as good as the curve.
fn refine(
    surfaces: [&NurbsSurface; 2],
    frame: LocalFrame,
    (a, b): (IntersectionPoint, IntersectionPoint),
    fine: f64,
    depth: usize,
    out: &mut Vec<IntersectionPoint>,
) {
    let mid = |x: f64, y: f64| 0.5 * (x + y);
    let (ua, va) = (mid(a.ua, b.ua), mid(a.va, b.va));
    let (ub, vb) = (mid(a.ub, b.ub), mid(a.vb, b.vb));
    let found = newton_project(surfaces[0], surfaces[1], frame, ua, va, ub, vb, 1e-10);
    if let Some((m, _)) = found
        && depth > 0
    {
        let on = surfaces[0].evaluate(ua, va).point;
        let gap = (a.point - b.point).length();
        // Further away it belongs to another branch.
        if (m.point - on).length() > fine && (m.point - on).length() < 0.5 * gap {
            refine(surfaces, frame, (a, m), fine, depth - 1, out);
            refine(surfaces, frame, (m, b), fine, depth - 1, out);
            return;
        }
    }
    out.push(b);
}

/// Where the line from `a` to `b` crosses the loops around a face, as shares of it.
fn crossings(face: &TrimmedNurbsSurface, a: DVec2, b: DVec2) -> Vec<f64> {
    let cross = |x: DVec2, y: DVec2| x.x * y.y - x.y * y.x;
    let mut at = vec![0.0, 1.0];
    for l in face.loops() {
        let p = &l.points_uv;
        for i in 0..p.len() {
            let (c, d) = (p[i], p[(i + 1) % p.len()]);
            let det = cross(b - a, d - c);
            let (t, u) = (cross(c - a, d - c) / det, cross(c - a, b - a) / det);
            if t > 0.0 && t < 1.0 && (0.0..=1.0).contains(&u) {
                at.push(t);
            }
        }
    }
    at.sort_by(f64::total_cmp);
    at
}

/// Where a face cuts a surface, as curves in the parameter plane of the surface. What lies on their
/// left is behind the face, seen from where its normal points.
pub fn cuts_by_face(surface: &NurbsSurface, cutter: &TrimmedNurbsSurface) -> Vec<Vec<DVec2>> {
    let (box_a, box_b) = (surface.bounding_box(), cutter.surface.bounding_box());
    let size = extent(surface).min(extent(&cutter.surface));
    let apart = |a: f64, b: f64| a > b + 1e-9 * size;
    let (a, b) = ((box_a.min(), box_a.max()), (box_b.min(), box_b.max()));
    if [(a.0, b.1), (b.0, a.1)]
        .iter()
        .any(|(l, h)| apart(l.x, h.x) || apart(l.y, h.y) || apart(l.z, h.z))
    {
        return Vec::new();
    }
    let config = SsiConfig {
        step_size: 0.02 * size,
        ..SsiConfig::default()
    };
    let frame = LocalFrame::new(0.5 * (a.0 + a.1));
    let whole = cutter.is_whole();
    let mut cuts = Vec::new();
    let closed = [surface, &cutter.surface].map(NurbsSurface::closed_directions);
    for found in intersect_surfaces(surface, &cutter.surface, config).curves {
        let mut ends = found.points;
        // Along the normal of the surface times that of the face.
        let k = ends.len() / 2;
        let way = ends[k].point - ends[k.saturating_sub(1)].point;
        let normals = (
            surface.evaluate(ends[k].ua, ends[k].va).normal(),
            cutter.surface.evaluate(ends[k].ub, ends[k].vb).normal(),
        );
        if let (Some(a), Some(b)) = normals
            && a.cross(b).dot(way) < 0.0
        {
            ends.reverse();
        }
        if found.is_closed {
            ends.push(ends[0]);
        }
        let mut part: Vec<DVec2> = Vec::new();
        for w in ends.windows(2) {
            let [a, b] = [&w[0], &w[1]].map(|p| DVec2::new(p.ua, p.va));
            let [c, d] = [&w[0], &w[1]].map(|p| DVec2::new(p.ub, p.vb));
            if let Some((out, back)) = surface.over_seam(closed[0], a, b) {
                // The two sides of the seam are far apart in the parameter plane.
                if whole || (cutter.contains_uv(c.x, c.y) && cutter.contains_uv(d.x, d.y)) {
                    if part.is_empty() {
                        part.push(a);
                    }
                    part.push(out);
                    cuts.push(std::mem::replace(&mut part, vec![back, b]));
                } else if !part.is_empty() {
                    cuts.push(std::mem::take(&mut part));
                }
                continue;
            }
            let hops = cutter.surface.over_seam(closed[1], c, d).is_some();
            let mut points = vec![w[0]];
            if hops {
                points.push(w[1]);
            } else {
                let pair = (w[0], w[1]);
                let both = [surface, &cutter.surface];
                refine(both, frame, pair, 2e-6 * size, 6, &mut points);
            }
            for w in points.windows(2) {
                let [a, b] = [&w[0], &w[1]].map(|p| DVec2::new(p.ua, p.va));
                let [c, d] = [&w[0], &w[1]].map(|p| DVec2::new(p.ub, p.vb));
                // Only where the other face is not trimmed.
                let shares = if whole || hops {
                    vec![0.0, 1.0]
                } else {
                    crossings(cutter, c, d)
                };
                for t in shares.windows(2) {
                    let mid = if hops {
                        c
                    } else {
                        c + (d - c) * (0.5 * (t[0] + t[1]))
                    };
                    if whole || cutter.contains_uv(mid.x, mid.y) {
                        if part.is_empty() {
                            part.push(a + (b - a) * t[0]);
                        }
                        part.push(a + (b - a) * t[1]);
                    } else if !part.is_empty() {
                        cuts.push(std::mem::take(&mut part));
                    }
                }
            }
        }
        if !part.is_empty() {
            cuts.push(part);
        }
    }
    cuts
}

fn moved(c: &NurbsCurve, by: DVec3) -> Result<NurbsCurve, GeomError> {
    let (points, weights): (Vec<_>, Vec<_>) = (c.control_points_hom().iter())
        .map(|h| (h.truncate() / h.w + by, h.w))
        .unzip();
    NurbsCurve::new(c.degree(), c.knots().to_vec(), &points, &weights)
}

/// Where a curve cuts a surface: moved onto it along `way` and against it, or to the nearest
/// points without one.
pub fn cuts_by_curve(
    surface: &NurbsSurface,
    curve: &NurbsCurve,
    way: Option<DVec3>,
) -> Result<Vec<Vec<DVec2>>, GeomError> {
    let pieces = curve.smooth_pieces();
    let Some(way) = way else {
        let closed = surface.closed_directions();
        let mut cuts = Vec::new();
        for part in pieces.iter().flat_map(|c| curve_over_surface(c, surface)) {
            let mut cut = vec![part[0]];
            for w in part.windows(2) {
                if let Some((out, back)) = surface.over_seam(closed, w[0], w[1]) {
                    cut.push(out);
                    cuts.push(std::mem::replace(&mut cut, vec![back]));
                }
                cut.push(w[1]);
            }
            cuts.push(cut);
        }
        return Ok(cuts);
    };
    if way.length_squared() < 1e-18 {
        return Err(GeomError::InvalidParameter("the direction has no length"));
    }
    let way = way.normalize();
    let bounds = surface.bounding_box();
    let (middle, half) = (
        0.5 * (bounds.min() + bounds.max()),
        0.5 * (bounds.max() - bounds.min()).length(),
    );
    let mut cuts = Vec::new();
    for c in pieces {
        let heights =
            (c.control_points_hom().iter()).map(|h| (h.truncate() / h.w - middle).dot(way));
        let (low, high) = heights.fold((f64::MAX, f64::MIN), |(l, h), x| (l.min(x), h.max(x)));
        let (t0, t1) = c.domain();
        let along = |t: f64| c.evaluate(t0 + (t1 - t0) * t).point;
        let wide = (0..=8)
            .map(|k| along(f64::from(k) / 8.0) - along(0.0))
            .map(|d| (d - way * d.dot(way)).length())
            .fold(0.0, f64::max);
        if wide < 1e-9 * half {
            continue;
        }
        // A wall through the curve that goes past the surface on both sides.
        let (from, to) = (-1.02 * half - high, 1.02 * half - low);
        let wall = extrude_curve_to_nurbs(&moved(&c, way * from)?, way, to - from)?;
        cuts.extend(cuts_by_face(surface, &TrimmedNurbsSurface::untrimmed(wall)));
    }
    Ok(cuts)
}

#[cfg(test)]
mod tests {
    use kernel_geom::Axis3;

    use super::*;

    const AXES: Axis3 = Axis3 {
        origin: DVec3::ZERO,
        x_axis: DVec3::X,
        y_axis: DVec3::Y,
        z_axis: DVec3::Z,
    };

    fn line(a: DVec3, b: DVec3) -> NurbsCurve {
        NurbsCurve::new(1, vec![0.0, 0.0, 1.0, 1.0], &[a, b], &[1.0; 2]).unwrap()
    }

    fn sheet(from: DVec3, along: DVec3, up: DVec3) -> NurbsSurface {
        extrude_curve_to_nurbs(&line(from, from + along), up, up.length()).unwrap()
    }

    fn tube(radius: f64) -> NurbsSurface {
        let c = NurbsCurve::circle(AXES, radius).unwrap();
        extrude_curve_to_nurbs(&c, DVec3::Z, 4.0).unwrap()
    }

    /// Sizes of the pieces in space, the smallest first.
    fn pieces(face: &TrimmedNurbsSurface, cuts: &[Vec<DVec2>]) -> Vec<f64> {
        let d = face.divide(cuts);
        let size = |k: usize| -> f64 {
            let faces = d.faces(|j| j == k).unwrap();
            let mesh = kernel_geom::tessellate_faces(&faces, 48, 48);
            let p = &mesh.positions;
            (mesh.triangles.iter())
                .map(|t| t.map(|i| p[i as usize]))
                .map(|[a, b, c]| 0.5 * (b - a).cross(c - a).length())
                .sum()
        };
        let mut all: Vec<f64> = (0..d.len()).map(size).collect();
        all.sort_by(f64::total_cmp);
        all
    }

    #[test]
    fn a_tube_cuts_a_round_hole_and_a_sheet_cuts_the_tube() {
        let flat = sheet(DVec3::new(-3.0, -3.0, 2.0), DVec3::X * 6.0, DVec3::Y * 6.0);
        let cuts = cuts_by_face(&flat, &TrimmedNurbsSurface::untrimmed(tube(1.0)));
        for p in cuts.iter().flatten() {
            let r = flat.evaluate(p.x, p.y).point;
            assert!((r.x.hypot(r.y) - 1.0).abs() < 1e-7);
        }
        let face = TrimmedNurbsSurface::untrimmed(flat.clone());
        let all = pieces(&face, &cuts);
        assert_eq!(all.len(), 2);
        assert!((all[0] - std::f64::consts::PI).abs() < 1e-3, "{all:?}");

        let round = TrimmedNurbsSurface::untrimmed(tube(1.0));
        let all = pieces(&round, &cuts_by_face(&round.surface, &face));
        assert_eq!(all.len(), 2, "{all:?}");
        // With a hole as wide as the tube there is nothing left to cut it.
        let d = face.divide(&cuts_by_face(
            &flat,
            &TrimmedNurbsSurface::untrimmed(tube(1.5)),
        ));
        let hole = d.piece_at(DVec2::new(0.5, 0.5)).unwrap();
        let ring = d.faces(|k| k != hole).unwrap().remove(0);
        assert_eq!(
            pieces(&round, &cuts_by_face(&round.surface, &ring)).len(),
            1
        );
    }

    #[test]
    fn a_curve_cuts_along_a_direction_or_at_the_nearest_points() {
        let flat = sheet(DVec3::new(-3.0, -3.0, 2.0), DVec3::X * 6.0, DVec3::Y * 6.0);
        let face = TrimmedNurbsSurface::untrimmed(flat.clone());
        let circle = NurbsCurve::circle(AXES, 1.5).unwrap();
        let wave = line(DVec3::new(-4.0, 1.0, 0.0), DVec3::new(4.0, 1.0, 0.0));
        for way in [None, Some(DVec3::Z)] {
            let all = pieces(&face, &cuts_by_curve(&flat, &circle, way).unwrap());
            assert_eq!(all.len(), 2, "{way:?} {all:?}");
            assert!(
                (all[0] - 2.25 * std::f64::consts::PI).abs() < 5e-3,
                "{all:?}"
            );
            let all = pieces(&face, &cuts_by_curve(&flat, &wave, way).unwrap());
            assert_eq!(all.len(), 2, "{way:?} {all:?}");
            assert!((all[0] - 12.0).abs() < 1e-4, "{all:?}");
        }
        // Through a tube it goes in and out again.
        let round = TrimmedNurbsSurface::untrimmed(tube(2.0));
        let side = Axis3 {
            origin: DVec3::new(0.0, 0.0, 2.0),
            x_axis: DVec3::Y,
            y_axis: DVec3::Z,
            z_axis: DVec3::X,
        };
        let circle = NurbsCurve::circle(side, 1.0).unwrap();
        let cuts = cuts_by_curve(&round.surface, &circle, Some(DVec3::X)).unwrap();
        let all = pieces(&round, &cuts);
        assert_eq!(all.len(), 3, "{all:?}");
        assert!((all[0] - all[1]).abs() < 1e-2);
    }

    #[test]
    fn corners_of_a_curve_and_of_a_box_stay_closed() {
        let flat = sheet(DVec3::new(-3.0, -3.0, 2.0), DVec3::X * 6.0, DVec3::Y * 6.0);
        let face = TrimmedNurbsSurface::untrimmed(flat.clone());
        let corners = [
            (-1.0, -1.0),
            (1.0, -1.0),
            (1.0, 1.0),
            (-1.0, 1.0),
            (-1.0, -1.0),
        ];
        let p = corners.map(|(x, y)| DVec3::new(x + 0.1, y, 0.5));
        let knots = vec![0.0, 0.0, 1.0, 2.0, 3.0, 4.0, 4.0];
        let square = NurbsCurve::new(1, knots, &p, &[1.0; 5]).unwrap();
        for way in [None, Some(DVec3::Z)] {
            let all = pieces(&face, &cuts_by_curve(&flat, &square, way).unwrap());
            assert!(
                all.len() == 2 && (all[0] - 4.0).abs() < 1e-5,
                "{way:?} {all:?}"
            );
        }
        let mut cuts = Vec::new();
        for w in p.windows(2) {
            let wall = sheet(w[0], w[1] - w[0], DVec3::Z * 3.0);
            cuts.extend(cuts_by_face(&flat, &TrimmedNurbsSurface::untrimmed(wall)));
        }
        let all = pieces(&face, &cuts);
        assert!(all.len() == 2 && (all[0] - 4.0).abs() < 1e-5, "{all:?}");
    }

    #[test]
    fn a_cut_that_goes_over_the_seam_leaves_two_pieces() {
        let round = TrimmedNurbsSurface::untrimmed(tube(1.0));
        // Each way round the tube, and once with a curve that lies on it.
        for lean in [-0.3, 0.0, 0.3] {
            let way = DVec3::new(1.0, lean, 0.2).normalize() * 6.0;
            let side = DVec3::new(-lean, 1.0, 0.0).normalize() * 6.0;
            let wall = sheet(DVec3::Z * 2.0 - way * 0.5 - side * 0.5, way, side);
            let cuts = cuts_by_face(&round.surface, &TrimmedNurbsSurface::untrimmed(wall));
            let all = pieces(&round, &cuts);
            assert_eq!(all.len(), 2, "{lean} {all:?}");
            assert!(
                (all[0] - 4.0 * std::f64::consts::PI).abs() < 1e-2,
                "{lean} {all:?}"
            );
        }
        let ring = Axis3 {
            origin: DVec3::Z,
            x_axis: DVec3::new(0.6, 0.8, 0.0),
            y_axis: DVec3::new(-0.8, 0.6, 0.0),
            ..AXES
        };
        let ring = NurbsCurve::circle(ring, 1.0).unwrap();
        let all = pieces(&round, &cuts_by_curve(&round.surface, &ring, None).unwrap());
        assert_eq!(all.len(), 2);
        assert!((all[0] - std::f64::consts::TAU).abs() < 1e-2, "{all:?}");
    }

    #[test]
    fn what_is_behind_the_cutter_lies_on_the_left() {
        let flat = sheet(DVec3::new(-3.0, -3.0, 2.0), DVec3::X * 6.0, DVec3::Y * 6.0);
        for turned in [false, true] {
            let wall = sheet(DVec3::new(-4.0, 1.0, 0.0), DVec3::X * 8.0, DVec3::Z * 4.0);
            let wall = TrimmedNurbsSurface::untrimmed(wall);
            let wall = if turned { wall.reversed() } else { wall };
            let back = -wall.surface.evaluate(0.5, 0.5).normal().unwrap();
            for cut in cuts_by_face(&flat, &wall) {
                let (a, b) = (cut[0], cut[cut.len() - 1]);
                let m = (a + b) * 0.5;
                let left = m + DVec2::new(a.y - b.y, b.x - a.x) * 0.1;
                let [m, left] = [m, left].map(|q| flat.evaluate(q.x, q.y).point);
                assert!((left - m).dot(back) > 0.0, "{turned}");
            }
        }
    }
}
