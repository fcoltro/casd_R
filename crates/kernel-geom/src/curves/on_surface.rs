//! Curves that run on a surface, from lines in its parameter plane.

use kernel_math::{DVec2, DVec3};

use crate::curves::interpolate::{Parameterization, interpolate_ep_curve};
use crate::curves::join::join_exact;
use crate::curves::nurbs::NurbsCurve;
use crate::surfaces::nurbs::NurbsSurface;
use crate::surfaces::trimmed::TrimmedNurbsSurface;
use crate::traits::{GeomError, ParametricCurve, ParametricSurface};

/// A turn above this is a corner, in radians.
const CORNER: f64 = 0.3;

/// A line in the parameter plane with the length of its way on the surface.
struct Path<'a> {
    surface: &'a NurbsSurface,
    line: &'a [DVec2],
    gone: Vec<f64>,
}

impl<'a> Path<'a> {
    fn new(surface: &'a NurbsSurface, line: &'a [DVec2]) -> Self {
        let mut gone = vec![0.0];
        let mut last = surface.evaluate(line[0].x, line[0].y).point;
        for w in line.windows(2) {
            let mut sum = gone[gone.len() - 1];
            for k in 1..=4 {
                let uv = w[0] + (w[1] - w[0]) * (f64::from(k) / 4.0);
                let p = surface.evaluate(uv.x, uv.y).point;
                sum += (p - last).length();
                last = p;
            }
            gone.push(sum);
        }
        Self {
            surface,
            line,
            gone,
        }
    }

    fn length(&self) -> f64 {
        self.gone[self.gone.len() - 1]
    }

    /// The place at a share of the length.
    fn at(&self, share: f64) -> DVec3 {
        let way = share.clamp(0.0, 1.0) * self.length();
        let k = (self.gone.partition_point(|g| *g <= way)).clamp(1, self.line.len() - 1);
        let step = self.gone[k] - self.gone[k - 1];
        let t = if step > 0.0 {
            ((way - self.gone[k - 1]) / step).min(1.0)
        } else {
            0.0
        };
        let uv = self.line[k - 1] + (self.line[k] - self.line[k - 1]) * t;
        self.surface.evaluate(uv.x, uv.y).point
    }

    /// The curve with the fewest points that keeps within `tolerance`, and how far it is off.
    fn curve(&self, tolerance: f64) -> Result<(NurbsCurve, f64), GeomError> {
        let mut best: Option<(NurbsCurve, f64)> = None;
        for n in [2_u32, 4, 5, 7, 10, 14, 20, 28, 40, 56, 80, 112, 160] {
            let share = |k: u32, n: u32| f64::from(k) / f64::from(n - 1);
            let points: Vec<DVec3> = (0..n).map(|k| self.at(share(k, n))).collect();
            let c = interpolate_ep_curve(&points, 3, Parameterization::Uniform)?;
            let (from, to) = c.domain();
            let tests = 4 * (n - 1) + 1;
            let off = (0..tests)
                .map(|k| {
                    let t = share(k, tests);
                    (c.evaluate(from + (to - from) * t).point - self.at(t)).length()
                })
                .fold(0.0, f64::max);
            if best.as_ref().is_none_or(|b| off < b.1) {
                best = Some((c, off));
            }
            if off <= tolerance {
                break;
            }
        }
        best.ok_or(GeomError::InvalidParameter("the line has no length"))
    }
}

/// The curve on a surface along a line in its parameter plane, with as few control points as the
/// tolerance allows. Sharp corners stay. Also says how far it is off.
pub fn curve_on_surface(
    surface: &NurbsSurface,
    line: &[DVec2],
    tolerance: f64,
) -> Result<(NurbsCurve, f64), GeomError> {
    let mut line = line.to_vec();
    line.dedup_by(|a, b| (*a - *b).length() < 1e-14);
    if line.len() < 2 {
        return Err(GeomError::InvalidParameter("the line has no length"));
    }
    let size = surface.bounding_box().diagonal_len();
    let points: Vec<DVec3> = (line.iter())
        .map(|p| surface.evaluate(p.x, p.y).point)
        .collect();
    let mut cuts = vec![0];
    // Steps too short to have a direction do not make a corner.
    let clear = 1e-5 * size;
    let mut before: Option<DVec3> = None;
    for k in 1..points.len() {
        let way = points[k] - points[k - 1];
        if way.length() < clear {
            continue;
        }
        let way = way.normalize();
        if let Some(b) = before
            && b.cross(way).length().atan2(b.dot(way)) > CORNER
        {
            cuts.push(k - 1);
        }
        before = Some(way);
    }
    cuts.push(points.len() - 1);
    cuts.dedup();
    let mut pieces = Vec::new();
    let mut off: f64 = 0.0;
    for w in cuts.windows(2) {
        let path = Path::new(surface, &line[w[0]..=w[1]]);
        if path.length() > 1e-9 * size {
            let (curve, far) = path.curve(tolerance)?;
            off = off.max(far);
            pieces.push(curve);
        }
    }
    match pieces.len() {
        0 => Err(GeomError::InvalidParameter("the line has no length")),
        1 => Ok((pieces.remove(0), off)),
        _ => Ok((join_exact(&pieces)?, off)),
    }
}

/// Where the line from `a` to `b` crosses the loops around a face, as shares of it, with its ends.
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

impl TrimmedNurbsSurface {
    /// The parts of a line in the parameter plane that lie on the face.
    pub fn parts_on(&self, line: &[DVec2]) -> Vec<Vec<DVec2>> {
        if self.is_whole() {
            return vec![line.to_vec()];
        }
        let mut parts: Vec<Vec<DVec2>> = Vec::new();
        let mut goes_on = false;
        for w in line.windows(2) {
            let shares = crossings(self, w[0], w[1]);
            for s in shares.windows(2).filter(|s| s[1] - s[0] > 1e-12) {
                let [a, b, mid] =
                    [s[0], s[1], 0.5 * (s[0] + s[1])].map(|t| w[0] + (w[1] - w[0]) * t);
                if !self.contains_uv(mid.x, mid.y) {
                    goes_on = false;
                    continue;
                }
                match parts.last_mut().filter(|_| goes_on) {
                    Some(part) => part.push(b),
                    None => parts.push(vec![a, b]),
                }
                goes_on = true;
            }
        }
        // What starts and ends in the middle of a closed line is one part.
        let closed = line.len() > 2 && (line[0] - line[line.len() - 1]).length() < 1e-9;
        if closed && goes_on && parts.len() > 1 && parts[0][0] == line[0] {
            let first = parts.remove(0);
            if let Some(last) = parts.last_mut() {
                last.extend(&first[1..]);
            }
        }
        parts
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::frame::Axis3;
    use crate::surfaces::trimmed::TrimLoop2D;

    fn ball() -> NurbsSurface {
        NurbsSurface::sphere(Axis3::world(DVec3::new(1.0, 2.0, 3.0)), 2.0).unwrap()
    }

    #[test]
    fn a_slanted_line_on_a_ball_needs_few_points() {
        let s = ball();
        let (u, v) = (s.domain_u(), s.domain_v());
        let at = |a: f64, b: f64| DVec2::new(u.0 + (u.1 - u.0) * a, v.0 + (v.1 - v.0) * b);
        let (c, off) = curve_on_surface(&s, &[at(0.1, 0.3), at(0.4, 0.7)], 1e-3).unwrap();
        assert!(off <= 1e-3 && c.control_points_hom().len() <= 14);
        for k in 0..=100 {
            let t = c.domain().0 + (c.domain().1 - c.domain().0) * f64::from(k) / 100.0;
            let far = (c.evaluate(t).point - DVec3::new(1.0, 2.0, 3.0)).length();
            assert!((far - 2.0).abs() < 2e-3);
        }
        let end = s.evaluate(at(0.4, 0.7).x, at(0.4, 0.7).y).point;
        assert!((c.evaluate(c.domain().1).point - end).length() < 1e-9);
    }

    #[test]
    fn corners_stay_sharp() {
        let s = NurbsSurface::new(
            1,
            1,
            vec![0.0, 0.0, 1.0, 1.0],
            vec![0.0, 0.0, 1.0, 1.0],
            2,
            2,
            &[
                DVec3::ZERO,
                DVec3::new(0.0, 4.0, 0.0),
                DVec3::new(4.0, 0.0, 0.0),
                DVec3::new(4.0, 4.0, 1.0),
            ],
            &[1.0; 4],
        )
        .unwrap();
        let p = |x: f64, y: f64| DVec2::new(x, y);
        let square = [
            p(0.2, 0.2),
            p(0.8, 0.2),
            p(0.8, 0.8),
            p(0.2, 0.8),
            p(0.2, 0.2),
        ];
        let (c, off) = curve_on_surface(&s, &square, 1e-4).unwrap();
        assert!(off < 1e-4);
        let corner = s.evaluate(0.8, 0.8).point;
        let near = (0..=4000)
            .map(|k| {
                let t = c.domain().0 + (c.domain().1 - c.domain().0) * f64::from(k) / 4000.0;
                (c.evaluate(t).point - corner).length()
            })
            .fold(f64::INFINITY, f64::min);
        assert!(near < 2e-3, "{near}");
    }

    #[test]
    fn a_hole_parts_a_line() {
        let s = ball();
        let (u, v) = (s.domain_u(), s.domain_v());
        let at = |a: f64, b: f64| DVec2::new(u.0 + (u.1 - u.0) * a, v.0 + (v.1 - v.0) * b);
        let hole = vec![at(0.4, 0.4), at(0.6, 0.4), at(0.6, 0.6), at(0.4, 0.6)];
        let mut face = TrimmedNurbsSurface::untrimmed(s.clone());
        face.add_hole_loop(TrimLoop2D::new(hole, false).unwrap())
            .unwrap();
        let line = [at(0.1, 0.5), at(0.9, 0.5)];
        let parts = face.parts_on(&line);
        assert_eq!(parts.len(), 2);
        assert!((parts[0][1] - at(0.4, 0.5)).length() < 1e-9);
        assert!((parts[1][0] - at(0.6, 0.5)).length() < 1e-9);
        assert_eq!(face.parts_on(&[at(0.45, 0.5), at(0.55, 0.5)]).len(), 0);
        // A closed line that starts on the face is not parted at its start.
        let round = [
            at(0.3, 0.3),
            at(0.5, 0.3),
            at(0.5, 0.5),
            at(0.3, 0.5),
            at(0.3, 0.3),
        ];
        assert_eq!(face.parts_on(&round).len(), 1);
    }
}
