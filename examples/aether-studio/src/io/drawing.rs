//! Reads the curves of 2D drawings in DXF and SVG files, exactly.
//!
//! Of DXF files it reads `LINE`, `CIRCLE`, `ARC`, `ELLIPSE`, `LWPOLYLINE`, `POLYLINE` and `SPLINE`, of
//! SVG files lines, rectangles, circles, ellipses, polygons and paths. Pieces that follow one another
//! become one curve.

use std::f64::consts::TAU;

use kernel_geom::{Axis3, BezierCurve, NurbsCurve, join_exact};
use kernel_math::{DVec2, DVec3};

use crate::curves::shape;
use crate::io::dxf::parse_dxf_entities;
use crate::io::svg::parse_svg_entities;

/// How far the ends of pieces that follow one another may be apart, as part of the size of the drawing.
const GAP: f64 = 1e-6;

/// The size of an SVG drawing in the scene. Pixels are no length.
const SVG_SIZE: f64 = 10.0;

/// The curves of an ASCII DXF file, in its place and size.
pub fn curves_from_dxf(text: &str) -> Result<Vec<NurbsCurve>, String> {
    let curves = parse_dxf_entities(text).joined();
    if curves.is_empty() {
        return Err(
            "The DXF file has no lines, circles, arcs, ellipses, polylines or splines".into(),
        );
    }
    Ok(curves)
}

/// The curves of an SVG file, around the origin and in a handy size.
pub fn curves_from_svg(text: &str) -> Result<Vec<NurbsCurve>, String> {
    let curves = parse_svg_entities(text).joined();
    let Some((lo, hi)) = bounds(&curves) else {
        return Err(
            "The SVG file has no shapes that can be read. Text must be turned into paths first"
                .into(),
        );
    };
    let (middle, size) = ((lo + hi) * 0.5, (hi - lo).x.max((hi - lo).y).max(1e-9));
    let scale = SVG_SIZE / size;
    // Its y axis points down.
    let place = |p: DVec3| DVec3::new((p.x - middle.x) * scale, (middle.y - p.y) * scale, 0.0);
    Ok(curves.iter().map(|c| shape::mapped(c, place)).collect())
}

fn bounds(curves: &[NurbsCurve]) -> Option<(DVec3, DVec3)> {
    let points = curves
        .iter()
        .flat_map(|c| c.control_points_hom().iter().map(|h| h.truncate() / h.w));
    points.fold(None, |b, p| {
        Some(b.map_or((p, p), |(lo, hi): (DVec3, DVec3)| (lo.min(p), hi.max(p))))
    })
}

fn flat(p: DVec2) -> DVec3 {
    DVec3::new(p.x, p.y, 0.0)
}

/// The curves found so far. Those without a size are left out.
#[derive(Debug, Default)]
pub(crate) struct Curves(Vec<NurbsCurve>);

impl Curves {
    pub(crate) fn add(&mut self, curve: Result<NurbsCurve, String>) {
        self.0.extend(curve);
    }

    pub(crate) fn line(&mut self, a: DVec2, b: DVec2) {
        if (b - a).length() > 1e-9 {
            self.add(NurbsCurve::polyline(&[flat(a), flat(b)]).map_err(|e| e.to_string()));
        }
    }

    pub(crate) fn bezier(&mut self, points: &[DVec2]) {
        if points.iter().any(|p| (*p - points[0]).length() > 1e-9) {
            let curve = BezierCurve::new(points.iter().map(|p| flat(*p)).collect());
            self.add(curve.map(|c| c.to_nurbs()).map_err(|e| e.to_string()));
        }
    }

    pub(crate) fn ellipse(&mut self, center: DVec2, rx: f64, ry: f64) {
        self.arc(center, [rx, ry], 0.0, 0.0, TAU);
    }

    /// Part of an ellipse that is turned by `turn`. It is a circle that was stretched.
    pub(crate) fn arc(&mut self, center: DVec2, radii: [f64; 2], turn: f64, from: f64, sweep: f64) {
        if radii[0].min(radii[1]) < 1e-9 || sweep.abs() < 1e-9 {
            return;
        }
        let (sin, cos) = turn.sin_cos();
        let unit = NurbsCurve::arc(Axis3::world(DVec3::ZERO), 1.0, from, sweep.clamp(-TAU, TAU));
        self.add(unit.map_err(|e| e.to_string()).map(|c| {
            shape::mapped(&c, |p| {
                let (x, y) = (radii[0] * p.x, radii[1] * p.y);
                flat(center) + DVec3::new(cos * x - sin * y, sin * x + cos * y, 0.0)
            })
        }));
    }

    /// One curve for every row of pieces that follow one another, in either direction.
    fn joined(self) -> Vec<NurbsCurve> {
        let Some((lo, hi)) = bounds(&self.0) else {
            return Vec::new();
        };
        let gap = GAP * (hi - lo).length();
        let mut left: Vec<Option<NurbsCurve>> = self.0.into_iter().map(Some).collect();
        let mut out = Vec::new();
        for first in 0..left.len() {
            let Some(curve) = left[first].take() else {
                continue;
            };
            let mut row = std::collections::VecDeque::from([curve]);
            let ends = |row: &std::collections::VecDeque<NurbsCurve>| {
                [shape::ends(&row[0])[0], shape::ends(&row[row.len() - 1])[1]]
            };
            'grow: loop {
                let [start, end] = ends(&row);
                if (start - end).length() <= gap {
                    break;
                }
                for next in &mut left[first + 1..] {
                    let Some(curve) = next else { continue };
                    let [a, b] = shape::ends(curve);
                    let near = |p: DVec3, q: DVec3| (p - q).length() <= gap;
                    if near(a, b) {
                        continue;
                    }
                    let (at_end, turned) = match () {
                        () if near(end, a) => (true, false),
                        () if near(end, b) => (true, true),
                        () if near(start, b) => (false, false),
                        () if near(start, a) => (false, true),
                        () => continue,
                    };
                    let curve = if turned {
                        curve.reverse()
                    } else {
                        curve.clone()
                    };
                    *next = None;
                    if at_end {
                        row.push_back(curve);
                    } else {
                        row.push_front(curve);
                    }
                    continue 'grow;
                }
                break;
            }
            let row = Vec::from(row);
            match join_exact(&row) {
                Ok(c) if row.len() > 1 => out.push(c),
                _ => out.extend(row),
            }
        }
        out
    }

    #[allow(clippy::too_many_arguments)]
    pub(crate) fn svg_arc(
        &mut self,
        p1: DVec2,
        p2: DVec2,
        mut rx: f64,
        mut ry: f64,
        phi: f64,
        large_arc: bool,
        sweep: bool,
    ) {
        if (p2 - p1).length() < 1e-7 {
            return;
        }
        if rx < 1e-7 || ry < 1e-7 {
            self.line(p1, p2);
            return;
        }
        // W3C SVG F.6.5 Endpoint-to-Center Arc Parameterization
        let (sin_p, cos_p) = phi.sin_cos();
        let dx2 = 0.5 * (p1.x - p2.x);
        let dy2 = 0.5 * (p1.y - p2.y);
        let x1p = cos_p * dx2 + sin_p * dy2;
        let y1p = -sin_p * dx2 + cos_p * dy2;
        let lam = (x1p * x1p) / (rx * rx) + (y1p * y1p) / (ry * ry);
        if lam > 1.0 {
            let s = lam.sqrt();
            rx *= s;
            ry *= s;
        }
        let rx2 = rx * rx;
        let ry2 = ry * ry;
        let x1p2 = x1p * x1p;
        let y1p2 = y1p * y1p;
        let num = (rx2 * ry2 - rx2 * y1p2 - ry2 * x1p2).max(0.0);
        let den = (rx2 * y1p2 + ry2 * x1p2).max(1e-12);
        let coef = (num / den).sqrt() * if large_arc == sweep { -1.0 } else { 1.0 };
        let cxp = coef * (rx * y1p / ry);
        let cyp = coef * (-ry * x1p / rx);
        let cx = cos_p * cxp - sin_p * cyp + 0.5 * (p1.x + p2.x);
        let cy = sin_p * cxp + cos_p * cyp + 0.5 * (p1.y + p2.y);

        let vec_ang = |u: DVec2, v: DVec2| -> f64 {
            let dot = (u.x * v.x + u.y * v.y) / (u.length() * v.length()).max(1e-12);
            let sign = if u.x * v.y - u.y * v.x < 0.0 {
                -1.0
            } else {
                1.0
            };
            sign * dot.clamp(-1.0, 1.0).acos()
        };
        let u = DVec2::new((x1p - cxp) / rx, (y1p - cyp) / ry);
        let v = DVec2::new((-x1p - cxp) / rx, (-y1p - cyp) / ry);
        let theta1 = vec_ang(DVec2::new(1.0, 0.0), u);
        let mut dtheta = vec_ang(u, v);
        if !sweep && dtheta > 0.0 {
            dtheta -= TAU;
        } else if sweep && dtheta < 0.0 {
            dtheta += TAU;
        }

        self.arc(DVec2::new(cx, cy), [rx, ry], phi, theta1, dtheta);
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use kernel_geom::ParametricCurve;

    fn closed(curves: &[NurbsCurve]) -> usize {
        curves.iter().filter(|c| shape::is_closed(c)).count()
    }

    #[test]
    fn a_dxf_file_gives_exact_curves() {
        let dxf = "\
0\nSECTION\n2\nENTITIES\n\
0\nLWPOLYLINE\n8\n0\n70\n1\n\
10\n0.0\n20\n0.0\n10\n40.0\n20\n0.0\n42\n1.0\n10\n40.0\n20\n20.0\n10\n0.0\n20\n20.0\n\
0\nCIRCLE\n8\n0\n10\n20.0\n20\n10.0\n40\n4.0\n\
0\nARC\n10\n100\n20\n0\n40\n2\n50\n350\n51\n10\n\
0\nELLIPSE\n10\n200\n20\n0\n11\n0\n21\n6\n40\n0.5\n41\n0\n42\n6.283185307179586\n\
0\nSPLINE\n71\n2\n40\n0\n40\n0\n40\n0\n40\n1\n40\n1\n40\n1\n\
10\n300\n20\n0\n10\n301\n20\n2\n10\n302\n20\n0\n\
0\nENDSEC\n0\nEOF\n";
        let curves = curves_from_dxf(dxf).unwrap();
        assert_eq!((curves.len(), closed(&curves)), (5, 3));
        // The side with the bulge 1 is half a circle.
        let around = 40.0 + 40.0 + 20.0 + 10.0 * std::f64::consts::PI;
        assert!((curves[0].arc_length(64) - around).abs() < 1e-6);
        let round = curves[1].arc_length(32) - 8.0 * std::f64::consts::PI;
        assert!(round.abs() < 1e-8, "{round}");
        // The arc goes through 0°.
        let (a, b) = curves[2].domain();
        let p = curves[2].evaluate(0.5 * (a + b)).point;
        assert!((p - DVec3::new(102.0, 0.0, 0.0)).length() < 1e-9, "{p:?}");
        let (lo, hi) = bounds(&curves[3..4]).unwrap();
        assert!((hi - lo - DVec3::new(6.0, 12.0, 0.0)).length() < 1e-9);
        assert!((curves[4].evaluate(0.5).point - DVec3::new(301.0, 1.0, 0.0)).length() < 1e-12);
    }

    #[test]
    fn an_svg_file_gives_one_curve_for_each_shape() {
        let svg = r#"<svg viewBox="0 0 200 100">
            <rect x="10" y="10" width="80" height="80" rx="8"/>
            <circle cx="50" cy="50" r="15"/>
            <path d="M 120 20 L 180 20 C 190 50, 190 70, 180 80 L 120 80 Z m 10 10 a 20 10 0 0 1 20 10"/>
            </svg>"#;
        let curves = curves_from_svg(svg).unwrap();
        assert_eq!((curves.len(), closed(&curves)), (4, 3));
        let (lo, hi) = bounds(&curves).unwrap();
        assert!(((hi - lo).x - SVG_SIZE).abs() < 1e-9 && (hi + lo).length() < 1e-9);
        // The first corner of the path is now above the last one.
        let [a, _] = shape::ends(&curves[2]);
        assert!(a.y > 0.0);
        assert!(curves_from_svg("<svg></svg>").is_err());
    }
}
