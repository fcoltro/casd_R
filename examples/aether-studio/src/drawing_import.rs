//! Reads the curves of 2D drawings in DXF and SVG files, exactly.
//!
//! Of DXF files it reads `LINE`, `CIRCLE`, `ARC`, `ELLIPSE`, `LWPOLYLINE`, `POLYLINE` and `SPLINE`, of
//! SVG files lines, rectangles, circles, ellipses, polygons and paths. Pieces that follow one another
//! become one curve.

use std::f64::consts::TAU;

use kernel_geom::{Axis3, BezierCurve, NurbsCurve, join_exact};
use kernel_math::{DVec2, DVec3};

use crate::curve_ops;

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
    Ok(curves.iter().map(|c| curve_ops::mapped(c, place)).collect())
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
struct Curves(Vec<NurbsCurve>);

impl Curves {
    fn add(&mut self, curve: Result<NurbsCurve, String>) {
        self.0.extend(curve);
    }

    fn line(&mut self, a: DVec2, b: DVec2) {
        if (b - a).length() > 1e-9 {
            self.add(NurbsCurve::polyline(&[flat(a), flat(b)]).map_err(|e| e.to_string()));
        }
    }

    fn bezier(&mut self, points: &[DVec2]) {
        if points.iter().any(|p| (*p - points[0]).length() > 1e-9) {
            let curve = BezierCurve::new(points.iter().map(|p| flat(*p)).collect());
            self.add(curve.map(|c| c.to_nurbs()).map_err(|e| e.to_string()));
        }
    }

    fn ellipse(&mut self, center: DVec2, rx: f64, ry: f64) {
        self.arc(center, [rx, ry], 0.0, 0.0, TAU);
    }

    /// Part of an ellipse that is turned by `turn`. It is a circle that was stretched.
    fn arc(&mut self, center: DVec2, radii: [f64; 2], turn: f64, from: f64, sweep: f64) {
        if radii[0].min(radii[1]) < 1e-9 || sweep.abs() < 1e-9 {
            return;
        }
        let (sin, cos) = turn.sin_cos();
        let unit = NurbsCurve::arc(Axis3::world(DVec3::ZERO), 1.0, from, sweep.clamp(-TAU, TAU));
        self.add(unit.map_err(|e| e.to_string()).map(|c| {
            curve_ops::mapped(&c, |p| {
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
                [
                    curve_ops::ends(&row[0])[0],
                    curve_ops::ends(&row[row.len() - 1])[1],
                ]
            };
            'grow: loop {
                let [start, end] = ends(&row);
                if (start - end).length() <= gap {
                    break;
                }
                for next in &mut left[first + 1..] {
                    let Some(curve) = next else { continue };
                    let [a, b] = curve_ops::ends(curve);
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
    fn svg_arc(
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

fn parse_dxf_entities(text: &str) -> Curves {
    let lines: Vec<&str> = text.lines().collect();
    let mut pairs: Vec<(i32, &str)> = Vec::with_capacity(lines.len() / 2);
    let mut i = 0usize;
    while i + 1 < lines.len() {
        if let Ok(code) = lines[i].trim().parse::<i32>() {
            pairs.push((code, lines[i + 1].trim()));
            i += 2;
        } else {
            i += 1;
        }
    }

    // Locate ENTITIES section (if present); otherwise scan all pairs directly
    let mut start_idx = 0usize;
    let mut end_idx = pairs.len();
    for k in 0..pairs.len() {
        if pairs[k].0 == 2 && pairs[k].1.eq_ignore_ascii_case("ENTITIES") {
            start_idx = k + 1;
            for (j, &(code, val)) in pairs.iter().enumerate().skip(start_idx) {
                if code == 0 && val.eq_ignore_ascii_case("ENDSEC") {
                    end_idx = j;
                    break;
                }
            }
            break;
        }
    }

    let mut out = Curves::default();
    let mut k = start_idx;
    while k < end_idx {
        if pairs[k].0 != 0 {
            k += 1;
            continue;
        }
        let kind = pairs[k].1.to_ascii_uppercase();
        k += 1;
        let ent_start = k;
        while k < end_idx && pairs[k].0 != 0 {
            k += 1;
        }
        let ent = &pairs[ent_start..k];

        match kind.as_str() {
            "LINE" => {
                let (mut x1, mut y1, mut x2, mut y2) = (0.0, 0.0, 0.0, 0.0);
                for &(code, val) in ent {
                    match code {
                        10 => x1 = val.parse().unwrap_or(x1),
                        20 => y1 = val.parse().unwrap_or(y1),
                        11 => x2 = val.parse().unwrap_or(x2),
                        21 => y2 = val.parse().unwrap_or(y2),
                        _ => {}
                    }
                }
                out.line(DVec2::new(x1, y1), DVec2::new(x2, y2));
            }
            "CIRCLE" => {
                let (mut cx, mut cy, mut r) = (0.0, 0.0, 0.0);
                for &(code, val) in ent {
                    match code {
                        10 => cx = val.parse().unwrap_or(cx),
                        20 => cy = val.parse().unwrap_or(cy),
                        40 => r = val.parse().unwrap_or(r),
                        _ => {}
                    }
                }
                if r > 1e-6 {
                    out.ellipse(DVec2::new(cx, cy), r, r);
                }
            }
            "ARC" => {
                let (mut cx, mut cy, mut r, mut a0, mut a1) =
                    (0.0_f64, 0.0_f64, 0.0_f64, 0.0_f64, 90.0_f64);
                for &(code, val) in ent {
                    match code {
                        10 => cx = val.parse().unwrap_or(cx),
                        20 => cy = val.parse().unwrap_or(cy),
                        40 => r = val.parse().unwrap_or(r),
                        50 => a0 = val.parse().unwrap_or(a0),
                        51 => a1 = val.parse().unwrap_or(a1),
                        _ => {}
                    }
                }
                if r > 1e-6 {
                    let sweep = (a1 - a0).rem_euclid(360.0);
                    let sweep = if sweep < 1e-9 { 360.0 } else { sweep };
                    out.arc(
                        DVec2::new(cx, cy),
                        [r, r],
                        0.0,
                        a0.to_radians(),
                        sweep.to_radians(),
                    );
                }
            }
            "LWPOLYLINE" => {
                let mut closed = false;
                let mut verts: Vec<(DVec2, f64)> = Vec::new();
                let mut cur_x: Option<f64> = None;
                for &(code, val) in ent {
                    match code {
                        70 => {
                            let flags: i32 = val.parse().unwrap_or(0);
                            closed = (flags & 1) != 0;
                        }
                        10 => {
                            cur_x = val.parse().ok();
                        }
                        20 => {
                            if let (Some(x), Ok(y)) = (cur_x.take(), val.parse::<f64>()) {
                                verts.push((DVec2::new(x, y), 0.0));
                            }
                        }
                        42 => {
                            if let (Some(last), Ok(b)) = (verts.last_mut(), val.parse::<f64>()) {
                                last.1 = b;
                            }
                        }
                        _ => {}
                    }
                }
                push_bulge_polyline(&mut out, &verts, closed);
            }
            "POLYLINE" => {
                let mut closed = false;
                for &(code, val) in ent {
                    if code == 70 {
                        let flags: i32 = val.parse().unwrap_or(0);
                        closed = (flags & 1) != 0;
                    }
                }
                let mut verts: Vec<(DVec2, f64)> = Vec::new();
                while k < end_idx {
                    if pairs[k].0 == 0 && pairs[k].1.eq_ignore_ascii_case("VERTEX") {
                        k += 1;
                        let (mut vx, mut vy, mut bulge) = (0.0, 0.0, 0.0);
                        while k < end_idx && pairs[k].0 != 0 {
                            match pairs[k].0 {
                                10 => vx = pairs[k].1.parse().unwrap_or(vx),
                                20 => vy = pairs[k].1.parse().unwrap_or(vy),
                                42 => bulge = pairs[k].1.parse().unwrap_or(bulge),
                                _ => {}
                            }
                            k += 1;
                        }
                        verts.push((DVec2::new(vx, vy), bulge));
                    } else if pairs[k].0 == 0 && pairs[k].1.eq_ignore_ascii_case("SEQEND") {
                        k += 1;
                        while k < end_idx && pairs[k].0 != 0 {
                            k += 1;
                        }
                        break;
                    } else {
                        break;
                    }
                }
                push_bulge_polyline(&mut out, &verts, closed);
            }
            "ELLIPSE" => {
                let [mut c, mut major] = [DVec2::ZERO; 2];
                let (mut ratio, mut from, mut to) = (1.0, 0.0, TAU);
                for &(code, val) in ent {
                    let Ok(v) = val.parse::<f64>() else { continue };
                    match code {
                        10 => c.x = v,
                        20 => c.y = v,
                        11 => major.x = v,
                        21 => major.y = v,
                        40 => ratio = v,
                        41 => from = v,
                        42 => to = v,
                        _ => {}
                    }
                }
                let r = major.length();
                let sweep = (to - from).rem_euclid(TAU);
                let sweep = if sweep < 1e-9 { TAU } else { sweep };
                out.arc(c, [r, r * ratio], major.y.atan2(major.x), from, sweep);
            }
            "SPLINE" => {
                let (mut degree, mut knots, mut weights) = (3, Vec::new(), Vec::new());
                // The control points and the points it goes through.
                let mut points = [Vec::new(), Vec::new()];
                let mut x = 0.0;
                for &(code, val) in ent {
                    let Ok(v) = val.parse::<f64>() else { continue };
                    match code {
                        71 => degree = v as usize,
                        40 => knots.push(v),
                        41 => weights.push(v),
                        10 | 11 => x = v,
                        20 | 21 => points[code as usize - 20].push(DVec3::new(x, v, 0.0)),
                        _ => {}
                    }
                }
                let [controls, through] = points;
                if weights.len() != controls.len() {
                    weights = vec![1.0; controls.len()];
                }
                out.add(if controls.is_empty() {
                    curve_ops::through(&through, 3)
                } else {
                    NurbsCurve::new(degree, knots, &controls, &weights).map_err(|e| e.to_string())
                });
            }
            _ => {}
        }
    }
    out
}

fn push_bulge_polyline(out: &mut Curves, verts: &[(DVec2, f64)], closed: bool) {
    if verts.len() < 2 {
        return;
    }
    let seg_count = if closed { verts.len() } else { verts.len() - 1 };
    for i in 0..seg_count {
        let (p0, bulge) = verts[i];
        let (p1, _) = verts[(i + 1) % verts.len()];
        if (p1 - p0).length() < 1e-7 {
            continue;
        }
        if bulge.abs() < 1e-6 {
            out.line(p0, p1);
        } else {
            // Standard DXF bulge = tan(included_angle / 4), positive = CCW, negative = CW
            let d = p1 - p0;
            let chord = d.length();
            let theta = 4.0 * bulge.atan();
            let half_sin = (theta * 0.5).sin();
            if half_sin.abs() < 1e-6 {
                out.line(p0, p1);
                continue;
            }
            let r = (chord * 0.5 / half_sin).abs();
            let mid = (p0 + p1) * 0.5;
            let perp = DVec2::new(-d.y, d.x) / chord;
            let h = (r * r - (chord * 0.5).powi(2)).max(0.0).sqrt();
            // Positive bulge with |bulge| <= 1 puts center on left of p0->p1; >1 puts center on right
            let sign =
                if bulge > 0.0 { 1.0 } else { -1.0 } * if bulge.abs() <= 1.0 { 1.0 } else { -1.0 };
            let center = mid + perp * (h * sign);
            let from = p0 - center;
            out.arc(center, [r, r], 0.0, from.y.atan2(from.x), theta);
        }
    }
}

// ===================== Pure-Rust SVG 2D Shape & Path Parser =====================

fn parse_svg_entities(svg: &str) -> Curves {
    let mut out = Curves::default();
    let bytes = svg.as_bytes();
    let mut i = 0usize;
    while i < bytes.len() {
        if bytes[i] != b'<' {
            i += 1;
            continue;
        }
        let start = i + 1;
        let Some(rel_end) = svg[start..].find('>') else {
            break;
        };
        let tag_str = svg[start..start + rel_end].trim();
        i = start + rel_end + 1;
        if tag_str.starts_with('/') || tag_str.starts_with('!') || tag_str.starts_with('?') {
            continue;
        }
        let tag_clean = tag_str.trim_end_matches('/').trim();
        let name_end = tag_clean
            .find(|c: char| c.is_ascii_whitespace())
            .unwrap_or(tag_clean.len());
        let tag_name = &tag_clean[..name_end];
        let attrs = &tag_clean[name_end..];

        match tag_name.to_ascii_lowercase().as_str() {
            "line" => {
                let x1 = svg_attr_f64(attrs, "x1").unwrap_or(0.0);
                let y1 = svg_attr_f64(attrs, "y1").unwrap_or(0.0);
                let x2 = svg_attr_f64(attrs, "x2").unwrap_or(0.0);
                let y2 = svg_attr_f64(attrs, "y2").unwrap_or(0.0);
                out.line(DVec2::new(x1, y1), DVec2::new(x2, y2));
            }
            "rect" => {
                let x = svg_attr_f64(attrs, "x").unwrap_or(0.0);
                let y = svg_attr_f64(attrs, "y").unwrap_or(0.0);
                let w = svg_attr_f64(attrs, "width").unwrap_or(0.0);
                let h = svg_attr_f64(attrs, "height").unwrap_or(0.0);
                if w > 1e-6 && h > 1e-6 {
                    let [rx, ry] = ["rx", "ry"].map(|k| svg_attr_f64(attrs, k));
                    let rx = rx.or(ry).unwrap_or(0.0).clamp(0.0, 0.5 * w);
                    let ry = ry.unwrap_or(rx).clamp(0.0, 0.5 * h);
                    // With corners that are ellipses it is a stretched rectangle with round ones.
                    let stretch = if rx > 0.0 && ry > 0.0 { ry / rx } else { 1.0 };
                    let corner = if ry > 0.0 { rx } else { 0.0 };
                    let middle = DVec3::new(x + 0.5 * w, y + 0.5 * h, 0.0);
                    let round =
                        NurbsCurve::rectangle(Axis3::world(DVec3::ZERO), w, h / stretch, corner);
                    out.add(round.map_err(|e| e.to_string()).map(|c| {
                        curve_ops::mapped(&c, |p| DVec3::new(p.x, p.y * stretch, 0.0) + middle)
                    }));
                }
            }
            "circle" => {
                let cx = svg_attr_f64(attrs, "cx").unwrap_or(0.0);
                let cy = svg_attr_f64(attrs, "cy").unwrap_or(0.0);
                let r = svg_attr_f64(attrs, "r").unwrap_or(0.0);
                if r > 1e-6 {
                    out.ellipse(DVec2::new(cx, cy), r, r);
                }
            }
            "ellipse" => {
                let cx = svg_attr_f64(attrs, "cx").unwrap_or(0.0);
                let cy = svg_attr_f64(attrs, "cy").unwrap_or(0.0);
                let rx = svg_attr_f64(attrs, "rx").unwrap_or(0.0);
                let ry = svg_attr_f64(attrs, "ry").unwrap_or(0.0);
                if rx > 1e-6 && ry > 1e-6 {
                    out.ellipse(DVec2::new(cx, cy), rx, ry);
                }
            }
            "polygon" | "polyline" => {
                if let Some(pts_str) = svg_attr_str(attrs, "points") {
                    let nums = extract_svg_numbers(&pts_str);
                    let pts: Vec<DVec2> = nums
                        .as_chunks::<2>()
                        .0
                        .iter()
                        .map(|&[x, y]| DVec2::new(x, y))
                        .collect();
                    let closed = tag_name.eq_ignore_ascii_case("polygon");
                    let n = if closed {
                        pts.len()
                    } else {
                        pts.len().saturating_sub(1)
                    };
                    for k in 0..n {
                        if pts.len() >= 2 {
                            out.line(pts[k], pts[(k + 1) % pts.len()]);
                        }
                    }
                }
            }
            "path" => {
                if let Some(d) = svg_attr_str(attrs, "d") {
                    parse_svg_path_d(&d, &mut out);
                }
            }
            _ => {}
        }
    }
    out
}

fn svg_attr_str(attrs: &str, name: &str) -> Option<String> {
    let bytes = attrs.as_bytes();
    let mut i = 0usize;
    while i < bytes.len() {
        while i < bytes.len() && bytes[i].is_ascii_whitespace() {
            i += 1;
        }
        let ks = i;
        while i < bytes.len() && !bytes[i].is_ascii_whitespace() && bytes[i] != b'=' {
            i += 1;
        }
        let key = &attrs[ks..i];
        while i < bytes.len() && bytes[i].is_ascii_whitespace() {
            i += 1;
        }
        if i >= bytes.len() || bytes[i] != b'=' {
            continue;
        }
        i += 1;
        while i < bytes.len() && bytes[i].is_ascii_whitespace() {
            i += 1;
        }
        if i >= bytes.len() {
            break;
        }
        let quote = bytes[i];
        let val = if quote == b'"' || quote == b'\'' {
            i += 1;
            let vs = i;
            while i < bytes.len() && bytes[i] != quote {
                i += 1;
            }
            let v = &attrs[vs..i];
            if i < bytes.len() {
                i += 1;
            }
            v
        } else {
            let vs = i;
            while i < bytes.len() && !bytes[i].is_ascii_whitespace() {
                i += 1;
            }
            &attrs[vs..i]
        };
        if key.eq_ignore_ascii_case(name) {
            return Some(val.to_string());
        }
    }
    None
}

fn svg_attr_f64(attrs: &str, name: &str) -> Option<f64> {
    let s = svg_attr_str(attrs, name)?;
    let trimmed = s
        .trim()
        .trim_end_matches("px")
        .trim_end_matches("mm")
        .trim_end_matches("cm")
        .trim_end_matches("pt");
    trimmed.parse::<f64>().ok()
}

fn extract_svg_numbers(s: &str) -> Vec<f64> {
    let mut out = Vec::new();
    let bytes = s.as_bytes();
    let mut i = 0usize;
    while i < bytes.len() {
        if let Some((v, next_i)) = parse_svg_number_at(s, i) {
            out.push(v);
            i = next_i;
        } else {
            i += 1;
        }
    }
    out
}

fn parse_svg_number_at(s: &str, mut i: usize) -> Option<(f64, usize)> {
    let bytes = s.as_bytes();
    while i < bytes.len() && (bytes[i].is_ascii_whitespace() || bytes[i] == b',') {
        i += 1;
    }
    if i >= bytes.len() {
        return None;
    }
    let start = i;
    if bytes[i] == b'+' || bytes[i] == b'-' {
        i += 1;
    }
    let mut has_digit = false;
    while i < bytes.len() && bytes[i].is_ascii_digit() {
        has_digit = true;
        i += 1;
    }
    if i < bytes.len() && bytes[i] == b'.' {
        i += 1;
        while i < bytes.len() && bytes[i].is_ascii_digit() {
            has_digit = true;
            i += 1;
        }
    }
    if !has_digit {
        return None;
    }
    if i < bytes.len() && (bytes[i] == b'e' || bytes[i] == b'E') {
        let exp_start = i;
        i += 1;
        if i < bytes.len() && (bytes[i] == b'+' || bytes[i] == b'-') {
            i += 1;
        }
        let mut exp_digits = false;
        while i < bytes.len() && bytes[i].is_ascii_digit() {
            exp_digits = true;
            i += 1;
        }
        if !exp_digits {
            i = exp_start;
        }
    }
    let val = s[start..i].parse::<f64>().ok()?;
    Some((val, i))
}

fn parse_svg_path_d(d: &str, out: &mut Curves) {
    let bytes = d.as_bytes();
    let mut i = 0usize;
    let mut cmd = b'M';
    let mut cur = DVec2::ZERO;
    let mut subpath_start = DVec2::ZERO;
    let mut last_cubic_ctrl: Option<DVec2> = None;
    let mut last_quad_ctrl: Option<DVec2> = None;

    let skip_sep = |idx: &mut usize| {
        while *idx < bytes.len() && (bytes[*idx].is_ascii_whitespace() || bytes[*idx] == b',') {
            *idx += 1;
        }
    };

    while i < bytes.len() {
        skip_sep(&mut i);
        if i >= bytes.len() {
            break;
        }
        if bytes[i].is_ascii_alphabetic() {
            cmd = bytes[i];
            i += 1;
        }
        match cmd {
            b'Z' | b'z' => {
                if (subpath_start - cur).length() > 1e-6 {
                    out.line(cur, subpath_start);
                }
                cur = subpath_start;
                last_cubic_ctrl = None;
                last_quad_ctrl = None;
                cmd = b'M';
            }
            b'M' | b'm' => {
                let Some((x, ni)) = parse_svg_number_at(d, i) else {
                    break;
                };
                let Some((y, ni2)) = parse_svg_number_at(d, ni) else {
                    break;
                };
                i = ni2;
                let p = if cmd == b'm' {
                    cur + DVec2::new(x, y)
                } else {
                    DVec2::new(x, y)
                };
                cur = p;
                subpath_start = p;
                last_cubic_ctrl = None;
                last_quad_ctrl = None;
                // Subsequent coordinate pairs after M/m are implicit L/l!
                cmd = if cmd == b'm' { b'l' } else { b'L' };
            }
            b'L' | b'l' => {
                let Some((x, ni)) = parse_svg_number_at(d, i) else {
                    break;
                };
                let Some((y, ni2)) = parse_svg_number_at(d, ni) else {
                    break;
                };
                i = ni2;
                let p = if cmd == b'l' {
                    cur + DVec2::new(x, y)
                } else {
                    DVec2::new(x, y)
                };
                out.line(cur, p);
                cur = p;
                last_cubic_ctrl = None;
                last_quad_ctrl = None;
            }
            b'H' | b'h' => {
                let Some((x, ni)) = parse_svg_number_at(d, i) else {
                    break;
                };
                i = ni;
                let p = if cmd == b'h' {
                    DVec2::new(cur.x + x, cur.y)
                } else {
                    DVec2::new(x, cur.y)
                };
                out.line(cur, p);
                cur = p;
                last_cubic_ctrl = None;
                last_quad_ctrl = None;
            }
            b'V' | b'v' => {
                let Some((y, ni)) = parse_svg_number_at(d, i) else {
                    break;
                };
                i = ni;
                let p = if cmd == b'v' {
                    DVec2::new(cur.x, cur.y + y)
                } else {
                    DVec2::new(cur.x, y)
                };
                out.line(cur, p);
                cur = p;
                last_cubic_ctrl = None;
                last_quad_ctrl = None;
            }
            b'C' | b'c' => {
                let Some((x1, i1)) = parse_svg_number_at(d, i) else {
                    break;
                };
                let Some((y1, i2)) = parse_svg_number_at(d, i1) else {
                    break;
                };
                let Some((x2, i3)) = parse_svg_number_at(d, i2) else {
                    break;
                };
                let Some((y2, i4)) = parse_svg_number_at(d, i3) else {
                    break;
                };
                let Some((x, i5)) = parse_svg_number_at(d, i4) else {
                    break;
                };
                let Some((y, i6)) = parse_svg_number_at(d, i5) else {
                    break;
                };
                i = i6;
                let base = if cmd == b'c' { cur } else { DVec2::ZERO };
                let c1 = base + DVec2::new(x1, y1);
                let c2 = base + DVec2::new(x2, y2);
                let p = base + DVec2::new(x, y);
                out.bezier(&[cur, c1, c2, p]);
                cur = p;
                last_cubic_ctrl = Some(c2);
                last_quad_ctrl = None;
            }
            b'S' | b's' => {
                let Some((x2, i1)) = parse_svg_number_at(d, i) else {
                    break;
                };
                let Some((y2, i2)) = parse_svg_number_at(d, i1) else {
                    break;
                };
                let Some((x, i3)) = parse_svg_number_at(d, i2) else {
                    break;
                };
                let Some((y, i4)) = parse_svg_number_at(d, i3) else {
                    break;
                };
                i = i4;
                let base = if cmd == b's' { cur } else { DVec2::ZERO };
                let c1 = last_cubic_ctrl.map(|lc| cur * 2.0 - lc).unwrap_or(cur);
                let c2 = base + DVec2::new(x2, y2);
                let p = base + DVec2::new(x, y);
                out.bezier(&[cur, c1, c2, p]);
                cur = p;
                last_cubic_ctrl = Some(c2);
                last_quad_ctrl = None;
            }
            b'Q' | b'q' => {
                let Some((x1, i1)) = parse_svg_number_at(d, i) else {
                    break;
                };
                let Some((y1, i2)) = parse_svg_number_at(d, i1) else {
                    break;
                };
                let Some((x, i3)) = parse_svg_number_at(d, i2) else {
                    break;
                };
                let Some((y, i4)) = parse_svg_number_at(d, i3) else {
                    break;
                };
                i = i4;
                let base = if cmd == b'q' { cur } else { DVec2::ZERO };
                let c1 = base + DVec2::new(x1, y1);
                let p = base + DVec2::new(x, y);
                out.bezier(&[cur, c1, p]);
                cur = p;
                last_quad_ctrl = Some(c1);
                last_cubic_ctrl = None;
            }
            b'T' | b't' => {
                let Some((x, i1)) = parse_svg_number_at(d, i) else {
                    break;
                };
                let Some((y, i2)) = parse_svg_number_at(d, i1) else {
                    break;
                };
                i = i2;
                let base = if cmd == b't' { cur } else { DVec2::ZERO };
                let c1 = last_quad_ctrl.map(|lq| cur * 2.0 - lq).unwrap_or(cur);
                let p = base + DVec2::new(x, y);
                out.bezier(&[cur, c1, p]);
                cur = p;
                last_quad_ctrl = Some(c1);
                last_cubic_ctrl = None;
            }
            b'A' | b'a' => {
                let Some((rx, i1)) = parse_svg_number_at(d, i) else {
                    break;
                };
                let Some((ry, i2)) = parse_svg_number_at(d, i1) else {
                    break;
                };
                let Some((x_rot, i3)) = parse_svg_number_at(d, i2) else {
                    break;
                };
                let Some((large_arc, i4)) = parse_svg_number_at(d, i3) else {
                    break;
                };
                let Some((sweep, i5)) = parse_svg_number_at(d, i4) else {
                    break;
                };
                let Some((x, i6)) = parse_svg_number_at(d, i5) else {
                    break;
                };
                let Some((y, i7)) = parse_svg_number_at(d, i6) else {
                    break;
                };
                i = i7;
                let p = if cmd == b'a' {
                    cur + DVec2::new(x, y)
                } else {
                    DVec2::new(x, y)
                };
                out.svg_arc(
                    cur,
                    p,
                    rx.abs(),
                    ry.abs(),
                    x_rot.to_radians(),
                    large_arc != 0.0,
                    sweep != 0.0,
                );
                cur = p;
                last_cubic_ctrl = None;
                last_quad_ctrl = None;
            }
            _ => {
                i += 1;
            }
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use kernel_geom::ParametricCurve;

    fn closed(curves: &[NurbsCurve]) -> usize {
        curves.iter().filter(|c| curve_ops::is_closed(c)).count()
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
        let [a, _] = curve_ops::ends(&curves[2]);
        assert!(a.y > 0.0);
        assert!(curves_from_svg("<svg></svg>").is_err());
    }
}
