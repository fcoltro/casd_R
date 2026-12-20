//! Pure-Rust Zero-Dependency 2D `.DXF` and `.SVG` Importer for Aether Studio's Parametric 2D Sketcher.
//!
//! Parses standard ASCII DXF (`LINE`, `CIRCLE`, `ARC`, `LWPOLYLINE` with bulge, `POLYLINE`/`VERTEX`,
//! and `SPLINE`) and SVG (`<line>`, `<rect>`, `<circle>`, `<ellipse>`, `<polygon>`, `<polyline>`,
//! and `<path d="M/L/H/V/C/S/Q/T/A/Z">`) directly into native `kernel_sketch::Sketch2D` entities
//! with automatic vertex welding, optional auto-centering/scaling, and immediate closed-profile detection.

use std::f64::consts::{PI, TAU};

use kernel_math::DVec2;
use kernel_sketch::{Point2Id, Sketch2D};

/// Import options controlling centering and scaling when inserting 2D DXF/SVG geometry into a sketch.
#[derive(Debug, Clone, Copy)]
pub struct SketchImportOptions {
    /// Center the imported bounding box around `(0, 0)` on the sketch plane.
    pub center_on_origin: bool,
    /// When `Some(target_span)`, uniformly scales the imported drawing so its max bounding dimension
    /// equals `target_span` (ideal for pixel-space SVG logos). When `None`, multiplies by `scale`.
    pub auto_fit_span: Option<f64>,
    /// Explicit scale multiplier used when `auto_fit_span` is `None` (e.g., `1.0` for 1:1 mm DXF).
    pub scale: f64,
}

impl Default for SketchImportOptions {
    fn default() -> Self {
        Self {
            center_on_origin: true,
            auto_fit_span: Some(6.0),
            scale: 1.0,
        }
    }
}

/// Summary returned after importing DXF/SVG geometry into `Sketch2D`.
#[derive(Debug, Clone, Copy, Default)]
pub struct SketchImportReport {
    pub lines: usize,
    pub circles: usize,
    pub arcs: usize,
    pub splines: usize,
}

#[derive(Debug, Clone)]
enum RawEntity2D {
    Line(DVec2, DVec2),
    Circle { center: DVec2, radius: f64 },
    Arc { center: DVec2, start: DVec2, end: DVec2, ccw: bool },
    Spline { pts: Vec<DVec2>, closed: bool },
}

/// Imports an ASCII `.dxf` string directly into `sk`.
pub fn import_dxf_into_sketch(
    sk: &mut Sketch2D,
    dxf_text: &str,
    opts: SketchImportOptions,
) -> Result<SketchImportReport, String> {
    let raw = parse_dxf_entities(dxf_text);
    if raw.is_empty() {
        return Err("No supported 2D DXF entities (LINE/CIRCLE/ARC/LWPOLYLINE/SPLINE) found".into());
    }
    Ok(commit_raw_entities(sk, &raw, opts, false))
}

/// Imports a 2D `.svg` document string directly into `sk` (flipping SVG Y-down into CAD Y-up).
pub fn import_svg_into_sketch(
    sk: &mut Sketch2D,
    svg_text: &str,
    opts: SketchImportOptions,
) -> Result<SketchImportReport, String> {
    let raw = parse_svg_entities(svg_text);
    if raw.is_empty() {
        return Err("No supported 2D SVG shapes (<path>, <rect>, <circle>, <ellipse>, <polygon>, <polyline>, <line>) found".into());
    }
    Ok(commit_raw_entities(sk, &raw, opts, true))
}

fn commit_raw_entities(
    sk: &mut Sketch2D,
    raw: &[RawEntity2D],
    opts: SketchImportOptions,
    flip_y: bool,
) -> SketchImportReport {
    let map_y = |p: DVec2| if flip_y { DVec2::new(p.x, -p.y) } else { p };

    let mut min_p = DVec2::new(f64::INFINITY, f64::INFINITY);
    let mut max_p = DVec2::new(f64::NEG_INFINITY, f64::NEG_INFINITY);
    let mut touch = |p: DVec2| {
        let q = map_y(p);
        min_p.x = min_p.x.min(q.x);
        min_p.y = min_p.y.min(q.y);
        max_p.x = max_p.x.max(q.x);
        max_p.y = max_p.y.max(q.y);
    };
    for ent in raw {
        match ent {
            RawEntity2D::Line(a, b) => {
                touch(*a);
                touch(*b);
            }
            RawEntity2D::Circle { center, radius } => {
                let r = radius.abs();
                touch(*center - DVec2::new(r, r));
                touch(*center + DVec2::new(r, r));
            }
            RawEntity2D::Arc { center, start, end, .. } => {
                let r = (*start - *center).length();
                touch(*start);
                touch(*end);
                touch(*center - DVec2::new(r, r));
                touch(*center + DVec2::new(r, r));
            }
            RawEntity2D::Spline { pts, .. } => {
                for &p in pts {
                    touch(p);
                }
            }
        }
    }

    let center = if opts.center_on_origin && min_p.x.is_finite() {
        (min_p + max_p) * 0.5
    } else {
        DVec2::ZERO
    };
    let span = (max_p.x - min_p.x).max(max_p.y - min_p.y);
    let scale = if let Some(target) = opts.auto_fit_span {
        if span > 1e-6 && target > 1e-6 {
            target / span
        } else {
            1.0
        }
    } else {
        opts.scale.max(1e-6)
    };
    let xform = |p: DVec2| (map_y(p) - center) * scale;
    let weld_tol = 1e-3_f64;

    let mut report = SketchImportReport::default();
    let get_or_add = |sk: &mut Sketch2D, p: DVec2| -> Point2Id {
        for (i, pt) in sk.points.iter().enumerate() {
            if (pt.pos - p).length() < weld_tol {
                return Point2Id(i);
            }
        }
        sk.add_point(p.x, p.y)
    };

    for ent in raw {
        match ent {
            RawEntity2D::Line(a, b) => {
                let pa = xform(*a);
                let pb = xform(*b);
                if (pb - pa).length() < 1e-5 {
                    continue;
                }
                let u = get_or_add(sk, pa);
                let v = get_or_add(sk, pb);
                if u != v {
                    sk.add_line(u, v);
                    report.lines += 1;
                }
            }
            RawEntity2D::Circle { center: c, radius } => {
                let r = radius.abs() * scale;
                if r < 1e-5 {
                    continue;
                }
                let pc = get_or_add(sk, xform(*c));
                sk.add_circle(pc, r);
                report.circles += 1;
            }
            RawEntity2D::Arc { center: c, start, end, ccw } => {
                let pc = xform(*c);
                let ps = xform(*start);
                let pe = xform(*end);
                if (ps - pc).length() < 1e-5 || (pe - ps).length() < 1e-5 {
                    continue;
                }
                let uc = get_or_add(sk, pc);
                let us = get_or_add(sk, ps);
                let ue = get_or_add(sk, pe);
                // Flipping Y reverses orientation (CCW <-> CW)
                let final_ccw = if flip_y { !*ccw } else { *ccw };
                sk.add_arc(uc, us, ue, final_ccw);
                report.arcs += 1;
            }
            RawEntity2D::Spline { pts, closed } => {
                if pts.len() < 2 {
                    continue;
                }
                let mut pids = Vec::with_capacity(pts.len());
                for &p in pts {
                    let q = xform(p);
                    if pids
                        .last()
                        .is_some_and(|&prev: &Point2Id| (sk.points[prev.0].pos - q).length() < 1e-5)
                    {
                        continue;
                    }
                    pids.push(get_or_add(sk, q));
                }
                if *closed && pids.len() >= 3 && pids.first() == pids.last() {
                    pids.pop();
                }
                if pids.len() >= 3 {
                    sk.add_spline(pids, *closed);
                    report.splines += 1;
                } else if pids.len() == 2 && pids[0] != pids[1] {
                    sk.add_line(pids[0], pids[1]);
                    report.lines += 1;
                }
            }
        }
    }
    report
}

// ===================== ASCII DXF 2D Parser =====================

fn parse_dxf_entities(text: &str) -> Vec<RawEntity2D> {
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

    let mut out = Vec::new();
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
                out.push(RawEntity2D::Line(DVec2::new(x1, y1), DVec2::new(x2, y2)));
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
                    out.push(RawEntity2D::Circle {
                        center: DVec2::new(cx, cy),
                        radius: r,
                    });
                }
            }
            "ARC" => {
                let (mut cx, mut cy, mut r, mut a0, mut a1) = (0.0_f64, 0.0_f64, 0.0_f64, 0.0_f64, 90.0_f64);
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
                    let c = DVec2::new(cx, cy);
                    let r0 = a0.to_radians();
                    let r1 = a1.to_radians();
                    let ps = c + DVec2::new(r * r0.cos(), r * r0.sin());
                    let pe = c + DVec2::new(r * r1.cos(), r * r1.sin());
                    out.push(RawEntity2D::Arc {
                        center: c,
                        start: ps,
                        end: pe,
                        ccw: true,
                    });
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
            "SPLINE" => {
                let mut closed = false;
                let mut ctrl: Vec<DVec2> = Vec::new();
                let mut cur_x: Option<f64> = None;
                for &(code, val) in ent {
                    match code {
                        70 => {
                            let flags: i32 = val.parse().unwrap_or(0);
                            closed = (flags & 1) != 0;
                        }
                        10 => cur_x = val.parse().ok(),
                        20 => {
                            if let (Some(x), Ok(y)) = (cur_x.take(), val.parse::<f64>()) {
                                ctrl.push(DVec2::new(x, y));
                            }
                        }
                        _ => {}
                    }
                }
                if ctrl.len() >= 2 {
                    out.push(RawEntity2D::Spline { pts: ctrl, closed });
                }
            }
            _ => {}
        }
    }
    out
}

fn push_bulge_polyline(out: &mut Vec<RawEntity2D>, verts: &[(DVec2, f64)], closed: bool) {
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
            out.push(RawEntity2D::Line(p0, p1));
        } else {
            // Standard DXF bulge = tan(included_angle / 4), positive = CCW, negative = CW
            let d = p1 - p0;
            let chord = d.length();
            let theta = 4.0 * bulge.atan();
            let half_sin = (theta * 0.5).sin();
            if half_sin.abs() < 1e-6 {
                out.push(RawEntity2D::Line(p0, p1));
                continue;
            }
            let r = (chord * 0.5 / half_sin).abs();
            let mid = (p0 + p1) * 0.5;
            let perp = DVec2::new(-d.y, d.x) / chord;
            let h = (r * r - (chord * 0.5).powi(2)).max(0.0).sqrt();
            // Positive bulge with |bulge| <= 1 puts center on left of p0->p1; >1 puts center on right
            let sign = if bulge > 0.0 { 1.0 } else { -1.0 } * if bulge.abs() <= 1.0 { 1.0 } else { -1.0 };
            let center = mid + perp * (h * sign);
            out.push(RawEntity2D::Arc {
                center,
                start: p0,
                end: p1,
                ccw: bulge > 0.0,
            });
        }
    }
}

// ===================== Pure-Rust SVG 2D Shape & Path Parser =====================

fn parse_svg_entities(svg: &str) -> Vec<RawEntity2D> {
    let mut out = Vec::new();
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
                out.push(RawEntity2D::Line(DVec2::new(x1, y1), DVec2::new(x2, y2)));
            }
            "rect" => {
                let x = svg_attr_f64(attrs, "x").unwrap_or(0.0);
                let y = svg_attr_f64(attrs, "y").unwrap_or(0.0);
                let w = svg_attr_f64(attrs, "width").unwrap_or(0.0);
                let h = svg_attr_f64(attrs, "height").unwrap_or(0.0);
                if w > 1e-6 && h > 1e-6 {
                    let c0 = DVec2::new(x, y);
                    let c1 = DVec2::new(x + w, y);
                    let c2 = DVec2::new(x + w, y + h);
                    let c3 = DVec2::new(x, y + h);
                    out.push(RawEntity2D::Line(c0, c1));
                    out.push(RawEntity2D::Line(c1, c2));
                    out.push(RawEntity2D::Line(c2, c3));
                    out.push(RawEntity2D::Line(c3, c0));
                }
            }
            "circle" => {
                let cx = svg_attr_f64(attrs, "cx").unwrap_or(0.0);
                let cy = svg_attr_f64(attrs, "cy").unwrap_or(0.0);
                let r = svg_attr_f64(attrs, "r").unwrap_or(0.0);
                if r > 1e-6 {
                    out.push(RawEntity2D::Circle {
                        center: DVec2::new(cx, cy),
                        radius: r,
                    });
                }
            }
            "ellipse" => {
                let cx = svg_attr_f64(attrs, "cx").unwrap_or(0.0);
                let cy = svg_attr_f64(attrs, "cy").unwrap_or(0.0);
                let rx = svg_attr_f64(attrs, "rx").unwrap_or(0.0);
                let ry = svg_attr_f64(attrs, "ry").unwrap_or(0.0);
                if rx > 1e-6 && ry > 1e-6 {
                    if (rx - ry).abs() < 1e-5 {
                        out.push(RawEntity2D::Circle {
                            center: DVec2::new(cx, cy),
                            radius: rx,
                        });
                    } else {
                        let n = 24usize;
                        let pts: Vec<DVec2> = (0..n)
                            .map(|k| {
                                let a = TAU * (k as f64) / (n as f64);
                                DVec2::new(cx + rx * a.cos(), cy + ry * a.sin())
                            })
                            .collect();
                        for k in 0..n {
                            out.push(RawEntity2D::Line(pts[k], pts[(k + 1) % n]));
                        }
                    }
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
                    let n = if closed { pts.len() } else { pts.len().saturating_sub(1) };
                    for k in 0..n {
                        if pts.len() >= 2 {
                            out.push(RawEntity2D::Line(pts[k], pts[(k + 1) % pts.len()]));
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

fn parse_svg_path_d(d: &str, out: &mut Vec<RawEntity2D>) {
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
                    out.push(RawEntity2D::Line(cur, subpath_start));
                }
                cur = subpath_start;
                last_cubic_ctrl = None;
                last_quad_ctrl = None;
                cmd = b'M';
            }
            b'M' | b'm' => {
                let Some((x, ni)) = parse_svg_number_at(d, i) else { break };
                let Some((y, ni2)) = parse_svg_number_at(d, ni) else { break };
                i = ni2;
                let p = if cmd == b'm' { cur + DVec2::new(x, y) } else { DVec2::new(x, y) };
                cur = p;
                subpath_start = p;
                last_cubic_ctrl = None;
                last_quad_ctrl = None;
                // Subsequent coordinate pairs after M/m are implicit L/l!
                cmd = if cmd == b'm' { b'l' } else { b'L' };
            }
            b'L' | b'l' => {
                let Some((x, ni)) = parse_svg_number_at(d, i) else { break };
                let Some((y, ni2)) = parse_svg_number_at(d, ni) else { break };
                i = ni2;
                let p = if cmd == b'l' { cur + DVec2::new(x, y) } else { DVec2::new(x, y) };
                out.push(RawEntity2D::Line(cur, p));
                cur = p;
                last_cubic_ctrl = None;
                last_quad_ctrl = None;
            }
            b'H' | b'h' => {
                let Some((x, ni)) = parse_svg_number_at(d, i) else { break };
                i = ni;
                let p = if cmd == b'h' { DVec2::new(cur.x + x, cur.y) } else { DVec2::new(x, cur.y) };
                out.push(RawEntity2D::Line(cur, p));
                cur = p;
                last_cubic_ctrl = None;
                last_quad_ctrl = None;
            }
            b'V' | b'v' => {
                let Some((y, ni)) = parse_svg_number_at(d, i) else { break };
                i = ni;
                let p = if cmd == b'v' { DVec2::new(cur.x, cur.y + y) } else { DVec2::new(cur.x, y) };
                out.push(RawEntity2D::Line(cur, p));
                cur = p;
                last_cubic_ctrl = None;
                last_quad_ctrl = None;
            }
            b'C' | b'c' => {
                let Some((x1, i1)) = parse_svg_number_at(d, i) else { break };
                let Some((y1, i2)) = parse_svg_number_at(d, i1) else { break };
                let Some((x2, i3)) = parse_svg_number_at(d, i2) else { break };
                let Some((y2, i4)) = parse_svg_number_at(d, i3) else { break };
                let Some((x, i5)) = parse_svg_number_at(d, i4) else { break };
                let Some((y, i6)) = parse_svg_number_at(d, i5) else { break };
                i = i6;
                let base = if cmd == b'c' { cur } else { DVec2::ZERO };
                let c1 = base + DVec2::new(x1, y1);
                let c2 = base + DVec2::new(x2, y2);
                let p = base + DVec2::new(x, y);
                sample_cubic_bezier(out, cur, c1, c2, p, 12);
                cur = p;
                last_cubic_ctrl = Some(c2);
                last_quad_ctrl = None;
            }
            b'S' | b's' => {
                let Some((x2, i1)) = parse_svg_number_at(d, i) else { break };
                let Some((y2, i2)) = parse_svg_number_at(d, i1) else { break };
                let Some((x, i3)) = parse_svg_number_at(d, i2) else { break };
                let Some((y, i4)) = parse_svg_number_at(d, i3) else { break };
                i = i4;
                let base = if cmd == b's' { cur } else { DVec2::ZERO };
                let c1 = last_cubic_ctrl.map(|lc| cur * 2.0 - lc).unwrap_or(cur);
                let c2 = base + DVec2::new(x2, y2);
                let p = base + DVec2::new(x, y);
                sample_cubic_bezier(out, cur, c1, c2, p, 12);
                cur = p;
                last_cubic_ctrl = Some(c2);
                last_quad_ctrl = None;
            }
            b'Q' | b'q' => {
                let Some((x1, i1)) = parse_svg_number_at(d, i) else { break };
                let Some((y1, i2)) = parse_svg_number_at(d, i1) else { break };
                let Some((x, i3)) = parse_svg_number_at(d, i2) else { break };
                let Some((y, i4)) = parse_svg_number_at(d, i3) else { break };
                i = i4;
                let base = if cmd == b'q' { cur } else { DVec2::ZERO };
                let c1 = base + DVec2::new(x1, y1);
                let p = base + DVec2::new(x, y);
                sample_quad_bezier(out, cur, c1, p, 10);
                cur = p;
                last_quad_ctrl = Some(c1);
                last_cubic_ctrl = None;
            }
            b'T' | b't' => {
                let Some((x, i1)) = parse_svg_number_at(d, i) else { break };
                let Some((y, i2)) = parse_svg_number_at(d, i1) else { break };
                i = i2;
                let base = if cmd == b't' { cur } else { DVec2::ZERO };
                let c1 = last_quad_ctrl.map(|lq| cur * 2.0 - lq).unwrap_or(cur);
                let p = base + DVec2::new(x, y);
                sample_quad_bezier(out, cur, c1, p, 10);
                cur = p;
                last_quad_ctrl = Some(c1);
                last_cubic_ctrl = None;
            }
            b'A' | b'a' => {
                let Some((rx, i1)) = parse_svg_number_at(d, i) else { break };
                let Some((ry, i2)) = parse_svg_number_at(d, i1) else { break };
                let Some((x_rot, i3)) = parse_svg_number_at(d, i2) else { break };
                let Some((large_arc, i4)) = parse_svg_number_at(d, i3) else { break };
                let Some((sweep, i5)) = parse_svg_number_at(d, i4) else { break };
                let Some((x, i6)) = parse_svg_number_at(d, i5) else { break };
                let Some((y, i7)) = parse_svg_number_at(d, i6) else { break };
                i = i7;
                let p = if cmd == b'a' { cur + DVec2::new(x, y) } else { DVec2::new(x, y) };
                sample_svg_arc(out, cur, p, rx.abs(), ry.abs(), x_rot.to_radians(), large_arc != 0.0, sweep != 0.0);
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

fn sample_cubic_bezier(
    out: &mut Vec<RawEntity2D>,
    p0: DVec2,
    p1: DVec2,
    p2: DVec2,
    p3: DVec2,
    steps: usize,
) {
    let mut prev = p0;
    for k in 1..=steps {
        let t = (k as f64) / (steps as f64);
        let u = 1.0 - t;
        let pt = p0 * (u * u * u)
            + p1 * (3.0 * u * u * t)
            + p2 * (3.0 * u * t * t)
            + p3 * (t * t * t);
        out.push(RawEntity2D::Line(prev, pt));
        prev = pt;
    }
}

fn sample_quad_bezier(
    out: &mut Vec<RawEntity2D>,
    p0: DVec2,
    p1: DVec2,
    p2: DVec2,
    steps: usize,
) {
    let mut prev = p0;
    for k in 1..=steps {
        let t = (k as f64) / (steps as f64);
        let u = 1.0 - t;
        let pt = p0 * (u * u) + p1 * (2.0 * u * t) + p2 * (t * t);
        out.push(RawEntity2D::Line(prev, pt));
        prev = pt;
    }
}

#[allow(clippy::too_many_arguments)]
fn sample_svg_arc(
    out: &mut Vec<RawEntity2D>,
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
        out.push(RawEntity2D::Line(p1, p2));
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
        let sign = if u.x * v.y - u.y * v.x < 0.0 { -1.0 } else { 1.0 };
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

    let steps = ((dtheta.abs() / (PI / 8.0)).ceil() as usize).clamp(6, 32);
    let mut prev = p1;
    for k in 1..=steps {
        let ang = theta1 + dtheta * (k as f64) / (steps as f64);
        let (sa, ca) = ang.sin_cos();
        let ex = rx * ca;
        let ey = ry * sa;
        let pt = DVec2::new(cos_p * ex - sin_p * ey + cx, sin_p * ex + cos_p * ey + cy);
        out.push(RawEntity2D::Line(prev, pt));
        prev = pt;
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::sketch_ui::extract_sketch_profiles;

    #[test]
    fn dxf_import_lwpolyline_with_bulge_and_circle_hole_builds_closed_profile() {
        let dxf = "\
0\nSECTION\n2\nENTITIES\n\
0\nLWPOLYLINE\n8\n0\n70\n1\n\
10\n0.0\n20\n0.0\n\
10\n40.0\n20\n0.0\n\
10\n40.0\n20\n20.0\n\
10\n0.0\n20\n20.0\n\
0\nCIRCLE\n8\n0\n10\n20.0\n20\n10.0\n40\n4.0\n\
0\nENDSEC\n0\nEOF\n";

        let mut sk = Sketch2D::new();
        sk.add_fixed_point(0.0, 0.0);
        let rep = import_dxf_into_sketch(&mut sk, dxf, SketchImportOptions::default())
            .expect("import DXF");
        assert_eq!(rep.lines, 4);
        assert_eq!(rep.circles, 1);

        let profiles = extract_sketch_profiles(&sk);
        assert_eq!(profiles.len(), 1, "DXF outer rect + inner circle must produce 1 profile");
        assert_eq!(profiles[0].holes.len(), 1, "Inner DXF circle must be detected as hole");
    }

    #[test]
    fn svg_import_rect_circle_and_bezier_path_builds_closed_profiles() {
        let svg = r#"
        <svg xmlns="http://www.w3.org/2000/svg" viewBox="0 0 200 100">
            <rect x="10" y="10" width="80" height="80"/>
            <circle cx="50" cy="50" r="15"/>
            <path d="M 120 20 L 180 20 C 190 50, 190 70, 180 80 L 120 80 Z"/>
        </svg>
        "#;
        let mut sk = Sketch2D::new();
        sk.add_fixed_point(0.0, 0.0);
        let rep = import_svg_into_sketch(&mut sk, svg, SketchImportOptions::default())
            .expect("import SVG");
        assert!(rep.lines >= 10 && rep.circles == 1);

        let profiles = extract_sketch_profiles(&sk);
        assert_eq!(profiles.len(), 2, "SVG rect+hole and closed bezier path must yield 2 closed profiles");
        assert!(
            profiles.iter().any(|p| p.holes.len() == 1),
            "SVG inner circle must be detected as a hole inside the rect"
        );
    }
}
