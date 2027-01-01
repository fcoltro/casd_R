//! The shapes of SVG files.

use kernel_geom::{Axis3, NurbsCurve};
use kernel_math::{DVec2, DVec3};

use crate::curves::shape;
use crate::io::drawing::Curves;

pub(crate) fn parse_svg_entities(svg: &str) -> Curves {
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
                        shape::mapped(&c, |p| DVec3::new(p.x, p.y * stretch, 0.0) + middle)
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
