//! The entities of DXF files.

use std::f64::consts::TAU;

use kernel_geom::NurbsCurve;
use kernel_math::{DVec2, DVec3};

use crate::curves::shape;
use crate::io::drawing::Curves;

pub(crate) fn parse_dxf_entities(text: &str) -> Curves {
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
                    shape::through(&through, 3)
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
