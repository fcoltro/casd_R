use std::fmt;

use kernel_geom::{NurbsCurve, NurbsSurface, ParametricCurve, ParametricSurface};
use kernel_math::DVec3;

/// Error returned while parsing an IGES 5.3 fixed-80-column ASCII exchange file.
#[derive(Debug, Clone, PartialEq, Eq)]
pub enum IgesError {
    InvalidFormat(String),
    InvalidGeometry(String),
}

impl fmt::Display for IgesError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::InvalidFormat(m) => write!(f, "IGES format error: {m}"),
            Self::InvalidGeometry(m) => write!(f, "IGES geometry error: {m}"),
        }
    }
}

impl std::error::Error for IgesError {}

/// Reconstructed NURBS curves (Type 126) and NURBS surfaces (Type 128) imported from IGES 5.3.
#[derive(Debug, Clone, Default)]
pub struct IgesImportResult {
    pub curves: Vec<NurbsCurve>,
    pub surfaces: Vec<NurbsSurface>,
}

fn format_iges_card(payload: &str, section: char, seq: usize) -> String {
    let mut s = String::with_capacity(81);
    let trimmed = if payload.len() > 72 {
        &payload[..72]
    } else {
        payload
    };
    s.push_str(trimmed);
    for _ in trimmed.len()..72 {
        s.push(' ');
    }
    s.push(section);
    s.push_str(&format!("{seq:>7}\n"));
    s
}

fn format_param_card(payload: &str, de_ptr: usize, seq: usize) -> String {
    // IGES 5.3 Parameter Data cards: cols 1..=64 data, col 65 space, cols 66..=72 DE pointer, col 73 'P', cols 74..=80 seq
    let mut s = String::with_capacity(81);
    let trimmed = if payload.len() > 64 {
        &payload[..64]
    } else {
        payload
    };
    s.push_str(trimmed);
    for _ in trimmed.len()..64 {
        s.push(' ');
    }
    s.push(' ');
    s.push_str(&format!("{de_ptr:>7}P{seq:>7}\n"));
    s
}

fn pack_tokens_to_param_cards(tokens: &[String], de_ptr: usize, p_seq: &mut usize) -> (String, usize) {
    let mut out = String::new();
    let mut cur = String::new();
    let mut line_count = 0usize;

    for (i, tok) in tokens.iter().enumerate() {
        let delim = if i + 1 == tokens.len() { ';' } else { ',' };
        let piece_len = tok.len() + 1;
        if !cur.is_empty() && cur.len() + piece_len > 64 {
            *p_seq += 1;
            out.push_str(&format_param_card(&cur, de_ptr, *p_seq));
            line_count += 1;
            cur.clear();
        }
        cur.push_str(tok);
        cur.push(delim);
    }
    if !cur.is_empty() {
        *p_seq += 1;
        out.push_str(&format_param_card(&cur, de_ptr, *p_seq));
        line_count += 1;
    }
    (out, line_count)
}

fn emit_de_pair(entity_type: usize, p_start: usize, p_lines: usize, label: &str, d_seq: &mut usize) -> String {
    let mut out = String::new();
    *d_seq += 1;
    let l1 = format!(
        "{entity_type:>8}{p_start:>8}{:>8}{:>8}{:>8}{:>8}{:>8}{:>8}00000000",
        0, 0, 0, 0, 0, 0
    );
    out.push_str(&format_iges_card(&l1, 'D', *d_seq));

    *d_seq += 1;
    let short_lbl: String = label.chars().take(8).collect();
    let l2 = format!(
        "{entity_type:>8}{:>8}{:>8}{p_lines:>8}{:>8}{:>8}{:>8}{short_lbl:>8}{:>8}",
        0, 0, 0, "", "", 0
    );
    out.push_str(&format_iges_card(&l2, 'D', *d_seq));
    out
}

/// Exports rational [`NurbsSurface`]s (Entity Type 128) and optional [`NurbsCurve`]s (Entity Type 126)
/// to a standards-compliant **IGES 5.3** fixed-80-column ASCII file.
pub fn export_nurbs_iges(
    model_name: &str,
    surfaces: &[&NurbsSurface],
    curves: &[&NurbsCurve],
) -> String {
    let mut start_sec = String::new();
    let s_lines = 1usize;
    start_sec.push_str(&format_iges_card(
        &format!("Aether Kernel Pure-Rust IGES 5.3 Export - {model_name}"),
        'S',
        1,
    ));

    let hollerith = |s: &str| format!("{}H{}", s.len(), s);
    let global_body = format!(
        "1H,,1H;,{},{},{},{},32,38,6,308,15,{},1.0,2,2HMM,1,0.0,15H20261206.120000,1.0E-8,1.0E6,6HAether,6HAether,11,0;",
        hollerith(model_name),
        hollerith(&format!("{model_name}.igs")),
        hollerith("AetherKernel"),
        hollerith("AetherKernel-IGES-5.3"),
        hollerith(model_name),
    );
    let mut global_sec = String::new();
    let mut g_lines = 0usize;
    let mut pos = 0usize;
    while pos < global_body.len() {
        let end = (pos + 72).min(global_body.len());
        g_lines += 1;
        global_sec.push_str(&format_iges_card(&global_body[pos..end], 'G', g_lines));
        pos = end;
    }

    let mut d_sec = String::new();
    let mut p_sec = String::new();
    let mut d_seq = 0usize;
    let mut p_seq = 0usize;

    // 1. Entity Type 128: Rational B-Spline Surface
    for (idx, surf) in surfaces.iter().enumerate() {
        let k1 = surf.nu() - 1;
        let k2 = surf.nv() - 1;
        let m1 = surf.deg_u();
        let m2 = surf.deg_v();
        let (u0, u1) = surf.domain_u();
        let (v0, v1) = surf.domain_v();

        let mut toks = Vec::with_capacity(16 + surf.knots_u().len() + surf.knots_v().len() + 4 * surf.nu() * surf.nv());
        toks.push("128".into());
        toks.push(k1.to_string());
        toks.push(k2.to_string());
        toks.push(m1.to_string());
        toks.push(m2.to_string());
        // PROP1..PROP5 (open u, open v, rational, non-periodic u, non-periodic v)
        toks.extend(["0", "0", "0", "0", "0"].into_iter().map(String::from));

        for &ku in surf.knots_u() {
            toks.push(format!("{ku:.12E}"));
        }
        for &kv in surf.knots_v() {
            toks.push(format!("{kv:.12E}"));
        }
        // IGES 128 order: j = 0..nv outer, i = 0..nu inner
        for j in 0..surf.nv() {
            for i in 0..surf.nu() {
                let h = surf.cp_hom(i, j);
                toks.push(format!("{:.12E}", h.w));
            }
        }
        for j in 0..surf.nv() {
            for i in 0..surf.nu() {
                let h = surf.cp_hom(i, j);
                let p = h.truncate() / h.w;
                toks.push(format!("{:.12E}", p.x));
                toks.push(format!("{:.12E}", p.y));
                toks.push(format!("{:.12E}", p.z));
            }
        }
        toks.push(format!("{u0:.12E}"));
        toks.push(format!("{u1:.12E}"));
        toks.push(format!("{v0:.12E}"));
        toks.push(format!("{v1:.12E}"));

        let de_ptr = d_seq + 1;
        let p_start = p_seq + 1;
        let (pcards, p_lines) = pack_tokens_to_param_cards(&toks, de_ptr, &mut p_seq);
        p_sec.push_str(&pcards);
        d_sec.push_str(&emit_de_pair(128, p_start, p_lines, &format!("SURF{idx}"), &mut d_seq));
    }

    // 2. Entity Type 126: Rational B-Spline Curve
    for (idx, curve) in curves.iter().enumerate() {
        let ctrl = curve.control_points_hom();
        let k = ctrl.len() - 1;
        let m = curve.degree();
        let (v0, v1) = curve.domain();

        let mut toks = Vec::with_capacity(16 + curve.knots().len() + 4 * ctrl.len());
        toks.push("126".into());
        toks.push(k.to_string());
        toks.push(m.to_string());
        toks.extend(["0", "0", "0", "0"].into_iter().map(String::from)); // PROP1..PROP4
        for &kn in curve.knots() {
            toks.push(format!("{kn:.12E}"));
        }
        for &h in ctrl {
            toks.push(format!("{:.12E}", h.w));
        }
        for &h in ctrl {
            let p = h.truncate() / h.w;
            toks.push(format!("{:.12E}", p.x));
            toks.push(format!("{:.12E}", p.y));
            toks.push(format!("{:.12E}", p.z));
        }
        toks.push(format!("{v0:.12E}"));
        toks.push(format!("{v1:.12E}"));
        // Normal vector (0, 0, 1)
        toks.extend(["0.0", "0.0", "1.0"].into_iter().map(String::from));

        let de_ptr = d_seq + 1;
        let p_start = p_seq + 1;
        let (pcards, p_lines) = pack_tokens_to_param_cards(&toks, de_ptr, &mut p_seq);
        p_sec.push_str(&pcards);
        d_sec.push_str(&emit_de_pair(126, p_start, p_lines, &format!("CURV{idx}"), &mut d_seq));
    }

    let term_payload = format!("S{s_lines:>7}G{g_lines:>7}D{d_seq:>7}P{p_seq:>7}");
    let term_sec = format_iges_card(&term_payload, 'T', 1);

    let mut out = String::with_capacity(start_sec.len() + global_sec.len() + d_sec.len() + p_sec.len() + 81);
    out.push_str(&start_sec);
    out.push_str(&global_sec);
    out.push_str(&d_sec);
    out.push_str(&p_sec);
    out.push_str(&term_sec);
    out
}

/// Parses an IGES 5.3 fixed-80-column ASCII document and reconstructs all rational NURBS curves
/// (Entity Type 126) and rational NURBS surfaces (Entity Type 128).
pub fn import_iges_file(iges_text: &str) -> Result<IgesImportResult, IgesError> {
    // Group Parameter Data card text by DE pointer (cols 66..=72)
    let mut param_order: Vec<usize> = Vec::new();
    let mut param_map: std::collections::HashMap<usize, String> = std::collections::HashMap::new();

    for line in iges_text.lines() {
        if line.len() < 73 {
            continue;
        }
        let sec = line.as_bytes()[72] as char;
        if sec != 'P' {
            continue;
        }
        let data_slice = &line[..64.min(line.len())];
        let de_str = line[65..72].trim();
        let Ok(de_ptr) = de_str.parse::<usize>() else {
            continue;
        };
        if !param_map.contains_key(&de_ptr) {
            param_order.push(de_ptr);
        }
        param_map.entry(de_ptr).or_default().push_str(data_slice.trim());
    }

    let mut res = IgesImportResult::default();
    for de_ptr in param_order {
        let raw = &param_map[&de_ptr];
        let body = raw.split(';').next().unwrap_or(raw);
        let toks: Vec<&str> = body.split(',').map(|t| t.trim()).filter(|t| !t.is_empty()).collect();
        let Some(&etype_str) = toks.first() else {
            continue;
        };
        let Ok(etype) = etype_str.parse::<usize>() else {
            continue;
        };

        let parse_f = |idx: usize| -> Result<f64, IgesError> {
            toks.get(idx)
                .ok_or_else(|| IgesError::InvalidFormat(format!("missing token {idx}")))?
                .replace('D', "E")
                .parse::<f64>()
                .map_err(|_| IgesError::InvalidFormat(format!("bad float at token {idx}")))
        };
        let parse_u = |idx: usize| -> Result<usize, IgesError> {
            toks.get(idx)
                .ok_or_else(|| IgesError::InvalidFormat(format!("missing int token {idx}")))?
                .parse::<usize>()
                .map_err(|_| IgesError::InvalidFormat(format!("bad int at token {idx}")))
        };

        if etype == 128 {
            // Rational B-Spline Surface
            let k1 = parse_u(1)?;
            let k2 = parse_u(2)?;
            let m1 = parse_u(3)?;
            let m2 = parse_u(4)?;
            let nu = k1 + 1;
            let nv = k2 + 1;
            let n_ku = nu + m1 + 1;
            let n_kv = nv + m2 + 1;
            let mut cur = 10usize;

            let mut knots_u = Vec::with_capacity(n_ku);
            for _ in 0..n_ku {
                knots_u.push(parse_f(cur)?);
                cur += 1;
            }
            let mut knots_v = Vec::with_capacity(n_kv);
            for _ in 0..n_kv {
                knots_v.push(parse_f(cur)?);
                cur += 1;
            }
            let mut weights_ig = Vec::with_capacity(nu * nv);
            for _ in 0..(nu * nv) {
                weights_ig.push(parse_f(cur)?);
                cur += 1;
            }
            let mut pts_ig = Vec::with_capacity(nu * nv);
            for _ in 0..(nu * nv) {
                let x = parse_f(cur)?;
                let y = parse_f(cur + 1)?;
                let z = parse_f(cur + 2)?;
                cur += 3;
                pts_ig.push(DVec3::new(x, y, z));
            }

            // Reorder from IGES (j outer, i inner) to NurbsSurface (i outer, j inner)
            let mut points = vec![DVec3::ZERO; nu * nv];
            let mut weights = vec![1.0; nu * nv];
            for j in 0..nv {
                for i in 0..nu {
                    let ig_idx = j * nu + i;
                    let ns_idx = i * nv + j;
                    points[ns_idx] = pts_ig[ig_idx];
                    weights[ns_idx] = weights_ig[ig_idx];
                }
            }
            let surf = NurbsSurface::new(m1, m2, knots_u, knots_v, nu, nv, &points, &weights)
                .map_err(|e| IgesError::InvalidGeometry(e.to_string()))?;
            res.surfaces.push(surf);
        } else if etype == 126 {
            // Rational B-Spline Curve
            let k = parse_u(1)?;
            let m = parse_u(2)?;
            let n = k + 1;
            let n_k = n + m + 1;
            let mut cur = 7usize;
            let mut knots = Vec::with_capacity(n_k);
            for _ in 0..n_k {
                knots.push(parse_f(cur)?);
                cur += 1;
            }
            let mut weights = Vec::with_capacity(n);
            for _ in 0..n {
                weights.push(parse_f(cur)?);
                cur += 1;
            }
            let mut points = Vec::with_capacity(n);
            for _ in 0..n {
                let x = parse_f(cur)?;
                let y = parse_f(cur + 1)?;
                let z = parse_f(cur + 2)?;
                cur += 3;
                points.push(DVec3::new(x, y, z));
            }
            let curve = NurbsCurve::new(m, knots, &points, &weights)
                .map_err(|e| IgesError::InvalidGeometry(e.to_string()))?;
            res.curves.push(curve);
        }
    }

    Ok(res)
}

#[cfg(test)]
mod tests {
    use kernel_geom::BezierSurface;

    use super::*;

    #[test]
    fn iges_53_round_trip_preserves_rational_nurbs_surfaces_and_curves_strict_80_col() {
        let mut grid = Vec::new();
        for i in 0..=3 {
            for j in 0..=2 {
                grid.push(DVec3::new(i as f64, j as f64, 0.25 * ((i * j) as f64)));
            }
        }
        let mut surf = BezierSurface::new(3, 2, grid).unwrap().to_nurbs();
        // Give an interior control point a non-unit rational weight to test full rational Type 128!
        let mut h = surf.cp_hom(1, 1);
        h = kernel_math::DVec4::new(h.x * 1.4, h.y * 1.4, h.z * 1.4, 1.4);
        let nv = surf.nv();
        surf.control_points_hom_mut()[nv + 1] = h;

        let w = std::f64::consts::FRAC_1_SQRT_2;
        let arc = NurbsCurve::new(
            2,
            vec![0.0, 0.0, 0.0, 1.0, 1.0, 1.0],
            &[
                DVec3::new(2.0, 0.0, 0.0),
                DVec3::new(2.0, 2.0, 0.0),
                DVec3::new(0.0, 2.0, 0.0),
            ],
            &[1.0, w, 1.0],
        )
        .unwrap();

        let iges = export_nurbs_iges("class_a_part", &[&surf], &[&arc]);
        // Every card line MUST be strictly 80 ASCII characters!
        for line in iges.lines() {
            assert_eq!(line.len(), 80, "IGES card violates 80-col spec: '{line}'");
        }

        let imp = import_iges_file(&iges).expect("IGES 5.3 import succeeds");
        assert_eq!(imp.surfaces.len(), 1);
        assert_eq!(imp.curves.len(), 1);
        assert!(
            (imp.surfaces[0].evaluate(0.4, 0.6).point - surf.evaluate(0.4, 0.6).point).length()
                < 1e-11
        );
        assert!(
            (imp.curves[0].evaluate(0.5).point - arc.evaluate(0.5).point).length() < 1e-11
        );
    }
}
