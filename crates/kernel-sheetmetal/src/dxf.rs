use std::fmt::Write as _;

use kernel_math::DVec2;

use crate::bend::{BendDirection, bend_deduction, outside_setback};

/// One row of a Press-Brake Setup **Bend Table** (`Bend #`, direction, angle, inner radius,
/// K-factor, Bend Allowance `BA`, Bend Deduction `BD`, Outside Setback `OSSB`, and bend length).
#[derive(Debug, Clone)]
pub struct BendTableRow {
    pub bend_no: usize,
    pub label: String,
    pub direction: BendDirection,
    pub angle_deg: f64,
    pub inner_radius: f64,
    pub k_factor: f64,
    pub bend_allowance: f64,
    pub bend_deduction: f64,
    pub outside_setback: f64,
    pub bend_line_length: f64,
}

/// Annotated bend crease line on a 2D flat pattern.
#[derive(Debug, Clone)]
pub struct BendLine2D {
    pub start: DVec2,
    pub end: DVec2,
    pub angle_rad: f64,
    pub inner_radius: f64,
    pub bend_allowance: f64,
    pub direction: BendDirection,
    pub label: String,
}

/// Rectangular bend-relief slot automatically notched at the ends of partial-width flanges.
#[derive(Debug, Clone, Copy)]
pub struct BendRelief2D {
    pub min: DVec2,
    pub max: DVec2,
}

/// Complete 2D unfolded flat pattern ready for laser cutting, turret punching, and press-brake forming.
#[derive(Debug, Clone)]
pub struct FlatPattern2D {
    /// Ordered 2D polygon rings of all unfolded flange panels + bend zones (CCW).
    pub panel_polygons: Vec<Vec<DVec2>>,
    /// Merged outer blank bounding box `(min, max)`.
    pub bounds_min: DVec2,
    pub bounds_max: DVec2,
    /// Exact total unfolded neutral-axis sheet area (subtracting cutouts & reliefs).
    pub total_area: f64,
    /// Inner cutout loops (holes, slots) transformed into 2D flat-pattern coordinates.
    pub cutouts: Vec<Vec<DVec2>>,
    /// Bend relief notches generated for partial-width flanges.
    pub reliefs: Vec<BendRelief2D>,
    /// Press-brake bend lines with angle, radius, and UP/DOWN direction.
    pub bend_lines: Vec<BendLine2D>,
}

impl FlatPattern2D {
    pub fn blank_width(&self) -> f64 {
        (self.bounds_max.x - self.bounds_min.x).max(0.0)
    }

    pub fn blank_height(&self) -> f64 {
        (self.bounds_max.y - self.bounds_min.y).max(0.0)
    }

    /// Computes a clean CCW outer blank polygon (shifted to origin `(0, 0)`) enclosing all unfolded
    /// panels via Andrew's monotone-chain convex hull, ready for 2D true-shape sheet nesting.
    pub fn outer_blank_contour_ccw(&self) -> Vec<DVec2> {
        let mut pts: Vec<DVec2> = self
            .panel_polygons
            .iter()
            .flat_map(|poly| poly.iter().copied())
            .collect();
        if pts.len() < 3 {
            return vec![
                DVec2::ZERO,
                DVec2::new(self.blank_width().max(1.0), 0.0),
                DVec2::new(self.blank_width().max(1.0), self.blank_height().max(1.0)),
                DVec2::new(0.0, self.blank_height().max(1.0)),
            ];
        }
        pts.sort_by(|a, b| a.x.total_cmp(&b.x).then_with(|| a.y.total_cmp(&b.y)));
        pts.dedup_by(|a, b| (*a - *b).length() < 1e-6);
        if pts.len() < 3 {
            return pts;
        }
        let cross = |o: DVec2, a: DVec2, b: DVec2| (a.x - o.x) * (b.y - o.y) - (a.y - o.y) * (b.x - o.x);
        let mut lower: Vec<DVec2> = Vec::new();
        for &p in &pts {
            while lower.len() >= 2 && cross(lower[lower.len() - 2], lower[lower.len() - 1], p) <= 1e-9 {
                lower.pop();
            }
            lower.push(p);
        }
        let mut upper: Vec<DVec2> = Vec::new();
        for &p in pts.iter().rev() {
            while upper.len() >= 2 && cross(upper[upper.len() - 2], upper[upper.len() - 1], p) <= 1e-9 {
                upper.pop();
            }
            upper.push(p);
        }
        lower.pop();
        upper.pop();
        lower.extend(upper);
        // Translate so bounding min sits at (0, 0)
        let mut mn = DVec2::new(f64::INFINITY, f64::INFINITY);
        for &p in &lower {
            mn = DVec2::new(mn.x.min(p.x), mn.y.min(p.y));
        }
        for p in &mut lower {
            *p = *p - mn;
        }
        lower
    }
}

/// Computes the complete Press-Brake **Bend Table** (`BA`, `BD`, `OSSB`, bend length) for a `FlatPattern2D`.
pub fn compute_bend_table(
    pattern: &FlatPattern2D,
    thickness: f64,
    k_factor: f64,
) -> Vec<BendTableRow> {
    pattern
        .bend_lines
        .iter()
        .enumerate()
        .map(|(i, bl)| {
            let deg = bl.angle_rad.to_degrees();
            // For 180° hems, tan(π/2) is infinite; clamp angle for OSSB/BD reporting cleanly
            let (ossb, bd) = if bl.angle_rad < std::f64::consts::PI - 1e-3 {
                (
                    outside_setback(bl.inner_radius, thickness, bl.angle_rad),
                    bend_deduction(bl.inner_radius, thickness, k_factor, bl.angle_rad),
                )
            } else {
                (bl.inner_radius + thickness, 0.0)
            };
            BendTableRow {
                bend_no: i + 1,
                label: bl.label.clone(),
                direction: bl.direction,
                angle_deg: deg,
                inner_radius: bl.inner_radius,
                k_factor,
                bend_allowance: bl.bend_allowance,
                bend_deduction: bd,
                outside_setback: ossb,
                bend_line_length: (bl.end - bl.start).length(),
            }
        })
        .collect()
}

/// Exports a Press-Brake **Bend Table** to RFC-4180 CSV text.
pub fn export_bend_table_csv(rows: &[BendTableRow]) -> String {
    let mut out = String::from(
        "Bend,Feature,Direction,Angle_deg,Inner_Radius_mm,K_Factor,BA_mm,BD_mm,OSSB_mm,Bend_Len_mm\n",
    );
    for r in rows {
        let dir = match r.direction {
            BendDirection::Up => "UP",
            BendDirection::Down => "DOWN",
        };
        let _ = writeln!(
            out,
            "B{},\"{}\",{},{:.1},{:.2},{:.3},{:.3},{:.3},{:.3},{:.2}",
            r.bend_no,
            r.label.replace('"', "\"\""),
            dir,
            r.angle_deg,
            r.inner_radius,
            r.k_factor,
            r.bend_allowance,
            r.bend_deduction,
            r.outside_setback,
            r.bend_line_length
        );
    }
    out
}

/// Exports a manufacturing-ready vector **SVG** of the unfolded flat pattern complete with outer
/// laser-cut contours, gold inner cutouts & bend reliefs, color-coded UP/DOWN dashed bend lines,
/// blank `W × H` overall dimensions, and an embedded **Press-Brake Bend Table**!
pub fn export_flat_pattern_svg(
    pattern: &FlatPattern2D,
    rows: &[BendTableRow],
    width_px: f64,
    height_px: f64,
) -> String {
    let table_h = if rows.is_empty() {
        0.0
    } else {
        (36.0 + rows.len() as f64 * 16.0).min(height_px * 0.36)
    };
    let draw_h = (height_px - table_h - 16.0).max(160.0);
    let pad = 42.0;
    let dx = pattern.blank_width().max(1.0);
    let dy = pattern.blank_height().max(1.0);
    let scale = ((width_px - 2.0 * pad) / dx).min((draw_h - 2.0 * pad) / dy);
    let ox = 0.5 * (width_px - dx * scale) - pattern.bounds_min.x * scale;
    let oy = 0.5 * (draw_h + dy * scale) + pattern.bounds_min.y * scale;
    let sx = |x: f64| ox + x * scale;
    let sy = |y: f64| oy - y * scale;

    let mut out = String::with_capacity(4096);
    let _ = writeln!(
        out,
        "<svg xmlns=\"http://www.w3.org/2000/svg\" width=\"{width_px:.0}\" height=\"{height_px:.0}\" viewBox=\"0 0 {width_px:.0} {height_px:.0}\">"
    );
    let _ = writeln!(out, "  <rect width=\"100%\" height=\"100%\" fill=\"#ffffff\"/>");
    let _ = writeln!(
        out,
        "  <rect x=\"6\" y=\"6\" width=\"{:.1}\" height=\"{:.1}\" fill=\"none\" stroke=\"#0f172a\" stroke-width=\"1.2\"/>",
        width_px - 12.0,
        height_px - 12.0
    );

    // Outer unfolded panel contours
    let _ = writeln!(out, "  <g id=\"outer-contour\" fill=\"#f8fafc\" stroke=\"#0f172a\" stroke-width=\"1.6\">");
    for poly in &pattern.panel_polygons {
        if poly.len() < 3 {
            continue;
        }
        let pts: String = poly
            .iter()
            .map(|p| format!("{:.2},{:.2}", sx(p.x), sy(p.y)))
            .collect::<Vec<_>>()
            .join(" ");
        let _ = writeln!(out, "    <polygon points=\"{pts}\"/>");
    }
    let _ = writeln!(out, "  </g>");

    // Inner cutouts & bend reliefs
    let _ = writeln!(out, "  <g id=\"inner-cutouts\" fill=\"#ffffff\" stroke=\"#d97706\" stroke-width=\"1.3\">");
    for hole in &pattern.cutouts {
        if hole.len() < 3 {
            continue;
        }
        let pts: String = hole
            .iter()
            .map(|p| format!("{:.2},{:.2}", sx(p.x), sy(p.y)))
            .collect::<Vec<_>>()
            .join(" ");
        let _ = writeln!(out, "    <polygon points=\"{pts}\"/>");
    }
    for rel in &pattern.reliefs {
        let x0 = sx(rel.min.x);
        let y0 = sy(rel.max.y);
        let rw = ((rel.max.x - rel.min.x) * scale).abs();
        let rh = ((rel.max.y - rel.min.y) * scale).abs();
        let _ = writeln!(out, "    <rect x=\"{x0:.2}\" y=\"{y0:.2}\" width=\"{rw:.2}\" height=\"{rh:.2}\" stroke=\"#dc2626\"/>");
    }
    let _ = writeln!(out, "  </g>");

    // Press-brake bend lines with numbered callouts
    let _ = writeln!(out, "  <g id=\"bend-lines\" stroke-width=\"1.4\" stroke-dasharray=\"7,3\">");
    for (i, bl) in pattern.bend_lines.iter().enumerate() {
        let (col, dir_txt) = match bl.direction {
            BendDirection::Up => ("#0d9488", "UP"),
            BendDirection::Down => ("#ea580c", "DN"),
        };
        let (x1, y1, x2, y2) = (sx(bl.start.x), sy(bl.start.y), sx(bl.end.x), sy(bl.end.y));
        let _ = writeln!(out, "    <line x1=\"{x1:.2}\" y1=\"{y1:.2}\" x2=\"{x2:.2}\" y2=\"{y2:.2}\" stroke=\"{col}\"/>");
        let _ = writeln!(
            out,
            "    <text x=\"{:.2}\" y=\"{:.2}\" text-anchor=\"middle\" font-family=\"monospace\" font-size=\"9.5\" fill=\"{col}\" stroke=\"none\">B{}: {dir_txt} {:.0}° R{:.1}</text>",
            0.5 * (x1 + x2),
            0.5 * (y1 + y2) - 4.0,
            i + 1,
            bl.angle_rad.to_degrees(),
            bl.inner_radius
        );
    }
    let _ = writeln!(out, "  </g>");

    // Overall blank W × H header callout
    let _ = writeln!(
        out,
        "  <text x=\"16\" y=\"24\" font-family=\"monospace\" font-size=\"11\" font-weight=\"bold\" fill=\"#0f172a\">FLAT BLANK: {:.2} × {:.2} mm · AREA: {:.1} mm² · {} BENDS</text>",
        dx,
        dy,
        pattern.total_area,
        pattern.bend_lines.len()
    );

    // Embedded Press-Brake Bend Table
    if !rows.is_empty() {
        let ty = draw_h + 6.0;
        let _ = writeln!(out, "  <g id=\"bend-table\">");
        let _ = writeln!(
            out,
            "    <rect x=\"14\" y=\"{ty:.1}\" width=\"{:.1}\" height=\"{:.1}\" fill=\"#f8fafc\" stroke=\"#0f172a\" stroke-width=\"1.0\"/>",
            width_px - 28.0,
            table_h - 4.0
        );
        let _ = writeln!(
            out,
            "    <text x=\"22\" y=\"{:.1}\" font-family=\"monospace\" font-size=\"9.5\" font-weight=\"bold\" fill=\"#334155\">PRESS-BRAKE BEND TABLE:  #   FEATURE         DIR   ANGLE    R_IN     K      BA      BD     LEN</text>",
            ty + 14.0
        );
        for (idx, r) in rows.iter().enumerate() {
            let dir = match r.direction {
                BendDirection::Up => "UP  ",
                BendDirection::Down => "DOWN",
            };
            let _ = writeln!(
                out,
                "    <text x=\"22\" y=\"{:.1}\" font-family=\"monospace\" font-size=\"9.2\" fill=\"#0f172a\">                         B{:<2} {:<15} {}  {:5.1}°  {:5.2}  {:5.3}  {:6.2}  {:6.2}  {:6.1}</text>",
                ty + 30.0 + idx as f64 * 15.0,
                r.bend_no,
                r.label.chars().take(15).collect::<String>(),
                dir,
                r.angle_deg,
                r.inner_radius,
                r.k_factor,
                r.bend_allowance,
                r.bend_deduction,
                r.bend_line_length
            );
        }
        let _ = writeln!(out, "  </g>");
    }

    let _ = writeln!(out, "</svg>");
    out
}

/// Exports a `FlatPattern2D` to a manufacturing-ready AutoCAD ASCII **DXF** (R12 compatible)
/// with industry-standard press-brake / laser-cutter layers:
/// - `OUTER_CONTOUR` (white, color 7): unfolded panel & bend zone contours
/// - `INNER_CUTOUTS` (cyan, color 4): punch holes & relief cutouts
/// - `BEND_UP` (red, color 1): upward bend centerlines
/// - `BEND_DOWN` (green, color 3): downward bend centerlines
/// - `BEND_NOTES` (yellow, color 2): text callouts (`UP 90.0 deg R1.50`)
pub fn export_flat_pattern_dxf(pattern: &FlatPattern2D) -> String {
    let mut out = String::with_capacity(4096);
    let _ = writeln!(out, "0\nSECTION\n2\nHEADER\n9\n$ACADVER\n1\nAC1009\n0\nENDSEC");
    let _ = writeln!(out, "0\nSECTION\n2\nTABLES\n0\nTABLE\n2\nLAYER\n70\n5");
    for (layer, color) in [
        ("OUTER_CONTOUR", 7),
        ("INNER_CUTOUTS", 4),
        ("BEND_UP", 1),
        ("BEND_DOWN", 3),
        ("BEND_NOTES", 2),
    ] {
        let _ = writeln!(
            out,
            "0\nLAYER\n2\n{layer}\n70\n0\n62\n{color}\n6\nCONTINUOUS"
        );
    }
    let _ = writeln!(out, "0\nENDTAB\n0\nENDSEC");
    let _ = writeln!(out, "0\nSECTION\n2\nENTITIES");

    let emit_line = |out: &mut String, layer: &str, a: DVec2, b: DVec2| {
        let _ = writeln!(
            out,
            "0\nLINE\n8\n{layer}\n10\n{:.6}\n20\n{:.6}\n30\n0.0\n11\n{:.6}\n21\n{:.6}\n31\n0.0",
            a.x, a.y, b.x, b.y
        );
    };

    for poly in &pattern.panel_polygons {
        let n = poly.len();
        for i in 0..n {
            emit_line(&mut out, "OUTER_CONTOUR", poly[i], poly[(i + 1) % n]);
        }
    }

    for hole in &pattern.cutouts {
        let n = hole.len();
        for i in 0..n {
            emit_line(&mut out, "INNER_CUTOUTS", hole[i], hole[(i + 1) % n]);
        }
    }

    for rel in &pattern.reliefs {
        let p0 = rel.min;
        let p1 = DVec2::new(rel.max.x, rel.min.y);
        let p2 = rel.max;
        let p3 = DVec2::new(rel.min.x, rel.max.y);
        emit_line(&mut out, "INNER_CUTOUTS", p0, p1);
        emit_line(&mut out, "INNER_CUTOUTS", p1, p2);
        emit_line(&mut out, "INNER_CUTOUTS", p2, p3);
        emit_line(&mut out, "INNER_CUTOUTS", p3, p0);
    }

    for bl in &pattern.bend_lines {
        let layer = match bl.direction {
            BendDirection::Up => "BEND_UP",
            BendDirection::Down => "BEND_DOWN",
        };
        emit_line(&mut out, layer, bl.start, bl.end);
        let mid = 0.5 * (bl.start + bl.end);
        let dir_txt = match bl.direction {
            BendDirection::Up => "UP",
            BendDirection::Down => "DN",
        };
        let _ = writeln!(
            out,
            "0\nTEXT\n8\nBEND_NOTES\n10\n{:.6}\n20\n{:.6}\n30\n0.0\n40\n1.5\n1\n{dir_txt} {:.1}deg R{:.2} ({})",
            mid.x,
            mid.y,
            bl.angle_rad.to_degrees(),
            bl.inner_radius,
            bl.label
        );
    }

    let _ = writeln!(out, "0\nENDSEC\n0\nEOF");
    out
}
