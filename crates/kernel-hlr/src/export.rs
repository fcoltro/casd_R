use std::fmt::Write as _;

use kernel_math::DVec2;

use crate::hlr::{EdgeVisibility, HlrDrawing};

/// Engineering drawing sheet standard (`ISO A3` or `ANSI B`).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub enum SheetStandard {
    #[default]
    IsoA3,
    AnsiB,
}

impl SheetStandard {
    pub fn label(self) -> &'static str {
        match self {
            Self::IsoA3 => "ISO A3 (420×297)",
            Self::AnsiB => "ANSI B (17×11\")",
        }
    }

    pub fn short_code(self) -> &'static str {
        match self {
            Self::IsoA3 => "ISO A3",
            Self::AnsiB => "ANSI B",
        }
    }
}

/// Editable manufacturing Title Block metadata displayed on the 2D Blueprint and exported to SVG/DXF.
#[derive(Debug, Clone)]
pub struct TitleBlock {
    pub standard: SheetStandard,
    pub part_name: String,
    pub part_number: String,
    pub material: String,
    pub mass_label: String,
    pub scale_label: String,
    pub units_label: String,
    pub rev: String,
    pub drawn_by: String,
}

impl Default for TitleBlock {
    fn default() -> Self {
        Self {
            standard: SheetStandard::IsoA3,
            part_name: "Aether Part".into(),
            part_number: "AE-1001".into(),
            material: "Aluminum 6061-T6".into(),
            mass_label: "—".into(),
            scale_label: "1:1".into(),
            units_label: "mm".into(),
            rev: "A".into(),
            drawn_by: "Aether Studio".into(),
        }
    }
}

/// Linear 2D engineering dimension callout (automatic overall `W × D × H` or user-placed point-to-point).
#[derive(Debug, Clone)]
pub struct LinearDim2D {
    pub view_idx: usize,
    pub p1: DVec2,
    pub p2: DVec2,
    /// Perpendicular standoff distance in 2D view model coordinates.
    pub offset: f64,
    pub label: String,
    pub is_auto: bool,
}

/// Circular feature Center Mark (`+` crosshair + extended centerlines) in a 2D projected view.
#[derive(Debug, Clone, Copy)]
pub struct CenterMark2D {
    pub view_idx: usize,
    pub center: DVec2,
    pub radius: f64,
}

/// Complete production engineering sheet annotations (Title Block, auto/user dimensions, center marks).
#[derive(Debug, Clone)]
pub struct DrawingAnnotations {
    pub title_block: TitleBlock,
    pub show_border: bool,
    pub show_auto_dims: bool,
    pub show_center_marks: bool,
    pub auto_dims: Vec<LinearDim2D>,
    pub user_dims: Vec<LinearDim2D>,
    pub center_marks: Vec<CenterMark2D>,
}

impl Default for DrawingAnnotations {
    fn default() -> Self {
        Self {
            title_block: TitleBlock::default(),
            show_border: true,
            show_auto_dims: true,
            show_center_marks: true,
            auto_dims: Vec::new(),
            user_dims: Vec::new(),
            center_marks: Vec::new(),
        }
    }
}

/// Computes automatic overall bounding dimensions (`W`, `D`, `H`) for all orthographic views
/// (`view_idx < 3`: TOP, FRONT, RIGHT), skipping the 3D Isometric quadrant.
pub fn compute_auto_overall_dims(
    views: &[HlrDrawing],
    unit_scale: f64,
    unit_suffix: &str,
) -> Vec<LinearDim2D> {
    let mut out = Vec::new();
    for (vi, v) in views.iter().take(3).enumerate() {
        if v.segments.is_empty() {
            continue;
        }
        let dx = v.bounds_max.x - v.bounds_min.x;
        let dy = v.bounds_max.y - v.bounds_min.y;
        let span = dx.max(dy).max(1e-3);
        let off = span * 0.14;
        if dx > 1e-4 {
            out.push(LinearDim2D {
                view_idx: vi,
                p1: DVec2::new(v.bounds_min.x, v.bounds_min.y),
                p2: DVec2::new(v.bounds_max.x, v.bounds_min.y),
                offset: -off,
                label: format!("{:.2} {unit_suffix}", dx * unit_scale),
                is_auto: true,
            });
        }
        if dy > 1e-4 {
            out.push(LinearDim2D {
                view_idx: vi,
                p1: DVec2::new(v.bounds_max.x, v.bounds_min.y),
                p2: DVec2::new(v.bounds_max.x, v.bounds_max.y),
                offset: -off,
                label: format!("{:.2} {unit_suffix}", dy * unit_scale),
                is_auto: true,
            });
        }
    }
    out
}

/// Detects projected circular/arc loops in orthographic HLR views and returns deduplicated
/// `CenterMark2D` annotations.
pub fn detect_view_center_marks(views: &[HlrDrawing]) -> Vec<CenterMark2D> {
    let mut marks: Vec<CenterMark2D> = Vec::new();
    for (vi, v) in views.iter().take(3).enumerate() {
        // Group short visible/hidden segments into connected chains to recognize circular profiles
        let mut used = vec![false; v.segments.len()];
        for start_i in 0..v.segments.len() {
            if used[start_i] {
                continue;
            }
            let s0 = &v.segments[start_i];
            let l0 = (s0.end - s0.start).length();
            if !(1e-4..=1.8).contains(&l0) {
                continue;
            }
            let mut chain = vec![s0.start, s0.end];
            used[start_i] = true;
            loop {
                let tail = *chain.last().unwrap();
                let mut found = None;
                for (j, sj) in v.segments.iter().enumerate() {
                    if used[j] {
                        continue;
                    }
                    let lj = (sj.end - sj.start).length();
                    if (lj - l0).abs() > l0 * 0.45 + 0.05 {
                        continue;
                    }
                    if (sj.start - tail).length() < 1e-3 {
                        found = Some((j, sj.end));
                        break;
                    }
                    if (sj.end - tail).length() < 1e-3 {
                        found = Some((j, sj.start));
                        break;
                    }
                }
                let Some((j, nxt)) = found else { break };
                used[j] = true;
                chain.push(nxt);
                if chain.len() > 8 && (nxt - chain[0]).length() < 1e-3 {
                    break;
                }
            }
            if chain.len() < 8 {
                continue;
            }
            // Fit circle to 3 well-spaced points on the chain & check radial RMS error
            let n = chain.len();
            let a = chain[0];
            let b = chain[n / 3];
            let c = chain[(2 * n) / 3];
            if let Some((cen, r)) = circumcircle_2d(a, b, c)
                && r > 0.06
                && r < 100.0
            {
                let max_err = chain
                    .iter()
                    .map(|&pt| ((pt - cen).length() - r).abs())
                    .fold(0.0_f64, f64::max);
                if max_err <= r * 0.04 + 1e-3 {
                    let dup = marks.iter().any(|m| {
                        m.view_idx == vi
                            && (m.center - cen).length() < (r * 0.15).max(0.05)
                    });
                    if !dup {
                        marks.push(CenterMark2D {
                            view_idx: vi,
                            center: cen,
                            radius: r,
                        });
                    }
                }
            }
        }
    }
    marks
}

fn circumcircle_2d(a: DVec2, b: DVec2, c: DVec2) -> Option<(DVec2, f64)> {
    let d = 2.0 * (a.x * (b.y - c.y) + b.x * (c.y - a.y) + c.x * (a.y - b.y));
    if d.abs() < 1e-8 {
        return None;
    }
    let a2 = a.length_squared();
    let b2 = b.length_squared();
    let c2 = c.length_squared();
    let ux = (a2 * (b.y - c.y) + b2 * (c.y - a.y) + c2 * (a.y - b.y)) / d;
    let uy = (a2 * (c.x - b.x) + b2 * (a.x - c.x) + c2 * (b.x - a.x)) / d;
    let cen = DVec2::new(ux, uy);
    Some((cen, (a - cen).length()))
}

/// Computes `(ext1_end, ext2_end, dim_a, dim_b, text_pos)` for a linear dimension in 2D view coordinates.
pub fn layout_linear_dim(p1: DVec2, p2: DVec2, offset: f64) -> (DVec2, DVec2, DVec2, DVec2, DVec2) {
    let d = p2 - p1;
    let len = d.length().max(1e-6);
    let dir = d / len;
    let n = DVec2::new(-dir.y, dir.x);
    let dim_a = p1 + n * offset;
    let dim_b = p2 + n * offset;
    let sign = if offset >= 0.0 { 1.0 } else { -1.0 };
    let over = offset.abs().clamp(0.08, 0.35) * 0.25 * sign;
    let ext1_end = dim_a + n * over;
    let ext2_end = dim_b + n * over;
    let text_pos = (dim_a + dim_b) * 0.5 + n * (0.04 * len.max(1.0) * sign);
    (ext1_end, ext2_end, dim_a, dim_b, text_pos)
}

fn xml_escape(s: &str) -> String {
    s.replace('&', "&amp;")
        .replace('<', "&lt;")
        .replace('>', "&gt;")
        .replace('"', "&quot;")
}

/// Exports a production 4-view ISO/ANSI engineering sheet to vector **SVG** complete with
/// double-line sheet border, alphanumeric zone markers, editable Title Block + Third-Angle
/// projection symbol, Center Marks, Automatic Overall Dimensions, and User 2D Dimensions.
pub fn export_annotated_sheet_svg(
    views: &[HlrDrawing],
    ann: &DrawingAnnotations,
    sheet_w: f64,
    sheet_h: f64,
) -> String {
    let margin = 16.0;
    let inner_x = margin;
    let inner_y = margin;
    let inner_w = (sheet_w - 2.0 * margin).max(200.0);
    let inner_h = (sheet_h - 2.0 * margin).max(160.0);
    let tb_w = 340.0_f64.min(inner_w * 0.44);
    let tb_h = 92.0_f64.min(inner_h * 0.22);
    let views_h = if ann.show_border {
        (inner_h - tb_h - 8.0).max(120.0)
    } else {
        inner_h
    };
    let cell_w = inner_w * 0.5;
    let cell_h = views_h * 0.5;
    let pad = 44.0;

    // Shared global scale across all 4 views for true 1:1 orthographic comparison
    let mut scale = f64::INFINITY;
    for v in views.iter().take(4) {
        let dx = (v.bounds_max.x - v.bounds_min.x).max(1e-6);
        let dy = (v.bounds_max.y - v.bounds_min.y).max(1e-6);
        scale = scale.min(((cell_w - 2.0 * pad) / dx).min((cell_h - 2.0 * pad) / dy));
    }
    if !scale.is_finite() || scale <= 0.0 {
        scale = 1.0;
    }

    let mut out = String::with_capacity(8192);
    let _ = writeln!(
        out,
        "<svg xmlns=\"http://www.w3.org/2000/svg\" width=\"{sheet_w:.0}\" height=\"{sheet_h:.0}\" viewBox=\"0 0 {sheet_w:.0} {sheet_h:.0}\">"
    );
    let _ = writeln!(out, "  <rect width=\"100%\" height=\"100%\" fill=\"#ffffff\"/>");

    // 1. ISO/ANSI Sheet Border & Zone Ticks
    if ann.show_border {
        let _ = writeln!(
            out,
            "  <g id=\"sheet-border\" fill=\"none\" stroke=\"#0f172a\">"
        );
        let _ = writeln!(
            out,
            "    <rect x=\"6\" y=\"6\" width=\"{:.1}\" height=\"{:.1}\" stroke-width=\"1.0\"/>",
            sheet_w - 12.0,
            sheet_h - 12.0
        );
        let _ = writeln!(
            out,
            "    <rect x=\"{inner_x:.1}\" y=\"{inner_y:.1}\" width=\"{inner_w:.1}\" height=\"{inner_h:.1}\" stroke-width=\"1.8\"/>"
        );
        for k in 1..6 {
            let x = inner_x + inner_w * (k as f64) / 6.0;
            let _ = writeln!(out, "    <line x1=\"{x:.1}\" y1=\"6\" x2=\"{x:.1}\" y2=\"{inner_y:.1}\" stroke-width=\"0.7\"/>");
            let _ = writeln!(out, "    <line x1=\"{x:.1}\" y1=\"{:.1}\" x2=\"{x:.1}\" y2=\"{:.1}\" stroke-width=\"0.7\"/>", inner_y + inner_h, sheet_h - 6.0);
        }
        for k in 0..6 {
            let x = inner_x + inner_w * (k as f64 + 0.5) / 6.0;
            let _ = writeln!(out, "    <text x=\"{x:.1}\" y=\"13.5\" text-anchor=\"middle\" font-family=\"monospace\" font-size=\"8\" fill=\"#475569\" stroke=\"none\">{}</text>", k + 1);
        }
        for k in 0..4 {
            let y = inner_y + inner_h * (k as f64 + 0.5) / 4.0;
            let ch = (b'A' + k as u8) as char;
            let _ = writeln!(out, "    <text x=\"11\" y=\"{y:.1}\" text-anchor=\"middle\" font-family=\"monospace\" font-size=\"8\" fill=\"#475569\" stroke=\"none\">{ch}</text>");
        }
        let _ = writeln!(out, "  </g>");
    }

    // 2. 4 Views + Center Marks + Dimensions
    for (idx, v) in views.iter().take(4).enumerate() {
        let col = (idx % 2) as f64;
        let row = (idx / 2) as f64;
        let cx0 = inner_x + col * cell_w;
        let cy0 = inner_y + row * cell_h;
        let dx = (v.bounds_max.x - v.bounds_min.x).max(1e-6);
        let dy = (v.bounds_max.y - v.bounds_min.y).max(1e-6);
        let ox = cx0 + 0.5 * (cell_w - dx * scale) - v.bounds_min.x * scale;
        let oy = cy0 + 0.5 * (cell_h + dy * scale) + v.bounds_min.y * scale;
        let sx = |x: f64| ox + x * scale;
        let sy = |y: f64| oy - y * scale;

        let _ = writeln!(out, "  <g id=\"view-{idx}\">");
        // Hidden lines
        let _ = writeln!(out, "    <g stroke=\"#94a3b8\" stroke-width=\"0.85\" stroke-dasharray=\"5,3\">");
        for s in &v.segments {
            if s.visibility == EdgeVisibility::Hidden {
                let _ = writeln!(
                    out,
                    "      <line x1=\"{:.2}\" y1=\"{:.2}\" x2=\"{:.2}\" y2=\"{:.2}\"/>",
                    sx(s.start.x), sy(s.start.y), sx(s.end.x), sy(s.end.y)
                );
            }
        }
        let _ = writeln!(out, "    </g>");
        // Visible lines
        let _ = writeln!(out, "    <g stroke=\"#0f172a\" stroke-width=\"1.55\" stroke-linecap=\"round\">");
        for s in &v.segments {
            if s.visibility == EdgeVisibility::Visible {
                let _ = writeln!(
                    out,
                    "      <line x1=\"{:.2}\" y1=\"{:.2}\" x2=\"{:.2}\" y2=\"{:.2}\"/>",
                    sx(s.start.x), sy(s.start.y), sx(s.end.x), sy(s.end.y)
                );
            }
        }
        let _ = writeln!(out, "    </g>");

        // Center Marks (`+` + extended dash-dot centerlines)
        if ann.show_center_marks {
            let _ = writeln!(out, "    <g stroke=\"#dc2626\" stroke-width=\"0.75\" stroke-dasharray=\"8,2,2,2\">");
            for cm in ann.center_marks.iter().filter(|m| m.view_idx == idx) {
                let arm = (cm.radius * 1.25).max(0.25);
                let _ = writeln!(
                    out,
                    "      <line x1=\"{:.2}\" y1=\"{:.2}\" x2=\"{:.2}\" y2=\"{:.2}\"/>",
                    sx(cm.center.x - arm), sy(cm.center.y), sx(cm.center.x + arm), sy(cm.center.y)
                );
                let _ = writeln!(
                    out,
                    "      <line x1=\"{:.2}\" y1=\"{:.2}\" x2=\"{:.2}\" y2=\"{:.2}\"/>",
                    sx(cm.center.x), sy(cm.center.y - arm), sx(cm.center.x), sy(cm.center.y + arm)
                );
            }
            let _ = writeln!(out, "    </g>");
        }

        // Dimensions (Auto Overall + User Interactive)
        let dims_iter = ann
            .auto_dims
            .iter()
            .filter(|_| ann.show_auto_dims)
            .chain(ann.user_dims.iter())
            .filter(|d| d.view_idx == idx);
        let _ = writeln!(out, "    <g stroke=\"#0369a1\" stroke-width=\"0.9\" fill=\"#0369a1\">");
        for dim in dims_iter {
            let (e1, e2, da, db, tp) = layout_linear_dim(dim.p1, dim.p2, dim.offset);
            let (x1, y1, x2, y2) = (sx(dim.p1.x), sy(dim.p1.y), sx(dim.p2.x), sy(dim.p2.y));
            let (ex1, ey1, ex2, ey2) = (sx(e1.x), sy(e1.y), sx(e2.x), sy(e2.y));
            let (ax, ay, bx, by) = (sx(da.x), sy(da.y), sx(db.x), sy(db.y));
            let _ = writeln!(out, "      <line x1=\"{x1:.2}\" y1=\"{y1:.2}\" x2=\"{ex1:.2}\" y2=\"{ey1:.2}\" stroke-width=\"0.65\"/>");
            let _ = writeln!(out, "      <line x1=\"{x2:.2}\" y1=\"{y2:.2}\" x2=\"{ex2:.2}\" y2=\"{ey2:.2}\" stroke-width=\"0.65\"/>");
            let _ = writeln!(out, "      <line x1=\"{ax:.2}\" y1=\"{ay:.2}\" x2=\"{bx:.2}\" y2=\"{by:.2}\"/>");
            // Filled CAD arrowheads
            let dv = DVec2::new(bx - ax, by - ay);
            let dlen = dv.length().max(1.0);
            let u = dv / dlen;
            let perp = DVec2::new(-u.y, u.x);
            let ah = 6.0;
            let aw = 2.2;
            let _ = writeln!(
                out,
                "      <polygon points=\"{ax:.1},{ay:.1} {:.1},{:.1} {:.1},{:.1}\"/>",
                ax + u.x * ah + perp.x * aw, ay + u.y * ah + perp.y * aw,
                ax + u.x * ah - perp.x * aw, ay + u.y * ah - perp.y * aw
            );
            let _ = writeln!(
                out,
                "      <polygon points=\"{bx:.1},{by:.1} {:.1},{:.1} {:.1},{:.1}\"/>",
                bx - u.x * ah + perp.x * aw, by - u.y * ah + perp.y * aw,
                bx - u.x * ah - perp.x * aw, by - u.y * ah - perp.y * aw
            );
            let _ = writeln!(
                out,
                "      <text x=\"{:.2}\" y=\"{:.2}\" text-anchor=\"middle\" font-family=\"monospace\" font-size=\"9.5\" stroke=\"none\">{}</text>",
                sx(tp.x),
                sy(tp.y),
                xml_escape(&dim.label)
            );
        }
        let _ = writeln!(out, "    </g>");

        let _ = writeln!(
            out,
            "    <text x=\"{:.1}\" y=\"{:.1}\" font-family=\"monospace\" font-size=\"11\" font-weight=\"bold\" fill=\"#334155\">{}</text>",
            cx0 + 12.0,
            cy0 + 18.0,
            xml_escape(&v.view_name)
        );
        let _ = writeln!(out, "  </g>");
    }

    // 3. Production Title Block (bottom-right inside sheet border)
    if ann.show_border {
        let tb = &ann.title_block;
        let tx = inner_x + inner_w - tb_w;
        let ty = inner_y + inner_h - tb_h;
        let r1 = ty + tb_h * 0.36;
        let r2 = ty + tb_h * 0.68;
        let c1 = tx + tb_w * 0.56;
        let c2 = tx + tb_w * 0.78;

        let _ = writeln!(out, "  <g id=\"title-block\">");
        let _ = writeln!(
            out,
            "    <rect x=\"{tx:.1}\" y=\"{ty:.1}\" width=\"{tb_w:.1}\" height=\"{tb_h:.1}\" fill=\"#f8fafc\" stroke=\"#0f172a\" stroke-width=\"1.5\"/>"
        );
        let _ = writeln!(out, "    <line x1=\"{tx:.1}\" y1=\"{r1:.1}\" x2=\"{:.1}\" y2=\"{r1:.1}\" stroke=\"#0f172a\" stroke-width=\"1.0\"/>", tx + tb_w);
        let _ = writeln!(out, "    <line x1=\"{tx:.1}\" y1=\"{r2:.1}\" x2=\"{:.1}\" y2=\"{r2:.1}\" stroke=\"#0f172a\" stroke-width=\"1.0\"/>", tx + tb_w);
        let _ = writeln!(out, "    <line x1=\"{c1:.1}\" y1=\"{ty:.1}\" x2=\"{c1:.1}\" y2=\"{:.1}\" stroke=\"#0f172a\" stroke-width=\"1.0\"/>", ty + tb_h);
        let _ = writeln!(out, "    <line x1=\"{c2:.1}\" y1=\"{r1:.1}\" x2=\"{c2:.1}\" y2=\"{:.1}\" stroke=\"#0f172a\" stroke-width=\"1.0\"/>", ty + tb_h);

        let _ = writeln!(out, "    <text x=\"{:.1}\" y=\"{:.1}\" font-family=\"monospace\" font-size=\"7.5\" fill=\"#64748b\">PART NAME</text>", tx + 6.0, ty + 11.0);
        let _ = writeln!(out, "    <text x=\"{:.1}\" y=\"{:.1}\" font-family=\"sans-serif\" font-size=\"12\" font-weight=\"bold\" fill=\"#0f172a\">{}</text>", tx + 6.0, ty + 26.0, xml_escape(&tb.part_name));
        let _ = writeln!(out, "    <text x=\"{:.1}\" y=\"{:.1}\" font-family=\"monospace\" font-size=\"7.5\" fill=\"#64748b\">DWG NO. / STANDARD</text>", c1 + 6.0, ty + 11.0);
        let _ = writeln!(out, "    <text x=\"{:.1}\" y=\"{:.1}\" font-family=\"monospace\" font-size=\"10.5\" font-weight=\"bold\" fill=\"#0f172a\">{} · {}</text>", c1 + 6.0, ty + 25.0, xml_escape(&tb.part_number), tb.standard.short_code());

        let _ = writeln!(out, "    <text x=\"{:.1}\" y=\"{:.1}\" font-family=\"monospace\" font-size=\"7.5\" fill=\"#64748b\">MATERIAL</text>", tx + 6.0, r1 + 10.0);
        let _ = writeln!(out, "    <text x=\"{:.1}\" y=\"{:.1}\" font-family=\"sans-serif\" font-size=\"10\" fill=\"#0f172a\">{}</text>", tx + 6.0, r1 + 23.0, xml_escape(&tb.material));
        let _ = writeln!(out, "    <text x=\"{:.1}\" y=\"{:.1}\" font-family=\"monospace\" font-size=\"7.5\" fill=\"#64748b\">MASS</text>", c1 + 6.0, r1 + 10.0);
        let _ = writeln!(out, "    <text x=\"{:.1}\" y=\"{:.1}\" font-family=\"monospace\" font-size=\"9.5\" fill=\"#0f172a\">{}</text>", c1 + 6.0, r1 + 23.0, xml_escape(&tb.mass_label));
        let _ = writeln!(out, "    <text x=\"{:.1}\" y=\"{:.1}\" font-family=\"monospace\" font-size=\"7.5\" fill=\"#64748b\">SCALE</text>", c2 + 6.0, r1 + 10.0);
        let _ = writeln!(out, "    <text x=\"{:.1}\" y=\"{:.1}\" font-family=\"monospace\" font-size=\"9.5\" fill=\"#0f172a\">{}</text>", c2 + 6.0, r1 + 23.0, xml_escape(&tb.scale_label));

        let _ = writeln!(out, "    <text x=\"{:.1}\" y=\"{:.1}\" font-family=\"monospace\" font-size=\"7.5\" fill=\"#64748b\">DRAWN BY</text>", tx + 6.0, r2 + 10.0);
        let _ = writeln!(out, "    <text x=\"{:.1}\" y=\"{:.1}\" font-family=\"sans-serif\" font-size=\"9.5\" fill=\"#0f172a\">{}</text>", tx + 6.0, r2 + 23.0, xml_escape(&tb.drawn_by));
        // Third-Angle Projection Symbol (truncated cone + concentric circles) in DRAWN BY cell
        let sym_cy = r2 + (ty + tb_h - r2) * 0.54;
        let sym_cx_cone = c1 - 36.0;
        let sym_cx_circ = c1 - 14.0;
        let _ = writeln!(
            out,
            "    <g id=\"third-angle-symbol\" fill=\"none\" stroke=\"#0f172a\" stroke-width=\"0.9\">"
        );
        let _ = writeln!(
            out,
            "      <polygon points=\"{:.1},{:.1} {:.1},{:.1} {:.1},{:.1} {:.1},{:.1}\"/>",
            sym_cx_cone - 7.0, sym_cy - 3.6,
            sym_cx_cone + 7.0, sym_cy - 6.2,
            sym_cx_cone + 7.0, sym_cy + 6.2,
            sym_cx_cone - 7.0, sym_cy + 3.6
        );
        let _ = writeln!(out, "      <circle cx=\"{sym_cx_circ:.1}\" cy=\"{sym_cy:.1}\" r=\"6.2\"/>");
        let _ = writeln!(out, "      <circle cx=\"{sym_cx_circ:.1}\" cy=\"{sym_cy:.1}\" r=\"3.4\"/>");
        let _ = writeln!(
            out,
            "      <line x1=\"{:.1}\" y1=\"{sym_cy:.1}\" x2=\"{:.1}\" y2=\"{sym_cy:.1}\" stroke=\"#64748b\" stroke-width=\"0.6\" stroke-dasharray=\"4,1.5,1.5,1.5\"/>",
            sym_cx_cone - 10.0, sym_cx_circ + 9.0
        );
        let _ = writeln!(
            out,
            "      <line x1=\"{sym_cx_circ:.1}\" y1=\"{:.1}\" x2=\"{sym_cx_circ:.1}\" y2=\"{:.1}\" stroke=\"#64748b\" stroke-width=\"0.6\" stroke-dasharray=\"4,1.5,1.5,1.5\"/>",
            sym_cy - 8.5, sym_cy + 8.5
        );
        let _ = writeln!(out, "    </g>");
        let _ = writeln!(out, "    <text x=\"{:.1}\" y=\"{:.1}\" font-family=\"monospace\" font-size=\"7.5\" fill=\"#64748b\">UNITS</text>", c1 + 6.0, r2 + 10.0);
        let _ = writeln!(out, "    <text x=\"{:.1}\" y=\"{:.1}\" font-family=\"monospace\" font-size=\"9.5\" fill=\"#0f172a\">{}</text>", c1 + 6.0, r2 + 23.0, xml_escape(&tb.units_label));
        let _ = writeln!(out, "    <text x=\"{:.1}\" y=\"{:.1}\" font-family=\"monospace\" font-size=\"7.5\" fill=\"#64748b\">REV</text>", c2 + 6.0, r2 + 10.0);
        let _ = writeln!(out, "    <text x=\"{:.1}\" y=\"{:.1}\" font-family=\"monospace\" font-size=\"10.5\" font-weight=\"bold\" fill=\"#0f172a\">{}</text>", c2 + 6.0, r2 + 23.0, xml_escape(&tb.rev));
        let _ = writeln!(out, "  </g>");
    }

    let _ = writeln!(out, "</svg>");
    out
}

/// Exports a production 4-view ISO/ANSI sheet to multi-layer AutoCAD ASCII **DXF** (`AC1009`)
/// with dedicated `VISIBLE`, `HIDDEN`, `CENTER`, `DIMENSIONS`, and `TITLEBLOCK` layers!
pub fn export_annotated_sheet_dxf(views: &[HlrDrawing], ann: &DrawingAnnotations) -> String {
    let mut max_span = 1.0_f64;
    for v in views.iter().take(4) {
        max_span = max_span
            .max(v.bounds_max.x - v.bounds_min.x)
            .max(v.bounds_max.y - v.bounds_min.y);
    }
    let cell = max_span * 1.55;
    let sheet_w = cell * 2.15;
    let sheet_h = cell * 2.25;

    let mut out = String::with_capacity(8192);
    let _ = writeln!(out, "0\nSECTION\n2\nHEADER\n9\n$ACADVER\n1\nAC1009\n0\nENDSEC");
    let _ = writeln!(out, "0\nSECTION\n2\nTABLES\n0\nTABLE\n2\nLAYER\n70\n5");
    let _ = writeln!(out, "0\nLAYER\n2\nVISIBLE\n70\n0\n62\n7\n6\nCONTINUOUS");
    let _ = writeln!(out, "0\nLAYER\n2\nHIDDEN\n70\n0\n62\n8\n6\nDASHED");
    let _ = writeln!(out, "0\nLAYER\n2\nCENTER\n70\n0\n62\n1\n6\nCENTER");
    let _ = writeln!(out, "0\nLAYER\n2\nDIMENSIONS\n70\n0\n62\n3\n6\nCONTINUOUS");
    let _ = writeln!(out, "0\nLAYER\n2\nTITLEBLOCK\n70\n0\n62\n5\n6\nCONTINUOUS");
    let _ = writeln!(out, "0\nENDTAB\n0\nENDSEC\n0\nSECTION\n2\nENTITIES");

    let emit_line = |buf: &mut String, layer: &str, a: DVec2, b: DVec2| {
        let _ = writeln!(
            buf,
            "0\nLINE\n8\n{layer}\n10\n{:.6}\n20\n{:.6}\n30\n0.0\n11\n{:.6}\n21\n{:.6}\n31\n0.0",
            a.x, a.y, b.x, b.y
        );
    };
    let emit_text = |buf: &mut String, layer: &str, pos: DVec2, h: f64, txt: &str| {
        let _ = writeln!(
            buf,
            "0\nTEXT\n8\n{layer}\n10\n{:.6}\n20\n{:.6}\n30\n0.0\n40\n{:.4}\n1\n{txt}",
            pos.x, pos.y, h
        );
    };

    // 1. Sheet Border & Title Block
    if ann.show_border {
        let b0 = DVec2::ZERO;
        let b1 = DVec2::new(sheet_w, 0.0);
        let b2 = DVec2::new(sheet_w, sheet_h);
        let b3 = DVec2::new(0.0, sheet_h);
        emit_line(&mut out, "TITLEBLOCK", b0, b1);
        emit_line(&mut out, "TITLEBLOCK", b1, b2);
        emit_line(&mut out, "TITLEBLOCK", b2, b3);
        emit_line(&mut out, "TITLEBLOCK", b3, b0);

        let tb_w = sheet_w * 0.44;
        let tb_h = sheet_h * 0.14;
        let t0 = DVec2::new(sheet_w - tb_w, 0.0);
        let t1 = DVec2::new(sheet_w, 0.0);
        let t2 = DVec2::new(sheet_w, tb_h);
        let t3 = DVec2::new(sheet_w - tb_w, tb_h);
        emit_line(&mut out, "TITLEBLOCK", t0, t1);
        emit_line(&mut out, "TITLEBLOCK", t1, t2);
        emit_line(&mut out, "TITLEBLOCK", t2, t3);
        emit_line(&mut out, "TITLEBLOCK", t3, t0);
        let tb = &ann.title_block;
        let th = (tb_h * 0.18).max(0.12);
        emit_text(
            &mut out,
            "TITLEBLOCK",
            DVec2::new(t0.x + th * 0.6, tb_h * 0.62),
            th,
            &format!("{}  [{}]", tb.part_name, tb.part_number),
        );
        emit_text(
            &mut out,
            "TITLEBLOCK",
            DVec2::new(t0.x + th * 0.6, tb_h * 0.22),
            th * 0.78,
            &format!(
                "{} | {} | MASS {} | SCALE {} | REV {} | {}",
                tb.material,
                tb.standard.short_code(),
                tb.mass_label,
                tb.scale_label,
                tb.rev,
                tb.units_label
            ),
        );
    }

    // 2. 4 Orthographic/Isometric Views + Center Marks + Dimensions
    let text_h = (max_span * 0.045).max(0.08);
    for (idx, v) in views.iter().take(4).enumerate() {
        let col = (idx % 2) as f64;
        let row = (idx / 2) as f64;
        // DXF Y points up: row 0 (TOP/FRONT) sits in upper half, row 1 (RIGHT/ISO) in lower half
        let cell_cx = cell * (0.58 + col);
        let cell_cy = sheet_h - cell * (0.52 + row);
        let vc = (v.bounds_min + v.bounds_max) * 0.5;
        let map = |pt: DVec2| DVec2::new(cell_cx + (pt.x - vc.x), cell_cy + (pt.y - vc.y));

        for s in &v.segments {
            let layer = match s.visibility {
                EdgeVisibility::Visible => "VISIBLE",
                EdgeVisibility::Hidden => "HIDDEN",
            };
            emit_line(&mut out, layer, map(s.start), map(s.end));
        }

        if ann.show_center_marks {
            for cm in ann.center_marks.iter().filter(|m| m.view_idx == idx) {
                let arm = (cm.radius * 1.25).max(0.25);
                let c = map(cm.center);
                emit_line(&mut out, "CENTER", c - DVec2::new(arm, 0.0), c + DVec2::new(arm, 0.0));
                emit_line(&mut out, "CENTER", c - DVec2::new(0.0, arm), c + DVec2::new(0.0, arm));
            }
        }

        let dims_iter = ann
            .auto_dims
            .iter()
            .filter(|_| ann.show_auto_dims)
            .chain(ann.user_dims.iter())
            .filter(|d| d.view_idx == idx);
        for dim in dims_iter {
            let (e1, e2, da, db, tp) = layout_linear_dim(dim.p1, dim.p2, dim.offset);
            emit_line(&mut out, "DIMENSIONS", map(dim.p1), map(e1));
            emit_line(&mut out, "DIMENSIONS", map(dim.p2), map(e2));
            emit_line(&mut out, "DIMENSIONS", map(da), map(db));
            emit_text(&mut out, "DIMENSIONS", map(tp), text_h, &dim.label);
        }

        emit_text(
            &mut out,
            "TITLEBLOCK",
            DVec2::new(cell_cx - cell * 0.42, cell_cy + cell * 0.42),
            text_h * 1.05,
            &v.view_name,
        );
    }

    let _ = writeln!(out, "0\nENDSEC\n0\nEOF");
    out
}

/// Exports a single 2D `HlrDrawing` to crisp ISO-style vector **SVG** (solid thick visible lines,
/// dashed thin hidden lines).
pub fn export_hlr_svg(drawing: &HlrDrawing, width_px: f64, height_px: f64) -> String {
    let pad = 28.0;
    let dx = (drawing.bounds_max.x - drawing.bounds_min.x).max(1e-6);
    let dy = (drawing.bounds_max.y - drawing.bounds_min.y).max(1e-6);
    let scale = ((width_px - 2.0 * pad) / dx).min((height_px - 2.0 * pad) / dy);
    let ox = 0.5 * (width_px - dx * scale) - drawing.bounds_min.x * scale;
    let oy = 0.5 * (height_px + dy * scale) + drawing.bounds_min.y * scale;

    let mut out = String::with_capacity(drawing.segments.len() * 80 + 512);
    let _ = writeln!(
        out,
        "<svg xmlns=\"http://www.w3.org/2000/svg\" width=\"{width_px:.0}\" height=\"{height_px:.0}\" viewBox=\"0 0 {width_px:.0} {height_px:.0}\">"
    );
    let _ = writeln!(out, "  <rect width=\"100%\" height=\"100%\" fill=\"#ffffff\"/>");
    let _ = writeln!(
        out,
        "  <g stroke=\"#7b8794\" stroke-width=\"0.9\" stroke-dasharray=\"5,3\" stroke-linecap=\"round\">"
    );
    for s in &drawing.segments {
        if s.visibility == EdgeVisibility::Hidden {
            let _ = writeln!(
                out,
                "    <line x1=\"{:.2}\" y1=\"{:.2}\" x2=\"{:.2}\" y2=\"{:.2}\"/>",
                ox + s.start.x * scale,
                oy - s.start.y * scale,
                ox + s.end.x * scale,
                oy - s.end.y * scale
            );
        }
    }
    let _ = writeln!(out, "  </g>");
    let _ = writeln!(
        out,
        "  <g stroke=\"#111827\" stroke-width=\"1.6\" stroke-linecap=\"round\">"
    );
    for s in &drawing.segments {
        if s.visibility == EdgeVisibility::Visible {
            let _ = writeln!(
                out,
                "    <line x1=\"{:.2}\" y1=\"{:.2}\" x2=\"{:.2}\" y2=\"{:.2}\"/>",
                ox + s.start.x * scale,
                oy - s.start.y * scale,
                ox + s.end.x * scale,
                oy - s.end.y * scale
            );
        }
    }
    let _ = writeln!(out, "  </g>");
    let _ = writeln!(
        out,
        "  <text x=\"12\" y=\"{:.1}\" font-family=\"monospace\" font-size=\"12\" fill=\"#374151\">{}</text>",
        height_px - 10.0,
        drawing.view_name
    );
    let _ = writeln!(out, "</svg>");
    out
}

/// Exports up to 4 orthographic/isometric views onto a unified 2x2 ISO/ASME engineering sheet SVG
/// sharing a single consistent global drawing scale!
pub fn export_multiview_svg(views: &[HlrDrawing], sheet_w: f64, sheet_h: f64) -> String {
    let cell_w = sheet_w * 0.5;
    let cell_h = sheet_h * 0.5;
    let pad = 32.0;

    // Shared global scale across all views so dimensions compare 1:1 across Top/Front/Right/Iso!
    let mut scale = f64::INFINITY;
    for v in views {
        let dx = (v.bounds_max.x - v.bounds_min.x).max(1e-6);
        let dy = (v.bounds_max.y - v.bounds_min.y).max(1e-6);
        scale = scale.min(((cell_w - 2.0 * pad) / dx).min((cell_h - 2.0 * pad) / dy));
    }
    if !scale.is_finite() {
        scale = 1.0;
    }

    let mut out = String::with_capacity(4096);
    let _ = writeln!(
        out,
        "<svg xmlns=\"http://www.w3.org/2000/svg\" width=\"{sheet_w:.0}\" height=\"{sheet_h:.0}\" viewBox=\"0 0 {sheet_w:.0} {sheet_h:.0}\">"
    );
    let _ = writeln!(
        out,
        "  <rect x=\"4\" y=\"4\" width=\"{:.0}\" height=\"{:.0}\" fill=\"#ffffff\" stroke=\"#111827\" stroke-width=\"1.5\"/>",
        sheet_w - 8.0,
        sheet_h - 8.0
    );

    for (idx, v) in views.iter().take(4).enumerate() {
        let col = (idx % 2) as f64;
        let row = (idx / 2) as f64;
        let cx0 = col * cell_w;
        let cy0 = row * cell_h;
        let dx = (v.bounds_max.x - v.bounds_min.x).max(1e-6);
        let dy = (v.bounds_max.y - v.bounds_min.y).max(1e-6);
        let ox = cx0 + 0.5 * (cell_w - dx * scale) - v.bounds_min.x * scale;
        let oy = cy0 + 0.5 * (cell_h + dy * scale) + v.bounds_min.y * scale;

        let _ = writeln!(
            out,
            "  <g stroke=\"#94a3b8\" stroke-width=\"0.85\" stroke-dasharray=\"5,3\">"
        );
        for s in &v.segments {
            if s.visibility == EdgeVisibility::Hidden {
                let _ = writeln!(
                    out,
                    "    <line x1=\"{:.2}\" y1=\"{:.2}\" x2=\"{:.2}\" y2=\"{:.2}\"/>",
                    ox + s.start.x * scale,
                    oy - s.start.y * scale,
                    ox + s.end.x * scale,
                    oy - s.end.y * scale
                );
            }
        }
        let _ = writeln!(out, "  </g>");
        let _ = writeln!(out, "  <g stroke=\"#0f172a\" stroke-width=\"1.5\">");
        for s in &v.segments {
            if s.visibility == EdgeVisibility::Visible {
                let _ = writeln!(
                    out,
                    "    <line x1=\"{:.2}\" y1=\"{:.2}\" x2=\"{:.2}\" y2=\"{:.2}\"/>",
                    ox + s.start.x * scale,
                    oy - s.start.y * scale,
                    ox + s.end.x * scale,
                    oy - s.end.y * scale
                );
            }
        }
        let _ = writeln!(out, "  </g>");
        let _ = writeln!(
            out,
            "  <text x=\"{:.1}\" y=\"{:.1}\" font-family=\"monospace\" font-size=\"12\" fill=\"#334155\">{}</text>",
            cx0 + 14.0,
            cy0 + cell_h - 12.0,
            v.view_name
        );
    }

    let _ = writeln!(out, "</svg>");
    out
}

/// Exports a 2D `HlrDrawing` to AutoCAD ASCII **DXF** (`VISIBLE` white continuous & `HIDDEN` dashed layers).
pub fn export_hlr_dxf(drawing: &HlrDrawing) -> String {
    let mut out = String::with_capacity(drawing.segments.len() * 64 + 256);
    let _ = writeln!(out, "0\nSECTION\n2\nHEADER\n9\n$ACADVER\n1\nAC1009\n0\nENDSEC");
    let _ = writeln!(out, "0\nSECTION\n2\nTABLES\n0\nTABLE\n2\nLAYER\n70\n2");
    let _ = writeln!(out, "0\nLAYER\n2\nVISIBLE\n70\n0\n62\n7\n6\nCONTINUOUS");
    let _ = writeln!(out, "0\nLAYER\n2\nHIDDEN\n70\n0\n62\n8\n6\nDASHED");
    let _ = writeln!(out, "0\nENDTAB\n0\nENDSEC\n0\nSECTION\n2\nENTITIES");
    for s in &drawing.segments {
        let layer = match s.visibility {
            EdgeVisibility::Visible => "VISIBLE",
            EdgeVisibility::Hidden => "HIDDEN",
        };
        let _ = writeln!(
            out,
            "0\nLINE\n8\n{layer}\n10\n{:.6}\n20\n{:.6}\n30\n0.0\n11\n{:.6}\n21\n{:.6}\n31\n0.0",
            s.start.x, s.start.y, s.end.x, s.end.y
        );
    }
    let _ = writeln!(out, "0\nENDSEC\n0\nEOF");
    out
}
