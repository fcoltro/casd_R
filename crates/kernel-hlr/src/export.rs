use std::fmt::Write as _;

use crate::hlr::{EdgeVisibility, HlrDrawing};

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
