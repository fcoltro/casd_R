use std::fmt::Write as _;

use crate::pocket::{MoveKind, Toolpath};
use crate::tool::CamConfig;

/// Exports any planned 2.5D or 3-axis [`Toolpath`] to clean controller-ready **RS-274 / ISO 6983 G-Code**
/// (metric `G21`, absolute `G90`, XY plane `G17`, spindle `M03`, modal `G00`/`G01` motion, and `M30` end).
pub fn export_toolpath_gcode(toolpath: &Toolpath, cfg: CamConfig) -> String {
    let mut out = String::with_capacity(toolpath.moves.len() * 40 + 256);
    let _ = writeln!(out, "%");
    let _ = writeln!(out, "(AETHER KERNEL CAM - {})", toolpath.name);
    let _ = writeln!(
        out,
        "(TOOL R={:.3}MM | CUT={:.2}MM | EST={:.2}MIN)",
        toolpath.tool.radius(),
        toolpath.total_cut_length,
        toolpath.estimated_time_min
    );
    let _ = writeln!(out, "G90 G21 G17 G40 G49 G80");
    let _ = writeln!(out, "G00 Z{:.4}", cfg.safe_z);
    let _ = writeln!(out, "M03 S{}", cfg.spindle_rpm);

    let mut active_g: Option<&str> = None;
    let mut active_feed: Option<f64> = None;
    let mut last_x: Option<f64> = None;
    let mut last_y: Option<f64> = None;
    let mut last_z: Option<f64> = None;

    for m in &toolpath.moves {
        let g = match m.kind {
            MoveKind::Rapid => "G00",
            MoveKind::Plunge | MoveKind::LinearCut => "G01",
        };
        let mut line = String::new();
        if active_g != Some(g) {
            line.push_str(g);
            active_g = Some(g);
        }

        let mut moved = false;
        if last_x.is_none_or(|v| (v - m.target.x).abs() > 1e-5) {
            if !line.is_empty() {
                line.push(' ');
            }
            let _ = write!(line, "X{:.4}", m.target.x);
            last_x = Some(m.target.x);
            moved = true;
        }
        if last_y.is_none_or(|v| (v - m.target.y).abs() > 1e-5) {
            if !line.is_empty() {
                line.push(' ');
            }
            let _ = write!(line, "Y{:.4}", m.target.y);
            last_y = Some(m.target.y);
            moved = true;
        }
        if last_z.is_none_or(|v| (v - m.target.z).abs() > 1e-5) {
            if !line.is_empty() {
                line.push(' ');
            }
            let _ = write!(line, "Z{:.4}", m.target.z);
            last_z = Some(m.target.z);
            moved = true;
        }

        if let Some(feed) = m.feed_rate
            && g == "G01"
            && active_feed.is_none_or(|f| (f - feed).abs() > 0.1)
        {
            if !line.is_empty() {
                line.push(' ');
            }
            let _ = write!(line, "F{:.1}", feed);
            active_feed = Some(feed);
        }

        if moved {
            let _ = writeln!(out, "{line}");
        }
    }

    let _ = writeln!(out, "G00 Z{:.4}", cfg.safe_z);
    let _ = writeln!(out, "M05");
    let _ = writeln!(out, "M30");
    let _ = writeln!(out, "%");
    out
}
