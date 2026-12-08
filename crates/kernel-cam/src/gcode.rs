use std::fmt::Write as _;

use kernel_math::DVec3;

use crate::pocket::{MoveKind, Toolpath};
use crate::tool::CamConfig;

/// Target CNC machine controller post-processor dialect.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub enum PostProcessor {
    #[default]
    FanucIso,
    HaasNgc,
    Grbl,
    LinuxCnc,
}

impl PostProcessor {
    pub const ALL: [Self; 4] = [Self::FanucIso, Self::HaasNgc, Self::Grbl, Self::LinuxCnc];

    pub fn label(self) -> &'static str {
        match self {
            Self::FanucIso => "Fanuc ISO (G54/M06)",
            Self::HaasNgc => "Haas NGC (G54/G43)",
            Self::Grbl => "GRBL 1.1 (Desktop CNC)",
            Self::LinuxCnc => "LinuxCNC (RS274NGC)",
        }
    }

    pub fn short_code(self) -> &'static str {
        match self {
            Self::FanucIso => "FANUC",
            Self::HaasNgc => "HAAS",
            Self::Grbl => "GRBL",
            Self::LinuxCnc => "LINUXCNC",
        }
    }
}

/// One planned operation inside a multi-operation CNC Setup program for post-processing.
#[derive(Debug, Clone, Copy)]
pub struct SetupOperationProgram<'a> {
    pub tool_number: u32,
    pub tool_label: &'a str,
    pub toolpath: &'a Toolpath,
    pub cfg: CamConfig,
    pub use_coolant: bool,
}

/// Exports a complete **Multi-Operation CNC Setup Program** translated into the active
/// **WCS Origin** (`wcs_origin`, e.g. `G54`) with controller-specific post-processor dialect
/// (`FanucIso`, `HaasNgc`, `Grbl`, `LinuxCnc`), automatic tool changes (`T{n} M06`),
/// tool-length compensation (`G43 H{n}`), flood coolant (`M08`/`M09`), and modal `G00`/`G01` motion.
pub fn export_multi_op_setup_gcode(
    setup_name: &str,
    wcs_origin: DVec3,
    wcs_code: &str,
    post: PostProcessor,
    ops: &[SetupOperationProgram<'_>],
) -> String {
    let total_moves: usize = ops.iter().map(|o| o.toolpath.moves.len()).sum();
    let total_min: f64 = ops.iter().map(|o| o.toolpath.estimated_time_min).sum();
    let mut out = String::with_capacity(total_moves * 38 + 512);

    if post != PostProcessor::Grbl {
        let _ = writeln!(out, "%");
    }
    if post == PostProcessor::HaasNgc || post == PostProcessor::FanucIso {
        let _ = writeln!(out, "O1001 ({})", setup_name.to_uppercase());
    } else {
        let _ = writeln!(out, "(AETHER CAM SETUP: {})", setup_name);
    }
    let _ = writeln!(
        out,
        "(POST: {} | WCS: {} @ [{:.3}, {:.3}, {:.3}] | OPS: {} | EST: {:.2} MIN)",
        post.short_code(),
        wcs_code,
        wcs_origin.x,
        wcs_origin.y,
        wcs_origin.z,
        ops.len(),
        total_min
    );

    match post {
        PostProcessor::Grbl => {
            let _ = writeln!(out, "G90 G21 G17 G94");
            let _ = writeln!(out, "{wcs_code}");
        }
        PostProcessor::LinuxCnc => {
            let _ = writeln!(out, "G90 G21 G17 G40 G49 G80 G64 P0.05");
            let _ = writeln!(out, "{wcs_code}");
        }
        PostProcessor::FanucIso | PostProcessor::HaasNgc => {
            let _ = writeln!(out, "G90 G21 G17 G40 G49 G80");
            let _ = writeln!(out, "{wcs_code}");
        }
    }

    let mut active_tool: Option<u32> = None;

    for (idx, op) in ops.iter().enumerate() {
        let _ = writeln!(out);
        let _ = writeln!(
            out,
            "(OP {}: {} | T{} {} | R={:.3}MM | CUT={:.2}MM)",
            idx + 1,
            op.toolpath.name,
            op.tool_number,
            op.tool_label,
            op.toolpath.tool.radius(),
            op.toolpath.total_cut_length
        );
        let safe_z_wcs = op.cfg.safe_z - wcs_origin.z;

        if active_tool != Some(op.tool_number) {
            if active_tool.is_some() {
                let _ = writeln!(out, "M09");
                let _ = writeln!(out, "M05");
            }
            if post != PostProcessor::Grbl {
                let _ = writeln!(out, "T{:02} M06", op.tool_number);
                let _ = writeln!(out, "G43 H{:02} Z{:.4}", op.tool_number, safe_z_wcs);
            } else {
                let _ = writeln!(out, "(MANUAL TOOL CHANGE: T{:02} {})", op.tool_number, op.tool_label);
                let _ = writeln!(out, "G00 Z{:.4}", safe_z_wcs);
            }
            active_tool = Some(op.tool_number);
        } else {
            let _ = writeln!(out, "G00 Z{:.4}", safe_z_wcs);
        }

        let _ = writeln!(out, "M03 S{}", op.cfg.spindle_rpm);
        if op.use_coolant && post != PostProcessor::Grbl {
            let _ = writeln!(out, "M08");
        }

        let mut active_g: Option<&str> = None;
        let mut active_feed: Option<f64> = None;
        let mut last_x: Option<f64> = None;
        let mut last_y: Option<f64> = None;
        let mut last_z: Option<f64> = None;

        for m in &op.toolpath.moves {
            let p = m.target - wcs_origin;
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
            if last_x.is_none_or(|v| (v - p.x).abs() > 1e-5) {
                if !line.is_empty() {
                    line.push(' ');
                }
                let _ = write!(line, "X{:.4}", p.x);
                last_x = Some(p.x);
                moved = true;
            }
            if last_y.is_none_or(|v| (v - p.y).abs() > 1e-5) {
                if !line.is_empty() {
                    line.push(' ');
                }
                let _ = write!(line, "Y{:.4}", p.y);
                last_y = Some(p.y);
                moved = true;
            }
            if last_z.is_none_or(|v| (v - p.z).abs() > 1e-5) {
                if !line.is_empty() {
                    line.push(' ');
                }
                let _ = write!(line, "Z{:.4}", p.z);
                last_z = Some(p.z);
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
        let _ = writeln!(out, "G00 Z{:.4}", safe_z_wcs);
    }

    let _ = writeln!(out);
    if post != PostProcessor::Grbl {
        let _ = writeln!(out, "M09");
    }
    let _ = writeln!(out, "M05");
    if post == PostProcessor::HaasNgc || post == PostProcessor::FanucIso {
        let _ = writeln!(out, "G28 G91 Z0.");
        let _ = writeln!(out, "G90");
    }
    let _ = writeln!(out, "{}", if post == PostProcessor::Grbl { "M02" } else { "M30" });
    if post != PostProcessor::Grbl {
        let _ = writeln!(out, "%");
    }
    out
}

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
