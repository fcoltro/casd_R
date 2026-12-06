use std::collections::HashMap;
use std::fmt::Write as _;

use kernel_brep::{BRep, SolidId};
use kernel_math::{DVec2, DVec3};

use crate::pocket::{MoveKind, Toolpath, ToolpathMove, offset_polygon_2d, polygon_signed_area_2d};
use crate::surface_cam::{
    GougeCheckReport, generate_3axis_parallel_finishing, verify_toolpath_gouge_free,
};
use crate::tool::{CamConfig, ToolGeometry};

/// Orthonormal tilted work-plane coordinate frame and trunnion `A`/`C` rotary angles for
/// **3+2 Indexed 5-Axis** CNC machining (`G68.2` Tilted Work Plane).
#[derive(Debug, Clone)]
pub struct IndexedOrientation {
    pub name: String,
    pub tool_axis: DVec3,
    pub u_axis: DVec3,
    pub v_axis: DVec3,
    /// Trunnion tilt angle `A` away from world `+Z` (in degrees, `[0, 180]`).
    pub tilt_a_deg: f64,
    /// Rotary table azimuth angle `C` around world `+Z` (in degrees, `[-180, 180]`).
    pub rotary_c_deg: f64,
}

impl IndexedOrientation {
    /// Builds a right-handed 3+2 indexed work frame aligned with `tool_axis`.
    pub fn from_tool_axis(name: impl Into<String>, tool_axis: DVec3) -> Self {
        let w = if tool_axis.length() > 1e-12 {
            tool_axis.normalize()
        } else {
            DVec3::Z
        };
        let ref_v = if w.z.abs() < 0.999 { DVec3::Z } else { DVec3::Y };
        let u = ref_v.cross(w).normalize();
        let v = w.cross(u).normalize();
        let tilt_a_deg = w.z.clamp(-1.0, 1.0).acos().to_degrees();
        let rotary_c_deg = if (w.x * w.x + w.y * w.y) > 1e-12 {
            w.y.atan2(w.x).to_degrees()
        } else {
            0.0
        };
        Self {
            name: name.into(),
            tool_axis: w,
            u_axis: u,
            v_axis: v,
            tilt_a_deg,
            rotary_c_deg,
        }
    }

    /// Maps a world 3D point into the tilted work-plane frame `(u, v, w)` where `+w == tool_axis`.
    #[inline]
    pub fn world_to_local(&self, p: DVec3) -> DVec3 {
        DVec3::new(p.dot(self.u_axis), p.dot(self.v_axis), p.dot(self.tool_axis))
    }

    /// Maps a point in the tilted work-plane frame `(u, v, w)` back into world 3D coordinates.
    #[inline]
    pub fn local_to_world(&self, q: DVec3) -> DVec3 {
        self.u_axis * q.x + self.v_axis * q.y + self.tool_axis * q.z
    }
}

/// Complete certified **3+2 Indexed 5-Axis** toolpath containing the tilted work-plane frame,
/// local tilted-frame cutting moves, world-space 3D waypoints, and BVH gouge certification.
#[derive(Debug, Clone)]
pub struct IndexedToolpath {
    pub orientation: IndexedOrientation,
    pub local_toolpath: Toolpath,
    pub world_moves: Vec<ToolpathMove>,
    pub gouge_report: GougeCheckReport,
}

/// Plans a gouge-checked **3+2 Indexed 5-Axis Parallel Finishing Toolpath** along an arbitrary
/// tilted `orientation.tool_axis` (e.g., 45° angled faces, side pockets, turbine blades).
#[allow(clippy::too_many_arguments)]
pub fn generate_indexed_5axis_finishing(
    name: impl Into<String>,
    positions: &[DVec3],
    triangles: &[[u32; 3]],
    orientation: IndexedOrientation,
    tool: ToolGeometry,
    local_floor_z: f64,
    max_scallop_height: f64,
    along_sample_step: f64,
    cfg: CamConfig,
) -> IndexedToolpath {
    let local_pos: Vec<DVec3> = positions
        .iter()
        .map(|&p| orientation.world_to_local(p))
        .collect();

    let max_local_z = local_pos
        .iter()
        .map(|p| p.z)
        .fold(f64::NEG_INFINITY, f64::max);
    let mut local_cfg = cfg;
    if max_local_z.is_finite() {
        local_cfg.safe_z = local_cfg.safe_z.max(max_local_z + 5.0);
    }

    let local_toolpath = generate_3axis_parallel_finishing(
        name,
        &local_pos,
        triangles,
        tool,
        local_floor_z,
        max_scallop_height,
        along_sample_step,
        local_cfg,
    );

    let gouge_report = verify_toolpath_gouge_free(&local_pos, triangles, &local_toolpath, 0.05);

    let world_moves: Vec<ToolpathMove> = local_toolpath
        .moves
        .iter()
        .map(|m| ToolpathMove {
            kind: m.kind,
            target: orientation.local_to_world(m.target),
            feed_rate: m.feed_rate,
        })
        .collect();

    IndexedToolpath {
        orientation,
        local_toolpath,
        world_moves,
        gouge_report,
    }
}

/// Exports a **3+2 Indexed 5-Axis** [`IndexedToolpath`] to controller-ready RS-274 G-code
/// with `A`/`C` trunnion rotary indexing and `G68.2` / `G53.1` / `G69` Tilted Work Plane blocks.
pub fn export_indexed_5axis_gcode(indexed: &IndexedToolpath, cfg: CamConfig) -> String {
    let mut out = String::with_capacity(indexed.local_toolpath.moves.len() * 40 + 384);
    let ori = &indexed.orientation;
    let _ = writeln!(out, "%");
    let _ = writeln!(
        out,
        "(AETHER KERNEL 3+2 INDEXED 5-AXIS - {} / {})",
        indexed.local_toolpath.name, ori.name
    );
    let _ = writeln!(out, "G90 G21 G17 G40 G49 G80");
    let _ = writeln!(out, "G00 Z{:.4}", cfg.safe_z);
    let _ = writeln!(
        out,
        "G00 A{:.3} C{:.3}",
        ori.tilt_a_deg, ori.rotary_c_deg
    );
    let _ = writeln!(
        out,
        "G68.2 X0.0000 Y0.0000 Z0.0000 I{:.3} J{:.3} K0.000",
        ori.rotary_c_deg, ori.tilt_a_deg
    );
    let _ = writeln!(out, "G53.1");
    let _ = writeln!(out, "M03 S{}", cfg.spindle_rpm);

    for m in &indexed.local_toolpath.moves {
        match m.kind {
            MoveKind::Rapid => {
                let _ = writeln!(
                    out,
                    "G00 X{:.4} Y{:.4} Z{:.4}",
                    m.target.x, m.target.y, m.target.z
                );
            }
            MoveKind::Plunge | MoveKind::LinearCut => {
                let f = m.feed_rate.unwrap_or(cfg.feed_rate_mm_min);
                let _ = writeln!(
                    out,
                    "G01 X{:.4} Y{:.4} Z{:.4} F{:.1}",
                    m.target.x, m.target.y, m.target.z, f
                );
            }
        }
    }

    let _ = writeln!(out, "G69");
    let _ = writeln!(out, "G00 Z{:.4}", cfg.safe_z);
    let _ = writeln!(out, "G00 A0.000 C0.000");
    let _ = writeln!(out, "M05");
    let _ = writeln!(out, "M30");
    let _ = writeln!(out, "%");
    out
}

/// Slices a closed mesh at horizontal height `z` and chains directed intersection segments into
/// ordered closed 2D CCW contour loops.
fn slice_mesh_horizontal_loops(
    positions: &[DVec3],
    triangles: &[[u32; 3]],
    z: f64,
) -> Vec<Vec<DVec2>> {
    const EPS_P: f64 = 1e-11;
    let mut segs: Vec<(DVec2, DVec2)> = Vec::new();

    for &[ia, ib, ic] in triangles {
        let (a, b, c) = (ia as usize, ib as usize, ic as usize);
        if a >= positions.len() || b >= positions.len() || c >= positions.len() {
            continue;
        }
        let pts = [positions[a], positions[b], positions[c]];
        let tn = (pts[1] - pts[0]).cross(pts[2] - pts[0]);
        if tn.length_squared() < 1e-24 {
            continue;
        }
        let mut d = [0.0; 3];
        for k in 0..3 {
            let raw = pts[k].z - z;
            d[k] = if raw.abs() < EPS_P { EPS_P } else { raw };
        }
        let mut cross = [DVec2::new(0.0, 0.0); 2];
        let mut cnt = 0usize;
        for e in 0..3 {
            let en = (e + 1) % 3;
            if (d[e] > 0.0 && d[en] < 0.0) || (d[e] < 0.0 && d[en] > 0.0) {
                let t = d[e] / (d[e] - d[en]);
                let p = pts[e] + (pts[en] - pts[e]) * t;
                if cnt < 2 {
                    cross[cnt] = DVec2::new(p.x, p.y);
                    cnt += 1;
                }
            }
        }
        if cnt == 2 {
            let seg = cross[1] - cross[0];
            if seg.length_squared() < 1e-18 {
                continue;
            }
            // Orient CCW using (+Z × tn) = (-tn.y, tn.x)
            let desired = DVec2::new(-tn.y, tn.x);
            if desired.dot(seg) >= 0.0 {
                segs.push((cross[0], cross[1]));
            } else {
                segs.push((cross[1], cross[0]));
            }
        }
    }

    let quant = |p: DVec2| -> (i64, i64) {
        ((p.x * 1e4).round() as i64, (p.y * 1e4).round() as i64)
    };
    let mut start_map: HashMap<(i64, i64), Vec<usize>> = HashMap::new();
    for (idx, &(s, _)) in segs.iter().enumerate() {
        start_map.entry(quant(s)).or_default().push(idx);
    }

    let mut used = vec![false; segs.len()];
    let mut loops = Vec::new();
    for seed in 0..segs.len() {
        if used[seed] {
            continue;
        }
        used[seed] = true;
        let (p0, mut cur) = segs[seed];
        let mut chain = vec![p0, cur];
        loop {
            if (cur - p0).length() < 5e-4 && chain.len() >= 3 {
                chain.pop();
                break;
            }
            let q = quant(cur);
            let mut next_idx = None;
            let mut best_d2 = (1e-3_f64).powi(2);
            for dx in -1..=1 {
                for dy in -1..=1 {
                    if let Some(cands) = start_map.get(&(q.0 + dx, q.1 + dy)) {
                        for &ci in cands {
                            if !used[ci] {
                                let d2 = (segs[ci].0 - cur).length_squared();
                                if d2 < best_d2 {
                                    best_d2 = d2;
                                    next_idx = Some(ci);
                                }
                            }
                        }
                    }
                }
            }
            let Some(ni) = next_idx else {
                break;
            };
            used[ni] = true;
            cur = segs[ni].1;
            chain.push(cur);
        }
        // Simplify collinear consecutive points so miter offsets are clean
        if chain.len() >= 3 {
            let mut clean = Vec::with_capacity(chain.len());
            let m = chain.len();
            for i in 0..m {
                let prev = chain[(i + m - 1) % m];
                let curr = chain[i];
                let next = chain[(i + 1) % m];
                let d1 = (curr - prev).normalize();
                let d2 = (next - curr).normalize();
                if d1.dot(d2) < 1.0 - 1e-6 {
                    clean.push(curr);
                }
            }
            if clean.len() >= 3 && polygon_signed_area_2d(&clean).abs() > 1e-5 {
                loops.push(clean);
            }
        }
    }
    loops
}

/// Generates a **Constant-Z Waterline Contour Finishing Toolpath** slicing a 3D part mesh from
/// `z_top` down to `z_bottom` at vertical intervals `stepdown`, offsetting each horizontal slice
/// contour outward by `tool.radius()` (ideal for steep drafted mold walls & vertical bosses).
#[allow(clippy::too_many_arguments)]
pub fn generate_constant_z_waterline(
    name: impl Into<String>,
    positions: &[DVec3],
    triangles: &[[u32; 3]],
    tool: ToolGeometry,
    z_top: f64,
    z_bottom: f64,
    stepdown: f64,
    cfg: CamConfig,
) -> Toolpath {
    let mut moves = Vec::new();
    let sd = stepdown.max(0.05);
    let span = (z_top - z_bottom).max(0.0);
    if span <= 1e-6 {
        return Toolpath::from_moves(name, tool, moves, cfg);
    }

    let levels = ((span / sd).ceil() as usize).max(1);
    let r = tool.radius();
    let clearance_z = cfg.rapid_clearance_z.max(z_top + 2.0);
    let mut started = false;

    for k in 0..=levels {
        let z = (z_top - (k as f64) * sd).max(z_bottom);
        // Slightly inset endpoints away from horizontal cap planes so slices hit clean side walls
        let z_sample = if k == 0 {
            (z - 1e-3).max(z_bottom)
        } else if k == levels {
            (z + 1e-3).min(z_top)
        } else {
            z
        };
        let loops = slice_mesh_horizontal_loops(positions, triangles, z_sample);
        for lp in loops {
            let signed_a = polygon_signed_area_2d(&lp);
            // Outer CCW boundary offsets outward (`-r`), inner CW hole offsets inward (`+r`)
            let offset_dist = if signed_a >= 0.0 { -r } else { r };
            let Some(path) = offset_polygon_2d(&lp, offset_dist) else {
                continue;
            };
            let p0 = path[0];
            if !started {
                moves.push(ToolpathMove {
                    kind: MoveKind::Rapid,
                    target: DVec3::new(p0.x, p0.y, cfg.safe_z.max(clearance_z)),
                    feed_rate: None,
                });
                started = true;
            }
            moves.push(ToolpathMove {
                kind: MoveKind::Rapid,
                target: DVec3::new(p0.x, p0.y, clearance_z),
                feed_rate: None,
            });
            moves.push(ToolpathMove {
                kind: MoveKind::Plunge,
                target: DVec3::new(p0.x, p0.y, z),
                feed_rate: Some(cfg.plunge_rate_mm_min),
            });
            for i in 1..=path.len() {
                let pt = path[i % path.len()];
                moves.push(ToolpathMove {
                    kind: MoveKind::LinearCut,
                    target: DVec3::new(pt.x, pt.y, z),
                    feed_rate: Some(cfg.feed_rate_mm_min),
                });
            }
            moves.push(ToolpathMove {
                kind: MoveKind::Rapid,
                target: DVec3::new(p0.x, p0.y, clearance_z),
                feed_rate: None,
            });
        }
    }

    if let Some(last) = moves.last() {
        let p = last.target;
        moves.push(ToolpathMove {
            kind: MoveKind::Rapid,
            target: DVec3::new(p.x, p.y, cfg.safe_z.max(clearance_z)),
            feed_rate: None,
        });
    }

    Toolpath::from_moves(name, tool, moves, cfg)
}

/// Convenience wrapper generating a constant-Z waterline finishing toolpath directly on a [`BRep`] solid.
#[allow(clippy::too_many_arguments)]
pub fn generate_constant_z_waterline_brep(
    name: impl Into<String>,
    brep: &BRep,
    solid_id: SolidId,
    tool: ToolGeometry,
    z_top: f64,
    z_bottom: f64,
    stepdown: f64,
    cfg: CamConfig,
) -> Toolpath {
    let (positions, _, triangles) = brep.tessellate_solid(solid_id);
    generate_constant_z_waterline(name, &positions, &triangles, tool, z_top, z_bottom, stepdown, cfg)
}
