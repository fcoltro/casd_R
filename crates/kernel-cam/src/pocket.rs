use kernel_math::{DVec2, DVec3};

use crate::tool::{CamConfig, ToolGeometry};

/// Motion classification for a single CNC toolpath segment.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum MoveKind {
    /// Non-cutting rapid positioning (`G00`).
    Rapid,
    /// Vertical/ramping plunge into stock (`G01` at plunge feed rate).
    Plunge,
    /// Cutting linear interpolation (`G01` at cutting feed rate).
    LinearCut,
}

/// Single linear motion waypoint in a CNC [`Toolpath`].
#[derive(Debug, Clone, Copy)]
pub struct ToolpathMove {
    pub kind: MoveKind,
    pub target: DVec3,
    pub feed_rate: Option<f64>,
}

/// Complete planned CNC toolpath with length & machining-time telemetry.
#[derive(Debug, Clone)]
pub struct Toolpath {
    pub name: String,
    pub tool: ToolGeometry,
    pub moves: Vec<ToolpathMove>,
    pub total_cut_length: f64,
    pub total_rapid_length: f64,
    pub estimated_time_min: f64,
}

impl Toolpath {
    /// Finalizes a move sequence into a [`Toolpath`] by computing exact cut/rapid lengths and cycle time.
    pub fn from_moves(
        name: impl Into<String>,
        tool: ToolGeometry,
        moves: Vec<ToolpathMove>,
        cfg: CamConfig,
    ) -> Self {
        let mut cut_len = 0.0;
        let mut rapid_len = 0.0;
        let mut time_min = 0.0;
        const RAPID_RATE: f64 = 10_000.0;

        for w in moves.windows(2) {
            let d = (w[1].target - w[0].target).length();
            match w[1].kind {
                MoveKind::Rapid => {
                    rapid_len += d;
                    time_min += d / RAPID_RATE;
                }
                MoveKind::Plunge => {
                    cut_len += d;
                    let f = w[1].feed_rate.unwrap_or(cfg.plunge_rate_mm_min).max(1.0);
                    time_min += d / f;
                }
                MoveKind::LinearCut => {
                    cut_len += d;
                    let f = w[1].feed_rate.unwrap_or(cfg.feed_rate_mm_min).max(1.0);
                    time_min += d / f;
                }
            }
        }
        Self {
            name: name.into(),
            tool,
            moves,
            total_cut_length: cut_len,
            total_rapid_length: rapid_len,
            estimated_time_min: time_min,
        }
    }
}

/// Signed area of a 2D polygon (`> 0` for CCW).
pub fn polygon_signed_area_2d(poly: &[DVec2]) -> f64 {
    let n = poly.len();
    if n < 3 {
        return 0.0;
    }
    let mut s = 0.0;
    for i in 0..n {
        let a = poly[i];
        let b = poly[(i + 1) % n];
        s += a.x * b.y - b.x * a.y;
    }
    0.5 * s
}

/// Point-in-polygon ray-casting test for a simple 2D polygon.
pub fn point_in_polygon_2d(p: DVec2, poly: &[DVec2]) -> bool {
    let n = poly.len();
    if n < 3 {
        return false;
    }
    let mut inside = false;
    let mut j = n - 1;
    for i in 0..n {
        let pi = poly[i];
        let pj = poly[j];
        let cond = (pi.y > p.y) != (pj.y > p.y);
        if cond {
            let x_int = pj.x + (p.y - pj.y) * (pi.x - pj.x) / (pi.y - pj.y);
            if p.x < x_int {
                inside = !inside;
            }
        }
        j = i;
    }
    inside
}

/// Minimum Euclidean distance from 2D point `p` to a closed polygon boundary.
fn dist_to_polygon_boundary(p: DVec2, poly: &[DVec2]) -> f64 {
    let n = poly.len();
    let mut best = f64::INFINITY;
    for i in 0..n {
        let a = poly[i];
        let b = poly[(i + 1) % n];
        let ab = b - a;
        let l2 = ab.length_squared();
        let d = if l2 < 1e-24 {
            (p - a).length()
        } else {
            let t = ((p - a).dot(ab) / l2).clamp(0.0, 1.0);
            (p - (a + ab * t)).length()
        };
        best = best.min(d);
    }
    best
}

/// Computes an exact mitered inward (`dist > 0`) or outward (`dist < 0`) offset polygon of a CCW
/// 2D polygon, rejecting inverted/collapsed offset loops cleanly.
pub fn offset_polygon_2d(poly_ccw: &[DVec2], inward_dist: f64) -> Option<Vec<DVec2>> {
    let n = poly_ccw.len();
    if n < 3 {
        return None;
    }
    let mut poly = poly_ccw.to_vec();
    if polygon_signed_area_2d(&poly) < 0.0 {
        poly.reverse();
    }

    // Offset every edge along its inward unit normal `(-dy, dx)`
    let mut lines: Vec<(DVec2, DVec2)> = Vec::with_capacity(n);
    for i in 0..n {
        let a = poly[i];
        let b = poly[(i + 1) % n];
        let e = b - a;
        let len = e.length();
        if len < 1e-12 {
            continue;
        }
        let dir = e / len;
        let inward_n = DVec2::new(-dir.y, dir.x);
        lines.push((a + inward_n * inward_dist, dir));
    }
    let m = lines.len();
    if m < 3 {
        return None;
    }

    // Intersect consecutive offset edge lines
    let mut out = Vec::with_capacity(m);
    for i in 0..m {
        let (p0, d0) = lines[(i + m - 1) % m];
        let (p1, d1) = lines[i];
        let cross = d0.x * d1.y - d0.y * d1.x;
        let pt = if cross.abs() < 1e-9 {
            p1
        } else {
            let diff = p1 - p0;
            let t = (diff.x * d1.y - diff.y * d1.x) / cross;
            p0 + d0 * t
        };
        out.push(pt);
    }

    // Reject if offset collapsed or inverted any original edge direction (bowtie / self-overlap)
    let area = polygon_signed_area_2d(&out);
    if area <= 1e-6 {
        return None;
    }
    if inward_dist > 0.0 {
        for i in 0..m {
            let orig_dir = lines[i].1;
            let new_edge = out[(i + 1) % m] - out[i];
            if new_edge.dot(orig_dir) <= 1e-6 {
                return None;
            }
        }
        // Verify centroid remains strictly inside original polygon with clearance
        let cen = out.iter().copied().fold(DVec2::new(0.0, 0.0), |a, b| a + b) / (out.len() as f64);
        if !point_in_polygon_2d(cen, &poly) {
            return None;
        }
    }

    Some(out)
}

/// Generates a multi-depth **2.5D Concentric Offset Pocket Clearing Toolpath** inside `outer_ccw`
/// from `z_top` down to `z_bottom`, stepping inward by `cfg.stepover` and avoiding any optional
/// interior `islands_ccw` expanded by `tool.radius()`.
pub fn generate_25d_pocket_toolpath(
    name: impl Into<String>,
    outer_ccw: &[DVec2],
    islands_ccw: &[Vec<DVec2>],
    z_top: f64,
    z_bottom: f64,
    tool: ToolGeometry,
    cfg: CamConfig,
) -> Toolpath {
    let mut moves = Vec::new();
    let r = tool.radius();
    let stepover = cfg.stepover.clamp(0.1 * r, 1.9 * r);
    let stepdown = cfg.stepdown.max(0.05);
    let depth = (z_top - z_bottom).max(0.0);
    if depth <= 1e-9 || outer_ccw.len() < 3 {
        return Toolpath::from_moves(name, tool, moves, cfg);
    }

    // Build concentric inward offset rings at a single Z level
    let mut rings: Vec<Vec<DVec2>> = Vec::new();
    let mut cur_offset = r;
    for _ in 0..256 {
        let Some(ring) = offset_polygon_2d(outer_ccw, cur_offset) else {
            break;
        };
        rings.push(ring);
        cur_offset += stepover;
    }
    if rings.is_empty() {
        return Toolpath::from_moves(name, tool, moves, cfg);
    }

    let z_passes = (depth / stepdown).ceil().max(1.0) as usize;
    moves.push(ToolpathMove {
        kind: MoveKind::Rapid,
        target: DVec3::new(rings[0][0].x, rings[0][0].y, cfg.safe_z),
        feed_rate: None,
    });

    let point_hits_island = |p: DVec2| -> bool {
        islands_ccw.iter().any(|isl| {
            point_in_polygon_2d(p, isl) || dist_to_polygon_boundary(p, isl) < r - 1e-4
        })
    };

    for pass in 1..=z_passes {
        let z = (z_top - (pass as f64) * stepdown).max(z_bottom);
        for ring in &rings {
            // Skip rings completely inside an island keep-out zone
            if ring.iter().all(|&p| point_hits_island(p)) {
                continue;
            }
            let start = ring[0];
            moves.push(ToolpathMove {
                kind: MoveKind::Rapid,
                target: DVec3::new(start.x, start.y, cfg.rapid_clearance_z.max(z_top + 1.0)),
                feed_rate: None,
            });
            moves.push(ToolpathMove {
                kind: MoveKind::Plunge,
                target: DVec3::new(start.x, start.y, z),
                feed_rate: Some(cfg.plunge_rate_mm_min),
            });

            let mut cutting = true;
            for i in 1..=ring.len() {
                let pt = ring[i % ring.len()];
                if point_hits_island(pt) {
                    if cutting {
                        moves.push(ToolpathMove {
                            kind: MoveKind::Rapid,
                            target: DVec3::new(
                                moves.last().unwrap().target.x,
                                moves.last().unwrap().target.y,
                                cfg.rapid_clearance_z.max(z_top + 1.0),
                            ),
                            feed_rate: None,
                        });
                        cutting = false;
                    }
                    continue;
                }
                if !cutting {
                    moves.push(ToolpathMove {
                        kind: MoveKind::Rapid,
                        target: DVec3::new(pt.x, pt.y, cfg.rapid_clearance_z.max(z_top + 1.0)),
                        feed_rate: None,
                    });
                    moves.push(ToolpathMove {
                        kind: MoveKind::Plunge,
                        target: DVec3::new(pt.x, pt.y, z),
                        feed_rate: Some(cfg.plunge_rate_mm_min),
                    });
                    cutting = true;
                } else {
                    moves.push(ToolpathMove {
                        kind: MoveKind::LinearCut,
                        target: DVec3::new(pt.x, pt.y, z),
                        feed_rate: Some(cfg.feed_rate_mm_min),
                    });
                }
            }
            // Retract cleanly after each closed offset loop
            let last_xy = moves.last().unwrap().target;
            moves.push(ToolpathMove {
                kind: MoveKind::Rapid,
                target: DVec3::new(last_xy.x, last_xy.y, cfg.rapid_clearance_z.max(z_top + 1.0)),
                feed_rate: None,
            });
        }
    }

    let end_xy = moves.last().unwrap().target;
    moves.push(ToolpathMove {
        kind: MoveKind::Rapid,
        target: DVec3::new(end_xy.x, end_xy.y, cfg.safe_z),
        feed_rate: None,
    });

    Toolpath::from_moves(name, tool, moves, cfg)
}

/// Generates a multi-depth **2.5D Profile Contour Toolpath** around `contour_ccw` (either
/// `outside = true` to machine an outer perimeter, or `outside = false` for an internal cutout).
pub fn generate_25d_profile_contour(
    name: impl Into<String>,
    contour_ccw: &[DVec2],
    z_top: f64,
    z_bottom: f64,
    outside: bool,
    tool: ToolGeometry,
    cfg: CamConfig,
) -> Toolpath {
    let offset = if outside {
        -tool.radius()
    } else {
        tool.radius()
    };
    let Some(path) = offset_polygon_2d(contour_ccw, offset) else {
        return Toolpath::from_moves(name, tool, Vec::new(), cfg);
    };
    let depth = (z_top - z_bottom).max(0.0);
    let z_passes = (depth / cfg.stepdown.max(0.05)).ceil().max(1.0) as usize;

    let mut moves = Vec::new();
    let p0 = path[0];
    moves.push(ToolpathMove {
        kind: MoveKind::Rapid,
        target: DVec3::new(p0.x, p0.y, cfg.safe_z),
        feed_rate: None,
    });
    moves.push(ToolpathMove {
        kind: MoveKind::Rapid,
        target: DVec3::new(p0.x, p0.y, cfg.rapid_clearance_z.max(z_top + 1.0)),
        feed_rate: None,
    });

    for pass in 1..=z_passes {
        let z = (z_top - (pass as f64) * cfg.stepdown.max(0.05)).max(z_bottom);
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
    }

    moves.push(ToolpathMove {
        kind: MoveKind::Rapid,
        target: DVec3::new(p0.x, p0.y, cfg.safe_z),
        feed_rate: None,
    });
    Toolpath::from_moves(name, tool, moves, cfg)
}

/// Generates a multi-hole **Peck Drilling Toolpath** (`G83`-style chip-breaking peck cycle
/// expanded into explicit verified `G00`/`G01` plunges and retracts for universal simulation
/// and post-processing across Fanuc, Haas, GRBL, and LinuxCNC).
pub fn generate_peck_drilling_toolpath(
    name: impl Into<String>,
    holes_xy: &[DVec2],
    z_top: f64,
    z_bottom: f64,
    peck_depth: f64,
    tool: ToolGeometry,
    cfg: CamConfig,
) -> Toolpath {
    let mut moves = Vec::new();
    if holes_xy.is_empty() || z_top <= z_bottom + 1e-6 {
        return Toolpath::from_moves(name, tool, moves, cfg);
    }
    let retract_z = cfg.rapid_clearance_z.max(z_top + 1.0);
    let safe_z = cfg.safe_z.max(retract_z + 1.0);
    let peck = peck_depth.max(0.1);

    for &h in holes_xy {
        moves.push(ToolpathMove {
            kind: MoveKind::Rapid,
            target: DVec3::new(h.x, h.y, safe_z),
            feed_rate: None,
        });
        moves.push(ToolpathMove {
            kind: MoveKind::Rapid,
            target: DVec3::new(h.x, h.y, retract_z),
            feed_rate: None,
        });
        let mut cur_z = z_top;
        while cur_z > z_bottom + 1e-6 {
            cur_z = (cur_z - peck).max(z_bottom);
            moves.push(ToolpathMove {
                kind: MoveKind::Plunge,
                target: DVec3::new(h.x, h.y, cur_z),
                feed_rate: Some(cfg.plunge_rate_mm_min),
            });
            moves.push(ToolpathMove {
                kind: MoveKind::Rapid,
                target: DVec3::new(h.x, h.y, retract_z),
                feed_rate: None,
            });
        }
        moves.push(ToolpathMove {
            kind: MoveKind::Rapid,
            target: DVec3::new(h.x, h.y, safe_z),
            feed_rate: None,
        });
    }
    Toolpath::from_moves(name, tool, moves, cfg)
}

/// Generates a bidirectional zig-zag **Face Milling Toolpath** clearing the top stock surface
/// `[min_xy, max_xy]` from `z_top` down to `z_target` in `cfg.stepdown` passes.
pub fn generate_face_milling_toolpath(
    name: impl Into<String>,
    min_xy: DVec2,
    max_xy: DVec2,
    z_top: f64,
    z_target: f64,
    tool: ToolGeometry,
    cfg: CamConfig,
) -> Toolpath {
    let mut moves = Vec::new();
    let r = tool.radius().max(0.05);
    let stepover = cfg.stepover.clamp(r * 0.25, r * 1.85);
    let lead = r * 1.15;
    let x0 = min_xy.x - lead;
    let x1 = max_xy.x + lead;
    let y_min = min_xy.y;
    let y_max = max_xy.y;
    if y_max <= y_min + 1e-6 || x1 <= x0 + 1e-6 {
        return Toolpath::from_moves(name, tool, moves, cfg);
    }

    let depth = (z_top - z_target).max(0.0);
    let z_passes = (depth / cfg.stepdown.max(0.05)).ceil().max(1.0) as usize;
    let safe_z = cfg.safe_z.max(z_top + 2.0);
    let clear_z = cfg.rapid_clearance_z.max(z_top + 1.0);

    for pass in 1..=z_passes {
        let z = (z_top - (pass as f64) * cfg.stepdown.max(0.05)).max(z_target);
        let mut y = y_min;
        let mut forward = true;
        let mut first_lane = true;
        loop {
            let (xs, xe) = if forward { (x0, x1) } else { (x1, x0) };
            if first_lane {
                moves.push(ToolpathMove {
                    kind: MoveKind::Rapid,
                    target: DVec3::new(xs, y, safe_z),
                    feed_rate: None,
                });
                moves.push(ToolpathMove {
                    kind: MoveKind::Rapid,
                    target: DVec3::new(xs, y, clear_z),
                    feed_rate: None,
                });
                moves.push(ToolpathMove {
                    kind: MoveKind::Plunge,
                    target: DVec3::new(xs, y, z),
                    feed_rate: Some(cfg.plunge_rate_mm_min),
                });
                first_lane = false;
            } else {
                moves.push(ToolpathMove {
                    kind: MoveKind::LinearCut,
                    target: DVec3::new(xs, y, z),
                    feed_rate: Some(cfg.feed_rate_mm_min),
                });
            }
            moves.push(ToolpathMove {
                kind: MoveKind::LinearCut,
                target: DVec3::new(xe, y, z),
                feed_rate: Some(cfg.feed_rate_mm_min),
            });
            if y >= y_max - 1e-6 {
                break;
            }
            y = (y + stepover).min(y_max);
            forward = !forward;
        }
        if let Some(last) = moves.last().copied() {
            moves.push(ToolpathMove {
                kind: MoveKind::Rapid,
                target: DVec3::new(last.target.x, last.target.y, safe_z),
                feed_rate: None,
            });
        }
    }
    Toolpath::from_moves(name, tool, moves, cfg)
}
