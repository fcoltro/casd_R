use kernel_brep::{BRep, SolidId, TrimmedBRep, TrimmedSolid, tessellate_trimmed_solid};
use kernel_math::DVec3;

use crate::pocket::{MoveKind, Toolpath, ToolpathMove};
use crate::tool::{CamConfig, ToolGeometry, stepover_for_scallop_height};

/// Verification report produced by [`verify_toolpath_gouge_free`].
#[derive(Debug, Clone, Copy)]
pub struct GougeCheckReport {
    pub sample_count: usize,
    pub gouge_count: usize,
    pub max_gouge_depth: f64,
    pub min_clearance: f64,
    pub is_gouge_free: bool,
}

#[derive(Debug, Clone, Copy)]
struct Box2 {
    min_x: f64,
    min_y: f64,
    max_x: f64,
    max_y: f64,
}

impl Box2 {
    fn from_tri(t: [DVec3; 3]) -> Self {
        Self {
            min_x: t[0].x.min(t[1].x).min(t[2].x),
            min_y: t[0].y.min(t[1].y).min(t[2].y),
            max_x: t[0].x.max(t[1].x).max(t[2].x),
            max_y: t[0].y.max(t[1].y).max(t[2].y),
        }
    }

    fn union(self, other: Self) -> Self {
        Self {
            min_x: self.min_x.min(other.min_x),
            min_y: self.min_y.min(other.min_y),
            max_x: self.max_x.max(other.max_x),
            max_y: self.max_y.max(other.max_y),
        }
    }

    fn overlaps_disk(&self, cx: f64, cy: f64, r: f64) -> bool {
        cx + r >= self.min_x - 1e-12
            && cx - r <= self.max_x + 1e-12
            && cy + r >= self.min_y - 1e-12
            && cy - r <= self.max_y + 1e-12
    }
}

#[derive(Debug, Clone, Copy)]
struct Tri2Prim {
    verts: [DVec3; 3],
    bounds: Box2,
    cx: f64,
    cy: f64,
    max_z: f64,
}

#[derive(Debug)]
enum Bvh2Node {
    Leaf {
        bounds: Box2,
        max_z: f64,
        start: usize,
        count: usize,
    },
    Internal {
        bounds: Box2,
        max_z: f64,
        left: Box<Bvh2Node>,
        right: Box<Bvh2Node>,
    },
}

struct DropCutterBvh {
    prims: Vec<Tri2Prim>,
    root: Option<Bvh2Node>,
    bounds: Box2,
}

impl DropCutterBvh {
    fn build(positions: &[DVec3], triangles: &[[u32; 3]]) -> Self {
        let mut prims = Vec::with_capacity(triangles.len());
        let mut global = Box2 {
            min_x: f64::INFINITY,
            min_y: f64::INFINITY,
            max_x: f64::NEG_INFINITY,
            max_y: f64::NEG_INFINITY,
        };
        for &[a, b, c] in triangles {
            let (ia, ib, ic) = (a as usize, b as usize, c as usize);
            if ia >= positions.len() || ib >= positions.len() || ic >= positions.len() {
                continue;
            }
            let verts = [positions[ia], positions[ib], positions[ic]];
            let bounds = Box2::from_tri(verts);
            global = global.union(bounds);
            let max_z = verts[0].z.max(verts[1].z).max(verts[2].z);
            prims.push(Tri2Prim {
                verts,
                bounds,
                cx: 0.5 * (bounds.min_x + bounds.max_x),
                cy: 0.5 * (bounds.min_y + bounds.max_y),
                max_z,
            });
        }
        let n = prims.len();
        let root = if n == 0 {
            None
        } else {
            Some(Self::build_node(&mut prims, 0, n))
        };
        Self {
            prims,
            root,
            bounds: global,
        }
    }

    fn build_node(prims: &mut [Tri2Prim], start: usize, end: usize) -> Bvh2Node {
        let mut bounds = prims[start].bounds;
        let mut max_z = prims[start].max_z;
        let mut cmin_x = prims[start].cx;
        let mut cmax_x = prims[start].cx;
        let mut cmin_y = prims[start].cy;
        let mut cmax_y = prims[start].cy;
        for p in &prims[start + 1..end] {
            bounds = bounds.union(p.bounds);
            max_z = max_z.max(p.max_z);
            cmin_x = cmin_x.min(p.cx);
            cmax_x = cmax_x.max(p.cx);
            cmin_y = cmin_y.min(p.cy);
            cmax_y = cmax_y.max(p.cy);
        }
        let count = end - start;
        if count <= 6 {
            return Bvh2Node::Leaf {
                bounds,
                max_z,
                start,
                count,
            };
        }
        let split_x = (cmax_x - cmin_x) >= (cmax_y - cmin_y);
        let mid = start + count / 2;
        let local_mid = count / 2;
        prims[start..end].select_nth_unstable_by(local_mid, |a, b| {
            if split_x {
                a.cx.total_cmp(&b.cx)
            } else {
                a.cy.total_cmp(&b.cy)
            }
        });
        let left = Box::new(Self::build_node(prims, start, mid));
        let right = Box::new(Self::build_node(prims, mid, end));
        Bvh2Node::Internal {
            bounds,
            max_z,
            left,
            right,
        }
    }

    /// Evaluates the exact highest gouge-free cutter tip Z at `(cx, cy)` across the entire mesh.
    fn drop_z(&self, tool: ToolGeometry, cx: f64, cy: f64, floor_z: f64) -> f64 {
        let mut best_z = floor_z;
        if let Some(root) = &self.root {
            self.query_node(root, tool, cx, cy, &mut best_z);
        }
        best_z
    }

    fn query_node(
        &self,
        node: &Bvh2Node,
        tool: ToolGeometry,
        cx: f64,
        cy: f64,
        best_z: &mut f64,
    ) {
        let r = tool.radius();
        match node {
            Bvh2Node::Leaf {
                bounds,
                max_z,
                start,
                count,
            } => {
                if *max_z <= *best_z || !bounds.overlaps_disk(cx, cy, r) {
                    return;
                }
                for p in &self.prims[*start..*start + *count] {
                    if p.max_z <= *best_z || !p.bounds.overlaps_disk(cx, cy, r) {
                        continue;
                    }
                    if let Some(z) = tool.drop_height_triangle(cx, cy, p.verts) {
                        *best_z = best_z.max(z);
                    }
                }
            }
            Bvh2Node::Internal {
                bounds,
                max_z,
                left,
                right,
            } => {
                if *max_z <= *best_z || !bounds.overlaps_disk(cx, cy, r) {
                    return;
                }
                self.query_node(left, tool, cx, cy, best_z);
                self.query_node(right, tool, cx, cy, best_z);
            }
        }
    }
    /// Recursively inserts intermediate lifted points along a linear cut `(a -> b)` whenever
    /// any interior point `(t = 0.25, 0.5, 0.75)` dips below the surface by more than `chord_tol`
    /// (eliminates chordal gouging on both curved domes AND asymmetric sharp 90° tilted ridges!).
    #[allow(clippy::too_many_arguments)]
    fn push_chord_safe_cut(
        &self,
        moves: &mut Vec<ToolpathMove>,
        tool: ToolGeometry,
        a: DVec3,
        b: DVec3,
        floor_z: f64,
        chord_tol: f64,
        feed: f64,
        depth: u8,
    ) {
        if depth > 0 && (b - a).length_squared() > 1e-8 {
            let seg_len = (b - a).length();
            let probes = (seg_len / (tool.radius() * 0.25).max(0.1))
                .ceil()
                .clamp(4.0, 12.0) as usize;
            let mut worst_excess = chord_tol;
            let mut worst_pt: Option<DVec3> = None;
            for k in 1..probes {
                let t = k as f64 / probes as f64;
                let p = a + (b - a) * t;
                let z_req = self.drop_z(tool, p.x, p.y, floor_z);
                let excess = z_req - p.z;
                if excess > worst_excess {
                    worst_excess = excess;
                    worst_pt = Some(DVec3::new(p.x, p.y, z_req));
                }
            }
            if let Some(lifted) = worst_pt {
                self.push_chord_safe_cut(moves, tool, a, lifted, floor_z, chord_tol, feed, depth - 1);
                self.push_chord_safe_cut(moves, tool, lifted, b, floor_z, chord_tol, feed, depth - 1);
                return;
            }
        }
        moves.push(ToolpathMove {
            kind: MoveKind::LinearCut,
            target: b,
            feed_rate: Some(feed),
        });
    }
}

/// Generates a **3-Axis Scallop-Controlled Parallel Surface Finishing Toolpath** over an indexed
/// triangle mesh using exact BVH-accelerated Drop-Cutter heights (`BallEndMill`, `FlatEndMill`,
/// or `BullNoseMill`) and adaptive chord-safe bisection to prevent chordal gouging on steep domes.
#[allow(clippy::too_many_arguments)]
pub fn generate_3axis_parallel_finishing(
    name: impl Into<String>,
    positions: &[DVec3],
    triangles: &[[u32; 3]],
    tool: ToolGeometry,
    stock_z_floor: f64,
    max_scallop_height: f64,
    along_sample_step: f64,
    cfg: CamConfig,
) -> Toolpath {
    let bvh = DropCutterBvh::build(positions, triangles);
    if bvh.root.is_none() {
        return Toolpath::from_moves(name, tool, Vec::new(), cfg);
    }

    let scallop_stepover = match tool {
        ToolGeometry::BallEndMill { radius, .. } => {
            stepover_for_scallop_height(radius, max_scallop_height)
        }
        ToolGeometry::BullNoseMill { corner_radius, .. } => {
            stepover_for_scallop_height(corner_radius, max_scallop_height)
        }
        ToolGeometry::FlatEndMill { radius, .. } => cfg.stepover.min(1.5 * radius),
    };
    let stepover = scallop_stepover.min(cfg.stepover).max(0.05);
    let dx = along_sample_step.max(0.05);
    let chord_tol = (max_scallop_height * 0.2).clamp(1e-3, 0.01);

    let pad = tool.radius() * 0.5;
    let x_min = bvh.bounds.min_x - pad;
    let x_max = bvh.bounds.max_x + pad;
    let y_min = bvh.bounds.min_y - pad;
    let y_max = bvh.bounds.max_y + pad;

    let nx = (((x_max - x_min) / dx).ceil() as usize + 1).max(2);
    let ny = (((y_max - y_min) / stepover).ceil() as usize + 1).max(2);

    let mut moves = Vec::with_capacity(nx * ny + 4);
    let z_first = bvh.drop_z(tool, x_min, y_min, stock_z_floor);
    let mut prev_pt = DVec3::new(x_min, y_min, z_first);
    moves.push(ToolpathMove {
        kind: MoveKind::Rapid,
        target: DVec3::new(x_min, y_min, cfg.safe_z),
        feed_rate: None,
    });
    moves.push(ToolpathMove {
        kind: MoveKind::Plunge,
        target: prev_pt,
        feed_rate: Some(cfg.plunge_rate_mm_min),
    });

    for iy in 0..ny {
        let y = y_min + (y_max - y_min) * (iy as f64) / ((ny - 1) as f64);
        let forward = iy % 2 == 0;
        for step in 0..nx {
            let ix = if forward { step } else { nx - 1 - step };
            let x = x_min + (x_max - x_min) * (ix as f64) / ((nx - 1) as f64);
            let z = bvh.drop_z(tool, x, y, stock_z_floor);
            let next_pt = DVec3::new(x, y, z);
            if (next_pt - prev_pt).length_squared() > 1e-12 {
                bvh.push_chord_safe_cut(
                    &mut moves,
                    tool,
                    prev_pt,
                    next_pt,
                    stock_z_floor,
                    chord_tol,
                    cfg.feed_rate_mm_min,
                    8,
                );
                prev_pt = next_pt;
            }
        }
    }

    let last = moves.last().unwrap().target;
    moves.push(ToolpathMove {
        kind: MoveKind::Rapid,
        target: DVec3::new(last.x, last.y, cfg.safe_z),
        feed_rate: None,
    });

    Toolpath::from_moves(name, tool, moves, cfg)
}

/// Convenience wrapper: generates a 3-axis parallel finishing toolpath directly over a [`BRep`] solid.
#[allow(clippy::too_many_arguments)]
pub fn generate_3axis_finishing_brep(
    name: impl Into<String>,
    brep: &BRep,
    solid_id: SolidId,
    tool: ToolGeometry,
    stock_z_floor: f64,
    max_scallop_height: f64,
    along_sample_step: f64,
    cfg: CamConfig,
) -> Toolpath {
    let (positions, _, triangles) = brep.tessellate_solid(solid_id);
    generate_3axis_parallel_finishing(
        name,
        &positions,
        &triangles,
        tool,
        stock_z_floor,
        max_scallop_height,
        along_sample_step,
        cfg,
    )
}

/// Convenience wrapper: generates a 3-axis parallel finishing toolpath directly over a curved [`TrimmedSolid`].
#[allow(clippy::too_many_arguments)]
pub fn generate_3axis_finishing_trimmed(
    name: impl Into<String>,
    tbrep: &TrimmedBRep,
    solid: &TrimmedSolid,
    nu: usize,
    nv: usize,
    tool: ToolGeometry,
    stock_z_floor: f64,
    max_scallop_height: f64,
    along_sample_step: f64,
    cfg: CamConfig,
) -> Toolpath {
    let mesh = tessellate_trimmed_solid(tbrep, solid, nu, nv);
    generate_3axis_parallel_finishing(
        name,
        &mesh.positions,
        &mesh.triangles,
        tool,
        stock_z_floor,
        max_scallop_height,
        along_sample_step,
        cfg,
    )
}

/// Independently verifies that every cutting & plunging move in `toolpath` stays gouge-free
/// against the part mesh `(positions, triangles)` within `tolerance` via BVH drop-cutter checks.
pub fn verify_toolpath_gouge_free(
    positions: &[DVec3],
    triangles: &[[u32; 3]],
    toolpath: &Toolpath,
    tolerance: f64,
) -> GougeCheckReport {
    let bvh = DropCutterBvh::build(positions, triangles);
    let mut sample_count = 0usize;
    let mut gouge_count = 0usize;
    let mut max_gouge_depth = 0.0_f64;
    let mut min_clearance = f64::INFINITY;

    for w in toolpath.moves.windows(2) {
        if w[1].kind == MoveKind::Rapid {
            continue;
        }
        let a = w[0].target;
        let b = w[1].target;
        let seg_len = (b - a).length();
        let sub_steps = (seg_len / (toolpath.tool.radius() * 0.25).max(0.1))
            .ceil()
            .clamp(1.0, 12.0) as usize;
        for k in 0..=sub_steps {
            let t = k as f64 / sub_steps as f64;
            let p = a + (b - a) * t;
            let min_safe_z = bvh.drop_z(toolpath.tool, p.x, p.y, f64::NEG_INFINITY);
            sample_count += 1;
            if min_safe_z.is_finite() {
                let clearance = p.z - min_safe_z;
                min_clearance = min_clearance.min(clearance);
                if clearance < -tolerance {
                    gouge_count += 1;
                    max_gouge_depth = max_gouge_depth.max(-clearance);
                }
            }
        }
    }

    if !min_clearance.is_finite() {
        min_clearance = 0.0;
    }
    GougeCheckReport {
        sample_count,
        gouge_count,
        max_gouge_depth,
        min_clearance,
        is_gouge_free: gouge_count == 0,
    }
}
