use std::collections::{HashMap, VecDeque};

use kernel_brep::{
    BRep, BooleanOp, Face, FaceId, FeatureId, ManifoldReport, ProvenanceOp, Solid, SolidEdge,
    SolidId, SurfaceGeom, VertexId, boolean_op,
};
use kernel_geom::{Axis3, NurbsSurface, Plane};
use kernel_math::{DVec2, DVec3};

use crate::rolling_ball::{FilletError, FilletRadius};

/// Result of applying an exact bevel chamfer along one or more B-Rep solid edges.
#[derive(Debug, Clone)]
pub struct EdgeChamferResult {
    pub solid: SolidId,
    pub manifold: ManifoldReport,
    pub applied_edges: usize,
}

/// Result of applying a rolling-ball fillet along one or more B-Rep solid edges,
/// providing both the updated watertight manifold `BRep` solid AND the exact rational
/// quadratic NURBS rolling-ball fillet strip surfaces (`G1` exact circular arcs).
#[derive(Debug, Clone)]
pub struct EdgeFilletResult {
    pub solid: SolidId,
    pub manifold: ManifoldReport,
    pub exact_nurbs_fillets: Vec<NurbsSurface>,
    pub applied_edges: usize,
}

/// Intersects two 2D lines `p · n1 = c1` and `p · n2 = c2`.
fn intersect_lines_2d(n1: DVec2, c1: f64, n2: DVec2, c2: f64) -> Option<DVec2> {
    let det = n1.x * n2.y - n1.y * n2.x;
    if det.abs() < 1e-12 {
        return None;
    }
    Some(DVec2::new(
        (c1 * n2.y - n1.y * c2) / det,
        (n1.x * c2 - c1 * n2.x) / det,
    ))
}

/// Projects `p_base` along unit `axis` onto plane `(plane_pt, plane_n)`, clamping shift to `max_shift`.
fn project_to_cap_plane(
    p_base: DVec3,
    axis: DVec3,
    plane_pt: DVec3,
    plane_n: DVec3,
    max_shift: f64,
) -> DVec3 {
    let denom = axis.dot(plane_n);
    if denom.abs() < 0.20 {
        return p_base;
    }
    let t = ((plane_pt - p_base).dot(plane_n) / denom).clamp(-max_shift, max_shift);
    p_base + axis * t
}

/// Resolves the exact termination plane `(plane_pt, plane_n)` for an endpoint of a **concave**
/// edge (single edge or open chain):
/// - At an **open end** (e.g., horizontal top rim of a 4°-drafted pocket), returns the exact
///   coplanar cap face plane so the concave fillet terminates 100% flush with zero overlap or step.
/// - At a **blind end** (e.g., cavity floor or 45°-chamfered wall), returns a plane parallel to the
///   stop face tucked slightly into the solid so Boolean Union trims cleanly without wedge gaps.
#[allow(clippy::too_many_arguments)]
fn resolve_concave_end_cap_plane(
    brep: &BRep,
    solid_id: SolidId,
    endpoint: DVec3,
    dir_out: DVec3,
    n1_3: DVec3,
    n2_3: DVec3,
    u1_3: DVec3,
    u2_3: DVec3,
    edge_len: f64,
    leg: f64,
) -> Option<(DVec3, DVec3)> {
    let probe_room = (u1_3 + u2_3).normalize() * 3e-3;
    let probe_eps = (edge_len * 0.05).clamp(0.005, 0.03);
    let is_blind = brep.contains_point(solid_id, endpoint + dir_out * probe_eps + probe_room);

    let solid = brep.solids.get(solid_id)?;
    let mut best: Option<(f64, DVec3, DVec3)> = None;

    for &fid in &solid.faces {
        let Some(face) = brep.faces.get(fid) else {
            continue;
        };
        let fnrm = face.normal.normalize();
        // Exclude the two host side walls of the edge
        if fnrm.dot(n1_3).abs() > 0.96 || fnrm.dot(n2_3).abs() > 0.96 {
            continue;
        }
        let align = fnrm.dot(dir_out);
        if is_blind {
            if align > -0.25 {
                continue;
            }
        } else if align < 0.25 {
            continue;
        }
        let Some(p0) = face
            .vertices
            .first()
            .and_then(|&v| brep.vertices.get(v))
            .map(|v| v.point)
        else {
            continue;
        };
        if (endpoint - p0).dot(fnrm).abs() > 2e-3 {
            continue;
        }
        let near_vertex = face.vertices.iter().any(|&vid| {
            brep.vertices
                .get(vid)
                .is_some_and(|v| (v.point - endpoint).length_squared() < 1e-4)
        });
        if !near_vertex {
            continue;
        }
        let score = align.abs();
        if best.is_none_or(|(bs, _, _)| score > bs) {
            best = Some((score, p0, fnrm));
        }
    }

    if is_blind {
        let mut ext = (leg * 0.22).clamp(0.008, 0.055);
        if let Some((abs_align, p0, fnrm)) = best {
            if abs_align >= 0.85 {
                // Standard 90° or shallow-drafted (4°–15°) blind wall: perpendicular cap extended
                // past the draft overhang so BSP Union trims cleanly with zero oblique slivers.
                let draft_clear =
                    leg * (1.0 - abs_align * abs_align).max(0.0).sqrt() / abs_align + 0.008;
                ext = ext.max(draft_clear).min(0.09);
                return Some((endpoint + dir_out * ext, -dir_out));
            } else if abs_align >= 0.35 {
                // Oblique blind stop wall (e.g., 45° chamfered corner wall): project onto a plane
                // PARALLEL to the oblique wall tucked strictly `tuck` units inside the solid so
                // every cross-section arc point clears the 45° wall with ZERO wedge/step gap and
                // back-side vertices never poke out of a thin outer shell wall.
                let tuck = (leg * 0.18).clamp(0.012, 0.036);
                return Some((p0 - fnrm * tuck, fnrm));
            }
        }
        Some((endpoint + dir_out * ext, -dir_out))
    } else if let Some((_, p0, fnrm)) = best {
        // Open cap face (e.g., horizontal top rim of a drafted pocket): terminate 100% coplanar & flush!
        Some((p0, fnrm))
    } else {
        None
    }
}

/// Extrudes a CCW 2D polygon in `frame` from `z = z_start` to `z = z_end` into a closed `BRep` solid,
/// optionally projecting its start/end caps onto exact incident cap planes (for drafted/slanted walls)
/// and tagging each side face with its logical `surface_group`.
#[allow(clippy::too_many_arguments)]
fn build_prism_in_frame(
    brep: &mut BRep,
    frame: Axis3,
    poly_ccw: &[DVec2],
    z_start: f64,
    z_end: f64,
    start_cap: Option<(DVec3, DVec3)>,
    end_cap: Option<(DVec3, DVec3)>,
    max_cap_shift: f64,
    edge_groups: &[u64],
    feature: FeatureId,
    label: &'static str,
) -> Result<SolidId, FilletError> {
    let m = poly_ccw.len();
    if m < 3 || z_end <= z_start + 1e-9 {
        return Err(FilletError::InvalidParameter(
            "prism requires >= 3 vertices and positive height",
        ));
    }
    // Ensure strictly CCW winding in 2D
    let mut area2 = 0.0;
    for i in 0..m {
        let a = poly_ccw[i];
        let b = poly_ccw[(i + 1) % m];
        area2 += a.x * b.y - b.x * a.y;
    }
    let mut pts = poly_ccw.to_vec();
    let mut side_groups = if edge_groups.len() == m {
        edge_groups.to_vec()
    } else {
        vec![0u64; m]
    };
    if area2 < 0.0 {
        pts.reverse();
        let orig = side_groups.clone();
        for k in 0..m {
            side_groups[k] = orig[(2 * m - 2 - k) % m];
        }
    }

    let mut bot_pts: Vec<DVec3> = pts
        .iter()
        .map(|p| {
            let base = frame.to_world_point(DVec3::new(p.x, p.y, z_start));
            if let Some((cp, cn)) = start_cap {
                project_to_cap_plane(base, frame.z_axis, cp, cn, max_cap_shift)
            } else {
                base
            }
        })
        .collect();
    let mut top_pts: Vec<DVec3> = pts
        .iter()
        .map(|p| {
            let base = frame.to_world_point(DVec3::new(p.x, p.y, z_end));
            if let Some((cp, cn)) = end_cap {
                project_to_cap_plane(base, frame.z_axis, cp, cn, max_cap_shift)
            } else {
                base
            }
        })
        .collect();

    // Guard against cap crossing on ultra-short edges
    if (0..m).any(|i| (top_pts[i] - bot_pts[i]).dot(frame.z_axis) <= 1e-5) {
        bot_pts = pts
            .iter()
            .map(|p| frame.to_world_point(DVec3::new(p.x, p.y, z_start)))
            .collect();
        top_pts = pts
            .iter()
            .map(|p| frame.to_world_point(DVec3::new(p.x, p.y, z_end)))
            .collect();
    }

    let newell_of = |poly_pts: &[DVec3], fallback: DVec3| -> DVec3 {
        let mut acc = DVec3::ZERO;
        let n = poly_pts.len();
        for i in 0..n {
            let a = poly_pts[i];
            let b = poly_pts[(i + 1) % n];
            acc.x += (a.y - b.y) * (a.z + b.z);
            acc.y += (a.z - b.z) * (a.x + b.x);
            acc.z += (a.x - b.x) * (a.y + b.y);
        }
        if acc.length_squared() > 1e-16 {
            acc.normalize()
        } else {
            fallback
        }
    };
    let mut bot_pts_rev = bot_pts.clone();
    bot_pts_rev.reverse();
    let bot_n = newell_of(&bot_pts_rev, -frame.z_axis);
    let top_n = newell_of(&top_pts, frame.z_axis);

    let bot_v: Vec<_> = bot_pts.iter().map(|&p| brep.add_vertex(p)).collect();
    let top_v: Vec<_> = top_pts.iter().map(|&p| brep.add_vertex(p)).collect();

    let mut face_ids = Vec::with_capacity(m + 2);

    let mut add_face = |verts: Vec<_>, normal: DVec3, tag_label: &'static str, surface_group: u64| {
        if verts.len() < 3 || normal.length_squared() < 1e-20 {
            return;
        }
        let centroid = verts.iter().fold(DVec3::ZERO, |acc, &vid| {
            acc + brep.vertices.get(vid).unwrap().point
        }) / (verts.len() as f64);
        let n = normal.normalize();
        let Ok(pl) = Plane::from_origin_normal(centroid, n) else {
            return;
        };
        let tag = brep.provenance.record(
            feature,
            ProvenanceOp::Created,
            Vec::new(),
            None,
            tag_label,
            centroid,
            n,
        );
        let fid = brep.faces.insert(Face {
            vertices: verts,
            normal: n,
            surface: SurfaceGeom::Plane(pl),
            tag,
            surface_group,
        });
        brep.provenance.bind_face(tag, fid);
        face_ids.push(fid);
    };

    // Bottom cap (reversed winding -> exact outward cap normal)
    let mut bot_loop = bot_v.clone();
    bot_loop.reverse();
    add_face(bot_loop, bot_n, "edge_op_cap_bot", 0);
    // Top cap (CCW winding -> exact outward cap normal)
    add_face(top_v.clone(), top_n, "edge_op_cap_top", 0);

    // Side walls
    for i in 0..m {
        let j = (i + 1) % m;
        let pa = brep.vertices.get(bot_v[i]).unwrap().point;
        let pb = brep.vertices.get(bot_v[j]).unwrap().point;
        let pc = brep.vertices.get(top_v[j]).unwrap().point;
        let side_n = (pb - pa).cross(pc - pa);
        if side_n.length_squared() < 1e-20 {
            continue;
        }
        add_face(
            vec![bot_v[i], bot_v[j], top_v[j], top_v[i]],
            side_n,
            label,
            side_groups[i],
        );
    }

    Ok(brep.solids.insert(Solid { faces: face_ids }))
}

/// Builds the exact orthonormal cross-section frame for a `SolidEdge` and computes the
/// projected 2D face normals `(n1_2d, n2_2d)` and inward face tangents `(u1_2d, u2_2d)`.
struct EdgeLocalGeometry {
    frame: Axis3,
    n1: DVec2,
    n2: DVec2,
    u1: DVec2,
    u2: DVec2,
    theta: f64,
    z_start: f64,
    z_end: f64,
}

fn compute_edge_local_geometry(
    brep: &BRep,
    solid_id: SolidId,
    edge: &SolidEdge,
    leg_dist: f64,
) -> Result<EdgeLocalGeometry, FilletError> {
    if edge.length < 1e-7 || leg_dist <= 1e-7 {
        return Err(FilletError::InvalidParameter(
            "edge length and bevel distance must be positive",
        ));
    }
    let e_axis = (edge.end - edge.start) / edge.length;
    let n1_3 = edge.normal_a.normalize();
    let n2_3 = edge.normal_b.normalize();
    let u1_3 = n1_3.cross(e_axis).normalize();
    let u2_3 = e_axis.cross(n2_3).normalize();

    let x_ax = u1_3;
    let y_ax = e_axis.cross(x_ax).normalize();
    let frame = Axis3 {
        origin: edge.start,
        x_axis: x_ax,
        y_axis: y_ax,
        z_axis: e_axis,
    };

    let proj2 = |v: DVec3| DVec2::new(v.dot(x_ax), v.dot(y_ax));
    let n1 = proj2(n1_3).normalize();
    let n2 = proj2(n2_3).normalize();
    let u1 = proj2(u1_3).normalize();
    let u2 = proj2(u2_3).normalize();
    let theta = n1.dot(n2).clamp(-1.0, 1.0).acos();
    if !(0.02..=(std::f64::consts::PI - 0.02)).contains(&theta) {
        return Err(FilletError::InvalidParameter(
            "dihedral angle too close to 0° or 180°",
        ));
    }

    // Decide cleanly whether to extend cutter past open corners (including already-filleted corners!)
    // without gouging true blind interior corners (e.g., a boss rising from a wider base plate).
    let (z_start, z_end) = if edge.is_convex {
        let probe_in = (u1_3 + u2_3).normalize() * 2e-3;
        let probe_eps = (edge.length * 0.08).clamp(0.01, 0.08);
        let start_open = !brep.contains_point(solid_id, edge.start - e_axis * probe_eps + probe_in);
        let end_open = !brep.contains_point(solid_id, edge.end + e_axis * probe_eps + probe_in);
        let ext = leg_dist * 1.20 + 0.05;
        (
            if start_open { -ext } else { 0.0 },
            if end_open { edge.length + ext } else { edge.length },
        )
    } else {
        // Concave rib: stays strictly between start and end
        (0.0, edge.length)
    };

    Ok(EdgeLocalGeometry {
        frame,
        n1,
        n2,
        u1,
        u2,
        theta,
        z_start,
        z_end,
    })
}

/// Applies an exact symmetric bevel **Chamfer** of setback distance `distance` along a single
/// `SolidEdge` of a closed `BRep` solid (works on both convex outer edges and concave inner corners!).
pub fn chamfer_brep_edge(
    brep: &mut BRep,
    solid_id: SolidId,
    edge: &SolidEdge,
    distance: f64,
    feature: FeatureId,
) -> Result<EdgeChamferResult, FilletError> {
    chamfer_brep_edge_asymmetric(brep, solid_id, edge, distance, distance, feature)
}

/// Applies an exact **2-Distance Asymmetric Chamfer** (`d1` along face A, `d2` along face B)
/// along a single `SolidEdge` of a closed `BRep` solid (convex outer or concave inner edge).
pub fn chamfer_brep_edge_asymmetric(
    brep: &mut BRep,
    solid_id: SolidId,
    edge: &SolidEdge,
    d1: f64,
    d2: f64,
    feature: FeatureId,
) -> Result<EdgeChamferResult, FilletError> {
    if d1 <= 1e-7 || d2 <= 1e-7 || !d1.is_finite() || !d2.is_finite() {
        return Err(FilletError::InvalidParameter(
            "asymmetric chamfer distances d1 and d2 must be positive",
        ));
    }
    let max_d = d1.max(d2);
    let g = compute_edge_local_geometry(brep, solid_id, edge, max_d)?;
    let q1 = g.u1 * d1;
    let q2 = g.u2 * d2;

    // Bevel line normal pointing outward from the solid (for convex) or outward into air (for concave)
    let bevel_dir = (q2 - q1).normalize();
    let mut bevel_n = DVec2::new(-bevel_dir.y, bevel_dir.x);
    let bisector_out = (g.n1 + g.n2).normalize();
    if bevel_n.dot(bisector_out) < 0.0 {
        bevel_n = -bevel_n;
    }
    let bevel_c = bevel_n.dot(q1);

    let (poly, bool_op) = if edge.is_convex {
        let delta = max_d * 0.35 + 0.06;
        let p1 = intersect_lines_2d(bevel_n, bevel_c, g.n1, delta)
            .ok_or(FilletError::InvalidParameter("degenerate chamfer intersection"))?;
        let p2 = intersect_lines_2d(bevel_n, bevel_c, g.n2, delta)
            .ok_or(FilletError::InvalidParameter("degenerate chamfer intersection"))?;
        let apex = intersect_lines_2d(g.n1, delta, g.n2, delta)
            .ok_or(FilletError::InvalidParameter("degenerate chamfer apex"))?;
        (vec![p1, apex, p2], BooleanOp::Difference)
    } else {
        // Concave rib tucked slightly into both adjacent faces so Boolean Union is strictly transverse
        let tuck = (max_d * 0.08).clamp(1e-3, 0.05);
        let p1 = intersect_lines_2d(bevel_n, bevel_c, g.n1, -tuck)
            .ok_or(FilletError::InvalidParameter("degenerate concave chamfer"))?;
        let p2 = intersect_lines_2d(bevel_n, bevel_c, g.n2, -tuck)
            .ok_or(FilletError::InvalidParameter("degenerate concave chamfer"))?;
        let apex = intersect_lines_2d(g.n1, -tuck, g.n2, -tuck)
            .ok_or(FilletError::InvalidParameter("degenerate concave apex"))?;
        (vec![p1, apex, p2], BooleanOp::Union)
    };

    let (start_cap, end_cap) = if edge.is_convex {
        (None, None)
    } else {
        let e_axis = g.frame.z_axis;
        let n1_3 = edge.normal_a.normalize();
        let n2_3 = edge.normal_b.normalize();
        let u1_3 = n1_3.cross(e_axis).normalize();
        let u2_3 = e_axis.cross(n2_3).normalize();
        (
            resolve_concave_end_cap_plane(
                brep, solid_id, edge.start, -e_axis, n1_3, n2_3, u1_3, u2_3, edge.length, max_d,
            ),
            resolve_concave_end_cap_plane(
                brep, solid_id, edge.end, e_axis, n1_3, n2_3, u1_3, u2_3, edge.length, max_d,
            ),
        )
    };
    let groups = vec![0u64; poly.len()];
    let tool = build_prism_in_frame(
        brep,
        g.frame,
        &poly,
        g.z_start,
        g.z_end,
        start_cap,
        end_cap,
        max_d * 2.5 + 0.05,
        &groups,
        feature,
        "chamfer_face",
    )?;
    let new_solid = boolean_op(brep, solid_id, tool, bool_op, feature)
        .ok_or(FilletError::InvalidParameter("chamfer Boolean produced empty solid"))?;
    let manifold = brep.validate_solid(new_solid);
    Ok(EdgeChamferResult {
        solid: new_solid,
        manifold,
        applied_edges: 1,
    })
}

/// Applies a symmetric bevel **Chamfer** to a batch of edge indices on a `BRep` solid.
///
/// Automatically groups smoothly-connected edges (including across premade filleted or
/// chamfered corners) into continuous mitered chain-sweeps so curved edge chains chamfer cleanly
/// in a single watertight Boolean without facet-width overshoot!
pub fn chamfer_brep_edges(
    brep: &mut BRep,
    solid_id: SolidId,
    edge_indices: &[usize],
    distance: f64,
    feature_base: FeatureId,
) -> Result<EdgeChamferResult, FilletError> {
    chamfer_brep_edges_asymmetric(brep, solid_id, edge_indices, distance, distance, feature_base)
}

/// Applies a **2-Distance Asymmetric Chamfer** (`d1` along face A, `d2` along face B) to a batch
/// of edge indices on a `BRep` solid, with automatic mitered chain-sweep across curved loops!
pub fn chamfer_brep_edges_asymmetric(
    brep: &mut BRep,
    solid_id: SolidId,
    edge_indices: &[usize],
    d1: f64,
    d2: f64,
    feature_base: FeatureId,
) -> Result<EdgeChamferResult, FilletError> {
    if d1 <= 1e-7 || d2 <= 1e-7 || !d1.is_finite() || !d2.is_finite() {
        return Err(FilletError::InvalidParameter("chamfer distances must be positive"));
    }
    let initial_edges = brep.extract_edges(solid_id);
    let targets: Vec<SolidEdge> = edge_indices
        .iter()
        .filter_map(|&idx| initial_edges.get(idx).cloned())
        .collect();
    if targets.is_empty() {
        return Err(FilletError::InvalidParameter("no valid edge indices provided"));
    }

    let chains = extract_smooth_chains(&targets, 0.45);
    let mut cur_solid = solid_id;
    let mut applied = 0usize;
    let mut feat_off = 0u64;

    for chain in chains {
        let cur_edges = brep.extract_edges(cur_solid);
        let live_edges: Vec<SolidEdge> = chain
            .edges
            .iter()
            .filter_map(|orig| find_matching_edge_oriented(&cur_edges, orig))
            .collect();
        if live_edges.is_empty() {
            continue;
        }
        let mut trial_brep = brep.clone();
        let (new_solid, manifold, step_applied) = if live_edges.len() == 1 {
            let res = chamfer_brep_edge_asymmetric(
                &mut trial_brep,
                cur_solid,
                &live_edges[0],
                d1,
                d2,
                FeatureId(feature_base.0 + feat_off),
            )?;
            (res.solid, res.manifold, res.applied_edges)
        } else {
            let live_chain = EdgeChain {
                is_closed: chain.is_closed && live_edges.len() == chain.edges.len(),
                edges: live_edges,
            };
            let (ns, mf, _) = sweep_chain_op(
                &mut trial_brep,
                cur_solid,
                &live_chain,
                SweepProfileSpec::Chamfer { d1, d2 },
                FeatureId(feature_base.0 + feat_off),
            )?;
            (ns, mf, live_chain.edges.len())
        };
        feat_off += 1;
        if !manifold.is_closed_manifold || manifold.face_count < 4 {
            return Err(FilletError::InvalidParameter(
                "chamfer distance too large for adjacent wall — try a smaller distance",
            ));
        }
        *brep = trial_brep;
        cur_solid = new_solid;
        applied += step_applied;
    }
    if applied == 0 {
        return Err(FilletError::InvalidParameter("no matching sharp edges found"));
    }

    let manifold = brep.validate_solid(cur_solid);
    Ok(EdgeChamferResult {
        solid: cur_solid,
        manifold,
        applied_edges: applied,
    })
}

/// Builds the exact rational quadratic `NurbsSurface` of a rolling-ball fillet (constant or
/// linear variable radius `r_start -> r_end`) along `edge` with exact G1 circular cross-sections.
fn build_exact_edge_fillet_nurbs_variable(
    edge: &SolidEdge,
    g: &EdgeLocalGeometry,
    r_start: f64,
    r_end: f64,
) -> Result<NurbsSurface, FilletError> {
    let tan_half = (0.5 * g.theta).tan();
    let leg0 = r_start * tan_half;
    let leg1 = r_end * tan_half;
    let q1_0 = g.u1 * leg0;
    let q1_1 = g.u1 * leg1;
    let q2_0 = g.u2 * leg0;
    let q2_1 = g.u2 * leg1;
    let w_mid = (0.5 * g.theta).cos().max(1e-4);

    let to_3d = |p2: DVec2, z: f64| g.frame.to_world_point(DVec3::new(p2.x, p2.y, z));
    let pts = vec![
        to_3d(q1_0, 0.0),
        to_3d(q1_1, edge.length),
        to_3d(DVec2::ZERO, 0.0),
        to_3d(DVec2::ZERO, edge.length),
        to_3d(q2_0, 0.0),
        to_3d(q2_1, edge.length),
    ];
    let wts = vec![1.0, 1.0, w_mid, w_mid, 1.0, 1.0];

    NurbsSurface::new(
        2,
        1,
        vec![0.0, 0.0, 0.0, 1.0, 1.0, 1.0],
        vec![0.0, 0.0, 1.0, 1.0],
        3,
        2,
        &pts,
        &wts,
    )
    .map_err(|_| FilletError::InvalidParameter("failed to construct rational edge fillet NURBS"))
}

fn build_exact_edge_fillet_nurbs(edge: &SolidEdge, g: &EdgeLocalGeometry, radius: f64) -> Result<NurbsSurface, FilletError> {
    build_exact_edge_fillet_nurbs_variable(edge, g, radius, radius)
}

/// Samples a single cross-section polygon for an edge fillet at radius `r`, holding outer clearance
/// (`delta` for convex) or back tuck (`tuck` for concave) fixed to `fixed_clearance` so multi-station
/// variable-radius lofts stay strictly planar and watertight.
#[allow(clippy::too_many_arguments)]
fn sample_edge_fillet_cross_section_2d(
    g: &EdgeLocalGeometry,
    is_convex: bool,
    r: f64,
    n_seg: usize,
    fixed_clearance: f64,
) -> Result<Vec<DVec2>, FilletError> {
    let leg = r * (0.5 * g.theta).tan();
    let q1 = g.u1 * leg;
    let q2 = g.u2 * leg;
    let (center, r_start, r_end) = if is_convex {
        (q1 - g.n1 * r, g.n1, g.n2)
    } else {
        (q1 + g.n1 * r, -g.n1, -g.n2)
    };
    let ang_start = r_start.y.atan2(r_start.x);
    let ang_end = r_end.y.atan2(r_end.x);
    let mut da = ang_end - ang_start;
    if da > std::f64::consts::PI {
        da -= std::f64::consts::TAU;
    } else if da < -std::f64::consts::PI {
        da += std::f64::consts::TAU;
    }
    let mut arc_pts = Vec::with_capacity(n_seg + 1);
    for k in 0..=n_seg {
        let ang = ang_start + da * (k as f64) / (n_seg as f64);
        arc_pts.push(center + DVec2::new(ang.cos(), ang.sin()) * r);
    }
    arc_pts[0] = q1;
    arc_pts[n_seg] = q2;

    if is_convex {
        let delta = fixed_clearance;
        let p1_out = q1 + g.n1 * delta;
        let p2_out = q2 + g.n2 * delta;
        let apex = intersect_lines_2d(g.n1, delta, g.n2, delta)
            .ok_or(FilletError::InvalidParameter("degenerate fillet cutter apex"))?;
        let mut poly = Vec::with_capacity(n_seg + 4);
        poly.push(p1_out);
        poly.push(apex);
        poly.push(p2_out);
        for &pt in arc_pts.iter().rev() {
            poly.push(pt);
        }
        Ok(poly)
    } else {
        let tuck = fixed_clearance;
        let p1_in = q1 - g.n1 * tuck;
        let p2_in = q2 - g.n2 * tuck;
        let apex = intersect_lines_2d(g.n1, -tuck, g.n2, -tuck)
            .ok_or(FilletError::InvalidParameter("degenerate concave fillet apex"))?;
        let mut poly = Vec::with_capacity(n_seg + 4);
        poly.push(p1_in);
        poly.push(apex);
        poly.push(p2_in);
        for &pt in arc_pts.iter().rev() {
            poly.push(pt);
        }
        Ok(poly)
    }
}

/// Applies an exact constant OR linearly-varying rolling-ball **Fillet** (`FilletRadius`) along
/// a single `SolidEdge` of a closed `BRep` solid (both convex outer and concave inner edges!).
///
/// For linear `FilletRadius::Variable { start, end }`, every longitudinal rolling-ball arc strip
/// is mathematically an exact planar ruled trapezoid (`P(α, v) = r(v) * V(α) + z(v) * e_axis`),
/// yielding a watertight closed 2-manifold solid plus an exact rational `Deg 2 × Deg 1` NURBS surface.
pub fn fillet_brep_edge_variable(
    brep: &mut BRep,
    solid_id: SolidId,
    edge: &SolidEdge,
    radius: FilletRadius,
    arc_segments: usize,
    feature: FeatureId,
) -> Result<EdgeFilletResult, FilletError> {
    let r0 = radius.eval(0.0);
    let r1 = radius.eval(1.0);
    if !r0.is_finite() || !r1.is_finite() || r0 <= 1e-7 || r1 <= 1e-7 {
        return Err(FilletError::InvalidRadius);
    }
    if (r0 - r1).abs() <= 1e-9 {
        return fillet_brep_edge(brep, solid_id, edge, r0, arc_segments, feature);
    }

    let n_seg = arc_segments.clamp(6, 24);
    let max_r = r0.max(r1);
    let theta_est = edge
        .normal_a
        .normalize()
        .dot(edge.normal_b.normalize())
        .clamp(-1.0, 1.0)
        .acos();
    let max_leg_est = max_r * (0.5 * theta_est).tan();
    let g = compute_edge_local_geometry(brep, solid_id, edge, max_leg_est)?;
    let max_leg = max_r * (0.5 * g.theta).tan();

    let exact_nurbs = build_exact_edge_fillet_nurbs_variable(edge, &g, r0, r1)?;
    let fixed_clearance = if edge.is_convex {
        (max_leg * 0.25 + 0.02).clamp(0.02, 0.12)
    } else {
        (max_leg * 0.06).clamp(1e-3, 0.04)
    };

    // Build `(z, radius)` stations holding `r0` / `r1` constant past open-corner extensions
    let mut z_rad_stations: Vec<(f64, f64)> = Vec::with_capacity(4);
    if g.z_start < -1e-7 {
        z_rad_stations.push((g.z_start, r0));
    }
    z_rad_stations.push((0.0, r0));
    z_rad_stations.push((edge.length, r1));
    if g.z_end > edge.length + 1e-7 {
        z_rad_stations.push((g.z_end, r1));
    }

    let (start_cap, end_cap) = if edge.is_convex {
        (None, None)
    } else {
        let e_axis = g.frame.z_axis;
        let n1_3 = edge.normal_a.normalize();
        let n2_3 = edge.normal_b.normalize();
        let u1_3 = n1_3.cross(e_axis).normalize();
        let u2_3 = e_axis.cross(n2_3).normalize();
        (
            resolve_concave_end_cap_plane(
                brep, solid_id, edge.start, -e_axis, n1_3, n2_3, u1_3, u2_3, edge.length, max_leg,
            ),
            resolve_concave_end_cap_plane(
                brep, solid_id, edge.end, e_axis, n1_3, n2_3, u1_3, u2_3, edge.length, max_leg,
            ),
        )
    };

    let mut stations_2d: Vec<Vec<DVec2>> = Vec::with_capacity(z_rad_stations.len());
    for &(_z, rv) in &z_rad_stations {
        stations_2d.push(sample_edge_fillet_cross_section_2d(
            &g,
            edge.is_convex,
            rv,
            n_seg,
            fixed_clearance,
        )?);
    }
    let m = stations_2d[0].len();
    // Ensure strictly CCW winding across all stations (consistent sign across all radii)
    let mut area2 = 0.0;
    for i in 0..m {
        let a = stations_2d[0][i];
        let b = stations_2d[0][(i + 1) % m];
        area2 += a.x * b.y - b.x * a.y;
    }
    let fillet_group = brep.alloc_surface_group();
    let mut side_groups = vec![0u64; m];
    for grp in side_groups.iter_mut().skip(3).take(n_seg) {
        *grp = fillet_group;
    }
    if area2 < 0.0 {
        for poly in &mut stations_2d {
            poly.reverse();
        }
        let orig = side_groups.clone();
        for k in 0..m {
            side_groups[k] = orig[(2 * m - 2 - k) % m];
        }
    }

    let max_cap_shift = max_leg * 2.5 + 0.05;
    let n_st = z_rad_stations.len();
    let mut stations_3d: Vec<Vec<DVec3>> = Vec::with_capacity(n_st);
    for (si, &(zv, _)) in z_rad_stations.iter().enumerate() {
        let cap = if si == 0 {
            start_cap
        } else if si + 1 == n_st {
            end_cap
        } else {
            None
        };
        let row: Vec<DVec3> = stations_2d[si]
            .iter()
            .map(|p| {
                let base = g.frame.to_world_point(DVec3::new(p.x, p.y, zv));
                if let Some((cp, cn)) = cap {
                    project_to_cap_plane(base, g.frame.z_axis, cp, cn, max_cap_shift)
                } else {
                    base
                }
            })
            .collect();
        stations_3d.push(row);
    }

    // Guard against cap inversion on ultra-short concave edges
    if n_st == 2
        && (0..m).any(|i| (stations_3d[1][i] - stations_3d[0][i]).dot(g.frame.z_axis) <= 1e-5)
    {
        for (si, &(zv, _)) in z_rad_stations.iter().enumerate() {
            stations_3d[si] = stations_2d[si]
                .iter()
                .map(|p| g.frame.to_world_point(DVec3::new(p.x, p.y, zv)))
                .collect();
        }
    }

    let grid: Vec<Vec<VertexId>> = stations_3d
        .iter()
        .map(|row| row.iter().map(|&p| brep.add_vertex(p)).collect())
        .collect();

    let mut face_ids = Vec::with_capacity((n_st - 1) * m + 2);
    let mut add_face = |brep: &mut BRep, verts: Vec<VertexId>, tag_label: &'static str, sgroup: u64| {
        if verts.len() < 3 {
            return;
        }
        let pts: Vec<DVec3> = verts
            .iter()
            .map(|&vid| brep.vertices.get(vid).unwrap().point)
            .collect();
        let mut newell = DVec3::ZERO;
        for i in 0..pts.len() {
            let a = pts[i];
            let b = pts[(i + 1) % pts.len()];
            newell.x += (a.y - b.y) * (a.z + b.z);
            newell.y += (a.z - b.z) * (a.x + b.x);
            newell.z += (a.x - b.x) * (a.y + b.y);
        }
        if newell.length() < 1e-11 {
            return;
        }
        let n = newell.normalize();
        let centroid = pts.iter().copied().fold(DVec3::ZERO, |a, b| a + b) / (pts.len() as f64);
        let Ok(pl) = Plane::from_origin_normal(centroid, n) else {
            return;
        };
        let tag = brep.provenance.record(
            feature,
            ProvenanceOp::Created,
            Vec::new(),
            None,
            tag_label,
            centroid,
            n,
        );
        let fid = brep.faces.insert(Face {
            vertices: verts,
            normal: n,
            surface: SurfaceGeom::Plane(pl),
            tag,
            surface_group: sgroup,
        });
        brep.provenance.bind_face(tag, fid);
        face_ids.push(fid);
    };

    // Start cap (reversed winding -> outward -e_axis) & end cap (CCW -> outward +e_axis)
    let mut bot_loop = grid[0].clone();
    bot_loop.reverse();
    add_face(brep, bot_loop, "edge_op_cap_bot", 0);
    add_face(brep, grid[n_st - 1].clone(), "edge_op_cap_top", 0);

    // Side loft strips between consecutive stations (planarity-checked auto-triangulation)
    for si in 0..(n_st - 1) {
        for i in 0..m {
            let j = (i + 1) % m;
            let v0 = grid[si][i];
            let v1 = grid[si][j];
            let v2 = grid[si + 1][j];
            let v3 = grid[si + 1][i];
            let p0 = brep.vertices.get(v0).unwrap().point;
            let p1 = brep.vertices.get(v1).unwrap().point;
            let p2 = brep.vertices.get(v2).unwrap().point;
            let p3 = brep.vertices.get(v3).unwrap().point;
            let c1 = (p1 - p0).cross(p2 - p0);
            let c2 = (p2 - p0).cross(p3 - p0);
            let planar = if c1.length_squared() > 1e-18 {
                let n1 = c1.normalize();
                (p3 - p0).dot(n1).abs() < 1e-8 && c2.dot(n1) > 0.0
            } else {
                false
            };
            if planar {
                add_face(brep, vec![v0, v1, v2, v3], "fillet_face", side_groups[i]);
            } else {
                add_face(brep, vec![v0, v1, v2], "fillet_face", side_groups[i]);
                add_face(brep, vec![v0, v2, v3], "fillet_face", side_groups[i]);
            }
        }
    }

    let tool = brep.solids.insert(Solid { faces: face_ids });
    let tool_rep = brep.validate_solid(tool);
    if !tool_rep.is_closed_manifold || tool_rep.face_count < 4 {
        return Err(FilletError::InvalidParameter(
            "variable-radius fillet tool solid invalid — try smaller start/end radii",
        ));
    }
    let bool_op = if edge.is_convex {
        BooleanOp::Difference
    } else {
        BooleanOp::Union
    };
    let new_solid = boolean_op(brep, solid_id, tool, bool_op, feature)
        .ok_or(FilletError::InvalidParameter("variable fillet Boolean produced empty solid"))?;
    let manifold = brep.validate_solid(new_solid);

    Ok(EdgeFilletResult {
        solid: new_solid,
        manifold,
        exact_nurbs_fillets: vec![exact_nurbs],
        applied_edges: 1,
    })
}

/// Applies an exact rolling-ball **Fillet** of radius `radius` along a single `SolidEdge` of a
/// closed `BRep` solid (both convex outer edges and concave inner corners!), returning both the
/// watertight updated `BRep` solid (discretized with `arc_segments` tangent-exact strips) AND
/// the exact rational quadratic NURBS rolling-ball fillet surface.
pub fn fillet_brep_edge(
    brep: &mut BRep,
    solid_id: SolidId,
    edge: &SolidEdge,
    radius: f64,
    arc_segments: usize,
    feature: FeatureId,
) -> Result<EdgeFilletResult, FilletError> {
    let n_seg = arc_segments.clamp(6, 24);
    let theta_est = edge
        .normal_a
        .normalize()
        .dot(edge.normal_b.normalize())
        .clamp(-1.0, 1.0)
        .acos();
    let leg = radius * (0.5 * theta_est).tan();
    let g = compute_edge_local_geometry(brep, solid_id, edge, leg)?;
    let leg = radius * (0.5 * g.theta).tan();
    let q1 = g.u1 * leg;
    let q2 = g.u2 * leg;

    // Exact rational quadratic NURBS surface for STEP / analytical inspection
    let exact_nurbs = build_exact_edge_fillet_nurbs(edge, &g, radius)?;

    // Sample exact circular arc points from Q1 to Q2
    let (center, r_start, r_end) = if edge.is_convex {
        (q1 - g.n1 * radius, g.n1, g.n2)
    } else {
        (q1 + g.n1 * radius, -g.n1, -g.n2)
    };
    let ang_start = r_start.y.atan2(r_start.x);
    let ang_end = r_end.y.atan2(r_end.x);
    let mut da = ang_end - ang_start;
    if da > std::f64::consts::PI {
        da -= std::f64::consts::TAU;
    } else if da < -std::f64::consts::PI {
        da += std::f64::consts::TAU;
    }

    let mut arc_pts = Vec::with_capacity(n_seg + 1);
    for k in 0..=n_seg {
        let ang = ang_start + da * (k as f64) / (n_seg as f64);
        arc_pts.push(center + DVec2::new(ang.cos(), ang.sin()) * radius);
    }
    // Pin exact endpoints Q1, Q2
    arc_pts[0] = q1;
    arc_pts[n_seg] = q2;

    let (poly, bool_op) = if edge.is_convex {
        // Strictly local perpendicular outer clearance — ZERO lateral overshoot past Q1/Q2!
        let delta = (leg * 0.25 + 0.02).clamp(0.02, 0.12);
        let p1_out = q1 + g.n1 * delta;
        let p2_out = q2 + g.n2 * delta;
        let apex = intersect_lines_2d(g.n1, delta, g.n2, delta)
            .ok_or(FilletError::InvalidParameter("degenerate fillet cutter apex"))?;

        let mut poly = Vec::with_capacity(n_seg + 4);
        poly.push(p1_out);
        poly.push(apex);
        poly.push(p2_out);
        for &pt in arc_pts.iter().rev() {
            poly.push(pt);
        }
        (poly, BooleanOp::Difference)
    } else {
        // Concave fillet rib tucked strictly locally into both adjacent faces — ZERO lateral overshoot!
        let tuck = (leg * 0.06).clamp(1e-3, 0.04);
        let p1_in = q1 - g.n1 * tuck;
        let p2_in = q2 - g.n2 * tuck;
        let apex = intersect_lines_2d(g.n1, -tuck, g.n2, -tuck)
            .ok_or(FilletError::InvalidParameter("degenerate concave fillet apex"))?;

        let mut poly = Vec::with_capacity(n_seg + 4);
        poly.push(p1_in);
        poly.push(apex);
        poly.push(p2_in);
        for &pt in arc_pts.iter().rev() {
            poly.push(pt);
        }
        (poly, BooleanOp::Union)
    };

    // Tag ONLY the `n_seg` rolling-ball circular arc strips (edges `3 .. 3 + n_seg`) with one
    // shared logical `surface_group` so internal strip facets stay hidden while planar ↔ fillet
    // tangent seam edges remain crisp!
    let fillet_group = brep.alloc_surface_group();
    let mut edge_groups = vec![0u64; poly.len()];
    for grp in edge_groups.iter_mut().skip(3).take(n_seg) {
        *grp = fillet_group;
    }

    let (start_cap, end_cap) = if edge.is_convex {
        (None, None)
    } else {
        let e_axis = g.frame.z_axis;
        let n1_3 = edge.normal_a.normalize();
        let n2_3 = edge.normal_b.normalize();
        let u1_3 = n1_3.cross(e_axis).normalize();
        let u2_3 = e_axis.cross(n2_3).normalize();
        (
            resolve_concave_end_cap_plane(
                brep, solid_id, edge.start, -e_axis, n1_3, n2_3, u1_3, u2_3, edge.length, leg,
            ),
            resolve_concave_end_cap_plane(
                brep, solid_id, edge.end, e_axis, n1_3, n2_3, u1_3, u2_3, edge.length, leg,
            ),
        )
    };

    let tool = build_prism_in_frame(
        brep,
        g.frame,
        &poly,
        g.z_start,
        g.z_end,
        start_cap,
        end_cap,
        leg * 2.5 + 0.05,
        &edge_groups,
        feature,
        "fillet_face",
    )?;
    let new_solid = boolean_op(brep, solid_id, tool, bool_op, feature)
        .ok_or(FilletError::InvalidParameter("fillet Boolean produced empty solid"))?;
    let manifold = brep.validate_solid(new_solid);

    Ok(EdgeFilletResult {
        solid: new_solid,
        manifold,
        exact_nurbs_fillets: vec![exact_nurbs],
        applied_edges: 1,
    })
}

/// Applies rolling-ball **Fillet** to a batch of edge indices on a `BRep` solid.
///
/// Smoothly-connected edges (including chains wrapping around premade filleted corners or
/// closed curved loops) are swept together as a single watertight mitered rolling-ball solid
/// in one Boolean operation, eliminating per-facet overshoot and miter clashes.
pub fn fillet_brep_edges(
    brep: &mut BRep,
    solid_id: SolidId,
    edge_indices: &[usize],
    radius: f64,
    arc_segments: usize,
    feature_base: FeatureId,
) -> Result<EdgeFilletResult, FilletError> {
    fillet_brep_edges_variable(
        brep,
        solid_id,
        edge_indices,
        FilletRadius::Constant(radius),
        arc_segments,
        feature_base,
    )
}

/// Applies a constant OR variable-radius rolling-ball **Fillet** (`FilletRadius`) to a batch of
/// edge indices on a `BRep` solid.
///
/// Smoothly-connected chains (including curved loops, cylinder rims, and drilled hole rims) are
/// swept in a single watertight mitered Boolean operation:
/// - Open chains interpolate radius linearly by arc-length from `start` to `end`.
/// - Closed periodic loops apply a smooth `C^∞` cosine radius wave (`start -> end -> start`)
///   so the wrap-around seam has zero step discontinuity.
pub fn fillet_brep_edges_variable(
    brep: &mut BRep,
    solid_id: SolidId,
    edge_indices: &[usize],
    radius: FilletRadius,
    arc_segments: usize,
    feature_base: FeatureId,
) -> Result<EdgeFilletResult, FilletError> {
    let r0 = radius.eval(0.0);
    let r1 = radius.eval(1.0);
    if !r0.is_finite() || !r1.is_finite() || r0 <= 1e-7 || r1 <= 1e-7 {
        return Err(FilletError::InvalidRadius);
    }
    let n_seg = arc_segments.clamp(6, 24);
    let initial_edges = brep.extract_edges(solid_id);
    let targets: Vec<SolidEdge> = edge_indices
        .iter()
        .filter_map(|&idx| initial_edges.get(idx).cloned())
        .collect();
    if targets.is_empty() {
        return Err(FilletError::InvalidParameter("no valid edge indices provided"));
    }

    let chains = extract_smooth_chains(&targets, 0.45);
    let mut cur_solid = solid_id;
    let mut exact_nurbs = Vec::new();
    let mut applied = 0usize;
    let mut feat_off = 0u64;

    for chain in chains {
        let cur_edges = brep.extract_edges(cur_solid);
        let live_edges: Vec<SolidEdge> = chain
            .edges
            .iter()
            .filter_map(|orig| find_matching_edge_oriented(&cur_edges, orig))
            .collect();
        if live_edges.is_empty() {
            continue;
        }
        let mut trial_brep = brep.clone();
        let (new_solid, manifold, step_nurbs, step_applied) = if live_edges.len() == 1 {
            let res = fillet_brep_edge_variable(
                &mut trial_brep,
                cur_solid,
                &live_edges[0],
                radius,
                n_seg,
                FeatureId(feature_base.0 + feat_off),
            )?;
            (res.solid, res.manifold, res.exact_nurbs_fillets, res.applied_edges)
        } else {
            let live_chain = EdgeChain {
                is_closed: chain.is_closed && live_edges.len() == chain.edges.len(),
                edges: live_edges,
            };
            let (ns, mf, nurbs) = sweep_chain_op(
                &mut trial_brep,
                cur_solid,
                &live_chain,
                SweepProfileSpec::Fillet { radius, n_seg },
                FeatureId(feature_base.0 + feat_off),
            )?;
            (ns, mf, nurbs, live_chain.edges.len())
        };
        feat_off += 1;
        if !manifold.is_closed_manifold || manifold.face_count < 4 {
            return Err(FilletError::InvalidParameter(
                "fillet radius too large for adjacent wall — try a smaller radius",
            ));
        }
        *brep = trial_brep;
        cur_solid = new_solid;
        exact_nurbs.extend(step_nurbs);
        applied += step_applied;
    }
    if applied == 0 {
        return Err(FilletError::InvalidParameter("no matching sharp edges found"));
    }

    let manifold = brep.validate_solid(cur_solid);
    Ok(EdgeFilletResult {
        solid: cur_solid,
        manifold,
        exact_nurbs_fillets: exact_nurbs,
        applied_edges: applied,
    })
}

/// Expands a single picked sharp edge into its full tangent-continuous edge chain
/// (matching SolidWorks-style *Tangent Propagation* across premade fillets and smooth curves,
/// while stopping cleanly at sharp corners > ~32°).
pub fn expand_tangent_edge_chain(edges: &[SolidEdge], seed_index: usize) -> Vec<usize> {
    if seed_index >= edges.len() {
        return Vec::new();
    }
    // Tangent propagation threshold: cos(32°) ≈ 0.848 propagates smoothly across 4..20-segment
    // fillets (5°..22.5° turns) while stopping cleanly at sharp 45° chamfers and 90° corners.
    const TANGENT_COS: f64 = 0.848;
    let chains = extract_smooth_chains(edges, TANGENT_COS);
    for ch in chains {
        if ch.edges.iter().any(|e| e.edge_index == seed_index) {
            return ch.edges.into_iter().map(|e| e.edge_index).collect();
        }
    }
    vec![seed_index]
}

// ============================= Continuous Mitered Chain-Sweep Engine =============================

#[derive(Debug, Clone, Copy)]
enum SweepProfileSpec {
    Chamfer { d1: f64, d2: f64 },
    Fillet { radius: FilletRadius, n_seg: usize },
}

#[derive(Debug, Clone)]
struct EdgeChain {
    edges: Vec<SolidEdge>,
    is_closed: bool,
}

type QuantPt = (i64, i64, i64);

fn quant_pt_4(p: DVec3) -> QuantPt {
    (
        (p.x * 1e4).round() as i64,
        (p.y * 1e4).round() as i64,
        (p.z * 1e4).round() as i64,
    )
}

fn quant_pt_6(p: DVec3) -> QuantPt {
    (
        (p.x * 1e6).round() as i64,
        (p.y * 1e6).round() as i64,
        (p.z * 1e6).round() as i64,
    )
}

/// Reverses an edge's start/end orientation while swapping `(face_a, normal_a) <-> (face_b, normal_b)`
/// so `U1 = normal_a × T` and `U2 = T × normal_b` always remain strictly inward into faces A & B.
fn orient_edge_reversed(e: &SolidEdge) -> SolidEdge {
    SolidEdge {
        edge_index: e.edge_index,
        start: e.end,
        end: e.start,
        length: e.length,
        face_a: e.face_b,
        face_b: e.face_a,
        face_a_id: e.face_b_id,
        face_b_id: e.face_a_id,
        normal_a: e.normal_b,
        normal_b: e.normal_a,
        dihedral_rad: e.dihedral_rad,
        is_convex: e.is_convex,
    }
}

/// Returns `true` if oriented `next` (starting at `prev.end`) smoothly continues `prev`
/// with matching convexity, smooth tangent turn (`>= min_cos`), and consistent side face normals.
fn can_smoothly_chain(prev: &SolidEdge, next: &SolidEdge, min_cos: f64) -> bool {
    if prev.is_convex != next.is_convex || prev.length < 1e-7 || next.length < 1e-7 {
        return false;
    }
    let t_prev = (prev.end - prev.start) / prev.length;
    let t_next = (next.end - next.start) / next.length;
    if t_prev.dot(t_next) < min_cos {
        return false;
    }
    let na_dot = prev.normal_a.normalize().dot(next.normal_a.normalize());
    let nb_dot = prev.normal_b.normalize().dot(next.normal_b.normalize());
    na_dot >= 0.45 && nb_dot >= 0.45
}

/// Partitions `targets` into maximal smoothly-connected chains (open paths or closed loops).
fn extract_smooth_chains(targets: &[SolidEdge], min_cos: f64) -> Vec<EdgeChain> {
    let n = targets.len();
    let mut vert_adj: HashMap<QuantPt, Vec<usize>> = HashMap::new();
    for (i, e) in targets.iter().enumerate() {
        vert_adj.entry(quant_pt_4(e.start)).or_default().push(i);
        vert_adj.entry(quant_pt_4(e.end)).or_default().push(i);
    }

    let orient_starting_at = |e: &SolidEdge, vq: QuantPt| -> Option<SolidEdge> {
        if quant_pt_4(e.start) == vq {
            Some(e.clone())
        } else if quant_pt_4(e.end) == vq {
            Some(orient_edge_reversed(e))
        } else {
            None
        }
    };
    let orient_ending_at = |e: &SolidEdge, vq: QuantPt| -> Option<SolidEdge> {
        if quant_pt_4(e.end) == vq {
            Some(e.clone())
        } else if quant_pt_4(e.start) == vq {
            Some(orient_edge_reversed(e))
        } else {
            None
        }
    };

    let mut visited = vec![false; n];
    let mut chains = Vec::new();

    for seed in 0..n {
        if visited[seed] {
            continue;
        }
        visited[seed] = true;
        let mut deque: VecDeque<SolidEdge> = VecDeque::new();
        deque.push_back(targets[seed].clone());

        // Grow forward from `back().end`
        loop {
            let back = deque.back().unwrap().clone();
            let vq = quant_pt_4(back.end);
            let Some(inc) = vert_adj.get(&vq) else {
                break;
            };
            let mut candidates: Vec<(usize, SolidEdge)> = Vec::new();
            for &idx in inc {
                if visited[idx] {
                    continue;
                }
                if let Some(oriented) = orient_starting_at(&targets[idx], vq)
                    && can_smoothly_chain(&back, &oriented, min_cos)
                {
                    candidates.push((idx, oriented));
                }
            }
            if candidates.len() != 1 {
                break;
            }
            let (next_idx, next_edge) = candidates.pop().unwrap();
            visited[next_idx] = true;
            deque.push_back(next_edge);
        }

        // Grow backward from `front().start`
        loop {
            let front = deque.front().unwrap().clone();
            let vq = quant_pt_4(front.start);
            let Some(inc) = vert_adj.get(&vq) else {
                break;
            };
            let mut candidates: Vec<(usize, SolidEdge)> = Vec::new();
            for &idx in inc {
                if visited[idx] {
                    continue;
                }
                if let Some(oriented) = orient_ending_at(&targets[idx], vq)
                    && can_smoothly_chain(&oriented, &front, min_cos)
                {
                    candidates.push((idx, oriented));
                }
            }
            if candidates.len() != 1 {
                break;
            }
            let (prev_idx, prev_edge) = candidates.pop().unwrap();
            visited[prev_idx] = true;
            deque.push_front(prev_edge);
        }

        let edges: Vec<SolidEdge> = deque.into_iter().collect();
        let is_closed = edges.len() >= 3
            && (edges.last().unwrap().end - edges[0].start).length() < 1e-4
            && can_smoothly_chain(edges.last().unwrap(), &edges[0], min_cos);

        chains.push(EdgeChain { edges, is_closed });
    }

    chains
}

/// Estimates the minimum local turning radius across all joints in `chain` so tight curved
/// loops (e.g. small drilled hole rims or narrow rounded slots) adaptively cap outer air clearance
/// and concave back-tuck without self-intersecting across the curve center.
fn estimate_chain_min_radius(chain: &EdgeChain) -> Option<f64> {
    let k = chain.edges.len();
    if k < 2 {
        return None;
    }
    let joint_count = if chain.is_closed { k } else { k - 1 };
    let mut min_r = f64::INFINITY;
    for j in 0..joint_count {
        let e0 = &chain.edges[j];
        let e1 = &chain.edges[(j + 1) % k];
        if e0.length < 1e-7 || e1.length < 1e-7 {
            continue;
        }
        let t0 = (e0.end - e0.start) / e0.length;
        let t1 = (e1.end - e1.start) / e1.length;
        let turn = t0.dot(t1).clamp(-1.0, 1.0).acos();
        if turn > 1e-3 {
            let avg_len = 0.5 * (e0.length + e1.length);
            let r_est = avg_len / (2.0 * (0.5 * turn).sin());
            if r_est.is_finite() && r_est > 1e-5 {
                min_r = min_r.min(r_est);
            }
        }
    }
    min_r.is_finite().then_some(min_r)
}

/// Evaluates the local chain fillet radius at normalized arc-length `u in [0, 1]`.
/// Open chains interpolate linearly `start -> end`; closed periodic loops use a `C^∞` cosine wave
/// peaking at `end` halfway around the loop and returning seamlessly to `start` at the seam.
fn eval_chain_radius(spec: FilletRadius, u: f64, is_closed: bool) -> f64 {
    match spec {
        FilletRadius::Constant(r) => r,
        FilletRadius::Variable { start, end } => {
            if is_closed {
                let w = 0.5 * (1.0 - (std::f64::consts::TAU * u.clamp(0.0, 1.0)).cos());
                start + (end - start) * w
            } else {
                start + (end - start) * u.clamp(0.0, 1.0)
            }
        }
    }
}

/// Segment cross-section metadata for continuous mitered sweeping (supports constant & variable R).
struct SegmentProfile {
    tangent: DVec3,
    u1_3: DVec3,
    u2_3: DVec3,
    leg: f64,
    /// Strictly CCW 3D offset vectors at the segment's START station (`u = u_start`).
    offsets_start: Vec<DVec3>,
    /// Strictly CCW 3D offset vectors at the segment's END station (`u = u_end`).
    offsets_end: Vec<DVec3>,
    /// Marks which profile edges `m -> (m + 1) % m_pts` belong to the rolling-ball fillet arc
    /// (as opposed to buried back/tuck walls or flat chamfers).
    is_fillet_strip: Vec<bool>,
    exact_nurbs: Option<NurbsSurface>,
}

fn build_segment_profile_endpoints(
    edge: &SolidEdge,
    spec: SweepProfileSpec,
    r_start: f64,
    r_end: f64,
    min_curve_radius: Option<f64>,
) -> Result<SegmentProfile, FilletError> {
    if edge.length < 1e-7 {
        return Err(FilletError::InvalidParameter("degenerate chain edge length"));
    }
    let e_axis = (edge.end - edge.start) / edge.length;
    let n1_3 = edge.normal_a.normalize();
    let n2_3 = edge.normal_b.normalize();
    let u1_3 = n1_3.cross(e_axis).normalize();
    let u2_3 = e_axis.cross(n2_3).normalize();

    let x_ax = u1_3;
    let y_ax = e_axis.cross(x_ax).normalize();
    let frame = Axis3 {
        origin: edge.start,
        x_axis: x_ax,
        y_axis: y_ax,
        z_axis: e_axis,
    };

    let proj2 = |v: DVec3| DVec2::new(v.dot(x_ax), v.dot(y_ax));
    let n1 = proj2(n1_3).normalize();
    let n2 = proj2(n2_3).normalize();
    let u1 = proj2(u1_3).normalize();
    let u2 = proj2(u2_3).normalize();
    let theta = n1.dot(n2).clamp(-1.0, 1.0).acos();
    if !(0.02..=(std::f64::consts::PI - 0.02)).contains(&theta) {
        return Err(FilletError::InvalidParameter(
            "dihedral angle too close to 0° or 180°",
        ));
    }

    let max_leg = match spec {
        SweepProfileSpec::Chamfer { d1, d2 } => d1.max(d2),
        SweepProfileSpec::Fillet { .. } => r_start.max(r_end) * (0.5 * theta).tan(),
    };
    let ext_raw = (max_leg * 0.015).clamp(4e-4, 3e-3);
    let ext = match min_curve_radius {
        Some(mr) => ext_raw.min(mr * 0.06).max(2e-4),
        None => ext_raw,
    };
    let delta_raw = (max_leg * 0.25 + 0.02).clamp(0.02, 0.12);
    let delta = match min_curve_radius {
        Some(mr) => delta_raw.min(mr * 0.40).max(0.004),
        None => delta_raw,
    };
    let tuck_raw = (max_leg * 0.08).clamp(3e-3, 0.03);
    let tuck = match min_curve_radius {
        Some(mr) => tuck_raw.min(mr * 0.30).max(1e-3),
        None => tuck_raw,
    };

    let build_offsets_for = |r_here: f64| -> Result<Vec<DVec3>, FilletError> {
        let (q1, q2, arc_pts) = match spec {
            SweepProfileSpec::Chamfer { d1, d2 } => {
                let q1 = u1 * d1;
                let q2 = u2 * d2;
                (q1, q2, vec![q1, q2])
            }
            SweepProfileSpec::Fillet { n_seg, .. } => {
                let leg = r_here * (0.5 * theta).tan();
                let q1 = u1 * leg;
                let q2 = u2 * leg;
                let (center, rs, re) = if edge.is_convex {
                    (q1 - n1 * r_here, n1, n2)
                } else {
                    (q1 + n1 * r_here, -n1, -n2)
                };
                let ang_start = rs.y.atan2(rs.x);
                let ang_end = re.y.atan2(re.x);
                let mut da = ang_end - ang_start;
                if da > std::f64::consts::PI {
                    da -= std::f64::consts::TAU;
                } else if da < -std::f64::consts::PI {
                    da += std::f64::consts::TAU;
                }
                let mut pts = Vec::with_capacity(n_seg + 1);
                for k in 0..=n_seg {
                    let ang = ang_start + da * (k as f64) / (n_seg as f64);
                    pts.push(center + DVec2::new(ang.cos(), ang.sin()) * r_here);
                }
                pts[0] = q1;
                pts[n_seg] = q2;
                (q1, q2, pts)
            }
        };

        let mut cross_pts = arc_pts;
        let poly_2d = if edge.is_convex {
            let p_ext1 = q1 + u1 * ext + n1 * ext;
            let p_ext2 = q2 + u2 * ext + n2 * ext;
            let last_i = cross_pts.len() - 1;
            cross_pts[0] = p_ext1;
            cross_pts[last_i] = p_ext2;

            let p1_out = p_ext1 + n1 * delta;
            let p2_out = p_ext2 + n2 * delta;
            let apex = intersect_lines_2d(n1, delta + ext, n2, delta + ext)
                .ok_or(FilletError::InvalidParameter("degenerate chain convex apex"))?;
            let mut poly = Vec::with_capacity(cross_pts.len() + 3);
            poly.push(p1_out);
            poly.push(apex);
            poly.push(p2_out);
            for &pt in cross_pts.iter().rev() {
                poly.push(pt);
            }
            poly
        } else {
            let p_ext1 = q1 + u1 * ext - n1 * ext;
            let p_ext2 = q2 + u2 * ext - n2 * ext;
            let last_i = cross_pts.len() - 1;
            cross_pts[0] = p_ext1;
            cross_pts[last_i] = p_ext2;

            let p1_in = p_ext1 - n1 * tuck;
            let p2_in = p_ext2 - n2 * tuck;
            let apex = intersect_lines_2d(n1, -(tuck + ext), n2, -(tuck + ext))
                .ok_or(FilletError::InvalidParameter("degenerate chain concave apex"))?;
            let mut poly = Vec::with_capacity(cross_pts.len() + 3);
            for &pt in &cross_pts {
                poly.push(pt);
            }
            poly.push(p2_in);
            poly.push(apex);
            poly.push(p1_in);
            poly
        };
        Ok(poly_2d
            .iter()
            .map(|p| x_ax * p.x + y_ax * p.y)
            .collect())
    };

    let offsets_start = build_offsets_for(r_start)?;
    let offsets_end = if (r_end - r_start).abs() <= 1e-9 {
        offsets_start.clone()
    } else {
        build_offsets_for(r_end)?
    };

    let exact_nurbs = match spec {
        SweepProfileSpec::Fillet { .. } => {
            let g_tmp = EdgeLocalGeometry {
                frame,
                n1,
                n2,
                u1,
                u2,
                theta,
                z_start: 0.0,
                z_end: edge.length,
            };
            Some(build_exact_edge_fillet_nurbs_variable(edge, &g_tmp, r_start, r_end)?)
        }
        SweepProfileSpec::Chamfer { .. } => None,
    };

    let mut is_fillet_strip = vec![false; offsets_start.len()];
    if let SweepProfileSpec::Fillet { n_seg, .. } = spec {
        if edge.is_convex {
            for flag in is_fillet_strip.iter_mut().skip(3).take(n_seg) {
                *flag = true;
            }
        } else {
            for flag in is_fillet_strip.iter_mut().take(n_seg) {
                *flag = true;
            }
        }
    }

    Ok(SegmentProfile {
        tangent: e_axis,
        u1_3,
        u2_3,
        leg: max_leg,
        offsets_start,
        offsets_end,
        is_fillet_strip,
        exact_nurbs,
    })
}

/// Closest-point intersection of two 3D lines `(a, da)` and `(b, db)`.
fn intersect_lines_3d(a: DVec3, da: DVec3, b: DVec3, db: DVec3) -> Option<DVec3> {
    let w0 = a - b;
    let b_dot = da.dot(db);
    let denom = 1.0 - b_dot * b_dot;
    if denom < 1e-8 {
        return None;
    }
    let d_dot = da.dot(w0);
    let e_dot = db.dot(w0);
    let t_a = (b_dot * e_dot - d_dot) / denom;
    let t_b = (e_dot - b_dot * d_dot) / denom;
    let pa = a + da * t_a;
    let pb = b + db * t_b;
    if (pa - pb).length() > 5e-3 {
        return None;
    }
    Some((pa + pb) * 0.5)
}

/// Sweeps ONE continuous watertight mitered solid along `chain` and applies ONE Boolean
/// (`Difference` for convex outer chains, `Union` for concave inner chains).
fn sweep_chain_op(
    brep: &mut BRep,
    solid_id: SolidId,
    chain: &EdgeChain,
    spec: SweepProfileSpec,
    feature: FeatureId,
) -> Result<(SolidId, ManifoldReport, Vec<NurbsSurface>), FilletError> {
    let k = chain.edges.len();
    if k < 2 {
        return Err(FilletError::InvalidParameter("chain sweep requires >= 2 edges"));
    }
    let is_convex = chain.edges[0].is_convex;
    let is_closed = chain.is_closed;

    // Cumulative arc-length parameterization along chain for variable-radius interpolation
    let mut s_cum = Vec::with_capacity(k + 1);
    s_cum.push(0.0_f64);
    for e in &chain.edges {
        s_cum.push(*s_cum.last().unwrap() + e.length.max(1e-7));
    }
    let total_len = (*s_cum.last().unwrap()).max(1e-7);
    let min_curve_r = estimate_chain_min_radius(chain);

    let mut segs = Vec::with_capacity(k);
    let mut exact_nurbs = Vec::new();
    for (i, e) in chain.edges.iter().enumerate() {
        let u0 = s_cum[i] / total_len;
        let u1 = s_cum[i + 1] / total_len;
        let (r0, r1) = match spec {
            SweepProfileSpec::Chamfer { d1, d2 } => (d1.max(d2), d1.max(d2)),
            SweepProfileSpec::Fillet { radius, .. } => (
                eval_chain_radius(radius, u0, is_closed),
                eval_chain_radius(radius, u1, is_closed),
            ),
        };
        let prof = build_segment_profile_endpoints(e, spec, r0, r1, min_curve_r)?;
        if let Some(n) = &prof.exact_nurbs {
            exact_nurbs.push(n.clone());
        }
        segs.push(prof);
    }
    let m_pts = segs[0].offsets_start.len();
    let num_stations = if is_closed { k } else { k + 1 };

    // Step 1: Compute exact mitered station coordinates `stations[station_idx][ring_idx]`
    let mut stations: Vec<Vec<DVec3>> = vec![vec![DVec3::ZERO; m_pts]; num_stations];

    let compute_miter_station = |s_prev: usize, s_next: usize, joint_p: DVec3| -> Result<Vec<DVec3>, FilletError> {
        let t_prev = segs[s_prev].tangent;
        let t_next = segs[s_next].tangent;
        let sum = t_prev + t_next;
        if sum.length_squared() < 1e-10 {
            return Err(FilletError::InvalidParameter("180° reversal inside edge chain"));
        }
        let mut n_miter = sum.normalize();
        // When one host wall is continuous/flat across the joint while the other curves across
        // facet strips of a premade fillet (e.g., drafted back wall meeting a horizontal concave
        // fillet), align the miter plane with the exact crease bisector plane `(n_next - n_prev)`
        // containing the shared crease line of those two strips! Otherwise draft tilt shifts the
        // miter plane off the crease at distance `leg`, causing each new fillet strip to spill over
        // onto the neighboring premade strip and carve a sawtooth seam!
        let n1_p = chain.edges[s_prev].normal_a.normalize();
        let n1_n = chain.edges[s_next].normal_a.normalize();
        let n2_p = chain.edges[s_prev].normal_b.normalize();
        let n2_n = chain.edges[s_next].normal_b.normalize();
        let a_curves = n1_p.dot(n1_n) < 0.9999;
        let b_curves = n2_p.dot(n2_n) < 0.9999;
        let crease_bisector = if b_curves && !a_curves {
            let diff = n2_n - n2_p;
            (diff.length_squared() > 1e-12).then(|| diff.normalize())
        } else if a_curves && !b_curves {
            let diff = n1_n - n1_p;
            (diff.length_squared() > 1e-12).then(|| diff.normalize())
        } else {
            None
        };
        if let Some(mut cb) = crease_bisector {
            if cb.dot(n_miter) < 0.0 {
                cb = -cb;
            }
            if t_prev.dot(cb).abs() > 0.25 && t_next.dot(cb).abs() > 0.25 {
                n_miter = cb;
            }
        }
        let denom_prev = t_prev.dot(n_miter);
        let denom_next = t_next.dot(n_miter);
        if denom_prev.abs() < 1e-6 || denom_next.abs() < 1e-6 {
            return Err(FilletError::InvalidParameter("degenerate miter plane in edge chain"));
        }
        let mut row = Vec::with_capacity(m_pts);
        for m in 0..m_pts {
            let off_p = segs[s_prev].offsets_end[m];
            let off_n = segs[s_next].offsets_start[m];
            let xp = joint_p + off_p - t_prev * (off_p.dot(n_miter) / denom_prev);
            let xn = joint_p + off_n - t_next * (off_n.dot(n_miter) / denom_next);
            row.push((xp + xn) * 0.5);
        }
        Ok(row)
    };

    if is_closed {
        for i in 0..k {
            let s_prev = (i + k - 1) % k;
            stations[i] = compute_miter_station(s_prev, i, chain.edges[i].start)?;
        }
    } else {
        for i in 1..k {
            stations[i] = compute_miter_station(i - 1, i, chain.edges[i].start)?;
        }
        // Start endpoint station 0
        let e0 = &chain.edges[0];
        let s0 = &segs[0];
        if is_convex {
            let probe_in = (s0.u1_3 + s0.u2_3).normalize() * 2e-3;
            let probe_eps = (e0.length * 0.08).clamp(0.01, 0.08);
            let start_open = !brep.contains_point(solid_id, e0.start - s0.tangent * probe_eps + probe_in);
            let z0_shift = if start_open { -(s0.leg * 1.20 + 0.05) } else { 0.0 };
            for m in 0..m_pts {
                stations[0][m] = e0.start + s0.tangent * z0_shift + s0.offsets_start[m];
            }
        } else {
            let start_cap = resolve_concave_end_cap_plane(
                brep,
                solid_id,
                e0.start,
                -s0.tangent,
                e0.normal_a.normalize(),
                e0.normal_b.normalize(),
                s0.u1_3,
                s0.u2_3,
                e0.length,
                s0.leg,
            );
            let max_shift = s0.leg * 2.5 + 0.05;
            let projected: Vec<DVec3> = (0..m_pts)
                .map(|m| {
                    let base = e0.start + s0.offsets_start[m];
                    if let Some((cp, cn)) = start_cap {
                        project_to_cap_plane(base, s0.tangent, cp, cn, max_shift)
                    } else {
                        base
                    }
                })
                .collect();
            let valid = (0..m_pts).all(|m| (stations[1][m] - projected[m]).dot(s0.tangent) > 1e-5);
            for m in 0..m_pts {
                stations[0][m] = if valid { projected[m] } else { e0.start + s0.offsets_start[m] };
            }
        }

        // End endpoint station K
        let ek = &chain.edges[k - 1];
        let sk = &segs[k - 1];
        if is_convex {
            let probe_in = (sk.u1_3 + sk.u2_3).normalize() * 2e-3;
            let probe_eps = (ek.length * 0.08).clamp(0.01, 0.08);
            let end_open = !brep.contains_point(solid_id, ek.end + sk.tangent * probe_eps + probe_in);
            let zk_shift = if end_open { sk.leg * 1.20 + 0.05 } else { 0.0 };
            for m in 0..m_pts {
                stations[k][m] = ek.end + sk.tangent * zk_shift + sk.offsets_end[m];
            }
        } else {
            let end_cap = resolve_concave_end_cap_plane(
                brep,
                solid_id,
                ek.end,
                sk.tangent,
                ek.normal_a.normalize(),
                ek.normal_b.normalize(),
                sk.u1_3,
                sk.u2_3,
                ek.length,
                sk.leg,
            );
            let max_shift = sk.leg * 2.5 + 0.05;
            let projected: Vec<DVec3> = (0..m_pts)
                .map(|m| {
                    let base = ek.end + sk.offsets_end[m];
                    if let Some((cp, cn)) = end_cap {
                        project_to_cap_plane(base, sk.tangent, cp, cn, max_shift)
                    } else {
                        base
                    }
                })
                .collect();
            let valid = (0..m_pts).all(|m| (projected[m] - stations[k - 1][m]).dot(sk.tangent) > 1e-5);
            for m in 0..m_pts {
                stations[k][m] = if valid { projected[m] } else { ek.end + sk.offsets_end[m] };
            }
        }
    }

    // Step 2: Detect and cleanly collapse inward-folding arc rings (e.g. when R_new >= R_premade),
    // turning the inner ring into a clean spherical/miter corner apex rather than self-intersecting!
    for m in 0..m_pts {
        for _pass in 0..k {
            let mut folded = vec![false; k];
            let mut any_fold = false;
            for s in 0..k {
                let s_next = (s + 1) % num_stations;
                let diff = stations[s_next][m] - stations[s][m];
                // Skip segments already collapsed to a single point
                if diff.length_squared() < 1e-14 {
                    continue;
                }
                if diff.dot(segs[s].tangent) <= 1e-6 {
                    folded[s] = true;
                    any_fold = true;
                }
            }
            if !any_fold {
                break;
            }
            // Also mark any already-collapsed segments adjacent to folded segments so runs merge cleanly
            let mut active = folded.clone();
            let mut grew = true;
            while grew {
                grew = false;
                for s in 0..k {
                    if active[s] {
                        continue;
                    }
                    let s_next = (s + 1) % num_stations;
                    if (stations[s_next][m] - stations[s][m]).length_squared() < 1e-14 {
                        let prev_act = if s > 0 { active[s - 1] } else { is_closed && active[k - 1] };
                        let next_act = if s + 1 < k { active[s + 1] } else { is_closed && active[0] };
                        if prev_act || next_act {
                            active[s] = true;
                            grew = true;
                        }
                    }
                }
            }

            if active.iter().all(|&f| f) {
                return Err(FilletError::InvalidParameter(
                    "fillet radius exceeds the curve radius of this premade filleted edge — try a smaller radius",
                ));
            }

            // Find each maximal contiguous active run `[a..=b]` (handling closed-loop wrap if needed)
            let start_scan = if is_closed {
                (0..k).find(|&i| !active[i]).unwrap()
            } else {
                0
            };
            let mut offset = 0usize;
            while offset < k {
                let s0 = (start_scan + offset) % k;
                if !active[s0] {
                    offset += 1;
                    continue;
                }
                let mut run_len = 0usize;
                while run_len < k && active[(s0 + run_len) % k] {
                    run_len += 1;
                }
                let run_end = (s0 + run_len - 1) % k;
                offset += run_len;

                if !is_closed && (s0 == 0 || run_end == k - 1) {
                    return Err(FilletError::InvalidParameter(
                        "fillet radius exceeds the curve radius of this premade filleted edge — try a smaller radius",
                    ));
                }

                let lead_in = (s0 + k - 1) % k;
                let lead_out = (run_end + 1) % k;
                let a_org = chain.edges[lead_in].start + segs[lead_in].offsets_start[m];
                let b_org = chain.edges[lead_out].start + segs[lead_out].offsets_start[m];
                let Some(p_star) = intersect_lines_3d(
                    a_org,
                    segs[lead_in].tangent,
                    b_org,
                    segs[lead_out].tangent,
                ) else {
                    return Err(FilletError::InvalidParameter(
                        "fillet radius exceeds the curve radius of this premade filleted edge — try a smaller radius",
                    ));
                };

                // Collapse all station vertices spanning the folded run `[s0 ..= run_end + 1]` to `p_star`
                for step in 0..=run_len {
                    let st_idx = (s0 + step) % num_stations;
                    stations[st_idx][m] = p_star;
                }
            }
        }
    }

    // Partition chain segments into logical CAD surface runs by their unordered host surface pair
    // (so straight wall fillets get distinct surface groups from toroidal/spherical corner blends,
    // exposing crisp tangent transition seams while hiding internal tessellation lines!).
    #[derive(Clone, Copy, PartialEq, Eq, PartialOrd, Ord)]
    enum HostSurfaceKey {
        Group(u64),
        Plane((i64, i64, i64, i64)),
    }
    let host_key = |brep: &BRep, fid: FaceId| -> HostSurfaceKey {
        let Some(f) = brep.faces.get(fid) else {
            return HostSurfaceKey::Group(0);
        };
        if f.surface_group > 0 {
            return HostSurfaceKey::Group(f.surface_group);
        }
        let n = f.normal.normalize();
        let d = f
            .vertices
            .first()
            .and_then(|&v| brep.vertices.get(v))
            .map(|v| n.dot(v.point))
            .unwrap_or(0.0);
        HostSurfaceKey::Plane((
            (n.x * 1e3).round() as i64,
            (n.y * 1e3).round() as i64,
            (n.z * 1e3).round() as i64,
            (d * 1e3).round() as i64,
        ))
    };

    let mut seg_surface_groups = vec![0u64; k];
    if matches!(spec, SweepProfileSpec::Fillet { .. }) {
        let host_pairs: Vec<(HostSurfaceKey, HostSurfaceKey)> = chain
            .edges
            .iter()
            .map(|e| {
                let ka = host_key(brep, e.face_a_id);
                let kb = host_key(brep, e.face_b_id);
                if ka <= kb { (ka, kb) } else { (kb, ka) }
            })
            .collect();
        let mut cur_group = brep.alloc_surface_group();
        seg_surface_groups[0] = cur_group;
        for s in 1..k {
            if host_pairs[s] != host_pairs[s - 1] {
                cur_group = brep.alloc_surface_group();
            }
            seg_surface_groups[s] = cur_group;
        }
        if is_closed && k >= 2 && host_pairs[k - 1] == host_pairs[0] {
            let first_g = seg_surface_groups[0];
            let last_g = seg_surface_groups[k - 1];
            for g in &mut seg_surface_groups {
                if *g == last_g {
                    *g = first_g;
                }
            }
        }
    }

    // Step 3: Allocate deduplicated B-Rep vertices and emit watertight planar faces
    let mut vert_cache: HashMap<QuantPt, VertexId> = HashMap::new();
    let mut get_vid = |brep: &mut BRep, p: DVec3| -> VertexId {
        *vert_cache
            .entry(quant_pt_6(p))
            .or_insert_with(|| brep.add_vertex(p))
    };

    let mut grid: Vec<Vec<VertexId>> = Vec::with_capacity(num_stations);
    for st in &stations {
        let row: Vec<VertexId> = st.iter().map(|&p| get_vid(brep, p)).collect();
        grid.push(row);
    }

    let label = match spec {
        SweepProfileSpec::Chamfer { .. } => "chamfer_face",
        SweepProfileSpec::Fillet { .. } => "fillet_face",
    };

    let mut face_ids = Vec::with_capacity(k * m_pts + 2);
    let mut emit_face = |brep: &mut BRep,
                         raw_verts: Vec<VertexId>,
                         forced_n: Option<DVec3>,
                         tag_label: &'static str,
                         surface_group: u64| {
        let mut verts: Vec<VertexId> = Vec::with_capacity(raw_verts.len());
        for vid in raw_verts {
            if verts.last() != Some(&vid) {
                verts.push(vid);
            }
        }
        while verts.len() >= 2 && verts.first() == verts.last() {
            verts.pop();
        }
        if verts.len() < 3 {
            return;
        }
        let pts: Vec<DVec3> = verts
            .iter()
            .map(|&vid| brep.vertices.get(vid).unwrap().point)
            .collect();
        // Newell normal for arbitrary planar polygon (including concave end-caps!)
        let mut newell = DVec3::ZERO;
        for i in 0..pts.len() {
            let a = pts[i];
            let b = pts[(i + 1) % pts.len()];
            newell.x += (a.y - b.y) * (a.z + b.z);
            newell.y += (a.z - b.z) * (a.x + b.x);
            newell.z += (a.x - b.x) * (a.y + b.y);
        }
        if newell.length() < 1e-10 {
            return;
        }
        let n = forced_n.unwrap_or_else(|| newell.normalize());
        if n.length_squared() < 0.5 {
            return;
        }
        let centroid = pts.iter().fold(DVec3::ZERO, |acc, &p| acc + p) / (pts.len() as f64);
        let Ok(pl) = Plane::from_origin_normal(centroid, n) else {
            return;
        };
        let tag = brep.provenance.record(
            feature,
            ProvenanceOp::Created,
            Vec::new(),
            None,
            tag_label,
            centroid,
            n,
        );
        let fid = brep.faces.insert(Face {
            vertices: verts,
            normal: n,
            surface: SurfaceGeom::Plane(pl),
            tag,
            surface_group,
        });
        brep.provenance.bind_face(tag, fid);
        face_ids.push(fid);
    };

    // Side faces along every segment `s` and profile edge `m -> m_next`
    for s in 0..k {
        let s_next = (s + 1) % num_stations;
        for m in 0..m_pts {
            let m_next = (m + 1) % m_pts;
            let sgroup = if segs[s].is_fillet_strip[m] {
                seg_surface_groups[s]
            } else {
                0
            };
            let raw = vec![
                grid[s][m],
                grid[s][m_next],
                grid[s_next][m_next],
                grid[s_next][m],
            ];
            let mut dedup: Vec<VertexId> = Vec::with_capacity(4);
            for vid in raw {
                if dedup.last() != Some(&vid) {
                    dedup.push(vid);
                }
            }
            while dedup.len() >= 2 && dedup.first() == dedup.last() {
                dedup.pop();
            }
            if dedup.len() < 3 {
                continue;
            }
            if dedup.len() == 4 {
                let p0 = brep.vertices.get(dedup[0]).unwrap().point;
                let p1 = brep.vertices.get(dedup[1]).unwrap().point;
                let p2 = brep.vertices.get(dedup[2]).unwrap().point;
                let p3 = brep.vertices.get(dedup[3]).unwrap().point;
                let c1 = (p1 - p0).cross(p2 - p0);
                let c2 = (p2 - p0).cross(p3 - p0);
                let planar = if c1.length_squared() > 1e-18 {
                    let n1 = c1.normalize();
                    (p3 - p0).dot(n1).abs() < 1e-8 && c2.dot(n1) > 0.0
                } else {
                    false
                };
                if planar {
                    emit_face(brep, dedup, None, label, sgroup);
                } else {
                    emit_face(brep, vec![dedup[0], dedup[1], dedup[2]], None, label, sgroup);
                    emit_face(brep, vec![dedup[0], dedup[2], dedup[3]], None, label, sgroup);
                }
            } else {
                emit_face(brep, dedup, None, label, sgroup);
            }
        }
    }

    // Open chain end-caps (use exact Newell normal so cap-plane projected ends lie 100% coplanar!)
    if !is_closed {
        let mut start_cap = grid[0].clone();
        start_cap.reverse();
        emit_face(brep, start_cap, None, "edge_op_cap_bot", 0);
        let end_cap = grid[k].clone();
        emit_face(brep, end_cap, None, "edge_op_cap_top", 0);
    }

    let tool = brep.solids.insert(Solid { faces: face_ids });
    let tool_rep = brep.validate_solid(tool);
    if !tool_rep.is_closed_manifold || tool_rep.face_count < 4 {
        return Err(FilletError::InvalidParameter(
            "fillet radius exceeds the curve radius of this premade filleted edge — try a smaller radius",
        ));
    }

    let bool_op = if is_convex {
        BooleanOp::Difference
    } else {
        BooleanOp::Union
    };
    let new_solid = boolean_op(brep, solid_id, tool, bool_op, feature)
        .ok_or(FilletError::InvalidParameter("chain fillet Boolean produced empty solid"))?;
    let manifold = brep.validate_solid(new_solid);

    Ok((new_solid, manifold, exact_nurbs))
}

/// Re-locates an edge after prior cuts on adjacent corners by matching its infinite 3D line +
/// convexity, returning it oriented in the exact same direction as `orig`.
fn find_matching_edge_oriented(candidates: &[SolidEdge], orig: &SolidEdge) -> Option<SolidEdge> {
    if orig.length < 1e-8 {
        return None;
    }
    let orig_dir = (orig.end - orig.start) / orig.length;
    let orig_mid = (orig.start + orig.end) * 0.5;
    let mut best: Option<(f64, &SolidEdge)> = None;
    for e in candidates {
        if e.is_convex != orig.is_convex || e.length < 1e-8 {
            continue;
        }
        let dir = (e.end - e.start) / e.length;
        if dir.dot(orig_dir).abs() < 0.995 {
            continue;
        }
        let mid = (e.start + e.end) * 0.5;
        let diff = mid - orig_mid;
        let perp = (diff - orig_dir * diff.dot(orig_dir)).length();
        if perp > 1e-3 {
            continue;
        }
        let along = diff.dot(orig_dir).abs();
        if along > orig.length * 0.55 {
            continue;
        }
        let score = perp + along * 0.01;
        if best.is_none_or(|(bs, _)| score < bs) {
            best = Some((score, e));
        }
    }
    best.map(|(_, e)| {
        let dir = (e.end - e.start) / e.length;
        if dir.dot(orig_dir) < 0.0 {
            orient_edge_reversed(e)
        } else {
            e.clone()
        }
    })
}

#[cfg(test)]
mod tests {
    use super::*;
    use kernel_geom::ParametricSurface;

    #[test]
    fn chamfer_single_and_multi_box_edges_exact_volume_and_closed_manifold() {
        let mut brep = BRep::new();
        let bx = brep.create_box(DVec3::ZERO, DVec3::new(4.0, 3.0, 2.0), FeatureId(1));
        let edges = brep.extract_edges(bx);
        assert_eq!(edges.len(), 12, "box has 12 sharp edges");
        assert!(edges.iter().all(|e| e.is_convex));

        // Find all 4 vertical Z edges (length == 2.0)
        let vert_indices: Vec<usize> = edges
            .iter()
            .filter(|e| ((e.end - e.start).normalize().z).abs() > 0.99)
            .map(|e| e.edge_index)
            .collect();
        assert_eq!(vert_indices.len(), 4);

        let d = 0.4;
        let res = chamfer_brep_edges(&mut brep, bx, &vert_indices, d, FeatureId(10))
            .expect("multi-edge chamfer succeeds");
        assert!(res.manifold.is_closed_manifold, "chamfered box must be closed manifold");
        assert_eq!(res.manifold.euler_characteristic, 2);
        assert_eq!(res.applied_edges, 4);

        // Exact volume = 4*3*2 - 4 * (0.5 * d^2 * 2.0) = 24.0 - 0.64 = 23.36
        let vol = brep.solid_volume(res.solid);
        let expected = 24.0 - 4.0 * 0.5 * d * d * 2.0;
        assert!(
            (vol - expected).abs() < 1e-6,
            "expected vol {expected:.6}, got {vol:.6}"
        );
    }

    #[test]
    fn fillet_convex_box_edge_has_exact_rational_nurbs_radius_and_closed_manifold() {
        let mut brep = BRep::new();
        let bx = brep.create_box(DVec3::ZERO, DVec3::new(4.0, 3.0, 2.0), FeatureId(1));
        let edges = brep.extract_edges(bx);
        // Pick a top edge of length 4.0
        let edge = edges
            .iter()
            .find(|e| (e.length - 4.0).abs() < 1e-6 && e.start.z > 1.5)
            .unwrap()
            .clone();

        let r = 0.5;
        let res = fillet_brep_edge(&mut brep, bx, &edge, r, 10, FeatureId(20))
            .expect("convex rolling-ball fillet succeeds");
        assert!(res.manifold.is_closed_manifold);
        assert_eq!(res.manifold.euler_characteristic, 2);

        // Verify exact rational quadratic NURBS surface has constant radius r = 0.5 to machine precision!
        let nurbs = &res.exact_nurbs_fillets[0];
        let center_z = 2.0 - r;
        let center_y = if edge.start.y < 1.5 { r } else { 3.0 - r };
        for iu in 0..=10 {
            let u = iu as f64 / 10.0;
            let p = nurbs.evaluate(u, 0.5).point;
            let dist = ((p.y - center_y).powi(2) + (p.z - center_z).powi(2)).sqrt();
            assert!(
                (dist - r).abs() < 1e-13,
                "rational NURBS fillet radius error at u={u}: {dist}"
            );
        }

        // Volume check: 24.0 - (1 - pi/4) * r^2 * 4.0 (within polygonization tolerance for 10 segments)
        let vol = brep.solid_volume(res.solid);
        let exact_vol = 24.0 - (1.0 - std::f64::consts::FRAC_PI_4) * r * r * 4.0;
        assert!(
            (vol - exact_vol).abs() < 1e-2,
            "filleted vol {vol:.5} vs exact {exact_vol:.5}"
        );
    }

    #[test]
    fn concave_l_bracket_inner_edge_supports_both_chamfer_and_fillet() {
        // Build L-shaped solid by subtracting top-right box from 4x4x2 block
        let mut brep = BRep::new();
        let base = brep.create_box(DVec3::ZERO, DVec3::new(4.0, 4.0, 2.0), FeatureId(1));
        let cut = brep.create_box(DVec3::new(2.0, 2.0, -0.5), DVec3::new(5.0, 5.0, 3.0), FeatureId(2));
        let l_solid = boolean_op(&mut brep, base, cut, BooleanOp::Difference, FeatureId(3))
            .expect("L-solid boolean succeeds");

        let edges = brep.extract_edges(l_solid);
        let concave = edges
            .iter()
            .find(|e| !e.is_convex && (e.length - 2.0).abs() < 1e-4)
            .expect("L-solid must have an inner concave vertical edge")
            .clone();

        // 1. Test concave chamfer (adds material!)
        let mut brep_c = brep.clone();
        let c_res = chamfer_brep_edge(&mut brep_c, l_solid, &concave, 0.5, FeatureId(10))
            .expect("concave chamfer succeeds");
        assert!(c_res.manifold.is_closed_manifold);
        assert_eq!(c_res.manifold.euler_characteristic, 2);
        let vol_l = brep.solid_volume(l_solid);
        let vol_c = brep_c.solid_volume(c_res.solid);
        let expected_c = vol_l + 0.5 * 0.5 * 0.5 * 2.0; // +0.25
        assert!(
            (vol_c - expected_c).abs() < 1e-5,
            "concave chamfer vol {vol_c:.6} vs {expected_c:.6}"
        );

        // 2. Test concave rolling-ball fillet (adds curved material!)
        let f_res = fillet_brep_edge(&mut brep, l_solid, &concave, 0.5, 8, FeatureId(20))
            .expect("concave fillet succeeds");
        assert!(f_res.manifold.is_closed_manifold);
        assert_eq!(f_res.manifold.euler_characteristic, 2);
        let vol_f = brep.solid_volume(f_res.solid);
        assert!(vol_f > vol_l + 0.08, "concave fillet must add positive fillet volume");
    }

    #[test]
    fn chamfer_and_fillet_three_meeting_box_corner_edges_stays_closed_manifold() {
        let mut brep = BRep::new();
        let bx = brep.create_box(DVec3::ZERO, DVec3::new(4.0, 3.0, 2.0), FeatureId(1));
        let edges = brep.extract_edges(bx);
        // Find all 3 edges meeting at corner (4, 3, 2)
        let corner = DVec3::new(4.0, 3.0, 2.0);
        let corner_edges: Vec<usize> = edges
            .iter()
            .filter(|e| (e.start - corner).length() < 1e-6 || (e.end - corner).length() < 1e-6)
            .map(|e| e.edge_index)
            .collect();
        assert_eq!(corner_edges.len(), 3);

        let mut brep_c = brep.clone();
        let c_res = chamfer_brep_edges(&mut brep_c, bx, &corner_edges, 0.35, FeatureId(30))
            .expect("3-meeting-edge chamfer succeeds");
        assert!(c_res.manifold.is_closed_manifold);
        assert_eq!(c_res.manifold.euler_characteristic, 2);

        let f_res = fillet_brep_edges(&mut brep, bx, &corner_edges, 0.35, 6, FeatureId(40))
            .expect("3-meeting-edge fillet succeeds");
        assert!(f_res.manifold.is_closed_manifold);
        assert_eq!(f_res.manifold.euler_characteristic, 2);
    }

    #[test]
    fn fillet_all_twelve_box_edges_stays_fast_compact_and_closed_manifold() {
        let mut brep = BRep::new();
        let bx = brep.create_box(DVec3::ZERO, DVec3::new(4.0, 3.0, 2.0), FeatureId(1));
        let all_edges: Vec<usize> = (0..12).collect();

        let res = fillet_brep_edges(&mut brep, bx, &all_edges, 0.30, 6, FeatureId(100))
            .expect("all-12-edge box fillet succeeds");
        assert!(
            res.manifold.is_closed_manifold,
            "all-12-edge filleted box must stay closed manifold"
        );
        assert_eq!(res.manifold.euler_characteristic, 2);
        // Exact mathematical minimum face count: 6 flat box faces + 12 edges * 6 arc strips = 78 faces!
        // Zero BSP cross-section splits anywhere on the entire solid!
        assert_eq!(
            res.manifold.face_count, 78,
            "expected exact 78 merged faces (6 + 12*6), got {}",
            res.manifold.face_count
        );

        // Single-edge Box fillet: exact 6 box faces + 8 arc strips = 14 faces!
        let mut b1 = BRep::new();
        let bx1 = b1.create_box(DVec3::ZERO, DVec3::new(4.0, 3.0, 2.0), FeatureId(1));
        let e0 = b1.extract_edges(bx1)[0].clone();
        let r1 = fillet_brep_edge(&mut b1, bx1, &e0, 0.30, 8, FeatureId(2))
            .expect("single-edge fillet succeeds");
        assert!(r1.manifold.is_closed_manifold);
        assert_eq!(r1.manifold.euler_characteristic, 2);
        assert_eq!(r1.manifold.face_count, 14, "expected exact 14 faces (6 + 8)");
    }

    #[test]
    fn fillet_and_chamfer_concave_chain_across_premade_filleted_edge() {
        // Reproduces the exact Shelled Pocket workflow:
        // 1) Hollow open-top box pocket (wall thickness = 0.40)
        // 2) Fillet longitudinal bottom-left concave edge (R1 = 0.25, 10 segs)
        // 3) Tangent-propagate the perpendicular back-wall chain (12 edges: left wall -> 10 arc segs -> floor)
        // 4) Fillet across the premade fillet with R2 = 0.09 (R2 < R1), R2 = 0.25 (R2 == R1), and Chamfer d = 0.12!
        let mut brep = BRep::new();
        let outer = brep.create_box(DVec3::ZERO, DVec3::new(4.0, 4.0, 2.0), FeatureId(1));
        let cavity = brep.create_box(
            DVec3::new(0.4, 0.4, 0.4),
            DVec3::new(3.6, 3.6, 2.5),
            FeatureId(2),
        );
        let pocket = boolean_op(&mut brep, outer, cavity, BooleanOp::Difference, FeatureId(3))
            .expect("hollow pocket boolean succeeds");

        // Pass 1: Fillet longitudinal bottom-left concave edge (x ≈ 0.4, z ≈ 0.4, running along Y)
        let edges0 = brep.extract_edges(pocket);
        let long_edge = edges0
            .iter()
            .find(|e| {
                let d = (e.end - e.start).normalize();
                !e.is_convex
                    && d.y.abs() > 0.99
                    && (e.start.x - 0.4).abs() < 1e-4
                    && (e.start.z - 0.4).abs() < 1e-4
            })
            .expect("longitudinal bottom-left concave edge exists")
            .edge_index;

        let pass1 = fillet_brep_edges(&mut brep, pocket, &[long_edge], 0.25, 10, FeatureId(10))
            .expect("first concave fillet succeeds");
        assert!(pass1.manifold.is_closed_manifold);
        assert_eq!(pass1.manifold.euler_characteristic, 2);

        // Pass 2: Find the bottom back-wall concave edge (y ≈ 0.4, z ≈ 0.4, along X) and expand tangent chain!
        let edges1 = brep.extract_edges(pass1.solid);
        let seed_floor = edges1
            .iter()
            .find(|e| {
                let d = (e.end - e.start).normalize();
                !e.is_convex
                    && d.x.abs() > 0.99
                    && (e.start.y - 0.4).abs() < 1e-4
                    && (e.start.z - 0.4).abs() < 1e-4
            })
            .expect("bottom back-wall floor edge exists")
            .edge_index;

        let chain = expand_tangent_edge_chain(&edges1, seed_floor);
        assert_eq!(
            chain.len(),
            12,
            "tangent chain across 10-seg premade fillet must grab 1 vertical + 10 arc + 1 floor = 12 edges, got {}",
            chain.len()
        );

        let vol1 = brep.solid_volume(pass1.solid);

        // Pass 3a: Secondary fillet R2 = 0.09 (< R1 = 0.25) across the 12-edge chain
        let mut brep_small = brep.clone();
        let res_small = fillet_brep_edges(&mut brep_small, pass1.solid, &chain, 0.09, 10, FeatureId(20))
            .expect("secondary concave fillet R=0.09 across premade R=0.25 fillet succeeds");
        assert!(res_small.manifold.is_closed_manifold, "R=0.09 result must be closed manifold");
        assert_eq!(res_small.manifold.euler_characteristic, 2);
        assert_eq!(res_small.applied_edges, 12);
        assert!(brep_small.solid_volume(res_small.solid) > vol1 + 0.005);

        // Pass 3b: Equal-radius fillet R2 = 0.25 (== R1 = 0.25, spherical corner collapse!)
        let mut brep_eq = brep.clone();
        let res_eq = fillet_brep_edges(&mut brep_eq, pass1.solid, &chain, 0.25, 8, FeatureId(30))
            .expect("equal-radius concave fillet R=0.25 across premade R=0.25 fillet succeeds");
        assert!(res_eq.manifold.is_closed_manifold, "R=0.25 equal-radius blend must be closed manifold");
        assert_eq!(res_eq.manifold.euler_characteristic, 2);
        assert!(brep_eq.solid_volume(res_eq.solid) > vol1 + 0.05);

        // Pass 3c: Concave chamfer d = 0.12 across the 12-edge premade fillet chain
        let mut brep_ch = brep.clone();
        let res_ch = chamfer_brep_edges(&mut brep_ch, pass1.solid, &chain, 0.12, FeatureId(40))
            .expect("concave chamfer across premade fillet succeeds");
        assert!(res_ch.manifold.is_closed_manifold, "chamfer across premade fillet must be closed manifold");
        assert_eq!(res_ch.manifold.euler_characteristic, 2);
    }

    #[test]
    fn fillet_and_chamfer_closed_convex_top_rim_across_four_premade_corner_fillets() {
        let mut brep = BRep::new();
        let bx = brep.create_box(DVec3::ZERO, DVec3::new(4.0, 3.0, 2.0), FeatureId(1));

        // Step 1: Fillet all 4 vertical corners with R1 = 0.40, 8 segs
        let vert_edges: Vec<usize> = brep
            .extract_edges(bx)
            .into_iter()
            .filter(|e| (e.end - e.start).normalize().z.abs() > 0.99)
            .map(|e| e.edge_index)
            .collect();
        assert_eq!(vert_edges.len(), 4);

        let rounded = fillet_brep_edges(&mut brep, bx, &vert_edges, 0.40, 8, FeatureId(10))
            .expect("4 vertical corner fillets succeed");
        assert!(rounded.manifold.is_closed_manifold);

        // Step 2: Click ONE top-rim edge -> Tangent Propagation grabs the ENTIRE closed 36-edge loop!
        let edges = brep.extract_edges(rounded.solid);
        let top_seed = edges
            .iter()
            .find(|e| e.is_convex && (e.start.z - 2.0).abs() < 1e-4 && (e.end.z - 2.0).abs() < 1e-4)
            .expect("top rim edge exists")
            .edge_index;
        let top_loop = expand_tangent_edge_chain(&edges, top_seed);
        assert_eq!(
            top_loop.len(),
            36,
            "closed top rim across 4x8-seg corner fillets must have 36 edges, got {}",
            top_loop.len()
        );

        let vol_before = brep.solid_volume(rounded.solid);

        // Step 3: Fillet entire 36-edge closed top rim in ONE single watertight Boolean!
        let mut brep_f = brep.clone();
        let res_f = fillet_brep_edges(&mut brep_f, rounded.solid, &top_loop, 0.20, 6, FeatureId(20))
            .expect("closed 36-edge top rim fillet across 4 premade corners succeeds");
        assert!(res_f.manifold.is_closed_manifold);
        assert_eq!(res_f.manifold.euler_characteristic, 2);
        assert!(brep_f.solid_volume(res_f.solid) < vol_before - 0.05);

        // Step 4: Chamfer entire 36-edge closed top rim in ONE single watertight Boolean!
        let mut brep_c = brep.clone();
        let res_c = chamfer_brep_edges(&mut brep_c, rounded.solid, &top_loop, 0.18, FeatureId(30))
            .expect("closed 36-edge top rim chamfer across 4 premade corners succeeds");
        assert!(res_c.manifold.is_closed_manifold);
        assert_eq!(res_c.manifold.euler_characteristic, 2);
        assert!(brep_c.solid_volume(res_c.solid) < vol_before - 0.10);
    }

    #[test]
    fn asymmetric_chamfer_and_360_cylinder_rim_fillet_are_watertight() {
        // 1. 2-Distance Asymmetric Chamfer (d1=0.60, d2=0.20) on a 4x4x4 box edge
        let mut brep = BRep::new();
        let bx = brep.create_box(DVec3::ZERO, DVec3::new(4.0, 4.0, 4.0), FeatureId(1));
        let edges = brep.extract_edges(bx);
        let top_edge = edges
            .iter()
            .find(|e| (e.start.z - 4.0).abs() < 1e-4 && (e.end.z - 4.0).abs() < 1e-4)
            .expect("top edge")
            .edge_index;
        let res_ac = chamfer_brep_edges_asymmetric(&mut brep, bx, &[top_edge], 0.60, 0.20, FeatureId(2))
            .expect("asymmetric chamfer succeeds");
        assert!(res_ac.manifold.is_closed_manifold && res_ac.manifold.unmatched_half_edges == 0);
        assert_eq!(res_ac.manifold.euler_characteristic, 2);
        let expected_vol = 64.0 - 0.5 * 0.60 * 0.20 * 4.0;
        let actual_vol = brep.solid_volume(res_ac.solid);
        assert!(
            (actual_vol - expected_vol).abs() < 1e-4,
            "asymmetric chamfer volume mismatch: got {actual_vol:.6}, expected {expected_vol:.6}"
        );

        // 2. Full 360° circular cylinder top rim rolling-ball fillet (24 segments)!
        let mut brep_cyl = BRep::new();
        let cyl = brep_cyl
            .create_cylinder(DVec3::ZERO, DVec3::Z, 2.0, 4.0, 24, FeatureId(10))
            .expect("create_cylinder succeeds");
        let c_edges = brep_cyl.extract_edges(cyl);
        let rim_seed = c_edges
            .iter()
            .find(|e| (e.start.z - 4.0).abs() < 1e-4 && (e.end.z - 4.0).abs() < 1e-4)
            .expect("top circular rim edge")
            .edge_index;
        let rim_loop = expand_tangent_edge_chain(&c_edges, rim_seed);
        assert_eq!(
            rim_loop.len(),
            24,
            "Tangent Propagation must grab all 24 edges of the 360° cylinder rim"
        );
        let vol_cyl = brep_cyl.solid_volume(cyl);
        let filleted_cyl = fillet_brep_edges(&mut brep_cyl, cyl, &rim_loop, 0.30, 10, FeatureId(11))
            .expect("360° circular cylinder top rim fillet succeeds");
        assert!(
            filleted_cyl.manifold.is_closed_manifold && filleted_cyl.manifold.unmatched_half_edges == 0,
            "Filleted cylinder must remain watertight manifold: {:?}",
            filleted_cyl.manifold
        );
        assert_eq!(filleted_cyl.manifold.euler_characteristic, 2);
        assert!(brep_cyl.solid_volume(filleted_cyl.solid) < vol_cyl - 0.1);
    }

    #[test]
    fn variable_radius_fillet_convex_concave_and_open_chain_exact_volume_and_nurbs() {
        // 1. Single convex box edge variable rolling-ball fillet R: 0.20 -> 0.70
        let mut brep = BRep::new();
        let bx = brep.create_box(DVec3::ZERO, DVec3::new(5.0, 3.0, 2.5), FeatureId(1));
        let edges = brep.extract_edges(bx);
        let top_edge = edges
            .iter()
            .find(|e| (e.length - 5.0).abs() < 1e-6 && e.start.z > 2.0)
            .expect("top length-5 edge")
            .clone();
        let r0 = 0.20;
        let r1 = 0.70;
        let res = fillet_brep_edge_variable(
            &mut brep,
            bx,
            &top_edge,
            FilletRadius::Variable { start: r0, end: r1 },
            12,
            FeatureId(2),
        )
        .expect("convex variable-radius fillet succeeds");
        assert!(res.manifold.is_closed_manifold && res.manifold.unmatched_half_edges == 0);
        assert_eq!(res.manifold.euler_characteristic, 2);

        // Verify analytical frustum rolling-ball removed volume:
        // ∫_0^L (1 - π/4) r(z)^2 dz = (1 - π/4) * L * (r0^2 + r0*r1 + r1^2) / 3
        let vol = brep.solid_volume(res.solid);
        let expected_removed =
            (1.0 - std::f64::consts::FRAC_PI_4) * 5.0 * (r0 * r0 + r0 * r1 + r1 * r1) / 3.0;
        let expected_vol = 5.0 * 3.0 * 2.5 - expected_removed;
        assert!(
            (vol - expected_vol).abs() < 1.5e-2,
            "variable fillet volume {vol:.5} vs exact {expected_vol:.5}"
        );

        // Verify exact rational quadratic NURBS surface radius r(v) = r0*(1-v) + r1*v to machine precision!
        let nurbs = &res.exact_nurbs_fillets[0];
        let y_is_low = top_edge.start.y < 1.5;
        for iv in 0..=4 {
            let v = iv as f64 / 4.0;
            let rv = r0 * (1.0 - v) + r1 * v;
            let cy = if y_is_low { rv } else { 3.0 - rv };
            let cz = 2.5 - rv;
            for iu in 0..=6 {
                let u = iu as f64 / 6.0;
                let p = nurbs.evaluate(u, v).point;
                let dist = ((p.y - cy).powi(2) + (p.z - cz).powi(2)).sqrt();
                assert!(
                    (dist - rv).abs() < 1e-12,
                    "NURBS variable radius mismatch at (u={u}, v={v}): got {dist}, expected {rv}"
                );
            }
        }

        // 2. Single concave L-bracket inner edge variable fillet R: 0.15 -> 0.55
        let mut brep_l = BRep::new();
        let base = brep_l.create_box(DVec3::ZERO, DVec3::new(4.0, 4.0, 3.0), FeatureId(10));
        let cut = brep_l.create_box(DVec3::new(2.0, 2.0, -0.5), DVec3::new(5.0, 5.0, 3.5), FeatureId(11));
        let l_solid = boolean_op(&mut brep_l, base, cut, BooleanOp::Difference, FeatureId(12)).unwrap();
        let vol_l = brep_l.solid_volume(l_solid);
        let concave_idx = brep_l
            .extract_edges(l_solid)
            .into_iter()
            .find(|e| !e.is_convex && (e.length - 3.0).abs() < 1e-4)
            .expect("concave vertical edge")
            .edge_index;
        let res_lc = fillet_brep_edges_variable(
            &mut brep_l,
            l_solid,
            &[concave_idx],
            FilletRadius::Variable { start: 0.15, end: 0.55 },
            10,
            FeatureId(13),
        )
        .expect("concave variable-radius fillet succeeds");
        assert!(res_lc.manifold.is_closed_manifold && res_lc.manifold.unmatched_half_edges == 0);
        assert_eq!(res_lc.manifold.euler_characteristic, 2);
        assert!(brep_l.solid_volume(res_lc.solid) > vol_l + 0.04);

        // 3. Open multi-edge smooth chain across a premade corner fillet with variable R: 0.10 -> 0.32
        let mut brep_ch = BRep::new();
        let bx2 = brep_ch.create_box(DVec3::ZERO, DVec3::new(4.0, 4.0, 2.5), FeatureId(20));
        let v_edge = brep_ch
            .extract_edges(bx2)
            .into_iter()
            .find(|e| {
                (e.end - e.start).normalize().z.abs() > 0.99
                    && (e.start.x - 4.0).abs() < 1e-4
                    && (e.start.y - 4.0).abs() < 1e-4
            })
            .unwrap()
            .edge_index;
        let r_corner = fillet_brep_edges(&mut brep_ch, bx2, &[v_edge], 0.50, 8, FeatureId(21)).unwrap();
        let edges_c = brep_ch.extract_edges(r_corner.solid);
        let seed_top = edges_c
            .iter()
            .find(|e| (e.start.z - 2.5).abs() < 1e-4 && (e.end.z - 2.5).abs() < 1e-4 && (e.start.x - 4.0).abs() < 1e-4)
            .unwrap()
            .edge_index;
        let open_chain = expand_tangent_edge_chain(&edges_c, seed_top);
        assert_eq!(open_chain.len(), 10, "open smooth chain must span 1 + 8 arc + 1 = 10 edges");
        let res_var_ch = fillet_brep_edges_variable(
            &mut brep_ch,
            r_corner.solid,
            &open_chain,
            FilletRadius::Variable { start: 0.10, end: 0.32 },
            8,
            FeatureId(22),
        )
        .expect("variable-radius fillet across open smooth chain succeeds");
        assert!(res_var_ch.manifold.is_closed_manifold && res_var_ch.manifold.unmatched_half_edges == 0);
        assert_eq!(res_var_ch.manifold.euler_characteristic, 2);
    }

    #[test]
    fn curved_360_variable_cylinder_rim_and_small_drilled_hole_rim_fillet_chamfer() {
        // 1. 360° Cylinder top rim periodic variable-radius fillet (0.14 <-> 0.42) + bottom asymmetric chamfer!
        let mut brep = BRep::new();
        let cyl = brep
            .create_cylinder(DVec3::ZERO, DVec3::Z, 2.0, 3.5, 24, FeatureId(1))
            .expect("create_cylinder succeeds");
        let c_edges = brep.extract_edges(cyl);
        let top_seed = c_edges
            .iter()
            .find(|e| (e.start.z - 3.5).abs() < 1e-4 && (e.end.z - 3.5).abs() < 1e-4)
            .unwrap()
            .edge_index;
        let top_loop = expand_tangent_edge_chain(&c_edges, top_seed);
        assert_eq!(top_loop.len(), 24);

        let r_top = fillet_brep_edges_variable(
            &mut brep,
            cyl,
            &top_loop,
            FilletRadius::Variable { start: 0.14, end: 0.42 },
            8,
            FeatureId(2),
        )
        .expect("360° periodic variable-radius cylinder rim fillet succeeds");
        assert!(r_top.manifold.is_closed_manifold && r_top.manifold.unmatched_half_edges == 0);
        assert_eq!(r_top.manifold.euler_characteristic, 2);

        let c_edges2 = brep.extract_edges(r_top.solid);
        let bot_seed = c_edges2
            .iter()
            .find(|e| e.start.z.abs() < 1e-4 && e.end.z.abs() < 1e-4)
            .unwrap()
            .edge_index;
        let bot_loop = expand_tangent_edge_chain(&c_edges2, bot_seed);
        let r_bot = chamfer_brep_edges_asymmetric(&mut brep, r_top.solid, &bot_loop, 0.35, 0.18, FeatureId(3))
            .expect("360° asymmetric chamfer on cylinder bottom rim succeeds");
        assert!(r_bot.manifold.is_closed_manifold && r_bot.manifold.unmatched_half_edges == 0);
        assert_eq!(r_bot.manifold.euler_characteristic, 2);

        // 2. Small through-hole (Ø=0.36, R=0.18) drilled through 3x3x1.5 block -> fillet top rim & chamfer bottom rim!
        let mut brep_h = BRep::new();
        let blk = brep_h.create_box(DVec3::new(-1.5, -1.5, 0.0), DVec3::new(1.5, 1.5, 1.5), FeatureId(10));
        let bore = brep_h
            .create_cylinder(DVec3::new(0.0, 0.0, -0.2), DVec3::Z, 0.18, 1.9, 24, FeatureId(11))
            .unwrap();
        let drilled = boolean_op(&mut brep_h, blk, bore, BooleanOp::Difference, FeatureId(12)).unwrap();
        let dr_edges = brep_h.extract_edges(drilled);
        let hole_top_seed = dr_edges
            .iter()
            .find(|e| (e.start.z - 1.5).abs() < 1e-4 && (e.end.z - 1.5).abs() < 1e-4 && e.start.x.hypot(e.start.y) < 0.25)
            .expect("small hole top rim edge")
            .edge_index;
        let hole_top_loop = expand_tangent_edge_chain(&dr_edges, hole_top_seed);
        assert_eq!(hole_top_loop.len(), 24, "small hole top rim must chain into 24-edge closed loop");
        let fh_top = fillet_brep_edges(&mut brep_h, drilled, &hole_top_loop, 0.08, 8, FeatureId(13))
            .expect("small hole rim fillet succeeds without air-clearance folding");
        assert!(fh_top.manifold.is_closed_manifold && fh_top.manifold.unmatched_half_edges == 0);
        assert_eq!(fh_top.manifold.euler_characteristic, 0, "through-hole solid has genus 1 (χ = 0)");

        let dr_edges2 = brep_h.extract_edges(fh_top.solid);
        let hole_bot_seed = dr_edges2
            .iter()
            .find(|e| e.start.z.abs() < 1e-4 && e.end.z.abs() < 1e-4 && e.start.x.hypot(e.start.y) < 0.25)
            .expect("small hole bottom rim edge")
            .edge_index;
        let hole_bot_loop = expand_tangent_edge_chain(&dr_edges2, hole_bot_seed);
        let ch_bot = chamfer_brep_edges(&mut brep_h, fh_top.solid, &hole_bot_loop, 0.06, FeatureId(14))
            .expect("small hole bottom rim chamfer succeeds");
        assert!(ch_bot.manifold.is_closed_manifold && ch_bot.manifold.unmatched_half_edges == 0);
        assert_eq!(ch_bot.manifold.euler_characteristic, 0);

        // 3. Blind hole (Ø=0.80, depth=1.2) -> fillet concave circular floor loop AND convex top rim!
        let mut brep_b = BRep::new();
        let blk2 = brep_b.create_box(DVec3::new(-2.0, -2.0, 0.0), DVec3::new(2.0, 2.0, 2.0), FeatureId(20));
        let blind = brep_b
            .create_cylinder(DVec3::new(0.0, 0.0, 0.8), DVec3::Z, 0.40, 1.4, 24, FeatureId(21))
            .unwrap();
        let pocket_h = boolean_op(&mut brep_b, blk2, blind, BooleanOp::Difference, FeatureId(22)).unwrap();
        let bh_edges = brep_b.extract_edges(pocket_h);
        let floor_seed = bh_edges
            .iter()
            .find(|e| !e.is_convex && (e.start.z - 0.8).abs() < 1e-4 && (e.end.z - 0.8).abs() < 1e-4)
            .expect("blind hole concave circular floor edge")
            .edge_index;
        let floor_loop = expand_tangent_edge_chain(&bh_edges, floor_seed);
        assert_eq!(floor_loop.len(), 24);
        let fh_floor = fillet_brep_edges(&mut brep_b, pocket_h, &floor_loop, 0.15, 8, FeatureId(23))
            .expect("blind hole concave circular floor fillet succeeds");
        assert!(fh_floor.manifold.is_closed_manifold && fh_floor.manifold.unmatched_half_edges == 0);
        assert_eq!(fh_floor.manifold.euler_characteristic, 2);

        let bh_edges2 = brep_b.extract_edges(fh_floor.solid);
        let rim_seed = bh_edges2
            .iter()
            .find(|e| e.is_convex && (e.start.z - 2.0).abs() < 1e-4 && (e.end.z - 2.0).abs() < 1e-4 && e.start.x.hypot(e.start.y) < 0.5)
            .expect("blind hole top rim edge")
            .edge_index;
        let rim_loop2 = expand_tangent_edge_chain(&bh_edges2, rim_seed);
        let fh_rim = fillet_brep_edges(&mut brep_b, fh_floor.solid, &rim_loop2, 0.12, 8, FeatureId(24))
            .expect("blind hole top rim fillet after concave floor fillet succeeds");
        assert!(fh_rim.manifold.is_closed_manifold && fh_rim.manifold.unmatched_half_edges == 0);
        assert_eq!(fh_rim.manifold.euler_characteristic, 2);
    }
}
