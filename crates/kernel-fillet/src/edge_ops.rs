use kernel_brep::{
    BRep, BooleanOp, Face, FeatureId, ManifoldReport, ProvenanceOp, Solid, SolidEdge, SolidId,
    SurfaceGeom, boolean_op,
};
use kernel_geom::{Axis3, NurbsSurface, Plane};
use kernel_math::{DVec2, DVec3};

use crate::rolling_ball::FilletError;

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

/// Extrudes a CCW 2D polygon in `frame` from `z = z_start` to `z = z_end` into a closed `BRep` solid.
fn build_prism_in_frame(
    brep: &mut BRep,
    frame: Axis3,
    poly_ccw: &[DVec2],
    z_start: f64,
    z_end: f64,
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
    if area2 < 0.0 {
        pts.reverse();
    }

    let bot_v: Vec<_> = pts
        .iter()
        .map(|p| brep.add_vertex(frame.to_world_point(DVec3::new(p.x, p.y, z_start))))
        .collect();
    let top_v: Vec<_> = pts
        .iter()
        .map(|p| brep.add_vertex(frame.to_world_point(DVec3::new(p.x, p.y, z_end))))
        .collect();

    let mut face_ids = Vec::with_capacity(m + 2);

    let mut add_face = |verts: Vec<_>, normal: DVec3, tag_label: &'static str| {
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
        });
        brep.provenance.bind_face(tag, fid);
        face_ids.push(fid);
    };

    // Bottom cap (-Z in frame, reversed winding for outward -Z)
    let mut bot_loop = bot_v.clone();
    bot_loop.reverse();
    add_face(bot_loop, -frame.z_axis, "edge_op_cap_bot");
    // Top cap (+Z in frame, CCW winding for outward +Z)
    add_face(top_v.clone(), frame.z_axis, "edge_op_cap_top");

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
        add_face(vec![bot_v[i], bot_v[j], top_v[j], top_v[i]], side_n, label);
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
    let g = compute_edge_local_geometry(brep, solid_id, edge, distance)?;
    let q1 = g.u1 * distance;
    let q2 = g.u2 * distance;

    // Bevel line normal pointing outward from the solid (for convex) or outward into air (for concave)
    let bevel_dir = (q2 - q1).normalize();
    let mut bevel_n = DVec2::new(-bevel_dir.y, bevel_dir.x);
    let bisector_out = (g.n1 + g.n2).normalize();
    if bevel_n.dot(bisector_out) < 0.0 {
        bevel_n = -bevel_n;
    }
    let bevel_c = bevel_n.dot(q1);

    let (poly, bool_op) = if edge.is_convex {
        let delta = distance * 0.35 + 0.06;
        let p1 = intersect_lines_2d(bevel_n, bevel_c, g.n1, delta)
            .ok_or(FilletError::InvalidParameter("degenerate chamfer intersection"))?;
        let p2 = intersect_lines_2d(bevel_n, bevel_c, g.n2, delta)
            .ok_or(FilletError::InvalidParameter("degenerate chamfer intersection"))?;
        let apex = intersect_lines_2d(g.n1, delta, g.n2, delta)
            .ok_or(FilletError::InvalidParameter("degenerate chamfer apex"))?;
        (vec![p1, apex, p2], BooleanOp::Difference)
    } else {
        // Concave rib tucked slightly into both adjacent faces so Boolean Union is strictly transverse
        let tuck = (distance * 0.08).clamp(1e-3, 0.05);
        let p1 = intersect_lines_2d(bevel_n, bevel_c, g.n1, -tuck)
            .ok_or(FilletError::InvalidParameter("degenerate concave chamfer"))?;
        let p2 = intersect_lines_2d(bevel_n, bevel_c, g.n2, -tuck)
            .ok_or(FilletError::InvalidParameter("degenerate concave chamfer"))?;
        let apex = intersect_lines_2d(g.n1, -tuck, g.n2, -tuck)
            .ok_or(FilletError::InvalidParameter("degenerate concave apex"))?;
        (vec![p1, apex, p2], BooleanOp::Union)
    };

    let tool = build_prism_in_frame(brep, g.frame, &poly, g.z_start, g.z_end, feature, "chamfer_face")?;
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
/// Captures the original geometric edge coordinates upfront and matches each remaining edge by
/// midpoint/axis after each Boolean step so multi-edge chains work reliably in one call!
pub fn chamfer_brep_edges(
    brep: &mut BRep,
    solid_id: SolidId,
    edge_indices: &[usize],
    distance: f64,
    feature_base: FeatureId,
) -> Result<EdgeChamferResult, FilletError> {
    let initial_edges = brep.extract_edges(solid_id);
    let targets: Vec<SolidEdge> = edge_indices
        .iter()
        .filter_map(|&idx| initial_edges.get(idx).cloned())
        .collect();
    if targets.is_empty() {
        return Err(FilletError::InvalidParameter("no valid edge indices provided"));
    }

    let mut cur_solid = solid_id;
    let mut applied = 0usize;
    for (k, orig) in targets.iter().enumerate() {
        // Re-locate the matching live edge on the updated solid (handles shortened edges at shared corners!)
        let cur_edges = brep.extract_edges(cur_solid);
        let Some(live_edge) = find_matching_edge(&cur_edges, orig) else {
            continue;
        };
        let mut trial_brep = brep.clone();
        let res = chamfer_brep_edge(
            &mut trial_brep,
            cur_solid,
            &live_edge,
            distance,
            FeatureId(feature_base.0 + k as u64),
        )?;
        if !res.manifold.is_closed_manifold || res.manifold.face_count < 4 {
            return Err(FilletError::InvalidParameter(
                "chamfer distance too large for adjacent wall — try a smaller distance",
            ));
        }
        *brep = trial_brep;
        cur_solid = res.solid;
        applied += 1;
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

/// Builds the exact rational quadratic `NurbsSurface` of a rolling-ball fillet of radius `radius`
/// along `edge` (exact circular cross-section with middle weight `cos(θ / 2)`, exact G1 tangency).
fn build_exact_edge_fillet_nurbs(edge: &SolidEdge, g: &EdgeLocalGeometry, radius: f64) -> Result<NurbsSurface, FilletError> {
    let leg = radius * (0.5 * g.theta).tan();
    let q1_2d = g.u1 * leg;
    let q2_2d = g.u2 * leg;
    let w_mid = (0.5 * g.theta).cos().max(1e-4);

    let to_3d = |p2: DVec2, z: f64| g.frame.to_world_point(DVec3::new(p2.x, p2.y, z));
    let pts = vec![
        to_3d(q1_2d, 0.0),
        to_3d(q1_2d, edge.length),
        to_3d(DVec2::ZERO, 0.0),
        to_3d(DVec2::ZERO, edge.length),
        to_3d(q2_2d, 0.0),
        to_3d(q2_2d, edge.length),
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
    let n_seg = arc_segments.clamp(6, 20);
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

    let tool = build_prism_in_frame(brep, g.frame, &poly, g.z_start, g.z_end, feature, "fillet_face")?;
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
pub fn fillet_brep_edges(
    brep: &mut BRep,
    solid_id: SolidId,
    edge_indices: &[usize],
    radius: f64,
    arc_segments: usize,
    feature_base: FeatureId,
) -> Result<EdgeFilletResult, FilletError> {
    let initial_edges = brep.extract_edges(solid_id);
    let targets: Vec<SolidEdge> = edge_indices
        .iter()
        .filter_map(|&idx| initial_edges.get(idx).cloned())
        .collect();
    if targets.is_empty() {
        return Err(FilletError::InvalidParameter("no valid edge indices provided"));
    }

    let mut cur_solid = solid_id;
    let mut exact_nurbs = Vec::new();
    let mut applied = 0usize;
    for (k, orig) in targets.iter().enumerate() {
        let cur_edges = brep.extract_edges(cur_solid);
        let Some(live_edge) = find_matching_edge(&cur_edges, orig) else {
            continue;
        };
        let mut trial_brep = brep.clone();
        let res = fillet_brep_edge(
            &mut trial_brep,
            cur_solid,
            &live_edge,
            radius,
            arc_segments,
            FeatureId(feature_base.0 + k as u64),
        )?;
        if !res.manifold.is_closed_manifold || res.manifold.face_count < 4 {
            return Err(FilletError::InvalidParameter(
                "fillet radius too large for adjacent wall — try a smaller radius",
            ));
        }
        *brep = trial_brep;
        cur_solid = res.solid;
        exact_nurbs.extend(res.exact_nurbs_fillets);
        applied += 1;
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

/// Re-locates an edge after prior cuts on adjacent corners by matching its infinite 3D line + normals.
fn find_matching_edge(candidates: &[SolidEdge], orig: &SolidEdge) -> Option<SolidEdge> {
    let orig_dir = (orig.end - orig.start).normalize();
    let orig_mid = (orig.start + orig.end) * 0.5;
    let mut best: Option<(f64, &SolidEdge)> = None;
    for e in candidates {
        let dir = (e.end - e.start).normalize();
        if dir.dot(orig_dir).abs() < 0.995 {
            continue;
        }
        // Perpendicular distance from candidate midpoint to original infinite edge line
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
    best.map(|(_, e)| e.clone())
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
}
