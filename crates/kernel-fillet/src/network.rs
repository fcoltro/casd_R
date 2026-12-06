use std::collections::{HashSet, VecDeque};

use kernel_brep::{
    BRep, FeatureId, PersistentTag, SolidId, TrimmedBRep, TrimmedFaceId, TrimmedSolid,
};
use kernel_class_a::Continuity;
use kernel_geom::{BezierCurve, BezierSurface, EdgeSide, ParametricCurve};
use kernel_math::DVec3;
use kernel_ssi::SsiConfig;
use kernel_variational::{BoundaryRibbon, MultiSidedPatch};

use crate::curved_fillet::{CurvedFilletResult, apply_curved_fillet_to_trimmed_solid};
use crate::edge_ops::{chamfer_brep_edge_asymmetric, fillet_brep_edge};
use crate::rolling_ball::{FilletError, FilletRadius, create_g2_class_a_fillet};

/// Geometric specification of one edge radiating away from a general N-edge 3D vertex corner.
///
/// Edges must be supplied in cyclic order around `corner` so that `edge[i].face_normal_right`
/// shares the same planar face as `edge[(i + 1) % n].face_normal_left`.
#[derive(Debug, Clone, Copy)]
pub struct CornerEdgeSpec {
    /// Direction pointing away from `corner` along the edge (need not be unit length).
    pub edge_dir: DVec3,
    /// Total length of the edge segment radiating away from `corner`.
    pub edge_length: f64,
    /// Outward unit normal of the face on the `u = 0` (left) side of the edge fillet.
    pub face_normal_left: DVec3,
    /// Outward unit normal of the face on the `u = 1` (right) side of the edge fillet.
    pub face_normal_right: DVec3,
    /// Fillet radius for this edge (different edges meeting at a vertex may have unequal radii!).
    pub radius: f64,
    /// Setback distance from `corner` along `edge_dir` where the edge fillet stops.
    pub setback: f64,
}

/// Complete general N-edge setback corner blend: `N` Class-A Degree-5 `G2` edge fillets +
/// a watertight Várady & Rockwood multi-sided vertex cap (`N` to `2N` sides depending on setback).
#[derive(Debug, Clone)]
pub struct GeneralSetbackBlendResult {
    pub edge_fillets: Vec<BezierSurface>,
    pub vertex_cap: MultiSidedPatch,
    pub spring_curve_count: usize,
    pub max_loop_gap: f64,
}

fn make_planar_spring_ribbon(
    p_start: DVec3,
    t_start: DVec3,
    p_end: DVec3,
    t_end: DVec3,
    face_normal: DVec3,
    inward_hint: DVec3,
) -> BoundaryRibbon {
    let n = face_normal.normalize();
    let project_plane = |v: DVec3| -> DVec3 {
        let p = v - v.dot(n) * n;
        if p.length_squared() > 1e-18 {
            p.normalize()
        } else {
            (p_end - p_start).normalize()
        }
    };
    let ts = project_plane(t_start);
    let te = project_plane(t_end);
    let chord = (p_end - p_start).length();
    let handle = chord * 0.42;
    let p1 = p_start + ts * handle;
    let p2 = p_end - te * handle;
    let pos = BezierCurve::new(vec![p_start, p1, p2, p_end]).expect("valid cubic spring curve");

    let mut d_mid = inward_hint - inward_hint.dot(n) * n;
    if d_mid.length_squared() < 1e-18 {
        d_mid = (p_end - p_start).cross(n);
    }
    d_mid = d_mid.normalize() * (chord * 0.8);
    let d1 = BezierCurve::new(vec![d_mid, d_mid]).expect("valid constant tangent ribbon");
    BoundaryRibbon::from_curve_g1(pos, d1)
}

/// Constructs a general **N-Edge Non-Orthogonal Setback Vertex Blend** (`N >= 3`) with
/// arbitrary dihedral angles, unequal per-edge radii, and independent per-edge setback distances.
///
/// Automatically inserts smooth cubic `G1` planar face spring ribbons between any adjacent
/// edge fillets whose setbacks exceed exact rolling-ball contact, producing a watertight
/// `N`-sided to `2N`-sided `MultiSidedPatch` vertex cap.
pub fn create_general_n_edge_setback_blend(
    corner: DVec3,
    edges: &[CornerEdgeSpec],
) -> Result<GeneralSetbackBlendResult, FilletError> {
    let n = edges.len();
    if n < 3 {
        return Err(FilletError::DegenerateCorner);
    }

    let mut edge_fillets = Vec::with_capacity(n);
    let mut fillet_ribbons = Vec::with_capacity(n);
    let mut dirs = Vec::with_capacity(n);

    for spec in edges {
        let dir_len = spec.edge_dir.length();
        if dir_len < 1e-12
            || spec.radius <= 0.0
            || spec.setback <= 0.0
            || spec.edge_length <= spec.setback
        {
            return Err(FilletError::InvalidRadius);
        }
        let dir = spec.edge_dir / dir_len;
        dirs.push(dir);
        let start = corner + dir * spec.setback;
        let end = corner + dir * spec.edge_length;

        let fillet = create_g2_class_a_fillet(
            start,
            end,
            spec.face_normal_left.normalize(),
            spec.face_normal_right.normalize(),
            FilletRadius::Constant(spec.radius),
            0.85,
        )?;
        let ribbon = BoundaryRibbon::from_surface_edge_normalized(
            &fillet,
            EdgeSide::V0,
            false,
            Continuity::G2,
            0.85,
        );
        edge_fillets.push(fillet);
        fillet_ribbons.push(ribbon);
    }

    // Assemble cyclic ribbon loop, bridging every adjacent pair with a planar spring curve when separated
    let mut loop_ribbons = Vec::with_capacity(2 * n);
    let mut spring_curve_count = 0usize;

    for i in 0..n {
        let next = (i + 1) % n;
        let p_end = fillet_ribbons[i].position.evaluate(1.0).point;
        let p_next_start = fillet_ribbons[next].position.evaluate(0.0).point;
        let gap = (p_next_start - p_end).length();

        loop_ribbons.push(fillet_ribbons[i].clone());
        if gap > 1e-6 {
            let shared_normal = edges[i].face_normal_right.normalize();
            let spring = make_planar_spring_ribbon(
                p_end,
                -dirs[i],
                p_next_start,
                dirs[next],
                shared_normal,
                corner - 0.5 * (p_end + p_next_start),
            );
            loop_ribbons.push(spring);
            spring_curve_count += 1;
        }
    }

    // Measure exact cyclic closure gap
    let m = loop_ribbons.len();
    let mut max_loop_gap = 0.0_f64;
    for i in 0..m {
        let a = loop_ribbons[i].position.evaluate(1.0).point;
        let b = loop_ribbons[(i + 1) % m].position.evaluate(0.0).point;
        max_loop_gap = max_loop_gap.max((a - b).length());
    }

    let mut cap =
        MultiSidedPatch::new(loop_ribbons, 1e-7).map_err(|_| FilletError::DegenerateCorner)?;
    cap.fullness = 0.45;
    cap.optimize_interior();

    Ok(GeneralSetbackBlendResult {
        edge_fillets,
        vertex_cap: cap,
        spring_curve_count,
        max_loop_gap,
    })
}

/// Specification of one curved face-pair fillet in a multi-edge `TrimmedSolid` fillet chain.
#[derive(Debug, Clone, Copy)]
pub struct CurvedChainFilletSpec {
    /// Original `TrimmedFaceId` of the first adjacent face before the chain begins.
    pub face_a: TrimmedFaceId,
    /// Original `TrimmedFaceId` of the second adjacent face before the chain begins.
    pub face_b: TrimmedFaceId,
    /// Rolling-ball fillet radius.
    pub radius: f64,
    /// `true` for outer/bore convex rounding; `false` for concave root fillets.
    pub convex: bool,
}

/// Output of applying a multi-edge curved rolling-ball fillet chain to a [`TrimmedSolid`].
#[derive(Debug, Clone)]
pub struct CurvedFilletChainResult {
    pub solid: TrimmedSolid,
    pub fillets: Vec<CurvedFilletResult>,
}

/// Resolves an original `PersistentTag` on a `TrimmedBRep` to all active `TrimmedFaceId`s in
/// `active_faces` that descend from `origin_tag` through zero or more `ProvenanceDag` splits.
fn resolve_tag_to_trimmed_faces(
    tbrep: &TrimmedBRep,
    origin_tag: PersistentTag,
    active_faces: &[TrimmedFaceId],
) -> Vec<TrimmedFaceId> {
    let mut matched = Vec::new();
    for &fid in active_faces {
        let Some(face) = tbrep.faces.get(fid) else {
            continue;
        };
        let mut queue = VecDeque::new();
        let mut seen = HashSet::new();
        queue.push_back(face.tag);
        let mut is_descendant = false;
        while let Some(tag) = queue.pop_front() {
            if !seen.insert(tag) {
                continue;
            }
            if tag == origin_tag {
                is_descendant = true;
                break;
            }
            if let Some(rec) = tbrep.provenance.get(tag) {
                for &parent in &rec.parents {
                    queue.push_back(parent);
                }
            }
        }
        if is_descendant {
            matched.push(fid);
        }
    }
    matched
}

/// Finds all adjacent face pairs `(face_a, face_b)` in a [`TrimmedSolid`] whose 3D trim loops
/// share points within `tol`. Useful for discovering filletable curved edge chains automatically.
pub fn find_trimmed_solid_face_adjacencies(
    tbrep: &TrimmedBRep,
    solid: &TrimmedSolid,
    tol: f64,
) -> Vec<(TrimmedFaceId, TrimmedFaceId)> {
    let n = solid.faces.len();
    let mut face_pts: Vec<Vec<DVec3>> = Vec::with_capacity(n);

    for &fid in &solid.faces {
        let mut pts = Vec::new();
        if let Some(face) = tbrep.faces.get(fid) {
            let mut add_loop = |lid| {
                let poly = tbrep.loop_uv_polygon(lid);
                for uv in poly {
                    pts.push(face.surface.eval(uv.x, uv.y).point);
                }
            };
            add_loop(face.outer_loop);
            for &inner in &face.inner_loops {
                add_loop(inner);
            }
        }
        face_pts.push(pts);
    }

    let tol2 = tol * tol;
    let mut pairs = Vec::new();
    for i in 0..n {
        for j in (i + 1)..n {
            let mut shared = 0usize;
            'outer: for &pa in &face_pts[i] {
                for &pb in &face_pts[j] {
                    if (pa - pb).length_squared() <= tol2 {
                        shared += 1;
                        if shared >= 2 {
                            break 'outer;
                        }
                    }
                }
            }
            if shared >= 2 {
                pairs.push((solid.faces[i], solid.faces[j]));
            }
        }
    }
    pairs
}

/// Applies an ordered multi-edge sequence of exact Choi & Ju rolling-ball curved fillets onto a
/// [`TrimmedSolid`], automatically resolving split face IDs across steps using the built-in
/// `ProvenanceDag` TNP lineage!
pub fn apply_curved_fillet_chain_to_trimmed_solid(
    tbrep: &mut TrimmedBRep,
    solid: &TrimmedSolid,
    chain: &[CurvedChainFilletSpec],
    ssi_cfg: SsiConfig,
    base_feature: FeatureId,
) -> Result<CurvedFilletChainResult, FilletError> {
    if chain.is_empty() {
        return Ok(CurvedFilletChainResult {
            solid: solid.clone(),
            fillets: Vec::new(),
        });
    }

    // Snapshot original persistent tags for every requested face before any splits occur
    let mut tag_specs = Vec::with_capacity(chain.len());
    for spec in chain {
        let tag_a = tbrep
            .faces
            .get(spec.face_a)
            .ok_or(FilletError::DegenerateCorner)?
            .tag;
        let tag_b = tbrep
            .faces
            .get(spec.face_b)
            .ok_or(FilletError::DegenerateCorner)?
            .tag;
        tag_specs.push((tag_a, tag_b, spec.radius, spec.convex));
    }

    let mut current_solid = solid.clone();
    let mut fillets = Vec::with_capacity(chain.len());

    for (step, (tag_a, tag_b, radius, convex)) in tag_specs.into_iter().enumerate() {
        let cands_a = resolve_tag_to_trimmed_faces(tbrep, tag_a, &current_solid.faces);
        let cands_b = resolve_tag_to_trimmed_faces(tbrep, tag_b, &current_solid.faces);
        if cands_a.is_empty() || cands_b.is_empty() {
            return Err(FilletError::DegenerateCorner);
        }

        let mut applied = None;
        'pair_search: for &fa in &cands_a {
            for &fb in &cands_b {
                if fa == fb {
                    continue;
                }
                if let Ok((next_solid, res)) = apply_curved_fillet_to_trimmed_solid(
                    tbrep,
                    &current_solid,
                    fa,
                    fb,
                    radius,
                    convex,
                    ssi_cfg,
                    FeatureId(base_feature.0 + step as u64),
                ) {
                    applied = Some((next_solid, res));
                    break 'pair_search;
                }
            }
        }

        let (next_solid, res) = applied.ok_or(FilletError::DegenerateCorner)?;
        current_solid = next_solid;
        fillets.push(res);
    }

    Ok(CurvedFilletChainResult {
        solid: current_solid,
        fillets,
    })
}

/// One operation in a mixed Fillet + Chamfer edge-blending schedule on a polyhedral [`BRep`] solid.
#[derive(Debug, Clone, Copy)]
pub enum MixedEdgeBlendOp {
    Fillet {
        edge_index: usize,
        radius: f64,
        segments: usize,
    },
    Chamfer {
        edge_index: usize,
        dist_a: f64,
        dist_b: f64,
    },
}

/// Result of executing a mixed sequence of fillets and chamfers on a [`BRep`] solid.
#[derive(Debug, Clone)]
pub struct MixedEdgeBlendResult {
    pub solid: SolidId,
    pub applied_count: usize,
}

/// Applies an ordered mixed schedule of fillets and (symmetric or asymmetric) chamfers onto a
/// closed [`BRep`] solid, tracking surviving edge midpoints & tangent lines across topological
/// splits so chamfer-to-fillet mixed transitions stay closed 2-manifolds.
pub fn apply_mixed_edge_operations(
    brep: &mut BRep,
    solid_id: SolidId,
    ops: &[MixedEdgeBlendOp],
    base_feature: FeatureId,
) -> Result<MixedEdgeBlendResult, FilletError> {
    let initial_edges = brep.extract_sharp_edges(solid_id, 0.15);
    let mut targets = Vec::with_capacity(ops.len());
    for &op in ops {
        let eidx = match op {
            MixedEdgeBlendOp::Fillet { edge_index, .. }
            | MixedEdgeBlendOp::Chamfer { edge_index, .. } => edge_index,
        };
        let e = initial_edges
            .get(eidx)
            .ok_or(FilletError::DegenerateCorner)?;
        let mid = (e.start + e.end) * 0.5;
        let dir = (e.end - e.start).normalize();
        targets.push((mid, dir, op));
    }

    let mut current = solid_id;
    let mut applied_count = 0usize;

    for (step, (orig_mid, orig_dir, op)) in targets.into_iter().enumerate() {
        let cur_edges = brep.extract_sharp_edges(current, 0.15);
        // Locate the surviving edge collinear with `(orig_mid, orig_dir)` closest to `orig_mid`
        let best_edge = cur_edges
            .into_iter()
            .filter(|e| {
                let d = (e.end - e.start).normalize();
                d.dot(orig_dir).abs() > 0.995
            })
            .min_by(|a, b| {
                let da = ((a.start + a.end) * 0.5 - orig_mid).length_squared();
                let db = ((b.start + b.end) * 0.5 - orig_mid).length_squared();
                da.total_cmp(&db)
            })
            .ok_or(FilletError::DegenerateCorner)?;

        let feat = FeatureId(base_feature.0 + step as u64);
        match op {
            MixedEdgeBlendOp::Fillet {
                radius, segments, ..
            } => {
                let res = fillet_brep_edge(brep, current, &best_edge, radius, segments, feat)?;
                current = res.solid;
                applied_count += 1;
            }
            MixedEdgeBlendOp::Chamfer { dist_a, dist_b, .. } => {
                let res =
                    chamfer_brep_edge_asymmetric(brep, current, &best_edge, dist_a, dist_b, feat)?;
                current = res.solid;
                applied_count += 1;
            }
        }
    }

    Ok(MixedEdgeBlendResult {
        solid: current,
        applied_count,
    })
}

#[cfg(test)]
mod tests {
    use std::f64::consts::PI;

    use kernel_brep::{
        BooleanOp, create_trimmed_box, create_trimmed_cylinder, curved_boolean_op,
        validate_trimmed_solid,
    };
    use kernel_math::DVec2;

    use super::*;

    #[test]
    fn general_n_edge_setback_handles_unequal_radii_and_4_edge_pyramid_apex() {
        // 1. 3-edge box corner with UNEQUAL radii (0.8, 1.2, 0.6) and independent setbacks!
        let corner = DVec3::new(5.0, 5.0, 5.0);
        let box_specs = [
            CornerEdgeSpec {
                edge_dir: -DVec3::X,
                edge_length: 5.0,
                face_normal_left: DVec3::Y,
                face_normal_right: DVec3::Z,
                radius: 0.8,
                setback: 1.7,
            },
            CornerEdgeSpec {
                edge_dir: -DVec3::Y,
                edge_length: 5.0,
                face_normal_left: DVec3::Z,
                face_normal_right: DVec3::X,
                radius: 1.2,
                setback: 2.0,
            },
            CornerEdgeSpec {
                edge_dir: -DVec3::Z,
                edge_length: 5.0,
                face_normal_left: DVec3::X,
                face_normal_right: DVec3::Y,
                radius: 0.6,
                setback: 1.5,
            },
        ];
        let blend3 = create_general_n_edge_setback_blend(corner, &box_specs)
            .expect("unequal-radius 3-edge setback succeeds");
        assert_eq!(blend3.edge_fillets.len(), 3);
        assert_eq!(blend3.spring_curve_count, 3);
        assert_eq!(blend3.vertex_cap.sides(), 6);
        assert!(blend3.max_loop_gap < 1e-12);
        let c3 = blend3.vertex_cap.evaluate_point(DVec2::ZERO);
        assert!(c3.x < 5.0 && c3.y < 5.0 && c3.z < 5.0);

        // 2. Non-orthogonal 4-edge square pyramid apex at (0, 0, 4) -> genuine 8-sided setback cap!
        let apex = DVec3::new(0.0, 0.0, 4.0);
        let base_pts = [
            DVec3::new(3.0, 3.0, 0.0),
            DVec3::new(-3.0, 3.0, 0.0),
            DVec3::new(-3.0, -3.0, 0.0),
            DVec3::new(3.0, -3.0, 0.0),
        ];
        // Outward normals of the 4 sloped triangular faces (facing +X, +Y, -X, -Y respectively)
        let face_normals = [
            DVec3::new(4.0, 0.0, 3.0).normalize(),  // +X slope (between base[3] and base[0])
            DVec3::new(0.0, 4.0, 3.0).normalize(),  // +Y slope (between base[0] and base[1])
            DVec3::new(-4.0, 0.0, 3.0).normalize(), // -X slope (between base[1] and base[2])
            DVec3::new(0.0, -4.0, 3.0).normalize(), // -Y slope (between base[2] and base[3])
        ];
        let mut pyr_specs = Vec::with_capacity(4);
        for i in 0..4 {
            pyr_specs.push(CornerEdgeSpec {
                edge_dir: base_pts[i] - apex,
                edge_length: (base_pts[i] - apex).length(),
                face_normal_left: face_normals[i],
                face_normal_right: face_normals[(i + 1) % 4],
                radius: 0.45,
                setback: 1.5,
            });
        }
        let blend4 = create_general_n_edge_setback_blend(apex, &pyr_specs)
            .expect("4-edge pyramid apex setback succeeds");
        assert_eq!(blend4.edge_fillets.len(), 4);
        assert_eq!(blend4.spring_curve_count, 4);
        assert_eq!(blend4.vertex_cap.sides(), 8);
        assert!(blend4.max_loop_gap < 1e-12);
        let c4 = blend4.vertex_cap.evaluate_point(DVec2::ZERO);
        assert!(c4.z < 4.0 && c4.z > 2.0);
    }

    #[test]
    fn curved_fillet_chain_rounds_both_top_and_bottom_rims_of_drilled_block_via_tnp() {
        let mut tbrep = TrimmedBRep::new();
        let bx = create_trimmed_box(
            &mut tbrep,
            DVec3::new(-2.0, -2.0, 0.0),
            DVec3::new(2.0, 2.0, 2.4),
            FeatureId(1),
        );
        let cyl = create_trimmed_cylinder(
            &mut tbrep,
            DVec3::new(0.0, 0.0, -1.0),
            0.8,
            4.5,
            FeatureId(2),
        );
        let drilled = curved_boolean_op(
            &mut tbrep,
            &bx,
            &cyl,
            BooleanOp::Difference,
            SsiConfig::default(),
            FeatureId(3),
        );

        let adj = find_trimmed_solid_face_adjacencies(&tbrep, &drilled, 0.08);
        assert!(!adj.is_empty());

        let bore_fid = *drilled.faces.last().unwrap();
        let top_fid = drilled
            .faces
            .iter()
            .copied()
            .find(|&fid| {
                let f = tbrep.faces.get(fid).unwrap();
                matches!(f.surface, kernel_brep::SurfaceGeom::Plane(p) if (p.origin.z - 2.4).abs() < 1e-4)
            })
            .unwrap();
        let bot_fid = drilled
            .faces
            .iter()
            .copied()
            .find(|&fid| {
                let f = tbrep.faces.get(fid).unwrap();
                matches!(f.surface, kernel_brep::SurfaceGeom::Plane(p) if p.origin.z.abs() < 1e-4)
            })
            .unwrap();

        let chain_res = apply_curved_fillet_chain_to_trimmed_solid(
            &mut tbrep,
            &drilled,
            &[
                CurvedChainFilletSpec {
                    face_a: top_fid,
                    face_b: bore_fid,
                    radius: 0.25,
                    convex: true,
                },
                CurvedChainFilletSpec {
                    face_a: bot_fid,
                    face_b: bore_fid,
                    radius: 0.25,
                    convex: true,
                },
            ],
            SsiConfig {
                step_size: 0.2,
                ..SsiConfig::default()
            },
            FeatureId(10),
        )
        .expect("dual-rim curved fillet chain succeeds via TNP");

        assert_eq!(chain_res.fillets.len(), 2);
        let rep = validate_trimmed_solid(&mut tbrep, &chain_res.solid, 18, 12, 0.08);
        let drilled_vol = 16.0 * 2.4 - PI * 0.8 * 0.8 * 2.4;
        assert!(
            rep.signed_volume > 0.0 && rep.signed_volume < drilled_vol,
            "Dual-filleted block volume ({:.4}) must be positive and smaller than sharp drilled block ({drilled_vol:.4})",
            rep.signed_volume
        );
    }

    #[test]
    fn mixed_fillet_and_chamfer_operations_preserve_watertight_manifold() {
        let mut brep = BRep::new();
        let bx = brep.create_box(DVec3::ZERO, DVec3::new(6.0, 4.0, 3.0), FeatureId(1));
        let edges = brep.extract_sharp_edges(bx, 0.2);

        // Pick top +Y edge (z=3, y=4) for fillet and top -Y edge (z=3, y=0) for asymmetric chamfer
        let e_fillet = edges
            .iter()
            .position(|e| {
                (e.start.z - 3.0).abs() < 1e-4
                    && (e.end.z - 3.0).abs() < 1e-4
                    && (e.start.y - 4.0).abs() < 1e-4
            })
            .unwrap();
        let e_chamfer = edges
            .iter()
            .position(|e| {
                (e.start.z - 3.0).abs() < 1e-4
                    && (e.end.z - 3.0).abs() < 1e-4
                    && e.start.y.abs() < 1e-4
            })
            .unwrap();

        let res = apply_mixed_edge_operations(
            &mut brep,
            bx,
            &[
                MixedEdgeBlendOp::Chamfer {
                    edge_index: e_chamfer,
                    dist_a: 0.4,
                    dist_b: 0.8,
                },
                MixedEdgeBlendOp::Fillet {
                    edge_index: e_fillet,
                    radius: 0.5,
                    segments: 8,
                },
            ],
            FeatureId(2),
        )
        .expect("mixed chamfer + fillet succeeds");

        assert_eq!(res.applied_count, 2);
        let rep = brep.validate_solid(res.solid);
        assert!(
            rep.is_closed_manifold && rep.unmatched_half_edges == 0 && rep.euler_characteristic == 2,
            "Mixed blend manifold failure: {rep:?}"
        );
    }
}
