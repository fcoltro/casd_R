use std::collections::{HashMap, HashSet};

use kernel_math::{DVec2, DVec3, IntervalBox3};

use crate::arena::{FaceId, FeatureId, SolidId, TrimmedFaceId};
use crate::curved_boolean::{SolidOracle, TrimmedSolid, tessellate_trimmed_solid};
use crate::direct_edit::delete_faces_and_heal;
use crate::provenance::ProvenanceOp;
use crate::topology::{BRep, SurfaceGeom};
use crate::trimmed::TrimmedBRep;

/// High-level manufacturing CAD feature automatically recognized on a `BRep` or `TrimmedSolid`.
#[derive(Debug, Clone)]
pub enum RecognizedFeature {
    /// Beveled planar chamfer strip connecting two angled faces.
    Chamfer {
        face_ids: Vec<FaceId>,
        width: f64,
        dihedral_deg: f64,
    },
    /// Smooth tangent-continuous rolling-ball fillet strip (`surface_group > 0`).
    FilletStrip {
        surface_group: u64,
        face_ids: Vec<FaceId>,
        approx_radius: f64,
    },
    /// Recessed planar pocket (floor bounded purely by concave edges + surrounding side walls).
    RecessedPocket {
        floor_face: FaceId,
        wall_faces: Vec<FaceId>,
        depth: f64,
        floor_area: f64,
    },
    /// Exact analytic cylindrical bore / through-hole on a hybrid `TrimmedSolid`.
    CylindricalHole {
        face_id: TrimmedFaceId,
        axis_origin: DVec3,
        axis_dir: DVec3,
        radius: f64,
        depth: f64,
    },
    /// Exact analytic external cylindrical boss / shaft on a hybrid `TrimmedSolid`.
    CylindricalBoss {
        face_id: TrimmedFaceId,
        axis_origin: DVec3,
        axis_dir: DVec3,
        radius: f64,
        height: f64,
    },
    /// Curved freeform / toroidal fillet blend face on a hybrid `TrimmedSolid`.
    CurvedFilletBlend { face_id: TrimmedFaceId },
}

/// Summary report returned by automatic CAD feature recognition.
#[derive(Debug, Clone, Default)]
pub struct FeatureRecognitionReport {
    pub features: Vec<RecognizedFeature>,
    pub chamfer_count: usize,
    pub fillet_count: usize,
    pub pocket_count: usize,
    pub hole_count: usize,
    pub boss_count: usize,
}

fn face_polygon_area(brep: &BRep, fid: FaceId) -> f64 {
    let Some(face) = brep.faces.get(fid) else {
        return 0.0;
    };
    let pts: Vec<DVec3> = face
        .vertices
        .iter()
        .filter_map(|&v| brep.vertices.get(v).map(|vt| vt.point))
        .collect();
    if pts.len() < 3 {
        return 0.0;
    }
    let mut cross_sum = DVec3::ZERO;
    for i in 1..(pts.len() - 1) {
        cross_sum += (pts[i] - pts[0]).cross(pts[i + 1] - pts[0]);
    }
    0.5 * cross_sum.length()
}

/// Automatically recognizes manufacturing features (chamfers, smooth fillet strips, and recessed
/// pockets) directly from the face-edge topology of a closed polyhedral [`BRep`] solid.
pub fn recognize_brep_features(brep: &BRep, solid_id: SolidId) -> FeatureRecognitionReport {
    let mut report = FeatureRecognitionReport::default();
    let Some(solid) = brep.solids.get(solid_id) else {
        return report;
    };

    // 1. Group smooth curved fillet strips by `surface_group > 0`
    let mut groups: HashMap<u64, Vec<FaceId>> = HashMap::new();
    for &fid in &solid.faces {
        if let Some(f) = brep.faces.get(fid)
            && f.surface_group > 0
        {
            groups.entry(f.surface_group).or_default().push(fid);
        }
    }
    for (gid, fids) in groups {
        if fids.len() >= 2 {
            // Estimate radius from facet width and angle between first two facets
            let n0 = brep.faces.get(fids[0]).unwrap().normal.normalize();
            let n1 = brep.faces.get(fids[1]).unwrap().normal.normalize();
            let ang = n0.dot(n1).clamp(-1.0, 1.0).acos();
            let c0 = brep.face_centroid(fids[0]);
            let c1 = brep.face_centroid(fids[1]);
            let approx_r = if ang > 1e-3 {
                (c1 - c0).length() / (2.0 * (0.5 * ang).sin())
            } else {
                0.0
            };
            report.features.push(RecognizedFeature::FilletStrip {
                surface_group: gid,
                face_ids: fids,
                approx_radius: approx_r,
            });
            report.fillet_count += 1;
        }
    }

    // 2. Build topological sharp-edge adjacency per face
    let edges = brep.extract_sharp_edges(solid_id, 0.05);
    let mut face_edges: HashMap<FaceId, Vec<usize>> = HashMap::new();
    for (ei, e) in edges.iter().enumerate() {
        face_edges.entry(e.face_a_id).or_default().push(ei);
        face_edges.entry(e.face_b_id).or_default().push(ei);
    }

    // 3. Detect planar Chamfers: 4-vertex bevel face whose two opposite long edges are convex
    //    with acute bevel dihedral (15°..70°) between two angled parent faces!
    let mut claimed_chamfers: HashSet<FaceId> = HashSet::new();
    for &fid in &solid.faces {
        let Some(face) = brep.faces.get(fid) else {
            continue;
        };
        if face.surface_group != 0 || face.vertices.len() != 4 {
            continue;
        }
        let Some(e_idxs) = face_edges.get(&fid) else {
            continue;
        };
        let bevel_edges: Vec<_> = e_idxs
            .iter()
            .map(|&ei| &edges[ei])
            .filter(|e| {
                let deg = e.dihedral_rad.to_degrees();
                e.is_convex && (15.0..=70.0).contains(&deg)
            })
            .collect();
        if bevel_edges.len() >= 2 {
            // Confirm two bevel edges are nearly parallel (strip geometry)
            let d0 = (bevel_edges[0].end - bevel_edges[0].start).normalize();
            let pair = bevel_edges.iter().skip(1).find(|e| {
                let d1 = (e.end - e.start).normalize();
                d0.dot(d1).abs() > 0.95
            });
            if let Some(e1) = pair {
                let e0 = bevel_edges[0];
                let m0 = (e0.start + e0.end) * 0.5;
                let m1 = (e1.start + e1.end) * 0.5;
                let width = (m1 - m0).length();
                let avg_deg = 0.5 * (e0.dihedral_rad + e1.dihedral_rad).to_degrees();
                claimed_chamfers.insert(fid);
                report.features.push(RecognizedFeature::Chamfer {
                    face_ids: vec![fid],
                    width,
                    dihedral_deg: avg_deg,
                });
                report.chamfer_count += 1;
            }
        }
    }

    // 4. Detect Recessed Pockets: planar face whose incident sharp edges are ALL concave!
    for &fid in &solid.faces {
        if claimed_chamfers.contains(&fid) {
            continue;
        }
        let Some(face) = brep.faces.get(fid) else {
            continue;
        };
        if face.surface_group != 0 {
            continue;
        }
        let Some(e_idxs) = face_edges.get(&fid) else {
            continue;
        };
        if e_idxs.len() >= 3 && e_idxs.iter().all(|&ei| !edges[ei].is_convex) {
            let mut wall_set = HashSet::new();
            let mut wall_faces = Vec::new();
            let floor_n = face.normal.normalize();
            let floor_c = brep.face_centroid(fid);
            let mut max_depth = 0.0_f64;

            for &ei in e_idxs {
                let e = &edges[ei];
                let other = if e.face_a_id == fid {
                    e.face_b_id
                } else {
                    e.face_a_id
                };
                if wall_set.insert(other) {
                    wall_faces.push(other);
                    if let Some(wf) = brep.faces.get(other) {
                        for &vid in &wf.vertices {
                            let pt = brep.vertices.get(vid).unwrap().point;
                            let h = (pt - floor_c).dot(floor_n);
                            if h > max_depth {
                                max_depth = h;
                            }
                        }
                    }
                }
            }

            report.features.push(RecognizedFeature::RecessedPocket {
                floor_face: fid,
                wall_faces,
                depth: max_depth,
                floor_area: face_polygon_area(brep, fid),
            });
            report.pocket_count += 1;
        }
    }

    report
}

/// Automatically recognizes exact analytic cylindrical holes, cylindrical bosses, and curved
/// fillet blends directly on a hybrid analytic/NURBS [`TrimmedSolid`].
pub fn recognize_trimmed_features(
    tbrep: &TrimmedBRep,
    solid: &TrimmedSolid,
) -> FeatureRecognitionReport {
    let mut report = FeatureRecognitionReport::default();

    for &fid in &solid.faces {
        let Some(face) = tbrep.faces.get(fid) else {
            continue;
        };
        match &face.surface {
            SurfaceGeom::Cylinder(cyl) => {
                // Determine trimmed axial span from outer loop v-coordinates
                let poly = tbrep.loop_uv_polygon(face.outer_loop);
                let (v_min, v_max) = poly.iter().fold(
                    (f64::INFINITY, f64::NEG_INFINITY),
                    |(lo, hi), uv| (lo.min(uv.y), hi.max(uv.y)),
                );
                let span = if v_min.is_finite() && v_max.is_finite() {
                    (v_max - v_min).abs()
                } else {
                    cyl.height
                };
                // Natural Cylinder du × dv normal points OUTWARD away from axis;
                // `orientation == false` flips normal INWARD -> internal CylindricalHole!
                if !face.orientation {
                    report.features.push(RecognizedFeature::CylindricalHole {
                        face_id: fid,
                        axis_origin: cyl.frame.origin,
                        axis_dir: cyl.frame.z_axis,
                        radius: cyl.radius,
                        depth: span,
                    });
                    report.hole_count += 1;
                } else {
                    report.features.push(RecognizedFeature::CylindricalBoss {
                        face_id: fid,
                        axis_origin: cyl.frame.origin,
                        axis_dir: cyl.frame.z_axis,
                        radius: cyl.radius,
                        height: span,
                    });
                    report.boss_count += 1;
                }
            }
            SurfaceGeom::Nurbs(_) | SurfaceGeom::Torus(_) => {
                report
                    .features
                    .push(RecognizedFeature::CurvedFilletBlend { face_id: fid });
                report.fillet_count += 1;
            }
            _ => {}
        }
    }

    report
}

/// Automated CAD **Defeaturing** for CAE/FEA simplification on a polyhedral [`BRep`] solid:
/// recognizes small chamfers and/or recessed pockets up to `max_feature_size`, deletes their
/// faces, and heals the surrounding faces cleanly via [`delete_faces_and_heal`].
///
/// Returns `(defeatured_solid_id, features_removed)`.
pub fn defeature_brep_solid(
    brep: &mut BRep,
    solid_id: SolidId,
    remove_chamfers: bool,
    remove_pockets: bool,
    max_feature_size: f64,
    feature: FeatureId,
) -> Result<(SolidId, usize), &'static str> {
    let rec = recognize_brep_features(brep, solid_id);
    let mut to_remove: Vec<FaceId> = Vec::new();
    let mut count = 0usize;

    for feat in &rec.features {
        match feat {
            RecognizedFeature::Chamfer {
                face_ids, width, ..
            } if remove_chamfers && *width <= max_feature_size => {
                to_remove.extend_from_slice(face_ids);
                count += 1;
            }
            RecognizedFeature::RecessedPocket {
                floor_face,
                wall_faces,
                depth,
                ..
            } if remove_pockets && *depth <= max_feature_size => {
                to_remove.push(*floor_face);
                to_remove.extend_from_slice(wall_faces);
                count += 1;
            }
            _ => {}
        }
    }

    if to_remove.is_empty() {
        return Ok((solid_id, 0));
    }

    let healed = delete_faces_and_heal(brep, solid_id, &to_remove, feature)?;
    Ok((healed, count))
}

/// Automated **Curved Hole Defeaturing** on a hybrid [`TrimmedSolid`]:
/// removes all recognized `CylindricalHole` bore faces with `radius <= max_radius` AND automatically
/// heals adjacent faces by removing their corresponding inner hole `FACE_BOUND` trim loops!
///
/// Returns `(healed_trimmed_solid, holes_removed)`.
pub fn defeature_trimmed_holes(
    tbrep: &mut TrimmedBRep,
    solid: &TrimmedSolid,
    max_radius: f64,
    feature: FeatureId,
) -> (TrimmedSolid, usize) {
    let rec = recognize_trimmed_features(tbrep, solid);
    let mut removed_holes: Vec<(TrimmedFaceId, DVec3, DVec3, f64)> = Vec::new();
    for feat in rec.features {
        if let RecognizedFeature::CylindricalHole {
            face_id,
            axis_origin,
            axis_dir,
            radius,
            ..
        } = feat
            && radius <= max_radius
        {
            removed_holes.push((face_id, axis_origin, axis_dir.normalize(), radius));
        }
    }
    if removed_holes.is_empty() {
        return (solid.clone(), 0);
    }

    let removed_ids: HashSet<TrimmedFaceId> = removed_holes.iter().map(|h| h.0).collect();
    let mut new_faces = Vec::with_capacity(solid.faces.len());

    for &fid in &solid.faces {
        if removed_ids.contains(&fid) {
            continue;
        }
        let Some(face) = tbrep.faces.get(fid).cloned() else {
            continue;
        };
        if face.inner_loops.is_empty() {
            new_faces.push(fid);
            continue;
        }

        // Filter out any inner hole loop whose 3D points lie on a removed hole cylinder!
        let mut kept_inners: Vec<Vec<DVec2>> = Vec::new();
        let mut dropped_any = false;
        for &ilid in &face.inner_loops {
            let poly_uv = tbrep.loop_uv_polygon(ilid);
            let pts_3d: Vec<DVec3> = poly_uv
                .iter()
                .map(|uv| face.surface.eval(uv.x, uv.y).point)
                .collect();
            let belongs_to_removed_hole = removed_holes.iter().any(|&(_, orig, axis, r)| {
                !pts_3d.is_empty()
                    && pts_3d.iter().all(|&p| {
                        let d = p - orig;
                        let perp = d - axis * d.dot(axis);
                        (perp.length() - r).abs() < (0.05 * r).max(1e-2)
                    })
            });
            if belongs_to_removed_hole {
                dropped_any = true;
            } else {
                kept_inners.push(poly_uv);
            }
        }

        if dropped_any {
            let outer_uv = tbrep.loop_uv_polygon(face.outer_loop);
            let healed_fid = tbrep.add_trimmed_face_with_loops(
                face.surface,
                outer_uv,
                kept_inners,
                face.orientation,
                feature,
                ProvenanceOp::Survived,
                vec![face.tag],
                "defeatured_cap",
            );
            new_faces.push(healed_fid);
        } else {
            new_faces.push(fid);
        }
    }

    // Reconstruct watertight Polyhedron oracle from the healed solid's tessellation
    let temp = TrimmedSolid {
        faces: new_faces.clone(),
        oracle: solid.oracle.clone(),
    };
    let mesh = tessellate_trimmed_solid(tbrep, &temp, 16, 12);
    let triangles: Vec<[DVec3; 3]> = mesh
        .triangles
        .iter()
        .map(|&[a, b, c]| {
            [
                mesh.positions[a as usize],
                mesh.positions[b as usize],
                mesh.positions[c as usize],
            ]
        })
        .collect();
    let bbox = if mesh.positions.is_empty() {
        IntervalBox3::from_points(&[DVec3::ZERO])
    } else {
        IntervalBox3::from_points(&mesh.positions)
    };

    (
        TrimmedSolid {
            faces: new_faces,
            oracle: SolidOracle::Polyhedron { triangles, bbox },
        },
        removed_holes.len(),
    )
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::boolean::BooleanOp;
    use crate::curved_boolean::{
        create_trimmed_box, create_trimmed_cylinder, curved_boolean_op, mesh_signed_volume,
    };
    use crate::direct_edit::imprint_and_offset_face;
    use kernel_ssi::SsiConfig;

    #[test]
    fn recognizes_pockets_and_curved_holes_and_defeatures_trimmed_hole_back_to_full_box() {
        // 1. Polyhedral pocket recognition on imprinted recessed pocket
        let mut brep = BRep::new();
        let bx = brep.create_box(DVec3::ZERO, DVec3::new(6.0, 6.0, 3.0), FeatureId(1));
        let top = brep
            .solids
            .get(bx)
            .unwrap()
            .faces
            .iter()
            .copied()
            .find(|&fid| brep.faces.get(fid).unwrap().normal.z > 0.9)
            .unwrap();
        let pocket_poly = [
            DVec3::new(2.0, 2.0, 3.0),
            DVec3::new(4.0, 2.0, 3.0),
            DVec3::new(4.0, 4.0, 3.0),
            DVec3::new(2.0, 4.0, 3.0),
        ];
        let (with_pocket, _) =
            imprint_and_offset_face(&mut brep, bx, top, &pocket_poly, -1.2, FeatureId(2)).unwrap();
        let rec = recognize_brep_features(&brep, with_pocket);
        assert_eq!(rec.pocket_count, 1, "Must recognize 1 recessed pocket: {rec:?}");
        if let RecognizedFeature::RecessedPocket { depth, floor_area, .. } = &rec.features[0] {
            assert!((*depth - 1.2).abs() < 1e-5);
            assert!((*floor_area - 4.0).abs() < 1e-5);
        } else {
            panic!("Expected RecessedPocket");
        }

        // 2. Curved TrimmedSolid hole recognition + automated hole defeaturing back to exact 32.0!
        let mut tbrep = TrimmedBRep::new();
        let tbx = create_trimmed_box(
            &mut tbrep,
            DVec3::new(-2.0, -2.0, 0.0),
            DVec3::new(2.0, 2.0, 2.0),
            FeatureId(10),
        );
        let tcyl = create_trimmed_cylinder(
            &mut tbrep,
            DVec3::new(0.0, 0.0, -1.0),
            0.7,
            4.0,
            FeatureId(11),
        );
        let drilled = curved_boolean_op(
            &mut tbrep,
            &tbx,
            &tcyl,
            BooleanOp::Difference,
            SsiConfig::default(),
            FeatureId(12),
        );
        let trec = recognize_trimmed_features(&tbrep, &drilled);
        assert_eq!(trec.hole_count, 1);

        let (healed, removed) = defeature_trimmed_holes(&mut tbrep, &drilled, 1.0, FeatureId(13));
        assert_eq!(removed, 1);
        assert_eq!(healed.faces.len(), 6);
        let vol = mesh_signed_volume(&tessellate_trimmed_solid(&tbrep, &healed, 12, 12));
        assert!(
            (vol - 32.0).abs() < 1e-6,
            "Defeatured block should restore exact solid box volume 32.0, got {vol:.6}"
        );
    }
}
