use std::collections::HashMap;

use kernel_math::DVec3;

use crate::arena::{FaceId, FeatureId, SolidId};
use crate::boolean::{BooleanOp, boolean_op};
use crate::topology::BRep;

/// Mold-side & draftability classification of a B-Rep face relative to a mold pull direction.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum MoldFaceClass {
    /// Upper mold half (`n · pull_dir > 0` and visible unobstructed along `+pull_dir`).
    Cavity,
    /// Lower mold half (`n · pull_dir < 0` and visible unobstructed along `-pull_dir`).
    Core,
    /// Zero-draft vertical wall (`|n · pull_dir| ≈ 0`).
    ShutOff,
    /// Geometrically trapped overhang / shadowed pocket requiring a side-action slider or lifter.
    Undercut,
}

/// Complete injection-molding / casting manufacturability report for a closed [`BRep`] solid.
#[derive(Debug, Clone)]
pub struct MoldAnalysisReport {
    pub pull_dir: DVec3,
    pub cavity_faces: Vec<FaceId>,
    pub core_faces: Vec<FaceId>,
    pub shutoff_faces: Vec<FaceId>,
    pub undercut_faces: Vec<FaceId>,
    pub insufficient_draft_faces: Vec<FaceId>,
    /// 3D edge segments forming the silhouette parting line separating Cavity from Core/ShutOff.
    pub parting_edges: Vec<[DVec3; 2]>,
    pub min_draft_angle_deg: f64,
    pub has_undercuts: bool,
}

fn ray_hits_triangle(origin: DVec3, dir: DVec3, tri: [DVec3; 3]) -> Option<f64> {
    let e1 = tri[1] - tri[0];
    let e2 = tri[2] - tri[0];
    let h = dir.cross(e2);
    let det = e1.dot(h);
    if det.abs() < 1e-13 {
        return None;
    }
    let inv = 1.0 / det;
    let s = origin - tri[0];
    let u = inv * s.dot(h);
    if !(-1e-9..=1.0 + 1e-9).contains(&u) {
        return None;
    }
    let q = s.cross(e1);
    let v = inv * dir.dot(q);
    if v < -1e-9 || u + v > 1.0 + 1e-9 {
        return None;
    }
    let t = inv * e2.dot(q);
    if t > 1e-4 { Some(t) } else { None }
}

/// Performs **Moldability, Draft-Angle, Undercut Visibility & Parting-Line Analysis** along
/// `pull_dir` on a closed [`BRep`] solid:
/// - Classifies every face into `Cavity`, `Core`, `ShutOff`, or `Undercut` (using exact ray
///   occlusion along `±pull_dir` to detect trapped overhangs & side-recess undercuts!),
/// - Flags any side wall whose draft angle is below `min_required_draft_deg`,
/// - Extracts all 3D silhouette **parting-line edges** separating the Cavity and Core halves.
pub fn analyze_moldability(
    brep: &BRep,
    solid_id: SolidId,
    pull_dir: DVec3,
    min_required_draft_deg: f64,
) -> MoldAnalysisReport {
    let pull = if pull_dir.length() > 1e-12 {
        pull_dir.normalize()
    } else {
        DVec3::Z
    };
    let mut report = MoldAnalysisReport {
        pull_dir: pull,
        cavity_faces: Vec::new(),
        core_faces: Vec::new(),
        shutoff_faces: Vec::new(),
        undercut_faces: Vec::new(),
        insufficient_draft_faces: Vec::new(),
        parting_edges: Vec::new(),
        min_draft_angle_deg: 90.0,
        has_undercuts: false,
    };

    let Some(solid) = brep.solids.get(solid_id) else {
        return report;
    };

    // Triangulate each face independently so we know which face owns every occluding triangle
    let mut face_tris: Vec<(FaceId, Vec<[DVec3; 3]>)> = Vec::with_capacity(solid.faces.len());
    for &fid in &solid.faces {
        let Some(face) = brep.faces.get(fid) else {
            continue;
        };
        let pts: Vec<DVec3> = face
            .vertices
            .iter()
            .filter_map(|&v| brep.vertices.get(v).map(|vt| vt.point))
            .collect();
        let mut tris = Vec::new();
        for i in 1..pts.len().saturating_sub(1) {
            tris.push([pts[0], pts[i], pts[i + 1]]);
        }
        face_tris.push((fid, tris));
    }

    let is_occluded = |self_fid: FaceId, origin: DVec3, dir: DVec3| -> bool {
        for (other_fid, tris) in &face_tris {
            if *other_fid == self_fid {
                continue;
            }
            for &tri in tris {
                if ray_hits_triangle(origin, dir, tri).is_some() {
                    return true;
                }
            }
        }
        false
    };

    const SHUTOFF_SIN: f64 = 0.0035; // ~0.2°
    let mut class_map: HashMap<FaceId, MoldFaceClass> = HashMap::with_capacity(solid.faces.len());

    for &fid in &solid.faces {
        let Some(face) = brep.faces.get(fid) else {
            continue;
        };
        let n = face.normal.normalize();
        let proj = n.dot(pull).clamp(-1.0, 1.0);
        let draft_deg = proj.abs().asin().to_degrees();
        if draft_deg < 89.0 {
            report.min_draft_angle_deg = report.min_draft_angle_deg.min(draft_deg);
            if draft_deg + 1e-4 < min_required_draft_deg {
                report.insufficient_draft_faces.push(fid);
            }
        }

        let cen = brep.face_centroid(fid);
        let probe = cen + n * 1e-4;
        let cls = if proj > SHUTOFF_SIN {
            if is_occluded(fid, probe, pull) {
                MoldFaceClass::Undercut
            } else {
                MoldFaceClass::Cavity
            }
        } else if proj < -SHUTOFF_SIN {
            if is_occluded(fid, probe, -pull) {
                MoldFaceClass::Undercut
            } else {
                MoldFaceClass::Core
            }
        } else {
            // Vertical shut-off wall: undercut if occluded in BOTH +pull and -pull directions!
            if is_occluded(fid, probe, pull) && is_occluded(fid, probe, -pull) {
                MoldFaceClass::Undercut
            } else {
                MoldFaceClass::ShutOff
            }
        };

        class_map.insert(fid, cls);
        match cls {
            MoldFaceClass::Cavity => report.cavity_faces.push(fid),
            MoldFaceClass::Core => report.core_faces.push(fid),
            MoldFaceClass::ShutOff => report.shutoff_faces.push(fid),
            MoldFaceClass::Undercut => {
                report.undercut_faces.push(fid);
                report.has_undercuts = true;
            }
        }
    }

    // Extract silhouette parting-line edges separating Cavity from Core (or Core from ShutOff)
    let edges = brep.extract_sharp_edges(solid_id, 0.05);
    for e in edges {
        let ca = class_map.get(&e.face_a_id).copied();
        let cb = class_map.get(&e.face_b_id).copied();
        if matches!(
            (ca, cb),
            (Some(MoldFaceClass::Cavity), Some(MoldFaceClass::Core))
                | (Some(MoldFaceClass::Core), Some(MoldFaceClass::Cavity))
                | (Some(MoldFaceClass::Cavity), Some(MoldFaceClass::ShutOff))
                | (Some(MoldFaceClass::ShutOff), Some(MoldFaceClass::Cavity))
        ) {
            report.parting_edges.push([e.start, e.end]);
        }
    }

    report
}

/// Generates watertight **Upper Cavity** and **Lower Core** injection-mold tooling blocks around
/// `part_solid`, split along horizontal parting plane `z = parting_z` with uniform XY/Z stock
/// wall thickness `block_padding`.
///
/// Guarantees exact volume conservation: `V(cavity) + V(core) + V(part) == V(stock_block)`.
pub fn split_mold_core_cavity(
    brep: &mut BRep,
    part_solid: SolidId,
    block_padding: f64,
    parting_z: f64,
    feature: FeatureId,
) -> Result<(SolidId, SolidId), &'static str> {
    if block_padding <= 1e-4 {
        return Err("block_padding must be positive");
    }
    let solid = brep
        .solids
        .get(part_solid)
        .ok_or("invalid part_solid")?
        .clone();

    let mut bmin = DVec3::splat(f64::INFINITY);
    let mut bmax = DVec3::splat(f64::NEG_INFINITY);
    for &fid in &solid.faces {
        if let Some(f) = brep.faces.get(fid) {
            for &vid in &f.vertices {
                if let Some(v) = brep.vertices.get(vid) {
                    bmin = DVec3::new(
                        bmin.x.min(v.point.x),
                        bmin.y.min(v.point.y),
                        bmin.z.min(v.point.z),
                    );
                    bmax = DVec3::new(
                        bmax.x.max(v.point.x),
                        bmax.y.max(v.point.y),
                        bmax.z.max(v.point.z),
                    );
                }
            }
        }
    }
    if !bmin.x.is_finite() {
        return Err("empty part solid");
    }

    let z_lo = bmin.z - block_padding;
    let z_hi = bmax.z + block_padding;
    if parting_z <= z_lo + 1e-4 || parting_z >= z_hi - 1e-4 {
        return Err("parting_z must lie strictly between mold block bottom and top");
    }

    let pad_xy = DVec3::new(block_padding, block_padding, 0.0);
    let cavity_stock = brep.create_box(
        DVec3::new(bmin.x - pad_xy.x, bmin.y - pad_xy.y, parting_z),
        DVec3::new(bmax.x + pad_xy.x, bmax.y + pad_xy.y, z_hi),
        feature,
    );
    let core_stock = brep.create_box(
        DVec3::new(bmin.x - pad_xy.x, bmin.y - pad_xy.y, z_lo),
        DVec3::new(bmax.x + pad_xy.x, bmax.y + pad_xy.y, parting_z),
        FeatureId(feature.0 + 1),
    );

    let cavity_block = boolean_op(
        brep,
        cavity_stock,
        part_solid,
        BooleanOp::Difference,
        FeatureId(feature.0 + 2),
    )
    .ok_or("cavity block boolean subtraction failed")?;
    let core_block = boolean_op(
        brep,
        core_stock,
        part_solid,
        BooleanOp::Difference,
        FeatureId(feature.0 + 3),
    )
    .ok_or("core block boolean subtraction failed")?;

    Ok((cavity_block, core_block))
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::features::apply_draft_to_faces;

    #[test]
    fn moldability_detects_draft_undercuts_parting_line_and_splits_core_cavity_exact_volume() {
        // 1. Clean 8° drafted part -> ZERO undercuts, 4 parting-line edges, exact core+cavity split!
        let mut brep = BRep::new();
        let raw = brep.create_box(DVec3::ZERO, DVec3::new(6.0, 4.0, 2.0), FeatureId(1));
        let sides: Vec<_> = brep
            .solids
            .get(raw)
            .unwrap()
            .faces
            .iter()
            .copied()
            .filter(|&fid| brep.faces.get(fid).unwrap().normal.z.abs() < 0.5)
            .collect();
        let part = apply_draft_to_faces(
            &mut brep,
            raw,
            &sides,
            DVec3::ZERO,
            DVec3::Z,
            8.0_f64.to_radians(),
            FeatureId(2),
        )
        .unwrap();

        let rep = analyze_moldability(&brep, part, DVec3::Z, 3.0);
        assert!(!rep.has_undercuts);
        assert!(rep.insufficient_draft_faces.is_empty());
        assert!((rep.min_draft_angle_deg - 8.0).abs() < 1e-5);
        assert_eq!(rep.parting_edges.len(), 4);

        let (cavity, core) = split_mold_core_cavity(&mut brep, part, 2.0, 0.5, FeatureId(10))
            .expect("core/cavity split succeeds");
        let rep_cav = brep.validate_solid(cavity);
        let rep_cor = brep.validate_solid(core);
        assert!(rep_cav.is_closed_manifold && rep_cav.unmatched_half_edges == 0);
        assert!(rep_cor.is_closed_manifold && rep_cor.unmatched_half_edges == 0);

        // Total stock dimensions: (6 + 4) x (4 + 4) x (2 + 4) = 10 * 8 * 6 = 480.0
        let total_vol =
            brep.solid_volume(cavity) + brep.solid_volume(core) + brep.solid_volume(part);
        assert!(
            (total_vol - 480.0).abs() < 1e-4,
            "Mold conservation V(cav)+V(core)+V(part) expected 480.0, got {total_vol:.6}"
        );

        // 2. C-channel overhang along +X -> MUST detect trapped interior faces as Undercuts!
        let outer = brep.create_box(DVec3::ZERO, DVec3::new(4.0, 4.0, 4.0), FeatureId(20));
        let side_slot = brep.create_box(
            DVec3::new(1.5, -1.0, 1.0),
            DVec3::new(5.0, 5.0, 3.0),
            FeatureId(21),
        );
        let c_part = boolean_op(&mut brep, outer, side_slot, BooleanOp::Difference, FeatureId(22))
            .unwrap();
        let uc_rep = analyze_moldability(&brep, c_part, DVec3::Z, 1.0);
        assert!(
            uc_rep.has_undercuts && !uc_rep.undercut_faces.is_empty(),
            "Side slot overhang MUST be flagged as Undercut along +Z pull: {uc_rep:?}"
        );
    }
}
