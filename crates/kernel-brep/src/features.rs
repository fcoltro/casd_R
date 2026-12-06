use std::collections::{HashMap, HashSet};

use kernel_geom::Plane;
use kernel_math::{DVec2, DVec3};

use crate::arena::{FaceId, FeatureId, SolidId, VertexId};
use crate::boolean::{BooleanOp, boolean_op};
use crate::provenance::ProvenanceOp;
use crate::topology::{BRep, Face, Solid, SurfaceGeom};

/// Solves a 3×3 linear system `M * x = b` via Cramer's rule / Gaussian elimination.
fn solve_3x3(m: [[f64; 3]; 3], b: [f64; 3]) -> Option<DVec3> {
    let det = m[0][0] * (m[1][1] * m[2][2] - m[1][2] * m[2][1])
        - m[0][1] * (m[1][0] * m[2][2] - m[1][2] * m[2][0])
        + m[0][2] * (m[1][0] * m[2][1] - m[1][1] * m[2][0]);
    if det.abs() < 1e-12 {
        return None;
    }
    let inv = 1.0 / det;
    let dx = b[0] * (m[1][1] * m[2][2] - m[1][2] * m[2][1])
        - m[0][1] * (b[1] * m[2][2] - m[1][2] * b[2])
        + m[0][2] * (b[1] * m[2][1] - m[1][1] * b[2]);
    let dy = m[0][0] * (b[1] * m[2][2] - m[1][2] * b[2])
        - b[0] * (m[1][0] * m[2][2] - m[1][2] * m[2][0])
        + m[0][2] * (m[1][0] * b[2] - b[1] * m[2][0]);
    let dz = m[0][0] * (m[1][1] * b[2] - b[1] * m[2][1])
        - m[0][1] * (m[1][0] * b[2] - b[1] * m[2][0])
        + b[0] * (m[1][0] * m[2][1] - m[1][1] * m[2][0]);
    Some(DVec3::new(dx * inv, dy * inv, dz * inv))
}

/// Applies an exact solid **Draft Angle** (`draft_angle_rad`) to a selected set of side faces
/// (`target_faces`) of a closed [`BRep`] solid relative to a neutral plane `(neutral_origin, pull_dir)`.
///
/// - Each selected face plane is tilted around its exact neutral-plane intersection line so its
///   new outward normal satisfies `n' · pull_dir == sin(draft_angle_rad)` (positive `draft_angle_rad`
///   tapers the solid inward as height along `+pull_dir` increases, standard for mold release!).
/// - Every vertex on the solid is re-solved as the exact plane-plane-plane intersection of its
///   incident updated faces, guaranteeing a watertight closed 2-manifold (`χ = 2`, 0 unmatched edges)
///   with exact planar faces!
pub fn apply_draft_to_faces(
    brep: &mut BRep,
    solid_id: SolidId,
    target_faces: &[FaceId],
    neutral_origin: DVec3,
    pull_dir: DVec3,
    draft_angle_rad: f64,
    feature: FeatureId,
) -> Result<SolidId, &'static str> {
    let p_len = pull_dir.length();
    if p_len < 1e-12 {
        return Err("pull_dir must be non-zero");
    }
    if draft_angle_rad.abs() >= 1.2 {
        return Err("draft angle must be less than ~68 degrees");
    }
    let pull = pull_dir / p_len;
    let solid = brep
        .solids
        .get(solid_id)
        .ok_or("invalid solid_id")?
        .clone();
    let target_set: HashSet<FaceId> = target_faces.iter().copied().collect();

    // 1. Compute updated supporting plane (unit_normal, d = n · p) for every face in the solid
    let mut face_planes: HashMap<FaceId, (DVec3, f64)> = HashMap::with_capacity(solid.faces.len());
    for &fid in &solid.faces {
        let face = brep.faces.get(fid).ok_or("missing face")?;
        let n_orig = face.normal.normalize();
        let p0 = brep
            .vertices
            .get(*face.vertices.first().ok_or("empty face")?)
            .ok_or("missing vertex")?
            .point;

        if target_set.contains(&fid) {
            // Decompose n_orig into horizontal component orthogonal to pull_dir
            let horiz = n_orig - n_orig.dot(pull) * pull;
            if horiz.length() < 0.1 {
                // Skip nearly horizontal cap faces even if included
                face_planes.insert(fid, (n_orig, n_orig.dot(p0)));
                continue;
            }
            let h_unit = horiz.normalize();
            // Find an exact pivot point lying on BOTH the original face plane AND the neutral plane!
            // Solve: p = p0 + a*pull + b*h_unit such that (p - neutral_origin)·pull = 0 and n_orig·(p - p0) = 0
            let h0 = (p0 - neutral_origin).dot(pull);
            let n_dot_p = n_orig.dot(pull);
            let n_dot_h = n_orig.dot(h_unit);
            // a = -h0; b = (n_dot_p * h0) / n_dot_h
            let pivot = p0 - pull * h0 + h_unit * (n_dot_p * h0 / n_dot_h);

            // New tilted outward normal: cos(θ)*h_unit + sin(θ)*pull (positive θ tapers inward toward +pull!)
            let (s, c) = draft_angle_rad.sin_cos();
            let n_new = (h_unit * c + pull * s).normalize();
            face_planes.insert(fid, (n_new, n_new.dot(pivot)));
        } else {
            face_planes.insert(fid, (n_orig, n_orig.dot(p0)));
        }
    }

    // 2. Map every unique VertexId (and coincident quantized positions) to its incident faces
    type QKey = (i64, i64, i64);
    let quant = |p: DVec3| -> QKey {
        (
            (p.x * 1e6).round() as i64,
            (p.y * 1e6).round() as i64,
            (p.z * 1e6).round() as i64,
        )
    };
    let mut vert_incidents: HashMap<QKey, (DVec3, Vec<FaceId>)> = HashMap::new();
    for &fid in &solid.faces {
        let face = brep.faces.get(fid).unwrap();
        for &vid in &face.vertices {
            let pt = brep.vertices.get(vid).unwrap().point;
            let q = quant(pt);
            let entry = vert_incidents.entry(q).or_insert_with(|| (pt, Vec::new()));
            if !entry.1.contains(&fid) {
                entry.1.push(fid);
            }
        }
    }

    // 3. Re-solve each vertex position via 3-plane intersection (or least-squares normal equations
    //    if valence > 3) so every updated face remains 100% planar and watertight!
    let mut new_vert_by_q: HashMap<QKey, VertexId> = HashMap::with_capacity(vert_incidents.len());
    for (q, (orig_pt, fids)) in &vert_incidents {
        let mut solved_pt = *orig_pt;
        let planes: Vec<(DVec3, f64)> = fids.iter().map(|fid| face_planes[fid]).collect();
        if planes.len() == 3 {
            let m = [
                [planes[0].0.x, planes[0].0.y, planes[0].0.z],
                [planes[1].0.x, planes[1].0.y, planes[1].0.z],
                [planes[2].0.x, planes[2].0.y, planes[2].0.z],
            ];
            let b = [planes[0].1, planes[1].1, planes[2].1];
            if let Some(p) = solve_3x3(m, b) {
                solved_pt = p;
            }
        } else if planes.len() > 3 {
            // Normal equations (A^T A + eps*I) x = A^T b + eps*orig_pt
            let mut ata = [[1e-9, 0.0, 0.0], [0.0, 1e-9, 0.0], [0.0, 0.0, 1e-9]];
            let mut atb = [1e-9 * orig_pt.x, 1e-9 * orig_pt.y, 1e-9 * orig_pt.z];
            for &(n, d) in &planes {
                let nv = [n.x, n.y, n.z];
                for r in 0..3 {
                    atb[r] += nv[r] * d;
                    for c in 0..3 {
                        ata[r][c] += nv[r] * nv[c];
                    }
                }
            }
            if let Some(p) = solve_3x3(ata, atb) {
                solved_pt = p;
            }
        }
        let vid = brep.add_vertex(solved_pt);
        new_vert_by_q.insert(*q, vid);
    }

    // 4. Rebuild every face with updated vertices, exact tilted plane, and TNP lineage
    let mut new_faces = Vec::with_capacity(solid.faces.len());
    for &fid in &solid.faces {
        let old_face = brep.faces.get(fid).unwrap().clone();
        let (n_new, _) = face_planes[&fid];
        let mut new_vids = Vec::with_capacity(old_face.vertices.len());
        let mut cen = DVec3::ZERO;
        for &vid in &old_face.vertices {
            let pt = brep.vertices.get(vid).unwrap().point;
            let nvid = new_vert_by_q[&quant(pt)];
            cen += brep.vertices.get(nvid).unwrap().point;
            new_vids.push(nvid);
        }
        cen = cen / (new_vids.len().max(1) as f64);

        let plane = Plane::from_origin_normal(cen, n_new)
            .unwrap_or_else(|_| Plane::from_origin_normal(DVec3::ZERO, DVec3::Z).unwrap());
        let label = if target_set.contains(&fid) {
            "drafted_face"
        } else {
            brep.provenance
                .get(old_face.tag)
                .map(|r| r.semantic_label)
                .unwrap_or("survived")
        };
        let tag = brep.provenance.record(
            feature,
            ProvenanceOp::Survived,
            vec![old_face.tag],
            None,
            label,
            cen,
            n_new,
        );
        let nfid = brep.faces.insert(Face {
            vertices: new_vids,
            normal: n_new,
            surface: SurfaceGeom::Plane(plane),
            tag,
            surface_group: old_face.surface_group,
        });
        brep.provenance.bind_face(tag, nfid);
        new_faces.push(nfid);
    }

    let out = brep.solids.insert(Solid { faces: new_faces });
    if !brep.validate_solid(out).is_closed_manifold {
        return Err("draft angle collapsed solid topology");
    }
    Ok(out)
}

/// Builds a closed mitered 2D polygon offset strip of width `thickness` around an open 2D polyline.
fn thicken_open_polyline_2d(spine: &[DVec2], thickness: f64) -> Option<Vec<DVec2>> {
    let n = spine.len();
    if n < 2 || thickness <= 1e-9 {
        return None;
    }
    let half = 0.5 * thickness;
    let mut left = Vec::with_capacity(n);
    let mut right = Vec::with_capacity(n);

    for i in 0..n {
        if i == 0 {
            let d = (spine[1] - spine[0]).normalize();
            let perp = DVec2::new(-d.y, d.x);
            left.push(spine[0] + perp * half);
            right.push(spine[0] - perp * half);
        } else if i == n - 1 {
            let d = (spine[n - 1] - spine[n - 2]).normalize();
            let perp = DVec2::new(-d.y, d.x);
            left.push(spine[n - 1] + perp * half);
            right.push(spine[n - 1] - perp * half);
        } else {
            let d0 = (spine[i] - spine[i - 1]).normalize();
            let d1 = (spine[i + 1] - spine[i]).normalize();
            let n0 = DVec2::new(-d0.y, d0.x);
            let n1 = DVec2::new(-d1.y, d1.x);
            let bis = n0 + n1;
            let len = bis.length();
            let miter = if len < 1e-6 {
                n0 * half
            } else {
                let u = bis / len;
                let denom = u.dot(n0).max(0.25);
                u * (half / denom)
            };
            left.push(spine[i] + miter);
            right.push(spine[i] - miter);
        }
    }

    // Build CCW closed loop: right[0..n] then left.rev()
    let mut poly = Vec::with_capacity(2 * n);
    poly.extend_from_slice(&right);
    for &p in left.iter().rev() {
        poly.push(p);
    }
    // Ensure positive CCW orientation
    let mut area2 = 0.0;
    for i in 0..poly.len() {
        let a = poly[i];
        let b = poly[(i + 1) % poly.len()];
        area2 += a.x * b.y - b.x * a.y;
    }
    if area2 < 0.0 {
        poly.reverse();
    }
    Some(poly)
}

/// Extrudes a closed 2D CCW polygon lying in plane `(origin, u_ax, v_ax, n_ax)` from `z = z0`
/// to `z = z1` into a closed manifold `BRep` prism (with optional taper `draft_angle_rad`!).
#[allow(clippy::too_many_arguments)]
fn build_extruded_polygon_prism(
    brep: &mut BRep,
    poly_2d: &[DVec2],
    origin: DVec3,
    u_ax: DVec3,
    v_ax: DVec3,
    n_ax: DVec3,
    z0: f64,
    z1: f64,
    draft_angle_rad: f64,
    feature: FeatureId,
) -> Result<SolidId, &'static str> {
    let m = poly_2d.len();
    if m < 3 || (z1 - z0).abs() < 1e-9 {
        return Err("degenerate rib extrusion profile");
    }
    let (z_lo, z_hi) = if z0 < z1 { (z0, z1) } else { (z1, z0) };
    let height = z_hi - z_lo;
    let taper_out = height * draft_angle_rad.tan();

    // Compute per-vertex outward bisector in 2D for smooth drafted bottom broadening
    let mut bot_2d = Vec::with_capacity(m);
    for i in 0..m {
        let prev = poly_2d[(i + m - 1) % m];
        let curr = poly_2d[i];
        let next = poly_2d[(i + 1) % m];
        let e0 = (curr - prev).normalize();
        let e1 = (next - curr).normalize();
        // Outward normal for CCW polygon is (dy, -dx)
        let n0 = DVec2::new(e0.y, -e0.x);
        let n1 = DVec2::new(e1.y, -e1.x);
        let bis = n0 + n1;
        let offset = if bis.length() < 1e-6 {
            n0 * taper_out
        } else {
            let u = bis.normalize();
            u * (taper_out / u.dot(n0).max(0.25))
        };
        bot_2d.push(curr + offset);
    }

    let to_3d = |uv: DVec2, z: f64| -> DVec3 { origin + u_ax * uv.x + v_ax * uv.y + n_ax * z };
    let mut v_bot = Vec::with_capacity(m);
    let mut v_top = Vec::with_capacity(m);
    for i in 0..m {
        v_bot.push(brep.add_vertex(to_3d(bot_2d[i], z_lo)));
        v_top.push(brep.add_vertex(to_3d(poly_2d[i], z_hi)));
    }

    let mut add_face = |vids: Vec<VertexId>, label: &'static str| -> FaceId {
        let pts: Vec<DVec3> = vids
            .iter()
            .map(|&v| brep.vertices.get(v).unwrap().point)
            .collect();
        let cen = pts.iter().copied().fold(DVec3::ZERO, |a, b| a + b) / (pts.len() as f64);
        // Newell normal
        let mut n = DVec3::ZERO;
        for k in 0..pts.len() {
            let a = pts[k];
            let b = pts[(k + 1) % pts.len()];
            n.x += (a.y - b.y) * (a.z + b.z);
            n.y += (a.z - b.z) * (a.x + b.x);
            n.z += (a.x - b.x) * (a.y + b.y);
        }
        let unit_n = if n.length() > 1e-12 { n.normalize() } else { DVec3::Z };
        let plane = Plane::from_origin_normal(cen, unit_n)
            .unwrap_or_else(|_| Plane::from_origin_normal(DVec3::ZERO, DVec3::Z).unwrap());
        let tag = brep.provenance.record(
            feature,
            ProvenanceOp::Created,
            Vec::new(),
            None,
            label,
            cen,
            unit_n,
        );
        let fid = brep.faces.insert(Face {
            vertices: vids,
            normal: unit_n,
            surface: SurfaceGeom::Plane(plane),
            tag,
            surface_group: 0,
        });
        brep.provenance.bind_face(tag, fid);
        fid
    };

    let mut faces = Vec::with_capacity(m + 2);
    // Bottom face (CW looking from +n_ax -> outward normal -n_ax)
    let bot_loop: Vec<VertexId> = v_bot.iter().rev().copied().collect();
    faces.push(add_face(bot_loop, "rib_bottom"));
    // Top face (CCW -> outward normal +n_ax)
    faces.push(add_face(v_top.clone(), "rib_top"));
    // Side walls
    for i in 0..m {
        let j = (i + 1) % m;
        faces.push(add_face(vec![v_bot[i], v_bot[j], v_top[j], v_top[i]], "rib_wall"));
    }

    Ok(brep.solids.insert(Solid { faces }))
}

/// Adds a structural **Rib / Stiffener Web Feature** along a 3D spine polyline directly onto a
/// host [`BRep`] solid, thickening the spine by `thickness`, extruding by `height` along
/// `up_dir` (with optional molding `draft_angle_rad`), and Boolean-unioning into a single
/// watertight closed manifold solid!
///
/// The rib extends slightly (`embed_depth`) below the spine plane into the host solid so the
/// Boolean union produces a clean, zero-sliver manifold junction.
#[allow(clippy::too_many_arguments)]
pub fn add_rib_feature(
    brep: &mut BRep,
    host_solid: SolidId,
    spine_3d: &[DVec3],
    up_dir: DVec3,
    thickness: f64,
    height: f64,
    embed_depth: f64,
    draft_angle_rad: f64,
    feature: FeatureId,
) -> Result<SolidId, &'static str> {
    if spine_3d.len() < 2 || thickness <= 1e-6 || height <= 1e-6 {
        return Err("invalid rib parameters");
    }
    let n_ax = up_dir.normalize();
    let ref_v = if n_ax.z.abs() < 0.9 { DVec3::Z } else { DVec3::X };
    let u_ax = ref_v.cross(n_ax).normalize();
    let v_ax = n_ax.cross(u_ax).normalize();
    let origin = spine_3d[0];

    let spine_2d: Vec<DVec2> = spine_3d
        .iter()
        .map(|&p| {
            let d = p - origin;
            DVec2::new(d.dot(u_ax), d.dot(v_ax))
        })
        .collect();
    let poly_2d =
        thicken_open_polyline_2d(&spine_2d, thickness).ok_or("failed to thicken rib spine")?;

    let rib_prism = build_extruded_polygon_prism(
        brep,
        &poly_2d,
        origin,
        u_ax,
        v_ax,
        n_ax,
        -embed_depth.max(0.0),
        height,
        draft_angle_rad,
        feature,
    )?;

    boolean_op(brep, host_solid, rib_prism, BooleanOp::Union, feature)
        .ok_or("rib boolean union failed")
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn draft_angle_and_stiffener_rib_features_produce_exact_watertight_manifolds() {
        // 1. Apply 10° molding draft to all 4 vertical side walls of a 6x4x3 base block
        let mut brep = BRep::new();
        let bx = brep.create_box(DVec3::ZERO, DVec3::new(6.0, 4.0, 3.0), FeatureId(1));
        let side_faces: Vec<FaceId> = brep
            .solids
            .get(bx)
            .unwrap()
            .faces
            .iter()
            .copied()
            .filter(|&fid| brep.faces.get(fid).unwrap().normal.z.abs() < 0.5)
            .collect();
        assert_eq!(side_faces.len(), 4);

        let angle = 10.0_f64.to_radians();
        let drafted = apply_draft_to_faces(
            &mut brep,
            bx,
            &side_faces,
            DVec3::ZERO,
            DVec3::Z,
            angle,
            FeatureId(2),
        )
        .expect("10-deg draft succeeds");
        let rep_d = brep.validate_solid(drafted);
        assert!(
            rep_d.is_closed_manifold
                && rep_d.unmatched_half_edges == 0
                && rep_d.euler_characteristic == 2,
            "Drafted block manifold failure: {rep_d:?}"
        );
        // Exact rectangular prismoid integral: V = ∫_0^h (a - 2*z*tan θ)(b - 2*z*tan θ) dz
        //                                       = (h/6) * (a1*b1 + a2*b2 + (a1+a2)*(b1+b2))
        let dt = 3.0 * angle.tan();
        let (a1, b1) = (6.0, 4.0);
        let (a2, b2) = (6.0 - 2.0 * dt, 4.0 - 2.0 * dt);
        let exact_prismoid = (3.0 / 6.0) * (a1 * b1 + a2 * b2 + (a1 + a2) * (b1 + b2));
        assert!(
            (brep.solid_volume(drafted) - exact_prismoid).abs() < 1e-9,
            "Drafted prismoid volume mismatch: got {:.9}, exact {exact_prismoid:.9}",
            brep.solid_volume(drafted)
        );

        // 2. Add a structural stiffener rib across the top of a base plate (6x4x1)
        let plate = brep.create_box(DVec3::ZERO, DVec3::new(6.0, 4.0, 1.0), FeatureId(3));
        let ribbed = add_rib_feature(
            &mut brep,
            plate,
            &[DVec3::new(0.5, 2.0, 1.0), DVec3::new(5.5, 2.0, 1.0)],
            DVec3::Z,
            0.5,
            2.0,
            0.25,
            0.0,
            FeatureId(4),
        )
        .expect("structural rib union succeeds");
        let rep_r = brep.validate_solid(ribbed);
        assert!(
            rep_r.is_closed_manifold
                && rep_r.unmatched_half_edges == 0
                && rep_r.euler_characteristic == 2,
            "Ribbed plate manifold failure: {rep_r:?}"
        );
        // Exact volume = plate (24.0) + exposed rib (5.0 * 0.5 * 2.0 = 5.0) = 29.0
        assert!(
            (brep.solid_volume(ribbed) - 29.0).abs() < 1e-5,
            "Ribbed plate volume expected 29.0, got {:.6}",
            brep.solid_volume(ribbed)
        );
    }
}
