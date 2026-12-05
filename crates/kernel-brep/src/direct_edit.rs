use std::collections::{HashMap, HashSet};

use kernel_geom::Plane;
use kernel_math::{DVec2, DVec3};

use crate::arena::{FaceId, FeatureId, SolidId, VertexId};
use crate::cdt::{constrained_delaunay_2d, point_in_polygon_2d};
use crate::provenance::ProvenanceOp;
use crate::topology::{BRep, Face, Solid, SurfaceGeom, Vertex};

/// Signed 2D area of a polygon (`> 0` for CCW).
fn poly_area_2d(pts: &[DVec2]) -> f64 {
    let n = pts.len();
    if n < 3 {
        return 0.0;
    }
    let mut s = 0.0;
    for i in 0..n {
        let a = pts[i];
        let b = pts[(i + 1) % n];
        s += a.x * b.y - b.x * a.y;
    }
    0.5 * s
}

/// Exact distance from 2D point `p` to closed polygon boundary.
fn dist_to_poly_2d(p: DVec2, poly: &[DVec2]) -> f64 {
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

/// Imprints a closed 3D polygon (projected orthogonally onto `face_id`'s plane) directly onto
/// `face_id` of `solid_id` via exact 2D Conforming Constrained Delaunay Triangulation (CDT).
///
/// The original face is replaced by:
/// - Conforming surrounding ring faces sharing exact `VertexId`s with every neighboring face, and
/// - A single clean n-gon `Face` for the imprinted interior region.
///
/// Preserves exact closed manifoldness (`χ = 2`, 0 unmatched half-edges) and records `ProvenanceOp::Split`.
/// Returns `(new_solid_id, imprinted_face_id)`.
pub fn imprint_polygon_on_face(
    brep: &mut BRep,
    solid_id: SolidId,
    face_id: FaceId,
    polygon_3d: &[DVec3],
    feature: FeatureId,
) -> Result<(SolidId, FaceId), &'static str> {
    imprint_and_offset_face(brep, solid_id, face_id, polygon_3d, 0.0, feature)
}

/// Imprints a closed 3D polygon onto planar `face_id` of `solid_id`, and optionally pushes/pulls
/// the imprinted sub-face along `face.normal * offset_dist`:
/// - `offset_dist == 0.0`: flush imprint (returns the imprinted coplanar sub-face).
/// - `offset_dist > 0.0`: extrudes an exact manifold **boss** directly out of `face_id`.
/// - `offset_dist < 0.0`: cuts an exact manifold **recessed pocket** directly into `face_id`.
///
/// Preserves exact closed manifoldness (`χ = 2`, 0 unmatched half-edges) and TNP provenance!
pub fn imprint_and_offset_face(
    brep: &mut BRep,
    solid_id: SolidId,
    face_id: FaceId,
    polygon_3d: &[DVec3],
    offset_dist: f64,
    feature: FeatureId,
) -> Result<(SolidId, FaceId), &'static str> {
    if polygon_3d.len() < 3 {
        return Err("imprint polygon requires at least 3 vertices");
    }
    let solid_faces = brep
        .solids
        .get(solid_id)
        .ok_or("invalid solid_id")?
        .faces
        .clone();
    if !solid_faces.contains(&face_id) {
        return Err("face_id does not belong to solid_id");
    }
    let target_face = brep.faces.get(face_id).ok_or("invalid face_id")?.clone();
    let n = target_face.normal.normalize();
    let outer_vids = target_face.vertices.clone();
    if outer_vids.len() < 3 {
        return Err("target face has fewer than 3 vertices");
    }

    let outer_pts: Vec<DVec3> = outer_vids
        .iter()
        .filter_map(|&vid| brep.vertices.get(vid).map(|v| v.point))
        .collect();
    if outer_pts.len() != outer_vids.len() {
        return Err("target face references missing vertex");
    }

    let origin = outer_pts[0];
    let ref_v = if n.x.abs() < 0.9 { DVec3::X } else { DVec3::Y };
    let u_ax = ref_v.cross(n).normalize();
    let v_ax = n.cross(u_ax);

    let to_2d = |p: DVec3| -> DVec2 {
        let d = p - origin;
        DVec2::new(d.dot(u_ax), d.dot(v_ax))
    };
    let to_3d = |uv: DVec2, z_off: f64| -> DVec3 { origin + u_ax * uv.x + v_ax * uv.y + n * z_off };

    let outer_2d: Vec<DVec2> = outer_pts.iter().map(|&p| to_2d(p)).collect();

    // Project and clean imprint polygon in face 2D frame
    let mut inner_2d: Vec<DVec2> = Vec::with_capacity(polygon_3d.len());
    for &p in polygon_3d {
        let uv = to_2d(p);
        if inner_2d.last().is_none_or(|&q| (uv - q).length() > 1e-8) {
            inner_2d.push(uv);
        }
    }
    while inner_2d.len() >= 2 && (inner_2d[0] - *inner_2d.last().unwrap()).length() <= 1e-8 {
        inner_2d.pop();
    }
    if inner_2d.len() < 3 {
        return Err("degenerate imprint polygon");
    }
    if poly_area_2d(&inner_2d) < 0.0 {
        inner_2d.reverse();
    }
    if poly_area_2d(&inner_2d) < 1e-9 {
        return Err("imprint polygon has near-zero area");
    }

    // Verify imprint polygon lies strictly inside the target face outer loop
    for &uv in &inner_2d {
        if !point_in_polygon_2d(uv, &outer_2d) || dist_to_poly_2d(uv, &outer_2d) < 1e-5 {
            return Err("imprint polygon must lie strictly inside the target face boundary");
        }
    }

    // Run exact 2D Conforming CDT on outer with inner hole (zero Steiner points!)
    let cdt = constrained_delaunay_2d(&outer_2d, &[inner_2d.clone()], &[], 0.0);
    if cdt.triangles.is_empty() {
        return Err("CDT failed to triangulate imprinted face ring");
    }

    // Allocate shared VertexIds for the inner polygon on the base plane
    let inner_vids: Vec<VertexId> = inner_2d
        .iter()
        .map(|&uv| brep.add_vertex(to_3d(uv, 0.0)))
        .collect();

    // Map every CDT vertex back to exact existing outer VertexId or new inner VertexId
    let mut cdt_to_vid: Vec<VertexId> = Vec::with_capacity(cdt.vertices.len());
    for &uv in &cdt.vertices {
        let mut found = None;
        for (i, &ouv) in outer_2d.iter().enumerate() {
            if (uv - ouv).length() < 1e-7 {
                found = Some(outer_vids[i]);
                break;
            }
        }
        if found.is_none() {
            for (j, &iuv) in inner_2d.iter().enumerate() {
                if (uv - iuv).length() < 1e-7 {
                    found = Some(inner_vids[j]);
                    break;
                }
            }
        }
        let vid = found.unwrap_or_else(|| brep.add_vertex(to_3d(uv, 0.0)));
        cdt_to_vid.push(vid);
    }

    let mut new_faces: Vec<FaceId> = Vec::with_capacity(solid_faces.len() + cdt.triangles.len() + inner_vids.len() + 2);
    for &fid in &solid_faces {
        if fid != face_id {
            new_faces.push(fid);
        }
    }

    // Add conforming CDT ring faces on original plane
    let make_plane_surf = |pts: &[DVec3], normal: DVec3| -> SurfaceGeom {
        let cen = pts.iter().copied().fold(DVec3::ZERO, |a, b| a + b) / (pts.len().max(1) as f64);
        SurfaceGeom::Plane(
            Plane::from_origin_normal(cen, normal).unwrap_or(Plane {
                origin: cen,
                x_axis: u_ax,
                y_axis: v_ax,
                u_range: (-1.0, 1.0),
                v_range: (-1.0, 1.0),
            }),
        )
    };

    for &[a, b, c] in &cdt.triangles {
        let tri_vids = vec![cdt_to_vid[a], cdt_to_vid[b], cdt_to_vid[c]];
        let pts = [
            brep.vertices.get(tri_vids[0]).unwrap().point,
            brep.vertices.get(tri_vids[1]).unwrap().point,
            brep.vertices.get(tri_vids[2]).unwrap().point,
        ];
        let cen = (pts[0] + pts[1] + pts[2]) * (1.0 / 3.0);
        let tag = brep.provenance.record(
            feature,
            ProvenanceOp::Split,
            vec![target_face.tag],
            None,
            "imprint_ring",
            cen,
            n,
        );
        let fid = brep.faces.insert(Face {
            vertices: tri_vids,
            normal: n,
            surface: make_plane_surf(&pts, n),
            tag,
            surface_group: target_face.surface_group,
        });
        new_faces.push(fid);
    }

    let imprinted_face_id = if offset_dist.abs() <= 1e-9 {
        // Flush imprint: single coplanar inner n-gon sharing exact inner_vids
        let pts: Vec<DVec3> = inner_2d.iter().map(|&uv| to_3d(uv, 0.0)).collect();
        let cen = pts.iter().copied().fold(DVec3::ZERO, |a, b| a + b) / (pts.len() as f64);
        let tag = brep.provenance.record(
            feature,
            ProvenanceOp::Split,
            vec![target_face.tag],
            None,
            "imprinted_face",
            cen,
            n,
        );
        let fid = brep.faces.insert(Face {
            vertices: inner_vids,
            normal: n,
            surface: make_plane_surf(&pts, n),
            tag,
            surface_group: target_face.surface_group,
        });
        new_faces.push(fid);
        fid
    } else {
        // Boss (offset_dist > 0) or recessed pocket (offset_dist < 0)
        let cap_vids: Vec<VertexId> = inner_2d
            .iter()
            .map(|&uv| brep.add_vertex(to_3d(uv, offset_dist)))
            .collect();
        let k = inner_vids.len();

        // Side walls: note the ring triangles border inner_vids in CW order (reverse of inner_2d CCW),
        // so side walls MUST traverse base edge in CCW order (`inner_vids[i] -> inner_vids[(i+1)%k]`)
        // to match the ring's opposite half-edge!
        // Let's verify side-wall normal for boss (+offset) vs pocket (-offset):
        // Base edge e = p_{i+1} - p_i (CCW around +n).
        // For boss (+offset > 0): [base_i, base_{i+1}, cap_{i+1}, cap_i] has normal e × (+n) = OUTWARD!
        //   And top cap [cap_0, cap_1, ..., cap_{k-1}] has edge cap_i -> cap_{i+1} (matches cap_{i+1}->cap_i on wall!) and normal +n!
        // For pocket (-offset < 0): [base_i, base_{i+1}, cap_{i+1}, cap_i] has edge base_i -> base_{i+1} (matches ring!),
        //   up-vector = -n, so normal e × (-n) = INWARD into pocket (which IS outward from the solid!!)!
        //   And pocket floor cap [cap_0, cap_1, ..., cap_{k-1}] has normal +n (outward from solid floor into pocket!)
        //   and edge cap_i -> cap_{i+1} matching cap_{i+1}->cap_i on wall!!
        // BOTH BOSS AND POCKET USE THE EXACT SAME WINDING!!
        for i in 0..k {
            let j = (i + 1) % k;
            let wall_vids = vec![inner_vids[i], inner_vids[j], cap_vids[j], cap_vids[i]];
            let p0 = brep.vertices.get(wall_vids[0]).unwrap().point;
            let p1 = brep.vertices.get(wall_vids[1]).unwrap().point;
            let p2 = brep.vertices.get(wall_vids[2]).unwrap().point;
            let p3 = brep.vertices.get(wall_vids[3]).unwrap().point;
            let wall_n = (p1 - p0).cross(p3 - p0).normalize();
            let cen = (p0 + p1 + p2 + p3) * 0.25;
            let label = if offset_dist > 0.0 {
                "imprint_boss_wall"
            } else {
                "imprint_pocket_wall"
            };
            let tag = brep.provenance.record(
                feature,
                ProvenanceOp::Created,
                vec![target_face.tag],
                None,
                label,
                cen,
                wall_n,
            );
            let wfid = brep.faces.insert(Face {
                vertices: wall_vids,
                normal: wall_n,
                surface: make_plane_surf(&[p0, p1, p2, p3], wall_n),
                tag,
                surface_group: 0,
            });
            new_faces.push(wfid);
        }

        let cap_pts: Vec<DVec3> = inner_2d.iter().map(|&uv| to_3d(uv, offset_dist)).collect();
        let cen = cap_pts.iter().copied().fold(DVec3::ZERO, |a, b| a + b) / (cap_pts.len() as f64);
        let cap_label = if offset_dist > 0.0 {
            "imprint_boss_cap"
        } else {
            "imprint_pocket_floor"
        };
        let cap_tag = brep.provenance.record(
            feature,
            ProvenanceOp::Split,
            vec![target_face.tag],
            None,
            cap_label,
            cen,
            n,
        );
        let cfid = brep.faces.insert(Face {
            vertices: cap_vids,
            normal: n,
            surface: make_plane_surf(&cap_pts, n),
            tag: cap_tag,
            surface_group: 0,
        });
        new_faces.push(cfid);
        cfid
    };

    let new_solid = brep.solids.insert(Solid { faces: new_faces });
    let rep = brep.validate_solid(new_solid);
    if !rep.is_closed_manifold || rep.unmatched_half_edges != 0 {
        return Err("imprint produced non-manifold solid");
    }
    Ok((new_solid, imprinted_face_id))
}

/// Plane equation `n · x = d` with unit normal `n`.
#[derive(Debug, Clone, Copy)]
struct PlaneEq {
    n: DVec3,
    d: f64,
}

impl PlaneEq {
    fn from_point_normal(p: DVec3, normal: DVec3) -> Self {
        let n = normal.normalize();
        Self { n, d: n.dot(p) }
    }

    fn same_plane(&self, other: &Self) -> bool {
        self.n.dot(other.n) > 0.9995 && (self.d - other.d).abs() < 1e-4
    }
}

/// Solves for the unique 3D point minimizing `sum_i (n_i · x - d_i)^2` over `planes`.
/// Returns `Some((pt, max_residual))` iff the planes span 3D (condition check on `det(A^T A)`).
fn intersect_plane_set(planes: &[PlaneEq]) -> Option<(DVec3, f64)> {
    if planes.len() < 3 {
        return None;
    }
    // Build symmetric 3x3 normal matrix M = sum n_i n_i^T, rhs b = sum d_i n_i
    let mut m = [[0.0_f64; 3]; 3];
    let mut b = [0.0_f64; 3];
    for p in planes {
        let v = [p.n.x, p.n.y, p.n.z];
        for r in 0..3 {
            b[r] += p.d * v[r];
            for c in 0..3 {
                m[r][c] += v[r] * v[c];
            }
        }
    }

    // Exact 3x3 Cramer/cofactor inverse
    let c00 = m[1][1] * m[2][2] - m[1][2] * m[2][1];
    let c01 = -(m[1][0] * m[2][2] - m[1][2] * m[2][0]);
    let c02 = m[1][0] * m[2][1] - m[1][1] * m[2][0];
    let det = m[0][0] * c00 + m[0][1] * c01 + m[0][2] * c02;
    if det.abs() < 1e-8 {
        return None;
    }

    let c10 = -(m[0][1] * m[2][2] - m[0][2] * m[2][1]);
    let c11 = m[0][0] * m[2][2] - m[0][2] * m[2][0];
    let c12 = -(m[0][0] * m[2][1] - m[0][1] * m[2][0]);
    let c20 = m[0][1] * m[1][2] - m[0][2] * m[1][1];
    let c21 = -(m[0][0] * m[1][2] - m[0][2] * m[1][0]);
    let c22 = m[0][0] * m[1][1] - m[0][1] * m[1][0];

    let x = (c00 * b[0] + c10 * b[1] + c20 * b[2]) / det;
    let y = (c01 * b[0] + c11 * b[1] + c21 * b[2]) / det;
    let z = (c02 * b[0] + c12 * b[1] + c22 * b[2]) / det;
    let pt = DVec3::new(x, y, z);

    let max_res = planes
        .iter()
        .map(|p| (p.n.dot(pt) - p.d).abs())
        .fold(0.0_f64, f64::max);
    Some((pt, max_res))
}

fn push_unique_plane(list: &mut Vec<PlaneEq>, p: PlaneEq) {
    if !list.iter().any(|q| q.same_plane(&p)) {
        list.push(p);
    }
}

/// Deletes one or more faces (such as chamfer bevels, corner cuts, or multi-strip fillet faces)
/// from a closed `BRep` solid and **heals** surrounding adjacent faces back to their exact 3-plane
/// intersections, preserving exact closed manifoldness (`χ = 2`, 0 unmatched half-edges).
///
/// Strategy:
/// 1. **Local 3-Plane Vertex Collapse Healing** — works on BOTH convex and non-convex solids
///    (e.g. healing a chamfer or fillet strip on an L-bracket, drafted housing, or box).
/// 2. **Half-Space Polyhedron Reconstruction Fallback** — handles simultaneous deletion of
///    multi-edge corner clusters on convex polyhedra.
pub fn delete_faces_and_heal(
    brep: &mut BRep,
    solid_id: SolidId,
    faces_to_delete: &[FaceId],
    feature: FeatureId,
) -> Result<SolidId, &'static str> {
    let solid_faces = brep
        .solids
        .get(solid_id)
        .ok_or("invalid solid_id")?
        .faces
        .clone();
    let delete_set: HashSet<FaceId> = faces_to_delete.iter().copied().collect();
    if delete_set.is_empty() {
        return Err("no faces specified for deletion");
    }
    let kept_fids: Vec<FaceId> = solid_faces
        .iter()
        .copied()
        .filter(|fid| !delete_set.contains(fid))
        .collect();
    if kept_fids.len() < 4 {
        return Err("cannot heal solid with fewer than 4 remaining faces");
    }

    // Attempt 1: Local 3-Plane Vertex-Cluster Collapse (convex & non-convex safe!)
    if let Some(healed) = try_local_plane_collapse_heal(brep, &solid_faces, &delete_set, &kept_fids, feature) {
        return Ok(healed);
    }

    // Attempt 2: Convex half-space reconstruction from remaining face planes
    if let Some(healed) = try_convex_halfspace_heal(brep, &kept_fids, feature) {
        return Ok(healed);
    }

    Err("failed to heal solid after deleting selected faces")
}

/// Local 3-plane vertex-cluster collapse healing (works on both convex and non-convex solids).
fn try_local_plane_collapse_heal(
    brep: &mut BRep,
    solid_faces: &[FaceId],
    delete_set: &HashSet<FaceId>,
    kept_fids: &[FaceId],
    feature: FeatureId,
) -> Option<SolidId> {
    // Collect all vertices & undirected edges belonging to deleted faces
    let mut del_verts: Vec<VertexId> = Vec::new();
    let mut del_vert_set: HashSet<VertexId> = HashSet::new();
    let mut del_edges: Vec<(VertexId, VertexId)> = Vec::new();

    for &fid in solid_faces {
        if !delete_set.contains(&fid) {
            continue;
        }
        let f = brep.faces.get(fid)?;
        let m = f.vertices.len();
        for i in 0..m {
            let u = f.vertices[i];
            let v = f.vertices[(i + 1) % m];
            if del_vert_set.insert(u) {
                del_verts.push(u);
            }
            del_edges.push((u, v));
        }
    }

    // Map each deleted vertex to its incident kept face planes
    let mut vert_planes: HashMap<VertexId, Vec<PlaneEq>> = HashMap::new();
    for &vid in &del_verts {
        vert_planes.insert(vid, Vec::new());
    }
    for &fid in kept_fids {
        let f = brep.faces.get(fid)?;
        let p0 = brep.vertices.get(*f.vertices.first()?)?.point;
        let peq = PlaneEq::from_point_normal(p0, f.normal);
        for &vid in &f.vertices {
            if let Some(list) = vert_planes.get_mut(&vid) {
                push_unique_plane(list, peq);
            }
        }
    }

    // Build initial clusters (1 per deleted vertex)
    let v_to_idx: HashMap<VertexId, usize> = del_verts
        .iter()
        .enumerate()
        .map(|(i, &v)| (v, i))
        .collect();
    let mut cluster_of: Vec<usize> = (0..del_verts.len()).collect();
    let mut cluster_verts: Vec<Vec<usize>> = (0..del_verts.len()).map(|i| vec![i]).collect();
    let mut cluster_planes: Vec<Vec<PlaneEq>> = del_verts
        .iter()
        .map(|v| vert_planes.get(v).cloned().unwrap_or_default())
        .collect();
    let mut cluster_alive: Vec<bool> = vec![true; del_verts.len()];

    let edge_indices: Vec<(usize, usize)> = del_edges
        .iter()
        .filter_map(|&(u, v)| Some((*v_to_idx.get(&u)?, *v_to_idx.get(&v)?)))
        .collect();

    let merge_clusters = |a: usize,
                          b: usize,
                          cluster_of: &mut [usize],
                          cluster_verts: &mut [Vec<usize>],
                          cluster_planes: &mut [Vec<PlaneEq>],
                          cluster_alive: &mut [bool]| {
        if a == b || !cluster_alive[a] || !cluster_alive[b] {
            return;
        }
        let b_verts = std::mem::take(&mut cluster_verts[b]);
        for vi in b_verts {
            cluster_of[vi] = a;
            cluster_verts[a].push(vi);
        }
        let b_planes = std::mem::take(&mut cluster_planes[b]);
        for p in b_planes {
            push_unique_plane(&mut cluster_planes[a], p);
        }
        cluster_alive[b] = false;
    };

    // Pass 1: Zip interior multi-strip arc vertices (touching only 0 or 1 kept plane) along shared end-cap edges
    loop {
        let mut changed = false;
        for &(ui, vi) in &edge_indices {
            let ca = cluster_of[ui];
            let cb = cluster_of[vi];
            if ca == cb {
                continue;
            }
            let la = cluster_planes[ca].len();
            let lb = cluster_planes[cb].len();
            // Merge if one cluster is purely interior (0 planes) or shares its single plane with the other
            let can_zip = (la == 0 || lb == 0)
                || (la == 1
                    && cluster_planes[cb]
                        .iter()
                        .any(|p| p.same_plane(&cluster_planes[ca][0])))
                || (lb == 1
                    && cluster_planes[ca]
                        .iter()
                        .any(|p| p.same_plane(&cluster_planes[cb][0])));
            if can_zip {
                merge_clusters(
                    ca,
                    cb,
                    &mut cluster_of,
                    &mut cluster_verts,
                    &mut cluster_planes,
                    &mut cluster_alive,
                );
                changed = true;
                break;
            }
        }
        if !changed {
            break;
        }
    }

    // Pass 2: Greedily merge adjacent clusters that have < 3 independent planes into exact 3-plane corners,
    // picking the smallest-displacement intersection every step!
    loop {
        let mut best: Option<(usize, usize, f64)> = None;
        for &(ui, vi) in &edge_indices {
            let ca = cluster_of[ui];
            let cb = cluster_of[vi];
            if ca == cb {
                continue;
            }
            let a_done = intersect_plane_set(&cluster_planes[ca]).is_some_and(|(_, r)| r < 1e-3);
            let b_done = intersect_plane_set(&cluster_planes[cb]).is_some_and(|(_, r)| r < 1e-3);
            if a_done && b_done {
                continue;
            }
            let mut union_planes = cluster_planes[ca].clone();
            for &p in &cluster_planes[cb] {
                push_unique_plane(&mut union_planes, p);
            }
            if let Some((q, res)) = intersect_plane_set(&union_planes)
                && res < 1e-3
            {
                let mut max_disp = 0.0_f64;
                for &idx in cluster_verts[ca].iter().chain(cluster_verts[cb].iter()) {
                    let pt = brep.vertices.get(del_verts[idx])?.point;
                    max_disp = max_disp.max((q - pt).length());
                }
                if best.is_none_or(|(_, _, bd)| max_disp < bd) {
                    best = Some((ca, cb, max_disp));
                }
            }
        }
        if let Some((ca, cb, _)) = best {
            merge_clusters(
                ca,
                cb,
                &mut cluster_of,
                &mut cluster_verts,
                &mut cluster_planes,
                &mut cluster_alive,
            );
        } else {
            break;
        }
    }

    // Verify every alive cluster resolved to a crisp 3-plane intersection
    let mut cluster_new_vid: HashMap<usize, VertexId> = HashMap::new();
    for (ci, &alive) in cluster_alive.iter().enumerate() {
        if !alive {
            continue;
        }
        let (pt, res) = intersect_plane_set(&cluster_planes[ci])?;
        if res > 1e-3 {
            return None;
        }
        let vid = brep.vertices.insert(Vertex { point: pt });
        cluster_new_vid.insert(ci, vid);
    }

    // Build vertex remap for deleted vertices -> healed vertices
    let mut remap: HashMap<VertexId, VertexId> = HashMap::new();
    for (vi, &old_vid) in del_verts.iter().enumerate() {
        let ci = cluster_of[vi];
        let new_vid = *cluster_new_vid.get(&ci)?;
        remap.insert(old_vid, new_vid);
    }

    // Rebuild every kept face with remapped vertices (deduplicating collapsed edges)
    let mut new_faces: Vec<FaceId> = Vec::with_capacity(kept_fids.len());
    for &fid in kept_fids {
        let orig = brep.faces.get(fid)?.clone();
        let mut verts: Vec<VertexId> = Vec::with_capacity(orig.vertices.len());
        let mut modified = false;
        for &vid in &orig.vertices {
            let mapped = if let Some(&nv) = remap.get(&vid) {
                modified = true;
                nv
            } else {
                vid
            };
            if verts.last() != Some(&mapped) {
                verts.push(mapped);
            }
        }
        while verts.len() >= 2 && verts.first() == verts.last() {
            verts.pop();
        }
        if verts.len() < 3 {
            continue;
        }
        if !modified {
            new_faces.push(fid);
        } else {
            let pts: Vec<DVec3> = verts
                .iter()
                .filter_map(|&v| brep.vertices.get(v).map(|vx| vx.point))
                .collect();
            let cen = pts.iter().copied().fold(DVec3::ZERO, |a, b| a + b) / (pts.len() as f64);
            let tag = brep.provenance.record(
                feature,
                ProvenanceOp::Survived,
                vec![orig.tag],
                None,
                "healed_face",
                cen,
                orig.normal,
            );
            let nfid = brep.faces.insert(Face {
                vertices: verts,
                normal: orig.normal,
                surface: orig.surface,
                tag,
                surface_group: orig.surface_group,
            });
            new_faces.push(nfid);
        }
    }

    let candidate = brep.solids.insert(Solid { faces: new_faces });
    let rep = brep.validate_solid(candidate);
    if rep.is_closed_manifold && rep.unmatched_half_edges == 0 && brep.solid_volume(candidate) > 1e-8
    {
        Some(candidate)
    } else {
        None
    }
}

/// Half-space intersection reconstruction fallback for healing multi-edge deleted corners on convex solids.
fn try_convex_halfspace_heal(
    brep: &mut BRep,
    kept_fids: &[FaceId],
    feature: FeatureId,
) -> Option<SolidId> {
    // Collect unique remaining supporting planes and original tags
    let mut planes: Vec<(PlaneEq, crate::provenance::PersistentTag)> = Vec::new();
    let mut all_pts = Vec::new();
    for &fid in kept_fids {
        let f = brep.faces.get(fid)?;
        let p0 = brep.vertices.get(*f.vertices.first()?)?.point;
        for &vid in &f.vertices {
            all_pts.push(brep.vertices.get(vid)?.point);
        }
        let peq = PlaneEq::from_point_normal(p0, f.normal);
        if !planes.iter().any(|(q, _)| q.same_plane(&peq)) {
            planes.push((peq, f.tag));
        }
    }
    if planes.len() < 4 || all_pts.is_empty() {
        return None;
    }

    // Check convexity: every kept vertex must lie on the negative side of every kept plane
    for &p in &all_pts {
        for (pl, _) in &planes {
            if pl.n.dot(p) - pl.d > 1e-3 {
                return None; // Non-convex: half-space intersection would alter geometry
            }
        }
    }

    let mut mn = all_pts[0];
    let mut mx = all_pts[0];
    for &p in &all_pts {
        mn = mn.min(p);
        mx = mx.max(p);
    }
    let ext = (mx - mn).length().max(1.0) * 4.0;

    // For each plane, start with a large square on that plane and clip against every other half-space
    let mut face_polys: Vec<(Vec<DVec3>, DVec3, crate::provenance::PersistentTag)> = Vec::new();
    for (i, &(pl, tag)) in planes.iter().enumerate() {
        let n = pl.n;
        let origin = n * pl.d;
        let ref_v = if n.x.abs() < 0.9 { DVec3::X } else { DVec3::Y };
        let u = ref_v.cross(n).normalize();
        let v = n.cross(u);
        let mut poly = vec![
            origin + (-u - v) * ext,
            origin + (u - v) * ext,
            origin + (u + v) * ext,
            origin + (-u + v) * ext,
        ];
        for (j, &(other, _)) in planes.iter().enumerate() {
            if j == i || poly.is_empty() {
                continue;
            }
            poly = clip_poly_3d_halfspace(&poly, other);
        }
        if poly.len() >= 3 {
            face_polys.push((poly, n, tag));
        }
    }

    if face_polys.len() < 4 {
        return None;
    }

    // Weld vertices spatially within 1e-5
    let mut welded: Vec<(DVec3, VertexId)> = Vec::new();
    let mut face_ids = Vec::with_capacity(face_polys.len());
    for (poly, n, parent_tag) in face_polys {
        let mut vids = Vec::with_capacity(poly.len());
        for &p in &poly {
            let vid = if let Some(&(_, v)) = welded.iter().find(|&&(q, _)| (p - q).length() < 1e-5) {
                v
            } else {
                let v = brep.vertices.insert(Vertex { point: p });
                welded.push((p, v));
                v
            };
            if vids.last() != Some(&vid) {
                vids.push(vid);
            }
        }
        while vids.len() >= 2 && vids.first() == vids.last() {
            vids.pop();
        }
        if vids.len() < 3 {
            continue;
        }
        let cen = poly.iter().copied().fold(DVec3::ZERO, |a, b| a + b) / (poly.len() as f64);
        let surf = SurfaceGeom::Plane(
            Plane::from_origin_normal(cen, n).unwrap_or(Plane {
                origin: cen,
                x_axis: DVec3::X,
                y_axis: DVec3::Y,
                u_range: (-1.0, 1.0),
                v_range: (-1.0, 1.0),
            }),
        );
        let tag = brep.provenance.record(
            feature,
            ProvenanceOp::Survived,
            vec![parent_tag],
            None,
            "healed_face",
            cen,
            n,
        );
        face_ids.push(brep.faces.insert(Face {
            vertices: vids,
            normal: n,
            surface: surf,
            tag,
            surface_group: 0,
        }));
    }

    let sid = brep.solids.insert(Solid { faces: face_ids });
    let rep = brep.validate_solid(sid);
    if rep.is_closed_manifold && rep.unmatched_half_edges == 0 && rep.euler_characteristic == 2 {
        Some(sid)
    } else {
        None
    }
}

/// Sutherland–Hodgman clip of a 3D convex polygon against half-space `pl.n · x <= pl.d`.
fn clip_poly_3d_halfspace(poly: &[DVec3], pl: PlaneEq) -> Vec<DVec3> {
    let n = poly.len();
    if n == 0 {
        return Vec::new();
    }
    let eps = 1e-8;
    let mut out = Vec::with_capacity(n + 1);
    for i in 0..n {
        let a = poly[i];
        let b = poly[(i + 1) % n];
        let da = pl.n.dot(a) - pl.d;
        let db = pl.n.dot(b) - pl.d;
        let in_a = da <= eps;
        let in_b = db <= eps;
        if in_a && in_b {
            out.push(b);
        } else if in_a && !in_b {
            let t = da / (da - db);
            out.push(a + (b - a) * t);
        } else if !in_a && in_b {
            let t = da / (da - db);
            out.push(a + (b - a) * t);
            out.push(b);
        }
    }
    out
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::boolean::{BooleanOp, boolean_op};

    #[test]
    fn imprint_polygon_and_extrude_boss_and_pocket_preserve_manifoldness() {
        let mut brep = BRep::new();
        let bx = brep.create_box(DVec3::ZERO, DVec3::new(4.0, 4.0, 2.0), FeatureId(1));
        // Find top face (+Z)
        let top_fid = brep
            .solids
            .get(bx)
            .unwrap()
            .faces
            .iter()
            .copied()
            .find(|&fid| brep.faces.get(fid).unwrap().normal.z > 0.9)
            .unwrap();

        let rect = [
            DVec3::new(1.0, 1.0, 2.0),
            DVec3::new(3.0, 1.0, 2.0),
            DVec3::new(3.0, 3.0, 2.0),
            DVec3::new(1.0, 3.0, 2.0),
        ];

        // 1. Flush imprint: exact same volume 32.0, χ = 2, 0 unmatched half-edges
        let (imprinted_solid, imprinted_fid) =
            imprint_polygon_on_face(&mut brep, bx, top_fid, &rect, FeatureId(2))
                .expect("flush imprint succeeds");
        let rep1 = brep.validate_solid(imprinted_solid);
        assert!(
            rep1.is_closed_manifold
                && rep1.unmatched_half_edges == 0
                && rep1.euler_characteristic == 2,
            "Flush imprint manifold failure: {rep1:?}"
        );
        assert!((brep.solid_volume(imprinted_solid) - 32.0).abs() < 1e-6);
        assert_eq!(brep.faces.get(imprinted_fid).unwrap().vertices.len(), 4);

        // 2. Boss extrusion (+1.5): exact volume 32.0 + 2*2*1.5 = 38.0
        let (boss_solid, _) =
            imprint_and_offset_face(&mut brep, bx, top_fid, &rect, 1.5, FeatureId(3))
                .expect("boss imprint succeeds");
        let rep2 = brep.validate_solid(boss_solid);
        assert!(
            rep2.is_closed_manifold
                && rep2.unmatched_half_edges == 0
                && rep2.euler_characteristic == 2,
            "Boss imprint manifold failure: {rep2:?}"
        );
        assert!((brep.solid_volume(boss_solid) - 38.0).abs() < 1e-6);

        // 3. Recessed pocket (-0.75): exact volume 32.0 - 2*2*0.75 = 29.0
        let (pocket_solid, _) =
            imprint_and_offset_face(&mut brep, bx, top_fid, &rect, -0.75, FeatureId(4))
                .expect("pocket imprint succeeds");
        let rep3 = brep.validate_solid(pocket_solid);
        assert!(
            rep3.is_closed_manifold
                && rep3.unmatched_half_edges == 0
                && rep3.euler_characteristic == 2,
            "Pocket imprint manifold failure: {rep3:?}"
        );
        assert!((brep.solid_volume(pocket_solid) - 29.0).abs() < 1e-6);
    }

    #[test]
    fn delete_faces_and_heal_restores_chamfered_non_convex_l_bracket_to_exact_volume() {
        // Build a non-convex L-bracket (volume = 24.0)
        let mut brep = BRep::new();
        let a = brep.create_box(DVec3::ZERO, DVec3::new(4.0, 2.0, 2.0), FeatureId(10));
        let b = brep.create_box(DVec3::ZERO, DVec3::new(2.0, 4.0, 2.0), FeatureId(11));
        let l_solid = boolean_op(&mut brep, a, b, BooleanOp::Union, FeatureId(12)).unwrap();
        assert!((brep.solid_volume(l_solid) - 24.0).abs() < 1e-6);

        // Cut a 45° chamfer wedge off the outer (x=4, z=2) edge of the L-bracket
        // Wedge plane: x + z = 5.4 (cuts triangle of leg 0.6 along y in [0, 2], removing 0.5*0.6*0.6*2 = 0.36)
        let cutter_pts = [
            DVec3::new(3.4, -0.5, 2.0),
            DVec3::new(4.5, -0.5, 2.0),
            DVec3::new(4.5, -0.5, 0.9),
            DVec3::new(3.4, 2.5, 2.0),
            DVec3::new(4.5, 2.5, 2.0),
            DVec3::new(4.5, 2.5, 0.9),
        ];
        let cutter_tris = [
            [0, 2, 1],
            [3, 4, 5],
            [0, 1, 4],
            [0, 4, 3],
            [1, 2, 5],
            [1, 5, 4],
            [2, 0, 3],
            [2, 3, 5],
        ];
        let wedge = brep
            .from_closed_mesh(&cutter_pts, &cutter_tris, 0, FeatureId(13))
            .unwrap();
        let chamfered = boolean_op(&mut brep, l_solid, wedge, BooleanOp::Difference, FeatureId(14))
            .unwrap();
        assert!(
            (brep.solid_volume(chamfered) - (24.0 - 0.36)).abs() < 1e-4,
            "Chamfered L-bracket volume = {}",
            brep.solid_volume(chamfered)
        );

        // Find the slanted bevel face (normal ~(0.707, 0, 0.707)) and delete + heal it!
        let bevel_fids: Vec<FaceId> = brep
            .solids
            .get(chamfered)
            .unwrap()
            .faces
            .iter()
            .copied()
            .filter(|&fid| {
                let n = brep.faces.get(fid).unwrap().normal;
                n.x > 0.5 && n.z > 0.5
            })
            .collect();
        assert!(!bevel_fids.is_empty());

        let healed = delete_faces_and_heal(&mut brep, chamfered, &bevel_fids, FeatureId(15))
            .expect("delete_faces_and_heal succeeds on non-convex L-bracket");
        let rep = brep.validate_solid(healed);
        assert!(
            rep.is_closed_manifold && rep.unmatched_half_edges == 0 && rep.euler_characteristic == 2,
            "Healed L-bracket manifold failure: {rep:?}"
        );
        assert!(
            (brep.solid_volume(healed) - 24.0).abs() < 1e-5,
            "Healed L-bracket volume should be 24.0, got {}",
            brep.solid_volume(healed)
        );
    }
}
