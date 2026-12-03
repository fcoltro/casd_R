use std::collections::{HashMap, HashSet};
use std::fmt::Write as _;

use kernel_geom::{BezierSurface, Cylinder, NurbsSurface, Plane, Sphere};
use kernel_math::DVec3;

use crate::arena::{Arena, FaceId, FeatureId, SolidId, VertexId};
use crate::provenance::{PersistentTag, ProvenanceDag, ProvenanceOp};

/// Underlying exact surface geometry attached to a B-Rep face.
#[derive(Debug, Clone)]
pub enum SurfaceGeom {
    Plane(Plane),
    Cylinder(Cylinder),
    Sphere(Sphere),
    Bezier(BezierSurface),
    Nurbs(NurbsSurface),
}

/// B-Rep vertex stored in the generational arena.
#[derive(Debug, Clone, Copy)]
pub struct Vertex {
    pub point: DVec3,
}

/// B-Rep face with an exact surface, oriented outer polygon loop of `VertexId`s,
/// outward unit normal (for planar faces), persistent TNP tag, and logical smooth
/// surface group ID (`0` = independent planar face, `> 0` = shared smooth curved surface
/// such as a rolling-ball fillet cylinder, corner blend, or extruded circular arc).
#[derive(Debug, Clone)]
pub struct Face {
    pub vertices: Vec<VertexId>,
    pub normal: DVec3,
    pub surface: SurfaceGeom,
    pub tag: PersistentTag,
    pub surface_group: u64,
}

/// Closed manifold B-Rep solid referencing its boundary faces.
#[derive(Debug, Clone)]
pub struct Solid {
    pub faces: Vec<FaceId>,
}

/// Euler-Poincaré & manifold validation report for a B-Rep solid.
#[derive(Debug, Clone, Copy)]
pub struct ManifoldReport {
    pub vertex_count: usize,
    pub undirected_edge_count: usize,
    pub face_count: usize,
    pub euler_characteristic: isize,
    pub unmatched_half_edges: usize,
    pub is_closed_manifold: bool,
}

/// Topological sharp edge shared by two adjacent faces on a closed `BRep` solid.
#[derive(Debug, Clone)]
pub struct SolidEdge {
    pub edge_index: usize,
    pub start: DVec3,
    pub end: DVec3,
    pub length: f64,
    pub face_a: usize,
    pub face_b: usize,
    pub face_a_id: FaceId,
    pub face_b_id: FaceId,
    pub normal_a: DVec3,
    pub normal_b: DVec3,
    /// Angle in radians between outward normals (`0` = coplanar, `π/2` = 90°).
    pub dihedral_rad: f64,
    /// `true` for an outer convex edge, `false` for an inner concave/reflex edge.
    pub is_convex: bool,
}

/// Generational-arena B-Rep modeler with built-in Topological Naming (`ProvenanceDag`).
#[derive(Debug, Clone, Default)]
pub struct BRep {
    pub vertices: Arena<VertexId, Vertex>,
    pub faces: Arena<FaceId, Face>,
    pub solids: Arena<SolidId, Solid>,
    pub provenance: ProvenanceDag,
    next_surface_group: u64,
}

impl BRep {
    pub fn new() -> Self {
        Self::default()
    }

    /// Allocates a new unique non-zero logical smooth surface group ID for grouping facets
    /// of a single rolling-ball fillet, corner blend, or smooth curved extrusion wall.
    pub fn alloc_surface_group(&mut self) -> u64 {
        self.next_surface_group += 1;
        self.next_surface_group
    }

    /// Inserts a vertex into the arena (or reuses an existing vertex within `tol` from a provided map).
    pub fn add_vertex(&mut self, point: DVec3) -> VertexId {
        self.vertices.insert(Vertex { point })
    }

    /// Computes the polygon centroid of a face's vertex loop.
    pub fn face_centroid(&self, face_id: FaceId) -> DVec3 {
        let Some(face) = self.faces.get(face_id) else {
            return DVec3::ZERO;
        };
        if face.vertices.is_empty() {
            return DVec3::ZERO;
        }
        let sum = face.vertices.iter().fold(DVec3::ZERO, |acc, &vid| {
            acc + self.vertices.get(vid).map(|v| v.point).unwrap_or(DVec3::ZERO)
        });
        sum / (face.vertices.len() as f64)
    }

    /// Creates a watertight axis-aligned box solid `[min, max]` with semantic TNP tags
    /// (`"min_x"`, `"max_x"`, `"min_y"`, `"max_y"`, `"min_z"`, `"max_z"`).
    pub fn create_box(&mut self, min: DVec3, max: DVec3, feature: FeatureId) -> SolidId {
        let v = [
            self.add_vertex(DVec3::new(min.x, min.y, min.z)), // 0
            self.add_vertex(DVec3::new(max.x, min.y, min.z)), // 1
            self.add_vertex(DVec3::new(max.x, max.y, min.z)), // 2
            self.add_vertex(DVec3::new(min.x, max.y, min.z)), // 3
            self.add_vertex(DVec3::new(min.x, min.y, max.z)), // 4
            self.add_vertex(DVec3::new(max.x, min.y, max.z)), // 5
            self.add_vertex(DVec3::new(max.x, max.y, max.z)), // 6
            self.add_vertex(DVec3::new(min.x, max.y, max.z)), // 7
        ];

        let defs: [([usize; 4], DVec3, &'static str); 6] = [
            ([0, 3, 2, 1], -DVec3::Z, "min_z"),
            ([4, 5, 6, 7], DVec3::Z, "max_z"),
            ([0, 1, 5, 4], -DVec3::Y, "min_y"),
            ([2, 3, 7, 6], DVec3::Y, "max_y"),
            ([0, 4, 7, 3], -DVec3::X, "min_x"),
            ([1, 2, 6, 5], DVec3::X, "max_x"),
        ];

        let mut face_ids = Vec::with_capacity(6);
        for (idxs, normal, label) in defs {
            let verts: Vec<VertexId> = idxs.iter().map(|&i| v[i]).collect();
            let centroid = verts
                .iter()
                .fold(DVec3::ZERO, |acc, &vid| acc + self.vertices.get(vid).unwrap().point)
                * 0.25;
            let plane = Plane::from_origin_normal(centroid, normal).expect("valid unit normal");
            let tag = self.provenance.record(
                feature,
                ProvenanceOp::Created,
                Vec::new(),
                None,
                label,
                centroid,
                normal,
            );
            let fid = self.faces.insert(Face {
                vertices: verts,
                normal,
                surface: SurfaceGeom::Plane(plane),
                tag,
                surface_group: 0,
            });
            self.provenance.bind_face(tag, fid);
            face_ids.push(fid);
        }

        self.solids.insert(Solid { faces: face_ids })
    }

    /// Validates that a solid is a closed, consistently oriented 2-manifold and computes
    /// its Euler–Poincaré characteristic `χ = V - E + F` (`χ = 2` for genus-0 solids).
    pub fn validate_solid(&self, solid_id: SolidId) -> ManifoldReport {
        let Some(solid) = self.solids.get(solid_id) else {
            return ManifoldReport {
                vertex_count: 0,
                undirected_edge_count: 0,
                face_count: 0,
                euler_characteristic: 0,
                unmatched_half_edges: 0,
                is_closed_manifold: false,
            };
        };

        // Quantize vertex coordinates to 1e-6 grid for watertight geometric edge matching
        type QuantPt = (i64, i64, i64);
        let quant = |p: DVec3| -> QuantPt {
            (
                (p.x * 1e6).round() as i64,
                (p.y * 1e6).round() as i64,
                (p.z * 1e6).round() as i64,
            )
        };

        let mut unique_verts: HashSet<QuantPt> = HashSet::new();
        let mut directed_edges: HashMap<(QuantPt, QuantPt), usize> = HashMap::new();
        let mut undirected_edges: HashSet<(QuantPt, QuantPt)> = HashSet::new();

        for &fid in &solid.faces {
            let Some(face) = self.faces.get(fid) else {
                continue;
            };
            let m = face.vertices.len();
            for k in 0..m {
                let pa = self.vertices.get(face.vertices[k]).unwrap().point;
                let pb = self.vertices.get(face.vertices[(k + 1) % m]).unwrap().point;
                let qa = quant(pa);
                let qb = quant(pb);
                if qa == qb {
                    continue;
                }
                unique_verts.insert(qa);
                *directed_edges.entry((qa, qb)).or_insert(0) += 1;
                let ukey = if qa < qb { (qa, qb) } else { (qb, qa) };
                undirected_edges.insert(ukey);
            }
        }

        let mut unmatched = 0usize;
        for (&(a, b), &count) in &directed_edges {
            let twin_count = directed_edges.get(&(b, a)).copied().unwrap_or(0);
            if count != 1 || twin_count != 1 {
                unmatched += 1;
            }
        }

        let v = unique_verts.len();
        let e = undirected_edges.len();
        let f = solid.faces.len();
        let euler = v as isize - e as isize + f as isize;

        ManifoldReport {
            vertex_count: v,
            undirected_edge_count: e,
            face_count: f,
            euler_characteristic: euler,
            unmatched_half_edges: unmatched,
            is_closed_manifold: unmatched == 0 && f >= 4,
        }
    }

    /// Extracts all sharp topological feature edges (`dihedral >= 20°`) of a closed `BRep` solid,
    /// filtering out both coplanar splits and smooth curved-fillet tessellation facets.
    pub fn extract_edges(&self, solid_id: SolidId) -> Vec<SolidEdge> {
        self.extract_sharp_edges(solid_id, 20.0_f64.to_radians())
    }

    /// Extracts all topological edges of a closed `BRep` solid whose dihedral angle between
    /// adjacent face normals is at least `min_dihedral_rad`, classified as convex or concave.
    pub fn extract_sharp_edges(&self, solid_id: SolidId, min_dihedral_rad: f64) -> Vec<SolidEdge> {
        let Some(solid) = self.solids.get(solid_id) else {
            return Vec::new();
        };
        type QuantPt = (i64, i64, i64);
        let quant = |p: DVec3| -> QuantPt {
            (
                (p.x * 1e5).round() as i64,
                (p.y * 1e5).round() as i64,
                (p.z * 1e5).round() as i64,
            )
        };

        struct HalfEdgeInfo {
            face_idx: usize,
            face_id: FaceId,
            normal: DVec3,
            pa: DVec3,
            pb: DVec3,
        }

        let mut half_edges: HashMap<(QuantPt, QuantPt), HalfEdgeInfo> = HashMap::new();
        let mut order: Vec<(QuantPt, QuantPt)> = Vec::new();

        for (fi, &fid) in solid.faces.iter().enumerate() {
            let Some(face) = self.faces.get(fid) else {
                continue;
            };
            let m = face.vertices.len();
            let n = face.normal.normalize();
            for k in 0..m {
                let pa = self.vertices.get(face.vertices[k]).unwrap().point;
                let pb = self.vertices.get(face.vertices[(k + 1) % m]).unwrap().point;
                let qa = quant(pa);
                let qb = quant(pb);
                if qa == qb {
                    continue;
                }
                if half_edges.contains_key(&(qa, qb)) {
                    continue;
                }
                order.push((qa, qb));
                half_edges.insert(
                    (qa, qb),
                    HalfEdgeInfo {
                        face_idx: fi,
                        face_id: fid,
                        normal: n,
                        pa,
                        pb,
                    },
                );
            }
        }

        let mut visited: HashSet<(QuantPt, QuantPt)> = HashSet::new();
        let mut edges = Vec::new();

        for (qa, qb) in order {
            let ukey = if qa < qb { (qa, qb) } else { (qb, qa) };
            if !visited.insert(ukey) {
                continue;
            }
            let Some(ha) = half_edges.get(&(qa, qb)) else {
                continue;
            };
            let Some(hb) = half_edges.get(&(qb, qa)) else {
                continue;
            };
            let dot = ha.normal.dot(hb.normal).clamp(-1.0, 1.0);
            let dihedral_rad = dot.acos();
            if dihedral_rad < min_dihedral_rad {
                // Skip coplanar split edges and smooth fillet arc creases
                continue;
            }
            let seg = ha.pb - ha.pa;
            let len = seg.length();
            if len < 1e-8 {
                continue;
            }
            let t_a = seg / len;
            let inward_a = ha.normal.cross(t_a);
            let is_convex = inward_a.dot(hb.normal) < 0.0;

            edges.push(SolidEdge {
                edge_index: edges.len(),
                start: ha.pa,
                end: ha.pb,
                length: len,
                face_a: ha.face_idx,
                face_b: hb.face_idx,
                face_a_id: ha.face_id,
                face_b_id: hb.face_id,
                normal_a: ha.normal,
                normal_b: hb.normal,
                dihedral_rad,
                is_convex,
            });
        }
        edges
    }

    /// Extracts smooth `G1` topological **tangent seam edges** (`0.5° <= dihedral < 20°`)
    /// separating distinct logical CAD surfaces (e.g., planar wall ↔ rolling-ball fillet,
    /// straight fillet ↔ toroidal/spherical corner blend, planar wall ↔ extruded arc)
    /// while hiding internal tessellation facet creases within the same smooth surface patch.
    pub fn extract_tangent_edges(&self, solid_id: SolidId) -> Vec<[DVec3; 2]> {
        let Some(solid) = self.solids.get(solid_id) else {
            return Vec::new();
        };
        const MIN_DIHEDRAL_RAD: f64 = 0.5 * std::f64::consts::PI / 180.0;
        const MAX_DIHEDRAL_RAD: f64 = 20.0 * std::f64::consts::PI / 180.0;

        type QuantPt = (i64, i64, i64);
        let quant = |p: DVec3| -> QuantPt {
            (
                (p.x * 1e5).round() as i64,
                (p.y * 1e5).round() as i64,
                (p.z * 1e5).round() as i64,
            )
        };

        struct HalfEdgeInfo {
            normal: DVec3,
            surface_group: u64,
            pa: DVec3,
            pb: DVec3,
        }

        let mut half_edges: HashMap<(QuantPt, QuantPt), HalfEdgeInfo> = HashMap::new();
        let mut order: Vec<(QuantPt, QuantPt)> = Vec::new();

        for &fid in &solid.faces {
            let Some(face) = self.faces.get(fid) else {
                continue;
            };
            let m = face.vertices.len();
            let n = face.normal.normalize();
            for k in 0..m {
                let pa = self.vertices.get(face.vertices[k]).unwrap().point;
                let pb = self.vertices.get(face.vertices[(k + 1) % m]).unwrap().point;
                let qa = quant(pa);
                let qb = quant(pb);
                if qa == qb || half_edges.contains_key(&(qa, qb)) {
                    continue;
                }
                order.push((qa, qb));
                half_edges.insert(
                    (qa, qb),
                    HalfEdgeInfo {
                        normal: n,
                        surface_group: face.surface_group,
                        pa,
                        pb,
                    },
                );
            }
        }

        let mut visited: HashSet<(QuantPt, QuantPt)> = HashSet::new();
        let mut tangent_segs = Vec::new();

        for (qa, qb) in order {
            let ukey = if qa < qb { (qa, qb) } else { (qb, qa) };
            if !visited.insert(ukey) {
                continue;
            }
            let Some(ha) = half_edges.get(&(qa, qb)) else {
                continue;
            };
            let Some(hb) = half_edges.get(&(qb, qa)) else {
                continue;
            };
            let dihedral_rad = ha.normal.dot(hb.normal).clamp(-1.0, 1.0).acos();
            if !(MIN_DIHEDRAL_RAD..MAX_DIHEDRAL_RAD).contains(&dihedral_rad) {
                continue;
            }
            // Only emit tangent seams involving at least one smooth curved surface (`surface_group > 0`)
            // and strictly separating distinct logical surfaces (hiding internal facet creases AND any
            // stray sub-degree planar triangulation splits).
            if ha.surface_group == 0 && hb.surface_group == 0 {
                continue;
            }
            if ha.surface_group == hb.surface_group {
                continue;
            }
            if (ha.pb - ha.pa).length_squared() < 1e-10 {
                continue;
            }
            tangent_segs.push([ha.pa, ha.pb]);
        }

        tangent_segs
    }

    /// Computes exact signed volume of a closed `BRep` solid using its ear-clipped triangles.
    pub fn solid_volume(&self, solid_id: SolidId) -> f64 {
        let (pos, _, tris) = self.tessellate_solid(solid_id);
        let mut vol6 = 0.0;
        for [a, b, c] in tris {
            let pa = pos[a as usize];
            let pb = pos[b as usize];
            let pc = pos[c as usize];
            vol6 += pa.dot(pb.cross(pc));
        }
        vol6 / 6.0
    }

    /// Point-in-solid membership test via generalized winding number / odd-even ray casting
    /// along an irrational-slope direction to avoid edge/vertex degeneracies.
    pub fn contains_point(&self, solid_id: SolidId, p: DVec3) -> bool {
        let (pos, _, tris) = self.tessellate_solid(solid_id);
        let dir = DVec3::new(0.731_042, 0.517_823, 0.444_161).normalize();
        let mut hits = 0usize;
        for [a, b, c] in tris {
            let v0 = pos[a as usize];
            let v1 = pos[b as usize];
            let v2 = pos[c as usize];
            let e1 = v1 - v0;
            let e2 = v2 - v0;
            let h = dir.cross(e2);
            let det = e1.dot(h);
            if det.abs() < 1e-12 {
                continue;
            }
            let inv_det = 1.0 / det;
            let s = p - v0;
            let u = inv_det * s.dot(h);
            if !(0.0..=1.0).contains(&u) {
                continue;
            }
            let q = s.cross(e1);
            let v = inv_det * dir.dot(q);
            if v < 0.0 || u + v > 1.0 {
                continue;
            }
            let t = inv_det * e2.dot(q);
            if t > 1e-9 {
                hits += 1;
            }
        }
        hits % 2 == 1
    }

    /// Tessellates a solid into flat-shaded triangle buffers `(positions, normals, triangles)`
    /// using 2D ear-clipping per planar face.
    pub fn tessellate_solid(&self, solid_id: SolidId) -> (Vec<DVec3>, Vec<DVec3>, Vec<[u32; 3]>) {
        let mut positions = Vec::new();
        let mut normals = Vec::new();
        let mut triangles = Vec::new();
        let Some(solid) = self.solids.get(solid_id) else {
            return (positions, normals, triangles);
        };

        for &fid in &solid.faces {
            let Some(face) = self.faces.get(fid) else {
                continue;
            };
            let pts: Vec<DVec3> = face
                .vertices
                .iter()
                .filter_map(|&vid| self.vertices.get(vid).map(|v| v.point))
                .collect();
            let m = pts.len();
            if m < 3 {
                continue;
            }
            let n = face.normal.normalize();
            let ref_v = if n.x.abs() < 0.9 { DVec3::X } else { DVec3::Y };
            let u_ax = ref_v.cross(n).normalize();
            let v_ax = n.cross(u_ax);
            let pts2: Vec<(f64, f64)> = pts
                .iter()
                .map(|&p| ((p - pts[0]).dot(u_ax), (p - pts[0]).dot(v_ax)))
                .collect();

            let base = positions.len() as u32;
            for &p in &pts {
                positions.push(p);
                normals.push(n);
            }
            for [ia, ib, ic] in ear_clip_2d(&pts2) {
                triangles.push([base + ia as u32, base + ib as u32, base + ic as u32]);
            }
        }
        (positions, normals, triangles)
    }

    /// Exports a solid to Wavefront `.obj` using 2D ear-clipping triangulation (handles non-convex
    /// planar faces cleanly) and properly bound face normals (`f a//n b//n c//n`).
    pub fn to_obj(&self, solid_id: SolidId, object_name: &str) -> String {
        let mut out = String::new();
        let _ = writeln!(out, "# Aether Kernel Arena B-Rep Solid");
        let _ = writeln!(out, "o {object_name}");
        let Some(solid) = self.solids.get(solid_id) else {
            return out;
        };

        let mut vert_offset = 0u32;
        let mut norm_idx = 0u32;
        for &fid in &solid.faces {
            let Some(face) = self.faces.get(fid) else {
                continue;
            };
            let pts: Vec<DVec3> = face
                .vertices
                .iter()
                .filter_map(|&vid| self.vertices.get(vid).map(|v| v.point))
                .collect();
            let m = pts.len();
            if m < 3 {
                continue;
            }
            for &p in &pts {
                let _ = writeln!(out, "v {:.9} {:.9} {:.9}", p.x, p.y, p.z);
            }
            norm_idx += 1;
            let _ = writeln!(
                out,
                "vn {:.9} {:.9} {:.9}",
                face.normal.x, face.normal.y, face.normal.z
            );

            // Project onto 2D face basis for exact ear-clipping triangulation
            let n = face.normal.normalize();
            let ref_v = if n.x.abs() < 0.9 { DVec3::X } else { DVec3::Y };
            let u_ax = ref_v.cross(n).normalize();
            let v_ax = n.cross(u_ax);
            let pts2: Vec<(f64, f64)> = pts
                .iter()
                .map(|&p| ((p - pts[0]).dot(u_ax), (p - pts[0]).dot(v_ax)))
                .collect();

            let tris = ear_clip_2d(&pts2);
            for [ia, ib, ic] in tris {
                let a = vert_offset + ia as u32 + 1;
                let b = vert_offset + ib as u32 + 1;
                let c = vert_offset + ic as u32 + 1;
                let _ = writeln!(out, "f {a}//{norm_idx} {b}//{norm_idx} {c}//{norm_idx}");
            }
            vert_offset += m as u32;
        }
        out
    }
}

/// 2D ear-clipping triangulation for arbitrary simple CCW polygons (including non-convex faces).
fn ear_clip_2d(pts: &[(f64, f64)]) -> Vec<[usize; 3]> {
    let mut rem: Vec<usize> = (0..pts.len()).collect();
    let mut tris = Vec::with_capacity(pts.len().saturating_sub(2));

    let cross2 = |a: (f64, f64), b: (f64, f64), c: (f64, f64)| -> f64 {
        (b.0 - a.0) * (c.1 - a.1) - (b.1 - a.1) * (c.0 - a.0)
    };
    let pt_in_tri = |p: (f64, f64), a: (f64, f64), b: (f64, f64), c: (f64, f64)| -> bool {
        let c1 = cross2(a, b, p);
        let c2 = cross2(b, c, p);
        let c3 = cross2(c, a, p);
        c1 >= -1e-10 && c2 >= -1e-10 && c3 >= -1e-10
    };

    let mut guard = rem.len() * rem.len() + 10;
    while rem.len() > 3 && guard > 0 {
        guard -= 1;
        let m = rem.len();
        let mut clipped = false;
        for i in 0..m {
            let prev = rem[(i + m - 1) % m];
            let curr = rem[i];
            let next = rem[(i + 1) % m];
            let (a, b, c) = (pts[prev], pts[curr], pts[next]);
            if cross2(a, b, c) <= 1e-10 {
                continue;
            }
            let any_inside = rem.iter().any(|&idx| {
                idx != prev && idx != curr && idx != next && pt_in_tri(pts[idx], a, b, c)
            });
            if !any_inside {
                tris.push([prev, curr, next]);
                rem.remove(i);
                clipped = true;
                break;
            }
        }
        if !clipped {
            break;
        }
    }
    if rem.len() == 3 {
        tris.push([rem[0], rem[1], rem[2]]);
    } else if rem.len() > 3 {
        for k in 1..(rem.len() - 1) {
            tris.push([rem[0], rem[k], rem[k + 1]]);
        }
    }
    tris
}
