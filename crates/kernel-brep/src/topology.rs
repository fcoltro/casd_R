use std::collections::{HashMap, HashSet};
use std::fmt::Write as _;

use kernel_geom::{BezierSurface, Cone, Cylinder, NurbsSurface, Plane, Sphere, Torus};
use kernel_math::DVec3;

use crate::arena::{Arena, FaceId, FeatureId, SolidId, VertexId};
use crate::provenance::{PersistentTag, ProvenanceDag, ProvenanceOp};

/// Underlying exact surface geometry attached to a B-Rep face.
#[derive(Debug, Clone)]
pub enum SurfaceGeom {
    Plane(Plane),
    Cylinder(Cylinder),
    Sphere(Sphere),
    Cone(Cone),
    Torus(Torus),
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

    /// Computes exact total surface area of a `BRep` solid from its ear-clipped triangles.
    pub fn solid_surface_area(&self, solid_id: SolidId) -> f64 {
        let (pos, _, tris) = self.tessellate_solid(solid_id);
        let mut area = 0.0;
        for [a, b, c] in tris {
            let pa = pos[a as usize];
            let pb = pos[b as usize];
            let pc = pos[c as usize];
            area += 0.5 * (pb - pa).cross(pc - pa).length();
        }
        area
    }

    /// Computes the exact 3D volume-weighted center of mass (centroid) of a closed `BRep` solid.
    pub fn solid_centroid(&self, solid_id: SolidId) -> Option<DVec3> {
        let (pos, _, tris) = self.tessellate_solid(solid_id);
        let mut vol6 = 0.0;
        let mut mom = DVec3::ZERO;
        for [a, b, c] in tris {
            let pa = pos[a as usize];
            let pb = pos[b as usize];
            let pc = pos[c as usize];
            let v6 = pa.dot(pb.cross(pc));
            vol6 += v6;
            mom += (pa + pb + pc) * (v6 * 0.25);
        }
        if vol6.abs() < 1e-12 {
            None
        } else {
            Some(mom / vol6)
        }
    }

    /// Returns the exact axis-aligned bounding box `(min, max)` of a `BRep` solid.
    pub fn solid_bounding_box(&self, solid_id: SolidId) -> Option<(DVec3, DVec3)> {
        let solid = self.solids.get(solid_id)?;
        let mut mn = DVec3::splat(f64::INFINITY);
        let mut mx = DVec3::splat(f64::NEG_INFINITY);
        let mut any = false;
        for &fid in &solid.faces {
            if let Some(face) = self.faces.get(fid) {
                for &vid in &face.vertices {
                    if let Some(v) = self.vertices.get(vid) {
                        mn = mn.min(v.point);
                        mx = mx.max(v.point);
                        any = true;
                    }
                }
            }
        }
        any.then_some((mn, mx))
    }

    /// Creates a watertight, closed-manifold (`χ = 2`) B-Rep cylinder with smooth-grouped lateral
    /// wall faces (for G1 shading) and crisp sharp planar top/bottom circular caps (allowing 360°
    /// tangent-propagated edge fillets, chamfers, shelling, push/pull, plane cut, and Booleans).
    pub fn create_cylinder(
        &mut self,
        base_center: DVec3,
        axis: DVec3,
        radius: f64,
        height: f64,
        segments: usize,
        feature: FeatureId,
    ) -> Option<SolidId> {
        if radius <= 1e-7 || height <= 1e-7 || axis.length_squared() < 1e-14 {
            return None;
        }
        let n = segments.clamp(8, 128);
        let z_ax = axis.normalize();
        let ref_v = if z_ax.x.abs() < 0.9 { DVec3::X } else { DVec3::Y };
        let x_ax = (ref_v - ref_v.dot(z_ax) * z_ax).normalize();
        let y_ax = z_ax.cross(x_ax).normalize();

        let mut bot = Vec::with_capacity(n);
        let mut top = Vec::with_capacity(n);
        for i in 0..n {
            let ang = std::f64::consts::TAU * (i as f64) / (n as f64);
            let p_bot = base_center + (x_ax * ang.cos() + y_ax * ang.sin()) * radius;
            let p_top = p_bot + z_ax * height;
            bot.push(self.add_vertex(p_bot));
            top.push(self.add_vertex(p_top));
        }

        let cyl_group = self.alloc_surface_group();
        let mut face_ids = Vec::with_capacity(n + 2);

        // Bottom cap (-z_ax, CW from +z = CCW from -z)
        let mut bot_loop = Vec::with_capacity(n);
        bot_loop.push(bot[0]);
        for i in (1..n).rev() {
            bot_loop.push(bot[i]);
        }
        let bot_plane = Plane::from_origin_normal(base_center, -z_ax).unwrap_or(Plane {
            origin: base_center,
            x_axis: x_ax,
            y_axis: -y_ax,
            u_range: (-radius, radius),
            v_range: (-radius, radius),
        });
        let bot_tag = self.provenance.record(
            feature,
            ProvenanceOp::Created,
            Vec::new(),
            None,
            "cyl_bottom",
            base_center,
            -z_ax,
        );
        let bot_fid = self.faces.insert(Face {
            vertices: bot_loop,
            normal: -z_ax,
            surface: SurfaceGeom::Plane(bot_plane),
            tag: bot_tag,
            surface_group: 0,
        });
        self.provenance.bind_face(bot_tag, bot_fid);
        face_ids.push(bot_fid);

        // Top cap (+z_ax)
        let top_center = base_center + z_ax * height;
        let top_plane = Plane::from_origin_normal(top_center, z_ax).unwrap_or(Plane {
            origin: top_center,
            x_axis: x_ax,
            y_axis: y_ax,
            u_range: (-radius, radius),
            v_range: (-radius, radius),
        });
        let top_tag = self.provenance.record(
            feature,
            ProvenanceOp::Created,
            Vec::new(),
            None,
            "cyl_top",
            top_center,
            z_ax,
        );
        let top_fid = self.faces.insert(Face {
            vertices: top.clone(),
            normal: z_ax,
            surface: SurfaceGeom::Plane(top_plane),
            tag: top_tag,
            surface_group: 0,
        });
        self.provenance.bind_face(top_tag, top_fid);
        face_ids.push(top_fid);

        // Lateral smooth-grouped cylinder wall quads
        for i in 0..n {
            let j = (i + 1) % n;
            let pa = self.vertices.get(bot[i])?.point;
            let pb = self.vertices.get(bot[j])?.point;
            let pc = self.vertices.get(top[j])?.point;
            let pd = self.vertices.get(top[i])?.point;
            let normal = (pb - pa).cross(pc - pa).normalize();
            let centroid = (pa + pb + pc + pd) * 0.25;
            let plane = Plane::from_origin_normal(pa, normal).unwrap_or(Plane {
                origin: pa,
                x_axis: (pb - pa).normalize(),
                y_axis: z_ax,
                u_range: (-1.0, 1.0),
                v_range: (-1.0, 1.0),
            });
            let tag = self.provenance.record(
                feature,
                ProvenanceOp::Created,
                Vec::new(),
                None,
                "cyl_side",
                centroid,
                normal,
            );
            let fid = self.faces.insert(Face {
                vertices: vec![bot[i], bot[j], top[j], top[i]],
                normal,
                surface: SurfaceGeom::Plane(plane),
                tag,
                surface_group: cyl_group,
            });
            self.provenance.bind_face(tag, fid);
            face_ids.push(fid);
        }

        Some(self.solids.insert(Solid { faces: face_ids }))
    }

    /// Creates a watertight, closed-manifold (`χ = 2`) smooth-grouped B-Rep UV sphere solid
    /// ready for arbitrary B-Rep Booleans, Plane Cut, and Shelling.
    pub fn create_sphere(
        &mut self,
        center: DVec3,
        radius: f64,
        u_segs: usize,
        v_segs: usize,
        feature: FeatureId,
    ) -> Option<SolidId> {
        if radius <= 1e-7 {
            return None;
        }
        let nu = u_segs.clamp(8, 96);
        let nv = v_segs.clamp(6, 48);
        let v_south = self.add_vertex(center - DVec3::Z * radius);
        let v_north = self.add_vertex(center + DVec3::Z * radius);

        let mut rings: Vec<Vec<VertexId>> = Vec::with_capacity(nv - 1);
        for r in 1..nv {
            let phi = -std::f64::consts::FRAC_PI_2
                + std::f64::consts::PI * (r as f64) / (nv as f64);
            let cp = phi.cos();
            let sp = phi.sin();
            let mut ring = Vec::with_capacity(nu);
            for i in 0..nu {
                let th = std::f64::consts::TAU * (i as f64) / (nu as f64);
                let p = center + DVec3::new(cp * th.cos(), cp * th.sin(), sp) * radius;
                ring.push(self.add_vertex(p));
            }
            rings.push(ring);
        }

        let sph_group = self.alloc_surface_group();
        let mut face_ids = Vec::with_capacity(nu * nv);
        let mut push_face = |brep: &mut Self, vids: Vec<VertexId>, label: &'static str| {
            let pts: Vec<DVec3> = vids
                .iter()
                .filter_map(|&vid| brep.vertices.get(vid).map(|v| v.point))
                .collect();
            if pts.len() < 3 {
                return;
            }
            let n_raw = (pts[1] - pts[0]).cross(pts[2] - pts[0]);
            if n_raw.length_squared() < 1e-18 {
                return;
            }
            let normal = n_raw.normalize();
            let centroid = pts.iter().copied().fold(DVec3::ZERO, |a, b| a + b) / (pts.len() as f64);
            let plane = Plane::from_origin_normal(pts[0], normal).unwrap_or(Plane {
                origin: pts[0],
                x_axis: DVec3::X,
                y_axis: DVec3::Y,
                u_range: (-1.0, 1.0),
                v_range: (-1.0, 1.0),
            });
            let tag = brep.provenance.record(
                feature,
                ProvenanceOp::Created,
                Vec::new(),
                None,
                label,
                centroid,
                normal,
            );
            let fid = brep.faces.insert(Face {
                vertices: vids,
                normal,
                surface: SurfaceGeom::Plane(plane),
                tag,
                surface_group: sph_group,
            });
            brep.provenance.bind_face(tag, fid);
            face_ids.push(fid);
        };

        // South cap triangles
        for i in 0..nu {
            let j = (i + 1) % nu;
            push_face(self, vec![v_south, rings[0][j], rings[0][i]], "sph_south");
        }
        // Middle quad rings
        for r in 0..(nv - 2) {
            for i in 0..nu {
                let j = (i + 1) % nu;
                push_face(
                    self,
                    vec![rings[r][i], rings[r][j], rings[r + 1][j], rings[r + 1][i]],
                    "sph_mid",
                );
            }
        }
        // North cap triangles
        let last = nv - 2;
        for i in 0..nu {
            let j = (i + 1) % nu;
            push_face(self, vec![rings[last][i], rings[last][j], v_north], "sph_north");
        }

        (!face_ids.is_empty()).then(|| self.solids.insert(Solid { faces: face_ids }))
    }

    /// Converts a closed triangle mesh `(positions, triangles)` into a watertight `BRep` solid,
    /// welding coincident vertices (within `1e-5`), filtering degenerate triangles, and ensuring
    /// positive outward orientation.
    pub fn from_closed_mesh(
        &mut self,
        positions: &[DVec3],
        triangles: &[[u32; 3]],
        smooth_group: u64,
        feature: FeatureId,
    ) -> Option<SolidId> {
        if positions.is_empty() || triangles.len() < 4 {
            return None;
        }
        let scale = 1e5;
        let quant = |p: DVec3| -> (i64, i64, i64) {
            (
                (p.x * scale).round() as i64,
                (p.y * scale).round() as i64,
                (p.z * scale).round() as i64,
            )
        };
        let mut weld_map: HashMap<(i64, i64, i64), VertexId> = HashMap::new();
        let mut idx_to_vid: Vec<VertexId> = Vec::with_capacity(positions.len());
        for &p in positions {
            let vid = *weld_map.entry(quant(p)).or_insert_with(|| self.add_vertex(p));
            idx_to_vid.push(vid);
        }

        // Collect non-degenerate triangles and compute signed volume
        let mut clean_tris: Vec<[VertexId; 3]> = Vec::with_capacity(triangles.len());
        let mut vol6 = 0.0;
        for &[ia, ib, ic] in triangles {
            let (Some(&va), Some(&vb), Some(&vc)) = (
                idx_to_vid.get(ia as usize),
                idx_to_vid.get(ib as usize),
                idx_to_vid.get(ic as usize),
            ) else {
                continue;
            };
            if va == vb || vb == vc || vc == va {
                continue;
            }
            let pa = self.vertices.get(va)?.point;
            let pb = self.vertices.get(vb)?.point;
            let pc = self.vertices.get(vc)?.point;
            if (pb - pa).cross(pc - pa).length_squared() < 1e-16 {
                continue;
            }
            vol6 += pa.dot(pb.cross(pc));
            clean_tris.push([va, vb, vc]);
        }
        if clean_tris.len() < 4 {
            return None;
        }
        let flip = vol6 < 0.0;
        let mut face_ids = Vec::with_capacity(clean_tris.len());
        for mut tri in clean_tris {
            if flip {
                tri.swap(1, 2);
            }
            let pa = self.vertices.get(tri[0])?.point;
            let pb = self.vertices.get(tri[1])?.point;
            let pc = self.vertices.get(tri[2])?.point;
            let normal = (pb - pa).cross(pc - pa).normalize();
            let centroid = (pa + pb + pc) / 3.0;
            let plane = Plane::from_origin_normal(pa, normal).unwrap_or(Plane {
                origin: pa,
                x_axis: DVec3::X,
                y_axis: DVec3::Y,
                u_range: (-1.0, 1.0),
                v_range: (-1.0, 1.0),
            });
            let tag = self.provenance.record(
                feature,
                ProvenanceOp::Created,
                Vec::new(),
                None,
                "mesh_face",
                centroid,
                normal,
            );
            let fid = self.faces.insert(Face {
                vertices: tri.to_vec(),
                normal,
                surface: SurfaceGeom::Plane(plane),
                tag,
                surface_group: smooth_group,
            });
            self.provenance.bind_face(tag, fid);
            face_ids.push(fid);
        }
        Some(self.solids.insert(Solid { faces: face_ids }))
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

#[cfg(test)]
mod tests {
    use std::f64::consts::PI;

    use super::*;
    use crate::curved_boolean::SolidOracle;

    #[test]
    fn brep_cylinder_sphere_mass_properties_and_mirrored_oracle_exact() {
        let mut brep = BRep::new();
        let cyl = brep
            .create_cylinder(DVec3::new(0.0, 0.0, 0.0), DVec3::Z, 1.5, 4.0, 36, FeatureId(1))
            .expect("create_cylinder succeeds");
        let rep_c = brep.validate_solid(cyl);
        assert!(rep_c.is_closed_manifold && rep_c.unmatched_half_edges == 0 && rep_c.euler_characteristic == 2);
        let exact_cyl_vol = PI * 1.5 * 1.5 * 4.0;
        let cyl_vol = brep.solid_volume(cyl);
        assert!((cyl_vol - exact_cyl_vol).abs() / exact_cyl_vol < 0.01);
        let exact_cyl_area = 2.0 * PI * 1.5 * 4.0 + 2.0 * PI * 1.5 * 1.5;
        let cyl_area = brep.solid_surface_area(cyl);
        assert!((cyl_area - exact_cyl_area).abs() / exact_cyl_area < 0.01);
        let cyl_cen = brep.solid_centroid(cyl).unwrap();
        assert!((cyl_cen - DVec3::new(0.0, 0.0, 2.0)).length() < 1e-6);

        let sph = brep
            .create_sphere(DVec3::new(3.0, -1.0, 2.0), 2.0, 32, 20, FeatureId(2))
            .expect("create_sphere succeeds");
        let rep_s = brep.validate_solid(sph);
        assert!(rep_s.is_closed_manifold && rep_s.unmatched_half_edges == 0 && rep_s.euler_characteristic == 2);
        let exact_sph_vol = (4.0 / 3.0) * PI * 8.0;
        let sph_vol = brep.solid_volume(sph);
        assert!((sph_vol - exact_sph_vol).abs() / exact_sph_vol < 0.02);
        let sph_cen = brep.solid_centroid(sph).unwrap();
        assert!((sph_cen - DVec3::new(3.0, -1.0, 2.0)).length() < 1e-6);

        // Mirrored SolidOracle must reflect point-membership classification identically!
        let orig = SolidOracle::Box {
            min: DVec3::new(1.0, 0.0, 0.0),
            max: DVec3::new(3.0, 2.0, 2.0),
        };
        let mirrored = orig.mirror(DVec3::ZERO, DVec3::X);
        assert!(mirrored.contains(DVec3::new(-2.0, 1.0, 1.0), 1e-4));
        assert!(!mirrored.contains(DVec3::new(2.0, 1.0, 1.0), 1e-4));
    }
}
