use std::fmt::Write as _;

use kernel_geom::ParametricSurface;
use kernel_math::{DVec2, DVec3};
use kernel_ssi::{SsiConfig, intersect_surfaces};

use crate::arena::{
    Arena, ArenaKey, CoEdgeId, EdgeId, FeatureId, LoopId, TrimmedFaceId, VertexId,
};
use crate::cdt::{constrained_delaunay_2d, point_in_polygon_2d};
use crate::provenance::{PersistentTag, ProvenanceDag, ProvenanceOp};
use crate::topology::{SurfaceGeom, Vertex};

/// 3D topological edge in a trimmed curved B-Rep.
#[derive(Debug, Clone)]
pub struct TrimmedEdge {
    pub start: VertexId,
    pub end: VertexId,
    pub curve_3d: Vec<DVec3>,
    pub is_closed: bool,
}

/// Directed half-edge / co-edge carrying its synchronized 2D `(u, v)` pcurve in the owning face's domain.
#[derive(Debug, Clone)]
pub struct CoEdge {
    pub edge: EdgeId,
    pub same_sense: bool,
    pub pcurve_uv: Vec<DVec2>,
    pub next: Option<CoEdgeId>,
    pub prev: Option<CoEdgeId>,
    pub twin: Option<CoEdgeId>,
}

/// Closed 2D trim loop (either outer boundary or inner hole loop) in a face's `(u, v)` domain.
#[derive(Debug, Clone)]
pub struct TrimLoop {
    pub coedges: Vec<CoEdgeId>,
    pub is_outer: bool,
}

/// Curved B-Rep face with an exact `SurfaceGeom`, one outer `TrimLoop`, arbitrary inner hole `TrimLoop`s,
/// surface orientation flag (`true` = natural `du × dv` normal, `false` = flipped), and a persistent TNP tag.
#[derive(Debug, Clone)]
pub struct TrimmedFace {
    pub surface: SurfaceGeom,
    pub outer_loop: LoopId,
    pub inner_loops: Vec<LoopId>,
    pub orientation: bool,
    pub tag: PersistentTag,
}

/// Tessellated output of a trimmed curved B-Rep face.
#[derive(Debug, Clone)]
pub struct TrimmedFaceMesh {
    pub positions: Vec<DVec3>,
    pub normals: Vec<DVec3>,
    pub triangles: Vec<[u32; 3]>,
}

impl TrimmedFaceMesh {
    pub fn to_obj(&self, object_name: &str) -> String {
        let mut out = String::with_capacity(self.positions.len() * 64);
        let _ = writeln!(out, "# Aether Kernel Trimmed Curved B-Rep Face");
        let _ = writeln!(out, "o {object_name}");
        for p in &self.positions {
            let _ = writeln!(out, "v {:.9} {:.9} {:.9}", p.x, p.y, p.z);
        }
        for n in &self.normals {
            let _ = writeln!(out, "vn {:.9} {:.9} {:.9}", n.x, n.y, n.z);
        }
        for &[a, b, c] in &self.triangles {
            let (i, j, k) = (a + 1, b + 1, c + 1);
            let _ = writeln!(out, "f {i}//{i} {j}//{j} {k}//{k}");
        }
        out
    }
}

/// True Half-Edge / Radial-Edge Trimmed Curved B-Rep Arena wired to `kernel-ssi` and `ProvenanceDag`.
#[derive(Debug, Clone, Default)]
pub struct TrimmedBRep {
    pub vertices: Arena<VertexId, Vertex>,
    pub edges: Arena<EdgeId, TrimmedEdge>,
    pub coedges: Arena<CoEdgeId, CoEdge>,
    pub loops: Arena<LoopId, TrimLoop>,
    pub faces: Arena<TrimmedFaceId, TrimmedFace>,
    pub provenance: ProvenanceDag,
}

impl SurfaceGeom {
    pub fn domain_u(&self) -> (f64, f64) {
        match self {
            Self::Plane(s) => s.domain_u(),
            Self::Cylinder(s) => s.domain_u(),
            Self::Sphere(s) => s.domain_u(),
            Self::Bezier(s) => s.domain_u(),
            Self::Nurbs(s) => s.domain_u(),
        }
    }

    pub fn domain_v(&self) -> (f64, f64) {
        match self {
            Self::Plane(s) => s.domain_v(),
            Self::Cylinder(s) => s.domain_v(),
            Self::Sphere(s) => s.domain_v(),
            Self::Bezier(s) => s.domain_v(),
            Self::Nurbs(s) => s.domain_v(),
        }
    }

    pub fn eval(&self, u: f64, v: f64) -> kernel_geom::SurfaceEval {
        match self {
            Self::Plane(s) => s.evaluate(u, v),
            Self::Cylinder(s) => s.evaluate(u, v),
            Self::Sphere(s) => s.evaluate(u, v),
            Self::Bezier(s) => s.evaluate(u, v),
            Self::Nurbs(s) => s.evaluate(u, v),
        }
    }
}

impl TrimmedBRep {
    pub fn new() -> Self {
        Self::default()
    }

    /// Creates an untrimmed `TrimmedFace` covering the full rectangular domain `[u0, u1] × [v0, v1]`
    /// with 4 proper `TrimmedEdge`s and `CoEdge`s linked in a CCW outer loop.
    pub fn add_full_face(
        &mut self,
        surface: SurfaceGeom,
        feature: FeatureId,
        label: &'static str,
    ) -> TrimmedFaceId {
        let (u0, u1) = surface.domain_u();
        let (v0, v1) = surface.domain_v();
        let uv_corners = [
            DVec2::new(u0, v0),
            DVec2::new(u1, v0),
            DVec2::new(u1, v1),
            DVec2::new(u0, v1),
        ];

        let mut vids = [VertexId::from_raw(0, 0); 4];
        for (i, &uv) in uv_corners.iter().enumerate() {
            let pt = surface.eval(uv.x, uv.y).point;
            vids[i] = self.vertices.insert(Vertex { point: pt });
        }

        let mut ce_ids = Vec::with_capacity(4);
        for i in 0..4 {
            let j = (i + 1) % 4;
            let a = uv_corners[i];
            let b = uv_corners[j];
            let pcurve = vec![a, b];
            let curve_3d = (0..=8)
                .map(|k| {
                    let t = k as f64 / 8.0;
                    surface
                        .eval(a.x * (1.0 - t) + b.x * t, a.y * (1.0 - t) + b.y * t)
                        .point
                })
                .collect();
            let eid = self.edges.insert(TrimmedEdge {
                start: vids[i],
                end: vids[j],
                curve_3d,
                is_closed: false,
            });
            let cid = self.coedges.insert(CoEdge {
                edge: eid,
                same_sense: true,
                pcurve_uv: pcurve,
                next: None,
                prev: None,
                twin: None,
            });
            ce_ids.push(cid);
        }
        for i in 0..4 {
            let prev = ce_ids[(i + 3) % 4];
            let next = ce_ids[(i + 1) % 4];
            let ce = self.coedges.get_mut(ce_ids[i]).unwrap();
            ce.prev = Some(prev);
            ce.next = Some(next);
        }

        let outer_loop = self.loops.insert(TrimLoop {
            coedges: ce_ids,
            is_outer: true,
        });

        let mid = surface.eval(0.5 * (u0 + u1), 0.5 * (v0 + v1));
        let tag = self.provenance.record(
            feature,
            ProvenanceOp::Created,
            Vec::new(),
            None,
            label,
            mid.point,
            mid.normal().unwrap_or(DVec3::Z),
        );

        self.faces.insert(TrimmedFace {
            surface,
            outer_loop,
            inner_loops: Vec::new(),
            orientation: true,
            tag,
        })
    }

    /// Creates a `TrimmedFace` with arbitrary custom 2D UV `outer_uv` and `inner_uvs` loops,
    /// explicit `orientation` (`true` = natural normal, `false` = flipped), and TNP provenance parents.
    #[allow(clippy::too_many_arguments)]
    pub fn add_trimmed_face_with_loops(
        &mut self,
        surface: SurfaceGeom,
        outer_uv: Vec<DVec2>,
        inner_uvs: Vec<Vec<DVec2>>,
        orientation: bool,
        feature: FeatureId,
        op: ProvenanceOp,
        parents: Vec<PersistentTag>,
        label: &'static str,
    ) -> TrimmedFaceId {
        let make_loop = |this: &mut Self, uv_pts: Vec<DVec2>, is_outer: bool| -> LoopId {
            let curve_3d: Vec<DVec3> = uv_pts.iter().map(|p| surface.eval(p.x, p.y).point).collect();
            let p0 = curve_3d.first().copied().unwrap_or(DVec3::ZERO);
            let sv = this.vertices.insert(Vertex { point: p0 });
            let eid = this.edges.insert(TrimmedEdge {
                start: sv,
                end: sv,
                curve_3d,
                is_closed: true,
            });
            let cid = this.coedges.insert(CoEdge {
                edge: eid,
                same_sense: true,
                pcurve_uv: uv_pts,
                next: None,
                prev: None,
                twin: None,
            });
            if let Some(ce) = this.coedges.get_mut(cid) {
                ce.next = Some(cid);
                ce.prev = Some(cid);
            }
            this.loops.insert(TrimLoop {
                coedges: vec![cid],
                is_outer,
            })
        };

        let outer_loop = make_loop(self, outer_uv.clone(), true);
        let mut inner_loops = Vec::with_capacity(inner_uvs.len());
        for hole in inner_uvs {
            if hole.len() >= 3 {
                inner_loops.push(make_loop(self, hole, false));
            }
        }

        let centroid_uv = if outer_uv.is_empty() {
            let (u0, u1) = surface.domain_u();
            let (v0, v1) = surface.domain_v();
            DVec2::new(0.5 * (u0 + u1), 0.5 * (v0 + v1))
        } else {
            outer_uv.iter().copied().fold(DVec2::ZERO, |a, b| a + b) / (outer_uv.len() as f64)
        };
        let mid = surface.eval(centroid_uv.x, centroid_uv.y);
        let nrm = mid.normal().unwrap_or(DVec3::Z) * if orientation { 1.0 } else { -1.0 };
        let tag = self
            .provenance
            .record(feature, op, parents, None, label, mid.point, nrm);

        self.faces.insert(TrimmedFace {
            surface,
            outer_loop,
            inner_loops,
            orientation,
            tag,
        })
    }

    /// Directly trims a closed UV loop (such as a Choi & Ju curved fillet contact pcurve)
    /// as an inner hole loop on `face_id`, recording `ProvenanceOp::Split`.
    pub fn add_inner_hole_uv(
        &mut self,
        face_id: TrimmedFaceId,
        pcurve_uv: Vec<DVec2>,
        feature: FeatureId,
        label: &'static str,
    ) -> bool {
        if pcurve_uv.len() < 3 {
            return false;
        }
        let Some(face) = self.faces.get(face_id) else {
            return false;
        };
        let surf = face.surface.clone();
        let parent_tag = face.tag;
        let curve_3d: Vec<DVec3> = pcurve_uv.iter().map(|p| surf.eval(p.x, p.y).point).collect();
        let p0 = curve_3d[0];
        let seam_v = self.vertices.insert(Vertex { point: p0 });
        let eid = self.edges.insert(TrimmedEdge {
            start: seam_v,
            end: seam_v,
            curve_3d,
            is_closed: true,
        });
        let cid = self.coedges.insert(CoEdge {
            edge: eid,
            same_sense: true,
            pcurve_uv,
            next: None,
            prev: None,
            twin: None,
        });
        if let Some(ce) = self.coedges.get_mut(cid) {
            ce.next = Some(cid);
            ce.prev = Some(cid);
        }
        let hole_loop = self.loops.insert(TrimLoop {
            coedges: vec![cid],
            is_outer: false,
        });
        if let Some(f) = self.faces.get_mut(face_id) {
            f.inner_loops.push(hole_loop);
            f.tag = self.provenance.record(
                feature,
                ProvenanceOp::Split,
                vec![parent_tag],
                None,
                label,
                p0,
                DVec3::Z,
            );
            return true;
        }
        false
    }

    /// Intersects `face_id`'s exact curved surface with `cutter` via `kernel-ssi` and adds every
    /// closed intersection branch as an exact inner hole `TrimLoop` (with synchronized 3D edge + 2D pcurve).
    /// Returns the number of inner hole loops punched into the face.
    pub fn punch_hole_by_surface<S: ParametricSurface>(
        &mut self,
        face_id: TrimmedFaceId,
        cutter: &S,
        ssi_cfg: SsiConfig,
        feature: FeatureId,
    ) -> usize {
        let Some(face) = self.faces.get(face_id) else {
            return 0;
        };
        let surf_clone = face.surface.clone();
        let parent_tag = face.tag;

        let ssi = match &surf_clone {
            SurfaceGeom::Plane(s) => intersect_surfaces(s, cutter, ssi_cfg),
            SurfaceGeom::Cylinder(s) => intersect_surfaces(s, cutter, ssi_cfg),
            SurfaceGeom::Sphere(s) => intersect_surfaces(s, cutter, ssi_cfg),
            SurfaceGeom::Bezier(s) => intersect_surfaces(s, cutter, ssi_cfg),
            SurfaceGeom::Nurbs(s) => intersect_surfaces(s, cutter, ssi_cfg),
        };

        let mut punched = 0usize;
        for curve in ssi.curves {
            if !curve.is_closed || curve.points.len() < 3 {
                continue;
            }
            let p0 = curve.points[0].point;
            let seam_v = self.vertices.insert(Vertex { point: p0 });
            let curve_3d: Vec<DVec3> = curve.points.iter().map(|p| p.point).collect();
            let pcurve_uv: Vec<DVec2> = curve.points.iter().map(|p| DVec2::new(p.ua, p.va)).collect();

            let eid = self.edges.insert(TrimmedEdge {
                start: seam_v,
                end: seam_v,
                curve_3d,
                is_closed: true,
            });
            let cid = self.coedges.insert(CoEdge {
                edge: eid,
                same_sense: true,
                pcurve_uv,
                next: None,
                prev: None,
                twin: None,
            });
            if let Some(ce) = self.coedges.get_mut(cid) {
                ce.next = Some(cid);
                ce.prev = Some(cid);
            }
            let hole_loop = self.loops.insert(TrimLoop {
                coedges: vec![cid],
                is_outer: false,
            });

            if let Some(f) = self.faces.get_mut(face_id) {
                f.inner_loops.push(hole_loop);
                let new_tag = self.provenance.record(
                    feature,
                    ProvenanceOp::Split,
                    vec![parent_tag],
                    None,
                    "trimmed_face_with_hole",
                    p0,
                    DVec3::Z,
                );
                f.tag = new_tag;
                punched += 1;
            }
        }
        punched
    }

    /// Collects the ordered 2D UV polygon of a `TrimLoop`.
    pub fn loop_uv_polygon(&self, loop_id: LoopId) -> Vec<DVec2> {
        let Some(lp) = self.loops.get(loop_id) else {
            return Vec::new();
        };
        let mut pts = Vec::new();
        for &cid in &lp.coedges {
            if let Some(ce) = self.coedges.get(cid) {
                if ce.pcurve_uv.len() >= 2 && !pts.is_empty() {
                    pts.extend_from_slice(&ce.pcurve_uv[1..]);
                } else {
                    pts.extend_from_slice(&ce.pcurve_uv);
                }
            }
        }
        pts
    }

    /// Collects the ordered 3D boundary polyline of a `TrimLoop` by evaluating each UV point
    /// directly on the owning face's exact surface.
    pub fn loop_3d_polygon(&self, face_id: TrimmedFaceId, loop_id: LoopId) -> Vec<DVec3> {
        let Some(face) = self.faces.get(face_id) else {
            return Vec::new();
        };
        let uv = self.loop_uv_polygon(loop_id);
        uv.into_iter()
            .map(|p| face.surface.eval(p.x, p.y).point)
            .collect()
    }

    /// Tests whether UV coordinate `uv` lies strictly inside the trimmed face
    /// (inside `outer_loop` AND outside every inner hole loop).
    pub fn point_in_trimmed_face(&self, face_id: TrimmedFaceId, uv: DVec2) -> bool {
        let Some(face) = self.faces.get(face_id) else {
            return false;
        };
        let outer = self.loop_uv_polygon(face.outer_loop);
        if !point_in_polygon_2d(uv, &outer) {
            return false;
        }
        for &hole_id in &face.inner_loops {
            let hole = self.loop_uv_polygon(hole_id);
            if point_in_polygon_2d(uv, &hole) {
                return false;
            }
        }
        true
    }

    /// Tessellates a trimmed curved B-Rep face using **exact 2D Conforming Constrained Delaunay
    /// Triangulation (CDT)** in `(u, v)` space so every outer trim boundary and inner SSI hole loop
    /// is preserved verbatim with zero staircase clipping.
    pub fn tessellate_trimmed_face(
        &self,
        face_id: TrimmedFaceId,
        nu_steps: usize,
        nv_steps: usize,
    ) -> TrimmedFaceMesh {
        let Some(face) = self.faces.get(face_id) else {
            return TrimmedFaceMesh {
                positions: Vec::new(),
                normals: Vec::new(),
                triangles: Vec::new(),
            };
        };
        let nu = nu_steps.max(4);
        let nv = nv_steps.max(4);
        let (u0, u1) = face.surface.domain_u();
        let (v0, v1) = face.surface.domain_v();
        let du = (u1 - u0) / ((nu - 1) as f64);
        let dv = (v1 - v0) / ((nv - 1) as f64);
        let max_outer_seg = du.max(dv) * 1.25;

        let raw_outer = self.loop_uv_polygon(face.outer_loop);
        let outer = subdivide_loop_max_edge(&raw_outer, max_outer_seg);
        let holes: Vec<Vec<DVec2>> = face
            .inner_loops
            .iter()
            .map(|&lid| self.loop_uv_polygon(lid))
            .collect();

        let mut steiner = Vec::with_capacity((nu - 2) * (nv - 2));
        for i in 1..(nu - 1) {
            let u = u0 + (i as f64) * du;
            for j in 1..(nv - 1) {
                let v = v0 + (j as f64) * dv;
                steiner.push(DVec2::new(u, v));
            }
        }

        let clearance = 0.25 * du.min(dv);
        let cdt = constrained_delaunay_2d(&outer, &holes, &steiner, clearance);

        let mut positions = Vec::with_capacity(cdt.vertices.len());
        let mut normals = Vec::with_capacity(cdt.vertices.len());
        let n_sign = if face.orientation { 1.0 } else { -1.0 };
        for uv in &cdt.vertices {
            let e = face.surface.eval(uv.x, uv.y);
            positions.push(e.point);
            normals.push(e.normal().unwrap_or(DVec3::Z) * n_sign);
        }

        let triangles: Vec<[u32; 3]> = cdt
            .triangles
            .into_iter()
            .map(|[a, b, c]| {
                if face.orientation {
                    [a as u32, b as u32, c as u32]
                } else {
                    [a as u32, c as u32, b as u32]
                }
            })
            .collect();

        TrimmedFaceMesh {
            positions,
            normals,
            triangles,
        }
    }
}

/// Subdivides any segment of a closed 2D polygon longer than `max_seg` for clean CDT aspect ratios.
fn subdivide_loop_max_edge(poly: &[DVec2], max_seg: f64) -> Vec<DVec2> {
    let mut clean: Vec<DVec2> = Vec::with_capacity(poly.len());
    for &p in poly {
        if clean.last().is_none_or(|&q| (p - q).length_squared() > 1e-18) {
            clean.push(p);
        }
    }
    while clean.len() >= 2 && (clean[0] - *clean.last().unwrap()).length_squared() <= 1e-18 {
        clean.pop();
    }
    let n = clean.len();
    if n < 3 || max_seg <= 1e-12 {
        return clean;
    }
    let mut out = Vec::with_capacity(n * 2);
    for i in 0..n {
        let a = clean[i];
        let b = clean[(i + 1) % n];
        let len = (b - a).length();
        let steps = ((len / max_seg).ceil() as usize).max(1);
        for s in 0..steps {
            let t = (s as f64) / (steps as f64);
            out.push(a + t * (b - a));
        }
    }
    out
}

#[cfg(test)]
mod tests {
    use kernel_geom::{BezierSurface, Cylinder};

    use super::*;

    #[test]
    fn cylinder_punches_exact_closed_hole_through_curved_bezier_fender() {
        let mut grid = Vec::new();
        for i in 0..=4 {
            let u = i as f64 / 4.0;
            for j in 0..=4 {
                let v = j as f64 / 4.0;
                let x = 6.0 * (u - 0.5);
                let y = 6.0 * (v - 0.5);
                let z = 0.25 * (x * x + y * y) * 0.15;
                grid.push(DVec3::new(x, y, z));
            }
        }
        let fender = BezierSurface::new(4, 4, grid).unwrap();
        let drill = Cylinder::new(DVec3::new(0.0, 0.0, -2.0), 1.0, 5.0).unwrap();

        let mut tbrep = TrimmedBRep::new();
        let face_id = tbrep.add_full_face(SurfaceGeom::Bezier(fender), FeatureId(1), "fender");
        let holes = tbrep.punch_hole_by_surface(face_id, &drill, SsiConfig::default(), FeatureId(2));
        assert_eq!(holes, 1, "Expected 1 closed circular hole loop punched via SSI");

        // Center (u=0.5, v=0.5) must now be OUTSIDE the trimmed face (inside the punched hole!)
        assert!(!tbrep.point_in_trimmed_face(face_id, DVec2::new(0.5, 0.5)));
        // Corner region (u=0.1, v=0.1) must remain INSIDE the trimmed face
        assert!(tbrep.point_in_trimmed_face(face_id, DVec2::new(0.1, 0.1)));

        let mesh = tbrep.tessellate_trimmed_face(face_id, 32, 32);
        let full_tris = 31 * 31 * 2;
        assert!(mesh.triangles.len() < full_tris && mesh.triangles.len() > full_tris / 2);
    }
}
