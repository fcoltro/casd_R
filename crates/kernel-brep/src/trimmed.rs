use std::fmt::Write as _;

use kernel_geom::ParametricSurface;
use kernel_math::{DVec2, DVec3, IntervalBox3};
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

/// Topological & geometric validation report for a closed or open `TrimmedSolid`.
#[derive(Debug, Clone)]
pub struct TrimmedSolidReport {
    pub face_count: usize,
    pub coedge_count: usize,
    pub stitched_coedges: usize,
    pub unmatched_coedges: usize,
    pub max_seam_gap: f64,
    pub signed_volume: f64,
    pub surface_area: f64,
    pub centroid: DVec3,
    pub bounding_box: IntervalBox3,
    pub is_watertight: bool,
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
            Self::Cone(s) => s.domain_u(),
            Self::Torus(s) => s.domain_u(),
            Self::Bezier(s) => s.domain_u(),
            Self::Nurbs(s) => s.domain_u(),
        }
    }

    pub fn domain_v(&self) -> (f64, f64) {
        match self {
            Self::Plane(s) => s.domain_v(),
            Self::Cylinder(s) => s.domain_v(),
            Self::Sphere(s) => s.domain_v(),
            Self::Cone(s) => s.domain_v(),
            Self::Torus(s) => s.domain_v(),
            Self::Bezier(s) => s.domain_v(),
            Self::Nurbs(s) => s.domain_v(),
        }
    }

    pub fn is_periodic_u(&self) -> bool {
        match self {
            Self::Plane(s) => s.is_periodic_u(),
            Self::Cylinder(s) => s.is_periodic_u(),
            Self::Sphere(s) => s.is_periodic_u(),
            Self::Cone(s) => s.is_periodic_u(),
            Self::Torus(s) => s.is_periodic_u(),
            Self::Bezier(s) => s.is_periodic_u(),
            Self::Nurbs(s) => s.is_periodic_u(),
        }
    }

    pub fn is_periodic_v(&self) -> bool {
        match self {
            Self::Plane(s) => s.is_periodic_v(),
            Self::Cylinder(s) => s.is_periodic_v(),
            Self::Sphere(s) => s.is_periodic_v(),
            Self::Cone(s) => s.is_periodic_v(),
            Self::Torus(s) => s.is_periodic_v(),
            Self::Bezier(s) => s.is_periodic_v(),
            Self::Nurbs(s) => s.is_periodic_v(),
        }
    }

    pub fn bounding_box(&self) -> IntervalBox3 {
        match self {
            Self::Plane(s) => s.bounding_box(),
            Self::Cylinder(s) => s.bounding_box(),
            Self::Sphere(s) => s.bounding_box(),
            Self::Cone(s) => s.bounding_box(),
            Self::Torus(s) => s.bounding_box(),
            Self::Bezier(s) => s.bounding_box(),
            Self::Nurbs(s) => s.bounding_box(),
        }
    }

    pub fn eval(&self, u: f64, v: f64) -> kernel_geom::SurfaceEval {
        match self {
            Self::Plane(s) => s.evaluate(u, v),
            Self::Cylinder(s) => s.evaluate(u, v),
            Self::Sphere(s) => s.evaluate(u, v),
            Self::Cone(s) => s.evaluate(u, v),
            Self::Torus(s) => s.evaluate(u, v),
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
            SurfaceGeom::Cone(s) => intersect_surfaces(s, cutter, ssi_cfg),
            SurfaceGeom::Torus(s) => intersect_surfaces(s, cutter, ssi_cfg),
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
        let su = (u1 - u0).abs().max(1e-9);
        let sv = (v1 - v0).abs().max(1e-9);
        let to_norm = |p: DVec2| DVec2::new((p.x - u0) / su, (p.y - v0) / sv);
        let from_norm = |p: DVec2| DVec2::new(u0 + p.x * su, v0 + p.y * sv);
        let du_n = 1.0 / ((nu - 1) as f64);
        let dv_n = 1.0 / ((nv - 1) as f64);

        let raw_outer_n: Vec<DVec2> = self
            .loop_uv_polygon(face.outer_loop)
            .into_iter()
            .map(to_norm)
            .collect();
        let outer = subdivide_loop_max_edge_uv(&raw_outer_n, du_n * 1.25, dv_n * 1.25);
        let holes: Vec<Vec<DVec2>> = face
            .inner_loops
            .iter()
            .map(|&lid| {
                self.loop_uv_polygon(lid)
                    .into_iter()
                    .map(to_norm)
                    .collect()
            })
            .collect();

        // A loop on a periodic surface may run past the nominal domain (e.g. a torus band crossing
        // v = 2π), so continue the grid over the whole loop. The CDT discards points outside it.
        let grid = |step: f64, n: usize, lo: f64, hi: f64| {
            let first = ((lo / step).floor() as i64 + 1).clamp(-(n as i64), 1);
            let last = ((hi / step).ceil() as i64 - 1).clamp(n as i64 - 2, 2 * n as i64);
            (first..=last).map(move |i| i as f64 * step)
        };
        let (lo, hi) = outer.iter().fold(
            (DVec2::splat(f64::INFINITY), DVec2::splat(f64::NEG_INFINITY)),
            |(lo, hi), &p| (lo.min(p), hi.max(p)),
        );
        let mut steiner = Vec::with_capacity((nu - 2) * (nv - 2));
        for un in grid(du_n, nu, lo.x, hi.x) {
            for vn in grid(dv_n, nv, lo.y, hi.y) {
                steiner.push(DVec2::new(un, vn));
            }
        }

        let clearance = 0.25 * du_n.min(dv_n);
        let cdt = constrained_delaunay_2d(&outer, &holes, &steiner, clearance);

        let mut positions = Vec::with_capacity(cdt.vertices.len());
        let mut normals = Vec::with_capacity(cdt.vertices.len());
        let n_sign = if face.orientation { 1.0 } else { -1.0 };
        for uv_n in &cdt.vertices {
            let uv = from_norm(*uv_n);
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

    /// Stitches topological twin `CoEdge`s across a set of `TrimmedFaceId`s (including periodic
    /// `u = 0 / 2π` seam co-edges on the same surface) by matching 3D edge polylines within `tol`.
    /// Returns `(total_coedges, stitched_coedges, max_matched_gap)`.
    pub fn stitch_twins(&mut self, faces: &[TrimmedFaceId], tol: f64) -> (usize, usize, f64) {
        struct CeSample {
            cid: CoEdgeId,
            face_idx: usize,
            pts: Vec<DVec3>,
            bbox: IntervalBox3,
            is_3d_closed: bool,
        }

        let mut list: Vec<CeSample> = Vec::new();
        for (face_idx, &fid) in faces.iter().enumerate() {
            let Some(face) = self.faces.get(fid).cloned() else {
                continue;
            };
            let mut loop_ids = vec![face.outer_loop];
            loop_ids.extend_from_slice(&face.inner_loops);
            for lid in loop_ids {
                let Some(lp) = self.loops.get(lid) else {
                    continue;
                };
                for &cid in &lp.coedges {
                    let Some(ce) = self.coedges.get(cid) else {
                        continue;
                    };
                    let pts: Vec<DVec3> = if let Some(edge) = self.edges.get(ce.edge)
                        && !edge.curve_3d.is_empty()
                    {
                        edge.curve_3d.clone()
                    } else {
                        ce.pcurve_uv
                            .iter()
                            .map(|uv| face.surface.eval(uv.x, uv.y).point)
                            .collect()
                    };
                    if pts.len() < 2 {
                        continue;
                    }
                    let is_3d_closed =
                        (pts[0] - *pts.last().unwrap()).length() <= tol.max(1e-6) && pts.len() >= 3;
                    let bbox = IntervalBox3::from_points(&pts).inflate(tol);
                    list.push(CeSample {
                        cid,
                        face_idx,
                        pts,
                        bbox,
                        is_3d_closed,
                    });
                }
            }
        }

        // Reset prior twin links on these co-edges before stitching
        for s in &list {
            if let Some(ce) = self.coedges.get_mut(s.cid) {
                ce.twin = None;
            }
        }

        let n = list.len();
        let mut matched = vec![false; n];
        let mut stitched = 0usize;
        let mut max_gap = 0.0_f64;

        for i in 0..n {
            if matched[i] {
                continue;
            }
            let mut best: Option<(usize, f64)> = None;
            for j in (i + 1)..n {
                if matched[j] {
                    continue;
                }
                if !list[i].bbox.overlaps(&list[j].bbox) {
                    continue;
                }
                // Check if same-face periodic seam or cross-face matching co-edge
                if list[i].face_idx == list[j].face_idx && list[i].is_3d_closed {
                    continue;
                }
                let gap = polyline_hausdorff_3d(
                    &list[i].pts,
                    list[i].is_3d_closed,
                    &list[j].pts,
                    list[j].is_3d_closed,
                );
                if gap <= tol && best.is_none_or(|(_, bg)| gap < bg) {
                    best = Some((j, gap));
                }
            }
            if let Some((j, gap)) = best {
                matched[i] = true;
                matched[j] = true;
                let ci = list[i].cid;
                let cj = list[j].cid;
                if let Some(ce) = self.coedges.get_mut(ci) {
                    ce.twin = Some(cj);
                }
                if let Some(ce) = self.coedges.get_mut(cj) {
                    ce.twin = Some(ci);
                }
                stitched += 2;
                max_gap = max_gap.max(gap);
            }
        }

        (n, stitched, max_gap)
    }

    /// Computes maximum 3D boundary gap across a collection of trimmed faces: for every sampled
    /// boundary point on face `i`, measures its distance to the closest boundary segment of any
    /// other face `j != i` (or opposite periodic seam on the same periodic face).
    pub fn max_boundary_seam_gap(&self, faces: &[TrimmedFaceId]) -> f64 {
        struct FaceBoundary {
            is_periodic: bool,
            /// Segments grouped by loop/chain: `(p0, p1)`
            segs: Vec<(DVec3, DVec3)>,
            /// Sampled test midpoints on each segment
            mids: Vec<DVec3>,
            bbox: IntervalBox3,
        }

        let mut bnds: Vec<FaceBoundary> = Vec::with_capacity(faces.len());
        for &fid in faces {
            let Some(face) = self.faces.get(fid) else {
                continue;
            };
            let is_periodic = face.surface.is_periodic_u() || face.surface.is_periodic_v();
            let mut segs = Vec::new();
            let mut mids = Vec::new();
            let mut pts_all = Vec::new();

            let mut loop_ids = vec![face.outer_loop];
            loop_ids.extend_from_slice(&face.inner_loops);
            for lid in loop_ids {
                let poly = self.loop_3d_polygon(fid, lid);
                let m = poly.len();
                if m < 2 {
                    continue;
                }
                for k in 0..m {
                    let a = poly[k];
                    let b = poly[(k + 1) % m];
                    if (b - a).length_squared() < 1e-16 {
                        continue;
                    }
                    segs.push((a, b));
                    mids.push(0.5 * (a + b));
                    pts_all.push(a);
                }
            }
            if segs.is_empty() {
                continue;
            }
            bnds.push(FaceBoundary {
                is_periodic,
                segs,
                mids,
                bbox: IntervalBox3::from_points(&pts_all),
            });
        }

        let mut worst = 0.0_f64;
        for i in 0..bnds.len() {
            for (seg_idx, &mid) in bnds[i].mids.iter().enumerate() {
                let mut best_d2 = f64::INFINITY;
                // Check against all other faces
                for (j, other) in bnds.iter().enumerate() {
                    if j == i {
                        continue;
                    }
                    // Fast AABB lower bound
                    let clamped = DVec3::new(
                        mid.x.clamp(other.bbox.min().x, other.bbox.max().x),
                        mid.y.clamp(other.bbox.min().y, other.bbox.max().y),
                        mid.z.clamp(other.bbox.min().z, other.bbox.max().z),
                    );
                    if (mid - clamped).length_squared() >= best_d2 {
                        continue;
                    }
                    for &(a, b) in &other.segs {
                        let d2 = point_to_segment_dist_sq(mid, a, b);
                        if d2 < best_d2 {
                            best_d2 = d2;
                        }
                    }
                }
                // For periodic surfaces (cylinder, sphere, cone, torus), allow matching the
                // opposite seam segment on the same face (same 3D position, distant segment index).
                if bnds[i].is_periodic && best_d2 > 1e-10 {
                    for (k, &(a, b)) in bnds[i].segs.iter().enumerate() {
                        if k == seg_idx {
                            continue;
                        }
                        let (sa, sb) = bnds[i].segs[seg_idx];
                        // Ignore immediately adjacent segments sharing an endpoint
                        if (a - sa).length_squared() < 1e-12
                            || (a - sb).length_squared() < 1e-12
                            || (b - sa).length_squared() < 1e-12
                            || (b - sb).length_squared() < 1e-12
                        {
                            continue;
                        }
                        let d2 = point_to_segment_dist_sq(mid, a, b);
                        if d2 < best_d2 {
                            best_d2 = d2;
                        }
                    }
                }
                if best_d2.is_finite() {
                    worst = worst.max(best_d2.sqrt());
                }
            }
        }
        worst
    }
}

#[inline]
fn point_to_segment_dist_sq(p: DVec3, a: DVec3, b: DVec3) -> f64 {
    let ab = b - a;
    let len2 = ab.length_squared();
    if len2 < 1e-24 {
        return (p - a).length_squared();
    }
    let t = ((p - a).dot(ab) / len2).clamp(0.0, 1.0);
    let q = a + ab * t;
    (p - q).length_squared()
}

fn polyline_hausdorff_3d(a: &[DVec3], a_closed: bool, b: &[DVec3], b_closed: bool) -> f64 {
    if a.len() < 2 || b.len() < 2 {
        return f64::INFINITY;
    }
    if !a_closed && !b_closed {
        let a0 = a[0];
        let a1 = *a.last().unwrap();
        let b0 = b[0];
        let b1 = *b.last().unwrap();
        let rev_match = (a0 - b1).length().max((a1 - b0).length());
        let fwd_match = (a0 - b0).length().max((a1 - b1).length());
        let end_gap = rev_match.min(fwd_match);
        // Quick reject on endpoints
        if end_gap > 1.0 {
            return end_gap;
        }
    }
    let one_way = |src: &[DVec3], dst: &[DVec3], dst_closed: bool| -> f64 {
        let step = (src.len() / 16).max(1);
        let mut worst = 0.0_f64;
        let dst_segs = if dst_closed { dst.len() } else { dst.len() - 1 };
        for i in (0..src.len()).step_by(step) {
            let p = src[i];
            let mut best2 = f64::INFINITY;
            for j in 0..dst_segs {
                let d2 = point_to_segment_dist_sq(p, dst[j], dst[(j + 1) % dst.len()]);
                if d2 < best2 {
                    best2 = d2;
                }
            }
            worst = worst.max(best2.sqrt());
        }
        // Always include last point
        let p = *src.last().unwrap();
        let mut best2 = f64::INFINITY;
        for j in 0..dst_segs {
            let d2 = point_to_segment_dist_sq(p, dst[j], dst[(j + 1) % dst.len()]);
            if d2 < best2 {
                best2 = d2;
            }
        }
        worst.max(best2.sqrt())
    };
    one_way(a, b, b_closed).max(one_way(b, a, a_closed))
}

/// Subdivides any segment of a closed 2D UV polygon longer than `(max_du, max_dv)` in
/// anisotropic parametric space so tall cylinders/cones in millimeters stay circular along `u`.
fn subdivide_loop_max_edge_uv(poly: &[DVec2], max_du: f64, max_dv: f64) -> Vec<DVec2> {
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
    if n < 3 || max_du <= 1e-12 || max_dv <= 1e-12 {
        return clean;
    }
    let mut out = Vec::with_capacity(n * 2);
    for i in 0..n {
        let a = clean[i];
        let b = clean[(i + 1) % n];
        let d = b - a;
        let metric = (d.x / max_du).hypot(d.y / max_dv);
        let steps = (metric.ceil() as usize).clamp(1, 256);
        for s in 0..steps {
            let t = (s as f64) / (steps as f64);
            out.push(a + t * d);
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
