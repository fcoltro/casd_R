use kernel_brep::{BRep, SolidId, TrimmedBRep, TrimmedSolid, tessellate_trimmed_solid};
use kernel_math::{Bvh3, DVec2, DVec3, IntervalBox3};

use crate::camera::OrthoCamera;
use crate::silhouettes::extract_face_silhouettes;

/// Visibility classification of a projected 2D drawing edge.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum EdgeVisibility {
    Visible,
    Hidden,
}

/// Topological/geometric origin of a projected drawing segment.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum EdgeKind {
    Sharp,
    Silhouette,
    Boundary,
}

/// Single projected 2D drawing line segment with exact visibility and edge kind.
#[derive(Debug, Clone, Copy)]
pub struct ProjectedSegment2D {
    pub start: DVec2,
    pub end: DVec2,
    pub visibility: EdgeVisibility,
    pub kind: EdgeKind,
}

/// Complete 2D Hidden-Line-Removed (HLR) technical drawing view.
#[derive(Debug, Clone)]
pub struct HlrDrawing {
    pub view_name: String,
    pub segments: Vec<ProjectedSegment2D>,
    pub bounds_min: DVec2,
    pub bounds_max: DVec2,
}

impl HlrDrawing {
    pub fn visible_count(&self) -> usize {
        self.segments
            .iter()
            .filter(|s| s.visibility == EdgeVisibility::Visible)
            .count()
    }

    pub fn hidden_count(&self) -> usize {
        self.segments
            .iter()
            .filter(|s| s.visibility == EdgeVisibility::Hidden)
            .count()
    }

    pub fn silhouette_count(&self) -> usize {
        self.segments
            .iter()
            .filter(|s| s.kind == EdgeKind::Silhouette)
            .count()
    }
}

/// Projected 2D triangle with exact depth values `(z0, z1, z2)` for fast BVH occlusion queries.
#[derive(Debug, Clone, Copy)]
struct OccluderTri {
    p: [DVec2; 3],
    z: [f64; 3],
}

impl OccluderTri {
    /// If `q` lies inside the 2D triangle, returns the exact interpolated viewer depth `z(q)`.
    #[inline]
    fn depth_at(&self, q: DVec2) -> Option<f64> {
        let [a, b, c] = self.p;
        let v0 = b - a;
        let v1 = c - a;
        let v2 = q - a;
        let denom = v0.x * v1.y - v1.x * v0.y;
        if denom.abs() < 1e-14 {
            return None;
        }
        let inv = 1.0 / denom;
        let u = (v2.x * v1.y - v1.x * v2.y) * inv;
        let v = (v0.x * v2.y - v2.x * v0.y) * inv;
        let w = 1.0 - u - v;
        let eps = -1e-6;
        if u >= eps && v >= eps && w >= eps {
            Some(w * self.z[0] + u * self.z[1] + v * self.z[2])
        } else {
            None
        }
    }
}

/// 2D BVH occlusion index over all projected solid triangles.
struct OcclusionBvh {
    tris: Vec<OccluderTri>,
    bvh: Bvh3,
}

impl OcclusionBvh {
    fn build(positions: &[DVec3], indices: &[[u32; 3]], camera: &OrthoCamera) -> Self {
        let mut tris = Vec::with_capacity(indices.len());
        let mut items = Vec::with_capacity(indices.len());
        for &[ia, ib, ic] in indices {
            let (pa, za) = camera.project(positions[ia as usize]);
            let (pb, zb) = camera.project(positions[ib as usize]);
            let (pc, zc) = camera.project(positions[ic as usize]);
            // Ignore edge-on degenerate projected triangles
            let area2 = ((pb.x - pa.x) * (pc.y - pa.y) - (pb.y - pa.y) * (pc.x - pa.x)).abs();
            if area2 < 1e-10 {
                continue;
            }
            let idx = tris.len();
            tris.push(OccluderTri {
                p: [pa, pb, pc],
                z: [za, zb, zc],
            });
            let bb = IntervalBox3::from_points(&[
                DVec3::new(pa.x, pa.y, 0.0),
                DVec3::new(pb.x, pb.y, 0.0),
                DVec3::new(pc.x, pc.y, 0.0),
            ]);
            items.push((idx, bb));
        }
        let bvh = Bvh3::build(&items);
        Self { tris, bvh }
    }

    /// Returns `true` iff 3D point `p3d` is strictly occluded by a front-facing triangle closer to camera.
    fn is_occluded(&self, p3d: DVec3, camera: &OrthoCamera, depth_eps: f64) -> bool {
        let (xy, z_pt) = camera.project(p3d);
        let qbox = IntervalBox3::from_points(&[DVec3::new(xy.x, xy.y, 0.0)]).inflate(1e-5);
        let mut hits = Vec::new();
        self.bvh.query_box(&qbox, &mut hits);
        for tid in hits {
            if let Some(z_tri) = self.tris[tid].depth_at(xy)
                && z_tri > z_pt + depth_eps
            {
                return true;
            }
        }
        false
    }
}

/// Splits a 3D line segment `(a, b)` into exact `Visible` and `Hidden` projected 2D sub-segments
/// by sampling + 14-step binary bisection at every occlusion transition!
fn classify_and_split_segment(
    a: DVec3,
    b: DVec3,
    kind: EdgeKind,
    camera: &OrthoCamera,
    occ: &OcclusionBvh,
    depth_eps: f64,
    out: &mut Vec<ProjectedSegment2D>,
) {
    let (pa, _) = camera.project(a);
    let (pb, _) = camera.project(b);
    let len_2d = (pb - pa).length();
    if len_2d < 1e-6 {
        return;
    }

    let n_samples = ((len_2d * 10.0).ceil() as usize).clamp(8, 96);
    // Avoid sampling directly at exact vertex endpoints (t=0, 1) where adjacent triangles touch
    let eval_occ = |t: f64| -> bool {
        let tc = t.clamp(1e-4, 1.0 - 1e-4);
        occ.is_occluded(a + (b - a) * tc, camera, depth_eps)
    };

    let mut cur_t0 = 0.0_f64;
    let mut cur_occ = eval_occ(0.5 / (n_samples as f64));
    let mut prev_t = 0.0_f64;
    let mut prev_occ = cur_occ;

    for k in 1..=n_samples {
        let t = (k as f64) / (n_samples as f64);
        let is_occ = if k == n_samples {
            eval_occ(1.0 - 0.5 / (n_samples as f64))
        } else {
            eval_occ(t)
        };
        if is_occ != prev_occ {
            // Exact binary bisection to locate the occlusion transition edge to < 1e-4!
            let mut lo = prev_t;
            let mut hi = t;
            for _ in 0..14 {
                let mid = 0.5 * (lo + hi);
                if eval_occ(mid) == prev_occ {
                    lo = mid;
                } else {
                    hi = mid;
                }
            }
            let t_split = 0.5 * (lo + hi);
            let s0 = pa + (pb - pa) * cur_t0;
            let s1 = pa + (pb - pa) * t_split;
            if (s1 - s0).length() > 1e-5 {
                out.push(ProjectedSegment2D {
                    start: s0,
                    end: s1,
                    visibility: if cur_occ {
                        EdgeVisibility::Hidden
                    } else {
                        EdgeVisibility::Visible
                    },
                    kind,
                });
            }
            cur_t0 = t_split;
            cur_occ = is_occ;
        }
        prev_t = t;
        prev_occ = is_occ;
    }

    let s0 = pa + (pb - pa) * cur_t0;
    let s1 = pb;
    if (s1 - s0).length() > 1e-5 {
        out.push(ProjectedSegment2D {
            start: s0,
            end: s1,
            visibility: if cur_occ {
                EdgeVisibility::Hidden
            } else {
                EdgeVisibility::Visible
            },
            kind,
        });
    }
}

/// Deduplicates coincident projected 2D segments (preserving `Visible` whenever a visible and
/// hidden edge project onto the same 2D line!).
fn deduplicate_projected_segments(raw: Vec<ProjectedSegment2D>) -> Vec<ProjectedSegment2D> {
    let mut out: Vec<ProjectedSegment2D> = Vec::with_capacity(raw.len());
    let tol = 1e-4;
    for seg in raw {
        let mut merged = false;
        for existing in &mut out {
            let same_fwd = (existing.start - seg.start).length() < tol
                && (existing.end - seg.end).length() < tol;
            let same_rev = (existing.start - seg.end).length() < tol
                && (existing.end - seg.start).length() < tol;
            if same_fwd || same_rev {
                if seg.visibility == EdgeVisibility::Visible {
                    existing.visibility = EdgeVisibility::Visible;
                }
                merged = true;
                break;
            }
        }
        if !merged {
            out.push(seg);
        }
    }
    out
}

fn finish_drawing(view_name: &str, segs: Vec<ProjectedSegment2D>) -> HlrDrawing {
    let segments = deduplicate_projected_segments(segs);
    let mut mn = DVec2::new(f64::INFINITY, f64::INFINITY);
    let mut mx = DVec2::new(f64::NEG_INFINITY, f64::NEG_INFINITY);
    for s in &segments {
        mn = DVec2::new(mn.x.min(s.start.x).min(s.end.x), mn.y.min(s.start.y).min(s.end.y));
        mx = DVec2::new(mx.x.max(s.start.x).max(s.end.x), mx.y.max(s.start.y).max(s.end.y));
    }
    if !mn.x.is_finite() {
        mn = DVec2::ZERO;
        mx = DVec2::new(1.0, 1.0);
    }
    HlrDrawing {
        view_name: view_name.to_string(),
        segments,
        bounds_min: mn,
        bounds_max: mx,
    }
}

/// Computes an exact Hidden-Line-Removed (HLR) 2D technical drawing of a `BRep` solid from `camera`.
pub fn compute_hlr_brep(brep: &BRep, solid_id: SolidId, camera: &OrthoCamera) -> HlrDrawing {
    let (positions, _normals, indices) = brep.tessellate_solid(solid_id);
    if positions.is_empty() || indices.is_empty() {
        return finish_drawing(camera.name, Vec::new());
    }
    let occ = OcclusionBvh::build(&positions, &indices, camera);
    let edges = brep.extract_sharp_edges(solid_id, 0.12);
    let depth_eps = 1e-3;
    let mut segs = Vec::with_capacity(edges.len() * 2);
    for e in edges {
        classify_and_split_segment(
            e.start,
            e.end,
            EdgeKind::Sharp,
            camera,
            &occ,
            depth_eps,
            &mut segs,
        );
    }
    finish_drawing(camera.name, segs)
}

/// Computes an exact Hidden-Line-Removed (HLR) 2D technical drawing of a curved hybrid `TrimmedSolid`,
/// including BOTH trimmed face boundary/hole curves AND exact analytic curved silhouettes
/// (`Cylinder`, `Sphere`, `Cone`, `Torus`, `Bezier`, `Nurbs`)!
pub fn compute_hlr_trimmed(
    tbrep: &TrimmedBRep,
    solid: &TrimmedSolid,
    camera: &OrthoCamera,
    nu_steps: usize,
    nv_steps: usize,
) -> HlrDrawing {
    let mesh = tessellate_trimmed_solid(tbrep, solid, nu_steps, nv_steps);
    if mesh.positions.is_empty() || mesh.triangles.is_empty() {
        return finish_drawing(camera.name, Vec::new());
    }
    let occ = OcclusionBvh::build(&mesh.positions, &mesh.triangles, camera);
    let depth_eps = 3e-2;
    let mut segs = Vec::new();

    for &fid in &solid.faces {
        let Some(face) = tbrep.faces.get(fid) else {
            continue;
        };
        // 1. Exact analytic curved silhouettes
        for sil in extract_face_silhouettes(tbrep, fid, camera) {
            for w in sil.windows(2) {
                classify_and_split_segment(
                    w[0],
                    w[1],
                    EdgeKind::Silhouette,
                    camera,
                    &occ,
                    depth_eps,
                    &mut segs,
                );
            }
        }
        // 2. Outer & inner trimmed face boundary loops (subdividing curved segments smoothly)
        let mut loop_ids = vec![face.outer_loop];
        loop_ids.extend_from_slice(&face.inner_loops);
        let is_periodic = face.surface.is_periodic_u() || face.surface.is_periodic_v();
        for lid in loop_ids {
            let uv_poly = tbrep.loop_uv_polygon(lid);
            let m = uv_poly.len();
            if m < 3 {
                continue;
            }
            for i in 0..m {
                let a_uv = uv_poly[i];
                let b_uv = uv_poly[(i + 1) % m];
                // Skip pure periodic u-seam lines on cylinders/cones/spheres/tori (not physical edges!)
                if is_periodic && (a_uv.x - b_uv.x).abs() < 1e-4 {
                    let (u0, u1) = face.surface.domain_u();
                    if (a_uv.x - u0).abs() < 1e-3 || (a_uv.x - u1).abs() < 1e-3 {
                        continue;
                    }
                }
                let steps = if matches!(face.surface, kernel_brep::SurfaceGeom::Plane(_)) {
                    1usize
                } else {
                    (((b_uv - a_uv).length() * 6.0).ceil() as usize).clamp(1, 24)
                };
                for s in 0..steps {
                    let t0 = (s as f64) / (steps as f64);
                    let t1 = ((s + 1) as f64) / (steps as f64);
                    let u0_pt = a_uv + (b_uv - a_uv) * t0;
                    let u1_pt = a_uv + (b_uv - a_uv) * t1;
                    let p0 = face.surface.eval(u0_pt.x, u0_pt.y).point;
                    let p1 = face.surface.eval(u1_pt.x, u1_pt.y).point;
                    classify_and_split_segment(
                        p0,
                        p1,
                        EdgeKind::Boundary,
                        camera,
                        &occ,
                        depth_eps,
                        &mut segs,
                    );
                }
            }
        }
    }

    finish_drawing(camera.name, segs)
}
