//! What is drawn in one frame, as the renderer takes it.

use std::sync::Arc;

use kernel_math::DVec3;

use crate::document::state::{SceneBody, StudioDoc};
use crate::objects::display::DisplayCache;
use crate::render::exact::ExactSurfaces;
use crate::render::pack::{pack_points, pack_segments, push_f32, push_seg};
use crate::view::matrix::Mat4;

/// Snapshot of a single body's mesh/edge/cage/comb/CV buffers queued for GPU upload when `doc_rev` changes.
#[derive(Debug, Clone)]
pub struct BodyUpload {
    pub id: u64,
    pub surface_verts: Vec<u8>,
    pub surface_indices: Vec<u8>,
    pub tri_count: u32,
    pub edge_segs: Vec<u8>,
    pub edge_count: u32,
    pub tan_edge_segs: Vec<u8>,
    pub tan_edge_count: u32,
    pub wire_segs: Vec<u8>,
    pub cage_segs: Vec<u8>,
    pub cage_count: u32,
    pub comb_segs: Vec<u8>,
    pub comb_count: u32,
    pub cv_pts: Vec<u8>,
    pub cv_count: u32,
    /// The surfaces themselves, for graphics cards that can draw them without the triangles.
    pub exact: Option<Arc<ExactSurfaces>>,
}

impl BodyUpload {
    /// `before` is what was made for the bodies the last time. What is still right is used again.
    pub fn of(body: &SceneBody, before: &[Self]) -> Self {
        let mut out = Self::from_cache(body.id, &body.cache);
        let same = before.iter().find(|b| {
            b.id == out.id
                && b.surface_verts == out.surface_verts
                && b.edge_segs == out.edge_segs
                && b.cv_pts == out.cv_pts
        });
        out.exact = match same {
            Some(same) => same.exact.clone(),
            None => ExactSurfaces::of(&body.kind, &body.cache).map(Arc::new),
        };
        out
    }

    pub fn from_cache(id: u64, c: &DisplayCache) -> Self {
        let mut sv = Vec::with_capacity(c.positions.len() * 32);
        for (i, &p) in c.positions.iter().enumerate() {
            let n = c.normals.get(i).copied().unwrap_or(DVec3::Z);
            let (k, h) = c.curvatures_kh.get(i).copied().unwrap_or((0.0, 0.0));
            push_f32(&mut sv, p.x as f32);
            push_f32(&mut sv, p.y as f32);
            push_f32(&mut sv, p.z as f32);
            push_f32(&mut sv, n.x as f32);
            push_f32(&mut sv, n.y as f32);
            push_f32(&mut sv, n.z as f32);
            push_f32(&mut sv, k);
            push_f32(&mut sv, h);
        }
        let mut si = Vec::with_capacity(c.triangles.len() * 12);
        let mut wire = Vec::with_capacity(c.triangles.len() * 72);
        for &[a, b, cc] in &c.triangles {
            si.extend_from_slice(&a.to_le_bytes());
            si.extend_from_slice(&b.to_le_bytes());
            si.extend_from_slice(&cc.to_le_bytes());
            if let (Some(&pa), Some(&pb), Some(&pc)) = (
                c.positions.get(a as usize),
                c.positions.get(b as usize),
                c.positions.get(cc as usize),
            ) {
                push_seg(&mut wire, pa, pb);
                push_seg(&mut wire, pb, pc);
                push_seg(&mut wire, pc, pa);
            }
        }
        let edge_segs = pack_segments(&c.edge_lines);
        let tan_edge_segs = pack_segments(&c.seam_lines);
        let cage_segs = pack_segments(&c.cage_lines);
        let comb_segs = pack_segments(&c.comb_lines);
        let cv_pts = pack_points(&c.cv_points);
        Self {
            id,
            surface_verts: sv,
            surface_indices: si,
            tri_count: (c.triangles.len() * 3) as u32,
            edge_count: c.edge_lines.len() as u32,
            edge_segs,
            tan_edge_count: c.seam_lines.len() as u32,
            tan_edge_segs,
            wire_segs: wire,
            cage_count: c.cage_lines.len() as u32,
            cage_segs,
            comb_count: c.comb_lines.len() as u32,
            comb_segs,
            cv_count: c.cv_points.len() as u32,
            cv_pts,
            exact: None,
        }
    }
}

/// Per-body draw parameters for the current frame.
#[derive(Debug, Clone)]
pub struct BodyDrawCmd {
    pub id: u64,
    pub model: Mat4,
    pub color: [f32; 3],
    pub alpha: f32,
    /// Physically-based Cook-Torrance GGX shading parameters `[metallic, roughness, clearcoat, env_strength]`.
    pub pbr_params: [f32; 4],
    pub sel_state: i32,
    pub is_curve: bool,
    pub is_polygon: bool,
    pub edge_color: [f32; 4],
    pub edge_width: f32,
    pub draw_edges: bool,
    pub tan_edge_color: [f32; 4],
    pub tan_edge_width: f32,
    pub draw_tangent_edges: bool,
    pub draw_wire: bool,
    pub draw_cage: bool,
    pub draw_combs: bool,
    pub draw_cvs: bool,
    pub cv_size: f32,
}

/// Dynamic line batch rendered either depth-tested or as a crisp foreground overlay.
#[derive(Debug, Clone)]
pub struct DynamicLineBatch {
    pub segments: Vec<[DVec3; 2]>,
    pub model: Mat4,
    pub color: [f32; 4],
    pub width_px: f32,
    pub depth_test: bool,
}

/// Dynamic point batch rendered as anti-aliased screen-space circular handles.
#[derive(Debug, Clone)]
pub struct DynamicPointBatch {
    pub points: Vec<DVec3>,
    pub color: [f32; 4],
    pub size_px: f32,
}

/// A triangle with its own colors, for the cut faces of a section.
#[derive(Debug, Clone, Copy)]
pub struct DynamicColorTri {
    pub positions: [DVec3; 3],
    pub normal: DVec3,
    pub colors: [[f32; 4]; 3],
}

/// Marks the id of a body of the live preview.
pub const PREVIEW_ID: u64 = 1 << 63;

/// Complete immutable per-frame render description passed to `egui_wgpu::Callback`.
#[derive(Debug, Clone)]
pub struct ViewportFrame {
    pub doc_rev: u64,
    pub uploads: Option<Arc<Vec<BodyUpload>>>,
    /// Bodies of the live preview with their number. They are drawn by commands whose id has
    /// [`PREVIEW_ID`] set.
    pub preview: Option<(u64, Arc<Vec<BodyUpload>>)>,
    pub vp: Mat4,
    pub eye: [f32; 3],
    pub shader_mode: i32,
    pub rep_mode: bool,
    pub xray: bool,
    pub mat_tint: [f32; 3],
    pub clip_axis: i32,
    pub clip_pos: f32,
    pub clip_sign: f32,
    pub draft_min_deg: f32,
    pub zebra_freq: f32,
    pub zebra_angle_deg: f32,
    pub curv_gain: f32,
    pub isophote_freq: f32,
    pub backdrop_center: [f32; 3],
    pub backdrop_edge: [f32; 3],
    pub grid_color: [f32; 4],
    pub shadow_disk: [f32; 4],
    pub bodies: Vec<BodyDrawCmd>,
    pub dyn_color_tris: Vec<DynamicColorTri>,
    pub dyn_lines: Vec<DynamicLineBatch>,
    pub dyn_points: Vec<DynamicPointBatch>,
}

/// Builds GPU upload snapshots for every body in `doc`.
pub fn build_doc_uploads(doc: &StudioDoc, before: &[BodyUpload]) -> Arc<Vec<BodyUpload>> {
    Arc::new(
        doc.bodies
            .iter()
            .map(|b| BodyUpload::of(b, before))
            .collect(),
    )
}
