//! The document into files.

use std::fmt::Write as _;

use kernel_geom::{NurbsCurve, NurbsSurface, TrimmedNurbsSurface};
use kernel_io::{
    NurbsModelRef, export_mesh_3mf_zip, export_mesh_glb, export_mesh_obj, export_mesh_ply_ascii,
    export_mesh_ply_binary, export_mesh_stl_binary, export_nurbs_model_iges,
    export_nurbs_model_step,
};
use kernel_math::DVec3;

use crate::document::state::{SceneBody, StudioDoc, ray_tri_intersect};
use crate::objects::display::IndexedMeshData;
use crate::objects::kind::BodyKind;

impl StudioDoc {
    /// The curves and surfaces of an object, or of all visible ones, as a STEP file.
    pub fn export_step(&self, id: Option<u64>) -> Result<(String, String), String> {
        self.export_nurbs(id, export_nurbs_model_step)
    }

    /// The curves and surfaces of an object, or of all visible ones, as an IGES file.
    pub fn export_iges(&self, id: Option<u64>) -> Result<(String, String), String> {
        self.export_nurbs(id, export_nurbs_model_iges)
    }

    fn export_nurbs(
        &self,
        id: Option<u64>,
        write: impl Fn(&str, &NurbsModelRef) -> String,
    ) -> Result<(String, String), String> {
        let (stem, list) = self.exported(id)?;
        let faces: Vec<TrimmedNurbsSurface> = list.iter().flat_map(|b| b.kind.faces()).collect();
        let curves: Vec<&NurbsCurve> = list
            .iter()
            .filter_map(|b| match &b.kind {
                BodyKind::Curve3D { curve, .. } => Some(curve),
                _ => None,
            })
            .collect();
        if faces.is_empty() && curves.is_empty() {
            return Err("There is no NURBS surface or curve. Meshes can be saved as STL, OBJ, PLY, 3MF or GLB".into());
        }
        let (whole, trimmed): (Vec<_>, Vec<_>) = faces.iter().partition(|f| f.is_whole());
        let surfaces: Vec<&NurbsSurface> = whole.iter().map(|f| &f.surface).collect();
        let text = write(
            &stem,
            &NurbsModelRef {
                surfaces: &surfaces,
                trimmed: &trimmed,
                curves: &curves,
            },
        );
        Ok((stem, text))
    }

    /// An object, or all visible ones, and a name for the file.
    fn exported(&self, id: Option<u64>) -> Result<(String, Vec<&SceneBody>), String> {
        let list: Vec<&SceneBody> = self
            .bodies
            .iter()
            .filter(|b| id.map_or_else(|| b.in_scene(), |id| b.id == id))
            .collect();
        match list.as_slice() {
            [] => Err("There is nothing visible to export".into()),
            [one] => Ok((sanitize_stem(&one.name), list)),
            _ => Ok(("aether_studio_scene".into(), list)),
        }
    }

    /// Exports a hidden-line technical 2D vector drawing (`.svg`) projected from the camera `(yaw, pitch)`.
    /// Performs ray-triangle occlusion tests to separate crisp solid visible edges from dashed hidden lines!
    pub fn export_svg(
        &self,
        id: Option<u64>,
        yaw: f64,
        pitch: f64,
        include_hidden: bool,
    ) -> Result<(String, String), String> {
        let (stem, list) = self.exported(id)?;

        // Match the WebGL2 camera basis: eye dir from target = (cos(pitch)*sin(yaw), -cos(pitch)*cos(yaw), sin(pitch))
        let view_dir = DVec3::new(
            pitch.cos() * yaw.sin(),
            -pitch.cos() * yaw.cos(),
            pitch.sin(),
        )
        .normalize();
        let up_hint = if view_dir.z.abs() > 0.98 {
            DVec3::Y
        } else {
            DVec3::Z
        };
        let right = up_hint.cross(view_dir).normalize();
        let cam_up = view_dir.cross(right).normalize();

        // Collect all scene triangles for occlusion testing & all edge segments to draw
        let mut occ_tris: Vec<[DVec3; 3]> = Vec::new();
        let mut segs: Vec<([DVec3; 2], bool)> = Vec::new();
        let mut all_pts: Vec<DVec3> = Vec::new();
        for b in &list {
            for &[ia, ib, ic] in &b.cache.triangles {
                if let (Some(&a), Some(&bb), Some(&c)) = (
                    b.cache.positions.get(ia as usize),
                    b.cache.positions.get(ib as usize),
                    b.cache.positions.get(ic as usize),
                ) {
                    occ_tris.push([a, bb, c]);
                }
            }
            if !b.cache.edge_lines.is_empty() {
                for &[a, bb] in &b.cache.edge_lines {
                    segs.push(([a, bb], false));
                    all_pts.push(a);
                    all_pts.push(bb);
                }
                for &[a, bb] in &b.cache.seam_lines {
                    segs.push(([a, bb], true));
                    all_pts.push(a);
                    all_pts.push(bb);
                }
            } else {
                for &p in &b.cache.positions {
                    all_pts.push(p);
                }
            }
        }
        if segs.is_empty() {
            return Err("No sharp edges or curves visible for 2D SVG technical projection".into());
        }

        // Compute 2D projected bounding box
        let proj = |p: DVec3| -> (f64, f64, f64) { (p.dot(right), p.dot(cam_up), p.dot(view_dir)) };
        let mut min_x = f64::INFINITY;
        let mut max_x = f64::NEG_INFINITY;
        let mut min_y = f64::INFINITY;
        let mut max_y = f64::NEG_INFINITY;
        let mut max_depth = f64::NEG_INFINITY;
        for &p in &all_pts {
            let (px, py, pz) = proj(p);
            min_x = min_x.min(px);
            max_x = max_x.max(px);
            min_y = min_y.min(py);
            max_y = max_y.max(py);
            max_depth = max_depth.max(pz);
        }
        let span_x = (max_x - min_x).max(1e-3);
        let span_y = (max_y - min_y).max(1e-3);
        let width = 1000.0;
        let height = 700.0;
        let pad = 64.0;
        let scale = ((width - 2.0 * pad) / span_x).min((height - 2.0 * pad) / span_y);
        let cx = 0.5 * (min_x + max_x);
        let cy = 0.5 * (min_y + max_y);
        let to_svg = |p: DVec3| -> (f64, f64) {
            let (px, py, _) = proj(p);
            (
                width * 0.5 + (px - cx) * scale,
                height * 0.5 - (py - cy) * scale,
            )
        };

        // Precompute triangle 2D AABBs in camera (right, cam_up) space for fast ray pruning
        let tri_boxes: Vec<(f64, f64, f64, f64)> = occ_tris
            .iter()
            .map(|t| {
                let (ax, ay, _) = proj(t[0]);
                let (bx, by, _) = proj(t[1]);
                let (cx2, cy2, _) = proj(t[2]);
                (
                    ax.min(bx).min(cx2),
                    ax.max(bx).max(cx2),
                    ay.min(by).min(cy2),
                    ay.max(by).max(cy2),
                )
            })
            .collect();

        let is_occluded = |pt: DVec3| -> bool {
            let (px, py, pz) = proj(pt);
            // Cast orthographic ray from pt toward +view_dir (towards viewer)
            let ray_orig = pt + view_dir * 1e-3;
            for (ti, t) in occ_tris.iter().enumerate() {
                let (mnx, mxx, mny, mxy) = tri_boxes[ti];
                if px < mnx - 1e-4 || px > mxx + 1e-4 || py < mny - 1e-4 || py > mxy + 1e-4 {
                    continue;
                }
                if let Some(hit_t) = ray_tri_intersect(ray_orig, view_dir, t[0], t[1], t[2])
                    && hit_t > 2e-3
                    && pz + hit_t <= max_depth + 1.0
                {
                    return true;
                }
            }
            false
        };

        let mut visible_lines = Vec::new();
        let mut tangent_lines = Vec::new();
        let mut hidden_lines = Vec::new();
        for ([a, b], is_tangent) in segs {
            let len = (b - a).length();
            let subs = ((len * 2.5).ceil() as usize).clamp(1, 6);
            for k in 0..subs {
                let t0 = k as f64 / subs as f64;
                let t1 = (k + 1) as f64 / subs as f64;
                let p0 = a + (b - a) * t0;
                let p1 = a + (b - a) * t1;
                let mid = (p0 + p1) * 0.5;
                let (x0, y0) = to_svg(p0);
                let (x1, y1) = to_svg(p1);
                if (x1 - x0).hypot(y1 - y0) < 0.2 {
                    continue;
                }
                if is_occluded(mid) {
                    if include_hidden && !is_tangent {
                        hidden_lines.push((x0, y0, x1, y1));
                    }
                } else if is_tangent {
                    tangent_lines.push((x0, y0, x1, y1));
                } else {
                    visible_lines.push((x0, y0, x1, y1));
                }
            }
        }

        let mut svg = String::with_capacity((visible_lines.len() + hidden_lines.len()) * 64 + 1024);
        let _ = writeln!(svg, r#"<?xml version="1.0" encoding="UTF-8"?>"#);
        let _ = writeln!(
            svg,
            r#"<svg xmlns="http://www.w3.org/2000/svg" viewBox="0 0 {width:.0} {height:.0}" width="{width:.0}" height="{height:.0}">"#
        );
        let _ = writeln!(
            svg,
            r##"  <rect width="100%" height="100%" fill="#ffffff"/>"##
        );
        let _ = writeln!(
            svg,
            r##"  <rect x="16" y="16" width="968" height="668" fill="none" stroke="#cbd5e1" stroke-width="1"/>"##
        );
        if include_hidden && !hidden_lines.is_empty() {
            let _ = writeln!(
                svg,
                r##"  <g id="hidden-lines" fill="none" stroke="#94a3b8" stroke-width="0.9" stroke-dasharray="5,4" stroke-linecap="round">"##
            );
            for (x0, y0, x1, y1) in &hidden_lines {
                let _ = writeln!(
                    svg,
                    r#"    <line x1="{x0:.2}" y1="{y0:.2}" x2="{x1:.2}" y2="{y1:.2}"/>"#
                );
            }
            let _ = writeln!(svg, "  </g>");
        }
        if !tangent_lines.is_empty() {
            let _ = writeln!(
                svg,
                r##"  <g id="tangent-lines" fill="none" stroke="#64748b" stroke-width="0.65" stroke-linecap="round">"##
            );
            for (x0, y0, x1, y1) in &tangent_lines {
                let _ = writeln!(
                    svg,
                    r#"    <line x1="{x0:.2}" y1="{y0:.2}" x2="{x1:.2}" y2="{y1:.2}"/>"#
                );
            }
            let _ = writeln!(svg, "  </g>");
        }
        let _ = writeln!(
            svg,
            r##"  <g id="visible-lines" fill="none" stroke="#0f172a" stroke-width="1.5" stroke-linecap="round" stroke-linejoin="round">"##
        );
        for (x0, y0, x1, y1) in &visible_lines {
            let _ = writeln!(
                svg,
                r#"    <line x1="{x0:.2}" y1="{y0:.2}" x2="{x1:.2}" y2="{y1:.2}"/>"#
            );
        }
        let _ = writeln!(svg, "  </g>");
        let _ = writeln!(
            svg,
            r##"  <text x="28" y="672" font-family="ui-monospace,Consolas,monospace" font-size="11" fill="#475569">Aether Studio 2D Hidden-Line Export · {} · visible={} hidden={}</text>"##,
            stem,
            visible_lines.len(),
            hidden_lines.len()
        );
        let _ = writeln!(svg, "</svg>");
        Ok((stem, svg))
    }

    /// Exports a specific body (or all visible bodies merged) to binary glTF 2.0 (`.glb`).
    pub fn export_glb(&self, id: Option<u64>) -> Result<(String, Vec<u8>), String> {
        let (stem, (pos, nrm, tris)) = self.collect_mesh_for_export(id)?;
        let glb = export_mesh_glb(&stem, &pos, &nrm, None, &tris);
        Ok((stem, glb))
    }

    /// Exports a specific body (or all visible bodies merged) to binary `.stl`.
    pub fn export_stl(&self, id: Option<u64>) -> Result<(String, Vec<u8>), String> {
        let (stem, (pos, _nrm, tris)) = self.collect_mesh_for_export(id)?;
        let stl = export_mesh_stl_binary(&stem, &pos, &tris);
        Ok((stem, stl))
    }

    /// Exports a specific body (or all visible bodies merged) to Wavefront `.obj`.
    pub fn export_obj(&self, id: Option<u64>) -> Result<(String, String), String> {
        let (stem, (pos, nrm, tris)) = self.collect_mesh_for_export(id)?;
        let nrm_opt = if nrm.len() == pos.len() {
            Some(nrm.as_slice())
        } else {
            None
        };
        let out = export_mesh_obj(&stem, &pos, nrm_opt, &tris);
        Ok((stem, out))
    }

    /// Exports a specific body (or all visible bodies merged) to a PKZIP `.3mf` OPC package.
    pub fn export_3mf(&self, id: Option<u64>) -> Result<(String, Vec<u8>), String> {
        let (stem, (pos, _nrm, tris)) = self.collect_mesh_for_export(id)?;
        Ok((stem.clone(), export_mesh_3mf_zip(&stem, &pos, &tris)))
    }

    /// Exports a specific body (or all visible bodies merged) to Stanford `.ply` (binary or ASCII).
    pub fn export_ply(&self, id: Option<u64>, binary: bool) -> Result<(String, Vec<u8>), String> {
        let (stem, (pos, _nrm, tris)) = self.collect_mesh_for_export(id)?;
        let bytes = if binary {
            export_mesh_ply_binary(&pos, None, &tris)
        } else {
            export_mesh_ply_ascii(&pos, None, &tris).into_bytes()
        };
        Ok((stem, bytes))
    }

    fn collect_mesh_for_export(
        &self,
        id: Option<u64>,
    ) -> Result<(String, IndexedMeshData), String> {
        let (stem, list) = self.exported(id)?;
        let mut pos = Vec::new();
        let mut nrm = Vec::new();
        let mut tris = Vec::new();
        for b in list {
            let off = pos.len() as u32;
            pos.extend_from_slice(&b.cache.positions);
            nrm.extend_from_slice(&b.cache.normals);
            for &[a, bb, c] in &b.cache.triangles {
                tris.push([a + off, bb + off, c + off]);
            }
        }
        Ok((stem, (pos, nrm, tris)))
    }
}

pub(crate) fn sanitize_stem(name: &str) -> String {
    let mut out = String::new();
    for c in name.chars() {
        if c.is_ascii_alphanumeric() || c == '_' || c == '-' {
            out.push(c.to_ascii_lowercase());
        } else if c == ' ' || c == '.' {
            out.push('_');
        }
    }
    if out.is_empty() {
        "aether_body".into()
    } else {
        out
    }
}
