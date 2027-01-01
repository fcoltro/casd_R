//! What is drawn in the view.

use std::time::Instant;

use eframe::egui::Rect;
use kernel_geom::ParametricCurve;
use kernel_math::DVec3;

use crate::app::options::CreateTool;
use crate::app::state::StudioApp;
use crate::objects::kind::BodyKind;
use crate::render::uploads::{
    BodyDrawCmd, DynamicLineBatch, DynamicPointBatch, PREVIEW_ID, ViewportFrame,
};
use crate::selection::gizmo_pick::GizmoKind;
use crate::selection::modal::{ModalAxis, ModalKind};
use crate::selection::state::SelectMode;
use crate::ui::theme::ThemeMode;
use crate::view::matrix::{
    MAT4_IDENTITY, Mat4, mat4_rotate_pivot, mat4_scale_pivot, mat4_translate,
};

impl StudioApp {
    fn body_model_matrix(&self, id: u64) -> Mat4 {
        if let Some(gd) = &self.gizmo_drag
            && gd.handle.body_id == id
        {
            match &gd.handle.kind {
                GizmoKind::TranslateAxis | GizmoKind::TranslatePlane { .. } => {
                    return mat4_translate(gd.delta_vec);
                }
                GizmoKind::RotateRing { .. } => {
                    return mat4_rotate_pivot(
                        gd.handle.origin,
                        gd.handle.axis,
                        gd.value.to_radians(),
                    );
                }
                GizmoKind::ScaleAxis => {
                    let s = gd.value.clamp(0.1, 10.0);
                    let f = DVec3::new(
                        if gd.handle.axis.x.abs() > 0.5 { s } else { 1.0 },
                        if gd.handle.axis.y.abs() > 0.5 { s } else { 1.0 },
                        if gd.handle.axis.z.abs() > 0.5 { s } else { 1.0 },
                    );
                    return mat4_scale_pivot(gd.handle.origin, f);
                }
                GizmoKind::ScaleUniform { .. } => {
                    let s = gd.value.clamp(0.1, 10.0);
                    return mat4_scale_pivot(gd.handle.origin, DVec3::splat(s));
                }
                GizmoKind::ExtrudeCurve | GizmoKind::SectionPlane { .. } => {}
            }
        }
        if let Some(m) = &self.modal {
            match &m.kind {
                ModalKind::Move { ids, vec, .. } if ids.contains(&id) => {
                    return mat4_translate(*vec);
                }
                ModalKind::Rotate {
                    ids,
                    pivot,
                    axis,
                    deg,
                } if ids.contains(&id) => {
                    let ax = match axis {
                        ModalAxis::X => DVec3::X,
                        ModalAxis::Y => DVec3::Y,
                        _ => DVec3::Z,
                    };
                    return mat4_rotate_pivot(*pivot, ax, deg.to_radians());
                }
                ModalKind::Scale {
                    ids,
                    pivot,
                    axis,
                    factor,
                } if ids.contains(&id) => {
                    let s = factor.clamp(0.05, 20.0);
                    let f = DVec3::new(
                        if matches!(axis, ModalAxis::Xyz | ModalAxis::X) {
                            s
                        } else {
                            1.0
                        },
                        if matches!(axis, ModalAxis::Xyz | ModalAxis::Y) {
                            s
                        } else {
                            1.0
                        },
                        if matches!(axis, ModalAxis::Xyz | ModalAxis::Z) {
                            s
                        } else {
                            1.0
                        },
                    );
                    return mat4_scale_pivot(*pivot, f);
                }
                _ => {}
            }
        }
        MAT4_IDENTITY
    }

    /// Assembles the complete immutable `ViewportFrame` for `wgpu` rendering!
    pub(crate) fn build_viewport_frame(&mut self, rect: Rect) -> ViewportFrame {
        let aspect = rect.width() / rect.height().max(1.0);
        let vp = self.cam.view_proj(aspect);
        self.last_vp = vp;
        self.last_viewport_rect = rect;
        let basis = self.cam.basis();

        let now = Instant::now();
        if self.fail_flash.as_ref().is_some_and(|ff| now > ff.until) {
            self.fail_flash = None;
        }
        let elapsed = self.start_time.elapsed().as_secs_f32();
        let theme = self.theme();
        let rep_mode = self.shader_mode == 6;
        let xray = self.shader_mode == 5;
        let sel_curves = self.selected_curve_ids();
        // The simple previews below are only needed until the exact one is there.
        let exact_preview = self
            .live_tool()
            .is_some_and(|t| self.live_preview.shown(self.doc_rev, t).is_some());

        let mut bodies = Vec::with_capacity(self.doc.bodies.len());
        let mut dyn_lines = Vec::new();
        let mut dyn_points = Vec::new();

        // Active Construction Plane grid
        if let Some(cp) = &self.cplane {
            let mut segs = Vec::with_capacity(18);
            for i in -4..=4 {
                let fi = f64::from(i);
                segs.push([
                    cp.origin + cp.u * fi - cp.v * 4.0,
                    cp.origin + cp.u * fi + cp.v * 4.0,
                ]);
                segs.push([
                    cp.origin - cp.u * 4.0 + cp.v * fi,
                    cp.origin + cp.u * 4.0 + cp.v * fi,
                ]);
            }
            dyn_lines.push(DynamicLineBatch {
                segments: segs,
                model: MAT4_IDENTITY,
                color: [0.18, 0.88, 0.82, 0.45],
                width_px: 1.3,
                depth_test: true,
            });
        }

        let locked = self.doc.followers();
        let shows_curves = self
            .doc
            .editing
            .is_some_and(|e| self.doc.bodies.iter().any(|b| b.is_inside(e)));
        for b in &self.doc.bodies {
            if !self.doc.shown(b) {
                continue;
            }
            let (in_edit, inside) = (self.doc.in_edit(b), b.inside.is_some());
            let s_idx = self.selected_ids.iter().position(|&id| id == b.id);
            let is_curve = matches!(b.kind, BodyKind::Curve3D { .. });
            let is_poly = matches!(b.kind, BodyKind::PolygonMesh { .. });
            let rep = b.kind.rep_info();
            let model = self.body_model_matrix(b.id);
            let sel_state = if rep_mode {
                0
            } else if s_idx == Some(0) {
                1
            } else if s_idx.is_some() {
                2
            } else {
                0
            };
            let color = if is_curve {
                [0.16, 0.86, 0.90]
            } else if rep_mode {
                rep.rgb
            } else {
                b.color
            };
            let alpha = if is_curve {
                if s_idx.is_some() { 0.30 } else { 0.16 }
            } else if rep_mode {
                1.0
            } else {
                b.material.alpha()
            };
            let alpha = if in_edit { alpha } else { alpha.min(0.10) };
            let pbr_params = if rep_mode || is_curve {
                crate::document::material::PbrMaterialPreset::Default.pbr_params()
            } else {
                b.material.pbr_params()
            };
            let edge_color = if is_curve {
                if s_idx.is_some() {
                    [1.0, 0.85, 0.24, 1.0]
                } else {
                    [0.14, 0.78, 0.86, 0.96]
                }
            } else if self.select_mode == SelectMode::Edge {
                match self.theme_mode {
                    ThemeMode::Dark => [0.26, 0.62, 0.96, 0.90],
                    ThemeMode::Light => [0.16, 0.44, 0.88, 0.90],
                }
            } else if s_idx == Some(0) {
                theme.edge_selected
            } else if s_idx.is_some() {
                theme.edge_secondary
            } else {
                theme.edge_unselected
            };
            let edge_width = if is_curve { 2.4 } else { 1.45 };
            let tan_edge_color = if s_idx == Some(0) {
                theme.tan_edge_selected
            } else if s_idx.is_some() {
                theme.tan_edge_secondary
            } else {
                theme.tan_edge_unselected
            };
            // Outside of the edited object everything fades.
            let faded = |c: [f32; 4]| {
                if in_edit {
                    c
                } else {
                    [c[0], c[1], c[2], c[3] * 0.22]
                }
            };
            let (edge_color, tan_edge_color) = (faded(edge_color), faded(tan_edge_color));
            let in_preview = exact_preview
                && self
                    .live_preview
                    .shown(self.doc_rev, self.live_tool().unwrap_or(""))
                    .is_some_and(|(_, g)| g.changed.contains(&b.id));
            if inside && !in_preview {
                let points = b.cache.cv_points.windows(2).map(|p| [p[0], p[1]]).collect();
                for (segments, color, width_px) in [
                    (points, [0.72, 0.55, 1.0, 0.75], 1.2),
                    (b.cache.edge_lines.clone(), edge_color, 2.4),
                ] {
                    dyn_lines.push(DynamicLineBatch {
                        segments,
                        model,
                        color,
                        width_px,
                        depth_test: false,
                    });
                }
            }
            let draw_cvs =
                (self.select_mode == SelectMode::Cv && in_edit && !locked.contains(&b.id))
                    || inside
                    || (is_curve && sel_curves.contains(&b.id));

            bodies.push(BodyDrawCmd {
                id: b.id,
                model,
                color,
                alpha,
                pbr_params,
                sel_state,
                is_curve,
                is_polygon: is_poly,
                edge_color,
                edge_width,
                draw_edges: self.show_edges || is_curve,
                tan_edge_color,
                tan_edge_width: 1.05,
                draw_tangent_edges: self.show_edges && self.show_tangent_edges && !is_curve,
                draw_wire: self.show_wire,
                // The points of its curves are what is changed here.
                draw_cage: self.show_cage && !shows_curves,
                draw_combs: self.show_combs,
                draw_cvs,
                cv_size: if self.select_mode == SelectMode::Cv {
                    9.0
                } else {
                    6.5
                },
            });

            // Picked face boundary (primary + extra multi-selected faces)
            if let Some(pf) = &self.picked_face
                && pf.body_id == b.id
            {
                for &fi in &pf.all_indices() {
                    if let Some(fm) = b.cache.faces_meta.iter().find(|f| f.face_index == fi) {
                        let is_primary = fi == pf.face_index;
                        dyn_lines.push(DynamicLineBatch {
                            segments: fm.boundary_segments.clone(),
                            model,
                            color: if is_primary {
                                [1.0, 0.56, 0.16, 1.0]
                            } else {
                                [1.0, 0.74, 0.24, 0.94]
                            },
                            width_px: if is_primary { 2.7 } else { 2.3 },
                            depth_test: false,
                        });
                    }
                }
            }

            // Live 3D Ghost Preview for the running extrude and pipe
            if let Some(m) = self.modal.as_ref().filter(|_| !exact_preview) {
                match &m.kind {
                    ModalKind::ExtrudeCurve {
                        body_id,
                        depth,
                        draft_deg,
                        ..
                    } if *body_id == b.id => {
                        let shift = DVec3::Z * *depth;
                        let cen = (b.cache.aabb_min + b.cache.aabb_max) * 0.5;
                        let shrink =
                            (1.0 - depth * draft_deg.to_radians().tan() * 0.25).clamp(0.25, 1.0);
                        let cap_pt = |p: DVec3| {
                            DVec3::new(
                                cen.x + (p.x - cen.x) * shrink,
                                cen.y + (p.y - cen.y) * shrink,
                                p.z + shift.z,
                            )
                        };
                        let mut cap_segs: Vec<[DVec3; 2]> = b
                            .cache
                            .edge_lines
                            .iter()
                            .map(|&[p0, p1]| [cap_pt(p0), cap_pt(p1)])
                            .collect();
                        let stride = (b.cache.edge_lines.len() / 8).max(1);
                        for (k, &[p0, _]) in b.cache.edge_lines.iter().enumerate() {
                            if k % stride == 0 {
                                cap_segs.push([p0, cap_pt(p0)]);
                            }
                        }
                        if !cap_segs.is_empty() {
                            dyn_lines.push(DynamicLineBatch {
                                segments: cap_segs,
                                model: MAT4_IDENTITY,
                                color: [0.20, 0.92, 0.98, 0.95],
                                width_px: 2.2,
                                depth_test: false,
                            });
                        }
                    }
                    ModalKind::Pipe {
                        body_id, radius, ..
                    } if *body_id == b.id => {
                        if let BodyKind::Curve3D { curve, .. } = &b.kind {
                            let (u0, u1) = curve.domain();
                            let mut ring_segs = Vec::new();
                            let safe_norm = |v: DVec3| {
                                if v.length_squared() > 1e-12 {
                                    v.normalize()
                                } else {
                                    DVec3::ZERO
                                }
                            };
                            for st in 0..=4 {
                                let u = u0 + (u1 - u0) * (st as f64) / 4.0;
                                let ev = curve.evaluate(u);
                                let p = ev.point;
                                let t = safe_norm(ev.d1);
                                let ref_v = if t.z.abs() < 0.85 { DVec3::Z } else { DVec3::X };
                                let bx = safe_norm(t.cross(ref_v));
                                let by = safe_norm(t.cross(bx));
                                let n = 16usize;
                                for k in 0..n {
                                    let a0 = std::f64::consts::TAU * (k as f64) / (n as f64);
                                    let a1 = std::f64::consts::TAU * ((k + 1) as f64) / (n as f64);
                                    ring_segs.push([
                                        p + (bx * a0.cos() + by * a0.sin()) * *radius,
                                        p + (bx * a1.cos() + by * a1.sin()) * *radius,
                                    ]);
                                }
                            }
                            if !ring_segs.is_empty() {
                                dyn_lines.push(DynamicLineBatch {
                                    segments: ring_segs,
                                    model: MAT4_IDENTITY,
                                    color: [0.18, 0.90, 0.94, 0.92],
                                    width_px: 1.9,
                                    depth_test: false,
                                });
                            }
                        }
                    }
                    _ => {}
                }
            }

            // Live 3D Ghost Preview while dragging ExtrudeCurve gizmo arrow!
            if let Some(gd) = &self.gizmo_drag
                && matches!(gd.handle.kind, GizmoKind::ExtrudeCurve)
                && gd.handle.body_id == b.id
                && gd.value > 0.05
            {
                let shift = DVec3::Z * gd.value;
                let mut segs: Vec<[DVec3; 2]> = b
                    .cache
                    .edge_lines
                    .iter()
                    .map(|&[p0, p1]| [p0 + shift, p1 + shift])
                    .collect();
                let stride = (b.cache.edge_lines.len() / 8).max(1);
                for (k, &[p0, _]) in b.cache.edge_lines.iter().enumerate() {
                    if k % stride == 0 {
                        segs.push([p0, p0 + shift]);
                    }
                }
                dyn_lines.push(DynamicLineBatch {
                    segments: segs,
                    model: MAT4_IDENTITY,
                    color: [0.20, 0.92, 0.98, 0.95],
                    width_px: 2.2,
                    depth_test: false,
                });
            }

            // Picked edge chain highlight
            if let Some(pe) = &self.picked_edges
                && pe.body_id == b.id
                && !pe.edge_indices.is_empty()
            {
                let mut segs = Vec::with_capacity(pe.edge_indices.len());
                for &ei in &pe.edge_indices {
                    if let Some(em) = b.cache.edges_meta.iter().find(|e| e.edge_index == ei) {
                        segs.extend(em.segments());
                    }
                }
                dyn_lines.push(DynamicLineBatch {
                    segments: segs,
                    model,
                    color: [1.0, 0.82, 0.20, 1.0],
                    width_px: 3.0,
                    depth_test: false,
                });
            }

            // Pulsing red visual failure highlight
            if let Some(ff) = &self.fail_flash
                && ff.body_id == b.id
            {
                let pulse = 0.55 + 0.45 * (elapsed * 18.0).sin();
                if !ff.edges.is_empty() {
                    let segs: Vec<[DVec3; 2]> = ff
                        .edges
                        .iter()
                        .filter_map(|&ei| b.cache.edges_meta.iter().find(|e| e.edge_index == ei))
                        .flat_map(|e| e.segments())
                        .collect();
                    dyn_lines.push(DynamicLineBatch {
                        segments: segs,
                        model,
                        color: [1.0, 0.18, 0.24, pulse],
                        width_px: 3.5,
                        depth_test: false,
                    });
                }
                if let Some(fi) = ff.face
                    && let Some(fm) = b.cache.faces_meta.iter().find(|f| f.face_index == fi)
                {
                    dyn_lines.push(DynamicLineBatch {
                        segments: fm.boundary_segments.clone(),
                        model,
                        color: [1.0, 0.18, 0.24, pulse],
                        width_px: 3.5,
                        depth_test: false,
                    });
                }
            }
        }

        // Live Modal Axis Guideline & CV Displacement Vector
        if let Some(m) = &self.modal {
            let (pivot_opt, axis_opt) = match &m.kind {
                ModalKind::Move { pivot, axis, .. }
                | ModalKind::MoveCv { pivot, axis, .. }
                | ModalKind::Rotate { pivot, axis, .. }
                | ModalKind::Scale { pivot, axis, .. } => (Some(*pivot), Some(*axis)),
                _ => (None, None),
            };
            if let (Some(p), Some(ax)) = (pivot_opt, axis_opt) {
                let axis_vec = match ax {
                    ModalAxis::X => Some((DVec3::X, [0.98, 0.34, 0.38, 0.85])),
                    ModalAxis::Y => Some((DVec3::Y, [0.24, 0.92, 0.52, 0.85])),
                    ModalAxis::Z => Some((DVec3::Z, [0.28, 0.68, 1.00, 0.88])),
                    _ => None,
                };
                if let Some((av, col)) = axis_vec {
                    dyn_lines.push(DynamicLineBatch {
                        segments: vec![[p - av * 25.0, p + av * 25.0]],
                        model: MAT4_IDENTITY,
                        color: col,
                        width_px: 1.8,
                        depth_test: false,
                    });
                }
            }
            if let ModalKind::MoveCv { pivot, vec, .. } = &m.kind {
                dyn_lines.push(DynamicLineBatch {
                    segments: vec![[*pivot, *pivot + *vec]],
                    model: MAT4_IDENTITY,
                    color: [0.22, 0.94, 0.98, 1.0],
                    width_px: 2.5,
                    depth_test: false,
                });
            }
        }

        // Picked CV(s) glowing golden dots
        if let Some(cv) = &self.picked_cv {
            let shift = if let Some(m) = &self.modal
                && let ModalKind::MoveCv { vec, .. } = &m.kind
            {
                *vec
            } else {
                DVec3::ZERO
            };
            let pts: Vec<DVec3> = cv.all_points().into_iter().map(|p| p + shift).collect();
            dyn_points.push(DynamicPointBatch {
                points: pts,
                color: [1.0, 0.85, 0.22, 1.0],
                size_px: 13.5,
            });
        }

        // Subtle 3D reference guideline while actively dragging a Gizmo handle
        // (The modern anti-aliased vector 3D gizmo itself is painted cleanly in `paint_live_viewport_hud`.)
        if let Some(gd) = &self.gizmo_drag {
            match &gd.handle.kind {
                GizmoKind::TranslateAxis | GizmoKind::TranslatePlane { .. }
                    if gd.delta_vec.length() > 1e-4 =>
                {
                    dyn_lines.push(DynamicLineBatch {
                        segments: vec![[gd.handle.origin, gd.handle.origin + gd.delta_vec]],
                        model: MAT4_IDENTITY,
                        color: [0.22, 0.94, 0.98, 0.92],
                        width_px: 2.0,
                        depth_test: false,
                    });
                }
                GizmoKind::RotateRing { .. } => {
                    let ax = gd.handle.axis;
                    let p = gd.handle.origin;
                    dyn_lines.push(DynamicLineBatch {
                        segments: vec![[p - ax * 12.0, p + ax * 12.0]],
                        model: MAT4_IDENTITY,
                        color: [
                            gd.handle.color[0],
                            gd.handle.color[1],
                            gd.handle.color[2],
                            0.55,
                        ],
                        width_px: 1.5,
                        depth_test: false,
                    });
                }
                _ => {}
            }
        }

        let mut dyn_color_tris = Vec::new();
        self.eng
            .emit_3d_overlays(&self.doc, &mut dyn_lines, &mut dyn_points);

        if self.create_tool == Some(CreateTool::Evaluate) {
            self.eng
                .evaluate
                .emit_3d_overlays(self.doc_rev, &mut dyn_lines, &mut dyn_points);
        }

        // The live preview takes the place of the bodies its command changes.
        let mut preview = None;
        if let Some((serial, ghost)) = self
            .live_tool()
            .and_then(|t| self.live_preview.shown(self.doc_rev, t))
        {
            preview = Some((serial, ghost.uploads.clone()));
            bodies.retain(|b| !ghost.removed.contains(&b.id));
            for b in bodies.iter_mut().filter(|b| ghost.changed.contains(&b.id)) {
                b.id |= PREVIEW_ID;
                b.model = MAT4_IDENTITY;
            }
            for &(id, is_curve) in &ghost.added {
                bodies.push(BodyDrawCmd {
                    id: id | PREVIEW_ID,
                    model: MAT4_IDENTITY,
                    color: if is_curve {
                        [0.16, 0.86, 0.90]
                    } else {
                        [0.20, 0.78, 0.68]
                    },
                    alpha: 1.0,
                    pbr_params: crate::document::material::PbrMaterialPreset::Default.pbr_params(),
                    sel_state: 0,
                    is_curve,
                    is_polygon: false,
                    edge_color: if is_curve {
                        [0.14, 0.78, 0.86, 0.96]
                    } else {
                        theme.edge_unselected
                    },
                    edge_width: if is_curve { 2.4 } else { 1.45 },
                    draw_edges: self.show_edges || is_curve,
                    tan_edge_color: theme.tan_edge_unselected,
                    tan_edge_width: 1.05,
                    draw_tangent_edges: self.show_edges && self.show_tangent_edges && !is_curve,
                    draw_wire: false,
                    draw_cage: false,
                    draw_combs: self.show_combs,
                    draw_cvs: false,
                    cv_size: 6.5,
                });
            }
            dyn_lines.push(DynamicLineBatch {
                segments: ghost.edges.clone(),
                model: MAT4_IDENTITY,
                color: [0.10, 1.0, 0.82, 1.0],
                width_px: 2.2,
                depth_test: true,
            });
        }

        // Live 3D Section Cutaway Plane: Cross-Section Caps, 45° ANSI Hatching, Contour Rim & 3D Frame
        if self.section_axis != 0 {
            let sec = crate::analysis::section::compute_live_section_data(
                &self.doc,
                self.section_meshes.at(self.doc_rev),
                self.section_axis,
                f64::from(self.section_pos),
                self.section_sign,
            );
            self.live_section_area = sec.total_area;
            if !sec.cap_tris.is_empty() {
                dyn_color_tris.extend(sec.cap_tris);
            }
            if !sec.hatch_segs.is_empty() {
                dyn_lines.push(DynamicLineBatch {
                    segments: sec.hatch_segs,
                    model: MAT4_IDENTITY,
                    color: [0.24, 0.10, 0.02, 0.58],
                    width_px: 1.15,
                    depth_test: true,
                });
            }
            if !sec.contour_segs.is_empty() {
                dyn_lines.push(DynamicLineBatch {
                    segments: sec.contour_segs,
                    model: MAT4_IDENTITY,
                    color: [1.0, 0.56, 0.16, 1.0],
                    width_px: 2.5,
                    depth_test: false,
                });
            }
            if let Some((center, _normal, u_ax, v_ax, hu, hv)) = self.section_plane_frame() {
                let c0 = center - u_ax * hu - v_ax * hv;
                let c1 = center + u_ax * hu - v_ax * hv;
                let c2 = center + u_ax * hu + v_ax * hv;
                let c3 = center - u_ax * hu + v_ax * hv;
                dyn_lines.push(DynamicLineBatch {
                    segments: vec![[c0, c1], [c1, c2], [c2, c3], [c3, c0]],
                    model: MAT4_IDENTITY,
                    color: [1.0, 0.58, 0.18, 0.52],
                    width_px: 1.4,
                    depth_test: true,
                });
            }
        } else {
            self.live_section_area = 0.0;
        }

        // Interactive 3D Measure / Caliper Tool beams, ΔX/ΔY/ΔZ legs & snap dots
        self.measure
            .emit_3d_overlays(&mut dyn_lines, &mut dyn_points);

        // Live 3D Hover Pre-Selection Highlight (Edge / Face / Body)
        self.append_hover_preselect(&mut dyn_lines);

        // Live 3D Wireframe Ghost Preview for active Create / Modify Tools (Box, Cyl, Sphere, Mirror, Array)
        self.append_tool_ghost_preview(&mut dyn_lines, exact_preview && !self.place_on_canvas);

        // Compute soft ground contact shadow footprint on z = 0 from visible scene bodies
        let mut s_mn = DVec3::splat(f64::INFINITY);
        let mut s_mx = DVec3::splat(f64::NEG_INFINITY);
        let mut s_any = false;
        for b in &self.doc.bodies {
            if b.visible && (!b.cache.positions.is_empty() || !b.cache.edge_lines.is_empty()) {
                s_any = true;
                s_mn = DVec3::new(
                    s_mn.x.min(b.cache.aabb_min.x),
                    s_mn.y.min(b.cache.aabb_min.y),
                    s_mn.z.min(b.cache.aabb_min.z),
                );
                s_mx = DVec3::new(
                    s_mx.x.max(b.cache.aabb_max.x),
                    s_mx.y.max(b.cache.aabb_max.y),
                    s_mx.z.max(b.cache.aabb_max.z),
                );
            }
        }
        let shadow_disk = if s_any {
            let cx = 0.5 * (s_mn.x + s_mx.x);
            let cy = 0.5 * (s_mn.y + s_mx.y);
            let rad = (0.5 * (s_mx.x - s_mn.x).hypot(s_mx.y - s_mn.y)).max(1.2) * 1.45;
            let strength = match self.theme().mode {
                ThemeMode::Dark => 0.34,
                ThemeMode::Light => 0.16,
            };
            [cx as f32, cy as f32, rad as f32, strength]
        } else {
            [0.0, 0.0, 1.0, 0.0]
        };

        ViewportFrame {
            doc_rev: self.doc_rev,
            uploads: self.cached_uploads.clone(),
            preview,
            vp,
            eye: [basis.eye.x as f32, basis.eye.y as f32, basis.eye.z as f32],
            shader_mode: self.shader_mode,
            rep_mode,
            xray,
            mat_tint: self.mat_tint,
            clip_axis: self.section_axis,
            clip_pos: self.section_pos,
            clip_sign: self.section_sign,
            draft_min_deg: self.eng.inspect.min_draft_deg as f32,
            zebra_freq: self.eng.class_a.zebra_freq,
            zebra_angle_deg: self.eng.class_a.effective_zebra_angle(elapsed),
            curv_gain: self.eng.class_a.curv_gain,
            isophote_freq: self.eng.class_a.isophote_freq,
            backdrop_center: theme.viewport_center,
            backdrop_edge: theme.viewport_edge,
            grid_color: theme.grid_col,
            shadow_disk,
            bodies,
            dyn_color_tris,
            dyn_lines,
            dyn_points,
        }
    }

    fn append_hover_preselect(&self, dyn_lines: &mut Vec<DynamicLineBatch>) {
        if self.modal.is_some() {
            return;
        }
        if let Some((bid, eidx)) = self.hover_edge
            && let Some(b) = self.doc.bodies.iter().find(|x| x.id == bid)
            && let Some(em) = b.cache.edges_meta.iter().find(|e| e.edge_index == eidx)
        {
            dyn_lines.push(DynamicLineBatch {
                segments: em.segments().collect(),
                model: self.body_model_matrix(bid),
                color: [1.0, 0.90, 0.35, 0.92],
                width_px: 3.0,
                depth_test: false,
            });
            return;
        }
        if let Some((bid, fidx)) = self.hover_face
            && let Some(b) = self.doc.bodies.iter().find(|x| x.id == bid)
            && let Some(fm) = b.cache.faces_meta.iter().find(|f| f.face_index == fidx)
            && !fm.boundary_segments.is_empty()
        {
            dyn_lines.push(DynamicLineBatch {
                segments: fm.boundary_segments.clone(),
                model: self.body_model_matrix(bid),
                color: [0.30, 0.92, 1.0, 0.85],
                width_px: 2.4,
                depth_test: false,
            });
            return;
        }
        if let Some(bid) = self.hover_body_id
            && !self.selected_ids.contains(&bid)
            && let Some(b) = self.doc.bodies.iter().find(|x| x.id == bid)
            && b.visible
        {
            let mn = b.cache.aabb_min;
            let mx = b.cache.aabb_max;
            let d = (mx - mn) * 0.16;
            let mut segs = Vec::with_capacity(24);
            for (cx, sx) in [(mn.x, d.x), (mx.x, -d.x)] {
                for (cy, sy) in [(mn.y, d.y), (mx.y, -d.y)] {
                    for (cz, sz) in [(mn.z, d.z), (mx.z, -d.z)] {
                        let c = DVec3::new(cx, cy, cz);
                        segs.push([c, c + DVec3::new(sx, 0.0, 0.0)]);
                        segs.push([c, c + DVec3::new(0.0, sy, 0.0)]);
                        segs.push([c, c + DVec3::new(0.0, 0.0, sz)]);
                    }
                }
            }
            dyn_lines.push(DynamicLineBatch {
                segments: segs,
                model: self.body_model_matrix(bid),
                color: [0.34, 0.82, 1.0, 0.65],
                width_px: 1.7,
                depth_test: true,
            });
        }
    }

    /// With `exact` the live preview shows the result, and only planes are left to draw.
    fn append_tool_ghost_preview(&self, dyn_lines: &mut Vec<DynamicLineBatch>, exact: bool) {
        let Some(tool) = self.create_tool else {
            return;
        };
        let ghost_cyan = [0.20, 0.92, 0.96, 0.84];
        let push_box_wire = |segs: &mut Vec<[DVec3; 2]>, mn: DVec3, mx: DVec3| {
            let c = [
                DVec3::new(mn.x, mn.y, mn.z),
                DVec3::new(mx.x, mn.y, mn.z),
                DVec3::new(mx.x, mx.y, mn.z),
                DVec3::new(mn.x, mx.y, mn.z),
                DVec3::new(mn.x, mn.y, mx.z),
                DVec3::new(mx.x, mn.y, mx.z),
                DVec3::new(mx.x, mx.y, mx.z),
                DVec3::new(mn.x, mx.y, mx.z),
            ];
            for (i, j) in [
                (0, 1),
                (1, 2),
                (2, 3),
                (3, 0),
                (4, 5),
                (5, 6),
                (6, 7),
                (7, 4),
                (0, 4),
                (1, 5),
                (2, 6),
                (3, 7),
            ] {
                segs.push([c[i], c[j]]);
            }
        };

        match tool {
            CreateTool::Box if !exact => {
                let mut segs = Vec::with_capacity(12);
                let mn = DVec3::new(
                    self.params.pos_x - self.params.box_w * 0.5,
                    self.params.pos_y - self.params.box_d * 0.5,
                    self.params.pos_z,
                );
                let mx = DVec3::new(
                    self.params.pos_x + self.params.box_w * 0.5,
                    self.params.pos_y + self.params.box_d * 0.5,
                    self.params.pos_z + self.params.box_h,
                );
                push_box_wire(&mut segs, mn, mx);
                dyn_lines.push(DynamicLineBatch {
                    segments: segs,
                    model: MAT4_IDENTITY,
                    color: ghost_cyan,
                    width_px: 2.0,
                    depth_test: true,
                });
            }
            CreateTool::Cylinder if !exact => {
                let mut segs = Vec::with_capacity(56);
                let n = 24usize;
                let r = self.params.cyl_r;
                let h = self.params.cyl_h;
                let (cx, cy, cz) = (self.params.pos_x, self.params.pos_y, self.params.pos_z);
                for k in 0..n {
                    let a0 = std::f64::consts::TAU * (k as f64) / (n as f64);
                    let a1 = std::f64::consts::TAU * ((k + 1) as f64) / (n as f64);
                    let b0 = DVec3::new(cx + r * a0.cos(), cy + r * a0.sin(), cz);
                    let b1 = DVec3::new(cx + r * a1.cos(), cy + r * a1.sin(), cz);
                    let t0 = b0 + DVec3::Z * h;
                    let t1 = b1 + DVec3::Z * h;
                    segs.push([b0, b1]);
                    segs.push([t0, t1]);
                    if k % 6 == 0 {
                        segs.push([b0, t0]);
                    }
                }
                dyn_lines.push(DynamicLineBatch {
                    segments: segs,
                    model: MAT4_IDENTITY,
                    color: ghost_cyan,
                    width_px: 2.0,
                    depth_test: true,
                });
            }
            CreateTool::Sphere if !exact => {
                let mut segs = Vec::with_capacity(96);
                let n = 28usize;
                let r = self.params.sph_r;
                let c = DVec3::new(self.params.pos_x, self.params.pos_y, self.params.pos_z);
                for k in 0..n {
                    let a0 = std::f64::consts::TAU * (k as f64) / (n as f64);
                    let a1 = std::f64::consts::TAU * ((k + 1) as f64) / (n as f64);
                    segs.push([
                        c + DVec3::new(r * a0.cos(), r * a0.sin(), 0.0),
                        c + DVec3::new(r * a1.cos(), r * a1.sin(), 0.0),
                    ]);
                    segs.push([
                        c + DVec3::new(r * a0.cos(), 0.0, r * a0.sin()),
                        c + DVec3::new(r * a1.cos(), 0.0, r * a1.sin()),
                    ]);
                    segs.push([
                        c + DVec3::new(0.0, r * a0.cos(), r * a0.sin()),
                        c + DVec3::new(0.0, r * a1.cos(), r * a1.sin()),
                    ]);
                }
                dyn_lines.push(DynamicLineBatch {
                    segments: segs,
                    model: MAT4_IDENTITY,
                    color: ghost_cyan,
                    width_px: 1.9,
                    depth_test: true,
                });
            }
            CreateTool::Mirror => {
                let (origin, u, v) = match self.params.mirror_plane.as_str() {
                    "xz" => (DVec3::ZERO, DVec3::X, DVec3::Z),
                    "xy" => (DVec3::ZERO, DVec3::X, DVec3::Y),
                    _ => (DVec3::ZERO, DVec3::Y, DVec3::Z),
                };
                let s = 3.2;
                let mut segs = Vec::with_capacity(14);
                for i in -2..=2 {
                    let fi = f64::from(i) * (s * 0.5);
                    segs.push([origin + u * fi - v * s, origin + u * fi + v * s]);
                    segs.push([origin - u * s + v * fi, origin + u * s + v * fi]);
                }
                dyn_lines.push(DynamicLineBatch {
                    segments: segs,
                    model: MAT4_IDENTITY,
                    color: ghost_cyan,
                    width_px: 2.0,
                    depth_test: false,
                });
            }
            CreateTool::Array if !exact => {
                for b in self
                    .doc
                    .bodies
                    .iter()
                    .filter(|b| self.selected_ids.contains(&b.id))
                {
                    let count = self.params.array_count.clamp(2, 24);
                    let mut segs = Vec::new();
                    let mn = b.cache.aabb_min;
                    let mx = b.cache.aabb_max;
                    let cen = (mn + mx) * 0.5;
                    let half = (mx - mn) * 0.5;
                    for k in 1..count {
                        let off = if self.params.array_radial {
                            let total = self.params.array_deg;
                            let parts = if total > 359.999 { count } else { count - 1 };
                            let (sin, cos) =
                                (total.to_radians() * (k as f64) / (parts as f64)).sin_cos();
                            let turn = |a: f64, b: f64| (a * cos - b * sin, a * sin + b * cos);
                            let mut to = cen;
                            match self.params.array_axis.as_str() {
                                "x" => (to.y, to.z) = turn(cen.y, cen.z),
                                "y" => (to.z, to.x) = turn(cen.z, cen.x),
                                _ => (to.x, to.y) = turn(cen.x, cen.y),
                            }
                            to - cen
                        } else {
                            DVec3::new(
                                self.params.array_step,
                                self.params.array_dy,
                                self.params.array_dz,
                            ) * (k as f64)
                        };
                        push_box_wire(&mut segs, cen + off - half, cen + off + half);
                    }
                    if !segs.is_empty() {
                        dyn_lines.push(DynamicLineBatch {
                            segments: segs,
                            model: MAT4_IDENTITY,
                            color: ghost_cyan,
                            width_px: 1.6,
                            depth_test: true,
                        });
                    }
                }
            }
            _ => {}
        }
    }
}
