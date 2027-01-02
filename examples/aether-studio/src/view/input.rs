//! The pointer in the view.

use eframe::egui::{self, Pos2, Rect, Vec2};
use kernel_math::DVec3;

use crate::app::state::StudioApp;
use crate::selection::gizmo::GizmoDrag;
use crate::selection::gizmo_pick::{GizmoKind, pick_gizmo};
use crate::selection::marquee::{
    select_bodies_in_marquee, select_cvs_in_marquee, select_edges_in_marquee,
    select_faces_in_marquee,
};
use crate::selection::pick::{pick_curve_body, pick_edge, pick_surface};
use crate::selection::state::{PickedCv, PickedEdges, PickedFace, SelectMode};
use crate::view::camera::project_to_screen;
use crate::view::snap::{MeasurePoint, snap_3d_object_point, snap_measure_point};

impl StudioApp {
    pub(crate) fn handle_viewport_input(
        &mut self,
        ctx: &egui::Context,
        rect: Rect,
        resp: &egui::Response,
    ) {
        if let Some(pos) = ctx.pointer_hover_pos() {
            self.last_pointer = pos;
        }
        // Prevent clicks, drags, or scroll wheels from leaking into the 3D scene behind modal overlays
        if self.palette_open
            || self.pie_open
            || self.held_pie.is_some()
            || self.eng.shortcuts_open
            || self.eng.about_open
            || self.pending_close_tab.is_some()
        {
            return;
        }
        let mods = ctx.input(|i| i.modifiers);
        let ptr_pos = ctx
            .pointer_interact_pos()
            .or_else(|| ctx.pointer_hover_pos());

        // Middle-Mouse Double-Click -> universal CAD Zoom-to-Fit
        if resp.double_clicked_by(egui::PointerButton::Middle) {
            self.cam.frame_scene_animated(&self.doc, &self.selected_ids);
            return;
        }

        // Scroll wheel zooms smoothly when hovering viewport
        if resp.hovered() {
            let scroll_y = ctx.input(|i| i.smooth_scroll_delta.y);
            if scroll_y.abs() > 0.01 {
                self.cam.zoom(scroll_y);
            }
        }

        if self.pivot_picking && resp.clicked_by(egui::PointerButton::Primary) {
            if let Some(pos) = ptr_pos {
                self.pick_pivot(rect, pos);
            }
            return;
        }
        if self.live_command_pointer(ctx, rect, resp) {
            return;
        }

        // Interactive 3D Measure / Caliper Mode (`M`): smart 3D snap + 2-click distance pin
        if self.measure.active {
            if resp.dragged() {
                let d = resp.drag_delta();
                if resp.dragged_by(egui::PointerButton::Secondary)
                    || (resp.dragged_by(egui::PointerButton::Middle) && mods.shift)
                    || (resp.dragged_by(egui::PointerButton::Primary) && mods.alt)
                {
                    self.cam.pan(d.x, d.y);
                } else if resp.dragged_by(egui::PointerButton::Middle) {
                    self.cam.orbit(d.x, d.y);
                }
                return;
            }
            if resp.hovered()
                && let Some(pos) = ptr_pos
            {
                ctx.set_cursor_icon(egui::CursorIcon::Crosshair);
                self.measure.hover =
                    snap_measure_point(&self.doc, &self.cam, &self.last_vp, rect, pos);
                if resp.clicked_by(egui::PointerButton::Primary)
                    && let Some(pt) = self.measure.hover
                {
                    if let Some(entry) = self.measure.click_point(pt) {
                        let u = self.eng.unit;
                        self.set_toast(
                            format!(
                                "Measured {:.2} {} (ΔX {:+.2}, ΔY {:+.2}, ΔZ {:+.2})",
                                entry.distance() * u.factor(),
                                u.suffix(),
                                entry.delta().x * u.factor(),
                                entry.delta().y * u.factor(),
                                entry.delta().z * u.factor()
                            ),
                            false,
                        );
                    } else {
                        self.set_toast(
                            format!("First point at {}, click the second", pt.kind.label()),
                            false,
                        );
                    }
                } else if resp.clicked_by(egui::PointerButton::Secondary) {
                    if self.measure.first.is_some() {
                        self.measure.first = None;
                    } else {
                        self.measure.active = false;
                        self.measure.hover = None;
                    }
                }
            }
            return;
        }

        // 1. Multi-Mode 3D Gizmo Drag Start (prioritized on LMB drag unless Box-Select lock `V`/`Ctrl` is active)
        let pressed = ctx.input(|i| i.pointer.press_origin());
        if !mods.alt
            && !mods.ctrl
            && resp.drag_started_by(egui::PointerButton::Primary)
            && let Some(pos) = pressed
            && self.drag_inner_cv(rect, pos)
        {
            return;
        }
        if !self.box_select_mode
            && !mods.ctrl
            && !mods.alt
            && self.marquee_drag.is_none()
            && resp.drag_started_by(egui::PointerButton::Primary)
            && let Some(pos) = ptr_pos
        {
            let handles = self.active_gizmo_handles();
            if let Some(gh) = pick_gizmo(&handles, &self.last_vp, rect, pos)
                && let Some((p0, _)) = project_to_screen(gh.origin, &self.last_vp, rect)
            {
                let screen_axis = if let Some((p1, _)) =
                    project_to_screen(gh.origin + gh.axis, &self.last_vp, rect)
                {
                    let v = p1 - p0;
                    let l2 = v.length_sq().max(1.0);
                    v / l2
                } else {
                    Vec2::new(0.01, 0.0)
                };
                let start_angle_rad = f64::from((pos.y - p0.y).atan2(pos.x - p0.x));
                let init_val = match gh.kind {
                    GizmoKind::ScaleAxis | GizmoKind::ScaleUniform { .. } => 1.0,
                    GizmoKind::SectionPlane { .. } => f64::from(self.section_pos),
                    _ => 0.0,
                };
                self.gizmo_drag = Some(GizmoDrag {
                    handle: gh,
                    start_pos: pos,
                    screen_axis,
                    start_angle_rad,
                    start_value: init_val,
                    value: init_val,
                    delta_vec: DVec3::ZERO,
                    snap_hit: None,
                });
            }
        }

        // 2. Direct LMB Drag -> Window (L->R) / Crossing (R->L) Marquee Box Selection!
        if self.gizmo_drag.is_none()
            && !mods.alt
            && (resp.drag_started_by(egui::PointerButton::Primary)
                || (self.marquee_drag.is_none() && resp.dragged_by(egui::PointerButton::Primary)))
            && let Some(pos) = ptr_pos
        {
            self.open_popover = None;
            self.open_ribbon_group = None;
            self.context_menu_pos = None;
            let start = ctx.input(|i| i.pointer.press_origin()).unwrap_or(pos);
            self.marquee_drag = Some((start, pos));
        }
        if let Some((_start, end)) = &mut self.marquee_drag {
            if let Some(pos) = ptr_pos {
                *end = pos;
            }
            if resp.drag_stopped() {
                let (a, b) = self.marquee_drag.take().unwrap();
                if (b - a).length() >= 4.0 {
                    self.apply_3d_marquee_selection(rect, a, b, mods.shift);
                    return;
                } else if !resp.clicked_by(egui::PointerButton::Primary) {
                    self.handle_viewport_click(rect, b, mods.shift);
                    return;
                }
            } else {
                return;
            }
        }

        // 3. Active Multi-Mode 3D Gizmo Drag Update / Commit
        if self.gizmo_drag.is_some() {
            let mut live_msg: Option<String> = None;
            let mut live_snap: Option<MeasurePoint> = None;
            if let Some(pos) = ptr_pos {
                let u_scale = self.eng.unit.factor();
                let u_lbl = self.eng.unit.suffix();
                // Resolve optional 3D object snap against OTHER bodies before mutating gizmo_drag
                let exclude_id = self.gizmo_drag.as_ref().map(|g| g.handle.body_id);
                let obj_snap = if self.snap.enabled
                    && matches!(
                        self.gizmo_drag.as_ref().map(|g| &g.handle.kind),
                        Some(GizmoKind::TranslateAxis | GizmoKind::TranslatePlane { .. })
                    ) {
                    snap_3d_object_point(
                        &self.doc,
                        &self.cam,
                        &self.last_vp,
                        rect,
                        pos,
                        &self.snap,
                        exclude_id,
                    )
                    .filter(|s| {
                        matches!(
                            s.kind,
                            crate::view::snap::MeasureSnapKind::Vertex
                                | crate::view::snap::MeasureSnapKind::EdgeMidpoint
                                | crate::view::snap::MeasureSnapKind::FaceCenter
                        )
                    })
                } else {
                    None
                };

                let cam_basis = self.cam.basis();
                let (ro, rd) = self.cam.ray(rect, pos);
                let (ro0, rd0) = if let Some(gd) = &self.gizmo_drag {
                    self.cam.ray(rect, gd.start_pos)
                } else {
                    (ro, rd)
                };
                let origin_screen = self
                    .gizmo_drag
                    .as_ref()
                    .and_then(|gd| project_to_screen(gd.handle.origin, &self.last_vp, rect))
                    .map(|(p, _)| p);

                if let Some(gd) = &mut self.gizmo_drag {
                    let d = pos - gd.start_pos;
                    gd.snap_hit = None;
                    match &gd.handle.kind {
                        GizmoKind::TranslateAxis => {
                            if let Some(sp) = obj_snap {
                                gd.value = (sp.pos - gd.handle.origin).dot(gd.handle.axis);
                                gd.delta_vec = gd.handle.axis * gd.value;
                                gd.snap_hit = Some(sp);
                                live_snap = Some(sp);
                            } else {
                                let raw =
                                    f64::from(d.x * gd.screen_axis.x + d.y * gd.screen_axis.y);
                                gd.value = self.snap.quantize_linear(raw, mods.shift);
                                gd.delta_vec = gd.handle.axis * gd.value;
                            }
                            live_msg = Some(format!(
                                "Drag Move {}: {:+.2} {u_lbl}",
                                gd.handle.axis_name,
                                gd.value * u_scale
                            ));
                        }
                        GizmoKind::TranslatePlane { axis_u, axis_v, .. } => {
                            let n = gd.handle.axis;
                            if let Some(sp) = obj_snap {
                                let rel = sp.pos - gd.handle.origin;
                                let du = rel.dot(*axis_u);
                                let dv = rel.dot(*axis_v);
                                gd.delta_vec = *axis_u * du + *axis_v * dv;
                                gd.value = gd.delta_vec.length();
                                gd.snap_hit = Some(sp);
                                live_snap = Some(sp);
                            } else {
                                let denom = rd.dot(n);
                                let denom0 = rd0.dot(n);
                                if denom.abs() > 1e-5 && denom0.abs() > 1e-5 {
                                    let t = (gd.handle.origin - ro).dot(n) / denom;
                                    let t0 = (gd.handle.origin - ro0).dot(n) / denom0;
                                    if t > 0.0 && t0 > 0.0 && t < 1e4 && t0 < 1e4 {
                                        let diff = (ro + rd * t) - (ro0 + rd0 * t0);
                                        let du = self
                                            .snap
                                            .quantize_linear(diff.dot(*axis_u), mods.shift);
                                        let dv = self
                                            .snap
                                            .quantize_linear(diff.dot(*axis_v), mods.shift);
                                        gd.delta_vec = *axis_u * du + *axis_v * dv;
                                        gd.value = gd.delta_vec.length();
                                    }
                                }
                            }
                            live_msg = Some(format!(
                                "Drag Plane {}: ({:+.2}, {:+.2}, {:+.2}) {u_lbl}",
                                gd.handle.axis_name,
                                gd.delta_vec.x * u_scale,
                                gd.delta_vec.y * u_scale,
                                gd.delta_vec.z * u_scale
                            ));
                        }
                        GizmoKind::RotateRing { .. } => {
                            let raw_deg = if let Some(pc) = origin_screen {
                                let cur_ang = f64::from((pos.y - pc.y).atan2(pos.x - pc.x));
                                let mut delta_rad = cur_ang - gd.start_angle_rad;
                                while delta_rad > std::f64::consts::PI {
                                    delta_rad -= std::f64::consts::TAU;
                                }
                                while delta_rad < -std::f64::consts::PI {
                                    delta_rad += std::f64::consts::TAU;
                                }
                                let sign = if cam_basis.fwd.dot(gd.handle.axis) >= 0.0 {
                                    1.0
                                } else {
                                    -1.0
                                };
                                (delta_rad * sign).to_degrees()
                            } else {
                                f64::from(d.x) * 0.65
                            };
                            gd.value = self
                                .snap
                                .quantize_angle(raw_deg, mods.shift)
                                .clamp(-360.0, 360.0);
                            live_msg = Some(format!(
                                "Drag Rotate {}: {:+.1}°",
                                gd.handle.axis_name, gd.value
                            ));
                        }
                        GizmoKind::ScaleAxis => {
                            let raw = 1.0
                                + f64::from(d.x * gd.screen_axis.x + d.y * gd.screen_axis.y) * 0.45;
                            gd.value = self.snap.quantize_scale(raw, mods.shift);
                            live_msg = Some(format!(
                                "Drag Scale {}: {:.2}×",
                                gd.handle.axis_name, gd.value
                            ));
                        }
                        GizmoKind::ScaleUniform { .. } => {
                            let raw = 1.0 + f64::from(d.x - d.y) * 0.006;
                            gd.value = self.snap.quantize_scale(raw, mods.shift);
                            live_msg = Some(format!("Drag Uniform Scale: {:.2}×", gd.value));
                        }
                        GizmoKind::ExtrudeCurve => {
                            let raw = f64::from(d.x * gd.screen_axis.x + d.y * gd.screen_axis.y);
                            let step = if mods.shift { 0.05 } else { 0.10 };
                            gd.value = ((raw / step).round() * step).clamp(0.10, 20.0);
                            live_msg = Some(format!(
                                "Drag Extrude Curve: {:.2} {u_lbl}",
                                gd.value * u_scale
                            ));
                        }
                        GizmoKind::SectionPlane { axis, .. } => {
                            let delta_along =
                                f64::from(d.x * gd.screen_axis.x + d.y * gd.screen_axis.y);
                            let sign_f = if self.section_sign >= 0.0 { 1.0 } else { -1.0 };
                            let step = if mods.shift { 0.02 } else { 0.05 };
                            let next_pos =
                                (((gd.start_value + delta_along * sign_f) / step).round() * step)
                                    .clamp(-40.0, 40.0);
                            gd.value = next_pos;
                            self.section_pos = next_pos as f32;
                            let ax = match axis {
                                1 => "X",
                                2 => "Y",
                                _ => "Z",
                            };
                            live_msg = Some(format!(
                                "Section {ax}: {:.2} {u_lbl} (Area {:.2} {u_lbl}²)",
                                next_pos * u_scale,
                                self.live_section_area * u_scale * u_scale
                            ));
                        }
                    }
                }
            }
            self.active_snap_pt = live_snap;
            if let Some(msg) = live_msg {
                self.set_toast(msg, false);
            }
            if resp.drag_stopped() {
                self.active_snap_pt = None;
                let gd = self.gizmo_drag.take().unwrap();
                match &gd.handle.kind {
                    GizmoKind::TranslateAxis | GizmoKind::TranslatePlane { .. } => {
                        if gd.delta_vec.length() >= 0.005 {
                            self.exec_cmd(
                                &format!(
                                    r#"{{"op":"translate","ids":[{}],"dx":{:.5},"dy":{:.5},"dz":{:.5}}}"#,
                                    gd.handle.body_id, gd.delta_vec.x, gd.delta_vec.y, gd.delta_vec.z
                                ),
                                false,
                            );
                        }
                    }
                    GizmoKind::RotateRing { .. } => {
                        if gd.value.abs() >= 0.1 {
                            let ax = if gd.handle.axis.x.abs() > 0.5 {
                                "x"
                            } else if gd.handle.axis.y.abs() > 0.5 {
                                "y"
                            } else {
                                "z"
                            };
                            self.exec_cmd(
                                &format!(
                                    r#"{{"op":"rotate","ids":[{}],"axis":"{ax}","deg":{:.3}}}"#,
                                    gd.handle.body_id, gd.value
                                ),
                                false,
                            );
                        }
                    }
                    GizmoKind::ScaleAxis => {
                        if (gd.value - 1.0).abs() >= 0.005 {
                            let sx = if gd.handle.axis.x.abs() > 0.5 {
                                gd.value
                            } else {
                                1.0
                            };
                            let sy = if gd.handle.axis.y.abs() > 0.5 {
                                gd.value
                            } else {
                                1.0
                            };
                            let sz = if gd.handle.axis.z.abs() > 0.5 {
                                gd.value
                            } else {
                                1.0
                            };
                            self.exec_cmd(
                                &format!(
                                    r#"{{"op":"scale","ids":[{}],"sx":{sx:.4},"sy":{sy:.4},"sz":{sz:.4}}}"#,
                                    gd.handle.body_id
                                ),
                                false,
                            );
                        }
                    }
                    GizmoKind::ScaleUniform { .. } => {
                        if (gd.value - 1.0).abs() >= 0.005 {
                            let s = gd.value;
                            self.exec_cmd(
                                &format!(
                                    r#"{{"op":"scale","ids":[{}],"sx":{s:.4},"sy":{s:.4},"sz":{s:.4}}}"#,
                                    gd.handle.body_id
                                ),
                                false,
                            );
                        }
                    }
                    GizmoKind::ExtrudeCurve => {
                        if gd.value >= 0.08
                            && self.exec_cmd(
                                &format!(
                                    r#"{{"op":"extrude_curve","id":{},"depth":{:.4},"draft_deg":0.0}}"#,
                                    gd.handle.body_id, gd.value
                                ),
                                false,
                            )
                            && let Some(last) = self.doc.bodies.last()
                        {
                            self.select_body(last.id, false);
                        }
                    }
                    GizmoKind::SectionPlane { .. } => {
                        // Section position already updated live during drag!
                    }
                }
            }
            return;
        }

        // Hover gizmo & 3D pre-selection feedback
        if resp.hovered()
            && !resp.dragged()
            && let Some(pos) = ptr_pos
        {
            let handles = self.active_gizmo_handles();
            self.hovered_gizmo_axis =
                pick_gizmo(&handles, &self.last_vp, rect, pos).map(|h| h.axis_name);
            if self.hovered_gizmo_axis.is_some() {
                ctx.set_cursor_icon(egui::CursorIcon::PointingHand);
                self.hover_body_id = None;
                self.hover_face = None;
                self.hover_edge = None;
                self.hover_lines.clear();
            } else {
                self.update_viewport_hover(rect, pos);
            }
        } else {
            self.hovered_gizmo_axis = None;
            self.hover_body_id = None;
            self.hover_face = None;
            self.hover_edge = None;
            self.hover_lines.clear();
        }

        // Camera Orbit (MMB drag / Alt+LMB fallback) & Pan (RMB drag / Shift+MMB / Alt+Shift+LMB)
        if resp.dragged() {
            let d = resp.drag_delta();
            if resp.dragged_by(egui::PointerButton::Secondary)
                || (resp.dragged_by(egui::PointerButton::Middle) && mods.shift)
                || (resp.dragged_by(egui::PointerButton::Primary) && mods.alt && mods.shift)
            {
                self.context_menu_pos = None;
                self.cam.pan(d.x, d.y);
            } else if resp.dragged_by(egui::PointerButton::Middle)
                || (resp.dragged_by(egui::PointerButton::Primary) && mods.alt)
            {
                self.context_menu_pos = None;
                if mods.alt && resp.dragged_by(egui::PointerButton::Middle) {
                    self.cam.orbit_to_views(d.x, d.y);
                } else {
                    self.cam.orbit(d.x, d.y);
                }
            }
        }

        // A right click without a drag opens the context menu.
        if resp.clicked_by(egui::PointerButton::Secondary)
            && let Some(pos) = ptr_pos
        {
            self.open_popover = None;
            self.open_ribbon_group = None;
            self.context_menu_pos = Some(pos);
            self.context_menu_opened_this_frame = true;
        }

        // Double click: edit an object, or fit the view
        if resp.double_clicked_by(egui::PointerButton::Primary)
            && !mods.alt
            && let Some(pos) = ptr_pos
        {
            self.handle_viewport_double_click(rect, pos);
            return;
        }

        // Primary Click: Gizmo Click-to-Type OR Geometry Selection (`1` CV, `2` Edge, `3` Face, `4` Body, `5` Smart All)
        if resp.clicked_by(egui::PointerButton::Primary)
            && !mods.alt
            && let Some(pos) = ptr_pos
        {
            // First click outside an open popup/dropdown/context menu dismisses it without wiping selection
            if self.open_popover.is_some()
                || self.open_ribbon_group.is_some()
                || self.context_menu_pos.is_some()
            {
                self.open_popover = None;
                self.open_ribbon_group = None;
                self.context_menu_pos = None;
                return;
            }
            let handles = self.active_gizmo_handles();
            if let Some(gh) = pick_gizmo(&handles, &self.last_vp, rect, pos) {
                self.start_modal_from_gizmo_handle(&gh);
                return;
            }
            // While a command runs, Ctrl changes its selection as well.
            self.handle_viewport_click(
                rect,
                pos,
                mods.shift || (mods.ctrl && self.live_tool().is_some()),
            );
        }
    }

    /// A double click opens an object to edit what is in it. Otherwise it fits the view to the
    /// object, or to the scene if there is none.
    fn handle_viewport_double_click(&mut self, rect: Rect, pos: Pos2) {
        if self.double_click_edits(rect, pos) {
            return;
        }
        if let Some((id, _)) = pick_surface(&self.doc, &self.cam, rect, pos) {
            self.select_body(id, false);
            self.cam.frame_scene_animated(&self.doc, &self.selected_ids);
        } else {
            self.cam.frame_scene_animated(&self.doc, &[]);
        }
    }

    fn update_viewport_hover(&mut self, rect: Rect, pos: Pos2) {
        self.hover_body_id = None;
        self.hover_face = None;
        self.hover_edge = None;
        self.hover_lines.clear();
        if self.hover_for_tool(rect, pos) {
            return;
        }
        match self.select_mode {
            SelectMode::Edge => {
                if let Some((bid, eidx)) = pick_edge(&self.doc, &self.cam, &self.last_vp, rect, pos)
                {
                    self.hover_edge = Some((bid, eidx));
                    self.hover_body_id = Some(bid);
                }
            }
            SelectMode::Face => {
                if let Some((bid, fidx)) = pick_surface(&self.doc, &self.cam, rect, pos) {
                    self.hover_body_id = Some(bid);
                    if fidx >= 0 {
                        self.hover_face = Some((bid, fidx as usize));
                    }
                }
            }
            SelectMode::All => {
                if let Some((bid, eidx)) = pick_edge(&self.doc, &self.cam, &self.last_vp, rect, pos)
                {
                    self.hover_edge = Some((bid, eidx));
                    self.hover_body_id = Some(bid);
                } else if let Some((bid, fidx)) = pick_surface(&self.doc, &self.cam, rect, pos) {
                    self.hover_body_id = Some(bid);
                    if fidx >= 0 {
                        self.hover_face = Some((bid, fidx as usize));
                    }
                }
            }
            _ => {
                if let Some((bid, _)) = pick_surface(&self.doc, &self.cam, rect, pos) {
                    self.hover_body_id = Some(bid);
                }
            }
        }
    }

    /// Evaluates 3D Marquee Box Selection (`L->R` Window / `R->L` Crossing) according to the active
    /// `SelectMode`: Edges (`2`), Faces (`3`), CVs (`1`), or Bodies (`4`/`5`), supporting `Shift` add.
    pub fn apply_3d_marquee_selection(&mut self, rect: Rect, a: Pos2, b: Pos2, additive: bool) {
        let mode_name = if b.x < a.x { "Crossing" } else { "Window" };
        match self.select_mode {
            SelectMode::Edge => {
                let pref = self
                    .picked_edges
                    .as_ref()
                    .map(|p| p.body_id)
                    .or_else(|| self.selected_ids.first().copied());
                if let Some((bid, mut edges)) =
                    select_edges_in_marquee(&self.doc, &self.last_vp, rect, a, b, pref)
                {
                    if additive
                        && let Some(pe) = &self.picked_edges
                        && pe.body_id == bid
                    {
                        for &ei in &pe.edge_indices {
                            if !edges.contains(&ei) {
                                edges.push(ei);
                            }
                        }
                        edges.sort_unstable();
                    }
                    let count = edges.len();
                    self.selected_ids = vec![bid];
                    self.picked_face = None;
                    self.picked_cv = None;
                    self.picked_edges = Some(PickedEdges {
                        body_id: bid,
                        edge_indices: edges,
                    });
                    self.set_toast(
                        format!("{mode_name} selected {count} edge(s) on #{bid}"),
                        false,
                    );
                } else if !additive {
                    self.picked_edges = None;
                    self.set_toast(format!("{mode_name} selected 0 edges"), false);
                }
            }
            SelectMode::Face => {
                let pref = self
                    .picked_face
                    .as_ref()
                    .map(|p| p.body_id)
                    .or_else(|| self.selected_ids.first().copied());
                if let Some((bid, mut faces)) =
                    select_faces_in_marquee(&self.doc, &self.last_vp, rect, a, b, pref)
                {
                    if additive
                        && let Some(pf) = &self.picked_face
                        && pf.body_id == bid
                    {
                        for fi in pf.all_indices() {
                            if !faces.contains(&fi) {
                                faces.push(fi);
                            }
                        }
                    }
                    if let Some(pf) = PickedFace::from_indices(bid, faces) {
                        let count = pf.len();
                        self.selected_ids = vec![bid];
                        self.picked_edges = None;
                        self.picked_cv = None;
                        self.picked_face = Some(pf);
                        self.set_toast(
                            format!("{mode_name} selected {count} face(s) on #{bid}"),
                            false,
                        );
                    }
                } else if !additive {
                    self.picked_face = None;
                    self.set_toast(format!("{mode_name} selected 0 faces"), false);
                }
            }
            SelectMode::Cv => {
                let pref = self
                    .picked_cv
                    .as_ref()
                    .map(|c| c.body_id)
                    .or_else(|| self.selected_ids.first().copied());
                if let Some((bid, mut cvs)) =
                    select_cvs_in_marquee(&self.doc, &self.last_vp, rect, a, b, pref)
                {
                    if additive
                        && let Some(prev) = &self.picked_cv
                        && prev.body_id == bid
                    {
                        let mut merged = vec![(prev.cv_index, prev.pt)];
                        merged.extend(prev.extra_cvs.iter().copied());
                        for item in cvs {
                            if !merged.iter().any(|(i, _)| *i == item.0) {
                                merged.push(item);
                            }
                        }
                        cvs = merged;
                    }
                    if let Some(pcv) = PickedCv::from_list(bid, cvs) {
                        let count = pcv.len();
                        self.selected_ids = vec![bid];
                        self.picked_face = None;
                        self.picked_edges = None;
                        self.picked_cv = Some(pcv);
                        self.set_toast(
                            format!(
                                "{mode_name} picked {count} points. Drag one of them, or press G"
                            ),
                            false,
                        );
                    }
                } else if !additive {
                    self.picked_cv = None;
                    self.set_toast(format!("{mode_name} picked no points"), false);
                }
            }
            SelectMode::Body | SelectMode::All => {
                let hits = select_bodies_in_marquee(&self.doc, &self.last_vp, rect, a, b);
                if additive {
                    for id in hits {
                        if !self.selected_ids.contains(&id) {
                            self.selected_ids.push(id);
                        }
                    }
                } else {
                    self.selected_ids = hits;
                }
                self.picked_face = None;
                self.picked_edges = None;
                self.picked_cv = None;
                self.set_toast(format!("Selected: {}", self.selected_ids.len()), false);
            }
        }
    }

    pub(crate) fn handle_viewport_click(&mut self, rect: Rect, pos: Pos2, shift: bool) {
        if self.pick_object_for_tool(rect, pos) {
            return;
        }
        if self.select_mode == SelectMode::Cv || self.inner_cv_at(rect, pos).is_some() {
            if let Some((bid, idx, pt)) = self
                .inner_cv_at(rect, pos)
                .or_else(|| self.point_at(rect, pos))
            {
                if shift
                    && let Some(prev) = &mut self.picked_cv
                    && prev.body_id == bid
                {
                    if prev.cv_index == idx {
                        if let Some((ni, np)) = prev.extra_cvs.first().copied() {
                            prev.cv_index = ni;
                            prev.pt = np;
                            prev.extra_cvs.remove(0);
                        } else {
                            self.picked_cv = None;
                        }
                    } else if let Some(p_idx) = prev.extra_cvs.iter().position(|(i, _)| *i == idx) {
                        prev.extra_cvs.remove(p_idx);
                    } else {
                        prev.extra_cvs.push((idx, pt));
                    }
                } else {
                    self.picked_cv = Some(PickedCv::single(bid, idx, pt));
                }
                self.selected_ids = vec![bid];
            } else if !shift {
                // Another object shows its points instead, and nothing shows those of all.
                self.picked_cv = None;
                let hit = pick_curve_body(&self.doc, &self.last_vp, rect, pos)
                    .or_else(|| pick_surface(&self.doc, &self.cam, rect, pos).map(|h| h.0));
                self.selected_ids = hit.into_iter().collect();
            }
            return;
        }
        if matches!(self.select_mode, SelectMode::Edge | SelectMode::All) {
            if let Some((bid, ei)) = pick_edge(&self.doc, &self.cam, &self.last_vp, rect, pos) {
                self.selected_ids = vec![bid];
                match &mut self.picked_edges {
                    Some(pe) if shift && pe.body_id == bid => {
                        match pe.edge_indices.iter().position(|e| *e == ei) {
                            Some(k) => _ = pe.edge_indices.remove(k),
                            None => pe.edge_indices.push(ei),
                        }
                    }
                    _ => {
                        self.picked_face = None;
                        self.picked_cv = None;
                        self.picked_edges = Some(PickedEdges {
                            body_id: bid,
                            edge_indices: vec![ei],
                        });
                    }
                }
                return;
            } else if self.select_mode == SelectMode::Edge {
                self.picked_edges = None;
                return;
            }
        }

        if matches!(self.select_mode, SelectMode::Body | SelectMode::All)
            && let Some(cid) = pick_curve_body(&self.doc, &self.last_vp, rect, pos)
        {
            self.select_body(cid, shift);
            return;
        }

        if let Some((bid, fidx)) = pick_surface(&self.doc, &self.cam, rect, pos) {
            if (self.select_mode == SelectMode::Face
                || (self.select_mode == SelectMode::All && fidx >= 0))
                && fidx >= 0
            {
                let fi = fidx as usize;
                self.selected_ids = vec![bid];
                self.picked_edges = None;
                self.picked_cv = None;
                if shift
                    && let Some(prev) = &mut self.picked_face
                    && prev.body_id == bid
                {
                    if prev.face_index == fi {
                        if let Some(next_fi) = prev.extra_faces.first().copied() {
                            prev.face_index = next_fi;
                            prev.extra_faces.remove(0);
                        } else {
                            self.picked_face = None;
                        }
                    } else if let Some(pos_e) = prev.extra_faces.iter().position(|&x| x == fi) {
                        prev.extra_faces.remove(pos_e);
                    } else {
                        prev.extra_faces.push(fi);
                        prev.extra_faces.sort_unstable();
                    }
                } else {
                    self.picked_face = Some(PickedFace::single(bid, fi));
                }
            } else {
                self.select_body(bid, shift);
            }
        } else {
            self.selected_ids.clear();
            self.picked_face = None;
            self.picked_edges = None;
            self.picked_cv = None;
        }
    }
}
