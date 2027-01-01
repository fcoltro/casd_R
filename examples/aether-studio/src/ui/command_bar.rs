//! The bars in the view: help for the running tool, and actions for the selection.

use eframe::egui::{
    self, Align2, Color32, CornerRadius, CursorIcon, Pos2, Rect, RichText, Sense, Stroke, Vec2,
};

use crate::app::state::{StudioApp, TopPopover};
use crate::app::workbench::ActiveWorkbench;
use crate::selection::gizmo_pick::{GizmoKind, GizmoMode};
use crate::ui::icons::studio::{StudioIcon, paint_studio_icon};
use crate::ui::ribbon::tabs::{HISTORY_BAR_H, TOP_CHROME_H};
use crate::ui::theme::{GOLD, GREEN, ORANGE, RED, StudioTheme, TEAL, ThemeMode, VIOLET, kbd_badge};

impl StudioApp {
    /// Returns true when the floating Contextual Selection Action Bar should appear above the
    /// bottom Viewport Navigation Pill.
    pub fn has_contextual_action_bar(&self) -> bool {
        if self.live_tool().is_some()
            || self.gizmo_drag.is_some()
            || self.measure.active
            || self.pie_open
            || self.palette_open
            || self.marquee_drag.is_some()
            || matches!(
                self.open_popover,
                Some(TopPopover::Shade | TopPopover::Snap)
            )
        {
            return false;
        }
        self.picked_face.is_some()
            || self
                .picked_edges
                .as_ref()
                .is_some_and(|p| !p.edge_indices.is_empty())
            || self.picked_cv.is_some()
            || !self.selected_ids.is_empty()
    }

    /// Top-center Interactive Command Guidance & Quick-Preset Bar (`aether_cmd_guide`).
    /// Gives users multiple effortless ways to control active commands: interactive mouse drag,
    /// 1-click precision preset chips, axis/plane lock chips, Click-to-Place on canvas, and
    /// crisp keycap hints (`Drag · Shift Fine · Tab Type · Enter OK · Esc Cancel`).
    pub fn show_command_assist_bar(&mut self, ctx: &egui::Context) {
        if self.live_tool().is_some()
            || (self.gizmo_drag.is_none()
                && self.create_tool.is_none()
                && !self.measure.active
                && !self.box_select_mode)
        {
            return;
        }

        let theme = self.theme();
        let top_y = TOP_CHROME_H
            + if self.has_viewport_status_pills() {
                34.0
            } else {
                8.0
            };

        let mut cancel_active = false;
        let mut clear_measure_pins = false;

        let preset_chip = |ui: &mut egui::Ui, lbl: &str, active: bool, accent: Color32| -> bool {
            let btn = egui::Button::new(RichText::new(lbl).monospace().strong().size(9.6).color(
                if active {
                    StudioTheme::contrast_ink(accent)
                } else {
                    theme.text
                },
            ))
            .fill(if active { accent } else { theme.control_fill })
            .stroke(Stroke::new(
                1.0,
                if active { accent } else { theme.divider },
            ))
            .corner_radius(CornerRadius::same(4));
            ui.add(btn)
                .on_hover_cursor(CursorIcon::PointingHand)
                .clicked()
        };

        egui::Area::new(egui::Id::unique("aether_cmd_guide"))
            .anchor(Align2::CENTER_TOP, Vec2::new(0.0, top_y))
            .order(egui::Order::Middle)
            .show(ctx, |ui| {
                theme.modal_frame(5).corner_radius(CornerRadius::same(8)).show(ui, |ui| {
                    ui.horizontal(|ui| {
                        ui.spacing_mut().item_spacing.x = 5.0;

                        if let Some(gd) = &self.gizmo_drag {
                            let label = match &gd.handle.kind {
                                GizmoKind::TranslateAxis => format!("DRAG MOVE {}", gd.handle.axis_name),
                                GizmoKind::TranslatePlane { .. } => format!("DRAG PLANE {}", gd.handle.axis_name),
                                GizmoKind::RotateRing { .. } => format!("DRAG ROTATE {}", gd.handle.axis_name),
                                GizmoKind::ScaleAxis => format!("DRAG SCALE {}", gd.handle.axis_name),
                                GizmoKind::ScaleUniform { .. } => "DRAG UNIFORM SCALE".into(),
                                GizmoKind::ExtrudeCurve => "DRAG EXTRUDE CURVE DEPTH".into(),
                                GizmoKind::SectionPlane { .. } => "DRAG SECTION CUTAWAY PLANE".into(),
                            };
                            ui.label(
                                RichText::new(label)
                                    .size(9.8)
                                    .strong()
                                    .color(theme.readable_accent(GOLD)),
                            );
                            kbd_badge(ui, &theme, "Shift", Some(GOLD));
                            ui.label(RichText::new("5× fine step").size(9.6).color(theme.muted));
                            if self.snap.enabled {
                                ui.label(
                                    RichText::new("· 3D Object Snap active")
                                        .size(9.6)
                                        .color(theme.readable_accent(GREEN)),
                                );
                            }
                            ui.label(RichText::new("· Release LMB to commit").size(9.6).color(theme.muted));
                        } else if self.create_tool.is_some() {
                            ui.label(
                                RichText::new("EVALUATE")
                                    .size(9.6)
                                    .strong()
                                    .color(theme.readable_accent(theme.accent)),
                            );
                            if preset_chip(ui, "✕ Esc", false, RED) {
                                cancel_active = true;
                            }
                        } else if self.measure.active {
                            ui.label(
                                RichText::new("3D CALIPER")
                                    .size(9.6)
                                    .strong()
                                    .color(theme.readable_accent(GOLD)),
                            );
                            let prompt = if self.measure.first.is_some() {
                                "Click Point B to pin dimension (snaps VTX / MID / CTR)"
                            } else {
                                "Click Point A on any vertex, edge midpoint, face center, or surface"
                            };
                            ui.label(RichText::new(prompt).size(9.6).color(theme.text));
                            if !self.measure.pinned.is_empty() && preset_chip(ui, "Clear Pins", false, ORANGE) {
                                clear_measure_pins = true;
                            }
                            if preset_chip(ui, "Done [Esc]", false, GREEN) {
                                cancel_active = true;
                            }
                        } else if self.box_select_mode {
                            ui.label(
                                RichText::new("MARQUEE SELECT")
                                    .size(9.6)
                                    .strong()
                                    .color(theme.readable_accent(GREEN)),
                            );
                            ui.label(
                                RichText::new("Drag L→R = Window (Enclosed) · R→L = Crossing (Touched) · Shift = Add")
                                    .size(9.6)
                                    .color(theme.text),
                            );
                            if preset_chip(ui, "Done [Esc]", false, GREEN) {
                                cancel_active = true;
                            }
                        }
                    });
                });
            });

        if clear_measure_pins {
            self.measure.pinned.clear();
            self.measure.first = None;
        }
        if cancel_active {
            self.handle_escape_cascade();
        }
    }

    /// Floating Contextual Selection Action Bar (`aether_ctx_action_bar`) cleanly docked above
    /// the bottom Viewport Nav Bar whenever geometry is selected (Face, Edge(s), Body, 2 Bodies,
    /// Curve(s), or CV). Makes every relevant next-step CAD command 1-click discoverable!
    pub fn show_contextual_action_bar(&mut self, ctx: &egui::Context) {
        if !self.has_contextual_action_bar() {
            return;
        }
        let theme = self.theme();
        let is_dark = theme.mode == ThemeMode::Dark;
        let compact = ctx.content_rect().width() < 1100.0;

        let mut act: Option<&'static str> = None;
        let mut open_more_at: Option<Pos2> = None;
        let mut run_insp_dist = false;
        let mut set_gizmo: Option<GizmoMode> = None;

        let ctx_btn =
            |ui: &mut egui::Ui, icon: StudioIcon, label: &str, kbd: &str, tip: &str| -> bool {
                let (rect, resp) = ui.allocate_exact_size(
                    Vec2::new(
                        if compact {
                            (label.len() as f32 * 5.8 + 26.0).clamp(48.0, 96.0)
                        } else {
                            (label.len() as f32 * 6.0 + if kbd.is_empty() { 30.0 } else { 44.0 })
                                .clamp(56.0, 126.0)
                        },
                        24.0,
                    ),
                    Sense::click(),
                );
                let hov = resp.hovered();
                if hov {
                    ui.painter()
                        .rect_filled(rect, CornerRadius::same(5), theme.control_hover_fill);
                    ui.painter().rect_stroke(
                        rect,
                        CornerRadius::same(5),
                        Stroke::new(1.0, theme.divider),
                        egui::StrokeKind::Inside,
                    );
                }
                let icon_r = Rect::from_min_size(
                    Pos2::new(rect.left() + 4.0, rect.center().y - 7.5),
                    Vec2::splat(15.0),
                );
                paint_studio_icon(ui, icon_r, icon, None, is_dark, Color32::WHITE);
                ui.painter().text(
                    Pos2::new(icon_r.right() + 4.0, rect.center().y),
                    Align2::LEFT_CENTER,
                    label,
                    egui::FontId::proportional(10.0),
                    theme.text,
                );
                if !compact && !kbd.is_empty() {
                    ui.painter().text(
                        Pos2::new(rect.right() - 5.0, rect.center().y),
                        Align2::RIGHT_CENTER,
                        kbd,
                        egui::FontId::monospace(8.6),
                        theme.muted,
                    );
                }
                resp.on_hover_cursor(CursorIcon::PointingHand)
                    .on_hover_text(tip)
                    .clicked()
            };

        let sel_curves = self.selected_curve_ids();

        egui::Area::new(egui::Id::unique("aether_ctx_action_bar"))
            .anchor(Align2::CENTER_BOTTOM, Vec2::new(0.0, -(HISTORY_BAR_H + 42.0)))
            .order(egui::Order::Middle)
            .show(ctx, |ui| {
                theme.panel_frame(4).corner_radius(CornerRadius::same(9)).show(ui, |ui| {
                    ui.horizontal(|ui| {
                        ui.spacing_mut().item_spacing.x = 3.0;

                        let badge = |ui: &mut egui::Ui, txt: &str, col: Color32| {
                            let (dr, _) = ui.allocate_exact_size(Vec2::new(8.0, 14.0), Sense::hover());
                            ui.painter().circle_filled(dr.center(), 3.2, col);
                            ui.label(
                                RichText::new(txt)
                                    .size(9.6)
                                    .strong()
                                    .color(theme.readable_accent(col)),
                            );
                            let (dv, _) = ui.allocate_exact_size(Vec2::new(4.0, 16.0), Sense::hover());
                            ui.painter().line_segment(
                                [Pos2::new(dv.center().x, dv.top()), Pos2::new(dv.center().x, dv.bottom())],
                                Stroke::new(1.0, theme.divider),
                            );
                        };

                        if let Some(pf) = &self.picked_face {
                            let f_badge = if pf.len() == 1 {
                                format!("FACE #{}", pf.face_index)
                            } else {
                                format!("{} FACES", pf.len())
                            };
                            badge(ui, &f_badge, ORANGE);
                            if ctx_btn(ui, StudioIcon::FlatCPlane, "CPlane", "␣", "Align temporary Construction Plane to this Face (Space)") { act = Some("cplane"); }
                            if ctx_btn(ui, StudioIcon::Fillet, "Edges", "^2", "Select boundary edges of this Face (Ctrl+2)") { act = Some("conv_edge"); }
                        } else if let Some(pe) = &self.picked_edges
                            && !pe.edge_indices.is_empty()
                        {
                            let lbl = if pe.edge_indices.len() == 1 {
                                format!("EDGE #{}", pe.edge_indices[0])
                            } else {
                                format!("{} EDGES", pe.edge_indices.len())
                            };
                            badge(ui, &lbl, GOLD);
                            if ctx_btn(ui, StudioIcon::Spline, "Extract", "", "Extract selected edges as a standalone 3D Curve") { act = Some("extract_edge_curve"); }
                            if ctx_btn(ui, StudioIcon::Box, "Body", "^4", "Select the whole object (Ctrl+4)") { act = Some("conv_body"); }
                        } else if let Some(cv) = &self.picked_cv {
                            let cv_badge = if cv.len() == 1 {
                                format!("CV #{}", cv.cv_index)
                            } else {
                                format!("{} CVs", cv.len())
                            };
                            badge(ui, &cv_badge, VIOLET);
                            if ctx_btn(ui, StudioIcon::Move, "Drag CV", "G", "Live 3D Control Vertex Drag (G)") { act = Some("move"); }
                            if ctx_btn(ui, StudioIcon::Box, "Parent Body", "4", "Switch to Body selection mode (4)") { act = Some("mode_body"); }
                        } else if !sel_curves.is_empty() && sel_curves.len() == self.selected_ids.len() {
                            if sel_curves.len() >= 2 {
                                badge(ui, &format!("{} CURVES", sel_curves.len()), TEAL);
                                if ctx_btn(ui, StudioIcon::Loft, "Loft", "L", "Loft smooth NURBS skin across selected curves (L)") { act = Some("loft"); }
                                if ctx_btn(ui, StudioIcon::Sweep, "Sweep", "⇧P", "Sweep profile curve along rail curve (Shift+P)") { act = Some("sweep"); }
                                if ctx_btn(ui, StudioIcon::G2Fillet, "Bridge", "", "Bridge selected curves with smooth G2 blend") { act = Some("bridge_curves"); }
                                if ctx_btn(ui, StudioIcon::Spline, "Join", "", "Join selected curves into a composite curve") { act = Some("join_curves"); }
                                if ctx_btn(ui, StudioIcon::Move, "Move", "G", "Move selected curves (G)") { act = Some("move"); }
                            } else {
                                badge(ui, "CURVE", TEAL);
                                if ctx_btn(ui, StudioIcon::Extrude, "Extrude", "E", "Extrude this curve into a surface (E)") { act = Some("extrude_curve"); }
                                if ctx_btn(ui, StudioIcon::Sweep, "Pipe", "P", "Sweep circular Pipe tube along Curve (P)") { act = Some("pipe"); }
                                if ctx_btn(ui, StudioIcon::CurveOffset, "Offset", "O", "Offset 3D Curve (O)") { act = Some("offset_curve"); }
                                if ctx_btn(ui, StudioIcon::Revolve, "Revolve", "", "Revolve Curve around Z axis") { act = Some("revolve_curve"); }
                                if ctx_btn(ui, StudioIcon::CurvatureComb, "Edit CVs", "1", "Edit NURBS Control Vertices (1)") { act = Some("mode_cv"); }
                            if self.changes_inside(&self.selected_ids)
                                && ctx_btn(ui, StudioIcon::Box, "Take Out", "⇧D", "Put a copy of this curve into the scene (Shift+D)")
                            {
                                act = Some("duplicate");
                            }
                            }
                        } else if self.selected_ids.len() == 2 {
                            badge(ui, "2 BODIES", ORANGE);
                            if ctx_btn(ui, StudioIcon::MeasureDist, "Distance", "", "Compute exact shortest 3D distance between both bodies") { run_insp_dist = true; }
                            if ctx_btn(ui, StudioIcon::Move, "Move", "G", "Move both selected bodies (G)") { act = Some("move"); }
                        } else if self.selected_ids.len() > 2 {
                            badge(ui, &format!("{} BODIES", self.selected_ids.len()), theme.accent);
                            if ctx_btn(ui, StudioIcon::Move, "Move", "G", "Move selected bodies (G)") { act = Some("move"); }
                            if ctx_btn(ui, StudioIcon::Rotate, "Rotate", "R", "Rotate selected bodies (R)") { act = Some("rotate"); }
                            if ctx_btn(ui, StudioIcon::Scale, "Scale", "S", "Scale selected bodies (S)") { act = Some("scale"); }
                            if ctx_btn(ui, StudioIcon::Group, "Group", "^G", "Group selected bodies in Outliner (Ctrl+G)") { act = Some("group"); }
                            if ctx_btn(ui, StudioIcon::Box, "Duplicate", "⇧D", "Duplicate selected bodies (Shift+D)") { act = Some("duplicate"); }
                        } else if let Some(&bid) = self.selected_ids.first() {
                            let bname = self
                                .doc
                                .bodies
                                .iter()
                                .find(|b| b.id == bid)
                                .map(|b| b.name.as_str())
                                .unwrap_or("BODY");
                            let short_name: String = bname.chars().take(12).collect();
                            badge(ui, &short_name.to_uppercase(), theme.accent);

                            // Compact Inline 3D Gizmo Mode Switcher right on the contextual bar!
                            for gm in [
                                GizmoMode::Universal,
                                GizmoMode::Translate,
                                GizmoMode::Rotate,
                                GizmoMode::Scale,
                            ] {
                                let on = self.gizmo_mode == gm;
                                let gbtn = egui::Button::new(
                                    RichText::new(gm.short_label())
                                        .size(9.2)
                                        .strong()
                                        .color(if on { theme.accent_ink } else { theme.muted }),
                                )
                                .fill(if on { theme.accent } else { theme.control_fill })
                                .stroke(Stroke::new(1.0, if on { theme.accent } else { theme.divider }))
                                .corner_radius(CornerRadius::same(4));
                                if ui
                                    .add_sized(Vec2::new(32.0, 21.0), gbtn)
                                    .on_hover_cursor(CursorIcon::PointingHand)
                                    .on_hover_text(format!("3D Viewport Gizmo: {} (drag handles directly or click to type)", gm.label()))
                                    .clicked()
                                {
                                    set_gizmo = Some(gm);
                                }
                            }
                            let (dv, _) = ui.allocate_exact_size(Vec2::new(4.0, 16.0), Sense::hover());
                            ui.painter().line_segment(
                                [Pos2::new(dv.center().x, dv.top()), Pos2::new(dv.center().x, dv.bottom())],
                                Stroke::new(1.0, theme.divider),
                            );

                            if self.doc.follows(bid).is_some() {
                                badge(ui, "LIVE", TEAL);
                                if ctx_btn(ui, StudioIcon::ContinuityCheck, "Apply", "", "Keep this shape and stop following the surfaces it was made from, so that it can be changed by hand") {
                                    act = Some("apply_shape");
                                }
                            }
                            if ctx_btn(ui, StudioIcon::Move, "Move", "G", "Interactive Move (G)") { act = Some("move"); }
                            if ctx_btn(ui, StudioIcon::Rotate, "Rotate", "R", "Interactive Rotate (R)") { act = Some("rotate"); }
                            if ctx_btn(ui, StudioIcon::Scale, "Scale", "S", "Interactive Scale (S)") { act = Some("scale"); }
                            if ctx_btn(ui, StudioIcon::Mirror, "Mirror", "Alt+X", "Mirror across symmetry plane (Alt+X)") { act = Some("tool_mirror"); }
                            if !compact && ctx_btn(ui, StudioIcon::Array, "Pattern", "", "Linear / Radial Pattern Array") { act = Some("tool_array"); }
                            if !compact && ctx_btn(ui, StudioIcon::Box, "Dup", "⇧D", "Duplicate Body (Shift+D)") { act = Some("duplicate"); }
                        }

                        // Trailing "More ⋯" button opening full selection context menu right above!
                        let more_btn = egui::Button::new(
                            RichText::new("⋯").strong().size(11.0).color(theme.muted),
                        )
                        .fill(Color32::TRANSPARENT)
                        .stroke(Stroke::new(1.0, theme.divider))
                        .corner_radius(CornerRadius::same(4));
                        let mresp = ui
                            .add_sized(Vec2::new(24.0, 22.0), more_btn)
                            .on_hover_cursor(CursorIcon::PointingHand)
                            .on_hover_text("More context actions (Right-Click anywhere in viewport)");
                        if mresp.clicked() {
                            open_more_at = Some(Pos2::new(mresp.rect.center().x - 100.0, mresp.rect.top() - 256.0));
                        }
                    });
                });
            });

        if let Some(gm) = set_gizmo {
            self.gizmo_mode = gm;
        }
        if run_insp_dist {
            self.set_workbench(ActiveWorkbench::Inspect);
            self.exec_workbench_ribbon_op("insp_dist");
        }
        if let Some(p) = open_more_at {
            self.open_popover = None;
            self.open_ribbon_group = None;
            self.context_menu_pos = Some(p);
            self.context_menu_opened_this_frame = true;
        }
        if let Some(a) = act {
            self.run_action(a);
        }
    }
}
