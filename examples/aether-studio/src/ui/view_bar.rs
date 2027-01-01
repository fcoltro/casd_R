//! The bar with the settings of the view, and the menu of the right mouse button.

use eframe::egui::{
    self, Align2, Color32, CornerRadius, CursorIcon, Pos2, RichText, Sense, Stroke, Vec2,
};

use crate::app::state::{OutlinerTab, StudioApp, TopPopover};
use crate::app::workbench::ActiveWorkbench;
use crate::selection::state::SelectMode;
use crate::tools::reopen::{can_reopen, step_title};
use crate::ui::icons::studio::StudioIcon;
use crate::ui::ribbon::bar::CURVE_TOOLS;
use crate::ui::ribbon::tabs::{HISTORY_BAR_H, TOP_CHROME_H, dropdown_cmd_row, flat_svg_btn};
use crate::ui::theme::{
    ACCENT, GOLD, GREEN, ORANGE, RED, StudioTheme, TEAL, ThemeMode, VIOLET, hairline,
};
use crate::ui::timeline::icon_for_history_op;

impl StudioApp {
    /// Renders the Floating Bottom-Center Viewport Navigation Bar:
    /// morphs seamlessly into the Live Modal Prompt Strip while an interactive modal (`G/R/S/B/E/O/P`)
    /// is running, otherwise displays compact Selection Modes (`1–5`) + flat monochrome SVG nav icons.
    pub fn show_viewport_nav_bar(&mut self, ctx: &egui::Context) {
        let theme = self.theme();
        let is_dark = theme.mode == ThemeMode::Dark;

        // Rep Type floating legend when shader_mode == 6
        if self.shader_mode == 6 {
            egui::Area::new(egui::Id::unique("aether_rep_legend"))
                .anchor(
                    Align2::LEFT_BOTTOM,
                    Vec2::new(12.0, -(HISTORY_BAR_H + 12.0)),
                )
                .show(ctx, |ui| {
                    theme.modal_frame(8).show(ui, |ui| {
                        crate::ui::theme::section_header(ui, "Viewport: Rep Type", None);
                        let rows = [
                            (TEAL, "CURVE · 3D", "NURBS Curve"),
                            (VIOLET, "NURBS / xNURBS", "Parametric Sheet"),
                            (RED, "POLY MESH", "Triangle Mesh"),
                        ];
                        for (col, k, v) in rows {
                            ui.horizontal(|ui| {
                                let (sw, _) =
                                    ui.allocate_exact_size(Vec2::splat(9.0), Sense::hover());
                                ui.painter().rect_filled(sw, CornerRadius::same(2), col);
                                ui.label(RichText::new(k).strong().size(10.0).color(theme.text));
                                ui.label(RichText::new(v).size(9.5).color(theme.muted));
                            });
                        }
                    });
                });
        }

        // Subtle auto-fading status toast cleanly above the Viewport Nav Pill & Contextual Bar
        // (automatically hidden while Shade or Snap popovers are open so they never collide)
        let toast_alpha = self.toast_opacity();
        let mut dismiss_toast = false;
        let toast_bottom_offset = if self.has_contextual_action_bar() {
            HISTORY_BAR_H + 80.0
        } else {
            HISTORY_BAR_H + 48.0
        };
        if !self.toast.is_empty()
            && toast_alpha > 0.02
            && !matches!(
                self.open_popover,
                Some(TopPopover::Shade | TopPopover::Snap)
            )
        {
            egui::Area::new(egui::Id::unique("aether_toast"))
                .anchor(Align2::CENTER_BOTTOM, Vec2::new(0.0, -toast_bottom_offset))
                .interactable(self.toast_err)
                .show(ctx, |ui| {
                    let frame = if self.toast_err {
                        theme
                            .panel_frame(5)
                            .fill(
                                match theme.mode {
                                    ThemeMode::Dark => {
                                        Color32::from_rgba_unmultiplied(54, 18, 24, 240)
                                    }
                                    ThemeMode::Light => {
                                        Color32::from_rgba_unmultiplied(254, 236, 238, 246)
                                    }
                                }
                                .gamma_multiply(toast_alpha),
                            )
                            .stroke(Stroke::new(1.0, RED.gamma_multiply(toast_alpha)))
                    } else {
                        theme
                            .panel_frame(5)
                            .fill(theme.panel_bg.gamma_multiply(toast_alpha))
                            .stroke(Stroke::new(1.0, theme.border.gamma_multiply(toast_alpha)))
                    };
                    frame.show(ui, |ui| {
                        ui.set_max_width(540.0);
                        ui.horizontal(|ui| {
                            let dot_col = if self.toast_err {
                                RED
                            } else {
                                theme.readable_accent(GREEN)
                            }
                            .gamma_multiply(toast_alpha);
                            let (dot_r, _) =
                                ui.allocate_exact_size(Vec2::new(8.0, 12.0), Sense::hover());
                            ui.painter().circle_filled(dot_r.center(), 3.2, dot_col);
                            let msg_col = if self.toast_err {
                                match theme.mode {
                                    ThemeMode::Dark => Color32::from_rgb(254, 202, 202),
                                    ThemeMode::Light => Color32::from_rgb(153, 27, 27),
                                }
                            } else {
                                theme.text
                            }
                            .gamma_multiply(toast_alpha);
                            ui.add(
                                egui::Label::new(
                                    RichText::new(&self.toast).size(10.4).color(msg_col),
                                )
                                .wrap(),
                            );
                            if self.toast_err
                                && ui
                                    .add(
                                        egui::Label::new(
                                            RichText::new("×").size(11.5).strong().color(msg_col),
                                        )
                                        .sense(Sense::click()),
                                    )
                                    .on_hover_cursor(CursorIcon::PointingHand)
                                    .on_hover_text("Dismiss alert")
                                    .clicked()
                            {
                                dismiss_toast = true;
                            }
                        });
                    });
                });
        }
        if dismiss_toast {
            self.toast.clear();
            self.toast_err = false;
            self.toast_until = None;
        }

        // Floating Bottom-Center Viewport Nav Pill
        let compact_nav = ctx.content_rect().width() < 1180.0;
        egui::Area::new(egui::Id::unique("aether_vp_nav_pill"))
            .anchor(Align2::CENTER_BOTTOM, Vec2::new(0.0, -(HISTORY_BAR_H + 6.0)))
            .show(ctx, |ui| {
                let frame = theme.panel_frame(4).corner_radius(CornerRadius::same(10));
                frame.show(ui, |ui| {
                    ui.horizontal(|ui| {
                        ui.spacing_mut().item_spacing.x = 4.0;

                        // Responsive Selection Mode Segmented Pills (`1 CV`..`5 All`, compact `1`..`5` on <1180px)
                        let modes = [
                            (SelectMode::Cv,   "1 CV",   "1", VIOLET, "Control Vertex Mode (1) — Select CV + G to drag live in 3D"),
                            (SelectMode::Edge, "2 Edge", "2", GOLD,   "Edge Mode (2) — Edges become curves, or blend between them"),
                            (SelectMode::Face, "3 Face", "3", ORANGE, "Face Mode (3) — Fillet (B), CPlane (Space)"),
                            (SelectMode::Body, "4 Body", "4", ACCENT, "Body Mode (4) — Move (G), Rotate (R), Scale (S)"),
                            (SelectMode::All,  "5 All",  "5", GREEN,  "Smart All Mode (5) — Auto-picks Edges, Curves, Faces & Bodies"),
                        ];
                        for (mode, lbl_full, lbl_short, col, tip) in modes {
                            let active = self.select_mode == mode;
                            let lbl = if compact_nav { lbl_short } else { lbl_full };
                            let pill_w = if compact_nav { 26.0 } else { 48.0 };
                            let btn = egui::Button::new(
                                RichText::new(lbl)
                                    .size(10.0)
                                    .strong()
                                    .color(if active { StudioTheme::contrast_ink(col) } else { theme.muted }),
                            )
                            .fill(if active { col } else { Color32::TRANSPARENT })
                            .stroke(Stroke::new(
                                1.0,
                                if active { col } else { Color32::TRANSPARENT },
                            ))
                            .corner_radius(CornerRadius::same(6));
                            if ui
                                .add_sized(Vec2::new(pill_w, 24.0), btn)
                                .on_hover_cursor(CursorIcon::PointingHand)
                                .on_hover_text(tip)
                                .clicked()
                            {
                                self.set_select_mode(mode);
                            }
                        }

                        let box_btn = egui::Button::new(
                            RichText::new("Box")
                                .size(10.0)
                                .strong()
                                .color(if self.box_select_mode { StudioTheme::contrast_ink(GREEN) } else { theme.muted }),
                        )
                        .fill(if self.box_select_mode { GREEN } else { Color32::TRANSPARENT })
                        .stroke(Stroke::new(
                            1.0,
                            if self.box_select_mode { GREEN } else { Color32::TRANSPARENT },
                        ))
                        .corner_radius(CornerRadius::same(6));
                        if ui
                            .add_sized(Vec2::new(if compact_nav { 30.0 } else { 36.0 }, 24.0), box_btn)
                            .on_hover_cursor(CursorIcon::PointingHand)
                            .on_hover_text("Lock Marquee Box Select (V) — LMB Drag already box-selects off gizmos (L→R Window / R→L Crossing); MMB Drag orbits")
                            .clicked()
                        {
                            self.run_action("box_select");
                        }

                        // Hairline separator
                        let (dv, _) = ui.allocate_exact_size(Vec2::new(6.0, 18.0), Sense::hover());
                        ui.painter().line_segment(
                            [Pos2::new(dv.center().x, dv.top()), Pos2::new(dv.center().x, dv.bottom())],
                            Stroke::new(1.0, theme.divider),
                        );

                        // Flat monochrome HiDPI viewport navigation & display icons
                        if flat_svg_btn(
                            ui,
                            StudioIcon::FlatHome,
                            24.0,
                            false,
                            is_dark,
                            theme.accent,
                            "Isometric Home View",
                        )
                        .clicked()
                        {
                            self.cam.snap_view_animated("iso");
                            self.cam.frame_scene_animated(&self.doc, &self.selected_ids);
                        }
                        if flat_svg_btn(
                            ui,
                            StudioIcon::FlatFit,
                            24.0,
                            false,
                            is_dark,
                            theme.accent,
                            "Fit Scene / Selection (/)",
                        )
                        .clicked()
                        {
                            self.cam.frame_scene_animated(&self.doc, &self.selected_ids);
                        }
                        if flat_svg_btn(
                            ui,
                            StudioIcon::FlatOrtho,
                            24.0,
                            self.cam.ortho,
                            is_dark,
                            theme.accent,
                            if self.cam.ortho {
                                "Camera: Orthographic (click for Perspective)"
                            } else {
                                "Camera: Perspective (click for Orthographic)"
                            },
                        )
                        .clicked()
                        {
                            self.run_action("toggle_ortho");
                        }
                        let shade_open = self.open_popover == Some(TopPopover::Shade);
                        if flat_svg_btn(
                            ui,
                            StudioIcon::FlatDisplay,
                            24.0,
                            shade_open || self.shader_mode != 0 || self.section_axis != 0,
                            is_dark,
                            theme.accent,
                            "Display, Shading, MatCaps, Curvature & Section Plane",
                        )
                        .clicked()
                        {
                            self.open_popover = if shade_open { None } else { Some(TopPopover::Shade) };
                            if self.open_popover.is_some() {
                                self.open_ribbon_group = None;
                                self.context_menu_pos = None;
                                self.popover_opened_this_frame = true;
                            }
                        }
                        if flat_svg_btn(
                            ui,
                            StudioIcon::FlatWireframe,
                            24.0,
                            self.show_wire,
                            is_dark,
                            GOLD,
                            "Toggle Triangle Wireframe Overlay (W)",
                        )
                        .clicked()
                        {
                            self.run_action("toggle_wire");
                        }
                        if flat_svg_btn(
                            ui,
                            StudioIcon::MeasureDist,
                            24.0,
                            self.measure.active,
                            is_dark,
                            GOLD,
                            "3D Point-to-Point Caliper Measure (M)",
                        )
                        .clicked()
                        {
                            self.run_action("measure");
                        }
                        let snap_open = self.open_popover == Some(TopPopover::Snap);
                        let snap_lbl = if compact_nav {
                            if self.snap.enabled { "Snap" } else { "Free" }.to_string()
                        } else {
                            self.snap.short_label(self.eng.unit)
                        };
                        let snap_col = if self.snap.enabled { GREEN } else { theme.muted };
                        let snap_btn = egui::Button::new(
                            RichText::new(snap_lbl)
                                .size(9.8)
                                .strong()
                                .color(if snap_open || self.snap.enabled {
                                    StudioTheme::contrast_ink(if snap_open { theme.accent } else { GREEN })
                                } else {
                                    theme.muted
                                }),
                        )
                        .fill(if snap_open {
                            theme.accent
                        } else if self.snap.enabled {
                            Color32::from_rgba_unmultiplied(snap_col.r(), snap_col.g(), snap_col.b(), 215)
                        } else {
                            Color32::TRANSPARENT
                        })
                        .stroke(Stroke::new(
                            1.0,
                            if snap_open {
                                theme.accent
                            } else if self.snap.enabled {
                                GREEN
                            } else {
                                theme.divider
                            },
                        ))
                        .corner_radius(CornerRadius::same(6));
                        if ui
                            .add_sized(Vec2::new(if compact_nav { 40.0 } else { 76.0 }, 24.0), snap_btn)
                            .on_hover_cursor(CursorIcon::PointingHand)
                            .on_hover_text("3D Object Snaps (Vertex/Midpoint/Center/Grid) & 3D Gizmo Mode (N to quick-toggle)")
                            .clicked()
                        {
                            self.open_popover = if snap_open { None } else { Some(TopPopover::Snap) };
                            if self.open_popover.is_some() {
                                self.open_ribbon_group = None;
                                self.context_menu_pos = None;
                                self.popover_opened_this_frame = true;
                            }
                        }
                        if flat_svg_btn(
                            ui,
                            StudioIcon::FlatCPlane,
                            24.0,
                            self.cplane.is_some(),
                            is_dark,
                            TEAL,
                            "Align / Clear Temporary Construction Plane (Space)",
                        )
                        .clicked()
                        {
                            self.toggle_construction_plane();
                        }
                        if flat_svg_btn(
                            ui,
                            StudioIcon::FlatPie,
                            24.0,
                            self.pie_open,
                            is_dark,
                            theme.accent,
                            "Open Context-Aware Radial Pie Menu (Shift+Q)",
                        )
                        .clicked()
                        {
                            self.pie_open = true;
                            self.pie_center = ctx.content_rect().center();
                        }
                    });
                });
            });
    }

    /// Renders a Right-Click 3D Viewport / Browser Context Menu tailored to
    /// the current selection (Edges, Face, 2 Bodies, Single Body, or Empty Canvas).
    pub fn show_viewport_context_menu(&mut self, ctx: &egui::Context) {
        let Some(anchor_pos) = self.context_menu_pos else {
            return;
        };
        if ctx.input(|i| i.key_pressed(egui::Key::Escape)) {
            self.context_menu_pos = None;
            return;
        }
        let theme = self.theme();
        let screen = ctx.content_rect();
        let menu_w = 232.0;
        let menu_h_est = if self.selected_ids.len() == 1 {
            440.0
        } else {
            250.0
        };
        let pos = Pos2::new(
            anchor_pos.x.clamp(
                screen.left() + 8.0,
                (screen.right() - menu_w - 8.0).max(8.0),
            ),
            anchor_pos.y.clamp(
                screen.top() + TOP_CHROME_H + 4.0,
                (screen.bottom() - menu_h_est - HISTORY_BAR_H).max(40.0),
            ),
        );

        let mut act: Option<&'static str> = None;
        let mut rename_id: Option<u64> = None;
        let mut reopen: Option<u64> = None;
        let mut open_shade = false;
        let mut open_snap = false;
        let mut close_now = false;

        let area_resp = egui::Area::new(egui::Id::unique("aether_vp_ctx_menu"))
            .fixed_pos(pos)
            .order(egui::Order::Foreground)
            .show(ctx, |ui| {
                theme.modal_frame(6).show(ui, |ui| {
                    ui.set_width(menu_w);
                    if self
                        .picked_edges
                        .as_ref()
                        .is_some_and(|p| !p.edge_indices.is_empty())
                    {
                        ui.label(
                            RichText::new("EDGE ACTIONS")
                                .size(9.2)
                                .strong()
                                .color(theme.readable_accent(GOLD)),
                        );
                        hairline(ui, &theme);
                        if dropdown_cmd_row(
                            ui,
                            &theme,
                            StudioIcon::Spline,
                            "Extract Edge -> 3D Curve",
                            "",
                        ) {
                            act = Some("extract_edge_curve");
                        }
                        hairline(ui, &theme);
                        if dropdown_cmd_row(ui, &theme, StudioIcon::Box, "Select Parent Body", "^4")
                        {
                            act = Some("conv_body");
                        }
                    } else if self.picked_face.is_some() {
                        ui.label(
                            RichText::new("FACE ACTIONS")
                                .size(9.2)
                                .strong()
                                .color(theme.readable_accent(ORANGE)),
                        );
                        hairline(ui, &theme);
                        if dropdown_cmd_row(
                            ui,
                            &theme,
                            StudioIcon::FlatCPlane,
                            "Align Construction Plane",
                            "␣",
                        ) {
                            act = Some("cplane");
                        }
                        hairline(ui, &theme);
                        if dropdown_cmd_row(
                            ui,
                            &theme,
                            StudioIcon::Fillet,
                            "Select Boundary Edges",
                            "^2",
                        ) {
                            act = Some("conv_edge");
                        }
                    } else if self.selected_ids.len() == 2 {
                        ui.label(
                            RichText::new("PAIR ACTIONS")
                                .size(9.2)
                                .strong()
                                .color(theme.readable_accent(ORANGE)),
                        );
                        hairline(ui, &theme);
                        if dropdown_cmd_row(
                            ui,
                            &theme,
                            StudioIcon::MeasureDist,
                            "Measure Shortest Distance",
                            "",
                        ) {
                            self.set_workbench(ActiveWorkbench::Inspect);
                            self.exec_workbench_ribbon_op("insp_dist");
                            close_now = true;
                        }
                        hairline(ui, &theme);
                        if dropdown_cmd_row(ui, &theme, StudioIcon::FlatFit, "Fit Selection", "/") {
                            self.cam.frame_scene_animated(&self.doc, &self.selected_ids);
                            close_now = true;
                        }
                    } else if !self.selected_ids.is_empty() {
                        let first_id = self.selected_ids[0];
                        ui.label(
                            RichText::new("BODY ACTIONS")
                                .size(9.2)
                                .strong()
                                .color(theme.readable_accent(theme.accent)),
                        );
                        hairline(ui, &theme);
                        if dropdown_cmd_row(ui, &theme, StudioIcon::Move, "Move / Translate", "G") {
                            act = Some("move");
                        }
                        if dropdown_cmd_row(ui, &theme, StudioIcon::Rotate, "Rotate", "R") {
                            act = Some("rotate");
                        }
                        if dropdown_cmd_row(ui, &theme, StudioIcon::Scale, "Scale", "S") {
                            act = Some("scale");
                        }
                        if dropdown_cmd_row(
                            ui,
                            &theme,
                            StudioIcon::Mirror,
                            "Mirror Across Plane",
                            "Alt+X",
                        ) {
                            act = Some("tool_mirror");
                        }
                        hairline(ui, &theme);
                        // The steps that built this body, as far as they have a dialog.
                        let nodes = self.doc.nodes_of(first_id);
                        let steps = nodes
                            .iter()
                            .enumerate()
                            .rev()
                            .map(|(n, node)| (n + 1, &self.doc.features[node.index]));
                        let steps: Vec<_> = steps.filter(|(_, f)| can_reopen(f)).take(4).collect();
                        if !steps.is_empty() {
                            ui.label(
                                RichText::new("NODES")
                                    .size(9.2)
                                    .strong()
                                    .color(theme.readable_accent(TEAL)),
                            );
                            for (n, f) in steps {
                                let text = format!("{n} · {}", step_title(f));
                                if dropdown_cmd_row(
                                    ui,
                                    &theme,
                                    icon_for_history_op(&f.op),
                                    &text,
                                    "",
                                ) {
                                    reopen = Some(f.id);
                                }
                            }
                        }
                        if !nodes.is_empty() {
                            if dropdown_cmd_row(
                                ui,
                                &theme,
                                StudioIcon::FlatDisplay,
                                "All Nodes...",
                                "",
                            ) {
                                self.ol_tab = OutlinerTab::Features;
                                self.ol_collapsed = false;
                                close_now = true;
                            }
                            hairline(ui, &theme);
                        }
                        if dropdown_cmd_row(ui, &theme, StudioIcon::FormulaFx, "Rename Body", "F2")
                        {
                            rename_id = Some(first_id);
                        }
                        if dropdown_cmd_row(
                            ui,
                            &theme,
                            StudioIcon::Box,
                            if self.changes_inside(&self.selected_ids) {
                                "Take Out"
                            } else {
                                "Duplicate"
                            },
                            "⇧D",
                        ) {
                            act = Some("duplicate");
                        }
                        if dropdown_cmd_row(
                            ui,
                            &theme,
                            StudioIcon::FlatDisplay,
                            "Isolate Selected",
                            ".",
                        ) {
                            act = Some("isolate");
                        }
                        if dropdown_cmd_row(
                            ui,
                            &theme,
                            StudioIcon::FlatCPlane,
                            "3D Snaps & Gizmo...",
                            "N",
                        ) {
                            open_snap = true;
                        }
                        if dropdown_cmd_row(ui, &theme, StudioIcon::FlatFit, "Fit Selection", "/") {
                            self.cam.frame_scene_animated(&self.doc, &self.selected_ids);
                            close_now = true;
                        }
                        if dropdown_cmd_row(ui, &theme, StudioIcon::Delete, "Delete Selected", "X")
                        {
                            act = Some("delete");
                        }
                    } else {
                        ui.label(
                            RichText::new("VIEWPORT ACTIONS")
                                .size(9.2)
                                .strong()
                                .color(theme.readable_accent(theme.accent)),
                        );
                        hairline(ui, &theme);
                        for (icon, label, action, _) in CURVE_TOOLS.iter().take(7) {
                            if dropdown_cmd_row(ui, &theme, *icon, label, "") {
                                act = Some(action);
                            }
                        }
                        if dropdown_cmd_row(ui, &theme, StudioIcon::Box, "Box", "") {
                            act = Some("tool_box");
                        }
                        if dropdown_cmd_row(ui, &theme, StudioIcon::Cylinder, "Cylinder", "") {
                            act = Some("tool_cyl");
                        }
                        if dropdown_cmd_row(ui, &theme, StudioIcon::Sphere, "Sphere", "") {
                            act = Some("tool_sph");
                        }
                        hairline(ui, &theme);
                        if dropdown_cmd_row(
                            ui,
                            &theme,
                            StudioIcon::MeasureDist,
                            "3D Caliper Measure",
                            "M",
                        ) {
                            act = Some("measure");
                        }
                        if dropdown_cmd_row(
                            ui,
                            &theme,
                            StudioIcon::FlatCPlane,
                            "3D Snaps & Gizmo...",
                            "N",
                        ) {
                            open_snap = true;
                        }
                        if dropdown_cmd_row(
                            ui,
                            &theme,
                            StudioIcon::FlatFit,
                            "Fit Entire Scene",
                            "/",
                        ) {
                            self.cam.frame_scene_animated(&self.doc, &[]);
                            close_now = true;
                        }
                        if dropdown_cmd_row(
                            ui,
                            &theme,
                            StudioIcon::FlatHome,
                            "Isometric Home View",
                            "",
                        ) {
                            self.cam.snap_view_animated("iso");
                            self.cam.frame_scene_animated(&self.doc, &[]);
                            close_now = true;
                        }
                        if dropdown_cmd_row(
                            ui,
                            &theme,
                            StudioIcon::FlatDisplay,
                            "Display & Shading...",
                            "",
                        ) {
                            open_shade = true;
                        }
                        if dropdown_cmd_row(
                            ui,
                            &theme,
                            StudioIcon::FlatSearch,
                            "Command Palette...",
                            "F",
                        ) {
                            act = Some("search");
                        }
                    }
                });
            });

        if !close_now
            && !self.context_menu_opened_this_frame
            && ctx.input(|i| i.pointer.any_pressed())
            && let Some(p) = ctx.input(|i| i.pointer.interact_pos())
            && !area_resp.response.rect.contains(p)
        {
            close_now = true;
        }
        if let Some(id) = reopen {
            self.context_menu_pos = None;
            self.reopen_feature(id);
        }
        if close_now {
            self.context_menu_pos = None;
        }
        if open_shade {
            self.context_menu_pos = None;
            self.open_popover = Some(TopPopover::Shade);
            self.popover_opened_this_frame = true;
        }
        if open_snap {
            self.context_menu_pos = None;
            self.open_popover = Some(TopPopover::Snap);
            self.popover_opened_this_frame = true;
        }
        if let Some(bid) = rename_id {
            self.context_menu_pos = None;
            self.start_rename_body(bid);
        }
        if let Some(a) = act {
            self.context_menu_pos = None;
            self.run_action(a);
        }
    }
}
