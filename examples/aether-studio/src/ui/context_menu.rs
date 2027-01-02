//! The menu of the right mouse button.

use eframe::egui::{self, Pos2, RichText};

use crate::app::state::{OutlinerTab, StudioApp, TopPopover};
use crate::app::workbench::ActiveWorkbench;
use crate::tools::reopen::{can_reopen, step_title};
use crate::ui::icons::studio::StudioIcon;
use crate::ui::ribbon::bar::CURVE_TOOLS;
use crate::ui::ribbon::tabs::{HISTORY_BAR_H, TOP_CHROME_H, dropdown_cmd_row};
use crate::ui::theme::font;
use crate::ui::theme::{GOLD, ORANGE, TEAL, hairline};
use crate::ui::timeline::icon_for_history_op;

impl StudioApp {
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
                theme.panel_frame(6).show(ui, |ui| {
                    ui.set_width(menu_w);
                    if self
                        .picked_edges
                        .as_ref()
                        .is_some_and(|p| !p.edge_indices.is_empty())
                    {
                        ui.label(
                            RichText::new("Edge Actions")
                                .size(font::SMALL)
                                .strong()
                                .color(theme.readable_accent(GOLD)),
                        );
                        hairline(ui, &theme);
                        if dropdown_cmd_row(
                            ui,
                            &theme,
                            StudioIcon::Spline,
                            "Make a Curve from the Edge",
                            "",
                        ) {
                            act = Some("extract_edge_curve");
                        }
                        hairline(ui, &theme);
                        if dropdown_cmd_row(
                            ui,
                            &theme,
                            StudioIcon::Box,
                            "Select Parent Body",
                            "Ctrl+4",
                        ) {
                            act = Some("conv_body");
                        }
                    } else if self.picked_face.is_some() {
                        ui.label(
                            RichText::new("Face Actions")
                                .size(font::SMALL)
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
                            "Ctrl+2",
                        ) {
                            act = Some("conv_edge");
                        }
                    } else if self.selected_ids.len() == 2 {
                        ui.label(
                            RichText::new("Pair Actions")
                                .size(font::SMALL)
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
                            RichText::new("Object")
                                .size(font::SMALL)
                                .strong()
                                .color(theme.readable_accent(theme.accent)),
                        );
                        hairline(ui, &theme);
                        if dropdown_cmd_row(ui, &theme, StudioIcon::Move, "Move", "G") {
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
                                RichText::new("Nodes")
                                    .size(font::SMALL)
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
                            "Shift+D",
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
                            RichText::new("Viewport Actions")
                                .size(font::SMALL)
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
