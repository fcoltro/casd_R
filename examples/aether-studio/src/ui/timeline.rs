//! The bar with the history.

use eframe::egui::{
    self, Color32, CornerRadius, CursorIcon, Frame, Margin, Pos2, Rect, RichText, Sense, Stroke,
    Vec2,
};

use crate::app::state::{StudioApp, TimelineMode};
use crate::document::features::FeatureStatus;
use crate::tools::reopen::step_title;
use crate::ui::icons::studio::{StudioIcon, icon_for_body_kind, paint_studio_icon};
use crate::ui::ribbon::tabs::{HISTORY_BAR_H, flat_svg_btn_enabled};
use crate::ui::theme::font;
use crate::ui::theme::{GOLD, GREEN, ORANGE, RED, TEAL, ThemeMode};

pub(crate) fn icon_for_history_op(op: &str) -> StudioIcon {
    match op {
        "create_box" => StudioIcon::Box,
        "create_cylinder" => StudioIcon::Cylinder,
        "create_sphere" => StudioIcon::Sphere,
        "create_curve" | "offset_curve" | "bridge_curves" | "split_curve" | "join_curves" => {
            StudioIcon::Spline
        }
        "extrude_curve" => StudioIcon::Extrude,
        "revolve_curve" => StudioIcon::Revolve,
        "trim_curve" => StudioIcon::CurveTrim,
        "extend_curve" => StudioIcon::CurveExtend,
        "round_curves" => StudioIcon::Fillet,
        "translate" | "move_cv" => StudioIcon::Move,
        "rotate" => StudioIcon::Rotate,
        "scale" => StudioIcon::Scale,
        "set_color" | "set_material" => StudioIcon::RepColors,
        "rename" => StudioIcon::BomTable,
        "group" | "ungroup" => StudioIcon::Group,
        "delete" => StudioIcon::Delete,
        "mirror" => StudioIcon::Mirror,
        "array_linear" | "array_radial" | "array_curve" => StudioIcon::Array,
        "loft" => StudioIcon::Loft,
        "sweep" | "pipe" => StudioIcon::Sweep,
        "square_patch" => StudioIcon::CoonsSquare,
        "network_surface" => StudioIcon::CurveNetwork,
        "flat_surface" => StudioIcon::FlatSurface,
        "surface_curves" | "extract_edge_curve" => StudioIcon::SurfaceCurve,
        "divide_surface" => StudioIcon::SurfaceSplit,
        "untrim" => StudioIcon::SurfaceTrim,
        "extend_surface" => StudioIcon::SurfaceExtend,
        "trim_surface" => StudioIcon::SurfaceTrim,
        "rebuild_surface" => StudioIcon::SurfaceRebuild,
        "align_symmetry" => StudioIcon::SurfaceSymmetry,
        "surface_fillet" => StudioIcon::SurfFillet,
        "freeform_blend" => StudioIcon::FreeBlend,
        "tube_offset" => StudioIcon::TubeOffset,
        "corner_blend" => StudioIcon::CornerBlend,
        "fill_surface" | "xnurbs_patch" | "update_multisided" => StudioIcon::EnergyPatch,
        "create_class_a" => StudioIcon::ClassA,
        "align_class_a" | "match_class_a_pair" | "match_surface" => StudioIcon::SurfaceMatch,
        "smooth" | "fair_class_a" => StudioIcon::SurfaceFair,
        "fair_surface" => StudioIcon::SurfaceFair,
        "offset_surface" => StudioIcon::SurfaceOffset,
        "thicken" => StudioIcon::Thicken,
        "polygon_mesh" => StudioIcon::Remesh,
        "import_step" => StudioIcon::ExportFile,
        _ => StudioIcon::Box,
    }
}

impl StudioApp {
    /// Renders the Docked Bottom Parametric Feature & Undo History Timeline (`32px`) with
    /// `⏮ ◀ ▶ ⏭` transport, `Features | Undo | Bodies` mode pill, clickable HiDPI feature tiles
    /// (with Suppressed / Error / `fx` formula badges + Rollback Playhead), live 3D `(X, Y, Z)`
    /// cursor, and kernel timing.
    pub fn show_history_timeline_bar(&mut self, ctx: &egui::Context) {
        let theme = self.theme();
        let is_dark = theme.mode == ThemeMode::Dark;
        let screen = ctx.content_rect();
        let wb = self.eng.workbench;
        let unit = self.eng.unit;
        let u_scale = unit.factor();
        let u_lbl = unit.suffix();
        let cursor_3d = self.cursor_world_3d();
        let shift = ctx.input(|i| i.modifiers.shift);
        let (past_ops, future_ops) = self.doc.history_timeline();
        let total_ops = past_ops.len() + future_ops.len();
        let cur_step = past_ops.len();
        let feat_count = self.doc.features.len();
        let active_feat_limit = self
            .doc
            .rollback_limit
            .unwrap_or(feat_count)
            .min(feat_count);

        let bar_frame = Frame::NONE
            .fill(theme.panel_header)
            .stroke(Stroke::new(1.0, theme.border))
            .inner_margin(Margin::symmetric(8, 2));

        let mut clicked_body: Option<u64> = None;
        let mut jump_target: Option<usize> = None;
        let mut open_edit_feat: Option<u64> = None;
        let mut toggle_suppress_feat: Option<u64> = None;
        let mut delete_feat: Option<u64> = None;
        let mut set_rollback: Option<Option<usize>> = None;

        let nodes = self.shown_nodes();
        let shown: Vec<usize> = match &nodes {
            Some(nodes) => nodes.iter().map(|n| n.index).collect(),
            None => (0..feat_count).collect(),
        };
        let showing_features = self.timeline_mode == TimelineMode::Features && feat_count > 0;
        let showing_undo = self.timeline_mode == TimelineMode::Undo && total_ops > 0;

        egui::Area::new(egui::Id::unique("aether_sc_history_bar"))
            .fixed_pos(Pos2::new(screen.left(), (screen.bottom() - HISTORY_BAR_H).max(screen.top())))
            .order(egui::Order::Middle)
            .show(ctx, |ui| {
                bar_frame.show(ui, |ui| {
                    ui.set_width((screen.width() - 16.0).max(320.0));
                    ui.set_height(HISTORY_BAR_H - 4.0);
                    ui.horizontal_centered(|ui| {
                        ui.spacing_mut().item_spacing.x = 4.0;

                        // Features | Undo | Bodies mode switch pill
                        let mode_lbl = match self.timeline_mode {
                            TimelineMode::Features if feat_count > 0 => "Steps",
                            TimelineMode::Features => "Objects",
                            TimelineMode::Undo => "Undo",
                            TimelineMode::Bodies => "Objects",
                        };
                        let m_btn = egui::Button::new(
                            RichText::new(mode_lbl).size(font::SMALL).strong().color(theme.accent),
                        )
                        .fill(Color32::from_rgba_unmultiplied(theme.accent.r(), theme.accent.g(), theme.accent.b(), 22))
                        .stroke(Stroke::new(1.0, theme.divider))
                        .corner_radius(CornerRadius::same(4));
                        if ui
                            .add(m_btn)
                            .on_hover_cursor(CursorIcon::PointingHand)
                            .on_hover_text("What this row shows. Click for the next: features, undo steps, objects")
                            .clicked()
                        {
                            self.timeline_mode = match self.timeline_mode {
                                TimelineMode::Features => TimelineMode::Undo,
                                TimelineMode::Undo => TimelineMode::Bodies,
                                TimelineMode::Bodies => TimelineMode::Features,
                            };
                        }

                        // Transport controls: ⏮ ◀ ▶ ⏭
                        if showing_features {
                            if ui
                                .add_enabled(
                                    active_feat_limit > 0,
                                    egui::Button::new(RichText::new("|◀").monospace().size(font::SMALL)).corner_radius(CornerRadius::same(4)),
                                )
                                .on_hover_text("Back to the start")
                                .clicked()
                            {
                                set_rollback = Some(Some(0));
                            }
                        } else if ui
                            .add_enabled(
                                cur_step > 0,
                                egui::Button::new(RichText::new("|◀").monospace().size(font::SMALL)).corner_radius(CornerRadius::same(4)),
                            )
                            .on_hover_text("Rollback to Start (Undo All)")
                            .clicked()
                        {
                            jump_target = Some(0);
                        }
                        let undo_tip_hist = past_ops
                            .last()
                            .map(|op| format!("Step Back / Undo: {} (Ctrl+Z)", op.label))
                            .unwrap_or_else(|| "Nothing to undo (Ctrl+Z)".to_string());
                        if flat_svg_btn_enabled(
                            ui,
                            StudioIcon::FlatUndo,
                            24.0,
                            false,
                            !past_ops.is_empty(),
                            is_dark,
                            theme.accent,
                            &undo_tip_hist,
                        )
                        .clicked()
                        {
                            self.run_action("undo");
                        }
                        let redo_tip_hist = future_ops
                            .first()
                            .map(|op| format!("Step Forward / Redo: {} (Ctrl+Y)", op.label))
                            .unwrap_or_else(|| "Nothing to redo (Ctrl+Y)".to_string());
                        if flat_svg_btn_enabled(
                            ui,
                            StudioIcon::FlatRedo,
                            24.0,
                            false,
                            !future_ops.is_empty(),
                            is_dark,
                            theme.accent,
                            &redo_tip_hist,
                        )
                        .clicked()
                        {
                            self.run_action("redo");
                        }
                        if showing_features {
                            if ui
                                .add_enabled(
                                    self.doc.rollback_limit.is_some(),
                                    egui::Button::new(RichText::new("▶|").monospace().size(font::SMALL)).corner_radius(CornerRadius::same(4)),
                                )
                                .on_hover_text("Forward to the last step")
                                .clicked()
                            {
                                set_rollback = Some(None);
                            }
                            ui.label(
                                RichText::new(format!("{active_feat_limit}/{feat_count}"))
                                    .monospace()
                                    .size(font::SMALL)
                                    .color(if self.doc.rollback_limit.is_some() { theme.readable_accent(GOLD) } else { theme.muted }),
                            );
                        } else {
                            if ui
                                .add_enabled(
                                    !future_ops.is_empty(),
                                    egui::Button::new(RichText::new("▶|").monospace().size(font::SMALL)).corner_radius(CornerRadius::same(4)),
                                )
                                .on_hover_text("Forward to the latest change")
                                .clicked()
                            {
                                jump_target = Some(total_ops);
                            }
                            ui.label(
                                RichText::new(format!("{cur_step}/{total_ops}"))
                                    .monospace()
                                    .size(font::SMALL)
                                    .color(theme.muted),
                            );
                        }

                        // Subtle divider
                        let (dv, _) = ui.allocate_exact_size(Vec2::new(6.0, 18.0), Sense::hover());
                        ui.painter().line_segment(
                            [Pos2::new(dv.center().x, dv.top()), Pos2::new(dv.center().x, dv.bottom())],
                            Stroke::new(1.0, theme.divider),
                        );

                        if showing_features {
                            // Live Parametric Feature Tree Tiles with Status Badges & Rollback Bar!
                            let max_tiles = 14usize;
                            let start_idx = shown.len().saturating_sub(max_tiles);
                            if start_idx > 0 {
                                ui.label(
                                    RichText::new(format!("+{start_idx}"))
                                        .monospace()
                                        .size(font::SMALL)
                                        .color(theme.muted),
                                );
                            }
                            if active_feat_limit == 0 && nodes.is_none() {
                                let (pr, _) = ui.allocate_exact_size(Vec2::new(4.0, 22.0), Sense::hover());
                                ui.painter().rect_filled(
                                    Rect::from_center_size(pr.center(), Vec2::new(2.5, 22.0)),
                                    CornerRadius::same(2),
                                    GOLD,
                                );
                            }
                            for &idx in &shown[start_idx..] {
                                let feat = &self.doc.features[idx];
                                let is_editing = self.editing_feature_id == Some(feat.id);
                                let is_err = feat.status.is_error();
                                let is_sup = feat.suppressed;
                                let is_rolled = matches!(feat.status, FeatureStatus::RolledBack);
                                let has_fx = feat.has_fx_bindings();
                                let (tr, tresp) = ui.allocate_exact_size(Vec2::splat(24.0), Sense::click());
                                let bg = if is_err {
                                    Color32::from_rgba_unmultiplied(RED.r(), RED.g(), RED.b(), 38)
                                } else if is_editing {
                                    Color32::from_rgba_unmultiplied(theme.accent.r(), theme.accent.g(), theme.accent.b(), 48)
                                } else if is_sup || is_rolled {
                                    theme.row_bg
                                } else if tresp.hovered() {
                                    theme.control_hover_fill
                                } else {
                                    theme.control_fill
                                };
                                let stroke = if is_err {
                                    Stroke::new(1.4, RED)
                                } else if is_editing {
                                    Stroke::new(1.4, theme.accent)
                                } else {
                                    Stroke::new(1.0, theme.divider)
                                };
                                ui.painter().rect(tr, CornerRadius::same(5), bg, stroke, egui::StrokeKind::Inside);
                                paint_studio_icon(
                                    ui,
                                    tr.shrink(3.0),
                                    icon_for_history_op(&feat.op),
                                    None,
                                    is_dark,
                                    if is_sup || is_rolled {
                                        Color32::from_white_alpha(88)
                                    } else {
                                        Color32::WHITE
                                    },
                                );
                                // Diagonal mute slash on suppressed tiles
                                if is_sup {
                                    ui.painter().line_segment(
                                        [tr.left_bottom() + Vec2::new(3.0, -3.0), tr.right_top() + Vec2::new(-3.0, 3.0)],
                                        Stroke::new(1.3, ORANGE),
                                    );
                                }
                                // Top-right TEAL dot when feature is driven by live `fx` Formula Sheet
                                if has_fx {
                                    ui.painter().circle_filled(
                                        Pos2::new(tr.right() - 4.0, tr.top() + 4.0),
                                        2.6,
                                        TEAL,
                                    );
                                }
                                // Top-left RED dot on rebuild failure
                                if is_err {
                                    ui.painter().circle_filled(
                                        Pos2::new(tr.left() + 4.0, tr.top() + 4.0),
                                        2.6,
                                        RED,
                                    );
                                }

                                let status_line = match &feat.status {
                                    FeatureStatus::Ok => "Works".to_string(),
                                    FeatureStatus::Suppressed => "Left out".to_string(),
                                    FeatureStatus::RolledBack => "Behind the rollback bar".to_string(),
                                    FeatureStatus::Error(e) => e.clone(),
                                };
                                let fx_line = if has_fx {
                                    let keys: Vec<String> = feat
                                        .bindings
                                        .iter()
                                        .map(|(k, v)| format!("{k}={v}"))
                                        .collect();
                                    format!("\nfx: {}", keys.join(", "))
                                } else {
                                    String::new()
                                };
                                let tip = format!(
                                    "{}. {} · {}\n{}{}\nClick to see its values · Right-click for more",
                                    idx + 1,
                                    step_title(feat),
                                    crate::app::run::summary(feat, &self.doc),
                                    status_line,
                                    fx_line,
                                );
                                let fid = feat.id;
                                let resp = tresp.on_hover_cursor(CursorIcon::PointingHand).on_hover_text(tip);
                                if resp.clicked() {
                                    open_edit_feat = Some(fid);
                                }
                                resp.context_menu(|ui| {
                                    if ui.button("Values…").clicked() {
                                        open_edit_feat = Some(fid);
                                        ui.close();
                                    }
                                    if ui
                                        .button(if is_sup { "Use Again" } else { "Leave Out" })
                                        .clicked()
                                    {
                                        toggle_suppress_feat = Some(fid);
                                        ui.close();
                                    }
                                    if ui.button("Go Back Here").clicked() {
                                        set_rollback = Some(Some(idx + 1));
                                        ui.close();
                                    }
                                    if self.doc.rollback_limit.is_some()
                                        && ui.button("Forward to the End").clicked()
                                    {
                                        set_rollback = Some(None);
                                        ui.close();
                                    }
                                    ui.separator();
                                    if ui.button(RichText::new("Remove").color(RED)).clicked() {
                                        delete_feat = Some(fid);
                                        ui.close();
                                    }
                                });

                                // Glowing vertical Rollback Playhead Bar right after active_feat_limit
                                if idx + 1 == active_feat_limit && nodes.is_none() {
                                    let (pr, _) = ui.allocate_exact_size(Vec2::new(4.0, 22.0), Sense::hover());
                                    ui.painter().rect_filled(
                                        Rect::from_center_size(pr.center(), Vec2::new(2.5, 22.0)),
                                        CornerRadius::same(2),
                                        if self.doc.rollback_limit.is_some() { GOLD } else { theme.accent },
                                    );
                                }
                            }
                        } else if showing_undo {
                            // True Operation History Scrubber Tiles + Playhead Bar!
                            let max_tiles = 14usize;
                            let start_idx = total_ops.saturating_sub(max_tiles);
                            for step_idx in start_idx..total_ops {
                                let is_future = step_idx >= cur_step;
                                let op = if !is_future {
                                    &past_ops[step_idx]
                                } else {
                                    &future_ops[step_idx - cur_step]
                                };
                                let is_head = step_idx + 1 == cur_step;
                                let (tr, tresp) = ui.allocate_exact_size(Vec2::splat(24.0), Sense::click());
                                let bg = if is_head {
                                    Color32::from_rgba_unmultiplied(theme.accent.r(), theme.accent.g(), theme.accent.b(), 44)
                                } else if tresp.hovered() {
                                    theme.control_hover_fill
                                } else {
                                    theme.control_fill
                                };
                                let stroke = if is_head {
                                    Stroke::new(1.3, theme.accent)
                                } else {
                                    Stroke::new(1.0, theme.divider)
                                };
                                ui.painter().rect(tr, CornerRadius::same(5), bg, stroke, egui::StrokeKind::Inside);
                                paint_studio_icon(
                                    ui,
                                    tr.shrink(3.0),
                                    icon_for_history_op(&op.op),
                                    None,
                                    is_dark,
                                    if is_future {
                                        Color32::from_white_alpha(105)
                                    } else {
                                        Color32::WHITE
                                    },
                                );
                                if tresp
                                    .on_hover_cursor(CursorIcon::PointingHand)
                                    .on_hover_text(format!(
                                        "Step #{}: {} ({})",
                                        step_idx + 1,
                                        op.label,
                                        if is_future { "Undone — click to roll forward" } else { "Click to roll back here" }
                                    ))
                                    .clicked()
                                {
                                    jump_target = Some(step_idx + 1);
                                }
                                // Glowing vertical Playhead Bar right after the active step
                                if is_head {
                                    let (pr, _) = ui.allocate_exact_size(Vec2::new(4.0, 22.0), Sense::hover());
                                    ui.painter().rect_filled(
                                        Rect::from_center_size(pr.center(), Vec2::new(2.5, 22.0)),
                                        CornerRadius::same(2),
                                        theme.accent,
                                    );
                                }
                            }
                        } else {
                            // Clickable HiDPI Scene Body Tiles
                            let max_tiles = 14usize;
                            for b in self.doc.bodies.iter().take(max_tiles) {
                                let is_sel = self.selected_ids.contains(&b.id);
                                let (tr, tresp) = ui.allocate_exact_size(Vec2::splat(24.0), Sense::click());
                                let bg = if is_sel {
                                    Color32::from_rgba_unmultiplied(theme.accent.r(), theme.accent.g(), theme.accent.b(), 42)
                                } else if tresp.hovered() {
                                    theme.control_hover_fill
                                } else {
                                    theme.control_fill
                                };
                                let stroke = if is_sel {
                                    Stroke::new(1.2, theme.accent)
                                } else {
                                    Stroke::new(1.0, theme.divider)
                                };
                                ui.painter().rect(tr, CornerRadius::same(5), bg, stroke, egui::StrokeKind::Inside);
                                paint_studio_icon(
                                    ui,
                                    tr.shrink(3.0),
                                    icon_for_body_kind(&b.kind),
                                    None,
                                    is_dark,
                                    if b.visible {
                                        Color32::WHITE
                                    } else {
                                        Color32::from_white_alpha(120)
                                    },
                                );
                                let rep = b.kind.rep_info();
                                if tresp
                                    .on_hover_cursor(CursorIcon::PointingHand)
                                    .on_hover_text(format!(
                                        "{} · {} · {} tris (Click to select)",
                                        b.name,
                                        rep.pill,
                                        b.cache.triangles.len()
                                    ))
                                    .clicked()
                                {
                                    clicked_body = Some(b.id);
                                }
                            }
                            if self.doc.bodies.len() > max_tiles {
                                ui.label(
                                    RichText::new(format!("+{}", self.doc.bodies.len() - max_tiles))
                                        .monospace()
                                        .size(font::SMALL)
                                        .color(theme.muted),
                                );
                            }
                        }

                        // Right-aligned live hover target, 3D cursor, workbench & timing readout
                        ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
                            ui.spacing_mut().item_spacing.x = 8.0;

                            let dirty = self.modified.1;
                            ui.label(
                                RichText::new(if dirty { "● Not saved" } else { "● Saved" })
                                    .size(font::SMALL)
                                    .color(if dirty { GOLD } else { GREEN }),
                            );
                            ui.label(
                                RichText::new(format!("{:.1} ms", self.doc.last_ms))
                                    .monospace()
                                    .size(font::SMALL)
                                    .color(GREEN),
                            );

                            // Active workbench pill
                            let (wd, _) = ui.allocate_exact_size(Vec2::splat(7.0), Sense::hover());
                            ui.painter().circle_filled(wd.center(), 3.0, wb.accent());
                            ui.label(RichText::new(wb.label()).size(font::SMALL).strong().color(theme.text));

                            let coord_txt = if let Some(p) = cursor_3d {
                                format!(
                                    "X {:+.2}  Y {:+.2}  Z {:+.2} {u_lbl}",
                                    p.x * u_scale,
                                    p.y * u_scale,
                                    p.z * u_scale
                                )
                            } else {
                                format!("X —  Y —  Z — {u_lbl}")
                            };
                            ui.label(RichText::new(coord_txt).monospace().size(font::SMALL).color(theme.muted));

                            if let Some(hid) = self.hover_body_id
                                && let Some(hb) = self.doc.bodies.iter().find(|x| x.id == hid)
                            {
                                ui.label(
                                    RichText::new(format!("Hover: {}", hb.name))
                                        .size(font::SMALL)
                                        .color(TEAL),
                                );
                            }
                        });
                    });
                });
            });

        if let Some(fid) = open_edit_feat {
            self.open_feature_editor(fid);
        }
        if let Some(fid) = toggle_suppress_feat
            && let Some((_, err)) = self.doc.toggle_suppress_feature(fid, &self.eng.formulas)
        {
            self.sync_doc_changed();
            self.set_toast(self.doc.last_message.clone(), err > 0);
        }
        if let Some(fid) = delete_feat {
            self.remove_node(fid);
        }
        if let Some(lim) = set_rollback {
            let (_, err) = self.doc.set_rollback_limit(lim, &self.eng.formulas);
            self.sync_doc_changed();
            self.set_toast(self.doc.last_message.clone(), err > 0);
        }
        if let Some(target) = jump_target
            && self.doc.jump_to_history(target) > 0
        {
            self.cancel_modal(true);
            self.sync_doc_changed();
            self.set_toast(self.doc.last_message.clone(), false);
        }
        if let Some(bid) = clicked_body {
            self.cancel_modal(true);
            self.create_tool = self.create_tool.filter(|t| t.picks_bodies());
            self.editing_feature_id = None;
            self.select_body(bid, shift);
        }
    }
}
