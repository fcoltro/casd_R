//! The steps of the history, and the saved objects.

use eframe::egui::{self, Align2, Color32, CornerRadius, Margin, RichText, Stroke, Vec2};

use crate::app::state::StudioApp;
use crate::document::features::FeatureStatus;
use crate::document::nodes::{Node, is_fixed_shape};
use crate::tools::reopen::{can_reopen, step_title};
use crate::ui::icons::simple::{CadIcon, icon_button};
use crate::ui::icons::studio::paint_studio_icon;
use crate::ui::theme::font;
use crate::ui::theme::{
    ACCENT, GOLD, GREEN, ORANGE, RED, StudioTheme, TEAL, ThemeMode, section_header, soft_button,
};
use crate::ui::timeline::icon_for_history_op;

impl StudioApp {
    pub(crate) fn show_features_tab(
        &mut self,
        ui: &mut egui::Ui,
        theme: &StudioTheme,
        body_h: f32,
    ) {
        let tab_top = ui.cursor().top();
        let is_dark = theme.mode == ThemeMode::Dark;
        let feat_count = self.doc.features.len();
        let active_limit = self
            .doc
            .rollback_limit
            .unwrap_or(feat_count)
            .min(feat_count);

        let mut do_rebuild = false;
        let mut open_edit: Option<u64> = None;
        let mut reopen: Option<u64> = None;
        let mut toggle_sup: Option<u64> = None;
        let mut del_feat: Option<u64> = None;
        let mut apply: Option<(u64, u64)> = None;
        let nodes = self.shown_nodes();
        let mut set_rollback: Option<Option<usize>> = None;

        ui.horizontal(|ui| {
            match &nodes {
                Some(_) => {
                    section_header(ui, &format!("Steps · {}", self.selected_name()), None);
                }
                None => {
                    section_header(ui, "All Steps", None);
                }
            }
            ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
                if ui
                    .button("↻ Rebuild")
                    .on_hover_text("Runs all steps again")
                    .clicked()
                {
                    do_rebuild = true;
                }
                if self.doc.rollback_limit.is_some()
                    && ui
                        .button(RichText::new("To the End").color(GOLD))
                        .on_hover_text("Use all steps again")
                        .clicked()
                {
                    set_rollback = Some(None);
                }
            });
        });

        // Compact Active Configuration Switcher inside Browser Features Tab
        let mut switch_cfg_id: Option<u64> = None;
        let cfg_count = self.eng.configs.configs.len();
        let active_cfg_name = self.eng.configs.active_name().to_string();
        let active_cfg_id = self.eng.configs.active_id;
        // With a single variant there is nothing to choose.
        if cfg_count > 1 {
            theme.metric_frame().show(ui, |ui| {
                ui.horizontal(|ui| {
                    ui.label(
                        RichText::new("Variant")
                            .size(font::SMALL)
                            .strong()
                            .color(theme.muted),
                    );
                    egui::ComboBox::from_id_salt("aether_browser_cfg_combo")
                        .selected_text(
                            RichText::new(&active_cfg_name)
                                .size(font::SMALL)
                                .strong()
                                .color(theme.readable_accent(ACCENT)),
                        )
                        .width(106.0)
                        .show_ui(ui, |ui| {
                            for cfg in &self.eng.configs.configs {
                                if ui
                                    .selectable_label(cfg.id == active_cfg_id, &cfg.name)
                                    .clicked()
                                    && cfg.id != active_cfg_id
                                {
                                    switch_cfg_id = Some(cfg.id);
                                }
                            }
                        });
                    ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
                        if soft_button(ui, &format!("Table ({cfg_count})"))
                            .on_hover_text("Variants of the design in a table")
                            .clicked()
                        {
                            self.eng.configs.open = true;
                        }
                    });
                });
            });
        }

        // Base Seed Scene node (rollback step 0)
        if nodes.is_none() {
            theme.metric_frame().show(ui, |ui| {
                ui.horizontal(|ui| {
                    ui.label(
                        RichText::new(format!(
                            "Start · {} objects",
                            self.doc.feature_seed_bodies.len()
                        ))
                        .size(font::SMALL)
                        .strong()
                        .color(theme.muted),
                    );
                    ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
                        if feat_count > 0
                            && ui
                                .button("|◀")
                                .on_hover_text("Back to before the first step")
                                .clicked()
                        {
                            set_rollback = Some(Some(0));
                        }
                    });
                });
            });
        }

        let used = (ui.cursor().top() - tab_top).max(0.0);
        let list_h = (body_h - used).max(80.0);
        if nodes.as_ref().is_some_and(Vec::is_empty) {
            ui.add_space(6.0);
            ui.label(
                RichText::new("This object was there from the start, so it has no steps yet. What you do to it is listed here.")
                    .size(font::SMALL)
                    .color(theme.muted),
            );
        } else if feat_count == 0 {
            ui.allocate_ui(Vec2::new(ui.available_width(), list_h), |ui| {
                ui.add_space(6.0);
                ui.label(
                    RichText::new(
                        "No steps yet.\n\nEvery curve you draw and every surface you make appears here. The numbers of a step can be changed later, or follow a formula.",
                    )
                    .size(font::SMALL)
                    .color(theme.muted),
                );
            });
        } else {
            ui.allocate_ui(Vec2::new(ui.available_width(), list_h), |ui| {
                egui::ScrollArea::vertical()
                    .id_salt("aether_ol_features_scroll")
                    .auto_shrink([false, false])
                    .max_height(list_h)
                    .show(ui, |ui| {
                ui.spacing_mut().item_spacing.y = 3.0;
                if active_limit == 0 && nodes.is_none() {
                    draw_rollback_divider(ui, GOLD, "Rollback Bar (Seed)");
                }
                let all = || (0..feat_count).map(|index| Node { index, body: 0, first: false }).collect();
                let rows = nodes.clone().unwrap_or_else(all);
                for (n, node) in rows.iter().enumerate() {
                    let (idx, feat) = (node.index, &self.doc.features[node.index]);
                    let is_editing = self.editing_feature_id == Some(feat.id);
                    let is_err = feat.status.is_error();
                    let is_sup = feat.suppressed;
                    let is_rolled = matches!(feat.status, FeatureStatus::RolledBack);
                    let has_fx = feat.has_fx_bindings();

                    let row_bg = if is_err {
                        Color32::from_rgba_unmultiplied(RED.r(), RED.g(), RED.b(), 28)
                    } else if is_editing {
                        Color32::from_rgba_unmultiplied(
                            theme.accent.r(),
                            theme.accent.g(),
                            theme.accent.b(),
                            36,
                        )
                    } else {
                        theme.row_bg
                    };
                    let row_stroke = if is_err {
                        Stroke::new(1.2, RED)
                    } else if is_editing {
                        Stroke::new(1.2, theme.accent)
                    } else {
                        Stroke::new(1.0, theme.divider)
                    };

                    // All of the row takes the click, except for its buttons.
                    let sense = egui::UiBuilder::new()
                        .id_salt(("aether_step_row", feat.id, n))
                        .sense(egui::Sense::click());
                    let row = ui.scope_builder(sense, |ui| {
                    egui::Frame::NONE
                        .fill(row_bg)
                        .stroke(row_stroke)
                        .corner_radius(CornerRadius::same(6))
                        .inner_margin(Margin::symmetric(5, 4))
                        .show(ui, |ui| {
                            ui.horizontal(|ui| {
                                ui.spacing_mut().item_spacing.x = 4.0;
                                let (ic_r, _) =
                                    ui.allocate_exact_size(Vec2::splat(16.0), egui::Sense::hover());
                                paint_studio_icon(
                                    ui,
                                    ic_r,
                                    icon_for_history_op(&feat.op),
                                    None,
                                    is_dark,
                                    if is_sup || is_rolled {
                                        Color32::from_white_alpha(105)
                                    } else {
                                        Color32::WHITE
                                    },
                                );

                                // Status dot
                                let (dot_col, dot_tip) = match &feat.status {
                                    FeatureStatus::Ok => (GREEN, "Works".to_string()),
                                    FeatureStatus::Suppressed => (ORANGE, "Left out".to_string()),
                                    FeatureStatus::RolledBack => (GOLD, "Behind the rollback bar".to_string()),
                                    FeatureStatus::Error(e) => (RED, e.clone()),
                                };
                                let (dr, dresp) =
                                    ui.allocate_exact_size(Vec2::splat(8.0), egui::Sense::hover());
                                ui.painter().circle_filled(dr.center(), 3.2, dot_col);
                                dresp.on_hover_text(dot_tip);

                                let name_col = if is_err {
                                    RED
                                } else if is_sup || is_rolled {
                                    theme.muted
                                } else {
                                    theme.text
                                };
                                let mut rt = RichText::new(format!("{}. {}", n + 1, step_title(feat)))
                                    .size(font::TEXT)
                                    .color(name_col);
                                if is_sup {
                                    rt = rt.strikethrough();
                                }
                                let room = Vec2::new(if nodes.is_some() { 99.0 } else { 118.0 }, 17.0);
                                let left = egui::Layout::left_to_right(egui::Align::Center);
                                ui.allocate_ui_with_layout(room, left, |ui| {
                                    ui.set_min_size(room);
                                    ui.add(egui::Label::new(rt).truncate().selectable(false));
                                });

                                if has_fx {
                                    ui.label(
                                        RichText::new("fx")
                                            .monospace()
                                            .strong()
                                            .size(font::SMALL)
                                            .color(theme.readable_accent(TEAL)),
                                    )
                                    .on_hover_text("Driven by live fx Formula Sheet binding(s)");
                                }

                                ui.with_layout(
                                    egui::Layout::right_to_left(egui::Align::Center),
                                    |ui| {
                                        ui.spacing_mut().item_spacing.x = 2.0;
                                        // Without its first step there is no object.
                                        let fixed = is_fixed_shape(feat);
                                        let tip = match (fixed, node.first) {
                                            (true, _) => "Remove the fixed shape, so that it follows the steps before again",
                                            (_, true) => "This step makes the object. To remove it, delete the object",
                                            _ => "Remove this step. The later ones run again without it",
                                        };
                                        let removable = ui.add_enabled_ui(fixed || !node.first, |ui| {
                                            icon_button(ui, theme, CadIcon::Close, 24.0, Some(theme.muted), false, tip)
                                                .on_disabled_hover_text(tip)
                                        });
                                        if removable.inner.clicked() {
                                            del_feat = Some(feat.id);
                                        }
                                        if nodes.is_some()
                                            && !fixed
                                            && icon_button(
                                                ui,
                                                theme,
                                                CadIcon::Check,
                                                24.0,
                                                Some(theme.muted),
                                                false,
                                                "Apply: keep the shape up to here and forget how it was made",
                                            )
                                            .clicked()
                                        {
                                            apply = Some((feat.id, node.body));
                                        }
                                        let eye_ic = if is_sup {
                                            CadIcon::EyeOff
                                        } else {
                                            CadIcon::Eye
                                        };
                                        let eye_tint = if is_sup {
                                            Some(ORANGE)
                                        } else {
                                            Some(theme.text)
                                        };
                                        if icon_button(
                                            ui,
                                            theme,
                                            eye_ic,
                                            24.0,
                                            eye_tint,
                                            false,
                                            if is_sup {
                                                "Use this step again"
                                            } else {
                                                "Leave this step out for now"
                                            },
                                        )
                                        .clicked()
                                        {
                                            toggle_sup = Some(feat.id);
                                        }
                                    },
                                );
                            });
                            // Compact parameter summary / error line
                            if let Some(err) = feat.status.error_msg() {
                                ui.label(RichText::new(format!("⚠ {err}")).size(font::SMALL).color(RED));
                            } else {
                                ui.add(egui::Label::new(
                                    RichText::new(crate::app::run::summary(feat, &self.doc))
                                        .monospace()
                                        .size(font::SMALL)
                                        .color(theme.muted),
                                ).truncate().selectable(false));
                            }
                        });
                    });
                    let row = row.response
                        .on_hover_cursor(egui::CursorIcon::PointingHand)
                        .on_hover_text("Click to see its values · Double-click to open its tool again");
                    if row.double_clicked() && can_reopen(feat) {
                        reopen = Some(feat.id);
                    } else if row.clicked() {
                        open_edit = Some(feat.id);
                    }

                    if nodes.is_none() && self.doc.rollback_limit.is_some() && idx + 1 == active_limit {
                        draw_rollback_divider(ui, GOLD, "Rollback Bar");
                    }
                }
                });
            });
        }

        if let Some(cid) = switch_cfg_id {
            self.activate_configuration(cid);
        } else if do_rebuild {
            self.rebuild_parametric_features();
        }
        if let Some(fid) = reopen {
            self.reopen_feature(fid);
        } else if let Some(fid) = open_edit {
            self.open_feature_editor(fid);
        }
        if let Some(fid) = toggle_sup
            && let Some((_, err)) = self.doc.toggle_suppress_feature(fid, &self.eng.formulas)
        {
            self.sync_doc_changed();
            self.set_toast(self.doc.last_message.clone(), err > 0);
        }
        if let Some(fid) = del_feat {
            self.remove_node(fid);
        }
        if let Some((step, body)) = apply {
            self.apply_node(step, body);
        }
        if let Some(lim) = set_rollback {
            let (_, err) = self.doc.set_rollback_limit(lim, &self.eng.formulas);
            self.sync_doc_changed();
            self.set_toast(self.doc.last_message.clone(), err > 0);
        }
    }

    pub(crate) fn show_assets_tab(&mut self, ui: &mut egui::Ui, theme: &StudioTheme, body_h: f32) {
        let tab_top = ui.cursor().top();
        section_header(ui, "Saved Objects", None);
        if soft_button(ui, "+ Save Selected Object as Asset").clicked() {
            self.save_selected_asset();
        }
        let mut spawn_key: Option<String> = None;
        let mut del_key: Option<String> = None;
        let used = (ui.cursor().top() - tab_top).max(0.0);
        let list_h = (body_h - used).max(80.0);
        ui.allocate_ui(Vec2::new(ui.available_width(), list_h), |ui| {
            egui::ScrollArea::vertical()
                .id_salt("aether_ol_assets_scroll")
                .auto_shrink([false, false])
                .max_height(list_h)
                .show(ui, |ui| {
                    if self.doc.custom_assets.is_empty() {
                        ui.label(
                            RichText::new("Nothing is saved yet.")
                                .size(font::SMALL)
                                .color(theme.muted),
                        );
                    }
                    for a in &self.doc.custom_assets {
                        theme.metric_frame().show(ui, |ui| {
                            ui.horizontal(|ui| {
                                if ui
                                    .button(RichText::new(&a.name).size(font::TEXT).strong())
                                    .clicked()
                                {
                                    spawn_key = Some(a.key.clone());
                                }
                                ui.with_layout(
                                    egui::Layout::right_to_left(egui::Align::Center),
                                    |ui| {
                                        if icon_button(
                                            ui,
                                            theme,
                                            CadIcon::Close,
                                            24.0,
                                            Some(theme.muted),
                                            false,
                                            "Delete Custom Asset",
                                        )
                                        .clicked()
                                        {
                                            del_key = Some(a.key.clone());
                                        }
                                        ui.label(
                                            RichText::new(a.kind.rep_info().pill)
                                                .monospace()
                                                .size(font::SMALL)
                                                .color(TEAL),
                                        );
                                        ui.label(
                                            RichText::new(&a.category)
                                                .size(font::SMALL)
                                                .color(theme.muted),
                                        );
                                    },
                                );
                            });
                        });
                    }
                });
        });
        if let Some(k) = spawn_key {
            let pos = self.cplane.as_ref().map(|c| c.origin).unwrap_or_default();
            if self.exec_cmd(
                &format!(
                    r#"{{"op":"spawn_asset","key":"{k}","x":{:.4},"y":{:.4},"z":{:.4}}}"#,
                    pos.x, pos.y, pos.z
                ),
                false,
            ) && let Some(last) = self.doc.bodies.last()
            {
                self.select_body(last.id, false);
            }
        }
        if let Some(k) = del_key {
            self.exec_cmd(&format!(r#"{{"op":"delete_asset","key":"{k}"}}"#), false);
        }
    }
}

fn draw_rollback_divider(ui: &mut egui::Ui, color: Color32, label: &str) {
    ui.horizontal(|ui| {
        let (r, _) =
            ui.allocate_exact_size(Vec2::new(ui.available_width(), 14.0), egui::Sense::hover());
        let y = r.center().y;
        ui.painter().line_segment(
            [egui::Pos2::new(r.left(), y), egui::Pos2::new(r.right(), y)],
            Stroke::new(1.8, color),
        );
        ui.painter().rect_filled(
            egui::Rect::from_center_size(r.center(), Vec2::new(108.0, 13.0)),
            CornerRadius::same(4),
            color,
        );
        ui.painter().text(
            r.center(),
            Align2::CENTER_CENTER,
            label,
            egui::FontId::proportional(font::SMALL),
            Color32::from_rgb(18, 22, 28),
        );
    });
}

/// How a number of a command is shown: its label, and whether it is a length or an angle.
pub(crate) fn number_label(name: &str) -> (String, bool, bool) {
    let angle = name == "deg" || name.ends_with("_deg");
    let plain = matches!(
        name,
        "count"
            | "degree"
            | "spans"
            | "sides"
            | "turns"
            | "t"
            | "bubble"
            | "tension"
            | "fullness"
            | "lock_rows"
            | "sx"
            | "sy"
            | "sz"
    ) || name.contains("beta");
    let text = match name {
        "w" => "Width".into(),
        "h" => "Height".into(),
        "d" => "Depth".into(),
        "r" => "Radius".into(),
        "x" | "y" | "z" => format!("Position {}", name.to_uppercase()),
        "dx" | "dy" | "dz" => format!("Move {}", name[1..].to_uppercase()),
        "sx" | "sy" | "sz" => format!("Scale {}", name[1..].to_uppercase()),
        "px" | "py" | "pz" => format!("Through {}", name[1..].to_uppercase()),
        _ => {
            let words = name.trim_end_matches("_deg").replace('_', " ");
            words[..1].to_uppercase() + &words[1..]
        }
    };
    (text, !angle && !plain, angle)
}
