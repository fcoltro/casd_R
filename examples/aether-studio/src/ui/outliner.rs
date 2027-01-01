//! The list of objects, their steps and the saved objects.

use std::collections::BTreeMap;

use eframe::egui::{self, Align2, Color32, CornerRadius, Margin, RichText, Stroke, Vec2};

use crate::app::options::CreateTool;
use crate::app::state::{OutlinerTab, RepFilter, StudioApp};
use crate::document::features::FeatureStatus;
use crate::document::nodes::{Node, is_fixed_shape};
use crate::objects::kind::RepInfo;
use crate::tools::reopen::{can_reopen, step_title};
use crate::ui::icons::simple::{CadIcon, icon_button, icon_label_button, paint_icon};
use crate::ui::icons::studio::{StudioIcon, icon_for_body_kind, paint_studio_icon};
use crate::ui::ribbon::tabs::{HISTORY_BAR_H, TOP_CHROME_H};
use crate::ui::theme::{
    ACCENT, GOLD, GREEN, ORANGE, RED, StudioTheme, TEAL, ThemeMode, VIOLET, accent_button,
    rep_colors, section_header, soft_button, toggle_button,
};
use crate::ui::timeline::icon_for_history_op;

impl StudioApp {
    pub fn show_outliner(&mut self, ctx: &egui::Context) {
        let theme = self.theme();
        let is_dark = theme.mode == ThemeMode::Dark;
        let top_y = TOP_CHROME_H + 8.0;
        if self.ol_collapsed {
            egui::Area::new(egui::Id::unique("aether_ol_reopen"))
                .anchor(Align2::LEFT_TOP, Vec2::new(12.0, top_y))
                .show(ctx, |ui| {
                    theme.panel_frame(4).show(ui, |ui| {
                        if icon_label_button(
                            ui,
                            &theme,
                            CadIcon::Layers,
                            "Browser ([)",
                            false,
                            None,
                        )
                        .clicked()
                        {
                            self.ol_collapsed = false;
                        }
                    });
                });
            return;
        }

        let screen = ctx.content_rect();
        let max_ol_w = (screen.width() * 0.38).clamp(240.0, 440.0);
        let default_ol_w = (screen.width() * 0.21).clamp(228.0, 264.0);
        let ol_w = self.ol_width.unwrap_or(default_ol_w).clamp(216.0, max_ol_w);
        let max_ol_h = (screen.height() - top_y - HISTORY_BAR_H - 44.0).max(180.0);
        let default_ol_h = (max_ol_h * 0.78).clamp(220.0_f32.min(max_ol_h), max_ol_h);
        let ol_h = self
            .ol_height
            .unwrap_or(default_ol_h)
            .clamp(180.0, max_ol_h);
        let mut new_ol_h = self.ol_height;
        let mut new_ol_w = self.ol_width;

        egui::Area::new(egui::Id::unique("aether_outliner"))
            .anchor(Align2::LEFT_TOP, Vec2::new(12.0, top_y))
            .show(ctx, |ui| {
                theme.panel_frame(8).show(ui, |ui| {
                    ui.set_width(ol_w);
                    ui.set_min_height(ol_h);
                    let content_top = ui.cursor().top();
                    // Browser header band
                    egui::Frame::NONE
                        .fill(theme.panel_header)
                        .stroke(Stroke::new(1.0, theme.divider))
                        .corner_radius(CornerRadius::same(6))
                        .inner_margin(Margin::symmetric(8, 5))
                        .show(ui, |ui| {
                            ui.horizontal(|ui| {
                                ui.label(RichText::new("Browser").strong().size(12.0).color(theme.text));
                                ui.label(
                                    RichText::new(format!("{} bodies", self.listed_count()))
                                        .size(9.6)
                                        .color(theme.muted),
                                );
                                ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
                                    if icon_button(
                                        ui,
                                        &theme,
                                        CadIcon::ChevronLeft,
                                        20.0,
                                        None,
                                        false,
                                        "Collapse Browser ([)",
                                    )
                                    .clicked()
                                    {
                                        self.ol_collapsed = true;
                                    }
                                });
                            });
                        });

                    // Browser | Features | Assets segmented tabs
                    let feat_n = self.doc.features.len();
                    let has_feat_err = self.doc.features.iter().any(|f| f.status.is_error());
                    let feat_tab_lbl = if feat_n > 0 {
                        format!("Features ({feat_n})")
                    } else {
                        "Features".into()
                    };
                    ui.columns(3, |c| {
                        let s_act = self.ol_tab == OutlinerTab::Scene;
                        if toggle_button(&mut c[0], &theme, "Browser", s_act, theme.accent).clicked() {
                            self.ol_tab = OutlinerTab::Scene;
                        }
                        let f_act = self.ol_tab == OutlinerTab::Features;
                        let f_col = if has_feat_err { RED } else { VIOLET };
                        if toggle_button(&mut c[1], &theme, &feat_tab_lbl, f_act, f_col).clicked() {
                            self.ol_tab = OutlinerTab::Features;
                        }
                        let a_act = self.ol_tab == OutlinerTab::Assets;
                        if toggle_button(&mut c[2], &theme, "Assets", a_act, TEAL).clicked() {
                            self.ol_tab = OutlinerTab::Assets;
                        }
                    });

                    match self.ol_tab {
                        OutlinerTab::Features => {
                            let used_h = (ui.cursor().top() - content_top).max(0.0);
                            let body_h = (ol_h - used_h - 18.0).max(100.0);
                            self.show_features_tab(ui, &theme, body_h);
                        }
                        OutlinerTab::Assets => {
                            let used_h = (ui.cursor().top() - content_top).max(0.0);
                            let body_h = (ol_h - used_h - 18.0).max(100.0);
                            self.show_assets_tab(ui, &theme, body_h);
                        }
                        OutlinerTab::Scene => {
                    // Collapsible Document Nodes (Origin / CPlane, fx Parameters & Named Camera Views)
                    egui::Frame::NONE
                        .fill(theme.row_bg)
                        .stroke(Stroke::new(1.0, theme.divider))
                        .corner_radius(CornerRadius::same(6))
                        .inner_margin(Margin::symmetric(6, 4))
                        .show(ui, |ui| {
                            ui.vertical(|ui| {
                                ui.spacing_mut().item_spacing.y = 3.0;
                                ui.horizontal(|ui| {
                                    let chev = if self.browser_doc_nodes_open {
                                        CadIcon::ChevronDown
                                    } else {
                                        CadIcon::ChevronRight
                                    };
                                    if icon_button(
                                        ui,
                                        &theme,
                                        chev,
                                        16.0,
                                        Some(theme.muted),
                                        false,
                                        "Expand / Collapse Document Nodes (Origin, fx Parameters, Named Views)",
                                    )
                                    .clicked()
                                    {
                                        self.browser_doc_nodes_open = !self.browser_doc_nodes_open;
                                    }
                                    let cp_short = self.cplane.as_ref().map_or("XY", |_| "CPlane");
                                    let summary = format!(
                                        "Document · {cp_short} · {} fx · {} views",
                                        self.eng.formulas.rows.len(),
                                        self.named_views.len()
                                    );
                                    if ui
                                        .add(
                                            egui::Label::new(
                                                RichText::new(summary)
                                                    .size(10.2)
                                                    .strong()
                                                    .color(if self.cplane.is_some() { TEAL } else { theme.text }),
                                            )
                                            .sense(egui::Sense::click()),
                                        )
                                        .on_hover_cursor(egui::CursorIcon::PointingHand)
                                        .clicked()
                                    {
                                        self.browser_doc_nodes_open = !self.browser_doc_nodes_open;
                                    }
                                    ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
                                        if ui
                                            .small_button("+ View")
                                            .on_hover_text("Bookmark current 3D camera viewpoint")
                                            .clicked()
                                        {
                                            self.save_named_view();
                                            self.browser_doc_nodes_open = true;
                                        }
                                    });
                                });

                                if self.browser_doc_nodes_open {
                                    // Origin / CPlane row
                                    ui.horizontal(|ui| {
                                        let (ir, _) = ui.allocate_exact_size(Vec2::splat(15.0), egui::Sense::hover());
                                        paint_studio_icon(ui, ir, StudioIcon::FlatCPlane, None, is_dark, Color32::WHITE);
                                        let cp_lbl = self
                                            .cplane
                                            .as_ref()
                                            .map_or("Origin · World XY", |c| c.label.as_str());
                                        ui.label(RichText::new(cp_lbl).size(10.2).color(if self.cplane.is_some() { TEAL } else { theme.text }));
                                        ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
                                            if ui.small_button(if self.cplane.is_some() { "Reset" } else { "Align" })
                                                .on_hover_text("Align / Reset Construction Plane (Space)")
                                                .clicked()
                                            {
                                                self.toggle_construction_plane();
                                            }
                                        });
                                    });
                                    // Symbolic Parameters (fx) row
                                    ui.horizontal(|ui| {
                                        let (ir, _) = ui.allocate_exact_size(Vec2::splat(15.0), egui::Sense::hover());
                                        paint_studio_icon(ui, ir, StudioIcon::FormulaFx, None, is_dark, Color32::WHITE);
                                        ui.label(RichText::new("Parameters (fx)").size(10.2).color(theme.text));
                                        ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
                                            let cnt = self.eng.formulas.rows.len();
                                            if ui.small_button(format!("{cnt} vars"))
                                                .on_hover_text("Open Symbolic Algebraic Formula Sheet")
                                                .clicked()
                                            {
                                                self.eng.formulas.open = !self.eng.formulas.open;
                                            }
                                        });
                                    });
                                    // Named Camera View Bookmarks
                                    if !self.named_views.is_empty() {
                                        let mut apply_view: Option<usize> = None;
                                        let mut del_view: Option<usize> = None;
                                        ui.horizontal_wrapped(|ui| {
                                            ui.spacing_mut().item_spacing = Vec2::new(4.0, 3.0);
                                            for (vi, nv) in self.named_views.iter().enumerate() {
                                                ui.horizontal(|ui| {
                                                    ui.spacing_mut().item_spacing.x = 1.0;
                                                    if ui
                                                        .small_button(RichText::new(&nv.name).size(9.6).color(theme.accent))
                                                        .on_hover_text("Click to glide camera smoothly to this view")
                                                        .clicked()
                                                    {
                                                        apply_view = Some(vi);
                                                    }
                                                    if ui
                                                        .small_button(RichText::new("×").size(9.0).color(theme.muted))
                                                        .on_hover_text("Delete bookmark")
                                                        .clicked()
                                                    {
                                                        del_view = Some(vi);
                                                    }
                                                });
                                            }
                                        });
                                        if let Some(vi) = apply_view {
                                            self.named_views[vi].apply_animated(&mut self.cam);
                                        }
                                        if let Some(vi) = del_view {
                                            self.named_views.remove(vi);
                                        }
                                    }
                                }
                            });
                        });

                    // Search + inline Clear + Quick Group/Iso/All buttons
                    ui.horizontal(|ui| {
                        ui.spacing_mut().item_spacing.x = 3.0;
                        let has_q = !self.search_query.is_empty();
                        let search_w = (ol_w - if has_q { 138.0 } else { 116.0 }).max(90.0);
                        ui.add(
                            egui::TextEdit::singleline(&mut self.search_query)
                                .desired_width(search_w)
                                .hint_text("Filter bodies..."),
                        );
                        if has_q
                            && icon_button(
                                ui,
                                &theme,
                                CadIcon::Close,
                                18.0,
                                Some(theme.muted),
                                false,
                                "Clear Search Filter",
                            )
                            .clicked()
                        {
                            self.search_query.clear();
                        }
                        if ui.small_button("Grp").on_hover_text("Group Selected (Ctrl+G)").clicked() {
                            self.run_action("group");
                        }
                        if ui.small_button("Iso").on_hover_text("Isolate Selected (.)").clicked() {
                            self.run_action("isolate");
                        }
                        if ui.small_button("All").on_hover_text("Unhide All (Alt+H)").clicked() {
                            self.run_action("show_all");
                        }
                    });

                    // Rep Filter Chips
                    ui.horizontal_wrapped(|ui| {
                        let chips = [
                            (RepFilter::All,     "All"),
                            (RepFilter::Curve,   "Curve"),
                            (RepFilter::Nurbs,   "NURBS"),
                            (RepFilter::Polygon, "Poly"),
                        ];
                        for (rf, lbl) in chips {
                            let active = self.rep_filter == rf;
                            let btn = egui::Button::new(
                                RichText::new(lbl)
                                    .size(9.4)
                                    .strong()
                                    .color(if active { theme.accent_ink } else { theme.muted }),
                            )
                            .fill(if active { theme.accent } else { theme.control_fill })
                            .stroke(Stroke::new(1.0, if active { theme.accent } else { theme.divider }))
                            .corner_radius(CornerRadius::same(10));
                            if ui.add(btn).on_hover_cursor(egui::CursorIcon::PointingHand).clicked() {
                                self.rep_filter = rf;
                            }
                        }
                    });

                    // Scene Tree List (Grouped + Ungrouped)
                    let q = self.search_query.trim().to_lowercase();
                    let matches_filter = |rep: RepInfo| -> bool {
                        match self.rep_filter {
                            RepFilter::All => true,
                            RepFilter::Curve => rep.category == "curve",
                            RepFilter::Nurbs => rep.category == "nurbs",
                            RepFilter::Polygon => rep.category == "polygon",
                        }
                    };

                    let mut groups: BTreeMap<String, Vec<u64>> = BTreeMap::new();
                    let mut ungrouped: Vec<u64> = Vec::new();
                    for b in self.doc.bodies.iter().filter(|b| self.listed(b)) {
                        let rep = b.kind.rep_info();
                        if !matches_filter(rep) {
                            continue;
                        }
                        if !q.is_empty()
                            && !b.name.to_lowercase().contains(&q)
                            && !rep.pill.to_lowercase().contains(&q)
                            && !b.group.as_deref().unwrap_or("").to_lowercase().contains(&q)
                        {
                            continue;
                        }
                        if let Some(g) = &b.group {
                            groups.entry(g.clone()).or_default().push(b.id);
                        } else {
                            ungrouped.push(b.id);
                        }
                    }

                    let matched_count: usize =
                        groups.values().map(Vec::len).sum::<usize>() + ungrouped.len();
                    let filter_active = !q.is_empty() || self.rep_filter != RepFilter::All;
                    let count_tag = if filter_active {
                        format!("{matched_count}/{}", self.listed_count())
                    } else {
                        format!("{}", self.listed_count())
                    };
                    section_header(
                        ui,
                        "Outliner (Shift-Click Multi)",
                        Some((&count_tag, if filter_active { theme.accent } else { theme.muted })),
                    );

                    let mut pending_cmd: Option<String> = None;
                    let mut pending_select: Option<(u64, bool)> = None;
                    let mut pending_select_group: Option<Vec<u64>> = None;
                    let mut pending_rename_start: Option<u64> = None;
                    let mut pending_rename_commit = false;
                    let mut pending_rename_cancel = false;
                    let mut pending_ctx_pos: Option<egui::Pos2> = None;
                    let mut quick_create_tool: Option<CreateTool> = None;
                    let mut quick_load_starter = false;
                    let mut reset_filters = false;
                    let shift = ui.input(|i| i.modifiers.shift || i.modifiers.command);

                    let used_h = (ui.cursor().top() - content_top).max(0.0);
                    let scroll_h = (ol_h - used_h - 18.0).max(100.0);
                    ui.allocate_ui(Vec2::new(ol_w, scroll_h), |ui| {
                        egui::ScrollArea::vertical()
                            .id_salt("aether_ol_scene_scroll")
                            .auto_shrink([false, false])
                            .max_height(scroll_h)
                            .show(ui, |ui| {
                            if self.doc.bodies.is_empty() {
                                theme.metric_frame().show(ui, |ui| {
                                    ui.label(
                                        RichText::new("Empty Scene")
                                            .strong()
                                            .size(11.0)
                                            .color(theme.text),
                                    );
                                    ui.label(
                                        RichText::new("Draw a curve, or start with a simple shape.")
                                            .size(9.8)
                                            .color(theme.muted),
                                    );
                                    ui.add_space(4.0);
                                    ui.columns(2, |c| {
                                        if soft_button(&mut c[0], "+ Box", ACCENT).clicked() {
                                            quick_create_tool = Some(CreateTool::Box);
                                        }
                                        if soft_button(&mut c[1], "+ Cylinder", TEAL).clicked() {
                                            quick_create_tool = Some(CreateTool::Cylinder);
                                        }
                                    });
                                    ui.columns(2, |c| {
                                        if accent_button(&mut c[0], "Spline", theme.accent, theme.accent_ink).clicked() {
                                            quick_create_tool = Some(CreateTool::CurveSpline);
                                        }
                                        if c[1].button("Load Starter").clicked() {
                                            quick_load_starter = true;
                                        }
                                    });
                                });
                            } else if groups.is_empty() && ungrouped.is_empty() {
                                theme.metric_frame().show(ui, |ui| {
                                    ui.label(
                                        RichText::new("No matching bodies")
                                            .strong()
                                            .size(10.8)
                                            .color(theme.text),
                                    );
                                    ui.label(
                                        RichText::new(format!(
                                            "{} body(s) hidden by current search/type filter.",
                                            self.listed_count()
                                        ))
                                        .size(9.6)
                                        .color(theme.muted),
                                    );
                                    ui.add_space(3.0);
                                    if soft_button(ui, "Reset Filters", theme.accent).clicked() {
                                        reset_filters = true;
                                    }
                                });
                            }
                            for (gname, member_ids) in &groups {
                                let collapsed = self.collapsed_groups.contains(gname);
                                egui::Frame::NONE
                                    .fill(Color32::from_rgba_unmultiplied(
                                        theme.accent.r(),
                                        theme.accent.g(),
                                        theme.accent.b(),
                                        20,
                                    ))
                                    .stroke(Stroke::new(1.0, theme.divider))
                                    .corner_radius(CornerRadius::same(6))
                                    .inner_margin(Margin::symmetric(6, 3))
                                    .show(ui, |ui| {
                                        ui.horizontal(|ui| {
                                            let chev = if collapsed { CadIcon::ChevronRight } else { CadIcon::ChevronDown };
                                            if icon_button(ui, &theme, chev, 16.0, Some(theme.accent), false, "Toggle Group").clicked() {
                                                if collapsed { self.collapsed_groups.remove(gname); }
                                                else { self.collapsed_groups.insert(gname.clone()); }
                                            }
                                            let (fr, _) = ui.allocate_exact_size(Vec2::splat(13.0), egui::Sense::hover());
                                            paint_icon(ui.painter(), fr, CadIcon::Folder, theme.accent, 1.35);
                                            if ui
                                                .selectable_label(false, RichText::new(format!("{gname} ({})", member_ids.len())).size(10.6).strong().color(theme.text))
                                                .clicked()
                                            {
                                                if collapsed { self.collapsed_groups.remove(gname); }
                                                else { self.collapsed_groups.insert(gname.clone()); }
                                            }
                                            ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
                                                if ui.small_button("Ungrp").on_hover_text("Ungroup").clicked() {
                                                    pending_cmd = Some(format!(r#"{{"op":"ungroup","ids":{}}}"#, Self::ids_json(member_ids)));
                                                }
                                                if ui.small_button("Sel").on_hover_text("Select Group").clicked() {
                                                    pending_select_group = Some(member_ids.clone());
                                                }
                                            });
                                        });
                                    });
                                if !collapsed {
                                    ui.indent(gname, |ui| {
                                        for &bid in member_ids {
                                            self.draw_body_row(
                                                ui,
                                                &theme,
                                                bid,
                                                shift,
                                                &mut pending_select,
                                                &mut pending_cmd,
                                                &mut pending_rename_start,
                                                &mut pending_rename_commit,
                                                &mut pending_rename_cancel,
                                                &mut pending_ctx_pos,
                                            );
                                        }
                                    });
                                }
                            }
                            for &bid in &ungrouped {
                                self.draw_body_row(
                                    ui,
                                    &theme,
                                    bid,
                                    shift,
                                    &mut pending_select,
                                    &mut pending_cmd,
                                    &mut pending_rename_start,
                                    &mut pending_rename_commit,
                                    &mut pending_rename_cancel,
                                    &mut pending_ctx_pos,
                                );
                            }
                        });
                    });

                    if let Some(ids) = pending_select_group {
                        self.selected_ids = ids;
                        self.picked_face = None;
                        self.picked_edges = None;
                        self.picked_cv = None;
                    }
                    if let Some((bid, add)) = pending_select {
                        self.cancel_modal(true);
                        self.create_tool = self.create_tool.filter(|t| t.picks_bodies());
                        self.editing_feature_id = None;
                        self.select_body(bid, add);
                    }
                    if let Some(pos) = pending_ctx_pos {
                        self.context_menu_pos = Some(pos);
                        self.context_menu_opened_this_frame = true;
                    }
                    if pending_rename_commit {
                        self.commit_rename_body();
                    } else if pending_rename_cancel {
                        self.renaming_body_id = None;
                    } else if let Some(bid) = pending_rename_start {
                        self.start_rename_body(bid);
                    }
                    if let Some(cmd) = pending_cmd {
                        self.exec_cmd(&cmd, false);
                    }
                    if reset_filters {
                        self.search_query.clear();
                        self.rep_filter = RepFilter::All;
                    }
                    if let Some(tool) = quick_create_tool {
                        self.open_tool(tool);
                    } else if quick_load_starter {
                        self.preset_name = "starter".into();
                        self.exec_cmd(r#"{"op":"preset","preset":"starter"}"#, true);
                    }
                        }
                    }

                    // Interactive Bottom & Corner Resize Handle Bar for Left Browser
                    panel_resize_footer(
                        ui,
                        &theme,
                        ol_w,
                        ol_h,
                        180.0,
                        max_ol_h,
                        216.0,
                        max_ol_w,
                        true,
                        &mut new_ol_h,
                        &mut new_ol_w,
                    );
                });
            });
        self.ol_height = new_ol_h;
        self.ol_width = new_ol_w;
    }

    #[allow(clippy::too_many_arguments)]
    fn draw_body_row(
        &mut self,
        ui: &mut egui::Ui,
        theme: &StudioTheme,
        bid: u64,
        shift: bool,
        pending_select: &mut Option<(u64, bool)>,
        pending_cmd: &mut Option<String>,
        pending_rename_start: &mut Option<u64>,
        pending_rename_commit: &mut bool,
        pending_rename_cancel: &mut bool,
        pending_ctx_pos: &mut Option<egui::Pos2>,
    ) {
        let Some(b) = self.doc.bodies.iter().find(|x| x.id == bid).cloned() else {
            return;
        };
        let s_idx = self.selected_ids.iter().position(|&id| id == bid);
        let rep = b.kind.rep_info();
        let (solid_c, _, _) = rep_colors(rep.rgb);
        let is_hovered_3d = self.hover_body_id == Some(bid);
        let row_bg = match s_idx {
            Some(0) => Color32::from_rgba_unmultiplied(
                theme.accent.r(),
                theme.accent.g(),
                theme.accent.b(),
                36,
            ),
            Some(_) => Color32::from_rgba_unmultiplied(ORANGE.r(), ORANGE.g(), ORANGE.b(), 36),
            None if is_hovered_3d => theme.control_hover_fill,
            None => theme.row_bg,
        };
        let row_stroke = match s_idx {
            Some(0) => Stroke::new(1.0, theme.accent),
            Some(_) => Stroke::new(1.0, ORANGE),
            None if is_hovered_3d => Stroke::new(1.0, TEAL),
            None => Stroke::new(1.0, Color32::TRANSPARENT),
        };

        egui::Frame::NONE
            .fill(row_bg)
            .stroke(row_stroke)
            .corner_radius(CornerRadius::same(6))
            .inner_margin(Margin::symmetric(5, 3))
            .show(ui, |ui| {
                ui.horizontal(|ui| {
                    ui.spacing_mut().item_spacing.x = 4.0;
                    // Crisp HiDPI isometric geometry icon
                    let (sw, _) = ui.allocate_exact_size(Vec2::splat(16.0), egui::Sense::hover());
                    paint_studio_icon(
                        ui,
                        sw,
                        icon_for_body_kind(&b.kind),
                        None,
                        theme.mode == ThemeMode::Dark,
                        if b.visible {
                            Color32::WHITE
                        } else {
                            Color32::from_white_alpha(120)
                        },
                    );
                    if self.renaming_body_id == Some(bid) {
                        let te = ui.add(
                            egui::TextEdit::singleline(&mut self.rename_buf)
                                .desired_width(142.0),
                        );
                        te.request_focus();
                        if ui.input(|i| i.key_pressed(egui::Key::Enter)) {
                            *pending_rename_commit = true;
                        } else if ui.input(|i| i.key_pressed(egui::Key::Escape)) {
                            *pending_rename_cancel = true;
                        }
                    } else {
                        let tag = if s_idx == Some(0) && self.selected_ids.len() == 2 {
                            " [A]"
                        } else if s_idx == Some(1) && self.selected_ids.len() == 2 {
                            " [B]"
                        } else {
                            ""
                        };
                        let name_col = if b.visible { theme.text } else { theme.muted };
                        let name_lbl = egui::Label::new(
                            RichText::new(format!("{}{}", b.name, tag)).size(10.8).color(name_col),
                        )
                        .truncate()
                        .sense(egui::Sense::click());
                        let r = ui
                            .add_sized(Vec2::new(138.0, 18.0), name_lbl)
                            .on_hover_cursor(egui::CursorIcon::PointingHand)
                            .on_hover_text(format!(
                                "{} [{} — {}]\nClick to select · Double-click or F2 to rename · Right-click for menu",
                                b.name, rep.pill, rep.title
                            ));
                        if r.double_clicked() {
                            *pending_rename_start = Some(bid);
                        } else if r.clicked() {
                            *pending_select = Some((bid, shift));
                        } else if r.secondary_clicked() {
                            *pending_select = Some((bid, false));
                            *pending_ctx_pos = ui.ctx().pointer_interact_pos();
                        }
                        // Compact semantic geometry-type indicator dot (full pill shown in Inspector)
                        let (dot_r, dot_resp) = ui.allocate_exact_size(Vec2::splat(10.0), egui::Sense::hover());
                        ui.painter().circle_filled(dot_r.center(), 3.6, solid_c);
                        dot_resp.on_hover_text(format!("{}\n{}", rep.title, rep.ops));
                    }
                    ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
                        ui.spacing_mut().item_spacing.x = 2.0;
                        if icon_button(ui, theme, CadIcon::Close, 18.0, Some(theme.muted), false, "Delete Body").clicked() {
                            *pending_cmd = Some(format!(r#"{{"op":"delete","id":{bid}}}"#));
                        }
                        let eye_ic = if b.visible { CadIcon::Eye } else { CadIcon::EyeOff };
                        let eye_tint = if b.visible { Some(theme.text) } else { Some(theme.muted) };
                        if icon_button(ui, theme, eye_ic, 18.0, eye_tint, false, "Hide / Show Body").clicked() {
                            *pending_cmd = Some(format!(r#"{{"op":"set_visible","id":{bid},"visible":{}}}"#, !b.visible));
                        }
                        let lk_ic = if b.locked { CadIcon::Lock } else { CadIcon::Unlock };
                        let lk_tint = if b.locked { Some(ORANGE) } else { Some(theme.muted) };
                        if icon_button(ui, theme, lk_ic, 18.0, lk_tint, false, "Lock / Unlock Body").clicked() {
                            *pending_cmd = Some(format!(r#"{{"op":"set_locked","id":{bid},"locked":{}}}"#, !b.locked));
                        }
                    });
                });
            });
    }

    fn show_features_tab(&mut self, ui: &mut egui::Ui, theme: &StudioTheme, body_h: f32) {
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
                    section_header(ui, &format!("Nodes · {}", self.selected_name()), None);
                }
                None => {
                    section_header(ui, "All Steps", None);
                }
            }
            ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
                if ui
                    .small_button("↻ Rebuild")
                    .on_hover_text("Replay all active features & re-evaluate fx formulas")
                    .clicked()
                {
                    do_rebuild = true;
                }
                if self.doc.rollback_limit.is_some()
                    && ui
                        .small_button(RichText::new("Roll End").color(GOLD))
                        .on_hover_text("Roll forward past all features")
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
        theme.metric_frame().show(ui, |ui| {
            ui.horizontal(|ui| {
                ui.label(
                    RichText::new("Config:")
                        .size(9.8)
                        .strong()
                        .color(theme.muted),
                );
                egui::ComboBox::from_id_salt("aether_browser_cfg_combo")
                    .selected_text(
                        RichText::new(&active_cfg_name)
                            .size(10.0)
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
                    if soft_button(ui, &format!("Table ({cfg_count})"), TEAL)
                        .on_hover_text(
                            "Open Multi-Variant Design Configurations / Part Family Table",
                        )
                        .clicked()
                    {
                        self.eng.configs.open = true;
                    }
                });
            });
        });

        // Base Seed Scene node (rollback step 0)
        if nodes.is_none() {
            theme.metric_frame().show(ui, |ui| {
                ui.horizontal(|ui| {
                    ui.label(
                        RichText::new(format!(
                            "Base Seed · {} body(s)",
                            self.doc.feature_seed_bodies.len()
                        ))
                        .size(10.2)
                        .strong()
                        .color(theme.muted),
                    );
                    ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
                        if feat_count > 0
                            && ui
                                .small_button("|◀")
                                .on_hover_text("Roll back before Feature #1")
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
                    .size(10.2)
                    .color(theme.muted),
            );
        } else if feat_count == 0 {
            ui.allocate_ui(Vec2::new(ui.available_width(), list_h), |ui| {
                ui.add_space(6.0);
                ui.label(
                    RichText::new(
                        "No steps yet.\n\nEvery curve you draw and every surface you make appears here. The numbers of a step can be changed later, or follow a formula.",
                    )
                    .size(10.2)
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
                                    FeatureStatus::Ok => (GREEN, "Active — regenerated cleanly".to_string()),
                                    FeatureStatus::Suppressed => (ORANGE, "Suppressed — skipped during replay".to_string()),
                                    FeatureStatus::RolledBack => (GOLD, "Rolled Back — after active rollback bar".to_string()),
                                    FeatureStatus::Error(e) => (RED, format!("Rebuild Error: {e}")),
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
                                    .size(10.5)
                                    .color(name_col);
                                if is_sup {
                                    rt = rt.strikethrough();
                                }
                                let lbl_r = ui
                                    .add_sized(
                                        Vec2::new(if nodes.is_some() { 99.0 } else { 118.0 }, 17.0),
                                        egui::Label::new(rt).truncate().sense(egui::Sense::click()),
                                    )
                                    .on_hover_cursor(egui::CursorIcon::PointingHand)
                                    .on_hover_text(format!(
                                        "{}\n{}\nClick to edit its values · Double-click to reopen its tool",
                                        feat.name,
                                        feat.summary_text()
                                    ));
                                if lbl_r.double_clicked() && can_reopen(feat) {
                                    reopen = Some(feat.id);
                                } else if lbl_r.clicked() {
                                    open_edit = Some(feat.id);
                                }

                                if has_fx {
                                    ui.label(
                                        RichText::new("fx")
                                            .monospace()
                                            .strong()
                                            .size(9.0)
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
                                            icon_button(ui, theme, CadIcon::Close, 17.0, Some(theme.muted), false, tip)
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
                                                17.0,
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
                                            17.0,
                                            eye_tint,
                                            false,
                                            if is_sup {
                                                "Unsuppress Feature"
                                            } else {
                                                "Suppress Feature"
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
                                ui.label(RichText::new(format!("⚠ {err}")).size(9.2).color(RED));
                            } else {
                                ui.label(
                                    RichText::new(feat.summary_text())
                                        .monospace()
                                        .size(9.1)
                                        .color(theme.muted),
                                );
                            }
                        });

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

    fn show_assets_tab(&mut self, ui: &mut egui::Ui, theme: &StudioTheme, body_h: f32) {
        let tab_top = ui.cursor().top();
        section_header(ui, "Saved Objects", None);
        if soft_button(ui, "+ Save Selected Body as Asset", TEAL).clicked() {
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
                                .size(10.2)
                                .color(theme.muted),
                        );
                    }
                    for a in &self.doc.custom_assets {
                        theme.metric_frame().show(ui, |ui| {
                            ui.horizontal(|ui| {
                                if ui
                                    .button(RichText::new(&a.name).size(11.0).strong())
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
                                            18.0,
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
                                                .size(8.8)
                                                .color(TEAL),
                                        );
                                        ui.label(
                                            RichText::new(&a.category).size(9.5).color(theme.muted),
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
            egui::FontId::proportional(8.8),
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

/// Interactive bottom vertical + corner resize grip bar for floating side CAD panels
/// (Left Browser / Outliner and Right Context Inspector).
#[allow(clippy::too_many_arguments)]
pub(crate) fn panel_resize_footer(
    ui: &mut egui::Ui,
    theme: &StudioTheme,
    cur_w: f32,
    cur_h: f32,
    min_h: f32,
    max_h: f32,
    min_w: f32,
    max_w: f32,
    corner_on_right: bool,
    out_h: &mut Option<f32>,
    out_w: &mut Option<f32>,
) {
    let footer_h = 14.0;
    let corner_w = 16.0;
    let bar_w = (cur_w - corner_w).max(40.0);

    ui.horizontal(|ui| {
        ui.spacing_mut().item_spacing = Vec2::ZERO;

        let draw_corner = |ui: &mut egui::Ui, out_h: &mut Option<f32>, out_w: &mut Option<f32>| {
            let (rect, resp) = ui
                .allocate_exact_size(Vec2::new(corner_w, footer_h), egui::Sense::click_and_drag());
            let cursor = if corner_on_right {
                egui::CursorIcon::ResizeNwSe
            } else {
                egui::CursorIcon::ResizeNeSw
            };
            let resp = resp
                .on_hover_cursor(cursor)
                .on_hover_text("Drag corner to resize width & height · Double-click to reset");
            let hot = resp.hovered() || resp.dragged();
            let col = if hot {
                theme.accent
            } else {
                theme.muted.gamma_multiply(0.55)
            };
            let p = ui.painter();
            p.line_segment(
                [
                    egui::Pos2::new(rect.left(), rect.top() + 0.5),
                    egui::Pos2::new(rect.right(), rect.top() + 0.5),
                ],
                Stroke::new(1.0, theme.divider),
            );
            if corner_on_right {
                p.line_segment(
                    [
                        egui::Pos2::new(rect.right() - 10.0, rect.bottom() - 2.0),
                        egui::Pos2::new(rect.right() - 2.0, rect.bottom() - 10.0),
                    ],
                    Stroke::new(1.2, col),
                );
                p.line_segment(
                    [
                        egui::Pos2::new(rect.right() - 6.0, rect.bottom() - 2.0),
                        egui::Pos2::new(rect.right() - 2.0, rect.bottom() - 6.0),
                    ],
                    Stroke::new(1.2, col),
                );
            } else {
                p.line_segment(
                    [
                        egui::Pos2::new(rect.left() + 2.0, rect.bottom() - 10.0),
                        egui::Pos2::new(rect.left() + 10.0, rect.bottom() - 2.0),
                    ],
                    Stroke::new(1.2, col),
                );
                p.line_segment(
                    [
                        egui::Pos2::new(rect.left() + 2.0, rect.bottom() - 6.0),
                        egui::Pos2::new(rect.left() + 6.0, rect.bottom() - 2.0),
                    ],
                    Stroke::new(1.2, col),
                );
            }
            if resp.dragged() {
                let d = resp.drag_delta();
                let dx = if corner_on_right { d.x } else { -d.x };
                *out_w = Some((cur_w + dx).clamp(min_w, max_w));
                *out_h = Some((cur_h + d.y).clamp(min_h, max_h));
            } else if resp.double_clicked() {
                *out_w = None;
                *out_h = None;
            }
        };

        let draw_vbar = |ui: &mut egui::Ui, out_h: &mut Option<f32>| {
            let (rect, resp) =
                ui.allocate_exact_size(Vec2::new(bar_w, footer_h), egui::Sense::click_and_drag());
            let resp = resp
                .on_hover_cursor(egui::CursorIcon::ResizeVertical)
                .on_hover_text(
                    "Drag to resize panel downward · Double-click to toggle Full / Default height",
                );
            let hot = resp.hovered() || resp.dragged();
            let p = ui.painter();
            p.line_segment(
                [
                    egui::Pos2::new(rect.left(), rect.top() + 0.5),
                    egui::Pos2::new(rect.right(), rect.top() + 0.5),
                ],
                Stroke::new(1.0, if hot { theme.accent } else { theme.divider }),
            );
            let pill_col = if hot {
                theme.accent
            } else {
                theme.muted.gamma_multiply(0.45)
            };
            let pill = egui::Rect::from_center_size(
                egui::Pos2::new(rect.center().x, rect.center().y + 1.0),
                Vec2::new(if hot { 44.0 } else { 34.0 }, 3.0),
            );
            p.rect_filled(pill, CornerRadius::same(2), pill_col);
            if resp.dragged() {
                *out_h = Some((cur_h + resp.drag_delta().y).clamp(min_h, max_h));
            } else if resp.double_clicked() {
                if cur_h >= max_h - 24.0 {
                    *out_h = None;
                } else {
                    *out_h = Some(max_h);
                }
            }
        };

        if corner_on_right {
            draw_vbar(ui, out_h);
            draw_corner(ui, out_h, out_w);
        } else {
            draw_corner(ui, out_h, out_w);
            draw_vbar(ui, out_h);
        }
    });
}
