//! The list of objects.

use std::collections::BTreeMap;

use eframe::egui::{self, Align2, Color32, CornerRadius, Margin, RichText, Stroke, Vec2};

use crate::app::options::CreateTool;
use crate::app::state::{OutlinerTab, RepFilter, StudioApp};
use crate::objects::kind::RepInfo;
use crate::ui::controls::button_row;
use crate::ui::controls::segmented;
use crate::ui::icons::simple::{CadIcon, icon_button, icon_label_button, paint_icon};
use crate::ui::icons::studio::{StudioIcon, icon_for_body_kind, paint_studio_icon};
use crate::ui::ribbon::tabs::{HISTORY_BAR_H, TOP_CHROME_H};
use crate::ui::theme::font;
use crate::ui::theme::{
    ORANGE, StudioTheme, TEAL, ThemeMode, main_button, rep_colors, section_header, soft_button,
};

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
        let default_ol_w = (screen.width() * 0.21).clamp(248.0, 288.0);
        let ol_w = self.ol_width.unwrap_or(default_ol_w).clamp(216.0, max_ol_w);
        let max_ol_h = (screen.height() - top_y - HISTORY_BAR_H - 44.0).max(180.0);
        let default_ol_h = (max_ol_h * 0.78).clamp(220.0_f32.min(max_ol_h), max_ol_h);
        let ol_h = self
            .ol_height
            .unwrap_or(default_ol_h)
            .clamp(180.0, max_ol_h);
        let mut new_ol_h = self.ol_height;
        let mut new_ol_w = self.ol_width;

        let shown = egui::Area::new(egui::Id::unique("aether_outliner"))
            .anchor(Align2::LEFT_TOP, Vec2::new(12.0, top_y))
            .show(ctx, |ui| {
                theme.panel_frame(8).show(ui, |ui| {
                    ui.set_width(ol_w);
                    ui.set_min_height(ol_h);
                    let content_top = ui.cursor().top();
                    // Browser header band
                    egui::Frame::NONE
.inner_margin(Margin::symmetric(4, 0))
                        .show(ui, |ui| {
                            ui.horizontal(|ui| {
                                ui.label(RichText::new("Browser").strong().size(font::TEXT).color(theme.text));
                                ui.label(
                                    RichText::new(match self.listed_count() {
 1 => "1 object".to_owned(),
 n => format!("{n} objects"),
 })
                                        .size(font::SMALL)
                                        .color(theme.muted),
                                );
                                ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
                                    if icon_button(
                                        ui,
                                        &theme,
                                        CadIcon::ChevronLeft,
                                        24.0,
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
                        format!("Steps ({feat_n})")
                    } else {
                        "Steps".into()
                    };
                    let feat_tab_lbl = if has_feat_err { format!("⚠ {feat_tab_lbl}") } else { feat_tab_lbl };
                    let tabs = [
                        (OutlinerTab::Scene, "Objects"),
                        (OutlinerTab::Features, &feat_tab_lbl),
                        (OutlinerTab::Assets, "Assets"),
                    ];
                    let names = tabs.map(|t| t.1);
                    let taken = tabs.iter().position(|t| t.0 == self.ol_tab).unwrap_or(0);
                    let room = ui.available_width();
                    if let Some(i) = segmented(ui, &theme, &names, taken, room) {
                        self.ol_tab = tabs[i].0;
                    }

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
                                        24.0,
                                        Some(theme.muted),
                                        false,
                                        "Origin, parameters and saved views",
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
                                                    .size(font::SMALL)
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
                                            .button("+ View")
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
                                        ui.label(RichText::new(cp_lbl).size(font::SMALL).color(if self.cplane.is_some() { TEAL } else { theme.text }));
                                        ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
                                            if ui.button(if self.cplane.is_some() { "Reset" } else { "Align" })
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
                                        ui.label(RichText::new("Parameters (fx)").size(font::SMALL).color(theme.text));
                                        ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
                                            let cnt = self.eng.formulas.rows.len();
                                            if ui.button(format!("{cnt} vars"))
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
                                                        .button(RichText::new(&nv.name).size(font::SMALL).color(theme.accent))
                                                        .on_hover_text("Click to glide camera smoothly to this view")
                                                        .clicked()
                                                    {
                                                        apply_view = Some(vi);
                                                    }
                                                    if ui
                                                        .button(RichText::new("×").size(font::SMALL).color(theme.muted))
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
                        let search_w = (ol_w - if has_q { 204.0 } else { 182.0 }).max(90.0);
                        ui.add(
                            egui::TextEdit::singleline(&mut self.search_query)
                                .desired_width(search_w)
                                .hint_text("Find..."),
                        );
                        if has_q
                            && icon_button(
                                ui,
                                &theme,
                                CadIcon::Close,
                                24.0,
                                Some(theme.muted),
                                false,
                                "Clear Search Filter",
                            )
                            .clicked()
                        {
                            self.search_query.clear();
                        }
                        if ui.button("Group").on_hover_text("Group the selected objects (Ctrl+G)").clicked() {
                            self.run_action("group");
                        }
                        if ui.button("Isolate").on_hover_text("Show only the selected objects (.)").clicked() {
                            self.run_action("isolate");
                        }
                        if icon_button(ui, &theme, CadIcon::Eye, 24.0, None, false, "Show all objects (Alt+H)").clicked() {
                            self.run_action("show_all");
                        }
                    });

                    // Rep Filter Chips
                    let filters = [
                        (RepFilter::All, "All"),
                        (RepFilter::Curve, "Curves"),
                        (RepFilter::Nurbs, "Surfaces"),
                        (RepFilter::Polygon, "Meshes"),
                    ];
                    let taken = filters.iter().position(|f| f.0 == self.rep_filter).unwrap_or(0);
                    let room = ui.available_width();
                    if let Some(i) = segmented(ui, &theme, &filters.map(|f| f.1), taken, room) {
                        self.rep_filter = filters[i].0;
                    }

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
                    if filter_active {
                        section_header(ui, "Found", Some((&count_tag, theme.accent)));
                    }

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

                    // What was selected last, in the view or by a tool, comes into sight.
                    let last = self.selected_ids.last().copied();
                    self.ol_scroll_to = last.filter(|_| last != self.ol_shown);
                    self.ol_shown = last;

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
                                            .size(font::TEXT)
                                            .color(theme.text),
                                    );
                                    ui.label(
                                        RichText::new("Draw a curve, or start with a simple shape.")
                                            .size(font::SMALL)
                                            .color(theme.muted),
                                    );
                                    ui.add_space(4.0);
                                    button_row(ui, 2, |c| {
                                        if soft_button(&mut c[0], "+ Box").clicked() {
                                            quick_create_tool = Some(CreateTool::Box);
                                        }
                                        if soft_button(&mut c[1], "+ Cylinder").clicked() {
                                            quick_create_tool = Some(CreateTool::Cylinder);
                                        }
                                    });
                                    button_row(ui, 2, |c| {
                                        if main_button(&mut c[0], "Spline").clicked() {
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
                                        RichText::new("Nothing found")
                                            .strong()
                                            .size(font::TEXT)
                                            .color(theme.text),
                                    );
                                    ui.label(
                                        RichText::new(format!(
                                            "The filter hides all {} objects.",
                                            self.listed_count()
                                        ))
                                        .size(font::SMALL)
                                        .color(theme.muted),
                                    );
                                    ui.add_space(3.0);
                                    if soft_button(ui, "Reset Filters").clicked() {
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
                                            if icon_button(ui, &theme, chev, 24.0, Some(theme.accent), false, "Toggle Group").clicked() {
                                                if collapsed { self.collapsed_groups.remove(gname); }
                                                else { self.collapsed_groups.insert(gname.clone()); }
                                            }
                                            let (fr, _) = ui.allocate_exact_size(Vec2::splat(13.0), egui::Sense::hover());
                                            paint_icon(ui.painter(), fr, CadIcon::Folder, theme.accent, 1.35);
                                            if ui
                                                .selectable_label(false, RichText::new(format!("{gname} ({})", member_ids.len())).size(font::TEXT).strong().color(theme.text))
                                                .clicked()
                                            {
                                                if collapsed { self.collapsed_groups.remove(gname); }
                                                else { self.collapsed_groups.insert(gname.clone()); }
                                            }
                                            ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
                                                if ui.button("Ungroup").clicked() {
                                                    pending_cmd = Some(format!(r#"{{"op":"ungroup","ids":{}}}"#, Self::ids_json(member_ids)));
                                                }
                                                if ui.button("Select").clicked() {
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
        self.ol_right = shown.response.rect.right() - screen.left();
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
        // Rows that are scrolled away only take their place.
        let usual = egui::Id::unique("aether_ol_row_height");
        let scroll = self.ol_scroll_to == Some(bid);
        if let Some(h) = ui.data(|d| d.get_temp::<f32>(usual)) {
            let row = egui::Rect::from_min_size(ui.cursor().min, Vec2::new(8.0, h));
            if scroll {
                ui.scroll_to_rect(row, None);
            }
            if !ui.is_rect_visible(row) && self.renaming_body_id != Some(bid) {
                ui.allocate_space(Vec2::new(ui.available_width(), h));
                return;
            }
        }
        let Some(b) = self.doc.bodies.iter().find(|x| x.id == bid) else {
            return;
        };
        let (name, visible, locked) = (b.name.clone(), b.visible, b.locked);
        let icon = icon_for_body_kind(&b.kind);
        let rep = b.kind.rep_info();
        let s_idx = self.selected_ids.iter().position(|&id| id == bid);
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
            None => Stroke::new(1.0, Color32::TRANSPARENT),
        };

        // All of the row takes the click, except for its buttons.
        let sense = egui::UiBuilder::new()
            .id_salt(("aether_ol_row", bid))
            .sense(egui::Sense::click());
        let row = ui.scope_builder(sense, |ui| {
            egui::Frame::NONE
                .fill(row_bg)
                .stroke(row_stroke)
                .corner_radius(CornerRadius::same(6))
                .inner_margin(Margin::symmetric(5, 3))
                .show(ui, |ui| {
                    ui.horizontal(|ui| {
                        ui.spacing_mut().item_spacing.x = 4.0;
                        // Crisp HiDPI isometric geometry icon
                        let (sw, _) =
                            ui.allocate_exact_size(Vec2::splat(16.0), egui::Sense::hover());
                        paint_studio_icon(
                            ui,
                            sw,
                            icon,
                            None,
                            theme.mode == ThemeMode::Dark,
                            if visible {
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
                            let name_col = if visible { theme.text } else { theme.muted };
                            let name_lbl = egui::Label::new(
                                RichText::new(format!("{name}{tag}"))
                                    .size(font::TEXT)
                                    .color(name_col),
                            )
                            .truncate()
                            .selectable(false);
                            let room = Vec2::new((ui.available_width() - 90.0).max(60.0), 24.0);
                            let left = egui::Layout::left_to_right(egui::Align::Center);
                            ui.allocate_ui_with_layout(room, left, |ui| {
                                ui.set_min_size(room);
                                ui.add(name_lbl)
                            });
                            // Compact semantic geometry-type indicator dot (full pill shown in Inspector)
                            let (dot_r, dot_resp) =
                                ui.allocate_exact_size(Vec2::splat(10.0), egui::Sense::hover());
                            ui.painter().circle_filled(dot_r.center(), 3.6, solid_c);
                            dot_resp.on_hover_text(format!("{}\n{}", rep.title, rep.ops));
                        }
                        ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
                            ui.spacing_mut().item_spacing.x = 2.0;
                            if icon_button(
                                ui,
                                theme,
                                CadIcon::Close,
                                24.0,
                                Some(theme.muted),
                                false,
                                "Delete",
                            )
                            .clicked()
                            {
                                *pending_cmd = Some(format!(r#"{{"op":"delete","id":{bid}}}"#));
                            }
                            let eye_ic = if visible {
                                CadIcon::Eye
                            } else {
                                CadIcon::EyeOff
                            };
                            let eye_tint = if visible {
                                Some(theme.text)
                            } else {
                                Some(theme.muted)
                            };
                            if icon_button(ui, theme, eye_ic, 24.0, eye_tint, false, "Show or hide")
                                .clicked()
                            {
                                *pending_cmd = Some(format!(
                                    r#"{{"op":"set_visible","id":{bid},"visible":{}}}"#,
                                    !visible
                                ));
                            }
                            let lk_ic = if locked {
                                CadIcon::Lock
                            } else {
                                CadIcon::Unlock
                            };
                            let lk_tint = if locked {
                                Some(ORANGE)
                            } else {
                                Some(theme.muted)
                            };
                            if icon_button(ui, theme, lk_ic, 24.0, lk_tint, false, "Lock or unlock")
                                .clicked()
                            {
                                *pending_cmd = Some(format!(
                                    r#"{{"op":"set_locked","id":{bid},"locked":{}}}"#,
                                    !locked
                                ));
                            }
                        });
                    });
                });
        });
        let row = row.response;
        ui.data_mut(|d| d.insert_temp(usual, row.rect.height()));
        if self.renaming_body_id == Some(bid) {
            return;
        }
        let row = row
            .on_hover_cursor(egui::CursorIcon::PointingHand)
            .on_hover_text(format!(
                "{name} [{} — {}]\nClick to select · Double-click or F2 to rename · Right-click for menu",
                rep.pill, rep.title
            ));
        if row.double_clicked() {
            *pending_rename_start = Some(bid);
        } else if row.clicked() {
            *pending_select = Some((bid, shift));
        } else if row.secondary_clicked() {
            *pending_select = Some((bid, false));
            *pending_ctx_pos = ui.ctx().pointer_interact_pos();
        }
    }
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
