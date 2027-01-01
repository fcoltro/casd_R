//! The bar at the top: files, undo and the open documents.

use eframe::egui::{
    self, Color32, CornerRadius, CursorIcon, Frame, Margin, Pos2, RichText, Sense, Stroke, Vec2,
};

use crate::app::state::{StudioApp, TopPopover};
use crate::app::workbench::LengthUnit;
use crate::ui::icons::studio::{IconAccent, StudioIcon, paint_studio_icon};
use crate::ui::ribbon::tabs::{
    APP_BAR_H, dark_bar_menu_button, flat_svg_btn, flat_svg_btn_enabled,
};
use crate::ui::theme::{GOLD, GREEN, StudioTheme, TEAL, ThemePreset};

fn scene_tab_title(preset: &str) -> &'static str {
    match preset {
        "surfacing" => "Studio Surfacing & xNURBS",
        "class_a" => "Class-A G3 Fender",
        "surface_tools" => "Surface Tools",
        "empty" => "Untitled Part",
        _ => "Starter Scene",
    }
}

impl StudioApp {
    /// Renders Tier 1: `34px` Top App Bar (Brand, File menu, Save/Undo/Redo,
    /// Document Tab strip, `fx Params`, Units, 4-Theme Preset switcher, Inspector pin & `F1` Help).
    pub fn show_app_bar(&mut self, ctx: &egui::Context) {
        let theme = self.theme();
        // App Bar uses a refined dark chrome across ALL 4 presets (including Daylight Studio!)
        let bar_fg = Color32::from_rgb(232, 238, 246);
        let bar_muted = Color32::from_rgb(154, 166, 184);
        let bar_stroke = Color32::from_rgb(52, 60, 74);

        let bar_frame = Frame::NONE
            .fill(theme.app_bar_bg)
            .stroke(Stroke::new(1.0, bar_stroke))
            .inner_margin(Margin::symmetric(8, 3));

        let screen = ctx.content_rect();
        let tabs = self.tab_summaries();
        let mut switch_tab: Option<u64> = None;
        let mut close_tab_id: Option<u64> = None;
        let mut open_recent: Option<String> = None;
        egui::Area::new(egui::Id::unique("aether_sc_app_bar"))
            .fixed_pos(screen.min)
            .order(egui::Order::Middle)
            .show(ctx, |ui| {
                bar_frame.show(ui, |ui| {
                    ui.set_width((screen.width() - 16.0).max(320.0));
                    ui.set_height(APP_BAR_H - 6.0);
                    ui.horizontal_centered(|ui| {
                        ui.spacing_mut().item_spacing.x = 5.0;

                        // Brand Emblem
                        let (mark_r, _) = ui.allocate_exact_size(Vec2::splat(22.0), Sense::hover());
                        paint_studio_icon(
                            ui,
                            mark_r,
                            StudioIcon::AetherMark,
                            Some(IconAccent::Blue),
                            true,
                            Color32::WHITE,
                        );

                        // File Menu (styled cleanly for the dark App Bar across all 4 presets)
                        dark_bar_menu_button(
                            ui,
                            RichText::new("File ▾").size(11.4).strong().color(bar_fg),
                            bar_stroke,
                            |ui| {
                                ui.set_min_width(238.0);
                                if ui.button("New Document Tab                Ctrl+T").clicked() {
                                    self.new_document_tab("empty");
                                    ui.close();
                                }
                                if ui.button("Close Document Tab              Ctrl+W").clicked() {
                                    close_tab_id = Some(self.active_tab_id);
                                    ui.close();
                                }
                                if ui.button("Clear to Empty Scene            Ctrl+N").clicked() {
                                    self.preset_name = "empty".into();
                                    self.exec_cmd(r#"{"op":"preset","preset":"empty"}"#, true);
                                    ui.close();
                                }
                                ui.menu_button("Load Sample Scene ▸", |ui| {
                                    ui.set_min_width(216.0);
                                    for (key, lbl) in [
                                        ("starter", "Starter Mechanical"),
                                        ("surfacing", "Studio Surfacing & xNURBS"),
                                        ("class_a", "Class-A G3 Fender"),
                                        ("surface_tools", "Surface Tools: Blend & Fill"),
                                        ("empty", "Empty Canvas"),
                                    ] {
                                        let active = self.preset_name == key;
                                        let txt = if active { format!("● {lbl}") } else { format!("○ {lbl}") };
                                        if ui.button(txt).clicked() {
                                            self.preset_name = key.into();
                                            self.cancel_modal(true);
                                            self.rep_filter = crate::app::state::RepFilter::All;
                                            self.exec_cmd(&format!(r#"{{"op":"preset","preset":"{key}"}}"#), true);
                                            ui.close();
                                        }
                                    }
                                });
                                if !self.prefs.recent_files.is_empty() {
                                    ui.separator();
                                    ui.label(RichText::new("RECENT FILES").size(9.4).color(theme.muted));
                                    for rf in self.prefs.recent_files.clone() {
                                        let short = std::path::Path::new(&rf)
                                            .file_name()
                                            .and_then(|s| s.to_str())
                                            .unwrap_or(&rf);
                                        if ui.button(short).on_hover_text(&rf).clicked() {
                                            open_recent = Some(rf);
                                            ui.close();
                                        }
                                    }
                                }
                                ui.separator();
                                if ui.button("Open Project (.aetherproj)      Ctrl+O").clicked() {
                                    self.open_project_dialog();
                                    ui.close();
                                }
                                if ui.button("Save Project (.aetherproj)      Ctrl+S").clicked() {
                                    self.save_project_quick();
                                    ui.close();
                                }
                                if ui.button("Save Project As...              Ctrl+⇧S").clicked() {
                                    self.save_project_dialog();
                                    ui.close();
                                }
                                ui.separator();
                                ui.label(RichText::new("IMPORT CAD / MESH").size(9.4).color(theme.muted));
                                if ui.button("Import ISO STEP AP242 (.step)").clicked() {
                                    self.import_dialog("step");
                                    ui.close();
                                }
                                if ui.button("Import IGES 5.3 NURBS (.igs)").clicked() {
                                    self.import_dialog("iges");
                                    ui.close();
                                }
                                if ui.button("Import Drawing (.dxf, .svg)").clicked() {
                                    self.import_dialog("drawing");
                                    ui.close();
                                }
                                if ui.button("Import Wavefront OBJ (.obj)").clicked() {
                                    self.import_dialog("obj");
                                    ui.close();
                                }
                                if ui.button("Import Stanford PLY (.ply)").clicked() {
                                    self.import_dialog("ply");
                                    ui.close();
                                }
                                ui.separator();
                                ui.label(RichText::new("EXPORT EXACT CAD / PRINT").size(9.4).color(theme.muted));
                                for (lbl, ext) in [
                                    ("Export ISO STEP AP242 (.step)", "step"),
                                    ("Export IGES 5.3 NURBS (.igs)", "igs"),
                                    ("Export 3MF Print Package (.3mf)", "3mf"),
                                    ("Export glTF 2.0 (.glb)", "glb"),
                                    ("Export Binary STL (.stl)", "stl"),
                                    ("Export Wavefront OBJ (.obj)", "obj"),
                                    ("Export Stanford PLY Binary (.ply)", "ply"),
                                    ("Export 2D Technical SVG (.svg)", "svg"),
                                ] {
                                    if ui.button(lbl).clicked() {
                                        self.export_file_dialog(ext);
                                        ui.close();
                                    }
                                }
                            },
                        );

                        // Flat monochrome Quick I/O, Save, Undo & Redo buttons
                        let file_pop_open = self.open_popover == Some(TopPopover::File);
                        if flat_svg_btn(
                            ui,
                            StudioIcon::FlatFile,
                            23.0,
                            file_pop_open,
                            true,
                            TEAL,
                            "Quick CAD / Mesh / Print I/O Panel",
                        )
                        .clicked()
                        {
                            self.open_popover = if file_pop_open { None } else { Some(TopPopover::File) };
                            if self.open_popover.is_some() {
                                self.open_ribbon_group = None;
                                self.context_menu_pos = None;
                                self.popover_opened_this_frame = true;
                            }
                        }
                        if flat_svg_btn(
                            ui,
                            StudioIcon::FlatSave,
                            23.0,
                            false,
                            true,
                            theme.accent,
                            "Save Project (.aetherproj, Ctrl+S)",
                        )
                        .clicked()
                        {
                            self.save_project_quick();
                        }
                        let (past_ops_bar, future_ops_bar) = self.doc.history_timeline();
                        let undo_tip = past_ops_bar
                            .last()
                            .map(|op| format!("Undo: {} (Ctrl+Z)", op.label))
                            .unwrap_or_else(|| "Nothing to undo (Ctrl+Z)".to_string());
                        if flat_svg_btn_enabled(
                            ui,
                            StudioIcon::FlatUndo,
                            23.0,
                            false,
                            !past_ops_bar.is_empty(),
                            true,
                            theme.accent,
                            &undo_tip,
                        )
                        .clicked()
                        {
                            self.run_action("undo");
                        }
                        let redo_tip = future_ops_bar
                            .first()
                            .map(|op| format!("Redo: {} (Ctrl+Y)", op.label))
                            .unwrap_or_else(|| "Nothing to redo (Ctrl+Y)".to_string());
                        if flat_svg_btn_enabled(
                            ui,
                            StudioIcon::FlatRedo,
                            23.0,
                            false,
                            !future_ops_bar.is_empty(),
                            true,
                            theme.accent,
                            &redo_tip,
                        )
                        .clicked()
                        {
                            self.run_action("redo");
                        }

                        // Subtle divider
                        let (dv, _) = ui.allocate_exact_size(Vec2::new(6.0, 16.0), Sense::hover());
                        ui.painter().line_segment(
                            [Pos2::new(dv.center().x, dv.top()), Pos2::new(dv.center().x, dv.bottom())],
                            Stroke::new(1.0, bar_stroke),
                        );

                        // Bounded scrollable Multi-Document Tab Strip (prevents narrow-window overflow)
                        let max_tabs_w = (screen.width() - 560.0).clamp(120.0, 620.0);
                        egui::ScrollArea::horizontal()
                            .id_salt("aether_sc_tabs_scroll")
                            .max_width(max_tabs_w)
                            .scroll_bar_visibility(egui::scroll_area::ScrollBarVisibility::AlwaysHidden)
                            .show(ui, |ui| {
                                ui.horizontal_centered(|ui| {
                                    ui.spacing_mut().item_spacing.x = 4.0;
                                    for tab in &tabs {
                                        let tab_bg = if tab.active {
                                            Color32::from_rgba_unmultiplied(255, 255, 255, 20)
                                        } else {
                                            Color32::from_rgba_unmultiplied(255, 255, 255, 6)
                                        };
                                        let tab_stroke = if tab.active {
                                            Stroke::new(1.0, Color32::from_rgba_unmultiplied(theme.accent.r(), theme.accent.g(), theme.accent.b(), 150))
                                        } else {
                                            Stroke::new(1.0, Color32::from_rgba_unmultiplied(255, 255, 255, 16))
                                        };
                                        Frame::NONE
                                            .fill(tab_bg)
                                            .stroke(tab_stroke)
                                            .corner_radius(CornerRadius::same(6))
                                            .inner_margin(Margin::symmetric(8, 2))
                                            .show(ui, |ui| {
                                                ui.horizontal(|ui| {
                                                    ui.spacing_mut().item_spacing.x = 5.0;
                                                    let (dr, _) = ui.allocate_exact_size(Vec2::splat(7.0), Sense::hover());
                                                    ui.painter().circle_filled(
                                                        dr.center(),
                                                        3.0,
                                                        if tab.dirty { GOLD } else { GREEN },
                                                    );
                                                    let title_w = (tab.title.len() as f32 * 6.4).clamp(44.0, 128.0);
                                                    let title_resp = ui
                                                        .add_sized(
                                                            Vec2::new(title_w, 16.0),
                                                            egui::Label::new(
                                                                RichText::new(&tab.title)
                                                                    .size(10.8)
                                                                    .strong()
                                                                    .color(if tab.active { bar_fg } else { bar_muted }),
                                                            )
                                                            .truncate()
                                                            .sense(Sense::click()),
                                                        )
                                                        .on_hover_cursor(CursorIcon::PointingHand)
                                                        .on_hover_text(format!("{} ({} bodies) — Click to switch", tab.title, tab.body_count));
                                                    if title_resp.clicked() && !tab.active {
                                                        switch_tab = Some(tab.id);
                                                    }
                                                    if tab.active {
                                                        ui.label(
                                                            RichText::new(format!("· {}", tab.body_count))
                                                                .size(9.4)
                                                                .color(bar_muted),
                                                        );
                                                    }
                                                    if tabs.len() > 1 {
                                                        let x_resp = ui
                                                            .add(
                                                                egui::Label::new(
                                                                    RichText::new("×").size(11.0).color(bar_muted),
                                                                )
                                                                .sense(Sense::click()),
                                                            )
                                                            .on_hover_cursor(CursorIcon::PointingHand)
                                                            .on_hover_text("Close Document Tab");
                                                        if x_resp.clicked() {
                                                            close_tab_id = Some(tab.id);
                                                        }
                                                    }
                                                });
                                            });
                                    }
                                });
                            });

                        // "+" New Document Tab button (Ctrl+T)
                        ui.scope(|ui| {
                            let w = &mut ui.visuals_mut().widgets;
                            w.hovered.weak_bg_fill = Color32::from_rgba_unmultiplied(255, 255, 255, 22);
                            w.hovered.bg_fill = Color32::from_rgba_unmultiplied(255, 255, 255, 22);
                            let plus_btn = egui::Button::new(RichText::new("+").size(12.5).strong().color(bar_muted))
                                .fill(Color32::TRANSPARENT)
                                .stroke(Stroke::NONE)
                                .corner_radius(CornerRadius::same(5));
                            if ui
                                .add_sized(Vec2::splat(22.0), plus_btn)
                                .on_hover_cursor(CursorIcon::PointingHand)
                                .on_hover_text("Open New Part Document Tab (Ctrl+T)")
                                .clicked()
                            {
                                self.new_document_tab("empty");
                            }
                        });

                        // Right-aligned utilities: Help, Theme Preset, Units, fx Params, Inspector Pin
                        ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
                            ui.spacing_mut().item_spacing.x = 5.0;

                            if flat_svg_btn(
                                ui,
                                StudioIcon::FlatHelp,
                                23.0,
                                self.eng.shortcuts_open,
                                true,
                                theme.accent,
                                "Keyboard Shortcuts & Controls (F1)",
                            )
                            .clicked()
                            {
                                self.eng.shortcuts_open = !self.eng.shortcuts_open;
                            }

                            ui.scope(|ui| {
                                let w = &mut ui.visuals_mut().widgets;
                                w.hovered.weak_bg_fill = Color32::from_rgba_unmultiplied(255, 255, 255, 22);
                                w.hovered.bg_fill = Color32::from_rgba_unmultiplied(255, 255, 255, 22);
                                let about_btn = egui::Button::new(RichText::new("About").size(10.2).color(bar_muted))
                                    .fill(Color32::TRANSPARENT)
                                    .stroke(Stroke::NONE)
                                    .corner_radius(CornerRadius::same(5));
                                if ui
                                    .add(about_btn)
                                    .on_hover_cursor(CursorIcon::PointingHand)
                                    .on_hover_text("About Aether Studio & Kernel Architecture")
                                    .clicked()
                                {
                                    self.eng.about_open = !self.eng.about_open;
                                }
                            });

                            // 4-Theme Preset Picker (dark-chrome trigger in all 4 presets!)
                            dark_bar_menu_button(
                                ui,
                                RichText::new(format!("{} ▾", self.theme_preset.label()))
                                    .size(10.4)
                                    .color(bar_fg),
                                bar_stroke,
                                |ui| {
                                    ui.set_min_width(172.0);
                                    ui.label(RichText::new("STUDIO COLOR THEME").size(9.2).color(theme.muted));
                                    for preset in ThemePreset::ALL {
                                        let active = self.theme_preset == preset;
                                        let pt = StudioTheme::for_preset(preset);
                                        let lbl = format!("{} {}", if active { "●" } else { "○" }, preset.label());
                                        if ui
                                            .button(RichText::new(lbl).color(if active { theme.readable_accent(pt.accent) } else { theme.text }))
                                            .clicked()
                                        {
                                            self.set_theme_preset(preset);
                                            ui.close();
                                        }
                                    }
                                },
                            );

                            // Units Menu (dark-chrome trigger across all 4 presets!)
                            dark_bar_menu_button(
                                ui,
                                RichText::new(format!("{} ▾", self.eng.unit.suffix()))
                                    .monospace()
                                    .size(10.4)
                                    .color(bar_fg),
                                bar_stroke,
                                |ui| {
                                    ui.set_min_width(126.0);
                                    ui.label(RichText::new("DISPLAY UNITS").size(9.2).color(theme.muted));
                                    for u in LengthUnit::ALL {
                                        let active = self.eng.unit == u;
                                        let lbl = format!("{} {}", if active { "●" } else { "○" }, u.suffix());
                                        if ui
                                            .button(RichText::new(lbl).monospace().color(if active { theme.readable_accent(theme.accent) } else { theme.text }))
                                            .clicked()
                                        {
                                            self.eng.unit = u;
                                            self.persist_prefs();
                                            ui.close();
                                        }
                                    }
                                },
                            );

                            // fx Parameters pill
                            let fx_open = self.eng.formulas.open;
                            let fx_btn = egui::Button::new(
                                RichText::new("fx Params")
                                    .size(10.4)
                                    .strong()
                                    .color(if fx_open { StudioTheme::contrast_ink(TEAL) } else { TEAL }),
                            )
                            .fill(if fx_open {
                                TEAL
                            } else {
                                Color32::from_rgba_unmultiplied(38, 198, 178, 22)
                            })
                            .stroke(Stroke::new(1.0, TEAL))
                            .corner_radius(CornerRadius::same(5));
                            if ui
                                .add(fx_btn)
                                .on_hover_cursor(CursorIcon::PointingHand)
                                .on_hover_text("Open Symbolic Algebraic Formula & Parameter Sheet (ParamSheet)")
                                .clicked()
                            {
                                self.eng.formulas.open = !self.eng.formulas.open;
                            }

                            // Inspector Toggle Pill (auto-hides when idle in Modeling; click anytime to pin/unpin)
                            let insp_vis = self.inspector_visible();
                            let insp_btn = egui::Button::new(
                                RichText::new(if insp_vis { "Inspector ●" } else { "Inspector" })
                                    .size(10.2)
                                    .color(if insp_vis { bar_fg } else { bar_muted }),
                            )
                            .fill(if insp_vis {
                                Color32::from_rgba_unmultiplied(theme.accent.r(), theme.accent.g(), theme.accent.b(), 36)
                            } else {
                                Color32::from_rgba_unmultiplied(255, 255, 255, 10)
                            })
                            .stroke(Stroke::new(
                                1.0,
                                if insp_vis { theme.accent } else { bar_stroke },
                            ))
                            .corner_radius(CornerRadius::same(5));
                            if ui
                                .add(insp_btn)
                                .on_hover_cursor(CursorIcon::PointingHand)
                                .on_hover_text("Toggle Right Context Inspector (]) — Auto-opens when selecting geometry or tools")
                                .clicked()
                            {
                                if insp_vis {
                                    self.inspector_pinned = false;
                                    self.insp_collapsed = true;
                                } else {
                                    self.inspector_pinned = true;
                                    self.insp_collapsed = false;
                                }
                            }
                        });
                    });
                });
            });

        if let Some(tid) = close_tab_id {
            self.request_close_tab(tid);
        } else if let Some(tid) = switch_tab {
            self.switch_to_tab(tid);
        }
        if let Some(path) = open_recent {
            self.import_file_by_path(std::path::Path::new(&path));
        }
        let _ = scene_tab_title;
    }
}
