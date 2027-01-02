//! The windows with the formulas and the variants.

use eframe::egui::{self, Pos2, RichText, Vec2};

use crate::app::state::StudioApp;
use crate::parameters::sheet::FormulaRow;
use crate::ui::icons::simple::{CadIcon, icon_button};
use crate::ui::theme::font;
use crate::ui::theme::{
    GREEN, ORANGE, RED, StudioTheme, TEAL, hairline, main_button, soft_button, toggle_button,
};

impl StudioApp {
    /// Renders all open floating engineering sub-windows:
    /// - `fx` Symbolic Formula Sheet (`ParamSheet`)
    /// - Design Configurations / Part Family Table
    pub fn show_engineering_windows(&mut self, ctx: &egui::Context) {
        let theme = self.theme();
        self.show_formula_sheet_window(ctx, &theme);
        self.show_design_table_window(ctx, &theme);
    }

    /// Renders the interactive Multi-Variant Design Configurations / Part Families Table window:
    /// per-variant `fx` formula overrides, per-feature suppression matrix, live mass/volume
    /// comparison, CSV import/export, and batch STEP AP242 / Binary STL export.
    fn show_design_table_window(&mut self, ctx: &egui::Context, theme: &StudioTheme) {
        if !self.eng.configs.open {
            return;
        }
        self.eng
            .configs
            .capture_baseline_formulas(&self.eng.formulas);

        let mut open = self.eng.configs.open;
        let mut activate_id: Option<u64> = None;
        let mut duplicate_id: Option<u64> = None;
        let mut delete_id: Option<u64> = None;
        let mut do_eval_all = false;
        let mut do_gen_family = false;
        let mut do_export_csv = false;
        let mut do_import_csv = false;
        let mut do_batch_step = false;
        let mut do_batch_stl = false;
        let mut add_new_cfg = false;

        let var_names: Vec<String> = self
            .eng
            .formulas
            .rows
            .iter()
            .map(|r| r.name.trim().to_string())
            .filter(|s| !s.is_empty())
            .take(6)
            .collect();
        let feat_cols: Vec<(u64, String)> = self
            .doc
            .features
            .iter()
            .take(6)
            .map(|f| (f.id, f.name.clone()))
            .collect();
        let active_id = self.eng.configs.active_id;

        // At the bottom, where a wide and low window covers least.
        let area = self.free_area(ctx.content_rect());
        egui::Window::new("Configurations")
            .open(&mut open)
            .pivot(egui::Align2::LEFT_BOTTOM)
            .default_pos(area.left_bottom())
            .default_width(area.width().min(1140.0))
            .default_height(420.0)
            .resizable(true)
            .show(ctx, |ui| {
                // Top Action Toolbar
                ui.horizontal_wrapped(|ui| {
                    ui.add(
                        egui::TextEdit::singleline(&mut self.eng.configs.new_name)
                            .desired_width(160.0)
                            .hint_text("Name of a new variant"),
                    );
                    if main_button(ui, "Add").clicked() {
                        add_new_cfg = true;
                    }
                    if soft_button(ui, "Add Three Sizes")
                        .on_hover_text("Add a small (0.75×), a normal and a large (1.35×) variant")
                        .clicked()
                    {
                        do_gen_family = true;
                    }
                    if soft_button(ui, "Work Out Masses")
                        .on_hover_text("Build every variant and show its mass")
                        .clicked()
                    {
                        do_eval_all = true;
                    }
                    ui.separator();
                    if ui.button("Export CSV").clicked() {
                        do_export_csv = true;
                    }
                    if ui.button("Import CSV").clicked() {
                        do_import_csv = true;
                    }
                    if soft_button(ui, "All to STEP")
                        .on_hover_text("Save each variant as a STEP file of its own")
                        .clicked()
                    {
                        do_batch_step = true;
                    }
                    if soft_button(ui, "All to STL")
                        .on_hover_text("Save each variant as an STL file of its own")
                        .clicked()
                    {
                        do_batch_stl = true;
                    }
                });

                // Material density selector for part-family mass calculation
                ui.horizontal(|ui| {
                    ui.label(
                        RichText::new("Material")
                            .size(font::SMALL)
                            .color(theme.muted),
                    );
                    for (lbl, d) in [
                        ("Aluminum 2.70", 2.70_f64),
                        ("Steel 7.85", 7.85),
                        ("Titanium 4.43", 4.43),
                        ("ABS 1.05", 1.05),
                    ] {
                        let sel = (self.eng.configs.density_g_cm3 - d).abs() < 0.05;
                        if toggle_button(ui, theme, lbl, sel).clicked() {
                            self.eng.configs.density_g_cm3 = d;
                        }
                    }
                    ui.label(RichText::new("g/cm³").size(font::SMALL).color(theme.muted));
                });
                hairline(ui, theme);

                // Part Family Matrix Grid
                let base_formulas = self.eng.configs.base_formulas.clone();
                let cfg_len = self.eng.configs.configs.len();
                egui::ScrollArea::both().max_height(265.0).show(ui, |ui| {
                    egui::Grid::new("aether_design_table_grid")
                        .striped(true)
                        .spacing(Vec2::new(8.0, 5.0))
                        .show(ui, |ui| {
                            // Header Row
                            ui.label(RichText::new("").size(font::SMALL).color(theme.muted));
                            ui.label(
                                RichText::new("Variant")
                                    .size(font::SMALL)
                                    .color(theme.muted),
                            );
                            ui.label(
                                RichText::new("Part number")
                                    .size(font::SMALL)
                                    .color(theme.muted),
                            );
                            ui.label(RichText::new("Mass").size(font::SMALL).color(theme.muted));
                            ui.label(RichText::new("").size(font::SMALL).color(theme.muted));
                            for vn in &var_names {
                                ui.label(
                                    RichText::new(vn)
                                        .size(font::SMALL)
                                        .color(theme.readable_accent(TEAL)),
                                );
                            }
                            for (fid, fname) in &feat_cols {
                                let short: String = fname.chars().take(12).collect();
                                ui.label(
                                    RichText::new(short)
                                        .size(font::SMALL)
                                        .color(theme.readable_accent(ORANGE)),
                                )
                                .on_hover_text(format!(
                                    "Whether the variant has step {fid}, {fname}"
                                ));
                            }
                            ui.end_row();

                            for cfg in &mut self.eng.configs.configs {
                                let is_act = cfg.id == active_id;
                                if ui
                                    .selectable_label(
                                        is_act,
                                        RichText::new(if is_act { "●" } else { "○" })
                                            .size(font::TEXT)
                                            .color(if is_act { theme.accent } else { theme.muted }),
                                    )
                                    .on_hover_text("Show this variant")
                                    .clicked()
                                {
                                    activate_id = Some(cfg.id);
                                }

                                ui.add(
                                    egui::TextEdit::singleline(&mut cfg.name)
                                        .min_size(Vec2::new(124.0, 0.0)),
                                );
                                ui.add(
                                    egui::TextEdit::singleline(&mut cfg.part_number)
                                        .min_size(Vec2::new(124.0, 0.0)),
                                );

                                // Before the formulas, which may reach beyond the window.
                                let status_txt = match (cfg.cached_mass_g, cfg.cached_errors) {
                                    (Some(m), 0) => format!("{m:.1} g"),
                                    (Some(m), e) => format!("{m:.1} g · {e} failed"),
                                    (None, _) => "–".into(),
                                };
                                let st_col = if cfg.cached_errors > 0 {
                                    theme.readable_accent(RED)
                                } else if cfg.cached_mass_g.is_some() {
                                    theme.readable_accent(GREEN)
                                } else {
                                    theme.muted
                                };
                                ui.label(RichText::new(status_txt).size(font::SMALL).color(st_col));

                                ui.horizontal(|ui| {
                                    if ui.button("Duplicate").clicked() {
                                        duplicate_id = Some(cfg.id);
                                    }
                                    if cfg_len > 1
                                        && icon_button(
                                            ui,
                                            theme,
                                            CadIcon::Close,
                                            24.0,
                                            Some(theme.muted),
                                            false,
                                            "Delete this variant",
                                        )
                                        .clicked()
                                    {
                                        delete_id = Some(cfg.id);
                                    }
                                });
                                // Formula override cells
                                for vn in &var_names {
                                    let base_str =
                                        base_formulas.get(vn).map(String::as_str).unwrap_or("");
                                    let mut cell = cfg
                                        .formula_overrides
                                        .get(vn)
                                        .cloned()
                                        .unwrap_or_else(|| base_str.to_string());
                                    // Wide enough to read the formula, as far as there is room.
                                    let width = ui.fonts_mut(|f| {
                                        let font = egui::FontId::proportional(font::TEXT);
                                        f.layout_no_wrap(cell.clone(), font, theme.text).size().x
                                    });
                                    let te = ui.add(
                                        egui::TextEdit::singleline(&mut cell)
                                            .min_size(Vec2::new(
                                                (width + 22.0).clamp(64.0, 180.0),
                                                0.0,
                                            ))
                                            .hint_text(base_str),
                                    );
                                    if te.changed() {
                                        let trimmed = cell.trim();
                                        if trimmed.is_empty() || trimmed == base_str.trim() {
                                            cfg.formula_overrides.remove(vn);
                                        } else {
                                            cfg.formula_overrides
                                                .insert(vn.clone(), trimmed.to_string());
                                        }
                                    }
                                    if te.lost_focus()
                                        && is_act
                                        && ui.input(|i| i.key_pressed(egui::Key::Enter))
                                    {
                                        activate_id = Some(cfg.id);
                                    }
                                }

                                // Per-feature suppression checkboxes (checked = ACTIVE, unchecked = SUPPRESSED)
                                for (fid, fname) in &feat_cols {
                                    let mut active_feat =
                                        !cfg.suppressed_features.get(fid).copied().unwrap_or(false);
                                    if ui
                                        .checkbox(&mut active_feat, "")
                                        .on_hover_text(format!(
                                            "Step {fid}, {fname}: {}",
                                            if active_feat {
                                                "in this variant"
                                            } else {
                                                "left out of this variant"
                                            }
                                        ))
                                        .changed()
                                    {
                                        if active_feat {
                                            cfg.suppressed_features.remove(fid);
                                        } else {
                                            cfg.suppressed_features.insert(*fid, true);
                                        }
                                        if is_act {
                                            activate_id = Some(cfg.id);
                                        }
                                    }
                                }

                                ui.end_row();
                            }
                        });
                });

                hairline(ui, theme);
                ui.horizontal(|ui| {
                    ui.label(
                        RichText::new(&self.eng.configs.last_status)
                            .size(font::SMALL)
                            .color(theme.muted),
                    );
                });
            });

        self.eng.configs.open = open;

        if add_new_cfg {
            let raw = std::mem::take(&mut self.eng.configs.new_name);
            let name = if raw.trim().is_empty() {
                format!("Variant {}", self.eng.configs.next_id)
            } else {
                raw.trim().to_string()
            };
            let pn = format!("AETH-100-V{}", self.eng.configs.next_id);
            let new_id = self.eng.configs.add_configuration(name, pn, true);
            self.activate_configuration(new_id);
        } else if let Some(did) = duplicate_id {
            if let Some(src) = self
                .eng
                .configs
                .configs
                .iter()
                .find(|c| c.id == did)
                .cloned()
            {
                let nid = self.eng.configs.add_configuration(
                    format!("{} Copy", src.name),
                    format!("{}-2", src.part_number),
                    false,
                );
                if let Some(dst) = self.eng.configs.configs.iter_mut().find(|c| c.id == nid) {
                    dst.formula_overrides = src.formula_overrides;
                    dst.suppressed_features = src.suppressed_features;
                    dst.description = src.description;
                }
            }
        } else if let Some(del_id) = delete_id {
            match self.eng.configs.delete_configuration(del_id) {
                Ok(msg) => {
                    let cur = self.eng.configs.active_id;
                    self.activate_configuration(cur);
                    self.set_toast(msg, false);
                }
                Err(e) => self.set_toast(e, true),
            }
        } else if let Some(aid) = activate_id {
            self.activate_configuration(aid);
        } else if do_gen_family {
            let msg = self
                .eng
                .configs
                .generate_three_size_family(&self.eng.formulas);
            self.evaluate_all_configurations();
            self.set_toast(msg, false);
        } else if do_eval_all {
            self.evaluate_all_configurations();
        } else if do_export_csv {
            self.export_design_table_csv_dialog();
        } else if do_import_csv {
            self.import_design_table_csv_dialog();
        } else if do_batch_step {
            self.batch_export_configs_dialog(
                crate::parameters::variants::BatchExportFormat::StepAp242,
            );
        } else if do_batch_stl {
            self.batch_export_configs_dialog(
                crate::parameters::variants::BatchExportFormat::BinaryStl,
            );
        }
    }

    fn show_formula_sheet_window(&mut self, ctx: &egui::Context, theme: &StudioTheme) {
        if !self.eng.formulas.open {
            return;
        }
        let mut open = self.eng.formulas.open;
        let mut changed = false;
        let mut del_idx: Option<usize> = None;
        let mut rebuild_linked = false;
        let linked_feat_count = self
            .doc
            .features
            .iter()
            .filter(|f| f.has_fx_bindings())
            .count();

        egui::Window::new("Parameters (fx)")
            .open(&mut open)
            .resizable(true)
            .default_width(430.0)
            .default_pos(Pos2::new(330.0, crate::ui::ribbon::tabs::TOP_CHROME_H + 14.0))
            .show(ctx, |ui| {
                ui.label(
                    RichText::new("Names for numbers, which can use each other: + - * / ^ sin cos tan sqrt min max rad deg pi. Click fx beside a number to use one.")
                        .size(font::SMALL)
                        .color(theme.muted),
                );
                hairline(ui, theme);

                egui::ScrollArea::vertical().max_height(220.0).show(ui, |ui| {
                    for (i, row) in self.eng.formulas.rows.iter_mut().enumerate() {
                        ui.horizontal(|ui| {
                            let r1 = ui.add(egui::TextEdit::singleline(&mut row.name).desired_width(92.0));
                            ui.label(RichText::new("=").monospace().color(theme.muted));
                            let r2 = ui.add(egui::TextEdit::singleline(&mut row.expr).desired_width(172.0));
                            if r1.changed() || r2.changed() {
                                changed = true;
                            }
                            let val_txt = self
                                .eng
                                .formulas
                                .evaluated
                                .get(row.name.trim())
                                .map(|v| format!("{v:.3}"))
                                .unwrap_or_else(|| "ERR".into());
                            ui.label(RichText::new(format!("→ {val_txt}")).monospace().size(font::SMALL).color(theme.readable_accent(TEAL)));
                            if ui.button("×").clicked() {
                                del_idx = Some(i);
                            }
                        });
                    }
                });

                if let Some(i) = del_idx {
                    self.eng.formulas.rows.remove(i);
                    changed = true;
                }

                ui.horizontal(|ui| {
                    ui.add(egui::TextEdit::singleline(&mut self.eng.formulas.new_name).desired_width(92.0).hint_text("param_name"));
                    ui.label("=");
                    ui.add(egui::TextEdit::singleline(&mut self.eng.formulas.new_expr).desired_width(172.0).hint_text("e.g. base_w * 0.5"));
                    if soft_button(ui, "+ Add").clicked()
                        && !self.eng.formulas.new_name.trim().is_empty()
                        && !self.eng.formulas.new_expr.trim().is_empty()
                    {
                        let n = std::mem::take(&mut self.eng.formulas.new_name);
                        let e = std::mem::take(&mut self.eng.formulas.new_expr);
                        self.eng.formulas.rows.push(FormulaRow { name: n, expr: e });
                        changed = true;
                    }
                });

                if changed {
                    self.eng.formulas.recompute();
                    self.eng.configs.sync_formula_edit_to_active(&self.eng.formulas);
                    if self.eng.formulas.error.is_none() && self.doc.has_fx_bound_features() {
                        rebuild_linked = true;
                    }
                }

                if let Some(err) = &self.eng.formulas.error {
                    ui.label(RichText::new(format!("⚠ {err}")).size(font::SMALL).color(theme.readable_accent(RED)));
                } else {
                    ui.horizontal(|ui| {
                        ui.label(RichText::new("✓ All equations solved cleanly").size(font::SMALL).color(theme.readable_accent(GREEN)));
                        if linked_feat_count > 0
                            && soft_button(
                                ui,
                                &format!("↻ Rebuild ({linked_feat_count} fx)"))
                            .clicked()
                        {
                            rebuild_linked = true;
                        }
                    });
                }
            });

        self.eng.formulas.open = open;
        if rebuild_linked {
            self.rebuild_parametric_features();
        }
    }
}
