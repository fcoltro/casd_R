//! The panels of the workbenches, and the windows for formulas and design variants.

use eframe::egui::{
    self, Align2, Color32, CornerRadius, Pos2, Rect, RichText, Sense, Stroke, Vec2,
};

use crate::app::StudioApp;
use crate::theme::{
    ACCENT, GREEN, ORANGE, RED, StudioTheme, TEAL, accent_button, card_header_band, hairline,
    section_header, soft_button, toggle_button,
};
use crate::workbenches::{ActiveWorkbench, FormulaRow, turbo_rgba};

impl StudioApp {
    /// Returns the currently selected body (or first visible body if none selected).
    pub fn active_target_body_id(&self) -> Option<u64> {
        self.selected_ids
            .first()
            .copied()
            .or_else(|| self.doc.bodies.iter().find(|b| b.in_scene()).map(|b| b.id))
    }

    /// Renders the dedicated right-hand inspector cockpit for any non-Modeling engineering workbench.
    pub fn show_workbench_inspector(&mut self, ui: &mut egui::Ui, theme: &StudioTheme) {
        match self.eng.workbench {
            ActiveWorkbench::Modeling => {}
            ActiveWorkbench::Inspect => self.show_inspect_inspector(ui, theme),
        }
    }

    // ===================== Inspect workbench =====================

    fn show_inspect_inspector(&mut self, ui: &mut egui::Ui, theme: &StudioTheme) {
        card_header_band(ui, theme, "Inspect & Mesh", None);

        let target_id = self.active_target_body_id();

        section_header(ui, "Physical Mass, Distance & Section", None);
        ui.horizontal(|ui| {
            ui.add(
                egui::DragValue::new(&mut self.eng.inspect.density)
                    .range(0.1..=25.0)
                    .speed(0.05)
                    .prefix("ρ: "),
            );
            ui.checkbox(&mut self.eng.inspect.show_principal_axes, "3D Axes");
        });
        ui.columns(2, |c| {
            if accent_button(
                &mut c[0],
                "Mass & Inertia",
                GREEN,
                StudioTheme::contrast_ink(GREEN),
            )
            .clicked()
            {
                if let Some(id) = target_id
                    && let Some(body) = self.doc.bodies.iter().find(|b| b.id == id).cloned()
                {
                    let msg = self.eng.inspect.compute_mass(&body);
                    self.set_toast(msg, false);
                } else {
                    self.set_toast("Select a body first", true);
                }
            }
            if soft_button(&mut c[1], "Measure 2 Bodies", TEAL).clicked() {
                if self.selected_ids.len() >= 2
                    && let (Some(a), Some(b)) = (
                        self.doc
                            .bodies
                            .iter()
                            .find(|x| x.id == self.selected_ids[0])
                            .cloned(),
                        self.doc
                            .bodies
                            .iter()
                            .find(|x| x.id == self.selected_ids[1])
                            .cloned(),
                    )
                {
                    match self.eng.inspect.measure_between(&a, &b) {
                        Ok(msg) => self.set_toast(msg, false),
                        Err(e) => self.set_toast(e, true),
                    }
                } else {
                    self.set_toast("Shift+Click 2 bodies to measure shortest 3D distance", true);
                }
            }
        });
        ui.horizontal(|ui| {
            ui.add(
                egui::DragValue::new(&mut self.eng.inspect.section_z)
                    .speed(0.1)
                    .prefix("Section Z: "),
            );
            if ui.button("Slice Area").clicked()
                && let Some(id) = target_id
                && let Some(body) = self.doc.bodies.iter().find(|b| b.id == id).cloned()
            {
                let msg = self.eng.inspect.compute_section(&body);
                self.set_toast(msg, false);
            }
        });

        if let Some(mp) = &self.eng.inspect.mass_props {
            theme.metric_frame().show(ui, |ui| {
                ui.label(
                    RichText::new(format!(
                        "Vol: {:.4} · Mass: {:.3} · Area: {:.3}",
                        mp.volume, mp.mass, mp.surface_area
                    ))
                    .monospace()
                    .size(9.5),
                );
                ui.label(
                    RichText::new(format!(
                        "CoM: ({:.3}, {:.3}, {:.3})",
                        mp.centroid.x, mp.centroid.y, mp.centroid.z
                    ))
                    .monospace()
                    .size(9.5),
                );
                ui.label(
                    RichText::new(format!(
                        "I_p: [{:.2}, {:.2}, {:.2}]",
                        mp.principal_moments[0], mp.principal_moments[1], mp.principal_moments[2]
                    ))
                    .monospace()
                    .size(9.5)
                    .color(theme.readable_accent(TEAL)),
                );
            });
        }

        hairline(ui, theme);
        section_header(ui, "Draft", None);
        ui.horizontal(|ui| {
            let draft_on = self.shader_mode == 11;
            if toggle_button(ui, theme, "Live GPU Draft (+Z)", draft_on, GREEN).clicked() {
                self.shader_mode = if draft_on { 0 } else { 11 };
            }
            ui.add(
                egui::DragValue::new(&mut self.eng.inspect.min_draft_deg)
                    .range(0.5..=15.0)
                    .speed(0.1)
                    .prefix("Min: ")
                    .suffix("°"),
            );
        });
        hairline(ui, theme);
        section_header(ui, "Mesh QEM Decimation, Remesh & Repair", None);
        ui.columns(2, |c| {
            c[0].add(
                egui::DragValue::new(&mut self.eng.inspect.qem_keep_ratio)
                    .range(0.10..=0.90)
                    .speed(0.05)
                    .prefix("QEM: "),
            );
            c[1].add(
                egui::DragValue::new(&mut self.eng.inspect.remesh_target_edge)
                    .range(0.2..=3.0)
                    .speed(0.05)
                    .prefix("Edge: "),
            );
        });
        ui.columns(3, |c| {
            if c[0].button("Inspect").clicked()
                && let Some(id) = target_id
                && let Some(body) = self.doc.bodies.iter().find(|b| b.id == id).cloned()
            {
                let msg = self.eng.inspect.inspect_mesh_quality(&body);
                self.set_toast(msg, false);
            }
            if soft_button(&mut c[1], "QEM", ORANGE).clicked()
                && let Some(id) = target_id
            {
                match self.eng.inspect.run_qem_decimate(&mut self.doc, id) {
                    Ok(msg) => {
                        self.sync_doc_changed();
                        self.set_toast(msg, false);
                    }
                    Err(e) => self.set_toast(e, true),
                }
            }
            if soft_button(&mut c[2], "Remesh", ACCENT).clicked()
                && let Some(id) = target_id
            {
                match self.eng.inspect.run_isotropic_remesh(&mut self.doc, id) {
                    Ok(msg) => {
                        self.sync_doc_changed();
                        self.set_toast(msg, false);
                    }
                    Err(e) => self.set_toast(e, true),
                }
            }
        });
        if ui.button("Auto-Repair Watertight Mesh").clicked()
            && let Some(id) = target_id
        {
            match self.eng.inspect.run_mesh_repair(&mut self.doc, id) {
                Ok(msg) => {
                    self.sync_doc_changed();
                    self.set_toast(msg, false);
                }
                Err(e) => self.set_toast(e, true),
            }
        }

        hairline(ui, theme);
        self.show_class_a_seam_diagnostics_card(ui, theme);

        theme.metric_frame().show(ui, |ui| {
            ui.label(
                RichText::new(&self.eng.inspect.last_summary)
                    .size(10.0)
                    .color(theme.muted),
            );
        });
    }

    // ===================== Floating 2D Technical Windows & Formula Sheet =====================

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

        egui::Window::new("Design Configurations — Part Family Table")
            .open(&mut open)
            .default_width(820.0)
            .default_height(420.0)
            .resizable(true)
            .show(ctx, |ui| {
                // Top Action Toolbar
                ui.horizontal_wrapped(|ui| {
                    ui.add(
                        egui::TextEdit::singleline(&mut self.eng.configs.new_name)
                            .desired_width(130.0)
                            .hint_text("New variant name..."),
                    );
                    if accent_button(ui, "+ Add Variant", theme.accent, theme.accent_ink).clicked() {
                        add_new_cfg = true;
                    }
                    if soft_button(ui, "3-Size Family", TEAL)
                        .on_hover_text("Auto-generate Compact (0.75×), Default (1.0×), and Heavy-Duty (1.35×) variants")
                        .clicked()
                    {
                        do_gen_family = true;
                    }
                    if soft_button(ui, "↻ Evaluate All", GREEN)
                        .on_hover_text("Rebuild every configuration and work out Mass/Volume telemetry")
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
                    if soft_button(ui, "Batch STEP", ACCENT)
                        .on_hover_text("Export every configuration as a separate STEP AP242 file")
                        .clicked()
                    {
                        do_batch_step = true;
                    }
                    if soft_button(ui, "Batch STL", ORANGE)
                        .on_hover_text("Export every configuration as a separate Binary STL file")
                        .clicked()
                    {
                        do_batch_stl = true;
                    }
                });

                // Material density selector for part-family mass calculation
                ui.horizontal(|ui| {
                    ui.label(RichText::new("Material Density:").size(10.0).color(theme.muted));
                    for (lbl, d) in [
                        ("Al 6061 (2.70)", 2.70_f64),
                        ("Steel 1018 (7.85)", 7.85),
                        ("Ti-6Al-4V (4.43)", 4.43),
                        ("ABS (1.05)", 1.05),
                    ] {
                        let sel = (self.eng.configs.density_g_cm3 - d).abs() < 0.05;
                        if toggle_button(ui, theme, lbl, sel, theme.accent).clicked() {
                            self.eng.configs.density_g_cm3 = d;
                        }
                    }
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
                            ui.label(RichText::new("Active").strong().size(9.8).color(theme.muted));
                            ui.label(RichText::new("Configuration").strong().size(9.8).color(theme.muted));
                            ui.label(RichText::new("Part Number").strong().size(9.8).color(theme.muted));
                            for vn in &var_names {
                                ui.label(
                                    RichText::new(format!("${vn}"))
                                        .monospace()
                                        .strong()
                                        .size(9.6)
                                        .color(theme.readable_accent(TEAL)),
                                );
                            }
                            for (fid, fname) in &feat_cols {
                                let short: String = fname.chars().take(10).collect();
                                ui.label(
                                    RichText::new(format!("@F{fid}"))
                                        .monospace()
                                        .strong()
                                        .size(9.4)
                                        .color(theme.readable_accent(ORANGE)),
                                )
                                .on_hover_text(format!("Suppress/Unsuppress Feature #{fid}: {fname}"));
                                let _ = short;
                            }
                            ui.label(RichText::new("Mass / Status").strong().size(9.8).color(theme.muted));
                            ui.label(RichText::new("Actions").strong().size(9.8).color(theme.muted));
                            ui.end_row();

                            for cfg in &mut self.eng.configs.configs {
                                let is_act = cfg.id == active_id;
                                if ui
                                    .selectable_label(
                                        is_act,
                                        RichText::new(if is_act { "●" } else { "○" })
                                            .size(11.5)
                                            .color(if is_act { theme.accent } else { theme.muted }),
                                    )
                                    .on_hover_text("Activate & Rebuild this Configuration")
                                    .clicked()
                                {
                                    activate_id = Some(cfg.id);
                                }

                                ui.add(egui::TextEdit::singleline(&mut cfg.name).desired_width(102.0));
                                ui.add(egui::TextEdit::singleline(&mut cfg.part_number).desired_width(98.0));

                                // Formula override cells
                                for vn in &var_names {
                                    let base_str = base_formulas
                                        .get(vn)
                                        .map(String::as_str)
                                        .unwrap_or("");
                                    let mut cell = cfg
                                        .formula_overrides
                                        .get(vn)
                                        .cloned()
                                        .unwrap_or_else(|| base_str.to_string());
                                    let te = ui.add(
                                        egui::TextEdit::singleline(&mut cell)
                                            .desired_width(64.0)
                                            .hint_text(base_str),
                                    );
                                    if te.changed() {
                                        let trimmed = cell.trim();
                                        if trimmed.is_empty() || trimmed == base_str.trim() {
                                            cfg.formula_overrides.remove(vn);
                                        } else {
                                            cfg.formula_overrides.insert(vn.clone(), trimmed.to_string());
                                        }
                                    }
                                    if te.lost_focus() && is_act && ui.input(|i| i.key_pressed(egui::Key::Enter)) {
                                        activate_id = Some(cfg.id);
                                    }
                                }

                                // Per-feature suppression checkboxes (checked = ACTIVE, unchecked = SUPPRESSED)
                                for (fid, fname) in &feat_cols {
                                    let mut active_feat = !cfg
                                        .suppressed_features
                                        .get(fid)
                                        .copied()
                                        .unwrap_or(false);
                                    if ui
                                        .checkbox(&mut active_feat, "")
                                        .on_hover_text(format!(
                                            "Feature #{fid} ({fname}): {}",
                                            if active_feat { "Active (click to suppress in this variant)" } else { "Suppressed (click to unsuppress)" }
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

                                // Mass & rebuild health telemetry
                                let status_txt = match (cfg.cached_mass_g, cfg.cached_errors) {
                                    (Some(m), 0) => format!("{m:.1} g · OK"),
                                    (Some(m), e) => format!("{m:.1} g · {e} err"),
                                    (None, _) => "Not evaluated".into(),
                                };
                                let st_col = if cfg.cached_errors > 0 {
                                    theme.readable_accent(RED)
                                } else if cfg.cached_mass_g.is_some() {
                                    theme.readable_accent(GREEN)
                                } else {
                                    theme.muted
                                };
                                ui.label(RichText::new(status_txt).monospace().size(9.6).color(st_col));

                                ui.horizontal(|ui| {
                                    if ui.small_button("Apply").on_hover_text("Activate & Rebuild").clicked() {
                                        activate_id = Some(cfg.id);
                                    }
                                    if ui.small_button("Dup").on_hover_text("Duplicate Variant").clicked() {
                                        duplicate_id = Some(cfg.id);
                                    }
                                    if cfg_len > 1
                                        && ui
                                            .small_button(RichText::new("×").color(theme.readable_accent(RED)))
                                            .on_hover_text("Delete Variant")
                                            .clicked()
                                    {
                                        delete_id = Some(cfg.id);
                                    }
                                });
                                ui.end_row();
                            }
                        });
                });

                hairline(ui, theme);
                ui.horizontal(|ui| {
                    ui.label(
                        RichText::new(&self.eng.configs.last_status)
                            .monospace()
                            .size(9.6)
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
            self.batch_export_configs_dialog(crate::configs::BatchExportFormat::StepAp242);
        } else if do_batch_stl {
            self.batch_export_configs_dialog(crate::configs::BatchExportFormat::BinaryStl);
        }
    }

    /// A color bar in the bottom-left viewport corner
    /// for the draft and curvature maps.
    pub fn show_engineering_contour_legend(&self, ctx: &egui::Context) {
        let Some(info) = self.eng.active_contour_legend(self.shader_mode) else {
            return;
        };
        let theme = self.theme();
        egui::Area::new(egui::Id::unique("aether_eng_contour_legend"))
            .anchor(
                Align2::LEFT_BOTTOM,
                Vec2::new(12.0, -(crate::ribbon::HISTORY_BAR_H + 12.0)),
            )
            .interactable(false)
            .show(ctx, |ui| {
                theme.modal_frame(8).show(ui, |ui| {
                    ui.set_width(198.0);
                    let badge_ref = info.badge.as_ref().map(|(s, c)| (s.as_str(), *c));
                    section_header(ui, &info.title, badge_ref);

                    if info.is_draft {
                        let d = info.draft_min_deg;
                        for (col, lbl) in [
                            (
                                Color32::from_rgb(46, 209, 117),
                                format!("≥ +{d:.1}°  Positive Draft"),
                            ),
                            (
                                Color32::from_rgb(245, 189, 41),
                                format!("±{d:.1}°    Vertical / Risk"),
                            ),
                            (
                                Color32::from_rgb(235, 61, 66),
                                format!("≤ −{d:.1}°  Undercut"),
                            ),
                        ] {
                            ui.horizontal(|ui| {
                                let (sw, _) =
                                    ui.allocate_exact_size(Vec2::splat(10.0), Sense::hover());
                                ui.painter().rect_filled(sw, CornerRadius::same(2), col);
                                ui.label(
                                    RichText::new(lbl).monospace().size(9.6).color(theme.text),
                                );
                            });
                        }
                    } else {
                        // Smooth 24-band scientific Turbo color gradient bar
                        let (bar_rect, _) =
                            ui.allocate_exact_size(Vec2::new(192.0, 14.0), Sense::hover());
                        let p = ui.painter();
                        let bands = 24usize;
                        let bw = bar_rect.width() / bands as f32;
                        for i in 0..bands {
                            let t = (i as f64 + 0.5) / bands as f64;
                            let rgba = turbo_rgba(t, 1.0);
                            let col = Color32::from_rgb(
                                (rgba[0] * 255.0) as u8,
                                (rgba[1] * 255.0) as u8,
                                (rgba[2] * 255.0) as u8,
                            );
                            let seg = Rect::from_min_max(
                                Pos2::new(bar_rect.left() + i as f32 * bw, bar_rect.top()),
                                Pos2::new(
                                    bar_rect.left() + (i + 1) as f32 * bw + 0.5,
                                    bar_rect.bottom(),
                                ),
                            );
                            p.rect_filled(seg, CornerRadius::ZERO, col);
                        }
                        p.rect_stroke(
                            bar_rect,
                            CornerRadius::same(3),
                            Stroke::new(1.0, theme.border),
                            egui::StrokeKind::Inside,
                        );

                        let mid = 0.5 * (info.min_val + info.max_val);
                        let fmt_v = |v: f64| {
                            if v.abs() > 0.0 && v.abs() < 1e-2 {
                                format!("{v:.2e}")
                            } else {
                                format!("{v:.2}")
                            }
                        };
                        ui.horizontal(|ui| {
                            ui.label(
                                RichText::new(fmt_v(info.min_val))
                                    .monospace()
                                    .size(9.2)
                                    .color(theme.muted),
                            );
                            ui.with_layout(
                                egui::Layout::right_to_left(egui::Align::Center),
                                |ui| {
                                    ui.label(
                                        RichText::new(format!(
                                            "{} {}",
                                            fmt_v(info.max_val),
                                            info.unit_label
                                        ))
                                        .monospace()
                                        .strong()
                                        .size(9.2)
                                        .color(theme.text),
                                    );
                                    ui.add_space(16.0);
                                    ui.label(
                                        RichText::new(fmt_v(mid))
                                            .monospace()
                                            .size(9.2)
                                            .color(theme.muted),
                                    );
                                },
                            );
                        });
                    }
                });
            });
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

        egui::Window::new("fx Symbolic Formula & Parameter Sheet")
            .open(&mut open)
            .resizable(true)
            .default_width(430.0)
            .default_pos(Pos2::new(290.0, crate::ribbon::TOP_CHROME_H + 14.0))
            .show(ctx, |ui| {
                ui.label(
                    RichText::new("Live equation solver (+, -, *, /, ^, sin/cos/tan/sqrt/min/max/rad/deg/pi) — click `fx` beside a number to use it")
                        .size(9.8)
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
                            ui.label(RichText::new(format!("→ {val_txt}")).monospace().size(10.2).color(theme.readable_accent(TEAL)));
                            if ui.small_button("×").clicked() {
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
                    if soft_button(ui, "+ Add", TEAL).clicked()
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
                    ui.label(RichText::new(format!("⚠ {err}")).size(10.2).color(theme.readable_accent(RED)));
                } else {
                    ui.horizontal(|ui| {
                        ui.label(RichText::new("✓ All equations solved cleanly").size(10.0).color(theme.readable_accent(GREEN)));
                        if linked_feat_count > 0
                            && soft_button(
                                ui,
                                &format!("↻ Rebuild ({linked_feat_count} fx)"),
                                TEAL,
                            )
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
