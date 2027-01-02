//! The panel of the workbench *Inspect*.

use eframe::egui::{
    self, Align2, Color32, CornerRadius, Pos2, Rect, RichText, Sense, Stroke, Vec2,
};

use crate::analysis::inspect::turbo_rgba;
use crate::app::state::StudioApp;
use crate::app::workbench::ActiveWorkbench;
use crate::ui::controls::button_row;
use crate::ui::theme::font;
use crate::ui::theme::{
    StudioTheme, TEAL, card_header_band, hairline, main_button, section_header, soft_button,
    toggle_button,
};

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
        button_row(ui, 2, |c| {
            if main_button(&mut c[0], "Mass & Inertia").clicked() {
                if let Some(id) = target_id
                    && let Some(body) = self.doc.bodies.iter().find(|b| b.id == id).cloned()
                {
                    let msg = self.eng.inspect.compute_mass(&body);
                    self.set_toast(msg, false);
                } else {
                    self.set_toast("Select an object first", true);
                }
            }
            if soft_button(&mut c[1], "Measure 2 Objects").clicked() {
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
                    self.set_toast(
                        "Shift+Click 2 objects to measure shortest 3D distance",
                        true,
                    );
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
                    .size(font::SMALL),
                );
                ui.label(
                    RichText::new(format!(
                        "CoM: ({:.3}, {:.3}, {:.3})",
                        mp.centroid.x, mp.centroid.y, mp.centroid.z
                    ))
                    .monospace()
                    .size(font::SMALL),
                );
                ui.label(
                    RichText::new(format!(
                        "I_p: [{:.2}, {:.2}, {:.2}]",
                        mp.principal_moments[0], mp.principal_moments[1], mp.principal_moments[2]
                    ))
                    .monospace()
                    .size(font::SMALL)
                    .color(theme.readable_accent(TEAL)),
                );
            });
        }

        hairline(ui, theme);
        section_header(ui, "Draft", None);
        ui.horizontal(|ui| {
            let draft_on = self.shader_mode == 11;
            if toggle_button(ui, theme, "Live GPU Draft (+Z)", draft_on).clicked() {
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
        button_row(ui, 2, |c| {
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
        button_row(ui, 3, |c| {
            if c[0].button("Inspect").clicked()
                && let Some(id) = target_id
                && let Some(body) = self.doc.bodies.iter().find(|b| b.id == id).cloned()
            {
                let msg = self.eng.inspect.inspect_mesh_quality(&body);
                self.set_toast(msg, false);
            }
            if soft_button(&mut c[1], "QEM").clicked()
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
            if soft_button(&mut c[2], "Remesh").clicked()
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
        if soft_button(ui, "Check Continuity")
            .on_hover_text("How smoothly these surfaces meet, kept up to date")
            .clicked()
        {
            self.run_action("class_a_analyze");
        }

        theme.metric_frame().show(ui, |ui| {
            ui.label(
                RichText::new(&self.eng.inspect.last_summary)
                    .size(font::SMALL)
                    .color(theme.muted),
            );
        });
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
                Vec2::new(12.0, -(crate::ui::ribbon::tabs::HISTORY_BAR_H + 12.0)),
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
                                    RichText::new(lbl)
                                        .monospace()
                                        .size(font::SMALL)
                                        .color(theme.text),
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
                                    .size(font::SMALL)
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
                                        .size(font::SMALL)
                                        .color(theme.text),
                                    );
                                    ui.add_space(16.0);
                                    ui.label(
                                        RichText::new(fmt_v(mid))
                                            .monospace()
                                            .size(font::SMALL)
                                            .color(theme.muted),
                                    );
                                },
                            );
                        });
                    }
                });
            });
    }
}
