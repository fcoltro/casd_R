//! The panel of the workbench *Inspect*.

use eframe::egui::{
    self, Align2, Color32, CornerRadius, Pos2, Rect, RichText, Sense, Stroke, Vec2,
};

use crate::analysis::inspect::turbo_rgba;
use crate::app::state::StudioApp;
use crate::app::workbench::ActiveWorkbench;
use crate::objects::kind::BodyKind;
use crate::ui::controls::button_row;
use crate::ui::theme::font;
use crate::ui::theme::{
    StudioTheme, card_header_band, hairline, prop_row, section_header, soft_button, toggle_button,
};

/// Measured values, one in a line, under the name of what they belong to.
fn result_box(ui: &mut egui::Ui, theme: &StudioTheme, title: &str, lines: &[(&str, String)]) {
    theme.metric_frame().show(ui, |ui| {
        ui.spacing_mut().item_spacing.y = 3.0;
        let small = |text: &str| RichText::new(text).size(font::SMALL);
        ui.add(egui::Label::new(small(title).color(theme.muted)).truncate());
        for (name, value) in lines {
            ui.horizontal(|ui| {
                ui.label(small(name).color(theme.muted));
                ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
                    ui.label(small(value).color(theme.text));
                });
            });
        }
    });
}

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
        self.eng.inspect.follow(&self.doc, self.doc_rev);
        let target = self
            .active_target_body_id()
            .and_then(|id| self.doc.body(id))
            .cloned();
        let name = target.as_ref().map_or("Nothing here yet", |b| &b.name);
        card_header_band(ui, theme, name, None);

        section_header(ui, "Measure", None);
        button_row(ui, 2, |c| {
            if soft_button(&mut c[0], "Volume")
                .on_hover_text("Volume, mass and centre of a closed object")
                .clicked()
            {
                self.exec_workbench_ribbon_op("insp_mass");
            }
            if soft_button(&mut c[1], "Distance")
                .on_hover_text("The shortest way between two selected objects")
                .clicked()
            {
                self.exec_workbench_ribbon_op("insp_dist");
            }
        });
        self.show_distance(ui, theme);
        self.show_volume(ui, theme);

        hairline(ui, theme);
        let unit = self.eng.unit;
        let (k, suffix) = (unit.factor(), unit.suffix());
        section_header(ui, "Section", None);
        let mut height = self.eng.inspect.section_z * k;
        prop_row(ui, theme, "Height", |ui| {
            let value = egui::DragValue::new(&mut height)
                .speed(0.05 * k)
                .max_decimals(4)
                .suffix(format!(" {suffix}"));
            if ui.add(value).changed() {
                self.eng.inspect.section_z = height / k;
            }
            if soft_button(ui, "Cut")
                .on_hover_text("The outline of the object at this height, and its area")
                .clicked()
                && let Some(b) = &target
                && let Err(e) = self.eng.inspect.measure_section(b)
            {
                self.set_toast(e, true);
            }
        });
        if let Some((id, cut)) = &self.eng.inspect.section {
            let loops = match cut.loops_3d.len() {
                0 => "Nothing at this height".to_owned(),
                1 => "1 outline".to_owned(),
                n => format!("{n} outlines"),
            };
            let name = self.doc.body(*id).map_or("", |b| &b.name);
            let area = format!("{:.4} {suffix}²", cut.total_area * k * k);
            result_box(ui, theme, name, &[("Outlines", loops), ("Area", area)]);
        }

        hairline(ui, theme);
        section_header(ui, "Draft", None);
        prop_row(ui, theme, "At least", |ui| {
            ui.add(
                egui::DragValue::new(&mut self.eng.inspect.min_draft_deg)
                    .range(0.5..=15.0)
                    .speed(0.1)
                    .suffix("°"),
            );
            let on = self.shader_mode == 11;
            if toggle_button(ui, theme, "Show", on)
                .on_hover_text("Colors what leans enough to leave a mould upwards")
                .clicked()
            {
                self.shader_mode = if on { 0 } else { 11 };
            }
        });

        if let Some(b) = target.filter(|b| matches!(b.kind, BodyKind::PolygonMesh { .. })) {
            self.show_mesh_tools(ui, theme, b.id);
        }
    }

    /// The last measured distance.
    pub(crate) fn show_distance(&self, ui: &mut egui::Ui, theme: &StudioTheme) {
        let Some((ids, way)) = &self.eng.inspect.distance else {
            return;
        };
        let (k, suffix) = (self.eng.unit.factor(), self.eng.unit.suffix());
        let name = |id: &u64| self.doc.body(*id).map_or("", |b| &b.name);
        let about = if way.exact { "" } else { "≈ " };
        let far = match way.length() {
            d if d < 1e-7 => "0, they touch".to_owned(),
            d => format!("{about}{:.4} {suffix}", d * k),
        };
        let by = (way.to - way.from) * k;
        let along = format!("{:.3} · {:.3} · {:.3}", by.x, by.y, by.z);
        let title = format!("{} to {}", name(&ids[0]), name(&ids[1]));
        result_box(
            ui,
            theme,
            &title,
            &[("Shortest", far), ("X · Y · Z", along)],
        );
    }

    fn show_volume(&mut self, ui: &mut egui::Ui, theme: &StudioTheme) {
        let Some((id, found)) = &self.eng.inspect.volume else {
            return;
        };
        let (k, suffix) = (self.eng.unit.factor(), self.eng.unit.suffix());
        let at = found.centroid * k;
        let lines = [
            (
                "Volume",
                format!("{:.4} {suffix}³", found.volume.abs() * k * k * k),
            ),
            (
                "Area",
                format!("{:.4} {suffix}²", found.surface_area * k * k),
            ),
            ("Mass", format!("{:.4} g", found.mass.abs())),
            ("Centre", format!("{:.3} · {:.3} · {:.3}", at.x, at.y, at.z)),
        ];
        let name = self.doc.body(*id).map_or("", |b| &b.name);
        result_box(ui, theme, name, &lines);
        let inspect = &mut self.eng.inspect;
        prop_row(ui, theme, "Density", |ui| {
            ui.add(
                egui::DragValue::new(&mut inspect.density)
                    .range(0.01..=25.0)
                    .speed(0.02)
                    .suffix(" g/cm³"),
            );
        });
        ui.checkbox(&mut inspect.show_principal_axes, "Show its main axes");
    }

    /// What can be done with a mesh. Surfaces stay surfaces.
    fn show_mesh_tools(&mut self, ui: &mut egui::Ui, theme: &StudioTheme, id: u64) {
        hairline(ui, theme);
        section_header(ui, "Mesh", None);
        let mut result = None;
        let inspect = &mut self.eng.inspect;
        let doc = &mut self.doc;
        prop_row(ui, theme, "Keep", |ui| {
            let mut percent = inspect.qem_keep_ratio * 100.0;
            let value = egui::DragValue::new(&mut percent)
                .range(10.0..=90.0)
                .max_decimals(0)
                .suffix(" %");
            if ui.add(value).changed() {
                inspect.qem_keep_ratio = percent / 100.0;
            }
            if soft_button(ui, "Fewer Triangles").clicked() {
                result = Some(inspect.run_qem_decimate(doc, id));
            }
        });
        let unit = self.eng.unit;
        prop_row(ui, theme, "Edges", |ui| {
            let k = unit.factor();
            let mut edge = inspect.remesh_target_edge * k;
            let value = egui::DragValue::new(&mut edge)
                .range(0.15 * k..=4.0 * k)
                .speed(0.01 * k)
                .suffix(format!(" {}", unit.suffix()));
            if ui.add(value).changed() {
                inspect.remesh_target_edge = edge / k;
            }
            if soft_button(ui, "Even Triangles").clicked() {
                result = Some(inspect.run_isotropic_remesh(doc, id));
            }
        });
        if soft_button(ui, "Repair")
            .on_hover_text("Joins points that lie together and turns all triangles outwards")
            .clicked()
        {
            result = Some(inspect.run_mesh_repair(doc, id));
        }
        match result {
            Some(Ok(message)) => {
                self.sync_doc_changed();
                self.set_toast(message, false);
            }
            Some(Err(e)) => self.set_toast(e, true),
            None => {}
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
