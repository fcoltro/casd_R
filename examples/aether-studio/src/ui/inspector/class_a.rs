//! The continuity of selected surfaces.

use eframe::egui::{self, CornerRadius, Margin, RichText, Stroke};
use kernel_class_a::Continuity;

use crate::analysis::seams::SeamCombMetric;
use crate::app::state::StudioApp;
use crate::ui::controls::button_row;
use crate::ui::theme::font;
use crate::ui::theme::{GREEN, RED, StudioTheme, TEAL, section_header, soft_button, toggle_button};

impl StudioApp {
    /// Reusable Class-A Seam Continuity Diagnostics, Reflection Shaders & 3D Comb Cockpit.
    pub(crate) fn show_class_a_seam_diagnostics_card(
        &mut self,
        ui: &mut egui::Ui,
        theme: &StudioTheme,
    ) {
        section_header(
            ui,
            "Class-A Seam Continuity & Reflection",
            Some(("Live 3D", TEAL)),
        );
        button_row(ui, 4, |c| {
            for (i, (lv, lbl)) in [
                (Continuity::G0, "G0"),
                (Continuity::G1, "G1"),
                (Continuity::G2, "G2"),
                (Continuity::G3, "G3"),
            ]
            .into_iter()
            .enumerate()
            {
                if toggle_button(&mut c[i], theme, lbl, self.eng.class_a.target_level == lv)
                    .clicked()
                {
                    self.eng.class_a.target_level = lv;
                }
            }
        });
        button_row(ui, 2, |c| {
            if soft_button(&mut c[0], "Analyze Seams").clicked() {
                self.run_action("class_a_analyze");
            }
            if c[1].button("Clear Overlays").clicked() {
                self.eng.class_a.clear_seams();
            }
        });

        let mut select_seam_bodies: Option<(u64, u64)> = None;
        for seam in &self.eng.class_a.seam_reports {
            let s = seam.report.summary;
            let grade = seam.report.achieved_engineering_grade();
            let pass_target = seam
                .report
                .meets_engineering_grade(self.eng.class_a.target_level);
            let border_col = if pass_target { GREEN } else { RED };
            egui::Frame::NONE
                .fill(theme.card_bg)
                .stroke(Stroke::new(1.0, border_col))
                .corner_radius(CornerRadius::same(6))
                .inner_margin(Margin::same(6))
                .show(ui, |ui| {
                    ui.horizontal(|ui| {
                        let lbl = if seam.body_a == seam.body_b {
                            format!("{} (#{})", seam.label, seam.body_a)
                        } else {
                            format!("{} (#{}↔#{})", seam.label, seam.body_a, seam.body_b)
                        };
                        if ui
                            .add(
                                egui::Label::new(
                                    RichText::new(lbl)
                                        .strong()
                                        .size(font::SMALL)
                                        .color(theme.text),
                                )
                                .sense(egui::Sense::click()),
                            )
                            .on_hover_text("Click to select seam body/pair")
                            .clicked()
                        {
                            select_seam_bodies = Some((seam.body_a, seam.body_b));
                        }
                    });
                    ui.horizontal(|ui| {
                        for (lv, lbl) in [
                            (Continuity::G0, "G0"),
                            (Continuity::G1, "G1"),
                            (Continuity::G2, "G2"),
                            (Continuity::G3, "G3"),
                        ] {
                            let ok = grade.is_some_and(|g| g >= lv);
                            let col = theme.readable_accent(if ok { GREEN } else { RED });
                            ui.label(
                                RichText::new(format!("{lbl}{}", if ok { "✓" } else { "✗" }))
                                    .monospace()
                                    .strong()
                                    .size(font::SMALL)
                                    .color(col),
                            );
                        }
                    });
                    ui.label(
                        RichText::new(format!(
                            "Gap: {:.2e}  ·  G1: {:.3}°\nG2 Δκ_n: {:.2e}  ·  G3 Δdκ: {:.2e}",
                            s.max_position_gap,
                            s.max_normal_angle_deg,
                            s.max_normal_curvature_diff,
                            s.max_cross_curvature_rate_diff
                        ))
                        .monospace()
                        .size(font::SMALL)
                        .color(theme.muted),
                    );
                });
        }
        if let Some((a, b)) = select_seam_bodies {
            self.selected_ids = if a == b { vec![a] } else { vec![a, b] };
        }

        ui.horizontal(|ui| {
            ui.checkbox(&mut self.eng.class_a.show_seam_overlay, "3D Combs");
            ui.checkbox(&mut self.eng.class_a.show_iso_grid, "U/V Iso-Grid");
        });
        button_row(ui, 4, |c| {
            for (i, m) in SeamCombMetric::ALL.into_iter().enumerate() {
                if toggle_button(
                    &mut c[i],
                    theme,
                    m.label(),
                    self.eng.class_a.comb_metric == m,
                )
                .clicked()
                {
                    self.eng.class_a.comb_metric = m;
                }
            }
        });
        ui.add(egui::Slider::new(&mut self.eng.class_a.comb_scale, 0.2..=4.0).text("Comb Scale"));

        button_row(ui, 4, |c| {
            if toggle_button(&mut c[0], theme, "Zebra", self.shader_mode == 1).clicked() {
                self.shader_mode = if self.shader_mode == 1 { 0 } else { 1 };
            }
            if toggle_button(&mut c[1], theme, "Isophote", self.shader_mode == 12).clicked() {
                self.run_action("sh_12");
            }
            if toggle_button(&mut c[2], theme, "Gauss K", self.shader_mode == 3).clicked() {
                self.shader_mode = if self.shader_mode == 3 { 0 } else { 3 };
            }
            if toggle_button(&mut c[3], theme, "Mean H", self.shader_mode == 9).clicked() {
                self.shader_mode = if self.shader_mode == 9 { 0 } else { 9 };
            }
        });
        ui.horizontal(|ui| {
            ui.add(
                egui::DragValue::new(&mut self.eng.class_a.zebra_freq)
                    .range(4.0..=48.0)
                    .speed(0.5)
                    .prefix("Z-Freq: "),
            );
            ui.add(
                egui::DragValue::new(&mut self.eng.class_a.zebra_angle_deg)
                    .range(0.0..=180.0)
                    .speed(1.0)
                    .prefix("Ang: ")
                    .suffix("°"),
            );
            ui.checkbox(&mut self.eng.class_a.zebra_animate, "Sweep");
        });
        ui.horizontal(|ui| {
            ui.add(
                egui::DragValue::new(&mut self.eng.class_a.isophote_freq)
                    .range(4.0..=36.0)
                    .speed(0.5)
                    .prefix("Iso: "),
            );
            ui.add(
                egui::DragValue::new(&mut self.eng.class_a.curv_gain)
                    .range(0.15..=6.0)
                    .speed(0.05)
                    .prefix("K-Gain: "),
            );
        });
    }
}
