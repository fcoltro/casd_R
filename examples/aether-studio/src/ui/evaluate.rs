//! The panel of *Evaluate*.

use eframe::egui::{self, Color32, RichText};
use kernel_class_a::Continuity;

use crate::analysis::evaluate::{Measurement, evaluate};
use crate::app::state::StudioApp;
use crate::tools::surface::choice;
use crate::ui::controls::button_row;
use crate::ui::theme::font;
use crate::ui::theme::{
    GREEN, ORANGE, StudioTheme, card_header_band, hairline, prop_row, soft_button, toggle_button,
    unit_slider,
};

impl StudioApp {
    pub fn show_evaluate_panel(&mut self, ui: &mut egui::Ui, theme: &StudioTheme) {
        card_header_band(ui, theme, "Evaluate", Some(("MEASURE", GREEN)));
        ui.label(
            RichText::new("Measures the selection, or everything visible if nothing is selected.")
                .size(font::SMALL)
                .color(theme.muted),
        );
        self.dialog_selection(ui, theme);
        let unit = self.eng.unit;
        let active = self.eng.evaluate.current(self.doc_rev).map(|e| e.kind);
        let mut run = None;
        for row in Measurement::ALL.chunks(3) {
            button_row(ui, 3, |c| {
                for (c, &m) in c.iter_mut().zip(row) {
                    if toggle_button(c, theme, m.label(), active == Some(m))
                        .on_hover_text(m.help())
                        .clicked()
                    {
                        run = Some(m);
                    }
                }
            });
        }
        hairline(ui, theme);
        let o = &mut self.eng.evaluate.options;
        // Combs and highlight lines are quick enough to follow their sliders.
        let mut live = false;
        match run.or(active) {
            Some(Measurement::Continuity) => {
                let levels = [
                    Continuity::G0,
                    Continuity::G1,
                    Continuity::G2,
                    Continuity::G3,
                ];
                let levels = levels.map(|l| (l, ["G0", "G1", "G2", "G3"][l as usize]));
                choice(ui, theme, "Wanted", &levels, &mut o.target);
                prop_row(ui, theme, "Search within", |ui| {
                    unit_slider(ui, &mut o.search_distance, 0.001..=1.0, unit)
                });
            }
            Some(Measurement::Comb) => {
                live |= prop_row(ui, theme, "Comb size", |ui| {
                    ui.add(egui::Slider::new(&mut o.comb_scale, 0.02..=1.0))
                        .changed()
                });
            }
            Some(Measurement::Draft) => {
                choice(
                    ui,
                    theme,
                    "Pull",
                    &[(0, "X"), (1, "Y"), (2, "Z")],
                    &mut o.pull_axis,
                );
                prop_row(ui, theme, "Required", |ui| {
                    ui.add(egui::Slider::new(&mut o.draft_deg, 0.0..=30.0).suffix("°"))
                });
                ui.checkbox(&mut o.pull_negative, "Pull the other way");
                ui.checkbox(&mut o.flip_normals, "Surfaces face the other way");
            }
            Some(Measurement::Highlight) => {
                live |= prop_row(ui, theme, "Lines", |ui| {
                    ui.add(egui::Slider::new(&mut o.highlight_lines, 2..=60))
                        .changed()
                });
                live |= prop_row(ui, theme, "Turned by", |ui| {
                    ui.add(egui::Slider::new(&mut o.highlight_deg, 0.0..=180.0).suffix("°"))
                        .changed()
                });
            }
            _ => {}
        }
        if live {
            run = run.or(active);
        }
        if let Some(m) = active {
            button_row(ui, 2, |c| {
                if soft_button(&mut c[0], "Measure Again").clicked() {
                    run = Some(m);
                }
                if c[1].button("Clear").clicked() {
                    self.eng.evaluate.result = None;
                }
            });
        }
        if let Some(m) = run {
            self.run_evaluation(m);
        }

        if let Some(e) = self.eng.evaluate.current(self.doc_rev) {
            theme.metric_frame().show(ui, |ui| {
                for r in &e.rows {
                    let color = r.grade.map_or(theme.text, |[r, g, b, _]| {
                        let c = [r, g, b].map(|x| (x * 255.0) as u8);
                        theme.readable_accent(Color32::from_rgb(c[0], c[1], c[2]))
                    });
                    ui.add(
                        egui::Label::new(
                            RichText::new(&r.text)
                                .monospace()
                                .size(font::SMALL)
                                .color(color),
                        )
                        .wrap(),
                    );
                }
            });
        } else if self.eng.evaluate.result.is_some() {
            ui.label(
                RichText::new("The model has changed since the last measurement.")
                    .size(font::SMALL)
                    .color(theme.readable_accent(ORANGE)),
            );
        }
        hairline(ui, theme);
        if ui.button("Close").clicked() {
            self.create_tool = None;
        }
    }

    /// Measures the selection and shows the result in the viewport and the panel.
    pub fn run_evaluation(&mut self, kind: Measurement) {
        let options = self.eng.evaluate.options.clone();
        match evaluate(&self.doc, &self.selected_ids, kind, &options, self.eng.unit) {
            Ok(e) => self.eng.evaluate.result = Some((self.doc_rev, e)),
            Err(message) => {
                self.eng.evaluate.result = None;
                self.set_toast(message, true);
            }
        }
    }
}
