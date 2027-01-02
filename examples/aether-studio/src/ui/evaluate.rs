//! The panel of *Evaluate*.

use std::time::{Duration, Instant};

use eframe::egui::{self, Color32, CornerRadius, Margin, RichText, Stroke};
use kernel_class_a::Continuity;

use crate::analysis::evaluate::{Measurement, Meeting, evaluate};
use crate::app::options::CreateTool;
use crate::app::state::StudioApp;
use crate::tools::surface::choice;
use crate::ui::controls::button_row;
use crate::ui::theme::font;
use crate::ui::theme::{
    GREEN, ORANGE, RED, StudioTheme, card_header_band, hairline, prop_row, soft_button,
    toggle_button, unit_slider,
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
                let before = o.target;
                choice(ui, theme, "Wanted", &levels, &mut o.target);
                live |= o.target != before;
                prop_row(ui, theme, "Search within", |ui| {
                    unit_slider(ui, &mut o.search_distance, 0.001..=1.0, unit)
                })
                .on_hover_text("Edges further apart than this do not count as meeting");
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
        if live && let Some(m) = active {
            self.measure_again(m);
        }
        if let Some(m) = self.eng.evaluate.result.as_ref().map(|r| r.1.kind) {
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

        let meetings = (self.eng.evaluate.current(self.doc_rev))
            .filter(|e| !e.meetings.is_empty())
            .map(|e| (e.good_of_all(), e.meetings.clone()));
        if let Some(((good, all), meetings)) = meetings {
            let (text, ink) = if good == all {
                (format!("All {all} are smooth enough"), GREEN)
            } else {
                (format!("{} of {all} to repair", all - good), ORANGE)
            };
            ui.label(
                RichText::new(text)
                    .size(font::TEXT)
                    .color(theme.readable_accent(ink)),
            );
            for m in &meetings {
                self.meeting_card(ui, theme, m);
            }
        } else if let Some(e) = self.eng.evaluate.current(self.doc_rev) {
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
        if ui
            .button("Close")
            .on_hover_text("The marks stay in the view until you clear them")
            .clicked()
        {
            self.create_tool = None;
        }
    }

    /// One place where two things meet: how smooth it is, what is missing, and how to repair it.
    fn meeting_card(&mut self, ui: &mut egui::Ui, theme: &StudioTheme, m: &Meeting) {
        let ink = theme.readable_accent(if m.good { GREEN } else { RED });
        let (mut show, mut repair) = (false, false);
        egui::Frame::NONE
            .fill(theme.card_bg)
            .stroke(Stroke::new(
                1.0,
                if m.good { theme.control_border } else { ink },
            ))
            .corner_radius(CornerRadius::same(6))
            .inner_margin(Margin::symmetric(8, 6))
            .show(ui, |ui| {
                ui.set_width(ui.available_width());
                ui.horizontal(|ui| {
                    let level = m.level.map_or("Open".into(), |l| format!("{l:?}"));
                    ui.label(RichText::new(level).size(font::HEADING).color(ink));
                    let names = format!("{} ↔ {}", m.names[0], m.names[1]);
                    let text = RichText::new(names).size(font::TEXT).color(theme.text);
                    ui.add(egui::Label::new(text).truncate());
                });
                egui::Grid::new((m.bodies, m.names.clone(), m.worst.x.to_bits()))
                    .num_columns(4)
                    .spacing([10.0, 2.0])
                    .show(ui, |ui| {
                        for (k, r) in m.readings.iter().enumerate() {
                            let color = match (r.good, r.needed) {
                                (true, _) => theme.text,
                                (false, true) => theme.readable_accent(RED),
                                (false, false) => theme.muted,
                            };
                            ui.label(RichText::new(r.label).size(font::SMALL).color(theme.muted));
                            ui.label(RichText::new(&r.text).size(font::SMALL).color(color));
                            if k == 1 {
                                ui.end_row();
                            }
                        }
                    });
                if !m.good {
                    let can = m.surfaces && m.bodies[0] != m.bodies[1];
                    button_row(ui, if can { 2 } else { 1 }, |c| {
                        show = c[0]
                            .button("Show")
                            .on_hover_text("Go to where it is worst")
                            .clicked();
                        repair = can
                            && soft_button(&mut c[1], "Match…")
                                .on_hover_text("Move the edge of the first onto the second")
                                .clicked();
                    });
                }
            });
        if show {
            self.selected_ids = m.bodies.to_vec();
            self.selected_ids.dedup();
            self.cam.look_at_animated(m.worst);
        } else if repair {
            self.selected_ids = m.bodies.to_vec();
            let wanted = self.eng.evaluate.options.target;
            self.open_tool(CreateTool::Match);
            self.set_command_value("continuity", wanted as usize as f64);
        }
    }

    /// Measures the selection and shows the result in the viewport and the panel.
    pub fn run_evaluation(&mut self, kind: Measurement) {
        self.eng.evaluate.measured.clone_from(&self.selected_ids);
        self.measure_again(kind);
    }

    /// Measures the same things as before.
    fn measure_again(&mut self, kind: Measurement) {
        let start = Instant::now();
        let e = &self.eng.evaluate;
        match evaluate(&self.doc, &e.measured, kind, &e.options, self.eng.unit) {
            Ok(e) => self.eng.evaluate.result = Some((self.doc_rev, e)),
            Err(message) => {
                self.eng.evaluate.result = None;
                self.set_toast(message, true);
            }
        }
        self.eng.evaluate.took = start.elapsed();
    }

    /// Keeps the result up to date with the model: at once if that is quick, else when nothing is
    /// being dragged. What takes very long is left for the user to ask for.
    pub(crate) fn follow_evaluation(&mut self, dragging: bool) {
        let e = &mut self.eng.evaluate;
        let Some((rev, kind)) = e.result.as_ref().map(|r| (r.0, r.1.kind)) else {
            return;
        };
        let longest = Duration::from_millis(if dragging { 30 } else { 1500 });
        if rev == self.doc_rev || e.took > longest {
            return;
        }
        let some = !e.measured.is_empty();
        e.measured
            .retain(|id| self.doc.bodies.iter().any(|b| b.id == *id));
        if some && e.measured.is_empty() {
            e.result = None;
        } else {
            self.measure_again(kind);
        }
    }
}
