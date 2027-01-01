//! Option panels of the NURBS surface tools and of *Evaluate*.

use eframe::egui::{self, Color32, DragValue, RichText};
use kernel_class_a::Continuity;

use crate::app::{CreateTool, StudioApp};
use crate::document::BodyKind;
use crate::surface_evaluate::{Measurement, evaluate};
use crate::surface_preview::{Request, Status};
use crate::theme::{
    GOLD, GREEN, ORANGE, StudioTheme, TEAL, VIOLET, card_header_band, dialog_footer, hairline,
    prop_row, soft_button, toggle_button, unit_slider,
};

#[derive(Debug, Clone)]
pub struct SurfaceToolParams {
    section: &'static str,
    r_start: f64,
    r_end: f64,
    variable: bool,
    form: f64,
    /// 0 picks the side by itself.
    side: usize,
    trim: bool,
    cont_a: &'static str,
    cont_b: &'static str,
    edge_a: &'static str,
    edge_b: &'static str,
    shape: f64,
    crown: f64,
    flip: bool,
    tube_r: f64,
    tube_trim: bool,
    keep_tube: bool,
    corner_cont: &'static str,
    setback: f64,
    fill_cont: &'static str,
    bubble: f64,
    tension: f64,
    fill_loop: usize,
    patches: bool,
    tolerance: f64,
}

impl Default for SurfaceToolParams {
    fn default() -> Self {
        Self {
            section: "g2",
            r_start: 0.5,
            r_end: 0.5,
            variable: false,
            form: 1.0,
            side: 0,
            trim: true,
            cont_a: "G2",
            cont_b: "G2",
            edge_a: "auto",
            edge_b: "auto",
            shape: 1.0,
            crown: 0.0,
            flip: false,
            tube_r: 0.3,
            tube_trim: false,
            keep_tube: false,
            corner_cont: "G1",
            setback: 0.0,
            fill_cont: "G2",
            bubble: 0.0,
            tension: 0.0,
            fill_loop: 0,
            patches: false,
            tolerance: 1e-3,
        }
    }
}

const LEVELS: [(&str, &str); 4] = [("G0", "G0"), ("G1", "G1"), ("G2", "G2"), ("G3", "G3")];

/// A row of buttons of which one is on.
fn choice<T: Copy + PartialEq>(
    ui: &mut egui::Ui,
    theme: &StudioTheme,
    label: &str,
    options: &[(T, &str)],
    value: &mut T,
    color: Color32,
) {
    prop_row(ui, theme, label, |ui| {
        ui.columns(options.len(), |c| {
            for (c, &(v, text)) in c.iter_mut().zip(options) {
                if toggle_button(c, theme, text, *value == v, color).clicked() {
                    *value = v;
                }
            }
        });
    });
}

/// A drop-down list, for choices whose names do not fit side by side.
fn list<T: Copy + PartialEq>(
    ui: &mut egui::Ui,
    theme: &StudioTheme,
    label: &str,
    options: &[(T, &str)],
    value: &mut T,
) {
    let shown = options.iter().find(|o| o.0 == *value).map_or("", |o| o.1);
    prop_row(ui, theme, label, |ui| {
        egui::ComboBox::from_id_salt(label).width(150.0).selected_text(shown).show_ui(ui, |ui| {
            for &(v, text) in options {
                ui.selectable_value(value, v, text);
            }
        });
    });
}

const EDGES: [(&str, &str); 5] = [
    ("auto", "Nearest"),
    ("u0", "U start"),
    ("u1", "U end"),
    ("v0", "V start"),
    ("v1", "V end"),
];

impl StudioApp {
    /// Shows the panel of `tool` if it is one of the surface tools.
    pub fn show_surface_tool_panel(
        &mut self,
        ui: &mut egui::Ui,
        theme: &StudioTheme,
        tool: CreateTool,
    ) -> bool {
        let unit = self.eng.unit;
        let (title, badge, hint, apply) = match tool {
            CreateTool::SurfaceFillet => (
                "Surface Fillet",
                "G1–G3",
                "Select the two surfaces. A single body is filleted between its own surfaces.",
                "Create Fillet",
            ),
            CreateTool::FreeformBlend => (
                "Freeform Blend",
                "G0–G3",
                "Select two surfaces, or a surface and a curve. Nearest takes the two closest edges.",
                "Create Blend",
            ),
            CreateTool::TubeOffset => (
                "Tubular Offset",
                "RAILS",
                "Select one surface and a curve that lies on it.",
                "Create Rails",
            ),
            CreateTool::CornerBlend => (
                "Corner Blend",
                "G1–G3",
                "Select the fillets in order around the corner, then the same number of surfaces \
                 between them.",
                "Close Corner",
            ),
            CreateTool::FillSurface => (
                "Fill Surface",
                "3+ SIDES",
                "Select the surfaces or curves around the opening, in any order.",
                "Fill Opening",
            ),
            CreateTool::Evaluate => {
                self.show_evaluate_panel(ui, theme);
                return true;
            }
            _ => return false,
        };
        card_header_band(ui, theme, title, Some((badge, VIOLET)));
        ui.label(RichText::new(hint).size(9.8).color(theme.muted));
        self.selection_line(ui, theme);

        let p = &mut self.params.surf;
        let options = match tool {
            CreateTool::SurfaceFillet => {
                let sections = [("circular", "Arc"), ("chordal", "Chord"), ("g2", "G2"), ("g3", "G3")];
                choice(ui, theme, "Section", &sections, &mut p.section, VIOLET);
                let size = if p.section == "chordal" { "Width" } else { "Radius" };
                prop_row(ui, theme, size, |ui| unit_slider(ui, &mut p.r_start, 0.02..=3.0, unit));
                ui.checkbox(&mut p.variable, "Different size at the other end");
                if p.variable {
                    prop_row(ui, theme, "End size", |ui| unit_slider(ui, &mut p.r_end, 0.02..=3.0, unit));
                }
                if matches!(p.section, "g2" | "g3") {
                    prop_row(ui, theme, "Form", |ui| ui.add(egui::Slider::new(&mut p.form, 0.1..=2.0)));
                }
                let sides =
                    [(0, "First that fits"), (1, "Side 1"), (2, "Side 2"), (3, "Side 3"), (4, "Side 4")];
                list(ui, theme, "Corner side", &sides, &mut p.side);
                ui.checkbox(&mut p.trim, "Trim the surfaces back to the fillet");
                let end = if p.variable { p.r_end } else { p.r_start };
                format!(
                    r#""section":"{}","r_start":{:.6},"r_end":{end:.6},"form":{:.4},"side":{},"trim":{}"#,
                    p.section, p.r_start, p.form, p.side, p.trim
                )
            }
            CreateTool::FreeformBlend => {
                choice(ui, theme, "First side", &LEVELS, &mut p.cont_a, VIOLET);
                choice(ui, theme, "Second side", &LEVELS, &mut p.cont_b, VIOLET);
                list(ui, theme, "First edge", &EDGES, &mut p.edge_a);
                list(ui, theme, "Second edge", &EDGES, &mut p.edge_b);
                prop_row(ui, theme, "Shape", |ui| {
                    ui.add(egui::Slider::new(&mut p.shape, 0.2..=3.0))
                        .on_hover_text("How far the blend follows the surfaces before it turns")
                });
                prop_row(ui, theme, "Crown", |ui| {
                    ui.add(egui::Slider::new(&mut p.crown, -1.0..=1.0)).on_hover_text(
                        "Fuller or flatter middle. Shows most where the sides meet at an angle, and \
                         hardly at all between level surfaces",
                    )
                });
                ui.checkbox(&mut p.flip, "Untwist (run the second edge backwards)");
                format!(
                    r#""cont_a":"{}","cont_b":"{}","edge_a":"{}","edge_b":"{}","shape":{:.4},"crown":{:.4},"flip":{}"#,
                    p.cont_a, p.cont_b, p.edge_a, p.edge_b, p.shape, p.crown, p.flip
                )
            }
            CreateTool::TubeOffset => {
                prop_row(ui, theme, "Radius", |ui| unit_slider(ui, &mut p.tube_r, 0.02..=3.0, unit));
                ui.checkbox(&mut p.tube_trim, "Cut the strip under the tube out of the surface");
                ui.checkbox(&mut p.keep_tube, "Keep the tube");
                format!(
                    r#""radius":{:.6},"trim":{},"keep_tube":{}"#,
                    p.tube_r, p.tube_trim, p.keep_tube
                )
            }
            CreateTool::CornerBlend => {
                choice(ui, theme, "Continuity", &LEVELS[1..], &mut p.corner_cont, VIOLET);
                prop_row(ui, theme, "Setback", |ui| unit_slider(ui, &mut p.setback, 0.0..=2.0, unit));
                format!(r#""continuity":"{}","setback":{:.6}"#, p.corner_cont, p.setback)
            }
            _ => {
                choice(ui, theme, "To surfaces", &LEVELS, &mut p.fill_cont, VIOLET);
                prop_row(ui, theme, "Bulge", |ui| unit_slider(ui, &mut p.bubble, -2.0..=2.0, unit));
                prop_row(ui, theme, "Tension", |ui| ui.add(egui::Slider::new(&mut p.tension, 0.0..=10.0)));
                prop_row(ui, theme, "Gap allowed", |ui| {
                    ui.add(DragValue::new(&mut p.tolerance).range(1e-6..=0.1).speed(1e-4).max_decimals(6))
                });
                prop_row(ui, theme, "Opening", |ui| {
                    let mut number = p.fill_loop + 1;
                    ui.add(DragValue::new(&mut number).range(1..=16))
                        .on_hover_text("If the surfaces have several openings, the shortest comes first");
                    p.fill_loop = number - 1;
                });
                ui.checkbox(&mut p.patches, "Four-sided patches instead of one trimmed surface");
                format!(
                    r#""continuity":"{}","bubble":{:.6},"tension":{:.4},"tolerance":{:.8},"loop":{},"patches":{}"#,
                    p.fill_cont, p.bubble, p.tension, p.tolerance, p.fill_loop, p.patches
                )
            }
        };
        let op = match tool {
            CreateTool::SurfaceFillet => "surface_fillet",
            CreateTool::FreeformBlend => "freeform_blend",
            CreateTool::TubeOffset => "tube_offset",
            CreateTool::CornerBlend => "corner_blend",
            _ => "fill_surface",
        };
        let ids = Self::ids_json(&self.selected_ids);
        let json = format!(r#"{{"op":"{op}","ids":{ids},{options}}}"#);
        ui.checkbox(&mut self.surface_preview.on, "Live preview");
        let (cancel, ok) = dialog_footer(ui, theme, apply, theme.accent);
        if cancel {
            self.create_tool = None;
        }
        if ok {
            // The panel stays open after a failure, so that another value can be tried.
            if self.exec_cmd(&json, false) {
                self.create_tool = None;
                if let Some(last) = self.doc.bodies.last() {
                    self.select_body(last.id, false);
                }
            }
        }
        // Below the buttons, so that they stay in place while the message changes.
        if self.create_tool == Some(tool) {
            self.show_preview(ui, theme, op, &json);
        }
        true
    }

    /// Keeps the live preview up to date and says how it went.
    fn show_preview(&mut self, ui: &mut egui::Ui, theme: &StudioTheme, op: &'static str, json: &str) {
        let request =
            Request { doc_rev: self.doc_rev, op, ids: self.selected_ids.clone(), json: json.to_owned() };
        self.surface_preview.update(&self.doc, Some(request), ui.ctx());
        let (text, color) = match self.surface_preview.status() {
            None => return,
            Some(Status::Working) => ("Updating…".to_owned(), theme.muted),
            Some(Status::Ready(message)) => {
                (format!("Preview: {message}"), theme.readable_accent(TEAL))
            }
            Some(Status::Failed(message)) => (message.to_owned(), theme.readable_accent(ORANGE)),
        };
        ui.add(egui::Label::new(RichText::new(text).size(9.8).color(color)).wrap());
    }

    fn selection_line(&self, ui: &mut egui::Ui, theme: &StudioTheme) {
        let (mut surfaces, mut curves, mut other) = (0, 0, 0);
        for b in self.doc.bodies.iter().filter(|b| self.selected_ids.contains(&b.id)) {
            match &b.kind {
                BodyKind::NurbsGroup { surfaces: s, .. } => surfaces += s.len(),
                BodyKind::BezierGroup { patches, .. } => surfaces += patches.len(),
                BodyKind::CurvedTrimmed { solid, .. } => surfaces += solid.faces.len(),
                BodyKind::Curve3D { .. } => curves += 1,
                _ => other += 1,
            }
        }
        let mut text = format!("Selected: {surfaces} surface(s), {curves} curve(s)");
        if other > 0 {
            text += &format!(", {other} unsuitable");
        }
        let color = if surfaces + curves == 0 || other > 0 { GOLD } else { TEAL };
        ui.label(RichText::new(text).size(9.8).color(theme.readable_accent(color)));
    }

    fn show_evaluate_panel(&mut self, ui: &mut egui::Ui, theme: &StudioTheme) {
        card_header_band(ui, theme, "Evaluate", Some(("MEASURE", GREEN)));
        ui.label(
            RichText::new("Measures the selection, or everything visible if nothing is selected.")
                .size(9.8)
                .color(theme.muted),
        );
        self.selection_line(ui, theme);
        let unit = self.eng.unit;
        let active = self.eng.evaluate.current(self.doc_rev).map(|e| e.kind);
        let mut run = None;
        for row in Measurement::ALL.chunks(3) {
            ui.columns(3, |c| {
                for (c, &m) in c.iter_mut().zip(row) {
                    if toggle_button(c, theme, m.label(), active == Some(m), GREEN)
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
                let levels = [Continuity::G0, Continuity::G1, Continuity::G2, Continuity::G3];
                let levels = levels.map(|l| (l, ["G0", "G1", "G2", "G3"][l as usize]));
                choice(ui, theme, "Wanted", &levels, &mut o.target, VIOLET);
                prop_row(ui, theme, "Search within", |ui| {
                    unit_slider(ui, &mut o.search_distance, 0.001..=1.0, unit)
                });
            }
            Some(Measurement::Comb) => {
                live |= prop_row(ui, theme, "Comb size", |ui| {
                    ui.add(egui::Slider::new(&mut o.comb_scale, 0.02..=1.0)).changed()
                });
            }
            Some(Measurement::Draft) => {
                choice(ui, theme, "Pull", &[(0, "X"), (1, "Y"), (2, "Z")], &mut o.pull_axis, GREEN);
                prop_row(ui, theme, "Required", |ui| {
                    ui.add(egui::Slider::new(&mut o.draft_deg, 0.0..=30.0).suffix("°"))
                });
                ui.checkbox(&mut o.pull_negative, "Pull the other way");
                ui.checkbox(&mut o.flip_normals, "Surfaces face the other way");
            }
            Some(Measurement::Highlight) => {
                live |= prop_row(ui, theme, "Lines", |ui| {
                    ui.add(egui::Slider::new(&mut o.highlight_lines, 2..=60)).changed()
                });
                live |= prop_row(ui, theme, "Turned by", |ui| {
                    ui.add(egui::Slider::new(&mut o.highlight_deg, 0.0..=180.0).suffix("°")).changed()
                });
            }
            _ => {}
        }
        if live {
            run = run.or(active);
        }
        if let Some(m) = active {
            ui.columns(2, |c| {
                if soft_button(&mut c[0], "Measure Again", GREEN).clicked() {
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
                    ui.add(egui::Label::new(RichText::new(&r.text).monospace().size(9.6).color(color)).wrap());
                }
            });
        } else if self.eng.evaluate.result.is_some() {
            ui.label(
                RichText::new("The model has changed since the last measurement.")
                    .size(9.8)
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
