//! What the panel shows for one object.

use eframe::egui::{self, Color32, RichText, Stroke, Vec2};

use crate::app::options::CreateTool;
use crate::app::state::StudioApp;
use crate::app::workbench::ActiveWorkbench;
use crate::document::state::SceneBody;
use crate::objects::kind::BodyKind;
use crate::selection::state::SelectMode;
use crate::ui::controls::button_row;
use crate::ui::theme::font;
use crate::ui::theme::{
    ORANGE, RED, StudioTheme, hairline, main_button, rep_colors, section_header, selection_banner,
    soft_button, toggle_button,
};

impl StudioApp {
    /// One object: what it is, its color, its measures and what can be done with it.
    pub(crate) fn object_card(&mut self, ui: &mut egui::Ui, theme: &StudioTheme) -> bool {
        if self.selected_ids.len() == 1
            && let Some(b) = self
                .doc
                .bodies
                .iter()
                .find(|x| x.id == self.selected_ids[0])
                .cloned()
        {
            let rep = b.kind.rep_info();
            let (solid_c, _, _) = rep_colors(rep.rgb);
            if selection_banner(ui, theme, &b.name, solid_c) {
                self.clear_selection();
                return true;
            }

            ui.label(
                RichText::new(rep.title)
                    .size(font::SMALL)
                    .color(theme.muted),
            )
            .on_hover_text(rep.ops);
            self.measures_box(ui, theme, &b);
            self.material_row(ui, theme, &b);
            self.color_row(ui, theme, &b);
            self.kind_controls(ui, theme, &b);

            hairline(ui, theme);
            button_row(ui, 3, |c| {
                if c[0].button("Duplicate").on_hover_text("Shift+D").clicked() {
                    self.run_action("duplicate");
                }
                if c[1]
                    .button("Save Asset")
                    .on_hover_text("Keep it in the library of this computer")
                    .clicked()
                {
                    self.save_selected_asset();
                }
                let red = RichText::new("Delete").color(theme.readable_accent(RED));
                if c[2].button(red).on_hover_text("X").clicked() {
                    self.run_action("delete");
                }
            });
            return true;
        }
        false
    }

    /// The materials to choose from.
    fn material_row(&mut self, ui: &mut egui::Ui, theme: &StudioTheme, b: &SceneBody) {
        // Physically-Based Material Preset Library Row
        section_header(ui, "Material", Some((b.material.label(), theme.accent)));
        let mut apply_mat: Option<&'static str> = None;
        ui.horizontal_wrapped(|ui| {
            ui.spacing_mut().item_spacing = Vec2::ZERO;
            for preset in crate::document::material::PbrMaterialPreset::ALL {
                let is_cur = b.material == preset;
                let rgb = preset.swatch_rgb();
                let col = Color32::from_rgb(
                    (rgb[0] * 255.0) as u8,
                    (rgb[1] * 255.0) as u8,
                    (rgb[2] * 255.0) as u8,
                );
                let (r, resp) = ui.allocate_exact_size(Vec2::splat(24.0), egui::Sense::click());
                ui.painter().circle(
                    r.center(),
                    7.4,
                    col,
                    Stroke::new(
                        if is_cur { 2.1 } else { 1.0 },
                        if is_cur { theme.accent } else { theme.border },
                    ),
                );
                let pbr = preset.pbr_params();
                if pbr[0] > 0.5 || pbr[2] > 0.5 {
                    ui.painter().circle_filled(
                        r.center() + Vec2::new(-2.2, -2.2),
                        2.1,
                        Color32::from_rgba_unmultiplied(255, 255, 255, 180),
                    );
                }
                if resp
                    .on_hover_cursor(egui::CursorIcon::PointingHand)
                    .on_hover_text(format!(
                        "{} · Metallic {:.0}% · Roughness {:.0}%",
                        preset.label(),
                        pbr[0] * 100.0,
                        pbr[1] * 100.0
                    ))
                    .clicked()
                {
                    apply_mat = Some(preset.key());
                }
            }
        });
        if let Some(mkey) = apply_mat {
            self.shader_mode = 0;
            self.exec_cmd(
                &format!(
                    r#"{{"op":"set_material","id":{},"material":"{mkey}"}}"#,
                    b.id
                ),
                false,
            );
        }
    }

    /// The color, and a button to rename.
    fn color_row(&mut self, ui: &mut egui::Ui, theme: &StudioTheme, b: &SceneBody) {
        // Appearance Color Tint & Inline Rename Row
        ui.horizontal(|ui| {
            ui.label(RichText::new("Color").size(font::SMALL).color(theme.muted));
            let finishes: [([f32; 3], &str); 8] = [
                ([0.54, 0.62, 0.72], "Titanium Steel"),
                ([0.42, 0.68, 0.78], "Arctic Cyan"),
                ([0.68, 0.58, 0.46], "Satin Bronze"),
                ([0.50, 0.68, 0.56], "Anodized Sage"),
                ([0.64, 0.52, 0.68], "Studio Violet"),
                ([0.72, 0.66, 0.54], "Warm Clay"),
                ([0.48, 0.58, 0.76], "Cobalt Alloy"),
                ([0.74, 0.48, 0.46], "Anodized Coral"),
            ];
            for (rgb, name) in finishes {
                let is_cur = (b.color[0] - rgb[0]).abs() < 0.03
                    && (b.color[1] - rgb[1]).abs() < 0.03
                    && (b.color[2] - rgb[2]).abs() < 0.03;
                let col = Color32::from_rgb(
                    (rgb[0] * 255.0) as u8,
                    (rgb[1] * 255.0) as u8,
                    (rgb[2] * 255.0) as u8,
                );
                let (r, resp) = ui.allocate_exact_size(Vec2::splat(24.0), egui::Sense::click());
                ui.painter().circle(
                    r.center(),
                    6.5,
                    col,
                    Stroke::new(
                        if is_cur { 2.0 } else { 1.0 },
                        if is_cur { theme.accent } else { theme.border },
                    ),
                );
                if resp
                    .on_hover_cursor(egui::CursorIcon::PointingHand)
                    .on_hover_text(name)
                    .clicked()
                {
                    self.exec_cmd(
                        &format!(
                            r#"{{"op":"set_color","id":{},"r":{:.3},"g":{:.3},"b":{:.3}}}"#,
                            b.id, rgb[0], rgb[1], rgb[2]
                        ),
                        false,
                    );
                }
            }
            ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
                if ui
                    .button("Rename")
                    .on_hover_text("Rename Body inline (F2)")
                    .clicked()
                {
                    self.start_rename_body(b.id);
                }
            });
        });
    }

    /// Size, area, volume and what else is known of an object, one line each.
    fn measures_box(&mut self, ui: &mut egui::Ui, theme: &StudioTheme, b: &SceneBody) {
        let (k, unit) = (self.eng.unit.factor(), self.eng.unit.suffix());
        let found = self.doc.measure_selection(&[b.id], None);
        let mut lines: Vec<(String, String)> = Vec::new();
        if let Some(d) = found.dims.map(|d| d * k) {
            let text = format!("{:.2} × {:.2} × {:.2} {unit}", d.x, d.y, d.z);
            lines.push(("Size".into(), text));
        }
        if let Some(l) = found.curve_length {
            lines.push(("Length".into(), format!("{:.4} {unit}", l * k)));
        }
        if let Some(a) = found.surface_area {
            lines.push(("Area".into(), format!("{:.3} {unit}²", a * k * k)));
        }
        if let Some(v) = found.volume {
            lines.push(("Volume".into(), format!("{:.3} {unit}³", v * k * k * k)));
        }
        let known = lines.len();
        for (name, value) in &b.cache.metrics {
            if !lines[..known].iter().any(|(n, _)| n == name) {
                lines.push((name.clone(), value.clone()));
            }
        }
        theme.metric_frame().show(ui, |ui| {
            ui.spacing_mut().item_spacing.y = 3.0;
            for (name, value) in lines {
                ui.horizontal(|ui| {
                    ui.label(RichText::new(name).size(font::TEXT).color(theme.muted));
                    ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
                        let value = RichText::new(value).size(font::TEXT).color(theme.text);
                        ui.add(egui::Label::new(value).truncate());
                    });
                });
            }
        });
    }

    /// What only this kind of object can do.
    fn kind_controls(&mut self, ui: &mut egui::Ui, theme: &StudioTheme, b: &SceneBody) {
        // Representation-specific live controls
        match &b.kind {
            BodyKind::Curve3D { closed, .. } => {
                section_header(ui, "Curve", None);
                button_row(ui, 3, |c| {
                    if soft_button(&mut c[0], "Extrude (E)").clicked() {
                        self.start_modal_extrude_curve(b.id);
                    }
                    if soft_button(&mut c[1], "Revolve").clicked() {
                        self.open_tool(CreateTool::Revolve);
                    }
                    if soft_button(&mut c[2], "Pipe (P)").clicked() {
                        self.start_modal_pipe(b.id);
                    }
                });
                button_row(ui, 3, |c| {
                    if c[0].button("Trim").clicked() {
                        self.open_tool(CreateTool::TrimCurve);
                    }
                    if c[1]
                        .add_enabled(!*closed, egui::Button::new("Extend"))
                        .clicked()
                    {
                        self.open_tool(CreateTool::ExtendCurve);
                    }
                    if c[2].button("Round").clicked() {
                        self.open_tool(CreateTool::RoundCurves);
                    }
                });
                button_row(ui, 3, |c| {
                    if c[0].button("Offset (O)").clicked() {
                        self.start_modal_offset_curve(b.id);
                    }
                    if c[1].button("Split 50%").clicked() {
                        self.exec_cmd(
                            &format!(r#"{{"op":"split_curve","id":{},"t":0.5}}"#, b.id),
                            false,
                        );
                    }
                    if c[2].button("Flip Dir").clicked() {
                        self.exec_cmd(&format!(r#"{{"op":"flip_curve","ids":[{}]}}"#, b.id), false);
                    }
                });
                button_row(ui, 2, |c| {
                    if c[0].button("Rebuild Deg-3").clicked() {
                        self.exec_cmd(
                            &format!(
                                r#"{{"op":"rebuild_curve","id":{},"degree":3,"spans":6}}"#,
                                b.id
                            ),
                            false,
                        );
                    }
                    if soft_button(
                        &mut c[1],
                        if self.show_combs {
                            "Hide Combs"
                        } else {
                            "Show Combs"
                        },
                    )
                    .clicked()
                    {
                        self.show_combs = !self.show_combs;
                    }
                });
            }
            BodyKind::BezierGroup {
                patches,
                continuity,
            } => {
                let (du, dv) = patches
                    .first()
                    .map(|p| (p.deg_u(), p.deg_v()))
                    .unwrap_or((0, 0));
                section_header(
                    ui,
                    "Class-A Continuity & Edge Align",
                    Some((&format!("Deg {du}×{dv}"), ORANGE)),
                );
                button_row(ui, 5, |c| {
                    for (i, lv) in ["RAW", "G0", "G1", "G2", "G3"].into_iter().enumerate() {
                        let act = continuity == lv;
                        if toggle_button(&mut c[i], theme, lv, act).clicked() {
                            self.exec_cmd(&format!(r#"{{"op":"align_class_a","id":{},"continuity":"{lv}","mode":"asymmetric","fair":true}}"#, b.id), false);
                            let _ = self
                                .eng
                                .class_a
                                .analyze_selection(&self.doc, &self.selected_ids);
                        }
                    }
                });
                button_row(ui, 3, |c| {
                    for (i, (m, lbl)) in [
                        ("asymmetric", "Asym"),
                        ("symmetric", "Symmetric"),
                        ("collinear", "Collinear"),
                    ]
                    .into_iter()
                    .enumerate()
                    {
                        if c[i].button(lbl).clicked() {
                            self.exec_cmd(&format!(r#"{{"op":"align_class_a","id":{},"continuity":"{continuity}","mode":"{m}","fair":true}}"#, b.id), false);
                            let _ = self
                                .eng
                                .class_a
                                .analyze_selection(&self.doc, &self.selected_ids);
                        }
                    }
                });

                section_header(ui, "Variational Fairing & Degree", None);
                button_row(ui, 5, |c| {
                    for (i, lbl) in ["Free", "G0", "G1", "G2", "G3"].into_iter().enumerate() {
                        if toggle_button(
                            &mut c[i],
                            theme,
                            lbl,
                            self.eng.class_a.fair_lock_rows == i,
                        )
                        .clicked()
                        {
                            self.eng.class_a.fair_lock_rows = i;
                        }
                    }
                });
                button_row(ui, 2, |c| {
                    if main_button(&mut c[0], "Fair Surface").clicked() {
                        self.run_action("class_a_fair");
                    }
                    if soft_button(&mut c[1], "Analyze Seam").clicked() {
                        self.run_action("class_a_analyze");
                    }
                });
                button_row(ui, 4, |c| {
                    if c[0].button("+1 U").clicked() {
                        self.exec_cmd(
                            &format!(r#"{{"op":"elevate_class_a","id":{},"add_u":1}}"#, b.id),
                            false,
                        );
                    }
                    if c[1].button("+1 V").clicked() {
                        self.exec_cmd(
                            &format!(r#"{{"op":"elevate_class_a","id":{},"add_v":1}}"#, b.id),
                            false,
                        );
                    }
                    if c[2].button("5×5").clicked() {
                        self.exec_cmd(
                            &format!(
                                r#"{{"op":"elevate_class_a","id":{},"deg_u":5,"deg_v":5}}"#,
                                b.id
                            ),
                            false,
                        );
                    }
                    if c[3].button("7×5").clicked() {
                        self.exec_cmd(
                            &format!(
                                r#"{{"op":"elevate_class_a","id":{},"deg_u":7,"deg_v":5}}"#,
                                b.id
                            ),
                            false,
                        );
                    }
                });
                button_row(ui, 2, |c| {
                    if soft_button(&mut c[0], "Thicken Sheet").clicked() {
                        self.open_tool(CreateTool::Thicken);
                    }
                    if soft_button(
                        &mut c[1],
                        if self.show_combs {
                            "Hide Combs"
                        } else {
                            "Combs"
                        },
                    )
                    .clicked()
                    {
                        self.show_combs = !self.show_combs;
                    }
                });
                hairline(ui, theme);
                self.show_class_a_seam_diagnostics_card(ui, theme);
            }
            BodyKind::Surfaces { .. } => {
                button_row(ui, 2, |c| {
                    if main_button(&mut c[0], "Drag CVs (1+G)").clicked() {
                        self.set_select_mode(SelectMode::Cv);
                    }
                    if soft_button(&mut c[1], "Thicken Sheet").clicked() {
                        self.open_tool(CreateTool::Thicken);
                    }
                });
                button_row(ui, 2, |c| {
                    if soft_button(&mut c[0], "Make Class-A").clicked() {
                        self.run_action("class_a_promote");
                    }
                    if soft_button(&mut c[1], "Analyze Seam").clicked() {
                        self.run_action("class_a_analyze");
                    }
                });
                button_row(ui, 3, |c| {
                    if c[0].button("Unjoin").clicked() {
                        self.run_action("unjoin");
                    }
                    if toggle_button(&mut c[1], theme, "Combs", self.show_combs).clicked() {
                        self.show_combs = !self.show_combs;
                    }
                    if toggle_button(&mut c[2], theme, "Iso-Grid", self.eng.class_a.show_iso_grid)
                        .clicked()
                    {
                        self.run_action("toggle_iso_grid");
                    }
                });
            }
            BodyKind::PolygonMesh { .. } => {
                if soft_button(ui, "Mesh Tools").clicked() {
                    self.set_workbench(ActiveWorkbench::Inspect);
                }
            }
        }
    }
}
