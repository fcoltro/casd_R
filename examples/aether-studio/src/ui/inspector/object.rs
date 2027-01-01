//! What the panel shows for one object.

use eframe::egui::{self, Color32, CornerRadius, Margin, RichText, Stroke, Vec2};

use crate::app::options::CreateTool;
use crate::app::state::StudioApp;
use crate::app::workbench::ActiveWorkbench;
use crate::document::state::SceneBody;
use crate::objects::kind::BodyKind;
use crate::selection::state::SelectMode;
use crate::ui::theme::{
    GOLD, GREEN, ORANGE, RED, StudioTheme, TEAL, VIOLET, accent_button, hairline, rep_colors,
    rep_pill, section_header, selection_banner, soft_button, toggle_button,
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
            let (solid_c, bg_c, _) = rep_colors(rep.rgb);
            if selection_banner(ui, theme, &format!("{} (#{})", b.name, b.id), solid_c) {
                self.clear_selection();
                return true;
            }

            egui::Frame::NONE
                .fill(bg_c)
                .stroke(Stroke::new(1.0, solid_c))
                .corner_radius(CornerRadius::same(7))
                .inner_margin(Margin::same(7))
                .show(ui, |ui| {
                    ui.horizontal(|ui| {
                        ui.label(
                            RichText::new(rep.title)
                                .strong()
                                .size(11.0)
                                .color(theme.text),
                        );
                        ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
                            rep_pill(ui, rep);
                        });
                    });
                    ui.label(RichText::new(rep.ops).size(9.4).color(theme.text));
                });

            ui.columns(2, |c| {
                for (i, (k, v)) in b.cache.metrics.iter().enumerate() {
                    theme.metric_frame().show(&mut c[i % 2], |ui| {
                        ui.label(RichText::new(k).size(9.0).color(theme.muted));
                        ui.label(RichText::new(v).monospace().size(10.4).color(theme.text));
                    });
                }
            });

            self.material_row(ui, theme, &b);
            self.color_row(ui, theme, &b);
            self.measures_box(ui, theme, &b);
            self.kind_controls(ui, theme, &b);

            section_header(ui, "Direct Transform & Pattern", None);
            ui.columns(3, |c| {
                if accent_button(&mut c[0], "Move (G)", theme.accent, theme.accent_ink).clicked() {
                    self.start_modal_move();
                }
                if c[1].button("Rotate (R)").clicked() {
                    self.start_modal_rotate();
                }
                if c[2].button("Scale (S)").clicked() {
                    self.start_modal_scale();
                }
            });
            ui.columns(3, |c| {
                if soft_button(&mut c[0], "Mirror", TEAL).clicked() {
                    self.open_tool(CreateTool::Mirror);
                }
                if c[1].button("Array").clicked() {
                    self.open_tool(CreateTool::Array);
                }
                if c[2].button("Save Asset").clicked() {
                    self.save_selected_asset();
                }
            });
            ui.columns(2, |c| {
                if c[0].button("Duplicate (⇧D)").clicked() {
                    self.run_action("duplicate");
                }
                if accent_button(
                    &mut c[1],
                    "Delete (X)",
                    Color32::from_rgba_unmultiplied(RED.r(), RED.g(), RED.b(), 36),
                    RED,
                )
                .clicked()
                {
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
        section_header(ui, "PBR Material", Some((b.material.label(), theme.accent)));
        let mut apply_mat: Option<&'static str> = None;
        ui.horizontal_wrapped(|ui| {
            ui.spacing_mut().item_spacing = Vec2::new(4.0, 4.0);
            for preset in crate::document::material::PbrMaterialPreset::ALL {
                let is_cur = b.material == preset;
                let rgb = preset.swatch_rgb();
                let col = Color32::from_rgb(
                    (rgb[0] * 255.0) as u8,
                    (rgb[1] * 255.0) as u8,
                    (rgb[2] * 255.0) as u8,
                );
                let (r, resp) = ui.allocate_exact_size(Vec2::splat(18.0), egui::Sense::click());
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
            ui.label(RichText::new("Tint:").size(9.6).color(theme.muted));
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
                let (r, resp) = ui.allocate_exact_size(Vec2::splat(16.0), egui::Sense::click());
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
                    .small_button("Rename")
                    .on_hover_text("Rename Body inline (F2)")
                    .clicked()
                {
                    self.start_rename_body(b.id);
                }
            });
        });
    }

    /// Area, volume and length.
    fn measures_box(&mut self, ui: &mut egui::Ui, theme: &StudioTheme, b: &SceneBody) {
        let u_scale = self.eng.unit.factor();
        let u_lbl = self.eng.unit.suffix();
        // Live Exact Mass & Geometry Properties
        let meas = self.doc.measure_selection(&[b.id], None);
        if meas.volume.is_some() || meas.surface_area.is_some() || meas.curve_length.is_some() {
            let u_area = u_scale * u_scale;
            let u_vol = u_area * u_scale;
            theme.metric_frame().show(ui, |ui| {
                if let Some(d) = meas.dims {
                    ui.label(
                        RichText::new(format!(
                            "Size: {:.2} × {:.2} × {:.2} {u_lbl}",
                            d.x * u_scale,
                            d.y * u_scale,
                            d.z * u_scale
                        ))
                        .monospace()
                        .size(9.8)
                        .color(theme.muted),
                    );
                }
                if let (Some(vol), Some(area)) = (meas.volume, meas.surface_area) {
                    ui.label(
                        RichText::new(format!(
                            "Vol: {:.3} {u_lbl}³   Area: {:.3} {u_lbl}²",
                            vol * u_vol,
                            area * u_area
                        ))
                        .monospace()
                        .size(10.0)
                        .color(TEAL),
                    );
                } else if let Some(area) = meas.surface_area {
                    ui.label(
                        RichText::new(format!("Surface Area: {:.3} {u_lbl}²", area * u_area))
                            .monospace()
                            .size(10.0)
                            .color(TEAL),
                    );
                } else if let Some(len) = meas.curve_length {
                    ui.label(
                        RichText::new(format!("Exact Arc Length: {:.4} {u_lbl}", len * u_scale))
                            .monospace()
                            .size(10.0)
                            .color(TEAL),
                    );
                }
            });
        }
    }

    /// What only this kind of object can do.
    fn kind_controls(&mut self, ui: &mut egui::Ui, theme: &StudioTheme, b: &SceneBody) {
        // Representation-specific live controls
        match &b.kind {
            BodyKind::Curve3D { closed, .. } => {
                section_header(ui, "Curve", None);
                ui.columns(3, |c| {
                    if accent_button(
                        &mut c[0],
                        "Extrude (E)",
                        ORANGE,
                        StudioTheme::contrast_ink(ORANGE),
                    )
                    .clicked()
                    {
                        self.start_modal_extrude_curve(b.id);
                    }
                    if soft_button(&mut c[1], "Revolve", TEAL).clicked() {
                        self.open_tool(CreateTool::Revolve);
                    }
                    if soft_button(&mut c[2], "Pipe (P)", TEAL).clicked() {
                        self.start_modal_pipe(b.id);
                    }
                });
                ui.columns(3, |c| {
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
                ui.columns(3, |c| {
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
                ui.columns(2, |c| {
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
                        TEAL,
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
                ui.columns(5, |c| {
                        for (i, lv) in ["RAW", "G0", "G1", "G2", "G3"].into_iter().enumerate() {
                            let act = continuity == lv;
                            if toggle_button(&mut c[i], theme, lv, act, ORANGE).clicked() {
                                self.exec_cmd(&format!(r#"{{"op":"align_class_a","id":{},"continuity":"{lv}","mode":"asymmetric","fair":true}}"#, b.id), false);
                                let _ = self.eng.class_a.analyze_selection(&self.doc, &self.selected_ids);
                            }
                        }
                    });
                ui.columns(3, |c| {
                        for (i, (m, lbl)) in [("asymmetric", "Asym"), ("symmetric", "Symmetric"), ("collinear", "Collinear")].into_iter().enumerate() {
                            if c[i].button(lbl).clicked() {
                                self.exec_cmd(&format!(r#"{{"op":"align_class_a","id":{},"continuity":"{continuity}","mode":"{m}","fair":true}}"#, b.id), false);
                                let _ = self.eng.class_a.analyze_selection(&self.doc, &self.selected_ids);
                            }
                        }
                    });

                section_header(ui, "Variational Fairing & Degree", None);
                ui.columns(5, |c| {
                    for (i, lbl) in ["Free", "G0", "G1", "G2", "G3"].into_iter().enumerate() {
                        if toggle_button(
                            &mut c[i],
                            theme,
                            lbl,
                            self.eng.class_a.fair_lock_rows == i,
                            GREEN,
                        )
                        .clicked()
                        {
                            self.eng.class_a.fair_lock_rows = i;
                        }
                    }
                });
                ui.columns(2, |c| {
                    if accent_button(
                        &mut c[0],
                        "Fair Surface",
                        GREEN,
                        StudioTheme::contrast_ink(GREEN),
                    )
                    .clicked()
                    {
                        self.run_action("class_a_fair");
                    }
                    if soft_button(&mut c[1], "Analyze Seam", TEAL).clicked() {
                        self.run_action("class_a_analyze");
                    }
                });
                ui.columns(4, |c| {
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
                ui.columns(2, |c| {
                    if accent_button(
                        &mut c[0],
                        "Thicken Sheet",
                        ORANGE,
                        StudioTheme::contrast_ink(ORANGE),
                    )
                    .clicked()
                    {
                        self.open_tool(CreateTool::Thicken);
                    }
                    if soft_button(
                        &mut c[1],
                        if self.show_combs {
                            "Hide Combs"
                        } else {
                            "Combs"
                        },
                        TEAL,
                    )
                    .clicked()
                    {
                        self.show_combs = !self.show_combs;
                    }
                });
                hairline(ui, theme);
                self.show_class_a_seam_diagnostics_card(ui, theme);
            }
            BodyKind::MultiSided {
                patch, continuity, ..
            } => {
                let (n_sides, loop_gap, g1_c, g2_c) = patch.boundary_loop_report();
                section_header(
                    ui,
                    "Live Multi-Sided xNURBS Sculpt",
                    Some((&format!("{n_sides}-Side {continuity}"), VIOLET)),
                );
                theme.metric_frame().show(ui, |ui| {
                        ui.label(
                            RichText::new(format!(
                                "Loop: {n_sides} edges · Gap: {loop_gap:.2e} · G1: {g1_c}/{n_sides} · G2: {g2_c}/{n_sides}"
                            ))
                            .monospace()
                            .size(9.5)
                            .color(if loop_gap < 1e-3 { GREEN } else { GOLD }),
                        );
                    });
                ui.columns(3, |c| {
                        for (i, lv) in ["G0", "G1", "G2"].into_iter().enumerate() {
                            if toggle_button(&mut c[i], theme, lv, continuity == lv, ORANGE).clicked() {
                                self.exec_cmd(
                                    &format!(
                                        r#"{{"op":"update_multisided","id":{},"bubble":{:.3},"fullness":{:.3},"continuity":"{lv}"}}"#,
                                        b.id, self.params.ms_bubble, self.params.ms_fullness
                                    ),
                                    false,
                                );
                            }
                        }
                    });
                let mut ch = ui
                    .add(
                        egui::Slider::new(&mut self.params.ms_bubble, -1.5..=1.8)
                            .text("Bubble Dome"),
                    )
                    .changed();
                ch |= ui
                    .add(
                        egui::Slider::new(&mut self.params.ms_fullness, 0.15..=1.2).text("Tension"),
                    )
                    .changed();
                ui.add(
                    egui::Slider::new(&mut self.eng.class_a.ms_tangent_scale, 0.4..=2.0)
                        .text("Ribbon Scale"),
                );
                if ch
                    || accent_button(ui, "Apply xNURBS Update", theme.accent, theme.accent_ink)
                        .clicked()
                {
                    self.exec_cmd(
                            &format!(
                                r#"{{"op":"update_multisided","id":{},"bubble":{:.3},"fullness":{:.3},"tangent_scale":{:.3}}}"#,
                                b.id, self.params.ms_bubble, self.params.ms_fullness, self.eng.class_a.ms_tangent_scale
                            ),
                            false,
                        );
                    self.eng.class_a.ms_tangent_scale = 1.0;
                }
                if soft_button(ui, "Optimize Biharmonic Center", GREEN).clicked() {
                    self.exec_cmd(
                            &format!(
                                r#"{{"op":"update_multisided","id":{},"bubble":{:.3},"fullness":{:.3},"optimize":true}}"#,
                                b.id, self.params.ms_bubble, self.params.ms_fullness
                            ),
                            false,
                        );
                }
            }
            BodyKind::Surfaces { .. } => {
                ui.columns(2, |c| {
                    if accent_button(&mut c[0], "Drag CVs (1+G)", theme.accent, theme.accent_ink)
                        .clicked()
                    {
                        self.set_select_mode(SelectMode::Cv);
                    }
                    if accent_button(
                        &mut c[1],
                        "Thicken Sheet",
                        ORANGE,
                        StudioTheme::contrast_ink(ORANGE),
                    )
                    .clicked()
                    {
                        self.open_tool(CreateTool::Thicken);
                    }
                });
                ui.columns(2, |c| {
                    if soft_button(&mut c[0], "Promote -> Class-A", GREEN).clicked() {
                        self.run_action("class_a_promote");
                    }
                    if soft_button(&mut c[1], "Analyze Seam", TEAL).clicked() {
                        self.run_action("class_a_analyze");
                    }
                });
                ui.columns(3, |c| {
                    if c[0].button("Unjoin").clicked() {
                        self.run_action("unjoin");
                    }
                    if toggle_button(&mut c[1], theme, "Combs", self.show_combs, TEAL).clicked() {
                        self.show_combs = !self.show_combs;
                    }
                    if toggle_button(
                        &mut c[2],
                        theme,
                        "Iso-Grid",
                        self.eng.class_a.show_iso_grid,
                        GOLD,
                    )
                    .clicked()
                    {
                        self.run_action("toggle_iso_grid");
                    }
                });
            }
            BodyKind::PolygonMesh { .. } => {
                if soft_button(ui, "Mesh Tools", TEAL).clicked() {
                    self.set_workbench(ActiveWorkbench::Inspect);
                }
            }
        }
    }
}
