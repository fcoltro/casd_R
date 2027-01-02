//! What the panel shows for several objects, and for points, edges and faces.

use eframe::egui::{self, Color32, RichText};
use kernel_class_a::Continuity;

use crate::app::options::CreateTool;
use crate::app::state::StudioApp;
use crate::objects::kind::BodyKind;
use crate::selection::state::SelectMode;
use crate::ui::icons::simple::{CadIcon, icon_label_button};
use crate::ui::theme::{
    GOLD, GREEN, ORANGE, RED, StudioTheme, TEAL, VIOLET, accent_button, card_header_band, hairline,
    rep_pill, section_header, selection_banner, soft_button, toggle_button,
};

impl StudioApp {
    /// Several curves: what can be made of them.
    pub(crate) fn curves_card(&mut self, ui: &mut egui::Ui, theme: &StudioTheme) -> bool {
        let curve_ids = self.selected_curve_ids();
        if curve_ids.len() >= 2 && curve_ids.len() == self.selected_ids.len() {
            if selection_banner(
                ui,
                theme,
                &format!("{} Curves Selected", curve_ids.len()),
                TEAL,
            ) {
                self.clear_selection();
                return true;
            }
            section_header(ui, "Surface from Curves", None);
            if accent_button(ui, "Loft (L)", theme.accent, theme.accent_ink).clicked() {
                self.run_action("loft");
            }
            if soft_button(
                ui,
                if curve_ids.len() >= 3 {
                    "2-Rail Sweep (⇧P)"
                } else {
                    "1-Rail Bishop-RMF Sweep (⇧P)"
                },
                TEAL,
            )
            .clicked()
            {
                self.run_action("sweep");
            }
            if curve_ids.len() >= 4
                && soft_button(ui, "Surface Through the Network", TEAL).clicked()
            {
                self.run_action("tool_network");
            }
            ui.columns(2, |c| {
                if c[0].button("Join Touching Curves").clicked() {
                    self.run_action("join_curves");
                }
                if curve_ids.len() == 2 && c[1].button("G1 Bridge").clicked() {
                    self.run_action("bridge_curves");
                }
            });
            if curve_ids.len() >= 3
                && accent_button(
                    ui,
                    &format!("Energy Patch in {} Curves", curve_ids.len()),
                    VIOLET,
                    StudioTheme::contrast_ink(VIOLET),
                )
                .clicked()
            {
                self.run_action("tool_fill");
            }
            if curve_ids.len() == 4
                && accent_button(
                    ui,
                    "4-Sided Square Coons Patch",
                    GOLD,
                    StudioTheme::contrast_ink(GOLD),
                )
                .clicked()
            {
                self.run_action("square");
            }
            return true;
        }
        false
    }

    /// Two objects: matching, distances and joining.
    pub(crate) fn pair_card(&mut self, ui: &mut egui::Ui, theme: &StudioTheme) -> bool {
        let u_scale = self.eng.unit.factor();
        let u_lbl = self.eng.unit.suffix();
        if self.selected_ids.len() == 2 {
            let a = self
                .doc
                .bodies
                .iter()
                .find(|b| b.id == self.selected_ids[0])
                .cloned();
            let b = self
                .doc
                .bodies
                .iter()
                .find(|b| b.id == self.selected_ids[1])
                .cloned();
            if let (Some(a), Some(b)) = (a, b) {
                if selection_banner(ui, theme, "2 Bodies Selected [A / B]", ORANGE) {
                    self.clear_selection();
                    return true;
                }
                if matches!(a.kind, BodyKind::Curve3D { .. })
                    != matches!(b.kind, BodyKind::Curve3D { .. })
                {
                    section_header(ui, "Curve Path Array", Some(("Bishop RMF", TEAL)));
                    ui.label(format!("{} → {}", a.name, b.name));
                    ui.add(
                        egui::Slider::new(&mut self.params.curve_array_count, 2..=16)
                            .text("Instances"),
                    );
                    if accent_button(ui, "Place Along 3D Curve", theme.accent, theme.accent_ink)
                        .clicked()
                    {
                        self.run_action("array_curve");
                    }
                    return true;
                }
                let a_is_surf = matches!(
                    a.kind,
                    BodyKind::BezierGroup { .. } | BodyKind::Surfaces { .. }
                );
                let b_is_surf = matches!(
                    b.kind,
                    BodyKind::BezierGroup { .. } | BodyKind::Surfaces { .. }
                );
                if a_is_surf && b_is_surf {
                    section_header(
                        ui,
                        "Cross-Body Class-A Surface Match",
                        Some(("G0–G3", ORANGE)),
                    );
                    theme.metric_frame().show(ui, |ui| {
                        ui.horizontal(|ui| {
                            ui.label(
                                RichText::new("[Target A]")
                                    .color(theme.accent)
                                    .strong()
                                    .size(9.8),
                            );
                            ui.label(RichText::new(&a.name).size(10.0));
                        });
                        ui.horizontal(|ui| {
                            ui.label(RichText::new("[Slave B]").color(ORANGE).strong().size(9.8));
                            ui.label(RichText::new(&b.name).size(10.0));
                        });
                    });
                    ui.columns(4, |c| {
                        for (i, (lv, lbl)) in [
                            (Continuity::G0, "G0"),
                            (Continuity::G1, "G1"),
                            (Continuity::G2, "G2"),
                            (Continuity::G3, "G3"),
                        ]
                        .into_iter()
                        .enumerate()
                        {
                            if toggle_button(
                                &mut c[i],
                                theme,
                                lbl,
                                self.eng.class_a.match_continuity == lv,
                                ORANGE,
                            )
                            .clicked()
                            {
                                self.eng.class_a.match_continuity = lv;
                            }
                        }
                    });
                    ui.add(
                        egui::Slider::new(&mut self.eng.class_a.match_beta1, 0.0..=2.5)
                            .text("β₁ (0=Auto)"),
                    );
                    ui.columns(2, |c| {
                        c[0].add(
                            egui::DragValue::new(&mut self.eng.class_a.match_beta2)
                                .range(-1.5..=1.5)
                                .speed(0.05)
                                .prefix("β₂: "),
                        );
                        c[1].add(
                            egui::DragValue::new(&mut self.eng.class_a.match_beta3)
                                .range(-1.5..=1.5)
                                .speed(0.05)
                                .prefix("β₃: "),
                        );
                    });
                    ui.horizontal(|ui| {
                        ui.checkbox(&mut self.eng.class_a.match_fair_interior, "Fair Interior");
                        ui.checkbox(&mut self.eng.class_a.match_lock_opposite, "Lock Opp Edge");
                    });
                    ui.columns(2, |c| {
                        if accent_button(
                            &mut c[0],
                            "Match [B] → [A]",
                            ORANGE,
                            StudioTheme::contrast_ink(ORANGE),
                        )
                        .clicked()
                        {
                            self.run_action("class_a_match");
                        }
                        if soft_button(&mut c[1], "Analyze Seam", GREEN).clicked() {
                            self.run_action("class_a_analyze");
                        }
                    });
                    hairline(ui, theme);
                    self.show_class_a_seam_diagnostics_card(ui, theme);
                    return true;
                }
                section_header(ui, "Two Objects", None);
                theme.metric_frame().show(ui, |ui| {
                    ui.horizontal(|ui| {
                        ui.label(RichText::new("[A]").color(theme.accent).strong());
                        ui.label(&a.name);
                        rep_pill(ui, a.kind.rep_info());
                    });
                });
                theme.metric_frame().show(ui, |ui| {
                    ui.horizontal(|ui| {
                        ui.label(RichText::new("[B]").color(ORANGE).strong());
                        ui.label(&b.name);
                        rep_pill(ui, b.kind.rep_info());
                    });
                });
                let m = self.doc.measure_selection(&self.selected_ids, None);
                if let (Some(cd), Some(gap)) = (m.pair_distance, m.pair_min_clearance) {
                    theme.metric_frame().show(ui, |ui| {
                        ui.horizontal(|ui| {
                            ui.label(
                                RichText::new(format!("Center Δ = {:.3} {u_lbl}", cd * u_scale))
                                    .monospace()
                                    .size(10.0),
                            );
                            ui.with_layout(
                                egui::Layout::right_to_left(egui::Align::Center),
                                |ui| {
                                    ui.label(
                                        RichText::new(if gap <= 1e-4 {
                                            "Overlap".into()
                                        } else {
                                            format!("Gap = {:.3} {u_lbl}", gap * u_scale)
                                        })
                                        .monospace()
                                        .size(10.0)
                                        .color(if gap <= 1e-4 { GREEN } else { TEAL }),
                                    );
                                },
                            );
                        });
                    });
                }
                ui.horizontal(|ui| {
                    if icon_label_button(ui, theme, CadIcon::Swap, "Swap", false, None).clicked() {
                        self.selected_ids.reverse();
                    }
                });
                if soft_button(ui, "Join Selected Bodies", TEAL).clicked() {
                    self.run_action("join");
                }
                return true;
            }
        }
        false
    }

    /// Picked control points.
    pub(crate) fn points_card(&mut self, ui: &mut egui::Ui, theme: &StudioTheme) -> bool {
        let u_scale = self.eng.unit.factor();
        let u_lbl = self.eng.unit.suffix();
        if let Some(cv) = self.picked_cv.clone()
            && let Some(b) = self.doc.bodies.iter().find(|x| x.id == cv.body_id).cloned()
        {
            let rep = b.kind.rep_info();
            let editable = matches!(rep.category, "curve" | "nurbs");
            let cv_title = if cv.len() == 1 {
                format!("Control Vertex #{}", cv.cv_index)
            } else {
                format!("{} Control Vertices Selected", cv.len())
            };
            if selection_banner(ui, theme, &cv_title, VIOLET) {
                self.picked_cv = None;
                return true;
            }
            theme.metric_frame().show(ui, |ui| {
                ui.horizontal(|ui| {
                    ui.label(&b.name);
                    rep_pill(ui, rep);
                });
                ui.label(
                    RichText::new(format!(
                        "({:.3}, {:.3}, {:.3}) {u_lbl}",
                        cv.pt.x * u_scale,
                        cv.pt.y * u_scale,
                        cv.pt.z * u_scale
                    ))
                    .monospace(),
                );
            });
            if editable {
                let all_cv_json = Self::usize_json(&cv.all_indices());
                if accent_button(
                    ui,
                    "Drag CV(s) Live in 3D (G)",
                    theme.accent,
                    theme.accent_ink,
                )
                .clicked()
                {
                    self.start_modal_move();
                }
                ui.columns(3, |c| {
                    if c[0].button("+Z 0.35").clicked() {
                        self.exec_cmd(&format!(r#"{{"op":"move_cv","id":{},"cv_index":{},"cv_indices":{all_cv_json},"dx":0,"dy":0,"dz":0.35}}"#, b.id, cv.cv_index), false);
                    }
                    if c[1].button("−Z 0.35").clicked() {
                        self.exec_cmd(&format!(r#"{{"op":"move_cv","id":{},"cv_index":{},"cv_indices":{all_cv_json},"dx":0,"dy":0,"dz":-0.35}}"#, b.id, cv.cv_index), false);
                    }
                    if soft_button(&mut c[2], "Combs", TEAL).clicked() {
                        self.show_combs = !self.show_combs;
                    }
                });
            }
            if ui.button("Select Parent Body (Ctrl+4)").clicked() {
                self.convert_selection(SelectMode::Body);
            }
            return true;
        }
        false
    }

    /// Picked edges.
    pub(crate) fn edges_card(&mut self, ui: &mut egui::Ui, theme: &StudioTheme) -> bool {
        let u_scale = self.eng.unit.factor();
        let u_lbl = self.eng.unit.suffix();
        if let Some(pe) = self.picked_edges.clone()
            && !pe.edge_indices.is_empty()
            && let Some(b) = self.doc.bodies.iter().find(|x| x.id == pe.body_id).cloned()
        {
            if selection_banner(
                ui,
                theme,
                &format!("{} Edge(s) Selected", pe.edge_indices.len()),
                GOLD,
            ) {
                self.picked_edges = None;
                return true;
            }
            let total_len: f64 = pe
                .edge_indices
                .iter()
                .filter_map(|&ei| b.cache.edges_meta.iter().find(|e| e.edge_index == ei))
                .map(|e| e.length)
                .sum();
            theme.metric_frame().show(ui, |ui| {
                ui.horizontal(|ui| {
                    ui.label(
                        RichText::new(format!("ΣL = {:.3} {u_lbl}", total_len * u_scale))
                            .monospace()
                            .size(10.5),
                    );
                });
            });
            if accent_button(
                ui,
                "Extract as Curve",
                TEAL,
                StudioTheme::contrast_ink(TEAL),
            )
            .clicked()
            {
                self.run_action("extract_edge_curve");
            }
            if pe.edge_indices.len() >= 3
                && accent_button(
                    ui,
                    "Energy Patch",
                    ORANGE,
                    StudioTheme::contrast_ink(ORANGE),
                )
                .clicked()
            {
                self.run_action("tool_fill");
            }
            return true;
        }
        false
    }

    /// Picked faces.
    pub(crate) fn face_card(&mut self, ui: &mut egui::Ui, theme: &StudioTheme) -> bool {
        if let Some(pf) = self.picked_face.clone()
            && self.doc.bodies.iter().any(|x| x.id == pf.body_id)
        {
            let banner = match pf.len() {
                1 => format!("Face #{}", pf.face_index),
                n => format!("{n} Faces Selected"),
            };
            if selection_banner(ui, theme, &banner, ORANGE) {
                self.picked_face = None;
                return true;
            }
            ui.horizontal(|ui| {
                if soft_button(ui, "Construction Plane (␣)", TEAL).clicked() {
                    self.toggle_construction_plane();
                }
                if ui.button("Its Edges (^2)").clicked() {
                    self.convert_selection(SelectMode::Edge);
                }
            });
            return true;
        }
        false
    }

    /// More than two objects.
    pub(crate) fn objects_card(&mut self, ui: &mut egui::Ui, theme: &StudioTheme) -> bool {
        if self.selected_ids.len() > 2 {
            if selection_banner(
                ui,
                theme,
                &format!("{} Bodies Selected", self.selected_ids.len()),
                theme.accent,
            ) {
                self.clear_selection();
                return true;
            }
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
            ui.columns(2, |c| {
                if soft_button(&mut c[0], "Join Bodies", TEAL).clicked() {
                    self.run_action("join");
                }
                if c[1].button("Mirror (Alt+X)").clicked() {
                    self.open_tool(CreateTool::Mirror);
                }
            });
            ui.columns(2, |c| {
                if c[0].button("Group (^G)").clicked() {
                    self.run_action("group");
                }
                if c[1].button("Ungroup").clicked() {
                    self.run_action("ungroup");
                }
            });
            if accent_button(
                ui,
                "Delete Selected",
                Color32::from_rgba_unmultiplied(RED.r(), RED.g(), RED.b(), 36),
                RED,
            )
            .clicked()
            {
                self.run_action("delete");
            }
            return true;
        }
        false
    }

    /// The continuity of surfaces that were checked.
    pub(crate) fn seams_card(&mut self, ui: &mut egui::Ui, theme: &StudioTheme) -> bool {
        if !self.eng.class_a.seam_reports.is_empty() {
            card_header_band(
                ui,
                theme,
                "Class-A Seam Diagnostics",
                Some(("G0–G3", GREEN)),
            );
            self.show_class_a_seam_diagnostics_card(ui, theme);
            return true;
        }
        false
    }

    /// Nothing is selected: a short guide.
    pub(crate) fn guide(&mut self, ui: &mut egui::Ui, theme: &StudioTheme) {
        card_header_band(
            ui,
            theme,
            "Aether Studio · wgpu + egui",
            Some(("4× MSAA", GREEN)),
        );
        ui.label(
            RichText::new(
                "• 1–5: CV / Edge / Face / Body / All · Space: CPlane\n\
                 • 1 + G: Drag control points of curves and surfaces\n\
                 • G / R / S: Modal Transform (X/Y/Z lock, Tab, RMB OK)\n\
                 • B: Fillet two surfaces · E: Extrude · O: Offset\n\
                 • L: Loft · ⇧P: Sweep · P: Pipe · Alt+X: Mirror\n\
                 • F: All commands · ⇧Q: Pie Menu · [ / ]: Hide Panels",
            )
            .size(10.3)
            .color(theme.muted),
        );
        ui.columns(2, |c| {
            if accent_button(&mut c[0], "Draw a Curve", theme.accent, theme.accent_ink).clicked() {
                self.open_tool(CreateTool::CurveSpline);
            }
            if soft_button(&mut c[1], "Energy Patch", TEAL).clicked() {
                self.open_tool(CreateTool::EnergyPatch);
            }
        });
        ui.columns(2, |c| {
            if c[0].button("Rep Colors (T)").clicked() {
                self.run_action("toggle_rep");
            }
            if c[1].button("Export .SVG View").clicked() {
                self.export_file_dialog("svg");
            }
        });
    }
}
