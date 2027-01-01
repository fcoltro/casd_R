//! The panel at the right side.

use eframe::egui::{self, Align2, Color32, CornerRadius, Margin, RichText, Stroke, Vec2};
use kernel_class_a::Continuity;

use crate::app::options::CreateTool;
use crate::app::state::StudioApp;
use crate::app::workbench::ActiveWorkbench;
use crate::objects::kind::BodyKind;
use crate::selection::state::SelectMode;
use crate::ui::icons::simple::{CadIcon, icon_button, icon_label_button};
use crate::ui::outliner::panel_resize_footer;
use crate::ui::ribbon::tabs::{HISTORY_BAR_H, TOP_CHROME_H};
use crate::ui::theme::{
    GOLD, GREEN, ORANGE, RED, StudioTheme, TEAL, VIOLET, accent_button, card_header_band, hairline,
    rep_colors, rep_pill, section_header, selection_banner, soft_button, toggle_button,
};

impl StudioApp {
    pub fn show_inspector(&mut self, ctx: &egui::Context) {
        let theme = self.theme();
        let insp_top = TOP_CHROME_H + 124.0;
        // A running command has its own dialog beside the model.
        if self.live_tool().is_some() {
            return;
        }
        if self.insp_collapsed {
            egui::Area::new(egui::Id::unique("aether_insp_reopen"))
                .anchor(Align2::RIGHT_TOP, Vec2::new(-12.0, insp_top))
                .show(ctx, |ui| {
                    theme.panel_frame(4).show(ui, |ui| {
                        if icon_label_button(
                            ui,
                            &theme,
                            CadIcon::ChevronLeft,
                            "Inspector (])",
                            false,
                            None,
                        )
                        .on_hover_text("Expand Right Context Inspector (])")
                        .clicked()
                        {
                            self.insp_collapsed = false;
                            self.inspector_pinned = true;
                        }
                    });
                });
            return;
        }
        if !self.inspector_visible() {
            return;
        }
        let screen = ctx.content_rect();
        let max_insp_w = (screen.width() * 0.40).clamp(276.0, 460.0);
        let default_insp_w = (screen.width() * 0.23).clamp(264.0, 296.0);
        let insp_w = self
            .insp_width
            .unwrap_or(default_insp_w)
            .clamp(248.0, max_insp_w);
        let max_insp_h = (screen.height() - insp_top - HISTORY_BAR_H - 14.0).max(180.0);
        let default_insp_h = (max_insp_h * 0.84).clamp(220.0_f32.min(max_insp_h), max_insp_h);
        let insp_h = self
            .insp_height
            .unwrap_or(default_insp_h)
            .clamp(180.0, max_insp_h);
        let mut new_insp_h = self.insp_height;
        let mut new_insp_w = self.insp_width;
        let ctx_title = if self.measure.active {
            "3D Caliper"
        } else if self.create_tool.is_some() {
            "Create Tool"
        } else if self.editing_feature_id.is_some() {
            "Edit Feature"
        } else if self.eng.workbench != ActiveWorkbench::Modeling {
            self.eng.workbench.title()
        } else {
            "Inspector"
        };
        let mut collapse_now = false;
        egui::Area::new(egui::Id::unique("aether_inspector"))
            .anchor(Align2::RIGHT_TOP, Vec2::new(-12.0, insp_top))
            .show(ctx, |ui| {
                theme.panel_frame(10).show(ui, |ui| {
                    ui.set_width(insp_w);
                    ui.set_min_height(insp_h);
                    let content_top = ui.cursor().top();
                    // Compact Inspector Utility Strip: Context Title · Pin Toggle · Collapse Button
                    ui.horizontal(|ui| {
                        ui.label(
                            RichText::new(ctx_title.to_uppercase())
                                .size(9.4)
                                .strong()
                                .color(theme.muted),
                        );
                        ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
                            if icon_button(
                                ui,
                                &theme,
                                CadIcon::ChevronRight,
                                18.0,
                                Some(theme.muted),
                                false,
                                "Collapse Inspector (])",
                            )
                            .clicked()
                            {
                                collapse_now = true;
                            }
                            let pin_lbl = if self.inspector_pinned { "Pinned" } else { "Auto" };
                            let pin_btn = egui::Button::new(
                                RichText::new(pin_lbl)
                                    .size(9.2)
                                    .strong()
                                    .color(if self.inspector_pinned { theme.accent_ink } else { theme.muted }),
                            )
                            .fill(if self.inspector_pinned { theme.accent } else { theme.control_fill })
                            .stroke(Stroke::new(1.0, if self.inspector_pinned { theme.accent } else { theme.divider }))
                            .corner_radius(CornerRadius::same(4));
                            if ui
                                .add(pin_btn)
                                .on_hover_cursor(egui::CursorIcon::PointingHand)
                                .on_hover_text(if self.inspector_pinned {
                                    "Inspector Pinned Open — click to switch back to Auto-Hide when idle"
                                } else {
                                    "Inspector Auto-Hides when idle — click to Pin open (])"
                                })
                                .clicked()
                            {
                                self.inspector_pinned = !self.inspector_pinned;
                            }
                        });
                    });
                    hairline(ui, &theme);

                    let used_h = (ui.cursor().top() - content_top).max(0.0);
                    let scroll_h = (insp_h - used_h - 18.0).max(100.0);
                    ui.allocate_ui(Vec2::new(insp_w, scroll_h), |ui| {
                        egui::ScrollArea::vertical()
                            .id_salt("aether_insp_scroll")
                            .auto_shrink([false, false])
                            .max_height(scroll_h)
                            .show(ui, |ui| {
                                if self.measure.active {
                                    self.show_measure_inspector(ui, &theme);
                                } else if self.create_tool.is_some() {
                                    // All other tools have a dialog beside the model.
                                    self.show_evaluate_panel(ui, &theme);
                                } else if let Some(fid) = self.editing_feature_id {
                                    self.show_feature_editor_inspector(ui, &theme, fid);
                                } else if self.eng.workbench != ActiveWorkbench::Modeling {
                                    self.show_workbench_inspector(ui, &theme);
                                } else if !self.measure.pinned.is_empty()
                                    && self.selected_ids.is_empty()
                                    && self.picked_face.is_none()
                                    && self.picked_edges.is_none()
                                    && self.picked_cv.is_none()
                                {
                                    self.show_measure_inspector(ui, &theme);
                                } else {
                                    self.show_context_inspector(ui, &theme);
                                }
                            });
                    });

                    // Interactive Bottom & Corner Resize Handle Bar for Right Inspector
                    panel_resize_footer(
                        ui,
                        &theme,
                        insp_w,
                        insp_h,
                        180.0,
                        max_insp_h,
                        248.0,
                        max_insp_w,
                        false,
                        &mut new_insp_h,
                        &mut new_insp_w,
                    );
                });
            });
        self.insp_height = new_insp_h;
        self.insp_width = new_insp_w;
        if collapse_now {
            self.inspector_pinned = false;
            self.insp_collapsed = true;
        }
    }

    fn show_measure_inspector(&mut self, ui: &mut egui::Ui, theme: &StudioTheme) {
        let u = self.eng.unit;
        let us = u.factor();
        let ul = u.suffix();
        card_header_band(
            ui,
            theme,
            "3D Caliper & Measure (M)",
            Some((
                if self.measure.active {
                    "SNAPPING"
                } else {
                    "PINNED"
                },
                GOLD,
            )),
        );
        ui.label(
            RichText::new(if self.measure.active {
                if self.measure.first.is_some() {
                    "Click Point B to pin measurement · RMB clears Point A · Esc exits"
                } else {
                    "Hover any Vertex, Edge Midpoint, Face Center or Surface & click Point A"
                }
            } else {
                "Pinned 3D measurements stay visible while modeling. Press M to add more."
            })
            .size(10.0)
            .color(theme.muted),
        );
        ui.checkbox(
            &mut self.measure.show_components,
            "Show ΔX / ΔY / ΔZ Projection Legs",
        );

        if let (Some(a), Some(h)) = (self.measure.first, self.measure.hover) {
            let d = (h.pos - a.pos) * us;
            let dist = d.length();
            let elev = d.z.atan2(d.x.hypot(d.y)).to_degrees();
            theme.metric_frame().show(ui, |ui| {
                ui.label(
                    RichText::new(format!("Live D = {dist:.3} {ul}"))
                        .monospace()
                        .strong()
                        .size(12.2)
                        .color(GOLD),
                );
                ui.label(
                    RichText::new(format!(
                        "ΔX {:+.3}   ΔY {:+.3}   ΔZ {:+.3} {ul}",
                        d.x, d.y, d.z
                    ))
                    .monospace()
                    .size(9.8)
                    .color(theme.text),
                );
                ui.label(
                    RichText::new(format!(
                        "Elevation: {elev:+.1}°  ·  {} → {}",
                        a.kind.label(),
                        h.kind.label()
                    ))
                    .size(9.5)
                    .color(TEAL),
                );
            });
        }

        if !self.measure.pinned.is_empty() {
            section_header(
                ui,
                "Pinned Measurements",
                Some((&format!("{}", self.measure.pinned.len()), GOLD)),
            );
            let mut del_idx: Option<usize> = None;
            for (i, m) in self.measure.pinned.iter().enumerate() {
                let d = m.delta() * us;
                let dist = m.distance() * us;
                let elev = m.elevation_angle_deg();
                theme.metric_frame().show(ui, |ui| {
                    ui.horizontal(|ui| {
                        ui.label(
                            RichText::new(format!("M{}: {:.3} {ul}", i + 1, dist))
                                .monospace()
                                .strong()
                                .size(10.8)
                                .color(GOLD),
                        );
                        ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
                            if ui
                                .small_button("×")
                                .on_hover_text("Remove measurement")
                                .clicked()
                            {
                                del_idx = Some(i);
                            }
                            ui.label(
                                RichText::new(format!("{elev:+.1}°"))
                                    .monospace()
                                    .size(9.4)
                                    .color(TEAL),
                            );
                        });
                    });
                    ui.label(
                        RichText::new(format!(
                            "ΔX {:+.2} · ΔY {:+.2} · ΔZ {:+.2} {ul}",
                            d.x, d.y, d.z
                        ))
                        .monospace()
                        .size(9.4)
                        .color(theme.muted),
                    );
                });
            }
            if let Some(i) = del_idx {
                self.measure.pinned.remove(i);
            }
        }

        hairline(ui, theme);
        ui.columns(2, |c| {
            if accent_button(
                &mut c[0],
                if self.measure.active {
                    "Done (Esc)"
                } else {
                    "Measure (M)"
                },
                if self.measure.active {
                    GREEN
                } else {
                    theme.accent
                },
                if self.measure.active {
                    StudioTheme::contrast_ink(GREEN)
                } else {
                    theme.accent_ink
                },
            )
            .clicked()
            {
                self.measure.toggle();
            }
            if accent_button(&mut c[1], "Clear All", theme.control_fill, theme.text).clicked() {
                self.measure.clear_all();
            }
        });
    }

    fn show_context_inspector(&mut self, ui: &mut egui::Ui, theme: &StudioTheme) {
        let curve_ids = self.selected_curve_ids();
        let unit = self.eng.unit;
        let u_scale = unit.factor();
        let u_lbl = unit.suffix();

        // 1. Multi-Curve Surfacing
        if curve_ids.len() >= 2 && curve_ids.len() == self.selected_ids.len() {
            if selection_banner(
                ui,
                theme,
                &format!("{} Curves Selected", curve_ids.len()),
                TEAL,
            ) {
                self.clear_selection();
                return;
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
            ui.columns(2, |c| {
                if c[0].button("Join Touching Curves").clicked() {
                    self.run_action("join_curves");
                }
                if curve_ids.len() == 2 && c[1].button("G1 Bridge").clicked() {
                    self.run_action("bridge_curves");
                }
            });
            if (3..=6).contains(&curve_ids.len())
                && accent_button(
                    ui,
                    &format!("Fit {}-Sided xNURBS Patch", curve_ids.len()),
                    VIOLET,
                    StudioTheme::contrast_ink(VIOLET),
                )
                .clicked()
            {
                self.exec_cmd(&format!(r#"{{"op":"xnurbs_patch","ids":{},"continuity":"G2","bubble":0.35,"tension":0.55}}"#, Self::ids_json(&curve_ids)), false);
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
            return;
        }

        // 2. Two objects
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
                    return;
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
                    return;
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
                    return;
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
                return;
            }
        }

        // 3. Picked Control Vertex (`1` Mode)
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
                return;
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
            return;
        }

        // 4. Picked edges (`2` mode)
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
                return;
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
            return;
        }

        // 5. Picked face (`3` mode)
        if let Some(pf) = self.picked_face.clone()
            && self.doc.bodies.iter().any(|x| x.id == pf.body_id)
        {
            let banner = match pf.len() {
                1 => format!("Face #{}", pf.face_index),
                n => format!("{n} Faces Selected"),
            };
            if selection_banner(ui, theme, &banner, ORANGE) {
                self.picked_face = None;
                return;
            }
            ui.horizontal(|ui| {
                if soft_button(ui, "Construction Plane (␣)", TEAL).clicked() {
                    self.toggle_construction_plane();
                }
                if ui.button("Its Edges (^2)").clicked() {
                    self.convert_selection(SelectMode::Edge);
                }
            });
            return;
        }

        // 6. Single Selected Body Inspector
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
                return;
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
                            RichText::new(format!(
                                "Exact Arc Length: {:.4} {u_lbl}",
                                len * u_scale
                            ))
                            .monospace()
                            .size(10.0)
                            .color(TEAL),
                        );
                    }
                });
            }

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
                            self.exec_cmd(
                                &format!(r#"{{"op":"flip_curve","ids":[{}]}}"#, b.id),
                                false,
                            );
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
                            egui::Slider::new(&mut self.params.ms_fullness, 0.15..=1.2)
                                .text("Tension"),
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
                        if accent_button(
                            &mut c[0],
                            "Drag CVs (1+G)",
                            theme.accent,
                            theme.accent_ink,
                        )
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
                        if toggle_button(&mut c[1], theme, "Combs", self.show_combs, TEAL).clicked()
                        {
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
            return;
        }

        // 7. Multi-Body Selection (>2)
        if self.selected_ids.len() > 2 {
            if selection_banner(
                ui,
                theme,
                &format!("{} Bodies Selected", self.selected_ids.len()),
                theme.accent,
            ) {
                self.clear_selection();
                return;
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
            return;
        }

        // 8. Active Class-A Continuity Diagnostics (when triggered with no body selected)
        if !self.eng.class_a.seam_reports.is_empty() {
            card_header_band(
                ui,
                theme,
                "Class-A Seam Diagnostics",
                Some(("G0–G3", GREEN)),
            );
            self.show_class_a_seam_diagnostics_card(ui, theme);
            return;
        }

        // 9. Clean Minimalist Direct-Modeling Quick Guide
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
            if soft_button(&mut c[1], "xNURBS Patch", TEAL).clicked() {
                self.open_tool(CreateTool::Xnurbs);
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
