//! Interactive Engineering Workbench Panels, Live 2D Technical Vector Canvases (Sheet Metal
//! Flat Pattern & Concave Nesting, Tolerance Monte-Carlo Histogram), Design Configurations Table,
//! Bill of Materials, and the `fx` Symbolic Formula Sheet (`ParamSheet`) for Aether Studio.

use eframe::egui::{self, Align2, Color32, CornerRadius, FontId, Pos2, Rect, RichText, Sense, Stroke, Vec2};
use kernel_math::DVec2;
use kernel_sheetmetal::{BendDirection, FlangeEdge};

use crate::app::StudioApp;
use crate::theme::{
    ACCENT, GOLD, GREEN, ORANGE, RED, StudioTheme, TEAL, VIOLET, accent_button,
    card_header_band, hairline, prop_row, section_header, soft_button, toggle_button, unit_drag,
};
use crate::workbenches::{
    ActiveWorkbench, BOM_MATERIALS, Canvas2DView, FormulaRow, SHEET_GAUGE_PRESETS, SceneMateKind,
    Sheet2DTab, SheetCutoutKind, SheetOpKind, turbo_rgba,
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
            ActiveWorkbench::SheetMetal => self.show_sheet_metal_inspector(ui, theme),
            ActiveWorkbench::Assembly => self.show_assembly_inspector(ui, theme),
            ActiveWorkbench::Inspect => self.show_inspect_inspector(ui, theme),
        }
    }

    // ===================== Sheet Metal & 2D Nesting Workbench =====================

    fn show_sheet_metal_inspector(&mut self, ui: &mut egui::Ui, theme: &StudioTheme) {
        let eff_k = self.eng.sheet_metal.effective_k_factor();
        card_header_band(
            ui,
            theme,
            "Sheet Metal & Nesting",
            Some((&format!("K={eff_k:.2}"), TEAL)),
        );

        section_header(ui, "Gauge Preset & Base Tab", None);
        let cur_gauge = SHEET_GAUGE_PRESETS
            .get(self.eng.sheet_metal.gauge_idx)
            .map(|g| g.0)
            .unwrap_or("Custom Gauge");
        let mut pick_gauge: Option<usize> = None;
        egui::ComboBox::from_id_salt("sm_gauge_combo")
            .width(268.0)
            .selected_text(cur_gauge)
            .show_ui(ui, |ui| {
                for (gi, g) in SHEET_GAUGE_PRESETS.iter().enumerate() {
                    if ui.selectable_label(self.eng.sheet_metal.gauge_idx == gi, g.0).clicked() {
                        pick_gauge = Some(gi);
                    }
                }
            });
        if let Some(gi) = pick_gauge {
            self.eng.sheet_metal.apply_gauge_preset(gi);
        }

        ui.columns(2, |c| {
            c[0].add(egui::DragValue::new(&mut self.eng.sheet_metal.base_width).range(10.0..=200.0).speed(0.5).prefix("W: ").suffix(" mm"));
            c[1].add(egui::DragValue::new(&mut self.eng.sheet_metal.base_length).range(10.0..=200.0).speed(0.5).prefix("L: ").suffix(" mm"));
        });
        ui.columns(2, |c| {
            c[0].add(egui::DragValue::new(&mut self.eng.sheet_metal.thickness).range(0.5..=8.0).speed(0.1).prefix("t: ").suffix(" mm"));
            c[1].add(egui::DragValue::new(&mut self.eng.sheet_metal.bend_radius).range(0.5..=12.0).speed(0.1).prefix("R: ").suffix(" mm"));
        });
        ui.horizontal(|ui| {
            ui.checkbox(&mut self.eng.sheet_metal.auto_din_k, "Auto DIN 6935 K");
            if !self.eng.sheet_metal.auto_din_k {
                ui.add(egui::DragValue::new(&mut self.eng.sheet_metal.k_factor).range(0.15..=0.85).speed(0.01).prefix("K: "));
            }
        });

        hairline(ui, theme);
        ui.columns(2, |c| {
            if toggle_button(&mut c[0], theme, "Flange Tree", self.eng.sheet_metal.use_flange_tree, TEAL).clicked() {
                self.eng.sheet_metal.use_flange_tree = true;
            }
            if toggle_button(&mut c[1], theme, "Quick Bracket", !self.eng.sheet_metal.use_flange_tree, ACCENT).clicked() {
                self.eng.sheet_metal.use_flange_tree = false;
            }
        });

        if self.eng.sheet_metal.use_flange_tree {
            ui.horizontal_wrapped(|ui| {
                if ui.small_button("U-Channel").clicked() {
                    self.eng.sheet_metal.load_preset_u_channel();
                }
                if ui.small_button("Z-Jog").clicked() {
                    self.eng.sheet_metal.load_preset_z_jog_bracket();
                }
                if ui.small_button("4-Wall Tray").clicked() {
                    self.eng.sheet_metal.load_preset_box_tray();
                }
            });
            ui.horizontal_wrapped(|ui| {
                if soft_button(ui, "+Flange", TEAL).clicked() {
                    self.eng.sheet_metal.add_flange_node(SheetOpKind::EdgeFlange);
                }
                if soft_button(ui, "+Hem", ACCENT).clicked() {
                    self.eng.sheet_metal.add_flange_node(SheetOpKind::Hem180);
                }
                if soft_button(ui, "+Z-Jog", VIOLET).clicked() {
                    self.eng.sheet_metal.add_flange_node(SheetOpKind::ZJog);
                }
                if ui.small_button("+Hole").clicked() {
                    self.eng.sheet_metal.add_cutout_node(SheetCutoutKind::Circle);
                }
                if ui.small_button("+Slot").clicked() {
                    self.eng.sheet_metal.add_cutout_node(SheetCutoutKind::ObroundSlot);
                }
            });

            let mut del_fl: Option<usize> = None;
            let mut del_cut: Option<usize> = None;
            theme.metric_frame().show(ui, |ui| {
                for (fi, node) in self.eng.sheet_metal.flange_tree.iter_mut().enumerate() {
                    ui.push_id(node.id, |ui| {
                        ui.horizontal(|ui| {
                            ui.checkbox(&mut node.enabled, "");
                            let edge_lbl = match node.edge {
                                FlangeEdge::PosX => "+X",
                                FlangeEdge::NegX => "-X",
                                FlangeEdge::PosY => "+Y",
                                FlangeEdge::NegY => "-Y",
                            };
                            if node.parent_idx == 0
                                && ui.small_button(edge_lbl).on_hover_text("Cycle Base Edge").clicked()
                            {
                                node.edge = match node.edge {
                                    FlangeEdge::PosX => FlangeEdge::NegX,
                                    FlangeEdge::NegX => FlangeEdge::PosY,
                                    FlangeEdge::PosY => FlangeEdge::NegY,
                                    FlangeEdge::NegY => FlangeEdge::PosX,
                                };
                            }
                            let dir_lbl = if node.direction == BendDirection::Up { "↑" } else { "↓" };
                            if ui.small_button(dir_lbl).on_hover_text("Toggle UP / DOWN bend").clicked() {
                                node.direction = if node.direction == BendDirection::Up {
                                    BendDirection::Down
                                } else {
                                    BendDirection::Up
                                };
                            }
                            ui.label(RichText::new(&node.name).size(9.4).color(if node.enabled { theme.text } else { theme.muted }));
                            ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
                                if ui.small_button("×").clicked() {
                                    del_fl = Some(fi);
                                }
                                ui.add(egui::DragValue::new(&mut node.leg_len).range(2.0..=80.0).speed(0.5).suffix("mm"));
                            });
                        });
                    });
                }
                for (ci, cut) in self.eng.sheet_metal.cutout_tree.iter_mut().enumerate() {
                    ui.push_id(cut.id + 10_000, |ui| {
                        ui.horizontal(|ui| {
                            ui.checkbox(&mut cut.enabled, "");
                            ui.label(RichText::new(format!("○ {}", cut.name)).size(9.2).color(theme.readable_accent(GOLD)));
                            ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
                                if ui.small_button("×").clicked() {
                                    del_cut = Some(ci);
                                }
                                ui.add(egui::DragValue::new(&mut cut.param_a).range(1.0..=30.0).speed(0.3).suffix("mm"));
                            });
                        });
                    });
                }
            });
            if let Some(i) = del_fl {
                self.eng.sheet_metal.flange_tree.remove(i);
            }
            if let Some(i) = del_cut {
                self.eng.sheet_metal.cutout_tree.remove(i);
            }
        } else {
            section_header(ui, "Quick Bracket Parameters", None);
            ui.columns(2, |c| {
                c[0].add(egui::DragValue::new(&mut self.eng.sheet_metal.right_flange_len).range(0.0..=80.0).speed(0.5).prefix("+X: ").suffix(" mm"));
                c[1].add(egui::DragValue::new(&mut self.eng.sheet_metal.left_flange_len).range(0.0..=80.0).speed(0.5).prefix("-X: ").suffix(" mm"));
            });
            ui.horizontal(|ui| {
                ui.checkbox(&mut self.eng.sheet_metal.add_top_hem, "180° Top Hem");
                ui.add(egui::DragValue::new(&mut self.eng.sheet_metal.hole_radius).range(0.0..=15.0).speed(0.2).prefix("Hole R: "));
            });
        }

        ui.columns(2, |c| {
            if accent_button(&mut c[0], "Fold 3D B-Rep", TEAL, StudioTheme::contrast_ink(TEAL)).clicked() {
                match self.eng.sheet_metal.fold_into_doc(&mut self.doc) {
                    Ok((id, msg)) => {
                        self.sync_doc_changed();
                        self.select_body(id, false);
                        self.cam.frame_scene(&self.doc, &self.selected_ids);
                        self.set_toast(msg, false);
                    }
                    Err(e) => self.set_toast(e, true),
                }
            }
            if soft_button(&mut c[1], "Unfold 2D Flat", GOLD).clicked() {
                match self.eng.sheet_metal.unfold_now() {
                    Ok(msg) => self.set_toast(msg, false),
                    Err(e) => self.set_toast(e, true),
                }
            }
        });

        // Compact Press-Brake Bend Table summary
        if !self.eng.sheet_metal.bend_table.is_empty() {
            section_header(
                ui,
                "Press-Brake Bend Table",
                Some((&format!("{} bends", self.eng.sheet_metal.bend_table.len()), GOLD)),
            );
            theme.metric_frame().show(ui, |ui| {
                for r in self.eng.sheet_metal.bend_table.iter().take(5) {
                    let (dir, col) = match r.direction {
                        BendDirection::Up => ("UP", TEAL),
                        BendDirection::Down => ("DN", ORANGE),
                    };
                    ui.label(
                        RichText::new(format!(
                            "B{} {dir} {:.0}° R{:.1} · BA={:.2} BD={:.2}",
                            r.bend_no, r.angle_deg, r.inner_radius, r.bend_allowance, r.bend_deduction
                        ))
                        .monospace()
                        .size(9.0)
                        .color(col),
                    );
                }
            });
        }

        hairline(ui, theme);
        section_header(ui, "2D True-Shape Sheet Nesting", None);
        ui.horizontal(|ui| {
            ui.checkbox(&mut self.eng.sheet_metal.nest_use_current_part, "Nest Active Blank");
            ui.add(egui::DragValue::new(&mut self.eng.sheet_metal.nest_qty).range(1..=12).prefix("Qty: "));
        });
        ui.columns(3, |c| {
            c[0].add(egui::DragValue::new(&mut self.eng.sheet_metal.sheet_w).range(30.0..=500.0).prefix("W:"));
            c[1].add(egui::DragValue::new(&mut self.eng.sheet_metal.sheet_h).range(20.0..=400.0).prefix("H:"));
            c[2].add(egui::DragValue::new(&mut self.eng.sheet_metal.kerf_mm).range(0.1..=5.0).speed(0.1).prefix("K:"));
        });
        ui.columns(2, |c| {
            if soft_button(&mut c[0], "Run 2D Nesting", ACCENT).clicked() {
                let msg = self.eng.sheet_metal.run_nesting();
                self.set_toast(msg, false);
            }
            if c[1].button("Export .DXF").clicked() {
                self.export_sheet_metal_dxf_dialog();
            }
        });
        ui.columns(2, |c| {
            if c[0].button("Export Flat .SVG").clicked() {
                self.export_sheet_metal_svg_dialog();
            }
            if c[1].button("Bend Table .CSV").clicked() {
                self.export_bend_table_csv_dialog();
            }
        });

        if self.eng.sheet_metal.flat_pattern.is_some() || self.eng.sheet_metal.nesting.is_some() {
            let lbl = if self.eng.sheet_metal.preview_open {
                "Hide 2D Flat / Nest Preview"
            } else {
                "Open 2D Flat / Nest Preview"
            };
            if ui.button(lbl).clicked() {
                self.eng.sheet_metal.preview_open = !self.eng.sheet_metal.preview_open;
            }
        }

        theme.metric_frame().show(ui, |ui| {
            ui.label(RichText::new(&self.eng.sheet_metal.last_summary).size(10.0).color(theme.muted));
        });
    }

    // ===================== Assembly, Interference, Exploded View, BOM & GD&T Workbench =====================

    fn show_assembly_inspector(&mut self, ui: &mut egui::Ui, theme: &StudioTheme) {
        let unit = self.eng.unit;
        let u_scale = unit.factor();
        let u_lbl = unit.suffix();
        let visible_n = self.doc.bodies.iter().filter(|b| b.in_scene()).count();
        card_header_band(
            ui,
            theme,
            "Scene Assembly & BOM",
            Some((&format!("{visible_n} PARTS"), GOLD)),
        );

        // 1. Real Scene Multi-Body Mates (kernel-assembly SE(3))
        section_header(ui, "Multi-Body Mates (SE(3))", None);
        let sel_a = self.selected_ids.first().copied();
        let sel_b = self.selected_ids.get(1).copied();
        let body_names: std::collections::HashMap<u64, String> = self
            .doc
            .bodies
            .iter()
            .map(|b| (b.id, b.name.clone()))
            .collect();
        let name_of = |id: u64| -> String {
            body_names
                .get(&id)
                .cloned()
                .unwrap_or_else(|| format!("#{id}"))
        };

        theme.metric_frame().show(ui, |ui| {
            ui.horizontal(|ui| {
                let sel_txt = match (sel_a, sel_b) {
                    (Some(a), Some(b)) => format!("{} ↔ {}", name_of(a), name_of(b)),
                    (Some(a), None) => format!("{} (Shift-click 2nd body)", name_of(a)),
                    _ => "Select 1 body to Ground, or 2 to Mate".into(),
                };
                ui.label(RichText::new(sel_txt).size(9.8).color(theme.text));
            });
            ui.horizontal(|ui| {
                let g_cnt = self.eng.assembly.grounded_ids.len();
                ui.label(
                    RichText::new(format!("Grounded: {g_cnt}"))
                        .monospace()
                        .size(9.4)
                        .color(if g_cnt > 0 { TEAL } else { theme.muted }),
                );
                if let Some(a) = sel_a {
                    let is_g = self.eng.assembly.is_grounded(a);
                    let lbl = if is_g { "Unground Selected" } else { "⚓ Ground Selected" };
                    if ui.small_button(lbl).clicked() {
                        let now_g = self.eng.assembly.toggle_ground(a);
                        self.set_toast(
                            format!(
                                "{} '{}'",
                                if now_g { "Grounded" } else { "Ungrounded" },
                                name_of(a)
                            ),
                            false,
                        );
                    }
                }
            });
        });

        ui.columns(3, |c| {
            for (i, k) in [
                SceneMateKind::Coincident,
                SceneMateKind::Concentric,
                SceneMateKind::Offset,
            ]
            .into_iter()
            .enumerate()
            {
                if toggle_button(
                    &mut c[i],
                    theme,
                    k.label(),
                    self.eng.assembly.draft_mate_kind == k,
                    GOLD,
                )
                .clicked()
                {
                    self.eng.assembly.draft_mate_kind = k;
                }
            }
        });
        ui.columns(3, |c| {
            for (i, k) in [
                SceneMateKind::RigidLock,
                SceneMateKind::Gear,
                SceneMateKind::RackPinion,
            ]
            .into_iter()
            .enumerate()
            {
                let col = match k {
                    SceneMateKind::Gear => GOLD,
                    SceneMateKind::RackPinion => ORANGE,
                    _ => GREEN,
                };
                if toggle_button(
                    &mut c[i],
                    theme,
                    k.label(),
                    self.eng.assembly.draft_mate_kind == k,
                    col,
                )
                .clicked()
                {
                    self.eng.assembly.draft_mate_kind = k;
                    if k == SceneMateKind::RackPinion && self.eng.assembly.draft_mate_ratio < 0.05 {
                        self.eng.assembly.draft_mate_ratio = 1.0;
                    }
                }
            }
        });

        prop_row(ui, theme, "Mate Axis", |ui| {
            ui.columns(3, |c| {
                for (i, lbl) in ["X", "Y", "Z"].into_iter().enumerate() {
                    if toggle_button(
                        &mut c[i],
                        theme,
                        lbl,
                        self.eng.assembly.draft_mate_axis == i,
                        theme.accent,
                    )
                    .clicked()
                    {
                        self.eng.assembly.draft_mate_axis = i;
                    }
                }
            });
        });

        if matches!(
            self.eng.assembly.draft_mate_kind,
            SceneMateKind::Coincident | SceneMateKind::Offset | SceneMateKind::RackPinion
        ) {
            prop_row(ui, theme, "Offset", |ui| {
                unit_drag(
                    ui,
                    &mut self.eng.assembly.draft_mate_offset,
                    0.05,
                    Some(-25.0..=25.0),
                    "",
                    unit,
                    true,
                );
            });
        }
        if matches!(
            self.eng.assembly.draft_mate_kind,
            SceneMateKind::Gear | SceneMateKind::RackPinion
        ) {
            let (lbl, rng) = if self.eng.assembly.draft_mate_kind == SceneMateKind::Gear {
                ("Gear Ratio", -10.0..=10.0)
            } else {
                ("Pitch R", 0.1..=10.0)
            };
            prop_row(ui, theme, lbl, |ui| {
                ui.add(
                    egui::DragValue::new(&mut self.eng.assembly.draft_mate_ratio)
                        .range(rng)
                        .speed(0.05),
                );
            });
        }
        ui.horizontal(|ui| {
            if self.eng.assembly.draft_mate_kind == SceneMateKind::Concentric {
                ui.checkbox(&mut self.eng.assembly.draft_mate_driven, "Driven θ");
            }
            if matches!(
                self.eng.assembly.draft_mate_kind,
                SceneMateKind::Concentric | SceneMateKind::Offset | SceneMateKind::RackPinion
            ) {
                ui.checkbox(&mut self.eng.assembly.draft_mate_limit_enabled, "Limits");
            }
            ui.checkbox(&mut self.eng.assembly.draft_mate_flip_align, "Flip");
        });
        if self.eng.assembly.draft_mate_limit_enabled
            && matches!(
                self.eng.assembly.draft_mate_kind,
                SceneMateKind::Concentric | SceneMateKind::Offset | SceneMateKind::RackPinion
            )
        {
            let suf = if self.eng.assembly.draft_mate_kind == SceneMateKind::Concentric {
                "°"
            } else {
                u_lbl
            };
            ui.columns(2, |c| {
                c[0].add(
                    egui::DragValue::new(&mut self.eng.assembly.draft_mate_limit_min)
                        .speed(1.0)
                        .prefix("Min: ")
                        .suffix(suf),
                );
                c[1].add(
                    egui::DragValue::new(&mut self.eng.assembly.draft_mate_limit_max)
                        .speed(1.0)
                        .prefix("Max: ")
                        .suffix(suf),
                );
            });
        }

        ui.add_enabled_ui(sel_a.is_some() && sel_b.is_some(), |ui| {
            if soft_button(ui, "+ Add Mate Between 2 Selected Bodies", VIOLET).clicked()
                && let (Some(a), Some(b)) = (sel_a, sel_b)
            {
                match self.eng.assembly.add_scene_mate(a, b) {
                    Ok(_) => {
                        let msg = self.eng.assembly.solve_scene_assembly(&self.doc);
                        self.set_toast(msg, false);
                    }
                    Err(e) => self.set_toast(e, true),
                }
            }
        });

        // List active scene mates with inline Suppress toggle, Edit-in-Place & Delete
        let mut del_mate: Option<u64> = None;
        let mut toggle_mate: Option<u64> = None;
        let mut edit_toggle: Option<u64> = None;
        let mut mate_edited = false;
        if !self.eng.assembly.scene_mates.is_empty() {
            let cur_edit = self.eng.assembly.editing_mate_id;
            egui::ScrollArea::vertical()
                .id_salt("aether_asm_mates_list")
                .max_height(112.0)
                .show(ui, |ui| {
                    for m in &self.eng.assembly.scene_mates {
                        let ax_s = ["X", "Y", "Z"][m.axis.min(2)];
                        let drv = if m.driven { " [θ]" } else { "" };
                        let lim = if m.limit_enabled { " [LIM]" } else { "" };
                        let extra = match m.kind {
                            SceneMateKind::Gear => format!(" ×{:.2}", m.ratio),
                            SceneMateKind::RackPinion => format!(" R={:.2}", m.ratio),
                            _ if m.offset.abs() > 1e-4 => format!(" {:+.2}{u_lbl}", m.offset * u_scale),
                            _ => String::new(),
                        };
                        let is_ed = cur_edit == Some(m.id);
                        ui.horizontal(|ui| {
                            let mut en = m.enabled;
                            if ui.checkbox(&mut en, "").on_hover_text("Enable / Suppress Mate").changed() {
                                toggle_mate = Some(m.id);
                            }
                            let txt_col = if !m.enabled {
                                theme.muted
                            } else if is_ed {
                                GOLD
                            } else {
                                theme.text
                            };
                            let lbl_txt = format!(
                                "{} · {} ↔ {} ({ax_s}{extra}{drv}{lim})",
                                m.kind.label(),
                                name_of(m.body_a),
                                name_of(m.body_b)
                            );
                            if ui
                                .add(
                                    egui::Label::new(RichText::new(lbl_txt).size(9.2).color(txt_col))
                                        .truncate()
                                        .sense(Sense::click()),
                                )
                                .on_hover_text("Click to edit mate parameters inline")
                                .clicked()
                            {
                                edit_toggle = Some(m.id);
                            }
                            ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
                                if ui.small_button(RichText::new("×").color(theme.readable_accent(RED))).clicked() {
                                    del_mate = Some(m.id);
                                }
                            });
                        });
                    }
                });
        }
        if let Some(mid) = edit_toggle {
            self.eng.assembly.editing_mate_id = if self.eng.assembly.editing_mate_id == Some(mid) {
                None
            } else {
                Some(mid)
            };
        }
        if let Some(mid) = toggle_mate {
            let _ = self.eng.assembly.toggle_mate_enabled(mid);
            mate_edited = true;
        }
        if let Some(mid) = del_mate {
            self.eng.assembly.remove_scene_mate(mid);
            if self.eng.assembly.scene_mates.is_empty() {
                self.eng.assembly.reset_scene_poses();
            } else {
                mate_edited = true;
            }
        }

        // Inline Parametric Mate Editor for selected mate row
        if let Some(eid) = self.eng.assembly.editing_mate_id
            && let Some(m) = self.eng.assembly.scene_mates.iter_mut().find(|x| x.id == eid)
        {
            theme.metric_frame().show(ui, |ui| {
                ui.label(
                    RichText::new(format!("Edit Mate #{eid} ({})", m.kind.label()))
                        .strong()
                        .size(9.6)
                        .color(theme.readable_accent(GOLD)),
                );
                ui.columns(3, |c| {
                    for (i, lbl) in ["X", "Y", "Z"].into_iter().enumerate() {
                        if toggle_button(&mut c[i], theme, lbl, m.axis == i, theme.accent).clicked() {
                            m.axis = i;
                            mate_edited = true;
                        }
                    }
                });
                if matches!(m.kind, SceneMateKind::Coincident | SceneMateKind::Offset | SceneMateKind::RackPinion)
                    && ui.add(egui::DragValue::new(&mut m.offset).speed(0.05).prefix("Offset: ")).changed()
                {
                    mate_edited = true;
                }
                if matches!(m.kind, SceneMateKind::Gear | SceneMateKind::RackPinion) {
                    let pfx = if m.kind == SceneMateKind::Gear { "Ratio: " } else { "Pitch R: " };
                    if ui.add(egui::DragValue::new(&mut m.ratio).range(-10.0..=10.0).speed(0.05).prefix(pfx)).changed() {
                        mate_edited = true;
                    }
                }
                ui.horizontal(|ui| {
                    if m.kind == SceneMateKind::Concentric
                        && ui.checkbox(&mut m.driven, "Driven θ").changed()
                    {
                        mate_edited = true;
                    }
                    if ui.checkbox(&mut m.flip_align, "Flip").changed() {
                        mate_edited = true;
                    }
                    if matches!(m.kind, SceneMateKind::Concentric | SceneMateKind::Offset | SceneMateKind::RackPinion)
                        && ui.checkbox(&mut m.limit_enabled, "Limits").changed()
                    {
                        mate_edited = true;
                    }
                });
                if m.limit_enabled {
                    ui.columns(2, |c| {
                        if c[0].add(egui::DragValue::new(&mut m.limit_min).speed(1.0).prefix("Min: ")).changed() {
                            mate_edited = true;
                        }
                        if c[1].add(egui::DragValue::new(&mut m.limit_max).speed(1.0).prefix("Max: ")).changed() {
                            mate_edited = true;
                        }
                    });
                }
            });
        }
        if mate_edited {
            let msg = self.eng.assembly.solve_scene_assembly(&self.doc);
            self.set_toast(msg, false);
        }

        // Sub-Assembly Rigid Groups & Live SE(3) DOF Diagnostics
        ui.horizontal(|ui| {
            if ui
                .checkbox(&mut self.eng.assembly.rigid_sub_assemblies, "Rigid Sub-Assembly Groups")
                .on_hover_text("Bodies sharing an Outliner Group move rigidly together during SE(3) solve")
                .changed()
            {
                let msg = self.eng.assembly.solve_scene_assembly(&self.doc);
                self.set_toast(msg, false);
            }
        });
        if self.eng.assembly.last_free_dofs > 0 || self.eng.assembly.last_constraint_eqs > 0 {
            let rem = self
                .eng
                .assembly
                .last_free_dofs
                .saturating_sub(self.eng.assembly.last_constraint_eqs);
            ui.label(
                RichText::new(format!(
                    "SE(3): {} DOF · {} eqs · ~{rem} free · res {:.1e}",
                    self.eng.assembly.last_free_dofs,
                    self.eng.assembly.last_constraint_eqs,
                    self.eng.assembly.last_max_residual
                ))
                .monospace()
                .size(9.2)
                .color(if self.eng.assembly.last_converged { GREEN } else { GOLD }),
            );
        }

        // Live Kinematic Motion Player (Drive θ + Joint Limits + BVH Collision-Stop)
        let (lo_deg, hi_deg) = self.eng.assembly.effective_drive_bounds();
        let prev_ang = self.eng.assembly.drive_angle_deg;
        prop_row(ui, theme, "Drive θ", |ui| {
            ui.add(
                egui::Slider::new(&mut self.eng.assembly.drive_angle_deg, lo_deg..=hi_deg)
                    .suffix("°"),
            )
        });
        if (self.eng.assembly.drive_angle_deg - prev_ang).abs() > 1e-4 {
            self.eng.assembly.collision_stopped = false;
            if self.eng.assembly.scene_mates.iter().any(|m| m.enabled && m.driven) {
                let _ = self.eng.assembly.solve_scene_assembly(&self.doc);
            } else if self.eng.assembly.demo_overlay_active {
                let _ = self.eng.assembly.solve_gearbox();
            }
        }
        ui.horizontal(|ui| {
            let play_lbl = if self.eng.assembly.anim_playing { "⏸ Pause" } else { "▶ Play" };
            let play_col = if self.eng.assembly.anim_playing { ORANGE } else { GREEN };
            if accent_button(ui, play_lbl, play_col, StudioTheme::contrast_ink(play_col)).clicked() {
                self.eng.assembly.anim_playing = !self.eng.assembly.anim_playing;
                self.eng.assembly.collision_stopped = false;
            }
            ui.add(
                egui::DragValue::new(&mut self.eng.assembly.anim_speed_deg_s)
                    .range(5.0..=360.0)
                    .speed(2.0)
                    .suffix("°/s"),
            );
            ui.checkbox(&mut self.eng.assembly.anim_ping_pong, "Osc");
        });
        ui.horizontal(|ui| {
            ui.checkbox(&mut self.eng.assembly.stop_on_collision, "Stop on BVH Contact");
            ui.add(egui::DragValue::new(&mut self.eng.assembly.anim_min_deg).range(-360.0..=360.0).speed(2.0).suffix("°"));
            ui.add(egui::DragValue::new(&mut self.eng.assembly.anim_max_deg).range(-360.0..=360.0).speed(2.0).suffix("°"));
        });
        if self.eng.assembly.collision_stopped {
            ui.label(
                RichText::new("⚠ Motion halted on BVH solid contact")
                    .strong()
                    .size(9.5)
                    .color(theme.readable_accent(RED)),
            );
        }

        ui.columns(3, |c| {
            if accent_button(&mut c[0], "Solve Mates", GOLD, StudioTheme::contrast_ink(GOLD)).clicked() {
                let msg = self.eng.assembly.solve_scene_assembly(&self.doc);
                self.set_toast(msg, false);
            }
            if c[1].button("Reset Poses").clicked() {
                self.eng.assembly.reset_scene_poses();
                self.set_toast("Reset assembly poses to nominal", false);
            }
            if c[2].button("STEP Asm").clicked() {
                if self.eng.assembly.assembly.is_none() {
                    let _ = self.eng.assembly.solve_scene_assembly(&self.doc);
                }
                self.export_assembly_step_dialog();
            }
        });

        hairline(ui, theme);

        // 2. All-Pairs BVH Interference & Minimum Clearance Check
        section_header(ui, "BVH Interference & Clearance", None);
        ui.horizontal(|ui| {
            if soft_button(ui, "Check All-Pairs BVH Interference", RED).clicked() {
                let msg = self.eng.assembly.check_scene_interference(&self.doc);
                let has_hit = self.eng.assembly.scene_collisions.iter().any(|p| p.interfering);
                self.set_toast(msg, has_hit);
            }
        });
        ui.checkbox(&mut self.eng.assembly.show_overlay, "Show 3D Interference, Mate & Clearance Overlays");

        let mut pick_pair: Option<(u64, u64)> = None;
        if !self.eng.assembly.scene_collisions.is_empty() {
            egui::ScrollArea::vertical()
                .id_salt("aether_asm_bvh_pairs")
                .max_height(98.0)
                .show(ui, |ui| {
                    for pair in &self.eng.assembly.scene_collisions {
                        let (badge, col) = if pair.interfering {
                            (format!("HIT ({} tris)", pair.intersecting_tris.max(1)), RED)
                        } else {
                            (format!("Gap {:.2} {u_lbl}", pair.min_clearance * u_scale), GREEN)
                        };
                        ui.horizontal(|ui| {
                            let lbl = format!("{} ↔ {}", pair.name_a, pair.name_b);
                            if ui
                                .add(
                                    egui::Label::new(RichText::new(lbl).size(9.4).color(theme.text))
                                        .truncate()
                                        .sense(Sense::click()),
                                )
                                .on_hover_text("Click to select both bodies")
                                .clicked()
                            {
                                pick_pair = Some((pair.body_a, pair.body_b));
                            }
                            ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
                                ui.label(RichText::new(badge).monospace().strong().size(9.2).color(col));
                            });
                        });
                    }
                });
        }
        if let Some((a, b)) = pick_pair {
            self.selected_ids = vec![a, b];
            self.picked_face = None;
            self.picked_edges = None;
        }

        hairline(ui, theme);

        // 3. Live 60 FPS GPU Exploded View (`0%–100%`)
        section_header(ui, "Exploded View (Live GPU)", None);
        let mut pct = (self.eng.assembly.explode_factor * 100.0).clamp(0.0, 100.0);
        prop_row(ui, theme, "Explode", |ui| {
            let r = ui.add(egui::Slider::new(&mut pct, 0.0..=100.0).suffix("%").fixed_decimals(0));
            if r.changed() {
                self.eng.assembly.explode_factor = (pct / 100.0).clamp(0.0, 1.0);
            }
            r
        });
        prop_row(ui, theme, "Spread", |ui| {
            ui.add(egui::Slider::new(&mut self.eng.assembly.explode_scale, 0.4..=3.0).suffix("×"))
        });
        ui.horizontal(|ui| {
            ui.checkbox(&mut self.eng.assembly.show_explode_trails, "Trails");
            if ui.small_button("0%").clicked() {
                self.eng.assembly.explode_factor = 0.0;
            }
            if ui.small_button("50%").clicked() {
                self.eng.assembly.explode_factor = 0.5;
            }
            if ui.small_button("100%").clicked() {
                self.eng.assembly.explode_factor = 1.0;
            }
        });

        hairline(ui, theme);

        // 4. Bill of Materials (BOM)
        section_header(ui, "Bill of Materials (BOM)", None);
        let cur_mat = BOM_MATERIALS
            .get(self.eng.assembly.bom_material_idx)
            .copied()
            .unwrap_or(BOM_MATERIALS[0]);
        prop_row(ui, theme, "Material", |ui| {
            egui::ComboBox::from_id_salt("aether_bom_mat")
                .selected_text(cur_mat.0)
                .width(154.0)
                .show_ui(ui, |ui| {
                    for (idx, (mname, rho)) in BOM_MATERIALS.iter().enumerate() {
                        if ui
                            .selectable_label(
                                self.eng.assembly.bom_material_idx == idx,
                                format!("{mname} ({rho:.2} g/cm³)"),
                            )
                            .clicked()
                        {
                            self.eng.assembly.bom_material_idx = idx;
                            let _ = self.eng.assembly.compute_bom(&self.doc);
                        }
                    }
                });
        });
        ui.columns(2, |c| {
            let bom_lbl = if self.eng.assembly.bom_open {
                "Hide BOM Table"
            } else {
                "Open BOM Table"
            };
            if soft_button(&mut c[0], bom_lbl, TEAL).clicked() {
                if !self.eng.assembly.bom_open {
                    let msg = self.eng.assembly.compute_bom(&self.doc);
                    self.set_toast(msg, false);
                }
                self.eng.assembly.bom_open = !self.eng.assembly.bom_open;
            }
            if c[1].button("Export BOM .CSV").clicked() {
                let _ = self.eng.assembly.compute_bom(&self.doc);
                self.export_bom_csv_dialog();
            }
        });

        hairline(ui, theme);

        // 5. Collapsible GD&T Tolerance Stack-Up & Demo Gearbox Stage
        ui.horizontal(|ui| {
            let glbl = if self.eng.assembly.show_gdt_section {
                "▾ GD&T Tolerance Stack-Up (RSS + MC)"
            } else {
                "▸ GD&T Tolerance Stack-Up (RSS + MC)"
            };
            if ui.small_button(glbl).clicked() {
                self.eng.assembly.show_gdt_section = !self.eng.assembly.show_gdt_section;
            }
        });
        if self.eng.assembly.show_gdt_section {
            ui.columns(2, |c| {
                c[0].add(egui::DragValue::new(&mut self.eng.assembly.pocket_nom).speed(0.1).prefix("Pocket: "));
                c[1].add(egui::DragValue::new(&mut self.eng.assembly.pocket_tol).range(0.005..=2.0).speed(0.01).prefix("± "));
            });
            ui.columns(2, |c| {
                c[0].add(egui::DragValue::new(&mut self.eng.assembly.gear_a_nom).speed(0.1).prefix("Part A: "));
                c[1].add(egui::DragValue::new(&mut self.eng.assembly.gear_a_tol).range(0.005..=2.0).speed(0.01).prefix("± "));
            });
            ui.columns(2, |c| {
                c[0].add(egui::DragValue::new(&mut self.eng.assembly.gear_b_nom).speed(0.1).prefix("Part B: "));
                c[1].add(egui::DragValue::new(&mut self.eng.assembly.gear_b_tol).range(0.005..=2.0).speed(0.01).prefix("± "));
            });
            ui.columns(2, |c| {
                c[0].add(egui::DragValue::new(&mut self.eng.assembly.lsl).speed(0.02).prefix("LSL: "));
                c[1].add(egui::DragValue::new(&mut self.eng.assembly.usl).speed(0.02).prefix("USL: "));
            });
            ui.columns(2, |c| {
                if soft_button(&mut c[0], "Run 10k Monte-Carlo", TEAL).clicked() {
                    let msg = self.eng.assembly.run_tolerance_analysis();
                    self.set_toast(msg, false);
                }
                if c[1].button(if self.eng.assembly.hist_open { "Hide Chart" } else { "Show Chart" }).clicked() {
                    self.eng.assembly.hist_open = !self.eng.assembly.hist_open;
                }
            });
        }

        ui.horizontal(|ui| {
            let dlbl = if self.eng.assembly.show_demo_gearbox {
                "▾ Kinematic Gearbox Showcase"
            } else {
                "▸ Kinematic Gearbox Showcase"
            };
            if ui.small_button(dlbl).clicked() {
                self.eng.assembly.show_demo_gearbox = !self.eng.assembly.show_demo_gearbox;
            }
        });
        if self.eng.assembly.show_demo_gearbox {
            ui.columns(2, |c| {
                c[0].add(egui::DragValue::new(&mut self.eng.assembly.gear_ratio).range(-5.0..=5.0).speed(0.1).prefix("Ratio: "));
                c[1].add(egui::DragValue::new(&mut self.eng.assembly.omega_rad_s).range(0.5..=100.0).speed(0.5).prefix("ω: ").suffix(" r/s"));
            });
            if ui.button("Solve Demo Gearbox Sweep").clicked() {
                let msg = self.eng.assembly.solve_gearbox();
                self.set_toast(msg, false);
            }
            if let Some(sweep) = &self.eng.assembly.sweep {
                ui.label(
                    RichText::new(format!(
                        "Sweep: {} reachable · max |v|={:.2} · max |a|={:.1}",
                        sweep.reachable_count, sweep.max_speed, sweep.max_acceleration
                    ))
                    .monospace()
                    .size(9.4)
                    .color(theme.muted),
                );
            }
        }

        theme.metric_frame().show(ui, |ui| {
            ui.label(RichText::new(&self.eng.assembly.last_summary).size(10.0).color(theme.muted));
        });
    }

    // ===================== Inspect, Mold, Defeature & Mesh Workbench =====================

    fn show_inspect_inspector(&mut self, ui: &mut egui::Ui, theme: &StudioTheme) {
        card_header_band(ui, theme, "Inspect, Mold & Mesh", Some(("Mirtich/QEM", GREEN)));

        let target_id = self.active_target_body_id();

        section_header(ui, "Physical Mass, Distance & Section", None);
        ui.horizontal(|ui| {
            ui.add(egui::DragValue::new(&mut self.eng.inspect.density).range(0.1..=25.0).speed(0.05).prefix("ρ: "));
            ui.checkbox(&mut self.eng.inspect.show_principal_axes, "3D Axes");
        });
        ui.columns(2, |c| {
            if accent_button(&mut c[0], "Mass & Inertia", GREEN, StudioTheme::contrast_ink(GREEN)).clicked() {
                if let Some(id) = target_id
                    && let Some(body) = self.doc.bodies.iter().find(|b| b.id == id).cloned()
                {
                    let msg = self.eng.inspect.compute_mass(&body);
                    self.set_toast(msg, false);
                } else {
                    self.set_toast("Select a body first", true);
                }
            }
            if soft_button(&mut c[1], "Measure 2 Bodies", TEAL).clicked() {
                if self.selected_ids.len() >= 2
                    && let (Some(a), Some(b)) = (
                        self.doc.bodies.iter().find(|x| x.id == self.selected_ids[0]).cloned(),
                        self.doc.bodies.iter().find(|x| x.id == self.selected_ids[1]).cloned(),
                    )
                {
                    match self.eng.inspect.measure_between(&a, &b) {
                        Ok(msg) => self.set_toast(msg, false),
                        Err(e) => self.set_toast(e, true),
                    }
                } else {
                    self.set_toast("Shift+Click 2 bodies to measure shortest 3D distance", true);
                }
            }
        });
        ui.horizontal(|ui| {
            ui.add(egui::DragValue::new(&mut self.eng.inspect.section_z).speed(0.1).prefix("Section Z: "));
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
                ui.label(RichText::new(format!("Vol: {:.4} · Mass: {:.3} · Area: {:.3}", mp.volume, mp.mass, mp.surface_area)).monospace().size(9.5));
                ui.label(RichText::new(format!("CoM: ({:.3}, {:.3}, {:.3})", mp.centroid.x, mp.centroid.y, mp.centroid.z)).monospace().size(9.5));
                ui.label(RichText::new(format!("I_p: [{:.2}, {:.2}, {:.2}]", mp.principal_moments[0], mp.principal_moments[1], mp.principal_moments[2])).monospace().size(9.5).color(theme.readable_accent(TEAL)));
            });
        }

        hairline(ui, theme);
        section_header(ui, "Feature Recognition, Defeature & Mold", None);
        ui.horizontal(|ui| {
            let draft_on = self.shader_mode == 11;
            if toggle_button(ui, theme, "Live GPU Draft (+Z)", draft_on, GREEN).clicked() {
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
        ui.columns(2, |c| {
            if soft_button(&mut c[0], "Scan Features/Mold", GOLD).clicked()
                && let Some(id) = target_id
                && let Some(body) = self.doc.bodies.iter().find(|b| b.id == id).cloned()
            {
                match self.eng.inspect.analyze_features_and_mold(&body) {
                    Ok(msg) => self.set_toast(msg, false),
                    Err(e) => self.set_toast(e, true),
                }
            }
            if c[1].button("Defeature Blends").clicked()
                && let Some(id) = target_id
            {
                match self.eng.inspect.defeature_body(&mut self.doc, id) {
                    Ok(msg) => {
                        self.sync_doc_changed();
                        self.set_toast(msg, false);
                    }
                    Err(e) => self.set_toast(e, true),
                }
            }
        });
        if ui.button("Split Mold Core & Cavity Halves Into Scene").clicked()
            && let Some(id) = target_id
        {
            match self.eng.inspect.split_mold_into_doc(&mut self.doc, id) {
                Ok(msg) => {
                    self.sync_doc_changed();
                    self.set_toast(msg, false);
                }
                Err(e) => self.set_toast(e, true),
            }
        }

        hairline(ui, theme);
        section_header(ui, "Mesh QEM Decimation, Remesh & Repair", None);
        ui.columns(2, |c| {
            c[0].add(egui::DragValue::new(&mut self.eng.inspect.qem_keep_ratio).range(0.10..=0.90).speed(0.05).prefix("QEM: "));
            c[1].add(egui::DragValue::new(&mut self.eng.inspect.remesh_target_edge).range(0.2..=3.0).speed(0.05).prefix("Edge: "));
        });
        ui.columns(3, |c| {
            if c[0].button("Inspect").clicked()
                && let Some(id) = target_id
                && let Some(body) = self.doc.bodies.iter().find(|b| b.id == id).cloned()
            {
                let msg = self.eng.inspect.inspect_mesh_quality(&body);
                self.set_toast(msg, false);
            }
            if soft_button(&mut c[1], "QEM", ORANGE).clicked()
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
            if soft_button(&mut c[2], "Remesh", ACCENT).clicked()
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
        self.show_class_a_seam_diagnostics_card(ui, theme);

        theme.metric_frame().show(ui, |ui| {
            ui.label(RichText::new(&self.eng.inspect.last_summary).size(10.0).color(theme.muted));
        });
    }

    // ===================== Floating 2D Technical Windows & Formula Sheet =====================

    /// Renders all open floating engineering sub-windows:
    /// - `fx` Symbolic Formula Sheet (`ParamSheet`)
    /// - Design Configurations / Part Family Table
    /// - 2D Sheet Metal Flat Pattern & Concave Nesting Viewer
    /// - GD&T Monte-Carlo Tolerance Distribution Histogram
    /// - Live Assembly Bill of Materials (BOM)
    pub fn show_engineering_windows(&mut self, ctx: &egui::Context) {
        let theme = self.theme();
        self.show_formula_sheet_window(ctx, &theme);
        self.show_design_table_window(ctx, &theme);
        self.show_sheet_metal_2d_window(ctx, &theme);
        self.show_tolerance_histogram_window(ctx, &theme);
        self.show_bom_window(ctx, &theme);
    }

    /// Renders the interactive Multi-Variant Design Configurations / Part Families Table window:
    /// per-variant `fx` formula overrides, per-feature suppression matrix, live mass/volume
    /// comparison, CSV import/export, and batch STEP AP242 / Binary STL export.
    fn show_design_table_window(&mut self, ctx: &egui::Context, theme: &StudioTheme) {
        if !self.eng.configs.open {
            return;
        }
        self.eng
            .configs
            .capture_baseline_formulas(&self.eng.formulas);

        let mut open = self.eng.configs.open;
        let mut activate_id: Option<u64> = None;
        let mut duplicate_id: Option<u64> = None;
        let mut delete_id: Option<u64> = None;
        let mut do_eval_all = false;
        let mut do_gen_family = false;
        let mut do_export_csv = false;
        let mut do_import_csv = false;
        let mut do_batch_step = false;
        let mut do_batch_stl = false;
        let mut add_new_cfg = false;

        let var_names: Vec<String> = self
            .eng
            .formulas
            .rows
            .iter()
            .map(|r| r.name.trim().to_string())
            .filter(|s| !s.is_empty())
            .take(6)
            .collect();
        let feat_cols: Vec<(u64, String)> = self
            .doc
            .features
            .iter()
            .take(6)
            .map(|f| (f.id, f.name.clone()))
            .collect();
        let active_id = self.eng.configs.active_id;

        egui::Window::new("Design Configurations — Part Family Table")
            .open(&mut open)
            .default_width(820.0)
            .default_height(420.0)
            .resizable(true)
            .show(ctx, |ui| {
                // Top Action Toolbar
                ui.horizontal_wrapped(|ui| {
                    ui.add(
                        egui::TextEdit::singleline(&mut self.eng.configs.new_name)
                            .desired_width(130.0)
                            .hint_text("New variant name..."),
                    );
                    if accent_button(ui, "+ Add Variant", theme.accent, theme.accent_ink).clicked() {
                        add_new_cfg = true;
                    }
                    if soft_button(ui, "3-Size Family", TEAL)
                        .on_hover_text("Auto-generate Compact (0.75×), Default (1.0×), and Heavy-Duty (1.35×) variants")
                        .clicked()
                    {
                        do_gen_family = true;
                    }
                    if soft_button(ui, "↻ Evaluate All", GREEN)
                        .on_hover_text("Rebuild every configuration via Persistent TNP and populate Mass/Volume telemetry")
                        .clicked()
                    {
                        do_eval_all = true;
                    }
                    ui.separator();
                    if ui.button("Export CSV").clicked() {
                        do_export_csv = true;
                    }
                    if ui.button("Import CSV").clicked() {
                        do_import_csv = true;
                    }
                    if soft_button(ui, "Batch STEP", ACCENT)
                        .on_hover_text("Export every configuration as a separate STEP AP242 file")
                        .clicked()
                    {
                        do_batch_step = true;
                    }
                    if soft_button(ui, "Batch STL", ORANGE)
                        .on_hover_text("Export every configuration as a separate Binary STL file")
                        .clicked()
                    {
                        do_batch_stl = true;
                    }
                });

                // Material density selector for part-family mass calculation
                ui.horizontal(|ui| {
                    ui.label(RichText::new("Material Density:").size(10.0).color(theme.muted));
                    for (lbl, d) in [
                        ("Al 6061 (2.70)", 2.70_f64),
                        ("Steel 1018 (7.85)", 7.85),
                        ("Ti-6Al-4V (4.43)", 4.43),
                        ("ABS (1.05)", 1.05),
                    ] {
                        let sel = (self.eng.configs.density_g_cm3 - d).abs() < 0.05;
                        if toggle_button(ui, theme, lbl, sel, theme.accent).clicked() {
                            self.eng.configs.density_g_cm3 = d;
                        }
                    }
                });
                hairline(ui, theme);

                // Part Family Matrix Grid
                let base_formulas = self.eng.configs.base_formulas.clone();
                let cfg_len = self.eng.configs.configs.len();
                egui::ScrollArea::both().max_height(265.0).show(ui, |ui| {
                    egui::Grid::new("aether_design_table_grid")
                        .striped(true)
                        .spacing(Vec2::new(8.0, 5.0))
                        .show(ui, |ui| {
                            // Header Row
                            ui.label(RichText::new("Active").strong().size(9.8).color(theme.muted));
                            ui.label(RichText::new("Configuration").strong().size(9.8).color(theme.muted));
                            ui.label(RichText::new("Part Number").strong().size(9.8).color(theme.muted));
                            for vn in &var_names {
                                ui.label(
                                    RichText::new(format!("${vn}"))
                                        .monospace()
                                        .strong()
                                        .size(9.6)
                                        .color(theme.readable_accent(TEAL)),
                                );
                            }
                            for (fid, fname) in &feat_cols {
                                let short: String = fname.chars().take(10).collect();
                                ui.label(
                                    RichText::new(format!("@F{fid}"))
                                        .monospace()
                                        .strong()
                                        .size(9.4)
                                        .color(theme.readable_accent(ORANGE)),
                                )
                                .on_hover_text(format!("Suppress/Unsuppress Feature #{fid}: {fname}"));
                                let _ = short;
                            }
                            ui.label(RichText::new("Mass / Status").strong().size(9.8).color(theme.muted));
                            ui.label(RichText::new("Actions").strong().size(9.8).color(theme.muted));
                            ui.end_row();

                            for cfg in &mut self.eng.configs.configs {
                                let is_act = cfg.id == active_id;
                                if ui
                                    .selectable_label(
                                        is_act,
                                        RichText::new(if is_act { "●" } else { "○" })
                                            .size(11.5)
                                            .color(if is_act { theme.accent } else { theme.muted }),
                                    )
                                    .on_hover_text("Activate & Rebuild this Configuration")
                                    .clicked()
                                {
                                    activate_id = Some(cfg.id);
                                }

                                ui.add(egui::TextEdit::singleline(&mut cfg.name).desired_width(102.0));
                                ui.add(egui::TextEdit::singleline(&mut cfg.part_number).desired_width(98.0));

                                // Formula override cells
                                for vn in &var_names {
                                    let base_str = base_formulas
                                        .get(vn)
                                        .map(String::as_str)
                                        .unwrap_or("");
                                    let mut cell = cfg
                                        .formula_overrides
                                        .get(vn)
                                        .cloned()
                                        .unwrap_or_else(|| base_str.to_string());
                                    let te = ui.add(
                                        egui::TextEdit::singleline(&mut cell)
                                            .desired_width(64.0)
                                            .hint_text(base_str),
                                    );
                                    if te.changed() {
                                        let trimmed = cell.trim();
                                        if trimmed.is_empty() || trimmed == base_str.trim() {
                                            cfg.formula_overrides.remove(vn);
                                        } else {
                                            cfg.formula_overrides.insert(vn.clone(), trimmed.to_string());
                                        }
                                    }
                                    if te.lost_focus() && is_act && ui.input(|i| i.key_pressed(egui::Key::Enter)) {
                                        activate_id = Some(cfg.id);
                                    }
                                }

                                // Per-feature suppression checkboxes (checked = ACTIVE, unchecked = SUPPRESSED)
                                for (fid, fname) in &feat_cols {
                                    let mut active_feat = !cfg
                                        .suppressed_features
                                        .get(fid)
                                        .copied()
                                        .unwrap_or(false);
                                    if ui
                                        .checkbox(&mut active_feat, "")
                                        .on_hover_text(format!(
                                            "Feature #{fid} ({fname}): {}",
                                            if active_feat { "Active (click to suppress in this variant)" } else { "Suppressed (click to unsuppress)" }
                                        ))
                                        .changed()
                                    {
                                        if active_feat {
                                            cfg.suppressed_features.remove(fid);
                                        } else {
                                            cfg.suppressed_features.insert(*fid, true);
                                        }
                                        if is_act {
                                            activate_id = Some(cfg.id);
                                        }
                                    }
                                }

                                // Mass & rebuild health telemetry
                                let status_txt = match (cfg.cached_mass_g, cfg.cached_errors) {
                                    (Some(m), 0) => format!("{m:.1} g · OK"),
                                    (Some(m), e) => format!("{m:.1} g · {e} err"),
                                    (None, _) => "Not evaluated".into(),
                                };
                                let st_col = if cfg.cached_errors > 0 {
                                    theme.readable_accent(RED)
                                } else if cfg.cached_mass_g.is_some() {
                                    theme.readable_accent(GREEN)
                                } else {
                                    theme.muted
                                };
                                ui.label(RichText::new(status_txt).monospace().size(9.6).color(st_col));

                                ui.horizontal(|ui| {
                                    if ui.small_button("Apply").on_hover_text("Activate & Rebuild").clicked() {
                                        activate_id = Some(cfg.id);
                                    }
                                    if ui.small_button("Dup").on_hover_text("Duplicate Variant").clicked() {
                                        duplicate_id = Some(cfg.id);
                                    }
                                    if cfg_len > 1
                                        && ui
                                            .small_button(RichText::new("×").color(theme.readable_accent(RED)))
                                            .on_hover_text("Delete Variant")
                                            .clicked()
                                    {
                                        delete_id = Some(cfg.id);
                                    }
                                });
                                ui.end_row();
                            }
                        });
                });

                hairline(ui, theme);
                ui.horizontal(|ui| {
                    ui.label(
                        RichText::new(&self.eng.configs.last_status)
                            .monospace()
                            .size(9.6)
                            .color(theme.muted),
                    );
                });
            });

        self.eng.configs.open = open;

        if add_new_cfg {
            let raw = std::mem::take(&mut self.eng.configs.new_name);
            let name = if raw.trim().is_empty() {
                format!("Variant {}", self.eng.configs.next_id)
            } else {
                raw.trim().to_string()
            };
            let pn = format!("AETH-100-V{}", self.eng.configs.next_id);
            let new_id = self.eng.configs.add_configuration(name, pn, true);
            self.activate_configuration(new_id);
        } else if let Some(did) = duplicate_id {
            if let Some(src) = self.eng.configs.configs.iter().find(|c| c.id == did).cloned() {
                let nid = self.eng.configs.add_configuration(
                    format!("{} Copy", src.name),
                    format!("{}-2", src.part_number),
                    false,
                );
                if let Some(dst) = self.eng.configs.configs.iter_mut().find(|c| c.id == nid) {
                    dst.formula_overrides = src.formula_overrides;
                    dst.suppressed_features = src.suppressed_features;
                    dst.description = src.description;
                }
            }
        } else if let Some(del_id) = delete_id {
            match self.eng.configs.delete_configuration(del_id) {
                Ok(msg) => {
                    let cur = self.eng.configs.active_id;
                    self.activate_configuration(cur);
                    self.set_toast(msg, false);
                }
                Err(e) => self.set_toast(e, true),
            }
        } else if let Some(aid) = activate_id {
            self.activate_configuration(aid);
        } else if do_gen_family {
            let msg = self
                .eng
                .configs
                .generate_three_size_family(&self.doc, &self.eng.formulas);
            self.evaluate_all_configurations();
            self.set_toast(msg, false);
        } else if do_eval_all {
            self.evaluate_all_configurations();
        } else if do_export_csv {
            self.export_design_table_csv_dialog();
        } else if do_import_csv {
            self.import_design_table_csv_dialog();
        } else if do_batch_step {
            self.batch_export_configs_dialog(crate::configs::BatchExportFormat::StepAp242);
        } else if do_batch_stl {
            self.batch_export_configs_dialog(crate::configs::BatchExportFormat::BinaryStl);
        }
    }

    /// Exports the live Assembly Bill of Materials (BOM) to an RFC-4180 `.CSV` file.
    pub fn export_bom_csv_dialog(&mut self) {
        let csv = self.eng.assembly.export_bom_csv();
        if let Some(path) = rfd::FileDialog::new()
            .set_file_name("aether_assembly_bom.csv")
            .add_filter("CSV Bill of Materials (.csv)", &["csv"])
            .save_file()
        {
            match std::fs::write(&path, csv) {
                Ok(()) => self.set_toast(format!("Exported BOM CSV to {}", path.display()), false),
                Err(e) => self.set_toast(format!("Failed exporting BOM CSV: {e}"), true),
            }
        }
    }

    fn show_bom_window(&mut self, ctx: &egui::Context, theme: &StudioTheme) {
        if !self.eng.assembly.bom_open {
            return;
        }
        let mut open = self.eng.assembly.bom_open;
        let mut do_refresh = false;
        let mut do_csv = false;
        let mut pick_body: Option<u64> = None;
        let unit = self.eng.unit;
        let u_scale = unit.factor();
        let u_lbl = unit.suffix();

        egui::Window::new("Bill of Materials (BOM) — Scene Assembly")
            .open(&mut open)
            .resizable(true)
            .default_width(660.0)
            .default_pos(Pos2::new(290.0, crate::ribbon::TOP_CHROME_H + 24.0))
            .show(ctx, |ui| {
                ui.horizontal(|ui| {
                    let mat = BOM_MATERIALS
                        .get(self.eng.assembly.bom_material_idx)
                        .copied()
                        .unwrap_or(BOM_MATERIALS[0]);
                    ui.label(
                        RichText::new(format!(
                            "{} visible part(s) · Material: {} ({:.2} g/cm³)",
                            self.eng.assembly.bom_rows.len(),
                            mat.0,
                            mat.1
                        ))
                        .size(10.4)
                        .strong()
                        .color(theme.text),
                    );
                    ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
                        if ui.button("Export .CSV").clicked() {
                            do_csv = true;
                        }
                        if soft_button(ui, "↻ Refresh", TEAL).clicked() {
                            do_refresh = true;
                        }
                    });
                });
                hairline(ui, theme);

                let total_vol: f64 = self.eng.assembly.bom_rows.iter().map(|r| r.volume).sum();
                let total_mass: f64 = self.eng.assembly.bom_rows.iter().map(|r| r.mass_g).sum();

                egui::ScrollArea::vertical().max_height(260.0).show(ui, |ui| {
                    egui::Grid::new("aether_bom_grid")
                        .striped(true)
                        .spacing([10.0, 4.0])
                        .show(ui, |ui| {
                            for hdr in ["#", "Part Name", "Sub-Asm", "Type", "Volume", "Mass (g)", &format!("Size ({u_lbl})"), "Status"] {
                                ui.label(RichText::new(hdr).strong().size(10.0).color(theme.muted));
                            }
                            ui.end_row();

                            for r in &self.eng.assembly.bom_rows {
                                ui.label(RichText::new(format!("{}", r.item_no)).monospace().size(10.0));
                                if ui
                                    .add(
                                        egui::Label::new(
                                            RichText::new(&r.name).size(10.2).color(theme.text),
                                        )
                                        .sense(Sense::click()),
                                    )
                                    .on_hover_text("Click to select body in viewport")
                                    .clicked()
                                {
                                    pick_body = Some(r.body_id);
                                }
                                ui.label(
                                    RichText::new(r.sub_assembly.as_deref().unwrap_or("—"))
                                        .size(9.4)
                                        .color(if r.sub_assembly.is_some() { VIOLET } else { theme.muted }),
                                );
                                ui.label(RichText::new(r.rep_pill).monospace().size(9.2).color(theme.accent));
                                ui.label(RichText::new(format!("{:.2}", r.volume)).monospace().size(10.0));
                                ui.label(RichText::new(format!("{:.1} g", r.mass_g)).monospace().size(10.0).color(theme.readable_accent(TEAL)));
                                ui.label(
                                    RichText::new(format!(
                                        "{:.1}×{:.1}×{:.1}",
                                        r.size.x * u_scale,
                                        r.size.y * u_scale,
                                        r.size.z * u_scale
                                    ))
                                    .monospace()
                                    .size(9.6)
                                    .color(theme.muted),
                                );
                                let (st_txt, st_col) = if r.colliding {
                                    ("⚠ COLLISION", RED)
                                } else if r.grounded {
                                    ("⚓ Grounded", GOLD)
                                } else {
                                    ("✓ Clear", GREEN)
                                };
                                ui.label(RichText::new(st_txt).size(9.6).strong().color(st_col));
                                ui.end_row();
                            }
                        });
                });

                hairline(ui, theme);
                ui.horizontal(|ui| {
                    ui.label(
                        RichText::new(format!(
                            "TOTALS  ·  Parts: {}  ·  Total Volume: {:.2}  ·  Total Mass: {:.1} g ({:.3} kg)",
                            self.eng.assembly.bom_rows.len(),
                            total_vol,
                            total_mass,
                            total_mass / 1000.0
                        ))
                        .monospace()
                        .strong()
                        .size(10.2)
                        .color(theme.readable_accent(GOLD)),
                    );
                });
            });

        self.eng.assembly.bom_open = open;
        if do_refresh {
            let msg = self.eng.assembly.compute_bom(&self.doc);
            self.set_toast(msg, false);
        }
        if do_csv {
            self.export_bom_csv_dialog();
        }
        if let Some(bid) = pick_body {
            self.select_body(bid, false);
        }
    }

    /// Renders a floating CAD/CAE Engineering Color-Bar Legend in the bottom-left viewport corner
    /// whenever GPU Mold Draft Analysis (`shader_mode == 11`) or a shaded 3D FEA/Thermal contour is active.
    pub fn show_engineering_contour_legend(&self, ctx: &egui::Context) {
        let Some(info) = self.eng.active_contour_legend(self.shader_mode) else {
            return;
        };
        let theme = self.theme();
        egui::Area::new(egui::Id::unique("aether_eng_contour_legend"))
            .anchor(
                Align2::LEFT_BOTTOM,
                Vec2::new(12.0, -(crate::ribbon::HISTORY_BAR_H + 12.0)),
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
                            (Color32::from_rgb(46, 209, 117), format!("≥ +{d:.1}°  Positive Draft")),
                            (Color32::from_rgb(245, 189, 41), format!("±{d:.1}°    Vertical / Risk")),
                            (Color32::from_rgb(235, 61, 66), format!("≤ −{d:.1}°  Undercut")),
                        ] {
                            ui.horizontal(|ui| {
                                let (sw, _) = ui.allocate_exact_size(Vec2::splat(10.0), Sense::hover());
                                ui.painter().rect_filled(sw, CornerRadius::same(2), col);
                                ui.label(RichText::new(lbl).monospace().size(9.6).color(theme.text));
                            });
                        }
                    } else {
                        // Smooth 24-band scientific Turbo color gradient bar
                        let (bar_rect, _) = ui.allocate_exact_size(Vec2::new(192.0, 14.0), Sense::hover());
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
                                Pos2::new(bar_rect.left() + (i + 1) as f32 * bw + 0.5, bar_rect.bottom()),
                            );
                            p.rect_filled(seg, CornerRadius::ZERO, col);
                        }
                        p.rect_stroke(bar_rect, CornerRadius::same(3), Stroke::new(1.0, theme.border), egui::StrokeKind::Inside);

                        let mid = 0.5 * (info.min_val + info.max_val);
                        let fmt_v = |v: f64| {
                            if v.abs() > 0.0 && v.abs() < 1e-2 {
                                format!("{v:.2e}")
                            } else {
                                format!("{v:.2}")
                            }
                        };
                        ui.horizontal(|ui| {
                            ui.label(RichText::new(fmt_v(info.min_val)).monospace().size(9.2).color(theme.muted));
                            ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
                                ui.label(
                                    RichText::new(format!("{} {}", fmt_v(info.max_val), info.unit_label))
                                        .monospace()
                                        .strong()
                                        .size(9.2)
                                        .color(theme.text),
                                );
                                ui.add_space(16.0);
                                ui.label(RichText::new(fmt_v(mid)).monospace().size(9.2).color(theme.muted));
                            });
                        });
                    }
                });
            });
    }

    fn show_formula_sheet_window(&mut self, ctx: &egui::Context, theme: &StudioTheme) {
        if !self.eng.formulas.open {
            return;
        }
        let mut open = self.eng.formulas.open;
        let mut changed = false;
        let mut del_idx: Option<usize> = None;
        let mut apply_to_sm = false;
        let mut rebuild_linked = false;
        let linked_feat_count = self
            .doc
            .features
            .iter()
            .filter(|f| f.has_fx_bindings())
            .count();

        egui::Window::new("fx Symbolic Formula & Parameter Sheet")
            .open(&mut open)
            .resizable(true)
            .default_width(430.0)
            .default_pos(Pos2::new(290.0, crate::ribbon::TOP_CHROME_H + 14.0))
            .show(ctx, |ui| {
                ui.label(
                    RichText::new("Live equation solver (+, -, *, /, ^, sin/cos/tan/sqrt/min/max/rad/deg/pi) — click `fx` in Modeling, Sketch, or Sheet Metal")
                        .size(9.8)
                        .color(theme.muted),
                );
                hairline(ui, theme);

                egui::ScrollArea::vertical().max_height(220.0).show(ui, |ui| {
                    for (i, row) in self.eng.formulas.rows.iter_mut().enumerate() {
                        ui.horizontal(|ui| {
                            let r1 = ui.add(egui::TextEdit::singleline(&mut row.name).desired_width(92.0));
                            ui.label(RichText::new("=").monospace().color(theme.muted));
                            let r2 = ui.add(egui::TextEdit::singleline(&mut row.expr).desired_width(172.0));
                            if r1.changed() || r2.changed() {
                                changed = true;
                            }
                            let val_txt = self
                                .eng
                                .formulas
                                .evaluated
                                .get(row.name.trim())
                                .map(|v| format!("{v:.3}"))
                                .unwrap_or_else(|| "ERR".into());
                            ui.label(RichText::new(format!("→ {val_txt}")).monospace().size(10.2).color(theme.readable_accent(TEAL)));
                            if ui.small_button("×").clicked() {
                                del_idx = Some(i);
                            }
                        });
                    }
                });

                if let Some(i) = del_idx {
                    self.eng.formulas.rows.remove(i);
                    changed = true;
                }

                ui.horizontal(|ui| {
                    ui.add(egui::TextEdit::singleline(&mut self.eng.formulas.new_name).desired_width(92.0).hint_text("param_name"));
                    ui.label("=");
                    ui.add(egui::TextEdit::singleline(&mut self.eng.formulas.new_expr).desired_width(172.0).hint_text("e.g. base_w * 0.5"));
                    if soft_button(ui, "+ Add", TEAL).clicked()
                        && !self.eng.formulas.new_name.trim().is_empty()
                        && !self.eng.formulas.new_expr.trim().is_empty()
                    {
                        let n = std::mem::take(&mut self.eng.formulas.new_name);
                        let e = std::mem::take(&mut self.eng.formulas.new_expr);
                        self.eng.formulas.rows.push(FormulaRow { name: n, expr: e });
                        changed = true;
                    }
                });

                if changed {
                    self.eng.formulas.recompute();
                    self.eng.configs.sync_formula_edit_to_active(&self.eng.formulas);
                    if self.eng.formulas.error.is_none() && self.doc.has_fx_bound_features() {
                        rebuild_linked = true;
                    }
                }

                if let Some(err) = &self.eng.formulas.error {
                    ui.label(RichText::new(format!("⚠ {err}")).size(10.2).color(theme.readable_accent(RED)));
                } else {
                    ui.horizontal(|ui| {
                        ui.label(RichText::new("✓ All equations solved cleanly").size(10.0).color(theme.readable_accent(GREEN)));
                        if ui.button("Apply to Sheet Metal").clicked() {
                            apply_to_sm = true;
                        }
                        if linked_feat_count > 0
                            && soft_button(
                                ui,
                                &format!("↻ Rebuild ({linked_feat_count} fx)"),
                                TEAL,
                            )
                            .clicked()
                        {
                            rebuild_linked = true;
                        }
                    });
                }
            });

        self.eng.formulas.open = open;
        if rebuild_linked {
            self.rebuild_parametric_features();
        }
        if apply_to_sm {
            if let Some(&w) = self.eng.formulas.evaluated.get("base_w") {
                self.eng.sheet_metal.base_width = w.clamp(10.0, 200.0);
            }
            if let Some(&d) = self.eng.formulas.evaluated.get("base_d") {
                self.eng.sheet_metal.base_length = d.clamp(10.0, 200.0);
            }
            if let Some(&t) = self.eng.formulas.evaluated.get("wall_t") {
                self.eng.sheet_metal.thickness = t.clamp(0.5, 8.0);
            }
            if let Some(&fh) = self.eng.formulas.evaluated.get("flange_h") {
                self.eng.sheet_metal.right_flange_len = fh.clamp(0.0, 80.0);
            }
            self.set_toast("Applied evaluated ParamSheet dimensions to Sheet Metal workbench", false);
        }
    }

    fn show_sheet_metal_2d_window(&mut self, ctx: &egui::Context, theme: &StudioTheme) {
        if !self.eng.sheet_metal.preview_open {
            return;
        }
        let mut open = self.eng.sheet_metal.preview_open;
        let mut view_cam = self.eng.sheet_metal.view;
        let mut do_dxf = false;
        let mut do_svg = false;
        let mut do_csv = false;

        egui::Window::new("Sheet Metal 2D Flat Pattern, Nesting & Bend Table")
            .open(&mut open)
            .resizable(true)
            .default_pos(Pos2::new(308.0, crate::ribbon::TOP_CHROME_H + 22.0))
            .default_size(Vec2::new(680.0, 460.0))
            .show(ctx, |ui| {
                ui.horizontal_wrapped(|ui| {
                    if toggle_button(ui, theme, "Flat Pattern", self.eng.sheet_metal.active_2d_tab == Sheet2DTab::FlatPattern, TEAL).clicked() {
                        self.eng.sheet_metal.active_2d_tab = Sheet2DTab::FlatPattern;
                        self.eng.sheet_metal.show_nesting_tab = false;
                        view_cam.reset();
                    }
                    if toggle_button(ui, theme, "2D Nested Sheet", self.eng.sheet_metal.active_2d_tab == Sheet2DTab::NestedSheet, ACCENT).clicked() {
                        self.eng.sheet_metal.active_2d_tab = Sheet2DTab::NestedSheet;
                        self.eng.sheet_metal.show_nesting_tab = true;
                        view_cam.reset();
                    }
                    if toggle_button(ui, theme, "Bend Table", self.eng.sheet_metal.active_2d_tab == Sheet2DTab::BendTable, GOLD).clicked() {
                        self.eng.sheet_metal.active_2d_tab = Sheet2DTab::BendTable;
                    }
                    ui.separator();
                    if soft_button(ui, ".DXF", GOLD).clicked() {
                        do_dxf = true;
                    }
                    if soft_button(ui, ".SVG", TEAL).clicked() {
                        do_svg = true;
                    }
                    if ui.small_button("Table .CSV").clicked() {
                        do_csv = true;
                    }
                    if self.eng.sheet_metal.active_2d_tab != Sheet2DTab::BendTable {
                        ui.separator();
                        if ui.small_button("−").on_hover_text("Zoom Out").clicked() {
                            view_cam.zoom_by(0.8, [0.0, 0.0]);
                        }
                        if ui
                            .small_button(format!("Fit ({:.0}%)", view_cam.zoom * 100.0))
                            .on_hover_text("Reset 2D Zoom & Pan (Double-Click canvas)")
                            .clicked()
                        {
                            view_cam.reset();
                        }
                        if ui.small_button("+").on_hover_text("Zoom In").clicked() {
                            view_cam.zoom_by(1.25, [0.0, 0.0]);
                        }
                    }
                });

                if self.eng.sheet_metal.active_2d_tab == Sheet2DTab::BendTable {
                    egui::ScrollArea::vertical().show(ui, |ui| {
                        egui::Grid::new("sm_bend_table_grid")
                            .striped(true)
                            .spacing([12.0, 6.0])
                            .show(ui, |ui| {
                                for h in ["#", "Feature", "Dir", "Angle", "R_in", "K", "BA (mm)", "BD (mm)", "OSSB", "Length"] {
                                    ui.label(RichText::new(h).strong().monospace().size(9.8).color(theme.muted));
                                }
                                ui.end_row();
                                for r in &self.eng.sheet_metal.bend_table {
                                    let (dir_s, col) = match r.direction {
                                        BendDirection::Up => ("UP", TEAL),
                                        BendDirection::Down => ("DOWN", ORANGE),
                                    };
                                    ui.label(RichText::new(format!("B{}", r.bend_no)).monospace().strong().color(theme.readable_accent(GOLD)));
                                    ui.label(RichText::new(&r.label).size(10.0).color(theme.text));
                                    ui.label(RichText::new(dir_s).monospace().strong().color(col));
                                    ui.label(RichText::new(format!("{:.1}°", r.angle_deg)).monospace());
                                    ui.label(RichText::new(format!("{:.2}", r.inner_radius)).monospace());
                                    ui.label(RichText::new(format!("{:.3}", r.k_factor)).monospace());
                                    ui.label(RichText::new(format!("{:.3}", r.bend_allowance)).monospace().color(theme.readable_accent(TEAL)));
                                    ui.label(RichText::new(format!("{:.3}", r.bend_deduction)).monospace());
                                    ui.label(RichText::new(format!("{:.3}", r.outside_setback)).monospace());
                                    ui.label(RichText::new(format!("{:.2}", r.bend_line_length)).monospace());
                                    ui.end_row();
                                }
                            });
                    });
                } else {
                    let avail = (ui.available_size() - Vec2::new(0.0, 18.0)).max(Vec2::new(300.0, 200.0));
                    let (rect, resp) = ui.allocate_exact_size(avail, Sense::click_and_drag());
                    if resp.double_clicked() {
                        view_cam.reset();
                    }
                    if resp.dragged() {
                        let d = resp.drag_delta();
                        view_cam.pan_by(d.x, d.y);
                    }
                    let hover_pos = resp.hover_pos();
                    if resp.hovered() {
                        let scroll_y = ctx.input(|i| i.smooth_scroll_delta.y);
                        if scroll_y.abs() > 0.1 {
                            let pivot = hover_pos
                                .map(|hp| [hp.x - rect.center().x, hp.y - rect.center().y])
                                .unwrap_or([0.0, 0.0]);
                            let factor = (1.0 + scroll_y * 0.0025).clamp(0.75, 1.35);
                            view_cam.zoom_by(factor, pivot);
                        }
                    }
                    let p = ui.painter_at(rect);
                    p.rect(rect, CornerRadius::same(4), theme.card_bg, Stroke::new(1.0, theme.border), egui::StrokeKind::Inside);

                    let cursor_mm = if self.eng.sheet_metal.active_2d_tab == Sheet2DTab::NestedSheet
                        || self.eng.sheet_metal.show_nesting_tab
                    {
                        if let Some(nest) = &self.eng.sheet_metal.nesting {
                            paint_nesting_2d(&p, rect.shrink(16.0), nest, theme, view_cam, hover_pos)
                        } else {
                            p.text(rect.center(), Align2::CENTER_CENTER, "Click 'Run 2D Nesting' in Inspector", FontId::proportional(12.0), theme.muted);
                            None
                        }
                    } else if let Some(flat) = &self.eng.sheet_metal.flat_pattern {
                        paint_flat_pattern_2d(&p, rect.shrink(16.0), flat, theme, view_cam, hover_pos)
                    } else {
                        p.text(rect.center(), Align2::CENTER_CENTER, "Click 'Unfold 2D Flat' in Inspector", FontId::proportional(12.0), theme.muted);
                        None
                    };

                    ui.horizontal(|ui| {
                        if let Some(pt) = cursor_mm {
                            ui.label(
                                RichText::new(format!(
                                    "X: {:.2} mm   Y: {:.2} mm   ·  Scroll=Zoom  Drag=Pan  Dbl-Click=Fit ({:.0}%)",
                                    pt.x,
                                    pt.y,
                                    view_cam.zoom * 100.0
                                ))
                                .monospace()
                                .size(9.6)
                                .color(theme.readable_accent(TEAL)),
                            );
                        } else {
                            ui.label(
                                RichText::new(format!(
                                    "Scroll=Zoom · Drag=Pan · Double-Click=Fit ({:.0}%)",
                                    view_cam.zoom * 100.0
                                ))
                                .monospace()
                                .size(9.6)
                                .color(theme.muted),
                            );
                        }
                    });
                }
            });
        self.eng.sheet_metal.view = view_cam;
        self.eng.sheet_metal.preview_open = open;
        if do_dxf {
            self.export_sheet_metal_dxf_dialog();
        }
        if do_svg {
            self.export_sheet_metal_svg_dialog();
        }
        if do_csv {
            self.export_bend_table_csv_dialog();
        }
    }

    fn show_tolerance_histogram_window(&mut self, ctx: &egui::Context, theme: &StudioTheme) {
        if !self.eng.assembly.hist_open {
            return;
        }
        let Some(rep) = self.eng.assembly.tol_report.clone() else {
            return;
        };
        let mut open = self.eng.assembly.hist_open;
        let hist = self.eng.assembly.tol_histogram.clone();
        let lsl = self.eng.assembly.lsl;
        let usl = self.eng.assembly.usl;

        egui::Window::new("GD&T Monte-Carlo Tolerance Stack-Up Distribution")
            .open(&mut open)
            .resizable(true)
            .default_pos(Pos2::new(320.0, crate::ribbon::TOP_CHROME_H + 26.0))
            .default_size(Vec2::new(480.0, 270.0))
            .show(ctx, |ui| {
                ui.horizontal(|ui| {
                    ui.label(RichText::new(format!("Nom: {:.3} mm", rep.nominal_gap)).monospace().color(theme.text));
                    ui.label(RichText::new(format!("RSS σ: {:.4}", rep.rss_std_dev)).monospace().color(theme.readable_accent(TEAL)));
                    ui.label(RichText::new(format!("MC σ: {:.4}", rep.mc_std_dev)).monospace().color(ACCENT));
                    ui.label(RichText::new(format!("Cpk: {:.2} · Yield: {:.2}%", rep.cpk.unwrap_or(0.0), rep.yield_pct)).monospace().strong().color(theme.readable_accent(GREEN)));
                });
                let avail = ui.available_size().max(Vec2::new(300.0, 140.0));
                let (rect, _) = ui.allocate_exact_size(avail, Sense::hover());
                let p = ui.painter_at(rect);
                p.rect(rect, CornerRadius::same(6), theme.card_bg, Stroke::new(1.0, theme.divider), egui::StrokeKind::Inside);

                let inner = rect.shrink(18.0);
                let max_h = hist.iter().copied().max().unwrap_or(1).max(1) as f32;
                let bw = inner.width() / (hist.len().max(1) as f32);
                for (i, &cnt) in hist.iter().enumerate() {
                    let h = (cnt as f32 / max_h) * inner.height();
                    let bar = Rect::from_min_max(
                        Pos2::new(inner.left() + i as f32 * bw + 1.0, inner.bottom() - h),
                        Pos2::new(inner.left() + (i + 1) as f32 * bw - 1.0, inner.bottom()),
                    );
                    p.rect_filled(bar, CornerRadius::same(2), Color32::from_rgba_unmultiplied(ACCENT.r(), ACCENT.g(), ACCENT.b(), 190));
                }
                let lo = rep.worst_case_min.min(lsl) - 0.05;
                let hi = rep.worst_case_max.max(usl) + 0.05;
                let span = (hi - lo).max(1e-6);
                let x_of = |v: f64| inner.left() + (((v - lo) / span) as f32) * inner.width();
                for (val, col, lbl) in [(lsl, RED, "LSL"), (rep.nominal_gap, GOLD, "NOM"), (usl, RED, "USL")] {
                    let x = x_of(val).clamp(inner.left(), inner.right());
                    p.line_segment([Pos2::new(x, inner.top()), Pos2::new(x, inner.bottom())], Stroke::new(1.6, col));
                    p.text(Pos2::new(x + 3.0, inner.top()), Align2::LEFT_TOP, lbl, FontId::monospace(9.0), col);
                }
            });
        self.eng.assembly.hist_open = open;
    }
}

fn paint_flat_pattern_2d(
    p: &egui::Painter,
    rect: Rect,
    flat: &kernel_sheetmetal::FlatPattern2D,
    theme: &StudioTheme,
    cam: Canvas2DView,
    hover_pos: Option<Pos2>,
) -> Option<DVec2> {
    let mut min_x = f64::INFINITY;
    let mut max_x = f64::NEG_INFINITY;
    let mut min_y = f64::INFINITY;
    let mut max_y = f64::NEG_INFINITY;
    let mut touch = |pt: DVec2| {
        min_x = min_x.min(pt.x);
        max_x = max_x.max(pt.x);
        min_y = min_y.min(pt.y);
        max_y = max_y.max(pt.y);
    };
    for poly in &flat.panel_polygons {
        for &pt in poly {
            touch(pt);
        }
    }
    for bl in &flat.bend_lines {
        touch(bl.start);
        touch(bl.end);
    }
    if !min_x.is_finite() {
        return None;
    }
    let scale = ((rect.width() as f64) / (max_x - min_x).max(1.0))
        .min((rect.height() as f64) / (max_y - min_y).max(1.0))
        * 0.90
        * f64::from(cam.zoom);
    let cx = 0.5 * (min_x + max_x);
    let cy = 0.5 * (min_y + max_y);
    let origin = Pos2::new(rect.center().x + cam.pan_x, rect.center().y + cam.pan_y);
    let map = |pt: DVec2| {
        Pos2::new(
            origin.x + ((pt.x - cx) * scale) as f32,
            origin.y - ((pt.y - cy) * scale) as f32,
        )
    };

    for poly in &flat.panel_polygons {
        for k in 0..poly.len() {
            let a = map(poly[k]);
            let b = map(poly[(k + 1) % poly.len()]);
            p.line_segment([a, b], Stroke::new(2.0, theme.text));
        }
    }
    for cut in &flat.cutouts {
        for k in 0..cut.len() {
            let a = map(cut[k]);
            let b = map(cut[(k + 1) % cut.len()]);
            p.line_segment([a, b], Stroke::new(1.5, GOLD));
        }
    }
    for rel in &flat.reliefs {
        let r_rect = Rect::from_two_pos(map(rel.min), map(rel.max));
        p.rect_stroke(r_rect, CornerRadius::ZERO, Stroke::new(1.2, RED), egui::StrokeKind::Inside);
    }
    for (bi, bl) in flat.bend_lines.iter().enumerate() {
        let (col, dir_s) = match bl.direction {
            BendDirection::Up => (TEAL, "↑"),
            BendDirection::Down => (ORANGE, "↓"),
        };
        let a = map(bl.start);
        let b = map(bl.end);
        draw_dashed_line(p, a, b, 6.0, 4.0, Stroke::new(1.6, col));
        let mid = Pos2::new(0.5 * (a.x + b.x), 0.5 * (a.y + b.y));
        p.text(
            mid,
            Align2::CENTER_BOTTOM,
            format!("B{} {dir_s}{:.0}° R{:.1}", bi + 1, bl.angle_rad.to_degrees(), bl.inner_radius),
            FontId::monospace(8.8),
            col,
        );
    }
    p.text(
        Pos2::new(rect.left() + 4.0, rect.bottom() - 4.0),
        Align2::LEFT_BOTTOM,
        format!(
            "Blank {:.1}×{:.1} mm · Area: {:.1} mm² · Bends: {} (Teal=UP, Orange=DOWN) · Reliefs: {}",
            flat.blank_width(),
            flat.blank_height(),
            flat.total_area,
            flat.bend_lines.len(),
            flat.reliefs.len()
        ),
        FontId::monospace(9.6),
        theme.muted,
    );

    hover_pos.map(|hp| {
        DVec2::new(
            cx + f64::from(hp.x - origin.x) / scale.max(1e-6),
            cy - f64::from(hp.y - origin.y) / scale.max(1e-6),
        )
    })
}

fn paint_nesting_2d(
    p: &egui::Painter,
    rect: Rect,
    nest: &kernel_sheetmetal::NestingReport,
    theme: &StudioTheme,
    cam: Canvas2DView,
    hover_pos: Option<Pos2>,
) -> Option<DVec2> {
    let sw = nest.sheet_width.max(1.0);
    let sh = nest.sheet_height.max(1.0);
    let scale = ((rect.width() as f64) / sw).min((rect.height() as f64) / sh) * 0.90 * f64::from(cam.zoom);
    let origin = Pos2::new(rect.center().x + cam.pan_x, rect.center().y + cam.pan_y);
    let map = |pt: DVec2| {
        Pos2::new(
            origin.x + ((pt.x - sw * 0.5) * scale) as f32,
            origin.y - ((pt.y - sh * 0.5) * scale) as f32,
        )
    };
    let sheet_rect = Rect::from_two_pos(map(DVec2::ZERO), map(DVec2::new(sw, sh)));
    p.rect_stroke(sheet_rect, CornerRadius::ZERO, Stroke::new(1.6, theme.border_hi), egui::StrokeKind::Inside);

    let cols = [TEAL, ACCENT, GOLD, ORANGE, VIOLET, GREEN];
    for (idx, pl) in nest.placements.iter().enumerate() {
        let col = cols[idx % cols.len()];
        let pts = &pl.placed_polygon;
        for k in 0..pts.len() {
            p.line_segment([map(pts[k]), map(pts[(k + 1) % pts.len()])], Stroke::new(2.0, col));
        }
        let center = (pl.bbox_min + pl.bbox_max) * 0.5;
        p.text(
            map(center),
            Align2::CENTER_CENTER,
            format!("{} ({:.0}°)", pl.part_id, pl.rotation_deg),
            FontId::monospace(9.0),
            col,
        );
    }
    p.text(
        Pos2::new(rect.left() + 4.0, rect.bottom() - 4.0),
        Align2::LEFT_BOTTOM,
        format!(
            "Sheet {:.0}×{:.0} mm · Placed: {} · Strip Utilization: {:.1}%",
            sw,
            sh,
            nest.placements.len(),
            nest.strip_utilization * 100.0
        ),
        FontId::monospace(9.8),
        theme.muted,
    );

    hover_pos.map(|hp| {
        DVec2::new(
            sw * 0.5 + f64::from(hp.x - origin.x) / scale.max(1e-6),
            sh * 0.5 - f64::from(hp.y - origin.y) / scale.max(1e-6),
        )
    })
}

fn draw_dashed_line(
    p: &egui::Painter,
    a: Pos2,
    b: Pos2,
    dash: f32,
    gap: f32,
    stroke: Stroke,
) {
    let delta = b - a;
    let len = delta.length();
    if len < 0.5 {
        return;
    }
    let dir = delta / len;
    let step = dash + gap;
    let mut t = 0.0;
    while t < len {
        let t1 = (t + dash).min(len);
        p.line_segment([a + dir * t, a + dir * t1], stroke);
        t += step;
    }
}

