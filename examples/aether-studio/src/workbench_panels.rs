//! Interactive Engineering Workbench Panels, Live 2D Technical Vector Canvases (4-View HLR Blueprint,
//! Sheet Metal Flat Pattern & Concave Nesting, Tolerance Monte-Carlo Histogram), and the `fx`
//! Symbolic Formula Sheet (`ParamSheet`) for Aether Studio.

use eframe::egui::{self, Align2, Color32, CornerRadius, FontId, Pos2, Rect, RichText, Sense, Shape, Stroke, Vec2};
use kernel_hlr::{
    CenterMark2D, DetailView2D, DrawingAnnotations, EdgeKind, EdgeVisibility, GdtSymbol,
    HlrDrawing, LinearDim2D, SectionView2D, SheetStandard, layout_linear_dim,
};
use kernel_math::DVec2;
use kernel_sheetmetal::{BendDirection, FlangeEdge};

use crate::app::StudioApp;
use crate::theme::{
    ACCENT, GOLD, GREEN, ORANGE, RED, StudioTheme, TEAL, ThemeMode, VIOLET, accent_button,
    card_header_band, hairline, prop_row, section_header, soft_button, toggle_button, unit_drag,
};
use crate::workbenches::{
    ActiveWorkbench, BOM_MATERIALS, CamOpKind, CamSubMode, Canvas2DView, FeaBcPickMode,
    FeaContourField, FeaState, FeaSubMode, FormulaRow, SHEET_GAUGE_PRESETS, SceneMateKind,
    Sheet2DTab, SheetCutoutKind, SheetOpKind, WcsOriginPreset, safety_factor_rgba, thermal_rgba,
    turbo_rgba,
};

impl StudioApp {
    /// Returns the currently selected body (or first visible body if none selected).
    pub fn active_target_body_id(&self) -> Option<u64> {
        self.selected_ids
            .first()
            .copied()
            .or_else(|| self.doc.bodies.iter().find(|b| b.visible).map(|b| b.id))
    }

    /// Renders the dedicated right-hand inspector cockpit for any non-Modeling engineering workbench.
    pub fn show_workbench_inspector(&mut self, ui: &mut egui::Ui, theme: &StudioTheme) {
        match self.eng.workbench {
            ActiveWorkbench::Modeling => {}
            ActiveWorkbench::SheetMetal => self.show_sheet_metal_inspector(ui, theme),
            ActiveWorkbench::Assembly => self.show_assembly_inspector(ui, theme),
            ActiveWorkbench::Drawing => self.show_drawing_inspector(ui, theme),
            ActiveWorkbench::Cam => self.show_cam_inspector(ui, theme),
            ActiveWorkbench::Fea => self.show_fea_inspector(ui, theme),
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
        let visible_n = self.doc.bodies.iter().filter(|b| b.visible).count();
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

    // ===================== HLR Technical Drawing Workbench =====================

    fn show_drawing_inspector(&mut self, ui: &mut egui::Ui, theme: &StudioTheme) {
        self.eng.drawing.sync_units(self.eng.unit);
        let std_code = self.eng.drawing.annotations.title_block.standard.short_code();
        card_header_band(ui, theme, "Technical Drawings (HLR)", Some((std_code, VIOLET)));

        let target_id = self.active_target_body_id();
        let target_name = target_id
            .and_then(|id| self.doc.bodies.iter().find(|b| b.id == id))
            .map(|b| b.name.clone())
            .unwrap_or_else(|| "None".into());
        ui.label(
            RichText::new(format!("Target Part: {target_name}"))
                .size(10.8)
                .strong()
                .color(theme.text),
        );

        if accent_button(ui, "Generate 4-View HLR Sheet", VIOLET, StudioTheme::contrast_ink(VIOLET)).clicked() {
            if let Some(id) = target_id
                && let Some(body) = self.doc.bodies.iter().find(|b| b.id == id).cloned()
            {
                let (mat, dens) = BOM_MATERIALS
                    .get(self.eng.assembly.bom_material_idx)
                    .copied()
                    .unwrap_or(BOM_MATERIALS[0]);
                match self.eng.drawing.generate_for_body_annotated(&body, self.eng.unit, mat, dens) {
                    Ok(msg) => self.set_toast(msg, false),
                    Err(e) => self.set_toast(e, true),
                }
            } else {
                self.set_toast("Select a B-Rep or Curved Solid first", true);
            }
        }

        section_header(ui, "Sheet Standard & Display", None);
        ui.columns(2, |c| {
            let cur = self.eng.drawing.annotations.title_block.standard;
            if toggle_button(&mut c[0], theme, "ISO A3", cur == SheetStandard::IsoA3, VIOLET).clicked() {
                self.eng.drawing.annotations.title_block.standard = SheetStandard::IsoA3;
            }
            if toggle_button(&mut c[1], theme, "ANSI B", cur == SheetStandard::AnsiB, VIOLET).clicked() {
                self.eng.drawing.annotations.title_block.standard = SheetStandard::AnsiB;
            }
        });
        ui.checkbox(&mut self.eng.drawing.show_hidden, "Occluded Hidden Lines (Dashed)");
        ui.checkbox(&mut self.eng.drawing.annotations.show_border, "Sheet Border & Title Block");
        ui.checkbox(&mut self.eng.drawing.annotations.show_auto_dims, "Auto Overall Dims (W × D × H)");
        ui.checkbox(&mut self.eng.drawing.annotations.show_center_marks, "Circular Center Marks (+)");
        ui.checkbox(&mut self.eng.drawing.annotations.show_radial_dims, "Diameter / Radius Callouts (Ø / R)");
        ui.checkbox(&mut self.eng.drawing.annotations.show_gdt_callouts, "GD&T Frames & Surface Finish (Ra)");

        if !self.eng.drawing.views.is_empty() {
            section_header(ui, "Section A-A & Detail B Views", None);
            let mut aux_dirty = false;
            if ui.checkbox(&mut self.eng.drawing.section_enabled, "Section View A-A (45° ANSI Hatch)").changed() {
                aux_dirty = true;
            }
            if self.eng.drawing.section_enabled {
                ui.columns(3, |c| {
                    for (ax, lbl) in [(0usize, "Cut X"), (1, "Cut Y"), (2, "Cut Z")] {
                        if toggle_button(&mut c[ax], theme, lbl, self.eng.drawing.section_axis == ax, RED).clicked() {
                            self.eng.drawing.section_axis = ax;
                            aux_dirty = true;
                        }
                    }
                });
                let mut pct = self.eng.drawing.section_pos_frac * 100.0;
                if ui.add(egui::Slider::new(&mut pct, 5.0..=95.0).suffix("%").text("Cut Pos")).changed() {
                    self.eng.drawing.section_pos_frac = pct / 100.0;
                    aux_dirty = true;
                }
                if ui.add(egui::DragValue::new(&mut self.eng.drawing.section_hatch_spacing).range(0.08..=1.5).speed(0.02).prefix("Hatch: ")).changed() {
                    aux_dirty = true;
                }
            }

            if ui.checkbox(&mut self.eng.drawing.detail_enabled, "Magnified Detail View B").changed() {
                aux_dirty = true;
            }
            if self.eng.drawing.detail_enabled {
                ui.columns(3, |c| {
                    for (vi, lbl) in [(0usize, "TOP"), (1, "FRONT"), (2, "RIGHT")] {
                        if toggle_button(&mut c[vi], theme, lbl, self.eng.drawing.detail_view_idx == vi, VIOLET).clicked() {
                            self.eng.drawing.detail_view_idx = vi;
                            aux_dirty = true;
                        }
                    }
                });
                ui.columns(2, |c| {
                    if c[0].add(egui::DragValue::new(&mut self.eng.drawing.detail_scale).range(1.5..=4.5).speed(0.1).prefix("Scale: ").suffix(":1")).changed() {
                        aux_dirty = true;
                    }
                    if c[1].add(egui::DragValue::new(&mut self.eng.drawing.detail_radius_frac).range(0.12..=0.50).speed(0.02).prefix("Rad: ")).changed() {
                        aux_dirty = true;
                    }
                });
                ui.columns(2, |c| {
                    if c[0].add(egui::Slider::new(&mut self.eng.drawing.detail_u_frac, 0.1..=0.9).text("U")).changed() {
                        aux_dirty = true;
                    }
                    if c[1].add(egui::Slider::new(&mut self.eng.drawing.detail_v_frac, 0.1..=0.9).text("V")).changed() {
                        aux_dirty = true;
                    }
                });
            }
            if aux_dirty {
                self.eng.drawing.rebuild_auxiliary_views();
            }

            section_header(
                ui,
                "GD&T & Surface Finish (ASME Y14.5)",
                Some((&format!("{} FCF", self.eng.drawing.annotations.gdt_callouts.len()), ACCENT)),
            );
            egui::ComboBox::from_id_salt("draw_gdt_sym")
                .width(268.0)
                .selected_text(self.eng.drawing.draft_gdt_symbol.label())
                .show_ui(ui, |ui| {
                    for s in GdtSymbol::ALL {
                        ui.selectable_value(&mut self.eng.drawing.draft_gdt_symbol, s, s.label());
                    }
                });
            ui.columns(3, |c| {
                c[0].add(egui::TextEdit::singleline(&mut self.eng.drawing.draft_gdt_tol).hint_text("Tol"));
                c[1].add(egui::TextEdit::singleline(&mut self.eng.drawing.draft_gdt_datum_a).hint_text("Dat A"));
                c[2].add(egui::TextEdit::singleline(&mut self.eng.drawing.draft_gdt_datum_b).hint_text("Dat B"));
            });
            ui.columns(3, |c| {
                if soft_button(&mut c[0], "+ Add FCF", ACCENT).clicked() {
                    match self.eng.drawing.add_gdt_callout() {
                        Ok(msg) => self.set_toast(msg, false),
                        Err(e) => self.set_toast(e, true),
                    }
                }
                if soft_button(&mut c[1], "⚡ Auto GD&T", VIOLET).clicked() {
                    match self.eng.drawing.populate_auto_gdt() {
                        Ok(msg) => self.set_toast(msg, false),
                        Err(e) => self.set_toast(e, true),
                    }
                }
                if c[2]
                    .add_enabled(!self.eng.drawing.annotations.gdt_callouts.is_empty(), egui::Button::new("Clear"))
                    .clicked()
                {
                    self.eng.drawing.annotations.gdt_callouts.clear();
                }
            });

            section_header(ui, "Interactive 2D Dimensions", None);
            let user_cnt = self.eng.drawing.annotations.user_dims.len();
            ui.columns(2, |c| {
                if toggle_button(
                    &mut c[0],
                    theme,
                    if self.eng.drawing.dim_tool_active { "2D Dim: ON" } else { "2D Dim Tool" },
                    self.eng.drawing.dim_tool_active,
                    GOLD,
                )
                .clicked()
                {
                    self.eng.drawing.dim_tool_active = !self.eng.drawing.dim_tool_active;
                    if !self.eng.drawing.dim_tool_active {
                        self.eng.drawing.dim_pick_first = None;
                    } else {
                        self.eng.drawing.preview_open = true;
                    }
                }
                if c[1]
                    .add_enabled(user_cnt > 0, egui::Button::new(format!("Clear ({user_cnt})")))
                    .clicked()
                {
                    self.eng.drawing.clear_user_dims();
                    self.set_toast("Cleared user 2D dimensions", false);
                }
            });
            if self.eng.drawing.dim_tool_active {
                ui.label(
                    RichText::new("Click 2 snapped endpoints inside any Blueprint quadrant · Esc/Right-Click cancels")
                        .size(9.6)
                        .color(theme.readable_accent(GOLD)),
                );
            }
        }

        section_header(ui, "Title Block (Editable)", None);
        {
            let tb = &mut self.eng.drawing.annotations.title_block;
            prop_row(ui, theme, "Part Name", |ui| {
                ui.add(egui::TextEdit::singleline(&mut tb.part_name).desired_width(f32::INFINITY));
            });
            prop_row(ui, theme, "Dwg No.", |ui| {
                ui.add(egui::TextEdit::singleline(&mut tb.part_number).desired_width(f32::INFINITY));
            });
            prop_row(ui, theme, "Material", |ui| {
                ui.add(egui::TextEdit::singleline(&mut tb.material).desired_width(f32::INFINITY));
            });
            prop_row(ui, theme, "Mass", |ui| {
                ui.add(egui::TextEdit::singleline(&mut tb.mass_label).desired_width(f32::INFINITY));
            });
            ui.columns(2, |c| {
                c[0].horizontal(|ui| {
                    ui.label(RichText::new("Scale").size(10.0).color(theme.muted));
                    ui.add(egui::TextEdit::singleline(&mut tb.scale_label).desired_width(54.0));
                });
                c[1].horizontal(|ui| {
                    ui.label(RichText::new("Rev").size(10.0).color(theme.muted));
                    ui.add(egui::TextEdit::singleline(&mut tb.rev).desired_width(42.0));
                });
            });
            prop_row(ui, theme, "Drawn By", |ui| {
                ui.add(egui::TextEdit::singleline(&mut tb.drawn_by).desired_width(f32::INFINITY));
            });
        }

        if !self.eng.drawing.views.is_empty() {
            hairline(ui, theme);
            ui.columns(2, |c| {
                if soft_button(&mut c[0], "Export Sheet .SVG", GOLD).clicked() {
                    self.export_hlr_dialog(false);
                }
                if soft_button(&mut c[1], "Export 6-Layer .DXF", TEAL).clicked() {
                    self.export_hlr_dialog(true);
                }
            });
            if ui
                .button(if self.eng.drawing.preview_open {
                    "Hide 2D Blueprint Window"
                } else {
                    "Open 2D Blueprint Window"
                })
                .clicked()
            {
                self.eng.drawing.preview_open = !self.eng.drawing.preview_open;
            }
        }

        theme.metric_frame().show(ui, |ui| {
            ui.label(RichText::new(&self.eng.drawing.last_summary).size(10.0).color(theme.muted));
            if !self.eng.drawing.views.is_empty() {
                ui.label(
                    RichText::new(format!(
                        "Auto Dims: {} · User Dims: {} · Center Marks: {}",
                        self.eng.drawing.annotations.auto_dims.len(),
                        self.eng.drawing.annotations.user_dims.len(),
                        self.eng.drawing.annotations.center_marks.len()
                    ))
                    .size(9.6)
                    .monospace()
                    .color(theme.readable_accent(TEAL)),
                );
            }
        });
    }

    // ===================== CNC CAM & 3D Printing Slicer Workbench =====================

    fn show_cam_inspector(&mut self, ui: &mut egui::Ui, theme: &StudioTheme) {
        let post_badge = self.eng.cam.post_processor.short_code();
        card_header_band(ui, theme, "CAM & 3D Printing", Some((post_badge, ORANGE)));

        let is_additive = self.eng.cam.mode == CamSubMode::Additive3DPrint;
        ui.columns(3, |c| {
            if toggle_button(&mut c[0], theme, "Multi-Op Setup", self.eng.cam.setup_view_open && !is_additive, ORANGE).clicked() {
                self.eng.cam.setup_view_open = true;
                if is_additive {
                    self.eng.cam.mode = CamSubMode::Surface3Axis;
                }
            }
            if toggle_button(&mut c[1], theme, "Quick Op", !self.eng.cam.setup_view_open && !is_additive, ACCENT).clicked() {
                self.eng.cam.setup_view_open = false;
                if is_additive {
                    self.eng.cam.mode = CamSubMode::Surface3Axis;
                }
            }
            if toggle_button(&mut c[2], theme, "3D Print", is_additive, TEAL).clicked() {
                self.eng.cam.mode = CamSubMode::Additive3DPrint;
            }
        });

        hairline(ui, theme);
        let target_id = self.active_target_body_id();

        if self.eng.cam.mode == CamSubMode::Additive3DPrint {
            section_header(ui, "FDM Additive Slicer Settings", None);
            ui.columns(2, |c| {
                c[0].add(egui::DragValue::new(&mut self.eng.cam.layer_height).range(0.08..=1.2).speed(0.02).prefix("Layer: "));
                c[1].add(egui::DragValue::new(&mut self.eng.cam.infill_density).range(0.05..=0.80).speed(0.02).prefix("Infill: "));
            });
            ui.columns(2, |c| {
                if toggle_button(&mut c[0], theme, "Gyroid TPMS", self.eng.cam.infill_gyroid, TEAL).clicked() {
                    self.eng.cam.infill_gyroid = true;
                }
                if toggle_button(&mut c[1], theme, "Rectilinear", !self.eng.cam.infill_gyroid, TEAL).clicked() {
                    self.eng.cam.infill_gyroid = false;
                }
            });
            ui.checkbox(&mut self.eng.cam.show_overlay, "Render 3D Layers in Viewport");
            ui.columns(2, |c| {
                if accent_button(&mut c[0], "Slice Solid", ORANGE, StudioTheme::contrast_ink(ORANGE)).clicked() {
                    if let Some(id) = target_id
                        && let Some(body) = self.doc.bodies.iter().find(|b| b.id == id).cloned()
                    {
                        match self.eng.cam.generate_for_body(&body) {
                            Ok(msg) => self.set_toast(msg, false),
                            Err(e) => self.set_toast(e, true),
                        }
                    } else {
                        self.set_toast("Select a B-Rep solid first", true);
                    }
                }
                if c[1].button("Export G-Code").clicked() {
                    self.export_gcode_dialog();
                }
            });
        } else if self.eng.cam.setup_view_open {
            // 1. Billet Stock Box & Work Coordinate System (WCS G54..G56)
            section_header(ui, "Stock Billet & WCS Origin", Some((self.eng.cam.wcs_code(), GOLD)));
            ui.columns(3, |c| {
                c[0].add(egui::DragValue::new(&mut self.eng.cam.stock_pad_xy).range(0.0..=5.0).speed(0.05).prefix("XY+: "));
                c[1].add(egui::DragValue::new(&mut self.eng.cam.stock_pad_z_top).range(0.0..=3.0).speed(0.05).prefix("Top+: "));
                c[2].add(egui::DragValue::new(&mut self.eng.cam.stock_pad_z_bot).range(0.0..=3.0).speed(0.05).prefix("Bot+: "));
            });
            ui.horizontal(|ui| {
                egui::ComboBox::from_id_salt("cam_wcs_preset")
                    .width(160.0)
                    .selected_text(self.eng.cam.wcs_preset.label())
                    .show_ui(ui, |ui| {
                        for p in [
                            WcsOriginPreset::StockTopCenter,
                            WcsOriginPreset::StockTopMinXy,
                            WcsOriginPreset::PartOrigin,
                        ] {
                            ui.selectable_value(&mut self.eng.cam.wcs_preset, p, p.label());
                        }
                    });
                for (wi, lbl) in ["G54", "G55", "G56"].iter().enumerate() {
                    if ui.selectable_label(self.eng.cam.wcs_code_idx == wi, *lbl).clicked() {
                        self.eng.cam.wcs_code_idx = wi;
                    }
                }
            });
            ui.horizontal(|ui| {
                ui.checkbox(&mut self.eng.cam.show_stock_box, "Stock Box");
                ui.checkbox(&mut self.eng.cam.show_wcs_triad, "WCS Triad");
                ui.checkbox(&mut self.eng.cam.show_overlay, "Toolpaths");
            });

            hairline(ui, theme);

            // 2. Tool Library Selector
            section_header(ui, "Tool Library", Some((&format!("{} Tools", self.eng.cam.tools.len()), TEAL)));
            let cur_tool_idx = self.eng.cam.active_tool_idx.min(self.eng.cam.tools.len().saturating_sub(1));
            let cur_tool_lbl = self.eng.cam.tools[cur_tool_idx].name.clone();
            egui::ComboBox::from_id_salt("cam_tool_lib")
                .width(268.0)
                .selected_text(cur_tool_lbl)
                .show_ui(ui, |ui| {
                    for (ti, t) in self.eng.cam.tools.iter().enumerate() {
                        ui.selectable_value(
                            &mut self.eng.cam.active_tool_idx,
                            ti,
                            format!("{} · {} RPM", t.name, t.spindle_rpm),
                        );
                    }
                });

            hairline(ui, theme);

            // 3. Multi-Operation CAM Setup Tree
            section_header(
                ui,
                "CAM Operations Tree",
                Some((&format!("{} ops", self.eng.cam.operations.len()), ORANGE)),
            );
            ui.horizontal_wrapped(|ui| {
                for (kind, lbl) in [
                    (CamOpKind::FaceMill, "+Face"),
                    (CamOpKind::Pocket25D, "+Pocket"),
                    (CamOpKind::Contour25D, "+Contour"),
                    (CamOpKind::PeckDrill, "+Drill"),
                    (CamOpKind::Surface3Axis, "+3-Ax"),
                    (CamOpKind::Waterline, "+Waterline"),
                    (CamOpKind::Indexed5Axis, "+5-Ax"),
                ] {
                    if ui.small_button(lbl).clicked() {
                        self.eng.cam.add_operation(kind);
                    }
                }
                if ui.small_button("⚡ 3-Op Auto").on_hover_text("Reset to Face + Contour + 3-Axis Finish").clicked() {
                    self.eng.cam.add_default_setup_ops();
                }
            });

            let mut swap_up: Option<usize> = None;
            let mut del_op: Option<usize> = None;
            let n_tools = self.eng.cam.tools.len();
            theme.metric_frame().show(ui, |ui| {
                for (oi, op) in self.eng.cam.operations.iter_mut().enumerate() {
                    ui.push_id(op.id, |ui| {
                        ui.horizontal(|ui| {
                            ui.checkbox(&mut op.enabled, "");
                            let lbl_col = if op.enabled { theme.text } else { theme.muted };
                            ui.label(RichText::new(&op.name).size(9.8).strong().color(lbl_col));
                            ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
                                if ui.small_button("×").clicked() {
                                    del_op = Some(oi);
                                }
                                if oi > 0 && ui.small_button("↑").clicked() {
                                    swap_up = Some(oi);
                                }
                                let t_num = op.tool_idx + 1;
                                if ui.small_button(format!("T{t_num:02}")).on_hover_text("Cycle Tool Library T01..T05").clicked() && n_tools > 0 {
                                    op.tool_idx = (op.tool_idx + 1) % n_tools;
                                }
                            });
                        });
                        if op.summary != "Pending" {
                            let scol = if op.summary.contains("Gouge") && !op.summary.contains("0 Gouges") {
                                RED
                            } else {
                                TEAL
                            };
                            ui.label(RichText::new(format!("   {}", op.summary)).monospace().size(8.8).color(scol));
                        }
                    });
                }
            });
            if let Some(i) = swap_up {
                self.eng.cam.operations.swap(i - 1, i);
            }
            if let Some(i) = del_op {
                self.eng.cam.operations.remove(i);
            }

            // 4. Post-Processor & Generate / Post G-Code
            ui.horizontal(|ui| {
                egui::ComboBox::from_id_salt("cam_post_combo")
                    .width(178.0)
                    .selected_text(self.eng.cam.post_processor.label())
                    .show_ui(ui, |ui| {
                        for p in kernel_cam::PostProcessor::ALL {
                            ui.selectable_value(&mut self.eng.cam.post_processor, p, p.label());
                        }
                    });
                ui.checkbox(&mut self.eng.cam.use_coolant, "M08");
            });

            ui.columns(2, |c| {
                if accent_button(&mut c[0], "Generate Setup", ORANGE, StudioTheme::contrast_ink(ORANGE)).clicked() {
                    if let Some(id) = target_id
                        && let Some(body) = self.doc.bodies.iter().find(|b| b.id == id).cloned()
                    {
                        match self.eng.cam.generate_setup_for_body(&body) {
                            Ok(msg) => self.set_toast(msg, false),
                            Err(e) => self.set_toast(e, true),
                        }
                    } else {
                        self.set_toast("Select a solid body first", true);
                    }
                }
                if soft_button(&mut c[1], "Post G-Code", GOLD).clicked() {
                    self.export_gcode_dialog();
                }
            });
        } else {
            // Single Quick Op mode (preserves all classic single-operation controls)
            section_header(ui, "Quick Single-Op Strategy", None);
            ui.columns(2, |c| {
                for (i, (m, lbl)) in [
                    (CamSubMode::Pocket25D, "2.5D Pocket"),
                    (CamSubMode::Surface3Axis, "3-Axis Finish"),
                ]
                .into_iter()
                .enumerate()
                {
                    if toggle_button(&mut c[i], theme, lbl, self.eng.cam.mode == m, ORANGE).clicked() {
                        self.eng.cam.mode = m;
                    }
                }
            });
            ui.columns(2, |c| {
                if toggle_button(&mut c[0], theme, "Waterline Z", self.eng.cam.mode == CamSubMode::Waterline, ORANGE).clicked() {
                    self.eng.cam.mode = CamSubMode::Waterline;
                }
                if toggle_button(&mut c[1], theme, "3+2 5-Axis", self.eng.cam.mode == CamSubMode::Indexed5Axis, GOLD).clicked() {
                    self.eng.cam.mode = CamSubMode::Indexed5Axis;
                }
            });
            section_header(ui, "Cutting Tool & Step Parameters", None);
            ui.columns(2, |c| {
                c[0].add(egui::DragValue::new(&mut self.eng.cam.tool_radius).range(0.05..=2.5).speed(0.02).prefix("Tool R: "));
                c[1].add(egui::DragValue::new(&mut self.eng.cam.stepover).range(0.1..=2.5).speed(0.05).prefix("Stepover: "));
            });
            ui.columns(2, |c| {
                c[0].add(egui::DragValue::new(&mut self.eng.cam.stepdown).range(0.1..=3.0).speed(0.05).prefix("Stepdown: "));
                if self.eng.cam.mode == CamSubMode::Indexed5Axis {
                    c[1].add(egui::DragValue::new(&mut self.eng.cam.tilt_deg).range(5.0..=75.0).speed(1.0).prefix("Tilt A: ").suffix("°"));
                } else {
                    c[1].add(egui::DragValue::new(&mut self.eng.cam.safe_z).range(1.0..=20.0).speed(0.2).prefix("Safe Z: "));
                }
            });
            ui.checkbox(&mut self.eng.cam.show_overlay, "Render 3D Toolpath in Viewport");
            ui.columns(2, |c| {
                if accent_button(&mut c[0], "Generate Path", ORANGE, StudioTheme::contrast_ink(ORANGE)).clicked() {
                    if let Some(id) = target_id
                        && let Some(body) = self.doc.bodies.iter().find(|b| b.id == id).cloned()
                    {
                        match self.eng.cam.generate_for_body(&body) {
                            Ok(msg) => self.set_toast(msg, false),
                            Err(e) => self.set_toast(e, true),
                        }
                    } else {
                        self.set_toast("Select a solid body first", true);
                    }
                }
                if c[1].button("Export G-Code").clicked() {
                    self.export_gcode_dialog();
                }
            });
        }

        // Interactive CNC Toolpath / 3D-Print Extruder Simulation Playback Controls
        if self.eng.cam.toolpath.is_some()
            || self.eng.cam.indexed.is_some()
            || self.eng.cam.additive_plan.is_some()
        {
            hairline(ui, theme);
            section_header(
                ui,
                "Toolpath / Print Simulation",
                Some((&format!("{:.0}%", self.eng.cam.sim_progress * 100.0), TEAL)),
            );
            ui.horizontal(|ui| {
                let play_lbl = if self.eng.cam.sim_playing { "⏸ Pause" } else { "▶ Simulate" };
                if accent_button(
                    ui,
                    play_lbl,
                    if self.eng.cam.sim_playing { ORANGE } else { GREEN },
                    StudioTheme::contrast_ink(if self.eng.cam.sim_playing { ORANGE } else { GREEN }),
                )
                .clicked()
                {
                    if !self.eng.cam.sim_playing && self.eng.cam.sim_progress >= 0.995 {
                        self.eng.cam.sim_progress = 0.0;
                        self.eng.cam.active_layer = 0;
                    }
                    self.eng.cam.sim_playing = !self.eng.cam.sim_playing;
                }
                if ui.small_button("↺ 0%").on_hover_text("Reset Toolpath to Start").clicked() {
                    self.eng.cam.sim_playing = false;
                    self.eng.cam.sim_progress = 0.0;
                    self.eng.cam.active_layer = 0;
                }
                for (spd, lbl) in [(0.08, "1×"), (0.24, "3×"), (0.72, "10×")] {
                    if ui
                        .selectable_label((self.eng.cam.sim_speed - spd).abs() < 0.02, lbl)
                        .clicked()
                    {
                        self.eng.cam.sim_speed = spd;
                    }
                }
            });
            let mut pct = self.eng.cam.sim_progress * 100.0;
            if ui
                .add(egui::Slider::new(&mut pct, 0.0..=100.0).suffix("%").text("Progress"))
                .changed()
            {
                self.eng.cam.sim_playing = false;
                self.eng.cam.sim_progress = (pct / 100.0).clamp(0.0, 1.0);
                if let Some(plan) = &self.eng.cam.additive_plan
                    && !plan.layers.is_empty()
                {
                    let max_l = plan.layers.len() - 1;
                    self.eng.cam.active_layer =
                        ((self.eng.cam.sim_progress * max_l as f64).round() as usize).min(max_l);
                }
            }
            if let Some((tip, tag)) = self.eng.cam.active_tool_pos() {
                let uf = self.eng.unit.factor();
                let ul = self.eng.unit.suffix();
                theme.metric_frame().show(ui, |ui| {
                    ui.label(
                        RichText::new(format!(
                            "{tag}  ·  X {:.2}  Y {:.2}  Z {:.2} {ul}",
                            tip.x * uf,
                            tip.y * uf,
                            tip.z * uf
                        ))
                        .monospace()
                        .size(9.5)
                        .color(theme.readable_accent(GOLD)),
                    );
                });
            }
        }

        // Interactive 3D Print Layer Scrubber
        if let Some(plan) = &self.eng.cam.additive_plan
            && !plan.layers.is_empty()
        {
            let max_l = plan.layers.len() - 1;
            self.eng.cam.active_layer = self.eng.cam.active_layer.min(max_l);
            ui.add(
                egui::Slider::new(&mut self.eng.cam.active_layer, 0..=max_l)
                    .text(format!("Layer / {max_l}")),
            );
            ui.checkbox(&mut self.eng.cam.show_all_layers, "Show All Layers Simultaneously");
        }

        // Gouge certification badge
        if let Some(g) = &self.eng.cam.gouge {
            let col = if g.is_gouge_free { GREEN } else { RED };
            theme.metric_frame().show(ui, |ui| {
                ui.label(
                    RichText::new(format!(
                        "BVH Gouge Check: {} ({} samples, max depth {:.4})",
                        if g.is_gouge_free { "PASS · 0 GOUGES" } else { "FAIL" },
                        g.sample_count,
                        g.max_gouge_depth
                    ))
                    .monospace()
                    .size(9.5)
                    .color(col),
                );
            });
        }

        theme.metric_frame().show(ui, |ui| {
            ui.label(RichText::new(&self.eng.cam.last_summary).size(10.0).color(theme.muted));
            if !self.eng.cam.gcode_preview.is_empty() {
                let preview: String = self
                    .eng
                    .cam
                    .gcode_preview
                    .lines()
                    .take(8)
                    .collect::<Vec<_>>()
                    .join("\n");
                ui.separator();
                ui.label(RichText::new(preview).monospace().size(9.0).color(theme.text));
            }
        });
    }

    // ===================== FEA, Thermal & Generative TopOpt Workbench =====================

    fn show_fea_inspector(&mut self, ui: &mut egui::Ui, theme: &StudioTheme) {
        card_header_band(ui, theme, "FEA, Thermal & TopOpt", Some(("3D FEM", RED)));

        ui.columns(3, |c| {
            for (i, (m, lbl)) in [
                (FeaSubMode::StaticModal, "Static/Modal"),
                (FeaSubMode::Thermal, "Thermal"),
                (FeaSubMode::TopOpt, "SIMP 3D"),
            ]
            .into_iter()
            .enumerate()
            {
                if toggle_button(&mut c[i], theme, lbl, self.eng.fea.mode == m, RED).clicked() {
                    self.eng.fea.mode = m;
                }
            }
        });

        hairline(ui, theme);
        let target_id = self.active_target_body_id();

        // Shared Interactive 3D Face Boundary Conditions Panel (Fixed Supports / Pressure / Force / Thermal)
        let n_fix = self.eng.fea.fixed_faces.iter().filter(|b| Some(b.body_id) == target_id).count();
        let n_load = self.eng.fea.load_faces.iter().filter(|b| Some(b.body_id) == target_id).count();
        let n_th = self.eng.fea.thermal_faces.iter().filter(|b| Some(b.body_id) == target_id).count();
        section_header(
            ui,
            "Face Boundary Conditions",
            Some((&format!("{n_fix}F · {n_load}L · {n_th}T"), GREEN)),
        );

        if self.eng.fea.mode == FeaSubMode::Thermal {
            ui.columns(2, |c| {
                let on_c = self.eng.fea.bc_pick_mode == FeaBcPickMode::ThermalCold;
                if toggle_button(&mut c[0], theme, if on_c { "Picking Cold..." } else { "❄ Pick Cold" }, on_c, TEAL).clicked() {
                    self.eng.fea.bc_pick_mode = if on_c { FeaBcPickMode::None } else { FeaBcPickMode::ThermalCold };
                }
                let on_h = self.eng.fea.bc_pick_mode == FeaBcPickMode::ThermalHot;
                if toggle_button(&mut c[1], theme, if on_h { "Picking Hot..." } else { "🔥 Pick Hot" }, on_h, ORANGE).clicked() {
                    self.eng.fea.bc_pick_mode = if on_h { FeaBcPickMode::None } else { FeaBcPickMode::ThermalHot };
                }
            });
        } else {
            ui.columns(3, |c| {
                let on_fix = self.eng.fea.bc_pick_mode == FeaBcPickMode::FixedSupport;
                if toggle_button(&mut c[0], theme, if on_fix { "Pick Fixed*" } else { "📌 Fixed" }, on_fix, GREEN).clicked() {
                    self.eng.fea.bc_pick_mode = if on_fix { FeaBcPickMode::None } else { FeaBcPickMode::FixedSupport };
                }
                let on_p = self.eng.fea.bc_pick_mode == FeaBcPickMode::PressureLoad;
                if toggle_button(&mut c[1], theme, if on_p { "Pick Press*" } else { "⬇ Pressure" }, on_p, RED).clicked() {
                    self.eng.fea.bc_pick_mode = if on_p { FeaBcPickMode::None } else { FeaBcPickMode::PressureLoad };
                }
                let on_f = self.eng.fea.bc_pick_mode == FeaBcPickMode::ForceLoad;
                if toggle_button(&mut c[2], theme, if on_f { "Pick Force*" } else { "➡ Force" }, on_f, GOLD).clicked() {
                    self.eng.fea.bc_pick_mode = if on_f { FeaBcPickMode::None } else { FeaBcPickMode::ForceLoad };
                }
            });
            if self.eng.fea.bc_pick_mode == FeaBcPickMode::ForceLoad {
                ui.horizontal(|ui| {
                    ui.label(RichText::new("Force Dir:").size(9.8).color(theme.muted));
                    egui::ComboBox::from_id_salt("fea_force_dir_combo")
                        .width(120.0)
                        .selected_text(FeaState::load_dir_name(self.eng.fea.draft_load_dir))
                        .show_ui(ui, |ui| {
                            for di in 0..7 {
                                ui.selectable_value(
                                    &mut self.eng.fea.draft_load_dir,
                                    di,
                                    FeaState::load_dir_name(di),
                                );
                            }
                        });
                });
            }
        }

        if self.eng.fea.bc_pick_mode != FeaBcPickMode::None {
            ui.label(
                RichText::new(format!(
                    "Viewport Pick Active ({}) — Click any 3D B-Rep face · Esc stops",
                    self.eng.fea.bc_pick_mode.label()
                ))
                .size(9.4)
                .color(theme.readable_accent(GOLD)),
            );
        }

        // Quick 1-click assign if a face is already picked in the 3D viewport
        if let Some(pf) = self.picked_face.clone()
            && self.eng.fea.bc_pick_mode != FeaBcPickMode::None
            && ui
                .small_button(format!("+ Assign Selected Face #{}", pf.face_index))
                .clicked()
            && let Some(body) = self.doc.bodies.iter().find(|b| b.id == pf.body_id).cloned()
        {
            match self.eng.fea.assign_face_bc_from_body(&body, pf.face_index, self.eng.fea.bc_pick_mode) {
                Ok(msg) => self.set_toast(msg, false),
                Err(e) => self.set_toast(e, true),
            }
        }

        // Compact active BC list with per-item removal
        let mut rm_fix: Option<usize> = None;
        let mut rm_load: Option<usize> = None;
        let mut rm_th: Option<usize> = None;
        let any_bc = n_fix + n_load + n_th > 0;
        if any_bc {
            theme.metric_frame().show(ui, |ui| {
                for (i, bc) in self.eng.fea.fixed_faces.iter().enumerate() {
                    if Some(bc.body_id) != target_id {
                        continue;
                    }
                    ui.horizontal(|ui| {
                        ui.label(RichText::new(format!("● {}", bc.label)).size(9.4).color(theme.readable_accent(GREEN)));
                        ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
                            if ui.small_button("×").clicked() {
                                rm_fix = Some(i);
                            }
                        });
                    });
                }
                for (i, bc) in self.eng.fea.load_faces.iter().enumerate() {
                    if Some(bc.body_id) != target_id {
                        continue;
                    }
                    let col = match bc.kind {
                        crate::workbenches::FeaLoadKind::PressureNormal { .. } => RED,
                        crate::workbenches::FeaLoadKind::ForceVector { .. } => GOLD,
                    };
                    ui.horizontal(|ui| {
                        ui.label(RichText::new(format!("● {}", bc.label)).size(9.4).color(col));
                        ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
                            if ui.small_button("×").clicked() {
                                rm_load = Some(i);
                            }
                        });
                    });
                }
                for (i, bc) in self.eng.fea.thermal_faces.iter().enumerate() {
                    if Some(bc.body_id) != target_id {
                        continue;
                    }
                    ui.horizontal(|ui| {
                        ui.label(RichText::new(format!("● {}", bc.label)).size(9.4).color(theme.readable_accent(ORANGE)));
                        ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
                            if ui.small_button("×").clicked() {
                                rm_th = Some(i);
                            }
                        });
                    });
                }
                ui.horizontal(|ui| {
                    ui.checkbox(&mut self.eng.fea.show_bc_glyphs, "3D Glyphs");
                    ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
                        if ui.small_button("Clear BCs").clicked() {
                            self.eng.fea.clear_bcs(target_id);
                        }
                    });
                });
            });
            if let Some(i) = rm_fix {
                self.eng.fea.fixed_faces.remove(i);
            }
            if let Some(i) = rm_load {
                self.eng.fea.load_faces.remove(i);
            }
            if let Some(i) = rm_th {
                self.eng.fea.thermal_faces.remove(i);
            }
        }

        hairline(ui, theme);

        match self.eng.fea.mode {
            FeaSubMode::StaticModal => {
                egui::ComboBox::from_id_salt("fea_mat_combo")
                    .width(268.0)
                    .selected_text(FeaState::material_label(self.eng.fea.material_idx))
                    .show_ui(ui, |ui| {
                        for idx in 0..3 {
                            ui.selectable_value(&mut self.eng.fea.material_idx, idx, FeaState::material_label(idx));
                        }
                    });
                ui.columns(2, |c| {
                    if toggle_button(&mut c[0], theme, "TET4 Linear", !self.eng.fea.use_tet10, ACCENT).clicked() {
                        self.eng.fea.use_tet10 = false;
                    }
                    if toggle_button(&mut c[1], theme, "TET10 Quad", self.eng.fea.use_tet10, TEAL).clicked() {
                        self.eng.fea.use_tet10 = true;
                    }
                });
                ui.add(egui::DragValue::new(&mut self.eng.fea.traction_mpa).range(0.5..=500.0).speed(1.0).prefix("Load Mag: ").suffix(" MPa"));
                ui.add(egui::Slider::new(&mut self.eng.fea.deform_scale, 1.0..=2000.0).text("Deform ×"));
                ui.horizontal(|ui| {
                    ui.checkbox(&mut self.eng.fea.show_contour_mesh, "3D Contour");
                    ui.checkbox(&mut self.eng.fea.show_overlay, "Tet Wire");
                    if toggle_button(
                        ui,
                        theme,
                        if self.eng.fea.animate_load { "⏸ Stop" } else { "▶ Anim" },
                        self.eng.fea.animate_load,
                        TEAL,
                    )
                    .clicked()
                    {
                        self.eng.fea.animate_load = !self.eng.fea.animate_load;
                    }
                });
                ui.columns(2, |c| {
                    if toggle_button(&mut c[0], theme, "von Mises σ", self.eng.fea.contour_field == FeaContourField::VonMises, RED).clicked() {
                        self.eng.fea.contour_field = FeaContourField::VonMises;
                    }
                    if toggle_button(&mut c[1], theme, "Displacement |u|", self.eng.fea.contour_field == FeaContourField::Displacement, ACCENT).clicked() {
                        self.eng.fea.contour_field = FeaContourField::Displacement;
                    }
                });
                ui.columns(2, |c| {
                    if toggle_button(&mut c[0], theme, "Safety Factor", self.eng.fea.contour_field == FeaContourField::SafetyFactor, GREEN).clicked() {
                        self.eng.fea.contour_field = FeaContourField::SafetyFactor;
                    }
                    if toggle_button(&mut c[1], theme, "Modal Mode", self.eng.fea.contour_field == FeaContourField::ModalMode, VIOLET).clicked() {
                        self.eng.fea.contour_field = FeaContourField::ModalMode;
                        self.eng.fea.animate_load = true;
                    }
                });

                if self.eng.fea.contour_field == FeaContourField::ModalMode
                    && !self.eng.fea.modal_freqs_hz.is_empty()
                {
                    let n_m = self.eng.fea.modal_freqs_hz.len().min(3);
                    ui.columns(n_m, |c| {
                        for mi in 0..n_m {
                            let f = self.eng.fea.modal_freqs_hz[mi];
                            if toggle_button(
                                &mut c[mi],
                                theme,
                                &format!("M{} ({f:.0}Hz)", mi + 1),
                                self.eng.fea.active_mode_idx == mi,
                                VIOLET,
                            )
                            .clicked()
                            {
                                self.eng.fea.active_mode_idx = mi;
                            }
                        }
                    });
                }

                if accent_button(ui, "Solve 3D Static + Modal FEA", RED, StudioTheme::contrast_ink(RED)).clicked() {
                    if let Some(id) = target_id
                        && let Some(body) = self.doc.bodies.iter().find(|b| b.id == id).cloned()
                    {
                        match self.eng.fea.run_static_and_modal(&body) {
                            Ok(msg) => self.set_toast(msg, false),
                            Err(e) => self.set_toast(e, true),
                        }
                    } else {
                        self.set_toast("Select a solid body for FEA", true);
                    }
                }
                if let Some(st) = &self.eng.fea.static_res {
                    theme.metric_frame().show(ui, |ui| {
                        ui.label(RichText::new(format!("Max Displacement: {:.4e}", st.max_displacement)).monospace().size(9.8));
                        ui.horizontal(|ui| {
                            ui.label(RichText::new(format!("Max von Mises: {:.2} MPa", st.max_von_mises / 1e6)).monospace().size(9.8).color(theme.readable_accent(ORANGE)));
                            if let Some(sf) = self.eng.fea.safety_factor() {
                                let sf_col = if sf >= 2.0 { GREEN } else if sf >= 1.2 { GOLD } else { RED };
                                ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
                                    ui.label(RichText::new(format!("SF {sf:.2}")).monospace().strong().size(9.8).color(sf_col));
                                });
                            }
                        });
                        if !self.eng.fea.modal_freqs_hz.is_empty() {
                            let fstr: Vec<String> = self
                                .eng
                                .fea
                                .modal_freqs_hz
                                .iter()
                                .enumerate()
                                .map(|(i, f)| format!("f{}={f:.1} Hz", i + 1))
                                .collect();
                            ui.label(RichText::new(format!("Modes: {}", fstr.join(" · "))).monospace().size(9.6).color(theme.readable_accent(TEAL)));
                        }
                    });
                }
            }
            FeaSubMode::Thermal => {
                ui.columns(2, |c| {
                    c[0].add(egui::DragValue::new(&mut self.eng.fea.temp_cold_k).range(200.0..=800.0).prefix("T_cold: ").suffix(" K"));
                    c[1].add(egui::DragValue::new(&mut self.eng.fea.temp_hot_k).range(200.0..=1200.0).prefix("T_hot: ").suffix(" K"));
                });
                ui.checkbox(&mut self.eng.fea.coupled_thermo_mech, "Coupled Thermo-Mechanical Stress (σ_th)");
                if accent_button(ui, "Solve 3D Fourier Thermal", ORANGE, StudioTheme::contrast_ink(ORANGE)).clicked() {
                    if let Some(id) = target_id
                        && let Some(body) = self.doc.bodies.iter().find(|b| b.id == id).cloned()
                    {
                        match self.eng.fea.run_thermal(&body) {
                            Ok(msg) => self.set_toast(msg, false),
                            Err(e) => self.set_toast(e, true),
                        }
                    } else {
                        self.set_toast("Select a solid body first", true);
                    }
                }
            }
            FeaSubMode::TopOpt => {
                section_header(ui, "3D SIMP Generative Design", None);
                ui.checkbox(&mut self.eng.fea.topopt_use_body_domain, "Use Target Solid Envelope & Face BCs");
                ui.add(egui::Slider::new(&mut self.eng.fea.simp_vol_frac, 0.25..=0.70).text("Target Mass Frac"));
                ui.add(egui::Slider::new(&mut self.eng.fea.simp_iters, 6..=15).text("OC Iterations"));
                ui.columns(2, |c| {
                    c[0].add(egui::DragValue::new(&mut self.eng.fea.topopt_iso_threshold).range(0.20..=0.80).speed(0.02).prefix("Iso: "));
                    c[1].add(egui::DragValue::new(&mut self.eng.fea.topopt_taubin_iters).range(0..=12).prefix("Smooth: "));
                });
                if accent_button(ui, "Run 3D SIMP Optimization", RED, StudioTheme::contrast_ink(RED)).clicked() {
                    let body = target_id.and_then(|id| self.doc.bodies.iter().find(|b| b.id == id).cloned());
                    match self.eng.fea.run_simp_topopt_for_body(body.as_ref()) {
                        Ok(msg) => self.set_toast(msg, false),
                        Err(e) => self.set_toast(e, true),
                    }
                }
                ui.columns(2, |c| {
                    if soft_button(&mut c[0], "Insert Smooth Mesh", TEAL).clicked() {
                        match self.eng.fea.insert_topopt_mesh_into_doc(&mut self.doc) {
                            Ok((id, msg)) => {
                                self.sync_doc_changed();
                                self.select_body(id, false);
                                self.cam.frame_scene(&self.doc, &self.selected_ids);
                                self.set_toast(msg, false);
                            }
                            Err(e) => self.set_toast(e, true),
                        }
                    }
                    if soft_button(&mut c[1], "Export Editable B-Rep", GREEN).clicked() {
                        match self.eng.fea.insert_topopt_as_brep_into_doc(&mut self.doc) {
                            Ok((id, msg)) => {
                                self.sync_doc_changed();
                                self.select_body(id, false);
                                self.cam.frame_scene(&self.doc, &self.selected_ids);
                                self.set_toast(msg, false);
                            }
                            Err(e) => self.set_toast(e, true),
                        }
                    }
                });
                // Live SIMP compliance convergence sparkline
                if let Some(top) = &self.eng.fea.topopt_res
                    && top.compliance_history.len() >= 2
                {
                    let (rect, _) = ui.allocate_exact_size(Vec2::new(262.0, 62.0), Sense::hover());
                    let p = ui.painter();
                    p.rect(rect, CornerRadius::same(6), theme.card_bg, Stroke::new(1.0, theme.divider), egui::StrokeKind::Inside);
                    let max_c = top.compliance_history.iter().copied().fold(1e-9_f64, f64::max);
                    let min_c = top.compliance_history.iter().copied().fold(max_c, f64::min) * 0.9;
                    let span = (max_c - min_c).max(1e-9);
                    let n = top.compliance_history.len();
                    let pts: Vec<Pos2> = top
                        .compliance_history
                        .iter()
                        .enumerate()
                        .map(|(i, &c)| {
                            let fx = i as f32 / (n - 1) as f32;
                            let fy = ((c - min_c) / span) as f32;
                            Pos2::new(
                                rect.left() + 8.0 + fx * (rect.width() - 16.0),
                                rect.bottom() - 8.0 - fy * (rect.height() - 20.0),
                            )
                        })
                        .collect();
                    p.add(egui::Shape::line(pts, Stroke::new(2.0, TEAL)));
                    p.text(
                        Pos2::new(rect.left() + 8.0, rect.top() + 5.0),
                        Align2::LEFT_TOP,
                        format!("Compliance {:.1} → {:.1}", top.initial_compliance, top.final_compliance),
                        FontId::monospace(9.2),
                        theme.text,
                    );
                }
            }
        }

        theme.metric_frame().show(ui, |ui| {
            ui.label(RichText::new(&self.eng.fea.last_summary).size(10.0).color(theme.muted));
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
    /// - 4-View HLR Technical Blueprint Viewer
    /// - 2D Sheet Metal Flat Pattern & Concave Nesting Viewer
    /// - GD&T Monte-Carlo Tolerance Distribution Histogram
    pub fn show_engineering_windows(&mut self, ctx: &egui::Context) {
        let theme = self.theme();
        self.show_formula_sheet_window(ctx, &theme);
        self.show_design_table_window(ctx, &theme);
        self.show_hlr_blueprint_window(ctx, &theme);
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
                        // Smooth 24-band scientific Turbo or Thermal color gradient bar
                        let (bar_rect, _) = ui.allocate_exact_size(Vec2::new(192.0, 14.0), Sense::hover());
                        let p = ui.painter();
                        let bands = 24usize;
                        let bw = bar_rect.width() / bands as f32;
                        for i in 0..bands {
                            let t = (i as f64 + 0.5) / bands as f64;
                            let rgba = if info.is_thermal {
                                thermal_rgba(t, 1.0)
                            } else if info.is_safety_factor {
                                safety_factor_rgba(t, 1.0)
                            } else {
                                turbo_rgba(t, 1.0)
                            };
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

    fn show_hlr_blueprint_window(&mut self, ctx: &egui::Context, theme: &StudioTheme) {
        if !self.eng.drawing.preview_open || self.eng.drawing.views.is_empty() {
            return;
        }
        self.eng.drawing.sync_units(self.eng.unit);
        let mut open = self.eng.drawing.preview_open;
        let show_hidden = self.eng.drawing.show_hidden;
        let title = self.eng.drawing.annotations.title_block.part_name.clone();
        let std_code = self.eng.drawing.annotations.title_block.standard.short_code();
        let views = self.eng.drawing.views.clone();
        let mut ann = self.eng.drawing.annotations.clone();
        let mut dim_tool_active = self.eng.drawing.dim_tool_active;
        let mut dim_pick_first = self.eng.drawing.dim_pick_first;
        let active_unit = self.eng.unit;
        let u_scale = active_unit.factor();
        let u_lbl = active_unit.suffix();
        let mut view_cam = self.eng.drawing.view;
        let mut do_svg = false;
        let mut do_dxf = false;
        let mut clear_dims = false;
        let mut pending_new_dim: Option<(usize, DVec2, DVec2)> = None;

        if dim_tool_active && ctx.input(|i| i.key_pressed(egui::Key::Escape)) {
            if dim_pick_first.is_some() {
                dim_pick_first = None;
            } else {
                dim_tool_active = false;
            }
        }

        egui::Window::new(format!("2D Production Blueprint — {title} ({std_code})"))
            .open(&mut open)
            .resizable(true)
            .default_pos(Pos2::new(288.0, crate::ribbon::TOP_CHROME_H + 14.0))
            .default_size(Vec2::new(780.0, 560.0))
            .show(ctx, |ui| {
                ui.horizontal_wrapped(|ui| {
                    if soft_button(ui, "Export .SVG", GOLD).clicked() {
                        do_svg = true;
                    }
                    if soft_button(ui, "Export .DXF", TEAL).clicked() {
                        do_dxf = true;
                    }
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
                    ui.separator();
                    if toggle_button(
                        ui,
                        theme,
                        if dim_tool_active { "2D Dim: ON" } else { "2D Dim Tool" },
                        dim_tool_active,
                        GOLD,
                    )
                    .on_hover_text("Click 2 snapped endpoints inside any view to place a linear dimension")
                    .clicked()
                    {
                        dim_tool_active = !dim_tool_active;
                        if !dim_tool_active {
                            dim_pick_first = None;
                        }
                    }
                    ui.checkbox(&mut ann.show_border, "Border");
                    ui.checkbox(&mut ann.show_auto_dims, "Auto Dims");
                    ui.checkbox(&mut ann.show_center_marks, "Centers");
                    if !ann.user_dims.is_empty()
                        && ui.small_button(format!("Clear Dims ({})", ann.user_dims.len())).clicked()
                    {
                        clear_dims = true;
                    }
                });

                let avail = (ui.available_size() - Vec2::new(0.0, 20.0)).max(Vec2::new(360.0, 260.0));
                let (rect, resp) = ui.allocate_exact_size(avail, Sense::click_and_drag());
                if resp.double_clicked() && !dim_tool_active {
                    view_cam.reset();
                }
                let pan_drag = if dim_tool_active {
                    resp.dragged_by(egui::PointerButton::Middle)
                        || resp.dragged_by(egui::PointerButton::Secondary)
                } else {
                    resp.dragged()
                };
                if pan_drag {
                    let d = resp.drag_delta();
                    view_cam.pan_by(d.x, d.y);
                }
                if dim_tool_active && resp.secondary_clicked() {
                    dim_pick_first = None;
                }

                let p = ui.painter_at(rect);
                let paper = match theme.mode {
                    ThemeMode::Dark => Color32::from_rgb(18, 22, 30),
                    ThemeMode::Light => Color32::from_rgb(252, 253, 255),
                };
                let ink = match theme.mode {
                    ThemeMode::Dark => Color32::from_rgb(206, 216, 232),
                    ThemeMode::Light => Color32::from_rgb(15, 23, 42),
                };
                p.rect(rect, CornerRadius::same(4), paper, Stroke::new(1.2, theme.border), egui::StrokeKind::Inside);

                // Sheet border & bottom-right Title Block layout
                let views_rect = if ann.show_border {
                    let outer = rect.shrink(4.0);
                    let inner = rect.shrink(14.0);
                    paint_sheet_border(&p, outer, inner, ink, theme.muted);
                    let tb_w = (inner.width() * 0.44).clamp(240.0, 340.0).min(inner.width() - 8.0);
                    let tb_h = (inner.height() * 0.19).clamp(68.0, 88.0).min(inner.height() * 0.35);
                    let tb_rect = Rect::from_min_max(
                        Pos2::new(inner.right() - tb_w, inner.bottom() - tb_h),
                        inner.max,
                    );
                    paint_title_block(&p, tb_rect, &ann, theme, ink);
                    Rect::from_min_max(
                        inner.min,
                        Pos2::new(inner.right(), (inner.bottom() - tb_h - 4.0).max(inner.top() + 80.0)),
                    )
                } else {
                    rect.shrink(4.0)
                };

                let has_aux = ann.section_view.is_some() || ann.detail_view.is_some();
                let main_w = if has_aux {
                    views_rect.width() * 0.72
                } else {
                    views_rect.width()
                };
                let main_rect = Rect::from_min_size(views_rect.min, Vec2::new(main_w, views_rect.height()));
                let aux_rect = Rect::from_min_max(
                    Pos2::new(main_rect.right(), views_rect.top()),
                    views_rect.max,
                );

                let hw = main_rect.width() * 0.5;
                let hh = main_rect.height() * 0.5;
                let cells = [
                    Rect::from_min_size(main_rect.min, Vec2::new(hw, hh)),
                    Rect::from_min_size(Pos2::new(main_rect.left() + hw, main_rect.top()), Vec2::new(hw, hh)),
                    Rect::from_min_size(Pos2::new(main_rect.left(), main_rect.top() + hh), Vec2::new(hw, hh)),
                    Rect::from_min_size(Pos2::new(main_rect.left() + hw, main_rect.top() + hh), Vec2::new(hw, hh)),
                ];
                let hover_pos = resp.hover_pos();
                if resp.hovered() {
                    let scroll_y = ctx.input(|i| i.smooth_scroll_delta.y);
                    if scroll_y.abs() > 0.1 {
                        let pivot = hover_pos
                            .and_then(|hp| {
                                cells
                                    .iter()
                                    .find(|c| c.contains(hp))
                                    .map(|c| [hp.x - c.center().x, hp.y - c.center().y])
                            })
                            .unwrap_or([0.0, 0.0]);
                        let factor = (1.0 + scroll_y * 0.0025).clamp(0.75, 1.35);
                        view_cam.zoom_by(factor, pivot);
                    }
                }

                let labels = ["TOP", "FRONT", "RIGHT", "ISOMETRIC"];
                let mut cursor_info: Option<(&str, HlrViewHover)> = None;
                let clicked_pos = if dim_tool_active && resp.clicked_by(egui::PointerButton::Primary) {
                    resp.interact_pointer_pos()
                } else {
                    None
                };

                for (i, cell) in cells.iter().enumerate() {
                    p.rect_stroke(*cell, CornerRadius::ZERO, Stroke::new(0.7, theme.divider), egui::StrokeKind::Inside);
                    if let Some(view) = views.get(i) {
                        let cell_painter = ui.painter_at(cell.shrink(1.0));
                        let cell_hover = hover_pos.filter(|hp| cell.contains(*hp));
                        let pick_here = dim_pick_first.and_then(|(vi, pt)| (vi == i).then_some(pt));
                        let hover_res = paint_hlr_view(
                            &cell_painter,
                            cell.shrink(18.0),
                            i,
                            view,
                            &ann,
                            show_hidden,
                            dim_tool_active,
                            pick_here,
                            u_scale,
                            u_lbl,
                            paper,
                            theme,
                            view_cam,
                            cell_hover,
                        );
                        if let Some(hr) = hover_res {
                            cursor_info = Some((labels[i], hr));
                            if clicked_pos.is_some_and(|cp| cell.contains(cp)) {
                                let picked = hr.snapped_pt;
                                match dim_pick_first {
                                    Some((vi, p1)) if vi == i => {
                                        if (picked - p1).length() > 1e-5 {
                                            pending_new_dim = Some((i, p1, picked));
                                        }
                                        dim_pick_first = None;
                                    }
                                    _ => {
                                        dim_pick_first = Some((i, picked));
                                    }
                                }
                            }
                        }
                    }
                    p.text(
                        Pos2::new(cell.left() + 7.0, cell.top() + 5.0),
                        Align2::LEFT_TOP,
                        labels[i],
                        FontId::monospace(9.8),
                        theme.accent,
                    );
                }

                // Auxiliary right-hand strip: Hatched Section View A-A & Magnified Circular Detail View B
                if has_aux {
                    let both = ann.section_view.is_some() && ann.detail_view.is_some();
                    let slot_h = if both { aux_rect.height() * 0.5 } else { aux_rect.height() };
                    let mut sy = aux_rect.top();
                    if let Some(sec) = &ann.section_view {
                        let srect = Rect::from_min_size(Pos2::new(aux_rect.left(), sy), Vec2::new(aux_rect.width(), slot_h));
                        p.rect_stroke(srect, CornerRadius::ZERO, Stroke::new(0.8, theme.divider), egui::StrokeKind::Inside);
                        let sp = ui.painter_at(srect.shrink(1.0));
                        paint_section_view_2d(&sp, srect.shrink(18.0), sec, theme);
                        p.text(
                            Pos2::new(srect.left() + 7.0, srect.top() + 5.0),
                            Align2::LEFT_TOP,
                            &sec.label,
                            FontId::monospace(9.8),
                            RED,
                        );
                        sy += slot_h;
                    }
                    if let Some(det) = &ann.detail_view {
                        let drect = Rect::from_min_size(Pos2::new(aux_rect.left(), sy), Vec2::new(aux_rect.width(), slot_h));
                        p.rect_stroke(drect, CornerRadius::ZERO, Stroke::new(0.8, theme.divider), egui::StrokeKind::Inside);
                        let dp = ui.painter_at(drect.shrink(1.0));
                        paint_detail_view_2d(&dp, drect.shrink(14.0), det, show_hidden, paper, theme);
                        p.text(
                            Pos2::new(drect.left() + 7.0, drect.top() + 5.0),
                            Align2::LEFT_TOP,
                            &det.label,
                            FontId::monospace(9.8),
                            VIOLET,
                        );
                    }
                }

                // Bottom live 2D cursor coordinate & tool status strip
                ui.horizontal(|ui| {
                    if let Some((vname, hr)) = cursor_info {
                        let snap_tag = if dim_tool_active && hr.is_snapped {
                            " · SNAP ●"
                        } else if dim_tool_active {
                            " · DIM TOOL"
                        } else {
                            ""
                        };
                        ui.label(
                            RichText::new(format!(
                                "{vname}  ·  U: {:+.3} {u_lbl}   V: {:+.3} {u_lbl}   ·  Zoom {:.0}%{snap_tag}",
                                hr.snapped_pt.x * u_scale,
                                hr.snapped_pt.y * u_scale,
                                view_cam.zoom * 100.0
                            ))
                            .monospace()
                            .size(9.8)
                            .color(if hr.is_snapped && dim_tool_active { GREEN } else { TEAL }),
                        );
                    } else if dim_tool_active {
                        ui.label(
                            RichText::new(if dim_pick_first.is_some() {
                                "2D Dim Tool: Pick 2nd endpoint in same view (Right-Click / Esc to cancel)"
                            } else {
                                "2D Dim Tool: Click 1st endpoint in any view (green snap ring)"
                            })
                            .monospace()
                            .size(9.6)
                            .color(theme.readable_accent(GOLD)),
                        );
                    } else {
                        ui.label(
                            RichText::new(format!(
                                "Hover any quadrant for 2D coordinates ({u_lbl})  ·  Scroll=Zoom · Drag=Pan · Zoom {:.0}%",
                                view_cam.zoom * 100.0
                            ))
                            .monospace()
                            .size(9.6)
                            .color(theme.muted),
                        );
                    }
                });
            });

        self.eng.drawing.view = view_cam;
        self.eng.drawing.preview_open = open;
        self.eng.drawing.annotations.show_border = ann.show_border;
        self.eng.drawing.annotations.show_auto_dims = ann.show_auto_dims;
        self.eng.drawing.annotations.show_center_marks = ann.show_center_marks;
        self.eng.drawing.dim_tool_active = dim_tool_active;
        self.eng.drawing.dim_pick_first = dim_pick_first;
        if clear_dims {
            self.eng.drawing.clear_user_dims();
        }
        if let Some((vi, p1, p2)) = pending_new_dim
            && let Some(lbl) = self.eng.drawing.add_user_dim(vi, p1, p2, active_unit)
        {
            self.set_toast(format!("Placed 2D dimension: {lbl}"), false);
        }
        if do_svg {
            self.export_hlr_dialog(false);
        }
        if do_dxf {
            self.export_hlr_dialog(true);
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

#[derive(Clone, Copy)]
struct HlrViewHover {
    snapped_pt: DVec2,
    is_snapped: bool,
}

fn paint_sheet_border(
    p: &egui::Painter,
    outer: Rect,
    inner: Rect,
    ink: Color32,
    muted: Color32,
) {
    p.rect_stroke(outer, CornerRadius::ZERO, Stroke::new(0.8, muted), egui::StrokeKind::Inside);
    p.rect_stroke(inner, CornerRadius::ZERO, Stroke::new(1.5, ink), egui::StrokeKind::Inside);
    for k in 1..6 {
        let x = inner.left() + inner.width() * (k as f32) / 6.0;
        p.line_segment([Pos2::new(x, outer.top()), Pos2::new(x, inner.top())], Stroke::new(0.7, muted));
        p.line_segment([Pos2::new(x, inner.bottom()), Pos2::new(x, outer.bottom())], Stroke::new(0.7, muted));
    }
    for k in 0..6 {
        let x = inner.left() + inner.width() * (k as f32 + 0.5) / 6.0;
        p.text(
            Pos2::new(x, 0.5 * (outer.top() + inner.top())),
            Align2::CENTER_CENTER,
            format!("{}", k + 1),
            FontId::monospace(7.5),
            muted,
        );
    }
    for k in 0..4 {
        let y = inner.top() + inner.height() * (k as f32 + 0.5) / 4.0;
        let ch = (b'A' + k as u8) as char;
        p.text(
            Pos2::new(0.5 * (outer.left() + inner.left()), y),
            Align2::CENTER_CENTER,
            ch.to_string(),
            FontId::monospace(7.5),
            muted,
        );
    }
}

fn paint_title_block(
    p: &egui::Painter,
    tb_rect: Rect,
    ann: &DrawingAnnotations,
    theme: &StudioTheme,
    ink: Color32,
) {
    let tb = &ann.title_block;
    let bg = match theme.mode {
        ThemeMode::Dark => Color32::from_rgb(24, 30, 42),
        ThemeMode::Light => Color32::from_rgb(244, 247, 251),
    };
    p.rect(tb_rect, CornerRadius::ZERO, bg, Stroke::new(1.3, ink), egui::StrokeKind::Inside);
    let r1 = tb_rect.top() + tb_rect.height() * 0.36;
    let r2 = tb_rect.top() + tb_rect.height() * 0.68;
    let c1 = tb_rect.left() + tb_rect.width() * 0.56;
    let c2 = tb_rect.left() + tb_rect.width() * 0.78;
    let grid = Stroke::new(0.85, ink);
    p.line_segment([Pos2::new(tb_rect.left(), r1), Pos2::new(tb_rect.right(), r1)], grid);
    p.line_segment([Pos2::new(tb_rect.left(), r2), Pos2::new(tb_rect.right(), r2)], grid);
    p.line_segment([Pos2::new(c1, tb_rect.top()), Pos2::new(c1, tb_rect.bottom())], grid);
    p.line_segment([Pos2::new(c2, r1), Pos2::new(c2, tb_rect.bottom())], grid);

    let lbl_font = FontId::monospace(7.2);
    let val_font = FontId::monospace(9.2);
    let hdr_font = FontId::proportional(10.8);

    // Row 0: Part Name | Dwg No. & Standard
    p.text(Pos2::new(tb_rect.left() + 5.0, tb_rect.top() + 2.0), Align2::LEFT_TOP, "PART NAME", lbl_font.clone(), theme.muted);
    p.text(Pos2::new(tb_rect.left() + 5.0, tb_rect.top() + 11.5), Align2::LEFT_TOP, &tb.part_name, hdr_font, ink);
    p.text(Pos2::new(c1 + 5.0, tb_rect.top() + 2.0), Align2::LEFT_TOP, "DWG NO. / STD", lbl_font.clone(), theme.muted);
    p.text(
        Pos2::new(c1 + 5.0, tb_rect.top() + 12.0),
        Align2::LEFT_TOP,
        format!("{} · {}", tb.part_number, tb.standard.short_code()),
        val_font.clone(),
        ink,
    );

    // Row 1: Material | Mass | Scale
    p.text(Pos2::new(tb_rect.left() + 5.0, r1 + 2.0), Align2::LEFT_TOP, "MATERIAL", lbl_font.clone(), theme.muted);
    p.text(Pos2::new(tb_rect.left() + 5.0, r1 + 11.0), Align2::LEFT_TOP, &tb.material, val_font.clone(), ink);
    p.text(Pos2::new(c1 + 5.0, r1 + 2.0), Align2::LEFT_TOP, "MASS", lbl_font.clone(), theme.muted);
    p.text(Pos2::new(c1 + 5.0, r1 + 11.0), Align2::LEFT_TOP, &tb.mass_label, val_font.clone(), ink);
    p.text(Pos2::new(c2 + 5.0, r1 + 2.0), Align2::LEFT_TOP, "SCALE", lbl_font.clone(), theme.muted);
    p.text(Pos2::new(c2 + 5.0, r1 + 11.0), Align2::LEFT_TOP, &tb.scale_label, val_font.clone(), ink);

    // Row 2: Drawn By + Third-Angle Projection Symbol | Units | Rev
    p.text(Pos2::new(tb_rect.left() + 5.0, r2 + 2.0), Align2::LEFT_TOP, "DRAWN BY", lbl_font.clone(), theme.muted);
    p.text(Pos2::new(tb_rect.left() + 5.0, r2 + 11.0), Align2::LEFT_TOP, &tb.drawn_by, val_font.clone(), ink);
    // Third-Angle Projection symbol (truncated cone + concentric circles)
    let sym_cy = 0.5 * (r2 + tb_rect.bottom()) + 1.0;
    let cone_x = c1 - 32.0;
    let circ_x = c1 - 12.0;
    let sym_s = Stroke::new(0.95, ink);
    p.add(Shape::closed_line(
        vec![
            Pos2::new(cone_x - 6.0, sym_cy - 3.2),
            Pos2::new(cone_x + 6.0, sym_cy - 5.6),
            Pos2::new(cone_x + 6.0, sym_cy + 5.6),
            Pos2::new(cone_x - 6.0, sym_cy + 3.2),
        ],
        sym_s,
    ));
    p.circle_stroke(Pos2::new(circ_x, sym_cy), 5.6, sym_s);
    p.circle_stroke(Pos2::new(circ_x, sym_cy), 3.0, sym_s);
    draw_dashdot_line(p, Pos2::new(cone_x - 8.5, sym_cy), Pos2::new(circ_x + 8.0, sym_cy), Stroke::new(0.65, theme.muted));
    draw_dashdot_line(p, Pos2::new(circ_x, sym_cy - 7.5), Pos2::new(circ_x, sym_cy + 7.5), Stroke::new(0.65, theme.muted));

    p.text(Pos2::new(c1 + 5.0, r2 + 2.0), Align2::LEFT_TOP, "UNITS", lbl_font.clone(), theme.muted);
    p.text(Pos2::new(c1 + 5.0, r2 + 11.0), Align2::LEFT_TOP, &tb.units_label, val_font.clone(), ink);
    p.text(Pos2::new(c2 + 5.0, r2 + 2.0), Align2::LEFT_TOP, "REV", lbl_font, theme.muted);
    p.text(Pos2::new(c2 + 5.0, r2 + 11.0), Align2::LEFT_TOP, &tb.rev, val_font, theme.accent);
}

fn paint_arrowhead(p: &egui::Painter, tip: Pos2, dir_from_tip: Vec2, color: Color32) {
    let len = dir_from_tip.length();
    if len < 1e-4 {
        return;
    }
    let u = dir_from_tip / len;
    let perp = Vec2::new(-u.y, u.x);
    let ah = 6.5;
    let aw = 2.4;
    let base = tip + u * ah;
    p.add(Shape::convex_polygon(
        vec![tip, base + perp * aw, base - perp * aw],
        color,
        Stroke::NONE,
    ));
}

#[allow(clippy::too_many_arguments)]
fn paint_linear_dim_2d(
    p: &egui::Painter,
    map: &impl Fn(DVec2) -> Pos2,
    dim: &LinearDim2D,
    color: Color32,
    paper: Color32,
) {
    let (e1, e2, da, db, tp) = layout_linear_dim(dim.p1, dim.p2, dim.offset);
    let s_p1 = map(dim.p1);
    let s_p2 = map(dim.p2);
    let s_e1 = map(e1);
    let s_e2 = map(e2);
    let s_a = map(da);
    let s_b = map(db);
    let s_t = map(tp);

    let ext_stroke = Stroke::new(0.85, color.gamma_multiply(0.8));
    let dim_stroke = Stroke::new(1.15, color);
    p.line_segment([s_p1, s_e1], ext_stroke);
    p.line_segment([s_p2, s_e2], ext_stroke);
    p.line_segment([s_a, s_b], dim_stroke);
    paint_arrowhead(p, s_a, s_b - s_a, color);
    paint_arrowhead(p, s_b, s_a - s_b, color);

    let font = FontId::monospace(9.4);
    let galley = p.layout_no_wrap(dim.label.clone(), font, color);
    let bg_rect = Rect::from_center_size(s_t, galley.size() + Vec2::new(6.0, 2.0));
    p.rect_filled(bg_rect, CornerRadius::same(2), paper.gamma_multiply(0.92));
    p.galley(bg_rect.min + Vec2::new(3.0, 1.0), galley, color);
}

#[allow(clippy::too_many_arguments)]
fn paint_hlr_view(
    p: &egui::Painter,
    rect: Rect,
    view_idx: usize,
    view: &HlrDrawing,
    ann: &DrawingAnnotations,
    show_hidden: bool,
    dim_tool_active: bool,
    dim_pick_first: Option<DVec2>,
    u_scale: f64,
    u_lbl: &str,
    paper: Color32,
    theme: &StudioTheme,
    cam: Canvas2DView,
    hover_pos: Option<Pos2>,
) -> Option<HlrViewHover> {
    if view.segments.is_empty() {
        return None;
    }
    let mut min_x = f64::INFINITY;
    let mut max_x = f64::NEG_INFINITY;
    let mut min_y = f64::INFINITY;
    let mut max_y = f64::NEG_INFINITY;
    for s in &view.segments {
        for pt in [s.start, s.end] {
            min_x = min_x.min(pt.x);
            max_x = max_x.max(pt.x);
            min_y = min_y.min(pt.y);
            max_y = max_y.max(pt.y);
        }
    }
    let span_x = (max_x - min_x).max(1e-4);
    let span_y = (max_y - min_y).max(1e-4);
    let fit_ratio = if ann.show_auto_dims || !ann.user_dims.is_empty() {
        0.74
    } else {
        0.90
    };
    let scale = ((rect.width() as f64) / span_x)
        .min((rect.height() as f64) / span_y)
        * fit_ratio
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

    // 1. Visible & Hidden HLR Edges
    for s in &view.segments {
        if s.visibility == EdgeVisibility::Hidden && !show_hidden {
            continue;
        }
        let a = map(s.start);
        let b = map(s.end);
        match s.visibility {
            EdgeVisibility::Visible => {
                let col = if s.kind == EdgeKind::Silhouette { TEAL } else { theme.text };
                p.line_segment([a, b], Stroke::new(1.5, col));
            }
            EdgeVisibility::Hidden => {
                draw_dashed_line(p, a, b, 5.0, 4.0, Stroke::new(1.0, theme.muted));
            }
        }
    }

    // 2. Circular Center Marks (`+` + extended crimson dash-dot centerlines)
    if ann.show_center_marks {
        let cm_stroke = Stroke::new(0.95, RED);
        for cm in ann
            .center_marks
            .iter()
            .filter(|m: &&CenterMark2D| m.view_idx == view_idx)
        {
            let arm = (cm.radius * 1.25).max(0.25);
            let h0 = map(cm.center - DVec2::new(arm, 0.0));
            let h1 = map(cm.center + DVec2::new(arm, 0.0));
            let v0 = map(cm.center - DVec2::new(0.0, arm));
            let v1 = map(cm.center + DVec2::new(0.0, arm));
            draw_dashdot_line(p, h0, h1, cm_stroke);
            draw_dashdot_line(p, v0, v1, cm_stroke);
            let c = map(cm.center);
            p.circle_stroke(c, 2.2, Stroke::new(1.0, RED));
        }
    }

    // 3. Automatic Overall Dimensions + User Placed Dimensions
    let auto_col = match theme.mode {
        ThemeMode::Dark => Color32::from_rgb(56, 189, 248),
        ThemeMode::Light => Color32::from_rgb(3, 105, 161),
    };
    if ann.show_auto_dims {
        for dim in ann.auto_dims.iter().filter(|d| d.view_idx == view_idx) {
            paint_linear_dim_2d(p, &map, dim, auto_col, paper);
        }
    }
    for dim in ann.user_dims.iter().filter(|d| d.view_idx == view_idx) {
        paint_linear_dim_2d(p, &map, dim, GOLD, paper);
    }

    // 3b. Diameter / Radius (`Ø` / `R`) leader callouts
    if ann.show_radial_dims {
        for rd in ann.radial_dims.iter().filter(|r| r.view_idx == view_idx) {
            let dir = DVec2::new(rd.angle_rad.cos(), rd.angle_rad.sin());
            let s_rim = map(rd.center + dir * rd.radius);
            let s_elb = map(rd.center + dir * (rd.radius * 1.45 + 0.35));
            let shelf_dx = if dir.x >= 0.0 { 22.0 } else { -22.0 };
            let s_end = Pos2::new(s_elb.x + shelf_dx, s_elb.y);
            p.line_segment([s_rim, s_elb], Stroke::new(1.0, TEAL));
            p.line_segment([s_elb, s_end], Stroke::new(1.0, TEAL));
            paint_arrowhead(p, s_rim, s_elb - s_rim, TEAL);
            let galley = p.layout_no_wrap(rd.label.clone(), FontId::monospace(9.2), TEAL);
            let tx = if dir.x >= 0.0 { s_end.x + 2.0 } else { s_end.x - galley.size().x - 2.0 };
            let bg = Rect::from_min_size(Pos2::new(tx - 2.0, s_end.y - galley.size().y * 0.5 - 1.0), galley.size() + Vec2::new(4.0, 2.0));
            p.rect_filled(bg, CornerRadius::same(2), paper.gamma_multiply(0.92));
            p.galley(Pos2::new(tx, s_end.y - galley.size().y * 0.5), galley, TEAL);
        }
    }

    // 3c. ASME Y14.5 GD&T Feature Control Frames & Surface Finish Callouts
    if ann.show_gdt_callouts {
        let fcf_col = match theme.mode {
            ThemeMode::Dark => Color32::from_rgb(165, 180, 252),
            ThemeMode::Light => Color32::from_rgb(67, 56, 202),
        };
        let fcf_bg = match theme.mode {
            ThemeMode::Dark => Color32::from_rgb(30, 32, 54),
            ThemeMode::Light => Color32::from_rgb(238, 242, 255),
        };
        for gdt in ann.gdt_callouts.iter().filter(|g| g.view_idx == view_idx) {
            let sa = map(gdt.anchor);
            let se = map(gdt.leader_elbow);
            p.line_segment([sa, se], Stroke::new(1.0, fcf_col));
            paint_arrowhead(p, sa, se - sa, fcf_col);
            let txt = gdt.display_text();
            let galley = p.layout_no_wrap(txt, FontId::monospace(8.8), fcf_col);
            let bw = galley.size().x + 10.0;
            let bh = galley.size().y + 5.0;
            let bx = if se.x >= sa.x { se.x } else { se.x - bw };
            let box_r = Rect::from_min_size(Pos2::new(bx, se.y - bh * 0.5), Vec2::new(bw, bh));
            p.rect(box_r, CornerRadius::same(2), fcf_bg, Stroke::new(1.0, fcf_col), egui::StrokeKind::Inside);
            p.galley(box_r.min + Vec2::new(5.0, 2.5), galley, fcf_col);
        }
    }

    // 3d. Section Cut Plane Line (`A — · · — A`) on Parent View
    if let Some(sec) = &ann.section_view
        && sec.parent_view_idx == view_idx
    {
        let a = map(sec.cut_line_a);
        let b = map(sec.cut_line_b);
        draw_dashdot_line(p, a, b, Stroke::new(1.6, RED));
        p.circle_filled(a, 2.8, RED);
        p.circle_filled(b, 2.8, RED);
        p.text(Pos2::new(a.x - 4.0, a.y - 4.0), Align2::RIGHT_BOTTOM, &sec.cut_letter, FontId::monospace(10.5), RED);
        p.text(Pos2::new(b.x + 4.0, b.y - 4.0), Align2::LEFT_BOTTOM, &sec.cut_letter, FontId::monospace(10.5), RED);
    }

    // 3e. Detail Callout Ring (`B`) on Parent View
    if let Some(det) = &ann.detail_view
        && det.parent_view_idx == view_idx
    {
        let dc = map(det.center);
        let dr = ((det.radius * scale) as f32).max(6.0);
        p.circle_stroke(dc, dr, Stroke::new(1.3, VIOLET));
        p.text(
            Pos2::new(dc.x + dr * 0.78 + 3.0, dc.y - dr * 0.78),
            Align2::LEFT_BOTTOM,
            &det.call_letter,
            FontId::monospace(10.5),
            VIOLET,
        );
    }

    // 4. Interactive 2D Dimension Tool endpoint snapping + live golden rubber-band preview
    if let Some(p1) = dim_pick_first {
        let s1 = map(p1);
        p.circle_filled(s1, 3.6, GOLD);
        p.circle_stroke(s1, 6.0, Stroke::new(1.4, GOLD));
    }

    hover_pos.map(|hp| {
        let raw_pt = DVec2::new(
            cx + f64::from(hp.x - origin.x) / scale.max(1e-6),
            cy - f64::from(hp.y - origin.y) / scale.max(1e-6),
        );
        let mut best_pt = raw_pt;
        let mut best_px = 14.0_f32;
        let mut snapped = false;
        if dim_tool_active {
            for s in &view.segments {
                if s.visibility == EdgeVisibility::Hidden && !show_hidden {
                    continue;
                }
                for cand in [s.start, s.end] {
                    let sp = map(cand);
                    let d = sp.distance(hp);
                    if d < best_px {
                        best_px = d;
                        best_pt = cand;
                        snapped = true;
                    }
                }
            }
            if ann.show_center_marks {
                for cm in ann.center_marks.iter().filter(|m| m.view_idx == view_idx) {
                    let sp = map(cm.center);
                    let d = sp.distance(hp);
                    if d < best_px {
                        best_px = d;
                        best_pt = cm.center;
                        snapped = true;
                    }
                }
            }
            if snapped {
                let sp = map(best_pt);
                p.circle_stroke(sp, 5.5, Stroke::new(1.6, GREEN));
                p.circle_filled(sp, 2.2, GREEN);
            }
            if let Some(p1) = dim_pick_first {
                let dist = (best_pt - p1).length();
                if dist > 1e-5 {
                    let span = span_x.max(span_y).max(1.0);
                    let dir = (best_pt - p1) / dist;
                    let n = DVec2::new(-dir.y, dir.x);
                    let mid = (p1 + best_pt) * 0.5;
                    let vcenter = DVec2::new(cx, cy);
                    let sign = if (mid - vcenter).dot(n) >= 0.0 { 1.0 } else { -1.0 };
                    let preview_dim = LinearDim2D {
                        view_idx,
                        p1,
                        p2: best_pt,
                        offset: span * 0.13 * sign,
                        label: format!("{:.2} {u_lbl}", dist * u_scale),
                        is_auto: false,
                    };
                    paint_linear_dim_2d(p, &map, &preview_dim, GOLD, paper);
                }
            }
        }
        HlrViewHover {
            snapped_pt: best_pt,
            is_snapped: snapped,
        }
    })
}

fn paint_section_view_2d(
    p: &egui::Painter,
    rect: Rect,
    sec: &SectionView2D,
    theme: &StudioTheme,
) {
    let dx = (sec.bounds_max.x - sec.bounds_min.x).max(1e-4);
    let dy = (sec.bounds_max.y - sec.bounds_min.y).max(1e-4);
    let scale = ((rect.width() as f64) / dx).min((rect.height() as f64) / dy) * 0.84;
    let cx = 0.5 * (sec.bounds_min.x + sec.bounds_max.x);
    let cy = 0.5 * (sec.bounds_min.y + sec.bounds_max.y);
    let origin = rect.center();
    let map = |pt: DVec2| {
        Pos2::new(
            origin.x + ((pt.x - cx) * scale) as f32,
            origin.y - ((pt.y - cy) * scale) as f32,
        )
    };
    let hatch_stroke = Stroke::new(0.85, theme.muted);
    for &[a, b] in &sec.hatch_segments {
        p.line_segment([map(a), map(b)], hatch_stroke);
    }
    let out_stroke = Stroke::new(1.7, theme.text);
    for &[a, b] in &sec.outline_segments {
        p.line_segment([map(a), map(b)], out_stroke);
    }
}

fn paint_detail_view_2d(
    p: &egui::Painter,
    rect: Rect,
    det: &DetailView2D,
    show_hidden: bool,
    paper: Color32,
    theme: &StudioTheme,
) {
    let center = Pos2::new(rect.center().x, rect.center().y + 4.0);
    let disp_r = (rect.width().min(rect.height()) * 0.42).max(18.0);
    let scale = f64::from(disp_r) / det.radius.max(1e-4);
    p.circle_filled(center, disp_r, paper);
    p.circle_stroke(center, disp_r, Stroke::new(1.3, VIOLET));
    let map = |pt: DVec2| {
        Pos2::new(
            center.x + (pt.x * scale) as f32,
            center.y - (pt.y * scale) as f32,
        )
    };
    for s in &det.clipped_segments {
        if s.visibility == EdgeVisibility::Hidden && !show_hidden {
            continue;
        }
        let a = map(s.start);
        let b = map(s.end);
        match s.visibility {
            EdgeVisibility::Visible => {
                let col = if s.kind == EdgeKind::Silhouette { TEAL } else { theme.text };
                p.line_segment([a, b], Stroke::new(1.6, col));
            }
            EdgeVisibility::Hidden => {
                draw_dashed_line(p, a, b, 5.0, 4.0, Stroke::new(1.0, theme.muted));
            }
        }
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

fn draw_dashdot_line(p: &egui::Painter, a: Pos2, b: Pos2, stroke: Stroke) {
    let delta = b - a;
    let len = delta.length();
    if len < 0.5 {
        return;
    }
    let dir = delta / len;
    let pattern = [(8.0_f32, true), (3.0, false), (2.0, true), (3.0, false)];
    let mut t = 0.0;
    let mut pi = 0;
    while t < len {
        let (seg, draw) = pattern[pi % pattern.len()];
        let t1 = (t + seg).min(len);
        if draw {
            p.line_segment([a + dir * t, a + dir * t1], stroke);
        }
        t = t1;
        pi += 1;
    }
}
