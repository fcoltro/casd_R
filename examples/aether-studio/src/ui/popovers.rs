//! The windows at the top right, and the menu of shading modes.

use eframe::egui::{self, Align2, Color32, RichText, Stroke, Vec2};
use kernel_math::DVec3;

use crate::app::state::{StudioApp, TopPopover};
use crate::selection::gizmo_pick::GizmoMode;
use crate::ui::controls::{button_row, switch};
use crate::ui::icons::simple::{CadIcon, icon_label_button};
use crate::ui::navigator::{NavAction, show_view_navigator};
use crate::ui::pie::{PieItem, show_radial_pie_menu};
use crate::ui::ribbon::tabs::{HISTORY_BAR_H, TOP_CHROME_H};
use crate::ui::theme::font;
use crate::ui::theme::{ORANGE, card_header_band, hairline, section_header, toggle_button};

impl StudioApp {
    pub fn show_top_right_rig(&mut self, ctx: &egui::Context) {
        let theme = self.theme();
        let top_y = TOP_CHROME_H + 8.0;
        egui::Area::new(egui::Id::unique("aether_view_rig"))
            .anchor(Align2::RIGHT_TOP, Vec2::new(-12.0, top_y))
            .show(ctx, |ui| {
                theme.panel_frame(5).show(ui, |ui| {
                    match show_view_navigator(ui, &mut self.cam, self.nav_mode, &theme) {
                        NavAction::None => {}
                        NavAction::HomeIso => {
                            self.cam.snap_view_animated("iso");
                            self.cam.frame_scene_animated(&self.doc, &self.selected_ids);
                        }
                        NavAction::TurnAround => {
                            self.cam.turn_around_animated();
                            self.set_toast("Camera rotated 180°", false);
                        }
                        NavAction::ToggleMode => {
                            self.run_action("toggle_nav_mode");
                            self.persist_prefs();
                        }
                    }
                });
            });
    }

    pub fn show_top_popovers(&mut self, ctx: &egui::Context) {
        let Some(pop) = self.open_popover else {
            return;
        };
        if ctx.input(|i| i.key_pressed(egui::Key::Escape)) {
            self.open_popover = None;
            return;
        }
        let theme = self.theme();
        let u_scale = self.eng.unit.factor();
        let u_lbl = self.eng.unit.suffix();
        // Beside the model, which shows at once what each click does.
        let offset = Vec2::new(-12.0, -(HISTORY_BAR_H + 12.0));
        let area_resp = egui::Area::new(egui::Id::unique("aether_top_pop"))
            .anchor(Align2::RIGHT_BOTTOM, offset)
            .order(egui::Order::Foreground)
            .show(ctx, |ui| {
                theme.panel_frame(12).show(ui, |ui| match pop {
                    TopPopover::Shade => {
                        ui.set_width(300.0);
                        card_header_band(ui, &theme, "Display", None);

                        section_header(ui, "Shading", None);
                        button_row(ui, 3, |c| {
                            for (idx, (mode, lbl)) in [(0, "Studio PBR"), (7, "Ceramic"), (8, "Chrome")].into_iter().enumerate() {
                                if toggle_button(&mut c[idx], &theme, lbl, self.shader_mode == mode).clicked() {
                                    self.shader_mode = mode;
                                }
                            }
                        });
                        button_row(ui, 3, |c| {
                            for (idx, (mode, lbl)) in [(6, "Rep Type"), (1, "Zebra"), (5, "X-Ray")].into_iter().enumerate() {
                                if toggle_button(&mut c[idx], &theme, lbl, self.shader_mode == mode).clicked() {
                                    self.shader_mode = mode;
                                }
                            }
                        });

                        if !self.selected_ids.is_empty() {
                            section_header(ui, "Material of the Selection", None);
                            let cur_mat = self
                                .doc
                                .bodies
                                .iter()
                                .find(|x| x.id == self.selected_ids[0])
                                .map(|x| x.material);
                            ui.horizontal_wrapped(|ui| {
                                ui.spacing_mut().item_spacing = Vec2::ZERO;
                                for preset in crate::document::material::PbrMaterialPreset::ALL {
                                    let is_cur = cur_mat == Some(preset);
                                    let rgb = preset.swatch_rgb();
                                    let col = Color32::from_rgb(
                                        (rgb[0] * 255.0) as u8,
                                        (rgb[1] * 255.0) as u8,
                                        (rgb[2] * 255.0) as u8,
                                    );
                                    let (r, resp) = ui.allocate_exact_size(Vec2::splat(24.0), egui::Sense::click());
                                    ui.painter().circle(
                                        r.center(),
                                        7.2,
                                        col,
                                        Stroke::new(
                                            if is_cur { 2.0 } else { 1.0 },
                                            if is_cur { theme.accent } else { theme.border },
                                        ),
                                    );
                                    // Crisp specular pip for metallic/clearcoat materials
                                    let pbr = preset.pbr_params();
                                    if pbr[0] > 0.5 || pbr[2] > 0.5 {
                                        ui.painter().circle_filled(
                                            r.center() + Vec2::new(-2.2, -2.2),
                                            2.0,
                                            Color32::from_rgba_unmultiplied(255, 255, 255, 175),
                                        );
                                    }
                                    if resp
                                        .on_hover_cursor(egui::CursorIcon::PointingHand)
                                        .on_hover_text(format!(
                                            "{} (M={:.0}% R={:.0}%{})",
                                            preset.label(),
                                            pbr[0] * 100.0,
                                            pbr[1] * 100.0,
                                            if preset.alpha() < 0.99 { " · Glass" } else { "" }
                                        ))
                                        .clicked()
                                    {
                                        self.shader_mode = 0;
                                        self.exec_cmd(
                                            &format!(
                                                r#"{{"op":"set_material","ids":{},"material":"{}"}}"#,
                                                Self::ids_json(&self.selected_ids),
                                                preset.key()
                                            ),
                                            false,
                                        );
                                    }
                                }
                            });
                        }

                        section_header(ui, "Tint", None);
                        ui.horizontal(|ui| {
                            let tints: [([f32; 3], Color32, &str); 6] = [
                                ([1.0, 1.0, 1.0],  Color32::from_rgb(216, 225, 238), "Neutral Titanium"),
                                ([0.82, 0.92, 1.0], Color32::from_rgb(125, 211, 252), "Arctic Steel"),
                                ([1.0, 0.84, 0.68], Color32::from_rgb(245, 185, 122), "Warm Bronze"),
                                ([0.72, 0.96, 0.82], Color32::from_rgb(94, 234, 212),  "Anodized Jade"),
                                ([0.96, 0.72, 0.78], Color32::from_rgb(253, 164, 175), "Clay Rose"),
                                ([0.86, 0.78, 1.0],  Color32::from_rgb(196, 181, 253), "Studio Violet"),
                            ];
                            for (t, col, tip) in tints {
                                let is_cur = (self.mat_tint[0] - t[0]).abs() < 0.02 && (self.mat_tint[1] - t[1]).abs() < 0.02;
                                let (r, resp) = ui.allocate_exact_size(Vec2::splat(24.0), egui::Sense::click());
                                ui.painter().circle(
                                    r.center(),
                                    8.0,
                                    col,
                                    Stroke::new(if is_cur { 2.0 } else { 1.0 }, if is_cur { theme.accent } else { theme.border }),
                                );
                                if resp.on_hover_cursor(egui::CursorIcon::PointingHand).on_hover_text(tip).clicked() {
                                    self.mat_tint = t;
                                }
                            }
                        });

                        section_header(ui, "Analysis", None);
                        button_row(ui, 3, |c| {
                            for (idx, (mode, lbl)) in [(12, "Isophotes"), (3, "Gauss K"), (9, "Mean H")].into_iter().enumerate() {
                                if toggle_button(&mut c[idx], &theme, lbl, self.shader_mode == mode).clicked() {
                                    self.shader_mode = if self.shader_mode == mode { 0 } else { mode };
                                }
                            }
                        });
                        button_row(ui, 3, |c| {
                            for (idx, (mode, lbl)) in [(10, "Max κ"), (11, "Draft"), (4, "Normals")].into_iter().enumerate() {
                                if toggle_button(&mut c[idx], &theme, lbl, self.shader_mode == mode).clicked() {
                                    self.shader_mode = if self.shader_mode == mode { 0 } else { mode };
                                }
                            }
                        });
                        if matches!(self.shader_mode, 1 | 12) {
                            ui.add(
                                egui::Slider::new(
                                    if self.shader_mode == 1 {
                                        &mut self.eng.class_a.zebra_freq
                                    } else {
                                        &mut self.eng.class_a.isophote_freq
                                    },
                                    4.0..=48.0,
                                )
                                .text("Bands"),
                            );
                            ui.horizontal(|ui| {
                                ui.add(
                                    egui::Slider::new(&mut self.eng.class_a.zebra_angle_deg, 0.0..=180.0)
                                        .suffix("°")
                                        .text("Angle"),
                                );
                                ui.checkbox(&mut self.eng.class_a.zebra_animate, "Sweep");
                            });
                        } else if matches!(self.shader_mode, 3 | 9 | 10) {
                            ui.add(
                                egui::Slider::new(&mut self.eng.class_a.curv_gain, 0.15..=6.0)
                                    .logarithmic(true)
                                    .text("Curv Gain"),
                            );
                        }

                        section_header(ui, "Show", None);
                        button_row(ui, 5, |c| {
                            if toggle_button(&mut c[0], &theme, "Edges", self.show_edges).clicked() {
                                self.show_edges = !self.show_edges;
                            }
                            if toggle_button(&mut c[1], &theme, "Tan", self.show_tangent_edges)
                                .on_hover_text("Toggle Smooth Tangent Seam Edges (Fillet & Curved Surface Boundaries)")
                                .clicked()
                            {
                                self.show_tangent_edges = !self.show_tangent_edges;
                            }
                            if toggle_button(&mut c[2], &theme, "Wire", self.show_wire).clicked() {
                                self.show_wire = !self.show_wire;
                            }
                            if toggle_button(&mut c[3], &theme, "Points", self.show_cage).clicked() {
                                self.show_cage = !self.show_cage;
                            }
                            if toggle_button(&mut c[4], &theme, "Combs", self.show_combs).clicked() {
                                self.show_combs = !self.show_combs;
                            }
                        });

                        section_header(
                            ui,
                            "Section Plane",
                            Some((
                                &if self.section_axis == 0 {
                                    "Off".into()
                                } else if self.live_section_area > 1e-6 {
                                    format!(
                                        "{:.2} {u_lbl} · A={:.2} {u_lbl}²",
                                        f64::from(self.section_pos) * u_scale,
                                        self.live_section_area * u_scale * u_scale
                                    )
                                } else {
                                    format!("{:.2} {u_lbl}", f64::from(self.section_pos) * u_scale)
                                },
                                ORANGE,
                            )),
                        );
                        button_row(ui, 4, |c| {
                            for (ax, lbl) in [(0, "Off"), (1, "X"), (2, "Y"), (3, "Z")] {
                                if toggle_button(&mut c[ax as usize], &theme, lbl, self.section_axis == ax).clicked() {
                                    let switched = self.section_axis != ax;
                                    self.section_axis = ax;
                                    if switched && ax != 0 {
                                        let mut mn = DVec3::splat(f64::INFINITY);
                                        let mut mx = DVec3::splat(f64::NEG_INFINITY);
                                        for b in &self.doc.bodies {
                                            if b.visible && !b.cache.positions.is_empty() {
                                                mn = mn.min(b.cache.aabb_min);
                                                mx = mx.max(b.cache.aabb_max);
                                            }
                                        }
                                        if mn.x.is_finite() {
                                            let mid = (mn + mx) * 0.5;
                                            let lo = match ax { 1 => mn.x, 2 => mn.y, _ => mn.z };
                                            let hi = match ax { 1 => mx.x, 2 => mx.y, _ => mx.z };
                                            let cur = f64::from(self.section_pos);
                                            if cur < lo || cur > hi {
                                                self.section_pos = match ax {
                                                    1 => mid.x as f32,
                                                    2 => mid.y as f32,
                                                    _ => mid.z as f32,
                                                };
                                            }
                                        }
                                    }
                                }
                            }
                        });
                        if self.section_axis != 0 {
                        ui.horizontal(|ui| {
                            ui.add(egui::Slider::new(&mut self.section_pos, -12.0..=12.0).show_value(false));
                            if icon_label_button(ui, &theme, CadIcon::Swap, "Flip", false, None).clicked() {
                                self.section_sign *= -1.0;
                            }
                        });
                            ui.label(
                                RichText::new("The orange arrow in the view does the same: drag it to slide, click it to flip")
                                    .size(font::SMALL)
                                    .color(theme.muted),
                            );
                        }
                    }
                    TopPopover::Snap => {
                        ui.set_width(300.0);
                        card_header_band(ui, &theme, "Snapping & Gizmo", None);
                        ui.horizontal(|ui| {
                            ui.label(RichText::new("Snapping (N)").size(font::TEXT).color(theme.text));
                            ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
                                if switch(ui, &theme, self.snap.enabled).clicked() {
                                    self.snap.enabled = !self.snap.enabled;
                                    self.active_snap_pt = None;
                                }
                            });
                        });

                        section_header(ui, "Snap to", None);
                        button_row(ui, 2, |c| {
                            if toggle_button(&mut c[0], &theme, "Points", self.snap.snap_vertex).clicked() {
                                self.snap.snap_vertex = !self.snap.snap_vertex;
                            }
                            if toggle_button(&mut c[1], &theme, "Midpoints", self.snap.snap_midpoint).clicked() {
                                self.snap.snap_midpoint = !self.snap.snap_midpoint;
                            }
                        });
                        button_row(ui, 2, |c| {
                            if toggle_button(&mut c[0], &theme, "Face centers", self.snap.snap_center).clicked() {
                                self.snap.snap_center = !self.snap.snap_center;
                            }
                            if toggle_button(&mut c[1], &theme, "Grid", self.snap.snap_grid).clicked() {
                                self.snap.snap_grid = !self.snap.snap_grid;
                            }
                        });

                        section_header(ui, &format!("Step ({u_lbl})"), None);
                        button_row(ui, 5, |c| {
                            for (i, step) in [0.05_f64, 0.10, 0.25, 0.50, 1.00].into_iter().enumerate() {
                                let lbl = format!("{:.2}", step * u_scale);
                                let active = (self.snap.linear_step - step).abs() < 1e-4;
                                if toggle_button(&mut c[i], &theme, &lbl, active).clicked() {
                                    self.snap.linear_step = step;
                                    self.snap.enabled = true;
                                }
                            }
                        });

                        section_header(ui, "Angle step", None);
                        button_row(ui, 4, |c| {
                            for (i, deg) in [1.0_f64, 5.0, 15.0, 45.0].into_iter().enumerate() {
                                let lbl = format!("{deg:.0}°");
                                let active = (self.snap.angle_step_deg - deg).abs() < 0.1;
                                if toggle_button(&mut c[i], &theme, &lbl, active).clicked() {
                                    self.snap.angle_step_deg = deg;
                                    self.snap.enabled = true;
                                }
                            }
                        });

                        hairline(ui, &theme);
                        section_header(ui, "Gizmo", None);
                        button_row(ui, 5, |c| {
                            for (i, mode) in [
                                GizmoMode::Universal,
                                GizmoMode::Translate,
                                GizmoMode::Rotate,
                                GizmoMode::Scale,
                                GizmoMode::Off,
                            ]
                            .into_iter()
                            .enumerate()
                            {
                                if toggle_button(&mut c[i], &theme, mode.short_label(), self.gizmo_mode == mode)
                                    .on_hover_text(format!("3D Gizmo: {}", mode.label()))
                                    .clicked()
                                {
                                    self.gizmo_mode = mode;
                                }
                            }
                        });

                        ui.add_space(2.0);
                        ui.label(
                            RichText::new("Hold Shift for a 5 times finer step. Click a handle to type a value.")
                                .size(font::SMALL)
                                .color(theme.muted),
                        );
                    }
                });
            });
        if !self.popover_opened_this_frame
            && ctx.input(|i| i.pointer.any_pressed())
            && let Some(pos) = ctx.input(|i| i.pointer.interact_pos())
            && !area_resp.response.rect.contains(pos)
        {
            self.open_popover = None;
        }
    }

    pub fn show_pie_menu(&mut self, ctx: &egui::Context) {
        if !self.pie_open {
            return;
        }
        let curves = self.selected_curve_ids();
        let items: Vec<PieItem> = if self
            .picked_edges
            .as_ref()
            .is_some_and(|p| !p.edge_indices.is_empty())
        {
            vec![
                PieItem {
                    label: "To Curve",
                    kbd: "",
                    action: "extract_edge_curve",
                },
                PieItem {
                    label: "Edge Blend",
                    kbd: "",
                    action: "tool_blend",
                },
                PieItem {
                    label: "Fill",
                    kbd: "",
                    action: "tool_fill",
                },
                PieItem {
                    label: "Parent Object",
                    kbd: "Ctrl+4",
                    action: "conv_body",
                },
                PieItem {
                    label: "Face Mode",
                    kbd: "3",
                    action: "mode_face",
                },
                PieItem {
                    label: "Rep Colors",
                    kbd: "T",
                    action: "toggle_rep",
                },
                PieItem {
                    label: "2D .SVG",
                    kbd: "",
                    action: "exp_svg",
                },
                PieItem {
                    label: "Search",
                    kbd: "F",
                    action: "search",
                },
            ]
        } else if self.picked_face.is_some() {
            vec![
                PieItem {
                    label: "Fillet",
                    kbd: "B",
                    action: "fillet",
                },
                PieItem {
                    label: "Thicken",
                    kbd: "",
                    action: "tool_thicken",
                },
                PieItem {
                    label: "Evaluate",
                    kbd: "",
                    action: "tool_evaluate",
                },
                PieItem {
                    label: "Align CPlane",
                    kbd: "␣",
                    action: "cplane",
                },
                PieItem {
                    label: "Edges",
                    kbd: "Ctrl+2",
                    action: "conv_edge",
                },
                PieItem {
                    label: "Parent Object",
                    kbd: "Ctrl+4",
                    action: "conv_body",
                },
                PieItem {
                    label: "Rep Colors",
                    kbd: "T",
                    action: "toggle_rep",
                },
                PieItem {
                    label: "Search",
                    kbd: "F",
                    action: "search",
                },
            ]
        } else if !curves.is_empty() {
            vec![
                PieItem {
                    label: if curves.len() >= 2 {
                        "Loft Curves"
                    } else {
                        "Extrude"
                    },
                    kbd: if curves.len() >= 2 { "L" } else { "E" },
                    action: if curves.len() >= 2 {
                        "loft"
                    } else {
                        "extrude_curve"
                    },
                },
                PieItem {
                    label: if curves.len() >= 2 {
                        "Sweep"
                    } else {
                        "Pipe Tube"
                    },
                    kbd: if curves.len() >= 2 { "Shift+P" } else { "P" },
                    action: if curves.len() >= 2 { "sweep" } else { "pipe" },
                },
                PieItem {
                    label: "Offset Curve",
                    kbd: "O",
                    action: "offset_curve",
                },
                PieItem {
                    label: "Points",
                    kbd: "1",
                    action: "mode_cv",
                },
                PieItem {
                    label: "Curv Combs",
                    kbd: "",
                    action: "toggle_combs",
                },
                PieItem {
                    label: "Move",
                    kbd: "G",
                    action: "move",
                },
                PieItem {
                    label: "Mirror",
                    kbd: "Alt+X",
                    action: "tool_mirror",
                },
                PieItem {
                    label: "Search",
                    kbd: "F",
                    action: "search",
                },
            ]
        } else if !self.selected_ids.is_empty() {
            vec![
                PieItem {
                    label: "Move",
                    kbd: "G",
                    action: "move",
                },
                PieItem {
                    label: "Rotate",
                    kbd: "R",
                    action: "rotate",
                },
                PieItem {
                    label: "Scale",
                    kbd: "S",
                    action: "scale",
                },
                PieItem {
                    label: "Mirror",
                    kbd: "Alt+X",
                    action: "tool_mirror",
                },
                PieItem {
                    label: "Fillet",
                    kbd: "B",
                    action: "fillet",
                },
                PieItem {
                    label: "Thicken",
                    kbd: "",
                    action: "tool_thicken",
                },
                PieItem {
                    label: "Array",
                    kbd: "",
                    action: "tool_array",
                },
                PieItem {
                    label: "Delete",
                    kbd: "X",
                    action: "delete",
                },
            ]
        } else {
            vec![
                PieItem {
                    label: "Line",
                    kbd: "",
                    action: "tool_line",
                },
                PieItem {
                    label: "Spline",
                    kbd: "",
                    action: "tool_spline",
                },
                PieItem {
                    label: "Box",
                    kbd: "",
                    action: "tool_box",
                },
                PieItem {
                    label: "Cylinder",
                    kbd: "",
                    action: "tool_cyl",
                },
                PieItem {
                    label: "Energy",
                    kbd: "",
                    action: "tool_fill",
                },
                PieItem {
                    label: "Loft Surf",
                    kbd: "L",
                    action: "loft",
                },
                PieItem {
                    label: "2D .SVG",
                    kbd: "",
                    action: "exp_svg",
                },
                PieItem {
                    label: "Search",
                    kbd: "F",
                    action: "search",
                },
            ]
        };

        let theme = self.theme();
        if let Some(act) = show_radial_pie_menu(ctx, self.pie_center, &items, &theme) {
            self.pie_open = false;
            if act != "__close" {
                self.run_action(act);
            }
        }
    }
}
