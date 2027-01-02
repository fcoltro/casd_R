//! The pills and the scale at the edge of the view.

use eframe::egui::{
    self, Align2, Color32, CornerRadius, CursorIcon, FontId, Frame, Margin, Pos2, Sense, Stroke,
    Vec2,
};

use crate::analysis::evaluate::Measurement;
use crate::app::state::StudioApp;
use crate::ui::icons::simple::{CadIcon, paint_icon};
use crate::ui::theme::font;
use crate::ui::theme::{ACCENT, GOLD, GREEN, ORANGE, RED, StudioTheme, TEAL, ThemeMode, VIOLET};
use crate::view::camera::Camera;

/// One persistent interactive viewport status pill (for active non-default overrides
/// like Section Cut, CPlane, Orthographic camera, Zebra/X-Ray shader, or Hidden Bodies).
#[derive(Debug, Clone)]
pub struct ViewportPill {
    pub id: &'static str,
    pub label: String,
    pub accent: Color32,
    pub tooltip: &'static str,
}

/// Renders compact, one-click dismissible viewport status pills beneath the top selection bar.
/// Returns `Some(pill.id)` if the user clicked the pill's `✕` dismiss button.
pub fn show_viewport_status_pills(
    ctx: &egui::Context,
    pills: &[ViewportPill],
    theme: &StudioTheme,
) -> Option<&'static str> {
    if pills.is_empty() {
        return None;
    }
    let mut dismissed: Option<&'static str> = None;
    egui::Area::new(egui::Id::unique("aether_vp_status_pills"))
        .anchor(
            Align2::CENTER_TOP,
            Vec2::new(0.0, crate::ui::ribbon::tabs::TOP_CHROME_H + 8.0),
        )
        .show(ctx, |ui| {
            ui.horizontal(|ui| {
                ui.spacing_mut().item_spacing.x = 6.0;
                for pill in pills {
                    let bg = match theme.mode {
                        ThemeMode::Dark => Color32::from_rgba_unmultiplied(30, 35, 46, 236),
                        ThemeMode::Light => Color32::from_rgba_unmultiplied(252, 253, 255, 244),
                    };
                    let border = Color32::from_rgba_unmultiplied(
                        pill.accent.r(),
                        pill.accent.g(),
                        pill.accent.b(),
                        160,
                    );
                    Frame::NONE
                        .fill(bg)
                        .stroke(Stroke::new(1.0, border))
                        .corner_radius(CornerRadius::same(12))
                        .inner_margin(Margin::symmetric(8, 3))
                        .show(ui, |ui| {
                            ui.horizontal(|ui| {
                                ui.spacing_mut().item_spacing.x = 5.0;
                                let (dot_r, _) =
                                    ui.allocate_exact_size(Vec2::splat(7.0), Sense::hover());
                                ui.painter().circle_filled(dot_r.center(), 3.0, pill.accent);
                                ui.label(
                                    egui::RichText::new(&pill.label)
                                        .size(font::TEXT)
                                        .strong()
                                        .color(theme.text),
                                );
                                let (x_rect, x_resp) =
                                    ui.allocate_exact_size(Vec2::splat(24.0), Sense::click());
                                let x_col = if x_resp.hovered() {
                                    theme.text
                                } else {
                                    theme.muted
                                };
                                paint_icon(
                                    ui.painter(),
                                    x_rect.shrink(2.0),
                                    CadIcon::Close,
                                    x_col,
                                    1.4,
                                );
                                if x_resp
                                    .on_hover_cursor(CursorIcon::PointingHand)
                                    .on_hover_text(pill.tooltip)
                                    .clicked()
                                {
                                    dismissed = Some(pill.id);
                                }
                            });
                        });
                }
            });
        });
    dismissed
}

/// Renders an architectural CAD dynamic metric scale bar in the bottom-left viewport corner
/// (`1 / 2 / 5 × 10^k` nice intervals dynamically scaled to camera zoom & active `LengthUnit`).
pub fn show_viewport_scale_bar(
    ctx: &egui::Context,
    cam: &Camera,
    viewport_rect: egui::Rect,
    unit: crate::app::workbench::LengthUnit,
    theme: &StudioTheme,
    shift_right_for_legend: bool,
) {
    let px_per_world = cam.pixels_per_world_unit(viewport_rect.height());
    let px_per_unit = px_per_world / unit.factor().max(1e-6);
    if px_per_unit <= 1e-4 {
        return;
    }
    // Choose a clean 1 / 2 / 5 × 10^k ruler length targeting ~92 px on screen
    let target_units = 92.0 / px_per_unit;
    let exp = target_units.log10().floor();
    let pow10 = 10.0_f64.powf(exp);
    let mant = target_units / pow10;
    let nice_mult = if mant < 1.5 {
        1.0
    } else if mant < 3.5 {
        2.0
    } else if mant < 7.5 {
        5.0
    } else {
        10.0
    };
    let bar_units = nice_mult * pow10;
    let bar_px = ((bar_units * px_per_unit) as f32).clamp(44.0, 150.0);
    let lbl = if bar_units >= 1.0 && (bar_units - bar_units.round()).abs() < 1e-4 {
        format!("{:.0} {}", bar_units, unit.suffix())
    } else {
        format!("{:.2} {}", bar_units, unit.suffix())
    };
    let x_off = if shift_right_for_legend { 222.0 } else { 14.0 };
    egui::Area::new(egui::Id::unique("aether_vp_scale_bar"))
        .anchor(
            Align2::LEFT_BOTTOM,
            Vec2::new(x_off, -(crate::ui::ribbon::tabs::HISTORY_BAR_H + 10.0)),
        )
        .interactable(false)
        .show(ctx, |ui| {
            let (r, _) = ui.allocate_exact_size(Vec2::new(bar_px + 12.0, 24.0), Sense::hover());
            let p = ui.painter();
            let y_base = r.bottom() - 4.0;
            let x0 = r.left() + 6.0;
            let x1 = x0 + bar_px;
            let xm = 0.5 * (x0 + x1);
            let ink = theme.text.gamma_multiply(0.84);
            p.line_segment(
                [Pos2::new(x0, y_base), Pos2::new(x1, y_base)],
                Stroke::new(1.5, ink),
            );
            p.line_segment(
                [Pos2::new(x0, y_base - 6.0), Pos2::new(x0, y_base)],
                Stroke::new(1.5, ink),
            );
            p.line_segment(
                [Pos2::new(xm, y_base - 3.5), Pos2::new(xm, y_base)],
                Stroke::new(1.1, theme.muted),
            );
            p.line_segment(
                [Pos2::new(x1, y_base - 6.0), Pos2::new(x1, y_base)],
                Stroke::new(1.5, ink),
            );
            p.text(
                Pos2::new(xm, y_base - 11.0),
                Align2::CENTER_CENTER,
                lbl,
                FontId::monospace(font::SMALL),
                ink,
            );
        });
}

impl StudioApp {
    /// Returns true if any top-center dismissible viewport status pill is currently visible.
    pub fn has_viewport_status_pills(&self) -> bool {
        self.section_axis != 0
            || self.doc.editing.is_some()
            || self.cplane.is_some()
            || self.cam.ortho
            || self.shader_mode != 0
            || self.eng.evaluate.result.is_some()
            || self.show_wire
            || self.measure.active
            || self.box_select_mode
            || self.doc.bodies.iter().any(|b| !b.visible)
    }

    /// Persistent one-click dismissible viewport status pills (Section Cut, CPlane, Ortho,
    /// non-default Shader, Wireframe, Hidden Bodies) displayed cleanly below the CAD Ribbon.
    pub fn show_viewport_status_bar(&mut self, ctx: &egui::Context) {
        let theme = self.theme();
        let u_scale = self.eng.unit.factor();
        let u_lbl = self.eng.unit.suffix();
        let mut pills: Vec<ViewportPill> = Vec::new();
        if let Some(label) = self.edit_path() {
            pills.push(ViewportPill {
                id: "edit",
                label,
                accent: TEAL,
                tooltip: "Back to the scene (Esc or double-click on empty space)",
            });
        }
        if self.section_axis != 0 {
            let ax = match self.section_axis {
                1 => "X",
                2 => "Y",
                _ => "Z",
            };
            let sec_lbl = if self.live_section_area > 1e-6 {
                format!(
                    "Section {ax} = {:.2} {u_lbl} · Area {:.2} {u_lbl}²",
                    f64::from(self.section_pos) * u_scale,
                    self.live_section_area * u_scale * u_scale
                )
            } else {
                format!(
                    "Section {ax} = {:.2} {u_lbl}",
                    f64::from(self.section_pos) * u_scale
                )
            };
            pills.push(ViewportPill {
                id: "section",
                label: sec_lbl,
                accent: ORANGE,
                tooltip: "End the section",
            });
        }
        if let Some(cp) = &self.cplane {
            pills.push(ViewportPill {
                id: "cplane",
                label: format!("CPlane: {}", cp.label),
                accent: TEAL,
                tooltip: "Back to the ground plane (Space)",
            });
        }
        if self.cam.ortho {
            pills.push(ViewportPill {
                id: "ortho",
                label: "Orthographic".into(),
                accent: ACCENT,
                tooltip: "Back to perspective",
            });
        }
        if let Some((rev, e)) = &self.eng.evaluate.result {
            let (good, all) = e.good_of_all();
            let (label, accent) = match e.kind {
                kind if *rev != self.doc_rev => (format!("{}: out of date", kind.label()), ORANGE),
                Measurement::Continuity if all == 0 => {
                    ("Continuity: nothing meets".to_owned(), ORANGE)
                }
                Measurement::Continuity if good == all => {
                    (format!("Continuity: all {all} good"), GREEN)
                }
                Measurement::Continuity => {
                    (format!("Continuity: {} to repair", all - good), ORANGE)
                }
                kind => (kind.label().to_owned(), GREEN),
            };
            pills.push(ViewportPill {
                id: "evaluate",
                label,
                accent,
                tooltip: "Clear the marks of this measurement",
            });
        }
        if self.shader_mode != 0 {
            let sname = match self.shader_mode {
                1 => "Zebra Stripes",
                3 => "Gaussian Curvature",
                4 => "Normals",
                5 => "X-Ray",
                6 => "Rep Colors",
                7 => "Ceramic",
                8 => "Chrome",
                9 => "Mean Curvature",
                10 => "Largest Curvature",
                11 => "Draft Angle",
                12 => "Isophotes",
                _ => "Shader",
            };
            pills.push(ViewportPill {
                id: "shader",
                label: sname.to_owned(),
                accent: VIOLET,
                tooltip: "Back to the normal look",
            });
        }
        if self.show_wire {
            pills.push(ViewportPill {
                id: "wire",
                label: "Wireframe".into(),
                accent: GOLD,
                tooltip: "Hide the triangles (W)",
            });
        }
        let hidden_cnt = self.doc.bodies.iter().filter(|b| !b.visible).count();
        if hidden_cnt > 0 {
            pills.push(ViewportPill {
                id: "hidden",
                label: format!("Hidden: {hidden_cnt}"),
                accent: RED,
                tooltip: "Show everything (Alt+H)",
            });
        }

        if self.measure.active {
            pills.push(ViewportPill {
                id: "measure",
                label: "Measure (M)".into(),
                accent: GOLD,
                tooltip: "End measuring (Esc)",
            });
        }
        if self.box_select_mode {
            pills.push(ViewportPill {
                id: "box_sel",
                label: "Box Select (V)".into(),
                accent: GREEN,
                tooltip: "End box selection",
            });
        }

        if let Some(dismissed) = show_viewport_status_pills(ctx, &pills, &theme) {
            match dismissed {
                "edit" => self.leave_object(),
                "measure" => {
                    self.measure.active = false;
                    self.measure.first = None;
                    self.measure.hover = None;
                }
                "box_sel" => self.box_select_mode = false,
                "section" => self.section_axis = 0,
                "cplane" => self.cplane = None,
                "ortho" => self.cam.ortho = false,
                "shader" => self.shader_mode = 0,
                "evaluate" => self.eng.evaluate.result = None,
                "wire" => self.show_wire = false,
                "hidden" => {
                    self.exec_cmd(r#"{"op":"show_all"}"#, false);
                }
                _ => {}
            }
        }
    }
}
