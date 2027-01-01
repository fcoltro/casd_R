//! The panel at the right side.

use eframe::egui::{self, Align2, CornerRadius, RichText, Stroke, Vec2};

use crate::app::state::StudioApp;
use crate::app::workbench::ActiveWorkbench;
use crate::ui::icons::simple::{CadIcon, icon_button, icon_label_button};
use crate::ui::outliner::objects::panel_resize_footer;
use crate::ui::ribbon::tabs::{HISTORY_BAR_H, TOP_CHROME_H};
use crate::ui::theme::{
    GOLD, GREEN, StudioTheme, TEAL, accent_button, card_header_band, hairline, section_header,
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
        if self.curves_card(ui, theme)
            || self.pair_card(ui, theme)
            || self.points_card(ui, theme)
            || self.edges_card(ui, theme)
            || self.face_card(ui, theme)
            || self.object_card(ui, theme)
            || self.objects_card(ui, theme)
            || self.seams_card(ui, theme)
        {
            return;
        }
        self.guide(ui, theme);
    }
}
