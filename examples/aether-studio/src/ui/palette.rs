//! The palette to search for commands.

use eframe::egui::{self, Align2, Color32, CornerRadius, Margin, RichText, Stroke, Vec2};

use crate::app::state::StudioApp;
use crate::ui::icons::simple::{CadIcon, icon_button};
use crate::ui::palette_commands::{PALETTE_CMDS, PaletteCmd};
use crate::ui::ribbon::tabs::TOP_CHROME_H;
use crate::ui::theme::font;
use crate::ui::theme::{ThemeMode, hairline, kbd_badge, soft_button};

impl StudioApp {
    pub fn show_command_palette(&mut self, ctx: &egui::Context) {
        if !self.palette_open {
            return;
        }
        let theme = self.theme();
        let mut chosen: Option<&'static str> = None;
        let mut close = false;
        let mut nav_moved = false;

        if ctx.input(|i| i.key_pressed(egui::Key::Escape)) {
            close = true;
        }

        let q = self.palette_query.trim().to_lowercase();
        let matches: Vec<&PaletteCmd> = PALETTE_CMDS
            .iter()
            .filter(|c| {
                q.is_empty()
                    || c.name.to_lowercase().contains(&q)
                    || c.cat.to_lowercase().contains(&q)
                    || c.kbd.to_lowercase().contains(&q)
            })
            .collect();

        if !matches.is_empty() {
            if ctx.input(|i| i.key_pressed(egui::Key::ArrowDown)) {
                self.palette_sel = (self.palette_sel + 1) % matches.len();
                nav_moved = true;
            }
            if ctx.input(|i| i.key_pressed(egui::Key::ArrowUp)) {
                self.palette_sel = (self.palette_sel + matches.len() - 1) % matches.len();
                nav_moved = true;
            }
            if ctx.input(|i| i.key_pressed(egui::Key::Enter)) {
                chosen = Some(matches[self.palette_sel.min(matches.len() - 1)].action);
            }
        }
        self.palette_sel = self.palette_sel.min(matches.len().saturating_sub(1));

        // Soft full-screen dimmed backdrop scrim behind the Command Palette
        let scrim_col = match theme.mode {
            ThemeMode::Dark => Color32::from_black_alpha(105),
            ThemeMode::Light => Color32::from_black_alpha(48),
        };
        // Above all panels, but below the window itself.
        ctx.layer_painter(egui::LayerId::new(
            egui::Order::Middle,
            egui::Id::unique("aether_cmd_palette_scrim"),
        ))
        .rect_filled(ctx.content_rect(), CornerRadius::ZERO, scrim_col);

        let pal_w = (ctx.content_rect().width() - 40.0).clamp(320.0, 480.0);
        let area_resp = egui::Area::new(egui::Id::unique("aether_cmd_palette"))
            .anchor(Align2::CENTER_TOP, Vec2::new(0.0, TOP_CHROME_H + 14.0))
            .order(egui::Order::Foreground)
            .show(ctx, |ui| {
                theme.panel_frame(10).show(ui, |ui| {
                    ui.set_width(pal_w);
                    ui.horizontal(|ui| {
                        ui.label(
                            RichText::new("Commands")
                                .size(font::HEADING)
                                .color(theme.text),
                        );
                        ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
                            if icon_button(
                                ui,
                                &theme,
                                CadIcon::Close,
                                24.0,
                                Some(theme.muted),
                                false,
                                "Close Command Palette (Esc)",
                            )
                            .clicked()
                            {
                                close = true;
                            }
                            ui.label(
                                RichText::new(format!(
                                    "{} / {}",
                                    matches.len(),
                                    PALETTE_CMDS.len()
                                ))
                                .monospace()
                                .size(font::SMALL)
                                .color(theme.accent),
                            );
                        });
                    });
                    ui.add_space(3.0);
                    ui.horizontal(|ui| {
                        let has_q = !self.palette_query.is_empty();
                        let input_w = (pal_w - if has_q { 28.0 } else { 4.0 }).max(200.0);
                        let resp = ui.add(
                            egui::TextEdit::singleline(&mut self.palette_query)
                                .desired_width(input_w)
                                .hint_text("Type a few letters, such as trim, loft or fillet"),
                        );
                        resp.request_focus();
                        if has_q
                            && icon_button(
                                ui,
                                &theme,
                                CadIcon::Close,
                                24.0,
                                Some(theme.muted),
                                false,
                                "Clear Search Query",
                            )
                            .clicked()
                        {
                            self.palette_query.clear();
                            self.palette_sel = 0;
                        }
                    });
                    ui.add_space(4.0);
                    if matches.is_empty() {
                        theme.metric_frame().show(ui, |ui| {
                            ui.horizontal(|ui| {
                                ui.label(
                                    RichText::new(format!(
                                        "No commands matching \"{}\"",
                                        self.palette_query.trim()
                                    ))
                                    .size(font::TEXT)
                                    .color(theme.muted),
                                );
                                ui.with_layout(
                                    egui::Layout::right_to_left(egui::Align::Center),
                                    |ui| {
                                        if soft_button(ui, "Clear Query").clicked() {
                                            self.palette_query.clear();
                                            self.palette_sel = 0;
                                        }
                                    },
                                );
                            });
                        });
                    } else {
                        egui::ScrollArea::vertical()
                            .max_height(340.0)
                            .show(ui, |ui| {
                                for (i, c) in matches.iter().enumerate() {
                                    let is_sel = i == self.palette_sel;
                                    let row = egui::Frame::NONE
                                        .fill(if is_sel {
                                            Color32::from_rgba_unmultiplied(
                                                theme.accent.r(),
                                                theme.accent.g(),
                                                theme.accent.b(),
                                                36,
                                            )
                                        } else {
                                            Color32::TRANSPARENT
                                        })
                                        .stroke(Stroke::new(
                                            1.0,
                                            if is_sel {
                                                theme.accent
                                            } else {
                                                Color32::TRANSPARENT
                                            },
                                        ))
                                        .corner_radius(CornerRadius::same(6))
                                        .inner_margin(Margin::symmetric(8, 5))
                                        .show(ui, |ui| {
                                            ui.horizontal(|ui| {
                                                ui.label(
                                                    RichText::new(c.name)
                                                        .size(font::TEXT)
                                                        .color(theme.text),
                                                );
                                                let right = egui::Layout::right_to_left(
                                                    egui::Align::Center,
                                                );
                                                ui.with_layout(right, |ui| {
                                                    if !c.kbd.is_empty() {
                                                        kbd_badge(ui, &theme, c.kbd, None);
                                                    }
                                                    ui.label(
                                                        RichText::new(c.cat)
                                                            .size(font::SMALL)
                                                            .color(theme.muted),
                                                    );
                                                });
                                            });
                                        })
                                        .response
                                        .interact(egui::Sense::click())
                                        .on_hover_cursor(egui::CursorIcon::PointingHand);
                                    if is_sel && nav_moved {
                                        row.scroll_to_me(Some(egui::Align::Center));
                                    }
                                    if row.hovered() {
                                        self.palette_sel = i;
                                    }
                                    if row.clicked() {
                                        chosen = Some(c.action);
                                    }
                                }
                            });
                    }
                    hairline(ui, &theme);
                    ui.horizontal(|ui| {
                        kbd_badge(ui, &theme, "↑↓", None);
                        ui.label(
                            RichText::new("Navigate")
                                .size(font::SMALL)
                                .color(theme.muted),
                        );
                        ui.add_space(4.0);
                        kbd_badge(ui, &theme, "↵", None);
                        ui.label(RichText::new("Run").size(font::SMALL).color(theme.muted));
                        ui.add_space(4.0);
                        kbd_badge(ui, &theme, "Esc", None);
                        ui.label(RichText::new("Close").size(font::SMALL).color(theme.muted));
                        ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
                            ui.label(
                                RichText::new("Click outside to dismiss")
                                    .size(font::SMALL)
                                    .color(theme.muted),
                            );
                        });
                    });
                });
            });

        // Click anywhere outside the Command Palette card dismisses it cleanly
        if !self.popover_opened_this_frame
            && ctx.input(|i| i.pointer.any_pressed())
            && let Some(pos) = ctx.input(|i| i.pointer.interact_pos())
            && !area_resp.response.rect.contains(pos)
        {
            close = true;
        }

        if close {
            self.palette_open = false;
        }
        if let Some(act) = chosen {
            self.palette_open = false;
            self.run_action(act);
        }
    }
}
