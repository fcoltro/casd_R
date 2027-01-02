//! Round menus.

use std::f32::consts::{FRAC_PI_2, TAU};

use eframe::egui::{self, Align2, Color32, CornerRadius, FontId, Pos2, Sense, Shape, Stroke};

use crate::ui::theme::font;
use crate::ui::theme::{StudioTheme, ThemeMode};

/// One slice in the context-aware 8-wedge Radial Pie Menu (`Shift+Q`).
#[derive(Debug, Clone)]
pub struct PieItem {
    pub label: &'static str,
    pub kbd: &'static str,
    pub action: &'static str,
}

/// What the cursor does in a pie.
pub struct PieOutcome {
    pub hovered: Option<&'static str>,
    pub clicked: bool,
}

/// Renders an interactive 8-wedge Radial Pie Menu centered near `center`.
/// Returns `Some(action_id)` if clicked, or `Some("__close")` if cancelled.
pub fn show_radial_pie_menu(
    ctx: &egui::Context,
    center: Pos2,
    items: &[PieItem],
    theme: &StudioTheme,
) -> Option<&'static str> {
    let out = radial_pie(ctx, center, items, theme, None);
    out.clicked.then(|| out.hovered.unwrap_or("__close"))
}

/// Draws a pie. With `held` as its title it belongs to a held key: then the direction from
/// `center` chooses, however far away the cursor is.
pub fn radial_pie(
    ctx: &egui::Context,
    center: Pos2,
    items: &[PieItem],
    theme: &StudioTheme,
    held: Option<&str>,
) -> PieOutcome {
    let mut out = PieOutcome {
        hovered: None,
        clicked: false,
    };
    let screen = ctx.content_rect();
    let r_in = 34.0_f32;
    let r_out = 122.0_f32;
    let cx = center
        .x
        .clamp(screen.left() + r_out + 12.0, screen.right() - r_out - 12.0);
    let cy = center
        .y
        .clamp(screen.top() + r_out + 12.0, screen.bottom() - r_out - 12.0);
    let c = Pos2::new(cx, cy);

    egui::Area::new(egui::Id::unique("aether_pie_overlay"))
        .order(egui::Order::Foreground)
        .fixed_pos(screen.min)
        .show(ctx, |ui| {
            let (rect, resp) = ui.allocate_exact_size(screen.size(), Sense::click());
            let painter = ui.painter_at(rect);
            let scrim = match theme.mode {
                ThemeMode::Dark => Color32::from_black_alpha(64),
                ThemeMode::Light => Color32::from_rgba_unmultiplied(15, 23, 42, 34),
            };
            // A held pie may show a preview in the viewport.
            if held.is_none() {
                painter.rect_filled(rect, CornerRadius::ZERO, scrim);
            }

            let ptr = ui.ctx().pointer_hover_pos();
            let n = items.len().max(1);
            let step = TAU / (n as f32);

            let hovered_idx = ptr.and_then(|p| {
                let d = p - if held.is_some() { center } else { c };
                let dist = d.length();
                let range = if held.is_some() {
                    crate::tools::pies::DEAD_RADIUS..=f32::INFINITY
                } else {
                    r_in..=r_out + 6.0
                };
                if !range.contains(&dist) {
                    return None;
                }
                let mut ang = d.y.atan2(d.x) + FRAC_PI_2 + step * 0.5;
                while ang < 0.0 {
                    ang += TAU;
                }
                Some(((ang / step).floor() as usize) % n)
            });

            for (i, item) in items.iter().enumerate() {
                let a0 = -FRAC_PI_2 + (i as f32 - 0.5) * step;
                let a1 = -FRAC_PI_2 + (i as f32 + 0.5) * step;
                let am = 0.5 * (a0 + a1);
                let is_hov = hovered_idx == Some(i);

                let segs = 12usize;
                let fill = if is_hov { theme.accent } else { theme.panel_bg };
                let stroke = Stroke::new(1.2, if is_hov { theme.accent } else { theme.border });

                // Exact quad-strip annular mesh (concave inner arc never clips or self-intersects)
                let mut mesh = egui::Mesh::default();
                let mut outline = Vec::with_capacity((segs + 1) * 2);
                for k in 0..=segs {
                    let a = a0 + (a1 - a0) * (k as f32 / segs as f32);
                    let po = Pos2::new(c.x + a.cos() * r_out, c.y + a.sin() * r_out);
                    let pi = Pos2::new(c.x + a.cos() * r_in, c.y + a.sin() * r_in);
                    mesh.colored_vertex(po, fill);
                    mesh.colored_vertex(pi, fill);
                    outline.push(po);
                }
                for k in (0..=segs).rev() {
                    let a = a0 + (a1 - a0) * (k as f32 / segs as f32);
                    outline.push(Pos2::new(c.x + a.cos() * r_in, c.y + a.sin() * r_in));
                }
                for k in 0..segs {
                    let o0 = (k * 2) as u32;
                    let i0 = o0 + 1;
                    let o1 = o0 + 2;
                    let i1 = o0 + 3;
                    mesh.add_triangle(o0, o1, i1);
                    mesh.add_triangle(o0, i1, i0);
                }
                painter.add(Shape::mesh(mesh));
                painter.add(Shape::closed_line(outline, stroke));

                let lr = (r_in + r_out) * 0.54;
                let lx = c.x + am.cos() * lr;
                let ly = c.y + am.sin() * lr;
                let dy = if item.kbd.is_empty() { 0.0 } else { -5.0 };
                painter.text(
                    Pos2::new(lx, ly + dy),
                    Align2::CENTER_CENTER,
                    item.label,
                    FontId::proportional(font::TEXT),
                    if is_hov { theme.accent_ink } else { theme.text },
                );
                if !item.kbd.is_empty() {
                    painter.text(
                        Pos2::new(lx, ly + 8.0),
                        Align2::CENTER_CENTER,
                        item.kbd,
                        FontId::monospace(font::SMALL),
                        if is_hov {
                            theme.accent_ink
                        } else {
                            theme.accent
                        },
                    );
                }
            }

            // Center cancel disc
            painter.circle(
                c,
                r_in - 3.0,
                theme.panel_header,
                Stroke::new(1.5, theme.border_hi),
            );
            match held {
                None => painter.text(
                    c,
                    Align2::CENTER_CENTER,
                    "ESC",
                    FontId::monospace(font::SMALL),
                    theme.muted,
                ),
                Some(title) => painter.text(
                    c,
                    Align2::CENTER_CENTER,
                    title,
                    FontId::proportional(font::SMALL),
                    theme.text,
                ),
            };
            out.hovered = hovered_idx.map(|i| items[i].action);
            out.clicked = resp.clicked();
        });

    out
}
