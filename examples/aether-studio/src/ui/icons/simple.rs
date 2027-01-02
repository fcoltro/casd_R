//! Icons drawn with the lines of egui, and the buttons with them.

use std::f32::consts::PI;

use eframe::egui::{self, Color32, CornerRadius, Pos2, Rect, Response, Sense, Stroke, Vec2};

use crate::ui::theme::StudioTheme;
use crate::ui::theme::font;

/// Pure-Rust geometric vector CAD icons rendered crisply via `egui::Painter`
/// at any HiDPI scale without font or emoji inconsistencies.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum CadIcon {
    Sun,
    Moon,
    Eye,
    EyeOff,
    Lock,
    Unlock,
    Close,
    Home,
    TurnAround,
    Cube,
    Compass,
    ChevronLeft,
    ChevronRight,
    ChevronDown,
    Layers,
    Folder,
    Swap,
    Check,
}

/// Paints a crisp geometric vector `CadIcon` fitted cleanly inside `rect`.
pub fn paint_icon(
    painter: &egui::Painter,
    rect: Rect,
    icon: CadIcon,
    color: Color32,
    stroke_w: f32,
) {
    let side = rect.width().min(rect.height());
    let c = rect.center();
    let r = Rect::from_center_size(c, Vec2::splat(side));
    let pt = |u: f32, v: f32| Pos2::new(r.left() + u * r.width(), r.top() + v * r.height());
    let st = Stroke::new(stroke_w, color);

    match icon {
        CadIcon::Eye => {
            let n = 12usize;
            let mut top = Vec::with_capacity(n + 1);
            let mut bot = Vec::with_capacity(n + 1);
            for i in 0..=n {
                let t = i as f32 / n as f32;
                let x = 0.12 + 0.76 * t;
                let arch = (t * PI).sin() * 0.25;
                top.push(pt(x, 0.50 - arch));
                bot.push(pt(x, 0.50 + arch));
            }
            painter.add(egui::Shape::line(top, st));
            painter.add(egui::Shape::line(bot, st));
            painter.circle_filled(c, side * 0.12, color);
        }
        CadIcon::EyeOff => {
            let n = 10usize;
            let mut top = Vec::with_capacity(n + 1);
            let mut bot = Vec::with_capacity(n + 1);
            for i in 0..=n {
                let t = i as f32 / n as f32;
                let x = 0.14 + 0.72 * t;
                let arch = (t * PI).sin() * 0.21;
                top.push(pt(x, 0.50 - arch));
                bot.push(pt(x, 0.50 + arch));
            }
            let dim = Stroke::new(stroke_w * 0.85, color.gamma_multiply(0.55));
            painter.add(egui::Shape::line(top, dim));
            painter.add(egui::Shape::line(bot, dim));
            painter.line_segment([pt(0.18, 0.82), pt(0.82, 0.18)], st);
        }
        CadIcon::Lock => {
            let body = Rect::from_min_max(pt(0.22, 0.48), pt(0.78, 0.86));
            painter.rect_stroke(body, CornerRadius::same(2), st, egui::StrokeKind::Middle);
            let mut shackle = Vec::with_capacity(11);
            for i in 0..=10 {
                let a = PI + (i as f32 / 10.0) * PI;
                shackle.push(pt(0.50 + a.cos() * 0.17, 0.44 + a.sin() * 0.22));
            }
            painter.add(egui::Shape::line(shackle, st));
            painter.circle_filled(pt(0.50, 0.67), side * 0.06, color);
        }
        CadIcon::Unlock => {
            let body = Rect::from_min_max(pt(0.22, 0.50), pt(0.78, 0.86));
            painter.rect_stroke(body, CornerRadius::same(2), st, egui::StrokeKind::Middle);
            let mut shackle = Vec::with_capacity(9);
            for i in 0..=8 {
                let a = PI + (i as f32 / 8.0) * (PI * 0.78);
                shackle.push(pt(0.50 + a.cos() * 0.17, 0.44 + a.sin() * 0.22));
            }
            painter.add(egui::Shape::line(shackle, st));
        }
        CadIcon::Check => {
            let at = |x: f32, y: f32| r.left_top() + Vec2::new(x, y) * side;
            painter.line_segment(
                [at(0.22, 0.54), at(0.42, 0.74)],
                Stroke::new(stroke_w, color),
            );
            painter.line_segment(
                [at(0.42, 0.74), at(0.78, 0.28)],
                Stroke::new(stroke_w, color),
            );
        }
        CadIcon::Sun => {
            painter.circle_stroke(pt(0.5, 0.5), rect.width() * 0.15, st);
            for k in 0..8 {
                let (s, c) = (k as f32 * PI / 4.0).sin_cos();
                let at = |r: f32| pt(0.5 + r * c, 0.5 + r * s);
                painter.line_segment([at(0.31), at(0.46)], st);
            }
        }
        CadIcon::Moon => {
            // The edge of a disk, and back along that of the disk before it.
            let arc = |x: f32, y: f32, r: f32, from: f32, to: f32| {
                (0..=16).map(move |k| {
                    let a = from + (to - from) * k as f32 / 16.0;
                    (x + r * a.cos(), y + r * a.sin())
                })
            };
            let outer = arc(0.48, 0.52, 0.34, 0.12, 1.5 * PI - 0.12);
            let inner = arc(0.68, 0.32, 0.27, -PI + 0.50, -1.5 * PI - 0.50);
            let edge = outer.chain(inner).map(|(x, y)| pt(x, y)).collect();
            painter.add(egui::Shape::closed_line(edge, st));
        }
        CadIcon::Close => {
            painter.line_segment([pt(0.24, 0.24), pt(0.76, 0.76)], st);
            painter.line_segment([pt(0.76, 0.24), pt(0.24, 0.76)], st);
        }
        CadIcon::Home => {
            painter.add(egui::Shape::line(
                vec![pt(0.14, 0.50), pt(0.50, 0.18), pt(0.86, 0.50)],
                st,
            ));
            painter.add(egui::Shape::line(
                vec![
                    pt(0.24, 0.46),
                    pt(0.24, 0.82),
                    pt(0.76, 0.82),
                    pt(0.76, 0.46),
                ],
                st,
            ));
            painter.line_segment([pt(0.43, 0.82), pt(0.43, 0.58)], st);
            painter.line_segment([pt(0.43, 0.58), pt(0.57, 0.58)], st);
            painter.line_segment([pt(0.57, 0.58), pt(0.57, 0.82)], st);
        }
        CadIcon::TurnAround => {
            // Two opposing circular 180-degree orbit arrows
            let rad = side * 0.32;
            let mut arc_top = Vec::with_capacity(11);
            let mut arc_bot = Vec::with_capacity(11);
            for i in 0..=10 {
                let a1 = -PI * 0.85 + (i as f32 / 10.0) * (PI * 0.72);
                arc_top.push(Pos2::new(c.x + a1.cos() * rad, c.y + a1.sin() * rad));
                let a2 = PI * 0.15 + (i as f32 / 10.0) * (PI * 0.72);
                arc_bot.push(Pos2::new(c.x + a2.cos() * rad, c.y + a2.sin() * rad));
            }
            painter.add(egui::Shape::line(arc_top, st));
            painter.add(egui::Shape::line(arc_bot, st));
            // Arrowheads
            painter.add(egui::Shape::line(
                vec![pt(0.70, 0.26), pt(0.82, 0.36), pt(0.68, 0.42)],
                st,
            ));
            painter.add(egui::Shape::line(
                vec![pt(0.30, 0.74), pt(0.18, 0.64), pt(0.32, 0.58)],
                st,
            ));
        }
        CadIcon::Cube => {
            let top = [
                pt(0.50, 0.14),
                pt(0.84, 0.32),
                pt(0.50, 0.50),
                pt(0.16, 0.32),
            ];
            painter.add(egui::Shape::closed_line(top.to_vec(), st));
            painter.add(egui::Shape::line(
                vec![
                    pt(0.16, 0.32),
                    pt(0.16, 0.68),
                    pt(0.50, 0.86),
                    pt(0.84, 0.68),
                    pt(0.84, 0.32),
                ],
                st,
            ));
            painter.line_segment([pt(0.50, 0.50), pt(0.50, 0.86)], st);
        }
        CadIcon::Compass => {
            painter.line_segment([c, pt(0.82, 0.66)], st);
            painter.line_segment([c, pt(0.18, 0.66)], st);
            painter.line_segment([c, pt(0.50, 0.16)], st);
            painter.circle_filled(pt(0.82, 0.66), side * 0.10, Color32::from_rgb(236, 98, 98));
            painter.circle_filled(pt(0.18, 0.66), side * 0.10, Color32::from_rgb(82, 206, 140));
            painter.circle_filled(pt(0.50, 0.16), side * 0.10, Color32::from_rgb(76, 162, 248));
        }
        CadIcon::ChevronLeft => {
            painter.add(egui::Shape::line(
                vec![pt(0.64, 0.22), pt(0.34, 0.50), pt(0.64, 0.78)],
                st,
            ));
        }
        CadIcon::ChevronRight => {
            painter.add(egui::Shape::line(
                vec![pt(0.36, 0.22), pt(0.66, 0.50), pt(0.36, 0.78)],
                st,
            ));
        }
        CadIcon::ChevronDown => {
            painter.add(egui::Shape::line(
                vec![pt(0.22, 0.36), pt(0.50, 0.66), pt(0.78, 0.36)],
                st,
            ));
        }
        CadIcon::Layers => {
            painter.add(egui::Shape::closed_line(
                vec![
                    pt(0.50, 0.18),
                    pt(0.84, 0.36),
                    pt(0.50, 0.54),
                    pt(0.16, 0.36),
                ],
                st,
            ));
            painter.add(egui::Shape::line(
                vec![pt(0.16, 0.54), pt(0.50, 0.72), pt(0.84, 0.54)],
                st,
            ));
            painter.add(egui::Shape::line(
                vec![pt(0.16, 0.68), pt(0.50, 0.86), pt(0.84, 0.68)],
                st,
            ));
        }
        CadIcon::Folder => {
            let pts = vec![
                pt(0.14, 0.24),
                pt(0.42, 0.24),
                pt(0.50, 0.34),
                pt(0.86, 0.34),
                pt(0.86, 0.80),
                pt(0.14, 0.80),
            ];
            painter.add(egui::Shape::convex_polygon(
                vec![
                    pt(0.14, 0.36),
                    pt(0.86, 0.36),
                    pt(0.86, 0.80),
                    pt(0.14, 0.80),
                ],
                color.gamma_multiply(0.18),
                Stroke::NONE,
            ));
            painter.add(egui::Shape::closed_line(pts, st));
        }
        CadIcon::Swap => {
            painter.line_segment([pt(0.20, 0.36), pt(0.80, 0.36)], st);
            painter.add(egui::Shape::line(
                vec![pt(0.66, 0.22), pt(0.80, 0.36), pt(0.66, 0.50)],
                st,
            ));
            painter.line_segment([pt(0.80, 0.64), pt(0.20, 0.64)], st);
            painter.add(egui::Shape::line(
                vec![pt(0.34, 0.50), pt(0.20, 0.64), pt(0.34, 0.78)],
                st,
            ));
        }
    }
}

/// Renders a crisp, compact square icon button with subtle hover and active styling.
pub fn icon_button(
    ui: &mut egui::Ui,
    theme: &StudioTheme,
    icon: CadIcon,
    size: f32,
    tint: Option<Color32>,
    active: bool,
    tooltip: &str,
) -> Response {
    let (rect, resp) = ui.allocate_exact_size(Vec2::splat(size), Sense::click());
    if ui.is_rect_visible(rect) {
        let hovered = resp.hovered();
        let bg = if active {
            theme.accent
        } else if hovered {
            theme.control_hover_fill
        } else {
            Color32::TRANSPARENT
        };
        let border = if active {
            Stroke::new(1.0, theme.accent)
        } else if hovered {
            Stroke::new(1.0, theme.border_hi)
        } else {
            Stroke::NONE
        };
        ui.painter().rect(
            rect,
            CornerRadius::same(5),
            bg,
            border,
            egui::StrokeKind::Inside,
        );
        let fg = if active {
            theme.accent_ink
        } else if let Some(t) = tint {
            theme.readable_accent(t)
        } else if hovered {
            theme.text
        } else {
            theme.muted
        };
        let stroke_w = (size * 0.082).clamp(1.25, 1.75);
        paint_icon(ui.painter(), rect.shrink(size * 0.20), icon, fg, stroke_w);
    }
    resp.on_hover_cursor(egui::CursorIcon::PointingHand)
        .on_hover_text(tooltip)
}

/// Renders a crisp circular floating chip icon button (used beside the View Navigator).
pub fn round_icon_chip(
    ui: &mut egui::Ui,
    theme: &StudioTheme,
    icon: CadIcon,
    diameter: f32,
    active: bool,
    tooltip: &str,
) -> Response {
    let (rect, resp) = ui.allocate_exact_size(Vec2::splat(diameter), Sense::click());
    if ui.is_rect_visible(rect) {
        let hovered = resp.hovered();
        let fill = if active {
            theme.accent
        } else if hovered {
            theme.control_hover_fill
        } else {
            theme.panel_bg
        };
        let stroke = Stroke::new(
            1.0,
            if active || hovered {
                theme.border_hi
            } else {
                theme.border
            },
        );
        ui.painter()
            .circle(rect.center(), diameter * 0.5 - 0.5, fill, stroke);
        let fg = if active {
            theme.accent_ink
        } else if hovered {
            theme.text
        } else {
            theme.muted
        };
        paint_icon(ui.painter(), rect.shrink(diameter * 0.24), icon, fg, 1.45);
    }
    resp.on_hover_cursor(egui::CursorIcon::PointingHand)
        .on_hover_text(tooltip)
}

/// Renders a crisp icon + text toolbar button.
pub fn icon_label_button(
    ui: &mut egui::Ui,
    theme: &StudioTheme,
    icon: CadIcon,
    label: &str,
    active: bool,
    accent: Option<Color32>,
) -> Response {
    let text_color = if active { theme.accent_ink } else { theme.text };
    let galley = ui.painter().layout_no_wrap(
        label.to_string(),
        egui::FontId::proportional(font::TEXT),
        text_color,
    );
    let icon_sz = 13.0;
    let pad_x = 8.0;
    let gap = 5.0;
    let w = pad_x * 2.0 + icon_sz + gap + galley.size().x;
    let h = 24.0;
    let (rect, resp) = ui.allocate_exact_size(Vec2::new(w, h), Sense::click());
    if ui.is_rect_visible(rect) {
        let hovered = resp.hovered();
        let ac = accent.unwrap_or(theme.accent);
        let fill = if active {
            ac
        } else if hovered {
            theme.control_hover_fill
        } else {
            theme.control_fill
        };
        let stroke = Stroke::new(
            1.0,
            if active {
                ac
            } else if hovered {
                theme.border_hi
            } else {
                theme.control_border
            },
        );
        ui.painter().rect(
            rect,
            CornerRadius::same(6),
            fill,
            stroke,
            egui::StrokeKind::Inside,
        );
        let icon_rect = Rect::from_center_size(
            Pos2::new(rect.left() + pad_x + icon_sz * 0.5, rect.center().y),
            Vec2::splat(icon_sz),
        );
        let icon_col = if active {
            theme.accent_ink
        } else if let Some(a) = accent {
            theme.readable_accent(a)
        } else if hovered {
            theme.text
        } else {
            theme.muted
        };
        paint_icon(ui.painter(), icon_rect, icon, icon_col, 1.45);
        let text_pos = Pos2::new(
            icon_rect.right() + gap,
            rect.center().y - galley.size().y * 0.5,
        );
        ui.painter().galley(text_pos, galley, text_color);
    }
    resp.on_hover_cursor(egui::CursorIcon::PointingHand)
}
