use eframe::egui::{self, Color32, CornerRadius, FontId, Frame, Margin, Shadow, Stroke, TextStyle, Visuals};

use crate::document::RepInfo;

// ===================== Aether Studio Industrial-CAD Color System =====================
pub const PANEL_BG: Color32 = Color32::from_rgba_premultiplied(15, 19, 27, 234);
pub const PANEL_CARD: Color32 = Color32::from_rgba_premultiplied(11, 14, 21, 224);
pub const BORDER: Color32 = Color32::from_rgba_premultiplied(255, 255, 255, 22);
pub const BORDER_HI: Color32 = Color32::from_rgba_premultiplied(56, 189, 248, 150);

pub const TEXT: Color32 = Color32::from_rgb(234, 240, 248);
pub const MUTED: Color32 = Color32::from_rgb(132, 146, 168);
pub const ACCENT: Color32 = Color32::from_rgb(56, 189, 248);
pub const TEAL: Color32 = Color32::from_rgb(45, 212, 191);
pub const ORANGE: Color32 = Color32::from_rgb(251, 146, 60);
pub const GOLD: Color32 = Color32::from_rgb(251, 191, 36);
pub const GREEN: Color32 = Color32::from_rgb(52, 211, 153);
pub const RED: Color32 = Color32::from_rgb(248, 113, 113);
pub const VIOLET: Color32 = Color32::from_rgb(167, 139, 250);

pub const DARK_INK: Color32 = Color32::from_rgb(6, 16, 28);

/// Installs Aether Studio's bespoke dark industrial-CAD theme onto the `egui::Context`.
pub fn apply_studio_theme(ctx: &egui::Context) {
    let mut style = (*ctx.global_style()).clone();
    style.text_styles.insert(TextStyle::Body, FontId::proportional(12.0));
    style.text_styles.insert(TextStyle::Button, FontId::proportional(11.5));
    style.text_styles.insert(TextStyle::Small, FontId::proportional(10.0));
    style.text_styles.insert(TextStyle::Monospace, FontId::monospace(11.0));
    style.text_styles.insert(TextStyle::Heading, FontId::proportional(13.5));

    style.spacing.item_spacing = egui::vec2(5.0, 5.0);
    style.spacing.button_padding = egui::vec2(8.0, 4.5);
    style.spacing.interact_size.y = 22.0;
    style.spacing.slider_width = 140.0;

    let mut v = Visuals::dark();
    v.panel_fill = Color32::from_rgb(12, 15, 22);
    v.window_fill = PANEL_BG;
    v.window_corner_radius = CornerRadius::same(10);
    v.window_stroke = Stroke::new(1.0, BORDER);
    v.window_shadow = Shadow {
        offset: [0, 8],
        blur: 22,
        spread: 0,
        color: Color32::from_black_alpha(120),
    };
    v.extreme_bg_color = Color32::from_rgb(10, 13, 19);
    v.faint_bg_color = Color32::from_rgba_unmultiplied(255, 255, 255, 8);
    v.override_text_color = Some(TEXT);

    v.widgets.noninteractive.bg_fill = Color32::from_rgb(16, 20, 29);
    v.widgets.noninteractive.bg_stroke = Stroke::new(1.0, BORDER);
    v.widgets.noninteractive.fg_stroke = Stroke::new(1.0, TEXT);
    v.widgets.noninteractive.corner_radius = CornerRadius::same(6);

    v.widgets.inactive.bg_fill = Color32::from_rgba_unmultiplied(255, 255, 255, 14);
    v.widgets.inactive.weak_bg_fill = Color32::from_rgba_unmultiplied(255, 255, 255, 13);
    v.widgets.inactive.bg_stroke = Stroke::new(1.0, BORDER);
    v.widgets.inactive.fg_stroke = Stroke::new(1.0, TEXT);
    v.widgets.inactive.corner_radius = CornerRadius::same(6);

    v.widgets.hovered.bg_fill = Color32::from_rgba_unmultiplied(56, 189, 248, 38);
    v.widgets.hovered.weak_bg_fill = Color32::from_rgba_unmultiplied(56, 189, 248, 34);
    v.widgets.hovered.bg_stroke = Stroke::new(1.0, BORDER_HI);
    v.widgets.hovered.fg_stroke = Stroke::new(1.0, Color32::WHITE);
    v.widgets.hovered.corner_radius = CornerRadius::same(6);

    v.widgets.active.bg_fill = Color32::from_rgba_unmultiplied(56, 189, 248, 72);
    v.widgets.active.weak_bg_fill = Color32::from_rgba_unmultiplied(56, 189, 248, 68);
    v.widgets.active.bg_stroke = Stroke::new(1.0, ACCENT);
    v.widgets.active.fg_stroke = Stroke::new(1.0, Color32::WHITE);
    v.widgets.active.corner_radius = CornerRadius::same(6);

    v.selection.bg_fill = Color32::from_rgba_unmultiplied(56, 189, 248, 56);
    v.selection.stroke = Stroke::new(1.0, ACCENT);

    style.visuals = v;
    ctx.set_global_style(style);
}

/// Floating translucent glass panel frame used across HUD overlays.
pub fn glass_frame(padding: i8) -> Frame {
    Frame::NONE
        .fill(PANEL_BG)
        .stroke(Stroke::new(1.0, BORDER))
        .corner_radius(CornerRadius::same(10))
        .inner_margin(Margin::same(padding))
        .shadow(Shadow {
            offset: [0, 8],
            blur: 24,
            spread: 0,
            color: Color32::from_black_alpha(128),
        })
}

/// Highlighted floating frame for active modal command dialogs.
pub fn modal_frame(padding: i8) -> Frame {
    glass_frame(padding).stroke(Stroke::new(1.2, BORDER_HI))
}

/// Compact inner metric card frame.
pub fn metric_frame() -> Frame {
    Frame::NONE
        .fill(PANEL_CARD)
        .stroke(Stroke::new(1.0, BORDER))
        .corner_radius(CornerRadius::same(6))
        .inner_margin(Margin::symmetric(7, 5))
}

/// Converts a `[f32; 3]` RGB representation color to `(solid, tint_bg, border)`.
pub fn rep_colors(rgb: [f32; 3]) -> (Color32, Color32, Color32) {
    let r = (rgb[0] * 255.0).round() as u8;
    let g = (rgb[1] * 255.0).round() as u8;
    let b = (rgb[2] * 255.0).round() as u8;
    (
        Color32::from_rgb(r, g, b),
        Color32::from_rgba_unmultiplied(r, g, b, 36),
        Color32::from_rgba_unmultiplied(r, g, b, 120),
    )
}

/// Renders a crisp uppercase geometry-representation pill badge (`SOLID · BREP`, `CURVE · 3D`, etc.).
pub fn rep_pill(ui: &mut egui::Ui, rep: RepInfo) {
    let (solid, bg, border) = rep_colors(rep.rgb);
    Frame::NONE
        .fill(bg)
        .stroke(Stroke::new(1.0, border))
        .corner_radius(CornerRadius::same(4))
        .inner_margin(Margin::symmetric(5, 1))
        .show(ui, |ui| {
            ui.label(
                egui::RichText::new(rep.pill)
                    .monospace()
                    .strong()
                    .size(9.0)
                    .color(solid),
            )
            .on_hover_text(format!("{} — {}\n{}", rep.title, rep.topology, rep.math));
        });
}

/// Accent filled button helper (`fill` active or subtle tinted fill).
pub fn accent_button(
    ui: &mut egui::Ui,
    label: &str,
    bg: Color32,
    fg: Color32,
) -> egui::Response {
    ui.add(
        egui::Button::new(egui::RichText::new(label).strong().size(11.2).color(fg))
            .fill(bg)
            .stroke(Stroke::new(1.0, bg))
            .corner_radius(CornerRadius::same(6)),
    )
}

/// Subtle tinted pill button (e.g., contextual bottom action bar).
pub fn soft_button(ui: &mut egui::Ui, label: &str, accent: Color32) -> egui::Response {
    let bg = Color32::from_rgba_unmultiplied(accent.r(), accent.g(), accent.b(), 36);
    let border = Color32::from_rgba_unmultiplied(accent.r(), accent.g(), accent.b(), 120);
    ui.add(
        egui::Button::new(egui::RichText::new(label).strong().size(11.0).color(TEXT))
            .fill(bg)
            .stroke(Stroke::new(1.0, border))
            .corner_radius(CornerRadius::same(6)),
    )
}

/// Crisp section header row (`LEFT LABEL` + optional right accent tag).
pub fn section_header(ui: &mut egui::Ui, title: &str, right: Option<(&str, Color32)>) {
    ui.horizontal(|ui| {
        ui.label(
            egui::RichText::new(title.to_uppercase())
                .size(9.5)
                .strong()
                .color(MUTED),
        );
        if let Some((tag, col)) = right {
            ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
                ui.label(egui::RichText::new(tag).size(10.0).strong().color(col));
            });
        }
    });
}
