use eframe::egui::{self, Color32, CornerRadius, FontId, Frame, Margin, Shadow, Stroke, TextStyle, Visuals};

use crate::document::RepInfo;
use crate::icons::{CadIcon, icon_button};

// ===================== Semantic Accent Constants (compat & domain coding) =====================
pub const ACCENT: Color32 = Color32::from_rgb(58, 136, 238);
pub const TEAL: Color32 = Color32::from_rgb(38, 198, 178);
pub const ORANGE: Color32 = Color32::from_rgb(245, 140, 56);
pub const GOLD: Color32 = Color32::from_rgb(238, 184, 38);
pub const GREEN: Color32 = Color32::from_rgb(46, 196, 138);
pub const RED: Color32 = Color32::from_rgb(236, 96, 98);
pub const VIOLET: Color32 = Color32::from_rgb(156, 126, 245);

/// Active UI & 3D Viewport color theme mode.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum ThemeMode {
    Dark,
    Light,
}

impl ThemeMode {
    pub fn toggled(self) -> Self {
        match self {
            Self::Dark => Self::Light,
            Self::Light => Self::Dark,
        }
    }

    pub fn label(self) -> &'static str {
        match self {
            Self::Dark => "Dark Slate",
            Self::Light => "Daylight Studio",
        }
    }
}

/// Complete semantic design tokens for Aether Studio's UI surfaces, controls,
/// and native `wgpu` 3D viewport (architectural slate Dark + daylight CAD Light).
#[derive(Debug, Clone, Copy)]
pub struct StudioTheme {
    pub mode: ThemeMode,
    pub panel_bg: Color32,
    pub panel_header: Color32,
    pub card_bg: Color32,
    pub row_bg: Color32,
    pub border: Color32,
    pub border_hi: Color32,
    pub divider: Color32,
    pub control_fill: Color32,
    pub control_hover_fill: Color32,
    pub control_border: Color32,
    pub text: Color32,
    pub muted: Color32,
    pub accent: Color32,
    pub accent_ink: Color32,
    pub shadow_color: Color32,
    // 3D Viewport tokens (fed directly to WGSL shaders & edge pipelines)
    pub viewport_center: [f32; 3],
    pub viewport_edge: [f32; 3],
    pub grid_col: [f32; 4],
    pub edge_unselected: [f32; 4],
    pub tan_edge_unselected: [f32; 4],
    pub edge_selected: [f32; 4],
    pub tan_edge_selected: [f32; 4],
    pub edge_secondary: [f32; 4],
    pub tan_edge_secondary: [f32; 4],
}

impl StudioTheme {
    pub fn for_mode(mode: ThemeMode) -> Self {
        match mode {
            ThemeMode::Dark => Self {
                mode,
                panel_bg: Color32::from_rgba_unmultiplied(30, 34, 43, 242),
                panel_header: Color32::from_rgba_unmultiplied(40, 45, 56, 248),
                card_bg: Color32::from_rgba_unmultiplied(23, 27, 35, 236),
                row_bg: Color32::from_rgba_unmultiplied(255, 255, 255, 8),
                border: Color32::from_rgb(62, 69, 84),
                border_hi: Color32::from_rgb(58, 136, 238),
                divider: Color32::from_rgb(52, 58, 72),
                control_fill: Color32::from_rgb(26, 30, 38),
                control_hover_fill: Color32::from_rgba_unmultiplied(58, 136, 238, 42),
                control_border: Color32::from_rgb(72, 80, 96),
                text: Color32::from_rgb(232, 237, 245),
                muted: Color32::from_rgb(146, 158, 178),
                accent: Color32::from_rgb(58, 136, 238),
                accent_ink: Color32::from_rgb(248, 251, 255),
                shadow_color: Color32::from_black_alpha(110),
                // Cool architectural slate backdrop + high-clarity dark ink CAD edges
                viewport_center: [0.195, 0.222, 0.272],
                viewport_edge: [0.122, 0.140, 0.178],
                grid_col: [0.30, 0.35, 0.44, 0.34],
                edge_unselected: [0.06, 0.07, 0.09, 0.92],
                tan_edge_unselected: [0.33, 0.36, 0.41, 0.62],
                edge_selected: [0.22, 0.72, 0.99, 1.0],
                tan_edge_selected: [0.46, 0.84, 1.0, 0.76],
                edge_secondary: [0.99, 0.60, 0.22, 0.96],
                tan_edge_secondary: [0.99, 0.76, 0.44, 0.68],
            },
            ThemeMode::Light => Self {
                mode,
                panel_bg: Color32::from_rgba_unmultiplied(249, 250, 252, 246),
                panel_header: Color32::from_rgba_unmultiplied(238, 241, 246, 250),
                card_bg: Color32::from_rgb(242, 245, 249),
                row_bg: Color32::from_rgba_unmultiplied(15, 23, 42, 7),
                border: Color32::from_rgb(206, 214, 226),
                border_hi: Color32::from_rgb(37, 99, 235),
                divider: Color32::from_rgb(218, 224, 234),
                control_fill: Color32::from_rgb(255, 255, 255),
                control_hover_fill: Color32::from_rgba_unmultiplied(37, 99, 235, 26),
                control_border: Color32::from_rgb(184, 194, 209),
                text: Color32::from_rgb(26, 33, 46),
                muted: Color32::from_rgb(96, 108, 128),
                accent: Color32::from_rgb(37, 99, 235),
                accent_ink: Color32::from_rgb(255, 255, 255),
                shadow_color: Color32::from_black_alpha(36),
                // Crisp daylight drafting studio backdrop + razor-sharp graphite ink edges
                viewport_center: [0.945, 0.958, 0.976],
                viewport_edge: [0.835, 0.862, 0.902],
                grid_col: [0.56, 0.62, 0.70, 0.36],
                edge_unselected: [0.13, 0.15, 0.19, 0.92],
                tan_edge_unselected: [0.44, 0.48, 0.54, 0.60],
                edge_selected: [0.12, 0.44, 0.96, 1.0],
                tan_edge_selected: [0.28, 0.58, 0.96, 0.76],
                edge_secondary: [0.90, 0.44, 0.08, 0.96],
                tan_edge_secondary: [0.92, 0.60, 0.24, 0.68],
            },
        }
    }

    pub fn from_ctx(ctx: &egui::Context) -> Self {
        let mode = if ctx.global_style().visuals.dark_mode {
            ThemeMode::Dark
        } else {
            ThemeMode::Light
        };
        Self::for_mode(mode)
    }

    /// Translucent floating CAD surface frame (`8px` radius, crisp `1px` border).
    pub fn panel_frame(&self, padding: i8) -> Frame {
        Frame::NONE
            .fill(self.panel_bg)
            .stroke(Stroke::new(1.0, self.border))
            .corner_radius(CornerRadius::same(8))
            .inner_margin(Margin::same(padding))
            .shadow(Shadow {
                offset: [0, 6],
                blur: 18,
                spread: 0,
                color: self.shadow_color,
            })
    }

    /// Highlighted modal command dialog frame with crisp accent border.
    pub fn modal_frame(&self, padding: i8) -> Frame {
        self.panel_frame(padding)
            .stroke(Stroke::new(1.3, self.border_hi))
    }

    /// Subtle inner card frame for readouts, metrics, and sub-sections.
    pub fn metric_frame(&self) -> Frame {
        Frame::NONE
            .fill(self.card_bg)
            .stroke(Stroke::new(1.0, self.divider))
            .corner_radius(CornerRadius::same(6))
            .inner_margin(Margin::symmetric(8, 5))
    }

    /// Crisp ink color with strong contrast against `bg`.
    pub fn contrast_ink(bg: Color32) -> Color32 {
        let lum = 0.299 * f32::from(bg.r()) + 0.587 * f32::from(bg.g()) + 0.114 * f32::from(bg.b());
        if lum > 158.0 {
            Color32::from_rgb(16, 22, 32)
        } else {
            Color32::from_rgb(248, 251, 255)
        }
    }
}

/// Installs Aether Studio's crisp architectural CAD theme (`Dark` or `Light`) onto `egui::Context`.
pub fn apply_studio_theme(ctx: &egui::Context, mode: ThemeMode) {
    let t = StudioTheme::for_mode(mode);
    let mut style = (*ctx.global_style()).clone();
    style.text_styles.insert(TextStyle::Body, FontId::proportional(12.0));
    style.text_styles.insert(TextStyle::Button, FontId::proportional(11.3));
    style.text_styles.insert(TextStyle::Small, FontId::proportional(10.0));
    style.text_styles.insert(TextStyle::Monospace, FontId::monospace(10.8));
    style.text_styles.insert(TextStyle::Heading, FontId::proportional(13.0));

    style.spacing.item_spacing = egui::vec2(6.0, 5.0);
    style.spacing.button_padding = egui::vec2(8.0, 4.5);
    style.spacing.interact_size.y = 24.0;
    style.spacing.slider_width = 148.0;

    let mut v = match mode {
        ThemeMode::Dark => Visuals::dark(),
        ThemeMode::Light => Visuals::light(),
    };
    v.panel_fill = t.panel_bg;
    v.window_fill = t.panel_bg;
    v.window_corner_radius = CornerRadius::same(8);
    v.window_stroke = Stroke::new(1.0, t.border);
    v.window_shadow = Shadow {
        offset: [0, 8],
        blur: 20,
        spread: 0,
        color: t.shadow_color,
    };
    v.extreme_bg_color = t.control_fill;
    v.faint_bg_color = t.row_bg;
    v.override_text_color = Some(t.text);

    v.widgets.noninteractive.bg_fill = t.card_bg;
    v.widgets.noninteractive.bg_stroke = Stroke::new(1.0, t.divider);
    v.widgets.noninteractive.fg_stroke = Stroke::new(1.0, t.text);
    v.widgets.noninteractive.corner_radius = CornerRadius::same(6);

    v.widgets.inactive.bg_fill = t.control_fill;
    v.widgets.inactive.weak_bg_fill = t.control_fill;
    v.widgets.inactive.bg_stroke = Stroke::new(1.0, t.control_border);
    v.widgets.inactive.fg_stroke = Stroke::new(1.0, t.text);
    v.widgets.inactive.corner_radius = CornerRadius::same(6);

    v.widgets.hovered.bg_fill = t.control_hover_fill;
    v.widgets.hovered.weak_bg_fill = t.control_hover_fill;
    v.widgets.hovered.bg_stroke = Stroke::new(1.0, t.border_hi);
    v.widgets.hovered.fg_stroke = Stroke::new(1.0, t.text);
    v.widgets.hovered.corner_radius = CornerRadius::same(6);

    v.widgets.active.bg_fill = t.accent;
    v.widgets.active.weak_bg_fill = t.accent;
    v.widgets.active.bg_stroke = Stroke::new(1.0, t.accent);
    v.widgets.active.fg_stroke = Stroke::new(1.0, t.accent_ink);
    v.widgets.active.corner_radius = CornerRadius::same(6);

    v.selection.bg_fill = Color32::from_rgba_unmultiplied(t.accent.r(), t.accent.g(), t.accent.b(), 54);
    v.selection.stroke = Stroke::new(1.0, t.accent);

    style.visuals = v;
    ctx.set_global_style(style);
}

/// Renders a crisp `1px` hairline horizontal divider inside a panel or card.
pub fn hairline(ui: &mut egui::Ui, theme: &StudioTheme) {
    let (rect, _) = ui.allocate_exact_size(egui::vec2(ui.available_width().max(8.0), 5.0), egui::Sense::hover());
    let y = rect.center().y.round();
    ui.painter().line_segment(
        [egui::pos2(rect.left(), y), egui::pos2(rect.right(), y)],
        Stroke::new(1.0, theme.divider),
    );
}

/// Renders a SolidCraft-inspired tinted panel header band with crisp title & optional right badge.
pub fn card_header_band(
    ui: &mut egui::Ui,
    theme: &StudioTheme,
    title: &str,
    badge: Option<(&str, Color32)>,
) {
    Frame::NONE
        .fill(theme.panel_header)
        .stroke(Stroke::new(1.0, theme.divider))
        .corner_radius(CornerRadius::same(6))
        .inner_margin(Margin::symmetric(8, 5))
        .show(ui, |ui| {
            ui.horizontal(|ui| {
                ui.label(
                    egui::RichText::new(title)
                        .strong()
                        .size(11.6)
                        .color(theme.text),
                );
                if let Some((tag, col)) = badge {
                    ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
                        Frame::NONE
                            .fill(Color32::from_rgba_unmultiplied(col.r(), col.g(), col.b(), 30))
                            .stroke(Stroke::new(1.0, Color32::from_rgba_unmultiplied(col.r(), col.g(), col.b(), 110)))
                            .corner_radius(CornerRadius::same(4))
                            .inner_margin(Margin::symmetric(5, 1))
                            .show(ui, |ui| {
                                ui.label(egui::RichText::new(tag).monospace().strong().size(9.4).color(col));
                            });
                    });
                }
            });
        });
}

/// Compact Selection Action Banner (inspired by SolidCraft's selection strip):
/// shows active selection summary + divided vector Clear `✕` button. Returns `true` if Clear clicked.
pub fn selection_banner(
    ui: &mut egui::Ui,
    theme: &StudioTheme,
    label: &str,
    accent: Color32,
) -> bool {
    let mut clear_clicked = false;
    Frame::NONE
        .fill(Color32::from_rgba_unmultiplied(accent.r(), accent.g(), accent.b(), 24))
        .stroke(Stroke::new(1.0, Color32::from_rgba_unmultiplied(accent.r(), accent.g(), accent.b(), 115)))
        .corner_radius(CornerRadius::same(6))
        .inner_margin(Margin::symmetric(8, 4))
        .show(ui, |ui| {
            ui.horizontal(|ui| {
                let (dot_r, _) = ui.allocate_exact_size(egui::vec2(8.0, 8.0), egui::Sense::hover());
                ui.painter().circle_filled(dot_r.center(), 3.2, accent);
                ui.label(
                    egui::RichText::new(label)
                        .strong()
                        .size(10.8)
                        .color(theme.text),
                );
                ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
                    if icon_button(ui, theme, CadIcon::Close, 18.0, Some(theme.muted), false, "Clear Selection (Esc)")
                        .clicked()
                    {
                        clear_clicked = true;
                    }
                });
            });
        });
    clear_clicked
}

/// Converts a `[f32; 3]` RGB representation color to `(solid, tint_bg, border)`.
pub fn rep_colors(rgb: [f32; 3]) -> (Color32, Color32, Color32) {
    let r = (rgb[0] * 255.0).round() as u8;
    let g = (rgb[1] * 255.0).round() as u8;
    let b = (rgb[2] * 255.0).round() as u8;
    (
        Color32::from_rgb(r, g, b),
        Color32::from_rgba_unmultiplied(r, g, b, 30),
        Color32::from_rgba_unmultiplied(r, g, b, 120),
    )
}

/// Renders a crisp uppercase geometry-representation pill badge (`SOLID · BREP`, `CURVE · 3D`, etc.).
pub fn rep_pill(ui: &mut egui::Ui, rep: RepInfo) {
    let (solid, bg, border) = rep_colors(rep.rgb);
    let theme = StudioTheme::from_ctx(ui.ctx());
    let text_col = if theme.mode == ThemeMode::Light {
        // Darken bright pastels slightly on light cards for crisp WCAG contrast
        Color32::from_rgb(
            (f32::from(solid.r()) * 0.72) as u8,
            (f32::from(solid.g()) * 0.72) as u8,
            (f32::from(solid.b()) * 0.72) as u8,
        )
    } else {
        solid
    };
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
                    .size(8.8)
                    .color(text_col),
            )
            .on_hover_text(format!("{} — {}\n{}", rep.title, rep.topology, rep.math));
        });
}

/// Accent filled button helper with automatic readable foreground contrast.
pub fn accent_button(
    ui: &mut egui::Ui,
    label: &str,
    bg: Color32,
    fg: Color32,
) -> egui::Response {
    let theme = StudioTheme::from_ctx(ui.ctx());
    let is_neutral = bg == theme.control_fill;
    let stroke_col = if is_neutral { theme.control_border } else { bg };
    let text_col = if is_neutral { theme.text } else { fg };
    ui.add(
        egui::Button::new(egui::RichText::new(label).strong().size(11.0).color(text_col))
            .fill(bg)
            .stroke(Stroke::new(1.0, stroke_col))
            .corner_radius(CornerRadius::same(6)),
    )
    .on_hover_cursor(egui::CursorIcon::PointingHand)
}

/// Toggle pill/segmented button that adapts cleanly to Dark & Light themes.
pub fn toggle_button(
    ui: &mut egui::Ui,
    theme: &StudioTheme,
    label: &str,
    active: bool,
    active_bg: Color32,
) -> egui::Response {
    let bg = if active { active_bg } else { theme.control_fill };
    let fg = if active {
        StudioTheme::contrast_ink(active_bg)
    } else {
        theme.text
    };
    let border = if active { active_bg } else { theme.control_border };
    ui.add(
        egui::Button::new(egui::RichText::new(label).strong().size(10.8).color(fg))
            .fill(bg)
            .stroke(Stroke::new(1.0, border))
            .corner_radius(CornerRadius::same(6)),
    )
    .on_hover_cursor(egui::CursorIcon::PointingHand)
}

/// Subtle tinted pill button (contextual bottom action bar & inspector quick actions).
pub fn soft_button(ui: &mut egui::Ui, label: &str, accent: Color32) -> egui::Response {
    let theme = StudioTheme::from_ctx(ui.ctx());
    let alpha = if theme.mode == ThemeMode::Light { 26 } else { 34 };
    let bg = Color32::from_rgba_unmultiplied(accent.r(), accent.g(), accent.b(), alpha);
    let border = Color32::from_rgba_unmultiplied(accent.r(), accent.g(), accent.b(), 125);
    ui.add(
        egui::Button::new(egui::RichText::new(label).strong().size(10.8).color(theme.text))
            .fill(bg)
            .stroke(Stroke::new(1.0, border))
            .corner_radius(CornerRadius::same(6)),
    )
    .on_hover_cursor(egui::CursorIcon::PointingHand)
}

/// Crisp section header row (`LEFT LABEL` + optional right accent tag), theme-aware.
pub fn section_header(ui: &mut egui::Ui, title: &str, right: Option<(&str, Color32)>) {
    let theme = StudioTheme::from_ctx(ui.ctx());
    ui.add_space(2.0);
    ui.horizontal(|ui| {
        ui.label(
            egui::RichText::new(title.to_uppercase())
                .size(9.4)
                .strong()
                .color(theme.muted),
        );
        if let Some((tag, col)) = right {
            ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
                ui.label(egui::RichText::new(tag).monospace().size(9.8).strong().color(col));
            });
        }
    });
}
