use std::sync::Arc;

use eframe::egui::{
    self, Color32, CornerRadius, FontData, FontDefinitions, FontFamily, FontId, Frame, Margin,
    Shadow, Stroke, TextStyle, Visuals,
};

use crate::document::RepInfo;
use crate::icons::{CadIcon, icon_button};
use crate::workbenches::{FormulaSheetState, LengthUnit};

/// Temporary `egui::Context` key caching the active `ThemePreset` so helper widgets
/// (`StudioTheme::from_ctx`) stay faithful in Dark Slate, Daylight, Graphite & Blueprint.
const THEME_PRESET_CTX_KEY: &str = "aether_studio_theme_preset";

/// Embedded IBM Plex Sans Variable font (SIL Open Font License 1.1).
const IBM_PLEX_SANS: &[u8] = include_bytes!("../assets/fonts/ibm-plex-sans/IBMPlexSans-Variable.ttf");
/// Embedded IBM Plex Mono Regular font (SIL Open Font License 1.1).
const IBM_PLEX_MONO: &[u8] = include_bytes!("../assets/fonts/ibm-plex-mono/IBMPlexMono-Regular.ttf");

/// Installs IBM Plex Sans (Proportional) and IBM Plex Mono (Monospace) while preserving
/// egui's built-in symbol/emoji fallbacks at the tail of each font family.
pub fn install_studio_fonts(ctx: &egui::Context) {
    let mut fonts = FontDefinitions::default();
    fonts.font_data.insert(
        "ibm-plex-sans".to_owned(),
        Arc::new(FontData::from_static(IBM_PLEX_SANS)),
    );
    fonts.font_data.insert(
        "ibm-plex-mono".to_owned(),
        Arc::new(FontData::from_static(IBM_PLEX_MONO)),
    );
    fonts
        .families
        .entry(FontFamily::Proportional)
        .or_default()
        .insert(0, "ibm-plex-sans".to_owned());
    fonts
        .families
        .entry(FontFamily::Monospace)
        .or_default()
        .insert(0, "ibm-plex-mono".to_owned());
    ctx.set_fonts(fonts);
}

// ===================== Semantic Accent Constants (compat & domain coding) =====================
pub const ACCENT: Color32 = Color32::from_rgb(56, 139, 253);
pub const TEAL: Color32 = Color32::from_rgb(38, 198, 178);
pub const ORANGE: Color32 = Color32::from_rgb(245, 140, 56);
pub const GOLD: Color32 = Color32::from_rgb(238, 184, 38);
pub const GREEN: Color32 = Color32::from_rgb(46, 196, 138);
pub const RED: Color32 = Color32::from_rgb(236, 96, 98);
pub const VIOLET: Color32 = Color32::from_rgb(156, 126, 245);

/// Active UI & 3D Viewport color polarity.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum ThemeMode {
    Dark,
    Light,
}

impl ThemeMode {
    #[allow(dead_code)]
    pub fn toggled(self) -> Self {
        match self {
            Self::Dark => Self::Light,
            Self::Light => Self::Dark,
        }
    }

    #[allow(dead_code)]
    pub fn label(self) -> &'static str {
        match self {
            Self::Dark => "Dark Slate",
            Self::Light => "Daylight Studio",
        }
    }
}

/// Built-in commercial CAD studio color palettes (Dark Slate, Daylight Studio, Graphite, Blueprint).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub enum ThemePreset {
    #[default]
    DarkSlate,
    DaylightStudio,
    Graphite,
    Blueprint,
}

impl ThemePreset {
    pub const ALL: [Self; 4] = [
        Self::DarkSlate,
        Self::DaylightStudio,
        Self::Graphite,
        Self::Blueprint,
    ];

    pub fn label(self) -> &'static str {
        match self {
            Self::DarkSlate => "Dark Slate",
            Self::DaylightStudio => "Daylight Studio",
            Self::Graphite => "Graphite Carbon",
            Self::Blueprint => "CAD Blueprint",
        }
    }

    pub fn polarity(self) -> ThemeMode {
        match self {
            Self::DaylightStudio => ThemeMode::Light,
            Self::DarkSlate | Self::Graphite | Self::Blueprint => ThemeMode::Dark,
        }
    }
}

/// Complete semantic design tokens for Aether Studio's UI surfaces, controls,
/// and native `wgpu` 3D viewport.
#[derive(Debug, Clone, Copy)]
pub struct StudioTheme {
    pub mode: ThemeMode,
    pub app_bar_bg: Color32,
    pub ribbon_bg: Color32,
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
            ThemeMode::Dark => Self::for_preset(ThemePreset::DarkSlate),
            ThemeMode::Light => Self::for_preset(ThemePreset::DaylightStudio),
        }
    }

    pub fn for_preset(preset: ThemePreset) -> Self {
        match preset {
            ThemePreset::DarkSlate => Self {
                mode: ThemeMode::Dark,
                app_bar_bg: Color32::from_rgb(24, 28, 36),
                ribbon_bg: Color32::from_rgb(33, 38, 48),
                panel_bg: Color32::from_rgba_unmultiplied(31, 36, 46, 245),
                panel_header: Color32::from_rgba_unmultiplied(39, 45, 57, 250),
                card_bg: Color32::from_rgba_unmultiplied(24, 28, 36, 238),
                row_bg: Color32::from_rgba_unmultiplied(255, 255, 255, 7),
                border: Color32::from_rgb(56, 63, 78),
                border_hi: Color32::from_rgb(56, 139, 253),
                divider: Color32::from_rgb(47, 53, 66),
                control_fill: Color32::from_rgb(25, 29, 37),
                control_hover_fill: Color32::from_rgba_unmultiplied(56, 139, 253, 40),
                control_border: Color32::from_rgb(66, 74, 90),
                text: Color32::from_rgb(232, 238, 246),
                muted: Color32::from_rgb(142, 154, 174),
                accent: Color32::from_rgb(56, 139, 253),
                accent_ink: Color32::from_rgb(248, 251, 255),
                shadow_color: Color32::from_black_alpha(115),
                // Signature cool blue-slate CAD viewport (#2e3440 center -> #222731 edge)
                viewport_center: [0.215, 0.242, 0.295],
                viewport_edge: [0.145, 0.165, 0.205],
                grid_col: [0.32, 0.37, 0.46, 0.34],
                edge_unselected: [0.06, 0.07, 0.09, 0.94],
                tan_edge_unselected: [0.33, 0.36, 0.42, 0.62],
                edge_selected: [0.22, 0.72, 0.99, 1.0],
                tan_edge_selected: [0.46, 0.84, 1.0, 0.76],
                edge_secondary: [0.99, 0.60, 0.22, 0.96],
                tan_edge_secondary: [0.99, 0.76, 0.44, 0.68],
            },
            ThemePreset::DaylightStudio => Self {
                mode: ThemeMode::Light,
                app_bar_bg: Color32::from_rgb(27, 32, 42),
                ribbon_bg: Color32::from_rgb(248, 250, 252),
                panel_bg: Color32::from_rgba_unmultiplied(255, 255, 255, 248),
                panel_header: Color32::from_rgba_unmultiplied(243, 246, 250, 252),
                card_bg: Color32::from_rgb(245, 247, 251),
                row_bg: Color32::from_rgba_unmultiplied(15, 23, 42, 6),
                border: Color32::from_rgb(212, 220, 232),
                border_hi: Color32::from_rgb(37, 99, 235),
                divider: Color32::from_rgb(224, 230, 239),
                control_fill: Color32::from_rgb(255, 255, 255),
                control_hover_fill: Color32::from_rgba_unmultiplied(37, 99, 235, 22),
                control_border: Color32::from_rgb(190, 200, 214),
                text: Color32::from_rgb(24, 32, 46),
                muted: Color32::from_rgb(94, 107, 126),
                accent: Color32::from_rgb(37, 99, 235),
                accent_ink: Color32::from_rgb(255, 255, 255),
                shadow_color: Color32::from_black_alpha(30),
                // Crisp daylight drafting studio backdrop + razor-sharp graphite ink edges
                viewport_center: [0.948, 0.962, 0.980],
                viewport_edge: [0.855, 0.882, 0.918],
                grid_col: [0.58, 0.64, 0.72, 0.34],
                edge_unselected: [0.13, 0.15, 0.19, 0.92],
                tan_edge_unselected: [0.44, 0.48, 0.54, 0.60],
                edge_selected: [0.12, 0.44, 0.96, 1.0],
                tan_edge_selected: [0.28, 0.58, 0.96, 0.76],
                edge_secondary: [0.90, 0.44, 0.08, 0.96],
                tan_edge_secondary: [0.92, 0.60, 0.24, 0.68],
            },
            ThemePreset::Graphite => Self {
                mode: ThemeMode::Dark,
                app_bar_bg: Color32::from_rgb(22, 23, 26),
                ribbon_bg: Color32::from_rgb(32, 34, 38),
                panel_bg: Color32::from_rgba_unmultiplied(32, 34, 38, 245),
                panel_header: Color32::from_rgba_unmultiplied(40, 42, 47, 250),
                card_bg: Color32::from_rgba_unmultiplied(24, 26, 29, 238),
                row_bg: Color32::from_rgba_unmultiplied(255, 255, 255, 7),
                border: Color32::from_rgb(58, 61, 68),
                border_hi: Color32::from_rgb(56, 189, 248),
                divider: Color32::from_rgb(48, 50, 56),
                control_fill: Color32::from_rgb(25, 27, 30),
                control_hover_fill: Color32::from_rgba_unmultiplied(56, 189, 248, 36),
                control_border: Color32::from_rgb(68, 72, 80),
                text: Color32::from_rgb(235, 237, 240),
                muted: Color32::from_rgb(148, 153, 162),
                accent: Color32::from_rgb(56, 189, 248),
                accent_ink: Color32::from_rgb(14, 18, 24),
                shadow_color: Color32::from_black_alpha(120),
                viewport_center: [0.20, 0.21, 0.23],
                viewport_edge: [0.125, 0.132, 0.145],
                grid_col: [0.34, 0.36, 0.40, 0.34],
                edge_unselected: [0.05, 0.06, 0.07, 0.94],
                tan_edge_unselected: [0.34, 0.36, 0.39, 0.60],
                edge_selected: [0.22, 0.78, 0.99, 1.0],
                tan_edge_selected: [0.46, 0.86, 1.0, 0.76],
                edge_secondary: [0.99, 0.60, 0.22, 0.96],
                tan_edge_secondary: [0.99, 0.76, 0.44, 0.68],
            },
            ThemePreset::Blueprint => Self {
                mode: ThemeMode::Dark,
                app_bar_bg: Color32::from_rgb(12, 24, 42),
                ribbon_bg: Color32::from_rgb(18, 35, 59),
                panel_bg: Color32::from_rgba_unmultiplied(16, 32, 54, 246),
                panel_header: Color32::from_rgba_unmultiplied(22, 42, 70, 250),
                card_bg: Color32::from_rgba_unmultiplied(12, 26, 46, 240),
                row_bg: Color32::from_rgba_unmultiplied(160, 210, 255, 10),
                border: Color32::from_rgb(44, 78, 120),
                border_hi: Color32::from_rgb(96, 188, 255),
                divider: Color32::from_rgb(34, 62, 98),
                control_fill: Color32::from_rgb(14, 28, 48),
                control_hover_fill: Color32::from_rgba_unmultiplied(96, 188, 255, 40),
                control_border: Color32::from_rgb(56, 94, 140),
                text: Color32::from_rgb(232, 244, 255),
                muted: Color32::from_rgb(138, 174, 214),
                accent: Color32::from_rgb(96, 188, 255),
                accent_ink: Color32::from_rgb(10, 22, 38),
                shadow_color: Color32::from_black_alpha(125),
                viewport_center: [0.11, 0.21, 0.35],
                viewport_edge: [0.065, 0.135, 0.245],
                grid_col: [0.42, 0.68, 0.96, 0.34],
                edge_unselected: [0.85, 0.94, 1.0, 0.90],
                tan_edge_unselected: [0.54, 0.74, 0.94, 0.58],
                edge_selected: [1.0, 0.86, 0.25, 1.0],
                tan_edge_selected: [1.0, 0.92, 0.50, 0.76],
                edge_secondary: [0.35, 0.95, 0.78, 0.96],
                tan_edge_secondary: [0.55, 0.96, 0.86, 0.68],
            },
        }
    }

    pub fn from_ctx(ctx: &egui::Context) -> Self {
        if let Some(preset) = ctx.data(|d| d.get_temp::<ThemePreset>(egui::Id::unique(THEME_PRESET_CTX_KEY))) {
            return Self::for_preset(preset);
        }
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

    /// Returns a contrast-safe foreground/border version of a semantic accent color (`GOLD`,
    /// `TEAL`, `GREEN`, `ORANGE`, etc.) so badges, headers, and pills stay WCAG-legible on
    /// `DaylightStudio` light panels while keeping full vibrancy in dark presets.
    pub fn readable_accent(&self, col: Color32) -> Color32 {
        if self.mode == ThemeMode::Dark {
            return col;
        }
        let lum = 0.299 * f32::from(col.r()) + 0.587 * f32::from(col.g()) + 0.114 * f32::from(col.b());
        if lum <= 118.0 {
            return col;
        }
        let scale = (108.0 / lum).clamp(0.56, 0.78);
        Color32::from_rgba_unmultiplied(
            (f32::from(col.r()) * scale).round() as u8,
            (f32::from(col.g()) * scale).round() as u8,
            (f32::from(col.b()) * scale).round() as u8,
            col.a(),
        )
    }
}

/// Installs Aether Studio's crisp architectural CAD theme (`Dark` or `Light`) onto `egui::Context`.
#[allow(dead_code)]
pub fn apply_studio_theme(ctx: &egui::Context, mode: ThemeMode) {
    let preset = match mode {
        ThemeMode::Dark => ThemePreset::DarkSlate,
        ThemeMode::Light => ThemePreset::DaylightStudio,
    };
    apply_studio_preset(ctx, preset);
}

/// Installs any named `ThemePreset` onto `egui::Context`.
pub fn apply_studio_preset(ctx: &egui::Context, preset: ThemePreset) {
    ctx.data_mut(|d| d.insert_temp(egui::Id::unique(THEME_PRESET_CTX_KEY), preset));
    let t = StudioTheme::for_preset(preset);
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
    style.spacing.tooltip_width = 320.0;
    style.spacing.scroll.floating = true;
    style.spacing.scroll.bar_width = 6.0;
    style.spacing.scroll.handle_min_length = 24.0;
    style.spacing.scroll.floating_width = 3.0;
    style.spacing.scroll.floating_allocated_width = 0.0;

    let mut v = match t.mode {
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

    v.widgets.open.bg_fill = t.control_hover_fill;
    v.widgets.open.weak_bg_fill = t.control_hover_fill;
    v.widgets.open.bg_stroke = Stroke::new(1.0, t.border_hi);
    v.widgets.open.fg_stroke = Stroke::new(1.0, t.text);
    v.widgets.open.corner_radius = CornerRadius::same(6);

    v.popup_shadow = Shadow {
        offset: [0, 6],
        blur: 16,
        spread: 0,
        color: t.shadow_color,
    };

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
                    let ink = theme.readable_accent(col);
                    let fill_alpha = if theme.mode == ThemeMode::Light { 24 } else { 30 };
                    ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
                        Frame::NONE
                            .fill(Color32::from_rgba_unmultiplied(ink.r(), ink.g(), ink.b(), fill_alpha))
                            .stroke(Stroke::new(1.0, Color32::from_rgba_unmultiplied(ink.r(), ink.g(), ink.b(), 115)))
                            .corner_radius(CornerRadius::same(4))
                            .inner_margin(Margin::symmetric(5, 1))
                            .show(ui, |ui| {
                                ui.label(egui::RichText::new(tag).monospace().strong().size(9.4).color(ink));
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
    let ink = theme.readable_accent(accent);
    Frame::NONE
        .fill(Color32::from_rgba_unmultiplied(ink.r(), ink.g(), ink.b(), 24))
        .stroke(Stroke::new(1.0, Color32::from_rgba_unmultiplied(ink.r(), ink.g(), ink.b(), 118)))
        .corner_radius(CornerRadius::same(6))
        .inner_margin(Margin::symmetric(8, 4))
        .show(ui, |ui| {
            ui.horizontal(|ui| {
                let (dot_r, _) = ui.allocate_exact_size(egui::vec2(8.0, 8.0), egui::Sense::hover());
                ui.painter().circle_filled(dot_r.center(), 3.2, ink);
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
    let text_col = theme.readable_accent(solid);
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
    let ink = theme.readable_accent(accent);
    let alpha = if theme.mode == ThemeMode::Light { 24 } else { 34 };
    let bg = Color32::from_rgba_unmultiplied(ink.r(), ink.g(), ink.b(), alpha);
    let border = Color32::from_rgba_unmultiplied(ink.r(), ink.g(), ink.b(), 128);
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
            let ink = theme.readable_accent(col);
            ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
                ui.label(egui::RichText::new(tag).monospace().size(9.8).strong().color(ink));
            });
        }
    });
}

/// Crisp `<kbd>` keyboard shortcut keycap pill for Command Palette, Help Modals, and hints.
pub fn kbd_badge(ui: &mut egui::Ui, theme: &StudioTheme, keys: &str, accent: Option<Color32>) {
    let fg = accent.map(|c| theme.readable_accent(c)).unwrap_or(theme.text);
    Frame::NONE
        .fill(theme.control_fill)
        .stroke(Stroke::new(1.0, theme.control_border))
        .corner_radius(CornerRadius::same(4))
        .inner_margin(Margin::symmetric(5, 1))
        .show(ui, |ui| {
            ui.label(egui::RichText::new(keys).monospace().strong().size(9.6).color(fg));
        });
}

/// Commercial CAD 2-column property row: fixed-width left label (`96 px`) + right-aligned control.
pub fn prop_row<R>(
    ui: &mut egui::Ui,
    theme: &StudioTheme,
    label: &str,
    add_control: impl FnOnce(&mut egui::Ui) -> R,
) -> R {
    ui.horizontal(|ui| {
        ui.add_sized(
            egui::Vec2::new(96.0, 20.0),
            egui::Label::new(egui::RichText::new(label).size(10.6).color(theme.muted)),
        );
        add_control(ui)
    })
    .inner
}

/// Sticky CAD Tool Dialog footer (`Cancel | Apply`) matching SolidCraft / Fusion dialog layout.
pub fn dialog_footer(
    ui: &mut egui::Ui,
    theme: &StudioTheme,
    apply_label: &str,
    apply_accent: Color32,
) -> (bool, bool) {
    hairline(ui, theme);
    let mut cancel = false;
    let mut apply = false;
    ui.columns(2, |c| {
        if accent_button(&mut c[0], "Cancel", theme.control_fill, theme.text).clicked() {
            cancel = true;
        }
        if accent_button(
            &mut c[1],
            apply_label,
            apply_accent,
            StudioTheme::contrast_ink(apply_accent),
        )
        .clicked()
        {
            apply = true;
        }
    });
    (cancel, apply)
}

/// Unit-aware CAD slider: displays `kernel_val * unit.factor()` with the active `LengthUnit`
/// suffix (`mm`, `cm`, `m`, `in`) and converts user edits cleanly back into kernel units.
pub fn unit_slider(
    ui: &mut egui::Ui,
    kernel_val: &mut f64,
    kernel_range: std::ops::RangeInclusive<f64>,
    unit: LengthUnit,
) -> egui::Response {
    let f = unit.factor().max(1e-9);
    let k_lo = (*kernel_range.start()).min(*kernel_val);
    let k_hi = (*kernel_range.end()).max(*kernel_val);
    let mut disp = *kernel_val * f;
    let lo = k_lo * f;
    let hi = k_hi * f;
    let resp = ui.add(
        egui::Slider::new(&mut disp, lo..=hi)
            .suffix(format!(" {}", unit.suffix()))
            .max_decimals(3),
    );
    if resp.changed() {
        *kernel_val = (disp / f).clamp(k_lo, k_hi);
    }
    resp
}

/// Unit-aware CAD slider paired with a compact `fx` popover picker & inline algebraic expression
/// evaluator powered directly by `FormulaSheetState` (`ParamSheet`).
pub fn unit_slider_fx(
    ui: &mut egui::Ui,
    kernel_val: &mut f64,
    kernel_range: std::ops::RangeInclusive<f64>,
    unit: LengthUnit,
    formulas: &FormulaSheetState,
    id_salt: &str,
) -> egui::Response {
    let f = unit.factor().max(1e-9);
    let u_lbl = unit.suffix();
    ui.horizontal(|ui| {
        ui.spacing_mut().item_spacing.x = 3.0;
        let prev_w = ui.spacing().slider_width;
        ui.spacing_mut().slider_width = 76.0;
        let mut resp = unit_slider(ui, kernel_val, kernel_range.clone(), unit);
        ui.spacing_mut().slider_width = prev_w;

        let expr_id = egui::Id::unique(("aether_fx_expr", id_salt));
        let err_id = egui::Id::unique(("aether_fx_err", id_salt));
        let fx_col = StudioTheme::from_ctx(ui.ctx()).readable_accent(TEAL);
        let menu_resp = ui.menu_button(
            egui::RichText::new("fx").monospace().strong().size(9.4).color(fx_col),
            |ui| {
                ui.set_min_width(214.0);
                ui.label(
                    egui::RichText::new("DRIVE FROM fx FORMULA SHEET")
                        .size(9.0)
                        .strong()
                        .color(StudioTheme::from_ctx(ui.ctx()).muted),
                );
                let mut expr_buf: String = ui
                    .ctx()
                    .data(|d| d.get_temp::<String>(expr_id))
                    .unwrap_or_default();
                let mut err_msg: Option<String> = ui.ctx().data(|d| d.get_temp::<String>(err_id));

                let mut apply_expr = false;
                ui.horizontal(|ui| {
                    let te = ui.add(
                        egui::TextEdit::singleline(&mut expr_buf)
                            .desired_width(148.0)
                            .hint_text("=base_w / 10"),
                    );
                    if te.lost_focus() && ui.input(|i| i.key_pressed(egui::Key::Enter)) {
                        apply_expr = true;
                    }
                    if ui.small_button("=").on_hover_text("Evaluate & Apply Expression").clicked() {
                        apply_expr = true;
                    }
                });
                if apply_expr {
                    match formulas.eval_expr(&expr_buf) {
                        Ok(v) => {
                            let clamped = if *kernel_range.start() >= 0.0 {
                                v.max((*kernel_range.start()).min(0.05))
                            } else {
                                v
                            };
                            *kernel_val = clamped;
                            err_msg = None;
                            resp.mark_changed();
                            ui.close();
                        }
                        Err(e) => {
                            err_msg = Some(e);
                        }
                    }
                }
                if let Some(ref err) = err_msg {
                    ui.label(egui::RichText::new(err).size(9.2).color(RED));
                }
                ui.ctx().data_mut(|d| {
                    d.insert_temp(expr_id, expr_buf);
                    if let Some(e) = err_msg {
                        d.insert_temp(err_id, e);
                    } else {
                        d.remove_temp::<String>(err_id);
                    }
                });

                if !formulas.rows.is_empty() {
                    ui.separator();
                    for row in &formulas.rows {
                        let name = row.name.trim();
                        if let Some(&val) = formulas.evaluated.get(name) {
                            let lbl = format!("{name}  =  {:.2} {u_lbl}", val * f);
                            if ui
                                .button(egui::RichText::new(lbl).monospace().size(10.0))
                                .on_hover_text(format!("{} = {}", name, row.expr))
                                .clicked()
                            {
                                *kernel_val = if *kernel_range.start() >= 0.0 {
                                    val.max((*kernel_range.start()).min(0.05))
                                } else {
                                    val
                                };
                                resp.mark_changed();
                                ui.close();
                            }
                        }
                    }
                }
            },
        );
        menu_resp.response.on_hover_text("Bind variable or algebraic formula from fx Parameter Sheet");
        resp
    })
    .inner
}

/// Unit-aware CAD `DragValue`: displays `kernel_val * unit.factor()` with optional prefix & unit
/// suffix, writing edits cleanly back into kernel units.
pub fn unit_drag(
    ui: &mut egui::Ui,
    kernel_val: &mut f64,
    speed_kernel: f64,
    kernel_range: Option<std::ops::RangeInclusive<f64>>,
    prefix: &str,
    unit: LengthUnit,
    show_suffix: bool,
) -> egui::Response {
    let f = unit.factor().max(1e-9);
    let mut disp = *kernel_val * f;
    let mut dv = egui::DragValue::new(&mut disp)
        .speed((speed_kernel * f).max(1e-4))
        .max_decimals(3);
    if !prefix.is_empty() {
        dv = dv.prefix(prefix);
    }
    if show_suffix {
        dv = dv.suffix(format!(" {}", unit.suffix()));
    }
    if let Some(ref r) = kernel_range {
        dv = dv.range((*r.start() * f)..=(*r.end() * f));
    }
    let resp = ui.add(dv);
    if resp.changed() {
        let mut next = disp / f;
        if let Some(ref r) = kernel_range {
            next = next.clamp(*r.start(), *r.end());
        }
        *kernel_val = next;
    }
    resp
}
