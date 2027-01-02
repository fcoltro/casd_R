//! The tabs of the ribbon, and the buttons in it.

use eframe::egui::{
    self, Align2, Color32, CornerRadius, CursorIcon, Id, Pos2, Rect, RichText, Sense, Stroke, Vec2,
};

use crate::app::workbench::ActiveWorkbench;
use crate::ui::icons::studio::{IconAccent, StudioIcon, paint_studio_icon};
use crate::ui::theme::font;
use crate::ui::theme::{CONTROL_H, StudioTheme, ThemeMode};

/// Top-level contextual Ribbon tab in Aether Studio's 2-tier CAD chrome.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub enum RibbonTab {
    #[default]
    Model,
    Surface,
    Inspect,
}

impl RibbonTab {
    pub const ALL: [Self; 3] = [Self::Model, Self::Surface, Self::Inspect];

    pub fn label(self) -> &'static str {
        match self {
            Self::Model => "Model",
            Self::Surface => "Surface",
            Self::Inspect => "Inspect",
        }
    }

    pub fn from_workbench(wb: ActiveWorkbench) -> Self {
        match wb {
            ActiveWorkbench::Modeling => Self::Model,
            ActiveWorkbench::Inspect => Self::Inspect,
        }
    }

    pub fn to_workbench(self) -> ActiveWorkbench {
        match self {
            Self::Model | Self::Surface => ActiveWorkbench::Modeling,
            Self::Inspect => ActiveWorkbench::Inspect,
        }
    }
}

/// Height constants for the 2-tier desktop shell (used across panels & overlays for zero overlap).
pub const APP_BAR_H: f32 = 38.0;

pub const RIBBON_H: f32 = 100.0;

pub const TOP_CHROME_H: f32 = APP_BAR_H + RIBBON_H;

pub const HISTORY_BAR_H: f32 = 32.0;

/// Flat monochrome `StudioIcon` square button for the App Bar & Floating Viewport Nav Bar.
pub(crate) fn flat_svg_btn(
    ui: &mut egui::Ui,
    icon: StudioIcon,
    size: f32,
    active: bool,
    dark_surface: bool,
    accent: Color32,
    tooltip: &str,
) -> egui::Response {
    flat_svg_btn_enabled(ui, icon, size, active, true, dark_surface, accent, tooltip)
}

/// Flat monochrome `StudioIcon` button with explicit enabled/disabled affordance (dims gracefully when unavailable).
#[allow(clippy::too_many_arguments)]
pub(crate) fn flat_svg_btn_enabled(
    ui: &mut egui::Ui,
    icon: StudioIcon,
    size: f32,
    active: bool,
    enabled: bool,
    dark_surface: bool,
    accent: Color32,
    tooltip: &str,
) -> egui::Response {
    let sense = if enabled {
        Sense::click()
    } else {
        Sense::hover()
    };
    let (rect, resp) = ui.allocate_exact_size(Vec2::splat(size), sense);
    let bg = if !enabled {
        Color32::TRANSPARENT
    } else if active {
        Color32::from_rgba_unmultiplied(accent.r(), accent.g(), accent.b(), 46)
    } else if resp.hovered() {
        if dark_surface {
            Color32::from_rgba_unmultiplied(255, 255, 255, 20)
        } else {
            Color32::from_rgba_unmultiplied(15, 23, 42, 16)
        }
    } else {
        Color32::TRANSPARENT
    };
    let stroke = if enabled && active {
        Stroke::new(1.0, accent)
    } else {
        Stroke::NONE
    };
    if bg != Color32::TRANSPARENT || stroke != Stroke::NONE {
        ui.painter().rect(
            rect,
            CornerRadius::same(5),
            bg,
            stroke,
            egui::StrokeKind::Inside,
        );
    }
    let ico_rect = rect.shrink((size * 0.16).clamp(2.5, 5.0));
    let tint = if enabled {
        Color32::WHITE
    } else {
        Color32::from_white_alpha(86)
    };
    paint_studio_icon(ui, ico_rect, icon, None, dark_surface, tint);
    let resp = if enabled {
        resp.on_hover_cursor(CursorIcon::PointingHand)
    } else {
        resp
    };
    resp.on_hover_text(tooltip)
}

/// Large `26px` HiDPI CAD icon centered above a concise `9.8px` label inside a Ribbon group.
pub(crate) fn ribbon_tool_btn(
    ui: &mut egui::Ui,
    theme: &StudioTheme,
    icon: StudioIcon,
    accent: Option<IconAccent>,
    label: &str,
    active: bool,
    tooltip: &str,
) -> egui::Response {
    let w = (label.len() as f32 * 6.2 + 14.0).clamp(54.0, 80.0);
    let h = 48.0;
    let (rect, resp) = ui.allocate_exact_size(Vec2::new(w, h), Sense::click());
    let is_dark = theme.mode == ThemeMode::Dark;

    let bg = if active {
        Color32::from_rgba_unmultiplied(theme.accent.r(), theme.accent.g(), theme.accent.b(), 36)
    } else if resp.hovered() {
        theme.control_hover_fill
    } else {
        Color32::TRANSPARENT
    };
    let stroke = if active {
        Stroke::new(1.0, theme.accent)
    } else if resp.hovered() {
        Stroke::new(1.0, theme.divider)
    } else {
        Stroke::NONE
    };
    if bg != Color32::TRANSPARENT || stroke != Stroke::NONE {
        ui.painter().rect(
            rect,
            CornerRadius::same(6),
            bg,
            stroke,
            egui::StrokeKind::Inside,
        );
    }

    let ico_rect = Rect::from_center_size(
        Pos2::new(rect.center().x, rect.top() + 17.0),
        Vec2::splat(26.0),
    );
    paint_studio_icon(ui, ico_rect, icon, accent, is_dark, Color32::WHITE);

    ui.painter().text(
        Pos2::new(rect.center().x, rect.bottom() - 9.0),
        Align2::CENTER_CENTER,
        label,
        egui::FontId::proportional(font::SMALL),
        if active { theme.accent } else { theme.text },
    );

    resp.on_hover_cursor(CursorIcon::PointingHand)
        .on_hover_text(tooltip)
}

/// Subtle `1px` vertical divider between Ribbon groups.
pub(crate) fn ribbon_group_divider(ui: &mut egui::Ui, theme: &StudioTheme) {
    let (r, _) = ui.allocate_exact_size(Vec2::new(8.0, 62.0), Sense::hover());
    ui.painter().line_segment(
        [
            Pos2::new(r.center().x, r.top() + 4.0),
            Pos2::new(r.center().x, r.bottom() - 4.0),
        ],
        Stroke::new(1.0, theme.divider),
    );
}

const FOLDED: &str = "ribbon_folded";

/// Decides which groups are shown as one button because the window is too narrow for all tools.
/// The last ones go first.
pub(crate) fn fold_groups(ui: &egui::Ui, groups: &[&'static str]) {
    const GAP: f32 = 14.0;
    const ONE: f32 = 80.0;
    let widths: Vec<f32> = (groups.iter())
        .map(|g| ui.data(|d| d.get_temp(Id::unique(("ribbon_group", *g)))))
        .map(|w| w.unwrap_or(0.0) + GAP)
        .collect();
    let mut total: f32 = widths.iter().sum();
    let mut folded: Vec<&'static str> = Vec::new();
    for (g, w) in groups.iter().zip(&widths).rev() {
        // This group has no menu to fold into.
        if total <= ui.available_width() {
            break;
        }
        if *g != "Parametric" {
            total -= (w - ONE - GAP).max(0.0);
            folded.push(g);
        }
    }
    // A narrow group may fit after all, now that wider ones are folded.
    folded.retain(|name| {
        let more = (groups.iter().zip(&widths).find(|(g, _)| *g == name))
            .map_or(0.0, |(_, w)| (w - ONE - GAP).max(0.0));
        let fits = total + more <= ui.available_width();
        if fits {
            total += more;
        }
        !fits
    });
    ui.data_mut(|d| d.insert_temp(Id::unique(FOLDED), folded));
}

fn group_icon(key: &str) -> StudioIcon {
    match key {
        "Create" => StudioIcon::Extrude,
        "Modify" => StudioIcon::CurveTrim,
        "Arrange" => StudioIcon::Move,
        "Surface" => StudioIcon::Loft,
        "Blend" => StudioIcon::SurfFillet,
        "Reshape" => StudioIcon::SurfaceTrim,
        "ClassA" => StudioIcon::ClassA,
        "Analyze" => StudioIcon::Evaluate,
        _ => StudioIcon::LinePoly,
    }
}

/// Renders one categorized Ribbon group: top row of large icon buttons + bottom clickable footer (`Create ▾`).
pub(crate) fn ribbon_group<F>(
    ui: &mut egui::Ui,
    theme: &StudioTheme,
    dropdown_key: Option<&'static str>,
    footer_label: &str,
    open_group: &mut Option<&'static str>,
    open_x: &mut f32,
    buttons_ui: F,
) where
    F: FnOnce(&mut egui::Ui),
{
    let has_dropdown = dropdown_key.is_some();
    let folded: Vec<&str> = ui
        .data(|d| d.get_temp(Id::unique(FOLDED)))
        .unwrap_or_default();
    if let Some(key) = dropdown_key
        && folded.contains(&footer_label)
    {
        let open = *open_group == dropdown_key;
        let name = format!("{footer_label} ▾");
        let icon = group_icon(key);
        let r = ribbon_tool_btn(
            ui,
            theme,
            icon,
            None,
            &name,
            open,
            "All tools of this group",
        );
        if r.clicked() {
            *open_group = if open { None } else { dropdown_key };
            *open_x = r.rect.left();
        }
        return;
    }
    let drawn = ui.vertical(|ui| {
        ui.spacing_mut().item_spacing.y = 1.0;
        let row_resp = ui.horizontal(|ui| {
            ui.spacing_mut().item_spacing.x = 2.0;
            buttons_ui(ui);
        });
        let group_w = row_resp.response.rect.width().max(56.0);
        let (foot_rect, foot_resp) = ui.allocate_exact_size(
            Vec2::new(group_w, 17.0),
            if has_dropdown {
                Sense::click()
            } else {
                Sense::hover()
            },
        );
        let is_open = dropdown_key.is_some() && *open_group == dropdown_key;
        if has_dropdown && (is_open || foot_resp.hovered()) {
            ui.painter().rect_filled(
                foot_rect,
                CornerRadius::same(4),
                if is_open {
                    Color32::from_rgba_unmultiplied(
                        theme.accent.r(),
                        theme.accent.g(),
                        theme.accent.b(),
                        32,
                    )
                } else {
                    theme.control_hover_fill
                },
            );
        }
        let text = if has_dropdown {
            format!("{footer_label} ▾")
        } else {
            footer_label.to_string()
        };
        ui.painter().text(
            foot_rect.center(),
            Align2::CENTER_CENTER,
            text,
            egui::FontId::proportional(font::SMALL),
            if is_open { theme.accent } else { theme.muted },
        );
        if let Some(key) = dropdown_key {
            let f = foot_resp.on_hover_cursor(CursorIcon::PointingHand);
            if f.clicked() {
                if is_open {
                    *open_group = None;
                } else {
                    *open_group = Some(key);
                    *open_x = foot_rect.left();
                }
            }
        }
    });
    let width = drawn.response.rect.width();
    let id = Id::unique(("ribbon_group", footer_label));
    if ui.data(|d| d.get_temp::<f32>(id)) != Some(width) {
        ui.data_mut(|d| d.insert_temp(id, width));
        ui.ctx().request_repaint();
    }
}

/// One row inside a Ribbon group dropdown menu (HiDPI `16px` SVG icon + title + right shortcut).
pub(crate) fn dropdown_cmd_row(
    ui: &mut egui::Ui,
    theme: &StudioTheme,
    icon: StudioIcon,
    label: &str,
    shortcut: &str,
) -> bool {
    let is_dark = theme.mode == ThemeMode::Dark;
    let w = ui.available_width().max(210.0);
    let (rect, resp) = ui.allocate_exact_size(Vec2::new(w, CONTROL_H), Sense::click());
    if resp.hovered() {
        ui.painter()
            .rect_filled(rect, CornerRadius::same(5), theme.control_hover_fill);
    }
    let ico_rect = Rect::from_min_size(
        Pos2::new(rect.left() + 6.0, rect.top() + 5.0),
        Vec2::splat(16.0),
    );
    paint_studio_icon(ui, ico_rect, icon, None, is_dark, Color32::WHITE);
    ui.painter().text(
        Pos2::new(rect.left() + 28.0, rect.center().y),
        Align2::LEFT_CENTER,
        label,
        egui::FontId::proportional(font::TEXT),
        theme.text,
    );
    if !shortcut.is_empty() {
        ui.painter().text(
            Pos2::new(rect.right() - 8.0, rect.center().y),
            Align2::RIGHT_CENTER,
            shortcut,
            egui::FontId::monospace(font::SMALL),
            theme.muted,
        );
    }
    resp.on_hover_cursor(CursorIcon::PointingHand).clicked()
}

/// Renders a dark-chrome Top App Bar menu trigger (`File ▾`, `mm ▾`, Theme Picker) whose
/// trigger button stays dark with high-contrast light ink even under Light themes (preventing
/// white-on-white invisible buttons), while restoring the active studio theme inside its dropdown popup.
pub(crate) fn dark_bar_menu_button<R>(
    ui: &mut egui::Ui,
    label: RichText,
    bar_stroke: Color32,
    add_contents: impl FnOnce(&mut egui::Ui) -> R,
) {
    let orig_style = ui.style().clone();
    ui.scope(|ui| {
        let w = &mut ui.visuals_mut().widgets;
        let idle_bg = Color32::from_rgba_unmultiplied(255, 255, 255, 14);
        let hov_bg = Color32::from_rgba_unmultiplied(255, 255, 255, 28);
        let act_bg = Color32::from_rgba_unmultiplied(255, 255, 255, 42);
        w.inactive.weak_bg_fill = idle_bg;
        w.inactive.bg_fill = idle_bg;
        w.inactive.bg_stroke = Stroke::new(1.0, bar_stroke);
        w.hovered.weak_bg_fill = hov_bg;
        w.hovered.bg_fill = hov_bg;
        w.hovered.bg_stroke = Stroke::new(1.0, Color32::from_rgba_unmultiplied(255, 255, 255, 72));
        w.active.weak_bg_fill = act_bg;
        w.active.bg_fill = act_bg;
        w.active.bg_stroke = Stroke::new(1.0, Color32::from_rgba_unmultiplied(255, 255, 255, 96));
        w.open.weak_bg_fill = act_bg;
        w.open.bg_fill = act_bg;
        w.open.bg_stroke = Stroke::new(1.0, Color32::from_rgba_unmultiplied(255, 255, 255, 96));
        ui.menu_button(label, |ui| {
            ui.set_style((*orig_style).clone());
            // Lines of a menu are not boxes.
            let w = &mut ui.visuals_mut().widgets;
            for state in [&mut w.inactive, &mut w.hovered, &mut w.open, &mut w.active] {
                state.bg_stroke = Stroke::NONE;
            }
            w.inactive.weak_bg_fill = Color32::TRANSPARENT;
            add_contents(ui)
        });
    });
}
