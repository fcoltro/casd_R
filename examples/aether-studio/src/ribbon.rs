//! SolidCraft-Inspired Pure-Rust Desktop Shell for Aether Studio:
//! - **Tier 1 (`34px`) Top App Bar**: Brand mark, `File ▾`, Save / Undo / Redo flat SVG icons,
//!   Document Tab pill, `fx Params`, Units, 4-Theme Preset Picker (`Dark Slate`, `Daylight Studio`,
//!   `Graphite Carbon`, `CAD Blueprint`), Inspector pin toggle, and `F1` Help.
//! - **Tier 2 (`86px`) CAD Ribbon**: Left Workspace Switcher Tile, Ribbon Tabs (`Model`, `Surface`,
//!   `Sheet Metal`, `Assembly`, `Drawing`, `CAM / Print`, `FEA / TopOpt`, `Inspect`), right-aligned
//!   `Search commands [F]` pill, grouped `26px` HiDPI isometric CAD icon-over-label buttons, and
//!   clickable group dropdown footers (`Sketch ▾`, `Create ▾`, `Modify ▾`, `Arrange ▾`, etc.).
//! - **Floating Bottom-Center Viewport Navigation Bar**: Compact Selection Mode pills (`1–5`) +
//!   flat monochrome SVG viewport controls (or live Modal Prompt Strip while dragging a modal).
//! - **Docked Bottom Feature & Undo History Timeline (`32px`)**: Undo/Redo transport + clickable
//!   HiDPI body/feature history tiles + live 3D World Cursor Coordinates, timing & clean status.

use eframe::egui::{
    self, Align2, Color32, CornerRadius, CursorIcon, Frame, Margin, Pos2, Rect, RichText, Sense,
    Stroke, Vec2,
};

use crate::app::{
    CreateTool, ModalAxis, ModalKind, SelectMode, StudioApp, TimelineMode, TopPopover,
};
use crate::camera::{GizmoKind, GizmoMode};
use crate::features::FeatureStatus;
use crate::svg_icons::{IconAccent, StudioIcon, icon_for_body_kind, paint_studio_icon};
use crate::theme::{
    ACCENT, GOLD, GREEN, ORANGE, RED, StudioTheme, TEAL, ThemeMode, ThemePreset, VIOLET, hairline,
    kbd_badge, unit_drag,
};
use kernel_math::DVec3;
use crate::workbenches::{ActiveWorkbench, CamSubMode, FeaSubMode, LengthUnit};

/// Top-level contextual Ribbon tab in Aether Studio's 2-tier CAD chrome.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub enum RibbonTab {
    #[default]
    Model,
    Surface,
    SheetMetal,
    Assembly,
    Drawing,
    Cam,
    Fea,
    Inspect,
}

impl RibbonTab {
    pub const ALL: [Self; 8] = [
        Self::Model,
        Self::Surface,
        Self::SheetMetal,
        Self::Assembly,
        Self::Drawing,
        Self::Cam,
        Self::Fea,
        Self::Inspect,
    ];

    pub fn label(self) -> &'static str {
        match self {
            Self::Model => "Model",
            Self::Surface => "Surface",
            Self::SheetMetal => "Sheet Metal",
            Self::Assembly => "Assembly",
            Self::Drawing => "Drawing",
            Self::Cam => "CAM / Print",
            Self::Fea => "FEA / TopOpt",
            Self::Inspect => "Inspect",
        }
    }

    pub fn accent(self) -> Color32 {
        match self {
            Self::Model => ACCENT,
            Self::Surface => ORANGE,
            Self::SheetMetal => TEAL,
            Self::Assembly => GOLD,
            Self::Drawing => VIOLET,
            Self::Cam => ORANGE,
            Self::Fea => RED,
            Self::Inspect => GREEN,
        }
    }

    pub fn from_workbench(wb: ActiveWorkbench) -> Self {
        match wb {
            ActiveWorkbench::Modeling => Self::Model,
            ActiveWorkbench::SheetMetal => Self::SheetMetal,
            ActiveWorkbench::Assembly => Self::Assembly,
            ActiveWorkbench::Drawing => Self::Drawing,
            ActiveWorkbench::Cam => Self::Cam,
            ActiveWorkbench::Fea => Self::Fea,
            ActiveWorkbench::Inspect => Self::Inspect,
        }
    }

    pub fn to_workbench(self) -> ActiveWorkbench {
        match self {
            Self::Model | Self::Surface => ActiveWorkbench::Modeling,
            Self::SheetMetal => ActiveWorkbench::SheetMetal,
            Self::Assembly => ActiveWorkbench::Assembly,
            Self::Drawing => ActiveWorkbench::Drawing,
            Self::Cam => ActiveWorkbench::Cam,
            Self::Fea => ActiveWorkbench::Fea,
            Self::Inspect => ActiveWorkbench::Inspect,
        }
    }
}

/// Height constants for the 2-tier desktop shell (used across panels & overlays for zero overlap).
pub const APP_BAR_H: f32 = 34.0;
pub const RIBBON_H: f32 = 86.0;
pub const TOP_CHROME_H: f32 = APP_BAR_H + RIBBON_H;
pub const HISTORY_BAR_H: f32 = 32.0;

fn workbench_icon(wb: ActiveWorkbench) -> StudioIcon {
    match wb {
        ActiveWorkbench::Modeling => StudioIcon::WorkspaceDesign,
        ActiveWorkbench::SheetMetal => StudioIcon::SheetMetal,
        ActiveWorkbench::Assembly => StudioIcon::Assembly,
        ActiveWorkbench::Drawing => StudioIcon::DrawingHlr,
        ActiveWorkbench::Cam => StudioIcon::CamMill,
        ActiveWorkbench::Fea => StudioIcon::FeaMesh,
        ActiveWorkbench::Inspect => StudioIcon::MassProps,
    }
}

fn workbench_short(wb: ActiveWorkbench) -> &'static str {
    match wb {
        ActiveWorkbench::Modeling => "Design",
        ActiveWorkbench::SheetMetal => "Sheet",
        ActiveWorkbench::Assembly => "Assembly",
        ActiveWorkbench::Drawing => "Drawing",
        ActiveWorkbench::Cam => "CAM",
        ActiveWorkbench::Fea => "FEA",
        ActiveWorkbench::Inspect => "Inspect",
    }
}

fn scene_tab_title(preset: &str) -> &'static str {
    match preset {
        "surfacing" => "Studio Surfacing & xNURBS",
        "archimedes" => "Archimedes Sphere \\ Cyl",
        "class_a" => "Class-A G3 Fender",
        "subd_sculpture" => "SubD Valence-5 Sculpture",
        "empty" => "Untitled Part",
        _ => "Starter Mechanical",
    }
}

pub(crate) fn icon_for_history_op(op: &str) -> StudioIcon {
    match op {
        "create_box" => StudioIcon::Box,
        "create_cylinder" => StudioIcon::Cylinder,
        "create_sphere" => StudioIcon::Sphere,
        "create_curve" | "offset_curve" | "bridge_curves" | "split_curve" | "join_curves" => {
            StudioIcon::Spline
        }
        "sketch_extrude" | "create_sketch_extrude" => StudioIcon::NewSketch,
        "extrude_curve" | "push_pull" => StudioIcon::Extrude,
        "revolve" | "revolve_curve" | "create_revolve" => StudioIcon::Revolve,
        "fillet_edges" => StudioIcon::Fillet,
        "chamfer_edges" => StudioIcon::Chamfer,
        "shell" => StudioIcon::Shell,
        "draft_face" => StudioIcon::Draft,
        "boolean" => StudioIcon::BooleanCut,
        "plane_cut" => StudioIcon::PlaneCut,
        "translate" | "move_cv" => StudioIcon::Move,
        "rotate" => StudioIcon::Rotate,
        "scale" => StudioIcon::Scale,
        "mirror" => StudioIcon::Mirror,
        "array" | "array_curve" => StudioIcon::Array,
        "loft" | "loft_solid" => StudioIcon::Loft,
        "sweep" | "pipe" | "pipe_solid" => StudioIcon::Sweep,
        "square_patch" => StudioIcon::CoonsSquare,
        "xnurbs_patch" | "update_multisided" => StudioIcon::Xnurbs,
        "create_g2_fillet" | "create_setback_blend" => StudioIcon::G2Fillet,
        "create_class_a" => StudioIcon::ClassA,
        "align_class_a" | "match_surface" => StudioIcon::SurfaceMatch,
        "fair_surface" => StudioIcon::SurfaceFair,
        "create_subd" | "subd_update" => StudioIcon::Subd,
        "thicken" => StudioIcon::Thicken,
        "create_sdf" => StudioIcon::SdfMesh,
        "sheet_metal" => StudioIcon::SheetMetal,
        "polygon_mesh" => StudioIcon::Remesh,
        "import_step" => StudioIcon::ExportFile,
        _ => StudioIcon::Box,
    }
}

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
    let sense = if enabled { Sense::click() } else { Sense::hover() };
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
    let w = (label.len() as f32 * 5.8 + 18.0).clamp(52.0, 74.0);
    let h = 44.0;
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
        Pos2::new(rect.center().x, rect.top() + 15.5),
        Vec2::splat(26.0),
    );
    paint_studio_icon(ui, ico_rect, icon, accent, is_dark, Color32::WHITE);

    ui.painter().text(
        Pos2::new(rect.center().x, rect.bottom() - 7.5),
        Align2::CENTER_CENTER,
        label,
        egui::FontId::proportional(9.8),
        if active { theme.accent } else { theme.text },
    );

    resp.on_hover_cursor(CursorIcon::PointingHand)
        .on_hover_text(tooltip)
}

/// Subtle `1px` vertical divider between Ribbon groups.
pub(crate) fn ribbon_group_divider(ui: &mut egui::Ui, theme: &StudioTheme) {
    let (r, _) = ui.allocate_exact_size(Vec2::new(8.0, 56.0), Sense::hover());
    ui.painter().line_segment(
        [
            Pos2::new(r.center().x, r.top() + 4.0),
            Pos2::new(r.center().x, r.bottom() - 4.0),
        ],
        Stroke::new(1.0, theme.divider),
    );
}

/// Renders one categorized Ribbon group: top row of large icon buttons + bottom clickable footer (`Create ▾`).
fn ribbon_group<F>(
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
    ui.vertical(|ui| {
        ui.spacing_mut().item_spacing.y = 1.0;
        let row_resp = ui.horizontal(|ui| {
            ui.spacing_mut().item_spacing.x = 2.0;
            buttons_ui(ui);
        });
        let group_w = row_resp.response.rect.width().max(56.0);
        let (foot_rect, foot_resp) = ui.allocate_exact_size(
            Vec2::new(group_w, 14.0),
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
            egui::FontId::proportional(9.2),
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
}

/// One row inside a Ribbon group dropdown menu (HiDPI `16px` SVG icon + title + right shortcut).
fn dropdown_cmd_row(
    ui: &mut egui::Ui,
    theme: &StudioTheme,
    icon: StudioIcon,
    label: &str,
    shortcut: &str,
) -> bool {
    let is_dark = theme.mode == ThemeMode::Dark;
    let w = ui.available_width().max(210.0);
    let (rect, resp) = ui.allocate_exact_size(Vec2::new(w, 25.0), Sense::click());
    if resp.hovered() {
        ui.painter()
            .rect_filled(rect, CornerRadius::same(5), theme.control_hover_fill);
    }
    let ico_rect = Rect::from_min_size(Pos2::new(rect.left() + 6.0, rect.top() + 4.5), Vec2::splat(16.0));
    paint_studio_icon(ui, ico_rect, icon, None, is_dark, Color32::WHITE);
    ui.painter().text(
        Pos2::new(rect.left() + 28.0, rect.center().y),
        Align2::LEFT_CENTER,
        label,
        egui::FontId::proportional(11.0),
        theme.text,
    );
    if !shortcut.is_empty() {
        ui.painter().text(
            Pos2::new(rect.right() - 8.0, rect.center().y),
            Align2::RIGHT_CENTER,
            shortcut,
            egui::FontId::monospace(9.8),
            theme.muted,
        );
    }
    resp.on_hover_cursor(CursorIcon::PointingHand).clicked()
}

/// Renders a dark-chrome Top App Bar menu trigger (`File ▾`, `mm ▾`, Theme Picker) whose
/// trigger button stays dark with high-contrast light ink even under Light themes (preventing
/// white-on-white invisible buttons), while restoring the active studio theme inside its dropdown popup.
fn dark_bar_menu_button<R>(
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
            add_contents(ui)
        });
    });
}

impl StudioApp {
    /// Renders Tier 1: SolidCraft-style `34px` Top App Bar (Brand, File menu, Save/Undo/Redo,
    /// Document Tab strip, `fx Params`, Units, 4-Theme Preset switcher, Inspector pin & `F1` Help).
    pub fn show_solidcraft_app_bar(&mut self, ctx: &egui::Context) {
        let theme = self.theme();
        // App Bar uses a refined dark chrome across ALL 4 presets (including Daylight Studio!)
        let bar_fg = Color32::from_rgb(232, 238, 246);
        let bar_muted = Color32::from_rgb(154, 166, 184);
        let bar_stroke = Color32::from_rgb(52, 60, 74);

        let bar_frame = Frame::NONE
            .fill(theme.app_bar_bg)
            .stroke(Stroke::new(1.0, bar_stroke))
            .inner_margin(Margin::symmetric(8, 3));

        let screen = ctx.content_rect();
        let tabs = self.tab_summaries();
        let mut switch_tab: Option<u64> = None;
        let mut close_tab_id: Option<u64> = None;
        let mut open_recent: Option<String> = None;
        egui::Area::new(egui::Id::unique("aether_sc_app_bar"))
            .fixed_pos(screen.min)
            .order(egui::Order::Middle)
            .show(ctx, |ui| {
                bar_frame.show(ui, |ui| {
                    ui.set_width((screen.width() - 16.0).max(320.0));
                    ui.set_height(APP_BAR_H - 6.0);
                    ui.horizontal_centered(|ui| {
                        ui.spacing_mut().item_spacing.x = 5.0;

                        // Brand Emblem
                        let (mark_r, _) = ui.allocate_exact_size(Vec2::splat(22.0), Sense::hover());
                        paint_studio_icon(
                            ui,
                            mark_r,
                            StudioIcon::AetherMark,
                            Some(IconAccent::Blue),
                            true,
                            Color32::WHITE,
                        );

                        // File Menu (styled cleanly for the dark App Bar across all 4 presets)
                        dark_bar_menu_button(
                            ui,
                            RichText::new("File ▾").size(11.4).strong().color(bar_fg),
                            bar_stroke,
                            |ui| {
                                ui.set_min_width(238.0);
                                if ui.button("New Document Tab                Ctrl+T").clicked() {
                                    self.new_document_tab("empty");
                                    ui.close();
                                }
                                if ui.button("Close Document Tab              Ctrl+W").clicked() {
                                    close_tab_id = Some(self.active_tab_id);
                                    ui.close();
                                }
                                if ui.button("Clear to Empty Scene            Ctrl+N").clicked() {
                                    self.preset_name = "empty".into();
                                    self.exec_cmd(r#"{"op":"preset","preset":"empty"}"#, true);
                                    ui.close();
                                }
                                ui.menu_button("Load Sample Scene ▸", |ui| {
                                    ui.set_min_width(216.0);
                                    for (key, lbl) in [
                                        ("starter", "Starter Mechanical"),
                                        ("surfacing", "Studio Surfacing & xNURBS"),
                                        ("archimedes", "Archimedes Sphere \\ Cyl"),
                                        ("class_a", "Class-A G3 Fender"),
                                        ("subd_sculpture", "SubD Valence-5 Sculpture"),
                                        ("empty", "Empty Canvas"),
                                    ] {
                                        let active = self.preset_name == key;
                                        let txt = if active { format!("● {lbl}") } else { format!("○ {lbl}") };
                                        if ui.button(txt).clicked() {
                                            self.preset_name = key.into();
                                            self.cancel_modal(true);
                                            self.rep_filter = crate::app::RepFilter::All;
                                            self.exec_cmd(&format!(r#"{{"op":"preset","preset":"{key}"}}"#), true);
                                            ui.close();
                                        }
                                    }
                                });
                                if !self.prefs.recent_files.is_empty() {
                                    ui.separator();
                                    ui.label(RichText::new("RECENT FILES").size(9.4).color(theme.muted));
                                    for rf in self.prefs.recent_files.clone() {
                                        let short = std::path::Path::new(&rf)
                                            .file_name()
                                            .and_then(|s| s.to_str())
                                            .unwrap_or(&rf);
                                        if ui.button(short).on_hover_text(&rf).clicked() {
                                            open_recent = Some(rf);
                                            ui.close();
                                        }
                                    }
                                }
                                ui.separator();
                                if ui.button("Open Project (.aetherproj)      Ctrl+O").clicked() {
                                    self.open_project_dialog();
                                    ui.close();
                                }
                                if ui.button("Save Project (.aetherproj)      Ctrl+S").clicked() {
                                    self.save_project_quick();
                                    ui.close();
                                }
                                if ui.button("Save Project As...              Ctrl+⇧S").clicked() {
                                    self.save_project_dialog();
                                    ui.close();
                                }
                                if ui.button("Open Solid Binary (.aetherb)    Ctrl+⇧O").clicked() {
                                    self.import_aetherb_dialog();
                                    ui.close();
                                }
                                if ui.button("Export Solid Binary (.aetherb)").clicked() {
                                    self.export_file_dialog("aetherb");
                                    ui.close();
                                }
                                ui.separator();
                                ui.label(RichText::new("IMPORT CAD / MESH").size(9.4).color(theme.muted));
                                if ui.button("Import ISO STEP AP242 (.step)").clicked() {
                                    self.import_step_dialog();
                                    ui.close();
                                }
                                if ui.button("Import IGES 5.3 NURBS (.igs)").clicked() {
                                    self.import_iges_dialog();
                                    ui.close();
                                }
                                if ui.button("Import Wavefront OBJ (.obj)").clicked() {
                                    self.import_obj_dialog();
                                    ui.close();
                                }
                                if ui.button("Import Stanford PLY (.ply)").clicked() {
                                    self.import_ply_dialog();
                                    ui.close();
                                }
                                ui.separator();
                                ui.label(RichText::new("EXPORT EXACT CAD / PRINT / SDK").size(9.4).color(theme.muted));
                                for (lbl, ext) in [
                                    ("Export ISO STEP AP242 (.step)", "step"),
                                    ("Export IGES 5.3 NURBS (.igs)", "igs"),
                                    ("Export 3MF Print Package (.3mf)", "3mf"),
                                    ("Export glTF 2.0 (.glb)", "glb"),
                                    ("Export Binary STL (.stl)", "stl"),
                                    ("Export Wavefront OBJ (.obj)", "obj"),
                                    ("Export Stanford PLY Binary (.ply)", "ply"),
                                    ("Export 2D Technical SVG (.svg)", "svg"),
                                    ("Export C99/C++17 SDK Header (aether_kernel.h)", "h"),
                                ] {
                                    if ui.button(lbl).clicked() {
                                        self.export_file_dialog(ext);
                                        ui.close();
                                    }
                                }
                            },
                        );

                        // Flat monochrome Quick I/O, Save, Undo & Redo buttons
                        let file_pop_open = self.open_popover == Some(TopPopover::File);
                        if flat_svg_btn(
                            ui,
                            StudioIcon::FlatFile,
                            23.0,
                            file_pop_open,
                            true,
                            TEAL,
                            "Quick CAD / Mesh / Print I/O Panel",
                        )
                        .clicked()
                        {
                            self.open_popover = if file_pop_open { None } else { Some(TopPopover::File) };
                            if self.open_popover.is_some() {
                                self.open_ribbon_group = None;
                                self.context_menu_pos = None;
                                self.popover_opened_this_frame = true;
                            }
                        }
                        if flat_svg_btn(
                            ui,
                            StudioIcon::FlatSave,
                            23.0,
                            false,
                            true,
                            theme.accent,
                            "Save Project (.aetherproj, Ctrl+S)",
                        )
                        .clicked()
                        {
                            self.save_project_quick();
                        }
                        let (past_ops_bar, future_ops_bar) = self.doc.history_timeline();
                        let undo_tip = past_ops_bar
                            .last()
                            .map(|op| format!("Undo: {} (Ctrl+Z)", op.label))
                            .unwrap_or_else(|| "Nothing to undo (Ctrl+Z)".to_string());
                        if flat_svg_btn_enabled(
                            ui,
                            StudioIcon::FlatUndo,
                            23.0,
                            false,
                            !past_ops_bar.is_empty(),
                            true,
                            theme.accent,
                            &undo_tip,
                        )
                        .clicked()
                        {
                            self.run_action("undo");
                        }
                        let redo_tip = future_ops_bar
                            .first()
                            .map(|op| format!("Redo: {} (Ctrl+Y)", op.label))
                            .unwrap_or_else(|| "Nothing to redo (Ctrl+Y)".to_string());
                        if flat_svg_btn_enabled(
                            ui,
                            StudioIcon::FlatRedo,
                            23.0,
                            false,
                            !future_ops_bar.is_empty(),
                            true,
                            theme.accent,
                            &redo_tip,
                        )
                        .clicked()
                        {
                            self.run_action("redo");
                        }

                        // Subtle divider
                        let (dv, _) = ui.allocate_exact_size(Vec2::new(6.0, 16.0), Sense::hover());
                        ui.painter().line_segment(
                            [Pos2::new(dv.center().x, dv.top()), Pos2::new(dv.center().x, dv.bottom())],
                            Stroke::new(1.0, bar_stroke),
                        );

                        // Bounded scrollable Multi-Document Tab Strip (prevents narrow-window overflow)
                        let max_tabs_w = (screen.width() - 560.0).clamp(120.0, 620.0);
                        egui::ScrollArea::horizontal()
                            .id_salt("aether_sc_tabs_scroll")
                            .max_width(max_tabs_w)
                            .scroll_bar_visibility(egui::scroll_area::ScrollBarVisibility::AlwaysHidden)
                            .show(ui, |ui| {
                                ui.horizontal_centered(|ui| {
                                    ui.spacing_mut().item_spacing.x = 4.0;
                                    for tab in &tabs {
                                        let tab_bg = if tab.active {
                                            Color32::from_rgba_unmultiplied(255, 255, 255, 20)
                                        } else {
                                            Color32::from_rgba_unmultiplied(255, 255, 255, 6)
                                        };
                                        let tab_stroke = if tab.active {
                                            Stroke::new(1.0, Color32::from_rgba_unmultiplied(theme.accent.r(), theme.accent.g(), theme.accent.b(), 150))
                                        } else {
                                            Stroke::new(1.0, Color32::from_rgba_unmultiplied(255, 255, 255, 16))
                                        };
                                        Frame::NONE
                                            .fill(tab_bg)
                                            .stroke(tab_stroke)
                                            .corner_radius(CornerRadius::same(6))
                                            .inner_margin(Margin::symmetric(8, 2))
                                            .show(ui, |ui| {
                                                ui.horizontal(|ui| {
                                                    ui.spacing_mut().item_spacing.x = 5.0;
                                                    let (dr, _) = ui.allocate_exact_size(Vec2::splat(7.0), Sense::hover());
                                                    ui.painter().circle_filled(
                                                        dr.center(),
                                                        3.0,
                                                        if tab.dirty { GOLD } else { GREEN },
                                                    );
                                                    let title_w = (tab.title.len() as f32 * 6.4).clamp(44.0, 128.0);
                                                    let title_resp = ui
                                                        .add_sized(
                                                            Vec2::new(title_w, 16.0),
                                                            egui::Label::new(
                                                                RichText::new(&tab.title)
                                                                    .size(10.8)
                                                                    .strong()
                                                                    .color(if tab.active { bar_fg } else { bar_muted }),
                                                            )
                                                            .truncate()
                                                            .sense(Sense::click()),
                                                        )
                                                        .on_hover_cursor(CursorIcon::PointingHand)
                                                        .on_hover_text(format!("{} ({} bodies) — Click to switch", tab.title, tab.body_count));
                                                    if title_resp.clicked() && !tab.active {
                                                        switch_tab = Some(tab.id);
                                                    }
                                                    if tab.active {
                                                        ui.label(
                                                            RichText::new(format!("· {}", tab.body_count))
                                                                .size(9.4)
                                                                .color(bar_muted),
                                                        );
                                                    }
                                                    if tabs.len() > 1 {
                                                        let x_resp = ui
                                                            .add(
                                                                egui::Label::new(
                                                                    RichText::new("×").size(11.0).color(bar_muted),
                                                                )
                                                                .sense(Sense::click()),
                                                            )
                                                            .on_hover_cursor(CursorIcon::PointingHand)
                                                            .on_hover_text("Close Document Tab");
                                                        if x_resp.clicked() {
                                                            close_tab_id = Some(tab.id);
                                                        }
                                                    }
                                                });
                                            });
                                    }
                                });
                            });

                        // "+" New Document Tab button (Ctrl+T)
                        ui.scope(|ui| {
                            let w = &mut ui.visuals_mut().widgets;
                            w.hovered.weak_bg_fill = Color32::from_rgba_unmultiplied(255, 255, 255, 22);
                            w.hovered.bg_fill = Color32::from_rgba_unmultiplied(255, 255, 255, 22);
                            let plus_btn = egui::Button::new(RichText::new("+").size(12.5).strong().color(bar_muted))
                                .fill(Color32::TRANSPARENT)
                                .stroke(Stroke::NONE)
                                .corner_radius(CornerRadius::same(5));
                            if ui
                                .add_sized(Vec2::splat(22.0), plus_btn)
                                .on_hover_cursor(CursorIcon::PointingHand)
                                .on_hover_text("Open New Part Document Tab (Ctrl+T)")
                                .clicked()
                            {
                                self.new_document_tab("empty");
                            }
                        });

                        // Right-aligned utilities: Help, Theme Preset, Units, fx Params, Inspector Pin
                        ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
                            ui.spacing_mut().item_spacing.x = 5.0;

                            if flat_svg_btn(
                                ui,
                                StudioIcon::FlatHelp,
                                23.0,
                                self.eng.shortcuts_open,
                                true,
                                theme.accent,
                                "Keyboard Shortcuts & Controls (F1)",
                            )
                            .clicked()
                            {
                                self.eng.shortcuts_open = !self.eng.shortcuts_open;
                            }

                            ui.scope(|ui| {
                                let w = &mut ui.visuals_mut().widgets;
                                w.hovered.weak_bg_fill = Color32::from_rgba_unmultiplied(255, 255, 255, 22);
                                w.hovered.bg_fill = Color32::from_rgba_unmultiplied(255, 255, 255, 22);
                                let about_btn = egui::Button::new(RichText::new("About").size(10.2).color(bar_muted))
                                    .fill(Color32::TRANSPARENT)
                                    .stroke(Stroke::NONE)
                                    .corner_radius(CornerRadius::same(5));
                                if ui
                                    .add(about_btn)
                                    .on_hover_cursor(CursorIcon::PointingHand)
                                    .on_hover_text("About Aether Studio & Kernel Architecture")
                                    .clicked()
                                {
                                    self.eng.about_open = !self.eng.about_open;
                                }
                            });

                            // 4-Theme Preset Picker (dark-chrome trigger in all 4 presets!)
                            dark_bar_menu_button(
                                ui,
                                RichText::new(format!("{} ▾", self.theme_preset.label()))
                                    .size(10.4)
                                    .color(bar_fg),
                                bar_stroke,
                                |ui| {
                                    ui.set_min_width(172.0);
                                    ui.label(RichText::new("STUDIO COLOR THEME").size(9.2).color(theme.muted));
                                    for preset in ThemePreset::ALL {
                                        let active = self.theme_preset == preset;
                                        let pt = StudioTheme::for_preset(preset);
                                        let lbl = format!("{} {}", if active { "●" } else { "○" }, preset.label());
                                        if ui
                                            .button(RichText::new(lbl).color(if active { theme.readable_accent(pt.accent) } else { theme.text }))
                                            .clicked()
                                        {
                                            self.set_theme_preset(preset);
                                            ui.close();
                                        }
                                    }
                                },
                            );

                            // Units Menu (dark-chrome trigger across all 4 presets!)
                            dark_bar_menu_button(
                                ui,
                                RichText::new(format!("{} ▾", self.eng.unit.suffix()))
                                    .monospace()
                                    .size(10.4)
                                    .color(bar_fg),
                                bar_stroke,
                                |ui| {
                                    ui.set_min_width(126.0);
                                    ui.label(RichText::new("DISPLAY UNITS").size(9.2).color(theme.muted));
                                    for u in LengthUnit::ALL {
                                        let active = self.eng.unit == u;
                                        let lbl = format!("{} {}", if active { "●" } else { "○" }, u.suffix());
                                        if ui
                                            .button(RichText::new(lbl).monospace().color(if active { theme.readable_accent(theme.accent) } else { theme.text }))
                                            .clicked()
                                        {
                                            self.eng.unit = u;
                                            self.persist_prefs();
                                            ui.close();
                                        }
                                    }
                                },
                            );

                            // fx Parameters pill
                            let fx_open = self.eng.formulas.open;
                            let fx_btn = egui::Button::new(
                                RichText::new("fx Params")
                                    .size(10.4)
                                    .strong()
                                    .color(if fx_open { StudioTheme::contrast_ink(TEAL) } else { TEAL }),
                            )
                            .fill(if fx_open {
                                TEAL
                            } else {
                                Color32::from_rgba_unmultiplied(38, 198, 178, 22)
                            })
                            .stroke(Stroke::new(1.0, TEAL))
                            .corner_radius(CornerRadius::same(5));
                            if ui
                                .add(fx_btn)
                                .on_hover_cursor(CursorIcon::PointingHand)
                                .on_hover_text("Open Symbolic Algebraic Formula & Parameter Sheet (ParamSheet)")
                                .clicked()
                            {
                                self.eng.formulas.open = !self.eng.formulas.open;
                            }

                            // Inspector Toggle Pill (auto-hides when idle in Modeling; click anytime to pin/unpin)
                            let insp_vis = self.inspector_visible();
                            let insp_btn = egui::Button::new(
                                RichText::new(if insp_vis { "Inspector ●" } else { "Inspector" })
                                    .size(10.2)
                                    .color(if insp_vis { bar_fg } else { bar_muted }),
                            )
                            .fill(if insp_vis {
                                Color32::from_rgba_unmultiplied(theme.accent.r(), theme.accent.g(), theme.accent.b(), 36)
                            } else {
                                Color32::from_rgba_unmultiplied(255, 255, 255, 10)
                            })
                            .stroke(Stroke::new(
                                1.0,
                                if insp_vis { theme.accent } else { bar_stroke },
                            ))
                            .corner_radius(CornerRadius::same(5));
                            if ui
                                .add(insp_btn)
                                .on_hover_cursor(CursorIcon::PointingHand)
                                .on_hover_text("Toggle Right Context Inspector (]) — Auto-opens when selecting geometry or tools")
                                .clicked()
                            {
                                if insp_vis {
                                    self.inspector_pinned = false;
                                    self.insp_collapsed = true;
                                } else {
                                    self.inspector_pinned = true;
                                    self.insp_collapsed = false;
                                }
                            }
                        });
                    });
                });
            });

        if let Some(tid) = close_tab_id {
            self.request_close_tab(tid);
        } else if let Some(tid) = switch_tab {
            self.switch_to_tab(tid);
        }
        if let Some(path) = open_recent {
            self.import_file_by_path(std::path::Path::new(&path));
        }
        let _ = scene_tab_title;
    }

    /// Renders Tier 2: SolidCraft-style `86px` CAD Ribbon with left Workspace Switcher Tile,
    /// contextual Ribbon Tabs, right-aligned `Search commands [F]` pill, grouped `26px` HiDPI
    /// isometric CAD buttons, and clickable group dropdown footers (`Sketch ▾`, `Create ▾`, etc.).
    pub fn show_solidcraft_ribbon(&mut self, ctx: &egui::Context) {
        let theme = self.theme();
        let is_dark = theme.mode == ThemeMode::Dark;
        let screen = ctx.content_rect();

        if self.open_ribbon_group.is_some() && ctx.input(|i| i.key_pressed(egui::Key::Escape)) {
            self.open_ribbon_group = None;
        }

        let rib_frame = Frame::NONE
            .fill(theme.ribbon_bg)
            .stroke(Stroke::new(1.0, theme.border))
            .inner_margin(Margin::symmetric(8, 4));

        let prev_open_group = self.open_ribbon_group;
        let mut open_group = self.open_ribbon_group;
        let mut open_x = self.ribbon_dropdown_x;
        let mut pending_action: Option<&'static str> = None;
        let mut pending_tool: Option<CreateTool> = None;
        let mut pending_wb_op: Option<&'static str> = None;

        egui::Area::new(egui::Id::unique("aether_sc_ribbon"))
            .fixed_pos(Pos2::new(screen.left(), screen.top() + APP_BAR_H))
            .order(egui::Order::Middle)
            .show(ctx, |ui| {
                rib_frame.show(ui, |ui| {
                    ui.set_width((screen.width() - 16.0).max(320.0));
                    ui.set_height(RIBBON_H - 8.0);

                    ui.horizontal(|ui| {
                        ui.spacing_mut().item_spacing.x = 8.0;

                        // ===== Left Workspace Switcher Tile (74 × 76) =====
                        let wb = self.eng.workbench;
                        let wb_accent = wb.accent();
                        let ws_open = open_group == Some("__workspace");
                        let (ws_rect, ws_resp) =
                            ui.allocate_exact_size(Vec2::new(74.0, 76.0), Sense::click());
                        let ws_bg = if ws_open {
                            Color32::from_rgba_unmultiplied(wb_accent.r(), wb_accent.g(), wb_accent.b(), 36)
                        } else if ws_resp.hovered() {
                            theme.control_hover_fill
                        } else {
                            theme.control_fill
                        };
                        ui.painter().rect(
                            ws_rect,
                            CornerRadius::same(7),
                            ws_bg,
                            Stroke::new(1.0, if ws_open { wb_accent } else { theme.divider }),
                            egui::StrokeKind::Inside,
                        );
                        // Crisp top accent stripe on Workspace Tile
                        ui.painter().rect_filled(
                            Rect::from_min_size(ws_rect.min + Vec2::new(8.0, 2.0), Vec2::new(ws_rect.width() - 16.0, 2.5)),
                            CornerRadius::same(2),
                            wb_accent,
                        );
                        let ws_ico = Rect::from_center_size(
                            Pos2::new(ws_rect.center().x, ws_rect.top() + 31.0),
                            Vec2::splat(30.0),
                        );
                        paint_studio_icon(ui, ws_ico, workbench_icon(wb), None, is_dark, Color32::WHITE);
                        ui.painter().text(
                            Pos2::new(ws_rect.center().x, ws_rect.bottom() - 14.0),
                            Align2::CENTER_CENTER,
                            format!("{} ▾", workbench_short(wb)),
                            egui::FontId::proportional(10.6),
                            theme.text,
                        );
                        if ws_resp
                            .on_hover_cursor(CursorIcon::PointingHand)
                            .on_hover_text(format!("Switch CAD/CAE/CAM Workspace ({})", wb.title()))
                            .clicked()
                        {
                            if ws_open {
                                open_group = None;
                            } else {
                                open_group = Some("__workspace");
                                open_x = ws_rect.left();
                            }
                        }

                        // ===== Right of Workspace Switcher: Tabs Row + Grouped Tools Strip =====
                        ui.vertical(|ui| {
                            ui.spacing_mut().item_spacing.y = 2.0;

                            // --- Top Row: Contextual Ribbon Tabs + Search Commands [F] ---
                            let screen_w = ctx.content_rect().width();
                            let compact_tabs = screen_w < 1080.0;
                            let compact_search = screen_w < 1140.0;
                            let tiny_search = screen_w < 980.0;
                            ui.horizontal(|ui| {
                                ui.spacing_mut().item_spacing.x = if compact_tabs { 2.0 } else { 4.0 };
                                for tab in RibbonTab::ALL {
                                    let active = self.ribbon_tab == tab;
                                    let tab_acc = theme.readable_accent(tab.accent());
                                    let lbl = tab.label();
                                    let pad = if compact_tabs { 9.0 } else { 14.0 };
                                    let tw = lbl.len() as f32 * 6.2 + pad;
                                    let (tr, tresp) = ui.allocate_exact_size(Vec2::new(tw, 20.0), Sense::click());
                                    if tresp.hovered() && !active {
                                        ui.painter().rect_filled(tr, CornerRadius::same(4), theme.control_hover_fill);
                                    }
                                    ui.painter().text(
                                        tr.center(),
                                        Align2::CENTER_CENTER,
                                        lbl,
                                        egui::FontId::proportional(if compact_tabs { 10.2 } else { 10.8 }),
                                        if active { theme.text } else { theme.muted },
                                    );
                                    if active {
                                        ui.painter().rect_filled(
                                            Rect::from_min_max(
                                                Pos2::new(tr.left() + 4.0, tr.bottom() - 2.2),
                                                Pos2::new(tr.right() - 4.0, tr.bottom()),
                                            ),
                                            CornerRadius::same(1),
                                            tab_acc,
                                        );
                                    }
                                    if tresp.on_hover_cursor(CursorIcon::PointingHand).clicked() {
                                        self.select_ribbon_tab(tab);
                                        open_group = None;
                                    }
                                }

                                // Right-aligned responsive "Search commands [F]" trigger pill
                                ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
                                    let search_w = if tiny_search {
                                        84.0
                                    } else if compact_search {
                                        118.0
                                    } else {
                                        186.0
                                    };
                                    let search_lbl = if tiny_search {
                                        "Search"
                                    } else if compact_search {
                                        "Commands..."
                                    } else {
                                        "Search commands..."
                                    };
                                    let (sr, sresp) = ui.allocate_exact_size(Vec2::new(search_w, 20.0), Sense::click());
                                    let sbg = if sresp.hovered() {
                                        theme.control_hover_fill
                                    } else {
                                        theme.control_fill
                                    };
                                    ui.painter().rect(
                                        sr,
                                        CornerRadius::same(10),
                                        sbg,
                                        Stroke::new(1.0, if sresp.hovered() { theme.accent } else { theme.divider }),
                                        egui::StrokeKind::Inside,
                                    );
                                    paint_studio_icon(
                                        ui,
                                        Rect::from_min_size(Pos2::new(sr.left() + 7.0, sr.top() + 3.0), Vec2::splat(13.0)),
                                        StudioIcon::FlatSearch,
                                        None,
                                        is_dark,
                                        Color32::WHITE,
                                    );
                                    ui.painter().text(
                                        Pos2::new(sr.left() + 23.0, sr.center().y),
                                        Align2::LEFT_CENTER,
                                        search_lbl,
                                        egui::FontId::proportional(9.9),
                                        theme.muted,
                                    );
                                    let key_r = Rect::from_min_size(Pos2::new(sr.right() - 22.0, sr.top() + 2.5), Vec2::new(16.0, 15.0));
                                    ui.painter().rect(
                                        key_r,
                                        CornerRadius::same(4),
                                        theme.panel_header,
                                        Stroke::new(1.0, theme.divider),
                                        egui::StrokeKind::Inside,
                                    );
                                    ui.painter().text(
                                        key_r.center(),
                                        Align2::CENTER_CENTER,
                                        "F",
                                        egui::FontId::monospace(9.4),
                                        theme.accent,
                                    );
                                    if sresp
                                        .on_hover_cursor(CursorIcon::PointingHand)
                                        .on_hover_text("Open Fuzzy Command Palette (F / Ctrl+K)")
                                        .clicked()
                                    {
                                        pending_action = Some("search");
                                    }
                                });
                            });

                            // Hairline separator between tabs and tool buttons
                            let (hr, _) = ui.allocate_exact_size(Vec2::new(ui.available_width().max(100.0), 1.0), Sense::hover());
                            ui.painter().line_segment([hr.left_center(), hr.right_center()], Stroke::new(1.0, theme.divider));

                            // --- Bottom Row: Contextual Grouped HiDPI CAD Tool Strip ---
                            egui::ScrollArea::horizontal()
                                .id_salt("aether_sc_ribbon_scroll")
                                .scroll_bar_visibility(egui::scroll_area::ScrollBarVisibility::VisibleWhenNeeded)
                                .show(ui, |ui| {
                                    ui.horizontal(|ui| {
                                        ui.spacing_mut().item_spacing.x = 2.0;
                                        match self.ribbon_tab {
                                            RibbonTab::Model => {
                                                // Group 1: Sketch & 2D Curves
                                                ribbon_group(ui, &theme, Some("Sketch"), "Sketch", &mut open_group, &mut open_x, |ui| {
                                                    if ribbon_tool_btn(ui, &theme, StudioIcon::NewSketch, Some(IconAccent::Green), "Sketch", self.sketch.open, "Create 2D Parametric Sketch / On Face (K)").clicked() {
                                                        pending_action = Some("sketch");
                                                    }
                                                    if ribbon_tool_btn(ui, &theme, StudioIcon::Spline, None, "Spline", self.create_tool == Some(CreateTool::CurveSpline), "Create Editable 3D PolySpline Curve").clicked() {
                                                        pending_tool = Some(CreateTool::CurveSpline);
                                                    }
                                                    if ribbon_tool_btn(ui, &theme, StudioIcon::Circle, None, "Circle", self.create_tool == Some(CreateTool::CurveCircle), "Create Rational NURBS Circle Region").clicked() {
                                                        pending_tool = Some(CreateTool::CurveCircle);
                                                    }
                                                });
                                                ribbon_group_divider(ui, &theme);

                                                // Group 2: Create Solids
                                                ribbon_group(ui, &theme, Some("Create"), "Create", &mut open_group, &mut open_x, |ui| {
                                                    if ribbon_tool_btn(ui, &theme, StudioIcon::Extrude, Some(IconAccent::Blue), "Extrude", false, "Push/Pull Face or Extrude Closed Curve (E)").clicked() {
                                                        if self.picked_face.is_some() {
                                                            pending_action = Some("push_pull");
                                                        } else if !self.selected_curve_ids().is_empty() {
                                                            pending_action = Some("extrude_curve");
                                                        } else {
                                                            pending_action = Some("sketch");
                                                        }
                                                    }
                                                    if ribbon_tool_btn(ui, &theme, StudioIcon::Revolve, Some(IconAccent::Blue), "Revolve", self.create_tool == Some(CreateTool::Revolve), "Revolve Profile / Rational NURBS Revolve").clicked() {
                                                        pending_action = Some("revolve_curve");
                                                    }
                                                    if ribbon_tool_btn(ui, &theme, StudioIcon::Box, Some(IconAccent::Blue), "Box", self.create_tool == Some(CreateTool::Box), "Create Closed Planar B-Rep Box").clicked() {
                                                        pending_tool = Some(CreateTool::Box);
                                                    }
                                                    if ribbon_tool_btn(ui, &theme, StudioIcon::Cylinder, Some(IconAccent::Blue), "Cylinder", self.create_tool == Some(CreateTool::Cylinder), "Create Closed Analytic Cylinder").clicked() {
                                                        pending_tool = Some(CreateTool::Cylinder);
                                                    }
                                                    if ribbon_tool_btn(ui, &theme, StudioIcon::Sphere, Some(IconAccent::Blue), "Sphere", self.create_tool == Some(CreateTool::Sphere), "Create Closed Analytic Sphere").clicked() {
                                                        pending_tool = Some(CreateTool::Sphere);
                                                    }
                                                });
                                                ribbon_group_divider(ui, &theme);

                                                // Group 3: Modify Solids
                                                ribbon_group(ui, &theme, Some("Modify"), "Modify", &mut open_group, &mut open_x, |ui| {
                                                    if ribbon_tool_btn(ui, &theme, StudioIcon::Fillet, Some(IconAccent::Blue), "Fillet", false, "Interactive Drag Fillet (+) / Chamfer (−) (B)").clicked() {
                                                        pending_action = Some("bevel");
                                                    }
                                                    if ribbon_tool_btn(ui, &theme, StudioIcon::Shell, Some(IconAccent::Blue), "Shell", false, "Hollow Solid Shell (O)").clicked() {
                                                        pending_action = Some("shell");
                                                    }
                                                    if ribbon_tool_btn(ui, &theme, StudioIcon::PushPull, Some(IconAccent::Blue), "Push/Pull", false, "Direct Face Push / Pull (E)").clicked() {
                                                        pending_action = Some("push_pull");
                                                    }
                                                    if ribbon_tool_btn(ui, &theme, StudioIcon::BooleanCut, Some(IconAccent::Orange), "Combine", false, "Boolean Difference A \\ B (Q)").clicked() {
                                                        pending_action = Some("bool_diff");
                                                    }
                                                    if ribbon_tool_btn(ui, &theme, StudioIcon::PlaneCut, Some(IconAccent::Orange), "Split", self.create_tool == Some(CreateTool::PlaneCut), "Plane Cut / Split Solid (C)").clicked() {
                                                        pending_tool = Some(CreateTool::PlaneCut);
                                                    }
                                                });
                                                ribbon_group_divider(ui, &theme);

                                                // Group 4: Transform & Arrange
                                                ribbon_group(ui, &theme, Some("Arrange"), "Arrange", &mut open_group, &mut open_x, |ui| {
                                                    if ribbon_tool_btn(ui, &theme, StudioIcon::Move, Some(IconAccent::Blue), "Move", false, "Modal Translate / Drag CV (G)").clicked() {
                                                        pending_action = Some("move");
                                                    }
                                                    if ribbon_tool_btn(ui, &theme, StudioIcon::Mirror, Some(IconAccent::Teal), "Mirror", self.create_tool == Some(CreateTool::Mirror), "Mirror Across Symmetry Plane (Alt+X)").clicked() {
                                                        pending_tool = Some(CreateTool::Mirror);
                                                    }
                                                    if ribbon_tool_btn(ui, &theme, StudioIcon::Array, Some(IconAccent::Teal), "Pattern", self.create_tool == Some(CreateTool::Array), "Rectangular / Radial Pattern Array").clicked() {
                                                        pending_tool = Some(CreateTool::Array);
                                                    }
                                                });
                                                ribbon_group_divider(ui, &theme);

                                                // Group 5: Measure, Formulas & Part Family Configs
                                                ribbon_group(ui, &theme, None, "Parametric", &mut open_group, &mut open_x, |ui| {
                                                    if ribbon_tool_btn(ui, &theme, StudioIcon::MeasureDist, Some(IconAccent::Gold), "Measure", self.measure.active, "3D Point-to-Point Caliper Measure (M)").clicked() {
                                                        pending_action = Some("measure");
                                                    }
                                                    if ribbon_tool_btn(ui, &theme, StudioIcon::FormulaFx, Some(IconAccent::Teal), "fx Sheet", self.eng.formulas.open, "Open fx Symbolic Formula & Parameter Sheet").clicked() {
                                                        pending_action = Some("toggle_formulas");
                                                    }
                                                    if ribbon_tool_btn(ui, &theme, StudioIcon::BomTable, Some(IconAccent::Blue), "Configs", self.eng.configs.open, "Open Multi-Variant Design Configurations / Part Family Table").clicked() {
                                                        pending_action = Some("toggle_configs");
                                                    }
                                                });
                                            }
                                            RibbonTab::Surface => {
                                                ribbon_group(ui, &theme, Some("Surface"), "Freeform", &mut open_group, &mut open_x, |ui| {
                                                    if ribbon_tool_btn(ui, &theme, StudioIcon::Loft, Some(IconAccent::Orange), "Loft", self.create_tool == Some(CreateTool::Loft), "NURBS Multi-Section Loft (L)").clicked() {
                                                        pending_action = Some("loft");
                                                    }
                                                    if ribbon_tool_btn(ui, &theme, StudioIcon::Sweep, Some(IconAccent::Orange), "Sweep", self.create_tool == Some(CreateTool::Sweep), "1/2-Rail Bishop RMF Sweep (Shift+P)").clicked() {
                                                        pending_action = Some("sweep");
                                                    }
                                                    if ribbon_tool_btn(ui, &theme, StudioIcon::CoonsSquare, Some(IconAccent::Orange), "Square", self.create_tool == Some(CreateTool::Square), "4-Sided Coons Boundary Patch").clicked() {
                                                        pending_action = Some("square");
                                                    }
                                                    if ribbon_tool_btn(ui, &theme, StudioIcon::Xnurbs, Some(IconAccent::Orange), "xNURBS", self.create_tool == Some(CreateTool::Xnurbs), "3–6 Sided Adaptive G0/G1/G2 xNURBS Patch").clicked() {
                                                        pending_tool = Some(CreateTool::Xnurbs);
                                                    }
                                                });
                                                ribbon_group_divider(ui, &theme);
                                                ribbon_group(ui, &theme, Some("ClassA"), "Class-A & SubD", &mut open_group, &mut open_x, |ui| {
                                                    if ribbon_tool_btn(ui, &theme, StudioIcon::G2Fillet, Some(IconAccent::Orange), "G2 Fillet", self.create_tool == Some(CreateTool::G2Fillet), "Single-Span Degree-5 Class-A G2 Fillet").clicked() {
                                                        pending_tool = Some(CreateTool::G2Fillet);
                                                    }
                                                    if ribbon_tool_btn(ui, &theme, StudioIcon::ClassA, Some(IconAccent::Orange), "Class-A", self.create_tool == Some(CreateTool::ClassA), "Class-A G3 Fender Surface Pair").clicked() {
                                                        pending_tool = Some(CreateTool::ClassA);
                                                    }
                                                    if ribbon_tool_btn(ui, &theme, StudioIcon::SurfaceMatch, Some(IconAccent::Teal), "Match", false, "Match Selected Class-A / NURBS Surface Seam (G0–G3)").clicked() {
                                                        pending_action = Some("class_a_match");
                                                    }
                                                    if ribbon_tool_btn(ui, &theme, StudioIcon::SurfaceFair, Some(IconAccent::Green), "Fair", false, "Variational Thin-Plate Energy Fairing (Locks G2 Boundaries)").clicked() {
                                                        pending_action = Some("class_a_fair");
                                                    }
                                                    if ribbon_tool_btn(ui, &theme, StudioIcon::Subd, Some(IconAccent::Gold), "SubD", self.create_tool == Some(CreateTool::Subd), "Catmull-Clark SubD -> Exact NURBS").clicked() {
                                                        pending_tool = Some(CreateTool::Subd);
                                                    }
                                                    if ribbon_tool_btn(ui, &theme, StudioIcon::Thicken, Some(IconAccent::Orange), "Thicken", self.create_tool == Some(CreateTool::Thicken), "Thicken Open Surface -> Solid Shell").clicked() {
                                                        pending_tool = Some(CreateTool::Thicken);
                                                    }
                                                    if ribbon_tool_btn(ui, &theme, StudioIcon::SdfMesh, Some(IconAccent::Red), "SDF Mesh", self.create_tool == Some(CreateTool::Sdf), "Implicit SDF Surface Extraction").clicked() {
                                                        pending_tool = Some(CreateTool::Sdf);
                                                    }
                                                });
                                                ribbon_group_divider(ui, &theme);
                                                ribbon_group(ui, &theme, Some("Analyze"), "Analyze", &mut open_group, &mut open_x, |ui| {
                                                    if ribbon_tool_btn(ui, &theme, StudioIcon::ContinuityCheck, Some(IconAccent::Green), "Continuity", !self.eng.class_a.seam_reports.is_empty(), "Analyze Live G0/G1/G2/G3 Boundary Seam Continuity").clicked() {
                                                        pending_action = Some("class_a_analyze");
                                                    }
                                                    if ribbon_tool_btn(ui, &theme, StudioIcon::ZebraStripes, Some(IconAccent::Violet), "Zebra", self.shader_mode == 1, "Toggle Rotatable GPU Zebra Reflection Stripes").clicked() {
                                                        self.shader_mode = if self.shader_mode == 1 { 0 } else { 1 };
                                                    }
                                                    if ribbon_tool_btn(ui, &theme, StudioIcon::Isophotes, Some(IconAccent::Blue), "Isophotes", self.shader_mode == 12, "Toggle Real-Time GPU Class-A Isophote Contour Lines").clicked() {
                                                        pending_action = Some("sh_12");
                                                    }
                                                    if ribbon_tool_btn(ui, &theme, StudioIcon::CurvatureComb, Some(IconAccent::Teal), "Combs", self.show_combs, "Toggle Auto-Scale 3D Curvature Combs").clicked() {
                                                        pending_action = Some("toggle_combs");
                                                    }
                                                    if ribbon_tool_btn(ui, &theme, StudioIcon::IsoGrid, Some(IconAccent::Gold), "Iso-Grid", self.eng.class_a.show_iso_grid, "Toggle Parametric U/V Surface Iso-Curve Grid").clicked() {
                                                        pending_action = Some("toggle_iso_grid");
                                                    }
                                                });
                                            }
                                            RibbonTab::SheetMetal => {
                                                ribbon_group(ui, &theme, None, "Sheet Metal (DIN 6935)", &mut open_group, &mut open_x, |ui| {
                                                    if ribbon_tool_btn(ui, &theme, StudioIcon::SheetMetal, Some(IconAccent::Teal), "Fold 3D", false, "Generate 3D Folded Sheet Metal B-Rep").clicked() {
                                                        pending_wb_op = Some("sm_fold");
                                                    }
                                                    if ribbon_tool_btn(ui, &theme, StudioIcon::UnfoldFlat, Some(IconAccent::Gold), "Unfold 2D", false, "Unfold 3D Sheet Metal to Flat Pattern").clicked() {
                                                        pending_wb_op = Some("sm_unfold");
                                                    }
                                                    if ribbon_tool_btn(ui, &theme, StudioIcon::Nesting2D, Some(IconAccent::Blue), "2D Nest", false, "Run True-Shape Concave Sheet Nesting").clicked() {
                                                        pending_wb_op = Some("sm_nest");
                                                    }
                                                    if ribbon_tool_btn(ui, &theme, StudioIcon::ExportFile, Some(IconAccent::Teal), "Export DXF", false, "Export 2D Flat Pattern / Nested Layout DXF").clicked() {
                                                        pending_wb_op = Some("sm_dxf");
                                                    }
                                                });
                                            }
                                            RibbonTab::Assembly => {
                                                ribbon_group(ui, &theme, None, "Real Scene SE(3) Assembly", &mut open_group, &mut open_x, |ui| {
                                                    if ribbon_tool_btn(ui, &theme, StudioIcon::Assembly, Some(IconAccent::Gold), "Solve Mates", false, "Solve Real Scene SE(3) Multi-Body Mates").clicked() {
                                                        pending_wb_op = Some("asm_solve");
                                                    }
                                                    let play_ico = if self.eng.assembly.anim_playing {
                                                        StudioIcon::PauseMotion
                                                    } else {
                                                        StudioIcon::PlayMotion
                                                    };
                                                    let play_acc = if self.eng.assembly.anim_playing {
                                                        Some(IconAccent::Gold)
                                                    } else {
                                                        Some(IconAccent::Green)
                                                    };
                                                    if ribbon_tool_btn(ui, &theme, play_ico, play_acc, if self.eng.assembly.anim_playing { "Pause" } else { "Play Motion" }, self.eng.assembly.anim_playing, "Toggle Live 60 FPS Kinematic Motion Playback (with Joint Limits & BVH Collision-Stop)").clicked() {
                                                        pending_wb_op = Some("asm_play");
                                                    }
                                                    if ribbon_tool_btn(ui, &theme, StudioIcon::InterferenceCheck, Some(IconAccent::Red), "BVH Check", false, "Run All-Pairs BVH Interference & Minimum Clearance Check").clicked() {
                                                        pending_wb_op = Some("asm_bvh");
                                                    }
                                                    let exp_on = self.eng.assembly.explode_factor > 0.01;
                                                    if ribbon_tool_btn(ui, &theme, StudioIcon::ExplodeView, Some(IconAccent::Orange), "Explode", exp_on, "Toggle Live 60 FPS Exploded View (0% ↔ 70%)").clicked() {
                                                        pending_wb_op = Some("asm_explode");
                                                    }
                                                    if ribbon_tool_btn(ui, &theme, StudioIcon::BomTable, Some(IconAccent::Teal), "BOM Table", self.eng.assembly.bom_open, "Open Bill of Materials (BOM) Mass & Volume Table").clicked() {
                                                        pending_wb_op = Some("asm_bom");
                                                    }
                                                    if ribbon_tool_btn(ui, &theme, StudioIcon::ToleranceGdt, Some(IconAccent::Gold), "GD&T Stack", false, "Run 10,000-Sample Monte-Carlo Tolerance Stack-Up").clicked() {
                                                        pending_wb_op = Some("asm_tol");
                                                    }
                                                    if ribbon_tool_btn(ui, &theme, StudioIcon::ExportFile, Some(IconAccent::Blue), "Export STEP", false, "Export Multi-Body STEP AP242 Assembly").clicked() {
                                                        pending_wb_op = Some("asm_step");
                                                    }
                                                });
                                            }
                                            RibbonTab::Drawing => {
                                                ribbon_group(ui, &theme, None, "4-View HLR Blueprints", &mut open_group, &mut open_x, |ui| {
                                                    if ribbon_tool_btn(ui, &theme, StudioIcon::DrawingHlr, Some(IconAccent::Violet), "4-View HLR", false, "Project Front/Top/Right/Iso Hidden-Line Drawing with Auto Dims & Title Block").clicked() {
                                                        pending_wb_op = Some("draw_hlr");
                                                    }
                                                    if ribbon_tool_btn(ui, &theme, StudioIcon::MeasureDist, Some(IconAccent::Gold), "2D Dim Tool", self.eng.drawing.dim_tool_active, "Place Interactive Point-to-Point 2D Dimensions on the Blueprint Sheet").clicked() {
                                                        self.eng.drawing.dim_tool_active = !self.eng.drawing.dim_tool_active;
                                                        if !self.eng.drawing.dim_tool_active {
                                                            self.eng.drawing.dim_pick_first = None;
                                                        } else if !self.eng.drawing.views.is_empty() {
                                                            self.eng.drawing.preview_open = true;
                                                        }
                                                    }
                                                    if ribbon_tool_btn(ui, &theme, StudioIcon::ExportFile, Some(IconAccent::Violet), "Export SVG", false, "Export Annotated ISO/ANSI Multi-View Blueprint (.svg)").clicked() {
                                                        pending_wb_op = Some("draw_svg");
                                                    }
                                                    if ribbon_tool_btn(ui, &theme, StudioIcon::ExportFile, Some(IconAccent::Teal), "Export DXF", false, "Export 5-Layer Production Engineering Sheet (.dxf)").clicked() {
                                                        pending_wb_op = Some("draw_dxf");
                                                    }
                                                });
                                            }
                                            RibbonTab::Cam => {
                                                ribbon_group(ui, &theme, None, "CNC Milling & 3D Printing", &mut open_group, &mut open_x, |ui| {
                                                    if ribbon_tool_btn(ui, &theme, StudioIcon::CamMill, Some(IconAccent::Orange), "Multi-Op Setup", self.eng.cam.setup_view_open && self.eng.cam.mode != CamSubMode::Additive3DPrint, "Generate Full Multi-Op CNC Setup (Stock + WCS + Gouge Check + Post G-Code)").clicked() {
                                                        self.eng.cam.setup_view_open = true;
                                                        self.eng.cam.mode = CamSubMode::Surface3Axis;
                                                        pending_wb_op = Some("cam_setup");
                                                    }
                                                    if ribbon_tool_btn(ui, &theme, StudioIcon::CamPocket, Some(IconAccent::Orange), "2.5D Pocket", !self.eng.cam.setup_view_open && self.eng.cam.mode == CamSubMode::Pocket25D, "Generate 2.5D Pocket Clearing Toolpath").clicked() {
                                                        self.eng.cam.setup_view_open = false;
                                                        self.eng.cam.mode = CamSubMode::Pocket25D;
                                                        pending_wb_op = Some("cam_gen");
                                                    }
                                                    if ribbon_tool_btn(ui, &theme, StudioIcon::CamFiveAxis, Some(IconAccent::Gold), "3+2 5-Axis", !self.eng.cam.setup_view_open && self.eng.cam.mode == CamSubMode::Indexed5Axis, "Generate Indexed 3+2 5-Axis Toolpath").clicked() {
                                                        self.eng.cam.setup_view_open = false;
                                                        self.eng.cam.mode = CamSubMode::Indexed5Axis;
                                                        pending_wb_op = Some("cam_gen");
                                                    }
                                                    if ribbon_tool_btn(ui, &theme, StudioIcon::Print3D, Some(IconAccent::Teal), "3D Print", self.eng.cam.mode == CamSubMode::Additive3DPrint, "Slice B-Rep with Gyroid FDM Infill").clicked() {
                                                        self.eng.cam.mode = CamSubMode::Additive3DPrint;
                                                        pending_wb_op = Some("cam_gen");
                                                    }
                                                    if ribbon_tool_btn(ui, &theme, StudioIcon::ExportFile, Some(IconAccent::Blue), "Post G-Code", false, "Export Post-Processed Multi-Op ISO G-Code (.nc / .gcode)").clicked() {
                                                        pending_wb_op = Some("cam_gcode");
                                                    }
                                                });
                                            }
                                            RibbonTab::Fea => {
                                                ribbon_group(ui, &theme, None, "Finite Element & Generative", &mut open_group, &mut open_x, |ui| {
                                                    let fix_on = self.eng.fea.bc_pick_mode == crate::workbenches::FeaBcPickMode::FixedSupport;
                                                    if ribbon_tool_btn(ui, &theme, StudioIcon::FeaFixed, Some(IconAccent::Green), "Pick Fixed", fix_on, "Click 3D faces to assign Fixed Support clamps").clicked() {
                                                        self.eng.fea.bc_pick_mode = if fix_on {
                                                            crate::workbenches::FeaBcPickMode::None
                                                        } else {
                                                            crate::workbenches::FeaBcPickMode::FixedSupport
                                                        };
                                                    }
                                                    let load_on = matches!(
                                                        self.eng.fea.bc_pick_mode,
                                                        crate::workbenches::FeaBcPickMode::PressureLoad | crate::workbenches::FeaBcPickMode::ForceLoad
                                                    );
                                                    if ribbon_tool_btn(ui, &theme, StudioIcon::FeaLoad, Some(IconAccent::Orange), "Pick Load", load_on, "Click 3D faces to apply Surface Pressure or Force Traction").clicked() {
                                                        self.eng.fea.bc_pick_mode = if load_on {
                                                            crate::workbenches::FeaBcPickMode::None
                                                        } else {
                                                            crate::workbenches::FeaBcPickMode::PressureLoad
                                                        };
                                                    }
                                                    if ribbon_tool_btn(ui, &theme, StudioIcon::FeaMesh, Some(IconAccent::Red), "Static/Modal", self.eng.fea.mode == FeaSubMode::StaticModal, "Solve TET4/TET10 Static Von Mises, Safety Factor & 3 Modal Modes").clicked() {
                                                        self.eng.fea.mode = FeaSubMode::StaticModal;
                                                        pending_wb_op = Some("fea_static");
                                                    }
                                                    if ribbon_tool_btn(ui, &theme, StudioIcon::FeaThermal, Some(IconAccent::Orange), "Thermal", self.eng.fea.mode == FeaSubMode::Thermal, "Solve Steady-State 3D Fourier Heat & Coupled Thermo-Mechanical").clicked() {
                                                        self.eng.fea.mode = FeaSubMode::Thermal;
                                                        pending_wb_op = Some("fea_thermal");
                                                    }
                                                    if ribbon_tool_btn(ui, &theme, StudioIcon::SimpTopOpt, Some(IconAccent::Red), "SIMP TopOpt", self.eng.fea.mode == FeaSubMode::TopOpt, "Run 3D SIMP Generative Topology Optimization on Active Solid").clicked() {
                                                        self.eng.fea.mode = FeaSubMode::TopOpt;
                                                        pending_wb_op = Some("fea_simp");
                                                    }
                                                    if ribbon_tool_btn(ui, &theme, StudioIcon::MeshToBrep, Some(IconAccent::Green), "To B-Rep", false, "Export Taubin-Smoothed SIMP TopOpt as Editable B-Rep Solid").clicked() {
                                                        pending_wb_op = Some("fea_insert_brep");
                                                    }
                                                });
                                            }
                                            RibbonTab::Inspect => {
                                                ribbon_group(ui, &theme, None, "Inspection, Mold & Remesh", &mut open_group, &mut open_x, |ui| {
                                                    if ribbon_tool_btn(ui, &theme, StudioIcon::MassProps, Some(IconAccent::Green), "Mass Props", false, "Compute Exact Volume, Area, Centroid & Inertia").clicked() {
                                                        pending_wb_op = Some("insp_mass");
                                                    }
                                                    if ribbon_tool_btn(ui, &theme, StudioIcon::MeasureDist, Some(IconAccent::Teal), "Distance", false, "Compute Exact BVH Shortest Distance").clicked() {
                                                        pending_wb_op = Some("insp_dist");
                                                    }
                                                    if ribbon_tool_btn(ui, &theme, StudioIcon::MoldSplit, Some(IconAccent::Orange), "Mold & Feat", false, "Recognize Holes/Fillets & Draft/Moldability").clicked() {
                                                        pending_wb_op = Some("insp_mold");
                                                    }
                                                    if ribbon_tool_btn(ui, &theme, StudioIcon::DraftMap, Some(IconAccent::Green), "Draft Map", self.shader_mode == 11, "Toggle Real-Time GPU Mold Draft Angle Map (+Z Pull)").clicked() {
                                                        pending_action = Some("sh_11");
                                                    }
                                                    if ribbon_tool_btn(ui, &theme, StudioIcon::Remesh, Some(IconAccent::Blue), "Remesh", false, "Run Botsch–Kobbelt Isotropic Remeshing").clicked() {
                                                        pending_wb_op = Some("insp_remesh");
                                                    }
                                                    if ribbon_tool_btn(ui, &theme, StudioIcon::RepColors, Some(IconAccent::Violet), "Rep Colors", self.shader_mode == 6, "Toggle Geometry Rep Type Colors (T)").clicked() {
                                                        pending_action = Some("toggle_rep");
                                                    }
                                                });
                                            }
                                        }
                                    });
                                });
                        });
                    });
                });
            });

        if open_group != prev_open_group && open_group.is_some() {
            self.open_popover = None;
            self.context_menu_pos = None;
        }
        self.open_ribbon_group = open_group;
        self.ribbon_dropdown_x = open_x;

        // Render active Ribbon dropdown menu (Workspace Switcher or Group footer dropdown)
        self.show_ribbon_dropdown(
            ctx,
            &theme,
            prev_open_group == self.open_ribbon_group,
            &mut pending_action,
            &mut pending_tool,
        );

        if let Some(tool) = pending_tool {
            self.open_ribbon_group = None;
            self.open_tool(tool);
        }
        if let Some(act) = pending_action {
            self.open_ribbon_group = None;
            self.run_action(act);
        }
        if let Some(op) = pending_wb_op {
            self.open_ribbon_group = None;
            self.exec_workbench_ribbon_op(op);
        }
    }

    fn show_ribbon_dropdown(
        &mut self,
        ctx: &egui::Context,
        theme: &StudioTheme,
        can_dismiss_outside: bool,
        pending_action: &mut Option<&'static str>,
        pending_tool: &mut Option<CreateTool>,
    ) {
        let Some(group) = self.open_ribbon_group else {
            return;
        };
        let screen = ctx.content_rect();
        let x = self.ribbon_dropdown_x.clamp(screen.left() + 8.0, (screen.right() - 252.0).max(8.0));
        let mut close_now = false;
        let is_dark = theme.mode == ThemeMode::Dark;

        let area_resp = egui::Area::new(egui::Id::unique("aether_sc_ribbon_dropdown"))
            .fixed_pos(Pos2::new(x, screen.top() + TOP_CHROME_H + 2.0))
            .order(egui::Order::Foreground)
            .show(ctx, |ui| {
                theme.modal_frame(6).show(ui, |ui| {
                    ui.set_width(244.0);
                    match group {
                        "__workspace" => {
                            ui.label(RichText::new("SWITCH WORKSPACE").size(9.4).strong().color(theme.muted));
                            hairline(ui, theme);
                            for wb in ActiveWorkbench::ALL {
                                let active = self.eng.workbench == wb;
                                let w = ui.available_width();
                                let (r, resp) = ui.allocate_exact_size(Vec2::new(w, 30.0), Sense::click());
                                let bg = if active {
                                    Color32::from_rgba_unmultiplied(wb.accent().r(), wb.accent().g(), wb.accent().b(), 34)
                                } else if resp.hovered() {
                                    theme.control_hover_fill
                                } else {
                                    Color32::TRANSPARENT
                                };
                                if bg != Color32::TRANSPARENT {
                                    ui.painter().rect_filled(r, CornerRadius::same(5), bg);
                                }
                                paint_studio_icon(
                                    ui,
                                    Rect::from_min_size(Pos2::new(r.left() + 6.0, r.top() + 5.0), Vec2::splat(20.0)),
                                    workbench_icon(wb),
                                    None,
                                    is_dark,
                                    Color32::WHITE,
                                );
                                ui.painter().text(
                                    Pos2::new(r.left() + 32.0, r.center().y),
                                    Align2::LEFT_CENTER,
                                    wb.title(),
                                    egui::FontId::proportional(10.8),
                                    if active { theme.readable_accent(wb.accent()) } else { theme.text },
                                );
                                ui.painter().text(
                                    Pos2::new(r.right() - 6.0, r.center().y),
                                    Align2::RIGHT_CENTER,
                                    wb.shortcut(),
                                    egui::FontId::monospace(9.4),
                                    theme.muted,
                                );
                                if resp.on_hover_cursor(CursorIcon::PointingHand).clicked() {
                                    self.set_workbench(wb);
                                    close_now = true;
                                }
                            }
                        }
                        "Sketch" => {
                            if dropdown_cmd_row(ui, theme, StudioIcon::NewSketch, "2D Parametric Sketch / On Face", "K") {
                                *pending_action = Some("sketch");
                            }
                            hairline(ui, theme);
                            if dropdown_cmd_row(ui, theme, StudioIcon::Spline, "3D PolySpline Curve", "") {
                                *pending_tool = Some(CreateTool::CurveSpline);
                            }
                            if dropdown_cmd_row(ui, theme, StudioIcon::Circle, "Rational NURBS Circle", "") {
                                *pending_tool = Some(CreateTool::CurveCircle);
                            }
                            if dropdown_cmd_row(ui, theme, StudioIcon::Slot, "Rounded Slot Region", "") {
                                *pending_tool = Some(CreateTool::CurveSlot);
                            }
                            if dropdown_cmd_row(ui, theme, StudioIcon::LinePoly, "Line / Rect / Arc / 3D Helix", "") {
                                *pending_tool = Some(CreateTool::CurveLine);
                            }
                        }
                        "Create" => {
                            if dropdown_cmd_row(ui, theme, StudioIcon::Extrude, "Extrude Curve / Push-Pull", "E") {
                                *pending_action = Some("extrude_curve");
                            }
                            if dropdown_cmd_row(ui, theme, StudioIcon::Revolve, "Revolve Curve / NURBS Revolve", "") {
                                *pending_action = Some("revolve_curve");
                            }
                            if dropdown_cmd_row(ui, theme, StudioIcon::Loft, "Solid Loft Closed Curves", "L") {
                                *pending_action = Some("loft_solid");
                            }
                            if dropdown_cmd_row(ui, theme, StudioIcon::Sweep, "1/2-Rail Sweep", "⇧P") {
                                *pending_action = Some("sweep");
                            }
                            hairline(ui, theme);
                            if dropdown_cmd_row(ui, theme, StudioIcon::Box, "B-Rep Box Solid", "") {
                                *pending_tool = Some(CreateTool::Box);
                            }
                            if dropdown_cmd_row(ui, theme, StudioIcon::Cylinder, "Analytic Cylinder Solid", "") {
                                *pending_tool = Some(CreateTool::Cylinder);
                            }
                            if dropdown_cmd_row(ui, theme, StudioIcon::Sphere, "Analytic Sphere Solid", "") {
                                *pending_tool = Some(CreateTool::Sphere);
                            }
                            if dropdown_cmd_row(ui, theme, StudioIcon::SdfMesh, "Implicit SDF Polygon Mesh", "") {
                                *pending_tool = Some(CreateTool::Sdf);
                            }
                        }
                        "Modify" => {
                            if dropdown_cmd_row(ui, theme, StudioIcon::Fillet, "Fillet Edges (+drag)", "B") {
                                *pending_action = Some("bevel");
                            }
                            if dropdown_cmd_row(ui, theme, StudioIcon::Chamfer, "Chamfer Edges (−drag)", "B") {
                                *pending_action = Some("bevel");
                            }
                            if dropdown_cmd_row(ui, theme, StudioIcon::PushPull, "Push / Pull Face", "E") {
                                *pending_action = Some("push_pull");
                            }
                            if dropdown_cmd_row(ui, theme, StudioIcon::Draft, "Draft / Taper Face (+5°)", "") {
                                *pending_action = Some("draft_face");
                            }
                            if dropdown_cmd_row(ui, theme, StudioIcon::Shell, "Shell / Hollow Solid", "O") {
                                *pending_action = Some("shell");
                            }
                            hairline(ui, theme);
                            if dropdown_cmd_row(ui, theme, StudioIcon::BooleanCut, "Boolean Difference (A \\ B)", "Q") {
                                *pending_action = Some("bool_diff");
                            }
                            if dropdown_cmd_row(ui, theme, StudioIcon::BooleanUnion, "Boolean Union (A ∪ B)", "") {
                                *pending_action = Some("bool_union");
                            }
                            if dropdown_cmd_row(ui, theme, StudioIcon::PlaneCut, "Plane Cut / Split Solid", "C") {
                                *pending_tool = Some(CreateTool::PlaneCut);
                            }
                            if dropdown_cmd_row(ui, theme, StudioIcon::Box, "Convert Curved/SDF -> B-Rep", "") {
                                *pending_action = Some("convert_to_brep");
                            }
                        }
                        "Arrange" => {
                            if dropdown_cmd_row(ui, theme, StudioIcon::Move, "Move / Drag CV Live", "G") {
                                *pending_action = Some("move");
                            }
                            if dropdown_cmd_row(ui, theme, StudioIcon::Rotate, "Rotate Selected", "R") {
                                *pending_action = Some("rotate");
                            }
                            if dropdown_cmd_row(ui, theme, StudioIcon::Scale, "Scale Selected", "S") {
                                *pending_action = Some("scale");
                            }
                            hairline(ui, theme);
                            if dropdown_cmd_row(ui, theme, StudioIcon::Mirror, "Mirror Across Plane", "Alt+X") {
                                *pending_tool = Some(CreateTool::Mirror);
                            }
                            if dropdown_cmd_row(ui, theme, StudioIcon::Array, "Rectangular / Radial Array", "") {
                                *pending_tool = Some(CreateTool::Array);
                            }
                            if dropdown_cmd_row(ui, theme, StudioIcon::Spline, "Curve Path Array", "") {
                                *pending_action = Some("array_curve");
                            }
                        }
                        "Surface" => {
                            if dropdown_cmd_row(ui, theme, StudioIcon::Loft, "NURBS Loft Surface", "L") {
                                *pending_action = Some("loft");
                            }
                            if dropdown_cmd_row(ui, theme, StudioIcon::Sweep, "1/2-Rail Sweep Surface", "⇧P") {
                                *pending_action = Some("sweep");
                            }
                            if dropdown_cmd_row(ui, theme, StudioIcon::CoonsSquare, "4-Sided Coons Square Patch", "") {
                                *pending_action = Some("square");
                            }
                            if dropdown_cmd_row(ui, theme, StudioIcon::Xnurbs, "xNURBS Multi-Sided (3–6)", "") {
                                *pending_tool = Some(CreateTool::Xnurbs);
                            }
                            if dropdown_cmd_row(ui, theme, StudioIcon::Spline, "Bridge Two Curves (G1)", "") {
                                *pending_action = Some("bridge_curves");
                            }
                        }
                        "ClassA" => {
                            if dropdown_cmd_row(ui, theme, StudioIcon::G2Fillet, "Single-Span Deg-5 G2 Fillet", "") {
                                *pending_tool = Some(CreateTool::G2Fillet);
                            }
                            if dropdown_cmd_row(ui, theme, StudioIcon::G2Fillet, "6-Sided Setback Corner Blend", "") {
                                *pending_action = Some("setback");
                            }
                            if dropdown_cmd_row(ui, theme, StudioIcon::ClassA, "Class-A G3 Fender Pair", "") {
                                *pending_tool = Some(CreateTool::ClassA);
                            }
                            if dropdown_cmd_row(ui, theme, StudioIcon::Subd, "Catmull-Clark SubD Body", "") {
                                *pending_tool = Some(CreateTool::Subd);
                            }
                            if dropdown_cmd_row(ui, theme, StudioIcon::Thicken, "Thicken Open Sheet -> Solid", "") {
                                *pending_tool = Some(CreateTool::Thicken);
                            }
                        }
                        "Analyze" => {
                            if dropdown_cmd_row(ui, theme, StudioIcon::ContinuityCheck, "Class-A Seam Continuity Check (G0–G3)", "") {
                                *pending_action = Some("class_a_analyze");
                            }
                            if dropdown_cmd_row(ui, theme, StudioIcon::CurvatureComb, "Toggle 3D Curvature Combs", "") {
                                *pending_action = Some("toggle_combs");
                            }
                            if dropdown_cmd_row(ui, theme, StudioIcon::IsoGrid, "Toggle Parametric U/V Iso-Grid", "") {
                                *pending_action = Some("toggle_iso_grid");
                            }
                            if dropdown_cmd_row(ui, theme, StudioIcon::ZebraStripes, "Zebra Reflection Stripes", "") {
                                *pending_action = Some("sh_1");
                            }
                            if dropdown_cmd_row(ui, theme, StudioIcon::Isophotes, "Isophote Reflection Contours", "") {
                                *pending_action = Some("sh_12");
                            }
                            if dropdown_cmd_row(ui, theme, StudioIcon::FlatDisplay, "Gaussian Curvature K", "") {
                                *pending_action = Some("sh_3");
                            }
                            if dropdown_cmd_row(ui, theme, StudioIcon::FlatDisplay, "Mean Curvature H", "") {
                                *pending_action = Some("sh_9");
                            }
                            if dropdown_cmd_row(ui, theme, StudioIcon::FlatDisplay, "Max Principal Curvature κ", "") {
                                *pending_action = Some("sh_10");
                            }
                            if dropdown_cmd_row(ui, theme, StudioIcon::DraftMap, "Mold Draft Angle (+Z Pull)", "") {
                                *pending_action = Some("sh_11");
                            }
                            if dropdown_cmd_row(ui, theme, StudioIcon::RepColors, "Geometry Rep Colors (T)", "T") {
                                *pending_action = Some("toggle_rep");
                            }
                            if dropdown_cmd_row(ui, theme, StudioIcon::FlatDisplay, "Reset Studio Shading", "") {
                                *pending_action = Some("sh_0");
                            }
                        }
                        _ => close_now = true,
                    }
                });
            });

        if !close_now
            && can_dismiss_outside
            && ctx.input(|i| i.pointer.any_pressed())
            && let Some(pos) = ctx.input(|i| i.pointer.interact_pos())
            && !area_resp.response.rect.contains(pos)
        {
            close_now = true;
        }
        if close_now {
            self.open_ribbon_group = None;
        }
    }

    /// Executes quick actions directly triggered from Engineering Workbench Ribbon tabs.
    fn exec_workbench_ribbon_op(&mut self, op: &str) {
        let target = self
            .active_target_body_id()
            .and_then(|id| self.doc.bodies.iter().find(|b| b.id == id).cloned());
        match op {
            "sm_fold" => match self.eng.sheet_metal.fold_into_doc(&mut self.doc) {
                Ok((id, msg)) => {
                    self.sync_doc_changed();
                    self.select_body(id, false);
                    self.cam.frame_scene(&self.doc, &self.selected_ids);
                    self.set_toast(msg, false);
                }
                Err(e) => self.set_toast(e, true),
            },
            "sm_unfold" => match self.eng.sheet_metal.unfold_now() {
                Ok(msg) => self.set_toast(msg, false),
                Err(e) => self.set_toast(e, true),
            },
            "sm_nest" => {
                let msg = self.eng.sheet_metal.run_nesting();
                self.set_toast(msg, false);
            }
            "sm_dxf" => self.export_sheet_metal_dxf_dialog(),
            "asm_solve" => {
                let msg = self.eng.assembly.solve_scene_assembly(&self.doc);
                self.set_toast(msg, false);
            }
            "asm_play" => {
                self.eng.assembly.anim_playing = !self.eng.assembly.anim_playing;
                self.eng.assembly.collision_stopped = false;
                self.set_toast(
                    if self.eng.assembly.anim_playing {
                        "Assembly Kinematic Motion Playing (BVH Collision-Stop armed)"
                    } else {
                        "Assembly Kinematic Motion Paused"
                    },
                    false,
                );
            }
            "asm_bvh" => {
                let msg = self.eng.assembly.check_scene_interference(&self.doc);
                let has_hit = self.eng.assembly.scene_collisions.iter().any(|p| p.interfering);
                self.set_toast(msg, has_hit);
            }
            "asm_explode" => {
                if self.eng.assembly.explode_factor > 0.01 {
                    self.eng.assembly.explode_factor = 0.0;
                    self.set_toast("Collapsed Exploded View (0%)", false);
                } else {
                    self.eng.assembly.explode_factor = 0.70;
                    self.set_toast("Exploded View active (70%) — adjust slider in Assembly Inspector", false);
                }
            }
            "asm_bom" => {
                let msg = self.eng.assembly.compute_bom(&self.doc);
                self.eng.assembly.bom_open = !self.eng.assembly.bom_open;
                self.set_toast(msg, false);
            }
            "asm_tol" => {
                let msg = self.eng.assembly.run_tolerance_analysis();
                self.set_toast(msg, false);
            }
            "asm_step" => {
                if self.eng.assembly.assembly.is_none() {
                    let _ = self.eng.assembly.solve_scene_assembly(&self.doc);
                }
                self.export_assembly_step_dialog();
            }
            "draw_hlr" => {
                if let Some(body) = target {
                    let (mat, dens) = crate::workbenches::BOM_MATERIALS
                        .get(self.eng.assembly.bom_material_idx)
                        .copied()
                        .unwrap_or(crate::workbenches::BOM_MATERIALS[0]);
                    match self.eng.drawing.generate_for_body_annotated(&body, self.eng.unit, mat, dens) {
                        Ok(msg) => self.set_toast(msg, false),
                        Err(e) => self.set_toast(e, true),
                    }
                } else {
                    self.set_toast("Create or select a 3D body first", true);
                }
            }
            "draw_svg" => self.export_hlr_dialog(false),
            "draw_dxf" => self.export_hlr_dialog(true),
            "cam_setup" => {
                if let Some(body) = target {
                    match self.eng.cam.generate_setup_for_body(&body) {
                        Ok(msg) => self.set_toast(msg, false),
                        Err(e) => self.set_toast(e, true),
                    }
                } else {
                    self.set_toast("Create or select a 3D body first", true);
                }
            }
            "cam_gen" => {
                if let Some(body) = target {
                    match self.eng.cam.generate_for_body(&body) {
                        Ok(msg) => self.set_toast(msg, false),
                        Err(e) => self.set_toast(e, true),
                    }
                } else {
                    self.set_toast("Create or select a 3D body first", true);
                }
            }
            "cam_gcode" => self.export_gcode_dialog(),
            "fea_static" => {
                if let Some(body) = target {
                    match self.eng.fea.run_static_and_modal(&body) {
                        Ok(msg) => self.set_toast(msg, false),
                        Err(e) => self.set_toast(e, true),
                    }
                } else {
                    self.set_toast("Create or select a 3D body first", true);
                }
            }
            "fea_thermal" => {
                if let Some(body) = target {
                    match self.eng.fea.run_thermal(&body) {
                        Ok(msg) => self.set_toast(msg, false),
                        Err(e) => self.set_toast(e, true),
                    }
                } else {
                    self.set_toast("Create or select a 3D body first", true);
                }
            }
            "fea_simp" => match self.eng.fea.run_simp_topopt_for_body(target.as_ref()) {
                Ok(msg) => self.set_toast(msg, false),
                Err(e) => self.set_toast(e, true),
            },
            "fea_insert" => match self.eng.fea.insert_topopt_mesh_into_doc(&mut self.doc) {
                Ok((id, msg)) => {
                    self.sync_doc_changed();
                    self.select_body(id, false);
                    self.set_toast(msg, false);
                }
                Err(e) => self.set_toast(e, true),
            },
            "fea_insert_brep" => match self.eng.fea.insert_topopt_as_brep_into_doc(&mut self.doc) {
                Ok((id, msg)) => {
                    self.sync_doc_changed();
                    self.select_body(id, false);
                    self.set_toast(msg, false);
                }
                Err(e) => self.set_toast(e, true),
            },
            "insp_mass" => {
                if let Some(body) = target {
                    let msg = self.eng.inspect.compute_mass(&body);
                    self.set_toast(msg, false);
                } else {
                    self.set_toast("Create or select a 3D body first", true);
                }
            }
            "insp_dist" => {
                if self.selected_ids.len() >= 2
                    && let (Some(a), Some(b)) = (
                        self.doc.bodies.iter().find(|x| x.id == self.selected_ids[0]).cloned(),
                        self.doc.bodies.iter().find(|x| x.id == self.selected_ids[1]).cloned(),
                    )
                {
                    match self.eng.inspect.measure_between(&a, &b) {
                        Ok(msg) => self.set_toast(msg, false),
                        Err(e) => self.set_toast(e, true),
                    }
                } else {
                    self.set_toast("Shift-click 2 bodies to measure shortest distance", true);
                }
            }
            "insp_mold" => {
                if let Some(body) = target {
                    match self.eng.inspect.analyze_features_and_mold(&body) {
                        Ok(msg) => self.set_toast(msg, false),
                        Err(e) => self.set_toast(e, true),
                    }
                } else {
                    self.set_toast("Select a B-Rep solid for mold/feature recognition", true);
                }
            }
            "insp_remesh" => {
                if let Some(id) = self.active_target_body_id() {
                    match self.eng.inspect.run_isotropic_remesh(&mut self.doc, id) {
                        Ok(msg) => {
                            self.sync_doc_changed();
                            self.set_toast(msg, false);
                        }
                        Err(e) => self.set_toast(e, true),
                    }
                } else {
                    self.set_toast("Select a body to remesh", true);
                }
            }
            _ => {}
        }
    }

    /// Returns true when the floating Contextual Selection Action Bar should appear above the
    /// bottom Viewport Navigation Pill.
    pub fn has_contextual_action_bar(&self) -> bool {
        if self.sketch.open
            || self.modal.is_some()
            || self.gizmo_drag.is_some()
            || self.measure.active
            || self.pie_open
            || self.palette_open
            || self.marquee_drag.is_some()
            || matches!(self.open_popover, Some(TopPopover::Shade | TopPopover::Snap))
        {
            return false;
        }
        self.picked_face.is_some()
            || self.picked_edges.as_ref().is_some_and(|p| !p.edge_indices.is_empty())
            || self.picked_cv.is_some()
            || !self.selected_ids.is_empty()
    }

    /// Top-center Interactive Command Guidance & Quick-Preset Bar (`aether_cmd_guide`).
    /// Gives users multiple effortless ways to control active commands: interactive mouse drag,
    /// 1-click precision preset chips, axis/plane lock chips, Click-to-Place on canvas, and
    /// crisp keycap hints (`Drag · Shift Fine · Tab Type · Enter OK · Esc Cancel`).
    pub fn show_command_assist_bar(&mut self, ctx: &egui::Context) {
        let fea_picking = self.eng.workbench == ActiveWorkbench::Fea
            && self.eng.fea.bc_pick_mode != crate::workbenches::FeaBcPickMode::None;
        if self.sketch.open
            || (self.modal.is_none()
                && self.gizmo_drag.is_none()
                && self.create_tool.is_none()
                && !self.measure.active
                && !self.box_select_mode
                && !fea_picking)
        {
            return;
        }

        let theme = self.theme();
        let unit = self.eng.unit;
        let u_scale = unit.factor();
        let u_lbl = unit.suffix();
        let top_y = TOP_CHROME_H + if self.has_viewport_status_pills() { 34.0 } else { 8.0 };

        let mut apply_create_now = false;
        let mut cancel_active = false;
        let mut clear_measure_pins = false;
        let mut confirm_modal_now = false;

        let preset_chip = |ui: &mut egui::Ui, lbl: &str, active: bool, accent: Color32| -> bool {
            let btn = egui::Button::new(
                RichText::new(lbl)
                    .monospace()
                    .strong()
                    .size(9.6)
                    .color(if active { StudioTheme::contrast_ink(accent) } else { theme.text }),
            )
            .fill(if active { accent } else { theme.control_fill })
            .stroke(Stroke::new(1.0, if active { accent } else { theme.divider }))
            .corner_radius(CornerRadius::same(4));
            ui.add(btn)
                .on_hover_cursor(CursorIcon::PointingHand)
                .clicked()
        };

        egui::Area::new(egui::Id::unique("aether_cmd_guide"))
            .anchor(Align2::CENTER_TOP, Vec2::new(0.0, top_y))
            .order(egui::Order::Middle)
            .show(ctx, |ui| {
                theme.modal_frame(5).corner_radius(CornerRadius::same(8)).show(ui, |ui| {
                    ui.horizontal(|ui| {
                        ui.spacing_mut().item_spacing.x = 5.0;

                        if let Some(m) = &mut self.modal {
                            match &mut m.kind {
                                ModalKind::Move { axis, vec, value, .. }
                                | ModalKind::MoveCv { axis, vec, value, .. } => {
                                    ui.label(
                                        RichText::new("QUICK STEP")
                                            .size(9.2)
                                            .strong()
                                            .color(theme.readable_accent(theme.accent)),
                                    );
                                    for step in [-1.0_f64, -0.5, 0.5, 1.0, 2.0] {
                                        let lbl = format!("{:+.1}{u_lbl}", step * u_scale);
                                        let active = (*value - step).abs() < 1e-3;
                                        if preset_chip(ui, &lbl, active, theme.accent) {
                                            *value = step;
                                            *vec = match *axis {
                                                ModalAxis::Y => DVec3::new(0.0, step, 0.0),
                                                ModalAxis::Z => DVec3::new(0.0, 0.0, step),
                                                ModalAxis::Xy => DVec3::new(step, step, 0.0),
                                                ModalAxis::Xz => DVec3::new(step, 0.0, step),
                                                ModalAxis::Yz => DVec3::new(0.0, step, step),
                                                _ => DVec3::new(step, 0.0, 0.0),
                                            };
                                        }
                                    }
                                    if preset_chip(ui, "±Flip", false, GOLD) {
                                        *value = -*value;
                                        *vec = -*vec;
                                    }
                                    kbd_badge(ui, &theme, "X/Y/Z", Some(theme.accent));
                                    ui.label(RichText::new("axis").size(9.4).color(theme.muted));
                                    kbd_badge(ui, &theme, "Shift", Some(GOLD));
                                    ui.label(RichText::new("fine").size(9.4).color(theme.muted));
                                    kbd_badge(ui, &theme, "Enter", Some(GREEN));
                                    ui.label(RichText::new("apply").size(9.4).color(theme.muted));
                                }
                                ModalKind::Rotate { deg, .. } => {
                                    ui.label(
                                        RichText::new("ANGLE")
                                            .size(9.2)
                                            .strong()
                                            .color(theme.readable_accent(GOLD)),
                                    );
                                    for ang in [15.0_f64, 30.0, 45.0, 90.0, 180.0] {
                                        let lbl = format!("{ang:.0}°");
                                        if preset_chip(ui, &lbl, (*deg - ang).abs() < 0.2, GOLD) {
                                            *deg = ang;
                                        }
                                    }
                                    if preset_chip(ui, "±Flip", false, theme.accent) {
                                        *deg = -*deg;
                                    }
                                    kbd_badge(ui, &theme, "X/Y/Z", Some(GOLD));
                                    ui.label(RichText::new("axis · Click/Enter apply").size(9.4).color(theme.muted));
                                }
                                ModalKind::Scale { factor, .. } => {
                                    ui.label(
                                        RichText::new("FACTOR")
                                            .size(9.2)
                                            .strong()
                                            .color(theme.readable_accent(theme.accent)),
                                    );
                                    for fac in [0.5_f64, 0.75, 1.25, 1.5, 2.0] {
                                        let lbl = format!("{fac:.2}×");
                                        if preset_chip(ui, &lbl, (*factor - fac).abs() < 0.01, theme.accent) {
                                            *factor = fac;
                                        }
                                    }
                                    kbd_badge(ui, &theme, "X/Y/Z", Some(theme.accent));
                                    ui.label(RichText::new("axis · Enter apply").size(9.4).color(theme.muted));
                                }
                                ModalKind::Bevel { value, segments, .. } => {
                                    ui.label(
                                        RichText::new("PRESETS")
                                            .size(9.2)
                                            .strong()
                                            .color(theme.readable_accent(GOLD)),
                                    );
                                    for r in [0.10_f64, 0.25, 0.50, 1.00] {
                                        let lbl = format!("R{:.2}", r * u_scale);
                                        if preset_chip(ui, &lbl, (*value - r).abs() < 0.01, theme.accent) {
                                            *value = r;
                                        }
                                    }
                                    for c in [-0.20_f64, -0.40] {
                                        let lbl = format!("Chm {:.2}", c.abs() * u_scale);
                                        if preset_chip(ui, &lbl, (*value - c).abs() < 0.01, GOLD) {
                                            *value = c;
                                        }
                                    }
                                    for s in [8usize, 14, 24] {
                                        if preset_chip(ui, &format!("{s}s"), *segments == s, TEAL) {
                                            *segments = s;
                                        }
                                    }
                                    kbd_badge(ui, &theme, "D", Some(TEAL));
                                    ui.label(RichText::new("segs").size(9.4).color(theme.muted));
                                }
                                ModalKind::PushPull { value, .. } => {
                                    ui.label(
                                        RichText::new("OFFSET")
                                            .size(9.2)
                                            .strong()
                                            .color(theme.readable_accent(ORANGE)),
                                    );
                                    for dist in [-1.0_f64, -0.5, 0.5, 1.0, 2.0] {
                                        let lbl = format!("{:+.1}{u_lbl}", dist * u_scale);
                                        if preset_chip(ui, &lbl, (*value - dist).abs() < 0.01, ORANGE) {
                                            *value = dist;
                                        }
                                    }
                                    if preset_chip(ui, "±Flip", false, GOLD) {
                                        *value = -*value;
                                    }
                                    ui.label(RichText::new("Drag or click preset · Enter apply").size(9.4).color(theme.muted));
                                }
                                ModalKind::Shell { thickness, .. } => {
                                    ui.label(
                                        RichText::new("WALL")
                                            .size(9.2)
                                            .strong()
                                            .color(theme.readable_accent(ORANGE)),
                                    );
                                    for t in [0.10_f64, 0.20, 0.30, 0.50, 1.00] {
                                        let lbl = format!("{:.2}{u_lbl}", t * u_scale);
                                        if preset_chip(ui, &lbl, (*thickness - t).abs() < 0.01, ORANGE) {
                                            *thickness = t;
                                        }
                                    }
                                    ui.label(RichText::new("Enter apply").size(9.4).color(theme.muted));
                                }
                                ModalKind::ExtrudeCurve { depth, .. } => {
                                    ui.label(
                                        RichText::new("DEPTH")
                                            .size(9.2)
                                            .strong()
                                            .color(theme.readable_accent(TEAL)),
                                    );
                                    for d in [0.5_f64, 1.0, 2.0, 4.0] {
                                        let lbl = format!("{:.1}{u_lbl}", d * u_scale);
                                        if preset_chip(ui, &lbl, (*depth - d).abs() < 0.02, TEAL) {
                                            *depth = d;
                                        }
                                    }
                                    ui.label(RichText::new("Enter apply").size(9.4).color(theme.muted));
                                }
                                ModalKind::Pipe { radius, .. } => {
                                    ui.label(
                                        RichText::new("RADIUS")
                                            .size(9.2)
                                            .strong()
                                            .color(theme.readable_accent(TEAL)),
                                    );
                                    for r in [0.15_f64, 0.25, 0.40, 0.75] {
                                        let lbl = format!("R{:.2}", r * u_scale);
                                        if preset_chip(ui, &lbl, (*radius - r).abs() < 0.01, TEAL) {
                                            *radius = r;
                                        }
                                    }
                                    ui.label(RichText::new("Enter apply").size(9.4).color(theme.muted));
                                }
                                ModalKind::OffsetCurve { distance, .. } => {
                                    ui.label(
                                        RichText::new("OFFSET")
                                            .size(9.2)
                                            .strong()
                                            .color(theme.readable_accent(TEAL)),
                                    );
                                    for d in [-0.5_f64, -0.25, 0.25, 0.5, 1.0] {
                                        let lbl = format!("{:+.2}", d * u_scale);
                                        if preset_chip(ui, &lbl, (*distance - d).abs() < 0.01, TEAL) {
                                            *distance = d;
                                        }
                                    }
                                }
                            }
                            if preset_chip(ui, "✓", true, GREEN) {
                                confirm_modal_now = true;
                            }
                        } else if let Some(gd) = &self.gizmo_drag {
                            let label = match &gd.handle.kind {
                                GizmoKind::TranslateAxis => format!("DRAG MOVE {}", gd.handle.axis_name),
                                GizmoKind::TranslatePlane { .. } => format!("DRAG PLANE {}", gd.handle.axis_name),
                                GizmoKind::RotateRing { .. } => format!("DRAG ROTATE {}", gd.handle.axis_name),
                                GizmoKind::ScaleAxis => format!("DRAG SCALE {}", gd.handle.axis_name),
                                GizmoKind::ScaleUniform { .. } => "DRAG UNIFORM SCALE".into(),
                                GizmoKind::PushPullFace => format!("DRAG PUSH/PULL #{}", gd.handle.face_index),
                                GizmoKind::EdgeBevel { .. } => "DRAG EDGE FILLET (+) / CHAMFER (−)".into(),
                            };
                            ui.label(
                                RichText::new(label)
                                    .size(9.8)
                                    .strong()
                                    .color(theme.readable_accent(GOLD)),
                            );
                            kbd_badge(ui, &theme, "Shift", Some(GOLD));
                            ui.label(RichText::new("5× fine step").size(9.6).color(theme.muted));
                            if self.snap.enabled {
                                ui.label(
                                    RichText::new("· 3D Object Snap active")
                                        .size(9.6)
                                        .color(theme.readable_accent(GREEN)),
                                );
                            }
                            ui.label(RichText::new("· Release LMB to commit").size(9.6).color(theme.muted));
                        } else if let Some(tool) = self.create_tool {
                            let title = match tool {
                                CreateTool::Box => "CREATE BOX",
                                CreateTool::Cylinder => "CREATE CYLINDER",
                                CreateTool::Sphere => "CREATE SPHERE",
                                CreateTool::Mirror => "MIRROR BODY",
                                CreateTool::PlaneCut => "PLANE CUT / SPLIT",
                                CreateTool::Array => "LINEAR / RADIAL PATTERN",
                                _ => "ACTIVE TOOL",
                            };
                            ui.label(
                                RichText::new(title)
                                    .size(9.6)
                                    .strong()
                                    .color(theme.readable_accent(theme.accent)),
                            );
                            match tool {
                                CreateTool::Box | CreateTool::Cylinder | CreateTool::Sphere => {
                                    let p_lbl = if self.place_on_canvas {
                                        "◎ Click Canvas to Drop (Shift=Multi)"
                                    } else {
                                        "◎ Place on Canvas"
                                    };
                                    if preset_chip(ui, p_lbl, self.place_on_canvas, TEAL) {
                                        self.place_on_canvas = !self.place_on_canvas;
                                        if !self.place_on_canvas {
                                            self.active_snap_pt = None;
                                        }
                                    }
                                    if preset_chip(ui, "✓ Create", true, GREEN) {
                                        apply_create_now = true;
                                    }
                                }
                                CreateTool::Mirror => {
                                    for (k, lbl) in [("yz", "YZ"), ("xz", "XZ"), ("xy", "XY")] {
                                        if preset_chip(ui, lbl, self.params.mirror_plane == k, TEAL) {
                                            self.params.mirror_plane = k.into();
                                        }
                                    }
                                    if preset_chip(ui, "✓ Apply", true, GREEN) {
                                        apply_create_now = true;
                                    }
                                }
                                CreateTool::PlaneCut => {
                                    for (k, lbl) in [("x", "X"), ("y", "Y"), ("z", "Z")] {
                                        if preset_chip(ui, lbl, self.params.plane_cut_axis == k, ORANGE) {
                                            self.params.plane_cut_axis = k.into();
                                        }
                                    }
                                    if preset_chip(ui, "✓ Split", true, GREEN) {
                                        apply_create_now = true;
                                    }
                                }
                                CreateTool::Array => {
                                    if preset_chip(ui, "Radial", self.params.array_radial, TEAL) {
                                        self.params.array_radial = true;
                                    }
                                    if preset_chip(ui, "Linear", !self.params.array_radial, TEAL) {
                                        self.params.array_radial = false;
                                    }
                                    if preset_chip(ui, "✓ Pattern", true, GREEN) {
                                        apply_create_now = true;
                                    }
                                }
                                _ => {
                                    ui.label(
                                        RichText::new("Adjust parameters in Right Inspector")
                                            .size(9.6)
                                            .color(theme.muted),
                                    );
                                }
                            }
                            if preset_chip(ui, "✕ Esc", false, RED) {
                                cancel_active = true;
                            }
                        } else if self.measure.active {
                            ui.label(
                                RichText::new("3D CALIPER")
                                    .size(9.6)
                                    .strong()
                                    .color(theme.readable_accent(GOLD)),
                            );
                            let prompt = if self.measure.first.is_some() {
                                "Click Point B to pin dimension (snaps VTX / MID / CTR)"
                            } else {
                                "Click Point A on any vertex, edge midpoint, face center, or surface"
                            };
                            ui.label(RichText::new(prompt).size(9.6).color(theme.text));
                            if !self.measure.pinned.is_empty() && preset_chip(ui, "Clear Pins", false, ORANGE) {
                                clear_measure_pins = true;
                            }
                            if preset_chip(ui, "Done [Esc]", false, GREEN) {
                                cancel_active = true;
                            }
                        } else if self.box_select_mode {
                            ui.label(
                                RichText::new("MARQUEE SELECT")
                                    .size(9.6)
                                    .strong()
                                    .color(theme.readable_accent(GREEN)),
                            );
                            ui.label(
                                RichText::new("Drag L→R = Window (Enclosed) · R→L = Crossing (Touched) · Shift = Add")
                                    .size(9.6)
                                    .color(theme.text),
                            );
                            if preset_chip(ui, "Done [Esc]", false, GREEN) {
                                cancel_active = true;
                            }
                        } else if fea_picking {
                            ui.label(
                                RichText::new("PICK FEA FACE")
                                    .size(9.6)
                                    .strong()
                                    .color(theme.readable_accent(ORANGE)),
                            );
                            ui.label(
                                RichText::new("Click any solid face in the 3D viewport to assign boundary condition")
                                    .size(9.6)
                                    .color(theme.text),
                            );
                            if preset_chip(ui, "Cancel [Esc]", false, RED) {
                                cancel_active = true;
                            }
                        }
                    });
                });
            });

        if confirm_modal_now {
            self.confirm_modal();
        }
        if apply_create_now {
            self.apply_quick_create_tool();
        }
        if clear_measure_pins {
            self.measure.pinned.clear();
            self.measure.first = None;
        }
        if cancel_active {
            self.handle_escape_cascade();
        }
    }

    /// Floating Contextual Selection Action Bar (`aether_ctx_action_bar`) cleanly docked above
    /// the bottom Viewport Nav Bar whenever geometry is selected (Face, Edge(s), Body, 2 Bodies,
    /// Curve(s), or CV). Makes every relevant next-step CAD command 1-click discoverable!
    pub fn show_contextual_action_bar(&mut self, ctx: &egui::Context) {
        if !self.has_contextual_action_bar() {
            return;
        }
        let theme = self.theme();
        let is_dark = theme.mode == ThemeMode::Dark;
        let compact = ctx.content_rect().width() < 1100.0;

        let mut act: Option<&'static str> = None;
        let mut open_more_at: Option<Pos2> = None;
        let mut run_insp_dist = false;
        let mut set_gizmo: Option<GizmoMode> = None;

        let ctx_btn = |ui: &mut egui::Ui,
                       icon: StudioIcon,
                       label: &str,
                       kbd: &str,
                       tip: &str|
         -> bool {
            let (rect, resp) = ui.allocate_exact_size(
                Vec2::new(
                    if compact {
                        (label.len() as f32 * 5.8 + 26.0).clamp(48.0, 96.0)
                    } else {
                        (label.len() as f32 * 6.0 + if kbd.is_empty() { 30.0 } else { 44.0 }).clamp(56.0, 126.0)
                    },
                    24.0,
                ),
                Sense::click(),
            );
            let hov = resp.hovered();
            if hov {
                ui.painter().rect_filled(rect, CornerRadius::same(5), theme.control_hover_fill);
                ui.painter().rect_stroke(
                    rect,
                    CornerRadius::same(5),
                    Stroke::new(1.0, theme.divider),
                    egui::StrokeKind::Inside,
                );
            }
            let icon_r = Rect::from_min_size(Pos2::new(rect.left() + 4.0, rect.center().y - 7.5), Vec2::splat(15.0));
            paint_studio_icon(ui, icon_r, icon, None, is_dark, Color32::WHITE);
            ui.painter().text(
                Pos2::new(icon_r.right() + 4.0, rect.center().y),
                Align2::LEFT_CENTER,
                label,
                egui::FontId::proportional(10.0),
                theme.text,
            );
            if !compact && !kbd.is_empty() {
                ui.painter().text(
                    Pos2::new(rect.right() - 5.0, rect.center().y),
                    Align2::RIGHT_CENTER,
                    kbd,
                    egui::FontId::monospace(8.6),
                    theme.muted,
                );
            }
            resp.on_hover_cursor(CursorIcon::PointingHand)
                .on_hover_text(tip)
                .clicked()
        };

        let sel_curves = self.selected_curve_ids();

        egui::Area::new(egui::Id::unique("aether_ctx_action_bar"))
            .anchor(Align2::CENTER_BOTTOM, Vec2::new(0.0, -(HISTORY_BAR_H + 42.0)))
            .order(egui::Order::Middle)
            .show(ctx, |ui| {
                theme.panel_frame(4).corner_radius(CornerRadius::same(9)).show(ui, |ui| {
                    ui.horizontal(|ui| {
                        ui.spacing_mut().item_spacing.x = 3.0;

                        let badge = |ui: &mut egui::Ui, txt: &str, col: Color32| {
                            let (dr, _) = ui.allocate_exact_size(Vec2::new(8.0, 14.0), Sense::hover());
                            ui.painter().circle_filled(dr.center(), 3.2, col);
                            ui.label(
                                RichText::new(txt)
                                    .size(9.6)
                                    .strong()
                                    .color(theme.readable_accent(col)),
                            );
                            let (dv, _) = ui.allocate_exact_size(Vec2::new(4.0, 16.0), Sense::hover());
                            ui.painter().line_segment(
                                [Pos2::new(dv.center().x, dv.top()), Pos2::new(dv.center().x, dv.bottom())],
                                Stroke::new(1.0, theme.divider),
                            );
                        };

                        if let Some(pf) = &self.picked_face {
                            badge(ui, &format!("FACE #{}", pf.face_index), ORANGE);
                            if ctx_btn(ui, StudioIcon::PushPull, "Push/Pull", "E", "Direct Push/Pull Face (E) — or drag orange 3D arrow") { act = Some("push_pull"); }
                            if ctx_btn(ui, StudioIcon::NewSketch, "Sketch", "K", "Create 2D Sketch on this Face (K)") { act = Some("sketch"); }
                            if ctx_btn(ui, StudioIcon::Shell, "Shell", "O", "Hollow Solid removing this Face (O)") { act = Some("shell"); }
                            if ctx_btn(ui, StudioIcon::Draft, "Draft", "", "Taper / Draft selected side Face (+5°)") { act = Some("draft_face"); }
                            if ctx_btn(ui, StudioIcon::FlatCPlane, "CPlane", "␣", "Align temporary Construction Plane to this Face (Space)") { act = Some("cplane"); }
                            if ctx_btn(ui, StudioIcon::Fillet, "Edges", "^2", "Select boundary edges of this Face (Ctrl+2)") { act = Some("conv_edge"); }
                        } else if let Some(pe) = &self.picked_edges
                            && !pe.edge_indices.is_empty()
                        {
                            let lbl = if pe.edge_indices.len() == 1 {
                                format!("EDGE #{}", pe.edge_indices[0])
                            } else {
                                format!("{} EDGES", pe.edge_indices.len())
                            };
                            badge(ui, &lbl, GOLD);
                            if ctx_btn(ui, StudioIcon::Fillet, "Fillet / Chm", "B", "Interactive Fillet (+) / Chamfer (−) (B) — or drag golden 3D handle") { act = Some("bevel"); }
                            if ctx_btn(ui, StudioIcon::Spline, "Chain", "", "Expand smooth Tangent-Continuous Edge Chain") { act = Some("expand_tangent"); }
                            if ctx_btn(ui, StudioIcon::Box, "All Convex", "", "Select all convex sharp edges on this solid") { act = Some("all_convex"); }
                            if ctx_btn(ui, StudioIcon::Spline, "Extract", "", "Extract selected edges as a standalone 3D Curve") { act = Some("extract_edge_curve"); }
                            if ctx_btn(ui, StudioIcon::Box, "Body", "^4", "Switch selection to parent Solid Body (Ctrl+4)") { act = Some("conv_body"); }
                        } else if let Some(cv) = &self.picked_cv {
                            badge(ui, &format!("CV #{}", cv.cv_index), VIOLET);
                            if ctx_btn(ui, StudioIcon::Move, "Drag CV", "G", "Live 3D Control Vertex Drag (G)") { act = Some("move"); }
                            if ctx_btn(ui, StudioIcon::Box, "Parent Body", "4", "Switch to Body selection mode (4)") { act = Some("mode_body"); }
                        } else if !sel_curves.is_empty() && sel_curves.len() == self.selected_ids.len() {
                            if sel_curves.len() >= 2 {
                                badge(ui, &format!("{} CURVES", sel_curves.len()), TEAL);
                                if ctx_btn(ui, StudioIcon::Loft, "Loft", "L", "Loft smooth NURBS skin across selected curves (L)") { act = Some("loft"); }
                                if ctx_btn(ui, StudioIcon::Sweep, "Sweep", "⇧P", "Sweep profile curve along rail curve (Shift+P)") { act = Some("sweep"); }
                                if ctx_btn(ui, StudioIcon::G2Fillet, "Bridge", "", "Bridge selected curves with smooth G2 blend") { act = Some("bridge_curves"); }
                                if ctx_btn(ui, StudioIcon::Spline, "Join", "", "Join selected curves into a composite curve") { act = Some("join_curves"); }
                                if ctx_btn(ui, StudioIcon::Move, "Move", "G", "Move selected curves (G)") { act = Some("move"); }
                            } else {
                                badge(ui, "CURVE", TEAL);
                                if ctx_btn(ui, StudioIcon::Extrude, "Extrude", "E", "Extrude Curve into Solid/Surface (E)") { act = Some("extrude_curve"); }
                                if ctx_btn(ui, StudioIcon::Sweep, "Pipe", "P", "Sweep circular Pipe tube along Curve (P)") { act = Some("pipe"); }
                                if ctx_btn(ui, StudioIcon::SketchOffset, "Offset", "O", "Offset 3D Curve (O)") { act = Some("offset_curve"); }
                                if ctx_btn(ui, StudioIcon::Revolve, "Revolve", "", "Revolve Curve around Z axis") { act = Some("revolve_curve"); }
                                if ctx_btn(ui, StudioIcon::CurvatureComb, "Edit CVs", "1", "Edit NURBS Control Vertices (1)") { act = Some("mode_cv"); }
                            }
                        } else if self.selected_ids.len() == 2 {
                            badge(ui, "2 BODIES", ORANGE);
                            if ctx_btn(ui, StudioIcon::BooleanCut, "Cut A\\B", "Q", "Boolean Difference: subtract second body from first (Q)") { act = Some("bool_diff"); }
                            if ctx_btn(ui, StudioIcon::BooleanUnion, "Union", "", "Boolean Union: fuse both bodies") { act = Some("bool_union"); }
                            if ctx_btn(ui, StudioIcon::BooleanCut, "Intersect", "", "Boolean Intersection: keep overlap volume") { act = Some("bool_inter"); }
                            if ctx_btn(ui, StudioIcon::MeasureDist, "Distance", "", "Compute exact shortest 3D distance between both bodies") { run_insp_dist = true; }
                            if ctx_btn(ui, StudioIcon::Move, "Move", "G", "Move both selected bodies (G)") { act = Some("move"); }
                        } else if self.selected_ids.len() > 2 {
                            badge(ui, &format!("{} BODIES", self.selected_ids.len()), theme.accent);
                            if ctx_btn(ui, StudioIcon::Move, "Move", "G", "Move selected bodies (G)") { act = Some("move"); }
                            if ctx_btn(ui, StudioIcon::Rotate, "Rotate", "R", "Rotate selected bodies (R)") { act = Some("rotate"); }
                            if ctx_btn(ui, StudioIcon::Scale, "Scale", "S", "Scale selected bodies (S)") { act = Some("scale"); }
                            if ctx_btn(ui, StudioIcon::Assembly, "Group", "^G", "Group selected bodies in Outliner (Ctrl+G)") { act = Some("group"); }
                            if ctx_btn(ui, StudioIcon::Box, "Duplicate", "⇧D", "Duplicate selected bodies (Shift+D)") { act = Some("duplicate"); }
                        } else if let Some(&bid) = self.selected_ids.first() {
                            let bname = self
                                .doc
                                .bodies
                                .iter()
                                .find(|b| b.id == bid)
                                .map(|b| b.name.as_str())
                                .unwrap_or("BODY");
                            let short_name: String = bname.chars().take(12).collect();
                            badge(ui, &short_name.to_uppercase(), theme.accent);

                            // Compact Inline 3D Gizmo Mode Switcher right on the contextual bar!
                            for gm in [
                                GizmoMode::Universal,
                                GizmoMode::Translate,
                                GizmoMode::Rotate,
                                GizmoMode::Scale,
                            ] {
                                let on = self.gizmo_mode == gm;
                                let gbtn = egui::Button::new(
                                    RichText::new(gm.short_label())
                                        .size(9.2)
                                        .strong()
                                        .color(if on { theme.accent_ink } else { theme.muted }),
                                )
                                .fill(if on { theme.accent } else { theme.control_fill })
                                .stroke(Stroke::new(1.0, if on { theme.accent } else { theme.divider }))
                                .corner_radius(CornerRadius::same(4));
                                if ui
                                    .add_sized(Vec2::new(32.0, 21.0), gbtn)
                                    .on_hover_cursor(CursorIcon::PointingHand)
                                    .on_hover_text(format!("3D Viewport Gizmo: {} (drag handles directly or click to type)", gm.label()))
                                    .clicked()
                                {
                                    set_gizmo = Some(gm);
                                }
                            }
                            let (dv, _) = ui.allocate_exact_size(Vec2::new(4.0, 16.0), Sense::hover());
                            ui.painter().line_segment(
                                [Pos2::new(dv.center().x, dv.top()), Pos2::new(dv.center().x, dv.bottom())],
                                Stroke::new(1.0, theme.divider),
                            );

                            if ctx_btn(ui, StudioIcon::Move, "Move", "G", "Interactive Move (G)") { act = Some("move"); }
                            if ctx_btn(ui, StudioIcon::Rotate, "Rotate", "R", "Interactive Rotate (R)") { act = Some("rotate"); }
                            if ctx_btn(ui, StudioIcon::Scale, "Scale", "S", "Interactive Scale (S)") { act = Some("scale"); }
                            if ctx_btn(ui, StudioIcon::Mirror, "Mirror", "Alt+X", "Mirror across symmetry plane (Alt+X)") { act = Some("tool_mirror"); }
                            if ctx_btn(ui, StudioIcon::PlaneCut, "Split", "C", "Plane Cut / Split Solid (C)") { act = Some("tool_cut"); }
                            if !compact && ctx_btn(ui, StudioIcon::Array, "Pattern", "", "Linear / Radial Pattern Array") { act = Some("tool_array"); }
                            if !compact && ctx_btn(ui, StudioIcon::Box, "Dup", "⇧D", "Duplicate Body (Shift+D)") { act = Some("duplicate"); }
                        }

                        // Trailing "More ⋯" button opening full selection context menu right above!
                        let more_btn = egui::Button::new(
                            RichText::new("⋯").strong().size(11.0).color(theme.muted),
                        )
                        .fill(Color32::TRANSPARENT)
                        .stroke(Stroke::new(1.0, theme.divider))
                        .corner_radius(CornerRadius::same(4));
                        let mresp = ui
                            .add_sized(Vec2::new(24.0, 22.0), more_btn)
                            .on_hover_cursor(CursorIcon::PointingHand)
                            .on_hover_text("More context actions (Right-Click anywhere in viewport)");
                        if mresp.clicked() {
                            open_more_at = Some(Pos2::new(mresp.rect.center().x - 100.0, mresp.rect.top() - 256.0));
                        }
                    });
                });
            });

        if let Some(gm) = set_gizmo {
            self.gizmo_mode = gm;
        }
        if run_insp_dist {
            self.set_workbench(ActiveWorkbench::Inspect);
            self.exec_workbench_ribbon_op("insp_dist");
        }
        if let Some(p) = open_more_at {
            self.open_popover = None;
            self.open_ribbon_group = None;
            self.context_menu_pos = Some(p);
            self.context_menu_opened_this_frame = true;
        }
        if let Some(a) = act {
            self.run_action(a);
        }
    }

    /// Renders the Floating Bottom-Center Viewport Navigation Bar (SolidCraft style):
    /// morphs seamlessly into the Live Modal Prompt Strip while an interactive modal (`G/R/S/B/E/O/P`)
    /// is running, otherwise displays compact Selection Modes (`1–5`) + flat monochrome SVG nav icons.
    pub fn show_viewport_nav_bar(&mut self, ctx: &egui::Context) {
        let theme = self.theme();
        let is_dark = theme.mode == ThemeMode::Dark;

        // Rep Type floating legend when shader_mode == 6
        if self.shader_mode == 6 {
            egui::Area::new(egui::Id::unique("aether_rep_legend"))
                .anchor(Align2::LEFT_BOTTOM, Vec2::new(12.0, -(HISTORY_BAR_H + 12.0)))
                .show(ctx, |ui| {
                    theme.modal_frame(8).show(ui, |ui| {
                        crate::theme::section_header(ui, "Viewport: Rep Type", None);
                        let rows = [
                            (ACCENT, "SOLID · BREP",   "Planar Solid"),
                            (GREEN,  "SOLID · CURVED", "Analytic Solid"),
                            (TEAL,   "CURVE · 3D",     "NURBS Curve"),
                            (VIOLET, "NURBS / xNURBS", "Parametric Sheet"),
                            (GOLD,   "SUBD · NURBS",   "SubD → Splines"),
                            (RED,    "POLY MESH",      "Triangle Mesh"),
                        ];
                        for (col, k, v) in rows {
                            ui.horizontal(|ui| {
                                let (sw, _) = ui.allocate_exact_size(Vec2::splat(9.0), Sense::hover());
                                ui.painter().rect_filled(sw, CornerRadius::same(2), col);
                                ui.label(RichText::new(k).strong().size(10.0).color(theme.text));
                                ui.label(RichText::new(v).size(9.5).color(theme.muted));
                            });
                        }
                    });
                });
        }

        // Subtle auto-fading status toast cleanly above the Viewport Nav Pill & Contextual Bar
        // (automatically hidden while Shade or Snap popovers are open so they never collide)
        let toast_alpha = self.toast_opacity();
        let mut dismiss_toast = false;
        let toast_bottom_offset = if self.has_contextual_action_bar() {
            HISTORY_BAR_H + 80.0
        } else {
            HISTORY_BAR_H + 48.0
        };
        if !self.toast.is_empty()
            && toast_alpha > 0.02
            && !matches!(self.open_popover, Some(TopPopover::Shade | TopPopover::Snap))
        {
            egui::Area::new(egui::Id::unique("aether_toast"))
                .anchor(Align2::CENTER_BOTTOM, Vec2::new(0.0, -toast_bottom_offset))
                .interactable(self.toast_err)
                .show(ctx, |ui| {
                    let frame = if self.toast_err {
                        theme
                            .panel_frame(5)
                            .fill(
                                match theme.mode {
                                    ThemeMode::Dark => Color32::from_rgba_unmultiplied(54, 18, 24, 240),
                                    ThemeMode::Light => Color32::from_rgba_unmultiplied(254, 236, 238, 246),
                                }
                                .gamma_multiply(toast_alpha),
                            )
                            .stroke(Stroke::new(1.0, RED.gamma_multiply(toast_alpha)))
                    } else {
                        theme
                            .panel_frame(5)
                            .fill(theme.panel_bg.gamma_multiply(toast_alpha))
                            .stroke(Stroke::new(1.0, theme.border.gamma_multiply(toast_alpha)))
                    };
                    frame.show(ui, |ui| {
                        ui.set_max_width(540.0);
                        ui.horizontal(|ui| {
                            let dot_col = if self.toast_err {
                                RED
                            } else {
                                theme.readable_accent(GREEN)
                            }
                            .gamma_multiply(toast_alpha);
                            let (dot_r, _) = ui.allocate_exact_size(Vec2::new(8.0, 12.0), Sense::hover());
                            ui.painter().circle_filled(dot_r.center(), 3.2, dot_col);
                            let msg_col = if self.toast_err {
                                match theme.mode {
                                    ThemeMode::Dark => Color32::from_rgb(254, 202, 202),
                                    ThemeMode::Light => Color32::from_rgb(153, 27, 27),
                                }
                            } else {
                                theme.text
                            }
                            .gamma_multiply(toast_alpha);
                            ui.add(egui::Label::new(RichText::new(&self.toast).size(10.4).color(msg_col)).wrap());
                            if self.toast_err
                                && ui
                                    .add(
                                        egui::Label::new(RichText::new("×").size(11.5).strong().color(msg_col))
                                            .sense(Sense::click()),
                                    )
                                    .on_hover_cursor(CursorIcon::PointingHand)
                                    .on_hover_text("Dismiss alert")
                                    .clicked()
                            {
                                dismiss_toast = true;
                            }
                        });
                    });
                });
        }
        if dismiss_toast {
            self.toast.clear();
            self.toast_err = false;
            self.toast_until = None;
        }

        // Floating Bottom-Center Viewport Nav Pill (or Interactive Mouse-First Live Modal Strip)
        let unit = self.eng.unit;
        let u_scale = unit.factor();
        let u_lbl = unit.suffix();
        let compact_nav = ctx.content_rect().width() < 1180.0;
        let mut modal_confirm = false;
        let mut modal_cancel = false;
        egui::Area::new(egui::Id::unique("aether_vp_nav_pill"))
            .anchor(Align2::CENTER_BOTTOM, Vec2::new(0.0, -(HISTORY_BAR_H + 6.0)))
            .show(ctx, |ui| {
                let frame = if self.modal.is_some() {
                    theme.modal_frame(6)
                } else {
                    theme.panel_frame(4).corner_radius(CornerRadius::same(10))
                };
                frame.show(ui, |ui| {
                    ui.horizontal(|ui| {
                        ui.spacing_mut().item_spacing.x = 4.0;

                        if let Some(m) = &mut self.modal {
                            let axis_chip = |ui: &mut egui::Ui, ax: ModalAxis, cur: ModalAxis| -> bool {
                                let active = cur == ax;
                                let col = match ax {
                                    ModalAxis::X => RED,
                                    ModalAxis::Y => GREEN,
                                    ModalAxis::Z => ACCENT,
                                    _ => theme.accent,
                                };
                                let btn = egui::Button::new(
                                    RichText::new(ax.label())
                                        .monospace()
                                        .strong()
                                        .size(9.8)
                                        .color(if active { StudioTheme::contrast_ink(col) } else { theme.muted }),
                                )
                                .fill(if active { col } else { theme.control_fill })
                                .stroke(Stroke::new(1.0, if active { col } else { theme.divider }))
                                .corner_radius(CornerRadius::same(4));
                                ui.add(btn)
                                    .on_hover_cursor(CursorIcon::PointingHand)
                                    .clicked()
                            };

                            let is_cv = matches!(m.kind, ModalKind::MoveCv { .. });
                            match &mut m.kind {
                                ModalKind::Move { axis, vec, value, .. }
                                | ModalKind::MoveCv { axis, vec, value, .. } => {
                                    ui.label(RichText::new(if is_cv { "DRAG CV" } else { "MOVE" }).strong().color(theme.readable_accent(theme.accent)));
                                    for ax in [
                                        ModalAxis::Free,
                                        ModalAxis::X,
                                        ModalAxis::Y,
                                        ModalAxis::Z,
                                        ModalAxis::Xy,
                                        ModalAxis::Yz,
                                        ModalAxis::Xz,
                                    ] {
                                        if axis_chip(ui, ax, *axis) {
                                            *axis = ax;
                                        }
                                    }
                                    let mut dv = *value;
                                    if unit_drag(ui, &mut dv, 0.05, None, "Δ ", unit, true).changed() {
                                        *value = dv;
                                        *vec = match *axis {
                                            ModalAxis::Y => DVec3::new(0.0, dv, 0.0),
                                            ModalAxis::Z => DVec3::new(0.0, 0.0, dv),
                                            ModalAxis::Xy => DVec3::new(dv, dv, 0.0),
                                            ModalAxis::Xz => DVec3::new(dv, 0.0, dv),
                                            ModalAxis::Yz => DVec3::new(0.0, dv, dv),
                                            _ => DVec3::new(dv, 0.0, 0.0),
                                        };
                                    }
                                    ui.label(
                                        RichText::new(format!(
                                            "({:.2}, {:.2}, {:.2}) {u_lbl}",
                                            vec.x * u_scale,
                                            vec.y * u_scale,
                                            vec.z * u_scale
                                        ))
                                        .monospace()
                                        .size(9.6)
                                        .color(theme.muted),
                                    );
                                }
                                ModalKind::Rotate { axis, deg, .. } => {
                                    ui.label(RichText::new("ROTATE").strong().color(theme.accent));
                                    for ax in [ModalAxis::X, ModalAxis::Y, ModalAxis::Z] {
                                        if axis_chip(ui, ax, *axis) {
                                            *axis = ax;
                                        }
                                    }
                                    ui.add(egui::DragValue::new(deg).speed(1.0).suffix("°"));
                                }
                                ModalKind::Scale { axis, factor, .. } => {
                                    ui.label(RichText::new("SCALE").strong().color(theme.accent));
                                    for ax in [ModalAxis::Xyz, ModalAxis::X, ModalAxis::Y, ModalAxis::Z] {
                                        if axis_chip(ui, ax, *axis) {
                                            *axis = ax;
                                        }
                                    }
                                    ui.add(egui::DragValue::new(factor).speed(0.02).range(0.05..=20.0).suffix("×"));
                                }
                                ModalKind::Bevel { value, segments, .. } => {
                                    let is_fil = *value >= 0.0;
                                    ui.label(
                                        RichText::new(if is_fil { "FILLET" } else { "CHAMFER" })
                                            .strong()
                                            .color(if is_fil { theme.accent } else { GOLD }),
                                    );
                                    if ui
                                        .selectable_label(is_fil, "+Fil")
                                        .on_hover_text("Rolling-ball Fillet (+)")
                                        .clicked()
                                    {
                                        *value = value.abs().max(0.20);
                                    }
                                    if ui
                                        .selectable_label(!is_fil, "−Chm")
                                        .on_hover_text("Bevel Chamfer (−)")
                                        .clicked()
                                    {
                                        *value = -(value.abs().max(0.20));
                                    }
                                    unit_drag(ui, value, 0.01, Some(-1.5..=1.5), if is_fil { "R " } else { "d " }, unit, true);
                                    ui.label(RichText::new(format!("{segments}s")).monospace().size(9.6).color(theme.muted));
                                }
                                ModalKind::PushPull { face_index, value, .. } => {
                                    ui.label(RichText::new(format!("PUSH/PULL #{face_index}")).strong().color(ORANGE));
                                    unit_drag(ui, value, 0.05, None, "Δ ", unit, true);
                                }
                                ModalKind::Shell { face_index, thickness, .. } => {
                                    ui.label(RichText::new(format!("SHELL #{face_index}")).strong().color(ORANGE));
                                    unit_drag(ui, thickness, 0.02, Some(0.05..=2.0), "t ", unit, true);
                                }
                                ModalKind::ExtrudeCurve { depth, .. } => {
                                    ui.label(RichText::new("EXTRUDE").strong().color(TEAL));
                                    unit_drag(ui, depth, 0.05, Some(0.1..=20.0), "d ", unit, true);
                                }
                                ModalKind::Pipe { radius, .. } => {
                                    ui.label(RichText::new("PIPE").strong().color(TEAL));
                                    unit_drag(ui, radius, 0.02, Some(0.05..=3.0), "R ", unit, true);
                                }
                                ModalKind::OffsetCurve { distance, .. } => {
                                    ui.label(RichText::new("OFFSET").strong().color(TEAL));
                                    unit_drag(ui, distance, 0.02, Some(-6.0..=6.0), "Δ ", unit, true);
                                }
                            }

                            let ok_btn = egui::Button::new(
                                RichText::new("✓ OK").strong().size(10.0).color(StudioTheme::contrast_ink(GREEN)),
                            )
                            .fill(GREEN)
                            .stroke(Stroke::new(1.0, GREEN))
                            .corner_radius(CornerRadius::same(5));
                            if ui
                                .add(ok_btn)
                                .on_hover_cursor(CursorIcon::PointingHand)
                                .on_hover_text("Confirm Command (Enter / RMB)")
                                .clicked()
                            {
                                modal_confirm = true;
                            }
                            let cancel_btn = egui::Button::new(
                                RichText::new("✕").strong().size(10.2).color(RED),
                            )
                            .fill(Color32::from_rgba_unmultiplied(RED.r(), RED.g(), RED.b(), 28))
                            .stroke(Stroke::new(1.0, Color32::from_rgba_unmultiplied(RED.r(), RED.g(), RED.b(), 120)))
                            .corner_radius(CornerRadius::same(5));
                            if ui
                                .add(cancel_btn)
                                .on_hover_cursor(CursorIcon::PointingHand)
                                .on_hover_text("Cancel Command (Esc)")
                                .clicked()
                            {
                                modal_cancel = true;
                            }
                            return;
                        }

                        // Responsive Selection Mode Segmented Pills (`1 CV`..`5 All`, compact `1`..`5` on <1180px)
                        let modes = [
                            (SelectMode::Cv,   "1 CV",   "1", VIOLET, "Control Vertex Mode (1) — Select CV + G to drag live in 3D"),
                            (SelectMode::Edge, "2 Edge", "2", GOLD,   "Edge Mode (2) — Tangent Propagation + Fillet/Chamfer (B)"),
                            (SelectMode::Face, "3 Face", "3", ORANGE, "Face Mode (3) — Push/Pull (E), Shell (O), Sketch (K), CPlane (Space)"),
                            (SelectMode::Body, "4 Body", "4", ACCENT, "Body Mode (4) — Move (G), Rotate (R), Scale (S), Boolean (Q)"),
                            (SelectMode::All,  "5 All",  "5", GREEN,  "Smart All Mode (5) — Auto-picks Edges, Curves, Faces & Bodies"),
                        ];
                        for (mode, lbl_full, lbl_short, col, tip) in modes {
                            let active = self.select_mode == mode;
                            let lbl = if compact_nav { lbl_short } else { lbl_full };
                            let pill_w = if compact_nav { 26.0 } else { 48.0 };
                            let btn = egui::Button::new(
                                RichText::new(lbl)
                                    .size(10.0)
                                    .strong()
                                    .color(if active { StudioTheme::contrast_ink(col) } else { theme.muted }),
                            )
                            .fill(if active { col } else { Color32::TRANSPARENT })
                            .stroke(Stroke::new(
                                1.0,
                                if active { col } else { Color32::TRANSPARENT },
                            ))
                            .corner_radius(CornerRadius::same(6));
                            if ui
                                .add_sized(Vec2::new(pill_w, 24.0), btn)
                                .on_hover_cursor(CursorIcon::PointingHand)
                                .on_hover_text(tip)
                                .clicked()
                            {
                                self.set_select_mode(mode);
                            }
                        }

                        let box_btn = egui::Button::new(
                            RichText::new("Box")
                                .size(10.0)
                                .strong()
                                .color(if self.box_select_mode { StudioTheme::contrast_ink(GREEN) } else { theme.muted }),
                        )
                        .fill(if self.box_select_mode { GREEN } else { Color32::TRANSPARENT })
                        .stroke(Stroke::new(
                            1.0,
                            if self.box_select_mode { GREEN } else { Color32::TRANSPARENT },
                        ))
                        .corner_radius(CornerRadius::same(6));
                        if ui
                            .add_sized(Vec2::new(if compact_nav { 30.0 } else { 36.0 }, 24.0), box_btn)
                            .on_hover_cursor(CursorIcon::PointingHand)
                            .on_hover_text("Lock Marquee Box Select (V) — LMB Drag already box-selects off gizmos (L→R Window / R→L Crossing); MMB Drag orbits")
                            .clicked()
                        {
                            self.run_action("box_select");
                        }

                        // Hairline separator
                        let (dv, _) = ui.allocate_exact_size(Vec2::new(6.0, 18.0), Sense::hover());
                        ui.painter().line_segment(
                            [Pos2::new(dv.center().x, dv.top()), Pos2::new(dv.center().x, dv.bottom())],
                            Stroke::new(1.0, theme.divider),
                        );

                        // Flat monochrome HiDPI viewport navigation & display icons
                        if flat_svg_btn(
                            ui,
                            StudioIcon::FlatHome,
                            24.0,
                            false,
                            is_dark,
                            theme.accent,
                            "Isometric Home View",
                        )
                        .clicked()
                        {
                            self.cam.snap_view_animated("iso");
                            self.cam.frame_scene_animated(&self.doc, &self.selected_ids);
                        }
                        if flat_svg_btn(
                            ui,
                            StudioIcon::FlatFit,
                            24.0,
                            false,
                            is_dark,
                            theme.accent,
                            "Fit Scene / Selection (/)",
                        )
                        .clicked()
                        {
                            self.cam.frame_scene_animated(&self.doc, &self.selected_ids);
                        }
                        if flat_svg_btn(
                            ui,
                            StudioIcon::FlatOrtho,
                            24.0,
                            self.cam.ortho,
                            is_dark,
                            theme.accent,
                            if self.cam.ortho {
                                "Camera: Orthographic (click for Perspective)"
                            } else {
                                "Camera: Perspective (click for Orthographic)"
                            },
                        )
                        .clicked()
                        {
                            self.run_action("toggle_ortho");
                        }
                        let shade_open = self.open_popover == Some(TopPopover::Shade);
                        if flat_svg_btn(
                            ui,
                            StudioIcon::FlatDisplay,
                            24.0,
                            shade_open || self.shader_mode != 0 || self.section_axis != 0,
                            is_dark,
                            theme.accent,
                            "Display, Shading, MatCaps, Curvature & Section Plane",
                        )
                        .clicked()
                        {
                            self.open_popover = if shade_open { None } else { Some(TopPopover::Shade) };
                            if self.open_popover.is_some() {
                                self.open_ribbon_group = None;
                                self.context_menu_pos = None;
                                self.popover_opened_this_frame = true;
                            }
                        }
                        if flat_svg_btn(
                            ui,
                            StudioIcon::FlatWireframe,
                            24.0,
                            self.show_wire,
                            is_dark,
                            GOLD,
                            "Toggle Triangle Wireframe Overlay (W)",
                        )
                        .clicked()
                        {
                            self.run_action("toggle_wire");
                        }
                        if flat_svg_btn(
                            ui,
                            StudioIcon::MeasureDist,
                            24.0,
                            self.measure.active,
                            is_dark,
                            GOLD,
                            "3D Point-to-Point Caliper Measure (M)",
                        )
                        .clicked()
                        {
                            self.run_action("measure");
                        }
                        let snap_open = self.open_popover == Some(TopPopover::Snap);
                        let snap_lbl = if compact_nav {
                            if self.snap.enabled { "Snap" } else { "Free" }.to_string()
                        } else {
                            self.snap.short_label(unit)
                        };
                        let snap_col = if self.snap.enabled { GREEN } else { theme.muted };
                        let snap_btn = egui::Button::new(
                            RichText::new(snap_lbl)
                                .size(9.8)
                                .strong()
                                .color(if snap_open || self.snap.enabled {
                                    StudioTheme::contrast_ink(if snap_open { theme.accent } else { GREEN })
                                } else {
                                    theme.muted
                                }),
                        )
                        .fill(if snap_open {
                            theme.accent
                        } else if self.snap.enabled {
                            Color32::from_rgba_unmultiplied(snap_col.r(), snap_col.g(), snap_col.b(), 215)
                        } else {
                            Color32::TRANSPARENT
                        })
                        .stroke(Stroke::new(
                            1.0,
                            if snap_open {
                                theme.accent
                            } else if self.snap.enabled {
                                GREEN
                            } else {
                                theme.divider
                            },
                        ))
                        .corner_radius(CornerRadius::same(6));
                        if ui
                            .add_sized(Vec2::new(if compact_nav { 40.0 } else { 76.0 }, 24.0), snap_btn)
                            .on_hover_cursor(CursorIcon::PointingHand)
                            .on_hover_text("3D Object Snaps (Vertex/Midpoint/Center/Grid) & 3D Gizmo Mode (N to quick-toggle)")
                            .clicked()
                        {
                            self.open_popover = if snap_open { None } else { Some(TopPopover::Snap) };
                            if self.open_popover.is_some() {
                                self.open_ribbon_group = None;
                                self.context_menu_pos = None;
                                self.popover_opened_this_frame = true;
                            }
                        }
                        if flat_svg_btn(
                            ui,
                            StudioIcon::FlatCPlane,
                            24.0,
                            self.cplane.is_some(),
                            is_dark,
                            TEAL,
                            "Align / Clear Temporary Construction Plane (Space)",
                        )
                        .clicked()
                        {
                            self.toggle_construction_plane();
                        }
                        if flat_svg_btn(
                            ui,
                            StudioIcon::FlatPie,
                            24.0,
                            self.pie_open,
                            is_dark,
                            theme.accent,
                            "Open Context-Aware Radial Pie Menu (Shift+Q)",
                        )
                        .clicked()
                        {
                            self.pie_open = true;
                            self.pie_center = ctx.content_rect().center();
                        }
                    });
                });
            });

        if modal_confirm {
            self.confirm_modal();
        } else if modal_cancel {
            self.cancel_modal(false);
        }
    }

    /// Renders a SolidCraft-style Right-Click 3D Viewport / Browser Context Menu tailored to
    /// the current selection (Edges, Face, 2 Bodies, Single Body, or Empty Canvas).
    pub fn show_viewport_context_menu(&mut self, ctx: &egui::Context) {
        let Some(anchor_pos) = self.context_menu_pos else {
            return;
        };
        if ctx.input(|i| i.key_pressed(egui::Key::Escape)) {
            self.context_menu_pos = None;
            return;
        }
        let theme = self.theme();
        let screen = ctx.content_rect();
        let menu_w = 232.0;
        let menu_h_est = 250.0;
        let pos = Pos2::new(
            anchor_pos.x.clamp(screen.left() + 8.0, (screen.right() - menu_w - 8.0).max(8.0)),
            anchor_pos.y.clamp(screen.top() + TOP_CHROME_H + 4.0, (screen.bottom() - menu_h_est - HISTORY_BAR_H).max(40.0)),
        );

        let mut act: Option<&'static str> = None;
        let mut rename_id: Option<u64> = None;
        let mut open_shade = false;
        let mut open_snap = false;
        let mut close_now = false;

        let area_resp = egui::Area::new(egui::Id::unique("aether_vp_ctx_menu"))
            .fixed_pos(pos)
            .order(egui::Order::Foreground)
            .show(ctx, |ui| {
                theme.modal_frame(6).show(ui, |ui| {
                    ui.set_width(menu_w);
                    if self.picked_edges.as_ref().is_some_and(|p| !p.edge_indices.is_empty()) {
                        ui.label(RichText::new("EDGE ACTIONS").size(9.2).strong().color(theme.readable_accent(GOLD)));
                        hairline(ui, &theme);
                        if dropdown_cmd_row(ui, &theme, StudioIcon::Fillet, "Fillet / Chamfer Edges", "B") { act = Some("bevel"); }
                        if dropdown_cmd_row(ui, &theme, StudioIcon::Spline, "Expand Tangent Chain", "") { act = Some("expand_tangent"); }
                        if dropdown_cmd_row(ui, &theme, StudioIcon::Box, "Select All Convex Edges", "") { act = Some("all_convex"); }
                        if dropdown_cmd_row(ui, &theme, StudioIcon::Spline, "Extract Edge -> 3D Curve", "") { act = Some("extract_edge_curve"); }
                        hairline(ui, &theme);
                        if dropdown_cmd_row(ui, &theme, StudioIcon::Box, "Select Parent Body", "^4") { act = Some("conv_body"); }
                    } else if self.picked_face.is_some() {
                        ui.label(RichText::new("FACE ACTIONS").size(9.2).strong().color(theme.readable_accent(ORANGE)));
                        hairline(ui, &theme);
                        if dropdown_cmd_row(ui, &theme, StudioIcon::PushPull, "Push / Pull Face", "E") { act = Some("push_pull"); }
                        if dropdown_cmd_row(ui, &theme, StudioIcon::NewSketch, "Sketch on Face", "K") { act = Some("sketch"); }
                        if dropdown_cmd_row(ui, &theme, StudioIcon::Shell, "Shell / Hollow Solid", "O") { act = Some("shell"); }
                        if dropdown_cmd_row(ui, &theme, StudioIcon::Draft, "Draft / Taper Face (+5°)", "") { act = Some("draft_face"); }
                        if dropdown_cmd_row(ui, &theme, StudioIcon::FlatCPlane, "Align Construction Plane", "␣") { act = Some("cplane"); }
                        hairline(ui, &theme);
                        if dropdown_cmd_row(ui, &theme, StudioIcon::Fillet, "Select Boundary Edges", "^2") { act = Some("conv_edge"); }
                    } else if self.selected_ids.len() == 2 {
                        ui.label(RichText::new("BOOLEAN & PAIR ACTIONS").size(9.2).strong().color(theme.readable_accent(ORANGE)));
                        hairline(ui, &theme);
                        if dropdown_cmd_row(ui, &theme, StudioIcon::BooleanCut, "Boolean Difference (A \\ B)", "Q") { act = Some("bool_diff"); }
                        if dropdown_cmd_row(ui, &theme, StudioIcon::BooleanUnion, "Boolean Union (A ∪ B)", "") { act = Some("bool_union"); }
                        if dropdown_cmd_row(ui, &theme, StudioIcon::BooleanCut, "Boolean Intersect (A ∩ B)", "") { act = Some("bool_inter"); }
                        if dropdown_cmd_row(ui, &theme, StudioIcon::MeasureDist, "Measure Shortest Distance", "") {
                            self.set_workbench(ActiveWorkbench::Inspect);
                            self.exec_workbench_ribbon_op("insp_dist");
                            close_now = true;
                        }
                        hairline(ui, &theme);
                        if dropdown_cmd_row(ui, &theme, StudioIcon::FlatFit, "Fit Selection", "/") {
                            self.cam.frame_scene_animated(&self.doc, &self.selected_ids);
                            close_now = true;
                        }
                    } else if !self.selected_ids.is_empty() {
                        let first_id = self.selected_ids[0];
                        ui.label(RichText::new("BODY ACTIONS").size(9.2).strong().color(theme.readable_accent(theme.accent)));
                        hairline(ui, &theme);
                        if dropdown_cmd_row(ui, &theme, StudioIcon::Move, "Move / Translate", "G") { act = Some("move"); }
                        if dropdown_cmd_row(ui, &theme, StudioIcon::Rotate, "Rotate", "R") { act = Some("rotate"); }
                        if dropdown_cmd_row(ui, &theme, StudioIcon::Scale, "Scale", "S") { act = Some("scale"); }
                        if dropdown_cmd_row(ui, &theme, StudioIcon::Mirror, "Mirror Across Plane", "Alt+X") { act = Some("tool_mirror"); }
                        if dropdown_cmd_row(ui, &theme, StudioIcon::PlaneCut, "Plane Cut / Split", "C") { act = Some("tool_cut"); }
                        hairline(ui, &theme);
                        if dropdown_cmd_row(ui, &theme, StudioIcon::FormulaFx, "Rename Body", "F2") { rename_id = Some(first_id); }
                        if dropdown_cmd_row(ui, &theme, StudioIcon::Box, "Duplicate", "⇧D") { act = Some("duplicate"); }
                        if dropdown_cmd_row(ui, &theme, StudioIcon::FlatDisplay, "Isolate Selected", ".") { act = Some("isolate"); }
                        if dropdown_cmd_row(ui, &theme, StudioIcon::FlatCPlane, "3D Snaps & Gizmo...", "N") { open_snap = true; }
                        if dropdown_cmd_row(ui, &theme, StudioIcon::FlatFit, "Fit Selection", "/") {
                            self.cam.frame_scene_animated(&self.doc, &self.selected_ids);
                            close_now = true;
                        }
                        if dropdown_cmd_row(ui, &theme, StudioIcon::BooleanCut, "Delete Selected", "X") { act = Some("delete"); }
                    } else {
                        ui.label(RichText::new("VIEWPORT ACTIONS").size(9.2).strong().color(theme.readable_accent(theme.accent)));
                        hairline(ui, &theme);
                        if dropdown_cmd_row(ui, &theme, StudioIcon::NewSketch, "Create 2D Sketch", "K") { act = Some("sketch"); }
                        if dropdown_cmd_row(ui, &theme, StudioIcon::Box, "Create B-Rep Box", "") { act = Some("tool_box"); }
                        if dropdown_cmd_row(ui, &theme, StudioIcon::Cylinder, "Create Analytic Cylinder", "") { act = Some("tool_cyl"); }
                        if dropdown_cmd_row(ui, &theme, StudioIcon::Sphere, "Create Analytic Sphere", "") { act = Some("tool_sph"); }
                        hairline(ui, &theme);
                        if dropdown_cmd_row(ui, &theme, StudioIcon::MeasureDist, "3D Caliper Measure", "M") { act = Some("measure"); }
                        if dropdown_cmd_row(ui, &theme, StudioIcon::FlatCPlane, "3D Snaps & Gizmo...", "N") { open_snap = true; }
                        if dropdown_cmd_row(ui, &theme, StudioIcon::FlatFit, "Fit Entire Scene", "/") {
                            self.cam.frame_scene_animated(&self.doc, &[]);
                            close_now = true;
                        }
                        if dropdown_cmd_row(ui, &theme, StudioIcon::FlatHome, "Isometric Home View", "") {
                            self.cam.snap_view_animated("iso");
                            self.cam.frame_scene_animated(&self.doc, &[]);
                            close_now = true;
                        }
                        if dropdown_cmd_row(ui, &theme, StudioIcon::FlatDisplay, "Display & Shading...", "") { open_shade = true; }
                        if dropdown_cmd_row(ui, &theme, StudioIcon::FlatSearch, "Command Palette...", "F") { act = Some("search"); }
                    }
                });
            });

        if !close_now
            && !self.context_menu_opened_this_frame
            && ctx.input(|i| i.pointer.any_pressed())
            && let Some(p) = ctx.input(|i| i.pointer.interact_pos())
            && !area_resp.response.rect.contains(p)
        {
            close_now = true;
        }
        if close_now {
            self.context_menu_pos = None;
        }
        if open_shade {
            self.context_menu_pos = None;
            self.open_popover = Some(TopPopover::Shade);
            self.popover_opened_this_frame = true;
        }
        if open_snap {
            self.context_menu_pos = None;
            self.open_popover = Some(TopPopover::Snap);
            self.popover_opened_this_frame = true;
        }
        if let Some(bid) = rename_id {
            self.context_menu_pos = None;
            self.start_rename_body(bid);
        }
        if let Some(a) = act {
            self.context_menu_pos = None;
            self.run_action(a);
        }
    }

    /// Renders the Docked Bottom Parametric Feature & Undo History Timeline (`32px`) with
    /// `⏮ ◀ ▶ ⏭` transport, `Features | Undo | Bodies` mode pill, clickable HiDPI feature tiles
    /// (with Suppressed / Error / `fx` formula badges + Rollback Playhead), live 3D `(X, Y, Z)`
    /// cursor, and kernel timing.
    pub fn show_history_timeline_bar(&mut self, ctx: &egui::Context) {
        let theme = self.theme();
        let is_dark = theme.mode == ThemeMode::Dark;
        let screen = ctx.content_rect();
        let wb = self.eng.workbench;
        let unit = self.eng.unit;
        let u_scale = unit.factor();
        let u_lbl = unit.suffix();
        let cursor_3d = self.cursor_world_3d();
        let shift = ctx.input(|i| i.modifiers.shift);
        let (past_ops, future_ops) = self.doc.history_timeline();
        let total_ops = past_ops.len() + future_ops.len();
        let cur_step = past_ops.len();
        let feat_count = self.doc.features.len();
        let active_feat_limit = self.doc.rollback_limit.unwrap_or(feat_count).min(feat_count);

        let bar_frame = Frame::NONE
            .fill(theme.panel_header)
            .stroke(Stroke::new(1.0, theme.border))
            .inner_margin(Margin::symmetric(8, 2));

        let mut clicked_body: Option<u64> = None;
        let mut jump_target: Option<usize> = None;
        let mut open_edit_feat: Option<u64> = None;
        let mut open_edit_sketch_feat: Option<u64> = None;
        let mut toggle_suppress_feat: Option<u64> = None;
        let mut delete_feat: Option<u64> = None;
        let mut set_rollback: Option<Option<usize>> = None;

        let showing_features = self.timeline_mode == TimelineMode::Features && feat_count > 0;
        let showing_undo = self.timeline_mode == TimelineMode::Undo && total_ops > 0;

        egui::Area::new(egui::Id::unique("aether_sc_history_bar"))
            .fixed_pos(Pos2::new(screen.left(), (screen.bottom() - HISTORY_BAR_H).max(screen.top())))
            .order(egui::Order::Middle)
            .show(ctx, |ui| {
                bar_frame.show(ui, |ui| {
                    ui.set_width((screen.width() - 16.0).max(320.0));
                    ui.set_height(HISTORY_BAR_H - 4.0);
                    ui.horizontal_centered(|ui| {
                        ui.spacing_mut().item_spacing.x = 4.0;

                        // Features | Undo | Bodies mode switch pill
                        let mode_lbl = match self.timeline_mode {
                            TimelineMode::Features if feat_count > 0 => "Features",
                            TimelineMode::Features => "Bodies",
                            TimelineMode::Undo => "Undo",
                            TimelineMode::Bodies => "Bodies",
                        };
                        let m_btn = egui::Button::new(
                            RichText::new(mode_lbl).size(9.8).strong().color(theme.accent),
                        )
                        .fill(Color32::from_rgba_unmultiplied(theme.accent.r(), theme.accent.g(), theme.accent.b(), 22))
                        .stroke(Stroke::new(1.0, theme.divider))
                        .corner_radius(CornerRadius::same(4));
                        if ui
                            .add(m_btn)
                            .on_hover_cursor(CursorIcon::PointingHand)
                            .on_hover_text("Cycle Timeline mode: Parametric Features → Undo History → Scene Bodies")
                            .clicked()
                        {
                            self.timeline_mode = match self.timeline_mode {
                                TimelineMode::Features => TimelineMode::Undo,
                                TimelineMode::Undo => TimelineMode::Bodies,
                                TimelineMode::Bodies => TimelineMode::Features,
                            };
                        }

                        // Transport controls: ⏮ ◀ ▶ ⏭
                        if showing_features {
                            if ui
                                .add_enabled(
                                    active_feat_limit > 0,
                                    egui::Button::new(RichText::new("|◀").monospace().size(9.2)).corner_radius(CornerRadius::same(4)),
                                )
                                .on_hover_text("Roll Back Feature Tree to Base Seed")
                                .clicked()
                            {
                                set_rollback = Some(Some(0));
                            }
                        } else if ui
                            .add_enabled(
                                cur_step > 0,
                                egui::Button::new(RichText::new("|◀").monospace().size(9.2)).corner_radius(CornerRadius::same(4)),
                            )
                            .on_hover_text("Rollback to Start (Undo All)")
                            .clicked()
                        {
                            jump_target = Some(0);
                        }
                        let undo_tip_hist = past_ops
                            .last()
                            .map(|op| format!("Step Back / Undo: {} (Ctrl+Z)", op.label))
                            .unwrap_or_else(|| "Nothing to undo (Ctrl+Z)".to_string());
                        if flat_svg_btn_enabled(
                            ui,
                            StudioIcon::FlatUndo,
                            21.0,
                            false,
                            !past_ops.is_empty(),
                            is_dark,
                            theme.accent,
                            &undo_tip_hist,
                        )
                        .clicked()
                        {
                            self.run_action("undo");
                        }
                        let redo_tip_hist = future_ops
                            .first()
                            .map(|op| format!("Step Forward / Redo: {} (Ctrl+Y)", op.label))
                            .unwrap_or_else(|| "Nothing to redo (Ctrl+Y)".to_string());
                        if flat_svg_btn_enabled(
                            ui,
                            StudioIcon::FlatRedo,
                            21.0,
                            false,
                            !future_ops.is_empty(),
                            is_dark,
                            theme.accent,
                            &redo_tip_hist,
                        )
                        .clicked()
                        {
                            self.run_action("redo");
                        }
                        if showing_features {
                            if ui
                                .add_enabled(
                                    self.doc.rollback_limit.is_some(),
                                    egui::Button::new(RichText::new("▶|").monospace().size(9.2)).corner_radius(CornerRadius::same(4)),
                                )
                                .on_hover_text("Roll Forward Feature Tree to End")
                                .clicked()
                            {
                                set_rollback = Some(None);
                            }
                            ui.label(
                                RichText::new(format!("{active_feat_limit}/{feat_count}"))
                                    .monospace()
                                    .size(9.4)
                                    .color(if self.doc.rollback_limit.is_some() { theme.readable_accent(GOLD) } else { theme.muted }),
                            );
                        } else {
                            if ui
                                .add_enabled(
                                    !future_ops.is_empty(),
                                    egui::Button::new(RichText::new("▶|").monospace().size(9.2)).corner_radius(CornerRadius::same(4)),
                                )
                                .on_hover_text("Roll Forward to Latest (Redo All)")
                                .clicked()
                            {
                                jump_target = Some(total_ops);
                            }
                            ui.label(
                                RichText::new(format!("{cur_step}/{total_ops}"))
                                    .monospace()
                                    .size(9.4)
                                    .color(theme.muted),
                            );
                        }

                        // Subtle divider
                        let (dv, _) = ui.allocate_exact_size(Vec2::new(6.0, 18.0), Sense::hover());
                        ui.painter().line_segment(
                            [Pos2::new(dv.center().x, dv.top()), Pos2::new(dv.center().x, dv.bottom())],
                            Stroke::new(1.0, theme.divider),
                        );

                        if showing_features {
                            // Live Parametric Feature Tree Tiles with Status Badges & Rollback Bar!
                            let max_tiles = 14usize;
                            let start_idx = feat_count.saturating_sub(max_tiles);
                            if start_idx > 0 {
                                ui.label(
                                    RichText::new(format!("+{start_idx}"))
                                        .monospace()
                                        .size(9.0)
                                        .color(theme.muted),
                                );
                            }
                            if active_feat_limit == 0 {
                                let (pr, _) = ui.allocate_exact_size(Vec2::new(4.0, 22.0), Sense::hover());
                                ui.painter().rect_filled(
                                    Rect::from_center_size(pr.center(), Vec2::new(2.5, 22.0)),
                                    CornerRadius::same(2),
                                    GOLD,
                                );
                            }
                            for idx in start_idx..feat_count {
                                let feat = &self.doc.features[idx];
                                let is_editing = self.editing_feature_id == Some(feat.id);
                                let is_err = feat.status.is_error();
                                let is_sup = feat.suppressed;
                                let is_rolled = matches!(feat.status, FeatureStatus::RolledBack);
                                let has_fx = feat.has_fx_bindings();
                                let (tr, tresp) = ui.allocate_exact_size(Vec2::splat(24.0), Sense::click());
                                let bg = if is_err {
                                    Color32::from_rgba_unmultiplied(RED.r(), RED.g(), RED.b(), 38)
                                } else if is_editing {
                                    Color32::from_rgba_unmultiplied(theme.accent.r(), theme.accent.g(), theme.accent.b(), 48)
                                } else if is_sup || is_rolled {
                                    theme.row_bg
                                } else if tresp.hovered() {
                                    theme.control_hover_fill
                                } else {
                                    theme.control_fill
                                };
                                let stroke = if is_err {
                                    Stroke::new(1.4, RED)
                                } else if is_editing {
                                    Stroke::new(1.4, theme.accent)
                                } else {
                                    Stroke::new(1.0, theme.divider)
                                };
                                ui.painter().rect(tr, CornerRadius::same(5), bg, stroke, egui::StrokeKind::Inside);
                                paint_studio_icon(
                                    ui,
                                    tr.shrink(3.0),
                                    icon_for_history_op(&feat.op),
                                    None,
                                    is_dark,
                                    if is_sup || is_rolled {
                                        Color32::from_white_alpha(88)
                                    } else {
                                        Color32::WHITE
                                    },
                                );
                                // Diagonal mute slash on suppressed tiles
                                if is_sup {
                                    ui.painter().line_segment(
                                        [tr.left_bottom() + Vec2::new(3.0, -3.0), tr.right_top() + Vec2::new(-3.0, 3.0)],
                                        Stroke::new(1.3, ORANGE),
                                    );
                                }
                                // Top-right TEAL dot when feature is driven by live `fx` Formula Sheet
                                if has_fx {
                                    ui.painter().circle_filled(
                                        Pos2::new(tr.right() - 4.0, tr.top() + 4.0),
                                        2.6,
                                        TEAL,
                                    );
                                }
                                // Top-left RED dot on rebuild failure
                                if is_err {
                                    ui.painter().circle_filled(
                                        Pos2::new(tr.left() + 4.0, tr.top() + 4.0),
                                        2.6,
                                        RED,
                                    );
                                }

                                let status_line = match &feat.status {
                                    FeatureStatus::Ok => "Status: Active".to_string(),
                                    FeatureStatus::Suppressed => "Status: Suppressed".to_string(),
                                    FeatureStatus::RolledBack => "Status: Rolled Back".to_string(),
                                    FeatureStatus::Error(e) => format!("Rebuild Error: {e}"),
                                };
                                let fx_line = if has_fx {
                                    let mut keys: Vec<String> = feat
                                        .bindings
                                        .iter()
                                        .map(|(k, v)| format!("{k}={v}"))
                                        .collect();
                                    if let Some(snap) = feat.recipe.sketch_snapshot() {
                                        for (ci, expr) in &snap.dim_exprs {
                                            keys.push(format!("dim#{ci}={expr}"));
                                        }
                                    }
                                    format!("\nfx: {}", keys.join(", "))
                                } else {
                                    String::new()
                                };
                                let has_sketch = feat.recipe.has_editable_sketch();
                                let tip = format!(
                                    "#{}: {} — {}\n{}{}\nClick to Edit Feature · Right-click for {}{}Suppress / Rollback / Delete",
                                    idx + 1,
                                    feat.name,
                                    feat.summary_text(),
                                    status_line,
                                    fx_line,
                                    if has_sketch { "Edit 2D Sketch / " } else { "" },
                                    ""
                                );
                                let fid = feat.id;
                                let resp = tresp.on_hover_cursor(CursorIcon::PointingHand).on_hover_text(tip);
                                if resp.clicked() {
                                    open_edit_feat = Some(fid);
                                }
                                resp.context_menu(|ui| {
                                    if has_sketch
                                        && ui
                                            .button(RichText::new("Edit 2D Sketch").color(GREEN))
                                            .clicked()
                                    {
                                        open_edit_sketch_feat = Some(fid);
                                        ui.close();
                                    }
                                    if ui.button("Edit Feature").clicked() {
                                        open_edit_feat = Some(fid);
                                        ui.close();
                                    }
                                    if ui
                                        .button(if is_sup { "Unsuppress Feature" } else { "Suppress Feature" })
                                        .clicked()
                                    {
                                        toggle_suppress_feat = Some(fid);
                                        ui.close();
                                    }
                                    if ui.button("Roll Back Here").clicked() {
                                        set_rollback = Some(Some(idx + 1));
                                        ui.close();
                                    }
                                    if self.doc.rollback_limit.is_some()
                                        && ui.button("Roll Forward to End").clicked()
                                    {
                                        set_rollback = Some(None);
                                        ui.close();
                                    }
                                    ui.separator();
                                    if ui.button(RichText::new("Delete Feature").color(RED)).clicked() {
                                        delete_feat = Some(fid);
                                        ui.close();
                                    }
                                });

                                // Glowing vertical Rollback Playhead Bar right after active_feat_limit
                                if idx + 1 == active_feat_limit {
                                    let (pr, _) = ui.allocate_exact_size(Vec2::new(4.0, 22.0), Sense::hover());
                                    ui.painter().rect_filled(
                                        Rect::from_center_size(pr.center(), Vec2::new(2.5, 22.0)),
                                        CornerRadius::same(2),
                                        if self.doc.rollback_limit.is_some() { GOLD } else { theme.accent },
                                    );
                                }
                            }
                        } else if showing_undo {
                            // True Operation History Scrubber Tiles + Playhead Bar!
                            let max_tiles = 14usize;
                            let start_idx = total_ops.saturating_sub(max_tiles);
                            for step_idx in start_idx..total_ops {
                                let is_future = step_idx >= cur_step;
                                let op = if !is_future {
                                    &past_ops[step_idx]
                                } else {
                                    &future_ops[step_idx - cur_step]
                                };
                                let is_head = step_idx + 1 == cur_step;
                                let (tr, tresp) = ui.allocate_exact_size(Vec2::splat(24.0), Sense::click());
                                let bg = if is_head {
                                    Color32::from_rgba_unmultiplied(theme.accent.r(), theme.accent.g(), theme.accent.b(), 44)
                                } else if tresp.hovered() {
                                    theme.control_hover_fill
                                } else {
                                    theme.control_fill
                                };
                                let stroke = if is_head {
                                    Stroke::new(1.3, theme.accent)
                                } else {
                                    Stroke::new(1.0, theme.divider)
                                };
                                ui.painter().rect(tr, CornerRadius::same(5), bg, stroke, egui::StrokeKind::Inside);
                                paint_studio_icon(
                                    ui,
                                    tr.shrink(3.0),
                                    icon_for_history_op(&op.op),
                                    None,
                                    is_dark,
                                    if is_future {
                                        Color32::from_white_alpha(105)
                                    } else {
                                        Color32::WHITE
                                    },
                                );
                                if tresp
                                    .on_hover_cursor(CursorIcon::PointingHand)
                                    .on_hover_text(format!(
                                        "Step #{}: {} ({})",
                                        step_idx + 1,
                                        op.label,
                                        if is_future { "Undone — click to roll forward" } else { "Click to roll back here" }
                                    ))
                                    .clicked()
                                {
                                    jump_target = Some(step_idx + 1);
                                }
                                // Glowing vertical Playhead Bar right after the active step
                                if is_head {
                                    let (pr, _) = ui.allocate_exact_size(Vec2::new(4.0, 22.0), Sense::hover());
                                    ui.painter().rect_filled(
                                        Rect::from_center_size(pr.center(), Vec2::new(2.5, 22.0)),
                                        CornerRadius::same(2),
                                        theme.accent,
                                    );
                                }
                            }
                        } else {
                            // Clickable HiDPI Scene Body Tiles
                            let max_tiles = 14usize;
                            for b in self.doc.bodies.iter().take(max_tiles) {
                                let is_sel = self.selected_ids.contains(&b.id);
                                let (tr, tresp) = ui.allocate_exact_size(Vec2::splat(24.0), Sense::click());
                                let bg = if is_sel {
                                    Color32::from_rgba_unmultiplied(theme.accent.r(), theme.accent.g(), theme.accent.b(), 42)
                                } else if tresp.hovered() {
                                    theme.control_hover_fill
                                } else {
                                    theme.control_fill
                                };
                                let stroke = if is_sel {
                                    Stroke::new(1.2, theme.accent)
                                } else {
                                    Stroke::new(1.0, theme.divider)
                                };
                                ui.painter().rect(tr, CornerRadius::same(5), bg, stroke, egui::StrokeKind::Inside);
                                paint_studio_icon(
                                    ui,
                                    tr.shrink(3.0),
                                    icon_for_body_kind(&b.kind),
                                    None,
                                    is_dark,
                                    if b.visible {
                                        Color32::WHITE
                                    } else {
                                        Color32::from_white_alpha(120)
                                    },
                                );
                                let rep = b.kind.rep_info();
                                if tresp
                                    .on_hover_cursor(CursorIcon::PointingHand)
                                    .on_hover_text(format!(
                                        "{} · {} · {} tris (Click to select)",
                                        b.name,
                                        rep.pill,
                                        b.cache.triangles.len()
                                    ))
                                    .clicked()
                                {
                                    clicked_body = Some(b.id);
                                }
                            }
                            if self.doc.bodies.len() > max_tiles {
                                ui.label(
                                    RichText::new(format!("+{}", self.doc.bodies.len() - max_tiles))
                                        .monospace()
                                        .size(9.4)
                                        .color(theme.muted),
                                );
                            }
                        }

                        // Right-aligned live hover target, 3D cursor, workbench & timing readout
                        ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
                            ui.spacing_mut().item_spacing.x = 8.0;

                            let dirty = self.doc.undo_depth() > 0;
                            ui.label(
                                RichText::new(if dirty { "● Modified" } else { "● Clean" })
                                    .size(9.8)
                                    .color(if dirty { GOLD } else { GREEN }),
                            );
                            ui.label(
                                RichText::new(format!("{:.1} ms", self.doc.last_ms))
                                    .monospace()
                                    .size(9.8)
                                    .color(GREEN),
                            );

                            // Active workbench pill
                            let (wd, _) = ui.allocate_exact_size(Vec2::splat(7.0), Sense::hover());
                            ui.painter().circle_filled(wd.center(), 3.0, wb.accent());
                            ui.label(RichText::new(wb.label()).size(10.0).strong().color(theme.text));

                            let coord_txt = if let Some(p) = cursor_3d {
                                format!(
                                    "X {:+.2}  Y {:+.2}  Z {:+.2} {u_lbl}",
                                    p.x * u_scale,
                                    p.y * u_scale,
                                    p.z * u_scale
                                )
                            } else {
                                format!("X —  Y —  Z — {u_lbl}")
                            };
                            ui.label(RichText::new(coord_txt).monospace().size(9.8).color(theme.muted));

                            if let Some(hid) = self.hover_body_id
                                && let Some(hb) = self.doc.bodies.iter().find(|x| x.id == hid)
                            {
                                ui.label(
                                    RichText::new(format!("Hover: {}", hb.name))
                                        .size(9.8)
                                        .color(TEAL),
                                );
                            }
                        });
                    });
                });
            });

        if let Some(fid) = open_edit_sketch_feat {
            self.edit_sketch_feature(fid);
        } else if let Some(fid) = open_edit_feat {
            self.open_feature_editor(fid);
        }
        if let Some(fid) = toggle_suppress_feat
            && let Some((_, err)) = self.doc.toggle_suppress_feature(fid, &self.eng.formulas)
        {
            self.sync_doc_changed();
            self.set_toast(self.doc.last_message.clone(), err > 0);
        }
        if let Some(fid) = delete_feat
            && let Some((_, err)) = self.doc.delete_feature(fid, &self.eng.formulas)
        {
            if self.editing_feature_id == Some(fid) {
                self.editing_feature_id = None;
            }
            self.sync_doc_changed();
            self.set_toast(self.doc.last_message.clone(), err > 0);
        }
        if let Some(lim) = set_rollback {
            let (_, err) = self.doc.set_rollback_limit(lim, &self.eng.formulas);
            self.sync_doc_changed();
            self.set_toast(self.doc.last_message.clone(), err > 0);
        }
        if let Some(target) = jump_target
            && self.doc.jump_to_history(target) > 0
        {
            self.cancel_modal(true);
            self.sync_doc_changed();
            self.set_toast(self.doc.last_message.clone(), false);
        }
        if let Some(bid) = clicked_body {
            self.cancel_modal(true);
            self.create_tool = None;
            self.editing_feature_id = None;
            self.select_body(bid, shift);
        }
    }
}
