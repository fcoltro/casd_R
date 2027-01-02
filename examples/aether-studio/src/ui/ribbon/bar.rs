//! The ribbon.

use eframe::egui::{
    self, Align2, Color32, CornerRadius, CursorIcon, Frame, Margin, Pos2, Rect, Sense, Stroke, Vec2,
};

use crate::app::options::CreateTool;
use crate::app::state::StudioApp;
use crate::ui::icons::studio::{IconAccent, StudioIcon, paint_studio_icon};
use crate::ui::ribbon::tabs::{
    APP_BAR_H, RIBBON_H, RibbonTab, fold_groups, ribbon_group, ribbon_group_divider,
    ribbon_tool_btn,
};
use crate::ui::theme::ThemeMode;
use crate::ui::theme::font;

/// Icon, name, action and help of the tools that draw a curve.
pub(crate) const CURVE_TOOLS: &[(StudioIcon, &str, &str, &str)] = &[
    (
        StudioIcon::LinePoly,
        "Line",
        "tool_line",
        "Click the two ends",
    ),
    (
        StudioIcon::LinePoly,
        "Polyline",
        "tool_polyline",
        "Click point after point, Enter ends it",
    ),
    (
        StudioIcon::Spline,
        "Spline",
        "tool_spline",
        "Click points on the curve, or its control points",
    ),
    (
        StudioIcon::Arc,
        "Arc",
        "tool_arc",
        "Click the two ends and a point in between",
    ),
    (
        StudioIcon::Circle,
        "Circle",
        "tool_circle",
        "Click the middle and the radius",
    ),
    (
        StudioIcon::Rectangle,
        "Rectangle",
        "tool_rect",
        "Click two opposite corners",
    ),
    (
        StudioIcon::Polygon,
        "Polygon",
        "tool_polygon",
        "Click the middle and a corner. N sets the number of sides",
    ),
    (
        StudioIcon::Circle,
        "Ellipse",
        "tool_ellipse",
        "Click the middle and both radii",
    ),
    (
        StudioIcon::Slot,
        "Slot",
        "tool_slot",
        "Click the middles of both ends and the width",
    ),
    (
        StudioIcon::CircularPattern,
        "Helix",
        "tool_helix",
        "Click the middle, the radius and the height",
    ),
];

impl StudioApp {
    /// Renders Tier 2: `86px` CAD Ribbon with left Workspace Switcher Tile,
    /// contextual Ribbon Tabs, right-aligned `Search commands [F]` pill, grouped `26px` HiDPI
    /// isometric CAD buttons, and clickable group dropdown footers (`Curves ▾` and others).
    pub fn show_ribbon(&mut self, ctx: &egui::Context) {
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

                        // The tabs, and below them the tools in groups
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
                                                                        let lbl = tab.label();
                                    let pad = if compact_tabs { 9.0 } else { 14.0 };
                                    let tw = lbl.len() as f32 * 7.0 + pad + 6.0;
                                    let (tr, tresp) = ui.allocate_exact_size(Vec2::new(tw, 24.0), Sense::click());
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
                                            theme.accent,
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
                                    let (sr, sresp) = ui.allocate_exact_size(Vec2::new(search_w, 24.0), Sense::click());
                                    let sbg = if sresp.hovered() {
                                        theme.control_hover_fill
                                    } else {
                                        theme.control_fill
                                    };
                                    ui.painter().rect(
                                        sr,
                                        CornerRadius::same(6),
                                        sbg,
                                        Stroke::new(1.0, if sresp.hovered() { theme.accent } else { theme.divider }),
                                        egui::StrokeKind::Inside,
                                    );
                                    paint_studio_icon(
                                        ui,
                                        Rect::from_min_size(Pos2::new(sr.left() + 7.0, sr.top() + 5.0), Vec2::splat(14.0)),
                                        StudioIcon::FlatSearch,
                                        None,
                                        is_dark,
                                        Color32::WHITE,
                                    );
                                    ui.painter().text(
                                        Pos2::new(sr.left() + 23.0, sr.center().y),
                                        Align2::LEFT_CENTER,
                                        search_lbl,
                                        egui::FontId::proportional(font::SMALL),
                                        theme.muted,
                                    );
                                    let key_r = Rect::from_min_size(Pos2::new(sr.right() - 24.0, sr.top() + 4.0), Vec2::new(17.0, 16.0));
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
                                        egui::FontId::monospace(font::SMALL),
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
                                    let groups: &[&'static str] = match self.ribbon_tab {
                                        RibbonTab::Model => &["Curves", "Create", "Edit Curves", "Arrange", "Parametric"],
                                        RibbonTab::Surface => &["Freeform", "Blend & Fill", "Reshape", "Class-A", "Analyze"],
                                        RibbonTab::Inspect => &[],
                                    };
                                    fold_groups(ui, groups);
                                    ui.horizontal(|ui| {
                                        ui.spacing_mut().item_spacing.x = 2.0;
                                        match self.ribbon_tab {
                                            RibbonTab::Model => {
                                                // Group 1: Curves, each drawn in the view
                                                ribbon_group(ui, &theme, Some("Curves"), "Curves", &mut open_group, &mut open_x, |ui| {
                                                    for (icon, label, action, tip) in CURVE_TOOLS.iter().take(7) {
                                                        let on = self.curve_kind() == action.strip_prefix("tool_");
                                                        if ribbon_tool_btn(ui, &theme, *icon, Some(IconAccent::Green), label, on, tip).clicked() {
                                                            pending_action = Some(action);
                                                        }
                                                    }
                                                });
                                                ribbon_group_divider(ui, &theme);

                                                // Group 2: Surfaces from curves, and basic shapes
                                                ribbon_group(ui, &theme, Some("Create"), "Create", &mut open_group, &mut open_x, |ui| {
                                                    if ribbon_tool_btn(ui, &theme, StudioIcon::Extrude, Some(IconAccent::Blue), "Extrude", false, "Pull curves into a surface, straight or leaning, open or closed at the ends (E)").clicked() {
                                                        pending_action = Some("extrude_curve");
                                                    }
                                                    if ribbon_tool_btn(ui, &theme, StudioIcon::Revolve, Some(IconAccent::Blue), "Revolve", self.create_tool == Some(CreateTool::Revolve), "Revolve curves around an axis").clicked() {
                                                        pending_action = Some("revolve_curve");
                                                    }
                                                    if ribbon_tool_btn(ui, &theme, StudioIcon::Box, Some(IconAccent::Blue), "Box", self.create_tool == Some(CreateTool::Box), "Box of six joined faces").clicked() {
                                                        pending_tool = Some(CreateTool::Box);
                                                    }
                                                    if ribbon_tool_btn(ui, &theme, StudioIcon::Cylinder, Some(IconAccent::Blue), "Cylinder", self.create_tool == Some(CreateTool::Cylinder), "Exact NURBS cylinder").clicked() {
                                                        pending_tool = Some(CreateTool::Cylinder);
                                                    }
                                                    if ribbon_tool_btn(ui, &theme, StudioIcon::Sphere, Some(IconAccent::Blue), "Sphere", self.create_tool == Some(CreateTool::Sphere), "Exact NURBS sphere").clicked() {
                                                        pending_tool = Some(CreateTool::Sphere);
                                                    }
                                                });
                                                ribbon_group_divider(ui, &theme);

                                                // Group 3: Work on curves
                                                ribbon_group(ui, &theme, Some("Modify"), "Edit Curves", &mut open_group, &mut open_x, |ui| {
                                                            if ribbon_tool_btn(ui, &theme, StudioIcon::CurveTrim, Some(IconAccent::Blue), "Trim", self.create_tool == Some(CreateTool::TrimCurve), "Cut a piece off a curve where others cross it").clicked() {
                                                                pending_tool = Some(CreateTool::TrimCurve);
                                                            }
                                                            if ribbon_tool_btn(ui, &theme, StudioIcon::CurveExtend, Some(IconAccent::Blue), "Extend", self.create_tool == Some(CreateTool::ExtendCurve), "Make a curve longer: straight, as an arc, or on its natural way").clicked() {
                                                                pending_tool = Some(CreateTool::ExtendCurve);
                                                            }
                                                            if ribbon_tool_btn(ui, &theme, StudioIcon::Fillet, Some(IconAccent::Blue), "Round", self.create_tool == Some(CreateTool::RoundCurves), "Round the corner between two curves, or all corners of one").clicked() {
                                                                pending_tool = Some(CreateTool::RoundCurves);
                                                            }
                                                            if ribbon_tool_btn(ui, &theme, StudioIcon::CurveOffset, Some(IconAccent::Blue), "Offset", false, "Curve at a fixed distance (O)").clicked() {
                                                                pending_action = Some("offset_curve");
                                                            }
                                                        });
                                                ribbon_group_divider(ui, &theme);

                                                // Group 4: Transform & Arrange
                                                ribbon_group(ui, &theme, Some("Arrange"), "Arrange", &mut open_group, &mut open_x, |ui| {
                                                    if ribbon_tool_btn(ui, &theme, StudioIcon::Move, Some(IconAccent::Blue), "Move", false, "Move objects or points (G)").clicked() {
                                                        pending_action = Some("move");
                                                    }
                                                    if ribbon_tool_btn(ui, &theme, StudioIcon::Mirror, Some(IconAccent::Teal), "Mirror", self.create_tool == Some(CreateTool::Mirror), "Mirror across a plane (Alt+X)").clicked() {
                                                        pending_tool = Some(CreateTool::Mirror);
                                                    }
                                                    if ribbon_tool_btn(ui, &theme, StudioIcon::Array, Some(IconAccent::Teal), "Pattern", self.create_tool == Some(CreateTool::Array), "Copies in rows, in a circle or along a curve").clicked() {
                                                        pending_tool = Some(CreateTool::Array);
                                                    }
                                                });
                                                ribbon_group_divider(ui, &theme);

                                                // Group 5: Measure, Formulas & Part Family Configs
                                                ribbon_group(ui, &theme, None, "Parametric", &mut open_group, &mut open_x, |ui| {
                                                    if ribbon_tool_btn(ui, &theme, StudioIcon::MeasureDist, Some(IconAccent::Gold), "Measure", self.measure.active, "Measure between two points (M)").clicked() {
                                                        pending_action = Some("measure");
                                                    }
                                                    if ribbon_tool_btn(ui, &theme, StudioIcon::FormulaFx, Some(IconAccent::Teal), "fx Sheet", self.eng.formulas.open, "Named numbers and formulas").clicked() {
                                                        pending_action = Some("toggle_formulas");
                                                    }
                                                    if ribbon_tool_btn(ui, &theme, StudioIcon::BomTable, Some(IconAccent::Blue), "Variants", self.eng.configs.open, "Variants of the design in a table").clicked() {
                                                        pending_action = Some("toggle_configs");
                                                    }
                                                });
                                            }
                                            RibbonTab::Surface => {
                                                ribbon_group(ui, &theme, Some("Surface"), "Freeform", &mut open_group, &mut open_x, |ui| {
                                                    if ribbon_tool_btn(ui, &theme, StudioIcon::Loft, Some(IconAccent::Orange), "Loft", self.create_tool == Some(CreateTool::Loft), "A surface through curves, one after the other (L)").clicked() {
                                                        pending_action = Some("loft");
                                                    }
                                                    if ribbon_tool_btn(ui, &theme, StudioIcon::Sweep, Some(IconAccent::Orange), "Sweep", self.create_tool == Some(CreateTool::Sweep), "Lead a curve along one or two others (Shift+P)").clicked() {
                                                        pending_action = Some("sweep");
                                                    }
                                                    if ribbon_tool_btn(ui, &theme, StudioIcon::FlatSurface, Some(IconAccent::Orange), "Flat", self.create_tool == Some(CreateTool::Flat), "A flat surface inside of closed curves, with holes").clicked() {
                                                        pending_tool = Some(CreateTool::Flat);
                                                    }
                                                    if ribbon_tool_btn(ui, &theme, StudioIcon::CoonsSquare, Some(IconAccent::Orange), "Square", self.create_tool == Some(CreateTool::Square), "A surface between four curves").clicked() {
                                                        pending_action = Some("square");
                                                    }
                                                    if ribbon_tool_btn(ui, &theme, StudioIcon::CurveNetwork, Some(IconAccent::Orange), "Network", self.create_tool == Some(CreateTool::Network), "Surface through curves that run in two directions and cross each other").clicked() {
                                                        pending_tool = Some(CreateTool::Network);
                                                    }
                                                });
                                                ribbon_group_divider(ui, &theme);
                                                ribbon_group(ui, &theme, Some("Blend"), "Blend & Fill", &mut open_group, &mut open_x, |ui| {
                                                    if ribbon_tool_btn(ui, &theme, StudioIcon::SurfFillet, Some(IconAccent::Orange), "Fillet", self.create_tool == Some(CreateTool::SurfaceFillet), "Fillet two surfaces and trim them back (G1–G3)").clicked() {
                                                        pending_tool = Some(CreateTool::SurfaceFillet);
                                                    }
                                                    if ribbon_tool_btn(ui, &theme, StudioIcon::FreeBlend, Some(IconAccent::Teal), "Blend", self.create_tool == Some(CreateTool::FreeformBlend), "Blend between two surface edges or curves (G0–G3)").clicked() {
                                                        pending_tool = Some(CreateTool::FreeformBlend);
                                                    }
                                                    if ribbon_tool_btn(ui, &theme, StudioIcon::TubeOffset, Some(IconAccent::Blue), "Tube", self.create_tool == Some(CreateTool::TubeOffset), "Rails at a fixed distance on both sides of a curve on a surface").clicked() {
                                                        pending_tool = Some(CreateTool::TubeOffset);
                                                    }
                                                    if ribbon_tool_btn(ui, &theme, StudioIcon::CornerBlend, Some(IconAccent::Orange), "Corner", self.create_tool == Some(CreateTool::CornerBlend), "Close the corner where three or more fillets meet").clicked() {
                                                        pending_tool = Some(CreateTool::CornerBlend);
                                                    }
                                                    if ribbon_tool_btn(ui, &theme, StudioIcon::EnergyPatch, Some(IconAccent::Orange), "Energy", self.create_tool == Some(CreateTool::EnergyPatch), "Energy Patch: the smoothest surface inside of three or more edges (G0–G3)").clicked() {
                                                        pending_tool = Some(CreateTool::EnergyPatch);
                                                    }
                                                });
                                                ribbon_group_divider(ui, &theme);
                                                ribbon_group(ui, &theme, Some("Reshape"), "Reshape", &mut open_group, &mut open_x, |ui| {
                                                    if ribbon_tool_btn(ui, &theme, StudioIcon::SurfaceCurve, Some(IconAccent::Blue), "Curves", self.create_tool == Some(CreateTool::SurfaceCurves), "Curves from surfaces: lines on them, where two cross, or a curve put onto one").clicked() {
                                                        pending_tool = Some(CreateTool::SurfaceCurves);
                                                    }
                                                    if ribbon_tool_btn(ui, &theme, StudioIcon::SurfaceTrim, Some(IconAccent::Teal), "Trim", self.create_tool == Some(CreateTool::TrimSurface), "Cut a piece off a surface where curves or other surfaces cross it").clicked() {
                                                        pending_tool = Some(CreateTool::TrimSurface);
                                                    }
                                                    if ribbon_tool_btn(ui, &theme, StudioIcon::SurfaceSplit, Some(IconAccent::Teal), "Split", self.create_tool == Some(CreateTool::DivideSurface), "Split a surface along U or V, or give it more control points there").clicked() {
                                                        pending_tool = Some(CreateTool::DivideSurface);
                                                    }
                                                    if ribbon_tool_btn(ui, &theme, StudioIcon::SurfaceExtend, Some(IconAccent::Orange), "Extend", self.create_tool == Some(CreateTool::ExtendSurface), "Make a surface longer at an edge: straight, as an arc, or on in its own shape").clicked() {
                                                        pending_tool = Some(CreateTool::ExtendSurface);
                                                    }
                                                    if ribbon_tool_btn(ui, &theme, StudioIcon::SurfaceRebuild, Some(IconAccent::Blue), "Rebuild", self.create_tool == Some(CreateTool::RebuildSurface), "New control points for a surface: degree and spans as you choose").clicked() {
                                                        pending_tool = Some(CreateTool::RebuildSurface);
                                                    }
                                                    if ribbon_tool_btn(ui, &theme, StudioIcon::SurfaceOffset, Some(IconAccent::Blue), "Offset", self.create_tool == Some(CreateTool::OffsetSurface), "The same surface at an even distance").clicked() {
                                                        pending_tool = Some(CreateTool::OffsetSurface);
                                                    }
                                                    if ribbon_tool_btn(ui, &theme, StudioIcon::Thicken, Some(IconAccent::Orange), "Thicken", self.create_tool == Some(CreateTool::Thicken), "Give a surface a thickness").clicked() {
                                                        pending_tool = Some(CreateTool::Thicken);
                                                    }
                                                });
                                                ribbon_group_divider(ui, &theme);
                                                ribbon_group(ui, &theme, Some("ClassA"), "Class-A", &mut open_group, &mut open_x, |ui| {
                                                    if ribbon_tool_btn(ui, &theme, StudioIcon::SurfaceMatch, Some(IconAccent::Teal), "Match", self.create_tool == Some(CreateTool::Match), "Let an edge of a surface run smoothly into another one (G0–G3)").clicked() {
                                                        pending_tool = Some(CreateTool::Match);
                                                    }
                                                    if ribbon_tool_btn(ui, &theme, StudioIcon::SurfaceFair, Some(IconAccent::Green), "Smooth", self.create_tool == Some(CreateTool::Smooth), "Take the waves out of a surface or a curve, and hold its edges").clicked() {
                                                        pending_tool = Some(CreateTool::Smooth);
                                                    }
                                                    if ribbon_tool_btn(ui, &theme, StudioIcon::SurfaceSymmetry, Some(IconAccent::Blue), "Symmetry", self.create_tool == Some(CreateTool::Symmetry), "Let a surface run smoothly into its mirror image (G0–G3)").clicked() {
                                                        pending_tool = Some(CreateTool::Symmetry);
                                                    }
                                                });
                                                ribbon_group_divider(ui, &theme);
                                                ribbon_group(ui, &theme, Some("Analyze"), "Analyze", &mut open_group, &mut open_x, |ui| {
                                                    if ribbon_tool_btn(ui, &theme, StudioIcon::Evaluate, Some(IconAccent::Green), "Evaluate", self.create_tool == Some(CreateTool::Evaluate), "Measure continuity, deviation, curvature combs, radius, draft and highlight lines").clicked() {
                                                        pending_tool = Some(CreateTool::Evaluate);
                                                    }
                                                    if ribbon_tool_btn(ui, &theme, StudioIcon::ContinuityCheck, Some(IconAccent::Green), "Continuity", self.eng.evaluate.result.as_ref().is_some_and(|r| r.1.kind == crate::analysis::evaluate::Measurement::Continuity), "How smoothly the selected surfaces and curves meet, kept up to date").clicked() {
                                                        pending_action = Some("class_a_analyze");
                                                    }
                                                    if ribbon_tool_btn(ui, &theme, StudioIcon::ZebraStripes, Some(IconAccent::Violet), "Zebra", self.shader_mode == 1, "Stripes that mirror in the surfaces and show how they run into each other").clicked() {
                                                        self.shader_mode = if self.shader_mode == 1 { 0 } else { 1 };
                                                    }
                                                });
                                            }
                                            RibbonTab::Inspect => {
                                                ribbon_group(ui, &theme, None, "Inspect", &mut open_group, &mut open_x, |ui| {
                                                    if ribbon_tool_btn(ui, &theme, StudioIcon::Evaluate, Some(IconAccent::Green), "Evaluate", self.create_tool == Some(CreateTool::Evaluate), "Measure continuity, deviation, curvature combs, radius, draft and highlight lines").clicked() {
                                                        pending_tool = Some(CreateTool::Evaluate);
                                                    }
                                                    if ribbon_tool_btn(ui, &theme, StudioIcon::MassProps, Some(IconAccent::Green), "Volume", false, "Volume, mass and centre of a closed object").clicked() {
                                                        pending_wb_op = Some("insp_mass");
                                                    }
                                                    if ribbon_tool_btn(ui, &theme, StudioIcon::MeasureDist, Some(IconAccent::Teal), "Distance", false, "The shortest way between two selected objects").clicked() {
                                                        pending_wb_op = Some("insp_dist");
                                                    }
                                                    if ribbon_tool_btn(ui, &theme, StudioIcon::Isophotes, Some(IconAccent::Blue), "Isophotes", self.shader_mode == 12, "Lines of the same brightness: their kinks show where surfaces meet badly").clicked() {
                                                        pending_action = Some("sh_12");
                                                    }
                                                    if ribbon_tool_btn(ui, &theme, StudioIcon::CurvatureComb, Some(IconAccent::Teal), "Combs", self.show_combs, "Curvature combs on and off").clicked() {
                                                        pending_action = Some("toggle_combs");
                                                    }
                                                    if ribbon_tool_btn(ui, &theme, StudioIcon::IsoGrid, Some(IconAccent::Gold), "Iso-Grid", self.eng.class_a.show_iso_grid, "Lines along U and V on and off").clicked() {
                                                        pending_action = Some("toggle_iso_grid");
                                                    }
                                                    if ribbon_tool_btn(ui, &theme, StudioIcon::DraftMap, Some(IconAccent::Green), "Draft Map", self.shader_mode == 11, "Colors what leans enough to leave a mould upwards").clicked() {
                                                        pending_action = Some("sh_11");
                                                    }
                                                    if ribbon_tool_btn(ui, &theme, StudioIcon::RepColors, Some(IconAccent::Violet), "Kinds", self.shader_mode == 6, "Colors objects by their kind: curve, surface or mesh (T)").clicked() {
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

    /// Executes quick actions directly triggered from Engineering Workbench Ribbon tabs.
    pub(crate) fn exec_workbench_ribbon_op(&mut self, op: &str) {
        let target = self
            .active_target_body_id()
            .and_then(|id| self.doc.body(id));
        let pair = match self.selected_ids[..] {
            [a, b, ..] => self.doc.body(a).zip(self.doc.body(b)),
            _ => None,
        };
        let inspect = &mut self.eng.inspect;
        let found = match (op, target, pair) {
            ("insp_mass", Some(b), _) => inspect.measure_volume(b),
            ("insp_dist", _, Some((a, b))) => inspect.measure_distance(a, b),
            ("insp_dist", ..) => Err("Select two objects (Shift+Click)".into()),
            _ => Err("Select an object first".into()),
        };
        if let Err(e) = found {
            self.set_toast(e, true);
        }
    }
}
