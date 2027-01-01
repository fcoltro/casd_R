//! The ribbon and its menus.

use eframe::egui::{
    self, Align2, Color32, CornerRadius, CursorIcon, Frame, Margin, Pos2, Rect, RichText, Sense,
    Stroke, Vec2,
};

use crate::app::options::CreateTool;
use crate::app::state::StudioApp;
use crate::app::workbench::ActiveWorkbench;
use crate::ui::icons::studio::{IconAccent, StudioIcon, paint_studio_icon};
use crate::ui::ribbon::tabs::{
    APP_BAR_H, RIBBON_H, RibbonTab, TOP_CHROME_H, dropdown_cmd_row, ribbon_group,
    ribbon_group_divider, ribbon_tool_btn, workbench_icon, workbench_short,
};
use crate::ui::theme::{StudioTheme, ThemeMode, hairline};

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
                            .on_hover_text(format!("Switch Workspace ({})", wb.title()))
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
                                                    if ribbon_tool_btn(ui, &theme, StudioIcon::Extrude, Some(IconAccent::Blue), "Extrude", false, "Extrude curves into a surface, straight or with a draft angle, with or without ends (E)").clicked() {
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
                                                ribbon_group(ui, &theme, Some("Blend"), "Blend & Fill", &mut open_group, &mut open_x, |ui| {
                                                    if ribbon_tool_btn(ui, &theme, StudioIcon::SurfFillet, Some(IconAccent::Orange), "Fillet", self.create_tool == Some(CreateTool::SurfaceFillet), "Fillet two surfaces and trim them back (G1–G3)").clicked() {
                                                        pending_tool = Some(CreateTool::SurfaceFillet);
                                                    }
                                                    if ribbon_tool_btn(ui, &theme, StudioIcon::FreeBlend, Some(IconAccent::Teal), "Blend", self.create_tool == Some(CreateTool::FreeformBlend), "Blend between two surface edges or curves (G0–G3)").clicked() {
                                                        pending_tool = Some(CreateTool::FreeformBlend);
                                                    }
                                                    if ribbon_tool_btn(ui, &theme, StudioIcon::TubeOffset, Some(IconAccent::Blue), "Tube Off.", self.create_tool == Some(CreateTool::TubeOffset), "Rails at a fixed distance on both sides of a curve on a surface").clicked() {
                                                        pending_tool = Some(CreateTool::TubeOffset);
                                                    }
                                                    if ribbon_tool_btn(ui, &theme, StudioIcon::CornerBlend, Some(IconAccent::Orange), "Corner", self.create_tool == Some(CreateTool::CornerBlend), "Close the corner where three or more fillets meet").clicked() {
                                                        pending_tool = Some(CreateTool::CornerBlend);
                                                    }
                                                    if ribbon_tool_btn(ui, &theme, StudioIcon::FillSurface, Some(IconAccent::Green), "Fill", self.create_tool == Some(CreateTool::FillSurface), "Close an opening bounded by surfaces or curves").clicked() {
                                                        pending_tool = Some(CreateTool::FillSurface);
                                                    }
                                                });
                                                ribbon_group_divider(ui, &theme);
                                                ribbon_group(ui, &theme, Some("ClassA"), "Class-A", &mut open_group, &mut open_x, |ui| {
                                                    if ribbon_tool_btn(ui, &theme, StudioIcon::ClassA, Some(IconAccent::Orange), "Class-A", self.create_tool == Some(CreateTool::ClassA), "Class-A G3 Fender Surface Pair").clicked() {
                                                        pending_tool = Some(CreateTool::ClassA);
                                                    }
                                                    if ribbon_tool_btn(ui, &theme, StudioIcon::SurfaceMatch, Some(IconAccent::Teal), "Match", false, "Match Selected Class-A / NURBS Surface Seam (G0–G3)").clicked() {
                                                        pending_action = Some("class_a_match");
                                                    }
                                                    if ribbon_tool_btn(ui, &theme, StudioIcon::SurfaceFair, Some(IconAccent::Green), "Fair", false, "Variational Thin-Plate Energy Fairing (Locks G2 Boundaries)").clicked() {
                                                        pending_action = Some("class_a_fair");
                                                    }
                                                    if ribbon_tool_btn(ui, &theme, StudioIcon::Thicken, Some(IconAccent::Orange), "Thicken", self.create_tool == Some(CreateTool::Thicken), "Give a surface a thickness").clicked() {
                                                        pending_tool = Some(CreateTool::Thicken);
                                                    }
                                                });
                                                ribbon_group_divider(ui, &theme);
                                                ribbon_group(ui, &theme, Some("Analyze"), "Analyze", &mut open_group, &mut open_x, |ui| {
                                                    if ribbon_tool_btn(ui, &theme, StudioIcon::Evaluate, Some(IconAccent::Green), "Evaluate", self.create_tool == Some(CreateTool::Evaluate), "Measure continuity, deviation, curvature combs, radius, draft and highlight lines").clicked() {
                                                        pending_tool = Some(CreateTool::Evaluate);
                                                    }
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
                                            RibbonTab::Inspect => {
                                                ribbon_group(ui, &theme, None, "Inspection & Remesh", &mut open_group, &mut open_x, |ui| {
                                                    if ribbon_tool_btn(ui, &theme, StudioIcon::Evaluate, Some(IconAccent::Green), "Evaluate", self.create_tool == Some(CreateTool::Evaluate), "Measure continuity, deviation, curvature combs, radius, draft and highlight lines").clicked() {
                                                        pending_tool = Some(CreateTool::Evaluate);
                                                    }
                                                    if ribbon_tool_btn(ui, &theme, StudioIcon::MassProps, Some(IconAccent::Green), "Mass Props", false, "Compute Exact Volume, Area, Centroid & Inertia").clicked() {
                                                        pending_wb_op = Some("insp_mass");
                                                    }
                                                    if ribbon_tool_btn(ui, &theme, StudioIcon::MeasureDist, Some(IconAccent::Teal), "Distance", false, "Compute Exact BVH Shortest Distance").clicked() {
                                                        pending_wb_op = Some("insp_dist");
                                                    }
                                                    if ribbon_tool_btn(ui, &theme, StudioIcon::DraftMap, Some(IconAccent::Green), "Draft Map", self.shader_mode == 11, "Toggle the draft angle map (+Z Pull)").clicked() {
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
        let x = self
            .ribbon_dropdown_x
            .clamp(screen.left() + 8.0, (screen.right() - 252.0).max(8.0));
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
                            ui.label(
                                RichText::new("SWITCH WORKSPACE")
                                    .size(9.4)
                                    .strong()
                                    .color(theme.muted),
                            );
                            hairline(ui, theme);
                            for wb in ActiveWorkbench::ALL {
                                let active = self.eng.workbench == wb;
                                let w = ui.available_width();
                                let (r, resp) =
                                    ui.allocate_exact_size(Vec2::new(w, 30.0), Sense::click());
                                let bg = if active {
                                    Color32::from_rgba_unmultiplied(
                                        wb.accent().r(),
                                        wb.accent().g(),
                                        wb.accent().b(),
                                        34,
                                    )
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
                                    Rect::from_min_size(
                                        Pos2::new(r.left() + 6.0, r.top() + 5.0),
                                        Vec2::splat(20.0),
                                    ),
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
                                    if active {
                                        theme.readable_accent(wb.accent())
                                    } else {
                                        theme.text
                                    },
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
                        "Curves" => {
                            for (icon, label, action, _) in CURVE_TOOLS {
                                if dropdown_cmd_row(ui, theme, *icon, label, "") {
                                    *pending_action = Some(action);
                                }
                            }
                        }
                        "Create" => {
                            if dropdown_cmd_row(
                                ui,
                                theme,
                                StudioIcon::Extrude,
                                "Extrude Curve",
                                "E",
                            ) {
                                *pending_action = Some("extrude_curve");
                            }
                            if dropdown_cmd_row(ui, theme, StudioIcon::Revolve, "Revolve Curve", "")
                            {
                                *pending_action = Some("revolve_curve");
                            }
                            if dropdown_cmd_row(
                                ui,
                                theme,
                                StudioIcon::Sweep,
                                "1/2-Rail Sweep",
                                "⇧P",
                            ) {
                                *pending_action = Some("sweep");
                            }
                            hairline(ui, theme);
                            if dropdown_cmd_row(ui, theme, StudioIcon::Box, "Box", "") {
                                *pending_tool = Some(CreateTool::Box);
                            }
                            if dropdown_cmd_row(ui, theme, StudioIcon::Cylinder, "Cylinder", "") {
                                *pending_tool = Some(CreateTool::Cylinder);
                            }
                            if dropdown_cmd_row(ui, theme, StudioIcon::Sphere, "Sphere", "") {
                                *pending_tool = Some(CreateTool::Sphere);
                            }
                        }
                        "Modify" => {
                            if dropdown_cmd_row(ui, theme, StudioIcon::CurveTrim, "Trim Curve", "")
                            {
                                *pending_tool = Some(CreateTool::TrimCurve);
                            }
                            if dropdown_cmd_row(
                                ui,
                                theme,
                                StudioIcon::CurveExtend,
                                "Extend Curve",
                                "",
                            ) {
                                *pending_tool = Some(CreateTool::ExtendCurve);
                            }
                            if dropdown_cmd_row(ui, theme, StudioIcon::Fillet, "Round Corners", "")
                            {
                                *pending_tool = Some(CreateTool::RoundCurves);
                            }
                            if dropdown_cmd_row(
                                ui,
                                theme,
                                StudioIcon::CurveOffset,
                                "Offset Curve",
                                "",
                            ) {
                                *pending_action = Some("offset_curve");
                            }
                            if dropdown_cmd_row(ui, theme, StudioIcon::Spline, "Join Curves", "") {
                                *pending_action = Some("join_curves");
                            }
                            if dropdown_cmd_row(ui, theme, StudioIcon::Spline, "Split Curve", "") {
                                *pending_action = Some("split_curve");
                            }
                            if dropdown_cmd_row(
                                ui,
                                theme,
                                StudioIcon::G2Fillet,
                                "Bridge Two Curves",
                                "",
                            ) {
                                *pending_action = Some("bridge_curves");
                            }
                        }
                        "Arrange" => {
                            if dropdown_cmd_row(
                                ui,
                                theme,
                                StudioIcon::Move,
                                "Move / Drag CV Live",
                                "G",
                            ) {
                                *pending_action = Some("move");
                            }
                            if dropdown_cmd_row(
                                ui,
                                theme,
                                StudioIcon::Rotate,
                                "Rotate Selected",
                                "R",
                            ) {
                                *pending_action = Some("rotate");
                            }
                            if dropdown_cmd_row(ui, theme, StudioIcon::Scale, "Scale Selected", "S")
                            {
                                *pending_action = Some("scale");
                            }
                            hairline(ui, theme);
                            if dropdown_cmd_row(
                                ui,
                                theme,
                                StudioIcon::Mirror,
                                "Mirror Across Plane",
                                "Alt+X",
                            ) {
                                *pending_tool = Some(CreateTool::Mirror);
                            }
                            if dropdown_cmd_row(
                                ui,
                                theme,
                                StudioIcon::Array,
                                "Rectangular / Radial Array",
                                "",
                            ) {
                                *pending_tool = Some(CreateTool::Array);
                            }
                            if dropdown_cmd_row(
                                ui,
                                theme,
                                StudioIcon::Spline,
                                "Curve Path Array",
                                "",
                            ) {
                                *pending_action = Some("array_curve");
                            }
                        }
                        "Surface" => {
                            if dropdown_cmd_row(
                                ui,
                                theme,
                                StudioIcon::Loft,
                                "NURBS Loft Surface",
                                "L",
                            ) {
                                *pending_action = Some("loft");
                            }
                            if dropdown_cmd_row(
                                ui,
                                theme,
                                StudioIcon::Sweep,
                                "1/2-Rail Sweep Surface",
                                "⇧P",
                            ) {
                                *pending_action = Some("sweep");
                            }
                            if dropdown_cmd_row(
                                ui,
                                theme,
                                StudioIcon::CoonsSquare,
                                "4-Sided Coons Square Patch",
                                "",
                            ) {
                                *pending_action = Some("square");
                            }
                            if dropdown_cmd_row(
                                ui,
                                theme,
                                StudioIcon::Xnurbs,
                                "xNURBS Multi-Sided (3–6)",
                                "",
                            ) {
                                *pending_tool = Some(CreateTool::Xnurbs);
                            }
                            if dropdown_cmd_row(
                                ui,
                                theme,
                                StudioIcon::Spline,
                                "Bridge Two Curves (G1)",
                                "",
                            ) {
                                *pending_action = Some("bridge_curves");
                            }
                        }
                        "Blend" => {
                            if dropdown_cmd_row(
                                ui,
                                theme,
                                StudioIcon::SurfFillet,
                                "Fillet Two Surfaces (G1–G3)",
                                "B",
                            ) {
                                *pending_tool = Some(CreateTool::SurfaceFillet);
                            }
                            if dropdown_cmd_row(
                                ui,
                                theme,
                                StudioIcon::FreeBlend,
                                "Freeform Blend (G0–G3)",
                                "",
                            ) {
                                *pending_tool = Some(CreateTool::FreeformBlend);
                            }
                            if dropdown_cmd_row(
                                ui,
                                theme,
                                StudioIcon::TubeOffset,
                                "Tubular Offset Rails",
                                "",
                            ) {
                                *pending_tool = Some(CreateTool::TubeOffset);
                            }
                            if dropdown_cmd_row(
                                ui,
                                theme,
                                StudioIcon::CornerBlend,
                                "Corner Blend",
                                "",
                            ) {
                                *pending_tool = Some(CreateTool::CornerBlend);
                            }
                            if dropdown_cmd_row(
                                ui,
                                theme,
                                StudioIcon::FillSurface,
                                "Fill Surface",
                                "",
                            ) {
                                *pending_tool = Some(CreateTool::FillSurface);
                            }
                        }
                        "ClassA" => {
                            if dropdown_cmd_row(
                                ui,
                                theme,
                                StudioIcon::ClassA,
                                "Class-A G3 Fender Pair",
                                "",
                            ) {
                                *pending_tool = Some(CreateTool::ClassA);
                            }
                            if dropdown_cmd_row(
                                ui,
                                theme,
                                StudioIcon::Thicken,
                                "Thicken Surface",
                                "",
                            ) {
                                *pending_tool = Some(CreateTool::Thicken);
                            }
                        }
                        "Analyze" => {
                            if dropdown_cmd_row(
                                ui,
                                theme,
                                StudioIcon::Evaluate,
                                "Evaluate Curves & Surfaces…",
                                "",
                            ) {
                                *pending_tool = Some(CreateTool::Evaluate);
                            }
                            if dropdown_cmd_row(
                                ui,
                                theme,
                                StudioIcon::ContinuityCheck,
                                "Class-A Seam Continuity Check (G0–G3)",
                                "",
                            ) {
                                *pending_action = Some("class_a_analyze");
                            }
                            if dropdown_cmd_row(
                                ui,
                                theme,
                                StudioIcon::CurvatureComb,
                                "Toggle 3D Curvature Combs",
                                "",
                            ) {
                                *pending_action = Some("toggle_combs");
                            }
                            if dropdown_cmd_row(
                                ui,
                                theme,
                                StudioIcon::IsoGrid,
                                "Toggle Parametric U/V Iso-Grid",
                                "",
                            ) {
                                *pending_action = Some("toggle_iso_grid");
                            }
                            if dropdown_cmd_row(
                                ui,
                                theme,
                                StudioIcon::ZebraStripes,
                                "Zebra Reflection Stripes",
                                "",
                            ) {
                                *pending_action = Some("sh_1");
                            }
                            if dropdown_cmd_row(
                                ui,
                                theme,
                                StudioIcon::Isophotes,
                                "Isophote Reflection Contours",
                                "",
                            ) {
                                *pending_action = Some("sh_12");
                            }
                            if dropdown_cmd_row(
                                ui,
                                theme,
                                StudioIcon::FlatDisplay,
                                "Gaussian Curvature K",
                                "",
                            ) {
                                *pending_action = Some("sh_3");
                            }
                            if dropdown_cmd_row(
                                ui,
                                theme,
                                StudioIcon::FlatDisplay,
                                "Mean Curvature H",
                                "",
                            ) {
                                *pending_action = Some("sh_9");
                            }
                            if dropdown_cmd_row(
                                ui,
                                theme,
                                StudioIcon::FlatDisplay,
                                "Max Principal Curvature κ",
                                "",
                            ) {
                                *pending_action = Some("sh_10");
                            }
                            if dropdown_cmd_row(
                                ui,
                                theme,
                                StudioIcon::DraftMap,
                                "Draft Angle (+Z)",
                                "",
                            ) {
                                *pending_action = Some("sh_11");
                            }
                            if dropdown_cmd_row(
                                ui,
                                theme,
                                StudioIcon::RepColors,
                                "Geometry Rep Colors (T)",
                                "T",
                            ) {
                                *pending_action = Some("toggle_rep");
                            }
                            if dropdown_cmd_row(
                                ui,
                                theme,
                                StudioIcon::FlatDisplay,
                                "Reset Studio Shading",
                                "",
                            ) {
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
    pub(crate) fn exec_workbench_ribbon_op(&mut self, op: &str) {
        let target = self
            .active_target_body_id()
            .and_then(|id| self.doc.bodies.iter().find(|b| b.id == id).cloned());
        match op {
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
                        self.doc
                            .bodies
                            .iter()
                            .find(|x| x.id == self.selected_ids[0])
                            .cloned(),
                        self.doc
                            .bodies
                            .iter()
                            .find(|x| x.id == self.selected_ids[1])
                            .cloned(),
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
}
