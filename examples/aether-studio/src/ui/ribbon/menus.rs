//! The menus that open from the ribbon.

use eframe::egui::{self, Pos2};

use crate::app::options::CreateTool;
use crate::app::state::StudioApp;
use crate::ui::icons::studio::StudioIcon;
use crate::ui::ribbon::bar::CURVE_TOOLS;
use crate::ui::ribbon::tabs::{TOP_CHROME_H, dropdown_cmd_row};
use crate::ui::theme::{StudioTheme, hairline};

impl StudioApp {
    pub(crate) fn show_ribbon_dropdown(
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

        let area_resp = egui::Area::new(egui::Id::unique("aether_sc_ribbon_dropdown"))
            .fixed_pos(Pos2::new(x, screen.top() + TOP_CHROME_H + 2.0))
            .order(egui::Order::Foreground)
            .show(ctx, |ui| {
                theme.panel_frame(6).show(ui, |ui| {
                    ui.set_width(244.0);
                    match group {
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
                            if dropdown_cmd_row(ui, theme, StudioIcon::Sweep, "Sweep", "Shift+P") {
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
                            if dropdown_cmd_row(ui, theme, StudioIcon::Move, "Move", "G") {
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
                                "Pattern in Rows or a Circle",
                                "",
                            ) {
                                *pending_tool = Some(CreateTool::Array);
                            }
                            if dropdown_cmd_row(
                                ui,
                                theme,
                                StudioIcon::Spline,
                                "Pattern Along a Curve",
                                "",
                            ) {
                                *pending_action = Some("array_curve");
                            }
                        }
                        "Surface" => {
                            if dropdown_cmd_row(ui, theme, StudioIcon::Loft, "Loft", "L") {
                                *pending_action = Some("loft");
                            }
                            if dropdown_cmd_row(ui, theme, StudioIcon::Sweep, "Sweep", "Shift+P") {
                                *pending_action = Some("sweep");
                            }
                            if dropdown_cmd_row(
                                ui,
                                theme,
                                StudioIcon::CoonsSquare,
                                "Patch Between Four Curves",
                                "",
                            ) {
                                *pending_action = Some("square");
                            }
                            if dropdown_cmd_row(
                                ui,
                                theme,
                                StudioIcon::CurveNetwork,
                                "Surface Through a Curve Network",
                                "",
                            ) {
                                *pending_tool = Some(CreateTool::Network);
                            }
                            if dropdown_cmd_row(
                                ui,
                                theme,
                                StudioIcon::Spline,
                                "Bridge Two Curves",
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
                                "Tube Offset",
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
                                StudioIcon::EnergyPatch,
                                "Energy Patch (3 or More Edges)",
                                "",
                            ) {
                                *pending_tool = Some(CreateTool::EnergyPatch);
                            }
                        }
                        "Reshape" => {
                            if dropdown_cmd_row(
                                ui,
                                theme,
                                StudioIcon::SurfaceTrim,
                                "Trim Surface",
                                "",
                            ) {
                                *pending_tool = Some(CreateTool::TrimSurface);
                            }
                            if dropdown_cmd_row(
                                ui,
                                theme,
                                StudioIcon::SurfaceExtend,
                                "Extend Surface",
                                "",
                            ) {
                                *pending_tool = Some(CreateTool::ExtendSurface);
                            }
                            if dropdown_cmd_row(
                                ui,
                                theme,
                                StudioIcon::SurfaceRebuild,
                                "Rebuild Surface",
                                "",
                            ) {
                                *pending_tool = Some(CreateTool::RebuildSurface);
                            }
                            if dropdown_cmd_row(
                                ui,
                                theme,
                                StudioIcon::FlatSurface,
                                "Flat Surface",
                                "",
                            ) {
                                *pending_action = Some("tool_flat");
                            }
                            if dropdown_cmd_row(
                                ui,
                                theme,
                                StudioIcon::SurfaceCurve,
                                "Curves from Surfaces",
                                "",
                            ) {
                                *pending_action = Some("tool_surface_curves");
                            }
                            if dropdown_cmd_row(
                                ui,
                                theme,
                                StudioIcon::SurfaceSplit,
                                "Split Surface",
                                "",
                            ) {
                                *pending_action = Some("tool_split_surface");
                            }
                            if dropdown_cmd_row(
                                ui,
                                theme,
                                StudioIcon::SurfaceRebuild,
                                "Add Control Points at a Place",
                                "",
                            ) {
                                *pending_action = Some("tool_add_points");
                            }
                            if dropdown_cmd_row(
                                ui,
                                theme,
                                StudioIcon::SurfaceTrim,
                                "Take Trims Off",
                                "",
                            ) {
                                *pending_action = Some("untrim");
                            }
                            if dropdown_cmd_row(
                                ui,
                                theme,
                                StudioIcon::FlatSurface,
                                "Turn Over (Front and Back)",
                                "",
                            ) {
                                *pending_action = Some("flip_surface");
                            }
                            if dropdown_cmd_row(
                                ui,
                                theme,
                                StudioIcon::SurfaceOffset,
                                "Offset Surface",
                                "",
                            ) {
                                *pending_tool = Some(CreateTool::OffsetSurface);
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
                        "ClassA" => {
                            if dropdown_cmd_row(
                                ui,
                                theme,
                                StudioIcon::SurfaceMatch,
                                "Match Edges (G0–G3)",
                                "",
                            ) {
                                *pending_action = Some("class_a_match");
                            }
                            if dropdown_cmd_row(ui, theme, StudioIcon::SurfaceFair, "Smooth", "") {
                                *pending_action = Some("class_a_fair");
                            }
                            if dropdown_cmd_row(
                                ui,
                                theme,
                                StudioIcon::SurfaceRebuild,
                                "Rebuild as a Single Span",
                                "",
                            ) {
                                *pending_action = Some("class_a_promote");
                            }
                            if dropdown_cmd_row(
                                ui,
                                theme,
                                StudioIcon::ClassA,
                                "Example: Two Matched Surfaces",
                                "",
                            ) {
                                *pending_tool = Some(CreateTool::ClassA);
                            }
                            if dropdown_cmd_row(
                                ui,
                                theme,
                                StudioIcon::SurfaceSymmetry,
                                "Align to Symmetry Plane (G0–G3)",
                                "",
                            ) {
                                *pending_tool = Some(CreateTool::Symmetry);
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
                                "Gaussian Curvature",
                                "",
                            ) {
                                *pending_action = Some("sh_3");
                            }
                            if dropdown_cmd_row(
                                ui,
                                theme,
                                StudioIcon::FlatDisplay,
                                "Mean Curvature",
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
}
