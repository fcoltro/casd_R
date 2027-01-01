//! The palette to search for commands.

use eframe::egui::{self, Align2, Color32, CornerRadius, Margin, RichText, Stroke, Vec2};

use crate::app::state::StudioApp;
use crate::ui::icons::simple::{CadIcon, icon_button};
use crate::ui::ribbon::tabs::TOP_CHROME_H;
use crate::ui::theme::{ThemeMode, hairline, kbd_badge, soft_button};

struct PaletteCmd {
    cat: &'static str,
    name: &'static str,
    kbd: &'static str,
    action: &'static str,
}

const PALETTE_CMDS: &[PaletteCmd] = &[
    PaletteCmd {
        cat: "Transform",
        name: "Move / Drag Selected or CV (Modal)",
        kbd: "G",
        action: "move",
    },
    PaletteCmd {
        cat: "Transform",
        name: "Rotate Selected (Modal)",
        kbd: "R",
        action: "rotate",
    },
    PaletteCmd {
        cat: "Transform",
        name: "Scale Selected (Modal)",
        kbd: "S",
        action: "scale",
    },
    PaletteCmd {
        cat: "Transform",
        name: "Mirror Across Symmetry Plane",
        kbd: "Alt+X",
        action: "tool_mirror",
    },
    PaletteCmd {
        cat: "Transform",
        name: "Rectangular / Radial Array",
        kbd: "",
        action: "tool_array",
    },
    PaletteCmd {
        cat: "Transform",
        name: "Curve Path Array (Body + Curve)",
        kbd: "",
        action: "array_curve",
    },
    PaletteCmd {
        cat: "Transform",
        name: "Apply Live Shape",
        kbd: "",
        action: "apply_shape",
    },
    PaletteCmd {
        cat: "Transform",
        name: "Duplicate Selected",
        kbd: "⇧D",
        action: "duplicate",
    },
    PaletteCmd {
        cat: "Select",
        name: "Select All Visible Bodies",
        kbd: "Ctrl+A",
        action: "select_all",
    },
    PaletteCmd {
        cat: "File",
        name: "Close Active Document Tab",
        kbd: "Ctrl+W",
        action: "close_tab",
    },
    PaletteCmd {
        cat: "Curves",
        name: "Draw Spline",
        kbd: "",
        action: "tool_spline",
    },
    PaletteCmd {
        cat: "Curves",
        name: "Draw Circle",
        kbd: "",
        action: "tool_circle",
    },
    PaletteCmd {
        cat: "Curves",
        name: "Draw Slot",
        kbd: "",
        action: "tool_slot",
    },
    PaletteCmd {
        cat: "Curves",
        name: "Draw Line",
        kbd: "",
        action: "tool_line",
    },
    PaletteCmd {
        cat: "Curves",
        name: "Draw Polyline",
        kbd: "",
        action: "tool_polyline",
    },
    PaletteCmd {
        cat: "Curves",
        name: "Draw Rectangle",
        kbd: "",
        action: "tool_rect",
    },
    PaletteCmd {
        cat: "Curves",
        name: "Draw Polygon (Number of Sides)",
        kbd: "",
        action: "tool_polygon",
    },
    PaletteCmd {
        cat: "Curves",
        name: "Draw Arc",
        kbd: "",
        action: "tool_arc",
    },
    PaletteCmd {
        cat: "Curves",
        name: "Draw Ellipse",
        kbd: "",
        action: "tool_ellipse",
    },
    PaletteCmd {
        cat: "Curves",
        name: "Draw Helix",
        kbd: "",
        action: "tool_helix",
    },
    PaletteCmd {
        cat: "Curves",
        name: "Extrude Curve",
        kbd: "E",
        action: "extrude_curve",
    },
    PaletteCmd {
        cat: "Curves",
        name: "Revolve Curve",
        kbd: "",
        action: "revolve_curve",
    },
    PaletteCmd {
        cat: "Curves",
        name: "Trim Curve",
        kbd: "",
        action: "tool_trim",
    },
    PaletteCmd {
        cat: "Curves",
        name: "Extend Curve",
        kbd: "",
        action: "tool_extend",
    },
    PaletteCmd {
        cat: "Curves",
        name: "Round Corners of Curves",
        kbd: "",
        action: "tool_round",
    },
    PaletteCmd {
        cat: "Curves",
        name: "Pipe Along Curve",
        kbd: "P",
        action: "pipe",
    },
    PaletteCmd {
        cat: "Curves",
        name: "Offset 3D Curve In-Plane",
        kbd: "O",
        action: "offset_curve",
    },
    PaletteCmd {
        cat: "Curves",
        name: "Bridge Two Curves (G1 Smooth)",
        kbd: "",
        action: "bridge_curves",
    },
    PaletteCmd {
        cat: "Curves",
        name: "Split Selected Curve at Midpoint",
        kbd: "",
        action: "split_curve",
    },
    PaletteCmd {
        cat: "Curves",
        name: "Join Touching Curves -> Single Curve",
        kbd: "",
        action: "join_curves",
    },
    PaletteCmd {
        cat: "Curves",
        name: "Flip / Reverse Curve Direction",
        kbd: "",
        action: "flip_curve",
    },
    PaletteCmd {
        cat: "Curves",
        name: "Extract Edge as Curve",
        kbd: "",
        action: "extract_edge_curve",
    },
    PaletteCmd {
        cat: "Surfacing",
        name: "Loft Curves -> NURBS Surface",
        kbd: "L",
        action: "loft",
    },
    PaletteCmd {
        cat: "Surfacing",
        name: "Sweep (1-Rail Bishop RMF / 2-Rail)",
        kbd: "⇧P",
        action: "sweep",
    },
    PaletteCmd {
        cat: "Surfacing",
        name: "Square 4-Sided Coons Patch",
        kbd: "",
        action: "square",
    },
    PaletteCmd {
        cat: "Surfacing",
        name: "xNURBS Multi-Sided G0/G1/G2 Patch (3–6 Curves)",
        kbd: "",
        action: "tool_xnurbs",
    },
    PaletteCmd {
        cat: "Surfacing",
        name: "Thicken Surface",
        kbd: "",
        action: "tool_thicken",
    },
    PaletteCmd {
        cat: "Surfacing",
        name: "Join Selected Surfaces",
        kbd: "",
        action: "join",
    },
    PaletteCmd {
        cat: "Surfacing",
        name: "Take Joined Surfaces Apart",
        kbd: "",
        action: "unjoin",
    },
    PaletteCmd {
        cat: "Plane",
        name: "Align / Reset Temporary Construction Plane",
        kbd: "␣",
        action: "cplane",
    },
    PaletteCmd {
        cat: "Create",
        name: "Create Box",
        kbd: "",
        action: "tool_box",
    },
    PaletteCmd {
        cat: "Create",
        name: "Create Cylinder",
        kbd: "",
        action: "tool_cyl",
    },
    PaletteCmd {
        cat: "Create",
        name: "Create Sphere",
        kbd: "",
        action: "tool_sph",
    },
    PaletteCmd {
        cat: "Create",
        name: "Create Class-A G3 Fender Pair",
        kbd: "",
        action: "tool_class_a",
    },
    PaletteCmd {
        cat: "Assets",
        name: "Save Selected Body to Assets Library",
        kbd: "",
        action: "save_asset",
    },
    PaletteCmd {
        cat: "Select",
        name: "Mode: Control Vertex / CV (Live 3D Drag)",
        kbd: "1",
        action: "mode_cv",
    },
    PaletteCmd {
        cat: "Select",
        name: "Mode: Edges",
        kbd: "2",
        action: "mode_edge",
    },
    PaletteCmd {
        cat: "Select",
        name: "Mode: Faces",
        kbd: "3",
        action: "mode_face",
    },
    PaletteCmd {
        cat: "Select",
        name: "Mode: Whole Object",
        kbd: "4",
        action: "mode_body",
    },
    PaletteCmd {
        cat: "Select",
        name: "Mode: Smart All",
        kbd: "5",
        action: "mode_all",
    },
    PaletteCmd {
        cat: "Outliner",
        name: "Group Selected Bodies",
        kbd: "^G",
        action: "group",
    },
    PaletteCmd {
        cat: "Outliner",
        name: "Ungroup Selected Bodies",
        kbd: "Alt+G",
        action: "ungroup",
    },
    PaletteCmd {
        cat: "Outliner",
        name: "Hide Selected Bodies",
        kbd: "H",
        action: "hide",
    },
    PaletteCmd {
        cat: "Outliner",
        name: "Unhide All Bodies",
        kbd: "Alt+H",
        action: "show_all",
    },
    PaletteCmd {
        cat: "Outliner",
        name: "Isolate Selected Bodies",
        kbd: ".",
        action: "isolate",
    },
    PaletteCmd {
        cat: "Surface",
        name: "Fillet Two Surfaces (Arc / Chordal / G2 / G3)",
        kbd: "B",
        action: "fillet",
    },
    PaletteCmd {
        cat: "Surface",
        name: "Freeform Blend Between Two Edges (G0–G3)",
        kbd: "",
        action: "tool_blend",
    },
    PaletteCmd {
        cat: "Surface",
        name: "Tubular Offset Rails Along a Curve",
        kbd: "",
        action: "tool_tube",
    },
    PaletteCmd {
        cat: "Surface",
        name: "Corner Blend Between Three or More Fillets",
        kbd: "",
        action: "tool_corner",
    },
    PaletteCmd {
        cat: "Surface",
        name: "Fill Surface (Close an Opening)",
        kbd: "",
        action: "tool_fill",
    },
    PaletteCmd {
        cat: "Analysis",
        name: "Evaluate: Continuity, Deviation, Comb, Radius, Draft, Highlights",
        kbd: "",
        action: "tool_evaluate",
    },
    PaletteCmd {
        cat: "Analysis",
        name: "Class-A Seam Continuity Analysis (G0–G3)",
        kbd: "",
        action: "class_a_analyze",
    },
    PaletteCmd {
        cat: "Analysis",
        name: "Class-A Surface Match (Selected Pair)",
        kbd: "",
        action: "class_a_match",
    },
    PaletteCmd {
        cat: "Analysis",
        name: "Class-A Thin-Plate Variational Fairing",
        kbd: "",
        action: "class_a_fair",
    },
    PaletteCmd {
        cat: "Analysis",
        name: "Promote NURBS Surface -> Class-A Bézier",
        kbd: "",
        action: "class_a_promote",
    },
    PaletteCmd {
        cat: "Analysis",
        name: "Shader: Class-A Isophote Contours",
        kbd: "",
        action: "sh_12",
    },
    PaletteCmd {
        cat: "Analysis",
        name: "Toggle Parametric U/V Iso-Curve Grid",
        kbd: "",
        action: "toggle_iso_grid",
    },
    PaletteCmd {
        cat: "Analysis",
        name: "Toggle Auto-Scale 3D Curvature Combs",
        kbd: "",
        action: "toggle_combs",
    },
    PaletteCmd {
        cat: "Analysis",
        name: "Curvature Shader: Gaussian K",
        kbd: "",
        action: "sh_3",
    },
    PaletteCmd {
        cat: "Analysis",
        name: "Curvature Shader: Mean H",
        kbd: "",
        action: "sh_9",
    },
    PaletteCmd {
        cat: "Analysis",
        name: "Curvature Shader: Max Principal κ",
        kbd: "",
        action: "sh_10",
    },
    PaletteCmd {
        cat: "Analysis",
        name: "Draft Angle Analysis (+Z)",
        kbd: "",
        action: "sh_11",
    },
    PaletteCmd {
        cat: "Analysis",
        name: "Shader: Zebra Reflection Stripes",
        kbd: "",
        action: "sh_1",
    },
    PaletteCmd {
        cat: "Analysis",
        name: "Shader: Glossy Ceramic MatCap",
        kbd: "",
        action: "sh_7",
    },
    PaletteCmd {
        cat: "Analysis",
        name: "Shader: Brushed Chrome MatCap",
        kbd: "",
        action: "sh_8",
    },
    PaletteCmd {
        cat: "Analysis",
        name: "Toggle Rep Type Geometry Colors",
        kbd: "T",
        action: "toggle_rep",
    },
    PaletteCmd {
        cat: "Analysis",
        name: "Toggle Triangle Wireframe Overlay",
        kbd: "W",
        action: "toggle_wire",
    },
    PaletteCmd {
        cat: "Analysis",
        name: "Toggle Smooth Tangent Seam Edges",
        kbd: "",
        action: "toggle_tan_edges",
    },
    PaletteCmd {
        cat: "View",
        name: "Toggle Perspective / Orthographic",
        kbd: "",
        action: "toggle_ortho",
    },
    PaletteCmd {
        cat: "View",
        name: "Toggle Light / Dark CAD Theme",
        kbd: "",
        action: "toggle_theme",
    },
    PaletteCmd {
        cat: "View",
        name: "Toggle 3D View Cube / 6-Axis Compass",
        kbd: "",
        action: "toggle_nav_mode",
    },
    PaletteCmd {
        cat: "View",
        name: "Turn Camera Around 180°",
        kbd: "",
        action: "turn_around",
    },
    PaletteCmd {
        cat: "View",
        name: "Frame Scene / Selection",
        kbd: "/",
        action: "frame",
    },
    PaletteCmd {
        cat: "View",
        name: "Save Named Camera View Bookmark",
        kbd: "",
        action: "save_view",
    },
    PaletteCmd {
        cat: "Inspect",
        name: "3D Point-to-Point Measure / Caliper",
        kbd: "M",
        action: "measure",
    },
    PaletteCmd {
        cat: "Select",
        name: "Toggle Box / Marquee Select (L->R Window, R->L Crossing)",
        kbd: "V",
        action: "box_select",
    },
    PaletteCmd {
        cat: "Transform",
        name: "Toggle 3D Object & Grid Snapping",
        kbd: "N",
        action: "snap_toggle",
    },
    PaletteCmd {
        cat: "Transform",
        name: "Cycle 3D Transform Gizmo Mode (All / Move / Rotate / Scale)",
        kbd: "",
        action: "gizmo_cycle",
    },
    PaletteCmd {
        cat: "Transform",
        name: "Open 3D Snap & Gizmo Settings Popover",
        kbd: "",
        action: "open_snap_popover",
    },
    PaletteCmd {
        cat: "File",
        name: "Open Full Project (.aetherproj)",
        kbd: "^O",
        action: "open_project",
    },
    PaletteCmd {
        cat: "File",
        name: "Save Full Project (.aetherproj)",
        kbd: "^S",
        action: "save_project",
    },
    PaletteCmd {
        cat: "File",
        name: "Import ISO STEP AP242 (.step)",
        kbd: "",
        action: "import_step",
    },
    PaletteCmd {
        cat: "File",
        name: "Import IGES 5.3 NURBS (.igs)",
        kbd: "",
        action: "import_iges",
    },
    PaletteCmd {
        cat: "File",
        name: "Import Drawing (.dxf, .svg)",
        kbd: "",
        action: "import_drawing",
    },
    PaletteCmd {
        cat: "File",
        name: "Import Wavefront OBJ (.obj)",
        kbd: "",
        action: "import_obj",
    },
    PaletteCmd {
        cat: "File",
        name: "Import Stanford PLY (.ply)",
        kbd: "",
        action: "import_ply",
    },
    PaletteCmd {
        cat: "File",
        name: "Export ISO STEP AP242 (.step)",
        kbd: "",
        action: "exp_step",
    },
    PaletteCmd {
        cat: "File",
        name: "Export IGES 5.3 NURBS (.igs)",
        kbd: "",
        action: "exp_igs",
    },
    PaletteCmd {
        cat: "File",
        name: "Export 3MF Print Package (.3mf)",
        kbd: "",
        action: "exp_3mf",
    },
    PaletteCmd {
        cat: "File",
        name: "Export 2D Vector Snapshot (.svg)",
        kbd: "",
        action: "exp_svg",
    },
    PaletteCmd {
        cat: "File",
        name: "Export glTF 2.0 (.glb)",
        kbd: "",
        action: "exp_glb",
    },
    PaletteCmd {
        cat: "File",
        name: "Export Binary STL (.stl)",
        kbd: "",
        action: "exp_stl",
    },
    PaletteCmd {
        cat: "File",
        name: "Export Wavefront OBJ (.obj)",
        kbd: "",
        action: "exp_obj",
    },
    PaletteCmd {
        cat: "File",
        name: "Export Stanford PLY Binary (.ply)",
        kbd: "",
        action: "exp_ply",
    },
    PaletteCmd {
        cat: "Workbench",
        name: "Switch Workbench: Curves & Surfaces",
        kbd: "Alt+1",
        action: "wb_model",
    },
    PaletteCmd {
        cat: "Workbench",
        name: "Switch Workbench: Inspect & Mesh",
        kbd: "Alt+2",
        action: "wb_inspect",
    },
    PaletteCmd {
        cat: "Params",
        name: "Open fx Symbolic Formula & Parameter Sheet",
        kbd: "",
        action: "toggle_formulas",
    },
    PaletteCmd {
        cat: "Params",
        name: "Open Design Configurations / Part Family Table",
        kbd: "",
        action: "toggle_configs",
    },
    PaletteCmd {
        cat: "Params",
        name: "Generate 3-Size Part Family (Compact / Default / Heavy-Duty)",
        kbd: "",
        action: "gen_3size_family",
    },
    PaletteCmd {
        cat: "Params",
        name: "Evaluate All Design Configurations (Mass & Build Health)",
        kbd: "",
        action: "eval_all_configs",
    },
    PaletteCmd {
        cat: "Params",
        name: "Export Part Family Design Table (.csv)",
        kbd: "",
        action: "export_configs_csv",
    },
    PaletteCmd {
        cat: "Material",
        name: "PBR Material: Brushed Aluminum",
        kbd: "",
        action: "mat_brushed_aluminum",
    },
    PaletteCmd {
        cat: "Material",
        name: "PBR Material: Anodized Cobalt Blue",
        kbd: "",
        action: "mat_anodized_blue",
    },
    PaletteCmd {
        cat: "Material",
        name: "PBR Material: Machined Steel",
        kbd: "",
        action: "mat_machined_steel",
    },
    PaletteCmd {
        cat: "Material",
        name: "PBR Material: Polished Brass",
        kbd: "",
        action: "mat_polished_brass",
    },
    PaletteCmd {
        cat: "Material",
        name: "PBR Material: Satin Copper",
        kbd: "",
        action: "mat_copper",
    },
    PaletteCmd {
        cat: "Material",
        name: "PBR Material: Bead Titanium",
        kbd: "",
        action: "mat_titanium",
    },
    PaletteCmd {
        cat: "Material",
        name: "PBR Material: Matte ABS Polymer",
        kbd: "",
        action: "mat_abs_plastic",
    },
    PaletteCmd {
        cat: "Material",
        name: "PBR Material: Glossy Acrylic",
        kbd: "",
        action: "mat_glossy_acrylic",
    },
    PaletteCmd {
        cat: "Material",
        name: "PBR Material: Carbon Composite",
        kbd: "",
        action: "mat_carbon_fiber",
    },
    PaletteCmd {
        cat: "Material",
        name: "PBR Material: Cast Iron",
        kbd: "",
        action: "mat_cast_iron",
    },
    PaletteCmd {
        cat: "Material",
        name: "PBR Material: Optical Clear Glass",
        kbd: "",
        action: "mat_clear_glass",
    },
    PaletteCmd {
        cat: "Material",
        name: "PBR Material: Reset to Studio Satin",
        kbd: "",
        action: "mat_default",
    },
    PaletteCmd {
        cat: "Help",
        name: "Switch Keys: Skeema Style (Q W E / 1 2 3) or Standard (G R S)",
        kbd: "",
        action: "skeema_keys",
    },
    PaletteCmd {
        cat: "View",
        name: "Invert Visibility",
        kbd: "",
        action: "invert_visibility",
    },
    PaletteCmd {
        cat: "Help",
        name: "Show Keyboard Shortcuts Cheat-Sheet",
        kbd: "F1",
        action: "show_shortcuts",
    },
    PaletteCmd {
        cat: "Edit",
        name: "Undo",
        kbd: "^Z",
        action: "undo",
    },
    PaletteCmd {
        cat: "Edit",
        name: "Redo",
        kbd: "^Y",
        action: "redo",
    },
    PaletteCmd {
        cat: "Edit",
        name: "Delete Selected",
        kbd: "X",
        action: "delete",
    },
];

impl StudioApp {
    pub fn show_command_palette(&mut self, ctx: &egui::Context) {
        if !self.palette_open {
            return;
        }
        let theme = self.theme();
        let mut chosen: Option<&'static str> = None;
        let mut close = false;
        let mut nav_moved = false;

        if ctx.input(|i| i.key_pressed(egui::Key::Escape)) {
            close = true;
        }

        let q = self.palette_query.trim().to_lowercase();
        let matches: Vec<&PaletteCmd> = PALETTE_CMDS
            .iter()
            .filter(|c| {
                q.is_empty()
                    || c.name.to_lowercase().contains(&q)
                    || c.cat.to_lowercase().contains(&q)
                    || c.kbd.to_lowercase().contains(&q)
            })
            .collect();

        if !matches.is_empty() {
            if ctx.input(|i| i.key_pressed(egui::Key::ArrowDown)) {
                self.palette_sel = (self.palette_sel + 1) % matches.len();
                nav_moved = true;
            }
            if ctx.input(|i| i.key_pressed(egui::Key::ArrowUp)) {
                self.palette_sel = (self.palette_sel + matches.len() - 1) % matches.len();
                nav_moved = true;
            }
            if ctx.input(|i| i.key_pressed(egui::Key::Enter)) {
                chosen = Some(matches[self.palette_sel.min(matches.len() - 1)].action);
            }
        }
        self.palette_sel = self.palette_sel.min(matches.len().saturating_sub(1));

        // Soft full-screen dimmed backdrop scrim behind the Command Palette
        let scrim_col = match theme.mode {
            ThemeMode::Dark => Color32::from_black_alpha(105),
            ThemeMode::Light => Color32::from_black_alpha(48),
        };
        ctx.layer_painter(egui::LayerId::new(
            egui::Order::Foreground,
            egui::Id::unique("aether_cmd_palette_scrim"),
        ))
        .rect_filled(ctx.content_rect(), CornerRadius::ZERO, scrim_col);

        let pal_w = (ctx.content_rect().width() - 40.0).clamp(320.0, 480.0);
        let area_resp = egui::Area::new(egui::Id::unique("aether_cmd_palette"))
            .anchor(Align2::CENTER_TOP, Vec2::new(0.0, TOP_CHROME_H + 14.0))
            .order(egui::Order::Foreground)
            .show(ctx, |ui| {
                theme.modal_frame(10).show(ui, |ui| {
                    ui.set_width(pal_w);
                    ui.horizontal(|ui| {
                        ui.label(
                            RichText::new("COMMAND PALETTE")
                                .size(9.5)
                                .strong()
                                .color(theme.muted),
                        );
                        ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
                            if icon_button(
                                ui,
                                &theme,
                                CadIcon::Close,
                                18.0,
                                Some(theme.muted),
                                false,
                                "Close Command Palette (Esc)",
                            )
                            .clicked()
                            {
                                close = true;
                            }
                            ui.label(
                                RichText::new(format!(
                                    "{} / {}",
                                    matches.len(),
                                    PALETTE_CMDS.len()
                                ))
                                .monospace()
                                .size(9.4)
                                .color(theme.accent),
                            );
                        });
                    });
                    ui.add_space(3.0);
                    ui.horizontal(|ui| {
                        let has_q = !self.palette_query.is_empty();
                        let input_w = (pal_w - if has_q { 28.0 } else { 4.0 }).max(200.0);
                        let resp = ui.add(
                            egui::TextEdit::singleline(&mut self.palette_query)
                                .desired_width(input_w)
                                .hint_text(
                                    "Search commands (trim, loft, fillet, step, formula)...",
                                ),
                        );
                        resp.request_focus();
                        if has_q
                            && icon_button(
                                ui,
                                &theme,
                                CadIcon::Close,
                                20.0,
                                Some(theme.muted),
                                false,
                                "Clear Search Query",
                            )
                            .clicked()
                        {
                            self.palette_query.clear();
                            self.palette_sel = 0;
                        }
                    });
                    ui.add_space(4.0);
                    if matches.is_empty() {
                        theme.metric_frame().show(ui, |ui| {
                            ui.horizontal(|ui| {
                                ui.label(
                                    RichText::new(format!(
                                        "No commands matching \"{}\"",
                                        self.palette_query.trim()
                                    ))
                                    .size(10.8)
                                    .color(theme.muted),
                                );
                                ui.with_layout(
                                    egui::Layout::right_to_left(egui::Align::Center),
                                    |ui| {
                                        if soft_button(ui, "Clear Query", theme.accent).clicked() {
                                            self.palette_query.clear();
                                            self.palette_sel = 0;
                                        }
                                    },
                                );
                            });
                        });
                    } else {
                        egui::ScrollArea::vertical()
                            .max_height(340.0)
                            .show(ui, |ui| {
                                for (i, c) in matches.iter().enumerate() {
                                    let is_sel = i == self.palette_sel;
                                    let row = egui::Frame::NONE
                                        .fill(if is_sel {
                                            Color32::from_rgba_unmultiplied(
                                                theme.accent.r(),
                                                theme.accent.g(),
                                                theme.accent.b(),
                                                36,
                                            )
                                        } else {
                                            Color32::TRANSPARENT
                                        })
                                        .stroke(Stroke::new(
                                            1.0,
                                            if is_sel {
                                                theme.accent
                                            } else {
                                                Color32::TRANSPARENT
                                            },
                                        ))
                                        .corner_radius(CornerRadius::same(6))
                                        .inner_margin(Margin::symmetric(8, 5))
                                        .show(ui, |ui| {
                                            ui.horizontal(|ui| {
                                                ui.label(
                                                    RichText::new(c.cat.to_uppercase())
                                                        .size(9.0)
                                                        .color(theme.muted),
                                                );
                                                ui.label(
                                                    RichText::new(c.name)
                                                        .strong()
                                                        .size(11.3)
                                                        .color(theme.text),
                                                );
                                                if !c.kbd.is_empty() {
                                                    ui.with_layout(
                                                        egui::Layout::right_to_left(
                                                            egui::Align::Center,
                                                        ),
                                                        |ui| {
                                                            kbd_badge(
                                                                ui,
                                                                &theme,
                                                                c.kbd,
                                                                Some(theme.accent),
                                                            );
                                                        },
                                                    );
                                                }
                                            });
                                        })
                                        .response
                                        .interact(egui::Sense::click())
                                        .on_hover_cursor(egui::CursorIcon::PointingHand);
                                    if is_sel && nav_moved {
                                        row.scroll_to_me(Some(egui::Align::Center));
                                    }
                                    if row.hovered() {
                                        self.palette_sel = i;
                                    }
                                    if row.clicked() {
                                        chosen = Some(c.action);
                                    }
                                }
                            });
                    }
                    hairline(ui, &theme);
                    ui.horizontal(|ui| {
                        kbd_badge(ui, &theme, "↑↓", None);
                        ui.label(RichText::new("Navigate").size(9.6).color(theme.muted));
                        ui.add_space(4.0);
                        kbd_badge(ui, &theme, "↵", None);
                        ui.label(RichText::new("Run").size(9.6).color(theme.muted));
                        ui.add_space(4.0);
                        kbd_badge(ui, &theme, "Esc", None);
                        ui.label(RichText::new("Close").size(9.6).color(theme.muted));
                        ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
                            ui.label(
                                RichText::new("Click outside to dismiss")
                                    .size(9.4)
                                    .color(theme.muted),
                            );
                        });
                    });
                });
            });

        // Click anywhere outside the Command Palette card dismisses it cleanly
        if !self.popover_opened_this_frame
            && ctx.input(|i| i.pointer.any_pressed())
            && let Some(pos) = ctx.input(|i| i.pointer.interact_pos())
            && !area_resp.response.rect.contains(pos)
        {
            close = true;
        }

        if close {
            self.palette_open = false;
        }
        if let Some(act) = chosen {
            self.palette_open = false;
            self.run_action(act);
        }
    }
}
