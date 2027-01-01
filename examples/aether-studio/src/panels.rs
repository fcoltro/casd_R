use std::collections::BTreeMap;

use eframe::egui::{self, Align2, Color32, CornerRadius, Margin, RichText, Stroke, Vec2};
use kernel_class_a::Continuity;
use kernel_math::DVec3;

use crate::app::{
    CreateTool, ModalAxis, ModalKind, OutlinerTab, RepFilter, SelectMode, StudioApp, TopPopover,
};
use crate::camera::GizmoMode;
use crate::document::{BodyKind, RepInfo};
use crate::features::{FeatureRecipe, FeatureStatus};
use crate::icons::{CadIcon, icon_button, icon_label_button, paint_icon};
use crate::ribbon::{APP_BAR_H, HISTORY_BAR_H, TOP_CHROME_H, icon_for_history_op};
use crate::svg_icons::{StudioIcon, icon_for_body_kind, paint_studio_icon};
use crate::theme::{
    ACCENT, GOLD, GREEN, ORANGE, RED, StudioTheme, TEAL, ThemeMode, ThemePreset, VIOLET,
    accent_button, card_header_band, dialog_footer, hairline, kbd_badge, prop_row, rep_colors,
    rep_pill, section_header, selection_banner, soft_button, toggle_button, unit_drag, unit_slider,
    unit_slider_fx,
};
use crate::widgets::{
    NavAction, PieItem, ViewportPill, show_radial_pie_menu, show_view_navigator,
    show_viewport_status_pills,
};
use crate::workbenches::{ActiveWorkbench, FormulaSheetState, LengthUnit, SeamCombMetric};

struct PaletteCmd {
    cat: &'static str,
    name: &'static str,
    kbd: &'static str,
    action: &'static str,
}

const PALETTE_CMDS: &[PaletteCmd] = &[
    PaletteCmd { cat: "Transform", name: "Move / Drag Selected or CV (Modal)", kbd: "G", action: "move" },
    PaletteCmd { cat: "Transform", name: "Rotate Selected (Modal)", kbd: "R", action: "rotate" },
    PaletteCmd { cat: "Transform", name: "Scale Selected (Modal)", kbd: "S", action: "scale" },
    PaletteCmd { cat: "Transform", name: "Mirror Across Symmetry Plane", kbd: "Alt+X", action: "tool_mirror" },
    PaletteCmd { cat: "Transform", name: "Rectangular / Radial Array", kbd: "", action: "tool_array" },
    PaletteCmd { cat: "Transform", name: "Curve Path Array (Body + Curve)", kbd: "", action: "array_curve" },
    PaletteCmd { cat: "Transform", name: "Duplicate Selected", kbd: "⇧D", action: "duplicate" },
    PaletteCmd { cat: "Select", name: "Select All Visible Bodies", kbd: "Ctrl+A", action: "select_all" },
    PaletteCmd { cat: "File", name: "Close Active Document Tab", kbd: "Ctrl+W", action: "close_tab" },
    PaletteCmd { cat: "Curves", name: "Create 3D PolySpline Curve", kbd: "", action: "tool_spline" },
    PaletteCmd { cat: "Curves", name: "Create Exact Rational NURBS Circle", kbd: "", action: "tool_circle" },
    PaletteCmd { cat: "Curves", name: "Create Rounded Slot Region", kbd: "", action: "tool_slot" },
    PaletteCmd { cat: "Curves", name: "Create Line / Rect / Arc / Helix", kbd: "", action: "tool_line" },
    PaletteCmd { cat: "Curves", name: "Extrude Curve -> Solid or Ruled Sheet", kbd: "E", action: "extrude_curve" },
    PaletteCmd { cat: "Curves", name: "Revolve Selected Curve -> Watertight Solid", kbd: "", action: "revolve_curve" },
    PaletteCmd { cat: "Curves", name: "Pipe Tube Along 3D Curve (NURBS)", kbd: "P", action: "pipe" },
    PaletteCmd { cat: "Curves", name: "Pipe Solid Along 3D Curve (Watertight B-Rep)", kbd: "", action: "pipe_solid" },
    PaletteCmd { cat: "Curves", name: "Offset 3D Curve In-Plane", kbd: "O", action: "offset_curve" },
    PaletteCmd { cat: "Curves", name: "Bridge Two Curves (G1 Smooth)", kbd: "", action: "bridge_curves" },
    PaletteCmd { cat: "Curves", name: "Split Selected Curve at Midpoint", kbd: "", action: "split_curve" },
    PaletteCmd { cat: "Curves", name: "Join Touching Curves -> Single Curve", kbd: "", action: "join_curves" },
    PaletteCmd { cat: "Curves", name: "Flip / Reverse Curve Direction", kbd: "", action: "flip_curve" },
    PaletteCmd { cat: "Curves", name: "Extract Sharp Edge(s) -> Editable 3D Curve", kbd: "", action: "extract_edge_curve" },
    PaletteCmd { cat: "Surfacing", name: "Loft Curves -> NURBS Surface", kbd: "L", action: "loft" },
    PaletteCmd { cat: "Surfacing", name: "Solid Loft Closed Curves -> Watertight B-Rep", kbd: "", action: "loft_solid" },
    PaletteCmd { cat: "Surfacing", name: "Sweep (1-Rail Bishop RMF / 2-Rail)", kbd: "⇧P", action: "sweep" },
    PaletteCmd { cat: "Surfacing", name: "Square 4-Sided Coons Patch", kbd: "", action: "square" },
    PaletteCmd { cat: "Surfacing", name: "xNURBS Multi-Sided G0/G1/G2 Patch (3–6 Curves)", kbd: "", action: "tool_xnurbs" },
    PaletteCmd { cat: "Surfacing", name: "Class-A Single-Span Deg-5 G2 Fillet", kbd: "", action: "tool_g2" },
    PaletteCmd { cat: "Surfacing", name: "Várady-Rockwood 6-Sided Setback Corner Blend", kbd: "", action: "setback" },
    PaletteCmd { cat: "Surfacing", name: "Thicken Open Surface -> Closed NURBS Shell", kbd: "", action: "tool_thicken" },
    PaletteCmd { cat: "Surfacing", name: "Join Selected Surfaces / Solids", kbd: "", action: "join" },
    PaletteCmd { cat: "Surfacing", name: "Unjoin Multi-Surface Body", kbd: "", action: "unjoin" },
    PaletteCmd { cat: "Solid", name: "Fillet / Bevel Edges (Interactive Drag)", kbd: "B", action: "bevel" },
    PaletteCmd { cat: "Solid", name: "Push / Pull Face", kbd: "E", action: "push_pull" },
    PaletteCmd { cat: "Solid", name: "Draft / Taper Selected Face (Interactive)", kbd: "", action: "draft_face" },
    PaletteCmd { cat: "Solid", name: "Parametric Hole Wizard (Simple / CBore / CSink)", kbd: "", action: "tool_hole" },
    PaletteCmd { cat: "Solid", name: "Shell / Hollow Solid (Convex & Non-Convex)", kbd: "O", action: "shell" },
    PaletteCmd { cat: "Solid", name: "Plane Cut / Split Solid (B-Rep, Cylinder, Sphere)", kbd: "C", action: "tool_cut" },
    PaletteCmd { cat: "Solid", name: "Convert Curved / SDF Solid -> Editable B-Rep", kbd: "", action: "convert_to_brep" },
    PaletteCmd { cat: "Solid", name: "Boolean Difference (A \\ B)", kbd: "Q", action: "bool_diff" },
    PaletteCmd { cat: "Solid", name: "Boolean Union (A ∪ B)", kbd: "", action: "bool_union" },
    PaletteCmd { cat: "Solid", name: "Boolean Intersection (A ∩ B)", kbd: "", action: "bool_inter" },
    PaletteCmd { cat: "Sketch", name: "Open 2D Sketcher / Sketch on Face", kbd: "K", action: "sketch" },
    PaletteCmd { cat: "Plane", name: "Align / Reset Temporary Construction Plane", kbd: "␣", action: "cplane" },
    PaletteCmd { cat: "Create", name: "Create B-Rep Box (Solid)", kbd: "", action: "tool_box" },
    PaletteCmd { cat: "Create", name: "Create Analytic Cylinder (Curved Solid)", kbd: "", action: "tool_cyl" },
    PaletteCmd { cat: "Create", name: "Create Analytic Sphere (Curved Solid)", kbd: "", action: "tool_sph" },
    PaletteCmd { cat: "Create", name: "Create Rational NURBS Revolve", kbd: "", action: "tool_rev" },
    PaletteCmd { cat: "Create", name: "Create Class-A G3 Fender Pair", kbd: "", action: "tool_class_a" },
    PaletteCmd { cat: "Create", name: "Create Catmull-Clark SubD Body", kbd: "", action: "tool_subd" },
    PaletteCmd { cat: "Create", name: "Create Hybrid SDF Polygon Mesh", kbd: "", action: "tool_sdf" },
    PaletteCmd { cat: "Assets", name: "Save Selected Body to Assets Library", kbd: "", action: "save_asset" },
    PaletteCmd { cat: "Select", name: "Mode: Control Vertex / CV (Live 3D Drag)", kbd: "1", action: "mode_cv" },
    PaletteCmd { cat: "Select", name: "Mode: Sharp Edges", kbd: "2", action: "mode_edge" },
    PaletteCmd { cat: "Select", name: "Mode: Planar Faces", kbd: "3", action: "mode_face" },
    PaletteCmd { cat: "Select", name: "Mode: Solid / Body", kbd: "4", action: "mode_body" },
    PaletteCmd { cat: "Select", name: "Mode: Smart All", kbd: "5", action: "mode_all" },
    PaletteCmd { cat: "Outliner", name: "Group Selected Bodies", kbd: "^G", action: "group" },
    PaletteCmd { cat: "Outliner", name: "Ungroup Selected Bodies", kbd: "Alt+G", action: "ungroup" },
    PaletteCmd { cat: "Outliner", name: "Hide Selected Bodies", kbd: "H", action: "hide" },
    PaletteCmd { cat: "Outliner", name: "Unhide All Bodies", kbd: "Alt+H", action: "show_all" },
    PaletteCmd { cat: "Outliner", name: "Isolate Selected Bodies", kbd: ".", action: "isolate" },
    PaletteCmd { cat: "Surface", name: "Surface Fillet (Circular / Chordal / G2 / G3)", kbd: "", action: "tool_surf_fillet" },
    PaletteCmd { cat: "Surface", name: "Freeform Blend Between Two Edges (G0–G3)", kbd: "", action: "tool_blend" },
    PaletteCmd { cat: "Surface", name: "Tubular Offset Rails Along a Curve", kbd: "", action: "tool_tube" },
    PaletteCmd { cat: "Surface", name: "Corner Blend Between Three or More Fillets", kbd: "", action: "tool_corner" },
    PaletteCmd { cat: "Surface", name: "Fill Surface (Close an Opening)", kbd: "", action: "tool_fill" },
    PaletteCmd { cat: "Analysis", name: "Evaluate: Continuity, Deviation, Comb, Radius, Draft, Highlights", kbd: "", action: "tool_evaluate" },
    PaletteCmd { cat: "Analysis", name: "Class-A Seam Continuity Analysis (G0–G3)", kbd: "", action: "class_a_analyze" },
    PaletteCmd { cat: "Analysis", name: "Class-A Surface Match (Selected Pair)", kbd: "", action: "class_a_match" },
    PaletteCmd { cat: "Analysis", name: "Class-A Thin-Plate Variational Fairing", kbd: "", action: "class_a_fair" },
    PaletteCmd { cat: "Analysis", name: "Promote NURBS Surface -> Class-A Bézier", kbd: "", action: "class_a_promote" },
    PaletteCmd { cat: "Analysis", name: "Shader: Class-A Isophote Contours", kbd: "", action: "sh_12" },
    PaletteCmd { cat: "Analysis", name: "Toggle Parametric U/V Iso-Curve Grid", kbd: "", action: "toggle_iso_grid" },
    PaletteCmd { cat: "Analysis", name: "Toggle Auto-Scale 3D Curvature Combs", kbd: "", action: "toggle_combs" },
    PaletteCmd { cat: "Analysis", name: "Curvature Shader: Gaussian K", kbd: "", action: "sh_3" },
    PaletteCmd { cat: "Analysis", name: "Curvature Shader: Mean H", kbd: "", action: "sh_9" },
    PaletteCmd { cat: "Analysis", name: "Curvature Shader: Max Principal κ", kbd: "", action: "sh_10" },
    PaletteCmd { cat: "Analysis", name: "Mold Draft Angle Analysis (+Z Pull)", kbd: "", action: "sh_11" },
    PaletteCmd { cat: "Analysis", name: "Shader: Zebra Reflection Stripes", kbd: "", action: "sh_1" },
    PaletteCmd { cat: "Analysis", name: "Shader: Glossy Ceramic MatCap", kbd: "", action: "sh_7" },
    PaletteCmd { cat: "Analysis", name: "Shader: Brushed Chrome MatCap", kbd: "", action: "sh_8" },
    PaletteCmd { cat: "Analysis", name: "Toggle Rep Type Geometry Colors", kbd: "T", action: "toggle_rep" },
    PaletteCmd { cat: "Analysis", name: "Toggle Triangle Wireframe Overlay", kbd: "W", action: "toggle_wire" },
    PaletteCmd { cat: "Analysis", name: "Toggle Smooth Tangent Seam Edges", kbd: "", action: "toggle_tan_edges" },
    PaletteCmd { cat: "View", name: "Toggle Perspective / Orthographic", kbd: "", action: "toggle_ortho" },
    PaletteCmd { cat: "View", name: "Toggle Light / Dark CAD Theme", kbd: "", action: "toggle_theme" },
    PaletteCmd { cat: "View", name: "Toggle 3D View Cube / 6-Axis Compass", kbd: "", action: "toggle_nav_mode" },
    PaletteCmd { cat: "View", name: "Turn Camera Around 180°", kbd: "", action: "turn_around" },
    PaletteCmd { cat: "View", name: "Frame Scene / Selection", kbd: "/", action: "frame" },
    PaletteCmd { cat: "View", name: "Save Named Camera View Bookmark", kbd: "", action: "save_view" },
    PaletteCmd { cat: "Inspect", name: "3D Point-to-Point Measure / Caliper", kbd: "M", action: "measure" },
    PaletteCmd { cat: "Select", name: "Toggle Box / Marquee Select (L->R Window, R->L Crossing)", kbd: "V", action: "box_select" },
    PaletteCmd { cat: "Transform", name: "Toggle 3D Object & Grid Snapping", kbd: "N", action: "snap_toggle" },
    PaletteCmd { cat: "Transform", name: "Cycle 3D Transform Gizmo Mode (All / Move / Rotate / Scale)", kbd: "", action: "gizmo_cycle" },
    PaletteCmd { cat: "Transform", name: "Open 3D Snap & Gizmo Settings Popover", kbd: "", action: "open_snap_popover" },
    PaletteCmd { cat: "File", name: "Open Full Project (.aetherproj)", kbd: "^O", action: "open_project" },
    PaletteCmd { cat: "File", name: "Save Full Project (.aetherproj)", kbd: "^S", action: "save_project" },
    PaletteCmd { cat: "File", name: "Import ISO STEP AP242 (.step)", kbd: "", action: "import_step" },
    PaletteCmd { cat: "File", name: "Import IGES 5.3 NURBS (.igs)", kbd: "", action: "import_iges" },
    PaletteCmd { cat: "File", name: "Import Wavefront OBJ (.obj)", kbd: "", action: "import_obj" },
    PaletteCmd { cat: "File", name: "Import Stanford PLY (.ply)", kbd: "", action: "import_ply" },
    PaletteCmd { cat: "File", name: "Open Native Binary Solid (.aetherb)", kbd: "^⇧O", action: "open_aetherb" },
    PaletteCmd { cat: "File", name: "Export Native Binary Solid (.aetherb)", kbd: "", action: "exp_aetherb" },
    PaletteCmd { cat: "File", name: "Export ISO STEP AP242 (.step)", kbd: "", action: "exp_step" },
    PaletteCmd { cat: "File", name: "Export IGES 5.3 NURBS (.igs)", kbd: "", action: "exp_igs" },
    PaletteCmd { cat: "File", name: "Export 3MF Print Package (.3mf)", kbd: "", action: "exp_3mf" },
    PaletteCmd { cat: "File", name: "Export 2D Vector Snapshot (.svg)", kbd: "", action: "exp_svg" },
    PaletteCmd { cat: "File", name: "Export glTF 2.0 (.glb)", kbd: "", action: "exp_glb" },
    PaletteCmd { cat: "File", name: "Export Binary STL (.stl)", kbd: "", action: "exp_stl" },
    PaletteCmd { cat: "File", name: "Export Wavefront OBJ (.obj)", kbd: "", action: "exp_obj" },
    PaletteCmd { cat: "File", name: "Export Stanford PLY Binary (.ply)", kbd: "", action: "exp_ply" },
    PaletteCmd { cat: "File", name: "Export C99/C++17 SDK Header (aether_kernel.h)", kbd: "", action: "exp_header" },
    PaletteCmd { cat: "Workbench", name: "Switch Workbench: Direct & NURBS Modeling", kbd: "Alt+1", action: "wb_model" },
    PaletteCmd { cat: "Workbench", name: "Switch Workbench: Sheet Metal & 2D Nesting", kbd: "Alt+2", action: "wb_sheet" },
    PaletteCmd { cat: "Workbench", name: "Switch Workbench: 3D Assembly & GD&T Tolerance", kbd: "Alt+3", action: "wb_asm" },
    PaletteCmd { cat: "Workbench", name: "Switch Workbench: Inspect, Mold, Defeature & Mesh", kbd: "Alt+4", action: "wb_inspect" },
    PaletteCmd { cat: "Params", name: "Open fx Symbolic Formula & Parameter Sheet", kbd: "", action: "toggle_formulas" },
    PaletteCmd { cat: "Params", name: "Open Design Configurations / Part Family Table", kbd: "", action: "toggle_configs" },
    PaletteCmd { cat: "Params", name: "Generate 3-Size Part Family (Compact / Default / Heavy-Duty)", kbd: "", action: "gen_3size_family" },
    PaletteCmd { cat: "Params", name: "Evaluate All Design Configurations (Mass & Build Health)", kbd: "", action: "eval_all_configs" },
    PaletteCmd { cat: "Params", name: "Export Part Family Design Table (.csv)", kbd: "", action: "export_configs_csv" },
    PaletteCmd { cat: "Material", name: "PBR Material: Brushed Aluminum", kbd: "", action: "mat_brushed_aluminum" },
    PaletteCmd { cat: "Material", name: "PBR Material: Anodized Cobalt Blue", kbd: "", action: "mat_anodized_blue" },
    PaletteCmd { cat: "Material", name: "PBR Material: Machined Steel", kbd: "", action: "mat_machined_steel" },
    PaletteCmd { cat: "Material", name: "PBR Material: Polished Brass", kbd: "", action: "mat_polished_brass" },
    PaletteCmd { cat: "Material", name: "PBR Material: Satin Copper", kbd: "", action: "mat_copper" },
    PaletteCmd { cat: "Material", name: "PBR Material: Bead Titanium", kbd: "", action: "mat_titanium" },
    PaletteCmd { cat: "Material", name: "PBR Material: Matte ABS Polymer", kbd: "", action: "mat_abs_plastic" },
    PaletteCmd { cat: "Material", name: "PBR Material: Glossy Acrylic", kbd: "", action: "mat_glossy_acrylic" },
    PaletteCmd { cat: "Material", name: "PBR Material: Carbon Composite", kbd: "", action: "mat_carbon_fiber" },
    PaletteCmd { cat: "Material", name: "PBR Material: Cast Iron", kbd: "", action: "mat_cast_iron" },
    PaletteCmd { cat: "Material", name: "PBR Material: Optical Clear Glass", kbd: "", action: "mat_clear_glass" },
    PaletteCmd { cat: "Material", name: "PBR Material: Reset to Studio Satin", kbd: "", action: "mat_default" },
    PaletteCmd { cat: "Help", name: "Show Keyboard Shortcuts Cheat-Sheet", kbd: "F1", action: "show_shortcuts" },
    PaletteCmd { cat: "Edit", name: "Undo", kbd: "^Z", action: "undo" },
    PaletteCmd { cat: "Edit", name: "Redo", kbd: "^Y", action: "redo" },
    PaletteCmd { cat: "Edit", name: "Delete Selected", kbd: "X", action: "delete" },
];

impl StudioApp {
    /// Dispatches a named command action from the Command Palette or Radial Pie Menu.
    pub fn run_action(&mut self, action: &str) {
        match action {
            "move" => self.start_modal_move(),
            "rotate" => self.start_modal_rotate(),
            "scale" => self.start_modal_scale(),
            "bevel" => self.start_modal_bevel(),
            "push_pull" => self.start_modal_push_pull(),
            "shell" => self.start_modal_shell(),
            "extrude_curve" => {
                if let Some(&id) = self.selected_curve_ids().first() {
                    self.start_modal_extrude_curve(id);
                } else {
                    self.set_toast("Select a 3D curve first", true);
                }
            }
            "revolve_curve" => {
                if let Some(&id) = self.selected_curve_ids().first() {
                    self.exec_cmd(&format!(r#"{{"op":"revolve_curve","id":{id},"axis":"z","angle_deg":360,"solid":true}}"#), false);
                } else {
                    self.open_tool(CreateTool::Revolve);
                }
            }
            "pipe" => {
                if let Some(&id) = self.selected_curve_ids().first() {
                    self.start_modal_pipe(id);
                } else {
                    self.set_toast("Select a 3D curve first", true);
                }
            }
            "pipe_solid" => {
                if let Some(&id) = self.selected_curve_ids().first() {
                    self.exec_cmd(&format!(r#"{{"op":"pipe_solid","curve_id":{id},"radius":0.35}}"#), false);
                } else {
                    self.set_toast("Select a 3D curve first", true);
                }
            }
            "offset_curve" => {
                if let Some(&id) = self.selected_curve_ids().first() {
                    self.start_modal_offset_curve(id);
                } else {
                    self.set_toast("Select a 3D curve first", true);
                }
            }
            "bridge_curves" => {
                self.exec_cmd(&format!(r#"{{"op":"bridge_curves","ids":{}}}"#, Self::ids_json(&self.selected_ids)), false);
            }
            "split_curve" => {
                if let Some(&id) = self.selected_curve_ids().first() {
                    self.exec_cmd(&format!(r#"{{"op":"split_curve","id":{id},"t":0.5}}"#), false);
                } else {
                    self.set_toast("Select a 3D curve to split", true);
                }
            }
            "join_curves" => {
                self.exec_cmd(&format!(r#"{{"op":"join_curves","ids":{}}}"#, Self::ids_json(&self.selected_ids)), false);
            }
            "flip_curve" => {
                self.exec_cmd(&format!(r#"{{"op":"flip_curve","ids":{}}}"#, Self::ids_json(&self.selected_ids)), false);
            }
            "extract_edge_curve" => {
                if let Some(pe) = self.picked_edges.clone() {
                    self.exec_cmd(
                        &format!(r#"{{"op":"extract_edge_curve","id":{},"edges":{}}}"#, pe.body_id, Self::usize_json(&pe.edge_indices)),
                        false,
                    );
                } else {
                    self.set_toast("Pick one or more sharp edges (Mode 2) first", true);
                }
            }
            "draft_face" => self.start_modal_draft(),
            "convert_to_brep" => {
                self.exec_cmd(&format!(r#"{{"op":"convert_to_brep","ids":{}}}"#, Self::ids_json(&self.selected_ids)), false);
            }
            "loft" => {
                if self.selected_curve_ids().len() >= 2 {
                    self.exec_cmd(&format!(r#"{{"op":"loft","ids":{}}}"#, Self::ids_json(&self.selected_ids)), false);
                } else {
                    self.open_tool(CreateTool::Loft);
                }
            }
            "loft_solid" => {
                self.exec_cmd(&format!(r#"{{"op":"loft_solid","ids":{}}}"#, Self::ids_json(&self.selected_ids)), false);
            }
            "sweep" => {
                if self.selected_curve_ids().len() >= 2 {
                    self.exec_cmd(&format!(r#"{{"op":"sweep","ids":{}}}"#, Self::ids_json(&self.selected_ids)), false);
                } else {
                    self.open_tool(CreateTool::Sweep);
                }
            }
            "square" => {
                if self.selected_curve_ids().len() >= 4 {
                    self.exec_cmd(&format!(r#"{{"op":"square_patch","ids":{}}}"#, Self::ids_json(&self.selected_ids)), false);
                } else {
                    self.open_tool(CreateTool::Square);
                }
            }
            "setback" => {
                self.exec_cmd(r#"{"op":"create_setback_blend","radius":0.55,"setback":1.05}"#, false);
            }
            "join" => {
                self.exec_cmd(&format!(r#"{{"op":"join_bodies","ids":{}}}"#, Self::ids_json(&self.selected_ids)), false);
            }
            "unjoin" => {
                if let Some(&id) = self.selected_ids.first() {
                    self.exec_cmd(&format!(r#"{{"op":"unjoin_body","id":{id}}}"#), false);
                }
            }
            "array_curve" => {
                self.exec_cmd(
                    &format!(r#"{{"op":"array_curve","ids":{},"count":{}}}"#, Self::ids_json(&self.selected_ids), self.params.curve_array_count),
                    false,
                );
            }
            "duplicate" => {
                if !self.selected_ids.is_empty() {
                    self.exec_cmd(&format!(r#"{{"op":"duplicate","ids":{}}}"#, Self::ids_json(&self.selected_ids)), false);
                }
            }
            "delete" => {
                if !self.selected_ids.is_empty() {
                    self.exec_cmd(&format!(r#"{{"op":"delete","ids":{}}}"#, Self::ids_json(&self.selected_ids)), false);
                }
            }
            "bool_diff" => self.do_boolean("difference"),
            "bool_union" => self.do_boolean("union"),
            "bool_inter" => self.do_boolean("intersection"),
            "sketch" => self.open_sketch_context(),
            "cplane" => self.toggle_construction_plane(),
            "tool_spline" => self.open_tool(CreateTool::CurveSpline),
            "tool_circle" => self.open_tool(CreateTool::CurveCircle),
            "tool_slot" => self.open_tool(CreateTool::CurveSlot),
            "tool_line" => self.open_tool(CreateTool::CurveLine),
            "tool_box" => self.open_tool(CreateTool::Box),
            "tool_cyl" => self.open_tool(CreateTool::Cylinder),
            "tool_sph" => self.open_tool(CreateTool::Sphere),
            "tool_xnurbs" => self.open_tool(CreateTool::Xnurbs),
            "tool_g2" => self.open_tool(CreateTool::G2Fillet),
            "tool_rev" => self.open_tool(CreateTool::Revolve),
            "tool_class_a" => self.open_tool(CreateTool::ClassA),
            "tool_subd" => self.open_tool(CreateTool::Subd),
            "tool_sdf" => self.open_tool(CreateTool::Sdf),
            "tool_mirror" => self.open_tool(CreateTool::Mirror),
            "tool_array" => self.open_tool(CreateTool::Array),
            "tool_cut" => self.open_tool(CreateTool::PlaneCut),
            "tool_thicken" => self.open_tool(CreateTool::Thicken),
            "tool_hole" => self.open_tool(CreateTool::HoleWizard),
            "tool_surf_fillet" => self.open_tool(CreateTool::SurfaceFillet),
            "tool_blend" => self.open_tool(CreateTool::FreeformBlend),
            "tool_tube" => self.open_tool(CreateTool::TubeOffset),
            "tool_corner" => self.open_tool(CreateTool::CornerBlend),
            "tool_fill" => self.open_tool(CreateTool::FillSurface),
            "tool_evaluate" => self.open_tool(CreateTool::Evaluate),
            "save_asset" => self.save_selected_asset(),
            "mode_cv" => self.set_select_mode(SelectMode::Cv),
            "mode_edge" => self.set_select_mode(SelectMode::Edge),
            "mode_face" => self.set_select_mode(SelectMode::Face),
            "mode_body" => self.set_select_mode(SelectMode::Body),
            "mode_all" => self.set_select_mode(SelectMode::All),
            "conv_edge" => self.convert_selection(SelectMode::Edge),
            "conv_body" => self.convert_selection(SelectMode::Body),
            "expand_tangent" => self.expand_picked_tangent_chains(),
            "all_convex" => self.select_all_convex_edges(),
            "group" => {
                if !self.selected_ids.is_empty() {
                    self.exec_cmd(&format!(r#"{{"op":"group","ids":{}}}"#, Self::ids_json(&self.selected_ids)), false);
                }
            }
            "ungroup" => {
                if !self.selected_ids.is_empty() {
                    self.exec_cmd(&format!(r#"{{"op":"ungroup","ids":{}}}"#, Self::ids_json(&self.selected_ids)), false);
                }
            }
            "hide" => {
                if !self.selected_ids.is_empty() {
                    self.exec_cmd(&format!(r#"{{"op":"hide_selected","ids":{}}}"#, Self::ids_json(&self.selected_ids)), false);
                }
            }
            "show_all" => { self.exec_cmd(r#"{"op":"show_all"}"#, false); }
            "isolate" => {
                if self.selected_ids.is_empty() {
                    self.exec_cmd(r#"{"op":"show_all"}"#, false);
                } else {
                    self.exec_cmd(&format!(r#"{{"op":"isolate","ids":{}}}"#, Self::ids_json(&self.selected_ids)), false);
                }
            }
            "toggle_combs" => {
                self.show_combs = !self.show_combs;
                self.set_toast(if self.show_combs { "Auto-Scale 3D Curvature Combs ON" } else { "Curvature Combs OFF" }, false);
            }
            "sh_0" => self.shader_mode = 0,
            a if a.starts_with("mat_") => {
                let key = &a[4..];
                if self.selected_ids.is_empty() {
                    self.set_toast("Select one or more bodies to assign a PBR material", true);
                } else {
                    self.shader_mode = 0;
                    self.exec_cmd(
                        &format!(
                            r#"{{"op":"set_material","ids":{},"material":"{key}"}}"#,
                            Self::ids_json(&self.selected_ids)
                        ),
                        false,
                    );
                }
            }
            "sh_1" => self.shader_mode = 1,
            "sh_3" => self.shader_mode = 3,
            "sh_7" => self.shader_mode = 7,
            "sh_8" => self.shader_mode = 8,
            "sh_9" => self.shader_mode = 9,
            "sh_10" => self.shader_mode = 10,
            "sh_11" => self.shader_mode = if self.shader_mode == 11 { 0 } else { 11 },
            "sh_12" => {
                self.shader_mode = if self.shader_mode == 12 { 0 } else { 12 };
                self.set_toast(
                    if self.shader_mode == 12 {
                        "Class-A Isophote Reflection Contours ON"
                    } else {
                        "Studio Shading restored"
                    },
                    false,
                );
            }
            "toggle_iso_grid" => {
                self.eng.class_a.show_iso_grid = !self.eng.class_a.show_iso_grid;
                self.set_toast(
                    if self.eng.class_a.show_iso_grid {
                        "Parametric U/V Iso-Curve Grid ON"
                    } else {
                        "Parametric U/V Iso-Curve Grid OFF"
                    },
                    false,
                );
            }
            "class_a_analyze" => {
                match self.eng.class_a.analyze_selection(&self.doc, &self.selected_ids) {
                    Ok(msg) => {
                        self.insp_collapsed = false;
                        self.set_toast(msg, false);
                    }
                    Err(e) => self.set_toast(e, true),
                }
            }
            "class_a_fair" => {
                let target_id = self.active_target_body_id();
                if let Some(id) = target_id {
                    let lock = self.eng.class_a.fair_lock_rows;
                    if self.exec_cmd(&format!(r#"{{"op":"fair_class_a","id":{id},"lock_rows":{lock}}}"#), false)
                        && !self.eng.class_a.seam_reports.is_empty()
                    {
                        let _ = self.eng.class_a.analyze_selection(&self.doc, &self.selected_ids);
                    }
                } else {
                    self.set_toast("Select a Class-A Bézier surface first", true);
                }
            }
            "class_a_promote" => {
                if let Some(id) = self.active_target_body_id() {
                    self.exec_cmd(&format!(r#"{{"op":"promote_to_class_a","id":{id},"deg_u":5,"deg_v":5}}"#), false);
                } else {
                    self.set_toast("Select a NURBS surface first", true);
                }
            }
            "class_a_match" => {
                let lv = match self.eng.class_a.match_continuity {
                    Continuity::G0 => "G0",
                    Continuity::G1 => "G1",
                    Continuity::G2 => "G2",
                    Continuity::G3 => "G3",
                };
                if self.selected_ids.len() >= 2 {
                    let a = self.selected_ids[0];
                    let b = self.selected_ids[1];
                    let cmd = format!(
                        r#"{{"op":"match_class_a_pair","target_id":{a},"slave_id":{b},"continuity":"{lv}","beta1":{:.4},"beta2":{:.4},"beta3":{:.4},"fair":{},"lock_opposite":{}}}"#,
                        self.eng.class_a.match_beta1,
                        self.eng.class_a.match_beta2,
                        self.eng.class_a.match_beta3,
                        self.eng.class_a.match_fair_interior,
                        self.eng.class_a.match_lock_opposite
                    );
                    if self.exec_cmd(&cmd, false) {
                        let _ = self.eng.class_a.analyze_selection(&self.doc, &self.selected_ids);
                    }
                } else if let Some(id) = self.active_target_body_id() {
                    let cmd = format!(
                        r#"{{"op":"align_class_a","id":{id},"continuity":"{lv}","mode":"asymmetric","fair":{},"beta1":{:.4}}}"#,
                        self.eng.class_a.match_fair_interior,
                        self.eng.class_a.match_beta1
                    );
                    if self.exec_cmd(&cmd, false) {
                        let _ = self.eng.class_a.analyze_selection(&self.doc, &self.selected_ids);
                    }
                } else {
                    self.set_toast("Select a Class-A seam or 2 surface patches first", true);
                }
            }
            "toggle_rep" => self.shader_mode = if self.shader_mode == 6 { 0 } else { 6 },
            "toggle_wire" => self.show_wire = !self.show_wire,
            "toggle_tan_edges" => {
                self.show_tangent_edges = !self.show_tangent_edges;
                self.set_toast(
                    if self.show_tangent_edges { "CAD Tangent Seam Edges ON" } else { "CAD Tangent Seam Edges OFF" },
                    false,
                );
            }
            "toggle_ortho" => {
                self.cam.ortho = !self.cam.ortho;
                self.set_toast(if self.cam.ortho { "Orthographic Camera" } else { "Perspective Camera" }, false);
            }
            "toggle_theme" => self.toggle_theme_mode(),
            "toggle_nav_mode" => {
                self.nav_mode = self.nav_mode.toggled();
                self.set_toast(
                    match self.nav_mode {
                        crate::widgets::NavWidgetMode::Cube => "Navigator: 3D View Cube",
                        crate::widgets::NavWidgetMode::Compass => "Navigator: 6-Axis View Compass",
                    },
                    false,
                );
            }
            "turn_around" => {
                self.cam.yaw += std::f64::consts::PI;
                self.set_toast("Camera rotated 180°", false);
            }
            "save_view" => self.save_named_view(),
            "measure" => {
                self.create_tool = None;
                self.modal = None;
                self.box_select_mode = false;
                self.measure.toggle();
                self.set_toast(
                    if self.measure.active {
                        "3D Caliper Measure ON (M) — Click 2 points · Esc exits"
                    } else {
                        "3D Caliper Measure OFF"
                    },
                    false,
                );
            }
            "box_select" => {
                self.measure.active = false;
                self.box_select_mode = !self.box_select_mode;
                self.set_toast(
                    if self.box_select_mode {
                        "Box Select Lock ON (V) — LMB Drag ignores gizmos (L→R Window / R→L Crossing)"
                    } else {
                        "Box Select Lock OFF (LMB Drag box-selects off gizmos · MMB orbits)"
                    },
                    false,
                );
            }
            "open_project" => self.open_project_dialog(),
            "save_project" => self.save_project_quick(),
            "select_all" => self.select_all_bodies(),
            "close_tab" => self.request_close_tab(self.active_tab_id),
            "frame" => self.cam.frame_scene_animated(&self.doc, &self.selected_ids),
            "import_step" => self.import_step_dialog(),
            "import_iges" => self.import_iges_dialog(),
            "import_obj" => self.import_obj_dialog(),
            "import_ply" => self.import_ply_dialog(),
            "open_aetherb" => self.import_aetherb_dialog(),
            "exp_aetherb" => self.export_file_dialog("aetherb"),
            "exp_step" => self.export_file_dialog("step"),
            "exp_igs" => self.export_file_dialog("igs"),
            "exp_3mf" => self.export_file_dialog("3mf"),
            "exp_svg" => self.export_file_dialog("svg"),
            "exp_glb" => self.export_file_dialog("glb"),
            "exp_stl" => self.export_file_dialog("stl"),
            "exp_obj" => self.export_file_dialog("obj"),
            "exp_ply" => self.export_file_dialog("ply"),
            "exp_header" => self.export_file_dialog("h"),
            "wb_model" => self.set_workbench(ActiveWorkbench::Modeling),
            "wb_sheet" => self.set_workbench(ActiveWorkbench::SheetMetal),
            "wb_asm" => self.set_workbench(ActiveWorkbench::Assembly),
            "wb_inspect" => self.set_workbench(ActiveWorkbench::Inspect),
            "toggle_formulas" => self.eng.formulas.open = !self.eng.formulas.open,
            "toggle_configs" => self.eng.configs.open = !self.eng.configs.open,
            "gen_3size_family" => {
                let msg = self
                    .eng
                    .configs
                    .generate_three_size_family(&self.doc, &self.eng.formulas);
                self.eng.configs.open = true;
                self.set_toast(msg, false);
            }
            "eval_all_configs" => self.evaluate_all_configurations(),
            "export_configs_csv" => self.export_design_table_csv_dialog(),
            "snap_toggle" => {
                self.snap.enabled = !self.snap.enabled;
                self.active_snap_pt = None;
                let u = self.eng.unit;
                self.set_toast(
                    if self.snap.enabled {
                        format!(
                            "3D Object & Grid Snapping ON ({:.2} {} / {:.0}°)",
                            self.snap.linear_step * u.factor(),
                            u.suffix(),
                            self.snap.angle_step_deg
                        )
                    } else {
                        "3D Snapping OFF (Free precision)".into()
                    },
                    false,
                );
            }
            "gizmo_cycle" => {
                self.gizmo_mode = self.gizmo_mode.next();
                self.set_toast(
                    format!("3D Gizmo Mode: {}", self.gizmo_mode.label()),
                    false,
                );
            }
            "open_snap_popover" => {
                self.open_popover = Some(TopPopover::Snap);
                self.open_ribbon_group = None;
                self.context_menu_pos = None;
                self.popover_opened_this_frame = true;
            }
            "show_shortcuts" => self.eng.shortcuts_open = !self.eng.shortcuts_open,
            "undo" => { self.exec_cmd(r#"{"op":"undo"}"#, false); }
            "redo" => { self.exec_cmd(r#"{"op":"redo"}"#, false); }
            "search" => {
                self.pie_open = false;
                self.open_popover = None;
                self.open_ribbon_group = None;
                self.context_menu_pos = None;
                self.palette_open = true;
                self.popover_opened_this_frame = true;
                self.palette_query.clear();
                self.palette_sel = 0;
            }
            _ => {}
        }
    }

    fn save_selected_asset(&mut self) {
        if self.selected_ids.len() != 1 {
            self.set_toast("Select 1 body to save into Assets Library", true);
            return;
        }
        let id = self.selected_ids[0];
        if self.exec_cmd(&format!(r#"{{"op":"save_asset","id":{id},"category":"User"}}"#), false) {
            self.ol_tab = OutlinerTab::Assets;
            self.ol_collapsed = false;
        }
    }

    fn expand_picked_tangent_chains(&mut self) {
        let Some(pe) = &mut self.picked_edges else { return };
        let Some(b) = self.doc.bodies.iter().find(|x| x.id == pe.body_id) else { return };
        let mut set: Vec<usize> = pe.edge_indices.clone();
        for &ei in &pe.edge_indices {
            if let Some(em) = b.cache.edges_meta.iter().find(|e| e.edge_index == ei) {
                for &c in &em.tangent_chain {
                    if !set.contains(&c) {
                        set.push(c);
                    }
                }
            }
        }
        pe.edge_indices = set;
    }

    fn select_all_convex_edges(&mut self) {
        let Some(pe) = &mut self.picked_edges else { return };
        let Some(b) = self.doc.bodies.iter().find(|x| x.id == pe.body_id) else { return };
        pe.edge_indices = b
            .cache
            .edges_meta
            .iter()
            .filter(|e| e.is_convex)
            .map(|e| e.edge_index)
            .collect();
    }

    /// Returns true if any top-center dismissible viewport status pill is currently visible.
    pub fn has_viewport_status_pills(&self) -> bool {
        self.section_axis != 0
            || self.cplane.is_some()
            || self.cam.ortho
            || self.shader_mode != 0
            || self.show_wire
            || self.measure.active
            || self.box_select_mode
            || self.doc.bodies.iter().any(|b| !b.visible)
    }

    /// Persistent one-click dismissible viewport status pills (Section Cut, CPlane, Ortho,
    /// non-default Shader, Wireframe, Hidden Bodies) displayed cleanly below the CAD Ribbon.
    pub fn show_viewport_status_bar(&mut self, ctx: &egui::Context) {
        let theme = self.theme();
        let u_scale = self.eng.unit.factor();
        let u_lbl = self.eng.unit.suffix();
        let mut pills: Vec<ViewportPill> = Vec::new();
        if self.section_axis != 0 {
            let ax = match self.section_axis {
                1 => "X",
                2 => "Y",
                _ => "Z",
            };
            let sec_lbl = if self.live_section_area > 1e-6 {
                format!(
                    "Section {ax} = {:.2} {u_lbl} · Area {:.2} {u_lbl}²",
                    f64::from(self.section_pos) * u_scale,
                    self.live_section_area * u_scale * u_scale
                )
            } else {
                format!("Section {ax} = {:.2} {u_lbl}", f64::from(self.section_pos) * u_scale)
            };
            pills.push(ViewportPill {
                id: "section",
                label: sec_lbl,
                accent: ORANGE,
                tooltip: "Clear Section Cutaway Plane",
            });
        }
        if let Some(cp) = &self.cplane {
            pills.push(ViewportPill {
                id: "cplane",
                label: format!("CPlane: {}", cp.label),
                accent: TEAL,
                tooltip: "Reset Construction Plane to World XY (Space)",
            });
        }
        if self.cam.ortho {
            pills.push(ViewportPill {
                id: "ortho",
                label: "Orthographic".into(),
                accent: ACCENT,
                tooltip: "Switch back to Perspective Camera",
            });
        }
        if self.shader_mode != 0 {
            let sname = match self.shader_mode {
                1 => "Zebra Stripes",
                3 => "Gauss K",
                4 => "Normals",
                5 => "X-Ray",
                6 => "Rep Colors",
                7 => "Ceramic",
                8 => "Chrome",
                9 => "Mean H",
                10 => "Max κ",
                11 => "Mold Draft",
                12 => "Isophotes",
                _ => "Shader",
            };
            pills.push(ViewportPill {
                id: "shader",
                label: format!("Shader: {sname}"),
                accent: VIOLET,
                tooltip: "Reset Viewport Shading to Studio",
            });
        }
        if self.show_wire {
            pills.push(ViewportPill {
                id: "wire",
                label: "Wireframe".into(),
                accent: GOLD,
                tooltip: "Hide Triangle Wireframe Overlay (W)",
            });
        }
        let hidden_cnt = self.doc.bodies.iter().filter(|b| !b.visible).count();
        if hidden_cnt > 0 {
            pills.push(ViewportPill {
                id: "hidden",
                label: format!("Hidden: {hidden_cnt}"),
                accent: RED,
                tooltip: "Unhide All Bodies (Alt+H)",
            });
        }

        if self.measure.active {
            pills.push(ViewportPill {
                id: "measure",
                label: "Measure Caliper (M)".into(),
                accent: GOLD,
                tooltip: "Exit 3D Point-to-Point Measure Tool (Esc)",
            });
        }
        if self.box_select_mode {
            pills.push(ViewportPill {
                id: "box_sel",
                label: "Box Select (V)".into(),
                accent: GREEN,
                tooltip: "Exit Marquee Box Selection Mode",
            });
        }

        if let Some(dismissed) = show_viewport_status_pills(ctx, &pills, &theme) {
            match dismissed {
                "measure" => {
                    self.measure.active = false;
                    self.measure.first = None;
                    self.measure.hover = None;
                }
                "box_sel" => self.box_select_mode = false,
                "section" => self.section_axis = 0,
                "cplane" => self.cplane = None,
                "ortho" => self.cam.ortho = false,
                "shader" => self.shader_mode = 0,
                "wire" => self.show_wire = false,
                "hidden" => {
                    self.exec_cmd(r#"{"op":"show_all"}"#, false);
                }
                _ => {}
            }
        }
    }

    // ===================== 3. Collapsible Left Browser / Assets Outliner =====================

    pub fn show_outliner(&mut self, ctx: &egui::Context) {
        let theme = self.theme();
        let is_dark = theme.mode == ThemeMode::Dark;
        let top_y = TOP_CHROME_H + 8.0;
        if self.ol_collapsed {
            egui::Area::new(egui::Id::unique("aether_ol_reopen"))
                .anchor(Align2::LEFT_TOP, Vec2::new(12.0, top_y))
                .show(ctx, |ui| {
                    theme.panel_frame(4).show(ui, |ui| {
                        if icon_label_button(ui, &theme, CadIcon::Layers, "Browser ([)", false, None).clicked() {
                            self.ol_collapsed = false;
                        }
                    });
                });
            return;
        }

        let screen = ctx.content_rect();
        let max_ol_w = (screen.width() * 0.38).clamp(240.0, 440.0);
        let default_ol_w = (screen.width() * 0.21).clamp(228.0, 264.0);
        let ol_w = self.ol_width.unwrap_or(default_ol_w).clamp(216.0, max_ol_w);
        let max_ol_h = (screen.height() - top_y - HISTORY_BAR_H - 44.0).max(180.0);
        let default_ol_h = (max_ol_h * 0.78).clamp(220.0_f32.min(max_ol_h), max_ol_h);
        let ol_h = self.ol_height.unwrap_or(default_ol_h).clamp(180.0, max_ol_h);
        let mut new_ol_h = self.ol_height;
        let mut new_ol_w = self.ol_width;

        egui::Area::new(egui::Id::unique("aether_outliner"))
            .anchor(Align2::LEFT_TOP, Vec2::new(12.0, top_y))
            .show(ctx, |ui| {
                theme.panel_frame(8).show(ui, |ui| {
                    ui.set_width(ol_w);
                    ui.set_min_height(ol_h);
                    let content_top = ui.cursor().top();
                    // Crisp SolidCraft-style Browser header band
                    egui::Frame::NONE
                        .fill(theme.panel_header)
                        .stroke(Stroke::new(1.0, theme.divider))
                        .corner_radius(CornerRadius::same(6))
                        .inner_margin(Margin::symmetric(8, 5))
                        .show(ui, |ui| {
                            ui.horizontal(|ui| {
                                ui.label(RichText::new("Browser").strong().size(12.0).color(theme.text));
                                ui.label(
                                    RichText::new(format!("{} bodies", self.doc.bodies.len()))
                                        .size(9.6)
                                        .color(theme.muted),
                                );
                                ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
                                    if icon_button(
                                        ui,
                                        &theme,
                                        CadIcon::ChevronLeft,
                                        20.0,
                                        None,
                                        false,
                                        "Collapse Browser ([)",
                                    )
                                    .clicked()
                                    {
                                        self.ol_collapsed = true;
                                    }
                                });
                            });
                        });

                    // Browser | Features | Assets segmented tabs
                    let feat_n = self.doc.features.len();
                    let has_feat_err = self.doc.features.iter().any(|f| f.status.is_error());
                    let feat_tab_lbl = if feat_n > 0 {
                        format!("Features ({feat_n})")
                    } else {
                        "Features".into()
                    };
                    ui.columns(3, |c| {
                        let s_act = self.ol_tab == OutlinerTab::Scene;
                        if toggle_button(&mut c[0], &theme, "Browser", s_act, theme.accent).clicked() {
                            self.ol_tab = OutlinerTab::Scene;
                        }
                        let f_act = self.ol_tab == OutlinerTab::Features;
                        let f_col = if has_feat_err { RED } else { VIOLET };
                        if toggle_button(&mut c[1], &theme, &feat_tab_lbl, f_act, f_col).clicked() {
                            self.ol_tab = OutlinerTab::Features;
                        }
                        let a_act = self.ol_tab == OutlinerTab::Assets;
                        if toggle_button(&mut c[2], &theme, "Assets", a_act, TEAL).clicked() {
                            self.ol_tab = OutlinerTab::Assets;
                        }
                    });

                    match self.ol_tab {
                        OutlinerTab::Features => {
                            let used_h = (ui.cursor().top() - content_top).max(0.0);
                            let body_h = (ol_h - used_h - 18.0).max(100.0);
                            self.show_features_tab(ui, &theme, body_h);
                        }
                        OutlinerTab::Assets => {
                            let used_h = (ui.cursor().top() - content_top).max(0.0);
                            let body_h = (ol_h - used_h - 18.0).max(100.0);
                            self.show_assets_tab(ui, &theme, body_h);
                        }
                        OutlinerTab::Scene => {
                    // Collapsible Document Nodes (Origin / CPlane, fx Parameters & Named Camera Views)
                    egui::Frame::NONE
                        .fill(theme.row_bg)
                        .stroke(Stroke::new(1.0, theme.divider))
                        .corner_radius(CornerRadius::same(6))
                        .inner_margin(Margin::symmetric(6, 4))
                        .show(ui, |ui| {
                            ui.vertical(|ui| {
                                ui.spacing_mut().item_spacing.y = 3.0;
                                ui.horizontal(|ui| {
                                    let chev = if self.browser_doc_nodes_open {
                                        CadIcon::ChevronDown
                                    } else {
                                        CadIcon::ChevronRight
                                    };
                                    if icon_button(
                                        ui,
                                        &theme,
                                        chev,
                                        16.0,
                                        Some(theme.muted),
                                        false,
                                        "Expand / Collapse Document Nodes (Origin, fx Parameters, Named Views)",
                                    )
                                    .clicked()
                                    {
                                        self.browser_doc_nodes_open = !self.browser_doc_nodes_open;
                                    }
                                    let cp_short = self.cplane.as_ref().map_or("XY", |_| "CPlane");
                                    let summary = format!(
                                        "Document · {cp_short} · {} fx · {} views",
                                        self.eng.formulas.rows.len(),
                                        self.named_views.len()
                                    );
                                    if ui
                                        .add(
                                            egui::Label::new(
                                                RichText::new(summary)
                                                    .size(10.2)
                                                    .strong()
                                                    .color(if self.cplane.is_some() { TEAL } else { theme.text }),
                                            )
                                            .sense(egui::Sense::click()),
                                        )
                                        .on_hover_cursor(egui::CursorIcon::PointingHand)
                                        .clicked()
                                    {
                                        self.browser_doc_nodes_open = !self.browser_doc_nodes_open;
                                    }
                                    ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
                                        if ui
                                            .small_button("+ View")
                                            .on_hover_text("Bookmark current 3D camera viewpoint")
                                            .clicked()
                                        {
                                            self.save_named_view();
                                            self.browser_doc_nodes_open = true;
                                        }
                                    });
                                });

                                if self.browser_doc_nodes_open {
                                    // Origin / CPlane row
                                    ui.horizontal(|ui| {
                                        let (ir, _) = ui.allocate_exact_size(Vec2::splat(15.0), egui::Sense::hover());
                                        paint_studio_icon(ui, ir, StudioIcon::FlatCPlane, None, is_dark, Color32::WHITE);
                                        let cp_lbl = self
                                            .cplane
                                            .as_ref()
                                            .map_or("Origin · World XY", |c| c.label.as_str());
                                        ui.label(RichText::new(cp_lbl).size(10.2).color(if self.cplane.is_some() { TEAL } else { theme.text }));
                                        ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
                                            if ui.small_button(if self.cplane.is_some() { "Reset" } else { "Align" })
                                                .on_hover_text("Align / Reset Construction Plane (Space)")
                                                .clicked()
                                            {
                                                self.toggle_construction_plane();
                                            }
                                        });
                                    });
                                    // Symbolic Parameters (fx) row
                                    ui.horizontal(|ui| {
                                        let (ir, _) = ui.allocate_exact_size(Vec2::splat(15.0), egui::Sense::hover());
                                        paint_studio_icon(ui, ir, StudioIcon::FormulaFx, None, is_dark, Color32::WHITE);
                                        ui.label(RichText::new("Parameters (fx)").size(10.2).color(theme.text));
                                        ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
                                            let cnt = self.eng.formulas.rows.len();
                                            if ui.small_button(format!("{cnt} vars"))
                                                .on_hover_text("Open Symbolic Algebraic Formula Sheet")
                                                .clicked()
                                            {
                                                self.eng.formulas.open = !self.eng.formulas.open;
                                            }
                                        });
                                    });
                                    // Named Camera View Bookmarks
                                    if !self.named_views.is_empty() {
                                        let mut apply_view: Option<usize> = None;
                                        let mut del_view: Option<usize> = None;
                                        ui.horizontal_wrapped(|ui| {
                                            ui.spacing_mut().item_spacing = Vec2::new(4.0, 3.0);
                                            for (vi, nv) in self.named_views.iter().enumerate() {
                                                ui.horizontal(|ui| {
                                                    ui.spacing_mut().item_spacing.x = 1.0;
                                                    if ui
                                                        .small_button(RichText::new(&nv.name).size(9.6).color(theme.accent))
                                                        .on_hover_text("Click to glide camera smoothly to this view")
                                                        .clicked()
                                                    {
                                                        apply_view = Some(vi);
                                                    }
                                                    if ui
                                                        .small_button(RichText::new("×").size(9.0).color(theme.muted))
                                                        .on_hover_text("Delete bookmark")
                                                        .clicked()
                                                    {
                                                        del_view = Some(vi);
                                                    }
                                                });
                                            }
                                        });
                                        if let Some(vi) = apply_view {
                                            self.named_views[vi].apply_animated(&mut self.cam);
                                        }
                                        if let Some(vi) = del_view {
                                            self.named_views.remove(vi);
                                        }
                                    }
                                }
                            });
                        });

                    // Search + inline Clear + Quick Group/Iso/All buttons
                    ui.horizontal(|ui| {
                        ui.spacing_mut().item_spacing.x = 3.0;
                        let has_q = !self.search_query.is_empty();
                        let search_w = (ol_w - if has_q { 138.0 } else { 116.0 }).max(90.0);
                        ui.add(
                            egui::TextEdit::singleline(&mut self.search_query)
                                .desired_width(search_w)
                                .hint_text("Filter bodies..."),
                        );
                        if has_q
                            && icon_button(
                                ui,
                                &theme,
                                CadIcon::Close,
                                18.0,
                                Some(theme.muted),
                                false,
                                "Clear Search Filter",
                            )
                            .clicked()
                        {
                            self.search_query.clear();
                        }
                        if ui.small_button("Grp").on_hover_text("Group Selected (Ctrl+G)").clicked() {
                            self.run_action("group");
                        }
                        if ui.small_button("Iso").on_hover_text("Isolate Selected (.)").clicked() {
                            self.run_action("isolate");
                        }
                        if ui.small_button("All").on_hover_text("Unhide All (Alt+H)").clicked() {
                            self.run_action("show_all");
                        }
                    });

                    // Rep Filter Chips
                    ui.horizontal_wrapped(|ui| {
                        let chips = [
                            (RepFilter::All,     "All"),
                            (RepFilter::Solid,   "Solid"),
                            (RepFilter::Curve,   "Curve"),
                            (RepFilter::Nurbs,   "NURBS"),
                            (RepFilter::Subd,    "SubD"),
                            (RepFilter::Polygon, "Poly"),
                        ];
                        for (rf, lbl) in chips {
                            let active = self.rep_filter == rf;
                            let btn = egui::Button::new(
                                RichText::new(lbl)
                                    .size(9.4)
                                    .strong()
                                    .color(if active { theme.accent_ink } else { theme.muted }),
                            )
                            .fill(if active { theme.accent } else { theme.control_fill })
                            .stroke(Stroke::new(1.0, if active { theme.accent } else { theme.divider }))
                            .corner_radius(CornerRadius::same(10));
                            if ui.add(btn).on_hover_cursor(egui::CursorIcon::PointingHand).clicked() {
                                self.rep_filter = rf;
                            }
                        }
                    });

                    // Scene Tree List (Grouped + Ungrouped)
                    let q = self.search_query.trim().to_lowercase();
                    let matches_filter = |rep: RepInfo| -> bool {
                        match self.rep_filter {
                            RepFilter::All => true,
                            RepFilter::Solid => rep.category == "solid_planar" || rep.category == "solid_curved",
                            RepFilter::Curve => rep.category == "curve",
                            RepFilter::Nurbs => rep.category == "nurbs",
                            RepFilter::Subd => rep.category == "subd",
                            RepFilter::Polygon => rep.category == "polygon",
                        }
                    };

                    let mut groups: BTreeMap<String, Vec<u64>> = BTreeMap::new();
                    let mut ungrouped: Vec<u64> = Vec::new();
                    for b in &self.doc.bodies {
                        let rep = b.kind.rep_info();
                        if !matches_filter(rep) {
                            continue;
                        }
                        if !q.is_empty()
                            && !b.name.to_lowercase().contains(&q)
                            && !rep.pill.to_lowercase().contains(&q)
                            && !b.group.as_deref().unwrap_or("").to_lowercase().contains(&q)
                        {
                            continue;
                        }
                        if let Some(g) = &b.group {
                            groups.entry(g.clone()).or_default().push(b.id);
                        } else {
                            ungrouped.push(b.id);
                        }
                    }

                    let matched_count: usize =
                        groups.values().map(Vec::len).sum::<usize>() + ungrouped.len();
                    let filter_active = !q.is_empty() || self.rep_filter != RepFilter::All;
                    let count_tag = if filter_active {
                        format!("{matched_count}/{}", self.doc.bodies.len())
                    } else {
                        format!("{}", self.doc.bodies.len())
                    };
                    section_header(
                        ui,
                        "Outliner (Shift-Click Multi)",
                        Some((&count_tag, if filter_active { theme.accent } else { theme.muted })),
                    );

                    let mut pending_cmd: Option<String> = None;
                    let mut pending_select: Option<(u64, bool)> = None;
                    let mut pending_select_group: Option<Vec<u64>> = None;
                    let mut pending_rename_start: Option<u64> = None;
                    let mut pending_rename_commit = false;
                    let mut pending_rename_cancel = false;
                    let mut pending_ctx_pos: Option<egui::Pos2> = None;
                    let mut quick_create_tool: Option<CreateTool> = None;
                    let mut quick_open_sketch = false;
                    let mut quick_load_starter = false;
                    let mut reset_filters = false;
                    let shift = ui.input(|i| i.modifiers.shift);

                    let used_h = (ui.cursor().top() - content_top).max(0.0);
                    let scroll_h = (ol_h - used_h - 18.0).max(100.0);
                    ui.allocate_ui(Vec2::new(ol_w, scroll_h), |ui| {
                        egui::ScrollArea::vertical()
                            .id_salt("aether_ol_scene_scroll")
                            .auto_shrink([false, false])
                            .max_height(scroll_h)
                            .show(ui, |ui| {
                            if self.doc.bodies.is_empty() {
                                theme.metric_frame().show(ui, |ui| {
                                    ui.label(
                                        RichText::new("Empty Scene")
                                            .strong()
                                            .size(11.0)
                                            .color(theme.text),
                                    );
                                    ui.label(
                                        RichText::new("Start with a 3D solid, 2D parametric sketch, or starter model.")
                                            .size(9.8)
                                            .color(theme.muted),
                                    );
                                    ui.add_space(4.0);
                                    ui.columns(2, |c| {
                                        if soft_button(&mut c[0], "+ Box", ACCENT).clicked() {
                                            quick_create_tool = Some(CreateTool::Box);
                                        }
                                        if soft_button(&mut c[1], "+ Cylinder", TEAL).clicked() {
                                            quick_create_tool = Some(CreateTool::Cylinder);
                                        }
                                    });
                                    ui.columns(2, |c| {
                                        if accent_button(&mut c[0], "2D Sketch (K)", theme.accent, theme.accent_ink).clicked() {
                                            quick_open_sketch = true;
                                        }
                                        if c[1].button("Load Starter").clicked() {
                                            quick_load_starter = true;
                                        }
                                    });
                                });
                            } else if groups.is_empty() && ungrouped.is_empty() {
                                theme.metric_frame().show(ui, |ui| {
                                    ui.label(
                                        RichText::new("No matching bodies")
                                            .strong()
                                            .size(10.8)
                                            .color(theme.text),
                                    );
                                    ui.label(
                                        RichText::new(format!(
                                            "{} body(s) hidden by current search/type filter.",
                                            self.doc.bodies.len()
                                        ))
                                        .size(9.6)
                                        .color(theme.muted),
                                    );
                                    ui.add_space(3.0);
                                    if soft_button(ui, "Reset Filters", theme.accent).clicked() {
                                        reset_filters = true;
                                    }
                                });
                            }
                            for (gname, member_ids) in &groups {
                                let collapsed = self.collapsed_groups.contains(gname);
                                egui::Frame::NONE
                                    .fill(Color32::from_rgba_unmultiplied(
                                        theme.accent.r(),
                                        theme.accent.g(),
                                        theme.accent.b(),
                                        20,
                                    ))
                                    .stroke(Stroke::new(1.0, theme.divider))
                                    .corner_radius(CornerRadius::same(6))
                                    .inner_margin(Margin::symmetric(6, 3))
                                    .show(ui, |ui| {
                                        ui.horizontal(|ui| {
                                            let chev = if collapsed { CadIcon::ChevronRight } else { CadIcon::ChevronDown };
                                            if icon_button(ui, &theme, chev, 16.0, Some(theme.accent), false, "Toggle Group").clicked() {
                                                if collapsed { self.collapsed_groups.remove(gname); }
                                                else { self.collapsed_groups.insert(gname.clone()); }
                                            }
                                            let (fr, _) = ui.allocate_exact_size(Vec2::splat(13.0), egui::Sense::hover());
                                            paint_icon(ui.painter(), fr, CadIcon::Folder, theme.accent, 1.35);
                                            if ui
                                                .selectable_label(false, RichText::new(format!("{gname} ({})", member_ids.len())).size(10.6).strong().color(theme.text))
                                                .clicked()
                                            {
                                                if collapsed { self.collapsed_groups.remove(gname); }
                                                else { self.collapsed_groups.insert(gname.clone()); }
                                            }
                                            ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
                                                if ui.small_button("Ungrp").on_hover_text("Ungroup").clicked() {
                                                    pending_cmd = Some(format!(r#"{{"op":"ungroup","ids":{}}}"#, Self::ids_json(member_ids)));
                                                }
                                                if ui.small_button("Sel").on_hover_text("Select Group").clicked() {
                                                    pending_select_group = Some(member_ids.clone());
                                                }
                                            });
                                        });
                                    });
                                if !collapsed {
                                    ui.indent(gname, |ui| {
                                        for &bid in member_ids {
                                            self.draw_body_row(
                                                ui,
                                                &theme,
                                                bid,
                                                shift,
                                                &mut pending_select,
                                                &mut pending_cmd,
                                                &mut pending_rename_start,
                                                &mut pending_rename_commit,
                                                &mut pending_rename_cancel,
                                                &mut pending_ctx_pos,
                                            );
                                        }
                                    });
                                }
                            }
                            for &bid in &ungrouped {
                                self.draw_body_row(
                                    ui,
                                    &theme,
                                    bid,
                                    shift,
                                    &mut pending_select,
                                    &mut pending_cmd,
                                    &mut pending_rename_start,
                                    &mut pending_rename_commit,
                                    &mut pending_rename_cancel,
                                    &mut pending_ctx_pos,
                                );
                            }
                        });
                    });

                    if let Some(ids) = pending_select_group {
                        self.selected_ids = ids;
                        self.picked_face = None;
                        self.picked_edges = None;
                        self.picked_cv = None;
                    }
                    if let Some((bid, add)) = pending_select {
                        self.cancel_modal(true);
                        self.create_tool = self.create_tool.filter(|t| t.picks_bodies());
                        self.editing_feature_id = None;
                        self.select_body(bid, add);
                    }
                    if let Some(pos) = pending_ctx_pos {
                        self.context_menu_pos = Some(pos);
                        self.context_menu_opened_this_frame = true;
                    }
                    if pending_rename_commit {
                        self.commit_rename_body();
                    } else if pending_rename_cancel {
                        self.renaming_body_id = None;
                    } else if let Some(bid) = pending_rename_start {
                        self.start_rename_body(bid);
                    }
                    if let Some(cmd) = pending_cmd {
                        self.exec_cmd(&cmd, false);
                    }
                    if reset_filters {
                        self.search_query.clear();
                        self.rep_filter = RepFilter::All;
                    }
                    if let Some(tool) = quick_create_tool {
                        self.open_tool(tool);
                    } else if quick_open_sketch {
                        self.open_sketch_context();
                    } else if quick_load_starter {
                        self.preset_name = "starter".into();
                        self.exec_cmd(r#"{"op":"preset","preset":"starter"}"#, true);
                    }
                        }
                    }

                    // Interactive Bottom & Corner Resize Handle Bar for Left Browser
                    panel_resize_footer(
                        ui,
                        &theme,
                        ol_w,
                        ol_h,
                        180.0,
                        max_ol_h,
                        216.0,
                        max_ol_w,
                        true,
                        &mut new_ol_h,
                        &mut new_ol_w,
                    );
                });
            });
        self.ol_height = new_ol_h;
        self.ol_width = new_ol_w;
    }

    #[allow(clippy::too_many_arguments)]
    fn draw_body_row(
        &mut self,
        ui: &mut egui::Ui,
        theme: &StudioTheme,
        bid: u64,
        shift: bool,
        pending_select: &mut Option<(u64, bool)>,
        pending_cmd: &mut Option<String>,
        pending_rename_start: &mut Option<u64>,
        pending_rename_commit: &mut bool,
        pending_rename_cancel: &mut bool,
        pending_ctx_pos: &mut Option<egui::Pos2>,
    ) {
        let Some(b) = self.doc.bodies.iter().find(|x| x.id == bid).cloned() else {
            return;
        };
        let s_idx = self.selected_ids.iter().position(|&id| id == bid);
        let rep = b.kind.rep_info();
        let (solid_c, _, _) = rep_colors(rep.rgb);
        let is_hovered_3d = self.hover_body_id == Some(bid);
        let row_bg = match s_idx {
            Some(0) => Color32::from_rgba_unmultiplied(theme.accent.r(), theme.accent.g(), theme.accent.b(), 36),
            Some(_) => Color32::from_rgba_unmultiplied(ORANGE.r(), ORANGE.g(), ORANGE.b(), 36),
            None if is_hovered_3d => theme.control_hover_fill,
            None => theme.row_bg,
        };
        let row_stroke = match s_idx {
            Some(0) => Stroke::new(1.0, theme.accent),
            Some(_) => Stroke::new(1.0, ORANGE),
            None if is_hovered_3d => Stroke::new(1.0, TEAL),
            None => Stroke::new(1.0, Color32::TRANSPARENT),
        };

        egui::Frame::NONE
            .fill(row_bg)
            .stroke(row_stroke)
            .corner_radius(CornerRadius::same(6))
            .inner_margin(Margin::symmetric(5, 3))
            .show(ui, |ui| {
                ui.horizontal(|ui| {
                    ui.spacing_mut().item_spacing.x = 4.0;
                    // Crisp HiDPI isometric geometry icon
                    let (sw, _) = ui.allocate_exact_size(Vec2::splat(16.0), egui::Sense::hover());
                    paint_studio_icon(
                        ui,
                        sw,
                        icon_for_body_kind(&b.kind),
                        None,
                        theme.mode == ThemeMode::Dark,
                        if b.visible {
                            Color32::WHITE
                        } else {
                            Color32::from_white_alpha(120)
                        },
                    );
                    if self.renaming_body_id == Some(bid) {
                        let te = ui.add(
                            egui::TextEdit::singleline(&mut self.rename_buf)
                                .desired_width(142.0),
                        );
                        te.request_focus();
                        if ui.input(|i| i.key_pressed(egui::Key::Enter)) {
                            *pending_rename_commit = true;
                        } else if ui.input(|i| i.key_pressed(egui::Key::Escape)) {
                            *pending_rename_cancel = true;
                        }
                    } else {
                        let tag = if s_idx == Some(0) && self.selected_ids.len() == 2 {
                            " [A]"
                        } else if s_idx == Some(1) && self.selected_ids.len() == 2 {
                            " [B]"
                        } else {
                            ""
                        };
                        let name_col = if b.visible { theme.text } else { theme.muted };
                        let name_lbl = egui::Label::new(
                            RichText::new(format!("{}{}", b.name, tag)).size(10.8).color(name_col),
                        )
                        .truncate()
                        .sense(egui::Sense::click());
                        let r = ui
                            .add_sized(Vec2::new(138.0, 18.0), name_lbl)
                            .on_hover_cursor(egui::CursorIcon::PointingHand)
                            .on_hover_text(format!(
                                "{} [{} — {}]\nClick to select · Double-click or F2 to rename · Right-click for menu",
                                b.name, rep.pill, rep.title
                            ));
                        if r.double_clicked() {
                            *pending_rename_start = Some(bid);
                        } else if r.clicked() {
                            *pending_select = Some((bid, shift));
                        } else if r.secondary_clicked() {
                            *pending_select = Some((bid, false));
                            *pending_ctx_pos = ui.ctx().pointer_interact_pos();
                        }
                        // Compact semantic geometry-type indicator dot (full pill shown in Inspector)
                        let (dot_r, dot_resp) = ui.allocate_exact_size(Vec2::splat(10.0), egui::Sense::hover());
                        ui.painter().circle_filled(dot_r.center(), 3.6, solid_c);
                        dot_resp.on_hover_text(format!("{} — {}\n{}", rep.pill, rep.title, rep.math));
                    }
                    ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
                        ui.spacing_mut().item_spacing.x = 2.0;
                        if icon_button(ui, theme, CadIcon::Close, 18.0, Some(theme.muted), false, "Delete Body").clicked() {
                            *pending_cmd = Some(format!(r#"{{"op":"delete","id":{bid}}}"#));
                        }
                        let eye_ic = if b.visible { CadIcon::Eye } else { CadIcon::EyeOff };
                        let eye_tint = if b.visible { Some(theme.text) } else { Some(theme.muted) };
                        if icon_button(ui, theme, eye_ic, 18.0, eye_tint, false, "Hide / Show Body").clicked() {
                            *pending_cmd = Some(format!(r#"{{"op":"set_visible","id":{bid},"visible":{}}}"#, !b.visible));
                        }
                        let lk_ic = if b.locked { CadIcon::Lock } else { CadIcon::Unlock };
                        let lk_tint = if b.locked { Some(ORANGE) } else { Some(theme.muted) };
                        if icon_button(ui, theme, lk_ic, 18.0, lk_tint, false, "Lock / Unlock Body").clicked() {
                            *pending_cmd = Some(format!(r#"{{"op":"set_locked","id":{bid},"locked":{}}}"#, !b.locked));
                        }
                    });
                });
            });
    }

    fn show_features_tab(&mut self, ui: &mut egui::Ui, theme: &StudioTheme, body_h: f32) {
        let tab_top = ui.cursor().top();
        let is_dark = theme.mode == ThemeMode::Dark;
        let feat_count = self.doc.features.len();
        let active_limit = self.doc.rollback_limit.unwrap_or(feat_count).min(feat_count);

        let mut do_rebuild = false;
        let mut open_edit: Option<u64> = None;
        let mut open_edit_sketch: Option<u64> = None;
        let mut toggle_sup: Option<u64> = None;
        let mut del_feat: Option<u64> = None;
        let mut set_rollback: Option<Option<usize>> = None;

        ui.horizontal(|ui| {
            section_header(ui, "Parametric Feature Tree", None);
            ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
                if ui
                    .small_button("↻ Rebuild")
                    .on_hover_text("Replay all active features & re-evaluate fx formulas")
                    .clicked()
                {
                    do_rebuild = true;
                }
                if self.doc.rollback_limit.is_some()
                    && ui
                        .small_button(RichText::new("Roll End").color(GOLD))
                        .on_hover_text("Roll forward past all features")
                        .clicked()
                {
                    set_rollback = Some(None);
                }
            });
        });

        // Compact Active Configuration Switcher inside Browser Features Tab
        let mut switch_cfg_id: Option<u64> = None;
        let cfg_count = self.eng.configs.configs.len();
        let active_cfg_name = self.eng.configs.active_name().to_string();
        let active_cfg_id = self.eng.configs.active_id;
        theme.metric_frame().show(ui, |ui| {
            ui.horizontal(|ui| {
                ui.label(
                    RichText::new("Config:")
                        .size(9.8)
                        .strong()
                        .color(theme.muted),
                );
                egui::ComboBox::from_id_salt("aether_browser_cfg_combo")
                    .selected_text(
                        RichText::new(&active_cfg_name)
                            .size(10.0)
                            .strong()
                            .color(theme.readable_accent(ACCENT)),
                    )
                    .width(106.0)
                    .show_ui(ui, |ui| {
                        for cfg in &self.eng.configs.configs {
                            if ui
                                .selectable_label(cfg.id == active_cfg_id, &cfg.name)
                                .clicked()
                                && cfg.id != active_cfg_id
                            {
                                switch_cfg_id = Some(cfg.id);
                            }
                        }
                    });
                ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
                    if soft_button(ui, &format!("Table ({cfg_count})"), TEAL)
                        .on_hover_text("Open Multi-Variant Design Configurations / Part Family Table")
                        .clicked()
                    {
                        self.eng.configs.open = true;
                    }
                });
            });
        });

        // Base Seed Scene node (rollback step 0)
        theme.metric_frame().show(ui, |ui| {
            ui.horizontal(|ui| {
                ui.label(
                    RichText::new(format!(
                        "Base Seed · {} body(s)",
                        self.doc.feature_seed_bodies.len()
                    ))
                    .size(10.2)
                    .strong()
                    .color(theme.muted),
                );
                ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
                    if feat_count > 0
                        && ui
                            .small_button("|◀")
                            .on_hover_text("Roll back before Feature #1")
                            .clicked()
                    {
                        set_rollback = Some(Some(0));
                    }
                });
            });
        });

        let used = (ui.cursor().top() - tab_top).max(0.0);
        let list_h = (body_h - used).max(80.0);
        if feat_count == 0 {
            ui.allocate_ui(Vec2::new(ui.available_width(), list_h), |ui| {
                ui.add_space(6.0);
                ui.label(
                    RichText::new(
                        "No parametric features recorded yet.\n\nCreate a Box, Cylinder, Sketch Extrude, Fillet, Chamfer, Shell, or Boolean — every step appears here as an editable, formula-bindable feature.",
                    )
                    .size(10.2)
                    .color(theme.muted),
                );
            });
        } else {
            ui.allocate_ui(Vec2::new(ui.available_width(), list_h), |ui| {
                egui::ScrollArea::vertical()
                    .id_salt("aether_ol_features_scroll")
                    .auto_shrink([false, false])
                    .max_height(list_h)
                    .show(ui, |ui| {
                ui.spacing_mut().item_spacing.y = 3.0;
                if active_limit == 0 {
                    draw_rollback_divider(ui, GOLD, "Rollback Bar (Seed)");
                }
                for (idx, feat) in self.doc.features.iter().enumerate() {
                    let is_editing = self.editing_feature_id == Some(feat.id);
                    let is_err = feat.status.is_error();
                    let is_sup = feat.suppressed;
                    let is_rolled = matches!(feat.status, FeatureStatus::RolledBack);
                    let has_fx = feat.has_fx_bindings();

                    let row_bg = if is_err {
                        Color32::from_rgba_unmultiplied(RED.r(), RED.g(), RED.b(), 28)
                    } else if is_editing {
                        Color32::from_rgba_unmultiplied(
                            theme.accent.r(),
                            theme.accent.g(),
                            theme.accent.b(),
                            36,
                        )
                    } else {
                        theme.row_bg
                    };
                    let row_stroke = if is_err {
                        Stroke::new(1.2, RED)
                    } else if is_editing {
                        Stroke::new(1.2, theme.accent)
                    } else {
                        Stroke::new(1.0, theme.divider)
                    };

                    egui::Frame::NONE
                        .fill(row_bg)
                        .stroke(row_stroke)
                        .corner_radius(CornerRadius::same(6))
                        .inner_margin(Margin::symmetric(5, 4))
                        .show(ui, |ui| {
                            ui.horizontal(|ui| {
                                ui.spacing_mut().item_spacing.x = 4.0;
                                let (ic_r, _) =
                                    ui.allocate_exact_size(Vec2::splat(16.0), egui::Sense::hover());
                                paint_studio_icon(
                                    ui,
                                    ic_r,
                                    icon_for_history_op(&feat.op),
                                    None,
                                    is_dark,
                                    if is_sup || is_rolled {
                                        Color32::from_white_alpha(105)
                                    } else {
                                        Color32::WHITE
                                    },
                                );

                                // Status dot
                                let (dot_col, dot_tip) = match &feat.status {
                                    FeatureStatus::Ok => (GREEN, "Active — regenerated cleanly".to_string()),
                                    FeatureStatus::Suppressed => (ORANGE, "Suppressed — skipped during replay".to_string()),
                                    FeatureStatus::RolledBack => (GOLD, "Rolled Back — after active rollback bar".to_string()),
                                    FeatureStatus::Error(e) => (RED, format!("Rebuild Error: {e}")),
                                };
                                let (dr, dresp) =
                                    ui.allocate_exact_size(Vec2::splat(8.0), egui::Sense::hover());
                                ui.painter().circle_filled(dr.center(), 3.2, dot_col);
                                dresp.on_hover_text(dot_tip);

                                let name_col = if is_err {
                                    RED
                                } else if is_sup || is_rolled {
                                    theme.muted
                                } else {
                                    theme.text
                                };
                                let mut rt = RichText::new(format!("{}. {}", idx + 1, feat.name))
                                    .size(10.5)
                                    .color(name_col);
                                if is_sup {
                                    rt = rt.strikethrough();
                                }
                                let lbl_r = ui
                                    .add_sized(
                                        Vec2::new(118.0, 17.0),
                                        egui::Label::new(rt).truncate().sense(egui::Sense::click()),
                                    )
                                    .on_hover_cursor(egui::CursorIcon::PointingHand)
                                    .on_hover_text(format!(
                                        "{}\n{}\nClick to Edit Feature",
                                        feat.recipe.title(),
                                        feat.summary_text()
                                    ));
                                if lbl_r.double_clicked() && feat.recipe.has_editable_sketch() {
                                    open_edit_sketch = Some(feat.id);
                                } else if lbl_r.clicked() {
                                    open_edit = Some(feat.id);
                                }

                                if has_fx {
                                    ui.label(
                                        RichText::new("fx")
                                            .monospace()
                                            .strong()
                                            .size(9.0)
                                            .color(theme.readable_accent(TEAL)),
                                    )
                                    .on_hover_text("Driven by live fx Formula Sheet binding(s)");
                                }
                                if let Some((tnp_txt, is_rebound, is_warn)) = feat.tnp_summary.badge() {
                                    let tnp_col = theme.readable_accent(if is_warn {
                                        RED
                                    } else if is_rebound {
                                        TEAL
                                    } else {
                                        GREEN
                                    });
                                    let tip = if feat.tnp_summary.detail.is_empty() {
                                        "Persistent Topological Naming (ProvenanceDag) tracked"
                                    } else {
                                        feat.tnp_summary.detail.as_str()
                                    };
                                    ui.label(
                                        RichText::new(tnp_txt)
                                            .monospace()
                                            .strong()
                                            .size(8.6)
                                            .color(tnp_col),
                                    )
                                    .on_hover_text(tip);
                                }

                                ui.with_layout(
                                    egui::Layout::right_to_left(egui::Align::Center),
                                    |ui| {
                                        ui.spacing_mut().item_spacing.x = 2.0;
                                        if icon_button(
                                            ui,
                                            theme,
                                            CadIcon::Close,
                                            17.0,
                                            Some(theme.muted),
                                            false,
                                            "Delete Feature",
                                        )
                                        .clicked()
                                        {
                                            del_feat = Some(feat.id);
                                        }
                                        let eye_ic = if is_sup {
                                            CadIcon::EyeOff
                                        } else {
                                            CadIcon::Eye
                                        };
                                        let eye_tint = if is_sup {
                                            Some(ORANGE)
                                        } else {
                                            Some(theme.text)
                                        };
                                        if icon_button(
                                            ui,
                                            theme,
                                            eye_ic,
                                            17.0,
                                            eye_tint,
                                            false,
                                            if is_sup {
                                                "Unsuppress Feature"
                                            } else {
                                                "Suppress Feature"
                                            },
                                        )
                                        .clicked()
                                        {
                                            toggle_sup = Some(feat.id);
                                        }
                                        if feat.recipe.has_editable_sketch()
                                            && icon_button(
                                                ui,
                                                theme,
                                                CadIcon::Sketch,
                                                17.0,
                                                Some(GREEN),
                                                false,
                                                "Edit 2D Sketch Geometry, Constraints & fx Dimensions",
                                            )
                                            .clicked()
                                        {
                                            open_edit_sketch = Some(feat.id);
                                        }
                                    },
                                );
                            });
                            // Compact parameter summary / error line
                            if let Some(err) = feat.status.error_msg() {
                                ui.label(RichText::new(format!("⚠ {err}")).size(9.2).color(RED));
                            } else {
                                ui.label(
                                    RichText::new(feat.summary_text())
                                        .monospace()
                                        .size(9.1)
                                        .color(theme.muted),
                                );
                            }
                        });

                    if self.doc.rollback_limit.is_some() && idx + 1 == active_limit {
                        draw_rollback_divider(ui, GOLD, "Rollback Bar");
                    }
                }
                });
            });
        }

        if let Some(cid) = switch_cfg_id {
            self.activate_configuration(cid);
        } else if do_rebuild {
            self.rebuild_parametric_features();
        }
        if let Some(fid) = open_edit_sketch {
            self.edit_sketch_feature(fid);
        } else if let Some(fid) = open_edit {
            self.open_feature_editor(fid);
        }
        if let Some(fid) = toggle_sup
            && let Some((_, err)) = self.doc.toggle_suppress_feature(fid, &self.eng.formulas)
        {
            self.sync_doc_changed();
            self.set_toast(self.doc.last_message.clone(), err > 0);
        }
        if let Some(fid) = del_feat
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
    }

    fn show_assets_tab(&mut self, ui: &mut egui::Ui, theme: &StudioTheme, body_h: f32) {
        let tab_top = ui.cursor().top();
        section_header(ui, "Reusable Mechanical & User Assets", None);
        if soft_button(ui, "+ Save Selected Body as Asset", TEAL).clicked() {
            self.save_selected_asset();
        }
        let builtins = [
            ("hex_bolt",     "M8 Hex Bolt",            "Fasteners",  "SOLID · BREP"),
            ("flange",       "4-Hole Mounting Flange", "Mechanical", "SOLID · BREP"),
            ("gusset",       "Structural Rib Gusset",  "Brackets",   "SOLID · BREP"),
            ("bearing_ring", "Bearing Race Ring",      "Rotary",     "NURBS"),
            ("slot_plate",   "Slotted Mounting Plate", "Plates",     "SOLID · BREP"),
        ];
        let mut spawn_key: Option<String> = None;
        let mut del_key: Option<String> = None;
        let used = (ui.cursor().top() - tab_top).max(0.0);
        let list_h = (body_h - used).max(80.0);
        ui.allocate_ui(Vec2::new(ui.available_width(), list_h), |ui| {
            egui::ScrollArea::vertical()
                .id_salt("aether_ol_assets_scroll")
                .auto_shrink([false, false])
                .max_height(list_h)
                .show(ui, |ui| {
            for (key, name, cat, pill) in builtins {
                theme.metric_frame().show(ui, |ui| {
                    ui.horizontal(|ui| {
                        if ui.button(RichText::new(name).size(11.0).strong()).clicked() {
                            spawn_key = Some(key.to_string());
                        }
                        ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
                            ui.label(RichText::new(pill).monospace().size(8.8).color(theme.accent));
                            ui.label(RichText::new(cat).size(9.5).color(theme.muted));
                        });
                    });
                });
            }
            for a in &self.doc.custom_assets {
                theme.metric_frame().show(ui, |ui| {
                    ui.horizontal(|ui| {
                        if ui.button(RichText::new(&a.name).size(11.0).strong()).clicked() {
                            spawn_key = Some(a.key.clone());
                        }
                        ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
                            if icon_button(ui, theme, CadIcon::Close, 18.0, Some(theme.muted), false, "Delete Custom Asset").clicked() {
                                del_key = Some(a.key.clone());
                            }
                            ui.label(RichText::new(a.kind.rep_info().pill).monospace().size(8.8).color(TEAL));
                            ui.label(RichText::new(&a.category).size(9.5).color(theme.muted));
                        });
                    });
                });
            }
            });
        });
        if let Some(k) = spawn_key {
            let pos = self.cplane.as_ref().map(|c| c.origin).unwrap_or_default();
            if self.exec_cmd(
                &format!(r#"{{"op":"spawn_asset","key":"{k}","x":{:.4},"y":{:.4},"z":{:.4}}}"#, pos.x, pos.y, pos.z),
                false,
            ) && let Some(last) = self.doc.bodies.last()
            {
                self.select_body(last.id, false);
            }
        }
        if let Some(k) = del_key {
            self.exec_cmd(&format!(r#"{{"op":"delete_asset","key":"{k}"}}"#), false);
        }
    }

    // ===================== 4. Ultra-Clean Top-Right View Navigator =====================

    pub fn show_top_right_rig(&mut self, ctx: &egui::Context) {
        let theme = self.theme();
        let top_y = TOP_CHROME_H + 8.0;
        egui::Area::new(egui::Id::unique("aether_view_rig"))
            .anchor(Align2::RIGHT_TOP, Vec2::new(-12.0, top_y))
            .show(ctx, |ui| {
                theme.panel_frame(5).show(ui, |ui| {
                    match show_view_navigator(ui, &mut self.cam, self.nav_mode, &theme) {
                        NavAction::None => {}
                        NavAction::HomeIso => {
                            self.cam.snap_view_animated("iso");
                            self.cam.frame_scene_animated(&self.doc, &self.selected_ids);
                        }
                        NavAction::TurnAround => {
                            self.cam.turn_around_animated();
                            self.set_toast("Camera rotated 180°", false);
                        }
                        NavAction::ToggleMode => {
                            self.run_action("toggle_nav_mode");
                            self.persist_prefs();
                        }
                    }
                });
            });
    }

    // ===================== 5. Floating Popovers (`Shade` & `File`) =====================

    pub fn show_top_popovers(&mut self, ctx: &egui::Context) {
        let Some(pop) = self.open_popover else {
            return;
        };
        if ctx.input(|i| i.key_pressed(egui::Key::Escape)) {
            self.open_popover = None;
            return;
        }
        let theme = self.theme();
        let u_scale = self.eng.unit.factor();
        let u_lbl = self.eng.unit.suffix();
        let (anchor, offset) = match pop {
            TopPopover::Shade | TopPopover::Snap => {
                (Align2::CENTER_BOTTOM, Vec2::new(0.0, -(HISTORY_BAR_H + 48.0)))
            }
            TopPopover::File => (Align2::LEFT_TOP, Vec2::new(12.0, APP_BAR_H + 6.0)),
        };
        let area_resp = egui::Area::new(egui::Id::unique("aether_top_pop"))
            .anchor(anchor, offset)
            .order(egui::Order::Foreground)
            .show(ctx, |ui| {
                theme.modal_frame(10).show(ui, |ui| match pop {
                    TopPopover::Shade => {
                        ui.set_width(270.0);
                        card_header_band(ui, &theme, "Viewport Display & Theme", Some((self.theme_preset.label(), theme.accent)));

                        // 4-Theme Commercial CAD Palette Switcher
                        ui.columns(2, |c| {
                            if toggle_button(&mut c[0], &theme, "Dark Slate", self.theme_preset == ThemePreset::DarkSlate, theme.accent).clicked() {
                                self.set_theme_preset(ThemePreset::DarkSlate);
                            }
                            if toggle_button(&mut c[1], &theme, "Daylight Studio", self.theme_preset == ThemePreset::DaylightStudio, theme.accent).clicked() {
                                self.set_theme_preset(ThemePreset::DaylightStudio);
                            }
                        });
                        ui.columns(2, |c| {
                            if toggle_button(&mut c[0], &theme, "Graphite Carbon", self.theme_preset == ThemePreset::Graphite, theme.accent).clicked() {
                                self.set_theme_preset(ThemePreset::Graphite);
                            }
                            if toggle_button(&mut c[1], &theme, "CAD Blueprint", self.theme_preset == ThemePreset::Blueprint, theme.accent).clicked() {
                                self.set_theme_preset(ThemePreset::Blueprint);
                            }
                        });
                        hairline(ui, &theme);

                        section_header(ui, "Shading & PBR MatCaps", None);
                        ui.columns(3, |c| {
                            for (idx, (mode, lbl)) in [(0, "Studio PBR"), (7, "Ceramic"), (8, "Chrome")].into_iter().enumerate() {
                                if toggle_button(&mut c[idx], &theme, lbl, self.shader_mode == mode, theme.accent).clicked() {
                                    self.shader_mode = mode;
                                }
                            }
                        });
                        ui.columns(3, |c| {
                            for (idx, (mode, lbl)) in [(6, "Rep Type"), (1, "Zebra"), (5, "X-Ray")].into_iter().enumerate() {
                                if toggle_button(&mut c[idx], &theme, lbl, self.shader_mode == mode, theme.accent).clicked() {
                                    self.shader_mode = mode;
                                }
                            }
                        });

                        if !self.selected_ids.is_empty() {
                            section_header(ui, "Quick PBR Material (Selection)", None);
                            let cur_mat = self
                                .doc
                                .bodies
                                .iter()
                                .find(|x| x.id == self.selected_ids[0])
                                .map(|x| x.material);
                            ui.horizontal_wrapped(|ui| {
                                ui.spacing_mut().item_spacing = Vec2::new(4.0, 4.0);
                                for preset in crate::document::PbrMaterialPreset::ALL {
                                    let is_cur = cur_mat == Some(preset);
                                    let rgb = preset.swatch_rgb();
                                    let col = Color32::from_rgb(
                                        (rgb[0] * 255.0) as u8,
                                        (rgb[1] * 255.0) as u8,
                                        (rgb[2] * 255.0) as u8,
                                    );
                                    let (r, resp) = ui.allocate_exact_size(Vec2::splat(17.5), egui::Sense::click());
                                    ui.painter().circle(
                                        r.center(),
                                        7.2,
                                        col,
                                        Stroke::new(
                                            if is_cur { 2.0 } else { 1.0 },
                                            if is_cur { theme.accent } else { theme.border },
                                        ),
                                    );
                                    // Crisp specular pip for metallic/clearcoat materials
                                    let pbr = preset.pbr_params();
                                    if pbr[0] > 0.5 || pbr[2] > 0.5 {
                                        ui.painter().circle_filled(
                                            r.center() + Vec2::new(-2.2, -2.2),
                                            2.0,
                                            Color32::from_rgba_unmultiplied(255, 255, 255, 175),
                                        );
                                    }
                                    if resp
                                        .on_hover_cursor(egui::CursorIcon::PointingHand)
                                        .on_hover_text(format!(
                                            "{} (M={:.0}% R={:.0}%{})",
                                            preset.label(),
                                            pbr[0] * 100.0,
                                            pbr[1] * 100.0,
                                            if preset.alpha() < 0.99 { " · Glass" } else { "" }
                                        ))
                                        .clicked()
                                    {
                                        self.shader_mode = 0;
                                        self.exec_cmd(
                                            &format!(
                                                r#"{{"op":"set_material","ids":{},"material":"{}"}}"#,
                                                Self::ids_json(&self.selected_ids),
                                                preset.key()
                                            ),
                                            false,
                                        );
                                    }
                                }
                            });
                        }

                        section_header(ui, "MatCap Tint", None);
                        ui.horizontal(|ui| {
                            let tints: [([f32; 3], Color32, &str); 6] = [
                                ([1.0, 1.0, 1.0],  Color32::from_rgb(216, 225, 238), "Neutral Titanium"),
                                ([0.82, 0.92, 1.0], Color32::from_rgb(125, 211, 252), "Arctic Steel"),
                                ([1.0, 0.84, 0.68], Color32::from_rgb(245, 185, 122), "Warm Bronze"),
                                ([0.72, 0.96, 0.82], Color32::from_rgb(94, 234, 212),  "Anodized Jade"),
                                ([0.96, 0.72, 0.78], Color32::from_rgb(253, 164, 175), "Clay Rose"),
                                ([0.86, 0.78, 1.0],  Color32::from_rgb(196, 181, 253), "Studio Violet"),
                            ];
                            for (t, col, tip) in tints {
                                let is_cur = (self.mat_tint[0] - t[0]).abs() < 0.02 && (self.mat_tint[1] - t[1]).abs() < 0.02;
                                let (r, resp) = ui.allocate_exact_size(Vec2::splat(20.0), egui::Sense::click());
                                ui.painter().circle(
                                    r.center(),
                                    8.0,
                                    col,
                                    Stroke::new(if is_cur { 2.0 } else { 1.0 }, if is_cur { theme.accent } else { theme.border }),
                                );
                                if resp.on_hover_cursor(egui::CursorIcon::PointingHand).on_hover_text(tip).clicked() {
                                    self.mat_tint = t;
                                }
                            }
                        });

                        section_header(ui, "Class-A, Curvature & Draft", None);
                        ui.columns(3, |c| {
                            for (idx, (mode, lbl)) in [(12, "Isophotes"), (3, "Gauss K"), (9, "Mean H")].into_iter().enumerate() {
                                let col = if mode == 12 { TEAL } else { VIOLET };
                                if toggle_button(&mut c[idx], &theme, lbl, self.shader_mode == mode, col).clicked() {
                                    self.shader_mode = if self.shader_mode == mode { 0 } else { mode };
                                }
                            }
                        });
                        ui.columns(3, |c| {
                            for (idx, (mode, lbl)) in [(10, "Max κ"), (11, "Draft"), (4, "Normals")].into_iter().enumerate() {
                                let col = if mode == 11 { GREEN } else { theme.accent };
                                if toggle_button(&mut c[idx], &theme, lbl, self.shader_mode == mode, col).clicked() {
                                    self.shader_mode = if self.shader_mode == mode { 0 } else { mode };
                                }
                            }
                        });
                        if matches!(self.shader_mode, 1 | 12) {
                            ui.add(
                                egui::Slider::new(
                                    if self.shader_mode == 1 {
                                        &mut self.eng.class_a.zebra_freq
                                    } else {
                                        &mut self.eng.class_a.isophote_freq
                                    },
                                    4.0..=48.0,
                                )
                                .text("Bands"),
                            );
                            ui.horizontal(|ui| {
                                ui.add(
                                    egui::Slider::new(&mut self.eng.class_a.zebra_angle_deg, 0.0..=180.0)
                                        .suffix("°")
                                        .text("Angle"),
                                );
                                ui.checkbox(&mut self.eng.class_a.zebra_animate, "Sweep");
                            });
                        } else if matches!(self.shader_mode, 3 | 9 | 10) {
                            ui.add(
                                egui::Slider::new(&mut self.eng.class_a.curv_gain, 0.15..=6.0)
                                    .logarithmic(true)
                                    .text("Curv Gain"),
                            );
                        }

                        section_header(ui, "Overlays & Analysis", None);
                        ui.columns(5, |c| {
                            if toggle_button(&mut c[0], &theme, "Edges", self.show_edges, theme.accent).clicked() {
                                self.show_edges = !self.show_edges;
                            }
                            if toggle_button(&mut c[1], &theme, "Tan", self.show_tangent_edges, theme.accent)
                                .on_hover_text("Toggle Smooth Tangent Seam Edges (Fillet & Curved Surface Boundaries)")
                                .clicked()
                            {
                                self.show_tangent_edges = !self.show_tangent_edges;
                            }
                            if toggle_button(&mut c[2], &theme, "Wire", self.show_wire, theme.accent).clicked() {
                                self.show_wire = !self.show_wire;
                            }
                            if toggle_button(&mut c[3], &theme, "CVs", self.show_cage, theme.accent).clicked() {
                                self.show_cage = !self.show_cage;
                            }
                            if toggle_button(&mut c[4], &theme, "Combs", self.show_combs, TEAL).clicked() {
                                self.show_combs = !self.show_combs;
                            }
                        });

                        section_header(
                            ui,
                            "Section Cutaway Plane",
                            Some((
                                &if self.section_axis == 0 {
                                    "Off".into()
                                } else if self.live_section_area > 1e-6 {
                                    format!(
                                        "{:.2} {u_lbl} · A={:.2} {u_lbl}²",
                                        f64::from(self.section_pos) * u_scale,
                                        self.live_section_area * u_scale * u_scale
                                    )
                                } else {
                                    format!("{:.2} {u_lbl}", f64::from(self.section_pos) * u_scale)
                                },
                                ORANGE,
                            )),
                        );
                        ui.columns(4, |c| {
                            for (ax, lbl) in [(0, "Off"), (1, "X"), (2, "Y"), (3, "Z")] {
                                let col = if ax == 0 { theme.accent } else { ORANGE };
                                if toggle_button(&mut c[ax as usize], &theme, lbl, self.section_axis == ax, col).clicked() {
                                    let switched = self.section_axis != ax;
                                    self.section_axis = ax;
                                    if switched && ax != 0 {
                                        let mut mn = DVec3::splat(f64::INFINITY);
                                        let mut mx = DVec3::splat(f64::NEG_INFINITY);
                                        for b in &self.doc.bodies {
                                            if b.visible && !b.cache.positions.is_empty() {
                                                mn = mn.min(b.cache.aabb_min);
                                                mx = mx.max(b.cache.aabb_max);
                                            }
                                        }
                                        if mn.x.is_finite() {
                                            let mid = (mn + mx) * 0.5;
                                            let lo = match ax { 1 => mn.x, 2 => mn.y, _ => mn.z };
                                            let hi = match ax { 1 => mx.x, 2 => mx.y, _ => mx.z };
                                            let cur = f64::from(self.section_pos);
                                            if cur < lo || cur > hi {
                                                self.section_pos = match ax {
                                                    1 => mid.x as f32,
                                                    2 => mid.y as f32,
                                                    _ => mid.z as f32,
                                                };
                                            }
                                        }
                                    }
                                }
                            }
                        });
                        ui.horizontal(|ui| {
                            ui.add(egui::Slider::new(&mut self.section_pos, -12.0..=12.0).show_value(false));
                            if icon_label_button(ui, &theme, CadIcon::Swap, "Flip", false, None).clicked() {
                                self.section_sign *= -1.0;
                            }
                        });
                        if self.section_axis != 0 {
                            ui.label(
                                RichText::new("Tip: Drag the 3D orange arrow on canvas to slide · Click arrow to flip")
                                    .size(9.0)
                                    .color(theme.muted),
                            );
                        }
                    }
                    TopPopover::File => {
                        ui.set_width(252.0);
                        card_header_band(ui, &theme, "Project & CAD / Mesh I/O", Some(("Pure Rust", TEAL)));
                        ui.columns(2, |c| {
                            if accent_button(&mut c[0], "Open .AETHERPROJ", theme.accent, theme.accent_ink).clicked() {
                                self.open_project_dialog();
                            }
                            if soft_button(&mut c[1], "Save .AETHERPROJ", GOLD).clicked() {
                                self.save_project_quick();
                            }
                        });
                        ui.columns(2, |c| {
                            if c[0].button("Open .AETHERB").clicked() {
                                self.import_aetherb_dialog();
                            }
                            if c[1].button("Save .AETHERB").clicked() {
                                self.export_file_dialog("aetherb");
                            }
                        });
                        section_header(ui, "Import Geometry", None);
                        ui.columns(4, |c| {
                            if c[0].button("STEP").clicked() { self.import_step_dialog(); }
                            if c[1].button("IGES").clicked() { self.import_iges_dialog(); }
                            if c[2].button("OBJ").clicked() { self.import_obj_dialog(); }
                            if c[3].button("PLY").clicked() { self.import_ply_dialog(); }
                        });
                        section_header(ui, "Export Exact CAD & Vector", None);
                        ui.columns(3, |c| {
                            if soft_button(&mut c[0], ".STEP", TEAL).clicked() { self.export_file_dialog("step"); }
                            if soft_button(&mut c[1], ".IGES", ACCENT).clicked() { self.export_file_dialog("igs"); }
                            if accent_button(&mut c[2], ".SVG", GOLD, StudioTheme::contrast_ink(GOLD)).clicked() { self.export_file_dialog("svg"); }
                        });
                        section_header(ui, "Export Mesh, 3D Print & C-ABI", None);
                        ui.columns(4, |c| {
                            if c[0].button(".3MF").clicked() { self.export_file_dialog("3mf"); }
                            if c[1].button(".GLB").clicked() { self.export_file_dialog("glb"); }
                            if c[2].button(".STL").clicked() { self.export_file_dialog("stl"); }
                            if c[3].button(".OBJ").clicked() { self.export_file_dialog("obj"); }
                        });
                        ui.columns(2, |c| {
                            if c[0].button(".PLY Binary").clicked() { self.export_file_dialog("ply"); }
                            if c[1].button("aether_kernel.h").clicked() { self.export_file_dialog("h"); }
                        });
                    }
                    TopPopover::Snap => {
                        ui.set_width(276.0);
                        let badge_txt = if self.snap.enabled { "ON" } else { "OFF" };
                        let badge_col = if self.snap.enabled { GREEN } else { RED };
                        card_header_band(ui, &theme, "3D Object Snaps & Gizmo", Some((badge_txt, badge_col)));

                        if toggle_button(
                            ui,
                            &theme,
                            if self.snap.enabled {
                                "3D Snapping Enabled (N)"
                            } else {
                                "3D Snapping Disabled — Click to Enable (N)"
                            },
                            self.snap.enabled,
                            GREEN,
                        )
                        .clicked()
                        {
                            self.snap.enabled = !self.snap.enabled;
                            self.active_snap_pt = None;
                        }

                        section_header(ui, "Object Snap Targets", None);
                        ui.columns(2, |c| {
                            if toggle_button(&mut c[0], &theme, "Vertex / CV (VTX)", self.snap.snap_vertex, GREEN).clicked() {
                                self.snap.snap_vertex = !self.snap.snap_vertex;
                            }
                            if toggle_button(&mut c[1], &theme, "Midpoint (MID)", self.snap.snap_midpoint, TEAL).clicked() {
                                self.snap.snap_midpoint = !self.snap.snap_midpoint;
                            }
                        });
                        ui.columns(2, |c| {
                            if toggle_button(&mut c[0], &theme, "Face Center (CTR)", self.snap.snap_center, ORANGE).clicked() {
                                self.snap.snap_center = !self.snap.snap_center;
                            }
                            if toggle_button(&mut c[1], &theme, "Floor Grid (GRD)", self.snap.snap_grid, ACCENT).clicked() {
                                self.snap.snap_grid = !self.snap.snap_grid;
                            }
                        });

                        section_header(
                            ui,
                            "Linear Step",
                            Some((&format!("{:.2} {u_lbl}", self.snap.linear_step * u_scale), theme.accent)),
                        );
                        ui.columns(5, |c| {
                            for (i, step) in [0.05_f64, 0.10, 0.25, 0.50, 1.00].into_iter().enumerate() {
                                let lbl = format!("{:.2}", step * u_scale);
                                let active = (self.snap.linear_step - step).abs() < 1e-4;
                                if toggle_button(&mut c[i], &theme, &lbl, active, theme.accent).clicked() {
                                    self.snap.linear_step = step;
                                    self.snap.enabled = true;
                                }
                            }
                        });

                        section_header(
                            ui,
                            "Rotation Angle Step",
                            Some((&format!("{:.0}°", self.snap.angle_step_deg), GOLD)),
                        );
                        ui.columns(4, |c| {
                            for (i, deg) in [1.0_f64, 5.0, 15.0, 45.0].into_iter().enumerate() {
                                let lbl = format!("{deg:.0}°");
                                let active = (self.snap.angle_step_deg - deg).abs() < 0.1;
                                if toggle_button(&mut c[i], &theme, &lbl, active, GOLD).clicked() {
                                    self.snap.angle_step_deg = deg;
                                    self.snap.enabled = true;
                                }
                            }
                        });

                        hairline(ui, &theme);
                        section_header(
                            ui,
                            "3D Transform Gizmo Mode",
                            Some((self.gizmo_mode.label(), theme.accent)),
                        );
                        ui.columns(5, |c| {
                            for (i, mode) in [
                                GizmoMode::Universal,
                                GizmoMode::Translate,
                                GizmoMode::Rotate,
                                GizmoMode::Scale,
                                GizmoMode::Off,
                            ]
                            .into_iter()
                            .enumerate()
                            {
                                if toggle_button(&mut c[i], &theme, mode.short_label(), self.gizmo_mode == mode, theme.accent)
                                    .on_hover_text(format!("3D Gizmo: {}", mode.label()))
                                    .clicked()
                                {
                                    self.gizmo_mode = mode;
                                }
                            }
                        });

                        ui.add_space(2.0);
                        ui.label(
                            RichText::new("Hold Shift for 5× fine step · Click any 3D handle to type exact values")
                                .size(9.2)
                                .color(theme.muted),
                        );
                    }
                });
            });
        if !self.popover_opened_this_frame
            && ctx.input(|i| i.pointer.any_pressed())
            && let Some(pos) = ctx.input(|i| i.pointer.interact_pos())
            && !area_resp.response.rect.contains(pos)
        {
            self.open_popover = None;
        }
    }

    // ===================== 6. Auto-Hiding Right Context Inspector =====================

    pub fn show_inspector(&mut self, ctx: &egui::Context) {
        let theme = self.theme();
        let insp_top = TOP_CHROME_H + 124.0;
        if self.insp_collapsed {
            egui::Area::new(egui::Id::unique("aether_insp_reopen"))
                .anchor(Align2::RIGHT_TOP, Vec2::new(-12.0, insp_top))
                .show(ctx, |ui| {
                    theme.panel_frame(4).show(ui, |ui| {
                        if icon_label_button(ui, &theme, CadIcon::ChevronLeft, "Inspector (])", false, None)
                            .on_hover_text("Expand Right Context Inspector (])")
                            .clicked()
                        {
                            self.insp_collapsed = false;
                            self.inspector_pinned = true;
                        }
                    });
                });
            return;
        }
        if !self.inspector_visible() {
            return;
        }
        let is_modal = self.modal.is_some();
        let screen = ctx.content_rect();
        let max_insp_w = (screen.width() * 0.40).clamp(276.0, 460.0);
        let default_insp_w = (screen.width() * 0.23).clamp(264.0, 296.0);
        let insp_w = self.insp_width.unwrap_or(default_insp_w).clamp(248.0, max_insp_w);
        let max_insp_h = (screen.height() - insp_top - HISTORY_BAR_H - 14.0).max(180.0);
        let default_insp_h = (max_insp_h * 0.84).clamp(220.0_f32.min(max_insp_h), max_insp_h);
        let insp_h = self.insp_height.unwrap_or(default_insp_h).clamp(180.0, max_insp_h);
        let mut new_insp_h = self.insp_height;
        let mut new_insp_w = self.insp_width;
        let ctx_title = if is_modal {
            "Live Modal"
        } else if self.measure.active {
            "3D Caliper"
        } else if self.create_tool.is_some() {
            "Create Tool"
        } else if self.editing_feature_id.is_some() {
            "Edit Feature"
        } else if self.eng.workbench != ActiveWorkbench::Modeling {
            self.eng.workbench.title()
        } else {
            "Inspector"
        };
        let mut collapse_now = false;
        egui::Area::new(egui::Id::unique("aether_inspector"))
            .anchor(Align2::RIGHT_TOP, Vec2::new(-12.0, insp_top))
            .show(ctx, |ui| {
                let frame = if is_modal { theme.modal_frame(10) } else { theme.panel_frame(10) };
                frame.show(ui, |ui| {
                    ui.set_width(insp_w);
                    ui.set_min_height(insp_h);
                    let content_top = ui.cursor().top();
                    // Compact Inspector Utility Strip: Context Title · Pin Toggle · Collapse Button
                    ui.horizontal(|ui| {
                        ui.label(
                            RichText::new(ctx_title.to_uppercase())
                                .size(9.4)
                                .strong()
                                .color(theme.muted),
                        );
                        ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
                            if icon_button(
                                ui,
                                &theme,
                                CadIcon::ChevronRight,
                                18.0,
                                Some(theme.muted),
                                false,
                                "Collapse Inspector (])",
                            )
                            .clicked()
                            {
                                collapse_now = true;
                            }
                            let pin_lbl = if self.inspector_pinned { "Pinned" } else { "Auto" };
                            let pin_btn = egui::Button::new(
                                RichText::new(pin_lbl)
                                    .size(9.2)
                                    .strong()
                                    .color(if self.inspector_pinned { theme.accent_ink } else { theme.muted }),
                            )
                            .fill(if self.inspector_pinned { theme.accent } else { theme.control_fill })
                            .stroke(Stroke::new(1.0, if self.inspector_pinned { theme.accent } else { theme.divider }))
                            .corner_radius(CornerRadius::same(4));
                            if ui
                                .add(pin_btn)
                                .on_hover_cursor(egui::CursorIcon::PointingHand)
                                .on_hover_text(if self.inspector_pinned {
                                    "Inspector Pinned Open — click to switch back to Auto-Hide when idle"
                                } else {
                                    "Inspector Auto-Hides when idle — click to Pin open (])"
                                })
                                .clicked()
                            {
                                self.inspector_pinned = !self.inspector_pinned;
                            }
                        });
                    });
                    hairline(ui, &theme);

                    let used_h = (ui.cursor().top() - content_top).max(0.0);
                    let scroll_h = (insp_h - used_h - 18.0).max(100.0);
                    ui.allocate_ui(Vec2::new(insp_w, scroll_h), |ui| {
                        egui::ScrollArea::vertical()
                            .id_salt("aether_insp_scroll")
                            .auto_shrink([false, false])
                            .max_height(scroll_h)
                            .show(ui, |ui| {
                                if is_modal {
                                    self.show_modal_inspector(ui, &theme);
                                } else if self.measure.active {
                                    self.show_measure_inspector(ui, &theme);
                                } else if let Some(tool) = self.create_tool {
                                    self.show_create_tool_inspector(ui, &theme, tool);
                                } else if let Some(fid) = self.editing_feature_id {
                                    self.show_feature_editor_inspector(ui, &theme, fid);
                                } else if self.eng.workbench != ActiveWorkbench::Modeling {
                                    self.show_workbench_inspector(ui, &theme);
                                } else if !self.measure.pinned.is_empty()
                                    && self.selected_ids.is_empty()
                                    && self.picked_face.is_none()
                                    && self.picked_edges.is_none()
                                    && self.picked_cv.is_none()
                                {
                                    self.show_measure_inspector(ui, &theme);
                                } else {
                                    self.show_context_inspector(ui, &theme);
                                }
                            });
                    });

                    // Interactive Bottom & Corner Resize Handle Bar for Right Inspector
                    panel_resize_footer(
                        ui,
                        &theme,
                        insp_w,
                        insp_h,
                        180.0,
                        max_insp_h,
                        248.0,
                        max_insp_w,
                        false,
                        &mut new_insp_h,
                        &mut new_insp_w,
                    );
                });
            });
        self.insp_height = new_insp_h;
        self.insp_width = new_insp_w;
        if collapse_now {
            self.inspector_pinned = false;
            self.insp_collapsed = true;
        }
    }

    /// Renders the live Edit Feature dialog inside the Right Context Inspector, supporting
    /// parameter sliders/drags, persistent `fx` Formula Sheet expression bindings, Suppress,
    /// Rollback, Delete, and deterministic downstream regeneration.
    fn show_feature_editor_inspector(
        &mut self,
        ui: &mut egui::Ui,
        theme: &StudioTheme,
        feat_id: u64,
    ) {
        let Some(feat_idx) = self.doc.features.iter().position(|f| f.id == feat_id) else {
            self.editing_feature_id = None;
            return;
        };

        let mut draft = self.doc.features[feat_idx].clone();
        let unit = self.eng.unit;
        let formulas = self.eng.formulas.clone();

        let (badge_txt, badge_col) = match &draft.status {
            FeatureStatus::Ok if draft.has_fx_bindings() => ("fx LIVE", TEAL),
            FeatureStatus::Ok => ("ACTIVE", GREEN),
            FeatureStatus::Suppressed => ("SUPPRESSED", ORANGE),
            FeatureStatus::RolledBack => ("ROLLED BACK", GOLD),
            FeatureStatus::Error(_) => ("ERROR", RED),
        };
        card_header_band(ui, theme, draft.recipe.title(), Some((badge_txt, badge_col)));

        if let Some(err) = draft.status.error_msg() {
            egui::Frame::NONE
                .fill(Color32::from_rgba_unmultiplied(RED.r(), RED.g(), RED.b(), 26))
                .stroke(Stroke::new(1.0, RED))
                .corner_radius(CornerRadius::same(6))
                .inner_margin(Margin::symmetric(8, 5))
                .show(ui, |ui| {
                    ui.label(RichText::new(format!("⚠ {err}")).size(10.0).color(RED));
                });
            ui.add_space(4.0);
        }

        let mut dirty_meta = false;
        let mut commit_rebuild = false;
        let mut do_edit_sketch = false;
        let mut do_toggle_sup = false;
        let mut do_rollback_here = false;
        let mut do_delete = false;
        let mut do_close = false;

        prop_row(ui, theme, "Feature Name", |ui| {
            let te = ui.add(egui::TextEdit::singleline(&mut draft.name).desired_width(152.0));
            if te.changed() {
                dirty_meta = true;
            }
        });

        if draft.recipe.has_editable_sketch() {
            ui.add_space(3.0);
            if soft_button(ui, "✎ Edit 2D Sketch (Geometry / Constraints / fx)", GREEN).clicked() {
                do_edit_sketch = true;
            }
        }

        hairline(ui, theme);
        section_header(ui, "Parameters & Live fx Bindings", None);

        let salt_base = format!("feat_{feat_id}");
        match &mut draft.recipe {
            FeatureRecipe::CreateBox { w, d, h, x, y, z } => {
                commit_rebuild |= feature_len_fx_row(ui, theme, "Width (X)", "w", w, 0.2..=30.0, unit, &formulas, &mut draft.bindings, &salt_base);
                commit_rebuild |= feature_len_fx_row(ui, theme, "Depth (Y)", "d", d, 0.2..=30.0, unit, &formulas, &mut draft.bindings, &salt_base);
                commit_rebuild |= feature_len_fx_row(ui, theme, "Height (Z)", "h", h, 0.2..=30.0, unit, &formulas, &mut draft.bindings, &salt_base);
                hairline(ui, theme);
                commit_rebuild |= feature_len_fx_row(ui, theme, "Center X", "x", x, -25.0..=25.0, unit, &formulas, &mut draft.bindings, &salt_base);
                commit_rebuild |= feature_len_fx_row(ui, theme, "Center Y", "y", y, -25.0..=25.0, unit, &formulas, &mut draft.bindings, &salt_base);
                commit_rebuild |= feature_len_fx_row(ui, theme, "Base Z", "z", z, -25.0..=25.0, unit, &formulas, &mut draft.bindings, &salt_base);
            }
            FeatureRecipe::CreateCylinder { r, h, x, y, z } => {
                commit_rebuild |= feature_len_fx_row(ui, theme, "Radius", "r", r, 0.15..=15.0, unit, &formulas, &mut draft.bindings, &salt_base);
                commit_rebuild |= feature_len_fx_row(ui, theme, "Height", "h", h, 0.2..=30.0, unit, &formulas, &mut draft.bindings, &salt_base);
                hairline(ui, theme);
                commit_rebuild |= feature_len_fx_row(ui, theme, "Center X", "x", x, -25.0..=25.0, unit, &formulas, &mut draft.bindings, &salt_base);
                commit_rebuild |= feature_len_fx_row(ui, theme, "Center Y", "y", y, -25.0..=25.0, unit, &formulas, &mut draft.bindings, &salt_base);
                commit_rebuild |= feature_len_fx_row(ui, theme, "Base Z", "z", z, -25.0..=25.0, unit, &formulas, &mut draft.bindings, &salt_base);
            }
            FeatureRecipe::CreateSphere { r, x, y, z } => {
                commit_rebuild |= feature_len_fx_row(ui, theme, "Radius", "r", r, 0.2..=15.0, unit, &formulas, &mut draft.bindings, &salt_base);
                hairline(ui, theme);
                commit_rebuild |= feature_len_fx_row(ui, theme, "Center X", "x", x, -25.0..=25.0, unit, &formulas, &mut draft.bindings, &salt_base);
                commit_rebuild |= feature_len_fx_row(ui, theme, "Center Y", "y", y, -25.0..=25.0, unit, &formulas, &mut draft.bindings, &salt_base);
                commit_rebuild |= feature_len_fx_row(ui, theme, "Center Z", "z", z, -25.0..=25.0, unit, &formulas, &mut draft.bindings, &salt_base);
            }
            FeatureRecipe::FilletEdges {
                body_id,
                edges,
                radius,
                radius_end,
                segments,
            } => {
                prop_row(ui, theme, "Target", |ui| {
                    ui.label(RichText::new(format!("Body #{body_id} · {} edge(s)", edges.len())).monospace().size(10.2));
                });
                commit_rebuild |= feature_len_fx_row(
                    ui,
                    theme,
                    if radius_end.is_some() { "Radius Start" } else { "Radius" },
                    "radius",
                    radius,
                    0.02..=5.0,
                    unit,
                    &formulas,
                    &mut draft.bindings,
                    &salt_base,
                );
                let mut is_var = radius_end.is_some();
                prop_row(ui, theme, "Variable R", |ui| {
                    if ui.checkbox(&mut is_var, "Taper Start → End").changed() {
                        *radius_end = if is_var {
                            Some((*radius * 1.8).clamp(0.04, 5.0))
                        } else {
                            None
                        };
                        commit_rebuild = true;
                    }
                });
                if let Some(r1) = radius_end {
                    commit_rebuild |= feature_len_fx_row(ui, theme, "Radius End", "radius_end", r1, 0.02..=5.0, unit, &formulas, &mut draft.bindings, &salt_base);
                }
                prop_row(ui, theme, "Segments", |ui| {
                    let r = ui.add(egui::Slider::new(segments, 6..=24));
                    if r.drag_stopped() || (r.changed() && !r.dragged()) {
                        commit_rebuild = true;
                    }
                });
            }
            FeatureRecipe::ChamferEdges {
                body_id,
                edges,
                d1,
                d2,
            } => {
                prop_row(ui, theme, "Target", |ui| {
                    ui.label(RichText::new(format!("Body #{body_id} · {} edge(s)", edges.len())).monospace().size(10.2));
                });
                commit_rebuild |= feature_len_fx_row(ui, theme, "Dist 1", "d1", d1, 0.02..=5.0, unit, &formulas, &mut draft.bindings, &salt_base);
                commit_rebuild |= feature_len_fx_row(ui, theme, "Dist 2", "d2", d2, 0.02..=5.0, unit, &formulas, &mut draft.bindings, &salt_base);
            }
            FeatureRecipe::PushPull {
                body_id,
                face_index,
                distance,
            } => {
                prop_row(ui, theme, "Target", |ui| {
                    ui.label(RichText::new(format!("Body #{body_id} · Face #{face_index}")).monospace().size(10.2));
                });
                commit_rebuild |= feature_len_fx_row(ui, theme, "Offset", "distance", distance, -10.0..=10.0, unit, &formulas, &mut draft.bindings, &salt_base);
            }
            FeatureRecipe::Shell {
                body_id,
                face_indices,
                thickness,
            } => {
                prop_row(ui, theme, "Target", |ui| {
                    ui.label(RichText::new(format!("Body #{body_id} · {} open face(s)", face_indices.len())).monospace().size(10.2));
                });
                commit_rebuild |= feature_len_fx_row(ui, theme, "Wall Thick", "thickness", thickness, 0.05..=2.0, unit, &formulas, &mut draft.bindings, &salt_base);
            }
            FeatureRecipe::DraftFace {
                body_id,
                face_index,
                angle_deg,
                axis,
            } => {
                prop_row(ui, theme, "Target", |ui| {
                    ui.label(RichText::new(format!("Body #{body_id} · Face #{face_index}")).monospace().size(10.2));
                });
                commit_rebuild |= feature_deg_fx_row(ui, theme, "Draft Angle", "angle_deg", angle_deg, -45.0..=45.0, &formulas, &mut draft.bindings, &salt_base);
                prop_row(ui, theme, "Pull Axis", |ui| {
                    ui.columns(3, |c| {
                        for (i, ax) in ["x", "y", "z"].into_iter().enumerate() {
                            if toggle_button(&mut c[i], theme, &ax.to_uppercase(), axis.eq_ignore_ascii_case(ax), theme.accent).clicked() {
                                *axis = ax.to_string();
                                commit_rebuild = true;
                            }
                        }
                    });
                });
            }
            FeatureRecipe::HoleWizard {
                body_id,
                face_index,
                hole_type,
                diameter,
                depth,
                through_all,
                cbore_diameter,
                cbore_depth,
                csink_diameter,
                csink_angle_deg,
                offset_u,
                offset_v,
            } => {
                prop_row(ui, theme, "Target", |ui| {
                    ui.label(RichText::new(format!("Body #{body_id} · Face #{face_index}")).monospace().size(10.2));
                });
                prop_row(ui, theme, "Hole Type", |ui| {
                    ui.columns(3, |c| {
                        for (i, (k, l)) in [("simple", "Simple"), ("counterbore", "CBore"), ("countersink", "CSink")].into_iter().enumerate() {
                            if toggle_button(&mut c[i], theme, l, hole_type == k, ORANGE).clicked() {
                                *hole_type = k.to_string();
                                commit_rebuild = true;
                            }
                        }
                    });
                });
                commit_rebuild |= feature_len_fx_row(ui, theme, "Bore Ø", "diameter", diameter, 0.08..=20.0, unit, &formulas, &mut draft.bindings, &salt_base);
                prop_row(ui, theme, "Depth Mode", |ui| {
                    if ui.checkbox(through_all, "Through All").changed() {
                        commit_rebuild = true;
                    }
                });
                if !*through_all {
                    commit_rebuild |= feature_len_fx_row(ui, theme, "Depth", "depth", depth, 0.05..=50.0, unit, &formulas, &mut draft.bindings, &salt_base);
                }
                if hole_type == "counterbore" {
                    commit_rebuild |= feature_len_fx_row(ui, theme, "CBore Ø", "cbore_diameter", cbore_diameter, 0.12..=24.0, unit, &formulas, &mut draft.bindings, &salt_base);
                    commit_rebuild |= feature_len_fx_row(ui, theme, "CBore Depth", "cbore_depth", cbore_depth, 0.03..=20.0, unit, &formulas, &mut draft.bindings, &salt_base);
                } else if hole_type == "countersink" {
                    commit_rebuild |= feature_len_fx_row(ui, theme, "CSink Ø", "csink_diameter", csink_diameter, 0.12..=24.0, unit, &formulas, &mut draft.bindings, &salt_base);
                    commit_rebuild |= feature_deg_fx_row(ui, theme, "CSink Angle", "csink_angle_deg", csink_angle_deg, 30.0..=150.0, &formulas, &mut draft.bindings, &salt_base);
                }
                commit_rebuild |= feature_len_fx_row(ui, theme, "Offset U", "offset_u", offset_u, -20.0..=20.0, unit, &formulas, &mut draft.bindings, &salt_base);
                commit_rebuild |= feature_len_fx_row(ui, theme, "Offset V", "offset_v", offset_v, -20.0..=20.0, unit, &formulas, &mut draft.bindings, &salt_base);
            }
            FeatureRecipe::Boolean {
                target_id,
                tool_id,
                bool_op,
                keep_tool,
            } => {
                prop_row(ui, theme, "Bodies", |ui| {
                    ui.label(RichText::new(format!("Target #{target_id} · Tool #{tool_id}")).monospace().size(10.2));
                });
                prop_row(ui, theme, "Operation", |ui| {
                    ui.columns(3, |c| {
                        for (i, (k, l)) in [("union", "Union"), ("difference", "Cut"), ("intersection", "Int")].into_iter().enumerate() {
                            if toggle_button(&mut c[i], theme, l, bool_op == k, theme.accent).clicked() {
                                *bool_op = k.to_string();
                                commit_rebuild = true;
                            }
                        }
                    });
                });
                prop_row(ui, theme, "Keep Tool", |ui| {
                    if ui.checkbox(keep_tool, "Keep tool body").changed() {
                        commit_rebuild = true;
                    }
                });
            }
            FeatureRecipe::PlaneCut {
                body_id,
                axis,
                pos,
                keep,
            } => {
                prop_row(ui, theme, "Target", |ui| {
                    ui.label(RichText::new(format!("Body #{body_id}")).monospace().size(10.2));
                });
                prop_row(ui, theme, "Cut Axis", |ui| {
                    ui.columns(3, |c| {
                        for (i, ax) in ["x", "y", "z"].into_iter().enumerate() {
                            if toggle_button(&mut c[i], theme, &ax.to_uppercase(), axis.eq_ignore_ascii_case(ax), theme.accent).clicked() {
                                *axis = ax.to_string();
                                commit_rebuild = true;
                            }
                        }
                    });
                });
                prop_row(ui, theme, "Keep", |ui| {
                    ui.columns(3, |c| {
                        for (i, (k, l)) in [("both", "Both"), ("neg", "-Half"), ("pos", "+Half")].into_iter().enumerate() {
                            if toggle_button(&mut c[i], theme, l, keep == k, theme.accent).clicked() {
                                *keep = k.to_string();
                                commit_rebuild = true;
                            }
                        }
                    });
                });
                let mut use_custom = pos.is_some();
                prop_row(ui, theme, "Cut Offset", |ui| {
                    if ui.checkbox(&mut use_custom, "Explicit position").changed() {
                        *pos = if use_custom { Some(0.0) } else { None };
                        commit_rebuild = true;
                    }
                });
                if let Some(p_val) = pos {
                    commit_rebuild |= feature_len_fx_row(ui, theme, "Plane Pos", "pos", p_val, -25.0..=25.0, unit, &formulas, &mut draft.bindings, &salt_base);
                }
            }
            FeatureRecipe::Mirror {
                ids,
                plane,
                keep_original,
                union,
            } => {
                prop_row(ui, theme, "Targets", |ui| {
                    ui.label(RichText::new(format!("{} body(s)", ids.len())).monospace().size(10.2));
                });
                prop_row(ui, theme, "Plane", |ui| {
                    ui.columns(3, |c| {
                        for (i, pl) in ["yz", "xz", "xy"].into_iter().enumerate() {
                            if toggle_button(&mut c[i], theme, &pl.to_uppercase(), plane == pl, theme.accent).clicked() {
                                *plane = pl.to_string();
                                commit_rebuild = true;
                            }
                        }
                    });
                });
                prop_row(ui, theme, "Options", |ui| {
                    if ui.checkbox(keep_original, "Keep original").changed() {
                        commit_rebuild = true;
                    }
                    if ui.checkbox(union, "Union halves").changed() {
                        commit_rebuild = true;
                    }
                });
            }
            FeatureRecipe::ArrayLinear {
                count, dx, dy, dz, ..
            } => {
                prop_row(ui, theme, "Count", |ui| {
                    let r = ui.add(egui::Slider::new(count, 2..=16));
                    if r.drag_stopped() || (r.changed() && !r.dragged()) {
                        commit_rebuild = true;
                    }
                });
                commit_rebuild |= feature_len_fx_row(ui, theme, "Step X", "dx", dx, -20.0..=20.0, unit, &formulas, &mut draft.bindings, &salt_base);
                commit_rebuild |= feature_len_fx_row(ui, theme, "Step Y", "dy", dy, -20.0..=20.0, unit, &formulas, &mut draft.bindings, &salt_base);
                commit_rebuild |= feature_len_fx_row(ui, theme, "Step Z", "dz", dz, -20.0..=20.0, unit, &formulas, &mut draft.bindings, &salt_base);
            }
            FeatureRecipe::ArrayRadial {
                count,
                axis,
                total_deg,
                ..
            } => {
                prop_row(ui, theme, "Count", |ui| {
                    let r = ui.add(egui::Slider::new(count, 2..=24));
                    if r.drag_stopped() || (r.changed() && !r.dragged()) {
                        commit_rebuild = true;
                    }
                });
                prop_row(ui, theme, "Axis", |ui| {
                    ui.columns(3, |c| {
                        for (i, ax) in ["x", "y", "z"].into_iter().enumerate() {
                            if toggle_button(&mut c[i], theme, &ax.to_uppercase(), axis.eq_ignore_ascii_case(ax), theme.accent).clicked() {
                                *axis = ax.to_string();
                                commit_rebuild = true;
                            }
                        }
                    });
                });
                commit_rebuild |= feature_deg_fx_row(ui, theme, "Total Angle", "total_deg", total_deg, 15.0..=360.0, &formulas, &mut draft.bindings, &salt_base);
            }
            FeatureRecipe::Translate { dx, dy, dz, .. } => {
                commit_rebuild |= feature_len_fx_row(ui, theme, "Move X", "dx", dx, -30.0..=30.0, unit, &formulas, &mut draft.bindings, &salt_base);
                commit_rebuild |= feature_len_fx_row(ui, theme, "Move Y", "dy", dy, -30.0..=30.0, unit, &formulas, &mut draft.bindings, &salt_base);
                commit_rebuild |= feature_len_fx_row(ui, theme, "Move Z", "dz", dz, -30.0..=30.0, unit, &formulas, &mut draft.bindings, &salt_base);
            }
            FeatureRecipe::Rotate { axis, deg, .. } => {
                prop_row(ui, theme, "Axis", |ui| {
                    ui.columns(3, |c| {
                        for (i, ax) in ["x", "y", "z"].into_iter().enumerate() {
                            if toggle_button(&mut c[i], theme, &ax.to_uppercase(), axis.eq_ignore_ascii_case(ax), theme.accent).clicked() {
                                *axis = ax.to_string();
                                commit_rebuild = true;
                            }
                        }
                    });
                });
                commit_rebuild |= feature_deg_fx_row(ui, theme, "Angle", "deg", deg, -360.0..=360.0, &formulas, &mut draft.bindings, &salt_base);
            }
            FeatureRecipe::Scale { sx, sy, sz, .. } => {
                commit_rebuild |= feature_deg_fx_row(ui, theme, "Scale X", "sx", sx, 0.05..=20.0, &formulas, &mut draft.bindings, &salt_base);
                commit_rebuild |= feature_deg_fx_row(ui, theme, "Scale Y", "sy", sy, 0.05..=20.0, &formulas, &mut draft.bindings, &salt_base);
                commit_rebuild |= feature_deg_fx_row(ui, theme, "Scale Z", "sz", sz, 0.05..=20.0, &formulas, &mut draft.bindings, &salt_base);
            }
            FeatureRecipe::Thicken { body_id, thickness } => {
                prop_row(ui, theme, "Surface", |ui| {
                    ui.label(RichText::new(format!("Body #{body_id}")).monospace().size(10.2));
                });
                commit_rebuild |= feature_len_fx_row(ui, theme, "Thickness", "thickness", thickness, 0.03..=3.0, unit, &formulas, &mut draft.bindings, &salt_base);
            }
            FeatureRecipe::Pipe {
                curve_id,
                radius,
                solid,
            } => {
                prop_row(ui, theme, "Rail Curve", |ui| {
                    ui.label(RichText::new(format!("Curve #{curve_id}")).monospace().size(10.2));
                });
                commit_rebuild |= feature_len_fx_row(ui, theme, "Radius", "radius", radius, 0.04..=4.0, unit, &formulas, &mut draft.bindings, &salt_base);
                prop_row(ui, theme, "Output", |ui| {
                    if ui.checkbox(solid, "Watertight Solid B-Rep").changed() {
                        commit_rebuild = true;
                    }
                });
            }
            FeatureRecipe::ExtrudeCurve {
                body_id,
                depth,
                draft_deg,
                symmetric,
            } => {
                prop_row(ui, theme, "Curve", |ui| {
                    ui.label(RichText::new(format!("Curve #{body_id}")).monospace().size(10.2));
                });
                commit_rebuild |= feature_len_fx_row(ui, theme, "Depth", "depth", depth, 0.05..=25.0, unit, &formulas, &mut draft.bindings, &salt_base);
                commit_rebuild |= feature_deg_fx_row(ui, theme, "Draft", "draft_deg", draft_deg, 0.0..=20.0, &formulas, &mut draft.bindings, &salt_base);
                prop_row(ui, theme, "Direction", |ui| {
                    if ui.checkbox(symmetric, "Symmetric both sides").changed() {
                        commit_rebuild = true;
                    }
                });
            }
            FeatureRecipe::SketchExtrude {
                profiles,
                depth,
                draft_deg,
                symmetric,
                ..
            } => {
                prop_row(ui, theme, "Profiles", |ui| {
                    ui.label(RichText::new(format!("{} closed loop(s)", profiles.len())).monospace().size(10.2));
                });
                commit_rebuild |= feature_len_fx_row(ui, theme, "Depth", "depth", depth, 0.05..=30.0, unit, &formulas, &mut draft.bindings, &salt_base);
                commit_rebuild |= feature_deg_fx_row(ui, theme, "Draft", "draft_deg", draft_deg, 0.0..=20.0, &formulas, &mut draft.bindings, &salt_base);
                prop_row(ui, theme, "Direction", |ui| {
                    if ui.checkbox(symmetric, "Symmetric both sides").changed() {
                        commit_rebuild = true;
                    }
                });
            }
            FeatureRecipe::SketchOnFace {
                body_id,
                face_index,
                depth,
                draft_deg,
                boss,
                ..
            } => {
                prop_row(ui, theme, "Target", |ui| {
                    ui.label(RichText::new(format!("Body #{body_id} · Face #{face_index}")).monospace().size(10.2));
                });
                prop_row(ui, theme, "Operation", |ui| {
                    ui.columns(2, |c| {
                        if toggle_button(&mut c[0], theme, "Boss +", *boss, GREEN).clicked() {
                            *boss = true;
                            commit_rebuild = true;
                        }
                        if toggle_button(&mut c[1], theme, "Pocket −", !*boss, ORANGE).clicked() {
                            *boss = false;
                            commit_rebuild = true;
                        }
                    });
                });
                commit_rebuild |= feature_len_fx_row(ui, theme, "Depth", "depth", depth, 0.05..=20.0, unit, &formulas, &mut draft.bindings, &salt_base);
                commit_rebuild |= feature_deg_fx_row(ui, theme, "Draft", "draft_deg", draft_deg, 0.0..=20.0, &formulas, &mut draft.bindings, &salt_base);
            }
            FeatureRecipe::SketchRevolve { angle_deg, .. } => {
                commit_rebuild |= feature_deg_fx_row(ui, theme, "Sweep Angle", "angle_deg", angle_deg, 15.0..=360.0, &formulas, &mut draft.bindings, &salt_base);
            }
            FeatureRecipe::SketchCurves { .. }
            | FeatureRecipe::SnapshotBodies { .. }
            | FeatureRecipe::ReplaceBodySnapshot { .. }
            | FeatureRecipe::RawCommand { .. } => {
                theme.metric_frame().show(ui, |ui| {
                    ui.label(
                        RichText::new(format!(
                            "Recorded step: {}\nSuppress, roll back, or delete this feature to replay downstream geometry.",
                            draft.summary_text()
                        ))
                        .size(10.0)
                        .color(theme.muted),
                    );
                });
            }
        }

        let sketch_fx_count = draft
            .recipe
            .sketch_snapshot()
            .map_or(0, |s| s.dim_exprs.len());
        if !draft.bindings.is_empty() || sketch_fx_count > 0 {
            hairline(ui, theme);
            ui.label(
                RichText::new("ACTIVE fx FORMULA LINKS")
                    .size(9.0)
                    .strong()
                    .color(TEAL),
            );
            for (k, ex) in &draft.bindings {
                let eval_str = match formulas.eval_expr(ex) {
                    Ok(v) => format!("→ {:.3}", v),
                    Err(e) => format!("⚠ {e}"),
                };
                ui.label(
                    RichText::new(format!("  {k} = {ex}  {eval_str}"))
                        .monospace()
                        .size(9.4)
                        .color(TEAL),
                );
            }
            if let Some(snap) = draft.recipe.sketch_snapshot() {
                for (&ci, ex) in &snap.dim_exprs {
                    let eval_str = match formulas.eval_expr(ex) {
                        Ok(v) => format!("→ {:.3}", v),
                        Err(e) => format!("⚠ {e}"),
                    };
                    ui.label(
                        RichText::new(format!("  sketch.dim#{ci} = {ex}  {eval_str}"))
                            .monospace()
                            .size(9.4)
                            .color(TEAL),
                    );
                }
            }
        }

        // Persistent Topological Naming (ProvenanceDag) Diagnostics & Rebind Card
        let has_tnp = !draft.face_refs.is_empty() || !draft.edge_refs.is_empty();
        let is_topo_recipe = matches!(
            draft.recipe,
            FeatureRecipe::FilletEdges { .. }
                | FeatureRecipe::ChamferEdges { .. }
                | FeatureRecipe::PushPull { .. }
                | FeatureRecipe::Shell { .. }
                | FeatureRecipe::DraftFace { .. }
                | FeatureRecipe::SketchOnFace { .. }
        );
        let mut do_rebind_tnp = false;
        if has_tnp || is_topo_recipe {
            hairline(ui, theme);
            let tnp_badge_col = if draft.tnp_summary.has_unresolved() {
                RED
            } else if draft.tnp_summary.has_rebound() {
                TEAL
            } else {
                GREEN
            };
            let tnp_badge_lbl = if !has_tnp {
                "LEGACY INDEX"
            } else if draft.tnp_summary.has_unresolved() {
                "UNRESOLVED"
            } else if draft.tnp_summary.has_rebound() {
                "REBOUND ↻"
            } else {
                "EXACT DAG ✓"
            };
            section_header(ui, "Topological Naming (TNP)", Some((tnp_badge_lbl, tnp_badge_col)));
            theme.metric_frame().show(ui, |ui| {
                if !draft.tnp_summary.detail.is_empty() {
                    ui.label(
                        RichText::new(&draft.tnp_summary.detail)
                            .monospace()
                            .size(9.2)
                            .color(theme.readable_accent(tnp_badge_col)),
                    );
                }
                for fr in draft.face_refs.iter().take(4) {
                    let lbl = if fr.semantic_label.is_empty() {
                        "face"
                    } else {
                        fr.semantic_label.as_str()
                    };
                    ui.label(
                        RichText::new(format!(
                            "  Face tag#{} '{lbl}' n=({:+.2},{:+.2},{:+.2}) F#{}",
                            fr.origin_tag.0, fr.normal.x, fr.normal.y, fr.normal.z, fr.fallback_index
                        ))
                        .monospace()
                        .size(8.9)
                        .color(theme.muted),
                    );
                }
                for er in draft.edge_refs.iter().take(4) {
                    let la = if er.face_a.semantic_label.is_empty() { "?" } else { er.face_a.semantic_label.as_str() };
                    let lb = if er.face_b.semantic_label.is_empty() { "?" } else { er.face_b.semantic_label.as_str() };
                    ui.label(
                        RichText::new(format!(
                            "  Edge {{{la}∩{lb}}} {} E#{}",
                            if er.is_convex { "convex" } else { "concave" },
                            er.fallback_index
                        ))
                        .monospace()
                        .size(8.9)
                        .color(theme.muted),
                    );
                }
                if draft.edge_refs.len() > 4 {
                    ui.label(
                        RichText::new(format!("  … +{} more persistent edge ref(s)", draft.edge_refs.len() - 4))
                            .size(8.9)
                            .color(theme.muted),
                    );
                }
                let can_rebind = self.picked_face.is_some()
                    || self.picked_edges.as_ref().is_some_and(|p| !p.edge_indices.is_empty());
                if ui
                    .add_enabled(
                        can_rebind,
                        egui::Button::new(RichText::new("Rebind Refs from 3D Selection").size(9.8))
                            .corner_radius(CornerRadius::same(5)),
                    )
                    .on_hover_text("Pick face(s) or edge(s) in the 3D viewport, then click to re-capture ProvenanceDag refs")
                    .clicked()
                {
                    do_rebind_tnp = true;
                }
            });
        }

        hairline(ui, theme);
        ui.columns(3, |c| {
            let sup_lbl = if draft.suppressed { "Unsuppress" } else { "Suppress" };
            if soft_button(&mut c[0], sup_lbl, ORANGE).clicked() {
                do_toggle_sup = true;
            }
            if soft_button(&mut c[1], "Roll Here", GOLD).clicked() {
                do_rollback_here = true;
            }
            if soft_button(&mut c[2], "Delete", RED).clicked() {
                do_delete = true;
            }
        });

        let (do_rebuild_btn, cancel_btn) = dialog_footer(ui, theme, "Rebuild", theme.accent);
        if cancel_btn {
            do_close = true;
        }

        if commit_rebuild || do_rebuild_btn {
            let fname = draft.name.clone();
            self.doc.push_feature_edit_undo("feature_edit", format!("Edit {fname}"));
            self.doc.features[feat_idx] = draft;
            self.rebuild_parametric_features();
        } else if dirty_meta {
            self.doc.features[feat_idx].name = draft.name;
        }

        if do_rebind_tnp {
            let (new_bid, f_idxs, e_idxs) = if let Some(pe) = &self.picked_edges {
                (Some(pe.body_id), Vec::new(), pe.edge_indices.clone())
            } else if let Some(pf) = &self.picked_face {
                (Some(pf.body_id), pf.all_indices(), Vec::new())
            } else {
                (None, Vec::new(), Vec::new())
            };
            match self.doc.rebind_feature_tnp_refs(
                feat_id,
                new_bid,
                &f_idxs,
                &e_idxs,
                &self.eng.formulas,
            ) {
                Ok((_, err)) => {
                    self.sync_doc_changed();
                    self.set_toast(self.doc.last_message.clone(), err > 0);
                }
                Err(e) => self.set_toast(e, true),
            }
            return;
        }
        if do_edit_sketch {
            self.edit_sketch_feature(feat_id);
            return;
        }
        if do_toggle_sup
            && let Some((_, err)) = self.doc.toggle_suppress_feature(feat_id, &self.eng.formulas)
        {
            self.sync_doc_changed();
            self.set_toast(self.doc.last_message.clone(), err > 0);
        }
        if do_rollback_here {
            let (_, err) = self.doc.set_rollback_limit(Some(feat_idx + 1), &self.eng.formulas);
            self.sync_doc_changed();
            self.set_toast(self.doc.last_message.clone(), err > 0);
        }
        if do_delete
            && let Some((_, err)) = self.doc.delete_feature(feat_id, &self.eng.formulas)
        {
            self.editing_feature_id = None;
            self.sync_doc_changed();
            self.set_toast(self.doc.last_message.clone(), err > 0);
        }
        if do_close {
            self.editing_feature_id = None;
        }
    }

    fn show_modal_inspector(&mut self, ui: &mut egui::Ui, theme: &StudioTheme) {
        let mut do_confirm = false;
        let mut do_cancel = false;
        let unit = self.eng.unit;
        let u_scale = unit.factor();
        let u_lbl = unit.suffix();
        if let Some(m) = &mut self.modal {
            let focus = std::mem::take(&mut m.focus_num);
            let is_cv = matches!(m.kind, ModalKind::MoveCv { .. });
            match &mut m.kind {
                ModalKind::Move { axis, vec, value, .. } | ModalKind::MoveCv { axis, vec, value, .. } => {
                    card_header_band(ui, theme, if is_cv { "Live 3D CV Drag (G)" } else { "Move Command (G)" }, Some((axis.label(), theme.accent)));
                    ui.columns(4, |c| {
                        for (i, ax) in [ModalAxis::Free, ModalAxis::X, ModalAxis::Y, ModalAxis::Z].into_iter().enumerate() {
                            if toggle_button(&mut c[i], theme, ax.label(), *axis == ax, theme.accent).clicked() {
                                *axis = ax;
                            }
                        }
                    });
                    let mut dv = *value;
                    let resp = unit_drag(ui, &mut dv, 0.05, None, "Dist: ", unit, true);
                    if focus { resp.request_focus(); }
                    if resp.changed() {
                        *value = dv;
                        *vec = match *axis {
                            ModalAxis::Y => DVec3::new(0.0, dv, 0.0),
                            ModalAxis::Z => DVec3::new(0.0, 0.0, dv),
                            _ => DVec3::new(dv, 0.0, 0.0),
                        };
                    }
                    theme.metric_frame().show(ui, |ui| {
                        ui.label(
                            RichText::new(format!(
                                "Δ ({:.2}, {:.2}, {:.2}) {u_lbl}",
                                vec.x * u_scale,
                                vec.y * u_scale,
                                vec.z * u_scale
                            ))
                            .monospace(),
                        );
                    });
                }
                ModalKind::Rotate { axis, deg, .. } => {
                    card_header_band(ui, theme, "Rotate Command (R)", Some((axis.label(), theme.accent)));
                    ui.columns(3, |c| {
                        for (i, ax) in [ModalAxis::X, ModalAxis::Y, ModalAxis::Z].into_iter().enumerate() {
                            if toggle_button(&mut c[i], theme, ax.label(), *axis == ax, theme.accent).clicked() {
                                *axis = ax;
                            }
                        }
                    });
                    let resp = ui.add(egui::DragValue::new(deg).speed(1.0).suffix("°"));
                    if focus { resp.request_focus(); }
                    ui.columns(3, |c| {
                        if c[0].button("-90°").clicked() { *deg = -90.0; }
                        if c[1].button("+45°").clicked() { *deg = 45.0; }
                        if c[2].button("+90°").clicked() { *deg = 90.0; }
                    });
                }
                ModalKind::Scale { axis, factor, .. } => {
                    card_header_band(ui, theme, "Scale Command (S)", Some((axis.label(), theme.accent)));
                    ui.columns(4, |c| {
                        for (i, ax) in [ModalAxis::Xyz, ModalAxis::X, ModalAxis::Y, ModalAxis::Z].into_iter().enumerate() {
                            if toggle_button(&mut c[i], theme, ax.label(), *axis == ax, theme.accent).clicked() {
                                *axis = ax;
                            }
                        }
                    });
                    let resp = ui.add(egui::DragValue::new(factor).speed(0.02).range(0.05..=20.0).suffix("×"));
                    if focus { resp.request_focus(); }
                }
                ModalKind::Bevel { edges, value, end_value, segments, .. } => {
                    let is_fil = *value >= 0.0;
                    let is_var = is_fil && end_value.is_some();
                    card_header_band(
                        ui,
                        theme,
                        if is_var {
                            "Variable-Radius Fillet (B+)"
                        } else if is_fil {
                            "Rolling-Ball Fillet (B+)"
                        } else {
                            "Bevel Chamfer (B−)"
                        },
                        Some((&format!("{} edge(s)", edges.len()), GOLD)),
                    );
                    let resp = unit_drag(
                        ui,
                        value,
                        0.01,
                        Some(-1.5..=1.5),
                        if is_var {
                            "R0 = "
                        } else if is_fil {
                            "R = "
                        } else {
                            "d = "
                        },
                        unit,
                        true,
                    );
                    if focus { resp.request_focus(); }
                    if is_fil {
                        let mut var_on = end_value.is_some();
                        ui.horizontal(|ui| {
                            if ui.checkbox(&mut var_on, "Variable Radius (R0 → R1)").changed() {
                                *end_value = if var_on {
                                    Some((*value * 1.8).clamp(0.05, 1.5))
                                } else {
                                    None
                                };
                            }
                        });
                        if let Some(r1) = end_value {
                            ui.horizontal(|ui| {
                                unit_drag(ui, r1, 0.01, Some(0.02..=1.5), "R1 = ", unit, true);
                                if ui.small_button("⇄").on_hover_text("Swap R0 ↔ R1").clicked() {
                                    let tmp = *value;
                                    *value = *r1;
                                    *r1 = tmp.max(0.02);
                                }
                            });
                        }
                    }
                    ui.add(egui::Slider::new(segments, 8..=24).step_by(2.0).text("Arc Segs (D)"));
                    ui.columns(2, |c| {
                        if toggle_button(&mut c[0], theme, "Fillet (+)", is_fil, theme.accent).clicked() {
                            *value = value.abs().max(0.20);
                        }
                        if toggle_button(&mut c[1], theme, "Chamfer (−)", !is_fil, GOLD).clicked() {
                            *value = -(value.abs().max(0.20));
                            *end_value = None;
                        }
                    });
                }
                ModalKind::PushPull { face_index, value, .. } => {
                    card_header_band(ui, theme, &format!("Push / Pull Face #{face_index} (E)"), Some(("Direct", ORANGE)));
                    let resp = unit_drag(ui, value, 0.05, None, "Offset: ", unit, true);
                    if focus { resp.request_focus(); }
                }
                ModalKind::Shell { face_indices, thickness, .. } => {
                    let hdr = if face_indices.len() > 1 {
                        format!("Shell Hollow ({} Open Faces) (O)", face_indices.len())
                    } else {
                        format!("Shell Hollow Face #{} (O)", face_indices.first().copied().unwrap_or(0))
                    };
                    card_header_band(ui, theme, &hdr, Some(("TNP", ORANGE)));
                    let resp = unit_drag(ui, thickness, 0.02, Some(0.05..=2.0), "Wall: ", unit, true);
                    if focus { resp.request_focus(); }
                }
                ModalKind::Draft { face_index, pull_axis, angle_deg, .. } => {
                    card_header_band(ui, theme, &format!("Mold Draft Face #{face_index}"), Some((pull_axis.label(), GOLD)));
                    ui.columns(3, |c| {
                        for (i, ax) in [ModalAxis::X, ModalAxis::Y, ModalAxis::Z].into_iter().enumerate() {
                            if toggle_button(&mut c[i], theme, ax.label(), *pull_axis == ax, GOLD).clicked() {
                                *pull_axis = ax;
                            }
                        }
                    });
                    let resp = ui.add(egui::DragValue::new(angle_deg).speed(0.5).range(-35.0..=35.0).suffix("°"));
                    if focus { resp.request_focus(); }
                    ui.columns(4, |c| {
                        for (i, a) in [-5.0_f64, 2.0, 5.0, 10.0].into_iter().enumerate() {
                            if c[i].button(format!("{a:+.0}°")).clicked() {
                                *angle_deg = a;
                            }
                        }
                    });
                }
                ModalKind::ExtrudeCurve { depth, draft_deg, .. } => {
                    card_header_band(ui, theme, "Extrude Closed Curve (E)", Some(("B-Rep", TEAL)));
                    let resp = unit_drag(ui, depth, 0.05, Some(0.1..=20.0), "Depth: ", unit, true);
                    if focus { resp.request_focus(); }
                    ui.add(egui::Slider::new(draft_deg, 0.0..=15.0).text("Draft°"));
                }
                ModalKind::Pipe { radius, .. } => {
                    card_header_band(ui, theme, "NURBS Pipe Along Curve (P)", Some(("Bishop RMF", TEAL)));
                    let resp = unit_drag(ui, radius, 0.02, Some(0.05..=3.0), "Radius: ", unit, true);
                    if focus { resp.request_focus(); }
                }
                ModalKind::OffsetCurve { distance, .. } => {
                    card_header_band(ui, theme, "Offset 3D Curve (O)", Some(("NURBS", TEAL)));
                    let resp = unit_drag(ui, distance, 0.02, Some(-6.0..=6.0), "Offset: ", unit, true);
                    if focus { resp.request_focus(); }
                }
            }
            hairline(ui, theme);
            ui.columns(2, |c| {
                if accent_button(&mut c[0], "OK (RMB / Enter)", GREEN, StudioTheme::contrast_ink(GREEN)).clicked() {
                    do_confirm = true;
                }
                if accent_button(&mut c[1], "Cancel (Esc)", Color32::from_rgba_unmultiplied(RED.r(), RED.g(), RED.b(), 36), RED).clicked() {
                    do_cancel = true;
                }
            });
        }
        if do_confirm { self.confirm_modal(); }
        if do_cancel { self.cancel_modal(false); }
    }

    fn show_measure_inspector(&mut self, ui: &mut egui::Ui, theme: &StudioTheme) {
        let u = self.eng.unit;
        let us = u.factor();
        let ul = u.suffix();
        card_header_band(
            ui,
            theme,
            "3D Caliper & Measure (M)",
            Some((if self.measure.active { "SNAPPING" } else { "PINNED" }, GOLD)),
        );
        ui.label(
            RichText::new(if self.measure.active {
                if self.measure.first.is_some() {
                    "Click Point B to pin measurement · RMB clears Point A · Esc exits"
                } else {
                    "Hover any Vertex, Edge Midpoint, Face Center or Surface & click Point A"
                }
            } else {
                "Pinned 3D measurements stay visible while modeling. Press M to add more."
            })
            .size(10.0)
            .color(theme.muted),
        );
        ui.checkbox(&mut self.measure.show_components, "Show ΔX / ΔY / ΔZ Projection Legs");

        if let (Some(a), Some(h)) = (self.measure.first, self.measure.hover) {
            let d = (h.pos - a.pos) * us;
            let dist = d.length();
            let elev = d.z.atan2(d.x.hypot(d.y)).to_degrees();
            theme.metric_frame().show(ui, |ui| {
                ui.label(RichText::new(format!("Live D = {dist:.3} {ul}")).monospace().strong().size(12.2).color(GOLD));
                ui.label(
                    RichText::new(format!("ΔX {:+.3}   ΔY {:+.3}   ΔZ {:+.3} {ul}", d.x, d.y, d.z))
                        .monospace()
                        .size(9.8)
                        .color(theme.text),
                );
                ui.label(
                    RichText::new(format!("Elevation: {elev:+.1}°  ·  {} → {}", a.kind.label(), h.kind.label()))
                        .size(9.5)
                        .color(TEAL),
                );
            });
        }

        if !self.measure.pinned.is_empty() {
            section_header(
                ui,
                "Pinned Measurements",
                Some((&format!("{}", self.measure.pinned.len()), GOLD)),
            );
            let mut del_idx: Option<usize> = None;
            for (i, m) in self.measure.pinned.iter().enumerate() {
                let d = m.delta() * us;
                let dist = m.distance() * us;
                let elev = m.elevation_angle_deg();
                theme.metric_frame().show(ui, |ui| {
                    ui.horizontal(|ui| {
                        ui.label(RichText::new(format!("M{}: {:.3} {ul}", i + 1, dist)).monospace().strong().size(10.8).color(GOLD));
                        ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
                            if ui.small_button("×").on_hover_text("Remove measurement").clicked() {
                                del_idx = Some(i);
                            }
                            ui.label(RichText::new(format!("{elev:+.1}°")).monospace().size(9.4).color(TEAL));
                        });
                    });
                    ui.label(
                        RichText::new(format!("ΔX {:+.2} · ΔY {:+.2} · ΔZ {:+.2} {ul}", d.x, d.y, d.z))
                            .monospace()
                            .size(9.4)
                            .color(theme.muted),
                    );
                });
            }
            if let Some(i) = del_idx {
                self.measure.pinned.remove(i);
            }
        }

        hairline(ui, theme);
        ui.columns(2, |c| {
            if accent_button(
                &mut c[0],
                if self.measure.active { "Done (Esc)" } else { "Measure (M)" },
                if self.measure.active { GREEN } else { theme.accent },
                if self.measure.active { StudioTheme::contrast_ink(GREEN) } else { theme.accent_ink },
            )
            .clicked()
            {
                self.measure.toggle();
            }
            if accent_button(&mut c[1], "Clear All", theme.control_fill, theme.text).clicked() {
                self.measure.clear_all();
            }
        });
    }

    fn show_create_tool_inspector(&mut self, ui: &mut egui::Ui, theme: &StudioTheme, tool: CreateTool) {
        if self.show_surface_tool_panel(ui, theme, tool) {
            return;
        }
        if let Some(cp) = &self.cplane {
            ui.label(RichText::new(format!("Active CPlane: {} (Space resets)", cp.label)).size(10.0).color(TEAL));
        }
        let cp_str = self.cplane_json_fields();
        let unit = self.eng.unit;
        let formulas = &self.eng.formulas;
        let mut submit_json: Option<(String, bool)> = None; // (cmd, select_last)
        let cancel_tool;

        match tool {
            CreateTool::CurveSpline => {
                card_header_band(ui, theme, "3D PolySpline Curve", Some(("CURVE · 3D", TEAL)));
                prop_row(ui, theme, "Span", |ui| unit_slider_fx(ui, &mut self.params.curve_len, 1.0..=14.0, unit, formulas, "spline_len"));
                prop_row(ui, theme, "Wave Amp", |ui| unit_slider_fx(ui, &mut self.params.curve_amp, 0.0..=3.0, unit, formulas, "spline_amp"));
                let (c, ok) = dialog_footer(ui, theme, "Create Spline", theme.accent);
                cancel_tool = c;
                if ok {
                    submit_json = Some((format!(r#"{{"op":"create_curve","kind":"spline","len":{:.3},"amp":{:.3}{cp_str}}}"#, self.params.curve_len, self.params.curve_amp), true));
                }
            }
            CreateTool::CurveCircle => {
                card_header_band(ui, theme, "Rational NURBS Circle", Some(("CURVE · REGION", TEAL)));
                prop_row(ui, theme, "Radius", |ui| unit_slider_fx(ui, &mut self.params.curve_r, 0.2..=10.0, unit, formulas, "circle_r"));
                let (c, ok) = dialog_footer(ui, theme, "Create Circle", theme.accent);
                cancel_tool = c;
                if ok {
                    submit_json = Some((format!(r#"{{"op":"create_curve","kind":"circle","r":{:.3}{cp_str}}}"#, self.params.curve_r), true));
                }
            }
            CreateTool::CurveSlot => {
                card_header_band(ui, theme, "Rounded Slot Curve", Some(("CURVE · REGION", TEAL)));
                prop_row(ui, theme, "Length", |ui| unit_slider_fx(ui, &mut self.params.curve_len, 1.0..=14.0, unit, formulas, "slot_len"));
                prop_row(ui, theme, "Width", |ui| unit_slider_fx(ui, &mut self.params.curve_w, 0.3..=5.0, unit, formulas, "slot_w"));
                let (c, ok) = dialog_footer(ui, theme, "Create Slot", theme.accent);
                cancel_tool = c;
                if ok {
                    submit_json = Some((format!(r#"{{"op":"create_curve","kind":"slot","len":{:.3},"w":{:.3}{cp_str}}}"#, self.params.curve_len, self.params.curve_w), true));
                }
            }
            CreateTool::CurveLine => {
                card_header_band(ui, theme, "Line / Rect / Arc / Helix", Some(("CURVE · 3D", TEAL)));
                prop_row(ui, theme, "Curve Type", |ui| {
                    egui::ComboBox::from_id_salt("csub_combo")
                        .width(156.0)
                        .selected_text(&self.params.curve_subkind)
                        .show_ui(ui, |ui| {
                            ui.selectable_value(&mut self.params.curve_subkind, "rect".into(), "Closed Rectangle");
                            ui.selectable_value(&mut self.params.curve_subkind, "arc".into(), "Smooth Circular Arc");
                            ui.selectable_value(&mut self.params.curve_subkind, "helix".into(), "3D Spiral Helix");
                            ui.selectable_value(&mut self.params.curve_subkind, "line".into(), "Straight Line");
                        });
                });
                prop_row(ui, theme, "Size / R", |ui| unit_slider_fx(ui, &mut self.params.curve_r, 0.4..=8.0, unit, formulas, "line_r"));
                prop_row(ui, theme, "Turns", |ui| ui.add(egui::Slider::new(&mut self.params.curve_turns, 0.5..=5.0)));
                let (c, ok) = dialog_footer(ui, theme, "Create Curve", theme.accent);
                cancel_tool = c;
                if ok {
                    let r = self.params.curve_r;
                    submit_json = Some((format!(
                        r#"{{"op":"create_curve","kind":"{}","r":{r:.3},"w":{:.3},"h":{:.3},"len":{:.3},"turns":{:.2},"sweep_deg":{:.1}{cp_str}}}"#,
                        self.params.curve_subkind, r * 2.0, r * 1.3, r * 2.2, self.params.curve_turns, (self.params.curve_turns * 60.0).max(30.0)
                    ), true));
                }
            }
            CreateTool::Box => {
                card_header_band(ui, theme, "Create B-Rep Box", Some(("Live Preview", ACCENT)));
                prop_row(ui, theme, "Width (X)", |ui| unit_slider_fx(ui, &mut self.params.box_w, 0.4..=12.0, unit, formulas, "box_w"));
                prop_row(ui, theme, "Depth (Y)", |ui| unit_slider_fx(ui, &mut self.params.box_d, 0.4..=12.0, unit, formulas, "box_d"));
                prop_row(ui, theme, "Height (Z)", |ui| unit_slider_fx(ui, &mut self.params.box_h, 0.4..=12.0, unit, formulas, "box_h"));
                prop_row(ui, theme, "Origin XYZ", |ui| {
                    ui.horizontal(|ui| {
                        ui.spacing_mut().item_spacing.x = 3.0;
                        unit_drag(ui, &mut self.params.pos_x, 0.1, None, "X:", unit, false);
                        unit_drag(ui, &mut self.params.pos_y, 0.1, None, "Y:", unit, false);
                        unit_drag(ui, &mut self.params.pos_z, 0.1, None, "Z:", unit, false);
                    });
                });
                let (c, ok) = dialog_footer(ui, theme, "Create Box", theme.accent);
                cancel_tool = c;
                if ok {
                    submit_json = Some((format!(
                        r#"{{"op":"create_box","w":{:.3},"d":{:.3},"h":{:.3},"x":{:.3},"y":{:.3},"z":{:.3}}}"#,
                        self.params.box_w, self.params.box_d, self.params.box_h, self.params.pos_x, self.params.pos_y, self.params.pos_z
                    ), true));
                }
            }
            CreateTool::Cylinder => {
                card_header_band(ui, theme, "Create Cylinder", Some(("Live Preview", GREEN)));
                prop_row(ui, theme, "Radius", |ui| unit_slider_fx(ui, &mut self.params.cyl_r, 0.2..=6.0, unit, formulas, "cyl_r"));
                prop_row(ui, theme, "Height", |ui| unit_slider_fx(ui, &mut self.params.cyl_h, 0.4..=12.0, unit, formulas, "cyl_h"));
                prop_row(ui, theme, "Origin XYZ", |ui| {
                    ui.horizontal(|ui| {
                        ui.spacing_mut().item_spacing.x = 3.0;
                        unit_drag(ui, &mut self.params.pos_x, 0.1, None, "X:", unit, false);
                        unit_drag(ui, &mut self.params.pos_y, 0.1, None, "Y:", unit, false);
                        unit_drag(ui, &mut self.params.pos_z, 0.1, None, "Z:", unit, false);
                    });
                });
                let (c, ok) = dialog_footer(ui, theme, "Create Cylinder", theme.accent);
                cancel_tool = c;
                if ok {
                    submit_json = Some((format!(
                        r#"{{"op":"create_cylinder","r":{:.3},"h":{:.3},"x":{:.3},"y":{:.3},"z":{:.3}}}"#,
                        self.params.cyl_r, self.params.cyl_h, self.params.pos_x, self.params.pos_y, self.params.pos_z
                    ), true));
                }
            }
            CreateTool::Sphere => {
                card_header_band(ui, theme, "Create Sphere", Some(("Live Preview", GREEN)));
                prop_row(ui, theme, "Radius", |ui| unit_slider_fx(ui, &mut self.params.sph_r, 0.3..=8.0, unit, formulas, "sph_r"));
                prop_row(ui, theme, "Center XYZ", |ui| {
                    ui.horizontal(|ui| {
                        ui.spacing_mut().item_spacing.x = 3.0;
                        unit_drag(ui, &mut self.params.pos_x, 0.1, None, "X:", unit, false);
                        unit_drag(ui, &mut self.params.pos_y, 0.1, None, "Y:", unit, false);
                        unit_drag(ui, &mut self.params.pos_z, 0.1, None, "Z:", unit, false);
                    });
                });
                let (c, ok) = dialog_footer(ui, theme, "Create Sphere", theme.accent);
                cancel_tool = c;
                if ok {
                    submit_json = Some((format!(
                        r#"{{"op":"create_sphere","r":{:.3},"x":{:.3},"y":{:.3},"z":{:.3}}}"#,
                        self.params.sph_r, self.params.pos_x, self.params.pos_y, self.params.pos_z.max(self.params.sph_r)
                    ), true));
                }
            }
            CreateTool::Loft => {
                card_header_band(ui, theme, "Global NURBS Loft (L)", Some(("NURBS", VIOLET)));
                let n_cur = self.selected_curve_ids().len();
                prop_row(ui, theme, "Profiles", |ui| {
                    ui.label(RichText::new(if n_cur >= 2 { format!("{n_cur} selected curves") } else { "3-section sculptural demo".into() }).size(10.4).color(theme.text));
                });
                ui.label(RichText::new("Select 2+ curves to loft them, or apply to spawn a 3-section sculptural Loft.").size(10.0).color(theme.muted));
                let (c, ok) = dialog_footer(ui, theme, "Create Loft", theme.accent);
                cancel_tool = c;
                if ok {
                    submit_json = Some((format!(r#"{{"op":"loft","ids":{}{cp_str}}}"#, Self::ids_json(&self.selected_ids)), true));
                }
            }
            CreateTool::Sweep => {
                card_header_band(ui, theme, "1/2-Rail Sweep (⇧P)", Some(("NURBS", VIOLET)));
                let n_cur = self.selected_curve_ids().len();
                prop_row(ui, theme, "Mode", |ui| {
                    let m = if n_cur >= 3 { "2-Rail Sweep" } else if n_cur == 2 { "1-Rail Bishop RMF" } else { "2-Rail Sculpt Showcase" };
                    ui.label(RichText::new(m).size(10.4).color(theme.text));
                });
                ui.label(RichText::new("Select 2 curves (1-Rail Bishop RMF) or 3 curves (2-Rail), or apply showcase.").size(10.0).color(theme.muted));
                let (c, ok) = dialog_footer(ui, theme, "Create Sweep", theme.accent);
                cancel_tool = c;
                if ok {
                    submit_json = Some((format!(r#"{{"op":"sweep","ids":{}{cp_str}}}"#, Self::ids_json(&self.selected_ids)), true));
                }
            }
            CreateTool::Square => {
                card_header_band(ui, theme, "4-Sided Square Coons Patch", Some(("NURBS", VIOLET)));
                let n_cur = self.selected_curve_ids().len();
                prop_row(ui, theme, "Boundary", |ui| {
                    ui.label(RichText::new(if n_cur == 4 { "4 selected curves" } else { "Curved Bilinear Coons Sheet" }).size(10.4).color(theme.text));
                });
                ui.label(RichText::new("Select 4 boundary curves or apply to spawn a curved 4-sided Coons surface.").size(10.0).color(theme.muted));
                let (c, ok) = dialog_footer(ui, theme, "Create Patch", theme.accent);
                cancel_tool = c;
                if ok {
                    submit_json = Some((format!(r#"{{"op":"square_patch","ids":{}{cp_str}}}"#, Self::ids_json(&self.selected_ids)), true));
                }
            }
            CreateTool::Xnurbs => {
                card_header_band(ui, theme, "Adaptive xNURBS Patch", Some(("NURBS · N-SIDE", VIOLET)));
                prop_row(ui, theme, "Sides", |ui| {
                    ui.columns(4, |c| {
                        for (i, s) in (3..=6).enumerate() {
                            if toggle_button(&mut c[i], theme, &format!("{s}"), self.params.xnurbs_sides == s, VIOLET).clicked() {
                                self.params.xnurbs_sides = s;
                            }
                        }
                    });
                });
                prop_row(ui, theme, "Continuity", |ui| {
                    ui.columns(3, |c| {
                        for (i, cont) in ["G0", "G1", "G2"].into_iter().enumerate() {
                            if toggle_button(&mut c[i], theme, cont, self.params.xnurbs_cont == cont, VIOLET).clicked() {
                                self.params.xnurbs_cont = cont.into();
                            }
                        }
                    });
                });
                prop_row(ui, theme, "Bubble Dome", |ui| ui.add(egui::Slider::new(&mut self.params.xnurbs_bubble, -1.5..=1.8)));
                prop_row(ui, theme, "Tension", |ui| ui.add(egui::Slider::new(&mut self.params.xnurbs_tension, 0.15..=1.2)));
                let sel_curves = self.selected_curve_ids();
                let btn_lbl = if (3..=6).contains(&sel_curves.len()) {
                    format!("Fit {}-Side Patch", sel_curves.len())
                } else {
                    "Solve xNURBS".into()
                };
                let (c, ok) = dialog_footer(ui, theme, &btn_lbl, theme.accent);
                cancel_tool = c;
                if ok {
                    submit_json = Some((format!(
                        r#"{{"op":"xnurbs_patch","ids":{},"sides":{},"continuity":"{}","bubble":{:.3},"tension":{:.3}}}"#,
                        Self::ids_json(&sel_curves),
                        self.params.xnurbs_sides,
                        self.params.xnurbs_cont,
                        self.params.xnurbs_bubble,
                        self.params.xnurbs_tension
                    ), true));
                }
            }
            CreateTool::G2Fillet => {
                card_header_band(ui, theme, "Class-A G2 Fillet / Setback", Some(("NURBS · CLS-A", VIOLET)));
                prop_row(ui, theme, "Blend Type", |ui| {
                    egui::ComboBox::from_id_salt("g2_mode_combo")
                        .width(156.0)
                        .selected_text(match self.params.g2_mode.as_str() {
                            "setback" => "6-Sided Setback",
                            "boss" => "Cylinder Boss Fillet",
                            _ => "Deg-5 G2 Fillet",
                        })
                        .show_ui(ui, |ui| {
                            ui.selectable_value(&mut self.params.g2_mode, "g2".into(), "Single-Span Deg-5 G2 Fillet");
                            ui.selectable_value(&mut self.params.g2_mode, "setback".into(), "Várady-Rockwood 6-Sided Setback");
                            ui.selectable_value(&mut self.params.g2_mode, "boss".into(), "Choi-Ju Cylinder Boss Fillet");
                        });
                });
                prop_row(ui, theme, "Start Radius", |ui| unit_slider(ui, &mut self.params.g2_r0, 0.2..=1.4, unit));
                prop_row(ui, theme, "End R / Setback", |ui| unit_slider(ui, &mut self.params.g2_r1, 0.2..=2.0, unit));
                let (c, ok) = dialog_footer(ui, theme, "Create Blend", theme.accent);
                cancel_tool = c;
                if ok {
                    let cmd = match self.params.g2_mode.as_str() {
                        "setback" => format!(r#"{{"op":"create_setback_blend","radius":{:.3},"setback":{:.3}}}"#, self.params.g2_r0, self.params.g2_r1.max(self.params.g2_r0)),
                        "boss" => format!(r#"{{"op":"create_fillet_boss","cyl_r":{:.3},"fillet_r":{:.3}}}"#, self.params.g2_r1.max(0.8), self.params.g2_r0.min(0.8)),
                        _ => format!(r#"{{"op":"create_g2_fillet","r_start":{:.3},"r_end":{:.3}}}"#, self.params.g2_r0, self.params.g2_r1),
                    };
                    submit_json = Some((cmd, true));
                }
            }
            CreateTool::Revolve => {
                card_header_band(ui, theme, "Rational NURBS Revolve", Some(("NURBS", VIOLET)));
                prop_row(ui, theme, "Base Radius", |ui| unit_slider(ui, &mut self.params.rev_base_r, 0.5..=5.0, unit));
                prop_row(ui, theme, "Neck Radius", |ui| unit_slider(ui, &mut self.params.rev_neck_r, 0.2..=4.0, unit));
                prop_row(ui, theme, "Height", |ui| unit_slider(ui, &mut self.params.rev_h, 1.0..=10.0, unit));
                prop_row(ui, theme, "Sweep Angle", |ui| ui.add(egui::Slider::new(&mut self.params.rev_sweep, 60.0..=360.0).suffix("°")));
                let (c, ok) = dialog_footer(ui, theme, "Create Revolve", theme.accent);
                cancel_tool = c;
                if ok {
                    submit_json = Some((format!(
                        r#"{{"op":"create_revolve","base_r":{:.3},"neck_r":{:.3},"h":{:.3},"sweep_deg":{:.1}}}"#,
                        self.params.rev_base_r, self.params.rev_neck_r, self.params.rev_h, self.params.rev_sweep
                    ), true));
                }
            }
            CreateTool::ClassA => {
                card_header_band(ui, theme, "Class-A G3 Fender Pair", Some(("NURBS · CLS-A", VIOLET)));
                prop_row(ui, theme, "Crown A", |ui| unit_slider(ui, &mut self.params.ca_crown_a, -2.0..=2.0, unit));
                prop_row(ui, theme, "Crown B", |ui| unit_slider(ui, &mut self.params.ca_crown_b, -2.0..=2.0, unit));
                prop_row(ui, theme, "Continuity", |ui| {
                    ui.columns(5, |c| {
                        for (i, cont) in ["RAW", "G0", "G1", "G2", "G3"].into_iter().enumerate() {
                            if toggle_button(&mut c[i], theme, cont, self.params.ca_cont == cont, VIOLET).clicked() {
                                self.params.ca_cont = cont.into();
                            }
                        }
                    });
                });
                let (c, ok) = dialog_footer(ui, theme, "Create Pair", theme.accent);
                cancel_tool = c;
                if ok {
                    submit_json = Some((format!(
                        r#"{{"op":"create_class_a","crown_a":{:.3},"crown_b":{:.3},"continuity":"{}","fair":true}}"#,
                        self.params.ca_crown_a, self.params.ca_crown_b, self.params.ca_cont
                    ), true));
                }
            }
            CreateTool::Subd => {
                card_header_band(ui, theme, "Catmull-Clark SubD", Some(("SUBD · NURBS", GOLD)));
                prop_row(ui, theme, "Topology", |ui| {
                    ui.columns(2, |c| {
                        if toggle_button(&mut c[0], theme, "Bipyramid", self.params.subd_topo == "bipyramid", GOLD).clicked() {
                            self.params.subd_topo = "bipyramid".into();
                        }
                        if toggle_button(&mut c[1], theme, "Cube Cage", self.params.subd_topo == "cube", GOLD).clicked() {
                            self.params.subd_topo = "cube".into();
                        }
                    });
                });
                prop_row(ui, theme, "Valence", |ui| ui.add(egui::Slider::new(&mut self.params.subd_valence, 3..=8)));
                prop_row(ui, theme, "SubD Levels", |ui| ui.add(egui::Slider::new(&mut self.params.subd_levels, 0..=2)));
                let (c, ok) = dialog_footer(ui, theme, "Create SubD", theme.accent);
                cancel_tool = c;
                if ok {
                    submit_json = Some((format!(
                        r#"{{"op":"create_subd","topo":"{}","valence":{},"levels":{},"polynomial":true}}"#,
                        self.params.subd_topo, self.params.subd_valence, self.params.subd_levels
                    ), true));
                }
            }
            CreateTool::Sdf => {
                card_header_band(ui, theme, "Implicit SDF Mesh", Some(("POLY MESH", RED)));
                prop_row(ui, theme, "Field Mode", |ui| {
                    ui.columns(2, |c| {
                        if toggle_button(&mut c[0], theme, "Dual-Contour", self.params.sdf_mode == "sharp", RED).clicked() {
                            self.params.sdf_mode = "sharp".into();
                        }
                        if toggle_button(&mut c[1], theme, "TPMS Gyroid", self.params.sdf_mode == "gyroid", RED).clicked() {
                            self.params.sdf_mode = "gyroid".into();
                        }
                    });
                });
                prop_row(ui, theme, "Smooth Blend k", |ui| ui.add(egui::Slider::new(&mut self.params.sdf_k, 0.0..=0.45)));
                prop_row(ui, theme, "Grid Res", |ui| ui.add(egui::Slider::new(&mut self.params.sdf_res, 16..=48).step_by(4.0)));
                let (c, ok) = dialog_footer(ui, theme, "Extract Mesh", theme.accent);
                cancel_tool = c;
                if ok {
                    submit_json = Some((format!(
                        r#"{{"op":"create_sdf","mode":"{}","blend_k":{:.3},"res":{}}}"#,
                        self.params.sdf_mode, self.params.sdf_k, self.params.sdf_res
                    ), true));
                }
            }
            CreateTool::Mirror => {
                card_header_band(ui, theme, "Exact Plane Mirror (Alt+X)", Some(("Live Preview", TEAL)));
                prop_row(ui, theme, "Sym Plane", |ui| {
                    ui.columns(3, |c| {
                        for (i, (p, lbl)) in [("yz", "YZ"), ("xz", "XZ"), ("xy", "XY")].into_iter().enumerate() {
                            if toggle_button(&mut c[i], theme, lbl, self.params.mirror_plane == p, TEAL).clicked() {
                                self.params.mirror_plane = p.into();
                            }
                        }
                    });
                });
                ui.checkbox(&mut self.params.mirror_union, "Auto-Union into Single Symmetric Solid");
                let (c, ok) = dialog_footer(ui, theme, "Apply Mirror", theme.accent);
                cancel_tool = c;
                if ok {
                    submit_json = Some((format!(
                        r#"{{"op":"mirror","ids":{},"plane":"{}","keep_original":true,"union":{}}}"#,
                        Self::ids_json(&self.selected_ids), self.params.mirror_plane, self.params.mirror_union
                    ), false));
                }
            }
            CreateTool::Array => {
                card_header_band(ui, theme, "Pattern Array", Some(("Live Preview", TEAL)));
                prop_row(ui, theme, "Pattern", |ui| {
                    ui.columns(2, |c| {
                        if toggle_button(&mut c[0], theme, "Radial", self.params.array_radial, theme.accent).clicked() {
                            self.params.array_radial = true;
                        }
                        if toggle_button(&mut c[1], theme, "Linear", !self.params.array_radial, theme.accent).clicked() {
                            self.params.array_radial = false;
                        }
                    });
                });
                prop_row(ui, theme, "Instances", |ui| ui.add(egui::Slider::new(&mut self.params.array_count, 2..=16)));
                if !self.params.array_radial {
                    prop_row(ui, theme, "Step dX", |ui| unit_slider_fx(ui, &mut self.params.array_step, 0.5..=10.0, unit, formulas, "array_step"));
                }
                let (c, ok) = dialog_footer(ui, theme, "Apply Pattern", theme.accent);
                cancel_tool = c;
                if ok {
                    let cmd = if self.params.array_radial {
                        format!(r#"{{"op":"array_radial","ids":{},"count":{},"axis":"z","total_deg":360}}"#, Self::ids_json(&self.selected_ids), self.params.array_count)
                    } else {
                        format!(r#"{{"op":"array_linear","ids":{},"count":{},"dx":{:.3},"dy":0,"dz":0}}"#, Self::ids_json(&self.selected_ids), self.params.array_count, self.params.array_step)
                    };
                    submit_json = Some((cmd, false));
                }
            }
            CreateTool::PlaneCut => {
                card_header_band(ui, theme, "Plane Cut / Split (C)", Some(("Live Preview", ORANGE)));
                prop_row(ui, theme, "Cut Normal", |ui| {
                    ui.columns(3, |c| {
                        for (i, ax) in ["x", "y", "z"].into_iter().enumerate() {
                            if toggle_button(&mut c[i], theme, &ax.to_uppercase(), self.params.plane_cut_axis == ax, ORANGE).clicked() {
                                self.params.plane_cut_axis = ax.into();
                            }
                        }
                    });
                });
                prop_row(ui, theme, "Keep Halves", |ui| {
                    ui.columns(3, |c| {
                        for (i, (k, lbl)) in [("both", "Both"), ("neg", "−"), ("pos", "+")].into_iter().enumerate() {
                            if toggle_button(&mut c[i], theme, lbl, self.params.plane_cut_keep == k, theme.accent).clicked() {
                                self.params.plane_cut_keep = k.into();
                            }
                        }
                    });
                });
                let (c, ok) = dialog_footer(ui, theme, "Split Solid", ORANGE);
                cancel_tool = c;
                if ok {
                    let id = self.selected_ids.first().copied().unwrap_or(0);
                    submit_json = Some((format!(r#"{{"op":"plane_cut","id":{id},"axis":"{}","keep":"{}"}}"#, self.params.plane_cut_axis, self.params.plane_cut_keep), false));
                }
            }
            CreateTool::Thicken => {
                card_header_band(ui, theme, "Thicken Open Surface", Some(("6-Patch NURBS", ORANGE)));
                prop_row(ui, theme, "Thickness", |ui| unit_slider_fx(ui, &mut self.params.thicken_val, 0.05..=2.0, unit, formulas, "thicken_t"));
                let (c, ok) = dialog_footer(ui, theme, "Thicken Solid", ORANGE);
                cancel_tool = c;
                if ok {
                    let id = self.selected_ids.first().copied().unwrap_or(0);
                    submit_json = Some((format!(r#"{{"op":"thicken","id":{id},"thickness":{:.3}}}"#, self.params.thicken_val), true));
                }
            }
            CreateTool::HoleWizard => {
                card_header_band(ui, theme, "Parametric Hole Wizard", Some(("Live 3D · TNP", ORANGE)));
                let target_info = self.active_hole_frame().map(|(bid, fidx, _, _, _, _, _)| (bid, fidx));
                if let Some((bid, fidx)) = target_info {
                    ui.label(
                        RichText::new(format!("Target: Body #{bid} · Face #{fidx} (click any face to position)"))
                            .size(9.8)
                            .color(TEAL),
                    );
                } else {
                    ui.label(RichText::new("Select or click a planar B-Rep face in the 3D viewport").size(9.8).color(GOLD));
                }
                prop_row(ui, theme, "Hole Type", |ui| {
                    ui.columns(3, |c| {
                        for (i, (k, l)) in [("simple", "Simple"), ("counterbore", "CBore"), ("countersink", "CSink")].into_iter().enumerate() {
                            if toggle_button(&mut c[i], theme, l, self.params.hole_type == k, ORANGE).clicked() {
                                self.params.hole_type = k.into();
                            }
                        }
                    });
                });
                prop_row(ui, theme, "ISO Preset", |ui| {
                    ui.columns(4, |c| {
                        for (i, (lbl, d, cb_d, cb_h, cs_d)) in [
                            ("M4", 0.45_f64, 0.80_f64, 0.30_f64, 0.84_f64),
                            ("M6", 0.65, 1.10, 0.42, 1.20),
                            ("M8", 0.90, 1.45, 0.56, 1.60),
                            ("M10", 1.10, 1.75, 0.68, 1.95),
                        ]
                        .into_iter()
                        .enumerate()
                        {
                            if c[i].button(lbl).clicked() {
                                self.params.hole_diameter = d;
                                self.params.hole_cbore_d = cb_d;
                                self.params.hole_cbore_depth = cb_h;
                                self.params.hole_csink_d = cs_d;
                            }
                        }
                    });
                });
                prop_row(ui, theme, "Bore Ø", |ui| unit_slider_fx(ui, &mut self.params.hole_diameter, 0.12..=6.0, unit, formulas, "hole_d"));
                ui.checkbox(&mut self.params.hole_through_all, "Through All (auto-span entire solid)");
                if !self.params.hole_through_all {
                    prop_row(ui, theme, "Blind Depth", |ui| unit_slider_fx(ui, &mut self.params.hole_depth, 0.10..=12.0, unit, formulas, "hole_depth"));
                }
                if self.params.hole_type == "counterbore" {
                    let min_cb = (self.params.hole_diameter + 0.12).min(9.5);
                    if self.params.hole_cbore_d < min_cb {
                        self.params.hole_cbore_d = min_cb;
                    }
                    prop_row(ui, theme, "CBore Ø", |ui| unit_slider_fx(ui, &mut self.params.hole_cbore_d, min_cb..=10.0, unit, formulas, "cbore_d"));
                    prop_row(ui, theme, "CBore Depth", |ui| unit_slider_fx(ui, &mut self.params.hole_cbore_depth, 0.05..=5.0, unit, formulas, "cbore_h"));
                } else if self.params.hole_type == "countersink" {
                    let min_cs = (self.params.hole_diameter + 0.12).min(9.5);
                    if self.params.hole_csink_d < min_cs {
                        self.params.hole_csink_d = min_cs;
                    }
                    prop_row(ui, theme, "CSink Ø", |ui| unit_slider_fx(ui, &mut self.params.hole_csink_d, min_cs..=10.0, unit, formulas, "csink_d"));
                    prop_row(ui, theme, "CSink Angle", |ui| {
                        ui.columns(3, |c| {
                            for (i, (lbl, ang)) in [("82°", 82.0_f64), ("90°", 90.0), ("100°", 100.0)].into_iter().enumerate() {
                                if toggle_button(&mut c[i], theme, lbl, (self.params.hole_csink_angle - ang).abs() < 0.5, GOLD).clicked() {
                                    self.params.hole_csink_angle = ang;
                                }
                            }
                        });
                    });
                }
                prop_row(ui, theme, "Face UV", |ui| {
                    ui.horizontal(|ui| {
                        ui.spacing_mut().item_spacing.x = 3.0;
                        unit_drag(ui, &mut self.params.hole_offset_u, 0.05, None, "U:", unit, false);
                        unit_drag(ui, &mut self.params.hole_offset_v, 0.05, None, "V:", unit, false);
                        if ui.small_button("0").on_hover_text("Center on face centroid").clicked() {
                            self.params.hole_offset_u = 0.0;
                            self.params.hole_offset_v = 0.0;
                        }
                    });
                });
                let (c, ok) = dialog_footer(ui, theme, "Drill Hole", ORANGE);
                cancel_tool = c;
                if ok && let Some((bid, fidx)) = target_info {
                    submit_json = Some((
                        format!(
                            r#"{{"op":"hole_wizard","id":{bid},"face_index":{fidx},"hole_type":"{}","diameter":{:.4},"depth":{:.4},"through_all":{},"cbore_diameter":{:.4},"cbore_depth":{:.4},"csink_diameter":{:.4},"csink_angle_deg":{:.2},"offset_u":{:.4},"offset_v":{:.4}}}"#,
                            self.params.hole_type,
                            self.params.hole_diameter,
                            self.params.hole_depth,
                            self.params.hole_through_all,
                            self.params.hole_cbore_d,
                            self.params.hole_cbore_depth,
                            self.params.hole_csink_d,
                            self.params.hole_csink_angle,
                            self.params.hole_offset_u,
                            self.params.hole_offset_v
                        ),
                        false,
                    ));
                }
            }
            // Shown by `show_surface_tool_panel`.
            CreateTool::SurfaceFillet | CreateTool::FreeformBlend | CreateTool::TubeOffset
            | CreateTool::CornerBlend | CreateTool::FillSurface | CreateTool::Evaluate => return,
        }

        if cancel_tool {
            self.create_tool = None;
        }
        if let Some((cmd, select_last)) = submit_json {
            self.create_tool = None;
            if self.exec_cmd(&cmd, false) && select_last && let Some(last) = self.doc.bodies.last() {
                self.select_body(last.id, false);
            }
        }
    }

    fn show_context_inspector(&mut self, ui: &mut egui::Ui, theme: &StudioTheme) {
        let curve_ids = self.selected_curve_ids();
        let unit = self.eng.unit;
        let u_scale = unit.factor();
        let u_lbl = unit.suffix();

        // 1. Multi-Curve Surfacing
        if curve_ids.len() >= 2 && curve_ids.len() == self.selected_ids.len() {
            if selection_banner(ui, theme, &format!("{} Curves Selected", curve_ids.len()), TEAL) {
                self.clear_selection();
                return;
            }
            section_header(ui, "Multi-Curve Surfacing & Solid", None);
            ui.columns(2, |c| {
                if accent_button(&mut c[0], "NURBS Loft (L)", theme.accent, theme.accent_ink).clicked() {
                    self.run_action("loft");
                }
                if accent_button(&mut c[1], "Solid Loft", ORANGE, StudioTheme::contrast_ink(ORANGE)).clicked() {
                    self.run_action("loft_solid");
                }
            });
            if soft_button(ui, if curve_ids.len() >= 3 { "2-Rail Sweep (⇧P)" } else { "1-Rail Bishop-RMF Sweep (⇧P)" }, TEAL).clicked() {
                self.run_action("sweep");
            }
            ui.columns(2, |c| {
                if c[0].button("Join Touching Curves").clicked() {
                    self.run_action("join_curves");
                }
                if curve_ids.len() == 2 && c[1].button("G1 Bridge").clicked() {
                    self.run_action("bridge_curves");
                }
            });
            if (3..=6).contains(&curve_ids.len()) && accent_button(ui, &format!("Fit {}-Sided xNURBS Patch", curve_ids.len()), VIOLET, StudioTheme::contrast_ink(VIOLET)).clicked() {
                self.exec_cmd(&format!(r#"{{"op":"xnurbs_patch","ids":{},"continuity":"G2","bubble":0.35,"tension":0.55}}"#, Self::ids_json(&curve_ids)), false);
            }
            if curve_ids.len() == 4 && accent_button(ui, "4-Sided Square Coons Patch", GOLD, StudioTheme::contrast_ink(GOLD)).clicked() {
                self.run_action("square");
            }
            return;
        }

        // 2. Two-Body Boolean / Curve-Array
        if self.selected_ids.len() == 2 {
            let a = self.doc.bodies.iter().find(|b| b.id == self.selected_ids[0]).cloned();
            let b = self.doc.bodies.iter().find(|b| b.id == self.selected_ids[1]).cloned();
            if let (Some(a), Some(b)) = (a, b) {
                if selection_banner(ui, theme, "2 Bodies Selected [A / B]", ORANGE) {
                    self.clear_selection();
                    return;
                }
                if matches!(a.kind, BodyKind::Curve3D { .. }) != matches!(b.kind, BodyKind::Curve3D { .. }) {
                    section_header(ui, "Curve Path Array", Some(("Bishop RMF", TEAL)));
                    ui.label(format!("{} → {}", a.name, b.name));
                    ui.add(egui::Slider::new(&mut self.params.curve_array_count, 2..=16).text("Instances"));
                    if accent_button(ui, "Place Along 3D Curve", theme.accent, theme.accent_ink).clicked() {
                        self.run_action("array_curve");
                    }
                    return;
                }
                let a_is_surf = matches!(a.kind, BodyKind::BezierGroup { .. } | BodyKind::NurbsGroup { .. });
                let b_is_surf = matches!(b.kind, BodyKind::BezierGroup { .. } | BodyKind::NurbsGroup { .. });
                if a_is_surf && b_is_surf {
                    section_header(ui, "Cross-Body Class-A Surface Match", Some(("G0–G3", ORANGE)));
                    theme.metric_frame().show(ui, |ui| {
                        ui.horizontal(|ui| {
                            ui.label(RichText::new("[Target A]").color(theme.accent).strong().size(9.8));
                            ui.label(RichText::new(&a.name).size(10.0));
                        });
                        ui.horizontal(|ui| {
                            ui.label(RichText::new("[Slave B]").color(ORANGE).strong().size(9.8));
                            ui.label(RichText::new(&b.name).size(10.0));
                        });
                    });
                    ui.columns(4, |c| {
                        for (i, (lv, lbl)) in [
                            (Continuity::G0, "G0"),
                            (Continuity::G1, "G1"),
                            (Continuity::G2, "G2"),
                            (Continuity::G3, "G3"),
                        ]
                        .into_iter()
                        .enumerate()
                        {
                            if toggle_button(&mut c[i], theme, lbl, self.eng.class_a.match_continuity == lv, ORANGE).clicked() {
                                self.eng.class_a.match_continuity = lv;
                            }
                        }
                    });
                    ui.add(egui::Slider::new(&mut self.eng.class_a.match_beta1, 0.0..=2.5).text("β₁ (0=Auto)"));
                    ui.columns(2, |c| {
                        c[0].add(egui::DragValue::new(&mut self.eng.class_a.match_beta2).range(-1.5..=1.5).speed(0.05).prefix("β₂: "));
                        c[1].add(egui::DragValue::new(&mut self.eng.class_a.match_beta3).range(-1.5..=1.5).speed(0.05).prefix("β₃: "));
                    });
                    ui.horizontal(|ui| {
                        ui.checkbox(&mut self.eng.class_a.match_fair_interior, "Fair Interior");
                        ui.checkbox(&mut self.eng.class_a.match_lock_opposite, "Lock Opp Edge");
                    });
                    ui.columns(2, |c| {
                        if accent_button(&mut c[0], "Match [B] → [A]", ORANGE, StudioTheme::contrast_ink(ORANGE)).clicked() {
                            self.run_action("class_a_match");
                        }
                        if soft_button(&mut c[1], "Analyze Seam", GREEN).clicked() {
                            self.run_action("class_a_analyze");
                        }
                    });
                    hairline(ui, theme);
                    self.show_class_a_seam_diagnostics_card(ui, theme);
                    return;
                }
                section_header(ui, "Boolean / Join (Q)", None);
                theme.metric_frame().show(ui, |ui| {
                    ui.horizontal(|ui| { ui.label(RichText::new("[A]").color(theme.accent).strong()); ui.label(&a.name); rep_pill(ui, a.kind.rep_info()); });
                });
                theme.metric_frame().show(ui, |ui| {
                    ui.horizontal(|ui| { ui.label(RichText::new("[B]").color(ORANGE).strong()); ui.label(&b.name); rep_pill(ui, b.kind.rep_info()); });
                });
                let m = self.doc.measure_selection(&self.selected_ids, None);
                if let (Some(cd), Some(gap)) = (m.pair_distance, m.pair_min_clearance) {
                    theme.metric_frame().show(ui, |ui| {
                        ui.horizontal(|ui| {
                            ui.label(RichText::new(format!("Center Δ = {:.3} {u_lbl}", cd * u_scale)).monospace().size(10.0));
                            ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
                                ui.label(
                                    RichText::new(if gap <= 1e-4 { "Overlap".into() } else { format!("Gap = {:.3} {u_lbl}", gap * u_scale) })
                                        .monospace()
                                        .size(10.0)
                                        .color(if gap <= 1e-4 { GREEN } else { TEAL }),
                                );
                            });
                        });
                    });
                }
                ui.horizontal(|ui| {
                    ui.checkbox(&mut self.params.keep_tool_bool, "Keep Tool [B]");
                    if icon_label_button(ui, theme, CadIcon::Swap, "Swap", false, None).clicked() {
                        self.selected_ids.reverse();
                    }
                });
                if accent_button(ui, "Boolean Cut (A \\ B) [Q]", ORANGE, StudioTheme::contrast_ink(ORANGE)).clicked() { self.do_boolean("difference"); }
                ui.columns(2, |c| {
                    if accent_button(&mut c[0], "Union A∪B", theme.accent, theme.accent_ink).clicked() { self.do_boolean("union"); }
                    if c[1].button("Intersect A∩B").clicked() { self.do_boolean("intersection"); }
                });
                if soft_button(ui, "Join Selected Bodies", TEAL).clicked() { self.run_action("join"); }
                return;
            }
        }

        // 3. Picked Control Vertex (`1` Mode)
        if let Some(cv) = self.picked_cv.clone()
            && let Some(b) = self.doc.bodies.iter().find(|x| x.id == cv.body_id).cloned()
        {
            let rep = b.kind.rep_info();
            let editable = matches!(rep.category, "curve" | "nurbs" | "subd");
            let cv_title = if cv.len() == 1 {
                format!("Control Vertex #{}", cv.cv_index)
            } else {
                format!("{} Control Vertices Selected", cv.len())
            };
            if selection_banner(ui, theme, &cv_title, VIOLET) {
                self.picked_cv = None;
                return;
            }
            theme.metric_frame().show(ui, |ui| {
                ui.horizontal(|ui| { ui.label(&b.name); rep_pill(ui, rep); });
                ui.label(
                    RichText::new(format!(
                        "({:.3}, {:.3}, {:.3}) {u_lbl}",
                        cv.pt.x * u_scale,
                        cv.pt.y * u_scale,
                        cv.pt.z * u_scale
                    ))
                    .monospace(),
                );
            });
            if editable {
                let all_cv_json = Self::usize_json(&cv.all_indices());
                if accent_button(ui, "Drag CV(s) Live in 3D (G)", theme.accent, theme.accent_ink).clicked() {
                    self.start_modal_move();
                }
                ui.columns(3, |c| {
                    if c[0].button("+Z 0.35").clicked() {
                        self.exec_cmd(&format!(r#"{{"op":"move_cv","id":{},"cv_index":{},"cv_indices":{all_cv_json},"dx":0,"dy":0,"dz":0.35}}"#, b.id, cv.cv_index), false);
                    }
                    if c[1].button("−Z 0.35").clicked() {
                        self.exec_cmd(&format!(r#"{{"op":"move_cv","id":{},"cv_index":{},"cv_indices":{all_cv_json},"dx":0,"dy":0,"dz":-0.35}}"#, b.id, cv.cv_index), false);
                    }
                    if soft_button(&mut c[2], "Combs", TEAL).clicked() {
                        self.show_combs = !self.show_combs;
                    }
                });
            }
            if ui.button("Select Parent Body (Ctrl+4)").clicked() {
                self.convert_selection(SelectMode::Body);
            }
            return;
        }

        // 4. Picked Sharp Edge(s) (`2` Mode)
        if let Some(pe) = self.picked_edges.clone()
            && !pe.edge_indices.is_empty()
            && let Some(b) = self.doc.bodies.iter().find(|x| x.id == pe.body_id).cloned()
        {
            if selection_banner(ui, theme, &format!("{} Edge(s) Selected", pe.edge_indices.len()), GOLD) {
                self.picked_edges = None;
                return;
            }
            let total_len: f64 = pe
                .edge_indices
                .iter()
                .filter_map(|&ei| b.cache.edges_meta.iter().find(|e| e.edge_index == ei))
                .map(|e| e.length)
                .sum();
            let first_dihedral = pe
                .edge_indices
                .first()
                .and_then(|&ei| b.cache.edges_meta.iter().find(|e| e.edge_index == ei))
                .map(|e| e.dihedral_deg);
            theme.metric_frame().show(ui, |ui| {
                ui.horizontal(|ui| {
                    ui.label(RichText::new(format!("ΣL = {:.3} {u_lbl}", total_len * u_scale)).monospace().size(10.5));
                    if let Some(deg) = first_dihedral {
                        ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
                            ui.label(RichText::new(format!("Dihedral {deg:.1}°")).monospace().size(10.0).color(GOLD));
                        });
                    }
                });
            });
            if icon_label_button(ui, theme, CadIcon::Fillet, "Drag Fillet (+) / Chamfer (−) (B)", true, Some(GOLD)).clicked() {
                self.start_modal_bevel();
            }
            ui.checkbox(&mut self.tangent_prop, "Tangent Propagation (auto-chain)");
            prop_row(ui, theme, "Fillet R", |ui| unit_slider(ui, &mut self.params.quick_fillet_r, 0.03..=1.20, unit));
            prop_row(ui, theme, "Segments", |ui| ui.add(egui::Slider::new(&mut self.params.quick_fillet_segs, 8..=24).step_by(2.0)));
            ui.columns(2, |c| {
                if accent_button(&mut c[0], "Apply Fillet", theme.accent, theme.accent_ink).clicked()
                    && self.exec_cmd(
                        &format!(
                            r#"{{"op":"fillet_edges","id":{},"edges":{},"radius":{:.4},"segments":{}}}"#,
                            b.id, Self::usize_json(&pe.edge_indices), self.params.quick_fillet_r, self.params.quick_fillet_segs
                        ),
                        false,
                    )
                {
                    self.picked_edges = None;
                }
                if c[1].button("Chamfer 0.25").clicked()
                    && self.exec_cmd(
                        &format!(
                            r#"{{"op":"chamfer_edges","id":{},"edges":{},"distance":0.25}}"#,
                            b.id, Self::usize_json(&pe.edge_indices)
                        ),
                        false,
                    )
                {
                    self.picked_edges = None;
                }
            });
            ui.columns(2, |c| {
                if c[0].button("Expand Tangent").clicked() { self.expand_picked_tangent_chains(); }
                if c[1].button("All Convex").clicked() { self.select_all_convex_edges(); }
            });
            ui.columns(2, |c| {
                if soft_button(&mut c[0], "Extract Curve", TEAL).clicked() {
                    self.run_action("extract_edge_curve");
                }
                if c[1].button("Asym 0.35×0.15").clicked()
                    && self.exec_cmd(
                        &format!(
                            r#"{{"op":"chamfer_edges","id":{},"edges":{},"d1":0.35,"d2":0.15}}"#,
                            b.id, Self::usize_json(&pe.edge_indices)
                        ),
                        false,
                    )
                {
                    self.picked_edges = None;
                }
            });
            return;
        }

        // 5. Picked Planar Face (`3` Mode)
        if let Some(pf) = self.picked_face.clone()
            && let Some(b) = self.doc.bodies.iter().find(|x| x.id == pf.body_id).cloned()
            && let Some(fm) = b.cache.faces_meta.iter().find(|f| f.face_index == pf.face_index).cloned()
        {
            let face_banner = if pf.len() == 1 {
                format!("Face #{} (TNP #{})", fm.face_index, fm.tag_id)
            } else {
                format!("{} Faces Selected (Primary #{})", pf.len(), fm.face_index)
            };
            if selection_banner(ui, theme, &face_banner, ORANGE) {
                self.picked_face = None;
                return;
            }
            ui.horizontal(|ui| {
                if icon_label_button(ui, theme, CadIcon::Sketch, "Sketch (K)", true, Some(GOLD)).clicked() {
                    self.open_sketch_context();
                }
                if soft_button(ui, "CPlane (␣)", TEAL).clicked() {
                    self.toggle_construction_plane();
                }
                if ui.button("Edges (^2)").clicked() {
                    self.convert_selection(SelectMode::Edge);
                }
            });
            prop_row(ui, theme, "Push/Pull", |ui| unit_slider(ui, &mut self.params.quick_pp_dist, -2.0..=2.5, unit));
            if accent_button(ui, "Apply Push / Pull (E)", theme.accent, theme.accent_ink).clicked()
                && self.exec_cmd(
                    &format!(r#"{{"op":"push_pull","id":{},"face_index":{},"distance":{:.4}}}"#, b.id, fm.face_index, self.params.quick_pp_dist),
                    false,
                )
            {
                self.picked_face = None;
            }
            prop_row(ui, theme, "Shell Wall", |ui| unit_slider(ui, &mut self.params.quick_shell_t, 0.08..=1.0, unit));
            let shell_lbl = if pf.len() > 1 {
                format!("Shell Hollow ({} Open) (O)", pf.len())
            } else {
                "Shell Hollow (O)".to_string()
            };
            if accent_button(ui, &shell_lbl, ORANGE, StudioTheme::contrast_ink(ORANGE)).clicked()
                && self.exec_cmd(
                    &format!(
                        r#"{{"op":"shell","id":{},"face_index":{},"face_indices":{},"thickness":{:.4}}}"#,
                        b.id,
                        fm.face_index,
                        Self::usize_json(&pf.all_indices()),
                        self.params.quick_shell_t
                    ),
                    false,
                )
            {
                self.picked_face = None;
            }
            section_header(ui, "Face Hole & Draft", None);
            ui.columns(2, |c| {
                if accent_button(&mut c[0], "Hole Wizard", TEAL, StudioTheme::contrast_ink(TEAL)).clicked() {
                    self.open_tool(CreateTool::HoleWizard);
                }
                if accent_button(&mut c[1], "Interactive Draft", GOLD, StudioTheme::contrast_ink(GOLD)).clicked() {
                    self.start_modal_draft();
                }
            });
            ui.columns(2, |c| {
                if c[0].button("Quick +5°").clicked()
                    && self.exec_cmd(
                        &format!(r#"{{"op":"draft_face","id":{},"face_index":{},"angle_deg":5.0,"axis":"z"}}"#, b.id, fm.face_index),
                        false,
                    )
                {
                    self.picked_face = None;
                }
                if c[1].button("Quick −5°").clicked()
                    && self.exec_cmd(
                        &format!(r#"{{"op":"draft_face","id":{},"face_index":{},"angle_deg":-5.0,"axis":"z"}}"#, b.id, fm.face_index),
                        false,
                    )
                {
                    self.picked_face = None;
                }
            });
            return;
        }

        // 6. Single Selected Body Inspector
        if self.selected_ids.len() == 1
            && let Some(b) = self.doc.bodies.iter().find(|x| x.id == self.selected_ids[0]).cloned()
        {
            let rep = b.kind.rep_info();
            let (solid_c, bg_c, _) = rep_colors(rep.rgb);
            if selection_banner(ui, theme, &format!("{} (#{})", b.name, b.id), solid_c) {
                self.clear_selection();
                return;
            }

            egui::Frame::NONE
                .fill(bg_c)
                .stroke(Stroke::new(1.0, solid_c))
                .corner_radius(CornerRadius::same(7))
                .inner_margin(Margin::same(7))
                .show(ui, |ui| {
                    ui.horizontal(|ui| {
                        ui.label(RichText::new(rep.title).strong().size(11.0).color(theme.text));
                        ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
                            rep_pill(ui, rep);
                        });
                    });
                    ui.label(RichText::new(rep.math).size(9.6).color(theme.muted));
                    ui.label(RichText::new(rep.ops).size(9.4).color(theme.text));
                });

            ui.columns(2, |c| {
                for (i, (k, v)) in b.cache.metrics.iter().enumerate() {
                    theme.metric_frame().show(&mut c[i % 2], |ui| {
                        ui.label(RichText::new(k).size(9.0).color(theme.muted));
                        ui.label(RichText::new(v).monospace().size(10.4).color(theme.text));
                    });
                }
            });

            // Physically-Based Material Preset Library Row
            section_header(ui, "PBR Material", Some((b.material.label(), theme.accent)));
            let mut apply_mat: Option<&'static str> = None;
            ui.horizontal_wrapped(|ui| {
                ui.spacing_mut().item_spacing = Vec2::new(4.0, 4.0);
                for preset in crate::document::PbrMaterialPreset::ALL {
                    let is_cur = b.material == preset;
                    let rgb = preset.swatch_rgb();
                    let col = Color32::from_rgb(
                        (rgb[0] * 255.0) as u8,
                        (rgb[1] * 255.0) as u8,
                        (rgb[2] * 255.0) as u8,
                    );
                    let (r, resp) = ui.allocate_exact_size(Vec2::splat(18.0), egui::Sense::click());
                    ui.painter().circle(
                        r.center(),
                        7.4,
                        col,
                        Stroke::new(
                            if is_cur { 2.1 } else { 1.0 },
                            if is_cur { theme.accent } else { theme.border },
                        ),
                    );
                    let pbr = preset.pbr_params();
                    if pbr[0] > 0.5 || pbr[2] > 0.5 {
                        ui.painter().circle_filled(
                            r.center() + Vec2::new(-2.2, -2.2),
                            2.1,
                            Color32::from_rgba_unmultiplied(255, 255, 255, 180),
                        );
                    }
                    if resp
                        .on_hover_cursor(egui::CursorIcon::PointingHand)
                        .on_hover_text(format!(
                            "{} · Metallic {:.0}% · Roughness {:.0}%",
                            preset.label(),
                            pbr[0] * 100.0,
                            pbr[1] * 100.0
                        ))
                        .clicked()
                    {
                        apply_mat = Some(preset.key());
                    }
                }
            });
            if let Some(mkey) = apply_mat {
                self.shader_mode = 0;
                self.exec_cmd(
                    &format!(r#"{{"op":"set_material","id":{},"material":"{mkey}"}}"#, b.id),
                    false,
                );
            }

            // Appearance Color Tint & Inline Rename Row
            ui.horizontal(|ui| {
                ui.label(RichText::new("Tint:").size(9.6).color(theme.muted));
                let finishes: [([f32; 3], &str); 8] = [
                    ([0.54, 0.62, 0.72], "Titanium Steel"),
                    ([0.42, 0.68, 0.78], "Arctic Cyan"),
                    ([0.68, 0.58, 0.46], "Satin Bronze"),
                    ([0.50, 0.68, 0.56], "Anodized Sage"),
                    ([0.64, 0.52, 0.68], "Studio Violet"),
                    ([0.72, 0.66, 0.54], "Warm Clay"),
                    ([0.48, 0.58, 0.76], "Cobalt Alloy"),
                    ([0.74, 0.48, 0.46], "Anodized Coral"),
                ];
                for (rgb, name) in finishes {
                    let is_cur = (b.color[0] - rgb[0]).abs() < 0.03
                        && (b.color[1] - rgb[1]).abs() < 0.03
                        && (b.color[2] - rgb[2]).abs() < 0.03;
                    let col = Color32::from_rgb(
                        (rgb[0] * 255.0) as u8,
                        (rgb[1] * 255.0) as u8,
                        (rgb[2] * 255.0) as u8,
                    );
                    let (r, resp) = ui.allocate_exact_size(Vec2::splat(16.0), egui::Sense::click());
                    ui.painter().circle(
                        r.center(),
                        6.5,
                        col,
                        Stroke::new(if is_cur { 2.0 } else { 1.0 }, if is_cur { theme.accent } else { theme.border }),
                    );
                    if resp.on_hover_cursor(egui::CursorIcon::PointingHand).on_hover_text(name).clicked() {
                        self.exec_cmd(
                            &format!(r#"{{"op":"set_color","id":{},"r":{:.3},"g":{:.3},"b":{:.3}}}"#, b.id, rgb[0], rgb[1], rgb[2]),
                            false,
                        );
                    }
                }
                ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
                    if ui.small_button("Rename").on_hover_text("Rename Body inline (F2)").clicked() {
                        self.start_rename_body(b.id);
                    }
                });
            });

            // Live Exact Mass & Geometry Properties
            let meas = self.doc.measure_selection(&[b.id], None);
            if meas.volume.is_some() || meas.surface_area.is_some() || meas.curve_length.is_some() {
                let u_area = u_scale * u_scale;
                let u_vol = u_area * u_scale;
                theme.metric_frame().show(ui, |ui| {
                    if let Some(d) = meas.dims {
                        ui.label(
                            RichText::new(format!(
                                "Size: {:.2} × {:.2} × {:.2} {u_lbl}",
                                d.x * u_scale,
                                d.y * u_scale,
                                d.z * u_scale
                            ))
                            .monospace()
                            .size(9.8)
                            .color(theme.muted),
                        );
                    }
                    if let (Some(vol), Some(area)) = (meas.volume, meas.surface_area) {
                        ui.label(
                            RichText::new(format!(
                                "Vol: {:.3} {u_lbl}³   Area: {:.3} {u_lbl}²",
                                vol * u_vol,
                                area * u_area
                            ))
                            .monospace()
                            .size(10.0)
                            .color(TEAL),
                        );
                    } else if let Some(area) = meas.surface_area {
                        ui.label(
                            RichText::new(format!("Surface Area: {:.3} {u_lbl}²", area * u_area))
                                .monospace()
                                .size(10.0)
                                .color(TEAL),
                        );
                    } else if let Some(len) = meas.curve_length {
                        ui.label(
                            RichText::new(format!("Exact Arc Length: {:.4} {u_lbl}", len * u_scale))
                                .monospace()
                                .size(10.0)
                                .color(TEAL),
                        );
                    }
                });
            }

            // Representation-specific live controls
            match &b.kind {
                BodyKind::Curve3D { closed, .. } => {
                    section_header(ui, "3D Curve Modeling", None);
                    ui.columns(2, |c| {
                        let ext_lbl = if *closed { "Extrude Solid (E)" } else { "Extrude Sheet (E)" };
                        if accent_button(&mut c[0], ext_lbl, ORANGE, StudioTheme::contrast_ink(ORANGE)).clicked() {
                            self.start_modal_extrude_curve(b.id);
                        }
                        if soft_button(&mut c[1], "Revolve Solid", TEAL).clicked() {
                            self.exec_cmd(&format!(r#"{{"op":"revolve_curve","id":{},"axis":"z","angle_deg":360,"solid":true}}"#, b.id), false);
                        }
                    });
                    ui.columns(2, |c| {
                        if soft_button(&mut c[0], "Pipe Sheet (P)", TEAL).clicked() {
                            self.start_modal_pipe(b.id);
                        }
                        if c[1].button("Pipe Solid").clicked() {
                            self.exec_cmd(&format!(r#"{{"op":"pipe_solid","curve_id":{},"radius":0.35}}"#, b.id), false);
                        }
                    });
                    ui.columns(3, |c| {
                        if c[0].button("Offset (O)").clicked() { self.start_modal_offset_curve(b.id); }
                        if c[1].button("Split 50%").clicked() {
                            self.exec_cmd(&format!(r#"{{"op":"split_curve","id":{},"t":0.5}}"#, b.id), false);
                        }
                        if c[2].button("Flip Dir").clicked() {
                            self.exec_cmd(&format!(r#"{{"op":"flip_curve","ids":[{}]}}"#, b.id), false);
                        }
                    });
                    ui.columns(2, |c| {
                        if c[0].button("Rebuild Deg-3").clicked() {
                            self.exec_cmd(&format!(r#"{{"op":"rebuild_curve","id":{},"degree":3,"spans":6}}"#, b.id), false);
                        }
                        if soft_button(&mut c[1], if self.show_combs { "Hide Combs" } else { "Show Combs" }, TEAL).clicked() {
                            self.show_combs = !self.show_combs;
                        }
                    });
                }
                BodyKind::BezierGroup { patches, continuity } => {
                    let (du, dv) = patches.first().map(|p| (p.deg_u(), p.deg_v())).unwrap_or((0, 0));
                    section_header(
                        ui,
                        "Class-A Continuity & Edge Align",
                        Some((&format!("Deg {du}×{dv}"), ORANGE)),
                    );
                    ui.columns(5, |c| {
                        for (i, lv) in ["RAW", "G0", "G1", "G2", "G3"].into_iter().enumerate() {
                            let act = continuity == lv;
                            if toggle_button(&mut c[i], theme, lv, act, ORANGE).clicked() {
                                self.exec_cmd(&format!(r#"{{"op":"align_class_a","id":{},"continuity":"{lv}","mode":"asymmetric","fair":true}}"#, b.id), false);
                                let _ = self.eng.class_a.analyze_selection(&self.doc, &self.selected_ids);
                            }
                        }
                    });
                    ui.columns(3, |c| {
                        for (i, (m, lbl)) in [("asymmetric", "Asym"), ("symmetric", "Symmetric"), ("collinear", "Collinear")].into_iter().enumerate() {
                            if c[i].button(lbl).clicked() {
                                self.exec_cmd(&format!(r#"{{"op":"align_class_a","id":{},"continuity":"{continuity}","mode":"{m}","fair":true}}"#, b.id), false);
                                let _ = self.eng.class_a.analyze_selection(&self.doc, &self.selected_ids);
                            }
                        }
                    });

                    section_header(ui, "Variational Fairing & Degree", None);
                    ui.columns(5, |c| {
                        for (i, lbl) in ["Free", "G0", "G1", "G2", "G3"].into_iter().enumerate() {
                            if toggle_button(&mut c[i], theme, lbl, self.eng.class_a.fair_lock_rows == i, GREEN).clicked() {
                                self.eng.class_a.fair_lock_rows = i;
                            }
                        }
                    });
                    ui.columns(2, |c| {
                        if accent_button(&mut c[0], "Fair Surface", GREEN, StudioTheme::contrast_ink(GREEN)).clicked() {
                            self.run_action("class_a_fair");
                        }
                        if soft_button(&mut c[1], "Analyze Seam", TEAL).clicked() {
                            self.run_action("class_a_analyze");
                        }
                    });
                    ui.columns(4, |c| {
                        if c[0].button("+1 U").clicked() {
                            self.exec_cmd(&format!(r#"{{"op":"elevate_class_a","id":{},"add_u":1}}"#, b.id), false);
                        }
                        if c[1].button("+1 V").clicked() {
                            self.exec_cmd(&format!(r#"{{"op":"elevate_class_a","id":{},"add_v":1}}"#, b.id), false);
                        }
                        if c[2].button("5×5").clicked() {
                            self.exec_cmd(&format!(r#"{{"op":"elevate_class_a","id":{},"deg_u":5,"deg_v":5}}"#, b.id), false);
                        }
                        if c[3].button("7×5").clicked() {
                            self.exec_cmd(&format!(r#"{{"op":"elevate_class_a","id":{},"deg_u":7,"deg_v":5}}"#, b.id), false);
                        }
                    });
                    ui.columns(2, |c| {
                        if accent_button(&mut c[0], "Thicken Sheet", ORANGE, StudioTheme::contrast_ink(ORANGE)).clicked() { self.open_tool(CreateTool::Thicken); }
                        if soft_button(&mut c[1], if self.show_combs { "Hide Combs" } else { "Combs" }, TEAL).clicked() { self.show_combs = !self.show_combs; }
                    });
                    hairline(ui, theme);
                    self.show_class_a_seam_diagnostics_card(ui, theme);
                }
                BodyKind::MultiSided { patch, continuity, .. } => {
                    let (n_sides, loop_gap, g1_c, g2_c) = patch.boundary_loop_report();
                    section_header(
                        ui,
                        "Live Multi-Sided xNURBS Sculpt",
                        Some((&format!("{n_sides}-Side {continuity}"), VIOLET)),
                    );
                    theme.metric_frame().show(ui, |ui| {
                        ui.label(
                            RichText::new(format!(
                                "Loop: {n_sides} edges · Gap: {loop_gap:.2e} · G1: {g1_c}/{n_sides} · G2: {g2_c}/{n_sides}"
                            ))
                            .monospace()
                            .size(9.5)
                            .color(if loop_gap < 1e-3 { GREEN } else { GOLD }),
                        );
                    });
                    ui.columns(3, |c| {
                        for (i, lv) in ["G0", "G1", "G2"].into_iter().enumerate() {
                            if toggle_button(&mut c[i], theme, lv, continuity == lv, ORANGE).clicked() {
                                self.exec_cmd(
                                    &format!(
                                        r#"{{"op":"update_multisided","id":{},"bubble":{:.3},"fullness":{:.3},"continuity":"{lv}"}}"#,
                                        b.id, self.params.ms_bubble, self.params.ms_fullness
                                    ),
                                    false,
                                );
                            }
                        }
                    });
                    let mut ch = ui.add(egui::Slider::new(&mut self.params.ms_bubble, -1.5..=1.8).text("Bubble Dome")).changed();
                    ch |= ui.add(egui::Slider::new(&mut self.params.ms_fullness, 0.15..=1.2).text("Tension")).changed();
                    ui.add(egui::Slider::new(&mut self.eng.class_a.ms_tangent_scale, 0.4..=2.0).text("Ribbon Scale"));
                    if ch || accent_button(ui, "Apply xNURBS Update", theme.accent, theme.accent_ink).clicked() {
                        self.exec_cmd(
                            &format!(
                                r#"{{"op":"update_multisided","id":{},"bubble":{:.3},"fullness":{:.3},"tangent_scale":{:.3}}}"#,
                                b.id, self.params.ms_bubble, self.params.ms_fullness, self.eng.class_a.ms_tangent_scale
                            ),
                            false,
                        );
                        self.eng.class_a.ms_tangent_scale = 1.0;
                    }
                    if soft_button(ui, "Optimize Biharmonic Center", GREEN).clicked() {
                        self.exec_cmd(
                            &format!(
                                r#"{{"op":"update_multisided","id":{},"bubble":{:.3},"fullness":{:.3},"optimize":true}}"#,
                                b.id, self.params.ms_bubble, self.params.ms_fullness
                            ),
                            false,
                        );
                    }
                }
                BodyKind::NurbsGroup { .. } => {
                    ui.columns(2, |c| {
                        if accent_button(&mut c[0], "Drag CVs (1+G)", theme.accent, theme.accent_ink).clicked() { self.set_select_mode(SelectMode::Cv); }
                        if accent_button(&mut c[1], "Thicken Sheet", ORANGE, StudioTheme::contrast_ink(ORANGE)).clicked() { self.open_tool(CreateTool::Thicken); }
                    });
                    ui.columns(2, |c| {
                        if soft_button(&mut c[0], "Promote -> Class-A", GREEN).clicked() { self.run_action("class_a_promote"); }
                        if soft_button(&mut c[1], "Analyze Seam", TEAL).clicked() { self.run_action("class_a_analyze"); }
                    });
                    ui.columns(3, |c| {
                        if c[0].button("Unjoin").clicked() { self.run_action("unjoin"); }
                        if toggle_button(&mut c[1], theme, "Combs", self.show_combs, TEAL).clicked() { self.show_combs = !self.show_combs; }
                        if toggle_button(&mut c[2], theme, "Iso-Grid", self.eng.class_a.show_iso_grid, GOLD).clicked() {
                            self.run_action("toggle_iso_grid");
                        }
                    });
                }
                BodyKind::SubdCage { levels, polynomial, .. } => {
                    section_header(ui, "SubD Conversion", None);
                    ui.columns(2, |c| {
                        if toggle_button(&mut c[0], theme, "G1 Gregory", !*polynomial, theme.accent).clicked() {
                            self.exec_cmd(&format!(r#"{{"op":"subd_update","id":{},"levels":{levels},"polynomial":false}}"#, b.id), false);
                        }
                        if toggle_button(&mut c[1], theme, "Deg-5×5 STEP", *polynomial, theme.accent).clicked() {
                            self.exec_cmd(&format!(r#"{{"op":"subd_update","id":{},"levels":{levels},"polynomial":true}}"#, b.id), false);
                        }
                    });
                    ui.columns(3, |c| {
                        for (l, col) in c.iter_mut().enumerate() {
                            if toggle_button(col, theme, &format!("L{l}"), *levels == l, ORANGE).clicked() {
                                self.exec_cmd(&format!(r#"{{"op":"subd_update","id":{},"levels":{l},"polynomial":{polynomial}}}"#, b.id), false);
                            }
                        }
                    });
                }
                BodyKind::SolidBRep { .. } => {
                    ui.columns(3, |c| {
                        if accent_button(&mut c[0], "Edges (2)", GOLD, StudioTheme::contrast_ink(GOLD)).clicked() { self.set_select_mode(SelectMode::Edge); }
                        if accent_button(&mut c[1], "Faces (3)", ORANGE, StudioTheme::contrast_ink(ORANGE)).clicked() { self.set_select_mode(SelectMode::Face); }
                        if c[2].button("Cut (C)").clicked() { self.open_tool(CreateTool::PlaneCut); }
                    });
                }
                BodyKind::CurvedTrimmed { .. }
                | BodyKind::SdfField(_)
                | BodyKind::PolygonMesh { .. } => {
                    ui.columns(2, |c| {
                        if accent_button(&mut c[0], "Convert -> B-Rep", ORANGE, StudioTheme::contrast_ink(ORANGE)).clicked() {
                            self.run_action("convert_to_brep");
                        }
                        if c[1].button("Plane Cut (C)").clicked() {
                            self.open_tool(CreateTool::PlaneCut);
                        }
                    });
                }
            }

            section_header(ui, "Direct Transform & Pattern", None);
            ui.columns(3, |c| {
                if accent_button(&mut c[0], "Move (G)", theme.accent, theme.accent_ink).clicked() { self.start_modal_move(); }
                if c[1].button("Rotate (R)").clicked() { self.start_modal_rotate(); }
                if c[2].button("Scale (S)").clicked() { self.start_modal_scale(); }
            });
            ui.columns(3, |c| {
                if soft_button(&mut c[0], "Mirror", TEAL).clicked() { self.open_tool(CreateTool::Mirror); }
                if c[1].button("Array").clicked() { self.open_tool(CreateTool::Array); }
                if c[2].button("Save Asset").clicked() { self.save_selected_asset(); }
            });
            ui.columns(2, |c| {
                if c[0].button("Duplicate (⇧D)").clicked() { self.run_action("duplicate"); }
                if accent_button(&mut c[1], "Delete (X)", Color32::from_rgba_unmultiplied(RED.r(), RED.g(), RED.b(), 36), RED).clicked() {
                    self.run_action("delete");
                }
            });
            return;
        }

        // 7. Multi-Body Selection (>2)
        if self.selected_ids.len() > 2 {
            if selection_banner(ui, theme, &format!("{} Bodies Selected", self.selected_ids.len()), theme.accent) {
                self.clear_selection();
                return;
            }
            ui.columns(3, |c| {
                if accent_button(&mut c[0], "Move (G)", theme.accent, theme.accent_ink).clicked() { self.start_modal_move(); }
                if c[1].button("Rotate (R)").clicked() { self.start_modal_rotate(); }
                if c[2].button("Scale (S)").clicked() { self.start_modal_scale(); }
            });
            ui.columns(2, |c| {
                if soft_button(&mut c[0], "Join Bodies", TEAL).clicked() { self.run_action("join"); }
                if c[1].button("Mirror (Alt+X)").clicked() { self.open_tool(CreateTool::Mirror); }
            });
            ui.columns(2, |c| {
                if c[0].button("Group (^G)").clicked() { self.run_action("group"); }
                if c[1].button("Ungroup").clicked() { self.run_action("ungroup"); }
            });
            if accent_button(ui, "Delete Selected", Color32::from_rgba_unmultiplied(RED.r(), RED.g(), RED.b(), 36), RED).clicked() {
                self.run_action("delete");
            }
            return;
        }

        // 8. Active Class-A Continuity Diagnostics (when triggered with no body selected)
        if !self.eng.class_a.seam_reports.is_empty() {
            card_header_band(ui, theme, "Class-A Seam Diagnostics", Some(("G0–G3", GREEN)));
            self.show_class_a_seam_diagnostics_card(ui, theme);
            return;
        }

        // 9. Clean Minimalist Direct-Modeling Quick Guide
        card_header_band(ui, theme, "Aether Studio · wgpu + egui", Some(("4× MSAA", GREEN)));
        ui.label(
            RichText::new(
                "• 1–5: CV / Edge / Face / Body / All · Space: CPlane\n\
                 • 1 + G: Live 3D CV Drag on Curves, NURBS & SubD\n\
                 • G / R / S: Modal Transform (X/Y/Z lock, Tab, RMB OK)\n\
                 • B: Drag Fillet (+) / Chamfer (−) · E: Push/Pull / Extrude\n\
                 • L: Loft · ⇧P: Sweep · P: Pipe · Alt+X: Mirror · C: Cut\n\
                 • F: 75+ Commands · ⇧Q: Pie Menu · [ / ]: Hide Panels",
            )
            .size(10.3)
            .color(theme.muted),
        );
        ui.columns(2, |c| {
            if accent_button(&mut c[0], "2D Sketch (K)", theme.accent, theme.accent_ink).clicked() {
                self.open_sketch_context();
            }
            if soft_button(&mut c[1], "xNURBS Patch", TEAL).clicked() {
                self.open_tool(CreateTool::Xnurbs);
            }
        });
        ui.columns(2, |c| {
            if c[0].button("Rep Colors (T)").clicked() { self.run_action("toggle_rep"); }
            if c[1].button("Export .SVG View").clicked() { self.export_file_dialog("svg"); }
        });
    }

    /// Reusable Class-A Seam Continuity Diagnostics, Reflection Shaders & 3D Comb Cockpit.
    pub(crate) fn show_class_a_seam_diagnostics_card(&mut self, ui: &mut egui::Ui, theme: &StudioTheme) {
        section_header(ui, "Class-A Seam Continuity & Reflection", Some(("Live 3D", TEAL)));
        ui.columns(4, |c| {
            for (i, (lv, lbl)) in [
                (Continuity::G0, "G0"),
                (Continuity::G1, "G1"),
                (Continuity::G2, "G2"),
                (Continuity::G3, "G3"),
            ]
            .into_iter()
            .enumerate()
            {
                if toggle_button(&mut c[i], theme, lbl, self.eng.class_a.target_level == lv, TEAL).clicked() {
                    self.eng.class_a.target_level = lv;
                }
            }
        });
        ui.columns(2, |c| {
            if soft_button(&mut c[0], "Analyze Seams", GREEN).clicked() {
                self.run_action("class_a_analyze");
            }
            if c[1].button("Clear Overlays").clicked() {
                self.eng.class_a.clear_seams();
            }
        });

        let mut select_seam_bodies: Option<(u64, u64)> = None;
        for seam in &self.eng.class_a.seam_reports {
            let s = seam.report.summary;
            let grade = seam.report.achieved_engineering_grade();
            let pass_target = seam.report.meets_engineering_grade(self.eng.class_a.target_level);
            let border_col = if pass_target { GREEN } else { RED };
            egui::Frame::NONE
                .fill(theme.card_bg)
                .stroke(Stroke::new(1.0, border_col))
                .corner_radius(CornerRadius::same(6))
                .inner_margin(Margin::same(6))
                .show(ui, |ui| {
                    ui.horizontal(|ui| {
                        let lbl = if seam.body_a == seam.body_b {
                            format!("{} (#{})", seam.label, seam.body_a)
                        } else {
                            format!("{} (#{}↔#{})", seam.label, seam.body_a, seam.body_b)
                        };
                        if ui
                            .add(egui::Label::new(RichText::new(lbl).strong().size(9.6).color(theme.text)).sense(egui::Sense::click()))
                            .on_hover_text("Click to select seam body/pair")
                            .clicked()
                        {
                            select_seam_bodies = Some((seam.body_a, seam.body_b));
                        }
                    });
                    ui.horizontal(|ui| {
                        for (lv, lbl) in [
                            (Continuity::G0, "G0"),
                            (Continuity::G1, "G1"),
                            (Continuity::G2, "G2"),
                            (Continuity::G3, "G3"),
                        ] {
                            let ok = grade.is_some_and(|g| g >= lv);
                            let col = theme.readable_accent(if ok { GREEN } else { RED });
                            ui.label(
                                RichText::new(format!("{lbl}{}", if ok { "✓" } else { "✗" }))
                                    .monospace()
                                    .strong()
                                    .size(9.5)
                                    .color(col),
                            );
                        }
                    });
                    ui.label(
                        RichText::new(format!(
                            "Gap: {:.2e}  ·  G1: {:.3}°\nG2 Δκ_n: {:.2e}  ·  G3 Δdκ: {:.2e}",
                            s.max_position_gap,
                            s.max_normal_angle_deg,
                            s.max_normal_curvature_diff,
                            s.max_cross_curvature_rate_diff
                        ))
                        .monospace()
                        .size(9.2)
                        .color(theme.muted),
                    );
                });
        }
        if let Some((a, b)) = select_seam_bodies {
            self.selected_ids = if a == b { vec![a] } else { vec![a, b] };
        }

        ui.horizontal(|ui| {
            ui.checkbox(&mut self.eng.class_a.show_seam_overlay, "3D Combs");
            ui.checkbox(&mut self.eng.class_a.show_iso_grid, "U/V Iso-Grid");
        });
        ui.columns(4, |c| {
            for (i, m) in SeamCombMetric::ALL.into_iter().enumerate() {
                if toggle_button(&mut c[i], theme, m.label(), self.eng.class_a.comb_metric == m, ACCENT).clicked() {
                    self.eng.class_a.comb_metric = m;
                }
            }
        });
        ui.add(egui::Slider::new(&mut self.eng.class_a.comb_scale, 0.2..=4.0).text("Comb Scale"));

        ui.columns(4, |c| {
            if toggle_button(&mut c[0], theme, "Zebra", self.shader_mode == 1, VIOLET).clicked() {
                self.shader_mode = if self.shader_mode == 1 { 0 } else { 1 };
            }
            if toggle_button(&mut c[1], theme, "Isophote", self.shader_mode == 12, TEAL).clicked() {
                self.run_action("sh_12");
            }
            if toggle_button(&mut c[2], theme, "Gauss K", self.shader_mode == 3, ORANGE).clicked() {
                self.shader_mode = if self.shader_mode == 3 { 0 } else { 3 };
            }
            if toggle_button(&mut c[3], theme, "Mean H", self.shader_mode == 9, GOLD).clicked() {
                self.shader_mode = if self.shader_mode == 9 { 0 } else { 9 };
            }
        });
        ui.horizontal(|ui| {
            ui.add(egui::DragValue::new(&mut self.eng.class_a.zebra_freq).range(4.0..=48.0).speed(0.5).prefix("Z-Freq: "));
            ui.add(egui::DragValue::new(&mut self.eng.class_a.zebra_angle_deg).range(0.0..=180.0).speed(1.0).prefix("Ang: ").suffix("°"));
            ui.checkbox(&mut self.eng.class_a.zebra_animate, "Sweep");
        });
        ui.horizontal(|ui| {
            ui.add(egui::DragValue::new(&mut self.eng.class_a.isophote_freq).range(4.0..=36.0).speed(0.5).prefix("Iso: "));
            ui.add(egui::DragValue::new(&mut self.eng.class_a.curv_gain).range(0.15..=6.0).speed(0.05).prefix("K-Gain: "));
        });
    }

    // ===================== 8. Fuzzy Command Search Palette (`F` / `Ctrl+K`) =====================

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
                        ui.label(RichText::new("COMMAND PALETTE").size(9.5).strong().color(theme.muted));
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
                                RichText::new(format!("{} / {}", matches.len(), PALETTE_CMDS.len()))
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
                                .hint_text("Search 100+ CAD/CAE/CAM commands (sheet metal, fea, cam, hlr, formula, iges, 3mf)..."),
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
                                    RichText::new(format!("No commands matching \"{}\"", self.palette_query.trim()))
                                        .size(10.8)
                                        .color(theme.muted),
                                );
                                ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
                                    if soft_button(ui, "Clear Query", theme.accent).clicked() {
                                        self.palette_query.clear();
                                        self.palette_sel = 0;
                                    }
                                });
                            });
                        });
                    } else {
                        egui::ScrollArea::vertical().max_height(340.0).show(ui, |ui| {
                            for (i, c) in matches.iter().enumerate() {
                                let is_sel = i == self.palette_sel;
                                let row = egui::Frame::NONE
                                    .fill(if is_sel {
                                        Color32::from_rgba_unmultiplied(theme.accent.r(), theme.accent.g(), theme.accent.b(), 36)
                                    } else {
                                        Color32::TRANSPARENT
                                    })
                                    .stroke(Stroke::new(1.0, if is_sel { theme.accent } else { Color32::TRANSPARENT }))
                                    .corner_radius(CornerRadius::same(6))
                                    .inner_margin(Margin::symmetric(8, 5))
                                    .show(ui, |ui| {
                                        ui.horizontal(|ui| {
                                            ui.label(RichText::new(c.cat.to_uppercase()).size(9.0).color(theme.muted));
                                            ui.label(RichText::new(c.name).strong().size(11.3).color(theme.text));
                                            if !c.kbd.is_empty() {
                                                ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
                                                    kbd_badge(ui, &theme, c.kbd, Some(theme.accent));
                                                });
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
                            ui.label(RichText::new("Click outside to dismiss").size(9.4).color(theme.muted));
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

    // ===================== 9. Context-Aware Radial Pie Menu (`Shift+Q`) =====================

    pub fn show_pie_menu(&mut self, ctx: &egui::Context) {
        if !self.pie_open {
            return;
        }
        let curves = self.selected_curve_ids();
        let items: Vec<PieItem> = if self.picked_edges.as_ref().is_some_and(|p| !p.edge_indices.is_empty()) {
            vec![
                PieItem { label: "Fillet / Bevel", kbd: "B",  action: "bevel" },
                PieItem { label: "Tangent Chain",  kbd: "",   action: "expand_tangent" },
                PieItem { label: "All Convex",     kbd: "",   action: "all_convex" },
                PieItem { label: "Parent Body",    kbd: "^4", action: "conv_body" },
                PieItem { label: "Face Mode",      kbd: "3",  action: "mode_face" },
                PieItem { label: "Rep Colors",     kbd: "T",  action: "toggle_rep" },
                PieItem { label: "2D .SVG",        kbd: "",   action: "exp_svg" },
                PieItem { label: "Search",         kbd: "F",  action: "search" },
            ]
        } else if self.picked_face.is_some() {
            vec![
                PieItem { label: "Push / Pull",  kbd: "E",  action: "push_pull" },
                PieItem { label: "Shell Hollow", kbd: "O",  action: "shell" },
                PieItem { label: "Sketch Face",  kbd: "K",  action: "sketch" },
                PieItem { label: "Align CPlane", kbd: "␣",  action: "cplane" },
                PieItem { label: "Edges",        kbd: "^2", action: "conv_edge" },
                PieItem { label: "Parent Body",  kbd: "^4", action: "conv_body" },
                PieItem { label: "Rep Colors",   kbd: "T",  action: "toggle_rep" },
                PieItem { label: "Search",       kbd: "F",  action: "search" },
            ]
        } else if !curves.is_empty() {
            vec![
                PieItem { label: if curves.len() >= 2 { "Loft Curves" } else { "Extrude" }, kbd: if curves.len() >= 2 { "L" } else { "E" }, action: if curves.len() >= 2 { "loft" } else { "extrude_curve" } },
                PieItem { label: if curves.len() >= 2 { "Sweep" } else { "Pipe Tube" }, kbd: if curves.len() >= 2 { "⇧P" } else { "P" }, action: if curves.len() >= 2 { "sweep" } else { "pipe" } },
                PieItem { label: "Offset Curve", kbd: "O",     action: "offset_curve" },
                PieItem { label: "Drag CVs",     kbd: "1",     action: "mode_cv" },
                PieItem { label: "Curv Combs",   kbd: "",      action: "toggle_combs" },
                PieItem { label: "Move",         kbd: "G",     action: "move" },
                PieItem { label: "Mirror",       kbd: "Alt+X", action: "tool_mirror" },
                PieItem { label: "Search",       kbd: "F",     action: "search" },
            ]
        } else if !self.selected_ids.is_empty() {
            vec![
                PieItem { label: "Move",        kbd: "G",     action: "move" },
                PieItem { label: "Rotate",      kbd: "R",     action: "rotate" },
                PieItem { label: "Scale",       kbd: "S",     action: "scale" },
                PieItem { label: "Mirror",      kbd: "Alt+X", action: "tool_mirror" },
                PieItem { label: "Plane Cut",   kbd: "C",     action: "tool_cut" },
                PieItem { label: "Boolean Cut", kbd: "Q",     action: "bool_diff" },
                PieItem { label: "Array",       kbd: "",      action: "tool_array" },
                PieItem { label: "Delete",      kbd: "X",     action: "delete" },
            ]
        } else {
            vec![
                PieItem { label: "2D Sketch", kbd: "K", action: "sketch" },
                PieItem { label: "3D Spline", kbd: "",  action: "tool_spline" },
                PieItem { label: "Box Solid", kbd: "",  action: "tool_box" },
                PieItem { label: "Cylinder",  kbd: "",  action: "tool_cyl" },
                PieItem { label: "xNURBS",    kbd: "",  action: "tool_xnurbs" },
                PieItem { label: "Loft Surf", kbd: "L", action: "loft" },
                PieItem { label: "2D .SVG",   kbd: "",  action: "exp_svg" },
                PieItem { label: "Search",    kbd: "F", action: "search" },
            ]
        };

        let theme = self.theme();
        if let Some(act) = show_radial_pie_menu(ctx, self.pie_center, &items, &theme) {
            self.pie_open = false;
            if act != "__close" {
                self.run_action(act);
            }
        }
    }
}

fn draw_rollback_divider(ui: &mut egui::Ui, color: Color32, label: &str) {
    ui.horizontal(|ui| {
        let (r, _) = ui.allocate_exact_size(Vec2::new(ui.available_width(), 14.0), egui::Sense::hover());
        let y = r.center().y;
        ui.painter().line_segment([egui::Pos2::new(r.left(), y), egui::Pos2::new(r.right(), y)], Stroke::new(1.8, color));
        ui.painter().rect_filled(
            egui::Rect::from_center_size(r.center(), Vec2::new(108.0, 13.0)),
            CornerRadius::same(4),
            color,
        );
        ui.painter().text(
            r.center(),
            Align2::CENTER_CENTER,
            label,
            egui::FontId::proportional(8.8),
            Color32::from_rgb(18, 22, 28),
        );
    });
}

#[allow(clippy::too_many_arguments)]
fn feature_len_fx_row(
    ui: &mut egui::Ui,
    theme: &StudioTheme,
    label: &str,
    param_key: &str,
    val: &mut f64,
    range: std::ops::RangeInclusive<f64>,
    unit: LengthUnit,
    formulas: &FormulaSheetState,
    bindings: &mut BTreeMap<String, String>,
    salt_base: &str,
) -> bool {
    let mut committed = false;
    let is_bound = bindings.contains_key(param_key);
    prop_row(ui, theme, label, |ui| {
        ui.horizontal(|ui| {
            ui.spacing_mut().item_spacing.x = 3.0;
            let prev_w = ui.spacing().slider_width;
            ui.spacing_mut().slider_width = 74.0;
            let r = unit_slider(ui, val, range.clone(), unit);
            ui.spacing_mut().slider_width = prev_w;
            if r.drag_stopped() || (r.changed() && !r.dragged()) {
                bindings.remove(param_key);
                committed = true;
            }
            if feature_fx_bind_popover(
                ui,
                theme,
                param_key,
                val,
                range,
                Some(unit),
                formulas,
                bindings,
                &format!("{salt_base}_{param_key}"),
                is_bound,
            ) {
                committed = true;
            }
        });
    });
    committed
}

#[allow(clippy::too_many_arguments)]
fn feature_deg_fx_row(
    ui: &mut egui::Ui,
    theme: &StudioTheme,
    label: &str,
    param_key: &str,
    val: &mut f64,
    range: std::ops::RangeInclusive<f64>,
    formulas: &FormulaSheetState,
    bindings: &mut BTreeMap<String, String>,
    salt_base: &str,
) -> bool {
    let mut committed = false;
    let is_bound = bindings.contains_key(param_key);
    let suffix = if param_key.starts_with('s') { "×" } else { "°" };
    prop_row(ui, theme, label, |ui| {
        ui.horizontal(|ui| {
            ui.spacing_mut().item_spacing.x = 3.0;
            let prev_w = ui.spacing().slider_width;
            ui.spacing_mut().slider_width = 74.0;
            let r = ui.add(egui::Slider::new(val, range.clone()).suffix(suffix).fixed_decimals(2));
            ui.spacing_mut().slider_width = prev_w;
            if r.drag_stopped() || (r.changed() && !r.dragged()) {
                bindings.remove(param_key);
                committed = true;
            }
            if feature_fx_bind_popover(
                ui,
                theme,
                param_key,
                val,
                range,
                None,
                formulas,
                bindings,
                &format!("{salt_base}_{param_key}"),
                is_bound,
            ) {
                committed = true;
            }
        });
    });
    committed
}

#[allow(clippy::too_many_arguments)]
fn feature_fx_bind_popover(
    ui: &mut egui::Ui,
    theme: &StudioTheme,
    param_key: &str,
    val: &mut f64,
    range: std::ops::RangeInclusive<f64>,
    unit: Option<LengthUnit>,
    formulas: &FormulaSheetState,
    bindings: &mut BTreeMap<String, String>,
    id_salt: &str,
    is_bound: bool,
) -> bool {
    let mut changed = false;
    let expr_id = egui::Id::unique(("aether_feat_fx_expr", id_salt));
    let err_id = egui::Id::unique(("aether_feat_fx_err", id_salt));
    let fx_col = if is_bound { TEAL } else { theme.muted };
    let btn_txt = if is_bound {
        RichText::new("fx●").monospace().strong().size(9.2).color(fx_col)
    } else {
        RichText::new("fx").monospace().strong().size(9.2).color(fx_col)
    };
    let menu_resp = ui.menu_button(btn_txt, |ui| {
        ui.set_min_width(220.0);
        ui.label(
            RichText::new(format!("LIVE fx BINDING FOR '{param_key}'"))
                .size(9.0)
                .strong()
                .color(theme.muted),
        );
        let mut expr_buf: String = ui
            .ctx()
            .data(|d| d.get_temp::<String>(expr_id))
            .unwrap_or_else(|| bindings.get(param_key).cloned().unwrap_or_default());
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
            if ui.small_button("Bind").clicked() {
                apply_expr = true;
            }
        });
        if apply_expr {
            let cleaned = expr_buf.trim().trim_start_matches('=').trim().to_string();
            match formulas.eval_expr(&cleaned) {
                Ok(v) => {
                    *val = v.clamp(*range.start(), *range.end());
                    bindings.insert(param_key.to_string(), cleaned.clone());
                    expr_buf = cleaned;
                    err_msg = None;
                    changed = true;
                    ui.close();
                }
                Err(e) => {
                    err_msg = Some(e);
                }
            }
        }
        if is_bound && ui.small_button(RichText::new("× Unbind fx").color(ORANGE)).clicked() {
            bindings.remove(param_key);
            expr_buf.clear();
            err_msg = None;
            changed = true;
            ui.close();
        }
        if let Some(ref e) = err_msg {
            ui.label(RichText::new(e).size(9.2).color(RED));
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
                if let Some(&fv) = formulas.evaluated.get(name) {
                    let lbl = if let Some(u) = unit {
                        format!("{name}  =  {:.2} {}", fv * u.factor(), u.suffix())
                    } else {
                        format!("{name}  =  {fv:.2}")
                    };
                    if ui
                        .button(RichText::new(lbl).monospace().size(10.0))
                        .on_hover_text(format!("Bind '{param_key} = {name}' ({} = {})", name, row.expr))
                        .clicked()
                    {
                        *val = fv.clamp(*range.start(), *range.end());
                        bindings.insert(param_key.to_string(), name.to_string());
                        changed = true;
                        ui.close();
                    }
                }
            }
        }
    });
    let hover = match bindings.get(param_key) {
        Some(expr) => format!("Bound to live fx formula: '{param_key} = {expr}'\nClick to edit or unbind"),
        None => "Bind this parameter live to an fx Formula Sheet variable or expression".to_string(),
    };
    menu_resp.response.on_hover_text(hover);
    changed
}

/// Interactive bottom vertical + corner resize grip bar for floating side CAD panels
/// (Left Browser / Outliner and Right Context Inspector).
#[allow(clippy::too_many_arguments)]
fn panel_resize_footer(
    ui: &mut egui::Ui,
    theme: &StudioTheme,
    cur_w: f32,
    cur_h: f32,
    min_h: f32,
    max_h: f32,
    min_w: f32,
    max_w: f32,
    corner_on_right: bool,
    out_h: &mut Option<f32>,
    out_w: &mut Option<f32>,
) {
    let footer_h = 14.0;
    let corner_w = 16.0;
    let bar_w = (cur_w - corner_w).max(40.0);

    ui.horizontal(|ui| {
        ui.spacing_mut().item_spacing = Vec2::ZERO;

        let draw_corner = |ui: &mut egui::Ui, out_h: &mut Option<f32>, out_w: &mut Option<f32>| {
            let (rect, resp) = ui.allocate_exact_size(Vec2::new(corner_w, footer_h), egui::Sense::click_and_drag());
            let cursor = if corner_on_right {
                egui::CursorIcon::ResizeNwSe
            } else {
                egui::CursorIcon::ResizeNeSw
            };
            let resp = resp
                .on_hover_cursor(cursor)
                .on_hover_text("Drag corner to resize width & height · Double-click to reset");
            let hot = resp.hovered() || resp.dragged();
            let col = if hot {
                theme.accent
            } else {
                theme.muted.gamma_multiply(0.55)
            };
            let p = ui.painter();
            p.line_segment(
                [egui::Pos2::new(rect.left(), rect.top() + 0.5), egui::Pos2::new(rect.right(), rect.top() + 0.5)],
                Stroke::new(1.0, theme.divider),
            );
            if corner_on_right {
                p.line_segment(
                    [egui::Pos2::new(rect.right() - 10.0, rect.bottom() - 2.0), egui::Pos2::new(rect.right() - 2.0, rect.bottom() - 10.0)],
                    Stroke::new(1.2, col),
                );
                p.line_segment(
                    [egui::Pos2::new(rect.right() - 6.0, rect.bottom() - 2.0), egui::Pos2::new(rect.right() - 2.0, rect.bottom() - 6.0)],
                    Stroke::new(1.2, col),
                );
            } else {
                p.line_segment(
                    [egui::Pos2::new(rect.left() + 2.0, rect.bottom() - 10.0), egui::Pos2::new(rect.left() + 10.0, rect.bottom() - 2.0)],
                    Stroke::new(1.2, col),
                );
                p.line_segment(
                    [egui::Pos2::new(rect.left() + 2.0, rect.bottom() - 6.0), egui::Pos2::new(rect.left() + 6.0, rect.bottom() - 2.0)],
                    Stroke::new(1.2, col),
                );
            }
            if resp.dragged() {
                let d = resp.drag_delta();
                let dx = if corner_on_right { d.x } else { -d.x };
                *out_w = Some((cur_w + dx).clamp(min_w, max_w));
                *out_h = Some((cur_h + d.y).clamp(min_h, max_h));
            } else if resp.double_clicked() {
                *out_w = None;
                *out_h = None;
            }
        };

        let draw_vbar = |ui: &mut egui::Ui, out_h: &mut Option<f32>| {
            let (rect, resp) = ui.allocate_exact_size(Vec2::new(bar_w, footer_h), egui::Sense::click_and_drag());
            let resp = resp
                .on_hover_cursor(egui::CursorIcon::ResizeVertical)
                .on_hover_text("Drag to resize panel downward · Double-click to toggle Full / Default height");
            let hot = resp.hovered() || resp.dragged();
            let p = ui.painter();
            p.line_segment(
                [egui::Pos2::new(rect.left(), rect.top() + 0.5), egui::Pos2::new(rect.right(), rect.top() + 0.5)],
                Stroke::new(1.0, if hot { theme.accent } else { theme.divider }),
            );
            let pill_col = if hot {
                theme.accent
            } else {
                theme.muted.gamma_multiply(0.45)
            };
            let pill = egui::Rect::from_center_size(
                egui::Pos2::new(rect.center().x, rect.center().y + 1.0),
                Vec2::new(if hot { 44.0 } else { 34.0 }, 3.0),
            );
            p.rect_filled(pill, CornerRadius::same(2), pill_col);
            if resp.dragged() {
                *out_h = Some((cur_h + resp.drag_delta().y).clamp(min_h, max_h));
            } else if resp.double_clicked() {
                if cur_h >= max_h - 24.0 {
                    *out_h = None;
                } else {
                    *out_h = Some(max_h);
                }
            }
        };

        if corner_on_right {
            draw_vbar(ui, out_h);
            draw_corner(ui, out_h, out_w);
        } else {
            draw_corner(ui, out_h, out_w);
            draw_vbar(ui, out_h);
        }
    });
}
