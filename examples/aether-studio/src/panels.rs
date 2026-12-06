use std::collections::BTreeMap;

use eframe::egui::{self, Align2, Color32, CornerRadius, Margin, RichText, Stroke, Vec2};
use kernel_math::DVec3;

use crate::app::{
    CreateTool, ModalAxis, ModalKind, OutlinerTab, RepFilter, SelectMode, StudioApp, TopPopover,
};
use crate::document::{BodyKind, RepInfo};
use crate::icons::{CadIcon, icon_button, icon_label_button, paint_icon};
use crate::theme::{
    ACCENT, GOLD, GREEN, ORANGE, RED, StudioTheme, TEAL, ThemeMode, VIOLET, accent_button,
    card_header_band, hairline, rep_colors, rep_pill, section_header, selection_banner,
    soft_button, toggle_button,
};
use crate::widgets::{
    NavAction, PieItem, ViewportPill, show_radial_pie_menu, show_view_navigator,
    show_viewport_status_pills,
};
use crate::workbenches::ActiveWorkbench;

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
    PaletteCmd { cat: "Solid", name: "Draft / Taper Selected Planar Face (+5°)", kbd: "", action: "draft_face" },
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
    PaletteCmd { cat: "Analysis", name: "Toggle Auto-Scale 3D Curvature Combs", kbd: "", action: "toggle_combs" },
    PaletteCmd { cat: "Analysis", name: "Curvature Shader: Gaussian K", kbd: "", action: "sh_3" },
    PaletteCmd { cat: "Analysis", name: "Curvature Shader: Mean H", kbd: "", action: "sh_9" },
    PaletteCmd { cat: "Analysis", name: "Curvature Shader: Max Principal κ", kbd: "", action: "sh_10" },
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
    PaletteCmd { cat: "File", name: "Import ISO STEP AP242 (.step)", kbd: "", action: "import_step" },
    PaletteCmd { cat: "File", name: "Import IGES 5.3 NURBS (.igs)", kbd: "", action: "import_iges" },
    PaletteCmd { cat: "File", name: "Import Wavefront OBJ (.obj)", kbd: "", action: "import_obj" },
    PaletteCmd { cat: "File", name: "Import Stanford PLY (.ply)", kbd: "", action: "import_ply" },
    PaletteCmd { cat: "File", name: "Open Native Binary Solid (.aetherb)", kbd: "^O", action: "open_aetherb" },
    PaletteCmd { cat: "File", name: "Save Native Binary Solid (.aetherb)", kbd: "^S", action: "exp_aetherb" },
    PaletteCmd { cat: "File", name: "Export ISO STEP AP242 (.step)", kbd: "", action: "exp_step" },
    PaletteCmd { cat: "File", name: "Export IGES 5.3 NURBS (.igs)", kbd: "", action: "exp_igs" },
    PaletteCmd { cat: "File", name: "Export 3MF Print Package (.3mf)", kbd: "", action: "exp_3mf" },
    PaletteCmd { cat: "File", name: "Export 2D Hidden-Line Technical Drawing (.svg)", kbd: "", action: "exp_svg" },
    PaletteCmd { cat: "File", name: "Export glTF 2.0 (.glb)", kbd: "", action: "exp_glb" },
    PaletteCmd { cat: "File", name: "Export Binary STL (.stl)", kbd: "", action: "exp_stl" },
    PaletteCmd { cat: "File", name: "Export Wavefront OBJ (.obj)", kbd: "", action: "exp_obj" },
    PaletteCmd { cat: "File", name: "Export Stanford PLY Binary (.ply)", kbd: "", action: "exp_ply" },
    PaletteCmd { cat: "File", name: "Export C99/C++17 SDK Header (aether_kernel.h)", kbd: "", action: "exp_header" },
    PaletteCmd { cat: "Workbench", name: "Switch Workbench: Direct & NURBS Modeling", kbd: "Alt+1", action: "wb_model" },
    PaletteCmd { cat: "Workbench", name: "Switch Workbench: Sheet Metal & 2D Nesting", kbd: "Alt+2", action: "wb_sheet" },
    PaletteCmd { cat: "Workbench", name: "Switch Workbench: 3D Assembly & GD&T Tolerance", kbd: "Alt+3", action: "wb_asm" },
    PaletteCmd { cat: "Workbench", name: "Switch Workbench: 4-View HLR Technical Drawings", kbd: "Alt+4", action: "wb_draw" },
    PaletteCmd { cat: "Workbench", name: "Switch Workbench: CNC CAM & 3D Printing Slicer", kbd: "Alt+5", action: "wb_cam" },
    PaletteCmd { cat: "Workbench", name: "Switch Workbench: FEA, Thermal & SIMP TopOpt", kbd: "Alt+6", action: "wb_fea" },
    PaletteCmd { cat: "Workbench", name: "Switch Workbench: Inspect, Mold, Defeature & Mesh", kbd: "Alt+7", action: "wb_inspect" },
    PaletteCmd { cat: "Params", name: "Open fx Symbolic Formula & Parameter Sheet", kbd: "", action: "toggle_formulas" },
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
            "draft_face" => {
                if let Some(pf) = self.picked_face.clone() {
                    if self.exec_cmd(
                        &format!(r#"{{"op":"draft_face","id":{},"face_index":{},"angle_deg":5.0,"axis":"z"}}"#, pf.body_id, pf.face_index),
                        false,
                    ) {
                        self.picked_face = None;
                    }
                } else {
                    self.set_toast("Pick a side planar face (Mode 3) first", true);
                }
            }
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
            "sh_1" => self.shader_mode = 1,
            "sh_3" => self.shader_mode = 3,
            "sh_7" => self.shader_mode = 7,
            "sh_8" => self.shader_mode = 8,
            "sh_9" => self.shader_mode = 9,
            "sh_10" => self.shader_mode = 10,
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
            "frame" => self.cam.frame_scene(&self.doc, &self.selected_ids),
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
            "wb_draw" => self.set_workbench(ActiveWorkbench::Drawing),
            "wb_cam" => self.set_workbench(ActiveWorkbench::Cam),
            "wb_fea" => self.set_workbench(ActiveWorkbench::Fea),
            "wb_inspect" => self.set_workbench(ActiveWorkbench::Inspect),
            "toggle_formulas" => self.eng.formulas.open = !self.eng.formulas.open,
            "show_shortcuts" => self.eng.shortcuts_open = !self.eng.shortcuts_open,
            "undo" => { self.exec_cmd(r#"{"op":"undo"}"#, false); }
            "redo" => { self.exec_cmd(r#"{"op":"redo"}"#, false); }
            "search" => {
                self.palette_open = true;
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

    // ===================== 1. Top-Center Selection Mode & CPlane Bar =====================

    pub fn show_top_selection_bar(&mut self, ctx: &egui::Context) {
        let theme = self.theme();
        egui::Area::new(egui::Id::unique("aether_sel_bar"))
            .anchor(Align2::CENTER_TOP, Vec2::new(0.0, 38.0))
            .show(ctx, |ui| {
                theme.panel_frame(4).show(ui, |ui| {
                    ui.horizontal(|ui| {
                        ui.spacing_mut().item_spacing.x = 4.0;
                        let modes = [
                            (SelectMode::Cv,   "1 CV",   VIOLET, "Control Vertex / Point Mode (1) — Select CV + G to drag live in 3D"),
                            (SelectMode::Edge, "2 Edge", GOLD,   "Edge Mode (2) — Tangent Propagation + Fillet/Chamfer (B)"),
                            (SelectMode::Face, "3 Face", ORANGE, "Face Mode (3) — Push/Pull (E), Shell (O), Sketch (K), CPlane (Space)"),
                            (SelectMode::Body, "4 Body", ACCENT, "Body Mode (4) — Move (G), Rotate (R), Scale (S), Boolean (Q)"),
                            (SelectMode::All,  "5 All",  GREEN,  "Smart All Mode (5) — Auto-picks Edges, Curves, Faces & Bodies"),
                        ];
                        for (mode, lbl, col, tip) in modes {
                            let active = self.select_mode == mode;
                            if toggle_button(ui, &theme, lbl, active, col)
                                .on_hover_text(tip)
                                .clicked()
                            {
                                self.set_select_mode(mode);
                            }
                        }
                        ui.separator();
                        if icon_label_button(
                            ui,
                            &theme,
                            CadIcon::CPlane,
                            "CPlane",
                            self.cplane.is_some(),
                            Some(TEAL),
                        )
                        .on_hover_text("Temporary Construction Plane from selected Face/Body (Space)")
                        .clicked()
                        {
                            self.toggle_construction_plane();
                        }
                        if icon_label_button(ui, &theme, CadIcon::Search, "Search (F)", false, None)
                            .on_hover_text("Fuzzy Command Palette (F)")
                            .clicked()
                        {
                            self.palette_open = true;
                            self.palette_query.clear();
                            self.palette_sel = 0;
                        }
                        if icon_label_button(ui, &theme, CadIcon::Pie, "Pie", self.pie_open, None)
                            .on_hover_text("Context-Aware Radial Pie Menu (Shift+Q)")
                            .clicked()
                        {
                            self.pie_open = true;
                            self.pie_center = ctx.content_rect().center();
                        }
                    });
                });
            });
    }

    /// Persistent one-click dismissible viewport status pills (Section Cut, CPlane, Ortho,
    /// non-default Shader, Wireframe, Hidden Bodies) displayed beneath the top selection bar.
    pub fn show_viewport_status_bar(&mut self, ctx: &egui::Context) {
        let theme = self.theme();
        let mut pills: Vec<ViewportPill> = Vec::new();
        if self.section_axis != 0 {
            let ax = match self.section_axis {
                1 => "X",
                2 => "Y",
                _ => "Z",
            };
            pills.push(ViewportPill {
                id: "section",
                label: format!("Section {ax} = {:.2}", self.section_pos),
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

        if let Some(dismissed) = show_viewport_status_pills(ctx, &pills, &theme) {
            match dismissed {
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

    // ===================== 2. Slim Floating Left Creation Rail =====================

    pub fn show_left_tool_rail(&mut self, ctx: &egui::Context) {
        let theme = self.theme();
        egui::Area::new(egui::Id::unique("aether_tool_rail"))
            .anchor(Align2::LEFT_TOP, Vec2::new(10.0, 38.0))
            .show(ctx, |ui| {
                theme.panel_frame(5).show(ui, |ui| {
                    ui.set_width(50.0);
                    egui::ScrollArea::vertical()
                        .max_height((ctx.content_rect().height() - 84.0).max(200.0))
                        .scroll_bar_visibility(egui::scroll_area::ScrollBarVisibility::AlwaysHidden)
                        .show(ui, |ui| {
                            ui.vertical_centered(|ui| {
                                let rail_cat = |ui: &mut egui::Ui, name: &str, col: Color32| {
                                    ui.label(RichText::new(name).size(8.0).strong().color(col));
                                };
                                let rail_btn = |ui: &mut egui::Ui, label: &str, tip: &str, stripe: Color32, active: bool| -> bool {
                                    let fill = if active {
                                        stripe
                                    } else {
                                        theme.control_fill
                                    };
                                    let fg = if active {
                                        StudioTheme::contrast_ink(stripe)
                                    } else {
                                        theme.text
                                    };
                                    let stroke_col = if active {
                                        stripe
                                    } else {
                                        Color32::from_rgba_unmultiplied(stripe.r(), stripe.g(), stripe.b(), 120)
                                    };
                                    let resp = ui
                                        .add_sized(
                                            Vec2::new(44.0, 25.0),
                                            egui::Button::new(RichText::new(label).size(9.4).strong().color(fg))
                                                .fill(fill)
                                                .stroke(Stroke::new(1.0, stroke_col))
                                                .corner_radius(CornerRadius::same(6)),
                                        )
                                        .on_hover_cursor(egui::CursorIcon::PointingHand)
                                        .on_hover_text(tip);
                                    resp.clicked()
                                };

                                rail_cat(ui, "CURVE", TEAL);
                                if rail_btn(ui, "Sketch", "2D Sketch & GCS Extrude (K)", TEAL, self.sketch.open) {
                                    self.open_sketch_context();
                                }
                                let curve_tools = [
                                    (CreateTool::CurveSpline, "Spline", "Editable 3D PolySpline Curve"),
                                    (CreateTool::CurveCircle, "Circle", "Exact Rational NURBS Circle Region"),
                                    (CreateTool::CurveSlot,   "Slot",   "Rounded Slot Loop Region"),
                                    (CreateTool::CurveLine,   "Line+",  "Line / Rect / Arc / 3D Helix"),
                                ];
                                for (t, lbl, tip) in curve_tools {
                                    if rail_btn(ui, lbl, tip, TEAL, self.create_tool == Some(t)) {
                                        self.open_tool(t);
                                    }
                                }

                                hairline(ui, &theme);
                                rail_cat(ui, "SOLID", ACCENT);
                                for (t, lbl, tip, col) in [
                                    (CreateTool::Box,      "Box", "Closed Planar B-Rep Box", ACCENT),
                                    (CreateTool::Cylinder, "Cyl", "Closed Analytic Cylinder", GREEN),
                                    (CreateTool::Sphere,   "Sph", "Closed Analytic Sphere", GREEN),
                                ] {
                                    if rail_btn(ui, lbl, tip, col, self.create_tool == Some(t)) {
                                        self.open_tool(t);
                                    }
                                }

                                hairline(ui, &theme);
                                rail_cat(ui, "SURF", VIOLET);
                                for (t, lbl, tip, col) in [
                                    (CreateTool::Loft,     "Loft",   "NURBS Loft (L)", VIOLET),
                                    (CreateTool::Sweep,    "Sweep",  "1/2-Rail Sweep (Shift+P)", VIOLET),
                                    (CreateTool::Square,   "Square", "4-Sided Coons Patch", VIOLET),
                                    (CreateTool::Xnurbs,   "xNRB",   "3–6 Sided Adaptive xNURBS", VIOLET),
                                    (CreateTool::G2Fillet, "G2Fil",  "Class-A G2 Fillet / Setback", VIOLET),
                                    (CreateTool::Revolve,  "Rev",    "Rational NURBS Revolve", VIOLET),
                                    (CreateTool::ClassA,   "Cls-A",  "Class-A G3 Fender Pair", VIOLET),
                                    (CreateTool::Subd,     "SubD",   "Catmull-Clark SubD -> Splines", GOLD),
                                ] {
                                    if rail_btn(ui, lbl, tip, col, self.create_tool == Some(t)) {
                                        self.open_tool(t);
                                    }
                                }

                                hairline(ui, &theme);
                                rail_cat(ui, "POLY", RED);
                                if rail_btn(ui, "SDF", "Implicit SDF Polygon Mesh", RED, self.create_tool == Some(CreateTool::Sdf)) {
                                    self.open_tool(CreateTool::Sdf);
                                }
                            });
                        });
                });
            });
    }

    // ===================== 3. Collapsible Left Scene / Assets Outliner =====================

    pub fn show_outliner(&mut self, ctx: &egui::Context) {
        let theme = self.theme();
        if self.ol_collapsed {
            egui::Area::new(egui::Id::unique("aether_ol_reopen"))
                .anchor(Align2::LEFT_TOP, Vec2::new(70.0, 38.0))
                .show(ctx, |ui| {
                    theme.panel_frame(4).show(ui, |ui| {
                        if icon_label_button(ui, &theme, CadIcon::Layers, "Scene ([)", false, None).clicked() {
                            self.ol_collapsed = false;
                        }
                    });
                });
            return;
        }

        egui::Area::new(egui::Id::unique("aether_outliner"))
            .anchor(Align2::LEFT_TOP, Vec2::new(70.0, 38.0))
            .show(ctx, |ui| {
                theme.panel_frame(8).show(ui, |ui| {
                    ui.set_width(276.0);
                    // Crisp tinted brand header band
                    egui::Frame::NONE
                        .fill(theme.panel_header)
                        .stroke(Stroke::new(1.0, theme.divider))
                        .corner_radius(CornerRadius::same(6))
                        .inner_margin(Margin::symmetric(8, 5))
                        .show(ui, |ui| {
                            ui.horizontal(|ui| {
                                let (dot_r, _) = ui.allocate_exact_size(Vec2::splat(9.0), egui::Sense::hover());
                                ui.painter().circle_filled(dot_r.center(), 3.8, theme.accent);
                                ui.label(RichText::new("Aether Studio").strong().size(12.2).color(theme.text));
                                ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
                                    if icon_button(
                                        ui,
                                        &theme,
                                        CadIcon::ChevronLeft,
                                        20.0,
                                        None,
                                        false,
                                        "Collapse Outliner ([)",
                                    )
                                    .clicked()
                                    {
                                        self.ol_collapsed = true;
                                    }
                                    ui.label(
                                        RichText::new(format!("{:.1} ms", self.doc.last_ms))
                                            .monospace()
                                            .size(9.4)
                                            .color(GREEN),
                                    );
                                });
                            });
                        });

                    // Scene Tree | Assets Library segmented tabs
                    ui.columns(2, |c| {
                        let s_act = self.ol_tab == OutlinerTab::Scene;
                        if toggle_button(&mut c[0], &theme, "Scene Tree", s_act, theme.accent).clicked() {
                            self.ol_tab = OutlinerTab::Scene;
                        }
                        let a_act = self.ol_tab == OutlinerTab::Assets;
                        if toggle_button(&mut c[1], &theme, "Assets Library", a_act, TEAL).clicked() {
                            self.ol_tab = OutlinerTab::Assets;
                        }
                    });

                    if self.ol_tab == OutlinerTab::Assets {
                        self.show_assets_tab(ui, &theme);
                        return;
                    }

                    // Scene preset selector
                    let mut next_preset = self.preset_name.clone();
                    egui::ComboBox::from_id_salt("preset_combo")
                        .width(272.0)
                        .selected_text(match self.preset_name.as_str() {
                            "surfacing" => "Scene: Studio Surfacing & xNURBS",
                            "archimedes" => "Scene: Archimedes Sphere \\ Cyl",
                            "class_a" => "Scene: Class-A G3 Fender",
                            "subd_sculpture" => "Scene: SubD Valence-5 Sculpture",
                            "empty" => "Scene: Empty Canvas",
                            _ => "Scene: Starter Mechanical",
                        })
                        .show_ui(ui, |ui| {
                            ui.selectable_value(&mut next_preset, "starter".into(), "Scene: Starter Mechanical");
                            ui.selectable_value(&mut next_preset, "surfacing".into(), "Scene: Studio Surfacing & xNURBS");
                            ui.selectable_value(&mut next_preset, "archimedes".into(), "Scene: Archimedes Sphere \\ Cyl");
                            ui.selectable_value(&mut next_preset, "class_a".into(), "Scene: Class-A G3 Fender");
                            ui.selectable_value(&mut next_preset, "subd_sculpture".into(), "Scene: SubD Valence-5 Sculpture");
                            ui.selectable_value(&mut next_preset, "empty".into(), "Scene: Empty Canvas");
                        });
                    if next_preset != self.preset_name {
                        self.preset_name = next_preset.clone();
                        self.cancel_modal(true);
                        self.rep_filter = RepFilter::All;
                        self.exec_cmd(&format!(r#"{{"op":"preset","preset":"{next_preset}"}}"#), true);
                    }

                    // Search + Quick Group/Iso/All buttons
                    ui.horizontal(|ui| {
                        ui.add(
                            egui::TextEdit::singleline(&mut self.search_query)
                                .desired_width(156.0)
                                .hint_text("Filter scene..."),
                        );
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

                    section_header(
                        ui,
                        "Outliner (Shift-Click Multi)",
                        Some((&format!("{}", self.doc.bodies.len()), theme.muted)),
                    );

                    let mut pending_cmd: Option<String> = None;
                    let mut pending_select: Option<(u64, bool)> = None;
                    let mut pending_select_group: Option<Vec<u64>> = None;
                    let shift = ui.input(|i| i.modifiers.shift);

                    egui::ScrollArea::vertical()
                        .max_height((ctx.content_rect().height() - 295.0).clamp(140.0, 440.0))
                        .show(ui, |ui| {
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
                                            self.draw_body_row(ui, &theme, bid, shift, &mut pending_select, &mut pending_cmd);
                                        }
                                    });
                                }
                            }
                            for &bid in &ungrouped {
                                self.draw_body_row(ui, &theme, bid, shift, &mut pending_select, &mut pending_cmd);
                            }
                        });

                    if let Some(ids) = pending_select_group {
                        self.selected_ids = ids;
                        self.picked_face = None;
                        self.picked_edges = None;
                        self.picked_cv = None;
                    }
                    if let Some((bid, add)) = pending_select {
                        self.cancel_modal(true);
                        self.create_tool = None;
                        self.select_body(bid, add);
                    }
                    if let Some(cmd) = pending_cmd {
                        self.exec_cmd(&cmd, false);
                    }
                });
            });
    }

    fn draw_body_row(
        &self,
        ui: &mut egui::Ui,
        theme: &StudioTheme,
        bid: u64,
        shift: bool,
        pending_select: &mut Option<(u64, bool)>,
        pending_cmd: &mut Option<String>,
    ) {
        let Some(b) = self.doc.bodies.iter().find(|x| x.id == bid) else {
            return;
        };
        let s_idx = self.selected_ids.iter().position(|&id| id == bid);
        let rep = b.kind.rep_info();
        let (solid_c, _, _) = rep_colors(rep.rgb);
        let row_bg = match s_idx {
            Some(0) => Color32::from_rgba_unmultiplied(theme.accent.r(), theme.accent.g(), theme.accent.b(), 36),
            Some(_) => Color32::from_rgba_unmultiplied(ORANGE.r(), ORANGE.g(), ORANGE.b(), 36),
            None => theme.row_bg,
        };
        let row_stroke = match s_idx {
            Some(0) => Stroke::new(1.0, theme.accent),
            Some(_) => Stroke::new(1.0, ORANGE),
            None => Stroke::new(1.0, Color32::TRANSPARENT),
        };

        egui::Frame::NONE
            .fill(row_bg)
            .stroke(row_stroke)
            .corner_radius(CornerRadius::same(6))
            .inner_margin(Margin::symmetric(6, 4))
            .show(ui, |ui| {
                ui.horizontal(|ui| {
                    ui.spacing_mut().item_spacing.x = 4.0;
                    // Crisp colored geometry domain swatch bar
                    let (sw, _) = ui.allocate_exact_size(Vec2::new(3.5, 14.0), egui::Sense::hover());
                    ui.painter().rect_filled(sw, CornerRadius::same(2), solid_c);
                    let tag = if s_idx == Some(0) && self.selected_ids.len() == 2 {
                        " [A]"
                    } else if s_idx == Some(1) && self.selected_ids.len() == 2 {
                        " [B]"
                    } else {
                        ""
                    };
                    let name_col = if b.visible { theme.text } else { theme.muted };
                    let name_lbl = egui::Label::new(
                        RichText::new(format!("{}{}", b.name, tag)).size(11.0).color(name_col),
                    )
                    .truncate()
                    .sense(egui::Sense::click());
                    if ui
                        .add_sized(Vec2::new(104.0, 18.0), name_lbl)
                        .on_hover_cursor(egui::CursorIcon::PointingHand)
                        .clicked()
                    {
                        *pending_select = Some((bid, shift));
                    }
                    rep_pill(ui, rep);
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

    fn show_assets_tab(&mut self, ui: &mut egui::Ui, theme: &StudioTheme) {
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
        egui::ScrollArea::vertical().max_height(360.0).show(ui, |ui| {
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

    // ===================== 4. Top-Right View Navigator & Popover Triggers =====================

    pub fn show_top_right_rig(&mut self, ctx: &egui::Context) {
        let theme = self.theme();
        egui::Area::new(egui::Id::unique("aether_view_rig"))
            .anchor(Align2::RIGHT_TOP, Vec2::new(-10.0, 38.0))
            .show(ctx, |ui| {
                theme.panel_frame(6).show(ui, |ui| {
                    ui.horizontal(|ui| {
                        match show_view_navigator(ui, &mut self.cam, self.nav_mode, &theme) {
                            NavAction::None => {}
                            NavAction::HomeIso => {
                                self.cam.snap_view("iso");
                                self.cam.frame_scene(&self.doc, &self.selected_ids);
                            }
                            NavAction::TurnAround => {
                                self.run_action("turn_around");
                            }
                            NavAction::ToggleMode => {
                                self.run_action("toggle_nav_mode");
                            }
                        }
                        ui.vertical(|ui| {
                            ui.set_width(146.0);
                            ui.horizontal(|ui| {
                                let o_lbl = if self.cam.ortho { "Ortho" } else { "Persp" };
                                if toggle_button(ui, &theme, o_lbl, self.cam.ortho, theme.accent).clicked() {
                                    self.run_action("toggle_ortho");
                                }
                                if ui.button("Frame").on_hover_text("Frame Scene (/)").clicked() {
                                    self.cam.frame_scene(&self.doc, &self.selected_ids);
                                }
                                let theme_ic = match self.theme_mode {
                                    ThemeMode::Dark => CadIcon::Sun,
                                    ThemeMode::Light => CadIcon::Moon,
                                };
                                let theme_tip = match self.theme_mode {
                                    ThemeMode::Dark => "Switch to Daylight CAD Studio Light Theme",
                                    ThemeMode::Light => "Switch to Architectural Dark Slate Theme",
                                };
                                if icon_button(ui, &theme, theme_ic, 24.0, Some(GOLD), false, theme_tip).clicked() {
                                    self.toggle_theme_mode();
                                }
                            });
                            ui.horizontal(|ui| {
                                let s_open = self.open_popover == Some(TopPopover::Shade);
                                if icon_label_button(ui, &theme, CadIcon::Shade, "Shade", s_open, None).clicked() {
                                    self.open_popover = if s_open { None } else { Some(TopPopover::Shade) };
                                }
                                let f_open = self.open_popover == Some(TopPopover::File);
                                if icon_label_button(ui, &theme, CadIcon::Export, "File", f_open, None).clicked() {
                                    self.open_popover = if f_open { None } else { Some(TopPopover::File) };
                                }
                            });
                            let (i_ic, i_lbl) = if self.insp_collapsed {
                                (CadIcon::ChevronLeft, "Show Inspector")
                            } else {
                                (CadIcon::ChevronRight, "Hide Inspector")
                            };
                            if icon_label_button(ui, &theme, i_ic, i_lbl, !self.insp_collapsed, None)
                                .on_hover_text("Toggle Right Context Inspector (])")
                                .clicked()
                            {
                                self.insp_collapsed = !self.insp_collapsed;
                            }
                        });
                    });
                });
            });
    }

    // ===================== 5. Top-Right Popovers (`Shade` & `File`) =====================

    pub fn show_top_popovers(&mut self, ctx: &egui::Context) {
        let Some(pop) = self.open_popover else {
            return;
        };
        let theme = self.theme();
        let x_off = if self.insp_collapsed { -10.0 } else { -316.0 };
        egui::Area::new(egui::Id::unique("aether_top_pop"))
            .anchor(Align2::RIGHT_TOP, Vec2::new(x_off, 134.0))
            .order(egui::Order::Foreground)
            .show(ctx, |ui| {
                theme.modal_frame(10).show(ui, |ui| match pop {
                    TopPopover::Shade => {
                        ui.set_width(262.0);
                        card_header_band(ui, &theme, "Viewport Display & Theme", Some((self.theme_mode.label(), theme.accent)));

                        // Light / Dark CAD Theme segmented toggle
                        ui.columns(2, |c| {
                            if toggle_button(&mut c[0], &theme, "Dark Slate", self.theme_mode == ThemeMode::Dark, theme.accent).clicked()
                                && self.theme_mode != ThemeMode::Dark
                            {
                                self.toggle_theme_mode();
                            }
                            if toggle_button(&mut c[1], &theme, "Daylight Light", self.theme_mode == ThemeMode::Light, theme.accent).clicked()
                                && self.theme_mode != ThemeMode::Light
                            {
                                self.toggle_theme_mode();
                            }
                        });
                        hairline(ui, &theme);

                        section_header(ui, "Shading & MatCaps", None);
                        ui.columns(3, |c| {
                            for (idx, (mode, lbl)) in [(0, "Studio"), (7, "Ceramic"), (8, "Chrome")].into_iter().enumerate() {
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

                        section_header(ui, "3-Mode Curvature & Normals", None);
                        ui.columns(4, |c| {
                            for (idx, (mode, lbl)) in [(3, "Gauss K"), (9, "Mean H"), (10, "Max κ"), (4, "Norm")].into_iter().enumerate() {
                                if toggle_button(&mut c[idx], &theme, lbl, self.shader_mode == mode, theme.accent).clicked() {
                                    self.shader_mode = mode;
                                }
                            }
                        });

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
                                &if self.section_axis == 0 { "Off".into() } else { format!("{:.2}", self.section_pos) },
                                ORANGE,
                            )),
                        );
                        ui.columns(4, |c| {
                            for (ax, lbl) in [(0, "Off"), (1, "X"), (2, "Y"), (3, "Z")] {
                                let col = if ax == 0 { theme.accent } else { ORANGE };
                                if toggle_button(&mut c[ax as usize], &theme, lbl, self.section_axis == ax, col).clicked() {
                                    self.section_axis = ax;
                                }
                            }
                        });
                        ui.horizontal(|ui| {
                            ui.add(egui::Slider::new(&mut self.section_pos, -8.0..=8.0).show_value(false));
                            if icon_label_button(ui, &theme, CadIcon::Swap, "Flip", false, None).clicked() {
                                self.section_sign *= -1.0;
                            }
                        });
                    }
                    TopPopover::File => {
                        ui.set_width(248.0);
                        card_header_band(ui, &theme, "CAD / Mesh / Print I/O", Some(("Phases 1–10", TEAL)));
                        ui.columns(2, |c| {
                            if accent_button(&mut c[0], "Open .AETHERB", theme.accent, theme.accent_ink).clicked() {
                                self.import_aetherb_dialog();
                            }
                            if soft_button(&mut c[1], "Save .AETHERB", TEAL).clicked() {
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
                        section_header(ui, "Export Exact CAD & Drawings", None);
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
                });
            });
    }

    // ===================== 6. Collapsible Right Context Inspector =====================

    pub fn show_inspector(&mut self, ctx: &egui::Context) {
        if self.insp_collapsed && self.modal.is_none() {
            return;
        }
        let theme = self.theme();
        let is_modal = self.modal.is_some();
        egui::Area::new(egui::Id::unique("aether_inspector"))
            .anchor(Align2::RIGHT_TOP, Vec2::new(-10.0, 134.0))
            .show(ctx, |ui| {
                let frame = if is_modal { theme.modal_frame(10) } else { theme.panel_frame(10) };
                frame.show(ui, |ui| {
                    ui.set_width(286.0);
                    egui::ScrollArea::vertical()
                        .max_height((ctx.content_rect().height() - 216.0).max(200.0))
                        .show(ui, |ui| {
                            if is_modal {
                                self.show_modal_inspector(ui, &theme);
                            } else if let Some(tool) = self.create_tool {
                                self.show_create_tool_inspector(ui, &theme, tool);
                            } else if self.eng.workbench != ActiveWorkbench::Modeling {
                                self.show_workbench_inspector(ui, &theme);
                            } else {
                                self.show_context_inspector(ui, &theme);
                            }
                        });
                });
            });
    }

    fn show_modal_inspector(&mut self, ui: &mut egui::Ui, theme: &StudioTheme) {
        let mut do_confirm = false;
        let mut do_cancel = false;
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
                    let resp = ui.add(egui::DragValue::new(&mut dv).speed(0.05).prefix("Dist: "));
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
                        ui.label(RichText::new(format!("Δ ({:.2}, {:.2}, {:.2})", vec.x, vec.y, vec.z)).monospace());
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
                ModalKind::Bevel { edges, value, segments, .. } => {
                    let is_fil = *value >= 0.0;
                    card_header_band(
                        ui,
                        theme,
                        if is_fil { "Rolling-Ball Fillet (B+)" } else { "Bevel Chamfer (B−)" },
                        Some((&format!("{} edge(s)", edges.len()), GOLD)),
                    );
                    let resp = ui.add(egui::DragValue::new(value).speed(0.01).range(-1.5..=1.5).prefix(if is_fil { "R = " } else { "d = " }));
                    if focus { resp.request_focus(); }
                    ui.add(egui::Slider::new(segments, 8..=24).step_by(2.0).text("Arc Segs (D)"));
                    ui.columns(2, |c| {
                        if toggle_button(&mut c[0], theme, "Fillet (+)", is_fil, theme.accent).clicked() {
                            *value = value.abs().max(0.20);
                        }
                        if toggle_button(&mut c[1], theme, "Chamfer (−)", !is_fil, GOLD).clicked() {
                            *value = -(value.abs().max(0.20));
                        }
                    });
                }
                ModalKind::PushPull { face_index, value, .. } => {
                    card_header_band(ui, theme, &format!("Push / Pull Face #{face_index} (E)"), Some(("Direct", ORANGE)));
                    let resp = ui.add(egui::DragValue::new(value).speed(0.05).prefix("Offset: "));
                    if focus { resp.request_focus(); }
                }
                ModalKind::Shell { face_index, thickness, .. } => {
                    card_header_band(ui, theme, &format!("Shell Hollow Face #{face_index} (O)"), Some(("TNP", ORANGE)));
                    let resp = ui.add(egui::DragValue::new(thickness).speed(0.02).range(0.05..=2.0).prefix("Wall: "));
                    if focus { resp.request_focus(); }
                }
                ModalKind::ExtrudeCurve { depth, draft_deg, .. } => {
                    card_header_band(ui, theme, "Extrude Closed Curve (E)", Some(("B-Rep", TEAL)));
                    let resp = ui.add(egui::DragValue::new(depth).speed(0.05).range(0.1..=20.0).prefix("Depth: "));
                    if focus { resp.request_focus(); }
                    ui.add(egui::Slider::new(draft_deg, 0.0..=15.0).text("Draft°"));
                }
                ModalKind::Pipe { radius, .. } => {
                    card_header_band(ui, theme, "NURBS Pipe Along Curve (P)", Some(("Bishop RMF", TEAL)));
                    let resp = ui.add(egui::DragValue::new(radius).speed(0.02).range(0.05..=3.0).prefix("Radius: "));
                    if focus { resp.request_focus(); }
                }
                ModalKind::OffsetCurve { distance, .. } => {
                    card_header_band(ui, theme, "Offset 3D Curve (O)", Some(("NURBS", TEAL)));
                    let resp = ui.add(egui::DragValue::new(distance).speed(0.02).range(-6.0..=6.0).prefix("Offset: "));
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

    fn show_create_tool_inspector(&mut self, ui: &mut egui::Ui, theme: &StudioTheme, tool: CreateTool) {
        if let Some(cp) = &self.cplane {
            ui.label(RichText::new(format!("Active CPlane: {} (Space resets)", cp.label)).size(10.0).color(TEAL));
        }
        let cp_str = self.cplane_json_fields();
        let mut submit_json: Option<(String, bool)> = None; // (cmd, select_last)

        match tool {
            CreateTool::CurveSpline => {
                card_header_band(ui, theme, "3D PolySpline Curve", Some(("CURVE · 3D", TEAL)));
                ui.add(egui::Slider::new(&mut self.params.curve_len, 1.0..=14.0).text("Span"));
                ui.add(egui::Slider::new(&mut self.params.curve_amp, 0.0..=3.0).text("Wave Amp"));
                if accent_button(ui, "Create Editable 3D Spline", theme.accent, theme.accent_ink).clicked() {
                    submit_json = Some((format!(r#"{{"op":"create_curve","kind":"spline","len":{:.3},"amp":{:.3}{cp_str}}}"#, self.params.curve_len, self.params.curve_amp), true));
                }
            }
            CreateTool::CurveCircle => {
                card_header_band(ui, theme, "Rational NURBS Circle", Some(("CURVE · REGION", TEAL)));
                ui.add(egui::Slider::new(&mut self.params.curve_r, 0.2..=10.0).text("Radius"));
                if accent_button(ui, "Create Circle Region (E to Extrude)", theme.accent, theme.accent_ink).clicked() {
                    submit_json = Some((format!(r#"{{"op":"create_curve","kind":"circle","r":{:.3}{cp_str}}}"#, self.params.curve_r), true));
                }
            }
            CreateTool::CurveSlot => {
                card_header_band(ui, theme, "Rounded Slot Curve", Some(("CURVE · REGION", TEAL)));
                ui.add(egui::Slider::new(&mut self.params.curve_len, 1.0..=14.0).text("Length"));
                ui.add(egui::Slider::new(&mut self.params.curve_w, 0.3..=5.0).text("Width"));
                if accent_button(ui, "Create Slot Region (E to Extrude)", theme.accent, theme.accent_ink).clicked() {
                    submit_json = Some((format!(r#"{{"op":"create_curve","kind":"slot","len":{:.3},"w":{:.3}{cp_str}}}"#, self.params.curve_len, self.params.curve_w), true));
                }
            }
            CreateTool::CurveLine => {
                card_header_band(ui, theme, "Line / Rect / Arc / Helix", Some(("CURVE · 3D", TEAL)));
                egui::ComboBox::from_id_salt("csub_combo")
                    .selected_text(&self.params.curve_subkind)
                    .show_ui(ui, |ui| {
                        ui.selectable_value(&mut self.params.curve_subkind, "rect".into(), "Closed Rectangle");
                        ui.selectable_value(&mut self.params.curve_subkind, "arc".into(), "Smooth Circular Arc");
                        ui.selectable_value(&mut self.params.curve_subkind, "helix".into(), "3D Spiral Helix");
                        ui.selectable_value(&mut self.params.curve_subkind, "line".into(), "Straight Line");
                    });
                ui.add(egui::Slider::new(&mut self.params.curve_r, 0.4..=8.0).text("Size / R"));
                ui.add(egui::Slider::new(&mut self.params.curve_turns, 0.5..=5.0).text("Turns / Sweep"));
                if accent_button(ui, "Create 3D Curve", theme.accent, theme.accent_ink).clicked() {
                    let r = self.params.curve_r;
                    submit_json = Some((format!(
                        r#"{{"op":"create_curve","kind":"{}","r":{r:.3},"w":{:.3},"h":{:.3},"len":{:.3},"turns":{:.2},"sweep_deg":{:.1}{cp_str}}}"#,
                        self.params.curve_subkind, r * 2.0, r * 1.3, r * 2.2, self.params.curve_turns, (self.params.curve_turns * 60.0).max(30.0)
                    ), true));
                }
            }
            CreateTool::Box => {
                card_header_band(ui, theme, "Create B-Rep Box", Some(("SOLID · BREP", ACCENT)));
                ui.add(egui::Slider::new(&mut self.params.box_w, 0.4..=12.0).text("Width"));
                ui.add(egui::Slider::new(&mut self.params.box_d, 0.4..=12.0).text("Depth"));
                ui.add(egui::Slider::new(&mut self.params.box_h, 0.4..=12.0).text("Height"));
                ui.horizontal(|ui| {
                    ui.add(egui::DragValue::new(&mut self.params.pos_x).prefix("X:").speed(0.1));
                    ui.add(egui::DragValue::new(&mut self.params.pos_y).prefix("Y:").speed(0.1));
                    ui.add(egui::DragValue::new(&mut self.params.pos_z).prefix("Z:").speed(0.1));
                });
                if accent_button(ui, "Create Planar B-Rep Solid", theme.accent, theme.accent_ink).clicked() {
                    submit_json = Some((format!(
                        r#"{{"op":"create_box","w":{:.3},"d":{:.3},"h":{:.3},"x":{:.3},"y":{:.3},"z":{:.3}}}"#,
                        self.params.box_w, self.params.box_d, self.params.box_h, self.params.pos_x, self.params.pos_y, self.params.pos_z
                    ), true));
                }
            }
            CreateTool::Cylinder => {
                card_header_band(ui, theme, "Create Analytic Cylinder", Some(("SOLID · CURVED", GREEN)));
                ui.add(egui::Slider::new(&mut self.params.cyl_r, 0.2..=6.0).text("Radius"));
                ui.add(egui::Slider::new(&mut self.params.cyl_h, 0.4..=12.0).text("Height"));
                ui.horizontal(|ui| {
                    ui.add(egui::DragValue::new(&mut self.params.pos_x).prefix("X:").speed(0.1));
                    ui.add(egui::DragValue::new(&mut self.params.pos_y).prefix("Y:").speed(0.1));
                    ui.add(egui::DragValue::new(&mut self.params.pos_z).prefix("Z:").speed(0.1));
                });
                if accent_button(ui, "Create Curved Cylinder", theme.accent, theme.accent_ink).clicked() {
                    submit_json = Some((format!(
                        r#"{{"op":"create_cylinder","r":{:.3},"h":{:.3},"x":{:.3},"y":{:.3},"z":{:.3}}}"#,
                        self.params.cyl_r, self.params.cyl_h, self.params.pos_x, self.params.pos_y, self.params.pos_z
                    ), true));
                }
            }
            CreateTool::Sphere => {
                card_header_band(ui, theme, "Create Analytic Sphere", Some(("SOLID · CURVED", GREEN)));
                ui.add(egui::Slider::new(&mut self.params.sph_r, 0.3..=8.0).text("Radius"));
                ui.horizontal(|ui| {
                    ui.add(egui::DragValue::new(&mut self.params.pos_x).prefix("X:").speed(0.1));
                    ui.add(egui::DragValue::new(&mut self.params.pos_y).prefix("Y:").speed(0.1));
                    ui.add(egui::DragValue::new(&mut self.params.pos_z).prefix("Z:").speed(0.1));
                });
                if accent_button(ui, "Create Curved Sphere", theme.accent, theme.accent_ink).clicked() {
                    submit_json = Some((format!(
                        r#"{{"op":"create_sphere","r":{:.3},"x":{:.3},"y":{:.3},"z":{:.3}}}"#,
                        self.params.sph_r, self.params.pos_x, self.params.pos_y, self.params.pos_z.max(self.params.sph_r)
                    ), true));
                }
            }
            CreateTool::Loft => {
                card_header_band(ui, theme, "Global NURBS Loft (L)", Some(("NURBS", VIOLET)));
                ui.label(RichText::new("Select 2+ curves to loft them, or click below to spawn a 3-section sculptural Loft.").size(10.5).color(theme.muted));
                if accent_button(ui, "Create NURBS Loft Surface", theme.accent, theme.accent_ink).clicked() {
                    submit_json = Some((format!(r#"{{"op":"loft","ids":{}{cp_str}}}"#, Self::ids_json(&self.selected_ids)), true));
                }
            }
            CreateTool::Sweep => {
                card_header_band(ui, theme, "1/2-Rail Sweep (⇧P)", Some(("NURBS", VIOLET)));
                ui.label(RichText::new("Select 2 curves (1-Rail Bishop RMF) or 3 curves (2-Rail), or create a 2-Rail sculpt showcase.").size(10.5).color(theme.muted));
                if accent_button(ui, "Create NURBS Sweep Surface", theme.accent, theme.accent_ink).clicked() {
                    submit_json = Some((format!(r#"{{"op":"sweep","ids":{}{cp_str}}}"#, Self::ids_json(&self.selected_ids)), true));
                }
            }
            CreateTool::Square => {
                card_header_band(ui, theme, "4-Sided Square Coons Patch", Some(("NURBS", VIOLET)));
                ui.label(RichText::new("Select 4 boundary curves or spawn a curved 4-sided Bilinear Coons surface sheet.").size(10.5).color(theme.muted));
                if accent_button(ui, "Create Square Coons Patch", theme.accent, theme.accent_ink).clicked() {
                    submit_json = Some((format!(r#"{{"op":"square_patch","ids":{}{cp_str}}}"#, Self::ids_json(&self.selected_ids)), true));
                }
            }
            CreateTool::Xnurbs => {
                card_header_band(ui, theme, "Adaptive xNURBS Patch", Some(("NURBS · N-SIDE", VIOLET)));
                ui.horizontal(|ui| {
                    ui.label("Sides:");
                    for s in 3..=6 {
                        if ui.selectable_label(self.params.xnurbs_sides == s, format!("{s}")).clicked() {
                            self.params.xnurbs_sides = s;
                        }
                    }
                });
                ui.horizontal(|ui| {
                    ui.label("Continuity:");
                    for c in ["G0", "G1", "G2"] {
                        if ui.selectable_label(self.params.xnurbs_cont == c, c).clicked() {
                            self.params.xnurbs_cont = c.into();
                        }
                    }
                });
                ui.add(egui::Slider::new(&mut self.params.xnurbs_bubble, -1.5..=1.8).text("Bubble Dome"));
                ui.add(egui::Slider::new(&mut self.params.xnurbs_tension, 0.15..=1.2).text("Tension"));
                let sel_curves = self.selected_curve_ids();
                let btn_lbl = if (3..=6).contains(&sel_curves.len()) {
                    format!("Fit xNURBS Across {} Selected Curves", sel_curves.len())
                } else {
                    "Solve xNURBS Surface".into()
                };
                if accent_button(ui, &btn_lbl, theme.accent, theme.accent_ink).clicked() {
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
                egui::ComboBox::from_id_salt("g2_mode_combo")
                    .selected_text(match self.params.g2_mode.as_str() {
                        "setback" => "Várady-Rockwood 6-Sided Setback",
                        "boss" => "Choi-Ju Cylinder Boss Fillet",
                        _ => "Single-Span Deg-5 G2 Fillet",
                    })
                    .show_ui(ui, |ui| {
                        ui.selectable_value(&mut self.params.g2_mode, "g2".into(), "Single-Span Deg-5 G2 Fillet");
                        ui.selectable_value(&mut self.params.g2_mode, "setback".into(), "Várady-Rockwood 6-Sided Setback");
                        ui.selectable_value(&mut self.params.g2_mode, "boss".into(), "Choi-Ju Cylinder Boss Fillet");
                    });
                ui.add(egui::Slider::new(&mut self.params.g2_r0, 0.2..=1.4).text("Start R"));
                ui.add(egui::Slider::new(&mut self.params.g2_r1, 0.2..=2.0).text("End R / Setback"));
                if accent_button(ui, "Create Surface Blend", theme.accent, theme.accent_ink).clicked() {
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
                ui.add(egui::Slider::new(&mut self.params.rev_base_r, 0.5..=5.0).text("Base R"));
                ui.add(egui::Slider::new(&mut self.params.rev_neck_r, 0.2..=4.0).text("Neck R"));
                ui.add(egui::Slider::new(&mut self.params.rev_h, 1.0..=10.0).text("Height"));
                ui.add(egui::Slider::new(&mut self.params.rev_sweep, 60.0..=360.0).text("Sweep°"));
                if accent_button(ui, "Create NURBS Revolve", theme.accent, theme.accent_ink).clicked() {
                    submit_json = Some((format!(
                        r#"{{"op":"create_revolve","base_r":{:.3},"neck_r":{:.3},"h":{:.3},"sweep_deg":{:.1}}}"#,
                        self.params.rev_base_r, self.params.rev_neck_r, self.params.rev_h, self.params.rev_sweep
                    ), true));
                }
            }
            CreateTool::ClassA => {
                card_header_band(ui, theme, "Class-A G3 Fender Pair", Some(("NURBS · CLS-A", VIOLET)));
                ui.add(egui::Slider::new(&mut self.params.ca_crown_a, -2.0..=2.0).text("Crown A"));
                ui.add(egui::Slider::new(&mut self.params.ca_crown_b, -2.0..=2.0).text("Crown B"));
                ui.horizontal(|ui| {
                    for c in ["RAW", "G0", "G1", "G2", "G3"] {
                        if ui.selectable_label(self.params.ca_cont == c, c).clicked() {
                            self.params.ca_cont = c.into();
                        }
                    }
                });
                if accent_button(ui, "Create Class-A Sheet Pair", theme.accent, theme.accent_ink).clicked() {
                    submit_json = Some((format!(
                        r#"{{"op":"create_class_a","crown_a":{:.3},"crown_b":{:.3},"continuity":"{}","fair":true}}"#,
                        self.params.ca_crown_a, self.params.ca_crown_b, self.params.ca_cont
                    ), true));
                }
            }
            CreateTool::Subd => {
                card_header_band(ui, theme, "Catmull-Clark SubD", Some(("SUBD · NURBS", GOLD)));
                ui.horizontal(|ui| {
                    ui.selectable_value(&mut self.params.subd_topo, "bipyramid".into(), "Bipyramid (Valence-N)");
                    ui.selectable_value(&mut self.params.subd_topo, "cube".into(), "Cube Cage");
                });
                ui.add(egui::Slider::new(&mut self.params.subd_valence, 3..=8).text("Valence"));
                ui.add(egui::Slider::new(&mut self.params.subd_levels, 0..=2).text("Levels"));
                if accent_button(ui, "Create SubD -> Splines", theme.accent, theme.accent_ink).clicked() {
                    submit_json = Some((format!(
                        r#"{{"op":"create_subd","topo":"{}","valence":{},"levels":{},"polynomial":true}}"#,
                        self.params.subd_topo, self.params.subd_valence, self.params.subd_levels
                    ), true));
                }
            }
            CreateTool::Sdf => {
                card_header_band(ui, theme, "Implicit SDF Mesh", Some(("POLY MESH", RED)));
                ui.horizontal(|ui| {
                    ui.selectable_value(&mut self.params.sdf_mode, "sharp".into(), "Sharp Dual-Contour");
                    ui.selectable_value(&mut self.params.sdf_mode, "gyroid".into(), "TPMS Gyroid");
                });
                ui.add(egui::Slider::new(&mut self.params.sdf_k, 0.0..=0.45).text("Blend k"));
                ui.add(egui::Slider::new(&mut self.params.sdf_res, 16..=48).step_by(4.0).text("Grid Res"));
                if accent_button(ui, "Create Polygon SDF Mesh", theme.accent, theme.accent_ink).clicked() {
                    submit_json = Some((format!(
                        r#"{{"op":"create_sdf","mode":"{}","blend_k":{:.3},"res":{}}}"#,
                        self.params.sdf_mode, self.params.sdf_k, self.params.sdf_res
                    ), true));
                }
            }
            CreateTool::Mirror => {
                card_header_band(ui, theme, "Exact Plane Mirror (Alt+X)", Some((&format!("{} sel", self.selected_ids.len()), TEAL)));
                ui.columns(3, |c| {
                    for (i, (p, lbl)) in [("yz", "YZ (X)"), ("xz", "XZ (Y)"), ("xy", "XY (Z)")].into_iter().enumerate() {
                        if toggle_button(&mut c[i], theme, lbl, self.params.mirror_plane == p, TEAL).clicked() {
                            self.params.mirror_plane = p.into();
                        }
                    }
                });
                ui.checkbox(&mut self.params.mirror_union, "Auto-Union into Single Symmetric Solid");
                if accent_button(ui, "Apply Exact Mirror", theme.accent, theme.accent_ink).clicked() {
                    submit_json = Some((format!(
                        r#"{{"op":"mirror","ids":{},"plane":"{}","keep_original":true,"union":{}}}"#,
                        Self::ids_json(&self.selected_ids), self.params.mirror_plane, self.params.mirror_union
                    ), false));
                }
            }
            CreateTool::Array => {
                card_header_band(ui, theme, "Rectangular / Radial Array", Some((&format!("{} sel", self.selected_ids.len()), TEAL)));
                ui.columns(2, |c| {
                    if toggle_button(&mut c[0], theme, "Radial 360°", self.params.array_radial, theme.accent).clicked() {
                        self.params.array_radial = true;
                    }
                    if toggle_button(&mut c[1], theme, "Linear Step", !self.params.array_radial, theme.accent).clicked() {
                        self.params.array_radial = false;
                    }
                });
                ui.add(egui::Slider::new(&mut self.params.array_count, 2..=16).text("Count"));
                if !self.params.array_radial {
                    ui.add(egui::Slider::new(&mut self.params.array_step, 0.5..=10.0).text("Step dX"));
                }
                if accent_button(ui, "Generate Array", theme.accent, theme.accent_ink).clicked() {
                    let cmd = if self.params.array_radial {
                        format!(r#"{{"op":"array_radial","ids":{},"count":{},"axis":"z","total_deg":360}}"#, Self::ids_json(&self.selected_ids), self.params.array_count)
                    } else {
                        format!(r#"{{"op":"array_linear","ids":{},"count":{},"dx":{:.3},"dy":0,"dz":0}}"#, Self::ids_json(&self.selected_ids), self.params.array_count, self.params.array_step)
                    };
                    submit_json = Some((cmd, false));
                }
            }
            CreateTool::PlaneCut => {
                card_header_band(ui, theme, "Plane Cut / Split Solid (C)", Some(("Watertight", ORANGE)));
                ui.columns(3, |c| {
                    for (i, ax) in ["x", "y", "z"].into_iter().enumerate() {
                        if toggle_button(&mut c[i], theme, &ax.to_uppercase(), self.params.plane_cut_axis == ax, ORANGE).clicked() {
                            self.params.plane_cut_axis = ax.into();
                        }
                    }
                });
                ui.columns(3, |c| {
                    for (i, (k, lbl)) in [("both", "Both"), ("neg", "− Half"), ("pos", "+ Half")].into_iter().enumerate() {
                        if toggle_button(&mut c[i], theme, lbl, self.params.plane_cut_keep == k, theme.accent).clicked() {
                            self.params.plane_cut_keep = k.into();
                        }
                    }
                });
                if accent_button(ui, "Split Solid at Midplane", ORANGE, StudioTheme::contrast_ink(ORANGE)).clicked() {
                    let id = self.selected_ids.first().copied().unwrap_or(0);
                    submit_json = Some((format!(r#"{{"op":"plane_cut","id":{id},"axis":"{}","keep":"{}"}}"#, self.params.plane_cut_axis, self.params.plane_cut_keep), false));
                }
            }
            CreateTool::Thicken => {
                card_header_band(ui, theme, "Thicken Open Surface", Some(("6-Patch NURBS", ORANGE)));
                ui.add(egui::Slider::new(&mut self.params.thicken_val, 0.05..=2.0).text("Thickness"));
                if accent_button(ui, "Thicken to Closed NURBS Shell", ORANGE, StudioTheme::contrast_ink(ORANGE)).clicked() {
                    let id = self.selected_ids.first().copied().unwrap_or(0);
                    submit_json = Some((format!(r#"{{"op":"thicken","id":{id},"thickness":{:.3}}}"#, self.params.thicken_val), true));
                }
            }
        }

        hairline(ui, theme);
        if ui.button("Close Tool").clicked() {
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
                            ui.label(RichText::new(format!("Center Δ = {cd:.3}")).monospace().size(10.0));
                            ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
                                ui.label(
                                    RichText::new(if gap <= 1e-4 { "Overlap".into() } else { format!("Gap = {gap:.3}") })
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
            if selection_banner(ui, theme, &format!("Control Vertex #{}", cv.cv_index), VIOLET) {
                self.picked_cv = None;
                return;
            }
            theme.metric_frame().show(ui, |ui| {
                ui.horizontal(|ui| { ui.label(&b.name); rep_pill(ui, rep); });
                ui.label(RichText::new(format!("({:.3}, {:.3}, {:.3})", cv.pt.x, cv.pt.y, cv.pt.z)).monospace());
            });
            if editable {
                if accent_button(ui, "Drag CV Live in 3D (G)", theme.accent, theme.accent_ink).clicked() {
                    self.start_modal_move();
                }
                ui.columns(3, |c| {
                    if c[0].button("+Z 0.35").clicked() {
                        self.exec_cmd(&format!(r#"{{"op":"move_cv","id":{},"cv_index":{},"dx":0,"dy":0,"dz":0.35}}"#, b.id, cv.cv_index), false);
                    }
                    if c[1].button("−Z 0.35").clicked() {
                        self.exec_cmd(&format!(r#"{{"op":"move_cv","id":{},"cv_index":{},"dx":0,"dy":0,"dz":-0.35}}"#, b.id, cv.cv_index), false);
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
                    ui.label(RichText::new(format!("ΣL = {total_len:.3}")).monospace().size(10.5));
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
            ui.add(egui::Slider::new(&mut self.params.quick_fillet_r, 0.03..=1.20).text("Fillet R"));
            ui.add(egui::Slider::new(&mut self.params.quick_fillet_segs, 8..=24).step_by(2.0).text("Segments"));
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
            if selection_banner(ui, theme, &format!("Face #{} (TNP #{})", fm.face_index, fm.tag_id), ORANGE) {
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
            ui.add(egui::Slider::new(&mut self.params.quick_pp_dist, -2.0..=2.5).text("Push/Pull"));
            if accent_button(ui, "Apply Push / Pull (E)", theme.accent, theme.accent_ink).clicked()
                && self.exec_cmd(
                    &format!(r#"{{"op":"push_pull","id":{},"face_index":{},"distance":{:.4}}}"#, b.id, fm.face_index, self.params.quick_pp_dist),
                    false,
                )
            {
                self.picked_face = None;
            }
            ui.add(egui::Slider::new(&mut self.params.quick_shell_t, 0.08..=1.0).text("Shell Wall"));
            if accent_button(ui, "Shell Hollow (O)", ORANGE, StudioTheme::contrast_ink(ORANGE)).clicked()
                && self.exec_cmd(
                    &format!(r#"{{"op":"shell","id":{},"face_index":{},"thickness":{:.4}}}"#, b.id, fm.face_index, self.params.quick_shell_t),
                    false,
                )
            {
                self.picked_face = None;
            }
            section_header(ui, "Face Draft / Taper", None);
            ui.columns(2, |c| {
                if c[0].button("Taper +5°").clicked()
                    && self.exec_cmd(
                        &format!(r#"{{"op":"draft_face","id":{},"face_index":{},"angle_deg":5.0,"axis":"z"}}"#, b.id, fm.face_index),
                        false,
                    )
                {
                    self.picked_face = None;
                }
                if c[1].button("Flare −5°").clicked()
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

            // Live Exact Mass & Geometry Properties
            let meas = self.doc.measure_selection(&[b.id], None);
            if meas.volume.is_some() || meas.surface_area.is_some() || meas.curve_length.is_some() {
                theme.metric_frame().show(ui, |ui| {
                    if let Some(d) = meas.dims {
                        ui.label(
                            RichText::new(format!("Size: {:.2} × {:.2} × {:.2}", d.x, d.y, d.z))
                                .monospace()
                                .size(9.8)
                                .color(theme.muted),
                        );
                    }
                    if let (Some(vol), Some(area)) = (meas.volume, meas.surface_area) {
                        ui.label(
                            RichText::new(format!("Vol: {vol:.3}   Area: {area:.3}"))
                                .monospace()
                                .size(10.0)
                                .color(TEAL),
                        );
                    } else if let Some(area) = meas.surface_area {
                        ui.label(
                            RichText::new(format!("Surface Area: {area:.3}"))
                                .monospace()
                                .size(10.0)
                                .color(TEAL),
                        );
                    } else if let Some(len) = meas.curve_length {
                        ui.label(
                            RichText::new(format!("Exact Arc Length: {len:.4}"))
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
                BodyKind::BezierGroup { continuity, .. } => {
                    section_header(ui, "Class-A Continuity & Edge Align", None);
                    ui.columns(5, |c| {
                        for (i, lv) in ["RAW", "G0", "G1", "G2", "G3"].into_iter().enumerate() {
                            let act = continuity == lv;
                            if toggle_button(&mut c[i], theme, lv, act, ORANGE).clicked() {
                                self.exec_cmd(&format!(r#"{{"op":"align_class_a","id":{},"continuity":"{lv}","mode":"asymmetric","fair":true}}"#, b.id), false);
                            }
                        }
                    });
                    ui.columns(3, |c| {
                        for (i, (m, lbl)) in [("asymmetric", "Asym"), ("symmetric", "Symmetric"), ("collinear", "Collinear")].into_iter().enumerate() {
                            if c[i].button(lbl).clicked() {
                                self.exec_cmd(&format!(r#"{{"op":"align_class_a","id":{},"continuity":"{continuity}","mode":"{m}","fair":true}}"#, b.id), false);
                            }
                        }
                    });
                    ui.columns(2, |c| {
                        if accent_button(&mut c[0], "Thicken Sheet", ORANGE, StudioTheme::contrast_ink(ORANGE)).clicked() { self.open_tool(CreateTool::Thicken); }
                        if soft_button(&mut c[1], "Combs", TEAL).clicked() { self.show_combs = !self.show_combs; }
                    });
                }
                BodyKind::MultiSided { .. } => {
                    section_header(ui, "Live Multi-Sided xNURBS Sculpt", None);
                    let mut ch = ui.add(egui::Slider::new(&mut self.params.ms_bubble, -1.5..=1.8).text("Bubble Dome")).changed();
                    ch |= ui.add(egui::Slider::new(&mut self.params.ms_fullness, 0.15..=1.2).text("Tension")).changed();
                    if ch || accent_button(ui, "Apply xNURBS Update", theme.accent, theme.accent_ink).clicked() {
                        self.exec_cmd(
                            &format!(r#"{{"op":"update_multisided","id":{},"bubble":{:.3},"fullness":{:.3}}}"#, b.id, self.params.ms_bubble, self.params.ms_fullness),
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
                        if c[0].button("Unjoin Sheets").clicked() { self.run_action("unjoin"); }
                        if soft_button(&mut c[1], "Combs", TEAL).clicked() { self.show_combs = !self.show_combs; }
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

        // 8. Clean Minimalist Direct-Modeling Quick Guide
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
            if c[1].button("2D .SVG Drawing").clicked() { self.export_file_dialog("svg"); }
        });
    }

    // ===================== 7. Sleek Contextual Bottom Bar, Toast & Rep Legend =====================

    pub fn show_bottom_bar_and_toast(&mut self, ctx: &egui::Context) {
        let theme = self.theme();
        // Rep Type floating legend when shader_mode == 6
        if self.shader_mode == 6 {
            egui::Area::new(egui::Id::unique("aether_rep_legend"))
                .anchor(Align2::LEFT_BOTTOM, Vec2::new(70.0, -88.0))
                .show(ctx, |ui| {
                    theme.modal_frame(8).show(ui, |ui| {
                        section_header(ui, "Viewport: Rep Type", None);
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
                                let (sw, _) = ui.allocate_exact_size(Vec2::splat(9.0), egui::Sense::hover());
                                ui.painter().rect_filled(sw, CornerRadius::same(2), col);
                                ui.label(RichText::new(k).strong().size(10.0).color(theme.text));
                                ui.label(RichText::new(v).size(9.5).color(theme.muted));
                            });
                        }
                    });
                });
        }

        // Subtle status toast above bottom bar
        if !self.toast.is_empty() {
            egui::Area::new(egui::Id::unique("aether_toast"))
                .anchor(Align2::CENTER_BOTTOM, Vec2::new(0.0, -78.0))
                .interactable(false)
                .show(ctx, |ui| {
                    let frame = if self.toast_err {
                        theme.panel_frame(5)
                            .fill(match theme.mode {
                                ThemeMode::Dark => Color32::from_rgba_unmultiplied(54, 18, 24, 240),
                                ThemeMode::Light => Color32::from_rgba_unmultiplied(254, 236, 238, 246),
                            })
                            .stroke(Stroke::new(1.0, RED))
                    } else {
                        theme.panel_frame(5)
                    };
                    frame.show(ui, |ui| {
                        let msg_col = if self.toast_err {
                            match theme.mode {
                                ThemeMode::Dark => Color32::from_rgb(254, 202, 202),
                                ThemeMode::Light => Color32::from_rgb(153, 27, 27),
                            }
                        } else {
                            theme.text
                        };
                        ui.label(RichText::new(&self.toast).size(10.6).color(msg_col));
                    });
                });
        }

        // Single sleek bottom bar (morphs into Live Modal Prompt Strip!)
        egui::Area::new(egui::Id::unique("aether_bottom_bar"))
            .anchor(Align2::CENTER_BOTTOM, Vec2::new(0.0, -34.0))
            .show(ctx, |ui| {
                let frame = if self.modal.is_some() { theme.modal_frame(6) } else { theme.panel_frame(5) };
                frame.show(ui, |ui| {
                    ui.horizontal(|ui| {
                        if let Some(m) = &self.modal {
                            let (tag, val, hint) = match &m.kind {
                                ModalKind::Move { axis, vec, .. } => (
                                    "MOVE (G)",
                                    format!("{} · Δ ({:.2}, {:.2}, {:.2})", axis.label(), vec.x, vec.y, vec.z),
                                    "X/Y/Z Axis · ⇧X/Y/Z Plane · Tab Type · RMB/Enter OK · Esc Cancel",
                                ),
                                ModalKind::MoveCv { cv_index, axis, vec, .. } => (
                                    "DRAG CV (G)",
                                    format!("#{cv_index} · {} · Δ ({:.2}, {:.2}, {:.2})", axis.label(), vec.x, vec.y, vec.z),
                                    "X/Y/Z Axis · Tab Type · RMB/Enter OK · Esc Cancel",
                                ),
                                ModalKind::Rotate { axis, deg, .. } => (
                                    "ROTATE (R)",
                                    format!("{} · {:+.1}°", axis.label(), deg),
                                    "X/Y/Z Axis · Shift 1° · Tab Type · RMB/Enter OK · Esc Cancel",
                                ),
                                ModalKind::Scale { axis, factor, .. } => (
                                    "SCALE (S)",
                                    format!("{} · {:.2}×", axis.label(), factor),
                                    "X/Y/Z Axis · Tab Type · RMB/Enter OK · Esc Cancel",
                                ),
                                ModalKind::Bevel { value, segments, .. } => (
                                    if *value >= 0.0 { "FILLET (B+)" } else { "CHAMFER (B−)" },
                                    format!("{:.2} ({segments} segs)", value.abs()),
                                    "Drag + Fillet / − Chamfer · D Segs · Tab Type · RMB/Enter OK",
                                ),
                                ModalKind::PushPull { face_index, value, .. } => (
                                    "PUSH / PULL (E)",
                                    format!("Face #{face_index} · {:+.2}", value),
                                    "Drag Normal · Tab Type · RMB/Enter OK · Esc Cancel",
                                ),
                                ModalKind::Shell { face_index, thickness, .. } => (
                                    "SHELL (O)",
                                    format!("Face #{face_index} · t={thickness:.2}"),
                                    "Drag Wall · Tab Type · RMB/Enter OK · Esc Cancel",
                                ),
                                ModalKind::ExtrudeCurve { depth, .. } => (
                                    "EXTRUDE CURVE (E)",
                                    format!("depth={depth:.2}"),
                                    "Drag Depth · Tab Type · RMB/Enter OK · Esc Cancel",
                                ),
                                ModalKind::Pipe { radius, .. } => (
                                    "PIPE (P)",
                                    format!("R={radius:.2}"),
                                    "Drag Radius · Tab Type · RMB/Enter OK · Esc Cancel",
                                ),
                                ModalKind::OffsetCurve { distance, .. } => (
                                    "OFFSET CURVE (O)",
                                    format!("{:+.2}", distance),
                                    "Drag Offset · Tab Type · RMB/Enter OK · Esc Cancel",
                                ),
                            };
                            ui.label(RichText::new(tag).strong().color(theme.accent));
                            ui.label(RichText::new(val).monospace().strong().color(GOLD));
                            ui.label(RichText::new(hint).size(10.2).color(theme.muted));
                            return;
                        }

                        // Crisp vector Undo / Redo buttons
                        if icon_button(ui, &theme, CadIcon::Undo, 22.0, Some(theme.text), false, "Undo (Ctrl+Z)").clicked() {
                            self.run_action("undo");
                        }
                        if icon_button(ui, &theme, CadIcon::Redo, 22.0, Some(theme.text), false, "Redo (Ctrl+Y)").clicked() {
                            self.run_action("redo");
                        }
                        ui.separator();

                        let curve_ids = self.selected_curve_ids();
                        if self.picked_edges.as_ref().is_some_and(|p| !p.edge_indices.is_empty()) {
                            if soft_button(ui, "Fillet / Chamfer [B]", GOLD).clicked() { self.start_modal_bevel(); }
                            if ui.button("Tangent Chain").clicked() { self.expand_picked_tangent_chains(); }
                            if ui.button("All Convex").clicked() { self.select_all_convex_edges(); }
                            if ui.button("Parent Body [^4]").clicked() { self.convert_selection(SelectMode::Body); }
                        } else if self.picked_face.is_some() {
                            if soft_button(ui, "Push / Pull [E]", ORANGE).clicked() { self.start_modal_push_pull(); }
                            if soft_button(ui, "Shell [O]", ORANGE).clicked() { self.start_modal_shell(); }
                            if soft_button(ui, "Sketch [K]", GOLD).clicked() { self.open_sketch_context(); }
                            if soft_button(ui, "CPlane [␣]", TEAL).clicked() { self.toggle_construction_plane(); }
                            if ui.button("Edges [^2]").clicked() { self.convert_selection(SelectMode::Edge); }
                        } else if self.picked_cv.is_some() {
                            if soft_button(ui, "Drag CV Live [G]", theme.accent).clicked() { self.start_modal_move(); }
                            if ui.button("Combs").clicked() { self.run_action("toggle_combs"); }
                            if ui.button("Parent Body [^4]").clicked() { self.convert_selection(SelectMode::Body); }
                        } else if curve_ids.len() >= 2 {
                            if soft_button(ui, &format!("Loft ({}) [L]", curve_ids.len()), theme.accent).clicked() { self.run_action("loft"); }
                            if soft_button(ui, "Sweep [⇧P]", TEAL).clicked() { self.run_action("sweep"); }
                            if curve_ids.len() == 2 && ui.button("Bridge G1").clicked() { self.run_action("bridge_curves"); }
                            if curve_ids.len() == 4 && soft_button(ui, "Square Patch", GOLD).clicked() { self.run_action("square"); }
                        } else if curve_ids.len() == 1 && self.selected_ids.len() == 1 {
                            let cid = curve_ids[0];
                            let is_closed = self.doc.bodies.iter().find(|b| b.id == cid).is_some_and(|b| matches!(b.kind, BodyKind::Curve3D { closed: true, .. }));
                            if is_closed && soft_button(ui, "Extrude Solid [E]", ORANGE).clicked() { self.start_modal_extrude_curve(cid); }
                            if soft_button(ui, "Pipe [P]", TEAL).clicked() { self.start_modal_pipe(cid); }
                            if ui.button("Offset [O]").clicked() { self.start_modal_offset_curve(cid); }
                            if soft_button(ui, "Edit CVs [1]", theme.accent).clicked() { self.set_select_mode(SelectMode::Cv); }
                            if ui.button("Combs").clicked() { self.run_action("toggle_combs"); }
                        } else if self.selected_ids.len() == 2 {
                            if soft_button(ui, "Cut A\\B [Q]", ORANGE).clicked() { self.do_boolean("difference"); }
                            if soft_button(ui, "Union A∪B", theme.accent).clicked() { self.do_boolean("union"); }
                            if ui.button("Intersect").clicked() { self.do_boolean("intersection"); }
                            if ui.button("Join").clicked() { self.run_action("join"); }
                        } else if !self.selected_ids.is_empty() {
                            if soft_button(ui, "Move [G]", theme.accent).clicked() { self.start_modal_move(); }
                            if ui.button("Rotate [R]").clicked() { self.start_modal_rotate(); }
                            if ui.button("Scale [S]").clicked() { self.start_modal_scale(); }
                            if soft_button(ui, "Mirror [Alt+X]", TEAL).clicked() { self.open_tool(CreateTool::Mirror); }
                            if ui.button("Array").clicked() { self.open_tool(CreateTool::Array); }
                            if ui.button("Cut [C]").clicked() { self.open_tool(CreateTool::PlaneCut); }
                            if ui.button("Dup [⇧D]").clicked() { self.run_action("duplicate"); }
                            if icon_button(ui, &theme, CadIcon::Trash, 22.0, Some(RED), false, "Delete Selected (X)").clicked() {
                                self.run_action("delete");
                            }
                        } else {
                            if soft_button(ui, "2D Sketch [K]", theme.accent).clicked() { self.open_sketch_context(); }
                            if soft_button(ui, "3D Spline", TEAL).clicked() { self.open_tool(CreateTool::CurveSpline); }
                            if ui.button("Box").clicked() { self.open_tool(CreateTool::Box); }
                            if ui.button("xNURBS").clicked() { self.open_tool(CreateTool::Xnurbs); }
                            if soft_button(ui, "Commands [F]", GOLD).clicked() { self.run_action("search"); }
                        }
                    });
                });
            });
    }

    // ===================== 8. Fuzzy Command Search Palette (`F`) =====================

    pub fn show_command_palette(&mut self, ctx: &egui::Context) {
        if !self.palette_open {
            return;
        }
        let theme = self.theme();
        let mut chosen: Option<&'static str> = None;
        let mut close = false;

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
            }
            if ctx.input(|i| i.key_pressed(egui::Key::ArrowUp)) {
                self.palette_sel = (self.palette_sel + matches.len() - 1) % matches.len();
            }
            if ctx.input(|i| i.key_pressed(egui::Key::Enter)) {
                chosen = Some(matches[self.palette_sel.min(matches.len() - 1)].action);
            }
        }
        self.palette_sel = self.palette_sel.min(matches.len().saturating_sub(1));

        egui::Area::new(egui::Id::unique("aether_cmd_palette"))
            .anchor(Align2::CENTER_TOP, Vec2::new(0.0, 110.0))
            .order(egui::Order::Foreground)
            .show(ctx, |ui| {
                theme.modal_frame(10).show(ui, |ui| {
                    ui.set_width(458.0);
                    let resp = ui.add(
                        egui::TextEdit::singleline(&mut self.palette_query)
                            .desired_width(454.0)
                            .hint_text("Search 100+ CAD/CAE/CAM commands (sheet metal, fea, cam, hlr, formula, iges, 3mf)..."),
                    );
                    resp.request_focus();
                    ui.add_space(4.0);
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
                                        ui.label(RichText::new(c.name).strong().size(11.4).color(theme.text));
                                        if !c.kbd.is_empty() {
                                            ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
                                                ui.label(RichText::new(c.kbd).monospace().size(10.0).color(theme.accent));
                                            });
                                        }
                                    });
                                })
                                .response
                                .interact(egui::Sense::click())
                                .on_hover_cursor(egui::CursorIcon::PointingHand);
                            if row.hovered() {
                                self.palette_sel = i;
                            }
                            if row.clicked() {
                                chosen = Some(c.action);
                            }
                        }
                    });
                });
            });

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

        if let Some(act) = show_radial_pie_menu(ctx, self.pie_center, &items) {
            self.pie_open = false;
            if act != "__close" {
                self.run_action(act);
            }
        }
    }
}
