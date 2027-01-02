//! The actions that buttons, menus and the palette run by name.

use kernel_class_a::Continuity;

use crate::app::options::CreateTool;
use crate::app::state::{OutlinerTab, StudioApp, TopPopover};
use crate::app::workbench::ActiveWorkbench;
use crate::selection::state::SelectMode;

impl StudioApp {
    /// Dispatches a named command action from the Command Palette or Radial Pie Menu.
    pub fn run_action(&mut self, action: &str) {
        if self.run_pie_action(action) {
            return;
        }
        match action {
            "move" => self.start_modal_move(),
            "apply_shape" => self.apply_selected(),
            "rotate" => self.start_modal_rotate(),
            "scale" => self.start_modal_scale(),
            "extrude_curve" => {
                if let Some(&id) = self.selected_curve_ids().first() {
                    self.start_modal_extrude_curve(id);
                } else {
                    self.set_toast("Select a 3D curve first", true);
                }
            }
            "pipe" => {
                if let Some(&id) = self.selected_curve_ids().first() {
                    self.start_modal_pipe(id);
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
                self.exec_cmd(
                    &format!(
                        r#"{{"op":"bridge_curves","ids":{}}}"#,
                        Self::ids_json(&self.selected_ids)
                    ),
                    false,
                );
            }
            "split_curve" => {
                if let Some(&id) = self.selected_curve_ids().first() {
                    self.exec_cmd(
                        &format!(r#"{{"op":"split_curve","id":{id},"t":0.5}}"#),
                        false,
                    );
                } else {
                    self.set_toast("Select a 3D curve to split", true);
                }
            }
            "join_curves" => {
                self.exec_cmd(
                    &format!(
                        r#"{{"op":"join_curves","ids":{}}}"#,
                        Self::ids_json(&self.selected_ids)
                    ),
                    false,
                );
            }
            "flip_curve" => {
                self.exec_cmd(
                    &format!(
                        r#"{{"op":"flip_curve","ids":{}}}"#,
                        Self::ids_json(&self.selected_ids)
                    ),
                    false,
                );
            }
            "extract_edge_curve" => {
                if let Some(pe) = self.picked_edges.clone() {
                    self.exec_cmd(
                        &format!(
                            r#"{{"op":"extract_edge_curve","id":{},"edges":{}}}"#,
                            pe.body_id,
                            Self::usize_json(&pe.edge_indices)
                        ),
                        false,
                    );
                } else {
                    self.set_toast("Pick one or more edges (Mode 2) first", true);
                }
            }
            "revolve_curve" => self.open_tool(CreateTool::Revolve),
            "tool_trim" => self.open_tool(CreateTool::TrimCurve),
            "tool_trim_surface" => self.open_tool(CreateTool::TrimSurface),
            "tool_extend" => self.open_tool(CreateTool::ExtendCurve),
            "tool_round" => self.open_tool(CreateTool::RoundCurves),
            "fillet" => self.open_tool(CreateTool::SurfaceFillet),
            "loft" => self.open_tool(CreateTool::Loft),
            "sweep" => self.open_tool(CreateTool::Sweep),
            "square" => self.open_tool(CreateTool::Square),
            "join" => {
                self.exec_cmd(
                    &format!(
                        r#"{{"op":"join_bodies","ids":{}}}"#,
                        Self::ids_json(&self.selected_ids)
                    ),
                    false,
                );
            }
            "unjoin" => {
                if let Some(&id) = self.selected_ids.first() {
                    self.exec_cmd(&format!(r#"{{"op":"unjoin_body","id":{id}}}"#), false);
                }
            }
            "array_curve" => {
                self.exec_cmd(
                    &format!(
                        r#"{{"op":"array_curve","ids":{},"count":{}}}"#,
                        Self::ids_json(&self.selected_ids),
                        self.params.curve_array_count
                    ),
                    false,
                );
            }
            "duplicate" => {
                if !self.selected_ids.is_empty() {
                    self.duplicate_selected();
                }
            }
            "delete" => {
                if !self.selected_ids.is_empty() {
                    self.exec_cmd(
                        &format!(
                            r#"{{"op":"delete","ids":{}}}"#,
                            Self::ids_json(&self.selected_ids)
                        ),
                        false,
                    );
                }
            }
            "cplane" => self.toggle_construction_plane(),
            "tool_spline" => self.open_tool(CreateTool::CurveSpline),
            "tool_circle" => self.open_tool(CreateTool::CurveCircle),
            "tool_slot" => self.open_tool(CreateTool::CurveSlot),
            "tool_line" | "tool_polyline" | "tool_rect" | "tool_polygon" | "tool_arc"
            | "tool_ellipse" | "tool_helix" => {
                self.params.curve_subkind = action["tool_".len()..].into();
                self.open_tool(CreateTool::CurveLine);
            }
            "tool_box" => self.open_tool(CreateTool::Box),
            "tool_cyl" => self.open_tool(CreateTool::Cylinder),
            "tool_sph" => self.open_tool(CreateTool::Sphere),
            "tool_xnurbs" => self.open_tool(CreateTool::Xnurbs),
            "tool_class_a" => self.open_tool(CreateTool::ClassA),
            "tool_mirror" => self.open_tool(CreateTool::Mirror),
            "tool_array" => self.open_tool(CreateTool::Array),
            "tool_network" => self.open_tool(CreateTool::Network),
            "tool_extend_surface" => self.open_tool(CreateTool::ExtendSurface),
            "tool_rebuild_surface" => self.open_tool(CreateTool::RebuildSurface),
            "tool_symmetry" => self.open_tool(CreateTool::Symmetry),
            "tool_thicken" => self.open_tool(CreateTool::Thicken),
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
            "group" => {
                if !self.selected_ids.is_empty() {
                    self.exec_cmd(
                        &format!(
                            r#"{{"op":"group","ids":{}}}"#,
                            Self::ids_json(&self.selected_ids)
                        ),
                        false,
                    );
                }
            }
            "ungroup" => {
                if !self.selected_ids.is_empty() {
                    self.exec_cmd(
                        &format!(
                            r#"{{"op":"ungroup","ids":{}}}"#,
                            Self::ids_json(&self.selected_ids)
                        ),
                        false,
                    );
                }
            }
            "hide" => {
                if !self.selected_ids.is_empty() {
                    self.exec_cmd(
                        &format!(
                            r#"{{"op":"hide_selected","ids":{}}}"#,
                            Self::ids_json(&self.selected_ids)
                        ),
                        false,
                    );
                }
            }
            "show_all" => {
                self.exec_cmd(r#"{"op":"show_all"}"#, false);
            }
            "isolate" => {
                if self.selected_ids.is_empty() {
                    self.exec_cmd(r#"{"op":"show_all"}"#, false);
                } else {
                    self.exec_cmd(
                        &format!(
                            r#"{{"op":"isolate","ids":{}}}"#,
                            Self::ids_json(&self.selected_ids)
                        ),
                        false,
                    );
                }
            }
            "toggle_combs" => {
                self.show_combs = !self.show_combs;
                self.set_toast(
                    if self.show_combs {
                        "Auto-Scale 3D Curvature Combs ON"
                    } else {
                        "Curvature Combs OFF"
                    },
                    false,
                );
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
                match self
                    .eng
                    .class_a
                    .analyze_selection(&self.doc, &self.selected_ids)
                {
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
                    if self.exec_cmd(
                        &format!(r#"{{"op":"fair_class_a","id":{id},"lock_rows":{lock}}}"#),
                        false,
                    ) && !self.eng.class_a.seam_reports.is_empty()
                    {
                        let _ = self
                            .eng
                            .class_a
                            .analyze_selection(&self.doc, &self.selected_ids);
                    }
                } else {
                    self.set_toast("Select a Class-A Bézier surface first", true);
                }
            }
            "class_a_promote" => {
                if let Some(id) = self.active_target_body_id() {
                    self.exec_cmd(
                        &format!(r#"{{"op":"promote_to_class_a","id":{id},"deg_u":5,"deg_v":5}}"#),
                        false,
                    );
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
                        let _ = self
                            .eng
                            .class_a
                            .analyze_selection(&self.doc, &self.selected_ids);
                    }
                } else if let Some(id) = self.active_target_body_id() {
                    let cmd = format!(
                        r#"{{"op":"align_class_a","id":{id},"continuity":"{lv}","mode":"asymmetric","fair":{},"beta1":{:.4}}}"#,
                        self.eng.class_a.match_fair_interior, self.eng.class_a.match_beta1
                    );
                    if self.exec_cmd(&cmd, false) {
                        let _ = self
                            .eng
                            .class_a
                            .analyze_selection(&self.doc, &self.selected_ids);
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
                    if self.show_tangent_edges {
                        "CAD Tangent Seam Edges ON"
                    } else {
                        "CAD Tangent Seam Edges OFF"
                    },
                    false,
                );
            }
            "toggle_ortho" => {
                self.cam.ortho = !self.cam.ortho;
                self.set_toast(
                    if self.cam.ortho {
                        "Orthographic Camera"
                    } else {
                        "Perspective Camera"
                    },
                    false,
                );
            }
            "toggle_theme" => self.toggle_theme_mode(),
            "toggle_nav_mode" => {
                self.nav_mode = self.nav_mode.toggled();
                self.set_toast(
                    match self.nav_mode {
                        crate::ui::navigator::NavWidgetMode::Cube => "Navigator: 3D View Cube",
                        crate::ui::navigator::NavWidgetMode::Compass => {
                            "Navigator: 6-Axis View Compass"
                        }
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
            "import_step" => self.import_dialog("step"),
            "import_iges" => self.import_dialog("iges"),
            "import_drawing" => self.import_dialog("drawing"),
            "import_obj" => self.import_dialog("obj"),
            "import_ply" => self.import_dialog("ply"),
            "exp_step" => self.export_file_dialog("step"),
            "exp_igs" => self.export_file_dialog("igs"),
            "exp_3mf" => self.export_file_dialog("3mf"),
            "exp_svg" => self.export_file_dialog("svg"),
            "exp_glb" => self.export_file_dialog("glb"),
            "exp_stl" => self.export_file_dialog("stl"),
            "exp_obj" => self.export_file_dialog("obj"),
            "exp_ply" => self.export_file_dialog("ply"),
            "wb_model" => self.set_workbench(ActiveWorkbench::Modeling),
            "wb_inspect" => self.set_workbench(ActiveWorkbench::Inspect),
            "toggle_formulas" => self.eng.formulas.open = !self.eng.formulas.open,
            "toggle_configs" => self.eng.configs.open = !self.eng.configs.open,
            "gen_3size_family" => {
                let msg = self
                    .eng
                    .configs
                    .generate_three_size_family(&self.eng.formulas);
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
                self.set_toast(format!("3D Gizmo Mode: {}", self.gizmo_mode.label()), false);
            }
            "open_snap_popover" => {
                self.open_popover = Some(TopPopover::Snap);
                self.open_ribbon_group = None;
                self.context_menu_pos = None;
                self.popover_opened_this_frame = true;
            }
            "show_shortcuts" => self.eng.shortcuts_open = !self.eng.shortcuts_open,
            "undo" => {
                self.exec_cmd(r#"{"op":"undo"}"#, false);
            }
            "redo" => {
                self.exec_cmd(r#"{"op":"redo"}"#, false);
            }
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

    pub(crate) fn save_selected_asset(&mut self) {
        if self.selected_ids.len() != 1 {
            self.set_toast("Select 1 body to save into Assets Library", true);
            return;
        }
        let id = self.selected_ids[0];
        if self.exec_cmd(
            &format!(r#"{{"op":"save_asset","id":{id},"category":"User"}}"#),
            false,
        ) {
            self.ol_tab = OutlinerTab::Assets;
            self.ol_collapsed = false;
        }
    }
}
