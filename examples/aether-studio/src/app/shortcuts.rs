//! What the keys do.

use eframe::egui;

use crate::app::options::CreateTool;
use crate::app::state::StudioApp;
use crate::app::workbench::ActiveWorkbench;
use crate::selection::state::SelectMode;

impl StudioApp {
    pub(crate) fn handle_shortcuts(&mut self, ctx: &egui::Context) {
        if self.question_open() {
            return;
        }
        if self.palette_open || ctx.egui_wants_keyboard_input() {
            return;
        }
        if self.held_pie_keys(ctx) {
            return;
        }
        // Keys come with what was held when they were pressed: when a frame takes long, a quick
        // Ctrl+Z is over before it is read.
        for (key, mods) in self.live_command_keys(ctx) {
            if self.modal.is_some() {
                match key {
                    egui::Key::Escape => self.cancel_modal(false),
                    egui::Key::Backtick | egui::Key::Z if self.hold_pie(key, mods) => return,
                    _ => {}
                }
                continue;
            }

            // Modifier combos
            if mods.ctrl && key == egui::Key::Z {
                self.exec_cmd(r#"{"op":"undo"}"#, false);
                continue;
            }
            if mods.ctrl && key == egui::Key::Y {
                self.exec_cmd(r#"{"op":"redo"}"#, false);
                continue;
            }
            if mods.ctrl && key == egui::Key::N {
                self.preset_name = "empty".into();
                self.exec_cmd(r#"{"op":"preset","preset":"empty"}"#, true);
                continue;
            }
            if mods.ctrl && mods.shift && key == egui::Key::S {
                self.save_project_dialog();
                continue;
            }
            if mods.ctrl && key == egui::Key::O {
                self.open_project_dialog();
                continue;
            }
            if mods.ctrl && key == egui::Key::S {
                self.save_project_quick();
                continue;
            }
            if mods.ctrl && key == egui::Key::K {
                self.pie_open = false;
                self.open_popover = None;
                self.open_ribbon_group = None;
                self.context_menu_pos = None;
                self.palette_open = true;
                self.popover_opened_this_frame = true;
                self.palette_query.clear();
                self.palette_sel = 0;
                continue;
            }
            if mods.ctrl && key == egui::Key::T {
                self.new_document_tab("empty");
                continue;
            }
            if mods.ctrl && key == egui::Key::W {
                self.request_close_tab(self.active_tab_id);
                continue;
            }
            if mods.ctrl && key == egui::Key::A {
                self.select_all_bodies();
                continue;
            }
            if key == egui::Key::F2 && !self.selected_ids.is_empty() {
                let bid = self.selected_ids[0];
                self.start_rename_body(bid);
                continue;
            }
            if key == egui::Key::F1 {
                self.eng.shortcuts_open = !self.eng.shortcuts_open;
                continue;
            }
            if mods.alt {
                let wb_opt = match key {
                    egui::Key::Num1 => Some(ActiveWorkbench::Modeling),
                    egui::Key::Num2 => Some(ActiveWorkbench::Inspect),
                    _ => None,
                };
                if let Some(wb) = wb_opt {
                    self.set_workbench(wb);
                    continue;
                }
            }
            if mods.ctrl && key == egui::Key::G && !self.selected_ids.is_empty() {
                self.exec_cmd(
                    &format!(
                        r#"{{"op":"group","ids":{}}}"#,
                        Self::ids_json(&self.selected_ids)
                    ),
                    false,
                );
                continue;
            }
            if mods.alt && key == egui::Key::G && !self.selected_ids.is_empty() {
                self.exec_cmd(
                    &format!(
                        r#"{{"op":"ungroup","ids":{}}}"#,
                        Self::ids_json(&self.selected_ids)
                    ),
                    false,
                );
                continue;
            }
            if mods.alt && key == egui::Key::H {
                self.exec_cmd(r#"{"op":"show_all"}"#, false);
                continue;
            }
            if mods.alt && key == egui::Key::X {
                if !self.selected_ids.is_empty() {
                    self.open_tool(CreateTool::Mirror);
                } else {
                    self.set_toast("Select an object to mirror (Alt+X)", true);
                }
                continue;
            }
            if mods.ctrl && key == egui::Key::Num1 {
                self.convert_selection(SelectMode::Cv);
                continue;
            }
            if mods.ctrl && key == egui::Key::Num2 {
                self.convert_selection(SelectMode::Edge);
                continue;
            }
            if mods.ctrl && key == egui::Key::Num3 {
                self.convert_selection(SelectMode::Face);
                continue;
            }
            if mods.ctrl && key == egui::Key::Num4 {
                self.convert_selection(SelectMode::Body);
                continue;
            }
            if mods.shift && key == egui::Key::Q {
                self.pie_open = !self.pie_open;
                self.pie_center = self.last_pointer;
                continue;
            }
            if mods.shift && key == egui::Key::D && !self.selected_ids.is_empty() {
                self.duplicate_selected();
                continue;
            }
            if mods.shift && key == egui::Key::P {
                self.open_tool(CreateTool::Sweep);
                continue;
            }

            if self.hold_pie(key, mods) {
                return;
            }
            self.tap_key(self.standard_key(key, mods), mods);
        }
    }

    /// Single-key CAD direct-modeling hotkeys
    pub fn tap_key(&mut self, key: egui::Key, mods: egui::Modifiers) {
        match key {
            egui::Key::Escape => {
                self.handle_escape_cascade();
            }
            egui::Key::M => {
                self.create_tool = None;
                self.modal = None;
                self.box_select_mode = false;
                self.measure.toggle();
                self.set_toast(
                    if self.measure.active {
                        "Measure: click two points, Esc ends"
                    } else {
                        "Measuring ended"
                    },
                    false,
                );
            }
            egui::Key::N => {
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
            egui::Key::V => {
                self.measure.active = false;
                self.box_select_mode = !self.box_select_mode;
                self.set_toast(
                    if self.box_select_mode {
                        "Box Select Lock ON (V) — LMB Drag ignores gizmos (L→R Window / R→L Crossing)"
                    } else {
                        "Box Select Lock OFF (LMB Drag still box-selects off gizmos · MMB orbits)"
                    },
                    false,
                );
            }
            egui::Key::Num1 => self.set_select_mode(SelectMode::Cv),
            egui::Key::Num2 => self.set_select_mode(SelectMode::Edge),
            egui::Key::Num3 => self.set_select_mode(SelectMode::Face),
            egui::Key::Num4 => self.set_select_mode(SelectMode::Body),
            egui::Key::Num5 => self.set_select_mode(SelectMode::All),
            egui::Key::Space => self.toggle_construction_plane(),
            egui::Key::OpenBracket => self.ol_collapsed = !self.ol_collapsed,
            egui::Key::CloseBracket => {
                if self.inspector_visible() {
                    self.inspector_pinned = false;
                    self.insp_collapsed = true;
                } else {
                    self.inspector_pinned = true;
                    self.insp_collapsed = false;
                }
            }
            egui::Key::F => {
                if mods.shift {
                    self.cam.frame_scene_animated(&self.doc, &self.selected_ids);
                } else {
                    self.pie_open = false;
                    self.open_popover = None;
                    self.open_ribbon_group = None;
                    self.context_menu_pos = None;
                    self.palette_open = true;
                    self.popover_opened_this_frame = true;
                    self.palette_query.clear();
                    self.palette_sel = 0;
                }
            }
            egui::Key::Home => {
                self.cam.frame_scene_animated(&self.doc, &self.selected_ids);
            }
            egui::Key::G => self.start_modal_move(),
            egui::Key::ArrowUp
            | egui::Key::ArrowDown
            | egui::Key::ArrowLeft
            | egui::Key::ArrowRight
                if self.picked_cv.is_some() =>
            {
                self.start_modal_move();
                self.step_points(key, mods.shift);
            }
            egui::Key::R => {
                if !self.selected_ids.is_empty() {
                    self.start_modal_rotate();
                } else {
                    self.cam.frame_scene(&self.doc, &self.selected_ids);
                }
            }
            egui::Key::S if !self.selected_ids.is_empty() => self.start_modal_scale(),
            egui::Key::B => self.open_tool(CreateTool::SurfaceFillet),
            egui::Key::E => self.run_action("extrude_curve"),
            egui::Key::O => self.run_action("offset_curve"),
            egui::Key::P => {
                if let Some(&cid) = self.selected_curve_ids().first() {
                    self.start_modal_pipe(cid);
                } else {
                    self.set_toast("Select a 3D Curve for Pipe (P)", true);
                }
            }
            egui::Key::L => self.open_tool(CreateTool::Loft),
            egui::Key::H if !self.selected_ids.is_empty() => {
                self.exec_cmd(
                    &format!(
                        r#"{{"op":"hide_selected","ids":{}}}"#,
                        Self::ids_json(&self.selected_ids)
                    ),
                    false,
                );
            }
            egui::Key::Period => {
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
            egui::Key::Slash => self.cam.frame_scene_animated(&self.doc, &self.selected_ids),
            egui::Key::T => self.shader_mode = if self.shader_mode == 6 { 0 } else { 6 },
            egui::Key::W => self.show_wire = !self.show_wire,
            egui::Key::X | egui::Key::Delete if !self.selected_ids.is_empty() => {
                self.exec_cmd(
                    &format!(
                        r#"{{"op":"delete","ids":{}}}"#,
                        Self::ids_json(&self.selected_ids)
                    ),
                    false,
                );
            }
            _ => {}
        }
    }

    /// Predictable 5-stage CAD `Esc` step-back cascade:
    /// 1. Transient menus/popovers/inline rename -> 2. Help modals -> 3. Active modal ->
    /// 4. Active tool/editor/caliper/picker -> 5. Clear viewport selection.
    pub fn handle_escape_cascade(&mut self) {
        if self.context_menu_pos.is_some()
            || self.pie_open
            || self.open_popover.is_some()
            || self.open_ribbon_group.is_some()
            || self.renaming_body_id.is_some()
        {
            self.context_menu_pos = None;
            self.pie_open = false;
            self.open_popover = None;
            self.open_ribbon_group = None;
            self.renaming_body_id = None;
            return;
        }
        if self.pending_close_tab.is_some() {
            self.pending_close_tab = None;
            return;
        }
        if self.eng.shortcuts_open || self.eng.about_open {
            self.eng.shortcuts_open = false;
            self.eng.about_open = false;
            return;
        }
        if self.modal.is_some() {
            self.cancel_modal(false);
            return;
        }
        if self.measure.active
            || self.box_select_mode
            || self.marquee_drag.is_some()
            || self.create_tool.is_some()
            || self.place_on_canvas
            || self.editing_feature_id.is_some()
        {
            self.measure.active = false;
            self.measure.first = None;
            self.measure.hover = None;
            self.box_select_mode = false;
            self.marquee_drag = None;
            self.create_tool = None;
            self.place_on_canvas = false;
            self.active_snap_pt = None;
            self.editing_feature_id = None;
            return;
        }
        if self.doc.editing.is_some() {
            self.leave_object();
            return;
        }
        self.selected_ids.clear();
        self.picked_face = None;
        self.picked_edges = None;
        self.picked_cv = None;
    }
}
