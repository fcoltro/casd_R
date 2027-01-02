//! Opening a step of the history again, and changing it.

use crate::app::state::StudioApp;
use crate::document::features::ParametricFeature;
use crate::document::nodes::Node;
use crate::selection::modal::{ModalKind, ModalOp};
use crate::tools::create::create_tool;
use crate::tools::live::{pivot_of, surface_tool};
use crate::tools::modal_options::modal_from_json;
use crate::tools::surface::SurfaceToolParams;

/// The name of a command, such as "Trim curve" for `trim_curve`.
fn op_title(op: &str) -> String {
    let plain = match op {
        "translate" => "move",
        "move_cv" => "move points",
        "array_linear" | "array_radial" => "pattern",
        "apply" => "fixed shape",
        "square_patch" => "four-sided patch",
        "network_surface" => "curve network",
        "surface_curves" => "curves from surfaces",
        "divide_surface" => "split surface",
        "flip_surface" => "turn over",
        "revolve_curve" => "revolve",
        "xnurbs_patch" => "energy patch",
        "unjoin_body" => "take apart",
        "join_bodies" => "join",
        "align_symmetry" => "symmetry",
        op => op.strip_prefix("create_").unwrap_or(op),
    };
    let mut text = plain.replace('_', " ");
    if let Some(first) = text.get_mut(..1) {
        first.make_ascii_uppercase();
    }
    text
}

/// The name of the tool that made this step.
pub fn step_title(feature: &ParametricFeature) -> String {
    let json = feature.recipe.command().unwrap_or_default().to_owned();
    if let Some(kind) = modal_from_json(&json) {
        return kind.spec().title;
    }
    match surface_tool(&json) {
        Some(tool) => SurfaceToolParams::default()
            .spec(tool)
            .map_or_else(String::new, |s| s.title),
        None => op_title(&feature.op),
    }
}

/// Whether the tool of this step has a live dialog. Values bound to formulas need the editor.
pub fn can_reopen(feature: &ParametricFeature) -> bool {
    !feature.has_fx_bindings()
        && !feature.suppressed
        && feature
            .recipe
            .command()
            .map(str::to_owned)
            .is_some_and(|j| {
                modal_from_json(&j).is_some()
                    || surface_tool(&j).is_some()
                    || create_tool(&j).is_some()
            })
}

impl StudioApp {
    /// The feature that the running command changes.
    pub(crate) fn changed_feature(&self) -> Option<u64> {
        match &self.modal {
            Some(m) => m.feature,
            None => self.create_tool.and(self.tool_feature),
        }
    }

    pub(crate) fn changed_step(&self) -> Option<usize> {
        let id = self.changed_feature()?;
        self.doc.features.iter().position(|f| f.id == id)
    }

    /// The command of the step that the running one changes.
    pub fn changed_json(&self) -> Option<String> {
        self.doc.features[self.changed_step()?]
            .recipe
            .command()
            .map(str::to_owned)
    }

    /// Opens the tool of a step in the history again, with the values it was made with.
    pub fn reopen_feature(&mut self, id: u64) {
        let Some(feature) = self.doc.features.iter().find(|f| f.id == id) else {
            return;
        };
        if !can_reopen(feature) {
            self.open_feature_editor(id);
            return;
        }
        let Some(json) = feature.recipe.command().map(str::to_owned) else {
            return;
        };
        self.cancel_modal(true);
        self.create_tool = None;
        self.measure.active = false;
        self.editing_feature_id = None;
        self.live.tool = None;
        if let Some(mut kind) = modal_from_json(&json) {
            if let ModalKind::MoveCv {
                body_id,
                field,
                pivot,
                cv_index,
                ..
            } = &mut kind
            {
                *field = self.point_field(*body_id);
                let points = self.doc.body(*body_id).map(|b| &b.cache.cv_points);
                *pivot = (points.and_then(|p| p.get(*cv_index).copied())).unwrap_or_default();
            }
            if let ModalKind::Move { ids, pivot, .. }
            | ModalKind::Rotate { ids, pivot, .. }
            | ModalKind::Scale { ids, pivot, .. } = &mut kind
            {
                *pivot = pivot_of(&json).unwrap_or_else(|| self.compute_selection_pivot(ids));
            }
            self.modal = Some(ModalOp {
                kind,
                start_pos: self.last_pointer,
                focus_num: false,
                feature: Some(id),
            });
        } else if let Some(tool) = surface_tool(&json) {
            self.open_tool(tool);
            self.params.surf.read(tool, &json);
            self.tool_feature = Some(id);
        } else if let Some(tool) = create_tool(&json) {
            self.open_tool(tool);
            self.tool_feature = Some(id);
            self.read_create(tool, &json);
        }
    }

    /// The nodes of the selected objects. `None` without a selection, for all steps.
    pub fn shown_nodes(&self) -> Option<Vec<Node>> {
        (!self.selected_ids.is_empty()).then(|| self.doc.nodes_of_all(&self.selected_ids))
    }

    /// What to call the selection.
    pub fn selected_name(&self) -> String {
        match self.selected_ids.as_slice() {
            [id] => self
                .doc
                .bodies
                .iter()
                .find(|b| b.id == *id)
                .map_or_else(String::new, |b| b.name.clone()),
            ids => format!("{} objects", ids.len()),
        }
    }

    pub fn remove_node(&mut self, step: u64) {
        let result = self.doc.remove_node(step, &self.eng.formulas);
        self.node_changed(result);
    }

    pub fn apply_node(&mut self, step: u64, body: u64) {
        let result = self.doc.apply_node(step, body, &self.eng.formulas);
        self.node_changed(result);
    }

    fn node_changed(&mut self, result: Result<String, String>) {
        // A running dialog may belong to a step that is gone.
        self.cancel_modal(true);
        self.create_tool = None;
        self.sync_doc_changed();
        match result {
            Ok(message) => {
                let broken = message.contains("no longer work");
                self.set_toast(message, broken);
            }
            Err(e) => self.set_toast(e, true),
        }
    }

    /// Gives a step of the history a new command, as one undoable change.
    pub fn change_feature(&mut self, id: u64, json: &str) -> bool {
        let mut doc = self.doc.clone();
        doc.push_feature_edit_undo("feature_edit", "Edit step");
        match doc.change_feature(id, json, &self.eng.formulas) {
            Ok(message) => {
                self.doc = doc;
                self.sync_doc_changed();
                self.set_toast(message, false);
                true
            }
            Err(e) => {
                self.set_toast(e, true);
                false
            }
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use kernel_math::DVec3;

    fn middle(app: &StudioApp) -> DVec3 {
        let c = &app.doc.bodies[0].cache;
        (c.aabb_min + c.aabb_max) * 0.5
    }

    #[test]
    fn moves_turns_and_scales_are_changed_with_their_dialogs() {
        let mut app = StudioApp::new_headless();
        app.exec_cmd(r#"{"op":"preset","preset":"empty"}"#, false);
        app.exec_cmd(
            r#"{"op":"create_box","w":1,"h":1,"d":1,"x":4,"y":0,"z":0}"#,
            false,
        );
        let id = app.doc.bodies[0].id;
        let start = middle(&app);
        app.selected_ids = vec![id];

        // A free move, exactly along each direction.
        app.start_modal_move();
        for (name, v) in [("x", 1.0), ("y", -2.0), ("z", 0.00001)] {
            app.set_command_value(name, v);
        }
        app.confirm_modal();
        let by = DVec3::new(1.0, -2.0, 0.00001);
        assert!((middle(&app) - start - by).length() < 1e-9);

        // Around the origin, by very little.
        app.pivot_mode = 3;
        app.start_modal_rotate();
        app.set_command_value("angle", 0.01);
        app.confirm_modal();
        let turned = middle(&app);
        assert!((turned - start - by).length() > 5e-4, "{}", app.toast);
        app.pivot_mode = 0;
        app.start_modal_scale();
        app.set_command_value("factor", 2.0);
        app.confirm_modal();
        let steps: Vec<u64> = app.doc.features.iter().map(|f| f.id).collect();
        assert_eq!(steps.len(), 4);

        let shown = |app: &StudioApp, id: &str| app.live_spec().unwrap().get(id).map(|p| p.value);
        app.reopen_feature(steps[1]);
        assert_eq!(shown(&app, "x"), Some(1.0));
        assert_eq!(shown(&app, "y"), Some(-2.0));
        app.set_command_value("x", 0.0);
        app.confirm_modal();
        assert!(app.modal.is_none(), "{}", app.toast);

        // It still turns around the origin, whatever the pivot is now.
        app.reopen_feature(steps[2]);
        assert_eq!(shown(&app, "angle"), Some(0.01));
        assert_eq!(shown(&app, "pivot"), None);
        app.set_command_value("angle", 90.0);
        app.confirm_modal();
        let want = DVec3::new(2.0, start.x, start.z + 0.00001);
        assert!((middle(&app) - want).length() < 1e-6, "{:?}", middle(&app));

        app.reopen_feature(steps[3]);
        assert_eq!(shown(&app, "factor"), Some(2.0));
        app.set_command_value("factor", 1.0);
        app.confirm_modal();
        assert!(app.modal.is_some() && app.toast.contains("do nothing"));
        app.set_command_value("factor", 3.0);
        app.confirm_modal();
        let c = &app.doc.bodies[0].cache;
        assert!((c.aabb_max.x - c.aabb_min.x - 3.0).abs() < 1e-6);
        assert_eq!(app.doc.features.len(), 4);
    }
}
