//! Opening a step of the history again, and changing it.

use crate::app::state::StudioApp;
use crate::document::features::ParametricFeature;
use crate::document::nodes::Node;
use crate::selection::modal::{ModalKind, ModalOp};
use crate::tools::create::create_tool;
use crate::tools::live::surface_tool;
use crate::tools::modal_options::modal_from_json;
use crate::tools::surface::SurfaceToolParams;

/// The name of a command, such as "Trim curve" for `trim_curve`.
fn op_title(op: &str) -> String {
    let plain = match op {
        "translate" => "move",
        "move_cv" => "move points",
        "array_linear" | "array_radial" => "pattern",
        "apply" => "fixed shape",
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
