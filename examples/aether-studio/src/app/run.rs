//! Running commands on the document, and saying how they went.

use std::panic::{AssertUnwindSafe, catch_unwind};
use std::time::{Duration, Instant};

use crate::app::options::CreateTool;
use crate::app::state::StudioApp;
use crate::document::features::ParametricFeature;
use crate::document::state::StudioDoc;
use crate::render::uploads::build_doc_uploads;
use crate::selection::state::SelectMode;

#[derive(Debug, Clone)]
pub struct FailFlash {
    pub body_id: u64,
    pub edges: Vec<usize>,
    pub face: Option<usize>,
    pub until: Instant,
}

/// A message with the names of objects in place of their numbers, such as `#4`.
pub(crate) fn with_names(message: &str, docs: &[&StudioDoc]) -> String {
    let message = message.replace(" -> ", " → ");
    let mut parts = message.split('#');
    let mut out = parts.next().unwrap_or_default().to_owned();
    for part in parts {
        let end = part
            .find(|c: char| !c.is_ascii_digit())
            .unwrap_or(part.len());
        let (number, rest) = part.split_at(end);
        let id = number.parse::<u64>().ok();
        let name = id.and_then(|id| docs.iter().find_map(|d| Some(&d.body(id)?.name)));
        match name {
            // "Sweep “Sweep 2”" says it twice.
            Some(name)
                if name
                    .trim_end_matches(|c: char| c.is_ascii_digit())
                    .strip_suffix(' ')
                    .is_some_and(|base| !base.is_empty() && out.trim_end().ends_with(base)) =>
            {
                let number = name.rsplit(' ').next().unwrap_or_default();
                out += number;
            }
            // "Box #4" is its name already, in older files.
            Some(name) if name.contains('#') && out.ends_with(name.split('#').next().unwrap()) => {
                out += &format!("#{number}");
            }
            // "Loft “Loft”" says it twice, and a number without an object says nothing.
            Some(name) if !out.trim_end().ends_with(name.as_str()) => out += &format!("“{name}”"),
            _ => out.truncate(out.trim_end().len()),
        }
        out += rest;
    }
    counted(&out)
}

/// "1 object(s)" and "3 object(s)" as one would say it.
fn counted(message: &str) -> String {
    let mut parts = message.split("(s)");
    let mut out = parts.next().unwrap_or_default().to_owned();
    for part in parts {
        // The last number before it, a few words back at most.
        let number = (out.rsplit(' ').take(5)).find_map(|w| w.parse::<f64>().ok());
        if number != Some(1.0) {
            out.push('s');
        }
        out += part;
    }
    out
}

/// What a step was done with, with the names of its objects as they are now.
pub(crate) fn summary(step: &ParametricFeature, doc: &StudioDoc) -> String {
    let text = with_names(&step.summary_text(), &[doc]);
    let text = text.replace(['“', '”'], "");
    // Objects that are gone leave nothing between the signs.
    let of = |t: &str| {
        let names: Vec<&str> = (t.split('+').map(str::trim))
            .filter(|n| !n.is_empty())
            .collect();
        names.join(" + ")
    };
    match text.split_once(" · ") {
        Some((names, rest)) => {
            let names = of(names);
            if names.is_empty() {
                rest.to_owned()
            } else {
                format!("{names} · {rest}")
            }
        }
        None if step.summary_text().starts_with('#') => of(&text),
        None => text,
    }
}

impl StudioApp {
    /// Refreshes GPU uploads and reconciles selection after a direct `StudioDoc` mutation.
    pub fn sync_doc_changed(&mut self) {
        self.doc_rev = self.doc_rev.wrapping_add(1).max(1);
        self.cached_uploads = Some(build_doc_uploads(
            &self.doc,
            self.cached_uploads.as_deref().map_or(&[], |u| u),
        ));
        self.reconcile_selection();
    }

    /// Deterministically replays the active document's Parametric Feature Tree against the
    /// current `fx` Formula Sheet, refreshes GPU meshes, and updates status toast.
    pub fn rebuild_parametric_features(&mut self) -> (usize, usize) {
        let (ok, err) = self.doc.rebuild_features(&self.eng.formulas);
        self.sync_doc_changed();
        self.set_toast(self.doc.last_message.clone(), err > 0);
        (ok, err)
    }

    pub fn set_toast(&mut self, msg: impl Into<String>, err: bool) {
        self.toast = msg.into();
        self.toast_err = err;
        let ttl = if err { 8 } else { 4 };
        self.toast_until = if self.toast.is_empty() {
            None
        } else {
            Some(Instant::now() + Duration::from_secs(ttl))
        };
    }

    /// Clears expired floating status toasts so the 3D canvas stays unobstructed.
    pub fn clear_expired_toast(&mut self) {
        if let Some(until) = self.toast_until
            && Instant::now() >= until
        {
            self.toast.clear();
            self.toast_err = false;
            self.toast_until = None;
        }
    }

    /// Returns smooth opacity `[0.0..=1.0]` for the active floating status toast (fades in final 0.6s).
    pub fn toast_opacity(&self) -> f32 {
        let Some(until) = self.toast_until else {
            return if self.toast.is_empty() { 0.0 } else { 1.0 };
        };
        let now = Instant::now();
        if now >= until {
            return 0.0;
        }
        let rem = (until - now).as_secs_f32();
        (rem / 0.6).clamp(0.0, 1.0)
    }

    /// Executes any `StudioDoc` command inside a panic-safe snapshot so kernel edge cases never crash the UI.
    pub fn exec_cmd(&mut self, json: &str, reframe: bool) -> bool {
        let mut working = self.doc.clone();
        let outcome = catch_unwind(AssertUnwindSafe(|| working.run(json, &self.eng.formulas)));
        match outcome {
            Ok(Ok(msg)) => {
                let old = std::mem::replace(&mut self.doc, working);
                // What is new belongs to the scene, so that is where to go.
                let new =
                    |b: &crate::document::state::SceneBody| old.bodies.iter().all(|o| o.id != b.id);
                if crate::document::json::json_str(json, "op", "") != "duplicate"
                    && self.doc.bodies.iter().any(new)
                {
                    self.doc.editing = None;
                }
                self.doc_rev = self.doc_rev.wrapping_add(1).max(1);
                self.cached_uploads = Some(build_doc_uploads(
                    &self.doc,
                    self.cached_uploads.as_deref().map_or(&[], |u| u),
                ));
                self.fail_flash = None;
                self.set_toast(with_names(&msg, &[&self.doc, &old]), false);
                self.reconcile_selection();
                if reframe {
                    self.cam.frame_scene(&self.doc, &self.selected_ids);
                }
                true
            }
            Ok(Err(e)) => {
                self.set_toast(with_names(&e, &[&self.doc]), true);
                self.trigger_fail_flash_from_selection();
                false
            }
            Err(_) => {
                self.set_toast("Kernel operation aborted safely (try other values)", true);
                self.trigger_fail_flash_from_selection();
                false
            }
        }
    }

    fn trigger_fail_flash_from_selection(&mut self) {
        let until = Instant::now() + Duration::from_millis(1800);
        if let Some(pe) = &self.picked_edges {
            self.fail_flash = Some(FailFlash {
                body_id: pe.body_id,
                edges: pe.edge_indices.clone(),
                face: None,
                until,
            });
        } else if let Some(pf) = &self.picked_face {
            self.fail_flash = Some(FailFlash {
                body_id: pf.body_id,
                edges: Vec::new(),
                face: Some(pf.face_index),
                until,
            });
        }
    }

    pub fn open_tool(&mut self, tool: CreateTool) {
        self.modal = None;
        self.edge_curves.clear();
        // These depend on what is picked.
        self.params.loft_ends = ["free".into(), "free".into()];
        self.params.sweep_from = ["free".into(), "free".into(), "free".into()];
        self.create_tool = Some(tool);
        self.tool_feature = None;
        // New ones are linked, whatever the step has that was open before.
        self.params.surf.live = true;
        self.params.trim_live = true;
        self.start_placing(tool);
        self.insp_collapsed = false;
        self.params.surf.between = if tool == CreateTool::SurfaceFillet {
            self.faces_to_start_with()
        } else {
            Vec::new()
        };
        self.params.surf.edges = self.edges_to_start_with(tool);
        self.params.surf.edge_side = 0;
        self.params.surf.start_matching(tool);
        self.start_changing_surface(tool);
        if tool.picks_bodies() {
            self.set_select_mode(SelectMode::Body);
            self.select_picked_faces();
            self.select_picked_edges();
        }
    }

    /// Says so if all of these follow other objects, and can only be changed when applied.
    pub(crate) fn refuses_change(&mut self, ids: &[u64]) -> bool {
        let held = !ids.is_empty() && ids.iter().all(|id| self.doc.follows(*id).is_some());
        if held {
            self.set_toast("This is live and follows the surfaces it was made from. Press Apply to change it by hand", true);
        }
        held
    }

    /// Lets the selected objects keep their shape, so that they can be changed by hand.
    pub fn apply_selected(&mut self) {
        for id in self.selected_ids.clone() {
            let last = self
                .doc
                .nodes_of(id)
                .last()
                .map(|n| self.doc.features[n.index].id);
            if let Some(step) = last.filter(|_| self.doc.follows(id).is_some()) {
                self.apply_node(step, id);
            }
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn messages_say_names() {
        let mut app = StudioApp::new_headless();
        app.exec_cmd(r#"{"op":"preset","preset":"empty"}"#, false);
        app.exec_cmd(r#"{"op":"create_box","w":1,"h":1,"d":1}"#, false);
        let id = app.doc.bodies[0].id;
        assert!(app.toast.starts_with("Created Box ("), "{}", app.toast);
        app.exec_cmd(r#"{"op":"create_box","w":1,"h":1,"d":1}"#, false);
        assert!(app.toast.starts_with("Created Box 2 ("), "{}", app.toast);
        assert_eq!(app.doc.bodies[1].name, "Box 2");
        app.exec_cmd(
            &format!(r#"{{"op":"rename","id":{id},"name":"Roof"}}"#),
            false,
        );
        app.exec_cmd(
            &format!(r#"{{"op":"translate","id":{id},"dx":1,"dy":0,"dz":0}}"#),
            false,
        );
        assert!(app.toast.starts_with("Moved “Roof” by"), "{}", app.toast);
        app.exec_cmd(&format!(r#"{{"op":"delete","ids":[{id}]}}"#), false);
        assert_eq!(app.toast, "Deleted “Roof”");
        let said = with_names("Loft #77 through 3 curves", &[&app.doc]);
        assert_eq!(said, "Loft through 3 curves");
        let say = |m: &str| with_names(m, &[]);
        assert_eq!(
            say("Joined 1 object(s), 3 other face(s)"),
            "Joined 1 object, 3 other faces"
        );
        let roof = app.doc.bodies[0].id;
        let split = format!(r#"{{"op":"flip_surface","ids":[{roof}]}}"#);
        app.exec_cmd(&split, false);
        assert_eq!(summary(app.doc.features.last().unwrap(), &app.doc), "Box 2");
    }
}
