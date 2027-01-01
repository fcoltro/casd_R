//! The history of each object.
//!
//! All steps of a file run in one order, but each of them only touches some objects. The nodes of
//! an object are the steps that made or changed it, and those of the objects that went into it.

use std::collections::BTreeSet;

use crate::document::{SceneBody, StudioDoc};
use crate::features::{FeatureRecipe, ParametricFeature};
use crate::workbenches::FormulaSheetState;

/// What a step did to the objects when it last ran.
#[derive(Debug, Clone, Default, PartialEq, Eq)]
pub struct StepEffect {
    /// The numbers it gives to new objects. They stay the same whatever happens to other steps.
    pub ids: Vec<u64>,
    pub made: Vec<u64>,
    pub changed: Vec<u64>,
    pub removed: Vec<u64>,
    /// The curves that went into what it made.
    pub used: Vec<u64>,
}

/// A step in the history of an object.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Node {
    /// Place among all steps.
    pub index: usize,
    /// The object it worked on.
    pub body: u64,
    /// Whether the object did not exist before.
    pub first: bool,
}

fn same_shape(a: &SceneBody, b: &SceneBody) -> bool {
    std::mem::discriminant(&a.kind) == std::mem::discriminant(&b.kind)
        && a.cache.positions == b.cache.positions
        && a.cache.edge_lines == b.cache.edge_lines
        && a.cache.cv_points == b.cache.cv_points
}

impl StepEffect {
    pub fn between(ids: Vec<u64>, before: &[SceneBody], after: &[SceneBody]) -> Self {
        let mut effect = Self { ids, ..Self::default() };
        for b in after {
            match before.iter().find(|a| a.id == b.id) {
                None => effect.made.push(b.id),
                Some(a) if !same_shape(a, b) => effect.changed.push(b.id),
                Some(_) => {}
            }
        }
        effect.removed = before.iter().map(|b| b.id).filter(|id| after.iter().all(|a| a.id != *id)).collect();
        effect
    }
}

/// A step that only holds the shape of an object, however it was made.
pub fn is_fixed_shape(f: &ParametricFeature) -> bool {
    f.op == "apply" && matches!(f.recipe, FeatureRecipe::SnapshotBodies { .. })
}

impl StudioDoc {
    /// The history of an object, oldest first.
    pub fn nodes_of(&self, body: u64) -> Vec<Node> {
        let mut nodes = Vec::new();
        // The object and, further back, those that went into it.
        let mut of = BTreeSet::from([body]);
        for (index, f) in self.features.iter().enumerate().rev() {
            let e = &f.effect;
            // A fixed shape is the same as the one before it.
            let fixed = e.ids.iter().filter(|_| is_fixed_shape(f));
            let made = e.made.iter().chain(&e.changed).chain(fixed).copied().find(|id| of.contains(id));
            let Some(body) = made else { continue };
            let first = e.made.contains(&body);
            nodes.push(Node { index, body, first });
            if is_fixed_shape(f) {
                of.remove(&body);
                continue;
            }
            // Cutting and taking apart go on with the history of the whole.
            if first && matches!(f.op.as_str(), "plane_cut" | "unjoin_body" | "split_curve") {
                of.extend(&e.changed);
            }
            for id in &e.made {
                of.remove(id);
            }
            of.extend(&e.removed);
            if first {
                of.extend(&e.used);
            }
        }
        nodes.reverse();
        nodes
    }

    /// The history of several objects together, oldest first.
    pub fn nodes_of_all(&self, bodies: &[u64]) -> Vec<Node> {
        let mut nodes: Vec<Node> = Vec::new();
        for n in bodies.iter().flat_map(|id| self.nodes_of(*id)) {
            match nodes.iter_mut().find(|m| m.index == n.index) {
                Some(m) => m.first |= n.first,
                None => nodes.push(n),
            }
        }
        nodes.sort_by_key(|n| n.index);
        nodes
    }

    /// Takes a step out of the history and runs the others again.
    pub fn remove_node(&mut self, id: u64, formulas: &FormulaSheetState) -> Result<String, String> {
        let feature = self.features.iter().find(|f| f.id == id).ok_or("This step is no longer in the history")?;
        let name = feature.name.clone();
        let broken = |doc: &Self| doc.features.iter().filter(|f| f.status.is_error()).count();
        let was_broken = usize::from(feature.status.is_error());
        let (errors, bodies) = (broken(self) - was_broken, self.bodies.iter().map(|b| b.id).collect::<Vec<_>>());
        self.delete_feature(id, formulas);
        let gone: Vec<_> = bodies
            .into_iter()
            .filter(|id| self.bodies.iter().all(|b| b.id != *id))
            .map(|id| format!("#{id}"))
            .collect();
        let mut message = format!("Removed {name}");
        if !gone.is_empty() {
            message += &format!(", and with it {}", gone.join(", "));
        }
        let lost = broken(self).saturating_sub(errors);
        if lost > 0 {
            message += &format!(". {lost} later step(s) no longer work, undo brings it back");
        }
        Ok(message)
    }

    /// Keeps the shape that `body` has after the step `id`, without what led to it.
    pub fn apply_node(&mut self, id: u64, body: u64, formulas: &FormulaSheetState) -> Result<String, String> {
        let index = self.features.iter().position(|f| f.id == id).ok_or("This step is no longer in the history")?;
        let mut then = self.without_history();
        then.rollback_limit = Some(index + 1);
        then.rebuild_features(formulas);
        let shape = then.bodies.into_iter().find(|b| b.id == body).ok_or("The object does not exist at this step")?;
        let shape = SceneBody { inside: None, ..shape };
        let name = shape.name.clone();
        self.push_feature_edit_undo("apply", format!("Apply: {name}"));
        let step = self.new_step_id();
        self.features.insert(
            index + 1,
            ParametricFeature {
                id: step,
                name: format!("Fixed shape of {name}"),
                op: "apply".into(),
                effect: StepEffect { ids: vec![body], ..StepEffect::default() },
                ..ParametricFeature::new(FeatureRecipe::SnapshotBodies { bodies: vec![shape] })
            },
        );
        if let Some(limit) = self.rollback_limit.as_mut().filter(|l| **l > index) {
            *limit += 1;
        }
        self.rebuild_features(formulas);
        Ok(format!("{name} keeps its shape and no longer follows the steps before"))
    }

    /// Finds out what the steps of a file from an older version did.
    pub fn trace_old_steps(&mut self, formulas: &FormulaSheetState) {
        let traced = |f: &ParametricFeature| f.effect != StepEffect::default();
        if self.features.is_empty() || self.features.iter().any(traced) {
            return;
        }
        let mut copy = self.without_history();
        copy.rebuild_features(formulas);
        let ids = |doc: &Self| doc.bodies.iter().map(|b| b.id).collect::<BTreeSet<_>>();
        if ids(&copy) == ids(self) {
            for (f, traced) in self.features.iter_mut().zip(copy.features) {
                f.effect = traced.effect;
            }
            for b in &mut self.bodies {
                b.inside = copy.bodies.iter().find(|c| c.id == b.id).and_then(|c| c.inside.clone());
            }
            self.keep_ids_free();
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use kernel_math::DVec3;

    fn run(doc: &mut StudioDoc, json: &str) -> u64 {
        doc.execute_command(json).unwrap_or_else(|e| panic!("{json}: {e}"));
        doc.features.last().unwrap().id
    }

    fn empty() -> StudioDoc {
        let mut doc = StudioDoc::new();
        doc.load_preset("empty").unwrap();
        doc
    }

    fn block(x: f64) -> String {
        format!(r#"{{"op":"create_box","w":2,"d":2,"h":2,"x":{x},"y":0,"z":0}}"#)
    }

    fn ops(doc: &StudioDoc, body: u64) -> Vec<&str> {
        doc.nodes_of(body).iter().map(|n| doc.features[n.index].op.as_str()).collect()
    }

    fn min_x(doc: &StudioDoc, id: u64) -> f64 {
        doc.bodies.iter().find(|b| b.id == id).unwrap_or_else(|| panic!("#{id} is gone")).cache.aabb_min.x
    }

    #[test]
    fn each_object_has_its_own_nodes() {
        let mut doc = empty();
        run(&mut doc, &block(0.0));
        run(&mut doc, &block(10.0));
        let [a, b] = [doc.bodies[0].id, doc.bodies[1].id];
        run(&mut doc, &format!(r#"{{"op":"translate","ids":[{a}],"dx":1}}"#));
        run(&mut doc, &format!(r#"{{"op":"rename","id":{b},"name":"Lid"}}"#));
        run(&mut doc, &format!(r#"{{"op":"scale","ids":[{b}],"sx":2,"sy":1,"sz":1}}"#));
        assert_eq!(ops(&doc, a), ["create_box", "translate"]);
        assert_eq!(ops(&doc, b), ["create_box", "scale"], "a name is no change of shape");
        assert!(doc.nodes_of(a)[0].first && !doc.nodes_of(a)[1].first);
        assert_eq!(doc.nodes_of_all(&[b, a]).iter().map(|n| n.index).collect::<Vec<_>>(), [0, 1, 2, 4]);

        // What goes into an object brings its history along.
        run(&mut doc, &format!(r#"{{"op":"join_bodies","ids":[{a},{b}]}}"#));
        assert_eq!(ops(&doc, a), ["create_box", "create_box", "translate", "scale", "join_bodies"]);
        assert_eq!(doc.nodes_of(a)[1].body, b);
        doc.rebuild_features(&FormulaSheetState::default());
        assert_eq!(ops(&doc, a).len(), 5, "also after running again");

        // Both halves were the same thing before the cut.
        run(&mut doc, &format!(r#"{{"op":"plane_cut","id":{a},"axis":"y","keep":"both"}}"#));
        let half = doc.bodies.last().unwrap().id;
        assert_ne!(half, a);
        assert_eq!(ops(&doc, half), ops(&doc, a));
    }

    #[test]
    fn objects_keep_their_numbers_when_other_steps_go() {
        let fx = FormulaSheetState::default();
        let mut doc = empty();
        let first = run(&mut doc, &block(0.0));
        let second = run(&mut doc, &block(10.0));
        let [a, b] = [doc.bodies[0].id, doc.bodies[1].id];
        run(&mut doc, &format!(r#"{{"op":"translate","ids":[{b}],"dx":5}}"#));
        let color = doc.bodies[1].color;
        let message = doc.remove_node(first, &fx).unwrap();
        assert!(message.contains(&format!("#{a}")), "{message}");
        assert_eq!(doc.bodies.len(), 1);
        assert_eq!(min_x(&doc, b), 14.0);
        assert_eq!(doc.bodies[0].color, color);
        // New ones do not take numbers that are in use.
        run(&mut doc, &block(0.0));
        assert!(doc.bodies[1].id > b);
        // A step that suddenly makes more does not either.
        let source = doc.bodies[1].id;
        let array = run(&mut doc, &format!(r#"{{"op":"array_linear","ids":[{source}],"count":2,"dx":4}}"#));
        run(&mut doc, &block(30.0));
        let last = doc.bodies.last().unwrap().id;
        doc.change_feature(array, &format!(r#"{{"op":"array_linear","ids":[{source}],"count":4,"dx":4}}"#), &fx).unwrap();
        assert_eq!(min_x(&doc, last), 29.0);
        let mut ids: Vec<_> = doc.bodies.iter().map(|b| b.id).collect();
        ids.sort_unstable();
        ids.dedup();
        assert_eq!(ids.len(), doc.bodies.len());
        let message = doc.remove_node(second, &fx).unwrap();
        assert!(message.contains("1 later step(s) no longer work"), "{message}");
        doc.execute_command(r#"{"op":"undo"}"#).unwrap();
        assert_eq!(min_x(&doc, b), 14.0);
    }

    #[test]
    fn an_applied_shape_no_longer_follows() {
        let fx = FormulaSheetState::default();
        let mut doc = empty();
        let made = run(&mut doc, &block(0.0));
        let id = doc.bodies[0].id;
        let moved = run(&mut doc, &format!(r#"{{"op":"translate","ids":[{id}],"dx":5}}"#));
        run(&mut doc, &format!(r#"{{"op":"translate","ids":[{id}],"dx":1}}"#));
        doc.apply_node(moved, id, &fx).unwrap();
        assert_eq!(ops(&doc, id), ["apply", "translate"]);
        assert_eq!((doc.bodies.len(), min_x(&doc, id)), (1, 5.0));
        doc.change_feature(made, &block(50.0), &fx).unwrap();
        assert_eq!(min_x(&doc, id), 5.0);
        doc.remove_node(made, &fx).unwrap();
        assert_eq!((doc.bodies.len(), min_x(&doc, id)), (1, 5.0), "not even if its first step goes");
        doc.execute_command(r#"{"op":"undo"}"#).unwrap();
        // Without the fixed shape it follows again.
        let fixed = doc.features.iter().find(|f| is_fixed_shape(f)).unwrap().id;
        doc.remove_node(fixed, &fx).unwrap();
        assert_eq!(min_x(&doc, id), 55.0);
    }

    #[test]
    fn imported_objects_stay_when_steps_run_again() {
        let mut doc = StudioDoc::new();
        doc.load_preset("surface_tools").unwrap();
        let surface = doc.bodies.iter().find(|b| b.name.starts_with("Corner")).unwrap().id;
        let (_, iges) = doc.export_iges(Some(surface)).unwrap();
        let mut doc = empty();
        doc.import_iges_text("part", &iges).unwrap();
        let id = doc.bodies[0].id;
        run(&mut doc, &format!(r#"{{"op":"translate","ids":[{id}],"dx":3}}"#));
        let before: Vec<_> = doc.bodies.iter().map(|b| (b.id, b.cache.positions.clone())).collect();
        assert!(!before.is_empty());
        doc.rebuild_features(&FormulaSheetState::default());
        assert_eq!(doc.bodies.iter().map(|b| (b.id, b.cache.positions.clone())).collect::<Vec<_>>(), before);

        let mut solid = StudioDoc::new();
        solid.load_preset("empty").unwrap();
        solid.execute_command(r#"{"op":"create_cylinder","r":1,"h":2}"#).unwrap();
        let (_, bytes) = solid.export_aetherb(None).unwrap();
        doc.import_aetherb_bytes("pin", &bytes).unwrap();
        let count = doc.bodies.len();
        doc.rebuild_features(&FormulaSheetState::default());
        assert_eq!(doc.bodies.len(), count);
        assert!((doc.bodies[count - 1].cache.aabb_max - DVec3::new(1.0, 1.0, 2.0)).length() < 1e-3);
    }

    #[test]
    fn nodes_are_saved_and_found_again_in_older_files() {
        use crate::app::StudioApp;
        let mut app = StudioApp::new_headless();
        app.doc.load_preset("empty").unwrap();
        run(&mut app.doc, &block(0.0));
        run(&mut app.doc, &block(10.0));
        let [a, b] = [app.doc.bodies[0].id, app.doc.bodies[1].id];
        run(&mut app.doc, &format!(r#"{{"op":"join_bodies","ids":[{a},{b}]}}"#));
        let steps: Vec<_> = app.doc.features.iter().map(|f| f.effect.clone()).collect();
        let bytes = crate::project_io::encode_project_v4_bytes(
            &app.doc,
            &app.cam,
            &app.named_views,
            &app.eng.formulas.rows,
            Some(&app.eng),
        )
        .unwrap();
        let mut again = StudioApp::new_headless();
        again.load_project_bytes("part", &bytes).unwrap();
        assert_eq!(again.doc.features.iter().map(|f| f.effect.clone()).collect::<Vec<_>>(), steps);
        // A new object does not get the number of the one that was joined.
        run(&mut again.doc, &block(20.0));
        assert!(again.doc.bodies.last().unwrap().id > b);
        // Older files do not say what the steps did.
        for f in &mut app.doc.features {
            f.effect = StepEffect::default();
        }
        app.doc.trace_old_steps(&app.eng.formulas);
        assert_eq!(app.doc.features.iter().map(|f| f.effect.clone()).collect::<Vec<_>>(), steps);
    }
}
