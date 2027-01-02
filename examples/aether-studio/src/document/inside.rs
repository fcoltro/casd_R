//! Curves inside objects, and editing an object on its own.
//!
//! A curve that a surface is made from goes into that object. It is no longer part of the
//! scene, and moves and disappears with the object. Editing the object shows its curves again.
//! What changes them there is put into the history before the step that used them, so that the
//! object follows.

use std::collections::BTreeSet;

use kernel_math::{DVec3, DVec4};

use crate::document::features::{FeatureRecipe, ParametricFeature};
use crate::document::json::{json_str, json_u64, json_u64_array};
use crate::document::nodes::StepEffect;
use crate::document::state::{SceneBody, StudioDoc};
use crate::objects::kind::BodyKind;
use crate::parameters::sheet::FormulaSheetState;

/// Where a curve inside of objects belongs.
#[derive(Debug, Clone, PartialEq)]
pub struct Inside {
    /// The objects made from it. It moves with the first one.
    pub owners: Vec<u64>,
    /// Where the origin and the ends of the axes went since it became part of the object.
    pub frame: [DVec3; 4],
}

const AT_REST: [DVec3; 4] = [DVec3::ZERO, DVec3::X, DVec3::Y, DVec3::Z];

impl Inside {
    fn linear(&self) -> [DVec3; 3] {
        [1, 2, 3].map(|k| self.frame[k] - self.frame[0])
    }

    fn is_at_rest(&self) -> bool {
        self.only_moved() && self.frame[0].length() < 1e-12
    }

    fn only_moved(&self) -> bool {
        self.linear()
            .iter()
            .zip(&AT_REST[1..])
            .all(|(a, b)| (*a - *b).length() < 1e-12)
    }

    /// The point that is now at `p`, when the curve became part of the object.
    fn back(&self, p: DVec3) -> Option<DVec3> {
        let ([x, y, z], p) = (self.linear(), p - self.frame[0]);
        let det = x.dot(y.cross(z));
        (det.abs() > 1e-12)
            .then(|| DVec3::new(p.dot(y.cross(z)), x.dot(p.cross(z)), x.dot(y.cross(p))) / det)
    }

    /// A curve of today where it was when it became part of the object.
    fn curve_back(&self, kind: &BodyKind) -> Option<BodyKind> {
        let BodyKind::Curve3D { curve, closed } = kind else {
            return None;
        };
        let mut curve = curve.clone();
        for h in curve.control_points_hom_mut() {
            let p = self.back(DVec3::new(h.x, h.y, h.z) / h.w)? * h.w;
            *h = DVec4::new(p.x, p.y, p.z, h.w);
        }
        Some(BodyKind::Curve3D {
            curve,
            closed: *closed,
        })
    }
}

pub fn is_curve(b: &SceneBody) -> bool {
    matches!(b.kind, BodyKind::Curve3D { .. })
}

impl SceneBody {
    /// Whether it is an object of its own, and shown.
    pub fn in_scene(&self) -> bool {
        self.visible && self.inside.is_none()
    }

    pub fn is_inside(&self, object: u64) -> bool {
        self.inside
            .as_ref()
            .is_some_and(|i| i.owners.contains(&object))
    }

    /// Takes a curve inside of an object along with it.
    pub(crate) fn carry(&mut self, to: impl Fn(DVec3) -> DVec3) {
        if let Some(inside) = &mut self.inside {
            inside.frame = inside.frame.map(to);
        }
    }
}

/// The bodies named in a command.
pub(crate) fn bodies_in(json: &str) -> Vec<u64> {
    let mut ids = Vec::new();
    for key in [
        "id",
        "target_id",
        "slave_id",
        "tool_id",
        "curve_id",
        "path_id",
        "profile_id",
    ] {
        ids.extend(Some(json_u64(json, key, 0)).filter(|id| *id > 0));
    }
    ids.extend(json_u64_array(json, "ids"));
    ids
}

impl StudioDoc {
    pub(crate) fn body(&self, id: u64) -> Option<&SceneBody> {
        self.bodies.iter().find(|b| b.id == id)
    }

    /// Whether the body is on the screen.
    pub fn shown(&self, b: &SceneBody) -> bool {
        b.visible && (b.inside.is_none() || self.editing.is_some_and(|e| b.is_inside(e)))
    }

    /// Whether the body belongs to what is edited now.
    pub fn in_edit(&self, b: &SceneBody) -> bool {
        self.editing.is_none_or(|e| b.id == e || b.is_inside(e))
    }

    pub fn pickable(&self, b: &SceneBody) -> bool {
        self.shown(b) && !b.locked && self.in_edit(b)
    }

    /// How many objects there are, without the curves inside them.
    pub(crate) fn object_count(&self) -> usize {
        self.bodies.iter().filter(|b| b.inside.is_none()).count()
    }

    /// These objects with the curves inside that move with them.
    pub(crate) fn with_inside(&self, mut indices: Vec<usize>) -> Vec<usize> {
        indices.retain(|i| !self.held.contains(&self.bodies[*i].id));
        let ids: Vec<u64> = indices.iter().map(|i| self.bodies[*i].id).collect();
        for (i, b) in self.bodies.iter().enumerate() {
            let owner = b.inside.as_ref().and_then(|inside| inside.owners.first());
            if owner.is_some_and(|o| ids.contains(o)) && !indices.contains(&i) {
                indices.push(i);
            }
        }
        indices
    }

    /// Takes an object out of the curves inside; those that are in no other one disappear.
    pub(crate) fn drop_inside(&mut self, object: u64) {
        self.bodies.retain_mut(|b| {
            let Some(inside) = &mut b.inside else {
                return true;
            };
            inside.owners.retain(|o| *o != object);
            !inside.owners.is_empty()
        });
    }

    /// Puts the curves that a command has used into what it has made, and keeps those of objects
    /// that became another one. `before` has the bodies before the command.
    pub(crate) fn settle_inside(&mut self, json: &str, before: &BTreeSet<u64>) {
        let op = json_str(json, "op", "");
        if matches!(op.as_str(), "undo" | "redo" | "preset") {
            return;
        }
        let named = bodies_in(json);
        let now: BTreeSet<u64> = self.bodies.iter().map(|b| b.id).collect();
        let made_of_faces = |b: &&SceneBody| !is_curve(b);
        let made: Vec<u64> = self
            .bodies
            .iter()
            .filter(made_of_faces)
            .map(|b| b.id)
            .filter(|id| !before.contains(id))
            .collect();
        let copies = matches!(
            op.as_str(),
            "duplicate" | "mirror" | "array_linear" | "array_radial" | "array_curve"
        );
        if !made.is_empty() && !copies {
            for b in &mut self.bodies {
                if is_curve(b) && named.contains(&b.id) && before.contains(&b.id) {
                    let inside = b.inside.get_or_insert(Inside {
                        owners: Vec::new(),
                        frame: AT_REST,
                    });
                    inside.owners.extend(&made);
                    b.group = None;
                    self.absorbed.push(b.id);
                }
            }
        }
        let gone: Vec<u64> = before.difference(&now).copied().collect();
        if gone.is_empty() {
            return;
        }
        let next = match op.as_str() {
            "delete" => Vec::new(),
            _ if !made.is_empty() => made,
            _ => self
                .bodies
                .iter()
                .filter(made_of_faces)
                .map(|b| b.id)
                .filter(|id| named.contains(id))
                .collect(),
        };
        for b in &mut self.bodies {
            if let Some(inside) = b
                .inside
                .as_mut()
                .filter(|i| i.owners.iter().any(|o| gone.contains(o)))
            {
                inside.owners.retain(|o| !gone.contains(o));
                for id in &next {
                    if !inside.owners.contains(id) {
                        inside.owners.push(*id);
                    }
                }
            }
        }
        self.bodies
            .retain(|b| b.inside.as_ref().is_none_or(|i| !i.owners.is_empty()));
    }

    /// Runs a command in the scene or in the object that is edited.
    pub fn run(&mut self, json: &str, formulas: &FormulaSheetState) -> Result<String, String> {
        let named = bodies_in(json);
        let curves: Vec<u64> = match self.editing {
            Some(_) => named
                .iter()
                .copied()
                .filter(|id| self.body(*id).is_some_and(|b| b.inside.is_some()))
                .collect(),
            None => Vec::new(),
        };
        if curves.is_empty() {
            return self.run_linked(json, formulas);
        }
        let mut trial = self.with_only(&named);
        let before = trial.bodies.clone();
        let message = trial.execute_command(json)?;
        let effect = StepEffect::between(Vec::new(), &before, &trial.bodies);
        let same = effect.changed.is_empty() && effect.removed.is_empty();
        if !effect.made.is_empty() && !same {
            return Err("Take the curve out of the object to do this".into());
        }
        if same {
            return self.execute_command(json);
        }
        if !effect.removed.is_empty() {
            return Err("The object is made from this curve and needs it".into());
        }
        if effect.changed.iter().any(|id| !curves.contains(id)) {
            return Err("Change the object and the curves inside one after the other".into());
        }
        self.change_inside(json, &effect.changed, &trial, formulas)?;
        Ok(message)
    }

    /// Changes curves before the step that made an object from them. `after` has the curves as
    /// they should be.
    fn change_inside(
        &mut self,
        json: &str,
        curves: &[u64],
        after: &Self,
        formulas: &FormulaSheetState,
    ) -> Result<(), String> {
        let used = |id: &u64| {
            self.features
                .iter()
                .position(|f| f.effect.used.contains(id))
        };
        let steps: Vec<usize> = curves.iter().filter_map(used).collect();
        let Some(&at) = steps.iter().min().filter(|_| steps.len() == curves.len()) else {
            return Err("How the object was made from this curve is not known any more".into());
        };
        let mut then = self.without_history();
        then.editing = None;
        then.rollback_limit = Some(at);
        then.rebuild_features(formulas);
        if curves.iter().any(|id| then.body(*id).is_none()) {
            return Err(
                "These curves were made at different times, change them one after the other".into(),
            );
        }
        let op = json_str(json, "op", "");
        let places: Vec<(u64, Inside)> = curves
            .iter()
            .filter_map(|id| Some((*id, self.body(*id)?.inside.clone()?)))
            .collect();
        let same_command = places.iter().all(|(_, i)| {
            i.is_at_rest() || (i.only_moved() && matches!(op.as_str(), "translate" | "move_cv"))
        });
        let mut added: Vec<ParametricFeature> = if same_command {
            then.execute_command(json)?;
            then.features.split_off(at.min(then.features.len()))
        } else {
            let fixed = |(id, inside): &(u64, Inside)| {
                let kind = inside.curve_back(&after.body(*id)?.kind)?;
                let label = after.last_message.clone();
                Some(ParametricFeature {
                    name: label.clone(),
                    op: op.clone(),
                    ..ParametricFeature::new(FeatureRecipe::ReplaceBodySnapshot {
                        body_id: *id,
                        kind: Box::new(kind),
                        label,
                    })
                })
            };
            places
                .iter()
                .map(fixed)
                .collect::<Option<_>>()
                .ok_or("The object was squeezed flat after it was made")?
        };
        if added.is_empty() {
            return Err("This cannot be done inside an object".into());
        }
        for f in &mut added {
            f.id = self.new_step_id();
        }
        let broken = |doc: &Self| -> Vec<u64> {
            doc.features
                .iter()
                .filter(|f| f.status.is_error())
                .map(|f| f.id)
                .collect()
        };
        let before = broken(self);
        self.push_feature_edit_undo(&op, after.last_message.clone());
        let count = added.len();
        if let Some(limit) = self.rollback_limit.as_mut().filter(|l| **l >= at) {
            *limit += count;
        }
        self.features.splice(at..at, added);
        self.rebuild_features(formulas);
        let lost = self
            .features
            .iter()
            .find(|f| f.status.is_error() && !before.contains(&f.id));
        if let Some(why) = lost.map(|f| f.status.label().to_owned()) {
            self.take_back();
            return Err(format!("The object cannot follow: {why}"));
        }
        Ok(())
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn run(doc: &mut StudioDoc, json: &str) -> String {
        doc.run(json, &FormulaSheetState::default())
            .unwrap_or_else(|e| panic!("{json}: {e}"))
    }

    /// An arc pulled up into a sheet: the document, the curve and the sheet.
    fn sheet() -> (StudioDoc, u64, u64) {
        let mut doc = StudioDoc::new();
        doc.load_preset("empty").unwrap();
        run(
            &mut doc,
            r#"{"op":"create_curve","points":[0,0,1,1,2,0,3,1],"closed":false}"#,
        );
        let curve = doc.bodies[0].id;
        run(
            &mut doc,
            &format!(r#"{{"op":"extrude_curve","id":{curve},"depth":2}}"#),
        );
        let sheet = doc.bodies[1].id;
        (doc, curve, sheet)
    }

    fn get(doc: &StudioDoc, id: u64) -> &SceneBody {
        doc.body(id).unwrap_or_else(|| panic!("#{id} is gone"))
    }

    fn move_point(curve: u64, d: [f64; 3]) -> String {
        format!(
            r#"{{"op":"move_cv","id":{curve},"cv_index":0,"dx":{},"dy":{},"dz":{}}}"#,
            d[0], d[1], d[2]
        )
    }

    fn ops(doc: &StudioDoc) -> Vec<&str> {
        doc.features.iter().map(|f| f.op.as_str()).collect()
    }

    /// Whether the curve still runs along the sheet.
    fn fits(doc: &StudioDoc, curve: u64, sheet: u64) -> bool {
        let start = get(doc, curve).cache.edge_lines[0][0];
        get(doc, sheet)
            .cache
            .positions
            .iter()
            .any(|p| (*p - start).length() < 1e-6)
    }

    #[test]
    fn a_used_curve_goes_into_the_object() {
        let (mut doc, curve, sheet) = sheet();
        assert!(get(&doc, curve).is_inside(sheet));
        assert!(!doc.shown(get(&doc, curve)) && doc.shown(get(&doc, sheet)));
        let nodes: Vec<_> = doc.nodes_of(sheet).iter().map(|n| n.index).collect();
        assert_eq!(nodes, [0, 1], "the curve is part of the object's history");
        doc.editing = Some(sheet);
        assert!(doc.pickable(get(&doc, curve)) && doc.pickable(get(&doc, sheet)));
        run(&mut doc, &format!(r#"{{"op":"delete","ids":[{sheet}]}}"#));
        assert!(doc.bodies.is_empty(), "the curve goes with the object");
        doc.execute_command(r#"{"op":"undo"}"#).unwrap();
        assert!(get(&doc, curve).is_inside(sheet));
    }

    #[test]
    fn the_object_follows_its_curve() {
        let (mut doc, curve, sheet) = sheet();
        run(
            &mut doc,
            &format!(r#"{{"op":"translate","ids":[{sheet}],"dx":5}}"#),
        );
        assert!(fits(&doc, curve, sheet), "the curve moves with the object");
        doc.editing = Some(sheet);
        let min = get(&doc, sheet).cache.aabb_min;
        run(&mut doc, &move_point(curve, [-1.0, 0.0, 0.0]));
        assert_eq!(
            ops(&doc),
            ["create_curve", "move_cv", "extrude_curve", "translate"]
        );
        // The first point of the curve is the lowest one in x now.
        let start = get(&doc, curve).cache.cv_points[0];
        assert!(
            (get(&doc, sheet).cache.aabb_min.x - start.x).abs() < 1e-6 && start.x < min.x - 0.5
        );
        assert!(fits(&doc, curve, sheet));
        doc.execute_command(r#"{"op":"undo"}"#).unwrap();
        assert!((get(&doc, sheet).cache.aabb_min.x - min.x).abs() < 1e-9);
        // The direction stays when the curve leaves its plane, also in a reopened step.
        run(&mut doc, &move_point(curve, [0.0, 0.0, 1.5]));
        let step = doc.features[2].id;
        let deeper = format!(r#"{{"op":"extrude_curve","id":{curve},"depth":3}}"#);
        doc.change_feature(step, &deeper, &FormulaSheetState::default())
            .unwrap();
        let tops = get(&doc, curve)
            .cache
            .edge_lines
            .iter()
            .map(|e| e[0] + DVec3::new(0.0, 0.0, 3.0));
        let corner = tops.into_iter().next().unwrap();
        assert!(
            get(&doc, sheet)
                .cache
                .positions
                .iter()
                .any(|p| (*p - corner).length() < 1e-6)
        );
    }

    #[test]
    fn curves_follow_the_cursor_in_turned_and_stretched_objects() {
        let (mut doc, curve, sheet) = sheet();
        run(
            &mut doc,
            &format!(r#"{{"op":"rotate","ids":[{sheet}],"axis":"z","deg":90}}"#),
        );
        run(
            &mut doc,
            &format!(r#"{{"op":"scale","ids":[{sheet}],"sx":2,"sy":1,"sz":1}}"#),
        );
        assert!(fits(&doc, curve, sheet));
        doc.editing = Some(sheet);
        // Away from the middle, which scaling and turning go around, nothing else may move.
        let point = |doc: &StudioDoc, k: usize| get(doc, curve).cache.cv_points[k];
        let was = [point(&doc, 0), point(&doc, 1)];
        run(&mut doc, &move_point(curve, [0.0, 0.0, 0.5]));
        let d = [point(&doc, 0) - was[0], point(&doc, 1) - was[1]];
        assert!(
            (d[0] - d[1] - DVec3::new(0.0, 0.0, 0.5)).length() < 1e-6,
            "{d:?}"
        );
        assert!(fits(&doc, curve, sheet));
    }

    #[test]
    fn a_shared_curve_changes_both_objects() {
        let (mut doc, curve, a) = sheet();
        doc.editing = Some(a);
        run(
            &mut doc,
            &format!(r#"{{"op":"pipe","curve_id":{curve},"id":{curve},"radius":0.2}}"#),
        );
        let b = doc.bodies.last().unwrap().id;
        assert_eq!(get(&doc, curve).inside.as_ref().unwrap().owners, [a, b]);
        let low = [a, b].map(|id| get(&doc, id).cache.aabb_min.x);
        run(&mut doc, &move_point(curve, [-1.0, 0.0, 0.0]));
        for (id, low) in [a, b].into_iter().zip(low) {
            assert!(get(&doc, id).cache.aabb_min.x < low - 0.5);
        }
        run(&mut doc, &format!(r#"{{"op":"delete","ids":[{a}]}}"#));
        assert!(
            get(&doc, curve).is_inside(b),
            "the other object still needs it"
        );
    }

    #[test]
    fn what_the_object_cannot_follow_is_refused() {
        let (mut doc, curve, sheet) = sheet();
        doc.editing = Some(sheet);
        let formulas = FormulaSheetState::default();
        assert!(
            doc.run(&format!(r#"{{"op":"delete","ids":[{curve}]}}"#), &formulas)
                .is_err()
        );
        let both = format!(r#"{{"op":"translate","ids":[{curve},{sheet}],"dx":1}}"#);
        assert!(doc.run(&both, &formulas).is_err());
        // A copy is an object of the scene.
        run(
            &mut doc,
            &format!(r#"{{"op":"duplicate","ids":[{curve}],"dx":0}}"#),
        );
        assert!(doc.bodies.last().unwrap().in_scene());
    }

    #[test]
    fn an_applied_object_keeps_no_curves() {
        let (mut doc, curve, sheet) = sheet();
        let step = doc.features[1].id;
        doc.apply_node(step, sheet, &FormulaSheetState::default())
            .unwrap();
        assert!(doc.body(curve).is_none() && doc.body(sheet).is_some());
    }

    #[test]
    fn curves_inside_are_saved() {
        let (doc, curve, sheet) = sheet();
        let mut app = crate::app::state::StudioApp::new_headless();
        app.doc = doc;
        run(
            &mut app.doc,
            &format!(r#"{{"op":"translate","ids":[{sheet}],"dx":5}}"#),
        );
        let bytes =
            crate::io::project::encode_project(&app.doc, &app.cam, &app.named_views, &app.eng);
        let mut again = crate::app::state::StudioApp::new_headless();
        again.load_project_bytes("sheet", &bytes).unwrap();
        assert_eq!(get(&again.doc, curve).inside, get(&app.doc, curve).inside);
        again.doc.editing = Some(sheet);
        run(&mut again.doc, &move_point(curve, [-1.0, 0.0, 0.0]));
        assert!(fits(&again.doc, curve, sheet));
    }
}
