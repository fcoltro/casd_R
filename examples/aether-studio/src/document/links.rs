//! Links between separate objects.
//!
//! A blend between two surfaces follows them: when one of them is moved or reshaped later, the
//! blend is made again from its new shape. The step of the change stays where it is in the
//! history. Once it has run, the steps since the blend run again on the side, with the surfaces
//! as they are going to be, and the linked objects are taken over from there. Trimming a surface
//! is no change of its shape.

use std::collections::{BTreeMap, BTreeSet};

use kernel_math::DVec3;

use crate::document::features::{FeatureRecipe, FeatureStatus, ParametricFeature};
use crate::document::inside::bodies_in;
use crate::document::json::{
    json_bool, json_f64, json_find_val, json_str, json_u64, json_usize_array, target_ids_from_json,
};
use crate::document::nodes::is_fixed_shape;
use crate::document::state::{SceneBody, StudioDoc};
use crate::objects::kind::BodyKind;
use crate::parameters::sheet::FormulaSheetState;
use crate::surfaces::tools::OPS;

/// A step whose result follows the objects it was made from.
#[derive(Debug, Clone)]
struct Link {
    sources: Vec<u64>,
    made: Vec<u64>,
    /// Curves that became part of the result.
    used: Vec<u64>,
    /// The first step it does not follow any more.
    end: usize,
}

/// The bodies as they were before a linked step, for running it again.
pub(crate) type Before = BTreeMap<usize, Vec<SceneBody>>;

/// The bodies whose shape a command changes without cutting them; empty for other commands.
fn reshaped(json: &str) -> Vec<u64> {
    match json_str(json, "op", "").as_str() {
        "translate" | "rotate" | "scale" => target_ids_from_json(json),
        "move_cv" | "fair_class_a" | "align_class_a" | "elevate_class_a" | "promote_to_class_a" => {
            vec![json_u64(json, "id", 0)]
        }
        "match_class_a_pair" => vec![json_u64(json, "slave_id", 0)],
        _ => Vec::new(),
    }
}

/// The command that takes `json` back, if there is one.
fn undone(json: &str, id: u64) -> Option<String> {
    let get = |key: &str| json_f64(json, key, 0.0);
    let op = json_str(json, "op", "");
    Some(match op.as_str() {
        "translate" => format!(
            r#"{{"op":"translate","id":{id},"dx":{:?},"dy":{:?},"dz":{:?}}}"#,
            -get("dx"),
            -get("dy"),
            -get("dz")
        ),
        "move_cv" => {
            let cvs = json_usize_array(json, "cv_indices");
            format!(
                r#"{{"op":"move_cv","id":{id},"cv_index":{},"cv_indices":{cvs:?},"dx":{:?},"dy":{:?},"dz":{:?}}}"#,
                json_u64(json, "cv_index", 0),
                -get("dx"),
                -get("dy"),
                -get("dz")
            )
        }
        "rotate" => format!(
            r#"{{"op":"rotate","id":{id},"axis":"{}","deg":{:?},"px":{:?},"py":{:?},"pz":{:?}}}"#,
            json_str(json, "axis", "z"),
            -json_f64(json, "deg", 90.0),
            get("px"),
            get("py"),
            get("pz")
        ),
        "scale" => {
            let [x, y, z] =
                ["sx", "sy", "sz"].map(|k| 1.0 / json_f64(json, k, 1.0).clamp(0.05, 20.0));
            format!(
                r#"{{"op":"scale","id":{id},"sx":{x:?},"sy":{y:?},"sz":{z:?},"px":{:?},"py":{:?},"pz":{:?}}}"#,
                get("px"),
                get("py"),
                get("pz")
            )
        }
        _ => return None,
    })
}

/// `json` for only one of its bodies.
fn for_one(json: &str, id: u64) -> String {
    match undone(json, id) {
        // Twice back is forward.
        Some(back) => undone(&back, id).unwrap_or(back),
        None => json.to_owned(),
    }
}

/// Whether a step has given the body other surfaces, and not only left it as it was.
fn recut(before: &BodyKind, after: &BodyKind) -> bool {
    before.faces() != after.faces()
}

impl StudioDoc {
    pub(crate) fn is_link(&self, at: usize) -> bool {
        self.link(at).is_some()
    }

    fn steps_in_use(&self) -> usize {
        self.rollback_limit
            .unwrap_or(self.features.len())
            .min(self.features.len())
    }

    /// What the step `at` links, if it is such a step.
    fn link(&self, at: usize) -> Option<Link> {
        let f = &self.features[at];
        let FeatureRecipe::Command(json) = &f.recipe else {
            return None;
        };
        if f.suppressed || !OPS.contains(&f.op.as_str()) {
            return None;
        }
        // One that was switched off keeps what it had followed until then.
        let until = json_u64(json, "until", 0);
        let mut end = match (json_bool(json, "live", false), until) {
            (true, _) => usize::MAX,
            (false, 0) => return None,
            _ => self.features.iter().rposition(|f| f.id <= until)? + 1,
        };
        let used = f.effect.used.clone();
        let mut sources = bodies_in(json);
        sources.sort_unstable();
        sources.dedup();
        sources.retain(|id| !used.contains(id));
        if sources.is_empty() {
            return None;
        }
        let made = f.effect.made.clone();
        // It ends where its objects become a single one, or where the result is applied.
        let closes = |f: &ParametricFeature| {
            if f.suppressed {
                return false;
            }
            if is_fixed_shape(f) {
                return f.effect.ids.iter().any(|id| made.contains(id));
            }
            matches!(f.op.as_str(), "join_bodies" | "join_curves")
                && f.recipe.command().is_some_and(|json| {
                    let named: BTreeSet<u64> = bodies_in(json).into_iter().collect();
                    named
                        .iter()
                        .filter(|id| sources.contains(id) || made.contains(id))
                        .count()
                        > 1
                })
        };
        if let Some(k) = self.features[at + 1..].iter().position(closes) {
            end = end.min(at + 1 + k);
        }
        Some(Link {
            sources,
            made,
            used,
            end,
        })
    }

    /// The links that hold at the step `at`, with the places of their steps.
    fn links_at(&self, at: usize) -> Vec<(usize, Link)> {
        (0..at.min(self.steps_in_use()))
            .filter_map(|i| Some((i, self.link(i)?)))
            .filter(|(_, l)| l.end > at)
            .collect()
    }

    /// The objects that follow others at the step `at`, and cannot be moved on their own.
    fn held_at(&self, at: usize) -> Vec<u64> {
        self.links_at(at)
            .into_iter()
            .flat_map(|(_, l)| l.made)
            .collect()
    }

    /// The objects that follow others now. Their control points are not for the user to move.
    pub fn followers(&self) -> Vec<u64> {
        self.held_at(self.steps_in_use())
    }

    /// The name of the step that an object follows, if it does.
    pub fn follows(&self, body: u64) -> Option<&str> {
        let links = self.links_at(self.steps_in_use());
        let (at, _) = links.iter().find(|(_, l)| l.made.contains(&body))?;
        Some(&self.features[*at].name)
    }

    /// Whether other objects follow one of these.
    pub fn leads(&self, bodies: &[u64]) -> bool {
        self.links_at(self.steps_in_use())
            .iter()
            .any(|(_, l)| l.sources.iter().any(|id| bodies.contains(id)))
    }

    /// Refuses to change only objects that follow others.
    fn refuse_held(&self, ids: &[u64], held: &[u64]) -> Result<(), String> {
        let Some(id) = ids
            .first()
            .filter(|_| ids.iter().all(|id| held.contains(id)))
        else {
            return Ok(());
        };
        let name = self
            .bodies
            .iter()
            .find(|b| b.id == *id)
            .map_or("This object", |b| b.name.as_str());
        Err(format!(
            "{name} follows the surfaces it was made from. Apply it to change it by hand"
        ))
    }

    /// Runs a command in the scene, and lets linked objects follow.
    pub(crate) fn run_linked(
        &mut self,
        json: &str,
        formulas: &FormulaSheetState,
    ) -> Result<String, String> {
        let ids = reshaped(json);
        let held = if ids.is_empty() {
            Vec::new()
        } else {
            self.held_at(self.steps_in_use())
        };
        self.refuse_held(&ids, &held)?;
        if !self.leads(&ids) && !ids.iter().any(|id| held.contains(id)) {
            return self.execute_command(json);
        }
        let broken = |doc: &Self| -> BTreeSet<u64> {
            doc.features
                .iter()
                .filter(|f| f.status.is_error())
                .map(|f| f.id)
                .collect()
        };
        let before = broken(self);
        let mut message = self.execute_command(&self.with_pivot(json, &ids))?;
        self.rebuild_features(formulas);
        let at = self.steps_in_use();
        let following: Vec<&str> = self
            .links_at(at)
            .iter()
            .filter(|(_, l)| l.sources.iter().any(|id| ids.contains(id)))
            .map(|(i, _)| &self.features[*i])
            .filter(|f| !f.status.is_error())
            .filter_map(|f| f.effect.made.first())
            .filter_map(|id| self.bodies.iter().find(|b| b.id == *id))
            .map(|b| b.name.as_str())
            .collect();
        if !following.is_empty() {
            message += &format!(" · {} followed", following.join(", "));
        }
        if let Some(f) = self
            .features
            .iter()
            .find(|f| f.status.is_error() && !before.contains(&f.id))
        {
            let why = f.status.error_msg().unwrap_or("it no longer fits");
            message +=
                &format!(" · A step cannot follow and is left out until it fits again: {why}");
        }
        Ok(message)
    }

    /// Turning and scaling around a fixed point, as the middle of an object moves when it changes.
    fn with_pivot(&self, json: &str, ids: &[u64]) -> String {
        if !matches!(json_str(json, "op", "").as_str(), "rotate" | "scale")
            || json_find_val(json, "px").is_some()
        {
            return json.to_owned();
        }
        let of: Vec<_> = ids
            .iter()
            .filter_map(|id| self.bodies.iter().find(|b| b.id == *id))
            .collect();
        let sum = of.iter().fold(DVec3::ZERO, |s, b| {
            s + (b.cache.aabb_min + b.cache.aabb_max) * 0.5
        });
        let p = sum / of.len().max(1) as f64;
        let rest = json.trim_end().strip_suffix('}').unwrap_or(json);
        format!(r#"{rest},"px":{:?},"py":{:?},"pz":{:?}}}"#, p.x, p.y, p.z)
    }

    /// What happens to the sources of the linked step `at` before the step `until`.
    fn later_shapes(
        &self,
        at: usize,
        until: usize,
        formulas: &FormulaSheetState,
    ) -> Vec<(u64, String)> {
        let Some(link) = self.link(at) else {
            return Vec::new();
        };
        let first = &self.features[at];
        let mut out = Vec::new();
        for k in at + 1..until.min(link.end) {
            let f = &self.features[k];
            if f.suppressed {
                continue;
            }
            let Some(json) = command_of(f, formulas) else {
                continue;
            };
            let op = json_str(&json, "op", "");
            let ids = reshaped(&json);
            if !ids.iter().any(|id| link.sources.contains(id)) {
                continue;
            }
            // Without a fixed pivot it is not known where it goes.
            if matches!(op.as_str(), "rotate" | "scale") && json_find_val(&json, "px").is_none() {
                break;
            }
            let held = self.held_at(k);
            for id in ids
                .into_iter()
                .filter(|id| link.sources.contains(id) && !held.contains(id))
            {
                let cut = first.effect.changed.contains(&id);
                let whole = matches!(op.as_str(), "translate" | "rotate" | "scale");
                let points =
                    op == "move_cv" && first.op != "corner_blend" && self.face_count(id) <= 1;
                // A surface that the step cuts into another one has other control points then.
                if !cut || whole || points {
                    let json = for_one(&json, id);
                    if bodies_in(&json).iter().all(|id| self.find_idx(*id).is_ok()) {
                        out.push((id, json));
                    }
                }
            }
        }
        out
    }

    fn face_count(&self, id: u64) -> usize {
        let body = self.bodies.iter().find(|b| b.id == id);
        body.map_or(0, |b| b.kind.faces().len())
    }

    /// Runs the step `at`. A linked one takes its sources as they are before the step `until`.
    pub(crate) fn replay_linked(
        &mut self,
        at: usize,
        recipe: &FeatureRecipe,
        until: usize,
        formulas: &FormulaSheetState,
    ) -> Result<(), String> {
        let later = self.later_shapes(at, until, formulas);
        if later.is_empty() {
            self.held = Vec::new();
            if let Some(ids) = recipe.command().map(reshaped).filter(|ids| !ids.is_empty()) {
                let held = self.held_at(at);
                self.refuse_held(&ids, &held)?;
                self.held = held;
            }
            let done = self.replay_single_recipe(recipe);
            self.held = Vec::new();
            return done;
        }
        // Only the surfaces themselves: the curves inside take no part.
        let only = |doc: &mut Self, json: &str, id: u64| -> Result<(), String> {
            let mut side = doc.with_only(&bodies_in(json));
            side.replaying = true;
            side.execute_command_inner(json)?;
            let kind = side
                .bodies
                .into_iter()
                .find(|b| b.id == id)
                .ok_or("The object is gone")?
                .kind;
            let i = doc.find_idx(id)?;
            doc.bodies[i].kind = kind;
            Ok(())
        };
        let ids: BTreeSet<u64> = later.iter().map(|(id, _)| *id).collect();
        let of = |doc: &Self| -> Vec<SceneBody> {
            doc.bodies
                .iter()
                .filter(|b| ids.contains(&b.id))
                .cloned()
                .collect()
        };
        let old = of(self);
        for (id, json) in &later {
            only(self, json, *id)?;
        }
        let moved = of(self);
        self.replay_single_recipe(recipe)?;
        for (old, moved) in old.into_iter().zip(moved) {
            let id = old.id;
            let Ok(i) = self.find_idx(id) else { continue };
            if !recut(&moved.kind, &self.bodies[i].kind) {
                self.bodies[i].kind = old.kind;
                self.bodies[i].cache = old.cache;
                continue;
            }
            for (_, json) in later.iter().rev().filter(|(of, _)| *of == id) {
                let back =
                    undone(json, id).ok_or("A later change of this surface cannot be followed")?;
                only(self, &back, id)?;
            }
            let i = self.find_idx(id)?;
            self.bodies[i].cache =
                crate::objects::display::build_display_cache(&self.bodies[i].kind);
        }
        Ok(())
    }

    /// The first step that has to run again after the step `at` has changed something.
    pub(crate) fn outdated_by(&self, at: usize, formulas: &FormulaSheetState) -> Option<usize> {
        let ids = reshaped(&command_of(&self.features[at], formulas)?);
        if ids.is_empty() {
            return None;
        }
        let held = self.held_at(at);
        let moved = |l: &Link| {
            l.sources
                .iter()
                .any(|id| ids.contains(id) && !held.contains(id))
        };
        self.links_at(at)
            .iter()
            .find(|(_, l)| moved(l))
            .map(|(i, _)| *i)
    }

    /// Whether the step is one that waits for linked objects to have followed.
    pub(crate) fn needs_followers(&self, at: usize, formulas: &FormulaSheetState) -> bool {
        const LOOKS: [&str; 5] = ["rename", "set_color", "set_material", "group", "ungroup"];
        let f = &self.features[at];
        !LOOKS.contains(&f.op.as_str())
            && (f.op == "match_class_a_pair"
                || command_of(f, formulas).is_none_or(|json| reshaped(&json).is_empty()))
    }

    /// Runs the steps from `from` up to `until` again on the side, and takes over the objects that
    /// were linked at the step `since`, the first change.
    pub(crate) fn follow(
        &mut self,
        (from, since): (usize, usize),
        until: usize,
        before: &Before,
        unused: &mut u64,
        formulas: &FormulaSheetState,
    ) {
        let Some(bodies) = before.get(&from) else {
            return;
        };
        let links: Vec<_> = self
            .links_at(since)
            .into_iter()
            .filter(|(i, _)| *i >= from)
            .collect();
        let mut side = self.without_history();
        side.bodies = bodies.clone();
        let wanted = self.steps_for(&links, from, until);
        for at in wanted {
            side.replay_step(at, unused, until, formulas);
        }
        for (i, old) in &links {
            let f = &side.features[*i];
            let new = side.link(*i).unwrap_or_else(|| old.clone());
            self.features[*i].status = f.status.clone();
            if !f.status.is_error() {
                self.features[*i].effect.clone_from(&f.effect);
            }
            let all = |l: &Link| -> Vec<u64> { [&l.sources[..], &l.made, &l.used].concat() };
            for id in all(old)
                .into_iter()
                .chain(all(&new))
                .collect::<BTreeSet<_>>()
            {
                let new = side.bodies.iter().find(|b| b.id == id).cloned();
                match (self.bodies.iter().position(|b| b.id == id), new) {
                    (Some(i), Some(new)) => self.bodies[i] = new,
                    (Some(i), None) => {
                        self.bodies.remove(i);
                    }
                    (None, Some(new)) => self.bodies.push(new),
                    (None, None) => {}
                }
            }
            // The change is part of the history of what followed.
            for f in &mut self.features[i + 1..until] {
                let moves = matches!(f.status, FeatureStatus::Ok)
                    && command_of(f, formulas)
                        .is_some_and(|j| reshaped(&j).iter().any(|id| new.sources.contains(id)));
                if moves {
                    let changed = &mut f.effect.changed;
                    let more: Vec<u64> = new
                        .made
                        .iter()
                        .copied()
                        .filter(|id| !changed.contains(id))
                        .collect();
                    changed.extend(more);
                }
            }
        }
    }

    /// The steps from `from` to `until` that the objects of these links depend on.
    fn steps_for(&self, links: &[(usize, Link)], from: usize, until: usize) -> Vec<usize> {
        let mut need: BTreeSet<u64> = links
            .iter()
            .flat_map(|(_, l)| [&l.sources[..], &l.made].concat())
            .collect();
        let mut steps = Vec::new();
        for k in (from..until).rev() {
            let f = &self.features[k];
            if f.suppressed {
                continue;
            }
            let e = &f.effect;
            let mut of: Vec<u64> = [&e.ids[..], &e.made, &e.changed, &e.removed, &e.used].concat();
            of.extend(f.recipe.command().iter().flat_map(|json| bodies_in(json)));
            if links.iter().any(|(i, _)| *i == k) || of.iter().any(|id| need.contains(id)) {
                need.extend(of);
                steps.push(k);
            }
        }
        steps.reverse();
        steps
    }
}

/// The command of a step with the values of its formulas.
fn command_of(f: &ParametricFeature, formulas: &FormulaSheetState) -> Option<String> {
    if !f.has_fx_bindings() {
        return f.recipe.command().map(str::to_owned);
    }
    let mut f = f.clone();
    f.apply_formula_bindings(formulas).ok()?;
    f.recipe.command().map(str::to_owned)
}

/// A link that is switched off: `new` is the changed command of the step `old`. What followed
/// until now stays where it is, so the command remembers the last step it has followed.
pub(crate) fn keep_what_followed(new: &mut String, old: &ParametricFeature, last: u64) {
    if !OPS.contains(&old.op.as_str())
        || json_bool(new, "live", false)
        || json_find_val(new, "until").is_some()
    {
        return;
    }
    let Some(json) = old.recipe.command() else {
        return;
    };
    let until = if json_bool(json, "live", false) {
        last
    } else {
        json_u64(json, "until", 0)
    };
    if until > 0
        && let Some(rest) = new.trim_end().strip_suffix('}')
    {
        *new = format!(r#"{rest},"until":{until}}}"#);
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use kernel_math::DVec3;

    fn fx() -> FormulaSheetState {
        FormulaSheetState::default()
    }

    fn run(doc: &mut StudioDoc, json: &str) -> String {
        doc.run(json, &fx())
            .unwrap_or_else(|e| panic!("{json}: {e}"))
    }

    /// A box corner without its box: three walls that meet at right angles.
    fn walls() -> (StudioDoc, [u64; 3]) {
        let mut doc = StudioDoc::new();
        doc.load_preset("surface_tools").unwrap();
        let ids: Vec<u64> = doc
            .bodies
            .iter()
            .filter(|b| b.name.starts_with("Corner"))
            .map(|b| b.id)
            .collect();
        doc.bodies.retain(|b| ids.contains(&b.id));
        doc.feature_seed_bodies = doc.bodies.clone();
        (doc, [ids[0], ids[1], ids[2]])
    }

    fn fillet(a: u64, b: u64, rest: &str) -> String {
        format!(
            r#"{{"op":"surface_fillet","ids":[{a},{b}],"section":"circular","r_start":0.5,"live":true{rest}}}"#
        )
    }

    fn shift(ids: &[u64], d: [f64; 3]) -> String {
        format!(
            r#"{{"op":"translate","ids":{ids:?},"dx":{:?},"dy":{:?},"dz":{:?}}}"#,
            d[0], d[1], d[2]
        )
    }

    fn last(doc: &StudioDoc) -> u64 {
        doc.bodies.last().unwrap().id
    }

    fn points(doc: &StudioDoc, id: u64) -> Vec<DVec3> {
        let b = doc
            .bodies
            .iter()
            .find(|b| b.id == id)
            .unwrap_or_else(|| panic!("#{id} is gone"));
        let faces = b.kind.faces();
        faces
            .iter()
            .flat_map(|f| f.surface.control_points_hom())
            .map(|h| h.truncate() / h.w)
            .collect()
    }

    /// The largest distance between the control points of two bodies.
    fn off(a: &[DVec3], b: &[DVec3]) -> f64 {
        assert_eq!(a.len(), b.len());
        a.iter()
            .zip(b)
            .map(|(p, q)| (*p - *q).length())
            .fold(0.0, f64::max)
    }

    fn is_trimmed(doc: &StudioDoc, id: u64) -> bool {
        doc.bodies
            .iter()
            .any(|b| b.id == id && b.kind.faces().iter().any(|f| !f.is_whole()))
    }

    /// What comes out if the surfaces are put in place first.
    fn expected(moves: &[String], blends: &[String]) -> StudioDoc {
        let (mut doc, _) = walls();
        for json in moves.iter().chain(blends) {
            run(&mut doc, json);
        }
        doc
    }

    fn same_bodies(a: &StudioDoc, b: &StudioDoc) {
        assert_eq!(a.bodies.len(), b.bodies.len());
        for body in &a.bodies {
            assert!(
                off(&points(a, body.id), &points(b, body.id)) < 1e-7,
                "{} is not in its place",
                body.name
            );
            let other = b.bodies.iter().find(|o| o.id == body.id).unwrap();
            let size = |b: &SceneBody| (b.cache.aabb_max - b.cache.aabb_min).length();
            assert!(
                (size(body) - size(other)).abs() < 1e-3,
                "{} is trimmed in another way",
                body.name
            );
            assert!(
                (body.cache.aabb_min - other.cache.aabb_min).length() < 1e-3,
                "{}",
                body.name
            );
        }
    }

    #[test]
    fn a_fillet_follows_its_surfaces() {
        let (mut doc, [a, b, _]) = walls();
        run(&mut doc, &fillet(a, b, ""));
        let f = last(&doc);
        assert!(is_trimmed(&doc, a) && is_trimmed(&doc, b));
        assert!(doc.follows(f).is_some() && doc.follows(a).is_none() && doc.leads(&[b]));
        // Also the trimmed surfaces can still be moved, turned and reshaped.
        let changes = [
            shift(&[a], [0.1, 0.2, 0.15]),
            format!(r#"{{"op":"rotate","ids":[{b}],"axis":"x","deg":2,"px":0,"py":0,"pz":0}}"#),
            format!(
                r#"{{"op":"scale","ids":[{b}],"sx":1.05,"sy":1.1,"sz":1.05,"px":0,"py":0,"pz":0}}"#
            ),
            format!(
                r#"{{"op":"move_cv","id":{a},"cv_index":0,"cv_indices":[0,1],"dx":0.05,"dy":0.1,"dz":0.1}}"#
            ),
        ];
        for n in 1..=changes.len() {
            let message = run(&mut doc, &changes[n - 1]);
            assert!(message.contains("Surface Fillet followed"), "{message}");
            same_bodies(&doc, &expected(&changes[..n], &[fillet(a, b, "")]));
        }
        assert!(
            doc.nodes_of(f)
                .iter()
                .any(|n| doc.features[n.index].op == "move_cv"),
            "it is part of its history"
        );
        let now = points(&doc, f);
        doc.rebuild_features(&fx());
        assert!(off(&points(&doc, f), &now) < 1e-12);
        for _ in 0..changes.len() {
            doc.execute_command(r#"{"op":"undo"}"#).unwrap();
        }
        same_bodies(&doc, &expected(&[], &[fillet(a, b, "")]));
    }

    #[test]
    fn blends_of_blends_follow_and_copies_stay() {
        let (mut doc, [a, b, c]) = walls();
        run(&mut doc, &fillet(a, b, r#","trim":false"#));
        run(&mut doc, &fillet(b, c, r#","trim":false"#));
        run(&mut doc, &fillet(c, a, r#","trim":false"#));
        let n = doc.bodies.len();
        let fillets: Vec<u64> = doc.bodies[n - 3..].iter().map(|b| b.id).collect();
        let corner = format!(
            r#"{{"op":"corner_blend","ids":[{},{},{},{a},{b},{c}],"live":true}}"#,
            fillets[0], fillets[1], fillets[2]
        );
        run(&mut doc, &corner);
        let cap = last(&doc);
        run(
            &mut doc,
            &format!(r#"{{"op":"duplicate","ids":[{cap},{a}],"dx":9}}"#),
        );
        let copies: Vec<u64> = doc.bodies[doc.bodies.len() - 2..]
            .iter()
            .map(|b| b.id)
            .collect();
        let (cap_at, copy_at) = (points(&doc, cap), points(&doc, copies[0]));
        let d = DVec3::new(0.2, 0.3, 0.4);
        // All three surfaces together: everything moves by the same amount, whether named or not.
        run(&mut doc, &shift(&[a, b, c, fillets[0]], [d.x, d.y, d.z]));
        let moved: Vec<DVec3> = cap_at.iter().map(|p| *p + d).collect();
        assert!(off(&points(&doc, cap), &moved) < 1e-6);
        assert!(
            off(&points(&doc, copies[0]), &copy_at) < 1e-12,
            "a copy has its own history"
        );
        assert!(doc.features.iter().all(|f| !f.status.is_error()));
        assert!(doc.follows(copies[0]).is_none());
        run(&mut doc, &shift(&[copies[0]], [1.0, 0.0, 0.0]));
    }

    #[test]
    fn what_follows_is_locked_until_it_is_applied() {
        let (mut doc, [a, b, _]) = walls();
        run(&mut doc, &fillet(a, b, ""));
        let f = last(&doc);
        for json in [
            shift(&[f], [1.0, 0.0, 0.0]),
            format!(r#"{{"op":"move_cv","id":{f},"cv_index":0,"dx":1}}"#),
        ] {
            let why = doc.run(&json, &fx()).unwrap_err();
            assert!(why.contains("follows the surfaces"), "{why}");
        }
        run(&mut doc, &shift(&[a], [0.0, 0.1, 0.1]));
        let at = points(&doc, f);
        let step = doc
            .nodes_of(f)
            .last()
            .map(|n| doc.features[n.index].id)
            .unwrap();
        doc.apply_node(step, f, &fx()).unwrap();
        assert!(doc.follows(f).is_none() && off(&points(&doc, f), &at) < 1e-9);
        run(&mut doc, &shift(&[a], [0.0, 0.1, 0.0]));
        assert!(off(&points(&doc, f), &at) < 1e-9);
        run(&mut doc, &shift(&[f], [1.0, 0.0, 0.0]));
        assert!((off(&points(&doc, f), &at) - 1.0).abs() < 1e-9);
        // Joined with one of its surfaces it is a part of that.
        let (mut doc, [a, b, _]) = walls();
        run(&mut doc, &fillet(a, b, r#","trim":false"#));
        let f = last(&doc);
        run(&mut doc, &shift(&[a], [0.0, 0.1, 0.1]));
        run(
            &mut doc,
            &format!(r#"{{"op":"join_bodies","ids":[{a},{f}]}}"#),
        );
        let whole = doc
            .bodies
            .iter()
            .find(|x| x.id != b && x.id != walls().1[2])
            .unwrap()
            .id;
        let at = points(&doc, whole);
        run(&mut doc, &shift(&[whole], [0.0, 0.0, 2.0]));
        assert!((off(&points(&doc, whole), &at) - 2.0).abs() < 1e-9);
    }

    #[test]
    fn switched_off_it_stays_where_it_is() {
        let (mut doc, [a, b, _]) = walls();
        run(&mut doc, &fillet(a, b, ""));
        let (f, step) = (last(&doc), doc.features[0].id);
        run(&mut doc, &shift(&[a], [0.0, 0.1, 0.1]));
        let at = points(&doc, f);
        let off_json = fillet(a, b, "").replace("true", "false");
        doc.change_feature(step, &off_json, &fx()).unwrap();
        assert!(off(&points(&doc, f), &at) < 1e-9 && doc.follows(f).is_none() && !doc.leads(&[a]));
        run(&mut doc, &shift(&[a], [0.0, 0.1, 0.1]));
        assert!(off(&points(&doc, f), &at) < 1e-9);
        // Other values leave it there too, and switched on again it catches up.
        doc.change_feature(step, &off_json, &fx()).unwrap();
        assert!(off(&points(&doc, f), &at) < 1e-9);
        doc.change_feature(step, &fillet(a, b, ""), &fx()).unwrap();
        same_bodies(
            &doc,
            &expected(&[shift(&[a], [0.0, 0.2, 0.2])], &[fillet(a, b, "")]),
        );
        // Older files have no links.
        let (mut doc, [a, b, _]) = walls();
        run(&mut doc, &off_json);
        let (f, at) = (last(&doc), points(&doc, last(&doc)));
        run(&mut doc, &shift(&[a, f], [0.0, 0.0, 1.0]));
        assert!((off(&points(&doc, f), &at) - 1.0).abs() < 1e-9 && !doc.leads(&[a, b]));
    }

    #[test]
    fn a_blend_that_no_longer_fits_comes_back() {
        let (mut doc, [a, b, _]) = walls();
        run(&mut doc, &fillet(a, b, ""));
        let f = last(&doc);
        let before: Vec<(u64, Vec<DVec3>)> = doc
            .bodies
            .iter()
            .map(|x| (x.id, points(&doc, x.id)))
            .collect();
        let message = run(&mut doc, &shift(&[a], [50.0, 50.0, 50.0]));
        assert!(message.contains("cannot follow"), "{message}");
        assert!(
            doc.bodies.iter().all(|x| x.id != f) && !is_trimmed(&doc, a) && !is_trimmed(&doc, b)
        );
        run(&mut doc, &shift(&[b], [50.0, 50.0, 50.0]));
        for (id, p) in before.iter().filter(|(id, _)| [a, b, f].contains(id)) {
            let moved: Vec<DVec3> = p
                .iter()
                .map(|p| *p + DVec3::new(50.0, 50.0, 50.0))
                .collect();
            assert!(off(&points(&doc, *id), &moved) < 1e-6);
        }
        assert!(is_trimmed(&doc, a) && doc.features.iter().all(|f| !f.status.is_error()));
    }

    #[test]
    fn a_turn_around_the_middle_is_followed() {
        let (mut doc, [a, b, _]) = walls();
        let blend = format!(
            r#"{{"op":"freeform_blend","ids":[{a},{b}],"edge_a":"u1","edge_b":"v1","live":true}}"#
        );
        run(&mut doc, &blend);
        let f = last(&doc);
        // Steps in between that have nothing to do with it, or only give it a name.
        run(
            &mut doc,
            r#"{"op":"create_box","w":1,"d":1,"h":1,"x":20,"y":0,"z":0}"#,
        );
        run(
            &mut doc,
            &format!(r#"{{"op":"rename","id":{f},"name":"Bridge"}}"#),
        );
        run(
            &mut doc,
            &format!(r#"{{"op":"rotate","ids":[{a}],"axis":"z","deg":5}}"#),
        );
        let json = doc
            .features
            .last()
            .unwrap()
            .recipe
            .command()
            .map(str::to_owned)
            .unwrap();
        assert!(
            json.contains("\"px\""),
            "turned around a fixed point: {json}"
        );
        let wanted = expected(&[json], &[blend]);
        assert!(off(&points(&doc, f), &points(&wanted, last(&wanted))) < 1e-9);
        assert_eq!(
            doc.bodies.iter().find(|x| x.id == f).unwrap().name,
            "Bridge"
        );
        assert_eq!(doc.bodies.len(), 5);
    }

    #[test]
    fn a_curve_in_a_blend_is_part_of_it() {
        let (mut doc, [a, ..]) = walls();
        run(
            &mut doc,
            r#"{"op":"create_curve","points":[0,0,1,1,2,0,3,1],"closed":false}"#,
        );
        let curve = last(&doc);
        run(
            &mut doc,
            &format!(r#"{{"op":"freeform_blend","ids":[{a},{curve}],"live":true}}"#),
        );
        let f = last(&doc);
        let curve_of = |doc: &StudioDoc| {
            doc.bodies
                .iter()
                .find(|b| b.id == curve)
                .unwrap()
                .cache
                .cv_points
                .clone()
        };
        let (at, c) = (points(&doc, f), curve_of(&doc));
        run(&mut doc, &shift(&[a], [0.0, 0.0, 0.5]));
        assert!(off(&points(&doc, f), &at) > 0.1 && curve_of(&doc) == c);
        doc.editing = Some(f);
        let at = points(&doc, f);
        run(
            &mut doc,
            &format!(r#"{{"op":"move_cv","id":{curve},"cv_index":1,"dz":0.5}}"#),
        );
        assert!(
            off(&points(&doc, f), &at) > 0.1,
            "changed in the edit mode, it follows as well"
        );
        assert!(doc.follows(f).is_some());
    }

    #[test]
    fn the_app_locks_offers_to_apply_and_previews() {
        use crate::app::options::CreateTool;
        use crate::app::state::StudioApp;
        let mut app = StudioApp::new_headless();
        let (doc, [a, b, _]) = walls();
        app.doc = doc;
        app.sync_doc_changed();
        app.params.surf.live = false;
        app.open_tool(CreateTool::SurfaceFillet);
        let json = app
            .params
            .surf
            .json(CreateTool::SurfaceFillet, &StudioApp::ids_json(&[a, b]))
            .unwrap();
        assert!(json.contains(r#""live":true"#), "new ones are live: {json}");
        app.create_tool = None;
        assert!(app.exec_cmd(&json, false));
        let f = last(&app.doc);
        assert_eq!(
            app.doc.features[0].summary_text(),
            format!("#{a} + #{b} · live")
        );
        app.selected_ids = vec![f];
        for start in [
            StudioApp::start_modal_move,
            StudioApp::start_modal_rotate,
            StudioApp::start_modal_scale,
        ] {
            start(&mut app);
            assert!(app.modal.is_none());
        }
        app.selected_ids = vec![a, f];
        app.start_modal_move();
        assert!(
            app.modal.is_some(),
            "together with a surface it can be moved"
        );
        app.cancel_modal(true);
        app.selected_ids = vec![f];
        app.apply_selected();
        assert!(app.doc.follows(f).is_none());
        app.start_modal_move();
        assert!(app.modal.is_some());
    }

    #[test]
    fn links_are_saved() {
        let (mut doc, [a, b, _]) = walls();
        run(&mut doc, &fillet(a, b, ""));
        run(&mut doc, &shift(&[a], [0.0, 0.1, 0.1]));
        let mut app = crate::app::state::StudioApp::new_headless();
        app.doc = doc;
        let want = expected(&[shift(&[a], [0.0, 0.2, 0.2])], &[fillet(a, b, "")]);
        let bytes =
            crate::io::project::encode_project(&app.doc, &app.cam, &app.named_views, &app.eng);
        let mut again = crate::app::state::StudioApp::new_headless();
        again.load_project_bytes("corner", &bytes).unwrap();
        run(&mut again.doc, &shift(&[a], [0.0, 0.1, 0.1]));
        same_bodies(&again.doc, &want);
    }

    #[test]
    fn a_later_change_keeps_what_followed_before() {
        let (mut doc, [a, b, c]) = walls();
        let (first, second) = (fillet(a, c, ""), fillet(a, b, ""));
        run(&mut doc, &first);
        run(&mut doc, &second);
        // The first fillet does not reach across any more, and the floor is whole again there.
        let changes = [
            format!(r#"{{"op":"scale","ids":[{c}],"sx":1.05,"sy":1,"sz":1,"px":0,"py":0,"pz":0}}"#),
            shift(&[b], [0.05, 0.0, 0.0]),
        ];
        for json in &changes {
            run(&mut doc, json);
        }
        same_bodies(&doc, &expected(&changes, &[first, second]));
    }
}
