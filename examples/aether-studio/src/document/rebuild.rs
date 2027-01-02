//! Running the steps of the history again.

use std::collections::HashMap;
use std::panic::{AssertUnwindSafe, catch_unwind};
use std::time::Instant;

use crate::document::features::{FeatureRecipe, FeatureStatus, ParametricFeature};
use crate::document::json::{extrude_dir, json_str, with_dir};
use crate::document::material::PbrMaterialPreset;
use crate::document::nodes::StepEffect;
use crate::document::state::StudioDoc;
use crate::objects::display::build_display_cache;
use crate::parameters::sheet::FormulaSheetState;
use crate::tools::reopen::step_title;

impl StudioDoc {
    /// Pushes a labelled undo snapshot before editing, suppressing, or deleting a parametric feature.
    pub fn push_feature_edit_undo(&mut self, op: &str, label: impl Into<String>) {
        self.push_undo();
        self.stamp_last_op(op, label);
    }

    /// Returns whether any parametric feature carries a live `fx` formula binding.
    pub fn has_fx_bound_features(&self) -> bool {
        self.features.iter().any(|f| f.has_fx_bindings())
    }

    pub(crate) fn record_parametric_feature(
        &mut self,
        op: &str,
        name: impl Into<String>,
        recipe: FeatureRecipe,
    ) {
        if self.replaying {
            return;
        }
        if let Some(lim) = self.rollback_limit.take() {
            self.features.truncate(lim.min(self.features.len()));
        }
        let id = self.new_step_id();
        let ids = std::mem::take(&mut self.numbered);
        let before = self
            .undo_stack
            .last()
            .filter(|_| std::mem::take(&mut self.fresh_undo));
        let mut effect = before.map_or_else(StepEffect::default, |b| {
            StepEffect::between(ids, &b.bodies, &self.bodies)
        });
        effect.used = std::mem::take(&mut self.absorbed);
        self.features.push(ParametricFeature {
            id,
            name: name.into(),
            op: op.to_string(),
            effect,
            ..ParametricFeature::new(recipe)
        });
    }

    pub(crate) fn new_step_id(&mut self) -> u64 {
        self.next_param_feat_id += 1;
        self.next_param_feat_id - 1
    }

    /// Makes sure that new objects do not get the number of one in the history.
    pub(crate) fn keep_ids_free(&mut self) {
        let used = self
            .features
            .iter()
            .flat_map(|f| f.effect.ids.iter().copied());
        let used = used.chain(self.bodies.iter().map(|b| b.id)).max();
        self.next_id = self.next_id.max(used.map_or(0, |id| id + 1));
    }

    /// Deterministically replays all active parametric features from the base seed snapshot,
    /// evaluating live `fx` Formula Sheet bindings and isolating any failed downstream features
    /// cleanly without crashing or corrupting valid upstream bodies.
    ///
    /// Returns `(ok_count, error_count)`.
    pub fn rebuild_features(&mut self, formulas: &FormulaSheetState) -> (usize, usize) {
        let t0 = Instant::now();
        let vis_lock: HashMap<u64, (bool, bool)> = self
            .bodies
            .iter()
            .map(|b| (b.id, (b.visible, b.locked)))
            .collect();

        self.bodies = self.feature_seed_bodies.clone();
        let numbered = self.features.iter().any(|f| !f.effect.ids.is_empty());
        self.keep_ids_free();
        let mut unused = if numbered {
            self.next_id
        } else {
            self.feature_seed_next_id
        };

        let total = self.features.len();
        let active_limit = self.rollback_limit.unwrap_or(total).min(total);

        // The bodies before each linked step, and the first step to run again with the one that
        // has changed something for it.
        let mut before = crate::document::links::Before::new();
        let mut outdated: Option<(usize, usize)> = None;
        // The bodies kept for later steps do not have what followed since, so that running again
        // always starts at the first one that ever had to.
        let mut first = usize::MAX;
        for idx in 0..total {
            if idx >= active_limit {
                self.features[idx].status = FeatureStatus::RolledBack;
                continue;
            }
            if self.features[idx].suppressed {
                self.features[idx].status = FeatureStatus::Suppressed;
                continue;
            }
            if outdated.is_some()
                && self.needs_followers(idx, formulas)
                && let Some(change) = outdated.take()
            {
                self.follow(change, idx, &before, &mut unused, formulas);
            }
            if self.is_link(idx) {
                before.insert(idx, self.bodies.clone());
            }
            self.replay_step(idx, &mut unused, idx, formulas);
            if matches!(self.features[idx].status, FeatureStatus::Ok)
                && let Some(from) = self.outdated_by(idx, formulas)
            {
                first = first.min(from);
                outdated = Some((first, outdated.map_or(idx, |(_, since)| since)));
            }
        }
        if let Some(change) = outdated {
            self.follow(change, active_limit, &before, &mut unused, formulas);
        }
        let ok_count = self
            .features
            .iter()
            .filter(|f| matches!(f.status, FeatureStatus::Ok))
            .count();
        let err_count = self.features.iter().filter(|f| f.status.is_error()).count();

        self.reserved.clear();
        self.numbered.clear();
        self.next_id = unused;

        // Preserve user visibility/lock overrides for matching body IDs across rebuilds
        for b in &mut self.bodies {
            if let Some(&(vis, lck)) = vis_lock.get(&b.id) {
                b.visible = vis;
                b.locked = lck;
            }
        }

        self.last_ms = t0.elapsed().as_secs_f64() * 1000.0;
        self.last_message = if err_count == 0 {
            format!(
                "Rebuilt {ok_count} parametric feature(s) in {:.1} ms",
                self.last_ms
            )
        } else {
            format!(
                "Rebuilt {ok_count} feature(s), {err_count} failed (check red tiles in Timeline)"
            )
        };
        (ok_count, err_count)
    }

    /// Runs the step `idx` again. If it is linked to other objects, it takes them as they are
    /// before the step `until`.
    pub(crate) fn replay_step(
        &mut self,
        idx: usize,
        unused: &mut u64,
        until: usize,
        formulas: &FormulaSheetState,
    ) {
        if let Err(bind_err) = self.features[idx].apply_formula_bindings(formulas) {
            self.features[idx].status = FeatureStatus::Error(bind_err);
            return;
        }

        let recipe = self.features[idx].recipe.clone();
        let saved_bodies = self.bodies.clone();
        self.unused_id = *unused;
        self.reserved = self.features[idx]
            .effect
            .ids
            .iter()
            .rev()
            .copied()
            .collect();
        self.next_id = self.reserved.pop().unwrap_or(*unused);
        self.numbered.clear();
        self.absorbed.clear();

        self.replaying = true;
        let outcome = catch_unwind(AssertUnwindSafe(|| {
            self.replay_linked(idx, &recipe, until, formulas)
        }));
        self.replaying = false;

        match outcome {
            Ok(Ok(())) => {
                self.features[idx].status = FeatureStatus::Ok;
                *unused = self.unused_id;
                let effect = &mut self.features[idx].effect;
                let mut ids = std::mem::take(&mut effect.ids);
                ids.extend(self.numbered.iter().skip(ids.len()));
                *effect = StepEffect::between(ids, &saved_bodies, &self.bodies);
                effect.used = std::mem::take(&mut self.absorbed);
            }
            Ok(Err(err_msg)) => {
                self.bodies = saved_bodies;
                self.features[idx].status = FeatureStatus::Error(err_msg);
            }
            Err(_) => {
                self.bodies = saved_bodies;
                self.features[idx].status = FeatureStatus::Error(
                    "Kernel limit reached during regeneration (try smaller radius or thickness)"
                        .into(),
                );
            }
        }
    }

    pub(crate) fn replay_single_recipe(&mut self, recipe: &FeatureRecipe) -> Result<(), String> {
        match recipe {
            FeatureRecipe::Command(json) => {
                let before = self.bodies.iter().map(|b| b.id).collect();
                self.execute_command_inner(json)?;
                self.settle_inside(json, &before);
            }
            FeatureRecipe::SnapshotBodies { bodies } => {
                for b in bodies {
                    let mut c = b.clone();
                    let id = self.alloc_id();
                    c.id = id;
                    // An applied shape takes the place of its object.
                    match self.bodies.iter_mut().find(|b| b.id == c.id) {
                        Some(old) => {
                            if c.material == PbrMaterialPreset::Default {
                                c.material = old.material;
                            }
                            *old = c;
                            self.drop_inside(id);
                        }
                        None => self.bodies.push(c),
                    }
                }
            }
            FeatureRecipe::ReplaceBodySnapshot { body_id, kind, .. } => {
                let idx = self.find_idx(*body_id)?;
                self.bodies[idx].kind = (**kind).clone();
                self.bodies[idx].cache = build_display_cache(&self.bodies[idx].kind);
            }
        }
        Ok(())
    }

    /// Toggles suppression on a parametric feature (with undo) and replays the feature tree.
    pub fn toggle_suppress_feature(
        &mut self,
        feat_id: u64,
        formulas: &FormulaSheetState,
    ) -> Option<(usize, usize)> {
        let idx = self.features.iter().position(|f| f.id == feat_id)?;
        let next_sup = !self.features[idx].suppressed;
        let name = step_title(&self.features[idx]);
        self.push_feature_edit_undo(
            "feature_edit",
            if next_sup {
                format!("Leave out {name}")
            } else {
                format!("Use {name} again")
            },
        );
        self.features[idx].suppressed = next_sup;
        Some(self.rebuild_features(formulas))
    }

    /// Deletes a parametric feature (with undo) and replays the remaining feature tree.
    pub fn delete_feature(
        &mut self,
        feat_id: u64,
        formulas: &FormulaSheetState,
    ) -> Option<(usize, usize)> {
        let idx = self.features.iter().position(|f| f.id == feat_id)?;
        let name = step_title(&self.features[idx]);
        self.push_feature_edit_undo("delete", format!("Remove {name}"));
        self.features.remove(idx);
        if let Some(lim) = self.rollback_limit {
            self.rollback_limit = Some(lim.min(self.features.len()));
        }
        Some(self.rebuild_features(formulas))
    }

    /// Moves the parametric rollback bar to `limit` (`None` = roll forward to end) and replays.
    pub fn set_rollback_limit(
        &mut self,
        limit: Option<usize>,
        formulas: &FormulaSheetState,
    ) -> (usize, usize) {
        self.rollback_limit = limit.filter(|&l| l < self.features.len());
        self.rebuild_features(formulas)
    }

    pub(crate) fn stamp_last_op(&mut self, op: &str, label: impl Into<String>) {
        if let Some(last) = self.undo_ops.last_mut() {
            last.op = op.to_string();
            last.label = label.into();
        }
    }

    /// A document of its own with copies of `ids`, without history, that numbers new bodies alike.
    pub(crate) fn with_only(&self, ids: &[u64]) -> Self {
        Self {
            bodies: self
                .bodies
                .iter()
                .filter(|b| ids.contains(&b.id))
                .cloned()
                .collect(),
            custom_assets: Vec::new(),
            feature_seed_bodies: Vec::new(),
            feature_seed_next_id: self.feature_seed_next_id,
            features: Vec::new(),
            rollback_limit: None,
            reserved: Vec::new(),
            unused_id: 0,
            numbered: Vec::new(),
            absorbed: Vec::new(),
            held: Vec::new(),
            editing: self.editing,
            fresh_undo: false,
            next_id: self.next_id,
            next_param_feat_id: self.next_param_feat_id,
            replaying: false,
            undo_stack: Vec::new(),
            redo_stack: Vec::new(),
            undo_ops: Vec::new(),
            redo_ops: Vec::new(),
            last_message: String::new(),
            last_ms: 0.0,
        }
    }

    /// Gives a feature a new command and rebuilds everything after it.
    pub fn change_feature(
        &mut self,
        id: u64,
        json: &str,
        formulas: &FormulaSheetState,
    ) -> Result<String, String> {
        let idx = self
            .features
            .iter()
            .position(|f| f.id == id)
            .ok_or("This step is no longer in the history")?;
        let broken = |doc: &Self| doc.features.iter().filter(|f| f.status.is_error()).count();
        let before = broken(self);
        let op = json_str(json, "op", "");
        let mut json = json.to_owned();
        // The direction that an open curve is pulled to stays the same.
        if op == "extrude_curve"
            && extrude_dir(&json).is_none()
            && let Some(dir) = self.features[idx].recipe.command().and_then(extrude_dir)
        {
            json = with_dir(&json, dir);
        }
        let last = self.features[..self
            .rollback_limit
            .unwrap_or(usize::MAX)
            .min(self.features.len())]
            .last();
        if let Some(last) = last.map(|f| f.id) {
            crate::document::links::keep_what_followed(&mut json, &self.features[idx], last);
        }
        self.features[idx].recipe = FeatureRecipe::Command(json);
        self.features[idx].op = op;
        self.rebuild_features(formulas);
        match &self.features[idx].status {
            FeatureStatus::Error(e) => return Err(e.clone()),
            FeatureStatus::RolledBack => return Err("This step is behind the rollback bar".into()),
            _ => {}
        }
        let (later, lost) = (
            self.features.len() - idx - 1,
            broken(self).saturating_sub(before),
        );
        Ok(match (later, lost) {
            (0, _) => format!("Updated step {}", idx + 1),
            (_, 0) => format!("Updated step {} and {later} after it", idx + 1),
            _ => format!(
                "Updated step {}, but {lost} after it no longer work",
                idx + 1
            ),
        })
    }

    /// A copy that can do everything but undo.
    pub(crate) fn without_history(&self) -> Self {
        Self {
            custom_assets: Vec::new(),
            feature_seed_bodies: self.feature_seed_bodies.clone(),
            features: self.features.clone(),
            rollback_limit: self.rollback_limit,
            ..self.with_only(&self.bodies.iter().map(|b| b.id).collect::<Vec<_>>())
        }
    }
}
