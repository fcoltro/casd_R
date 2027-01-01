use std::collections::HashMap;
use std::f64::consts::{PI, TAU};
use std::fmt::Write as _;
use std::panic::{AssertUnwindSafe, catch_unwind};
use std::time::Instant;

pub use crate::body::*;
use crate::curve_ops;
use crate::drawing_import::{curves_from_dxf, curves_from_svg};
use crate::features::{
    FeatureRecipe, FeatureStatus, ParametricFeature, is_recordable_feature_op, with_field,
};
use crate::nodes::StepEffect;
use crate::surface_ops;
use crate::workbenches::FormulaSheetState;

use kernel_class_a::{
    Continuity, FairingLockMask, SurfaceAlignOptions, align_bezier_surface,
    detect_closest_surface_seam, fair_bezier_surface, measure_parametric_seam,
    measure_surface_seam, nurbs_to_single_span_bezier,
};
use kernel_geom::{
    Axis3, BezierCurve, BezierSurface, CurveContinuity, CurveEnd, CurveExtendMode, CurveFilletMode,
    EdgeSide, HelixSpec, NurbsCurve, NurbsSurface, Parameterization, ParametricCurve,
    TrimmedNurbsSurface, box_faces, compute_bishop_frames, coons_patch, extend_curve,
    extrude_faces, join_nurbs_curves, rebuild_curve, revolve_faces, sweep_two_rails,
};
use kernel_io::{
    NurbsModelRef, export_mesh_3mf_zip, export_mesh_glb, export_mesh_obj, export_mesh_ply_ascii,
    export_mesh_ply_binary, export_mesh_stl_binary, export_nurbs_model_iges,
    export_nurbs_model_step, import_iges_file, import_mesh_obj, import_mesh_ply, import_step_nurbs,
};
use kernel_math::{DVec2, DVec3};
use kernel_mesh::compute_mass_properties;
use kernel_variational::{
    AdaptiveXnurbsConfig, BoundaryRibbon, GeometricConstraint, MultiSidedPatch,
    solve_adaptive_xnurbs,
};

/// Reusable saved asset entry in the Outliner Assets library.
#[derive(Debug, Clone)]
pub struct SavedAsset {
    pub key: String,
    pub name: String,
    pub category: String,
    pub kind: BodyKind,
}

/// Physically-based Cook-Torrance GGX material preset assigned per body.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub enum PbrMaterialPreset {
    #[default]
    Default,
    BrushedAluminum,
    AnodizedBlue,
    MachinedSteel,
    PolishedBrass,
    Copper,
    Titanium,
    AbsPlastic,
    GlossyAcrylic,
    CarbonFiber,
    CastIron,
    ClearGlass,
}

impl PbrMaterialPreset {
    pub const ALL: [Self; 12] = [
        Self::Default,
        Self::BrushedAluminum,
        Self::AnodizedBlue,
        Self::MachinedSteel,
        Self::PolishedBrass,
        Self::Copper,
        Self::Titanium,
        Self::AbsPlastic,
        Self::GlossyAcrylic,
        Self::CarbonFiber,
        Self::CastIron,
        Self::ClearGlass,
    ];

    pub const fn id(self) -> u8 {
        match self {
            Self::Default => 0,
            Self::BrushedAluminum => 1,
            Self::AnodizedBlue => 2,
            Self::MachinedSteel => 3,
            Self::PolishedBrass => 4,
            Self::Copper => 5,
            Self::Titanium => 6,
            Self::AbsPlastic => 7,
            Self::GlossyAcrylic => 8,
            Self::CarbonFiber => 9,
            Self::CastIron => 10,
            Self::ClearGlass => 11,
        }
    }

    pub const fn from_id(id: u8) -> Self {
        match id {
            1 => Self::BrushedAluminum,
            2 => Self::AnodizedBlue,
            3 => Self::MachinedSteel,
            4 => Self::PolishedBrass,
            5 => Self::Copper,
            6 => Self::Titanium,
            7 => Self::AbsPlastic,
            8 => Self::GlossyAcrylic,
            9 => Self::CarbonFiber,
            10 => Self::CastIron,
            11 => Self::ClearGlass,
            _ => Self::Default,
        }
    }

    pub fn from_key(key: &str) -> Option<Self> {
        match key.trim().to_ascii_lowercase().as_str() {
            "default" | "studio" | "satin" => Some(Self::Default),
            "brushed_aluminum" | "aluminum" | "alu" => Some(Self::BrushedAluminum),
            "anodized_blue" | "anodized" | "cobalt" => Some(Self::AnodizedBlue),
            "machined_steel" | "steel" => Some(Self::MachinedSteel),
            "polished_brass" | "brass" => Some(Self::PolishedBrass),
            "copper" => Some(Self::Copper),
            "titanium" | "ti" => Some(Self::Titanium),
            "abs_plastic" | "abs" | "plastic" => Some(Self::AbsPlastic),
            "glossy_acrylic" | "acrylic" => Some(Self::GlossyAcrylic),
            "carbon_fiber" | "carbon" => Some(Self::CarbonFiber),
            "cast_iron" | "iron" => Some(Self::CastIron),
            "clear_glass" | "glass" => Some(Self::ClearGlass),
            _ => None,
        }
    }

    pub const fn key(self) -> &'static str {
        match self {
            Self::Default => "default",
            Self::BrushedAluminum => "brushed_aluminum",
            Self::AnodizedBlue => "anodized_blue",
            Self::MachinedSteel => "machined_steel",
            Self::PolishedBrass => "polished_brass",
            Self::Copper => "copper",
            Self::Titanium => "titanium",
            Self::AbsPlastic => "abs_plastic",
            Self::GlossyAcrylic => "glossy_acrylic",
            Self::CarbonFiber => "carbon_fiber",
            Self::CastIron => "cast_iron",
            Self::ClearGlass => "clear_glass",
        }
    }

    pub const fn label(self) -> &'static str {
        match self {
            Self::Default => "Studio Satin",
            Self::BrushedAluminum => "Brushed Aluminum",
            Self::AnodizedBlue => "Anodized Cobalt",
            Self::MachinedSteel => "Machined Steel",
            Self::PolishedBrass => "Polished Brass",
            Self::Copper => "Satin Copper",
            Self::Titanium => "Bead Titanium",
            Self::AbsPlastic => "Matte ABS",
            Self::GlossyAcrylic => "Glossy Acrylic",
            Self::CarbonFiber => "Carbon Composite",
            Self::CastIron => "Cast Iron",
            Self::ClearGlass => "Optical Glass",
        }
    }

    /// Signature base albedo color for this material (`None` for `Default`, which uses body color).
    pub const fn default_rgb(self) -> Option<[f32; 3]> {
        match self {
            Self::Default => None,
            Self::BrushedAluminum => Some([0.78, 0.81, 0.85]),
            Self::AnodizedBlue => Some([0.24, 0.50, 0.86]),
            Self::MachinedSteel => Some([0.64, 0.67, 0.72]),
            Self::PolishedBrass => Some([0.88, 0.71, 0.34]),
            Self::Copper => Some([0.86, 0.48, 0.34]),
            Self::Titanium => Some([0.58, 0.60, 0.64]),
            Self::AbsPlastic => Some([0.34, 0.38, 0.44]),
            Self::GlossyAcrylic => Some([0.82, 0.20, 0.22]),
            Self::CarbonFiber => Some([0.16, 0.18, 0.22]),
            Self::CastIron => Some([0.28, 0.30, 0.33]),
            Self::ClearGlass => Some([0.76, 0.90, 0.96]),
        }
    }

    /// Swatch preview RGB color shown in UI chips.
    pub const fn swatch_rgb(self) -> [f32; 3] {
        match self.default_rgb() {
            Some(rgb) => rgb,
            None => [0.54, 0.62, 0.72],
        }
    }

    /// Physically-based Cook-Torrance GGX shading vector `[metallic, roughness, clearcoat, env_strength]`.
    pub const fn pbr_params(self) -> [f32; 4] {
        match self {
            Self::Default => [0.16, 0.42, 0.14, 0.70],
            Self::BrushedAluminum => [0.88, 0.28, 0.08, 1.05],
            Self::AnodizedBlue => [0.74, 0.32, 0.28, 1.00],
            Self::MachinedSteel => [0.92, 0.22, 0.12, 1.12],
            Self::PolishedBrass => [0.94, 0.17, 0.15, 1.18],
            Self::Copper => [0.92, 0.24, 0.10, 1.12],
            Self::Titanium => [0.80, 0.40, 0.06, 0.95],
            Self::AbsPlastic => [0.02, 0.62, 0.05, 0.45],
            Self::GlossyAcrylic => [0.04, 0.16, 0.88, 0.95],
            Self::CarbonFiber => [0.28, 0.32, 0.76, 0.92],
            Self::CastIron => [0.74, 0.58, 0.00, 0.68],
            Self::ClearGlass => [0.05, 0.07, 1.00, 1.25],
        }
    }

    /// Surface opacity (`< 1.0` triggers alpha-blended translucent glass rendering).
    pub const fn alpha(self) -> f32 {
        match self {
            Self::ClearGlass => 0.36,
            _ => 1.0,
        }
    }
}

/// A live scene object in the Aether Studio document.
#[derive(Debug, Clone)]
pub struct SceneBody {
    pub id: u64,
    pub name: String,
    pub visible: bool,
    pub locked: bool,
    pub group: Option<String>,
    pub color: [f32; 3],
    pub material: PbrMaterialPreset,
    pub kind: BodyKind,
    pub cache: DisplayCache,
    /// The objects that a curve has gone into.
    pub inside: Option<crate::inside::Inside>,
}

/// Human-readable operation record stored in lockstep with `StudioDoc`'s undo/redo snapshots.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct HistoryOp {
    pub op: String,
    pub label: String,
}

/// Full undo/redo snapshot capturing both geometry and the parametric feature tree in lockstep.
#[derive(Debug, Clone)]
struct DocSnapshot {
    bodies: Vec<SceneBody>,
    features: Vec<ParametricFeature>,
    feature_seed_bodies: Vec<SceneBody>,
    feature_seed_next_id: u64,
    next_id: u64,
    rollback_limit: Option<usize>,
}

/// Complete direct-modeling CAD document with parametric feature tree, replay engine, and undo/redo.
#[derive(Debug, Clone)]
pub struct StudioDoc {
    pub bodies: Vec<SceneBody>,
    pub custom_assets: Vec<SavedAsset>,
    /// Base geometry snapshot from which `features` deterministically replay.
    pub feature_seed_bodies: Vec<SceneBody>,
    pub feature_seed_next_id: u64,
    /// Ordered live parametric feature tree recorded from the commands.
    pub features: Vec<ParametricFeature>,
    /// Optional rollback bar limit (`Some(k)` replays only `features[0..k]`).
    pub rollback_limit: Option<usize>,
    /// The numbers left for the objects of the step that runs again.
    reserved: Vec<u64>,
    /// The first number that no step has, while the steps run again.
    unused_id: u64,
    /// Objects numbered since the last step was recorded.
    numbered: Vec<u64>,
    /// Curves that went into an object since the last step was recorded.
    pub(crate) absorbed: Vec<u64>,
    /// Objects that follow others, and stay where they are while a step moves them.
    pub(crate) held: Vec<u64>,
    /// The object that is edited on its own.
    pub editing: Option<u64>,
    /// Whether the latest undo state is the one before the running command.
    fresh_undo: bool,
    next_id: u64,
    next_param_feat_id: u64,
    pub(crate) replaying: bool,
    undo_stack: Vec<DocSnapshot>,
    redo_stack: Vec<DocSnapshot>,
    undo_ops: Vec<HistoryOp>,
    redo_ops: Vec<HistoryOp>,
    pub last_message: String,
    pub last_ms: f64,
}

const PALETTE: [[f32; 3]; 8] = [
    [0.54, 0.62, 0.72], // Cool titanium gray-blue
    [0.42, 0.68, 0.78], // Arctic cyan-steel
    [0.68, 0.58, 0.46], // Warm satin bronze
    [0.50, 0.68, 0.56], // Sage anodized alu
    [0.64, 0.52, 0.68], // Muted anodized violet
    [0.72, 0.66, 0.54], // Champagne clay
    [0.48, 0.58, 0.76], // Cobalt steel
    [0.66, 0.54, 0.52], // Rose titanium
];

impl Default for StudioDoc {
    fn default() -> Self {
        Self::new()
    }
}

impl StudioDoc {
    /// Creates a new Aether Studio document preloaded with the starter mechanical scene.
    pub fn new() -> Self {
        let mut doc = Self {
            bodies: Vec::new(),
            custom_assets: Vec::new(),
            feature_seed_bodies: Vec::new(),
            feature_seed_next_id: 1,
            features: Vec::new(),
            rollback_limit: None,
            reserved: Vec::new(),
            unused_id: 0,
            numbered: Vec::new(),
            absorbed: Vec::new(),
            held: Vec::new(),
            editing: None,
            fresh_undo: false,
            next_id: 1,
            next_param_feat_id: 1,
            replaying: false,
            undo_stack: Vec::new(),
            redo_stack: Vec::new(),
            undo_ops: Vec::new(),
            redo_ops: Vec::new(),
            last_message: "Welcome to Aether Studio".into(),
            last_ms: 0.0,
        };
        let _ = doc.load_preset("starter");
        doc.clear_history();
        doc
    }

    pub fn undo_depth(&self) -> usize {
        self.undo_stack.len()
    }

    /// Clears all undo/redo snapshots and operation history records.
    pub fn clear_history(&mut self) {
        self.undo_stack.clear();
        self.redo_stack.clear();
        self.undo_ops.clear();
        self.redo_ops.clear();
    }

    /// Shows a project file instead of what is there.
    pub fn load_project(
        &mut self,
        bodies: Vec<SceneBody>,
        seed: (Vec<SceneBody>, u64),
        features: Vec<ParametricFeature>,
        rollback_limit: Option<usize>,
    ) {
        self.clear_history();
        self.numbered.clear();
        self.editing = None;
        self.bodies = bodies;
        (self.feature_seed_bodies, self.feature_seed_next_id) = seed;
        self.next_param_feat_id = features.iter().map(|f| f.id).max().unwrap_or(0) + 1;
        self.rollback_limit = rollback_limit.map(|l| l.min(features.len()));
        self.features = features;
        self.next_id = self.feature_seed_next_id.max(1);
        self.keep_ids_free();
        self.last_message = format!(
            "Opened project ({} objects, {} steps)",
            self.bodies.len(),
            self.features.len()
        );
    }

    /// Returns `(past_ops, future_redo_ops)` in chronological order for timeline scrubbing.
    pub fn history_timeline(&self) -> (Vec<HistoryOp>, Vec<HistoryOp>) {
        let mut future = self.redo_ops.clone();
        future.reverse();
        (self.undo_ops.clone(), future)
    }

    /// Undoes the latest change as if it never was.
    pub(crate) fn take_back(&mut self) {
        self.undo_ops.pop();
        if let Some(before) = self.undo_stack.pop() {
            self.swap_snapshot(before);
        }
    }

    fn take_snapshot(&self) -> DocSnapshot {
        DocSnapshot {
            bodies: self.bodies.clone(),
            features: self.features.clone(),
            feature_seed_bodies: self.feature_seed_bodies.clone(),
            feature_seed_next_id: self.feature_seed_next_id,
            next_id: self.next_id,
            rollback_limit: self.rollback_limit,
        }
    }

    fn swap_snapshot(&mut self, snap: DocSnapshot) -> DocSnapshot {
        DocSnapshot {
            bodies: std::mem::replace(&mut self.bodies, snap.bodies),
            features: std::mem::replace(&mut self.features, snap.features),
            feature_seed_bodies: std::mem::replace(
                &mut self.feature_seed_bodies,
                snap.feature_seed_bodies,
            ),
            feature_seed_next_id: std::mem::replace(
                &mut self.feature_seed_next_id,
                snap.feature_seed_next_id,
            ),
            next_id: std::mem::replace(&mut self.next_id, snap.next_id),
            rollback_limit: std::mem::replace(&mut self.rollback_limit, snap.rollback_limit),
        }
    }

    /// Steps undo/redo forward or backward until `self.undo_depth() == target_undo_depth`.
    /// Returns the number of steps traversed.
    pub fn jump_to_history(&mut self, target_undo_depth: usize) -> usize {
        let max_depth = self.undo_stack.len() + self.redo_stack.len();
        let target = target_undo_depth.min(max_depth);
        let mut steps = 0usize;
        while self.undo_stack.len() > target {
            let Some(prev) = self.undo_stack.pop() else {
                break;
            };
            let op = self.undo_ops.pop().unwrap_or(HistoryOp {
                op: "edit".into(),
                label: "Edit".into(),
            });
            let cur = self.swap_snapshot(prev);
            self.redo_stack.push(cur);
            self.redo_ops.push(op);
            steps += 1;
        }
        while self.undo_stack.len() < target {
            let Some(next) = self.redo_stack.pop() else {
                break;
            };
            let op = self.redo_ops.pop().unwrap_or(HistoryOp {
                op: "edit".into(),
                label: "Edit".into(),
            });
            let cur = self.swap_snapshot(next);
            self.undo_stack.push(cur);
            self.undo_ops.push(op);
            steps += 1;
        }
        if steps > 0 {
            self.last_message = format!(
                "Timeline jumped to step {}/{}",
                self.undo_stack.len(),
                max_depth
            );
        }
        steps
    }

    /// Pushes a labelled undo snapshot before editing, suppressing, or deleting a parametric feature.
    pub fn push_feature_edit_undo(&mut self, op: &str, label: impl Into<String>) {
        self.push_undo();
        self.stamp_last_op(op, label);
    }

    /// Returns whether any parametric feature carries a live `fx` formula binding.
    pub fn has_fx_bound_features(&self) -> bool {
        self.features.iter().any(|f| f.has_fx_bindings())
    }

    fn record_parametric_feature(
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
        let mut before = crate::links::Before::new();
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
        let fname = self.features[idx].name.clone();
        self.push_feature_edit_undo(
            "feature_edit",
            if next_sup {
                format!("Suppress {fname}")
            } else {
                format!("Unsuppress {fname}")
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
        let fname = self.features[idx].name.clone();
        self.push_feature_edit_undo("delete", format!("Delete Feature: {fname}"));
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

    fn stamp_last_op(&mut self, op: &str, label: impl Into<String>) {
        if let Some(last) = self.undo_ops.last_mut() {
            last.op = op.to_string();
            last.label = label.into();
        }
    }

    /// Inserts an indexed polygon mesh (reduced, remeshed or imported) with undo history.
    pub fn insert_polygon_mesh(
        &mut self,
        name: impl Into<String>,
        positions: Vec<DVec3>,
        normals: Vec<DVec3>,
        triangles: Vec<[u32; 3]>,
        source: impl Into<String>,
    ) -> u64 {
        let t0 = Instant::now();
        self.push_undo();
        let kind = BodyKind::PolygonMesh {
            positions,
            normals,
            triangles,
            source: source.into(),
        };
        let cache = build_display_cache(&kind);
        let id = self.alloc_id();
        let name = name.into();
        let color = self.next_color();
        self.bodies.push(SceneBody {
            id,
            name: name.clone(),
            visible: true,
            locked: false,
            group: None,
            color,
            material: PbrMaterialPreset::Default,
            kind,
            cache,
            inside: None,
        });
        let body_snap = self.bodies.last().cloned();
        self.last_ms = t0.elapsed().as_secs_f64() * 1000.0;
        self.last_message = format!("Inserted polygon mesh '{name}' (#{id})");
        self.stamp_last_op("polygon_mesh", format!("Mesh: {name}"));
        if let Some(bs) = body_snap {
            self.record_parametric_feature(
                "polygon_mesh",
                format!("Mesh: {name}"),
                FeatureRecipe::SnapshotBodies { bodies: vec![bs] },
            );
        }
        id
    }

    /// Replaces an existing body's geometry with a processed polygon mesh (QEM / Remesh / Repair).
    pub fn replace_body_mesh(
        &mut self,
        id: u64,
        positions: Vec<DVec3>,
        normals: Vec<DVec3>,
        triangles: Vec<[u32; 3]>,
        source: impl Into<String>,
        msg: impl Into<String>,
    ) -> Result<String, String> {
        let t0 = Instant::now();
        let idx = self.find_idx(id)?;
        self.push_undo();
        let kind = BodyKind::PolygonMesh {
            positions,
            normals,
            triangles,
            source: source.into(),
        };
        let cache = build_display_cache(&kind);
        self.bodies[idx].kind = kind.clone();
        self.bodies[idx].cache = cache;
        self.last_ms = t0.elapsed().as_secs_f64() * 1000.0;
        let m = msg.into();
        let short_lbl: String = m.chars().take(46).collect();
        self.stamp_last_op("polygon_mesh", short_lbl.clone());
        self.record_parametric_feature(
            "polygon_mesh",
            short_lbl.clone(),
            FeatureRecipe::ReplaceBodySnapshot {
                body_id: id,
                kind: Box::new(kind),
                label: short_lbl,
            },
        );
        self.last_message = m.clone();
        Ok(m)
    }

    fn alloc_id(&mut self) -> u64 {
        let id = self.next_id;
        self.unused_id = if self.replaying {
            self.unused_id.max(id + 1)
        } else {
            id + 1
        };
        self.next_id = self.reserved.pop().unwrap_or(self.unused_id);
        self.numbered.push(id);
        id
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

    pub(crate) fn push_undo(&mut self) {
        if self.replaying {
            return;
        }
        self.undo_stack.push(self.take_snapshot());
        self.fresh_undo = true;
        self.undo_ops.push(HistoryOp {
            op: "edit".into(),
            label: "Edit".into(),
        });
        if self.undo_stack.len() > 32 {
            self.undo_stack.remove(0);
            if !self.undo_ops.is_empty() {
                self.undo_ops.remove(0);
            }
        }
        self.redo_stack.clear();
        self.redo_ops.clear();
    }

    fn next_color(&self) -> [f32; 3] {
        let last = self.numbered.last().map_or(self.next_id, |id| id + 1);
        PALETTE[(last as usize) % PALETTE.len()]
    }

    pub(crate) fn add_body(&mut self, name: impl Into<String>, kind: BodyKind) -> u64 {
        let id = self.alloc_id();
        let color = self.next_color();
        let cache = build_display_cache(&kind);
        self.bodies.push(SceneBody {
            id,
            name: name.into(),
            visible: true,
            locked: false,
            group: None,
            color,
            material: PbrMaterialPreset::Default,
            kind,
            cache,
            inside: None,
        });
        id
    }

    /// Loads one of the curated interactive kernel showcase scenes.
    pub fn load_preset(&mut self, preset: &str) -> Result<String, String> {
        let t0 = Instant::now();
        self.push_undo();
        self.bodies.clear();
        match preset {
            "empty" => {
                self.last_message = "Cleared scene".into();
            }

            "class_a" => {
                let p1 = build_fender_patch(-6.0, 5, 5, 0.45);
                let p2_raw = build_fender_patch(0.4, 7, 5, -0.80);
                let p2 = align_bezier_surface(
                    &p1,
                    EdgeSide::U1,
                    &p2_raw,
                    EdgeSide::U0,
                    Continuity::G3,
                    SurfaceAlignOptions::default(),
                )
                .unwrap_or(p2_raw);
                self.add_body(
                    "Class-A G3 Fender Seam",
                    BodyKind::BezierGroup {
                        patches: vec![p1, p2],
                        continuity: "G3".into(),
                    },
                );
                self.last_message =
                    "Loaded Class-A G3 Fender Pair (switch to Zebra shader!)".into();
            }
            "surface_tools" => {
                for (name, kind) in crate::surface_tools::sample_scene() {
                    self.add_body(name, kind);
                }
                self.last_message =
                    "Loaded Surface Tools (try Blend & Fill on the Surface tab)".into();
            }
            "surfacing" => {
                for (k, (y, z, span, height)) in [
                    (-2.0, 0.0, 4.0, 0.6),
                    (0.0, 1.3, 3.2, 1.15),
                    (2.0, 0.3, 4.0, 0.45),
                ]
                .into_iter()
                .enumerate()
                {
                    let curve =
                        curve_ops::wave(Axis3::world(DVec3::new(-4.5, y, z)), span, height)?;
                    self.add_body(
                        format!("Section {}", k + 1),
                        BodyKind::Curve3D {
                            curve,
                            closed: false,
                        },
                    );
                }
                let patch =
                    build_multisided_xnurbs_patch(DVec3::new(3.2, 0.6, 0.0), 6, "G2", 0.6, 0.55)?;
                self.add_body(
                    "xNURBS 6 Sides",
                    BodyKind::MultiSided {
                        patch,
                        continuity: "G2".into(),
                    },
                );
                let dome =
                    build_adaptive_xnurbs_patch(DVec3::new(0.0, -4.4, 0.4), "G2", 0.55, 0.5)?;
                self.add_body("xNURBS Dome", BodyKind::surface(dome.surface));
                self.last_message = "Select the three curves and press L for a loft".into();
            }
            _ => {
                let fail = |e| format!("{e}");
                let at = |x: f64, y: f64, z: f64| Axis3::world(DVec3::new(x, y, z));
                let sections = [(0.0, 1.3), (1.2, 0.7), (2.6, 1.1), (3.4, 1.0)]
                    .map(|(z, r)| NurbsCurve::circle(at(-3.4, 0.0, z), r));
                let sections: Vec<_> = sections
                    .into_iter()
                    .collect::<Result<_, _>>()
                    .map_err(fail)?;
                self.add_body(
                    "Vase",
                    BodyKind::Surfaces {
                        faces: surface_ops::loft(&sections, false)?,
                    },
                );
                let corner = DVec3::new(-1.2, -1.2, 0.0);
                let faces = box_faces(corner, corner + DVec3::new(2.4, 2.4, 1.6)).map_err(fail)?;
                self.add_body("Box", BodyKind::Surfaces { faces });
                let curve = curve_ops::wave(at(3.8, 0.0, 0.0), 3.2, 0.8)?;
                self.add_body(
                    "Curve",
                    BodyKind::Curve3D {
                        curve,
                        closed: false,
                    },
                );
                self.last_message = "Draw curves and make surfaces of them".into();
            }
        }
        self.feature_seed_bodies = self.bodies.clone();
        self.feature_seed_next_id = self.next_id;
        self.numbered.clear();
        self.features.clear();
        self.rollback_limit = None;
        self.next_param_feat_id = 1;
        self.last_ms = t0.elapsed().as_secs_f64() * 1000.0;
        Ok(self.last_message.clone())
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
            crate::links::keep_what_followed(&mut json, &self.features[idx], last);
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

    /// Runs a command, a JSON object with its name as `op`, and makes it a step of the history.
    pub fn execute_command(&mut self, json: &str) -> Result<String, String> {
        let op = json_str(json, "op", "");
        let changes = !self.replaying && !matches!(op.as_str(), "undo" | "redo" | "preset");
        let mut recorded = (changes && is_recordable_feature_op(&op)).then(|| json.to_owned());
        if op == "extrude_curve"
            && extrude_dir(json).is_none()
            && let Some(b) = self.bodies.iter().find(|b| b.id == json_u64(json, "id", 0))
            && let BodyKind::Curve3D {
                curve,
                closed: false,
            } = &b.kind
        {
            recorded = recorded.map(|json| with_dir(&json, curve_ops::natural_way(curve)));
        }
        self.numbered.clear();
        self.fresh_undo = false;
        self.absorbed.clear();
        let before = self.bodies.iter().map(|b| b.id).collect();
        let msg = self.execute_command_inner(json)?;
        self.settle_inside(json, &before);
        if changes {
            let name: String = msg.chars().take(46).collect();
            self.stamp_last_op(&op, name.clone());
            if let Some(json) = recorded {
                self.record_parametric_feature(&op, name, FeatureRecipe::Command(json));
            }
        }
        self.numbered.clear();
        Ok(msg)
    }

    /// The selected curves of a command, in its order.
    fn curves_of(&self, json: &str) -> Vec<(u64, NurbsCurve)> {
        let curve = |id: u64| match &self.bodies.iter().find(|b| b.id == id)?.kind {
            BodyKind::Curve3D { curve, .. } => Some((id, curve.clone())),
            _ => None,
        };
        target_ids_from_json(json)
            .into_iter()
            .filter_map(curve)
            .collect()
    }

    /// The curve that a command names as `key` or as the first of its bodies.
    fn curve_of(&self, json: &str, key: &str) -> Result<(usize, NurbsCurve), String> {
        let id = target_ids_from_json(json)
            .first()
            .copied()
            .unwrap_or_else(|| json_u64(json, key, 0));
        let idx = self.find_idx(id)?;
        match &self.bodies[idx].kind {
            BodyKind::Curve3D { curve, .. } => Ok((idx, curve.clone())),
            _ => Err(format!("{} is not a curve", self.bodies[idx].name)),
        }
    }

    fn set_curve(&mut self, idx: usize, curve: NurbsCurve) {
        let closed = curve_ops::is_closed(&curve);
        self.bodies[idx].kind = BodyKind::Curve3D { curve, closed };
        self.bodies[idx].cache = build_display_cache(&self.bodies[idx].kind);
    }

    pub(crate) fn execute_command_inner(&mut self, json: &str) -> Result<String, String> {
        let t0 = Instant::now();
        let op = json_str(json, "op", "");
        let msg = match op.as_str() {
            "preset" => {
                let name = json_str(json, "preset", "starter");
                return self.load_preset(&name);
            }
            "undo" => {
                let Some(prev) = self.undo_stack.pop() else {
                    return Err("Nothing to undo".into());
                };
                let hist = self.undo_ops.pop().unwrap_or(HistoryOp {
                    op: "edit".into(),
                    label: "Edit".into(),
                });
                let cur = self.swap_snapshot(prev);
                self.redo_stack.push(cur);
                self.redo_ops.push(hist);
                "Undo applied".into()
            }
            "redo" => {
                let Some(next) = self.redo_stack.pop() else {
                    return Err("Nothing to redo".into());
                };
                let hist = self.redo_ops.pop().unwrap_or(HistoryOp {
                    op: "edit".into(),
                    label: "Edit".into(),
                });
                let cur = self.swap_snapshot(next);
                self.undo_stack.push(cur);
                self.undo_ops.push(hist);
                "Redo applied".into()
            }
            "create_box" => {
                let [w, d, h] = [("w", 3.0), ("d", 3.0), ("h", 2.0)]
                    .map(|(k, v)| json_f64(json, k, v).clamp(1e-3, 1e4));
                let p = json_position(json, 0.0);
                let from = p - DVec3::new(0.5 * w, 0.5 * d, 0.0);
                let faces =
                    box_faces(from, from + DVec3::new(w, d, h)).map_err(|e| e.to_string())?;
                self.push_undo();
                let id = self.add_body(
                    format!("Box #{}", self.next_id),
                    BodyKind::Surfaces { faces },
                );
                format!("Created Box #{id} ({w:.1}×{d:.1}×{h:.1})")
            }
            "create_cylinder" => {
                let [r, h] =
                    [("r", 1.0), ("h", 3.0)].map(|(k, v)| json_f64(json, k, v).clamp(1e-3, 1e4));
                let circle = NurbsCurve::circle(Axis3::world(json_position(json, 0.0)), r)
                    .map_err(|e| e.to_string())?;
                let faces =
                    extrude_faces(&circle, DVec3::Z * h, true).map_err(|e| e.to_string())?;
                self.push_undo();
                let id = self.add_body(
                    format!("Cylinder #{}", self.next_id),
                    BodyKind::Surfaces { faces },
                );
                format!("Created Cylinder #{id} (R={r:.2}, H={h:.2})")
            }
            "create_sphere" => {
                let r = json_f64(json, "r", 1.8).clamp(1e-3, 1e4);
                let sphere = NurbsSurface::sphere(Axis3::world(json_position(json, r)), r)
                    .map_err(|e| e.to_string())?;
                self.push_undo();
                let id = self.add_body(
                    format!("Sphere #{}", self.next_id),
                    BodyKind::surface(sphere),
                );
                format!("Created Sphere #{id} (R={r:.2})")
            }

            "create_class_a" => {
                let crown_a = json_f64(json, "crown_a", 0.40).clamp(-2.5, 2.5);
                let crown_b = json_f64(json, "crown_b", -0.75).clamp(-2.5, 2.5);
                let cont = json_str(json, "continuity", "G3");
                let fair = json_bool(json, "fair", true);
                let p1 = build_fender_patch(-6.0, 5, 5, crown_a);
                let p2_raw = build_fender_patch(0.4, 7, 5, crown_b);
                let p2 = align_pair_by_name(&p1, &p2_raw, &cont, fair);
                let rep = measure_surface_seam(&p1, EdgeSide::U1, &p2, EdgeSide::U0, false, 40);
                self.push_undo();
                let id = self.add_body(
                    format!("Class-A {cont} Pair"),
                    BodyKind::BezierGroup {
                        patches: vec![p1, p2],
                        continuity: cont.clone(),
                    },
                );
                format!(
                    "Created Class-A {cont} Seam #{id} (G0={:.1e}, G1={:.1e}°, G2={:.1e})",
                    rep.max_position_gap, rep.max_normal_angle_deg, rep.max_cross_curvature_diff
                )
            }
            "align_class_a" => {
                let id = json_u64(json, "id", 0);
                let cont = json_str(json, "continuity", "G3");
                let fair = json_bool(json, "fair", true);
                let mode = json_str(json, "mode", "asymmetric");
                let beta1_raw = json_f64(json, "beta1", 0.0);
                let beta1 = if mode == "collinear" {
                    Some(1.0)
                } else if beta1_raw > 0.05 {
                    Some(beta1_raw.clamp(0.25, 2.5))
                } else {
                    None
                };
                let idx = self.find_idx(id)?;
                self.push_undo();
                if let BodyKind::BezierGroup {
                    patches,
                    continuity,
                } = &mut self.bodies[idx].kind
                {
                    if patches.len() < 2 {
                        return Err("Class-A alignment requires a 2-patch seam body".into());
                    }
                    if mode == "symmetric" && cont != "RAW" {
                        // Symmetric Edge Align: blend shared seam curve to midpoint before enforcing continuity on both sides
                        let dv = patches[0].deg_v().min(patches[1].deg_v());
                        let du0 = patches[0].deg_u();
                        for j in 0..=dv {
                            let mid = (patches[0].cp(du0, j) + patches[1].cp(0, j)) * 0.5;
                            *patches[0].cp_mut(du0, j) = mid;
                            *patches[1].cp_mut(0, j) = mid;
                        }
                    }
                    let aligned =
                        align_pair_with_opts(&patches[0], &patches[1], &cont, fair, beta1);
                    let rep = measure_surface_seam(
                        &patches[0],
                        EdgeSide::U1,
                        &aligned,
                        EdgeSide::U0,
                        false,
                        40,
                    );
                    patches[1] = aligned;
                    *continuity = cont.clone();
                    self.bodies[idx].cache = build_display_cache(&self.bodies[idx].kind);
                    format!(
                        "Aligned Class-A seam #{id} ({mode}, {cont}: G1={:.2e}°, G2={:.2e})",
                        rep.max_normal_angle_deg, rep.max_cross_curvature_diff
                    )
                } else {
                    return Err("Selected body is not a Class-A patch pair".into());
                }
            }
            "fair_class_a" => {
                let id = json_u64(json, "id", 0);
                let lock_rows = json_usize(json, "lock_rows", 3).min(4);
                let reg = json_f64(json, "reg", 1e-10).clamp(1e-12, 1.0);
                let idx = self.find_idx(id)?;
                self.push_undo();
                if let BodyKind::BezierGroup { patches, .. } = &mut self.bodies[idx].kind {
                    let mask = FairingLockMask::all_boundaries(lock_rows);
                    let mut e_before = 0.0_f64;
                    let mut e_after = 0.0_f64;
                    let mut total_free = 0usize;
                    let mut new_patches = Vec::with_capacity(patches.len());
                    for p in patches.iter() {
                        match fair_bezier_surface(p, mask, reg) {
                            Ok(res) => {
                                e_before += res.energy_before;
                                e_after += res.energy_after;
                                total_free += res.free_cv_count;
                                new_patches.push(res.surface);
                            }
                            Err(e) => {
                                self.undo_stack.pop();
                                self.undo_ops.pop();
                                return Err(format!("Thin-plate fairing failed: {e}"));
                            }
                        }
                    }
                    *patches = new_patches;
                    self.bodies[idx].cache = build_display_cache(&self.bodies[idx].kind);
                    let drop_pct = if e_before > 1e-12 {
                        ((e_before - e_after) / e_before) * 100.0
                    } else {
                        0.0
                    };
                    format!(
                        "Faired Class-A #{id} (lock={lock_rows} rows, {total_free} free CVs · E: {e_before:.3} -> {e_after:.3}, -{drop_pct:.1}%)"
                    )
                } else {
                    self.undo_stack.pop();
                    self.undo_ops.pop();
                    return Err(
                        "Select a Class-A Bézier surface (or Promote NURBS -> Class-A first)"
                            .into(),
                    );
                }
            }
            "elevate_class_a" => {
                let id = json_u64(json, "id", 0);
                let target_u = json_usize(json, "deg_u", 0);
                let target_v = json_usize(json, "deg_v", 0);
                let add_u = json_usize(json, "add_u", 0);
                let add_v = json_usize(json, "add_v", 0);
                let idx = self.find_idx(id)?;
                self.push_undo();
                if let BodyKind::BezierGroup { patches, .. } = &mut self.bodies[idx].kind {
                    let mut out = Vec::with_capacity(patches.len());
                    let mut final_du = 0usize;
                    let mut final_dv = 0usize;
                    for p in patches.iter() {
                        let du = if target_u > 0 {
                            target_u.max(p.deg_u()).min(9)
                        } else {
                            (p.deg_u() + add_u).min(9)
                        };
                        let dv = if target_v > 0 {
                            target_v.max(p.deg_v()).min(9)
                        } else {
                            (p.deg_v() + add_v).min(9)
                        };
                        match p.elevate_to(du, dv) {
                            Ok(ep) => {
                                final_du = ep.deg_u();
                                final_dv = ep.deg_v();
                                out.push(ep);
                            }
                            Err(e) => {
                                self.undo_stack.pop();
                                self.undo_ops.pop();
                                return Err(format!("Degree elevation failed: {e}"));
                            }
                        }
                    }
                    *patches = out;
                    self.bodies[idx].cache = build_display_cache(&self.bodies[idx].kind);
                    format!("Elevated Class-A #{id} -> single-span Deg {final_du}×{final_dv}")
                } else {
                    self.undo_stack.pop();
                    self.undo_ops.pop();
                    return Err("Select a Class-A Bézier surface to elevate degree".into());
                }
            }
            "promote_to_class_a" => {
                let id = json_u64(json, "id", 0);
                let deg_u = json_usize(json, "deg_u", 5).clamp(2, 9);
                let deg_v = json_usize(json, "deg_v", 5).clamp(2, 9);
                let idx = self.find_idx(id)?;
                self.push_undo();
                let promoted: Result<Vec<BezierSurface>, String> = match &self.bodies[idx].kind {
                    BodyKind::Surfaces { faces } => faces
                        .iter()
                        .map(|f| {
                            nurbs_to_single_span_bezier(&f.surface, deg_u, deg_v)
                                .map_err(|e| format!("Promotion failed: {e}"))
                        })
                        .collect(),
                    BodyKind::BezierGroup { patches, .. } => patches
                        .iter()
                        .map(|p| {
                            p.elevate_to(deg_u.max(p.deg_u()), deg_v.max(p.deg_v()))
                                .map_err(|e| format!("Elevation failed: {e}"))
                        })
                        .collect(),
                    _ => Err("Select a NURBS or Class-A surface sheet to promote".into()),
                };
                match promoted {
                    Ok(patches) => {
                        let np = patches.len();
                        let du = patches[0].deg_u();
                        let dv = patches[0].deg_v();
                        self.bodies[idx].kind = BodyKind::BezierGroup {
                            patches,
                            continuity: "G2".into(),
                        };
                        self.bodies[idx].cache = build_display_cache(&self.bodies[idx].kind);
                        format!(
                            "Promoted #{id} -> Class-A Single-Span Bézier ({np} patch(es), Deg {du}×{dv})"
                        )
                    }
                    Err(e) => {
                        self.undo_stack.pop();
                        self.undo_ops.pop();
                        return Err(e);
                    }
                }
            }
            "match_class_a_pair" => {
                let target_id = json_u64(json, "target_id", 0);
                let slave_id = json_u64(json, "slave_id", 0);
                let cont_str = json_str(json, "continuity", "G2");
                let level = match cont_str.as_str() {
                    "G0" => Continuity::G0,
                    "G1" => Continuity::G1,
                    "G3" => Continuity::G3,
                    _ => Continuity::G2,
                };
                let beta1_raw = json_f64(json, "beta1", 0.0);
                let beta2 = json_f64(json, "beta2", 0.0).clamp(-2.0, 2.0);
                let beta3 = json_f64(json, "beta3", 0.0).clamp(-2.0, 2.0);
                let fair_interior = json_bool(json, "fair", true);
                let lock_opposite_edge = json_bool(json, "lock_opposite", true);

                let ti = self.find_idx(target_id)?;
                let si = self.find_idx(slave_id)?;
                if ti == si {
                    return Err("Select two distinct surface bodies to match across bodies".into());
                }

                // Extract target & slave Class-A Bezier patches (auto-promoting NURBS sheets cleanly)
                let target_patches: Vec<BezierSurface> = match &self.bodies[ti].kind {
                    BodyKind::BezierGroup { patches, .. } if !patches.is_empty() => patches.clone(),
                    BodyKind::Surfaces { faces } if !faces.is_empty() => faces
                        .iter()
                        .map(|f| {
                            nurbs_to_single_span_bezier(&f.surface, 5, 5)
                                .map_err(|e| format!("{e}"))
                        })
                        .collect::<Result<Vec<_>, _>>()?,
                    _ => return Err("Target body must be a Class-A Bézier or NURBS surface".into()),
                };
                let mut slave_patches: Vec<BezierSurface> = match &self.bodies[si].kind {
                    BodyKind::BezierGroup { patches, .. } if !patches.is_empty() => patches.clone(),
                    BodyKind::Surfaces { faces } if !faces.is_empty() => faces
                        .iter()
                        .map(|f| {
                            nurbs_to_single_span_bezier(
                                &f.surface,
                                level.recommended_class_a_degree().max(5),
                                5,
                            )
                            .map_err(|e| format!("{e}"))
                        })
                        .collect::<Result<Vec<_>, _>>()?,
                    _ => return Err("Slave body must be a Class-A Bézier or NURBS surface".into()),
                };

                // Auto-detect closest patch pair & boundary edges across Target <-> Slave
                let mut best = (
                    0usize,
                    0usize,
                    EdgeSide::U1,
                    EdgeSide::U0,
                    false,
                    f64::INFINITY,
                );
                for (pi, tp) in target_patches.iter().enumerate() {
                    for (pj, sp) in slave_patches.iter().enumerate() {
                        let (ea, eb, flip, gap) = detect_closest_surface_seam(tp, sp);
                        if gap < best.5 {
                            best = (pi, pj, ea, eb, flip, gap);
                        }
                    }
                }
                let (pi, pj, ea, eb, flip, _) = best;
                let opts = SurfaceAlignOptions {
                    auto_elevate: true,
                    flip_seam_dir: flip,
                    beta1: if beta1_raw > 0.05 {
                        Some(beta1_raw.clamp(0.25, 2.5))
                    } else {
                        None
                    },
                    beta2,
                    beta3,
                    fair_interior,
                    lock_opposite_edge,
                };
                let aligned = align_bezier_surface(
                    &target_patches[pi],
                    ea,
                    &slave_patches[pj],
                    eb,
                    level,
                    opts,
                )
                .map_err(|e| format!("Surface match failed: {e}"))?;
                let rep = measure_parametric_seam(&target_patches[pi], ea, &aligned, eb, flip, 36);

                self.push_undo();
                slave_patches[pj] = aligned;
                self.bodies[si].kind = BodyKind::BezierGroup {
                    patches: slave_patches,
                    continuity: cont_str.clone(),
                };
                self.bodies[si].cache = build_display_cache(&self.bodies[si].kind);
                format!(
                    "Matched #{slave_id} ({eb:?}) -> #{target_id} ({ea:?}) at {cont_str}: gap={:.2e}, G1={:.2e}°, G2={:.2e}",
                    rep.summary.max_position_gap,
                    rep.summary.max_normal_angle_deg,
                    rep.summary.max_normal_curvature_diff
                )
            }
            "translate" => {
                let ids = target_ids_from_json(json);
                let delta = DVec3::new(
                    json_f64(json, "dx", 0.0),
                    json_f64(json, "dy", 0.0),
                    json_f64(json, "dz", 0.0),
                );
                if ids.is_empty() {
                    return Err("No body id provided for move".into());
                }
                let mut indices = Vec::with_capacity(ids.len());
                for id in &ids {
                    indices.push(self.find_idx(*id)?);
                }
                self.push_undo();
                for idx in self.with_inside(indices) {
                    self.bodies[idx].kind.translate(delta);
                    self.bodies[idx].carry(|p| p + delta);
                    self.bodies[idx].cache = build_display_cache(&self.bodies[idx].kind);
                }
                if ids.len() == 1 {
                    format!(
                        "Moved #{} by ({:.2}, {:.2}, {:.2})",
                        ids[0], delta.x, delta.y, delta.z
                    )
                } else {
                    format!(
                        "Moved {} bodies by ({:.2}, {:.2}, {:.2})",
                        ids.len(),
                        delta.x,
                        delta.y,
                        delta.z
                    )
                }
            }
            "rotate" => {
                let ids = target_ids_from_json(json);
                let axis_str = json_str(json, "axis", "z");
                let deg = json_f64(json, "deg", 90.0).clamp(-360.0, 360.0);
                let axis = json_axis(&axis_str);
                if ids.is_empty() {
                    return Err("No body id provided for rotate".into());
                }
                let mut indices = Vec::with_capacity(ids.len());
                let mut pivot_sum = DVec3::ZERO;
                for id in &ids {
                    let idx = self.find_idx(*id)?;
                    pivot_sum +=
                        (self.bodies[idx].cache.aabb_min + self.bodies[idx].cache.aabb_max) * 0.5;
                    indices.push(idx);
                }
                let middle = pivot_sum / (indices.len() as f64);
                let pivot = DVec3::new(
                    json_f64(json, "px", middle.x),
                    json_f64(json, "py", middle.y),
                    json_f64(json, "pz", middle.z),
                );
                self.push_undo();
                for idx in self.with_inside(indices) {
                    self.bodies[idx].kind.rotate(pivot, axis, deg.to_radians());
                    self.bodies[idx].carry(|p| pivot + rotated(p - pivot, axis, deg.to_radians()));
                    self.bodies[idx].cache = build_display_cache(&self.bodies[idx].kind);
                }
                if ids.len() == 1 {
                    format!(
                        "Rotated #{} by {deg:+.1}° around {} axis",
                        ids[0],
                        axis_str.to_uppercase()
                    )
                } else {
                    format!(
                        "Rotated {} bodies by {deg:+.1}° around {}",
                        ids.len(),
                        axis_str.to_uppercase()
                    )
                }
            }
            "scale" => {
                let ids = target_ids_from_json(json);
                let factor = DVec3::new(
                    json_f64(json, "sx", 1.0).clamp(0.05, 20.0),
                    json_f64(json, "sy", 1.0).clamp(0.05, 20.0),
                    json_f64(json, "sz", 1.0).clamp(0.05, 20.0),
                );
                if ids.is_empty() {
                    return Err("No body id provided for scale".into());
                }
                let mut indices = Vec::with_capacity(ids.len());
                let mut pivot_sum = DVec3::ZERO;
                for id in &ids {
                    let idx = self.find_idx(*id)?;
                    pivot_sum +=
                        (self.bodies[idx].cache.aabb_min + self.bodies[idx].cache.aabb_max) * 0.5;
                    indices.push(idx);
                }
                let middle = pivot_sum / (indices.len() as f64);
                let pivot = DVec3::new(
                    json_f64(json, "px", middle.x),
                    json_f64(json, "py", middle.y),
                    json_f64(json, "pz", middle.z),
                );
                self.push_undo();
                for idx in self.with_inside(indices) {
                    self.bodies[idx].kind.scale(pivot, factor);
                    self.bodies[idx].carry(|p| scaled(p, pivot, factor));
                    self.bodies[idx].cache = build_display_cache(&self.bodies[idx].kind);
                }
                if ids.len() == 1 {
                    format!(
                        "Scaled #{} by ({:.2}, {:.2}, {:.2})",
                        ids[0], factor.x, factor.y, factor.z
                    )
                } else {
                    format!(
                        "Scaled {} bodies by ({:.2}, {:.2}, {:.2})",
                        ids.len(),
                        factor.x,
                        factor.y,
                        factor.z
                    )
                }
            }
            "duplicate" => {
                let ids = target_ids_from_json(json);
                let shift = DVec3::new(
                    json_f64(json, "dx", 1.2),
                    json_f64(json, "dy", 0.0),
                    json_f64(json, "dz", 0.0),
                );
                if ids.is_empty() {
                    return Err("No body id provided for duplicate".into());
                }
                let mut clones = Vec::with_capacity(ids.len());
                for id in &ids {
                    let idx = self.find_idx(*id)?;
                    let mut cloned = self.bodies[idx].clone();
                    let new_id = self.alloc_id();
                    cloned.id = new_id;
                    cloned.locked = false;
                    cloned.inside = None;
                    cloned.name = format!("{} Copy", cloned.name);
                    cloned.color = self.next_color();
                    cloned.kind.translate(shift);
                    cloned.cache = build_display_cache(&cloned.kind);
                    clones.push(cloned);
                }
                self.push_undo();
                let n = clones.len();
                let first_new = clones[0].id;
                self.bodies.extend(clones);
                if n == 1 {
                    format!("Duplicated #{} -> #{first_new}", ids[0])
                } else {
                    format!("Duplicated {n} bodies")
                }
            }
            "delete" => {
                let ids = target_ids_from_json(json);
                if ids.is_empty() {
                    return Err("No body id provided for delete".into());
                }
                for id in &ids {
                    let _ = self.find_idx(*id)?;
                }
                self.push_undo();
                self.bodies.retain(|b| !ids.contains(&b.id));
                if ids.len() == 1 {
                    format!("Deleted body #{}", ids[0])
                } else {
                    format!("Deleted {} bodies", ids.len())
                }
            }
            "set_visible" => {
                let id = json_u64(json, "id", 0);
                let vis = json_bool(json, "visible", true);
                let idx = self.find_idx(id)?;
                self.bodies[idx].visible = vis;
                format!("{} #{}", if vis { "Shown" } else { "Hidden" }, id)
            }
            "set_locked" => {
                let id = json_u64(json, "id", 0);
                let locked = json_bool(json, "locked", false);
                let idx = self.find_idx(id)?;
                self.bodies[idx].locked = locked;
                format!("{} #{}", if locked { "Locked" } else { "Unlocked" }, id)
            }
            "group" => {
                let ids = target_ids_from_json(json);
                if ids.is_empty() {
                    return Err("Select one or more bodies to group".into());
                }
                let raw_name = json_str(json, "name", "");
                let gname = if raw_name.trim().is_empty() {
                    let existing = self
                        .bodies
                        .iter()
                        .filter_map(|b| b.group.as_deref())
                        .collect::<std::collections::HashSet<_>>()
                        .len();
                    format!("Group {}", existing + 1)
                } else {
                    raw_name.trim().to_string()
                };
                self.push_undo();
                let mut count = 0usize;
                for b in &mut self.bodies {
                    if ids.contains(&b.id) {
                        b.group = Some(gname.clone());
                        count += 1;
                    }
                }
                format!("Grouped {count} body(s) into '{gname}'")
            }
            "ungroup" => {
                let ids = target_ids_from_json(json);
                if ids.is_empty() {
                    return Err("Select bodies to ungroup".into());
                }
                self.push_undo();
                let mut count = 0usize;
                for b in &mut self.bodies {
                    if ids.contains(&b.id) && b.group.is_some() {
                        b.group = None;
                        count += 1;
                    }
                }
                format!("Ungrouped {count} body(s)")
            }
            "hide_selected" => {
                let ids = target_ids_from_json(json);
                if ids.is_empty() {
                    return Err("Nothing selected to hide".into());
                }
                self.push_undo();
                for b in &mut self.bodies {
                    if ids.contains(&b.id) {
                        b.visible = false;
                    }
                }
                format!("Hidden {} body(s) (Alt+H to unhide all)", ids.len())
            }
            "show_all" => {
                self.push_undo();
                for b in &mut self.bodies {
                    b.visible = true;
                }
                "Unhid all bodies".into()
            }
            "isolate" => {
                let ids = target_ids_from_json(json);
                if ids.is_empty() {
                    return Err("Select one or more bodies to isolate".into());
                }
                let others_already_hidden = self
                    .bodies
                    .iter()
                    .filter(|b| !ids.contains(&b.id) && b.inside.is_none())
                    .all(|b| !b.visible);
                self.push_undo();
                if others_already_hidden {
                    for b in &mut self.bodies {
                        b.visible = true;
                    }
                    "Exited Isolate mode — all bodies visible".into()
                } else {
                    for b in &mut self.bodies {
                        b.visible = b.inside.is_some() || ids.contains(&b.id);
                    }
                    format!(
                        "Isolated {} body(s) (press . again to restore all)",
                        ids.len()
                    )
                }
            }
            "rename" => {
                let id = json_u64(json, "id", 0);
                let name = json_str(json, "name", "Body").trim().to_string();
                let name = if name.is_empty() {
                    "Body".to_string()
                } else {
                    name
                };
                let idx = self.find_idx(id)?;
                self.push_undo();
                self.bodies[idx].name = name.clone();
                format!("Renamed #{id} -> {name}")
            }
            "set_color" => {
                let id = json_u64(json, "id", 0);
                let r = json_f64(json, "r", 0.54).clamp(0.05, 1.0) as f32;
                let g = json_f64(json, "g", 0.62).clamp(0.05, 1.0) as f32;
                let b = json_f64(json, "b", 0.72).clamp(0.05, 1.0) as f32;
                let idx = self.find_idx(id)?;
                self.push_undo();
                self.bodies[idx].color = [r, g, b];
                format!("Updated appearance color of '{}'", self.bodies[idx].name)
            }
            "set_material" => {
                let mut ids = json_u64_array(json, "ids");
                if ids.is_empty() {
                    let single = json_u64(json, "id", 0);
                    if single != 0 {
                        ids.push(single);
                    }
                }
                if ids.is_empty() {
                    return Err("set_material requires 'id' or 'ids'".into());
                }
                let mat_key = json_str(json, "material", "");
                let preset = if !mat_key.is_empty() {
                    PbrMaterialPreset::from_key(&mat_key)
                        .ok_or_else(|| format!("Unknown PBR material preset '{mat_key}'"))?
                } else {
                    PbrMaterialPreset::from_id(json_u64(json, "material_id", 0) as u8)
                };
                let keep_color = json_bool(json, "keep_color", false);
                let mut indices = Vec::with_capacity(ids.len());
                for id in &ids {
                    indices.push(self.find_idx(*id)?);
                }
                self.push_undo();
                for idx in &indices {
                    self.bodies[*idx].material = preset;
                    if !keep_color && let Some(rgb) = preset.default_rgb() {
                        self.bodies[*idx].color = rgb;
                    }
                }
                if indices.len() == 1 {
                    format!(
                        "Applied PBR material '{}' to '{}'",
                        preset.label(),
                        self.bodies[indices[0]].name
                    )
                } else {
                    format!(
                        "Applied PBR material '{}' to {} bodies",
                        preset.label(),
                        indices.len()
                    )
                }
            }
            // ======================== Phase 2: First-Class 3D Curves & Direct Modeling ========================
            "create_curve" => {
                let kind = json_str(json, "kind", "spline");
                let frame = cplane_frame_from_json(json);
                let failed = |e| format!("Create Curve failed: {e:?}");
                let size = |key: &str, default: f64| json_f64(json, key, default).clamp(1e-3, 1e4);
                let points = json_points(json, "points3");
                let (curve, closed, label) = match kind.as_str() {
                    "circle" => {
                        let r = size("r", 1.6);
                        (
                            NurbsCurve::circle(frame, r).map_err(failed)?,
                            true,
                            format!("Circle R{r:.2}"),
                        )
                    }
                    "rect" | "rectangle" => {
                        let w = size("w", 3.6);
                        let h = size("h", 2.4);
                        let corner = json_f64(json, "corner", 0.0).clamp(0.0, 0.5 * w.min(h));
                        let c = NurbsCurve::rectangle(frame, w, h, corner).map_err(failed)?;
                        (c, true, format!("Rect {w:.1}×{h:.1}"))
                    }
                    "polygon" => {
                        let sides = json_u64(json, "sides", 6).clamp(3, 64) as usize;
                        let mut r = size("r", 1.8);
                        if json_str(json, "measure", "corners") == "sides" {
                            r /= (TAU / 2.0 / sides as f64).cos();
                        }
                        let c = NurbsCurve::polygon(frame, r, sides).map_err(failed)?;
                        (c, true, format!("Polygon, {sides} sides"))
                    }
                    "ellipse" => {
                        let r = size("r", 1.8);
                        let r2 = size("r2", 1.1);
                        let c = NurbsCurve::ellipse(frame, r, r2).map_err(failed)?;
                        (c, true, format!("Ellipse {:.1}×{:.1}", 2.0 * r, 2.0 * r2))
                    }
                    "slot" => {
                        let len = size("len", 4.2);
                        let w = size("w", 1.4).min(len * 0.999);
                        (
                            NurbsCurve::rectangle(frame, len, w, 0.5 * w).map_err(failed)?,
                            true,
                            format!("Slot {len:.1}×{w:.1}"),
                        )
                    }
                    "line" | "polyline" if points.len() > 1 => {
                        let closed = json_bool(json, "closed", false) && points.len() > 2;
                        let mut points = points;
                        if closed {
                            points.push(points[0]);
                        }
                        let name = if points.len() > 2 { "Polyline" } else { "Line" };
                        (
                            curve_ops::through(&points, 1)?,
                            closed,
                            format!("{name} #{}", self.next_id),
                        )
                    }
                    "polyline" => return Err("A polyline needs at least two points".into()),
                    "spline" if points.len() > 1 => {
                        let closed = json_bool(json, "closed", false) && points.len() > 2;
                        let curve = if json_str(json, "by", "through") == "control" {
                            let degree = json_u64(json, "degree", 3).clamp(1, 9) as usize;
                            NurbsCurve::controlled_by(&points, degree, closed).map_err(failed)?
                        } else if closed {
                            NurbsCurve::closed_through(&points).map_err(failed)?
                        } else {
                            curve_ops::through(&points, 3)?
                        };
                        (curve, closed, format!("Spline #{}", self.next_id))
                    }
                    "line" => {
                        let pts2 = json_vec2_array(json, "points");
                        let c = if pts2.len() >= 2 {
                            let pts3: Vec<DVec3> = pts2
                                .iter()
                                .map(|p| frame.origin + p.x * frame.x_axis + p.y * frame.y_axis)
                                .collect();
                            curve_ops::through(&pts3, 1)?
                        } else {
                            let len = size("len", 4.0);
                            NurbsCurve::line(
                                frame.origin - frame.x_axis * (0.5 * len),
                                frame.origin + frame.x_axis * (0.5 * len),
                            )
                            .map_err(failed)?
                        };
                        (c, false, format!("Line #{}", self.next_id))
                    }
                    "arc" => {
                        let r = size("r", 2.0);
                        let deg = json_f64(json, "sweep_deg", 120.0).clamp(0.1, 359.9);
                        let c = NurbsCurve::arc(frame, r, 0.0, deg.to_radians()).map_err(failed)?;
                        (c, false, format!("Arc {deg:.0}°"))
                    }
                    "helix" => {
                        let r = size("r", 1.2);
                        let pitch = size("pitch", 1.2);
                        let turns = json_f64(json, "turns", 2.0).clamp(0.05, 200.0);
                        let spec = HelixSpec {
                            axis: frame,
                            radius_start: r,
                            radius_end: (r + json_f64(json, "widen", 0.0)).max(1e-3),
                            pitch,
                            turns,
                            right_handed: !json_bool(json, "left", false),
                        };
                        (
                            NurbsCurve::helix(spec).map_err(failed)?,
                            false,
                            format!("Helix {turns:.1}T"),
                        )
                    }
                    _ => {
                        let pts2 = json_vec2_array(json, "points");
                        let c = if pts2.len() >= 3 {
                            let pts3: Vec<DVec3> = pts2
                                .iter()
                                .map(|p| frame.origin + p.x * frame.x_axis + p.y * frame.y_axis)
                                .collect();
                            curve_ops::through(&pts3, 3)?
                        } else {
                            let span = size("len", 4.6);
                            let amp = json_f64(json, "amp", 0.9).clamp(0.0, 6.0);
                            curve_ops::wave(frame, span, amp)?
                        };
                        (c, false, format!("Spline #{}", self.next_id))
                    }
                };
                self.push_undo();
                let id = self.add_body(label.clone(), BodyKind::Curve3D { curve, closed });
                format!(
                    "Created {label}{}",
                    if label.contains('#') {
                        String::new()
                    } else {
                        format!(" #{id}")
                    }
                )
            }
            "extrude_curve" => {
                let (idx, curve) = self.curve_of(json, "id")?;
                let depth = json_f64(json, "depth", 2.0).clamp(-1e4, 1e4);
                let lean = json_f64(json, "draft_deg", 0.0).clamp(0.0, 80.0);
                let ends = json_bool(json, "solid", true) && curve_ops::is_closed(&curve);
                let way =
                    extrude_dir(json).unwrap_or_else(|| curve_ops::natural_way(&curve)) * depth;
                let both = json_bool(json, "symmetric", false);
                let start = if both {
                    curve_ops::mapped(&curve, |p| p - way * 0.5)
                } else {
                    curve
                };
                let faces = surface_ops::extrude(&start, way, lean.to_radians(), ends)
                    .map_err(|e| format!("Extrude failed: {e}"))?;
                let (id, name) = (
                    self.bodies[idx].id,
                    format!("{} Extruded", self.bodies[idx].name),
                );
                let n = faces.len();
                self.push_undo();
                let new_id = self.add_body(name, BodyKind::Surfaces { faces });
                format!("Extruded Curve #{id} -> #{new_id} (depth {depth:.2}, {n} face(s))")
            }
            "revolve_curve" => {
                let (idx, curve) = self.curve_of(json, "id")?;
                let axis_str = json_str(json, "axis", "z");
                let angle = json_f64(json, "angle_deg", 360.0).clamp(-360.0, 360.0);
                let ends = json_bool(json, "solid", true) && curve_ops::is_closed(&curve);
                let axis = json_axis(&axis_str);
                let origin = DVec3::new(
                    json_f64(json, "px", 0.0),
                    json_f64(json, "py", 0.0),
                    json_f64(json, "pz", 0.0),
                );
                let faces = revolve_faces(&curve, origin, axis, angle.to_radians(), ends)
                    .map_err(|e| format!("Revolve failed: {e}"))?;
                let (id, name) = (
                    self.bodies[idx].id,
                    format!("{} Revolved", self.bodies[idx].name),
                );
                self.push_undo();
                let new_id = self.add_body(name, BodyKind::Surfaces { faces });
                format!(
                    "Revolved Curve #{id} ({angle:.0}° around {}) -> #{new_id}",
                    axis_str.to_uppercase()
                )
            }
            "split_curve" => {
                let (idx, curve) = self.curve_of(json, "id")?;
                let share = json_f64(json, "t", 0.5).clamp(0.001, 0.999);
                let (t0, t1) = curve.domain();
                let (left, right) = curve
                    .split(t0 + share * (t1 - t0))
                    .map_err(|e| format!("Split failed: {e}"))?;
                let (id, name) = (self.bodies[idx].id, self.bodies[idx].name.clone());
                self.push_undo();
                self.bodies[idx].name = format!("{name} [A]");
                self.set_curve(idx, left);
                let new_id = self.add_body(
                    format!("{name} [B]"),
                    BodyKind::Curve3D {
                        curve: right,
                        closed: false,
                    },
                );
                format!("Split Curve #{id} at t={share:.2} -> #{id} & #{new_id}")
            }
            "trim_curve" => {
                let (idx, curve) = self.curve_of(json, "id")?;
                let id = self.bodies[idx].id;
                let cutters = json_u64_array(json, "by");
                let others: Vec<NurbsCurve> = self
                    .bodies
                    .iter()
                    .filter(|b| b.id != id && cutters.contains(&b.id))
                    .filter_map(|b| match &b.kind {
                        BodyKind::Curve3D { curve, .. } => Some(curve.clone()),
                        _ => None,
                    })
                    .collect();
                let mut left =
                    curve_ops::trim(&curve, &others, json_f64(json, "t", 0.5).clamp(0.0, 1.0))?
                        .into_iter();
                let name = self.bodies[idx].name.clone();
                self.push_undo();
                match left.next() {
                    Some(first) => self.set_curve(idx, first),
                    None => return Err("Nothing would be left of the curve".into()),
                }
                for curve in left {
                    self.add_body(
                        format!("{name} [B]"),
                        BodyKind::Curve3D {
                            curve,
                            closed: false,
                        },
                    );
                }
                format!("Trimmed {name}")
            }
            "extend_curve" => {
                let (idx, curve) = self.curve_of(json, "id")?;
                if curve_ops::is_closed(&curve) {
                    return Err("A closed curve has no ends".into());
                }
                let length = json_f64(json, "length", 1.0).clamp(1e-3, 1e4);
                let mode = match json_str(json, "shape", "natural").as_str() {
                    "line" => CurveExtendMode::Linear,
                    "arc" => CurveExtendMode::Circular,
                    _ => CurveExtendMode::Natural,
                };
                let side = json_str(json, "end", "end");
                let mut longer = curve;
                for (name, end) in [("start", CurveEnd::Start), ("end", CurveEnd::End)] {
                    if side == name || side == "both" {
                        longer = extend_curve(&longer, end, length, mode)
                            .map_err(|e| format!("Extend failed: {e}"))?;
                    }
                }
                self.push_undo();
                self.set_curve(idx, longer);
                format!("Extended {} by {length:.2}", self.bodies[idx].name)
            }
            "round_curves" => {
                let radius = json_f64(json, "radius", 0.3).clamp(1e-4, 1e4);
                let mode = match json_str(json, "section", "arc").as_str() {
                    "g2" => CurveFilletMode::CurvatureG2 {
                        radius,
                        form_factor: 1.0,
                    },
                    _ => CurveFilletMode::CircularG1 { radius },
                };
                match self.curves_of(json).as_slice() {
                    [(id, curve)] => {
                        let (curve, n) = curve_ops::round_corners(curve, mode)?;
                        let idx = self.find_idx(*id)?;
                        self.push_undo();
                        self.set_curve(idx, curve);
                        format!(
                            "Rounded {n} corner(s) of {} (R={radius:.2})",
                            self.bodies[idx].name
                        )
                    }
                    [(ia, a), (ib, b)] => {
                        let [a, round, b] = curve_ops::round_between(a, b, mode)?;
                        let (i, j) = (self.find_idx(*ia)?, self.find_idx(*ib)?);
                        let whole = json_bool(json, "join", true);
                        let one = if whole {
                            let c = join_nurbs_curves(&[&a, &round, &b], 1e-5);
                            Some(c.map_err(|e| format!("The curves could not be joined: {e}"))?)
                        } else {
                            None
                        };
                        self.push_undo();
                        if let Some(curve) = one {
                            self.set_curve(i, curve);
                            self.bodies.remove(j);
                        } else {
                            self.set_curve(i, a);
                            self.set_curve(j, b);
                            let name = format!("Corner #{}", self.next_id);
                            self.add_body(
                                name,
                                BodyKind::Curve3D {
                                    curve: round,
                                    closed: false,
                                },
                            );
                        }
                        format!("Rounded the corner between #{ia} and #{ib} (R={radius:.2})")
                    }
                    _ => return Err("Select a curve with corners, or two curves that meet".into()),
                }
            }
            "join_curves" => {
                let ids = target_ids_from_json(json);
                let tol = json_f64(json, "tol", 0.15).clamp(1e-4, 2.0);
                let mut curve_indices = Vec::new();
                let mut curves = Vec::new();
                for id in &ids {
                    if let Ok(idx) = self.find_idx(*id)
                        && let BodyKind::Curve3D { curve, .. } = &self.bodies[idx].kind
                    {
                        curve_indices.push(*id);
                        curves.push(curve.clone());
                    }
                }
                if curves.len() < 2 {
                    return Err("Select 2 or more touching 3D Curves to join".into());
                }
                let refs: Vec<&NurbsCurve> = curves.iter().collect();
                let joined = join_nurbs_curves(&refs, tol)
                    .map_err(|e| format!("Join Curves failed: {e:?}"))?;
                let (t0, t1) = joined.domain();
                let is_closed =
                    (joined.evaluate(t0).point - joined.evaluate(t1).point).length() < tol;
                self.push_undo();
                let new_id = self.add_body(
                    format!("Joined Curve #{}", self.next_id),
                    BodyKind::Curve3D {
                        curve: joined,
                        closed: is_closed,
                    },
                );
                self.bodies.retain(|b| !curve_indices.contains(&b.id));
                format!(
                    "Joined {} curves -> {} Curve #{new_id}",
                    curve_indices.len(),
                    if is_closed { "Closed" } else { "Open" }
                )
            }
            "flip_curve" => {
                let ids = target_ids_from_json(json);
                let mut flipped = 0usize;
                self.push_undo();
                for id in &ids {
                    if let Ok(idx) = self.find_idx(*id)
                        && let BodyKind::Curve3D { curve, .. } = &mut self.bodies[idx].kind
                    {
                        *curve = curve.reverse();
                        self.bodies[idx].cache = build_display_cache(&self.bodies[idx].kind);
                        flipped += 1;
                    }
                }
                if flipped == 0 {
                    self.undo_stack.pop();
                    self.undo_ops.pop();
                    return Err("Select one or more 3D Curves to flip direction".into());
                }
                format!("Reversed direction of {flipped} 3D Curve(s)")
            }
            "extract_edge_curve" => {
                let idx = self.find_idx(json_u64(json, "id", 0))?;
                let body = &self.bodies[idx];
                let faces = body.kind.faces();
                let edges = json_usize_array(json, "edges");
                let picked = edges
                    .iter()
                    .filter_map(|e| body.cache.edges_meta.iter().find(|m| m.edge_index == *e));
                let curves: Vec<NurbsCurve> = picked
                    .map(|e| edge_curve(&faces, e))
                    .collect::<Result<_, _>>()
                    .map_err(|e| e.to_string())?;
                if curves.is_empty() {
                    return Err("Select one or more edges of a surface".into());
                }
                // Edges that follow one another become one curve.
                let near = (body.cache.aabb_max - body.cache.aabb_min).length() * 1e-4;
                let joined = match curves.as_slice() {
                    [one] => Ok(one.clone()),
                    _ => join_nurbs_curves(&curves.iter().collect::<Vec<_>>(), near),
                };
                let curves = joined.map_or(curves, |c| vec![c]);
                let name = format!("{} Edge", body.name);
                let n = curves.len();
                self.push_undo();
                for curve in curves {
                    let closed = curve_ops::is_closed(&curve);
                    self.add_body(name.clone(), BodyKind::Curve3D { curve, closed });
                }
                format!("Made {n} curve(s) from {} edge(s)", edges.len())
            }
            "offset_curve" => {
                let (idx, curve) = self.curve_of(json, "id")?;
                let distance = json_f64(json, "distance", 0.4).clamp(-1e4, 1e4);
                if distance.abs() < 1e-6 {
                    return Err("The distance must not be zero".into());
                }
                let curve = curve_ops::offset(&curve, distance)
                    .map_err(|e| format!("Offset failed: {e}"))?;
                let closed = curve_ops::is_closed(&curve);
                let (id, name) = (
                    self.bodies[idx].id,
                    format!("{} Offset {distance:+.2}", self.bodies[idx].name),
                );
                self.push_undo();
                let new_id = self.add_body(name, BodyKind::Curve3D { curve, closed });
                format!("Offset Curve #{id} by {distance:+.2} -> Curve #{new_id}")
            }
            "bridge_curves" => {
                let [(ia, a), (ib, b)] = &self.curves_of(json)[..] else {
                    return Err("Select two curves (Shift+Click)".into());
                };
                let level = match json_str(json, "continuity", "G2").as_str() {
                    "G0" => CurveContinuity::G0,
                    "G1" => CurveContinuity::G1,
                    "G3" => CurveContinuity::G3,
                    _ => CurveContinuity::G2,
                };
                let strength = json_f64(json, "strength", 1.0).clamp(0.1, 5.0);
                let curve = curve_ops::bridge(a, b, level, strength)
                    .map_err(|e| format!("Bridge failed: {e}"))?;
                let text = format!("between #{ia} and #{ib} ({level:?})");
                self.push_undo();
                let id = self.add_body(
                    format!("Bridge #{}", self.next_id),
                    BodyKind::Curve3D {
                        curve,
                        closed: false,
                    },
                );
                format!("Made Curve #{id} {text}")
            }
            "rebuild_curve" => {
                let (idx, curve) = self.curve_of(json, "id")?;
                let degree = json_usize(json, "degree", 3).clamp(1, 9);
                let spans = json_usize(json, "spans", 6).clamp(1, 64);
                let r = rebuild_curve(&curve, degree, spans, Parameterization::ChordLength)
                    .map_err(|e| format!("Rebuild failed: {e}"))?;
                self.push_undo();
                self.set_curve(idx, r.curve);
                let name = &self.bodies[idx].name;
                format!(
                    "Rebuilt {name} (degree {degree}, {spans} spans, off by {:.1e})",
                    r.max_position_deviation
                )
            }
            "move_cv" => {
                let id = json_u64(json, "id", 0);
                let mut cv_indices = json_usize_array(json, "cv_indices");
                if cv_indices.is_empty() {
                    cv_indices.push(json_usize(json, "cv_index", 0));
                } else {
                    cv_indices.sort_unstable();
                    cv_indices.dedup();
                }
                let delta = DVec3::new(
                    json_f64(json, "dx", 0.0),
                    json_f64(json, "dy", 0.0),
                    json_f64(json, "dz", 0.0),
                );
                let idx = self.find_idx(id)?;
                self.push_undo();
                let mut moved = 0usize;
                for &ci in &cv_indices {
                    match self.bodies[idx].kind.move_cv(ci, delta) {
                        Ok(()) => moved += 1,
                        Err(e) if moved == 0 => {
                            self.undo_stack.pop();
                            self.undo_ops.pop();
                            return Err(e);
                        }
                        Err(_) => {}
                    }
                }
                self.bodies[idx].cache = build_display_cache(&self.bodies[idx].kind);
                if moved == 1 {
                    format!(
                        "Moved CV #{} on #{id} by ({:.2}, {:.2}, {:.2})",
                        cv_indices[0], delta.x, delta.y, delta.z
                    )
                } else {
                    format!(
                        "Moved {moved} CVs on #{id} by ({:.2}, {:.2}, {:.2})",
                        delta.x, delta.y, delta.z
                    )
                }
            }
            "mirror" => {
                let ids = target_ids_from_json(json);
                if ids.is_empty() {
                    return Err("Select one or more objects to mirror".into());
                }
                let plane = json_str(json, "plane", "yz");
                let keep = json_bool(json, "keep_original", true);
                let (origin, normal) = match plane.as_str() {
                    "xz" | "y" => (DVec3::ZERO, DVec3::Y),
                    "xy" | "z" => (DVec3::ZERO, DVec3::Z),
                    "custom" => {
                        let at = |k: [&str; 3]| {
                            DVec3::new(
                                json_f64(json, k[0], 0.0),
                                json_f64(json, k[1], 0.0),
                                json_f64(json, k[2], 0.0),
                            )
                        };
                        let n = at(["nx", "ny", "nz"]);
                        (
                            at(["ox", "oy", "oz"]),
                            if n.length_squared() > 1e-12 {
                                n.normalize()
                            } else {
                                DVec3::X
                            },
                        )
                    }
                    _ => (DVec3::ZERO, DVec3::X),
                };
                let mut indices = Vec::with_capacity(ids.len());
                for id in &ids {
                    indices.push(self.find_idx(*id)?);
                }
                self.push_undo();
                if keep {
                    for idx in indices {
                        let mut copy = self.bodies[idx].clone();
                        copy.kind.mirror(origin, normal);
                        copy.id = self.alloc_id();
                        copy.locked = false;
                        copy.inside = None;
                        copy.name = format!("{} Mirror", copy.name);
                        copy.color = self.next_color();
                        copy.cache = build_display_cache(&copy.kind);
                        self.bodies.push(copy);
                    }
                } else {
                    for idx in self.with_inside(indices) {
                        let b = &mut self.bodies[idx];
                        b.kind.mirror(origin, normal);
                        b.cache = build_display_cache(&b.kind);
                        b.carry(|p| origin + reflected(p - origin, normal));
                    }
                }
                format!(
                    "Mirrored {} object(s) across {}",
                    ids.len(),
                    plane.to_uppercase()
                )
            }
            "array_linear" => {
                let ids = target_ids_from_json(json);
                let count = json_usize(json, "count", 3).clamp(2, 16);
                let step = DVec3::new(
                    json_f64(json, "dx", 3.5),
                    json_f64(json, "dy", 0.0),
                    json_f64(json, "dz", 0.0),
                );
                if ids.is_empty() {
                    return Err("Select one or more bodies for Rectangular Array".into());
                }
                let mut src_bodies = Vec::new();
                for id in &ids {
                    let idx = self.find_idx(*id)?;
                    src_bodies.push(self.bodies[idx].clone());
                }
                self.push_undo();
                let mut created = 0usize;
                for k in 1..count {
                    let delta = step * (k as f64);
                    for src in &src_bodies {
                        let mut c = src.clone();
                        c.id = self.alloc_id();
                        c.locked = false;
                        c.name = format!("{} [{}]", src.name, k + 1);
                        c.color = self.next_color();
                        c.kind.translate(delta);
                        c.cache = build_display_cache(&c.kind);
                        self.bodies.push(c);
                        created += 1;
                    }
                }
                format!(
                    "Rectangular Array: created {created} instance(s) ({count} total, step {:.2},{:.2},{:.2})",
                    step.x, step.y, step.z
                )
            }
            "array_radial" => {
                let ids = target_ids_from_json(json);
                let count = json_usize(json, "count", 6).clamp(2, 24);
                let axis_str = json_str(json, "axis", "z");
                let total_deg = json_f64(json, "total_deg", 360.0).clamp(15.0, 360.0);
                let center = DVec3::new(
                    json_f64(json, "cx", 0.0),
                    json_f64(json, "cy", 0.0),
                    json_f64(json, "cz", 0.0),
                );
                let axis = json_axis(&axis_str);
                if ids.is_empty() {
                    return Err("Select one or more bodies for Radial Array".into());
                }
                let mut src_bodies = Vec::new();
                for id in &ids {
                    let idx = self.find_idx(*id)?;
                    src_bodies.push(self.bodies[idx].clone());
                }
                self.push_undo();
                let step_deg = if (total_deg - 360.0).abs() < 1e-4 {
                    360.0 / (count as f64)
                } else {
                    total_deg / ((count - 1) as f64)
                };
                let mut created = 0usize;
                for k in 1..count {
                    let ang = (step_deg * (k as f64)).to_radians();
                    for src in &src_bodies {
                        let mut c = src.clone();
                        c.id = self.alloc_id();
                        c.locked = false;
                        c.name = format!("{} [{}]", src.name, k + 1);
                        c.color = self.next_color();
                        c.kind.rotate(center, axis, ang);
                        c.cache = build_display_cache(&c.kind);
                        self.bodies.push(c);
                        created += 1;
                    }
                }
                format!(
                    "Radial Array: created {created} copy(s) ({count} total around {} axis)",
                    axis_str.to_uppercase()
                )
            }
            "array_curve" => {
                let ids = target_ids_from_json(json);
                let count = json_usize(json, "count", 5).clamp(2, 20);
                let (body_id, curve_id) = if ids.len() >= 2 {
                    let idx0 = self.find_idx(ids[0])?;
                    if matches!(self.bodies[idx0].kind, BodyKind::Curve3D { .. }) {
                        (ids[1], ids[0])
                    } else {
                        (ids[0], ids[1])
                    }
                } else {
                    (json_u64(json, "id", 0), json_u64(json, "curve_id", 0))
                };
                let b_idx = self.find_idx(body_id)?;
                let c_idx = self.find_idx(curve_id)?;
                let BodyKind::Curve3D { curve, .. } = &self.bodies[c_idx].kind else {
                    return Err("Curve Array requires 1 body + 1 3D Curve selected".into());
                };
                let frames = compute_bishop_frames(curve, count)
                    .map_err(|e| format!("Curve frame error: {e:?}"))?;
                let src = self.bodies[b_idx].clone();
                let src_center = (src.cache.aabb_min + src.cache.aabb_max) * 0.5;
                let f0 = frames[0];
                self.push_undo();
                let mut created = 0usize;
                for (k, fr) in frames.iter().enumerate() {
                    let mut c = src.clone();
                    c.id = self.alloc_id();
                    c.locked = false;
                    c.name = format!("{} Path[{}]", src.name, k + 1);
                    c.color = self.next_color();
                    if let Some((rot_axis, rot_angle)) = axis_angle_between_frames(
                        f0.r_axis, f0.s_axis, f0.tangent, fr.r_axis, fr.s_axis, fr.tangent,
                    ) {
                        c.kind.rotate(src_center, rot_axis, rot_angle);
                    }
                    c.kind.translate(fr.origin - src_center);
                    c.cache = build_display_cache(&c.kind);
                    self.bodies.push(c);
                    created += 1;
                }
                format!(
                    "Curve Array: placed {created} Bishop-frame oriented instances along Curve #{curve_id}"
                )
            }
            "pipe" => {
                let (idx, curve) = self.curve_of(json, "curve_id")?;
                let radius = json_f64(json, "radius", 0.35).clamp(1e-3, 1e3);
                let faces = surface_ops::pipe(&curve, radius, json_bool(json, "solid", true))
                    .map_err(|e| format!("Pipe failed: {e}"))?;
                let (id, name) = (
                    self.bodies[idx].id,
                    format!("{} Pipe", self.bodies[idx].name),
                );
                self.push_undo();
                let new_id = self.add_body(name, BodyKind::Surfaces { faces });
                format!("Created Pipe #{new_id} along Curve #{id} (R={radius:.2})")
            }
            "thicken" => {
                let id = json_u64(json, "id", 0);
                let thickness = json_f64(json, "thickness", 0.25).clamp(1e-3, 1e3);
                let idx = self.find_idx(id)?;
                let faces = self.bodies[idx].kind.faces();
                if faces.is_empty() {
                    return Err("Select a surface to thicken".into());
                }
                let faces = crate::thicken::thicken(&faces, thickness)
                    .map_err(|e| format!("Thicken failed: {e}"))?;
                let name = format!("{} Thickened", self.bodies[idx].name);
                self.push_undo();
                let new_id = self.add_body(name, BodyKind::Surfaces { faces });
                format!("Thickened Surface #{id} (t={thickness:.2}) -> #{new_id}")
            }
            "join_bodies" => {
                let ids = target_ids_from_json(json);
                if ids.len() < 2 {
                    return Err("Select 2 or more surfaces to join".into());
                }
                let mut kinds = Vec::with_capacity(ids.len());
                for id in &ids {
                    kinds.push(self.bodies[self.find_idx(*id)?].kind.clone());
                }
                let patches = |k: &BodyKind| match k {
                    BodyKind::BezierGroup { patches, .. } => Some(patches.clone()),
                    _ => None,
                };
                let all: Option<Vec<_>> = kinds.iter().map(patches).collect();
                let kind = match (all, &kinds[0]) {
                    (Some(all), BodyKind::BezierGroup { continuity, .. }) => {
                        BodyKind::BezierGroup {
                            patches: all.concat(),
                            continuity: continuity.clone(),
                        }
                    }
                    _ => {
                        let faces: Vec<_> = kinds.iter().map(BodyKind::faces).collect();
                        if faces.iter().any(Vec::is_empty) {
                            return Err("Only surfaces can be joined".into());
                        }
                        BodyKind::Surfaces {
                            faces: faces.concat(),
                        }
                    }
                };
                self.push_undo();
                let idx = self.find_idx(ids[0])?;
                self.bodies[idx].cache = build_display_cache(&kind);
                self.bodies[idx].kind = kind;
                self.bodies.retain(|b| !ids[1..].contains(&b.id));
                format!("Joined {} objects -> #{}", ids.len(), ids[0])
            }
            "unjoin_body" => {
                let id = json_u64(json, "id", 0);
                let idx = self.find_idx(id)?;
                let parts: Vec<BodyKind> = match self.bodies[idx].kind.clone() {
                    BodyKind::Surfaces { faces } => faces
                        .into_iter()
                        .map(|f| BodyKind::Surfaces { faces: vec![f] })
                        .collect(),
                    BodyKind::BezierGroup {
                        patches,
                        continuity,
                    } => patches
                        .into_iter()
                        .map(|p| BodyKind::BezierGroup {
                            patches: vec![p],
                            continuity: continuity.clone(),
                        })
                        .collect(),
                    _ => Vec::new(),
                };
                if parts.len() < 2 {
                    return Err("Select an object with several surfaces".into());
                }
                let (name, n) = (self.bodies[idx].name.clone(), parts.len());
                self.push_undo();
                for (k, kind) in parts.into_iter().enumerate() {
                    let name = format!("{name} [{}]", k + 1);
                    if k > 0 {
                        self.add_body(name, kind);
                        continue;
                    }
                    self.bodies[idx].cache = build_display_cache(&kind);
                    (self.bodies[idx].name, self.bodies[idx].kind) = (name, kind);
                }
                format!("Took #{id} apart into {n} surfaces")
            }
            "loft" => {
                let curves: Vec<NurbsCurve> =
                    self.curves_of(json).into_iter().map(|c| c.1).collect();
                if curves.len() < 2 {
                    return Err("Select two or more curves in order".into());
                }
                let faces = surface_ops::loft(&curves, json_bool(json, "solid", false))
                    .map_err(|e| format!("Loft failed: {e}"))?;
                self.push_undo();
                let id = self.add_body(
                    format!("Loft #{}", self.next_id),
                    BodyKind::Surfaces { faces },
                );
                format!("Created Loft #{id} through {} curves", curves.len())
            }
            "sweep" => {
                let curves: Vec<NurbsCurve> =
                    self.curves_of(json).into_iter().map(|c| c.1).collect();
                let faces = match curves.as_slice() {
                    [rail, profile] => surface_ops::sweep(rail, profile),
                    [a, b, profile, ..] => sweep_two_rails(a, b, profile, 24, 24)
                        .map(|s| vec![TrimmedNurbsSurface::untrimmed(s)])
                        .map_err(|e| e.to_string()),
                    _ => {
                        return Err(
                            "Select a path and a profile, or two rails and then the profile".into(),
                        );
                    }
                };
                let faces = faces.map_err(|e| format!("Sweep failed: {e}"))?;
                self.push_undo();
                let id = self.add_body(
                    format!("Sweep #{}", self.next_id),
                    BodyKind::Surfaces { faces },
                );
                format!("Created Sweep #{id}")
            }
            "square_patch" => {
                let curves: Vec<NurbsCurve> =
                    self.curves_of(json).into_iter().map(|c| c.1).collect();
                let [a, b, c, d] = curves.as_slice() else {
                    return Err("Select the four curves around the patch".into());
                };
                let surface =
                    coons_patch(a, b, c, d, 18, 18).map_err(|e| format!("Patch failed: {e}"))?;
                self.push_undo();
                let id = self.add_body(
                    format!("Patch #{}", self.next_id),
                    BodyKind::surface(surface),
                );
                format!("Created four-sided Patch #{id}")
            }
            "xnurbs_patch" => {
                let sides = json_usize(json, "sides", 5).clamp(3, 6);
                let cont = json_str(json, "continuity", "G2");
                let bubble = json_f64(json, "bubble", 0.55).clamp(-2.0, 2.0);
                let tension = json_f64(json, "tension", 0.55).clamp(0.1, 1.5);
                let origin = DVec3::new(
                    json_f64(json, "x", 0.0),
                    json_f64(json, "y", 0.0),
                    json_f64(json, "z", 0.6),
                );
                // If user selected 3..=6 real 3D curves, fit a genuine N-sided Várady-Salvi-Vaitkus
                // transfinite ribbon xNURBS patch across the ACTUAL selected boundary curves!
                let user_curves: Vec<NurbsCurve> =
                    self.curves_of(json).into_iter().map(|c| c.1).collect();
                if (3..=6).contains(&user_curves.len()) {
                    let n_c = user_curves.len();
                    let patch =
                        build_multisided_patch_from_curves(&user_curves, &cont, bubble, tension)?;
                    self.push_undo();
                    let new_id = self.add_body(
                        format!("xNURBS {n_c}-Curve {cont} #{}", self.next_id),
                        BodyKind::MultiSided {
                            patch,
                            continuity: cont.clone(),
                        },
                    );
                    format!(
                        "Fitted Genuine {n_c}-Sided xNURBS {cont} Patch #{new_id} across {n_c} user boundary curves (bubble={bubble:+.2})"
                    )
                } else if sides == 4 {
                    let res = build_adaptive_xnurbs_patch(origin, &cont, bubble, tension)?;
                    self.push_undo();
                    let new_id = self.add_body(
                        format!("xNURBS 4-Sided {cont} #{}", self.next_id),
                        BodyKind::surface(res.surface),
                    );
                    format!(
                        "Solved Adaptive xNURBS {cont} B-Spline #{new_id} ({} iters, G0={:.1e}, G1={:.2e}°, STEP ready)",
                        res.iterations, res.max_position_residual, res.max_g1_angle_deg
                    )
                } else {
                    let patch =
                        build_multisided_xnurbs_patch(origin, sides, &cont, bubble, tension)?;
                    self.push_undo();
                    let new_id = self.add_body(
                        format!("xNURBS {sides}-Sided {cont} #{}", self.next_id),
                        BodyKind::MultiSided {
                            patch,
                            continuity: cont.clone(),
                        },
                    );
                    format!(
                        "Solved Genuine {sides}-Sided Várady-Salvi-Vaitkus xNURBS {cont} Patch #{new_id} (bubble={bubble:+.2})"
                    )
                }
            }
            "update_multisided" => {
                let id = json_u64(json, "id", 0);
                let bubble = json_f64(json, "bubble", 0.0).clamp(-2.5, 2.5);
                let fullness = json_f64(json, "fullness", 0.45).clamp(0.1, 1.4);
                let cont_opt = json_str(json, "continuity", "");
                let tan_scale = json_f64(json, "tangent_scale", 1.0);
                let opt_interior = json_bool(json, "optimize", false);
                let idx = self.find_idx(id)?;
                self.push_undo();
                if let BodyKind::MultiSided {
                    patch, continuity, ..
                } = &mut self.bodies[idx].kind
                {
                    if !cont_opt.is_empty() {
                        let lvl = match cont_opt.as_str() {
                            "G0" => Continuity::G0,
                            "G1" => Continuity::G1,
                            _ => Continuity::G2,
                        };
                        patch.set_continuity_order(lvl);
                        *continuity = match lvl {
                            Continuity::G0 => "G0".into(),
                            Continuity::G1 => "G1".into(),
                            _ => "G2".into(),
                        };
                    }
                    if (tan_scale - 1.0).abs() > 1e-4 {
                        patch.scale_ribbon_tangents(None, tan_scale);
                    }
                    if opt_interior {
                        patch.optimize_interior();
                    } else {
                        let mut boundary_center = DVec3::ZERO;
                        for r in patch.ribbons() {
                            boundary_center += r.position.evaluate(0.5).point;
                        }
                        boundary_center = boundary_center / (patch.sides() as f64);
                        patch.center_point = boundary_center + DVec3::new(0.0, 0.0, bubble);
                    }
                    patch.fullness = fullness;
                    let (n_s, gap, _, g2_c) = patch.boundary_loop_report();
                    let cont_lbl = continuity.clone();
                    self.bodies[idx].cache = build_display_cache(&self.bodies[idx].kind);
                    format!(
                        "Updated {n_s}-Sided xNURBS #{id} ({cont_lbl}, G2={g2_c}/{n_s}, gap={gap:.1e}, bubble={bubble:+.2}, fullness={fullness:.2})"
                    )
                } else {
                    self.undo_stack.pop();
                    self.undo_ops.pop();
                    return Err("Selected body is not a multi-sided xNURBS patch".into());
                }
            }
            tool if crate::surface_tools::OPS.contains(&tool) => {
                crate::surface_tools::run(self, tool, json)?
            }

            // ======================== Assets Library (Outliner Assets Tab) ========================
            "spawn_asset" => {
                let key = json_str(json, "key", "");
                let pos = DVec3::new(
                    json_f64(json, "x", 0.0),
                    json_f64(json, "y", 0.0),
                    json_f64(json, "z", 0.0),
                );
                let asset = self
                    .custom_assets
                    .iter()
                    .find(|a| a.key == key)
                    .ok_or("This asset does not exist")?;
                let (label, mut kind) = (asset.name.clone(), asset.kind.clone());
                if pos.length_squared() > 1e-12 {
                    kind.translate(pos);
                }
                self.push_undo();
                let new_id = self.add_body(label.clone(), kind);
                format!("Spawned Asset '{label}' -> #{new_id}")
            }
            "save_asset" => {
                let id = json_u64(json, "id", 0);
                let idx = self.find_idx(id)?;
                let raw_name = json_str(json, "name", "");
                let name = if raw_name.trim().is_empty() {
                    self.bodies[idx].name.clone()
                } else {
                    raw_name.trim().to_string()
                };
                let category = json_str(json, "category", "Custom");
                let mut kind = self.bodies[idx].kind.clone();
                let center =
                    (self.bodies[idx].cache.aabb_min + self.bodies[idx].cache.aabb_max) * 0.5;
                kind.translate(-DVec3::new(
                    center.x,
                    center.y,
                    self.bodies[idx].cache.aabb_min.z,
                ));
                let key = format!(
                    "user_{}_{}",
                    sanitize_stem(&name),
                    self.custom_assets.len() + 1
                );
                self.custom_assets.push(SavedAsset {
                    key: key.clone(),
                    name: name.clone(),
                    category,
                    kind,
                });
                format!("Saved '{name}' to Assets Library (click in Assets tab to reuse)")
            }
            "delete_asset" => {
                let key = json_str(json, "key", "");
                let before = self.custom_assets.len();
                self.custom_assets.retain(|a| a.key != key);
                if self.custom_assets.len() == before {
                    return Err("Only custom user assets can be removed".into());
                }
                format!("Removed custom asset '{key}'")
            }
            _ => return Err(format!("Unknown command op: '{op}'")),
        };
        self.last_ms = t0.elapsed().as_secs_f64() * 1000.0;
        self.last_message = msg.clone();
        Ok(msg)
    }

    /// Puts the surfaces and curves of a STEP file into the scene. The faces of a solid are one object.
    pub fn import_step(&mut self, filename: &str, step_text: &str) -> Result<String, String> {
        let t0 = Instant::now();
        let imp = import_step_nurbs(step_text).map_err(|e| format!("STEP import failed: {e}"))?;
        let name = imp
            .product_name
            .clone()
            .filter(|n| !n.trim().is_empty())
            .unwrap_or_else(|| filename.to_owned());
        let mut kinds: Vec<BodyKind> = imp
            .bodies
            .into_iter()
            .map(|faces| BodyKind::Surfaces { faces })
            .collect();
        kinds.extend(imp.surfaces.into_iter().map(BodyKind::surface));
        kinds.extend(imp.curves.into_iter().map(|curve| {
            let closed = curve_ops::is_closed(&curve);
            BodyKind::Curve3D { curve, closed }
        }));
        if kinds.is_empty() {
            return Err("The STEP file has no surfaces or curves that can be read".into());
        }
        let mut notes = String::new();
        if (imp.length_scale_to_mm - 1.0).abs() > 1e-6 {
            notes += &format!(" · units {}→mm", imp.unit_name);
        }
        let missing: usize = imp.skipped_faces.values().sum();
        if missing + imp.warnings.len() > 0 {
            notes += &format!(
                " · WARNING: {missing} face(s) are missing, {} other problem(s)",
                imp.warnings.len()
            );
        }
        self.add_imported(&name, kinds, "STEP", notes, t0)
    }

    /// Adds what a file has as one step.
    fn add_imported(
        &mut self,
        name: &str,
        kinds: Vec<BodyKind>,
        format: &str,
        notes: String,
        t0: Instant,
    ) -> Result<String, String> {
        self.push_undo();
        let (first, n) = (self.bodies.len(), kinds.len());
        for (k, kind) in kinds.into_iter().enumerate() {
            self.add_body(
                if n == 1 {
                    name.to_owned()
                } else {
                    format!("{name} {}", k + 1)
                },
                kind,
            );
        }
        let label = format!("{format}: {name}");
        self.stamp_last_op("import", &label);
        let bodies = self.bodies[first..].to_vec();
        self.record_parametric_feature("import", label, FeatureRecipe::SnapshotBodies { bodies });
        self.last_ms = t0.elapsed().as_secs_f64() * 1000.0;
        let msg = format!("Imported {format} '{name}' ({n} object(s)){notes}");
        self.last_message = msg.clone();
        Ok(msg)
    }

    /// The curves and surfaces of an object, or of all visible ones, as a STEP file.
    pub fn export_step(&self, id: Option<u64>) -> Result<(String, String), String> {
        self.export_nurbs(id, export_nurbs_model_step)
    }

    /// The curves and surfaces of an object, or of all visible ones, as an IGES file.
    pub fn export_iges(&self, id: Option<u64>) -> Result<(String, String), String> {
        self.export_nurbs(id, export_nurbs_model_iges)
    }

    fn export_nurbs(
        &self,
        id: Option<u64>,
        write: impl Fn(&str, &NurbsModelRef) -> String,
    ) -> Result<(String, String), String> {
        let (stem, list) = self.exported(id)?;
        let faces: Vec<TrimmedNurbsSurface> = list.iter().flat_map(|b| b.kind.faces()).collect();
        let curves: Vec<&NurbsCurve> = list
            .iter()
            .filter_map(|b| match &b.kind {
                BodyKind::Curve3D { curve, .. } => Some(curve),
                _ => None,
            })
            .collect();
        if faces.is_empty() && curves.is_empty() {
            return Err("There is no NURBS surface or curve. Meshes can be saved as STL, OBJ, PLY, 3MF or GLB".into());
        }
        let (whole, trimmed): (Vec<_>, Vec<_>) = faces.iter().partition(|f| f.is_whole());
        let surfaces: Vec<&NurbsSurface> = whole.iter().map(|f| &f.surface).collect();
        let text = write(
            &stem,
            &NurbsModelRef {
                surfaces: &surfaces,
                trimmed: &trimmed,
                curves: &curves,
            },
        );
        Ok((stem, text))
    }

    /// An object, or all visible ones, and a name for the file.
    fn exported(&self, id: Option<u64>) -> Result<(String, Vec<&SceneBody>), String> {
        let list: Vec<&SceneBody> = self
            .bodies
            .iter()
            .filter(|b| id.map_or_else(|| b.in_scene(), |id| b.id == id))
            .collect();
        match list.as_slice() {
            [] => Err("There is nothing visible to export".into()),
            [one] => Ok((sanitize_stem(&one.name), list)),
            _ => Ok(("aether_studio_scene".into(), list)),
        }
    }

    /// Exports a hidden-line technical 2D vector drawing (`.svg`) projected from the camera `(yaw, pitch)`.
    /// Performs ray-triangle occlusion tests to separate crisp solid visible edges from dashed hidden lines!
    pub fn export_svg(
        &self,
        id: Option<u64>,
        yaw: f64,
        pitch: f64,
        include_hidden: bool,
    ) -> Result<(String, String), String> {
        let (stem, list) = self.exported(id)?;

        // Match the WebGL2 camera basis: eye dir from target = (cos(pitch)*sin(yaw), -cos(pitch)*cos(yaw), sin(pitch))
        let view_dir = DVec3::new(
            pitch.cos() * yaw.sin(),
            -pitch.cos() * yaw.cos(),
            pitch.sin(),
        )
        .normalize();
        let up_hint = if view_dir.z.abs() > 0.98 {
            DVec3::Y
        } else {
            DVec3::Z
        };
        let right = up_hint.cross(view_dir).normalize();
        let cam_up = view_dir.cross(right).normalize();

        // Collect all scene triangles for occlusion testing & all edge segments to draw
        let mut occ_tris: Vec<[DVec3; 3]> = Vec::new();
        let mut segs: Vec<([DVec3; 2], bool)> = Vec::new();
        let mut all_pts: Vec<DVec3> = Vec::new();
        for b in &list {
            for &[ia, ib, ic] in &b.cache.triangles {
                if let (Some(&a), Some(&bb), Some(&c)) = (
                    b.cache.positions.get(ia as usize),
                    b.cache.positions.get(ib as usize),
                    b.cache.positions.get(ic as usize),
                ) {
                    occ_tris.push([a, bb, c]);
                }
            }
            if !b.cache.edge_lines.is_empty() {
                for &[a, bb] in &b.cache.edge_lines {
                    segs.push(([a, bb], false));
                    all_pts.push(a);
                    all_pts.push(bb);
                }
                for &[a, bb] in &b.cache.seam_lines {
                    segs.push(([a, bb], true));
                    all_pts.push(a);
                    all_pts.push(bb);
                }
            } else {
                for &p in &b.cache.positions {
                    all_pts.push(p);
                }
            }
        }
        if segs.is_empty() {
            return Err("No sharp edges or curves visible for 2D SVG technical projection".into());
        }

        // Compute 2D projected bounding box
        let proj = |p: DVec3| -> (f64, f64, f64) { (p.dot(right), p.dot(cam_up), p.dot(view_dir)) };
        let mut min_x = f64::INFINITY;
        let mut max_x = f64::NEG_INFINITY;
        let mut min_y = f64::INFINITY;
        let mut max_y = f64::NEG_INFINITY;
        let mut max_depth = f64::NEG_INFINITY;
        for &p in &all_pts {
            let (px, py, pz) = proj(p);
            min_x = min_x.min(px);
            max_x = max_x.max(px);
            min_y = min_y.min(py);
            max_y = max_y.max(py);
            max_depth = max_depth.max(pz);
        }
        let span_x = (max_x - min_x).max(1e-3);
        let span_y = (max_y - min_y).max(1e-3);
        let width = 1000.0;
        let height = 700.0;
        let pad = 64.0;
        let scale = ((width - 2.0 * pad) / span_x).min((height - 2.0 * pad) / span_y);
        let cx = 0.5 * (min_x + max_x);
        let cy = 0.5 * (min_y + max_y);
        let to_svg = |p: DVec3| -> (f64, f64) {
            let (px, py, _) = proj(p);
            (
                width * 0.5 + (px - cx) * scale,
                height * 0.5 - (py - cy) * scale,
            )
        };

        // Precompute triangle 2D AABBs in camera (right, cam_up) space for fast ray pruning
        let tri_boxes: Vec<(f64, f64, f64, f64)> = occ_tris
            .iter()
            .map(|t| {
                let (ax, ay, _) = proj(t[0]);
                let (bx, by, _) = proj(t[1]);
                let (cx2, cy2, _) = proj(t[2]);
                (
                    ax.min(bx).min(cx2),
                    ax.max(bx).max(cx2),
                    ay.min(by).min(cy2),
                    ay.max(by).max(cy2),
                )
            })
            .collect();

        let is_occluded = |pt: DVec3| -> bool {
            let (px, py, pz) = proj(pt);
            // Cast orthographic ray from pt toward +view_dir (towards viewer)
            let ray_orig = pt + view_dir * 1e-3;
            for (ti, t) in occ_tris.iter().enumerate() {
                let (mnx, mxx, mny, mxy) = tri_boxes[ti];
                if px < mnx - 1e-4 || px > mxx + 1e-4 || py < mny - 1e-4 || py > mxy + 1e-4 {
                    continue;
                }
                if let Some(hit_t) = ray_tri_intersect(ray_orig, view_dir, t[0], t[1], t[2])
                    && hit_t > 2e-3
                    && pz + hit_t <= max_depth + 1.0
                {
                    return true;
                }
            }
            false
        };

        let mut visible_lines = Vec::new();
        let mut tangent_lines = Vec::new();
        let mut hidden_lines = Vec::new();
        for ([a, b], is_tangent) in segs {
            let len = (b - a).length();
            let subs = ((len * 2.5).ceil() as usize).clamp(1, 6);
            for k in 0..subs {
                let t0 = k as f64 / subs as f64;
                let t1 = (k + 1) as f64 / subs as f64;
                let p0 = a + (b - a) * t0;
                let p1 = a + (b - a) * t1;
                let mid = (p0 + p1) * 0.5;
                let (x0, y0) = to_svg(p0);
                let (x1, y1) = to_svg(p1);
                if (x1 - x0).hypot(y1 - y0) < 0.2 {
                    continue;
                }
                if is_occluded(mid) {
                    if include_hidden && !is_tangent {
                        hidden_lines.push((x0, y0, x1, y1));
                    }
                } else if is_tangent {
                    tangent_lines.push((x0, y0, x1, y1));
                } else {
                    visible_lines.push((x0, y0, x1, y1));
                }
            }
        }

        let mut svg = String::with_capacity((visible_lines.len() + hidden_lines.len()) * 64 + 1024);
        let _ = writeln!(svg, r#"<?xml version="1.0" encoding="UTF-8"?>"#);
        let _ = writeln!(
            svg,
            r#"<svg xmlns="http://www.w3.org/2000/svg" viewBox="0 0 {width:.0} {height:.0}" width="{width:.0}" height="{height:.0}">"#
        );
        let _ = writeln!(
            svg,
            r##"  <rect width="100%" height="100%" fill="#ffffff"/>"##
        );
        let _ = writeln!(
            svg,
            r##"  <rect x="16" y="16" width="968" height="668" fill="none" stroke="#cbd5e1" stroke-width="1"/>"##
        );
        if include_hidden && !hidden_lines.is_empty() {
            let _ = writeln!(
                svg,
                r##"  <g id="hidden-lines" fill="none" stroke="#94a3b8" stroke-width="0.9" stroke-dasharray="5,4" stroke-linecap="round">"##
            );
            for (x0, y0, x1, y1) in &hidden_lines {
                let _ = writeln!(
                    svg,
                    r#"    <line x1="{x0:.2}" y1="{y0:.2}" x2="{x1:.2}" y2="{y1:.2}"/>"#
                );
            }
            let _ = writeln!(svg, "  </g>");
        }
        if !tangent_lines.is_empty() {
            let _ = writeln!(
                svg,
                r##"  <g id="tangent-lines" fill="none" stroke="#64748b" stroke-width="0.65" stroke-linecap="round">"##
            );
            for (x0, y0, x1, y1) in &tangent_lines {
                let _ = writeln!(
                    svg,
                    r#"    <line x1="{x0:.2}" y1="{y0:.2}" x2="{x1:.2}" y2="{y1:.2}"/>"#
                );
            }
            let _ = writeln!(svg, "  </g>");
        }
        let _ = writeln!(
            svg,
            r##"  <g id="visible-lines" fill="none" stroke="#0f172a" stroke-width="1.5" stroke-linecap="round" stroke-linejoin="round">"##
        );
        for (x0, y0, x1, y1) in &visible_lines {
            let _ = writeln!(
                svg,
                r#"    <line x1="{x0:.2}" y1="{y0:.2}" x2="{x1:.2}" y2="{y1:.2}"/>"#
            );
        }
        let _ = writeln!(svg, "  </g>");
        let _ = writeln!(
            svg,
            r##"  <text x="28" y="672" font-family="ui-monospace,Consolas,monospace" font-size="11" fill="#475569">Aether Studio 2D Hidden-Line Export · {} · visible={} hidden={}</text>"##,
            stem,
            visible_lines.len(),
            hidden_lines.len()
        );
        let _ = writeln!(svg, "</svg>");
        Ok((stem, svg))
    }

    /// Exports a specific body (or all visible bodies merged) to binary glTF 2.0 (`.glb`).
    pub fn export_glb(&self, id: Option<u64>) -> Result<(String, Vec<u8>), String> {
        let (stem, (pos, nrm, tris)) = self.collect_mesh_for_export(id)?;
        let glb = export_mesh_glb(&stem, &pos, &nrm, None, &tris);
        Ok((stem, glb))
    }

    /// Exports a specific body (or all visible bodies merged) to binary `.stl`.
    pub fn export_stl(&self, id: Option<u64>) -> Result<(String, Vec<u8>), String> {
        let (stem, (pos, _nrm, tris)) = self.collect_mesh_for_export(id)?;
        let stl = export_mesh_stl_binary(&stem, &pos, &tris);
        Ok((stem, stl))
    }

    /// Exports a specific body (or all visible bodies merged) to Wavefront `.obj`.
    pub fn export_obj(&self, id: Option<u64>) -> Result<(String, String), String> {
        let (stem, (pos, nrm, tris)) = self.collect_mesh_for_export(id)?;
        let nrm_opt = if nrm.len() == pos.len() {
            Some(nrm.as_slice())
        } else {
            None
        };
        let out = export_mesh_obj(&stem, &pos, nrm_opt, &tris);
        Ok((stem, out))
    }

    /// Exports a specific body (or all visible bodies merged) to a PKZIP `.3mf` OPC package.
    pub fn export_3mf(&self, id: Option<u64>) -> Result<(String, Vec<u8>), String> {
        let (stem, (pos, _nrm, tris)) = self.collect_mesh_for_export(id)?;
        Ok((stem.clone(), export_mesh_3mf_zip(&stem, &pos, &tris)))
    }

    /// Exports a specific body (or all visible bodies merged) to Stanford `.ply` (binary or ASCII).
    pub fn export_ply(&self, id: Option<u64>, binary: bool) -> Result<(String, Vec<u8>), String> {
        let (stem, (pos, _nrm, tris)) = self.collect_mesh_for_export(id)?;
        let bytes = if binary {
            export_mesh_ply_binary(&pos, None, &tris)
        } else {
            export_mesh_ply_ascii(&pos, None, &tris).into_bytes()
        };
        Ok((stem, bytes))
    }

    /// Puts the surfaces and curves of an IGES file into the scene.
    pub fn import_iges_text(&mut self, name: &str, text: &str) -> Result<String, String> {
        let t0 = Instant::now();
        let imp = import_iges_file(text).map_err(|e| format!("IGES import failed: {e}"))?;
        let mut kinds = Vec::new();
        let faces: Vec<_> = imp
            .surfaces
            .into_iter()
            .map(TrimmedNurbsSurface::untrimmed)
            .chain(imp.trimmed)
            .collect();
        if !faces.is_empty() {
            kinds.push(BodyKind::Surfaces { faces });
        }
        kinds.extend(imp.curves.into_iter().map(|curve| {
            let closed = curve_ops::is_closed(&curve);
            BodyKind::Curve3D { curve, closed }
        }));
        if kinds.is_empty() {
            return Err("The IGES file has no surfaces (128, 144) or curves (126)".into());
        }
        let problems = imp.warnings.len() + imp.skipped.values().sum::<usize>();
        let notes = if problems > 0 {
            format!(" · WARNING: {problems} item(s) could not be read fully")
        } else {
            String::new()
        };
        self.add_imported(name, kinds, "IGES", notes, t0)
    }

    /// Puts the curves of a DXF or SVG drawing into the XY plane.
    pub fn import_drawing(&mut self, name: &str, text: &str, svg: bool) -> Result<String, String> {
        let t0 = Instant::now();
        let curves = if svg {
            curves_from_svg(text)?
        } else {
            curves_from_dxf(text)?
        };
        let kinds = curves.into_iter().map(|curve| {
            let closed = curve_ops::is_closed(&curve);
            BodyKind::Curve3D { curve, closed }
        });
        self.add_imported(
            name,
            kinds.collect(),
            if svg { "SVG" } else { "DXF" },
            String::new(),
            t0,
        )
    }

    /// Imports an indexed triangle mesh from Wavefront `.obj` text.
    pub fn import_obj_text(&mut self, name: &str, text: &str) -> Result<String, String> {
        let mesh = import_mesh_obj(text);
        if mesh.positions.is_empty() || mesh.triangles.is_empty() {
            return Err("OBJ file contained no valid vertices or faces".into());
        }
        let n_tris = mesh.triangles.len();
        let id = self.insert_polygon_mesh(
            name,
            mesh.positions,
            mesh.normals,
            mesh.triangles,
            "Wavefront OBJ",
        );
        Ok(format!("Imported OBJ '{name}' (#{id}, {n_tris} tris)"))
    }

    /// Imports an indexed triangle mesh from Stanford `.ply` (ASCII or Binary Little-Endian).
    pub fn import_ply_bytes(&mut self, name: &str, bytes: &[u8]) -> Result<String, String> {
        let mesh = import_mesh_ply(bytes).map_err(|e| format!("PLY import failed: {e}"))?;
        if mesh.positions.is_empty() || mesh.triangles.is_empty() {
            return Err("PLY file contained no valid vertices or faces".into());
        }
        let n_tris = mesh.triangles.len();
        let id = self.insert_polygon_mesh(
            name,
            mesh.positions,
            mesh.normals,
            mesh.triangles,
            "Stanford PLY",
        );
        Ok(format!("Imported PLY '{name}' (#{id}, {n_tris} tris)"))
    }

    fn collect_mesh_for_export(
        &self,
        id: Option<u64>,
    ) -> Result<(String, IndexedMeshData), String> {
        let (stem, list) = self.exported(id)?;
        let mut pos = Vec::new();
        let mut nrm = Vec::new();
        let mut tris = Vec::new();
        for b in list {
            let off = pos.len() as u32;
            pos.extend_from_slice(&b.cache.positions);
            nrm.extend_from_slice(&b.cache.normals);
            for &[a, bb, c] in &b.cache.triangles {
                tris.push([a + off, bb + off, c + off]);
            }
        }
        Ok((stem, (pos, nrm, tris)))
    }

    pub(crate) fn find_idx(&self, id: u64) -> Result<usize, String> {
        self.bodies
            .iter()
            .position(|b| b.id == id)
            .ok_or_else(|| format!("Body #{id} not found"))
    }
}

// ============================= Direct-Modeling Kernel Helpers =============================

fn build_fender_patch(x_offset: f64, deg_u: usize, deg_v: usize, crown: f64) -> BezierSurface {
    let mut grid = Vec::with_capacity((deg_u + 1) * (deg_v + 1));
    for i in 0..=deg_u {
        let u = i as f64 / deg_u as f64;
        for j in 0..=deg_v {
            let v = j as f64 / deg_v as f64;
            let x = x_offset + 6.0 * u;
            let y = 4.5 * v - 2.25;
            let z = 1.0
                + 0.75 * (u * PI * 0.65).sin()
                + 0.40 * (v * PI).sin()
                + crown * (u * (1.0 - u) * v * (1.0 - v));
            grid.push(DVec3::new(x, y, z));
        }
    }
    BezierSurface::new(deg_u, deg_v, grid).expect("valid BezierSurface")
}

fn align_pair_by_name(
    primary: &BezierSurface,
    secondary_raw: &BezierSurface,
    cont: &str,
    fair: bool,
) -> BezierSurface {
    align_pair_with_opts(primary, secondary_raw, cont, fair, None)
}

fn align_pair_with_opts(
    primary: &BezierSurface,
    secondary_raw: &BezierSurface,
    cont: &str,
    fair: bool,
    beta1: Option<f64>,
) -> BezierSurface {
    let opts = SurfaceAlignOptions {
        fair_interior: fair,
        beta1,
        ..SurfaceAlignOptions::default()
    };
    let level = match cont {
        "RAW" => return secondary_raw.clone(),
        "G0" => Continuity::G0,
        "G1" => Continuity::G1,
        "G2" => Continuity::G2,
        _ => Continuity::G3,
    };
    align_bezier_surface(
        primary,
        EdgeSide::U1,
        secondary_raw,
        EdgeSide::U0,
        level,
        opts,
    )
    .unwrap_or_else(|_| secondary_raw.clone())
}

// ======================== Phase 2 & Phase 3 Geometry Builders & Helpers ========================

fn cplane_frame_from_json(json: &str) -> Axis3 {
    let origin = DVec3::new(
        json_f64(json, "ox", json_f64(json, "x", 0.0)),
        json_f64(json, "oy", json_f64(json, "y", 0.0)),
        json_f64(json, "oz", json_f64(json, "z", 0.0)),
    );
    let nx = json_f64(json, "nx", 0.0);
    let ny = json_f64(json, "ny", 0.0);
    let nz = json_f64(json, "nz", 1.0);
    let z_raw = DVec3::new(nx, ny, nz);
    let z_axis = if z_raw.length_squared() > 1e-12 {
        z_raw.normalize()
    } else {
        DVec3::Z
    };
    let ux = json_f64(json, "ux", 0.0);
    let uy = json_f64(json, "uy", 0.0);
    let uz = json_f64(json, "uz", 0.0);
    let u_raw = DVec3::new(ux, uy, uz);
    let x_axis = if u_raw.length_squared() > 1e-12 {
        (u_raw - u_raw.dot(z_axis) * z_axis).normalize()
    } else {
        let hint = if z_axis.x.abs() < 0.9 {
            DVec3::X
        } else {
            DVec3::Y
        };
        hint.cross(z_axis).normalize()
    };
    let y_axis = z_axis.cross(x_axis).normalize();
    Axis3 {
        origin,
        x_axis,
        y_axis,
        z_axis,
    }
}

/// The direction given in an `extrude_curve` command.
fn extrude_dir(json: &str) -> Option<DVec3> {
    let d = DVec3::new(
        json_f64(json, "dir_x", 0.0),
        json_f64(json, "dir_y", 0.0),
        json_f64(json, "dir_z", 0.0),
    );
    (d.length_squared() > 1e-12).then(|| d.normalize())
}

fn with_dir(json: &str, dir: DVec3) -> String {
    let add = |json: String, (name, v): (&str, f64)| with_field(&json, name, &format!("{v:?}"));
    [("dir_x", dir.x), ("dir_y", dir.y), ("dir_z", dir.z)]
        .into_iter()
        .fold(json.to_owned(), add)
}

/// The position in a command, with a height of its own if none is given.
fn json_position(json: &str, z: f64) -> DVec3 {
    DVec3::new(
        json_f64(json, "x", 0.0),
        json_f64(json, "y", 0.0),
        json_f64(json, "z", z),
    )
}

fn json_axis(name: &str) -> DVec3 {
    match name {
        "x" | "X" => DVec3::X,
        "y" | "Y" => DVec3::Y,
        _ => DVec3::Z,
    }
}

/// Builds a 4-sided Adaptive Multi-Span xNURBS B-Spline surface with G0/G1/G2 boundary + interior bubble guide.
fn build_adaptive_xnurbs_patch(
    origin: DVec3,
    continuity: &str,
    bubble: f64,
    tension: f64,
) -> Result<kernel_variational::AdaptiveXnurbsResult, String> {
    let half = 2.0;
    let mut constraints = Vec::new();
    let samples = 7usize;
    let want_g1 = continuity == "G1" || continuity == "G2";
    let want_g2 = continuity == "G2";

    // Smooth curved perimeter lying on an analytical dome + saddle boundary
    let edge_pt = |u: f64, v: f64| -> (DVec3, DVec3) {
        let x = origin.x + (2.0 * u - 1.0) * half;
        let y = origin.y + (2.0 * v - 1.0) * half;
        let z = origin.z + 0.35 * ((u * PI).sin() + (v * PI).sin()) * 0.5;
        let dz_dx = (0.35 * 0.5 * PI * (u * PI).cos()) / (2.0 * half);
        let dz_dy = (0.35 * 0.5 * PI * (v * PI).cos()) / (2.0 * half);
        let normal = DVec3::new(-dz_dx, -dz_dy, 1.0).normalize();
        (DVec3::new(x, y, z), normal)
    };

    for side in 0..4 {
        for k in 0..samples {
            let s = k as f64 / (samples - 1) as f64;
            let (u, v) = match side {
                0 => (s, 0.0),
                1 => (s, 1.0),
                2 => (0.0, s),
                _ => (1.0, s),
            };
            let (pt, n) = edge_pt(u, v);
            constraints.push(GeometricConstraint::Position {
                u,
                v,
                target: pt,
                weight: 1e4,
            });
            if want_g1 {
                constraints.push(GeometricConstraint::TangentPlane {
                    u,
                    v,
                    normal: n,
                    weight: 4e2,
                });
            }
            if want_g2 && k > 0 && k + 1 < samples {
                constraints.push(GeometricConstraint::Curvature {
                    u,
                    v,
                    normal: n,
                    l_uu: -0.15 * bubble,
                    m_uv: 0.0,
                    n_vv: -0.15 * bubble,
                    weight: 40.0,
                });
            }
        }
    }
    // Interior sculptural guide point controlled by `bubble`
    constraints.push(GeometricConstraint::Position {
        u: 0.5,
        v: 0.5,
        target: origin + DVec3::new(0.0, 0.0, 0.35 + bubble),
        weight: 2.5e3,
    });

    let cfg = AdaptiveXnurbsConfig {
        degree: 3,
        initial_spans: 3,
        max_refinements: 2,
        bend_weight: tension.clamp(0.1, 2.0),
        mvs_weight: 0.06 * tension.clamp(0.1, 2.0),
        ..AdaptiveXnurbsConfig::default()
    };
    solve_adaptive_xnurbs(cfg, &constraints).map_err(|e| format!("xNURBS solver error: {e:?}"))
}

/// Builds a genuine 3-, 5-, or 6-sided Várady-Salvi-Vaitkus transfinite ribbon xNURBS patch!
fn build_multisided_xnurbs_patch(
    origin: DVec3,
    sides: usize,
    continuity: &str,
    bubble: f64,
    tension: f64,
) -> Result<MultiSidedPatch, String> {
    let n = sides.clamp(3, 6);
    let radius = 2.2;
    let corners: Vec<DVec3> = (0..n)
        .map(|i| {
            let a = TAU * (i as f64) / (n as f64);
            let wave = 0.22 * ((i as f64) * 1.7).sin();
            origin + DVec3::new(radius * a.cos(), radius * a.sin(), wave)
        })
        .collect();

    let mut ribbons = Vec::with_capacity(n);
    for i in 0..n {
        let p0 = corners[i];
        let p3 = corners[(i + 1) % n];
        let mid = (p0 + p3) * 0.5;
        let radial_out = (mid - origin).normalize();
        let chord = (p3 - p0).length();
        let p1 = p0 + (p3 - p0) * 0.33 + radial_out * (0.12 * chord) + DVec3::Z * (0.14 * bubble);
        let p2 = p0 + (p3 - p0) * 0.67 + radial_out * (0.12 * chord) + DVec3::Z * (0.14 * bubble);
        let pos = BezierCurve::new(vec![p0, p1, p2, p3]).map_err(|e| format!("{e:?}"))?;

        let inward = (origin - mid).normalize() * (chord * 0.75) + DVec3::Z * (bubble * 0.45);
        let ribbon = match continuity {
            "G0" => BoundaryRibbon::from_curve(pos),
            "G1" => {
                let d1 = BezierCurve::new(vec![inward, inward]).map_err(|e| format!("{e:?}"))?;
                BoundaryRibbon::from_curve_g1(pos, d1)
            }
            _ => {
                let d1 = BezierCurve::new(vec![inward, inward]).map_err(|e| format!("{e:?}"))?;
                let d2 = BezierCurve::new(vec![
                    DVec3::Z * (-0.35 * bubble),
                    DVec3::Z * (-0.35 * bubble),
                ])
                .map_err(|e| format!("{e:?}"))?;
                BoundaryRibbon::from_curve_g2(pos, d1, d2)
            }
        };
        ribbons.push(ribbon);
    }

    let mut patch = MultiSidedPatch::new(ribbons, 1e-4).map_err(|e| format!("{e}"))?;
    patch.fullness = tension.clamp(0.15, 1.3);
    patch.center_point.z += bubble;
    Ok(patch)
}

/// Exact geometric & mass properties measurement report for Inspector / Measure tool.
#[derive(Debug, Clone, Default)]
pub struct MeasureReport {
    pub volume: Option<f64>,
    pub surface_area: Option<f64>,
    pub centroid: Option<DVec3>,
    pub dims: Option<DVec3>,
    pub curve_length: Option<f64>,
    pub curve_closed: Option<bool>,
    pub edge_length: Option<f64>,
    pub pair_distance: Option<f64>,
    pub pair_min_clearance: Option<f64>,
}

impl StudioDoc {
    /// Computes exact geometric mass properties & distances for the current selection.
    pub fn measure_selection(
        &self,
        selected_ids: &[u64],
        picked_edge: Option<(u64, usize)>,
    ) -> MeasureReport {
        let mut rep = MeasureReport::default();
        if let Some((bid, ei)) = picked_edge
            && let Some(body) = self.bodies.iter().find(|b| b.id == bid)
            && let Some(em) = body.cache.edges_meta.iter().find(|e| e.edge_index == ei)
        {
            rep.edge_length = Some(em.length);
        }
        if selected_ids.len() >= 2
            && let (Some(a), Some(b)) = (
                self.bodies.iter().find(|x| x.id == selected_ids[0]),
                self.bodies.iter().find(|x| x.id == selected_ids[1]),
            )
        {
            let ca = (a.cache.aabb_min + a.cache.aabb_max) * 0.5;
            let cb = (b.cache.aabb_min + b.cache.aabb_max) * 0.5;
            rep.pair_distance = Some((cb - ca).length());
            // Exact AABB minimum separation distance (0 if overlapping)
            let dx = (a.cache.aabb_min.x - b.cache.aabb_max.x)
                .max(b.cache.aabb_min.x - a.cache.aabb_max.x)
                .max(0.0);
            let dy = (a.cache.aabb_min.y - b.cache.aabb_max.y)
                .max(b.cache.aabb_min.y - a.cache.aabb_max.y)
                .max(0.0);
            let dz = (a.cache.aabb_min.z - b.cache.aabb_max.z)
                .max(b.cache.aabb_min.z - a.cache.aabb_max.z)
                .max(0.0);
            rep.pair_min_clearance = Some((dx * dx + dy * dy + dz * dz).sqrt());
        }
        let Some(first_id) = selected_ids.first().copied() else {
            return rep;
        };
        let Some(body) = self.bodies.iter().find(|b| b.id == first_id) else {
            return rep;
        };
        let dims = body.cache.aabb_max - body.cache.aabb_min;
        if dims.x.is_finite() && dims.y.is_finite() && dims.z.is_finite() {
            rep.dims = Some(dims);
        }
        if let BodyKind::Curve3D { curve, closed } = &body.kind {
            rep.curve_length = Some(curve.arc_length(32));
            rep.curve_closed = Some(*closed);
        } else if !body.cache.triangles.is_empty() {
            let m = compute_mass_properties(&body.cache.positions, &body.cache.triangles, 1.0);
            rep.surface_area = Some(m.surface_area);
            if body.cache.closed {
                rep.volume = Some(m.volume.abs());
                rep.centroid = Some(m.centroid);
            }
        }
        rep
    }
}

/// Computes exact axis-angle `(axis, angle_rad)` rotating right-handed frame `[r0, s0, t0]`
/// onto `[r1, s1, t1]`, used by Bishop-RMF curve path arraying.
fn axis_angle_between_frames(
    r0: DVec3,
    s0: DVec3,
    t0: DVec3,
    r1: DVec3,
    s1: DVec3,
    t1: DVec3,
) -> Option<(DVec3, f64)> {
    // M = F1 * F0^T where columns of Fk are (rk, sk, tk)
    let m00 = r1.x * r0.x + s1.x * s0.x + t1.x * t0.x;
    let m01 = r1.x * r0.y + s1.x * s0.y + t1.x * t0.y;
    let m02 = r1.x * r0.z + s1.x * s0.z + t1.x * t0.z;
    let m10 = r1.y * r0.x + s1.y * s0.x + t1.y * t0.x;
    let m11 = r1.y * r0.y + s1.y * s0.y + t1.y * t0.y;
    let m12 = r1.y * r0.z + s1.y * s0.z + t1.y * t0.z;
    let m20 = r1.z * r0.x + s1.z * s0.x + t1.z * t0.x;
    let m21 = r1.z * r0.y + s1.z * s0.y + t1.z * t0.y;
    let m22 = r1.z * r0.z + s1.z * s0.z + t1.z * t0.z;

    let tr = m00 + m11 + m22;
    let cos_th = ((tr - 1.0) * 0.5).clamp(-1.0, 1.0);
    let theta = cos_th.acos();
    if theta < 1e-6 {
        return None;
    }
    if theta > PI - 1e-4 {
        // 180-degree rotation: pick largest column of M + I
        let c0 = DVec3::new(m00 + 1.0, m10, m20);
        let c1 = DVec3::new(m01, m11 + 1.0, m21);
        let c2 = DVec3::new(m02, m12, m22 + 1.0);
        let best = [c0, c1, c2]
            .into_iter()
            .max_by(|a, b| a.length_squared().total_cmp(&b.length_squared()))
            .unwrap();
        if best.length_squared() > 1e-12 {
            return Some((best.normalize(), PI));
        }
        return None;
    }
    let ax = DVec3::new(m21 - m12, m02 - m20, m10 - m01);
    if ax.length_squared() < 1e-12 {
        None
    } else {
        Some((ax.normalize(), theta))
    }
}

/// Fits a genuine Várady–Salvi–Vaitkus N-sided xNURBS `MultiSidedPatch` directly across 3..=6
/// real user-selected 3D boundary curves (auto-ordering and auto-orienting them into a closed loop!).
fn build_multisided_patch_from_curves(
    curves: &[NurbsCurve],
    continuity: &str,
    bubble: f64,
    tension: f64,
) -> Result<MultiSidedPatch, String> {
    let n = curves.len();
    if !(3..=6).contains(&n) {
        return Err("Multi-sided xNURBS curve fit requires 3 to 6 boundary curves".into());
    }
    // Order curves into a continuous closed loop
    let mut remaining: Vec<NurbsCurve> = curves.to_vec();
    let mut ordered: Vec<NurbsCurve> = vec![remaining.remove(0)];
    while !remaining.is_empty() {
        let cur_end = {
            let c = ordered.last().unwrap();
            c.evaluate(c.domain().1).point
        };
        let mut best: Option<(usize, bool, f64)> = None;
        for (i, cand) in remaining.iter().enumerate() {
            let (t0, t1) = cand.domain();
            let d_fwd = (cur_end - cand.evaluate(t0).point).length();
            let d_rev = (cur_end - cand.evaluate(t1).point).length();
            if best.is_none_or(|b| d_fwd < b.2) {
                best = Some((i, false, d_fwd));
            }
            if best.is_none_or(|b| d_rev < b.2) {
                best = Some((i, true, d_rev));
            }
        }
        let (idx, flip, _) = best.unwrap();
        let mut seg = remaining.remove(idx);
        if flip {
            seg = seg.reverse();
        }
        ordered.push(seg);
    }

    // Fit exact cubic Bezier curve to each ordered boundary curve, snapping corners cleanly
    let mut bezs: Vec<[DVec3; 4]> = Vec::with_capacity(n);
    for c in &ordered {
        let (t0, t1) = c.domain();
        let q0 = c.evaluate(t0).point;
        let q1 = c.evaluate(t0 + (t1 - t0) / 3.0).point;
        let q2 = c.evaluate(t0 + 2.0 * (t1 - t0) / 3.0).point;
        let q3 = c.evaluate(t1).point;
        // Exact cubic Bezier interpolating q0, q1, q2, q3 at t = 0, 1/3, 2/3, 1
        let b1 = (-5.0 * q0 + 18.0 * q1 - 9.0 * q2 + 2.0 * q3) / 6.0;
        let b2 = (2.0 * q0 - 9.0 * q1 + 18.0 * q2 - 5.0 * q3) / 6.0;
        bezs.push([q0, b1, b2, q3]);
    }
    // Snap consecutive corners to shared exact midpoint for airtight G0 loop closure
    for i in 0..n {
        let next = (i + 1) % n;
        let shared = (bezs[i][3] + bezs[next][0]) * 0.5;
        bezs[i][3] = shared;
        bezs[next][0] = shared;
    }

    let corners: Vec<DVec3> = bezs.iter().map(|b| b[0]).collect();
    let center = corners.iter().copied().fold(DVec3::ZERO, |a, b| a + b) / (n as f64);
    let loop_n = curve_ops::plane_normal(&corners);

    let mut ribbons = Vec::with_capacity(n);
    for b in &bezs {
        let pos = BezierCurve::new(b.to_vec()).map_err(|e| format!("{e:?}"))?;
        let mid = pos.evaluate(0.5).point;
        let chord = (b[3] - b[0]).length().max(0.1);
        let to_center = center - mid;
        let inward_dir = if to_center.length_squared() > 1e-10 {
            to_center.normalize()
        } else {
            DVec3::X
        };
        let inward = inward_dir * (chord * 0.75) + loop_n * (bubble * 0.45);
        let ribbon = match continuity {
            "G0" => BoundaryRibbon::from_curve(pos),
            "G1" => {
                let d1 = BezierCurve::new(vec![inward, inward]).map_err(|e| format!("{e:?}"))?;
                BoundaryRibbon::from_curve_g1(pos, d1)
            }
            _ => {
                let d1 = BezierCurve::new(vec![inward, inward]).map_err(|e| format!("{e:?}"))?;
                let d2 =
                    BezierCurve::new(vec![loop_n * (-0.35 * bubble), loop_n * (-0.35 * bubble)])
                        .map_err(|e| format!("{e:?}"))?;
                BoundaryRibbon::from_curve_g2(pos, d1, d2)
            }
        };
        ribbons.push(ribbon);
    }

    let mut patch = MultiSidedPatch::new(ribbons, 1e-2).map_err(|e| format!("{e}"))?;
    patch.fullness = tension.clamp(0.15, 1.3);
    patch.center_point += loop_n * bubble;
    Ok(patch)
}

/// Möller–Trumbore ray-triangle intersection returning positive ray distance `t` if hit.
fn ray_tri_intersect(orig: DVec3, dir: DVec3, v0: DVec3, v1: DVec3, v2: DVec3) -> Option<f64> {
    let e1 = v1 - v0;
    let e2 = v2 - v0;
    let p = dir.cross(e2);
    let det = e1.dot(p);
    if det.abs() < 1e-11 {
        return None;
    }
    let inv = 1.0 / det;
    let tv = orig - v0;
    let u = tv.dot(p) * inv;
    if !(0.0..=1.0).contains(&u) {
        return None;
    }
    let q = tv.cross(e1);
    let v = dir.dot(q) * inv;
    if v < 0.0 || u + v > 1.0 {
        return None;
    }
    let t = e2.dot(q) * inv;
    if t > 0.0 { Some(t) } else { None }
}

fn sanitize_stem(name: &str) -> String {
    let mut out = String::new();
    for c in name.chars() {
        if c.is_ascii_alphanumeric() || c == '_' || c == '-' {
            out.push(c.to_ascii_lowercase());
        } else if c == ' ' || c == '.' {
            out.push('_');
        }
    }
    if out.is_empty() {
        "aether_body".into()
    } else {
        out
    }
}

// ============================= Lightweight Zero-Dep JSON Parsers =============================

pub(crate) fn json_find_val<'a>(json: &'a str, key: &str) -> Option<&'a str> {
    let needle = format!("\"{key}\"");
    let pos = json.find(&needle)?;
    let rest = &json[pos + needle.len()..];
    let colon = rest.find(':')?;
    Some(rest[colon + 1..].trim_start())
}

pub(crate) fn json_str(json: &str, key: &str, default: &str) -> String {
    let Some(val) = json_find_val(json, key) else {
        return default.to_string();
    };
    let Some(inner) = val.strip_prefix('"') else {
        return default.to_string();
    };
    let Some(end) = inner.find('"') else {
        return default.to_string();
    };
    inner[..end].to_string()
}

pub(crate) fn json_f64(json: &str, key: &str, default: f64) -> f64 {
    let Some(val) = json_find_val(json, key) else {
        return default;
    };
    let end = val
        .find(|c: char| {
            !c.is_ascii_digit() && c != '.' && c != '-' && c != '+' && c != 'e' && c != 'E'
        })
        .unwrap_or(val.len());
    val[..end].parse::<f64>().unwrap_or(default)
}

pub(crate) fn json_u64(json: &str, key: &str, default: u64) -> u64 {
    json_f64(json, key, default as f64).round().max(0.0) as u64
}

pub(crate) fn json_usize(json: &str, key: &str, default: usize) -> usize {
    json_f64(json, key, default as f64).round().max(0.0) as usize
}

pub(crate) fn json_bool(json: &str, key: &str, default: bool) -> bool {
    let Some(val) = json_find_val(json, key) else {
        return default;
    };
    if val.starts_with("true") {
        true
    } else if val.starts_with("false") {
        false
    } else {
        default
    }
}

/// Parses `"points":[x0,y0,x1,y1,...]` flat numeric array into `Vec<DVec2>`.
fn json_vec2_array(json: &str, key: &str) -> Vec<DVec2> {
    let Some(val) = json_find_val(json, key) else {
        return Vec::new();
    };
    let Some(rest) = val.strip_prefix('[') else {
        return Vec::new();
    };
    let Some(end) = rest.find(']') else {
        return Vec::new();
    };
    let nums: Vec<f64> = rest[..end]
        .split(',')
        .filter_map(|s| s.trim().parse::<f64>().ok())
        .collect();
    nums.as_chunks::<2>()
        .0
        .iter()
        .map(|c| DVec2::new(c[0], c[1]))
        .collect()
}

/// The points of a list of coordinates, `"points3":[x,y,z,x,y,z]`.
fn json_points(json: &str, key: &str) -> Vec<DVec3> {
    let list = json_find_val(json, key).and_then(|v| v.strip_prefix('[')?.split(']').next());
    let numbers: Vec<f64> = list
        .into_iter()
        .flat_map(|l| l.split(','))
        .filter_map(|v| v.trim().parse().ok())
        .collect();
    numbers
        .as_chunks::<3>()
        .0
        .iter()
        .map(|c| DVec3::new(c[0], c[1], c[2]))
        .collect()
}

/// Parses `"edges":[0,1,2]` numeric array into `Vec<usize>`.
pub(crate) fn json_usize_array(json: &str, key: &str) -> Vec<usize> {
    let Some(val) = json_find_val(json, key) else {
        return Vec::new();
    };
    let Some(rest) = val.strip_prefix('[') else {
        return Vec::new();
    };
    let Some(end) = rest.find(']') else {
        return Vec::new();
    };
    rest[..end]
        .split(',')
        .filter_map(|s| s.trim().parse::<usize>().ok())
        .collect()
}

/// Parses `"ids":[1,2]` numeric array into `Vec<u64>`.
pub(crate) fn json_u64_array(json: &str, key: &str) -> Vec<u64> {
    let Some(val) = json_find_val(json, key) else {
        return Vec::new();
    };
    let Some(rest) = val.strip_prefix('[') else {
        return Vec::new();
    };
    let Some(end) = rest.find(']') else {
        return Vec::new();
    };
    rest[..end]
        .split(',')
        .filter_map(|s| s.trim().parse::<u64>().ok())
        .collect()
}

/// Resolves target body IDs from either `"ids":[...]` or fallback `"id":N`.
/// The names and values at the top level of a JSON object, as they are written there.
pub(crate) fn json_fields(json: &str) -> Vec<(&str, &str)> {
    let inner = json.trim().trim_start_matches('{');
    let inner = inner.strip_suffix('}').unwrap_or(inner);
    let (mut depth, mut quoted, mut escaped, mut from) = (0, false, false, 0);
    let mut parts = Vec::new();
    for (i, c) in inner.char_indices() {
        match c {
            _ if escaped => escaped = false,
            '\\' if quoted => escaped = true,
            '"' => quoted ^= true,
            _ if quoted => {}
            '[' | '{' => depth += 1,
            ']' | '}' => depth -= 1,
            ',' if depth == 0 => {
                parts.push(&inner[from..i]);
                from = i + 1;
            }
            _ => {}
        }
    }
    parts.push(&inner[from..]);
    let field = |p: &'_ str| -> Option<(usize, usize)> {
        let start = p.find('"')? + 1;
        Some((start, start + p[start..].find('"')?))
    };
    parts
        .into_iter()
        .filter_map(|p| {
            let (a, b) = field(p)?;
            Some((&p[a..b], p[b + 1..].trim_start().strip_prefix(':')?.trim()))
        })
        .collect()
}

pub(crate) fn target_ids_from_json(json: &str) -> Vec<u64> {
    let ids = json_u64_array(json, "ids");
    if !ids.is_empty() {
        return ids;
    }
    let single = json_u64(json, "id", 0);
    if single > 0 { vec![single] } else { Vec::new() }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// The volume inside, negative if the faces look inwards.
    fn mesh_signed_volume(c: &crate::body::DisplayCache) -> f64 {
        let p = |i: u32| c.positions[i as usize];
        c.triangles
            .iter()
            .map(|&[a, b, c]| p(a).dot(p(b).cross(p(c))) / 6.0)
            .sum()
    }

    #[test]
    fn step_import_keeps_each_curved_solid_as_its_own_exact_body() {
        let mut step = String::from("ISO-10303-21;\nHEADER;\nENDSEC;\nDATA;\n");
        for (i, x) in [0.0, 10.0].into_iter().enumerate() {
            let b = i * 20;
            let id = |k: usize| b + k;
            step.push_str(&format!(
                "#{}=CARTESIAN_POINT('',({x:?},0.,0.));\n\
                 #{}=DIRECTION('',(0.,0.,1.));\n\
                 #{}=DIRECTION('',(1.,0.,0.));\n\
                 #{}=AXIS2_PLACEMENT_3D('',#{},#{},#{});\n\
                 #{}=SPHERICAL_SURFACE('',#{},2.);\n\
                 #{}=CARTESIAN_POINT('',({x:?},0.,2.));\n\
                 #{}=VERTEX_POINT('',#{});\n\
                 #{}=VERTEX_LOOP('',#{});\n\
                 #{}=FACE_BOUND('',#{},.T.);\n\
                 #{}=ADVANCED_FACE('',(#{}),#{},.T.);\n\
                 #{}=CLOSED_SHELL('',(#{}));\n\
                 #{}=MANIFOLD_SOLID_BREP('',#{});\n",
                id(1),
                id(2),
                id(3),
                id(4),
                id(1),
                id(2),
                id(3),
                id(5),
                id(4),
                id(6),
                id(7),
                id(6),
                id(8),
                id(7),
                id(9),
                id(8),
                id(10),
                id(9),
                id(5),
                id(11),
                id(10),
                id(12),
                id(11)
            ));
        }
        step.push_str("ENDSEC;\nEND-ISO-10303-21;\n");

        let mut doc = StudioDoc::new();
        let before = doc.bodies.len();
        doc.import_step("two_balls.step", &step)
            .expect("import succeeds");
        let added = &doc.bodies[before..];
        assert_eq!(added.len(), 2);
        for (body, x) in added.iter().zip([0.0, 10.0]) {
            assert!(matches!(&body.kind, BodyKind::Surfaces { faces } if faces.len() == 1));
            let want = 4.0 / 3.0 * std::f64::consts::PI * 8.0;
            let got = doc
                .measure_selection(&[body.id], None)
                .volume
                .expect("it is closed");
            assert!(
                (got - want).abs() < 0.02 * want,
                "got {got}, expected {want}"
            );
            let (lo, hi) = (body.cache.aabb_min, body.cache.aabb_max);
            assert!((lo.x - (x - 2.0)).abs() < 0.05 && (hi.x - (x + 2.0)).abs() < 0.05);
        }
    }

    #[test]
    fn groups_locks_isolation_and_moving_several() {
        let mut doc = StudioDoc::new();
        assert_eq!(doc.bodies.len(), 3);

        // 1. Outliner Group (`Ctrl+G`) & Ungroup (`Alt+G`)
        doc.execute_command(r#"{"op":"group","ids":[1,2],"name":"Housing"}"#)
            .expect("group succeeds");
        assert_eq!(doc.bodies[0].group.as_deref(), Some("Housing"));
        assert_eq!(doc.bodies[1].group.as_deref(), Some("Housing"));
        assert_eq!(doc.bodies[2].group, None);

        // 2. Lock / Unlock toggle
        doc.execute_command(r#"{"op":"set_locked","id":2,"locked":true}"#)
            .expect("set_locked succeeds");
        assert!(doc.bodies[1].locked);

        // 3. Isolate toggle (`.`): hides all non-selected, calling again restores all!
        doc.execute_command(r#"{"op":"isolate","ids":[1]}"#)
            .expect("isolate enters");
        assert!(doc.bodies[0].visible);
        assert!(!doc.bodies[1].visible);
        assert!(!doc.bodies[2].visible);
        doc.execute_command(r#"{"op":"isolate","ids":[1]}"#)
            .expect("isolate exits");
        assert!(doc.bodies.iter().all(|b| b.visible));

        // 4. Hide selected (`H`) & Unhide All (`Alt+H`)
        doc.execute_command(r#"{"op":"hide_selected","ids":[2,3]}"#)
            .expect("hide_selected succeeds");
        assert!(!doc.bodies[1].visible && !doc.bodies[2].visible);
        doc.execute_command(r#"{"op":"show_all"}"#)
            .expect("show_all succeeds");
        assert!(doc.bodies.iter().all(|b| b.visible));

        // 5. Multi-body modal translate / rotate / scale
        doc.execute_command(r#"{"op":"translate","ids":[1,2],"dx":0.5,"dy":0.0,"dz":0.0}"#)
            .expect("multi-body translate succeeds");
        doc.execute_command(r#"{"op":"rotate","ids":[1,2],"axis":"z","deg":15.0}"#)
            .expect("multi-body rotate succeeds");
        doc.execute_command(r#"{"op":"scale","ids":[1,2],"sx":1.1,"sy":1.1,"sz":1.1}"#)
            .expect("multi-body scale succeeds");

        // 7. Ungroup restores group = None
        doc.execute_command(r#"{"op":"ungroup","ids":[1,2]}"#)
            .expect("ungroup succeeds");
        assert!(doc.bodies[0].group.is_none() && doc.bodies[1].group.is_none());
    }

    #[test]
    fn curves_cv_drag_mirror_arrays_pipe_assets_and_svg() {
        let mut doc = StudioDoc::new();
        doc.execute_command(r#"{"op":"preset","preset":"empty"}"#)
            .expect("clear scene");

        // 1. First-class 3D Curves (Slot, Circle, Spline, Helix) + Curvature Combs
        doc.execute_command(r#"{"op":"create_curve","kind":"slot","len":4.4,"w":1.4}"#)
            .expect("create slot curve");
        let slot_id = doc.bodies.last().unwrap().id;
        assert!(
            !doc.bodies.last().unwrap().cache.triangles.is_empty(),
            "closed slot emits clickable region mesh"
        );
        assert!(
            !doc.bodies.last().unwrap().cache.comb_lines.is_empty(),
            "curved slot emits curvature comb lines"
        );

        // The closed slot with its ends closes off a volume.
        doc.execute_command(&format!(
            r#"{{"op":"extrude_curve","id":{slot_id},"depth":1.5,"draft_deg":2.0}}"#
        ))
        .expect("extrude closed slot curve");
        assert!(doc.bodies.last().unwrap().cache.closed);
        // The curve is now in that object, so the next commands take a new one.
        doc.execute_command(r#"{"op":"create_curve","kind":"slot","len":4.4,"w":1.4}"#)
            .expect("create slot curve");
        let slot_id = doc.bodies.last().unwrap().id;

        // Offset Curve + Rebuild Curve + Bridge 2 Splines
        doc.execute_command(&format!(
            r#"{{"op":"offset_curve","id":{slot_id},"distance":0.35}}"#
        ))
        .expect("offset_curve succeeds");
        doc.execute_command(
            r#"{"op":"create_curve","kind":"spline","len":4.0,"amp":0.8,"oz":0.5}"#,
        )
        .expect("create spline A");
        let sp_a = doc.bodies.last().unwrap().id;
        doc.execute_command(
            r#"{"op":"create_curve","kind":"spline","len":4.0,"amp":0.6,"ox":5.5,"oz":1.0}"#,
        )
        .expect("create spline B");
        let sp_b = doc.bodies.last().unwrap().id;
        doc.execute_command(&format!(
            r#"{{"op":"bridge_curves","ids":[{sp_a},{sp_b}],"tension":0.45}}"#
        ))
        .expect("bridge_curves succeeds");
        doc.execute_command(&format!(
            r#"{{"op":"rebuild_curve","id":{sp_a},"degree":3,"spans":5}}"#
        ))
        .expect("rebuild_curve succeeds");

        // Live 3D CV Drag Editing (`move_cv`) on Curve3D!
        let before_cv = doc
            .bodies
            .iter()
            .find(|b| b.id == sp_a)
            .unwrap()
            .cache
            .cv_points[2];
        doc.execute_command(&format!(
            r#"{{"op":"move_cv","id":{sp_a},"cv_index":2,"dx":0.0,"dy":0.25,"dz":0.75}}"#
        ))
        .expect("move_cv on Curve3D succeeds");
        let after_cv = doc
            .bodies
            .iter()
            .find(|b| b.id == sp_a)
            .unwrap()
            .cache
            .cv_points[2];
        assert!((after_cv.z - (before_cv.z + 0.75)).abs() < 1e-6);

        // Pipe (`P`) along 3D Spline -> exact Bishop-RMF NURBS Tube!
        doc.execute_command(&format!(
            r#"{{"op":"pipe","curve_id":{sp_a},"radius":0.32}}"#
        ))
        .expect("pipe");
        assert!(doc.bodies.last().unwrap().cache.closed, "it has ends");

        // Exact Mirror (`Alt+X`) which still looks outwards
        doc.execute_command(
            r#"{"op":"create_box","w":2.0,"d":2.0,"h":2.0,"x":3.0,"y":0.0,"z":0.0}"#,
        )
        .expect("create box for mirror");
        let mbox_id = doc.bodies.last().unwrap().id;
        doc.execute_command(&format!(
            r#"{{"op":"mirror","ids":[{mbox_id}],"plane":"yz","keep_original":true}}"#
        ))
        .expect("mirror across YZ succeeds");
        let mirrored = doc.bodies.last().unwrap();
        assert!(mirrored.cache.closed);
        let volume = mesh_signed_volume(&mirrored.cache);
        assert!((volume - 8.0).abs() < 1e-9, "turned inside out: {volume}");

        // Rectangular, Radial & Curve Arrays!
        let pre_arr = doc.bodies.len();
        doc.execute_command(&format!(
            r#"{{"op":"array_linear","ids":[{mbox_id}],"count":3,"dx":2.5,"dy":0,"dz":0}}"#
        ))
        .expect("array_linear succeeds");
        assert_eq!(doc.bodies.len(), pre_arr + 2);
        doc.execute_command(&format!(
            r#"{{"op":"array_radial","ids":[{mbox_id}],"count":4,"axis":"z","total_deg":360}}"#
        ))
        .expect("array_radial succeeds");
        assert_eq!(doc.bodies.len(), pre_arr + 5);
        doc.execute_command(&format!(
            r#"{{"op":"array_curve","ids":[{mbox_id},{sp_b}],"count":4}}"#
        ))
        .expect("array_curve succeeds");
        assert_eq!(doc.bodies.len(), pre_arr + 9);

        // Assets: Save custom asset + Re-spawn + Delete custom
        doc.execute_command(&format!(
            r#"{{"op":"save_asset","id":{mbox_id},"name":"Custom Block","category":"User"}}"#
        ))
        .expect("save custom asset");
        let saved_key = doc.custom_assets[0].key.clone();
        doc.execute_command(&format!(
            r#"{{"op":"spawn_asset","key":"{saved_key}","x":-4,"y":5,"z":0}}"#
        ))
        .expect("spawn saved user asset");
        doc.execute_command(&format!(r#"{{"op":"delete_asset","key":"{saved_key}"}}"#))
            .expect("delete custom asset");

        // Hidden-Line 2D Technical Vector Drawing (.SVG) Export!
        let (_, svg) = doc
            .export_svg(None, 0.72, 0.48, true)
            .expect("export_svg succeeds");
        assert!(svg.contains("<svg "), "missing svg root");
        assert!(
            svg.contains(r#"id="visible-lines""#),
            "missing visible-lines layer"
        );
        assert!(
            svg.contains(r#"id="hidden-lines""#),
            "missing occluded dashed hidden-lines layer"
        );
    }

    #[test]
    fn loft_sweep_square_xnurbs_thicken_and_combs() {
        let mut doc = StudioDoc::new();
        doc.execute_command(r#"{"op":"preset","preset":"surfacing"}"#)
            .expect("load surfacing showcase preset");
        assert!(
            doc.bodies.len() >= 5,
            "surfacing preset has 3 curves and 2 patches"
        );

        // 1. Loft the 3 selected curves -> Exact NURBS Surface with analytical curvature combs!
        let sections: Vec<u64> = doc.bodies[..3].iter().map(|b| b.id).collect();
        let loft_msg = doc
            .execute_command(&format!(r#"{{"op":"loft","ids":{sections:?}}}"#))
            .expect("loft 3 curves succeeds");
        assert!(
            loft_msg.contains("through 3 curves"),
            "loft_msg = {loft_msg}"
        );
        let loft_id = doc.bodies.last().unwrap().id;
        assert!(
            !doc.bodies.last().unwrap().cache.comb_lines.is_empty(),
            "Loft NURBS surface must generate auto-scale analytical curvature combs"
        );

        // 2. Live 3D CV editing on a NURBS surface (`move_cv`) + Thicken into 6-patch closed NURBS shell + Unjoin + Re-Join!
        doc.execute_command(&format!(
            r#"{{"op":"move_cv","id":{loft_id},"cv_index":4,"dx":0,"dy":0,"dz":0.6}}"#
        ))
        .expect("move_cv on NURBS surface succeeds");
        doc.execute_command(&format!(
            r#"{{"op":"thicken","id":{loft_id},"thickness":0.25}}"#
        ))
        .expect("thicken NURBS sheet succeeds");
        assert!(doc.bodies.last().unwrap().cache.closed);
        let thick_id = doc.bodies.last().unwrap().id;
        let (_, step_thick) = doc
            .export_step(Some(thick_id))
            .expect("thickened NURBS exports to STEP AP242");
        assert!(step_thick.contains("B_SPLINE_SURFACE"));
        let pre_unjoin = doc.bodies.len();
        doc.execute_command(&format!(r#"{{"op":"unjoin_body","id":{thick_id}}}"#))
            .expect("unjoin 6-patch NURBS succeeds");
        assert_eq!(doc.bodies.len(), pre_unjoin + 5);
        let last_two: Vec<u64> = doc.bodies[doc.bodies.len() - 2..]
            .iter()
            .map(|b| b.id)
            .collect();
        doc.execute_command(&format!(
            r#"{{"op":"join_bodies","ids":[{},{}]}}"#,
            last_two[0], last_two[1]
        ))
        .expect("join 2 NURBS sheets succeeds");

        // 3. 1-Rail & 2-Rail Sweep + Square Coons Patch
        let p = |x: f64, y: f64| DVec3::new(x, y, 0.3 * x * y);
        let sides = [
            [p(0.0, 0.0), p(4.0, 0.0)],
            [p(0.0, 3.0), p(4.0, 3.0)],
            [p(0.0, 0.0), p(0.0, 3.0)],
            [p(4.0, 0.0), p(4.0, 3.0)],
        ]
        .map(|e| {
            doc.add_body(
                "Side",
                BodyKind::Curve3D {
                    curve: curve_ops::through(&e, 1).unwrap(),
                    closed: false,
                },
            )
        });
        for (op, ids) in [("sweep", &sides[..3]), ("square_patch", &sides)] {
            doc.execute_command(&format!(r#"{{"op":"{op}","ids":{ids:?}}}"#))
                .unwrap_or_else(|e| panic!("{op}: {e}"));
            let c = &doc.bodies.last().unwrap().cache;
            assert!(
                (c.aabb_max - p(4.0, 3.0)).length() < 1e-6,
                "{op}: {:?}",
                c.aabb_max
            );
        }

        // 4. Adaptive 4-sided xNURBS + Genuine 5-sided Ribbon xNURBS + Live Bubble Sculpt
        let xn4 = doc
            .execute_command(
                r#"{"op":"xnurbs_patch","sides":4,"continuity":"G2","bubble":0.5,"tension":0.55}"#,
            )
            .expect("4-sided adaptive xNURBS succeeds");
        assert!(xn4.contains("G2"), "xn4 = {xn4}");
        let xn5 = doc
            .execute_command(
                r#"{"op":"xnurbs_patch","sides":5,"continuity":"G2","bubble":0.65,"tension":0.50}"#,
            )
            .expect("5-sided Várady-Salvi-Vaitkus xNURBS succeeds");
        assert!(
            matches!(doc.bodies.last().unwrap().kind, BodyKind::MultiSided { .. }),
            "xn5 = {xn5}"
        );
        let xn5_id = doc.bodies.last().unwrap().id;
        doc.execute_command(&format!(
            r#"{{"op":"update_multisided","id":{xn5_id},"bubble":0.95,"fullness":0.62}}"#
        ))
        .expect("live update_multisided sculpt succeeds");
        doc.execute_command(&format!(
            r#"{{"op":"move_cv","id":{xn5_id},"cv_index":0,"dx":0,"dy":0,"dz":0.2}}"#
        ))
        .expect("live CV drag on MultiSided bubble center succeeds");

        // 6. Symmetric & Collinear Class-A Edge Align modes
        doc.execute_command(
            r#"{"op":"create_class_a","crown_a":0.4,"crown_b":-0.7,"continuity":"G2","fair":true}"#,
        )
        .expect("create_class_a succeeds");
        let ca_id = doc.bodies.last().unwrap().id;
        doc.execute_command(&format!(
            r#"{{"op":"align_class_a","id":{ca_id},"continuity":"G3","mode":"symmetric","fair":true}}"#
        ))
        .expect("symmetric Class-A edge align succeeds");
        doc.execute_command(&format!(
            r#"{{"op":"align_class_a","id":{ca_id},"continuity":"G2","mode":"collinear","fair":true}}"#
        ))
        .expect("collinear Class-A edge align succeeds");
    }

    #[test]
    fn trimmed_iges_opens_and_saves_with_its_trims() {
        let sheet = NurbsSurface::plane(DVec3::ZERO, DVec3::X, DVec3::Y, (0.0, 10.0), (0.0, 6.0));
        let hole = kernel_geom::TrimLoop2D::rectangle((2.0, 4.0), (1.0, 5.0), false).unwrap();
        let mut t = TrimmedNurbsSurface::untrimmed(sheet.unwrap());
        t.add_hole_loop(hole).unwrap();
        let model = NurbsModelRef {
            trimmed: &[&t],
            ..NurbsModelRef::default()
        };
        let mut doc = StudioDoc::new();
        doc.bodies.clear();
        let text = export_nurbs_model_iges("plate", &model);
        doc.import_iges_text("plate", &text).expect("import");
        assert_eq!(doc.bodies.len(), 1);
        let (_, again) = doc.export_iges(Some(doc.bodies[0].id)).expect("export");
        let back = import_iges_file(&again).expect("read back");
        assert_eq!((back.trimmed.len(), back.surfaces.len()), (1, 0));
        assert_eq!(back.trimmed[0].inner_loops, t.inner_loops);
    }

    #[test]
    fn curve_commands_arrays_mirrors_patches_and_measures() {
        let mut doc = StudioDoc::new();
        doc.execute_command(r#"{"op":"preset","preset":"empty"}"#)
            .unwrap();

        // Edges become curves
        doc.execute_command(
            r#"{"op":"create_box","w":3.0,"d":3.0,"h":2.5,"x":0.0,"y":8.0,"z":0.0}"#,
        )
        .unwrap();
        let dbox_id = doc.bodies.last().unwrap().id;
        let ext_c_msg = doc
            .execute_command(&format!(
                r#"{{"op":"extract_edge_curve","id":{dbox_id},"edges":[0,1]}}"#
            ))
            .expect("extract_edge_curve succeeds");
        assert!(
            matches!(doc.bodies.last().unwrap().kind, BodyKind::Curve3D { .. }),
            "{ext_c_msg}"
        );

        // 4. Open Curve Extrude -> Ruled NURBS Sheet + Split Curve -> Join Curves + Flip Curve
        doc.execute_command(r#"{"op":"create_curve","kind":"arc","r":2.0,"sweep_deg":120}"#)
            .unwrap();
        let arc_id = doc.bodies.last().unwrap().id;
        doc.execute_command(&format!(
            r#"{{"op":"extrude_curve","id":{arc_id},"depth":2.0}}"#
        ))
        .expect("open curve extrude into ruled NURBS sheet must succeed!");
        let sheet = doc.bodies.last().unwrap();
        assert!(sheet.kind.faces().len() == 1 && !sheet.cache.closed);
        doc.execute_command(r#"{"op":"create_curve","kind":"arc","r":2.0,"sweep_deg":120}"#)
            .unwrap();
        let arc_id = doc.bodies.last().unwrap().id;

        // Offset open curve on VERTICAL XZ plane (previously hardcoded DVec3::Z!)
        doc.execute_command(
            r#"{"op":"create_curve","kind":"arc","r":2.0,"sweep_deg":90,"nx":0,"ny":1,"nz":0}"#,
        )
        .unwrap();
        let xz_arc_id = doc.bodies.last().unwrap().id;
        doc.execute_command(&format!(
            r#"{{"op":"offset_curve","id":{xz_arc_id},"distance":0.4}}"#
        ))
        .expect("offset open curve in vertical XZ CPlane succeeds");
        let off_xz = doc.bodies.last().unwrap();
        // Every point of the offset curve on XZ plane must stay in y ≈ 0 (NOT kicked out along Y)!
        if let BodyKind::Curve3D { curve, .. } = &off_xz.kind {
            let p_mid = curve.evaluate(0.5).point;
            assert!(
                p_mid.y.abs() < 1e-3,
                "XZ open curve offset left its plane! p_mid={p_mid:?}"
            );
        }

        // Offset closed degree-1 rectangle must stay exact degree-1 sharp polygon!
        doc.execute_command(r#"{"op":"create_curve","kind":"rect","w":4.0,"h":2.0}"#)
            .unwrap();
        let rect_cid = doc.bodies.last().unwrap().id;
        doc.execute_command(&format!(
            r#"{{"op":"offset_curve","id":{rect_cid},"distance":0.5}}"#
        ))
        .expect("sharp polygon offset succeeds");
        if let BodyKind::Curve3D { curve, closed } = &doc.bodies.last().unwrap().kind {
            assert!(
                *closed && curve.degree() == 1,
                "closed rect offset must stay degree-1 sharp polygon"
            );
        }

        // Split -> Flip -> Join curves back together
        doc.execute_command(&format!(r#"{{"op":"split_curve","id":{arc_id},"t":0.5}}"#))
            .unwrap();
        let arc_b_id = doc.bodies.last().unwrap().id;
        doc.execute_command(&format!(r#"{{"op":"flip_curve","ids":[{arc_b_id}]}}"#))
            .unwrap();
        let join_msg = doc
            .execute_command(&format!(
                r#"{{"op":"join_curves","ids":[{arc_id},{arc_b_id}]}}"#
            ))
            .expect("join_curves after split & flip succeeds");
        assert!(join_msg.contains("Joined 2 curves"), "join_msg={join_msg}");

        // 5. A revolved curve
        doc.execute_command(r#"{"op":"create_curve","kind":"rect","w":1.0,"h":2.0,"ox":2.0,"oy":0.0,"oz":1.0,"nx":0,"ny":1,"nz":0}"#).unwrap();
        let prof_cid = doc.bodies.last().unwrap().id;
        doc.execute_command(&format!(
            r#"{{"op":"revolve_curve","id":{prof_cid},"axis":"z","angle_deg":360,"solid":true}}"#
        ))
        .expect("revolve_curve succeeds");
        let ring = doc.bodies.last().unwrap();
        assert!(ring.cache.closed);
        // The area of the profile along the way of its middle.
        let volume = doc.measure_selection(&[ring.id], None).volume.unwrap();
        assert!((volume - 2.0 * 2.0 * PI * 2.0).abs() < 0.1, "{volume}");

        // 6. Bishop-Frame Array Curve must ROTATE instances along a 90° curved arc!
        doc.execute_command(
            r#"{"op":"create_box","w":1.6,"d":0.3,"h":0.3,"x":0.0,"y":0.0,"z":0.0}"#,
        )
        .unwrap();
        let bar_id = doc.bodies.last().unwrap().id;
        doc.execute_command(r#"{"op":"create_curve","kind":"arc","r":4.0,"sweep_deg":90}"#)
            .unwrap();
        let path_arc_id = doc.bodies.last().unwrap().id;
        doc.execute_command(&format!(
            r#"{{"op":"array_curve","ids":[{bar_id},{path_arc_id}],"count":3}}"#
        ))
        .expect("Bishop-frame curve array succeeds");
        let inst0 = &doc.bodies[doc.bodies.len() - 3];
        let inst_last = doc.bodies.last().unwrap();
        let dim0 = inst0.cache.aabb_max - inst0.cache.aabb_min;
        let dim_last = inst_last.cache.aabb_max - inst_last.cache.aabb_min;
        // Over a 90° turn, X and Y extents of the elongated bar swap (proving real Bishop rotation!)
        assert!(
            (dim0.x - dim_last.x).abs() > 0.8 && (dim0.y - dim_last.y).abs() > 0.8,
            "Curve Array must rotate instances into Bishop frame! dim0={dim0:?}, dim_last={dim_last:?}"
        );

        use kernel_geom::ParametricSurface as _;
        // 7. Mirror NURBS surface preserves outward normal direction (does NOT flip inside-out!)
        let (sheet, normal) = doc
            .bodies
            .iter()
            .find_map(|b| match b.kind.faces().as_slice() {
                [f] => Some((b.id, f.surface.evaluate(0.5, 0.5).normal().unwrap())),
                _ => None,
            })
            .unwrap();
        doc.execute_command(&format!(
            r#"{{"op":"mirror","ids":[{sheet}],"plane":"yz","keep_original":true}}"#
        ))
        .unwrap();
        let mirrored = doc.bodies.last().unwrap().kind.faces()[0].clone();
        let got = mirrored.surface.evaluate(0.5, 0.5).normal().unwrap();
        assert!(
            got.dot(DVec3::new(-normal.x, normal.y, normal.z)) > 0.99,
            "{got:?} {normal:?}"
        );

        // 8. Real-Curve xNURBS Patch across 4 actual user curves!
        doc.execute_command(r#"{"op":"preset","preset":"empty"}"#)
            .unwrap();
        let make_edge_curve = |doc: &mut StudioDoc, a: DVec3, b: DVec3| -> u64 {
            let mid = (a + b) * 0.5 + DVec3::new(0.0, 0.0, 0.3);
            let c = curve_ops::through(&[a, mid, b], 2).unwrap();
            doc.add_body(
                "Edge",
                BodyKind::Curve3D {
                    curve: c,
                    closed: false,
                },
            )
        };
        let p0 = DVec3::new(-2.0, -2.0, 0.0);
        let p1 = DVec3::new(2.0, -2.0, 0.0);
        let p2 = DVec3::new(2.0, 2.0, 0.0);
        let p3 = DVec3::new(-2.0, 2.0, 0.0);
        let c0 = make_edge_curve(&mut doc, p0, p1);
        let c1 = make_edge_curve(&mut doc, p1, p2);
        let c2 = make_edge_curve(&mut doc, p2, p3);
        let c3 = make_edge_curve(&mut doc, p3, p0);
        let xn_msg = doc
            .execute_command(&format!(
                r#"{{"op":"xnurbs_patch","ids":[{c0},{c1},{c2},{c3}],"continuity":"G2","bubble":0.4,"tension":0.55}}"#
            ))
            .expect("xNURBS fit across 4 real user boundary curves succeeds");
        assert!(xn_msg.contains("4 user boundary curves"), "xn_msg={xn_msg}");

        // 9. Exact Mass Properties & Measurement
        doc.execute_command(
            r#"{"op":"create_box","w":2.0,"d":3.0,"h":4.0,"x":0.0,"y":0.0,"z":0.0}"#,
        )
        .unwrap();
        let mb1 = doc.bodies.last().unwrap().id;
        doc.execute_command(
            r#"{"op":"create_box","w":2.0,"d":3.0,"h":4.0,"x":5.0,"y":0.0,"z":0.0}"#,
        )
        .unwrap();
        let mb2 = doc.bodies.last().unwrap().id;
        let m1 = doc.measure_selection(&[mb1], None);
        assert!((m1.volume.unwrap() - 24.0).abs() < 1e-4);
        assert!((m1.surface_area.unwrap() - 52.0).abs() < 1e-4);
        let m12 = doc.measure_selection(&[mb1, mb2], None);
        assert!((m12.pair_distance.unwrap() - 5.0).abs() < 1e-4);
        assert!((m12.pair_min_clearance.unwrap() - 3.0).abs() < 1e-4);
    }
}
