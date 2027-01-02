//! A document: its objects, its history and its parameters.

use std::sync::Arc;
use std::time::Instant;

use kernel_math::DVec3;

use crate::commands::assets::SavedAsset;
use crate::curves::shape;
use crate::document::features::{FeatureRecipe, ParametricFeature, is_recordable_feature_op};
use crate::document::json::{extrude_dir, json_str, json_u64, with_dir};
use crate::document::material::{PALETTE, PbrMaterialPreset};
use crate::document::undo::{DocSnapshot, HistoryOp};
use crate::objects::display::{DisplayCache, build_display_cache};
use crate::objects::kind::BodyKind;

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
    pub cache: Arc<DisplayCache>,
    /// The objects that a curve has gone into.
    pub inside: Option<crate::document::inside::Inside>,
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
    pub(crate) reserved: Vec<u64>,
    /// The first number that no step has, while the steps run again.
    pub(crate) unused_id: u64,
    /// Objects numbered since the last step was recorded.
    pub(crate) numbered: Vec<u64>,
    /// Curves that went into an object since the last step was recorded.
    pub(crate) absorbed: Vec<u64>,
    /// Objects that follow others, and stay where they are while a step moves them.
    pub(crate) held: Vec<u64>,
    /// The object that is edited on its own.
    pub editing: Option<u64>,
    /// Whether the latest undo state is the one before the running command.
    pub(crate) fresh_undo: bool,
    pub(crate) next_id: u64,
    pub(crate) next_param_feat_id: u64,
    pub(crate) replaying: bool,
    pub(crate) undo_stack: Vec<Arc<DocSnapshot>>,
    pub(crate) redo_stack: Vec<Arc<DocSnapshot>>,
    pub(crate) undo_ops: Vec<HistoryOp>,
    pub(crate) redo_ops: Vec<HistoryOp>,
    pub last_message: String,
    pub last_ms: f64,
}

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
            self.object_count(),
            self.features.len()
        );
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

    pub(crate) fn alloc_id(&mut self) -> u64 {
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

    pub(crate) fn next_color(&self) -> [f32; 3] {
        let last = self.numbered.last().map_or(self.next_id, |id| id + 1);
        PALETTE[(last as usize) % PALETTE.len()]
    }

    /// A name that no object has yet: this one, or else with a number after it.
    pub(crate) fn free_name(&self, wanted: &str) -> String {
        let taken = |name: &str| self.bodies.iter().any(|b| b.name == name);
        if !taken(wanted) {
            return wanted.to_owned();
        }
        (2..)
            .map(|n| format!("{wanted} {n}"))
            .find(|name| !taken(name))
            .expect("there are more numbers than objects")
    }

    pub(crate) fn add_body(&mut self, name: impl AsRef<str>, kind: BodyKind) -> u64 {
        let name = self.free_name(name.as_ref());
        let id = self.alloc_id();
        let color = self.next_color();
        let cache = build_display_cache(&kind);
        self.bodies.push(SceneBody {
            id,
            name,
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
            recorded = recorded.map(|json| with_dir(&json, shape::natural_way(curve)));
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

    pub(crate) fn find_idx(&self, id: u64) -> Result<usize, String> {
        self.bodies
            .iter()
            .position(|b| b.id == id)
            .ok_or_else(|| format!("Object #{id} not found"))
    }
}

/// Möller–Trumbore ray-triangle intersection returning positive ray distance `t` if hit.
pub(crate) fn ray_tri_intersect(
    orig: DVec3,
    dir: DVec3,
    v0: DVec3,
    v1: DVec3,
    v2: DVec3,
) -> Option<f64> {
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
