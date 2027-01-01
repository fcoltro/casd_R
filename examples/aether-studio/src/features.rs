//! Live Parametric Feature Tree, Recipe Representation & Formula Binding Engine
//! for Aether Studio (`#![forbid(unsafe_code)]`, pure Rust).
//!
//! Each modeling step recorded in `StudioDoc` is stored as an editable `ParametricFeature`
//! containing a typed `FeatureRecipe`, optional live `fx` symbolic expression bindings
//! evaluated against `FormulaSheetState`, suppression flag, and per-feature rebuild status.

use std::collections::BTreeMap;

use kernel_brep::{PersistentEdgeRef, PersistentFaceRef};
use kernel_geom::Axis3;
use kernel_math::{DVec2, DVec3};

use crate::document::{
    BodyKind, SceneBody, json_bool, json_f64, json_find_val, json_str, json_u64, json_usize,
    json_usize_array, target_ids_from_json,
};
use crate::sketch_ui::{SketchProfile, SketchSnapshot};
use crate::workbenches::FormulaSheetState;

/// Per-feature status produced by the deterministic history replay engine.
#[derive(Debug, Clone, PartialEq, Eq)]
pub enum FeatureStatus {
    /// Feature replayed cleanly and contributed valid geometry.
    Ok,
    /// User explicitly suppressed this feature; skipped during replay.
    Suppressed,
    /// Feature lies after the active timeline rollback bar; skipped during replay.
    RolledBack,
    /// Feature failed to regenerate (isolated safely without crashing upstream/independent bodies).
    Error(String),
}

impl FeatureStatus {
    pub fn is_error(&self) -> bool {
        matches!(self, Self::Error(_))
    }

    /// Why it is not in effect.
    pub fn label(&self) -> &str {
        self.error_msg().unwrap_or("switched off")
    }

    pub fn error_msg(&self) -> Option<&str> {
        match self {
            Self::Error(msg) => Some(msg.as_str()),
            _ => None,
        }
    }
}

/// Typed, editable parametric recipe backing a `ParametricFeature` node.
#[derive(Debug, Clone)]
pub enum FeatureRecipe {
    CreateBox {
        w: f64,
        d: f64,
        h: f64,
        x: f64,
        y: f64,
        z: f64,
    },
    CreateCylinder {
        r: f64,
        h: f64,
        x: f64,
        y: f64,
        z: f64,
    },
    CreateSphere {
        r: f64,
        x: f64,
        y: f64,
        z: f64,
    },
    FilletEdges {
        body_id: u64,
        edges: Vec<usize>,
        radius: f64,
        radius_end: Option<f64>,
        segments: usize,
    },
    ChamferEdges {
        body_id: u64,
        edges: Vec<usize>,
        d1: f64,
        d2: f64,
    },
    PushPull {
        body_id: u64,
        face_index: usize,
        distance: f64,
    },
    Shell {
        body_id: u64,
        face_indices: Vec<usize>,
        thickness: f64,
    },
    DraftFace {
        body_id: u64,
        face_index: usize,
        angle_deg: f64,
        axis: String,
    },
    HoleWizard {
        body_id: u64,
        face_index: usize,
        hole_type: String,
        diameter: f64,
        depth: f64,
        through_all: bool,
        cbore_diameter: f64,
        cbore_depth: f64,
        csink_diameter: f64,
        csink_angle_deg: f64,
        offset_u: f64,
        offset_v: f64,
    },
    Boolean {
        target_id: u64,
        tool_id: u64,
        bool_op: String,
        keep_tool: bool,
    },
    PlaneCut {
        body_id: u64,
        axis: String,
        pos: Option<f64>,
        keep: String,
    },
    Mirror {
        ids: Vec<u64>,
        plane: String,
        keep_original: bool,
        union: bool,
    },
    ArrayLinear {
        ids: Vec<u64>,
        count: usize,
        dx: f64,
        dy: f64,
        dz: f64,
    },
    ArrayRadial {
        ids: Vec<u64>,
        count: usize,
        axis: String,
        total_deg: f64,
        cx: f64,
        cy: f64,
        cz: f64,
    },
    Translate {
        ids: Vec<u64>,
        dx: f64,
        dy: f64,
        dz: f64,
    },
    Rotate {
        ids: Vec<u64>,
        axis: String,
        deg: f64,
    },
    Scale {
        ids: Vec<u64>,
        sx: f64,
        sy: f64,
        sz: f64,
    },
    Thicken {
        body_id: u64,
        thickness: f64,
    },
    Pipe {
        curve_id: u64,
        radius: f64,
        solid: bool,
    },
    ExtrudeCurve {
        body_id: u64,
        depth: f64,
        draft_deg: f64,
        symmetric: bool,
        /// Where an open curve is pulled to. It stays the same when the curve changes.
        dir: Option<DVec3>,
    },
    SketchExtrude {
        plane: Axis3,
        profiles: Vec<SketchProfile>,
        depth: f64,
        draft_deg: f64,
        symmetric: bool,
        sketch: Option<SketchSnapshot>,
    },
    SketchOnFace {
        body_id: u64,
        face_index: usize,
        profiles: Vec<SketchProfile>,
        depth: f64,
        draft_deg: f64,
        boss: bool,
        sketch: Option<SketchSnapshot>,
    },
    SketchRevolve {
        plane: Axis3,
        profile: Vec<DVec2>,
        axis_origin_2d: DVec2,
        axis_dir_2d: DVec2,
        angle_deg: f64,
        sketch: Option<SketchSnapshot>,
    },
    SketchCurves {
        plane: Axis3,
        closed_loops: Vec<Vec<DVec2>>,
        open_polylines: Vec<Vec<DVec2>>,
        sketch: Option<SketchSnapshot>,
    },
    SnapshotBodies {
        bodies: Vec<SceneBody>,
    },
    ReplaceBodySnapshot {
        body_id: u64,
        kind: Box<BodyKind>,
        label: String,
    },
    /// Lossless replay fallback for surfacing, SubD, SDF, rename, color, group, delete, and assets.
    RawCommand {
        op: String,
        json: String,
    },
}

/// Compact Persistent Topological Naming (TNP) resolution telemetry captured on each rebuild.
#[derive(Debug, Clone, Default, PartialEq, Eq)]
pub struct TnpResolutionSummary {
    pub total_refs: usize,
    pub exact_tag: usize,
    pub dag_descendant: usize,
    pub semantic_geo: usize,
    pub unresolved: usize,
    pub rebound_count: usize,
    pub detail: String,
}

impl TnpResolutionSummary {
    pub fn captured(faces: usize, edges: usize) -> Self {
        let total = faces + edges;
        let detail = if total == 0 {
            String::new()
        } else {
            format!("Tracked {total} ref(s) via ProvenanceDag")
        };
        Self {
            total_refs: total,
            exact_tag: total,
            dag_descendant: 0,
            semantic_geo: 0,
            unresolved: 0,
            rebound_count: 0,
            detail,
        }
    }

    pub fn has_rebound(&self) -> bool {
        self.rebound_count > 0 || self.dag_descendant > 0 || self.semantic_geo > 0
    }

    pub fn has_unresolved(&self) -> bool {
        self.unresolved > 0
    }

    /// Returns `(short_tag, is_rebound, is_warning)` for Feature Tree badges.
    pub fn badge(&self) -> Option<(&'static str, bool, bool)> {
        if self.total_refs == 0 {
            return None;
        }
        if self.unresolved > 0 {
            Some(("TNP ⚠", false, true))
        } else if self.has_rebound() {
            Some(("TNP ↻", true, false))
        } else {
            Some(("TNP ✓", false, false))
        }
    }
}

/// Single editable node in the document's parametric history tree.
#[derive(Debug, Clone)]
pub struct ParametricFeature {
    pub id: u64,
    pub name: String,
    pub op: String,
    pub suppressed: bool,
    pub recipe: FeatureRecipe,
    /// Symbolic `fx` expression bindings keyed by parameter name (`"w"`, `"radius"`, `"thickness"`, etc.).
    pub bindings: BTreeMap<String, String>,
    /// Scale-invariant persistent topological face references (`ProvenanceDag` + geometric fallback).
    pub face_refs: Vec<PersistentFaceRef>,
    /// Scale-invariant persistent topological edge references (`{face_a, face_b}` pair + geometry).
    pub edge_refs: Vec<PersistentEdgeRef>,
    /// Live TNP resolution diagnostic summary from the most recent parametric rebuild.
    pub tnp_summary: TnpResolutionSummary,
    pub status: FeatureStatus,
    /// What it did to the objects.
    pub effect: crate::nodes::StepEffect,
}

impl ParametricFeature {
    /// A nameless step that has not run yet.
    pub fn new(recipe: FeatureRecipe) -> Self {
        Self {
            id: 0,
            name: String::new(),
            op: String::new(),
            suppressed: false,
            recipe,
            bindings: BTreeMap::new(),
            face_refs: Vec::new(),
            edge_refs: Vec::new(),
            tnp_summary: TnpResolutionSummary::default(),
            status: FeatureStatus::Ok,
            effect: Default::default(),
        }
    }

    /// Returns true if this feature (or its embedded 2D sketch Smart Dimensions) has one or more
    /// live `fx` Formula Sheet bindings attached.
    pub fn has_fx_bindings(&self) -> bool {
        !self.bindings.is_empty()
            || self
                .recipe
                .sketch_snapshot()
                .is_some_and(|s| !s.dim_exprs.is_empty())
    }

    /// Evaluates every live `fx` binding (both feature parameters and 2D sketch Smart Dimensions)
    /// against `formulas`, re-solving the 2D GCS sketch if formula-driven dimensions exist.
    pub fn apply_formula_bindings(&mut self, formulas: &FormulaSheetState) -> Result<(), String> {
        if !self.bindings.is_empty() {
            let mut resolved = Vec::with_capacity(self.bindings.len());
            for (param, expr) in &self.bindings {
                let val = formulas
                    .eval_expr(expr)
                    .map_err(|e| format!("fx binding '{param} = {expr}': {e}"))?;
                resolved.push((param.as_str(), val));
            }
            for (param, val) in resolved {
                self.recipe.set_bound_param(param, val);
            }
        }
        // Re-solve any embedded 2D Sketch Smart Dimensions bound to `fx` formulas!
        match &mut self.recipe {
            FeatureRecipe::SketchExtrude {
                profiles,
                sketch: Some(snap),
                ..
            }
            | FeatureRecipe::SketchOnFace {
                profiles,
                sketch: Some(snap),
                ..
            } if !snap.dim_exprs.is_empty() => {
                let new_profs = snap.apply_formulas_and_solve(formulas)?;
                if new_profs.is_empty() {
                    return Err("2D sketch produced no closed profile after fx dimension update".into());
                }
                *profiles = new_profs;
            }
            FeatureRecipe::SketchRevolve {
                profile,
                sketch: Some(snap),
                ..
            } if !snap.dim_exprs.is_empty() => {
                let new_profs = snap.apply_formulas_and_solve(formulas)?;
                if let Some(first) = new_profs.into_iter().next() {
                    *profile = first.outer;
                } else {
                    return Err("2D revolve sketch produced no closed profile after fx update".into());
                }
            }
            FeatureRecipe::SketchCurves {
                closed_loops,
                open_polylines,
                sketch: Some(snap),
                ..
            } if !snap.dim_exprs.is_empty() => {
                let new_profs = snap.apply_formulas_and_solve(formulas)?;
                // Only older files have these. Without them the curves come from the sketch itself.
                if !(closed_loops.is_empty() && open_polylines.is_empty()) {
                    *closed_loops = new_profs
                        .into_iter()
                        .flat_map(|p| std::iter::once(p.outer).chain(p.holes))
                        .collect();
                    *open_polylines = snap.open_polylines();
                }
            }
            _ => {}
        }
        Ok(())
    }

    /// Concise parameter summary displayed in the Feature Tree & Timeline tooltips.
    pub fn summary_text(&self) -> String {
        match &self.recipe {
            FeatureRecipe::CreateBox { w, d, h, .. } => format!("{w:.2} × {d:.2} × {h:.2}"),
            FeatureRecipe::CreateCylinder { r, h, .. } => format!("R={r:.2}, H={h:.2}"),
            FeatureRecipe::CreateSphere { r, .. } => format!("R={r:.2}"),
            FeatureRecipe::FilletEdges {
                body_id,
                edges,
                radius,
                radius_end,
                ..
            } => {
                if let Some(r1) = radius_end
                    && (r1 - radius).abs() > 1e-4
                {
                    format!("#{body_id} · {} edge(s) · R={radius:.2}→{r1:.2}", edges.len())
                } else {
                    format!("#{body_id} · {} edge(s) · R={radius:.2}", edges.len())
                }
            }
            FeatureRecipe::ChamferEdges {
                body_id,
                edges,
                d1,
                d2,
            } => {
                if (d1 - d2).abs() > 1e-4 {
                    format!("#{body_id} · {} edge(s) · {d1:.2}×{d2:.2}", edges.len())
                } else {
                    format!("#{body_id} · {} edge(s) · D={d1:.2}", edges.len())
                }
            }
            FeatureRecipe::PushPull {
                body_id,
                face_index,
                distance,
            } => format!("#{body_id} F#{face_index} · {distance:+.2}"),
            FeatureRecipe::Shell {
                body_id,
                face_indices,
                thickness,
            } => format!("#{body_id} · {} open · t={thickness:.2}", face_indices.len()),
            FeatureRecipe::DraftFace {
                body_id,
                face_index,
                angle_deg,
                axis,
            } => format!("#{body_id} F#{face_index} · {angle_deg:+.1}° ({})", axis.to_uppercase()),
            FeatureRecipe::HoleWizard {
                body_id,
                face_index,
                hole_type,
                diameter,
                depth,
                through_all,
                cbore_diameter,
                csink_diameter,
                csink_angle_deg,
                ..
            } => {
                let d_txt = if *through_all {
                    "Thru".to_string()
                } else {
                    format!("d={depth:.2}")
                };
                match hole_type.as_str() {
                    "counterbore" => {
                        format!("#{body_id} F#{face_index} · CBore Ø{diameter:.2}/{cbore_diameter:.2} · {d_txt}")
                    }
                    "countersink" => {
                        format!(
                            "#{body_id} F#{face_index} · CSink Ø{diameter:.2}/{csink_diameter:.2} {csink_angle_deg:.0}° · {d_txt}"
                        )
                    }
                    _ => format!("#{body_id} F#{face_index} · Hole Ø{diameter:.2} · {d_txt}"),
                }
            }
            FeatureRecipe::Boolean {
                target_id,
                tool_id,
                bool_op,
                ..
            } => format!("#{target_id} {bool_op} #{tool_id}"),
            FeatureRecipe::PlaneCut {
                body_id,
                axis,
                pos,
                keep,
            } => match pos {
                Some(p) => format!("#{body_id} · {}={p:.2} ({keep})", axis.to_uppercase()),
                None => format!("#{body_id} · {} mid ({keep})", axis.to_uppercase()),
            },
            FeatureRecipe::Mirror { ids, plane, .. } => {
                format!("{} body(s) · {}", ids.len(), plane.to_uppercase())
            }
            FeatureRecipe::ArrayLinear {
                count, dx, dy, dz, ..
            } => format!("×{count} · ({dx:.1}, {dy:.1}, {dz:.1})"),
            FeatureRecipe::ArrayRadial {
                count,
                axis,
                total_deg,
                ..
            } => format!("×{count} · {total_deg:.0}° ({})", axis.to_uppercase()),
            FeatureRecipe::Translate { dx, dy, dz, .. } => {
                format!("Δ({dx:+.2}, {dy:+.2}, {dz:+.2})")
            }
            FeatureRecipe::Rotate { axis, deg, .. } => {
                format!("{deg:+.1}° around {}", axis.to_uppercase())
            }
            FeatureRecipe::Scale { sx, sy, sz, .. } => format!("×({sx:.2}, {sy:.2}, {sz:.2})"),
            FeatureRecipe::Thicken { body_id, thickness } => format!("#{body_id} · t={thickness:.2}"),
            FeatureRecipe::Pipe {
                curve_id,
                radius,
                solid,
            } => format!(
                "Curve #{curve_id} · R={radius:.2} ({})",
                if *solid { "Solid" } else { "NURBS" }
            ),
            FeatureRecipe::ExtrudeCurve {
                body_id,
                depth,
                draft_deg,
                ..
            } => format!("Curve #{body_id} · d={depth:.2}, {draft_deg:.1}°"),
            FeatureRecipe::SketchExtrude {
                profiles,
                depth,
                draft_deg,
                ..
            } => format!("{} profile(s) · d={depth:.2}, {draft_deg:.1}°", profiles.len()),
            FeatureRecipe::SketchOnFace {
                body_id,
                face_index,
                depth,
                boss,
                ..
            } => format!(
                "#{body_id} F#{face_index} · {} {depth:.2}",
                if *boss { "Boss +" } else { "Pocket −" }
            ),
            FeatureRecipe::SketchRevolve { angle_deg, .. } => format!("Revolve {angle_deg:.0}°"),
            FeatureRecipe::SketchCurves {
                closed_loops,
                open_polylines,
                sketch: Some(snap),
                ..
            } if closed_loops.is_empty() && open_polylines.is_empty() => {
                let sk = &snap.sketch;
                let drawn = sk.lines.len() + sk.arcs.len() + sk.circles.len() + sk.splines.len();
                format!("{drawn} drawn")
            }
            FeatureRecipe::SketchCurves {
                closed_loops,
                open_polylines,
                ..
            } => format!("{} loop(s), {} open", closed_loops.len(), open_polylines.len()),
            FeatureRecipe::SnapshotBodies { bodies } => format!("{} imported body(s)", bodies.len()),
            FeatureRecipe::ReplaceBodySnapshot { body_id, label, .. } => {
                format!("#{body_id} · {label}")
            }
            FeatureRecipe::RawCommand { op, json } => match op.as_str() {
                "rotate" => {
                    format!("{:+.1}° around {}", json_f64(json, "deg", 90.0), json_str(json, "axis", "z").to_uppercase())
                }
                "scale" => {
                    let [x, y, z] = ["sx", "sy", "sz"].map(|k| json_f64(json, k, 1.0));
                    format!("×({x:.2}, {y:.2}, {z:.2})")
                }
                _ if crate::surface_tools::OPS.contains(&op.as_str()) => {
                    let of: Vec<_> = target_ids_from_json(json).iter().map(|id| format!("#{id}")).collect();
                    let live = if json_bool(json, "live", false) { " · live" } else { "" };
                    format!("{}{live}", of.join(" + "))
                }
                _ => op.clone(),
            },
        }
    }
}

/// Returns whether a JSON command op represents a persistent modeling feature (versus a pure
/// viewport visibility/lock toggle or asset library management action).
pub fn is_recordable_feature_op(op: &str) -> bool {
    !matches!(
        op,
        "undo"
            | "redo"
            | "preset"
            | "set_visible"
            | "set_locked"
            | "hide_selected"
            | "show_all"
            | "isolate"
            | "save_asset"
            | "delete_asset"
    )
}

impl FeatureRecipe {
    /// Parses a `StudioDoc::execute_command` JSON payload into a strongly-typed editable recipe
    /// (falling back losslessly to `RawCommand` for specialized operations).
    pub fn from_command_json(op: &str, json: &str) -> Self {
        match op {
            "create_box" => Self::CreateBox {
                w: json_f64(json, "w", 3.0).clamp(0.2, 30.0),
                d: json_f64(json, "d", 3.0).clamp(0.2, 30.0),
                h: json_f64(json, "h", 2.0).clamp(0.2, 30.0),
                x: json_f64(json, "x", 0.0),
                y: json_f64(json, "y", 0.0),
                z: json_f64(json, "z", 0.0),
            },
            "create_cylinder" => Self::CreateCylinder {
                r: json_f64(json, "r", 1.0).clamp(0.15, 15.0),
                h: json_f64(json, "h", 3.0).clamp(0.2, 30.0),
                x: json_f64(json, "x", 0.0),
                y: json_f64(json, "y", 0.0),
                z: json_f64(json, "z", 0.0),
            },
            "create_sphere" => {
                let r = json_f64(json, "r", 1.8).clamp(0.2, 15.0);
                Self::CreateSphere {
                    r,
                    x: json_f64(json, "x", 0.0),
                    y: json_f64(json, "y", 0.0),
                    z: json_f64(json, "z", r),
                }
            }
            "fillet_edges" => Self::FilletEdges {
                body_id: json_u64(json, "id", 0),
                edges: json_usize_array(json, "edges"),
                radius: json_f64(json, "radius", 0.30).clamp(0.02, 5.0),
                radius_end: json_find_val(json, "radius_end")
                    .map(|_| json_f64(json, "radius_end", 0.30).clamp(0.02, 5.0)),
                segments: json_usize(json, "segments", 8).clamp(6, 24),
            },
            "chamfer_edges" => {
                let distance = json_f64(json, "distance", 0.30).clamp(0.02, 5.0);
                Self::ChamferEdges {
                    body_id: json_u64(json, "id", 0),
                    edges: json_usize_array(json, "edges"),
                    d1: json_f64(json, "d1", distance).clamp(0.02, 5.0),
                    d2: json_f64(json, "d2", distance).clamp(0.02, 5.0),
                }
            }
            "push_pull" => Self::PushPull {
                body_id: json_u64(json, "id", 0),
                face_index: json_usize(json, "face_index", 1),
                distance: json_f64(json, "distance", 0.5).clamp(-10.0, 10.0),
            },
            "shell" => {
                let arr = json_usize_array(json, "face_indices");
                let face_indices = if arr.is_empty() {
                    vec![json_usize(json, "face_index", 1)]
                } else {
                    arr
                };
                Self::Shell {
                    body_id: json_u64(json, "id", 0),
                    face_indices,
                    thickness: json_f64(json, "thickness", 0.30).clamp(0.05, 2.0),
                }
            }
            "draft_face" => Self::DraftFace {
                body_id: json_u64(json, "id", 0),
                face_index: json_usize(json, "face_index", 2),
                angle_deg: json_f64(json, "angle_deg", 6.0).clamp(-45.0, 45.0),
                axis: json_str(json, "axis", "z"),
            },
            "hole_wizard" => Self::HoleWizard {
                body_id: json_u64(json, "id", 0),
                face_index: json_usize(json, "face_index", 1),
                hole_type: json_str(json, "hole_type", "simple"),
                diameter: json_f64(json, "diameter", 0.60).clamp(0.08, 20.0),
                depth: json_f64(json, "depth", 1.40).clamp(0.05, 50.0),
                through_all: json_bool(json, "through_all", false),
                cbore_diameter: json_f64(json, "cbore_diameter", 1.05).clamp(0.12, 24.0),
                cbore_depth: json_f64(json, "cbore_depth", 0.35).clamp(0.03, 20.0),
                csink_diameter: json_f64(json, "csink_diameter", 1.10).clamp(0.12, 24.0),
                csink_angle_deg: json_f64(json, "csink_angle_deg", 90.0).clamp(30.0, 150.0),
                offset_u: json_f64(json, "offset_u", 0.0),
                offset_v: json_f64(json, "offset_v", 0.0),
            },
            "boolean" => Self::Boolean {
                target_id: json_u64(json, "target_id", 0),
                tool_id: json_u64(json, "tool_id", 0),
                bool_op: json_str(json, "bool_op", "difference"),
                keep_tool: json_bool(json, "keep_tool", false),
            },
            "plane_cut" => Self::PlaneCut {
                body_id: json_u64(json, "id", 0),
                axis: json_str(json, "axis", "x"),
                pos: json_find_val(json, "pos").map(|_| json_f64(json, "pos", 0.0)),
                keep: json_str(json, "keep", "both"),
            },
            "mirror" => {
                let plane = json_str(json, "plane", "yz");
                if plane == "custom" {
                    Self::RawCommand {
                        op: op.to_string(),
                        json: json.to_string(),
                    }
                } else {
                    Self::Mirror {
                        ids: target_ids_from_json(json),
                        plane,
                        keep_original: json_bool(json, "keep_original", true),
                        union: json_bool(json, "union", false),
                    }
                }
            }
            "array_linear" => Self::ArrayLinear {
                ids: target_ids_from_json(json),
                count: json_usize(json, "count", 3).clamp(2, 16),
                dx: json_f64(json, "dx", 3.5),
                dy: json_f64(json, "dy", 0.0),
                dz: json_f64(json, "dz", 0.0),
            },
            "array_radial" => Self::ArrayRadial {
                ids: target_ids_from_json(json),
                count: json_usize(json, "count", 6).clamp(2, 24),
                axis: json_str(json, "axis", "z"),
                total_deg: json_f64(json, "total_deg", 360.0).clamp(15.0, 360.0),
                cx: json_f64(json, "cx", 0.0),
                cy: json_f64(json, "cy", 0.0),
                cz: json_f64(json, "cz", 0.0),
            },
            "translate" => Self::Translate {
                ids: target_ids_from_json(json),
                dx: json_f64(json, "dx", 0.0),
                dy: json_f64(json, "dy", 0.0),
                dz: json_f64(json, "dz", 0.0),
            },
            "rotate" if json_find_val(json, "px").is_none() => Self::Rotate {
                ids: target_ids_from_json(json),
                axis: json_str(json, "axis", "z"),
                deg: json_f64(json, "deg", 90.0).clamp(-360.0, 360.0),
            },
            "scale" if json_find_val(json, "px").is_none() => Self::Scale {
                ids: target_ids_from_json(json),
                sx: json_f64(json, "sx", 1.0).clamp(0.05, 20.0),
                sy: json_f64(json, "sy", 1.0).clamp(0.05, 20.0),
                sz: json_f64(json, "sz", 1.0).clamp(0.05, 20.0),
            },
            "thicken" => Self::Thicken {
                body_id: json_u64(json, "id", 0),
                thickness: json_f64(json, "thickness", 0.25).clamp(0.03, 3.0),
            },
            "pipe" | "pipe_solid" => {
                let ids = target_ids_from_json(json);
                let curve_id = ids
                    .first()
                    .copied()
                    .unwrap_or_else(|| json_u64(json, "curve_id", 0));
                Self::Pipe {
                    curve_id,
                    radius: json_f64(json, "radius", 0.35).clamp(0.04, 4.0),
                    solid: op == "pipe_solid" || json_bool(json, "solid", false),
                }
            }
            "extrude_curve" => Self::ExtrudeCurve {
                body_id: json_u64(json, "id", 0),
                depth: json_f64(json, "depth", 2.0).clamp(0.05, 25.0),
                draft_deg: json_f64(json, "draft_deg", 0.0).clamp(0.0, 20.0),
                symmetric: json_bool(json, "symmetric", false),
                dir: crate::document::extrude_dir(json),
            },
            _ => Self::RawCommand {
                op: op.to_string(),
                json: json.to_string(),
            },
        }
    }

    /// Updates a named numeric parameter on this recipe (used by live `fx` Formula bindings).
    pub fn set_bound_param(&mut self, param: &str, val: f64) {
        if !val.is_finite() {
            return;
        }
        match self {
            Self::CreateBox { w, d, h, x, y, z } => match param {
                "w" => *w = val.clamp(0.2, 30.0),
                "d" => *d = val.clamp(0.2, 30.0),
                "h" => *h = val.clamp(0.2, 30.0),
                "x" => *x = val,
                "y" => *y = val,
                "z" => *z = val,
                _ => {}
            },
            Self::CreateCylinder { r, h, x, y, z } => match param {
                "r" => *r = val.clamp(0.15, 15.0),
                "h" => *h = val.clamp(0.2, 30.0),
                "x" => *x = val,
                "y" => *y = val,
                "z" => *z = val,
                _ => {}
            },
            Self::CreateSphere { r, x, y, z } => match param {
                "r" => *r = val.clamp(0.2, 15.0),
                "x" => *x = val,
                "y" => *y = val,
                "z" => *z = val,
                _ => {}
            },
            Self::FilletEdges { radius, radius_end, segments, .. } => match param {
                "radius" => *radius = val.clamp(0.02, 5.0),
                "radius_end" => *radius_end = Some(val.clamp(0.02, 5.0)),
                "segments" => *segments = (val.round() as isize).clamp(6, 24) as usize,
                _ => {}
            },
            Self::ChamferEdges { d1, d2, .. } => match param {
                "d1" => *d1 = val.clamp(0.02, 5.0),
                "d2" => *d2 = val.clamp(0.02, 5.0),
                _ => {}
            },
            Self::PushPull { distance, .. } => {
                if param == "distance" {
                    *distance = val.clamp(-10.0, 10.0);
                }
            }
            Self::Shell { thickness, .. } => {
                if param == "thickness" {
                    *thickness = val.clamp(0.05, 2.0);
                }
            }
            Self::DraftFace { angle_deg, .. } => {
                if param == "angle_deg" {
                    *angle_deg = val.clamp(-45.0, 45.0);
                }
            }
            Self::HoleWizard {
                diameter,
                depth,
                cbore_diameter,
                cbore_depth,
                csink_diameter,
                csink_angle_deg,
                offset_u,
                offset_v,
                ..
            } => match param {
                "diameter" => *diameter = val.clamp(0.08, 20.0),
                "depth" => *depth = val.clamp(0.05, 50.0),
                "cbore_diameter" => *cbore_diameter = val.clamp(0.12, 24.0),
                "cbore_depth" => *cbore_depth = val.clamp(0.03, 20.0),
                "csink_diameter" => *csink_diameter = val.clamp(0.12, 24.0),
                "csink_angle_deg" => *csink_angle_deg = val.clamp(30.0, 150.0),
                "offset_u" => *offset_u = val,
                "offset_v" => *offset_v = val,
                _ => {}
            },
            Self::PlaneCut { pos, .. } => {
                if param == "pos" {
                    *pos = Some(val);
                }
            }
            Self::ArrayLinear { count, dx, dy, dz, .. } => match param {
                "count" => *count = (val.round() as isize).clamp(2, 16) as usize,
                "dx" => *dx = val,
                "dy" => *dy = val,
                "dz" => *dz = val,
                _ => {}
            },
            Self::ArrayRadial {
                count,
                total_deg,
                cx,
                cy,
                cz,
                ..
            } => match param {
                "count" => *count = (val.round() as isize).clamp(2, 24) as usize,
                "total_deg" => *total_deg = val.clamp(15.0, 360.0),
                "cx" => *cx = val,
                "cy" => *cy = val,
                "cz" => *cz = val,
                _ => {}
            },
            Self::Translate { dx, dy, dz, .. } => match param {
                "dx" => *dx = val,
                "dy" => *dy = val,
                "dz" => *dz = val,
                _ => {}
            },
            Self::Rotate { deg, .. } => {
                if param == "deg" {
                    *deg = val.clamp(-360.0, 360.0);
                }
            }
            Self::Scale { sx, sy, sz, .. } => match param {
                "sx" => *sx = val.clamp(0.05, 20.0),
                "sy" => *sy = val.clamp(0.05, 20.0),
                "sz" => *sz = val.clamp(0.05, 20.0),
                _ => {}
            },
            Self::Thicken { thickness, .. } => {
                if param == "thickness" {
                    *thickness = val.clamp(0.03, 3.0);
                }
            }
            Self::Pipe { radius, .. } => {
                if param == "radius" {
                    *radius = val.clamp(0.04, 4.0);
                }
            }
            Self::ExtrudeCurve { depth, draft_deg, .. } => match param {
                "depth" => *depth = val.clamp(0.05, 25.0),
                "draft_deg" => *draft_deg = val.clamp(0.0, 20.0),
                _ => {}
            },
            Self::SketchExtrude { depth, draft_deg, .. } => match param {
                "depth" => *depth = val.clamp(0.05, 30.0),
                "draft_deg" => *draft_deg = val.clamp(0.0, 20.0),
                _ => {}
            },
            Self::SketchOnFace { depth, draft_deg, .. } => match param {
                "depth" => *depth = val.clamp(0.05, 20.0),
                "draft_deg" => *draft_deg = val.clamp(0.0, 20.0),
                _ => {}
            },
            Self::SketchRevolve { angle_deg, .. } => {
                if param == "angle_deg" {
                    *angle_deg = val.clamp(15.0, 360.0);
                }
            }
            Self::Boolean { .. }
            | Self::Mirror { .. }
            | Self::SketchCurves { .. }
            | Self::SnapshotBodies { .. }
            | Self::ReplaceBodySnapshot { .. }
            | Self::RawCommand { .. } => {}
        }
    }

    /// Serializes a JSON-command-backed recipe back into a deterministic `execute_command` string.
    /// Returns `None` for direct-API recipes (`SketchExtrude`, `SketchOnFace`, `SketchRevolve`,
    /// `SketchCurves`, `SnapshotBodies`, `ReplaceBodySnapshot`).
    pub fn to_command_json(&self) -> Option<String> {
        match self {
            Self::CreateBox { w, d, h, x, y, z } => Some(format!(
                r#"{{"op":"create_box","w":{w:.6},"d":{d:.6},"h":{h:.6},"x":{x:.6},"y":{y:.6},"z":{z:.6}}}"#
            )),
            Self::CreateCylinder { r, h, x, y, z } => Some(format!(
                r#"{{"op":"create_cylinder","r":{r:.6},"h":{h:.6},"x":{x:.6},"y":{y:.6},"z":{z:.6}}}"#
            )),
            Self::CreateSphere { r, x, y, z } => Some(format!(
                r#"{{"op":"create_sphere","r":{r:.6},"x":{x:.6},"y":{y:.6},"z":{z:.6}}}"#
            )),
            Self::FilletEdges {
                body_id,
                edges,
                radius,
                radius_end,
                segments,
            } => {
                if let Some(r1) = radius_end
                    && (r1 - radius).abs() > 1e-4
                {
                    Some(format!(
                        r#"{{"op":"fillet_edges","id":{body_id},"edges":[{}],"radius":{radius:.6},"radius_end":{r1:.6},"segments":{segments}}}"#,
                        join_usize(edges)
                    ))
                } else {
                    Some(format!(
                        r#"{{"op":"fillet_edges","id":{body_id},"edges":[{}],"radius":{radius:.6},"segments":{segments}}}"#,
                        join_usize(edges)
                    ))
                }
            }
            Self::ChamferEdges {
                body_id,
                edges,
                d1,
                d2,
            } => Some(format!(
                r#"{{"op":"chamfer_edges","id":{body_id},"edges":[{}],"d1":{d1:.6},"d2":{d2:.6}}}"#,
                join_usize(edges)
            )),
            Self::PushPull {
                body_id,
                face_index,
                distance,
            } => Some(format!(
                r#"{{"op":"push_pull","id":{body_id},"face_index":{face_index},"distance":{distance:.6}}}"#
            )),
            Self::Shell {
                body_id,
                face_indices,
                thickness,
            } => Some(format!(
                r#"{{"op":"shell","id":{body_id},"face_indices":[{}],"thickness":{thickness:.6}}}"#,
                join_usize(face_indices)
            )),
            Self::DraftFace {
                body_id,
                face_index,
                angle_deg,
                axis,
            } => Some(format!(
                r#"{{"op":"draft_face","id":{body_id},"face_index":{face_index},"angle_deg":{angle_deg:.6},"axis":"{axis}"}}"#
            )),
            Self::HoleWizard {
                body_id,
                face_index,
                hole_type,
                diameter,
                depth,
                through_all,
                cbore_diameter,
                cbore_depth,
                csink_diameter,
                csink_angle_deg,
                offset_u,
                offset_v,
            } => Some(format!(
                r#"{{"op":"hole_wizard","id":{body_id},"face_index":{face_index},"hole_type":"{hole_type}","diameter":{diameter:.6},"depth":{depth:.6},"through_all":{through_all},"cbore_diameter":{cbore_diameter:.6},"cbore_depth":{cbore_depth:.6},"csink_diameter":{csink_diameter:.6},"csink_angle_deg":{csink_angle_deg:.6},"offset_u":{offset_u:.6},"offset_v":{offset_v:.6}}}"#
            )),
            Self::Boolean {
                target_id,
                tool_id,
                bool_op,
                keep_tool,
            } => Some(format!(
                r#"{{"op":"boolean","target_id":{target_id},"tool_id":{tool_id},"bool_op":"{bool_op}","keep_tool":{keep_tool}}}"#
            )),
            Self::PlaneCut {
                body_id,
                axis,
                pos,
                keep,
            } => match pos {
                Some(p) => Some(format!(
                    r#"{{"op":"plane_cut","id":{body_id},"axis":"{axis}","pos":{p:.6},"keep":"{keep}"}}"#
                )),
                None => Some(format!(
                    r#"{{"op":"plane_cut","id":{body_id},"axis":"{axis}","keep":"{keep}"}}"#
                )),
            },
            Self::Mirror {
                ids,
                plane,
                keep_original,
                union,
            } => Some(format!(
                r#"{{"op":"mirror","ids":[{}],"plane":"{plane}","keep_original":{keep_original},"union":{union}}}"#,
                join_u64(ids)
            )),
            Self::ArrayLinear {
                ids,
                count,
                dx,
                dy,
                dz,
            } => Some(format!(
                r#"{{"op":"array_linear","ids":[{}],"count":{count},"dx":{dx:.6},"dy":{dy:.6},"dz":{dz:.6}}}"#,
                join_u64(ids)
            )),
            Self::ArrayRadial {
                ids,
                count,
                axis,
                total_deg,
                cx,
                cy,
                cz,
            } => Some(format!(
                r#"{{"op":"array_radial","ids":[{}],"count":{count},"axis":"{axis}","total_deg":{total_deg:.6},"cx":{cx:.6},"cy":{cy:.6},"cz":{cz:.6}}}"#,
                join_u64(ids)
            )),
            Self::Translate { ids, dx, dy, dz } => Some(format!(
                r#"{{"op":"translate","ids":[{}],"dx":{dx:.6},"dy":{dy:.6},"dz":{dz:.6}}}"#,
                join_u64(ids)
            )),
            Self::Rotate { ids, axis, deg } => Some(format!(
                r#"{{"op":"rotate","ids":[{}],"axis":"{axis}","deg":{deg:.6}}}"#,
                join_u64(ids)
            )),
            Self::Scale { ids, sx, sy, sz } => Some(format!(
                r#"{{"op":"scale","ids":[{}],"sx":{sx:.6},"sy":{sy:.6},"sz":{sz:.6}}}"#,
                join_u64(ids)
            )),
            Self::Thicken { body_id, thickness } => Some(format!(
                r#"{{"op":"thicken","id":{body_id},"thickness":{thickness:.6}}}"#
            )),
            Self::Pipe {
                curve_id,
                radius,
                solid,
            } => Some(format!(
                r#"{{"op":"{}","curve_id":{curve_id},"radius":{radius:.6},"solid":{solid}}}"#,
                if *solid { "pipe_solid" } else { "pipe" }
            )),
            Self::ExtrudeCurve {
                body_id,
                depth,
                draft_deg,
                symmetric,
                dir,
            } => {
                let dir = dir.map_or_else(String::new, |d| {
                    format!(r#","dir_x":{:.12},"dir_y":{:.12},"dir_z":{:.12}"#, d.x, d.y, d.z)
                });
                Some(format!(
                    r#"{{"op":"extrude_curve","id":{body_id},"depth":{depth:.6},"draft_deg":{draft_deg:.6},"symmetric":{symmetric}{dir}}}"#
                ))
            }
            Self::RawCommand { json, .. } => Some(json.clone()),
            Self::SketchExtrude { .. }
            | Self::SketchOnFace { .. }
            | Self::SketchRevolve { .. }
            | Self::SketchCurves { .. }
            | Self::SnapshotBodies { .. }
            | Self::ReplaceBodySnapshot { .. } => None,
        }
    }

    /// Returns true if this feature carries an editable 2D parametric sketch snapshot.
    pub fn has_editable_sketch(&self) -> bool {
        self.sketch_snapshot().is_some()
    }

    /// Returns the embedded 2D parametric `SketchSnapshot`, if present.
    pub fn sketch_snapshot(&self) -> Option<&SketchSnapshot> {
        match self {
            Self::SketchExtrude { sketch, .. }
            | Self::SketchOnFace { sketch, .. }
            | Self::SketchRevolve { sketch, .. }
            | Self::SketchCurves { sketch, .. } => sketch.as_ref(),
            _ => None,
        }
    }

    /// Clean human-readable feature type title for the Edit Feature Inspector header.
    pub fn title(&self) -> &'static str {
        match self {
            Self::CreateBox { .. } => "Box Feature",
            Self::CreateCylinder { .. } => "Cylinder Feature",
            Self::CreateSphere { .. } => "Sphere Feature",
            Self::FilletEdges { .. } => "Edge Fillet Feature",
            Self::ChamferEdges { .. } => "Edge Chamfer Feature",
            Self::PushPull { .. } => "Push / Pull Face",
            Self::Shell { .. } => "Hollow Shell Feature",
            Self::DraftFace { .. } => "Mold Draft Face",
            Self::HoleWizard { .. } => "Parametric Hole Wizard",
            Self::Boolean { .. } => "Boolean Operation",
            Self::PlaneCut { .. } => "Plane Split / Cut",
            Self::Mirror { .. } => "Mirror Feature",
            Self::ArrayLinear { .. } => "Linear Pattern",
            Self::ArrayRadial { .. } => "Radial Pattern",
            Self::Translate { .. } => "Move Transform",
            Self::Rotate { .. } => "Rotate Transform",
            Self::Scale { .. } => "Scale Transform",
            Self::Thicken { .. } => "Thicken Surface",
            Self::Pipe { .. } => "Pipe Sweep Feature",
            Self::ExtrudeCurve { .. } => "Extrude Curve",
            Self::SketchExtrude { .. } => "Sketch Extrude",
            Self::SketchOnFace { boss: true, .. } => "Sketch Boss Extrude",
            Self::SketchOnFace { boss: false, .. } => "Sketch Pocket Cut",
            Self::SketchRevolve { .. } => "Sketch Revolve",
            Self::SketchCurves { .. } => "Sketch Curves",
            Self::SnapshotBodies { .. } => "Imported Geometry",
            Self::ReplaceBodySnapshot { .. } => "Geometry Refinement",
            Self::RawCommand { .. } => "Modeling Feature",
        }
    }
}

fn join_usize(xs: &[usize]) -> String {
    xs.iter()
        .map(|v| v.to_string())
        .collect::<Vec<_>>()
        .join(",")
}

fn join_u64(xs: &[u64]) -> String {
    xs.iter()
        .map(|v| v.to_string())
        .collect::<Vec<_>>()
        .join(",")
}
