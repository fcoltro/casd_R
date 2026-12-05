use std::collections::{BTreeMap, HashMap};
use std::fmt::Write as _;

use kernel_brep::{
    BRep, BooleanOp, FaceId, FeatureId, ManifoldReport, PersistentTag, SolidId, boolean_op,
    delete_faces_and_heal, imprint_and_offset_face,
};
use kernel_geom::Axis3;
use kernel_math::{DVec2, DVec3};

use crate::features::{
    draft_brep_face, extrude_profile_brep, revolve_profile_brep, shell_brep_solid,
};
use crate::sketch::{Constraint2D, Sketch2D, SketchError, SolveReport, SolverConfig};

/// Parametric 3D mechanical CAD feature history model supporting live dimension editing,
/// deterministic full-tree replay, and persistent TNP face-tag resolution across upstream edits.
#[derive(Debug, Clone)]
pub struct ParametricBracketModel {
    pub params: HashMap<String, f64>,
}

impl Default for ParametricBracketModel {
    fn default() -> Self {
        let mut params = HashMap::new();
        params.insert("width".into(), 6.0);
        params.insert("height".into(), 4.2);
        params.insert("chamfer".into(), 1.2);
        params.insert("depth".into(), 2.6);
        params.insert("draft_deg".into(), 4.0);
        params.insert("wall_thickness".into(), 0.38);
        params.insert("enable_shell".into(), 1.0);
        params.insert("enable_notch".into(), 1.0);
        Self { params }
    }
}

/// Complete output of replaying a `ParametricBracketModel` feature tree.
#[derive(Debug, Clone)]
pub struct FeatureTreeRebuild {
    pub brep: BRep,
    pub final_solid: SolidId,
    pub sketch_report: SolveReport,
    pub manifold_report: ManifoldReport,
    pub upstream_top_tag: PersistentTag,
    /// Number of active descendant faces on the final solid resolved from `upstream_top_tag` via TNP.
    pub tnp_resolved_top_faces: usize,
    pub feature_count: usize,
}

impl ParametricBracketModel {
    pub fn new() -> Self {
        Self::default()
    }

    pub fn set(&mut self, name: &str, value: f64) {
        self.params.insert(name.to_string(), value);
    }

    pub fn get(&self, name: &str, default: f64) -> f64 {
        self.params.get(name).copied().unwrap_or(default)
    }

    /// Replays the complete parametric feature history from scratch:
    /// 1. **Feature 1 (`Sketch2D` GCS):** Builds & solves the 2D constrained chamfered bracket sketch.
    /// 2. **Feature 2 (`Extrude + Draft`):** Extrudes the solved profile into a closed drafted `BRep` solid.
    /// 3. **Feature 3 (`Shell` — optional):** Resolves `"sketch_top"` via `ProvenanceDag` and hollows to `wall_thickness`.
    /// 4. **Feature 4 (`Side Notch Cut` — optional):** Cuts a parametric corner slot while tracking `"sketch_top"` lineage!
    pub fn rebuild(&self) -> Result<FeatureTreeRebuild, SketchError> {
        let width = self.get("width", 6.0).clamp(2.5, 14.0);
        let height = self.get("height", 4.2).clamp(2.5, 12.0);
        let max_chamf = (width.min(height) * 0.42).max(0.2);
        let chamfer = self.get("chamfer", 1.2).clamp(0.2, max_chamf);
        let depth = self.get("depth", 2.6).clamp(1.0, 8.0);
        let draft_deg = self.get("draft_deg", 4.0).clamp(0.0, 12.0);
        let wall_t = self.get("wall_thickness", 0.38).clamp(0.15, (width.min(height) * 0.22).min(depth * 0.45));
        let enable_shell = self.get("enable_shell", 1.0) > 0.5;
        let enable_notch = self.get("enable_notch", 1.0) > 0.5;

        // Feature 1: 2D Geometric Constraint Solver (5-sided chamfered bracket)
        let mut sk = Sketch2D::new();
        let p0 = sk.add_fixed_point(0.0, 0.0);
        let p1 = sk.add_point(width * 0.92, 0.25);
        let p2 = sk.add_point(width * 1.05, (height - chamfer) * 0.9);
        let p3 = sk.add_point((width - chamfer) * 0.95, height * 1.06);
        let p4 = sk.add_point(-0.2, height * 0.94);

        let l_bot = sk.add_line(p0, p1);
        let l_right = sk.add_line(p1, p2);
        let l_chamf = sk.add_line(p2, p3);
        let l_top = sk.add_line(p3, p4);
        let l_left = sk.add_line(p4, p0);

        sk.constrain(Constraint2D::Horizontal { line: l_bot });
        sk.constrain(Constraint2D::Vertical { line: l_right });
        sk.constrain(Constraint2D::Horizontal { line: l_top });
        sk.constrain(Constraint2D::Vertical { line: l_left });
        sk.constrain(Constraint2D::Distance { a: p0, b: p1, dist: width });
        sk.constrain(Constraint2D::Distance { a: p0, b: p4, dist: height });
        sk.constrain(Constraint2D::Distance {
            a: p2,
            b: p3,
            dist: chamfer * std::f64::consts::SQRT_2,
        });
        sk.constrain(Constraint2D::Angle {
            l1: l_right,
            l2: l_chamf,
            radians: std::f64::consts::FRAC_PI_4,
        });

        let sketch_report = sk.solve(SolverConfig::default());
        if !sketch_report.converged {
            return Err(SketchError::SolverDidNotConverge(format!(
                "max residual = {:.3e}",
                sketch_report.max_residual
            )));
        }

        let (outer, _) = sk.extract_closed_profile(16)?;

        // Feature 2: Drafted Extrude into BRep
        let mut brep = BRep::new();
        let ext = extrude_profile_brep(
            &mut brep,
            Axis3::world(DVec3::ZERO),
            &outer,
            depth,
            draft_deg.to_radians(),
            FeatureId(1),
        )?;
        let mut cur_solid = ext.solid;
        let mut feature_count = 2usize;

        // Feature 3: Thin-Walled Shell referencing upstream `ext.top_tag` via TNP!
        if enable_shell {
            cur_solid = shell_brep_solid(&mut brep, cur_solid, &[ext.top_tag], wall_t, FeatureId(2))?;
            feature_count += 1;
        }

        // Feature 4: Parametric side slot cut across the bottom-left wall
        if enable_notch {
            let slot_w = (width * 0.28).max(0.5);
            let slot_h = (height * 0.30).max(0.5);
            let cutter = brep.create_box(
                DVec3::new(-0.5, height * 0.5 - slot_h * 0.5, depth * 0.45),
                DVec3::new(slot_w, height * 0.5 + slot_h * 0.5, depth + 0.5),
                FeatureId(3),
            );
            cur_solid = boolean_op(&mut brep, cur_solid, cutter, BooleanOp::Difference, FeatureId(4))
                .ok_or(SketchError::InvalidGeometry("notch cut failed"))?;
            feature_count += 1;
        }

        let active_faces = brep.solids.get(cur_solid).unwrap().faces.clone();
        let manifold_report = brep.validate_solid(cur_solid);
        let tnp_resolved_top_faces = brep
            .provenance
            .resolve_to_active_faces(ext.top_tag, &active_faces)
            .len();

        Ok(FeatureTreeRebuild {
            brep,
            final_solid: cur_solid,
            sketch_report,
            manifold_report,
            upstream_top_tag: ext.top_tag,
            tnp_resolved_top_faces,
            feature_count,
        })
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn parametric_feature_tree_replays_cleanly_across_upstream_dimension_edits() {
        let mut model = ParametricBracketModel::new();

        // Configuration 1: Default dimensions (6.0 x 4.2, 4° draft, 0.38 shell + side notch)
        let r1 = model.rebuild().unwrap();
        assert!(r1.sketch_report.converged && r1.sketch_report.max_residual < 1e-11);
        assert!(
            r1.manifold_report.is_closed_manifold
                && r1.manifold_report.unmatched_half_edges == 0
                && r1.manifold_report.euler_characteristic == 2,
            "Rebuild 1 manifold failure: {:?}",
            r1.manifold_report
        );
        assert!(
            r1.tnp_resolved_top_faces >= 1,
            "TNP lost upstream top face tag after shell + notch!"
        );

        // Configuration 2: Edit upstream 2D sketch width/height/chamfer + draft angle + wall thickness!
        model.set("width", 9.0);
        model.set("height", 5.5);
        model.set("chamfer", 1.8);
        model.set("depth", 3.4);
        model.set("draft_deg", 7.0);
        model.set("wall_thickness", 0.5);

        let r2 = model.rebuild().unwrap();
        assert!(r2.sketch_report.converged && r2.sketch_report.max_residual < 1e-11);
        assert!(
            r2.manifold_report.is_closed_manifold
                && r2.manifold_report.unmatched_half_edges == 0
                && r2.manifold_report.euler_characteristic == 2,
            "Rebuild 2 manifold failure: {:?}",
            r2.manifold_report
        );
        assert!(r2.tnp_resolved_top_faces >= 1);
    }

    #[test]
    fn general_parametric_part_rebuilds_edits_suppresses_and_roundtrips_aether_format() {
        let mut part = ParametricPart::new("aerospace_flange");
        part.set_param("width", 6.0);
        part.set_param("height", 4.0);
        part.set_param("depth", 2.0);
        part.set_param("boss_h", 1.2);
        part.set_param("slot_d", 1.0);

        part.push_feature(
            "base_plate",
            FeatureOp::ExtrudeRect {
                origin: [ParamExpr::Const(0.0), ParamExpr::Const(0.0), ParamExpr::Const(0.0)],
                width: ParamExpr::Param("width".into()),
                height: ParamExpr::Param("height".into()),
                depth: ParamExpr::Param("depth".into()),
                draft_deg: ParamExpr::Const(0.0),
            },
        );
        // Imprint & extrude a central boss directly on TNP-resolved "sketch_top" face
        part.push_feature(
            "center_boss",
            FeatureOp::ImprintAndOffsetByTag {
                target_tag: "sketch_top".into(),
                polygon_3d: vec![
                    [ParamExpr::Const(2.0), ParamExpr::Const(1.0), ParamExpr::Param("depth".into())],
                    [ParamExpr::Const(4.0), ParamExpr::Const(1.0), ParamExpr::Param("depth".into())],
                    [ParamExpr::Const(4.0), ParamExpr::Const(3.0), ParamExpr::Param("depth".into())],
                    [ParamExpr::Const(2.0), ParamExpr::Const(3.0), ParamExpr::Param("depth".into())],
                ],
                offset: ParamExpr::Param("boss_h".into()),
            },
        );
        // Side slot Boolean cut driven by parameters
        part.push_feature(
            "side_slot",
            FeatureOp::BooleanBox {
                op: BooleanOp::Difference,
                min: [ParamExpr::Const(-0.5), ParamExpr::Const(1.5), ParamExpr::Const(0.5)],
                max: [ParamExpr::Param("slot_d".into()), ParamExpr::Const(2.5), ParamExpr::Const(2.5)],
            },
        );

        // 1. Rebuild baseline: V = 6*4*2 + 2*2*1.2 - 1*1*1.5 = 48 + 4.8 - 1.5 = 51.3
        let r1 = part.rebuild().expect("baseline rebuild succeeds");
        assert!(
            r1.manifold_report.is_closed_manifold
                && r1.manifold_report.unmatched_half_edges == 0
                && r1.manifold_report.euler_characteristic == 2,
            "Baseline manifold failure: {:?}",
            r1.manifold_report
        );
        let vol1 = r1.brep.solid_volume(r1.final_solid);
        assert!(
            (vol1 - 51.3).abs() < 1e-5,
            "Expected baseline volume 51.3, got {vol1:.6}"
        );

        // 2. Serialize to .aether text format and deserialize losslessly!
        let text = part.to_aether_text();
        let mut reloaded =
            ParametricPart::from_aether_text(&text).expect("deserialize .aether format");
        assert_eq!(reloaded, part);

        // 3. Edit upstream dimensions AND suppress the side_slot feature -> replay cleanly!
        reloaded.set_param("width", 8.0);
        reloaded.set_param("boss_h", 2.0);
        reloaded.set_suppressed("side_slot", true);
        let r2 = reloaded.rebuild().expect("edited & suppressed rebuild succeeds");
        assert!(
            r2.manifold_report.is_closed_manifold
                && r2.manifold_report.unmatched_half_edges == 0
                && r2.manifold_report.euler_characteristic == 2
        );
        let vol2 = r2.brep.solid_volume(r2.final_solid);
        // Expected: 8*4*2 + 2*2*2.0 = 64 + 8 = 72.0
        assert!(
            (vol2 - 72.0).abs() < 1e-5,
            "Expected edited volume 72.0, got {vol2:.6}"
        );
    }
}

/// Evaluable scalar expression backed by a `ParametricPart`'s named parameter table.
#[derive(Debug, Clone, PartialEq)]
pub enum ParamExpr {
    Const(f64),
    Param(String),
    Linear {
        param: String,
        scale: f64,
        offset: f64,
    },
}

impl ParamExpr {
    pub fn eval(&self, params: &BTreeMap<String, f64>) -> Result<f64, SketchError> {
        match self {
            Self::Const(v) => Ok(*v),
            Self::Param(name) => params
                .get(name)
                .copied()
                .ok_or(SketchError::InvalidGeometry("missing named parameter")),
            Self::Linear {
                param,
                scale,
                offset,
            } => {
                let v = params
                    .get(param)
                    .copied()
                    .ok_or(SketchError::InvalidGeometry("missing named parameter"))?;
                Ok(v * *scale + *offset)
            }
        }
    }

    fn encode(&self) -> String {
        match self {
            Self::Const(v) => format!("C({v:.12})"),
            Self::Param(n) => format!("P({n})"),
            Self::Linear {
                param,
                scale,
                offset,
            } => format!("L({param},{scale:.12},{offset:.12})"),
        }
    }

    fn decode(tok: &str) -> Result<Self, SketchError> {
        let s = tok.trim();
        if let Some(inner) = s.strip_prefix("C(").and_then(|x| x.strip_suffix(')')) {
            let v = inner
                .parse::<f64>()
                .map_err(|_| SketchError::InvalidGeometry("invalid const ParamExpr"))?;
            return Ok(Self::Const(v));
        }
        if let Some(inner) = s.strip_prefix("P(").and_then(|x| x.strip_suffix(')')) {
            return Ok(Self::Param(inner.to_string()));
        }
        if let Some(inner) = s.strip_prefix("L(").and_then(|x| x.strip_suffix(')')) {
            let parts: Vec<&str> = inner.split(',').collect();
            if parts.len() == 3 {
                let scale = parts[1]
                    .parse::<f64>()
                    .map_err(|_| SketchError::InvalidGeometry("invalid scale in ParamExpr"))?;
                let offset = parts[2]
                    .parse::<f64>()
                    .map_err(|_| SketchError::InvalidGeometry("invalid offset in ParamExpr"))?;
                return Ok(Self::Linear {
                    param: parts[0].to_string(),
                    scale,
                    offset,
                });
            }
        }
        Err(SketchError::InvalidGeometry("unrecognized ParamExpr token"))
    }
}

/// Parametric feature operations composable in a `ParametricPart` history graph.
#[derive(Debug, Clone, PartialEq)]
pub enum FeatureOp {
    CreateBox {
        min: [ParamExpr; 3],
        max: [ParamExpr; 3],
    },
    ExtrudeRect {
        origin: [ParamExpr; 3],
        width: ParamExpr,
        height: ParamExpr,
        depth: ParamExpr,
        draft_deg: ParamExpr,
    },
    ExtrudePolygon {
        origin: [ParamExpr; 3],
        points: Vec<[ParamExpr; 2]>,
        depth: ParamExpr,
        draft_deg: ParamExpr,
    },
    RevolveProfile {
        profile_rz: Vec<[ParamExpr; 2]>,
        angle_deg: ParamExpr,
        segments: usize,
    },
    BooleanBox {
        op: BooleanOp,
        min: [ParamExpr; 3],
        max: [ParamExpr; 3],
    },
    ShellByTag {
        open_tags: Vec<String>,
        thickness: ParamExpr,
    },
    DraftByTag {
        target_tag: String,
        pull_dir: [f64; 3],
        angle_deg: ParamExpr,
    },
    ImprintAndOffsetByTag {
        target_tag: String,
        polygon_3d: Vec<[ParamExpr; 3]>,
        offset: ParamExpr,
    },
    DeleteFacesAndHealByTag {
        target_tags: Vec<String>,
    },
}

/// Single named node in a `ParametricPart` feature history tree (supports live suppression).
#[derive(Debug, Clone, PartialEq)]
pub struct FeatureNode {
    pub id: u64,
    pub name: String,
    pub suppressed: bool,
    pub op: FeatureOp,
}

/// Complete deterministic rebuild output of a general `ParametricPart`.
#[derive(Debug, Clone)]
pub struct PartRebuildResult {
    pub brep: BRep,
    pub final_solid: SolidId,
    pub manifold_report: ManifoldReport,
    pub executed_features: usize,
    pub skipped_features: usize,
}

/// General composable parametric CAD part combining named `f64` parameters, an ordered feature
/// history graph with live suppression, `ProvenanceDag` TNP tag resolution across upstream edits,
/// and lossless pure-Rust `.aether` text serialization / deserialization.
#[derive(Debug, Clone, PartialEq)]
pub struct ParametricPart {
    pub name: String,
    pub params: BTreeMap<String, f64>,
    pub features: Vec<FeatureNode>,
    next_id: u64,
}

impl ParametricPart {
    pub fn new(name: impl Into<String>) -> Self {
        Self {
            name: name.into(),
            params: BTreeMap::new(),
            features: Vec::new(),
            next_id: 1,
        }
    }

    pub fn set_param(&mut self, name: impl Into<String>, value: f64) {
        self.params.insert(name.into(), value);
    }

    pub fn get_param(&self, name: &str) -> Option<f64> {
        self.params.get(name).copied()
    }

    pub fn push_feature(&mut self, name: impl Into<String>, op: FeatureOp) -> u64 {
        let id = self.next_id;
        self.next_id += 1;
        self.features.push(FeatureNode {
            id,
            name: name.into(),
            suppressed: false,
            op,
        });
        id
    }

    pub fn set_suppressed(&mut self, feature_name: &str, suppressed: bool) -> bool {
        if let Some(node) = self.features.iter_mut().find(|f| f.name == feature_name) {
            node.suppressed = suppressed;
            true
        } else {
            false
        }
    }

    /// Resolves a semantic face label (e.g. `"sketch_top"`, `"max_z"`, `"imprint_boss_cap"`)
    /// through `BRep::provenance` to all active descendant `FaceId`s on `cur_solid`.
    fn resolve_semantic_faces(
        brep: &BRep,
        cur_solid: SolidId,
        label: &str,
    ) -> (Vec<FaceId>, Vec<PersistentTag>) {
        let Some(solid) = brep.solids.get(cur_solid) else {
            return (Vec::new(), Vec::new());
        };
        let active_faces = &solid.faces;
        let mut seed_tags = Vec::new();
        for rec in brep.provenance.all_records() {
            if rec.semantic_label == label {
                seed_tags.push(rec.tag);
            }
        }
        let mut resolved_fids = Vec::new();
        for &tag in &seed_tags {
            for fid in brep.provenance.resolve_to_active_faces(tag, active_faces) {
                if !resolved_fids.contains(&fid) {
                    resolved_fids.push(fid);
                }
            }
        }
        // Also check active faces whose current tag directly carries `label`
        for &fid in active_faces {
            if let Some(f) = brep.faces.get(fid)
                && let Some(rec) = brep.provenance.get(f.tag)
                && rec.semantic_label == label
                && !resolved_fids.contains(&fid)
            {
                resolved_fids.push(fid);
                if !seed_tags.contains(&f.tag) {
                    seed_tags.push(f.tag);
                }
            }
        }
        (resolved_fids, seed_tags)
    }

    /// Deterministically replays every active `FeatureNode` in order from scratch.
    pub fn rebuild(&self) -> Result<PartRebuildResult, SketchError> {
        let mut brep = BRep::new();
        let mut cur_solid: Option<SolidId> = None;
        let mut executed = 0usize;
        let mut skipped = 0usize;

        let eval_v3 = |a: &[ParamExpr; 3]| -> Result<DVec3, SketchError> {
            Ok(DVec3::new(
                a[0].eval(&self.params)?,
                a[1].eval(&self.params)?,
                a[2].eval(&self.params)?,
            ))
        };

        for node in &self.features {
            if node.suppressed {
                skipped += 1;
                continue;
            }
            let fid = FeatureId(node.id);
            match &node.op {
                FeatureOp::CreateBox { min, max } => {
                    let s = brep.create_box(eval_v3(min)?, eval_v3(max)?, fid);
                    cur_solid = Some(s);
                }
                FeatureOp::ExtrudeRect {
                    origin,
                    width,
                    height,
                    depth,
                    draft_deg,
                } => {
                    let orig = eval_v3(origin)?;
                    let w = width.eval(&self.params)?;
                    let h = height.eval(&self.params)?;
                    let d = depth.eval(&self.params)?;
                    let dr = draft_deg.eval(&self.params)?.to_radians();
                    let profile = vec![
                        DVec2::new(0.0, 0.0),
                        DVec2::new(w, 0.0),
                        DVec2::new(w, h),
                        DVec2::new(0.0, h),
                    ];
                    let ext = extrude_profile_brep(&mut brep, Axis3::world(orig), &profile, d, dr, fid)?;
                    cur_solid = Some(ext.solid);
                }
                FeatureOp::ExtrudePolygon {
                    origin,
                    points,
                    depth,
                    draft_deg,
                } => {
                    let orig = eval_v3(origin)?;
                    let mut profile = Vec::with_capacity(points.len());
                    for pt in points {
                        profile.push(DVec2::new(pt[0].eval(&self.params)?, pt[1].eval(&self.params)?));
                    }
                    let d = depth.eval(&self.params)?;
                    let dr = draft_deg.eval(&self.params)?.to_radians();
                    let ext = extrude_profile_brep(&mut brep, Axis3::world(orig), &profile, d, dr, fid)?;
                    cur_solid = Some(ext.solid);
                }
                FeatureOp::RevolveProfile {
                    profile_rz,
                    angle_deg,
                    segments,
                } => {
                    let mut profile = Vec::with_capacity(profile_rz.len());
                    for pt in profile_rz {
                        profile.push(DVec2::new(pt[0].eval(&self.params)?, pt[1].eval(&self.params)?));
                    }
                    let ang = angle_deg.eval(&self.params)?.to_radians();
                    let s = revolve_profile_brep(
                        &mut brep,
                        &profile,
                        Axis3::world(DVec3::ZERO),
                        ang,
                        *segments,
                        fid,
                    )?;
                    cur_solid = Some(s);
                }
                FeatureOp::BooleanBox { op, min, max } => {
                    let base = cur_solid
                        .ok_or(SketchError::InvalidGeometry("BooleanBox requires an active base solid"))?;
                    let tool = brep.create_box(eval_v3(min)?, eval_v3(max)?, FeatureId(node.id + 100_000));
                    let next = boolean_op(&mut brep, base, tool, *op, fid)
                        .ok_or(SketchError::InvalidGeometry("BooleanBox operation failed"))?;
                    cur_solid = Some(next);
                }
                FeatureOp::ShellByTag {
                    open_tags,
                    thickness,
                } => {
                    let base = cur_solid
                        .ok_or(SketchError::InvalidGeometry("ShellByTag requires an active base solid"))?;
                    let t = thickness.eval(&self.params)?;
                    let mut tags = Vec::new();
                    for name in open_tags {
                        let (_, resolved_tags) = Self::resolve_semantic_faces(&brep, base, name);
                        tags.extend(resolved_tags);
                    }
                    if tags.is_empty() {
                        return Err(SketchError::InvalidGeometry("ShellByTag could not resolve target tag"));
                    }
                    let next = shell_brep_solid(&mut brep, base, &tags, t, fid)?;
                    cur_solid = Some(next);
                }
                FeatureOp::DraftByTag {
                    target_tag,
                    pull_dir,
                    angle_deg,
                } => {
                    let base = cur_solid
                        .ok_or(SketchError::InvalidGeometry("DraftByTag requires an active base solid"))?;
                    let (fids, _) = Self::resolve_semantic_faces(&brep, base, target_tag);
                    let target_fid = *fids
                        .first()
                        .ok_or(SketchError::InvalidGeometry("DraftByTag could not resolve target face"))?;
                    let ang = angle_deg.eval(&self.params)?.to_radians();
                    let pull = DVec3::new(pull_dir[0], pull_dir[1], pull_dir[2]);
                    let next = draft_brep_face(&mut brep, base, target_fid, pull, ang, fid)?;
                    cur_solid = Some(next);
                }
                FeatureOp::ImprintAndOffsetByTag {
                    target_tag,
                    polygon_3d,
                    offset,
                } => {
                    let base = cur_solid.ok_or(SketchError::InvalidGeometry(
                        "ImprintAndOffsetByTag requires an active base solid",
                    ))?;
                    let (fids, _) = Self::resolve_semantic_faces(&brep, base, target_tag);
                    let target_fid = *fids.first().ok_or(SketchError::InvalidGeometry(
                        "ImprintAndOffsetByTag could not resolve target face",
                    ))?;
                    let mut poly = Vec::with_capacity(polygon_3d.len());
                    for pt in polygon_3d {
                        poly.push(eval_v3(pt)?);
                    }
                    let off = offset.eval(&self.params)?;
                    let (next, _) = imprint_and_offset_face(&mut brep, base, target_fid, &poly, off, fid)
                        .map_err(SketchError::InvalidGeometry)?;
                    cur_solid = Some(next);
                }
                FeatureOp::DeleteFacesAndHealByTag { target_tags } => {
                    let base = cur_solid.ok_or(SketchError::InvalidGeometry(
                        "DeleteFacesAndHealByTag requires an active base solid",
                    ))?;
                    let mut fids = Vec::new();
                    for name in target_tags {
                        let (rf, _) = Self::resolve_semantic_faces(&brep, base, name);
                        for f in rf {
                            if !fids.contains(&f) {
                                fids.push(f);
                            }
                        }
                    }
                    if fids.is_empty() {
                        return Err(SketchError::InvalidGeometry(
                            "DeleteFacesAndHealByTag could not resolve any face",
                        ));
                    }
                    let next = delete_faces_and_heal(&mut brep, base, &fids, fid)
                        .map_err(SketchError::InvalidGeometry)?;
                    cur_solid = Some(next);
                }
            }
            executed += 1;
        }

        let final_solid = cur_solid
            .ok_or(SketchError::InvalidGeometry("ParametricPart produced no active solid"))?;
        let manifold_report = brep.validate_solid(final_solid);
        Ok(PartRebuildResult {
            brep,
            final_solid,
            manifold_report,
            executed_features: executed,
            skipped_features: skipped,
        })
    }

    /// Serializes the entire `ParametricPart` (parameters + feature graph + suppression flags)
    /// into the deterministic pure-Rust `.aether` text format (zero external dependencies).
    pub fn to_aether_text(&self) -> String {
        let mut out = String::new();
        let _ = writeln!(out, "AETHER_PART v1 {}", self.name);
        for (k, v) in &self.params {
            let _ = writeln!(out, "PARAM {k} {v:.12}");
        }
        let encode_v3 = |a: &[ParamExpr; 3]| -> String {
            format!("{};{};{}", a[0].encode(), a[1].encode(), a[2].encode())
        };
        let encode_v2 = |a: &[ParamExpr; 2]| -> String {
            format!("{};{}", a[0].encode(), a[1].encode())
        };
        for f in &self.features {
            let sup = if f.suppressed { 1 } else { 0 };
            let _ = write!(out, "FEATURE {} {} {} ", f.id, sup, f.name);
            match &f.op {
                FeatureOp::CreateBox { min, max } => {
                    let _ = writeln!(out, "CREATE_BOX {} {}", encode_v3(min), encode_v3(max));
                }
                FeatureOp::ExtrudeRect {
                    origin,
                    width,
                    height,
                    depth,
                    draft_deg,
                } => {
                    let _ = writeln!(
                        out,
                        "EXTRUDE_RECT {} {} {} {} {}",
                        encode_v3(origin),
                        width.encode(),
                        height.encode(),
                        depth.encode(),
                        draft_deg.encode()
                    );
                }
                FeatureOp::ExtrudePolygon {
                    origin,
                    points,
                    depth,
                    draft_deg,
                } => {
                    let pts: Vec<String> = points.iter().map(encode_v2).collect();
                    let _ = writeln!(
                        out,
                        "EXTRUDE_POLY {} {} {} {}",
                        encode_v3(origin),
                        depth.encode(),
                        draft_deg.encode(),
                        pts.join("|")
                    );
                }
                FeatureOp::RevolveProfile {
                    profile_rz,
                    angle_deg,
                    segments,
                } => {
                    let pts: Vec<String> = profile_rz.iter().map(encode_v2).collect();
                    let _ = writeln!(
                        out,
                        "REVOLVE {} {} {}",
                        angle_deg.encode(),
                        segments,
                        pts.join("|")
                    );
                }
                FeatureOp::BooleanBox { op, min, max } => {
                    let op_str = match op {
                        BooleanOp::Union => "UNION",
                        BooleanOp::Difference => "DIFFERENCE",
                        BooleanOp::Intersection => "INTERSECTION",
                    };
                    let _ = writeln!(
                        out,
                        "BOOLEAN_BOX {} {} {}",
                        op_str,
                        encode_v3(min),
                        encode_v3(max)
                    );
                }
                FeatureOp::ShellByTag {
                    open_tags,
                    thickness,
                } => {
                    let _ = writeln!(
                        out,
                        "SHELL_TAG {} {}",
                        thickness.encode(),
                        open_tags.join("|")
                    );
                }
                FeatureOp::DraftByTag {
                    target_tag,
                    pull_dir,
                    angle_deg,
                } => {
                    let _ = writeln!(
                        out,
                        "DRAFT_TAG {} {:.12};{:.12};{:.12} {}",
                        target_tag,
                        pull_dir[0],
                        pull_dir[1],
                        pull_dir[2],
                        angle_deg.encode()
                    );
                }
                FeatureOp::ImprintAndOffsetByTag {
                    target_tag,
                    polygon_3d,
                    offset,
                } => {
                    let pts: Vec<String> = polygon_3d.iter().map(encode_v3).collect();
                    let _ = writeln!(
                        out,
                        "IMPRINT_OFFSET {} {} {}",
                        target_tag,
                        offset.encode(),
                        pts.join("|")
                    );
                }
                FeatureOp::DeleteFacesAndHealByTag { target_tags } => {
                    let _ = writeln!(out, "DELETE_HEAL {}", target_tags.join("|"));
                }
            }
        }
        out
    }

    /// Parses a `.aether` text document back into a lossless `ParametricPart`.
    pub fn from_aether_text(src: &str) -> Result<Self, SketchError> {
        let decode_v3 = |tok: &str| -> Result<[ParamExpr; 3], SketchError> {
            let p: Vec<&str> = tok.split(';').collect();
            if p.len() != 3 {
                return Err(SketchError::InvalidGeometry("expected 3 semicolon-separated ParamExprs"));
            }
            Ok([
                ParamExpr::decode(p[0])?,
                ParamExpr::decode(p[1])?,
                ParamExpr::decode(p[2])?,
            ])
        };
        let decode_v2 = |tok: &str| -> Result<[ParamExpr; 2], SketchError> {
            let p: Vec<&str> = tok.split(';').collect();
            if p.len() != 2 {
                return Err(SketchError::InvalidGeometry("expected 2 semicolon-separated ParamExprs"));
            }
            Ok([ParamExpr::decode(p[0])?, ParamExpr::decode(p[1])?])
        };

        let mut part: Option<ParametricPart> = None;
        for raw_line in src.lines() {
            let line = raw_line.trim();
            if line.is_empty() || line.starts_with('#') {
                continue;
            }
            let toks: Vec<&str> = line.split_whitespace().collect();
            match toks.first().copied() {
                Some("AETHER_PART") => {
                    if toks.len() < 3 || toks[1] != "v1" {
                        return Err(SketchError::InvalidGeometry("unsupported AETHER_PART header"));
                    }
                    part = Some(ParametricPart::new(toks[2]));
                }
                Some("PARAM") => {
                    let p = part
                        .as_mut()
                        .ok_or(SketchError::InvalidGeometry("PARAM before AETHER_PART header"))?;
                    if toks.len() != 3 {
                        return Err(SketchError::InvalidGeometry("malformed PARAM line"));
                    }
                    let val = toks[2]
                        .parse::<f64>()
                        .map_err(|_| SketchError::InvalidGeometry("invalid PARAM float"))?;
                    p.params.insert(toks[1].to_string(), val);
                }
                Some("FEATURE") => {
                    let p = part
                        .as_mut()
                        .ok_or(SketchError::InvalidGeometry("FEATURE before AETHER_PART header"))?;
                    if toks.len() < 5 {
                        return Err(SketchError::InvalidGeometry("malformed FEATURE line"));
                    }
                    let id = toks[1]
                        .parse::<u64>()
                        .map_err(|_| SketchError::InvalidGeometry("invalid FEATURE id"))?;
                    let suppressed = toks[2] != "0";
                    let name = toks[3].to_string();
                    let kind = toks[4];
                    let op = match kind {
                        "CREATE_BOX" if toks.len() == 7 => FeatureOp::CreateBox {
                            min: decode_v3(toks[5])?,
                            max: decode_v3(toks[6])?,
                        },
                        "EXTRUDE_RECT" if toks.len() == 10 => FeatureOp::ExtrudeRect {
                            origin: decode_v3(toks[5])?,
                            width: ParamExpr::decode(toks[6])?,
                            height: ParamExpr::decode(toks[7])?,
                            depth: ParamExpr::decode(toks[8])?,
                            draft_deg: ParamExpr::decode(toks[9])?,
                        },
                        "EXTRUDE_POLY" if toks.len() == 9 => {
                            let mut pts = Vec::new();
                            for item in toks[8].split('|') {
                                pts.push(decode_v2(item)?);
                            }
                            FeatureOp::ExtrudePolygon {
                                origin: decode_v3(toks[5])?,
                                depth: ParamExpr::decode(toks[6])?,
                                draft_deg: ParamExpr::decode(toks[7])?,
                                points: pts,
                            }
                        }
                        "REVOLVE" if toks.len() == 8 => {
                            let segments = toks[6]
                                .parse::<usize>()
                                .map_err(|_| SketchError::InvalidGeometry("invalid revolve segments"))?;
                            let mut pts = Vec::new();
                            for item in toks[7].split('|') {
                                pts.push(decode_v2(item)?);
                            }
                            FeatureOp::RevolveProfile {
                                angle_deg: ParamExpr::decode(toks[5])?,
                                segments,
                                profile_rz: pts,
                            }
                        }
                        "BOOLEAN_BOX" if toks.len() == 8 => {
                            let bop = match toks[5] {
                                "UNION" => BooleanOp::Union,
                                "DIFFERENCE" => BooleanOp::Difference,
                                "INTERSECTION" => BooleanOp::Intersection,
                                _ => return Err(SketchError::InvalidGeometry("unknown boolean op")),
                            };
                            FeatureOp::BooleanBox {
                                op: bop,
                                min: decode_v3(toks[6])?,
                                max: decode_v3(toks[7])?,
                            }
                        }
                        "SHELL_TAG" if toks.len() == 7 => FeatureOp::ShellByTag {
                            thickness: ParamExpr::decode(toks[5])?,
                            open_tags: toks[6].split('|').map(String::from).collect(),
                        },
                        "DRAFT_TAG" if toks.len() == 8 => {
                            let dparts: Vec<&str> = toks[6].split(';').collect();
                            if dparts.len() != 3 {
                                return Err(SketchError::InvalidGeometry("invalid pull_dir"));
                            }
                            let pull_dir = [
                                dparts[0].parse::<f64>().map_err(|_| SketchError::InvalidGeometry("pull_dir x"))?,
                                dparts[1].parse::<f64>().map_err(|_| SketchError::InvalidGeometry("pull_dir y"))?,
                                dparts[2].parse::<f64>().map_err(|_| SketchError::InvalidGeometry("pull_dir z"))?,
                            ];
                            FeatureOp::DraftByTag {
                                target_tag: toks[5].to_string(),
                                pull_dir,
                                angle_deg: ParamExpr::decode(toks[7])?,
                            }
                        }
                        "IMPRINT_OFFSET" if toks.len() == 8 => {
                            let mut poly = Vec::new();
                            for item in toks[7].split('|') {
                                poly.push(decode_v3(item)?);
                            }
                            FeatureOp::ImprintAndOffsetByTag {
                                target_tag: toks[5].to_string(),
                                offset: ParamExpr::decode(toks[6])?,
                                polygon_3d: poly,
                            }
                        }
                        "DELETE_HEAL" if toks.len() == 6 => FeatureOp::DeleteFacesAndHealByTag {
                            target_tags: toks[5].split('|').map(String::from).collect(),
                        },
                        _ => return Err(SketchError::InvalidGeometry("unknown FEATURE op")),
                    };
                    p.next_id = p.next_id.max(id + 1);
                    p.features.push(FeatureNode {
                        id,
                        name,
                        suppressed,
                        op,
                    });
                }
                _ => return Err(SketchError::InvalidGeometry("unexpected token in .aether file")),
            }
        }

        part.ok_or(SketchError::InvalidGeometry("missing AETHER_PART header"))
    }
}
