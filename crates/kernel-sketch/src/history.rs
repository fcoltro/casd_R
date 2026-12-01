use std::collections::HashMap;

use kernel_brep::{BRep, BooleanOp, FeatureId, ManifoldReport, PersistentTag, SolidId, boolean_op};
use kernel_geom::Axis3;
use kernel_math::DVec3;

use crate::features::{extrude_profile_brep, shell_brep_solid};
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
}
