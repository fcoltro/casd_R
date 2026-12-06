use kernel_cam::{
    AdditiveConfig, AdditiveSlicePlan, export_additive_gcode, slice_brep_for_3d_printing,
};
use kernel_fea::{
    FeaStaticResult, FixedSupport, IsotropicMaterial, consistent_traction_forces,
    generate_brep_tet_mesh, solve_linear_static,
};
use kernel_io::{export_brep_solid_step, export_mesh_3mf_zip, export_mesh_stl_binary};
use kernel_math::DVec3;
use kernel_sketch::ParametricPart;

use crate::binary_io::encode_brep_solid_binary;

/// Configuration for the deterministic headless **CAD → FEA → Additive CAM → Multi-Format Export**
/// batch automation pipeline.
#[derive(Debug, Clone)]
pub struct HeadlessPipelineConfig {
    pub material: IsotropicMaterial,
    /// Target tetrahedral element edge length for volumetric FEA meshing (in model units).
    pub fea_element_size: f64,
    /// Uniform traction vector applied to the maximum-X boundary face for static load verification.
    pub end_traction_pa: DVec3,
    pub additive: AdditiveConfig,
}

impl Default for HeadlessPipelineConfig {
    fn default() -> Self {
        Self {
            material: IsotropicMaterial::ALUMINUM_6061,
            fea_element_size: 1.5,
            end_traction_pa: DVec3::new(1.0e6, 0.0, 0.0),
            additive: AdditiveConfig {
                layer_height: 0.5,
                ..AdditiveConfig::default()
            },
        }
    }
}

/// Complete artifacts and engineering telemetry returned by [`run_headless_cad_pipeline`].
#[derive(Debug, Clone)]
pub struct HeadlessPipelineOutput {
    pub part_name: String,
    pub volume: f64,
    pub is_closed_manifold: bool,
    pub euler_characteristic: isize,
    pub fea_result: Option<FeaStaticResult>,
    pub additive_plan: AdditiveSlicePlan,
    pub additive_gcode: String,
    pub step_ap242: String,
    pub threemf_zip: Vec<u8>,
    pub stl_binary: Vec<u8>,
    pub aetherb_binary: Vec<u8>,
}

/// Executes an end-to-end headless pure-Rust engineering pipeline directly from `.aether`
/// parametric feature-graph text:
/// 1. Parses & rebuilds the parametric `BRep` solid (with TNP lineage & Euler validation),
/// 2. Generates a volumetric `TetMesh` and solves 3D linear-static FEA (`IC(0)`-PCG),
/// 3. Slices the solid for 3D printing (wall perimeters, Gyroid/Rectilinear infill, overhang supports)
///    and emits FDM G-code,
/// 4. Exports STEP AP242, OPC PKZIP `.3mf`, binary `.stl`, and CRC32-verified `.aetherb` payloads!
pub fn run_headless_cad_pipeline(
    aether_source: &str,
    cfg: &HeadlessPipelineConfig,
) -> Result<HeadlessPipelineOutput, String> {
    let part = ParametricPart::from_aether_text(aether_source)
        .map_err(|e| format!("failed to parse .aether source: {e}"))?;
    let rebuild = part
        .rebuild()
        .map_err(|e| format!("parametric rebuild failed: {e}"))?;

    let solid = rebuild.final_solid;
    let brep = &rebuild.brep;
    let volume = brep.solid_volume(solid);
    let (positions, _, triangles) = brep.tessellate_solid(solid);

    // 1. Volumetric FEA static structural check (clamp min-X face, load max-X face)
    let fea_result = if let Some(tet_mesh) =
        generate_brep_tet_mesh(brep, solid, cfg.fea_element_size)
    {
        let x_min = tet_mesh
            .nodes
            .iter()
            .map(|p| p.x)
            .fold(f64::INFINITY, f64::min);
        let x_max = tet_mesh
            .nodes
            .iter()
            .map(|p| p.x)
            .fold(f64::NEG_INFINITY, f64::max);
        let tol = ((x_max - x_min) * 1e-4).max(1e-5);
        let supports: Vec<FixedSupport> = tet_mesh
            .nodes_where(|p| (p.x - x_min).abs() <= tol)
            .into_iter()
            .map(FixedSupport::clamp_all)
            .collect();
        let forces = consistent_traction_forces(
            &tet_mesh,
            |p| (p.x - x_max).abs() <= tol,
            cfg.end_traction_pa,
        );
        if !supports.is_empty() && !forces.is_empty() {
            solve_linear_static(&tet_mesh, cfg.material, &supports, &forces).ok()
        } else {
            None
        }
    } else {
        None
    };

    // 2. Additive 3D-print slicing & FDM G-code generation
    let additive_plan = slice_brep_for_3d_printing(brep, solid, cfg.additive);
    let additive_gcode = export_additive_gcode(&additive_plan, cfg.additive);

    // 3. Multi-format CAD/CAM/Persistence exports
    let step_ap242 = export_brep_solid_step(&part.name, brep, solid);
    let threemf_zip = export_mesh_3mf_zip(&part.name, &positions, &triangles);
    let stl_binary = export_mesh_stl_binary(&part.name, &positions, &triangles);
    let aetherb_binary = encode_brep_solid_binary(brep, solid)
        .map_err(|e| format!("binary .aetherb encode failed: {e}"))?;

    Ok(HeadlessPipelineOutput {
        part_name: part.name,
        volume,
        is_closed_manifold: rebuild.manifold_report.is_closed_manifold,
        euler_characteristic: rebuild.manifold_report.euler_characteristic,
        fea_result,
        additive_plan,
        additive_gcode,
        step_ap242,
        threemf_zip,
        stl_binary,
        aetherb_binary,
    })
}

#[cfg(test)]
mod tests {
    use kernel_sketch::{FeatureOp, ParamExpr};

    use super::*;

    #[test]
    fn headless_batch_pipeline_rebuilds_aether_runs_fea_slices_and_exports_all_formats() {
        let mut part = ParametricPart::new("bracket_batch");
        part.set_param("w", 8.0);
        part.set_param("h", 4.0);
        part.set_param("d", 3.0);
        part.push_feature(
            "body",
            FeatureOp::ExtrudeRect {
                origin: [ParamExpr::Const(0.0), ParamExpr::Const(0.0), ParamExpr::Const(0.0)],
                width: ParamExpr::Param("w".into()),
                height: ParamExpr::Param("h".into()),
                depth: ParamExpr::Param("d".into()),
                draft_deg: ParamExpr::Const(0.0),
            },
        );
        let aether_txt = part.to_aether_text();

        let out = run_headless_cad_pipeline(&aether_txt, &HeadlessPipelineConfig::default())
            .expect("headless pipeline succeeds");
        assert_eq!(out.part_name, "bracket_batch");
        assert!(out.is_closed_manifold && out.euler_characteristic == 2);
        assert!((out.volume - 96.0).abs() < 1e-6);

        let fea = out.fea_result.expect("FEA completed");
        assert!(fea.converged && fea.max_displacement > 0.0 && fea.max_von_mises > 0.0);
        assert!(out.additive_plan.layers.len() == 6);
        assert!(out.additive_gcode.contains(";LAYER:0"));
        assert!(out.step_ap242.contains("MANIFOLD_SOLID_BREP"));
        assert_eq!(&out.threemf_zip[0..4], b"PK\x03\x04");
        assert!(!out.stl_binary.is_empty());
        assert_eq!(&out.aetherb_binary[0..4], b"AETH");
    }
}
