use kernel_io::{export_brep_solid_step, export_mesh_3mf_zip, export_mesh_stl_binary};
use kernel_sketch::ParametricPart;

use crate::binary_io::encode_brep_solid_binary;

/// Configuration for the deterministic headless **CAD → Multi-Format Export** batch pipeline.
#[derive(Debug, Clone, Default)]
pub struct HeadlessPipelineConfig {}

/// Complete artifacts and engineering telemetry returned by [`run_headless_cad_pipeline`].
#[derive(Debug, Clone)]
pub struct HeadlessPipelineOutput {
    pub part_name: String,
    pub volume: f64,
    pub is_closed_manifold: bool,
    pub euler_characteristic: isize,
    pub step_ap242: String,
    pub threemf_zip: Vec<u8>,
    pub stl_binary: Vec<u8>,
    pub aetherb_binary: Vec<u8>,
}

/// Executes an end-to-end headless pure-Rust CAD pipeline directly from `.aether`
/// parametric feature-graph text:
/// 1. Parses & rebuilds the parametric `BRep` solid (with TNP lineage & Euler validation),
/// 2. Exports STEP AP242, OPC PKZIP `.3mf`, binary `.stl`, and CRC32-verified `.aetherb` payloads.
pub fn run_headless_cad_pipeline(
    aether_source: &str,
    _cfg: &HeadlessPipelineConfig,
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
    fn headless_batch_pipeline_rebuilds_aether_and_exports_all_formats() {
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
        assert!(out.step_ap242.contains("MANIFOLD_SOLID_BREP"));
        assert_eq!(&out.threemf_zip[0..4], b"PK\x03\x04");
        assert!(!out.stl_binary.is_empty());
        assert_eq!(&out.aetherb_binary[0..4], b"AETH");
    }
}
