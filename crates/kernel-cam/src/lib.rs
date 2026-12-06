//! Pure-Rust 2.5D & 3-Axis CNC CAM Toolpath Planning, Gouge Verification & RS-274 G-Code Engine
//! for Aether Kernel (Edition 2024, `#![forbid(unsafe_code)]`, zero external deps):
//! - Cutting tools: `FlatEndMill`, `BallEndMill`, `BullNoseMill` with exact analytic Drop-Cutter heights
//! - 2.5D concentric offset pocket clearing with island avoidance & profile contouring
//! - 3-axis scallop-height-controlled parallel surface finishing over `BRep` and `TrimmedSolid`
//! - Independent BVH-accelerated gouge verification (`verify_toolpath_gouge_free`)
//! - Modal RS-274 / ISO 6983 G-code emission (`export_toolpath_gcode`)

pub mod gcode;
pub mod pocket;
pub mod surface_cam;
pub mod tool;

pub use gcode::export_toolpath_gcode;
pub use pocket::{
    MoveKind, Toolpath, ToolpathMove, generate_25d_pocket_toolpath, generate_25d_profile_contour,
    offset_polygon_2d, point_in_polygon_2d, polygon_signed_area_2d,
};
pub use surface_cam::{
    GougeCheckReport, generate_3axis_finishing_brep, generate_3axis_finishing_trimmed,
    generate_3axis_parallel_finishing, verify_toolpath_gouge_free,
};
pub use tool::{CamConfig, ToolGeometry, stepover_for_scallop_height};

#[cfg(test)]
mod tests {
    use kernel_brep::{FeatureId, TrimmedBRep, create_trimmed_sphere, tessellate_trimmed_solid};
    use kernel_math::{DVec2, DVec3};

    use super::*;

    #[test]
    fn pocket_clearing_25d_avoids_island_and_emits_valid_gcode() {
        let pocket = vec![
            DVec2::new(0.0, 0.0),
            DVec2::new(40.0, 0.0),
            DVec2::new(40.0, 30.0),
            DVec2::new(0.0, 30.0),
        ];
        let island = vec![
            DVec2::new(16.0, 11.0),
            DVec2::new(24.0, 11.0),
            DVec2::new(24.0, 19.0),
            DVec2::new(16.0, 19.0),
        ];
        let tool = ToolGeometry::FlatEndMill {
            radius: 2.0,
            flute_length: 12.0,
        };
        let cfg = CamConfig {
            stepdown: 2.5,
            stepover: 3.0,
            ..CamConfig::default()
        };
        let tp = generate_25d_pocket_toolpath(
            "housing_pocket",
            &pocket,
            std::slice::from_ref(&island),
            0.0,
            -5.0,
            tool,
            cfg,
        );
        assert!(tp.total_cut_length > 200.0);
        assert!(tp.estimated_time_min > 0.0);

        // Verify NO cutting move penetrates inside the island!
        for m in &tp.moves {
            if m.kind == MoveKind::LinearCut {
                let xy = DVec2::new(m.target.x, m.target.y);
                assert!(
                    !point_in_polygon_2d(xy, &island),
                    "Pocket cut move invaded island at {:?}",
                    m.target
                );
            }
        }

        let gcode = export_toolpath_gcode(&tp, cfg);
        assert!(gcode.starts_with('%') && gcode.contains("G90 G21 G17"));
        assert!(gcode.contains("M03 S12000") && gcode.contains("G01") && gcode.contains("M30"));
    }

    #[test]
    fn three_axis_ball_mill_finishing_on_curved_dome_hits_exact_crown_and_is_gouge_free() {
        // Hemisphere-topped sphere of radius 4.0 centered at (0, 0, 0)
        let mut tbrep = TrimmedBRep::new();
        let sph = create_trimmed_sphere(&mut tbrep, DVec3::ZERO, 4.0, FeatureId(1));
        let mesh = tessellate_trimmed_solid(&tbrep, &sph, 24, 16);

        let tool = ToolGeometry::BallEndMill {
            radius: 1.0,
            flute_length: 10.0,
        };
        let cfg = CamConfig {
            safe_z: 10.0,
            stepover: 1.2,
            ..CamConfig::default()
        };

        // Exact scallop height stepover check: R=1, h=0.05 -> 2*sqrt(0.1 - 0.0025) = 0.6245
        let so = stepover_for_scallop_height(1.0, 0.05);
        assert!((so - 2.0 * (0.1_f64 - 0.0025).sqrt()).abs() < 1e-12);

        let tp = generate_3axis_finishing_trimmed(
            "dome_finish",
            &tbrep,
            &sph,
            24,
            16,
            tool,
            0.0,
            0.12,
            0.5,
            cfg,
        );
        assert!(tp.total_cut_length > 40.0);

        // Crown height of cutting moves must reach ~4.0 (top of sphere radius 4.0!)
        let max_cut_z = tp
            .moves
            .iter()
            .filter(|m| m.kind == MoveKind::LinearCut)
            .map(|m| m.target.z)
            .fold(f64::NEG_INFINITY, f64::max);
        assert!(
            (max_cut_z - 4.0).abs() < 0.08,
            "3-axis ball-mill crown Z expected ~4.0, got {max_cut_z:.4}"
        );

        // Independent BVH gouge verification MUST certify zero gouges!
        let gouge = verify_toolpath_gouge_free(&mesh.positions, &mesh.triangles, &tp, 0.05);
        assert!(
            gouge.is_gouge_free && gouge.sample_count > 100,
            "3-axis toolpath failed gouge check: {gouge:?}"
        );
    }
}
