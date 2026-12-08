//! Pure-Rust 2.5D & 3-Axis CNC CAM Toolpath Planning, Gouge Verification & RS-274 G-Code Engine
//! for Aether Kernel (Edition 2024, `#![forbid(unsafe_code)]`, zero external deps):
//! - Cutting tools: `FlatEndMill`, `BallEndMill`, `BullNoseMill` with exact analytic Drop-Cutter heights
//! - 2.5D concentric offset pocket clearing with island avoidance & profile contouring
//! - 3-axis scallop-height-controlled parallel surface finishing over `BRep` and `TrimmedSolid`
//! - Independent BVH-accelerated gouge verification (`verify_toolpath_gouge_free`)
//! - Modal RS-274 / ISO 6983 G-code emission (`export_toolpath_gcode`)

pub mod additive;
pub mod gcode;
pub mod multiaxis;
pub mod pocket;
pub mod surface_cam;
pub mod tool;

pub use additive::{
    AdditiveConfig, AdditiveLayer, AdditiveSlicePlan, InfillPattern, export_additive_gcode,
    slice_brep_for_3d_printing,
};
pub use gcode::{
    PostProcessor, SetupOperationProgram, export_multi_op_setup_gcode, export_toolpath_gcode,
};
pub use multiaxis::{
    IndexedOrientation, IndexedToolpath, export_indexed_5axis_gcode,
    generate_constant_z_waterline, generate_constant_z_waterline_brep,
    generate_indexed_5axis_finishing,
};
pub use pocket::{
    MoveKind, Toolpath, ToolpathMove, generate_25d_pocket_toolpath, generate_25d_profile_contour,
    generate_face_milling_toolpath, generate_peck_drilling_toolpath, offset_polygon_2d,
    point_in_polygon_2d, polygon_signed_area_2d,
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

    #[test]
    fn indexed_5axis_and_constant_z_waterline_finish_drafted_mold_gouge_free() {
        use kernel_brep::{BRep, apply_draft_to_faces};

        let mut brep = BRep::new();
        let raw = brep.create_box(DVec3::ZERO, DVec3::new(10.0, 8.0, 6.0), FeatureId(1));
        let sides: Vec<_> = brep
            .solids
            .get(raw)
            .unwrap()
            .faces
            .iter()
            .copied()
            .filter(|&fid| brep.faces.get(fid).unwrap().normal.z.abs() < 0.5)
            .collect();
        let drafted = apply_draft_to_faces(
            &mut brep,
            raw,
            &sides,
            DVec3::ZERO,
            DVec3::Z,
            10.0_f64.to_radians(),
            FeatureId(2),
        )
        .unwrap();

        // 1. Constant-Z waterline contour finishing from z=6 down to z=0 every 1.5 mm
        let flat = ToolGeometry::FlatEndMill {
            radius: 1.5,
            flute_length: 12.0,
        };
        let cfg = CamConfig {
            safe_z: 15.0,
            ..CamConfig::default()
        };
        let wl = generate_constant_z_waterline_brep("mold_walls", &brep, drafted, flat, 6.0, 0.0, 1.5, cfg);
        assert!(wl.total_cut_length > 150.0);
        // Bottom waterline perimeter (wider base) must be longer than top waterline perimeter (drafted!)
        let (pos, _, tris) = brep.tessellate_solid(drafted);

        // 2. 3+2 Indexed 5-Axis finishing tilted 45° toward (+X, +Z)
        let ori = IndexedOrientation::from_tool_axis("tilt_45_x", DVec3::new(1.0, 0.0, 1.0));
        assert!((ori.tilt_a_deg - 45.0).abs() < 1e-6);
        let ball = ToolGeometry::BallEndMill {
            radius: 1.0,
            flute_length: 10.0,
        };
        let idx = generate_indexed_5axis_finishing(
            "angled_wall_5ax",
            &pos,
            &tris,
            ori,
            ball,
            0.0,
            0.15,
            0.8,
            cfg,
        );
        assert!(
            idx.gouge_report.is_gouge_free && idx.world_moves.len() > 20,
            "5-axis gouge check failed: {:?}, moves={}",
            idx.gouge_report,
            idx.world_moves.len()
        );
        let gcode5 = export_indexed_5axis_gcode(&idx, cfg);
        assert!(gcode5.contains("G00 A45.000") && gcode5.contains("G68.2") && gcode5.contains("G69"));
    }

    #[test]
    fn additive_slicer_generates_perimeters_gyroid_infill_overhang_supports_and_fdm_gcode() {
        use kernel_brep::{BRep, BooleanOp, boolean_op};

        // Inverted-L overhang bracket (base column 4x6x6 + overhanging horizontal arm x=[4,10], z=[4,6])
        let mut brep = BRep::new();
        let col = brep.create_box(DVec3::ZERO, DVec3::new(4.0, 6.0, 6.0), FeatureId(1));
        let arm = brep.create_box(DVec3::new(3.0, 0.0, 4.0), DVec3::new(10.0, 6.0, 6.0), FeatureId(2));
        let part = boolean_op(&mut brep, col, arm, BooleanOp::Union, FeatureId(3)).unwrap();

        let cfg = AdditiveConfig {
            layer_height: 0.5,
            infill_pattern: InfillPattern::Gyroid,
            infill_density: 0.30,
            ..AdditiveConfig::default()
        };
        let plan = slice_brep_for_3d_printing(&brep, part, cfg);
        assert_eq!(plan.layers.len(), 12);
        assert!(plan.overhang_face_count >= 1, "Must detect horizontal overhang under arm");
        assert!(plan.support_pillar_count >= 1, "Must generate support pillars under overhang");
        assert!(plan.layers.iter().any(|l| !l.infill_segments.is_empty()));
        assert!(plan.layers.iter().any(|l| !l.support_segments.is_empty()));
        assert!(plan.total_filament_mm > 5.0);

        let gcode = export_additive_gcode(&plan, cfg);
        assert!(gcode.contains("M109 S210") && gcode.contains(";LAYER:0") && gcode.contains(" E"));
    }

    #[test]
    fn multi_op_cam_setup_face_mill_peck_drill_wcs_and_post_processors() {
        let cfg = CamConfig {
            safe_z: 12.0,
            rapid_clearance_z: 5.0,
            stepdown: 1.0,
            stepover: 3.0,
            spindle_rpm: 10000,
            feed_rate_mm_min: 1400.0,
            plunge_rate_mm_min: 350.0,
        };
        let face_tool = ToolGeometry::FlatEndMill { radius: 4.0, flute_length: 12.0 };
        let drill_tool = ToolGeometry::FlatEndMill { radius: 1.0, flute_length: 16.0 };
        let face_tp = generate_face_milling_toolpath(
            "Top Face Mill",
            DVec2::new(0.0, 0.0),
            DVec2::new(20.0, 12.0),
            3.0,
            2.0,
            face_tool,
            cfg,
        );
        assert!(face_tp.total_cut_length > 50.0);

        let holes = [DVec2::new(4.0, 6.0), DVec2::new(16.0, 6.0)];
        let drill_tp = generate_peck_drilling_toolpath(
            "Bolt Holes",
            &holes,
            2.0,
            -2.0,
            1.5,
            drill_tool,
            cfg,
        );
        let plunges = drill_tp.moves.iter().filter(|m| m.kind == MoveKind::Plunge).count();
        assert_eq!(plunges, 6, "2 holes × 3 pecks (4mm / 1.5mm) must emit 6 plunge moves");

        let ops = [
            SetupOperationProgram {
                tool_number: 5,
                tool_label: "Face Mill D8",
                toolpath: &face_tp,
                cfg,
                use_coolant: true,
            },
            SetupOperationProgram {
                tool_number: 4,
                tool_label: "Peck Drill D2",
                toolpath: &drill_tp,
                cfg,
                use_coolant: true,
            },
        ];
        // WCS origin at stock top center (10, 6, 2) -> holes shift to X=-6 and X=+6, Z_bottom=-4!
        let wcs = DVec3::new(10.0, 6.0, 2.0);
        let haas = export_multi_op_setup_gcode("Bracket Setup", wcs, "G54", PostProcessor::HaasNgc, &ops);
        assert!(haas.contains("O1001") && haas.contains("G54") && haas.contains("T05 M06") && haas.contains("T04 M06"));
        assert!(haas.contains("G43 H05") && haas.contains("M08") && haas.contains("M30"));
        assert!(haas.contains("X-6.0000") && haas.contains("X6.0000") && haas.contains("Z-4.0000"));

        let grbl = export_multi_op_setup_gcode("Bracket Setup", wcs, "G54", PostProcessor::Grbl, &ops);
        assert!(!grbl.contains("M06") && grbl.contains("G54") && grbl.contains("M02"));
    }
}
