//! Checks of surfaces, sections, formulas and variants.

use eframe::egui::{self, Pos2, Rect, Vec2};
use kernel_math::DVec3;

use crate::app::state::{OutlinerTab, StudioApp};
use crate::document::state::StudioDoc;
use crate::objects::kind::BodyKind;
use crate::selection::gizmo_pick::GizmoKind;
use crate::ui::ribbon::tabs::RibbonTab;
use crate::ui::theme::{ThemePreset, apply_studio_preset, install_studio_fonts};

#[test]
fn engineering_viz_gpu_draft_curvature_legend_and_live_section_area() {
    let section = |doc: &StudioDoc, axis, at| {
        let s = crate::analysis::section::compute_live_section_data(
            doc,
            &mut Default::default(),
            axis,
            at,
            1.0,
        );
        (s.contour_segs, s.total_area)
    };

    let mut app = StudioApp::new_headless();
    assert!(app.exec_cmd(r#"{"op":"preset","preset":"empty"}"#, true));
    // Create 3 x 3 x 2 box centered at (0, 0, 1) -> Z in [0, 2], X in [-1.5, 1.5], Y in [-1.5, 1.5]
    assert!(app.exec_cmd(
        r#"{"op":"create_box","w":3.0,"d":3.0,"h":2.0,"x":0,"y":0,"z":0}"#,
        false
    ));
    let box_body = app.doc.bodies[0].clone();
    app.select_body(box_body.id, false);
    let vp_rect = Rect::from_min_size(Pos2::ZERO, Vec2::new(1440.0, 900.0));

    // 1. Live Section Cutaway Plane Contour & Exact Cross-Section Area
    let (z_segs, z_area) = section(&app.doc, 3, 1.0);
    assert!(
        !z_segs.is_empty(),
        "Z=1.0 section cut must emit closed contour segments"
    );
    assert!(
        (z_area - 9.0).abs() < 1e-4,
        "3x3 box sliced at Z=1.0 must have exact area 9.0, got {z_area}"
    );
    let (x_segs, x_area) = section(&app.doc, 1, 0.0);
    assert!(!x_segs.is_empty());
    assert!(
        (x_area - 6.0).abs() < 1e-4,
        "3x2 YZ cross-section at X=0.0 must have exact area 6.0, got {x_area}"
    );
    app.section_axis = 3;
    app.section_pos = 1.0;
    let sec_frame = app.build_viewport_frame(vp_rect);
    assert!((app.live_section_area - 9.0).abs() < 1e-4);
    assert!(!sec_frame.dyn_lines.is_empty());
    app.section_axis = 0;

    // 2. Curvature & GPU Mold Draft Analysis (shader_mode = 3 & 11) + Floating Engineering Legends
    app.run_action("sh_3");
    assert_eq!(app.shader_mode, 3);
    let curv_legend = app
        .eng
        .active_contour_legend(app.shader_mode)
        .expect("curvature legend");
    assert!(!curv_legend.is_draft && curv_legend.max_val > 0.0);

    app.run_action("sh_11");
    assert_eq!(app.shader_mode, 11);
    let draft_legend = app
        .eng
        .active_contour_legend(app.shader_mode)
        .expect("draft legend");
    assert!(draft_legend.is_draft);

    let ctx = egui::Context::default();
    install_studio_fonts(&ctx);
    apply_studio_preset(&ctx, ThemePreset::DarkSlate);
    let input = egui::RawInput {
        screen_rect: Some(vp_rect),
        ..Default::default()
    };
    let mut out = ctx.run_ui(input, |ui| {
        let c = ui.ctx().clone();
        app.show_viewport_status_bar(&c);
        app.show_engineering_contour_legend(&c);
        app.show_inspector(&c);
    });
    assert!(!out.shapes.is_empty());
    out.textures_delta.clear();
}

#[test]
fn class_a_surfacing_continuity_analyzer_cross_body_match_fairing_isophotes_and_xnurbs_upgrade() {
    use crate::analysis::seams::SeamCombMetric;
    use crate::app::workbench::ActiveWorkbench;
    use crate::io::project::encode_project;
    use crate::objects::kind::BodyKind;
    use kernel_class_a::Continuity;

    let mut app = StudioApp::new_headless();
    assert!(app.exec_cmd(r#"{"op":"preset","preset":"empty"}"#, true));

    // 1. Live Class-A G0-G3 Seam Continuity Analyzer + Variational Fairing + Degree Elevation
    assert!(app.exec_cmd(
        r#"{"op":"create_class_a","crown_a":0.35,"crown_b":-0.65,"continuity":"RAW","fair":false}"#,
        false
    ));
    let ca_id = app.doc.bodies.last().unwrap().id;
    app.selected_ids = vec![ca_id];

    let raw_msg = app
        .eng
        .class_a
        .analyze_selection(&app.doc, &app.selected_ids)
        .expect("RAW seam check");
    assert_eq!(app.eng.class_a.seam_reports.len(), 1);
    assert!(
        !app.eng.class_a.seam_reports[0]
            .report
            .meets_engineering_grade(Continuity::G2),
        "Unaligned RAW pair must fail G2 check: {raw_msg}"
    );

    // Align to G3 -> must achieve G3 PASS across all 36 stations!
    assert!(app.exec_cmd(
            &format!(r#"{{"op":"align_class_a","id":{ca_id},"continuity":"G3","mode":"asymmetric","fair":true}}"#),
            false
        ));
    let g3_msg = app
        .eng
        .class_a
        .analyze_selection(&app.doc, &app.selected_ids)
        .expect("G3 seam check");
    assert!(
        g3_msg.contains("G3 PASS"),
        "Expected G3 PASS after alignment, got {g3_msg}"
    );
    assert!(
        app.eng.class_a.seam_reports[0]
            .report
            .meets_engineering_grade(Continuity::G3)
    );

    // Elevate to Deg 7x7, run Thin-Plate Variational Fairing locking G2 boundaries (3 rows)
    assert!(app.exec_cmd(
        &format!(r#"{{"op":"elevate_class_a","id":{ca_id},"deg_u":7,"deg_v":7}}"#),
        false
    ));
    if let BodyKind::BezierGroup { patches, .. } =
        &app.doc.bodies.iter().find(|b| b.id == ca_id).unwrap().kind
    {
        assert_eq!((patches[0].deg_u(), patches[0].deg_v()), (7, 7));
    } else {
        panic!("Expected BezierGroup");
    }
    assert!(app.exec_cmd(
        &format!(r#"{{"op":"fair_class_a","id":{ca_id},"lock_rows":3}}"#),
        false
    ));
    assert!(
        app.doc.last_message.contains("Faired Class-A")
            && app.doc.last_message.contains("free CVs")
    );
    app.eng
        .class_a
        .analyze_selection(&app.doc, &app.selected_ids)
        .expect("post-fair seam check");
    assert!(
        app.eng.class_a.seam_reports[0]
            .report
            .meets_engineering_grade(Continuity::G2),
        "Locking 3 boundary rows during fairing must preserve G2 seam continuity"
    );

    // 2. NURBS -> Class-A Single-Span Promotion + Cross-Body Patch Matching (auto closest-edge detection!)
    assert!(app.exec_cmd(r#"{"op":"create_curve","kind":"spline","z":0.0}"#, false));
    let c1 = app.doc.bodies.last().unwrap().id;
    assert!(app.exec_cmd(r#"{"op":"create_curve","kind":"spline","z":2.2}"#, false));
    let c2 = app.doc.bodies.last().unwrap().id;
    assert!(app.exec_cmd(&format!(r#"{{"op":"loft","ids":[{c1},{c2}]}}"#), false));
    let loft_a = app.doc.bodies.last().unwrap().id;
    assert!(app.exec_cmd(
        &format!(r#"{{"op":"promote_to_class_a","id":{loft_a},"deg_u":5,"deg_v":5}}"#),
        false
    ));
    assert!(matches!(
        app.doc.bodies.iter().find(|b| b.id == loft_a).unwrap().kind,
        BodyKind::BezierGroup { .. }
    ));

    // Duplicate loft_a, translate it away in X to create a visible cross-body gap, then Match [B] -> [A] at G2!
    assert!(app.exec_cmd(&format!(r#"{{"op":"duplicate","ids":[{loft_a}]}}"#), false));
    let loft_b = app.doc.bodies.last().unwrap().id;
    assert!(app.exec_cmd(
        &format!(r#"{{"op":"translate","ids":[{loft_b}],"dx":5.2,"dy":0.0,"dz":0.4}}"#),
        false
    ));
    app.selected_ids = vec![loft_a, loft_b];
    app.eng
        .class_a
        .analyze_selection(&app.doc, &app.selected_ids)
        .expect("cross-body gap check");
    assert!(
        app.eng.class_a.seam_reports[0]
            .report
            .summary
            .max_position_gap
            > 0.2,
        "Offset patch pair must initially have a measurable gap"
    );
    app.eng.class_a.match_continuity = Continuity::G2;
    app.run_action("class_a_match");
    assert!(
        app.eng.class_a.seam_reports[0]
            .report
            .meets_engineering_grade(Continuity::G2),
        "Cross-body Match [B] -> [A] must achieve exact G2 continuity: {:?}",
        app.eng.class_a.seam_reports[0].report.summary
    );

    // 3. Live Multi-Sided xNURBS Continuity Upgrade (G0 -> G2), Ribbon Scaling & Biharmonic Center Optimization
    assert!(app.exec_cmd(
        r#"{"op":"xnurbs_patch","sides":5,"continuity":"G0","bubble":0.5,"tension":0.55}"#,
        false
    ));
    let xn_id = app.doc.bodies.last().unwrap().id;
    assert!(app.exec_cmd(
            &format!(r#"{{"op":"update_multisided","id":{xn_id},"bubble":0.7,"fullness":0.6,"continuity":"G2","tangent_scale":1.2,"optimize":true}}"#),
            false
        ));
    assert!(
        app.doc.last_message.contains("G2=5/5"),
        "msg={}",
        app.doc.last_message
    );

    // 4. GPU Isophote Shader (mode 12), Custom Zebra Freq/Angle, Curvature Legend, Iso-Grid & v4 Persistence
    app.run_action("sh_12");
    assert_eq!(app.shader_mode, 12);
    app.run_action("toggle_iso_grid");
    assert!(app.eng.class_a.show_iso_grid);
    app.eng.class_a.zebra_freq = 24.0;
    app.eng.class_a.zebra_angle_deg = 45.0;
    app.eng.class_a.curv_gain = 2.5;
    app.eng.class_a.isophote_freq = 18.0;
    app.eng.class_a.comb_metric = SeamCombMetric::TangentAngle;

    let vp_rect = Rect::from_min_size(Pos2::ZERO, Vec2::new(1440.0, 900.0));
    let frame = app.build_viewport_frame(vp_rect);
    assert_eq!(frame.shader_mode, 12);
    assert!((frame.zebra_freq - 24.0).abs() < 1e-5);
    assert!((frame.zebra_angle_deg - 45.0).abs() < 1e-5);
    assert!((frame.curv_gain - 2.5).abs() < 1e-5);
    assert!((frame.isophote_freq - 18.0).abs() < 1e-5);
    assert!(
        frame.dyn_lines.len() >= 2,
        "Must emit 3D seam continuity overlay + U/V iso-grid lines"
    );
    assert!(
        !frame.dyn_points.is_empty(),
        "Must emit worst-deviation station pin"
    );

    let k_leg = app.eng.active_contour_legend(3).expect("Gaussian K legend");
    assert!(k_leg.title.contains("Gaussian") && k_leg.badge.as_ref().unwrap().0.contains("2.50"));

    // Verify Class-A diagnostics persist cleanly across .aetherproj v4 save/load
    let v4_bytes = encode_project(&app.doc, &app.cam, &app.named_views, &app.eng);
    let mut reloaded = StudioApp::new_headless();
    reloaded
        .load_project_bytes("ClassAV4", &v4_bytes)
        .expect("reload v4");
    assert!((reloaded.eng.class_a.zebra_freq - 24.0).abs() < 1e-5);
    assert!((reloaded.eng.class_a.zebra_angle_deg - 45.0).abs() < 1e-5);
    assert!((reloaded.eng.class_a.curv_gain - 2.5).abs() < 1e-5);
    assert!((reloaded.eng.class_a.isophote_freq - 18.0).abs() < 1e-5);
    assert!(reloaded.eng.class_a.show_iso_grid);
    assert_eq!(
        reloaded.eng.class_a.comb_metric,
        SeamCombMetric::TangentAngle
    );

    // 5. Headless egui pass across Surface Ribbon, Cross-Body Match, BezierGroup, MultiSided & Inspect Cockpit
    let ctx = egui::Context::default();
    install_studio_fonts(&ctx);
    apply_studio_preset(&ctx, ThemePreset::DarkSlate);
    app.select_ribbon_tab(RibbonTab::Surface);
    for sel in [vec![loft_a, loft_b], vec![ca_id], vec![xn_id]] {
        app.selected_ids = sel;
        let input = egui::RawInput {
            screen_rect: Some(vp_rect),
            ..Default::default()
        };
        let mut out = ctx.run_ui(input, |ui| {
            let c = ui.ctx().clone();
            app.show_ribbon(&c);
            app.show_inspector(&c);
        });
        assert!(
            !out.shapes.is_empty(),
            "Class-A UI pass must emit shapes cleanly"
        );
        out.textures_delta.clear();
    }
    app.set_workbench(ActiveWorkbench::Inspect);
    let input = egui::RawInput {
        screen_rect: Some(vp_rect),
        ..Default::default()
    };
    let mut out = ctx.run_ui(input, |ui| {
        let c = ui.ctx().clone();
        app.show_inspector(&c);
    });
    assert!(
        !out.shapes.is_empty(),
        "Inspect cockpit with Class-A diagnostics must emit shapes cleanly"
    );
    out.textures_delta.clear();
}

#[test]
fn formulas_steps_and_design_table() {
    use crate::document::features::{FeatureRecipe, FeatureStatus, ParametricFeature};
    use crate::io::project::encode_project;
    use crate::parameters::variants::{BatchExportFormat, ConfigurationTableState};

    let mut app = StudioApp::new_headless();
    assert!(app.exec_cmd(r#"{"op":"preset","preset":"empty"}"#, true));

    // 1. Build a parametric Box driven by fx Formula Sheet variables (base_w=40, base_d=25, wall_t=2.0)
    assert!(app.exec_cmd(
        r#"{"op":"create_box","w":6.0,"d":4.0,"h":3.0,"x":0,"y":0,"z":0}"#,
        false
    ));
    let box_id = app.doc.bodies.last().unwrap().id;
    app.doc.features[0]
        .bindings
        .insert("w".into(), "base_w * 0.15".into());
    app.doc.features[0]
        .bindings
        .insert("d".into(), "base_d * 0.16".into());
    app.doc.features[0]
        .bindings
        .insert("h".into(), "wall_t * 1.5".into());

    assert!(app.exec_cmd(
        &format!(r#"{{"op":"translate","ids":[{box_id}],"dx":10,"dy":0,"dz":0}}"#),
        false
    ));
    assert!(app.exec_cmd(
        &format!(r#"{{"op":"scale","ids":[{box_id}],"sx":1,"sy":1,"sz":0.5}}"#),
        false
    ));
    let size = |a: &StudioApp| a.doc.bodies[0].cache.aabb_max - a.doc.bodies[0].cache.aabb_min;
    let near = |a: DVec3, x: f64, y: f64, z: f64| (a - DVec3::new(x, y, z)).length() < 1e-9;
    assert_eq!(app.rebuild_parametric_features(), (3, 0));
    assert!(near(size(&app), 6.0, 4.0, 1.5), "{:?}", size(&app));

    // 2. A changed formula or number runs all later steps again
    let set = |a: &mut StudioApp, name: &str, expr: &str| {
        a.eng
            .formulas
            .rows
            .iter_mut()
            .find(|r| r.name == name)
            .unwrap()
            .expr = expr.into();
        a.eng.formulas.recompute();
    };
    set(&mut app, "base_w", "60");
    assert_eq!(app.rebuild_parametric_features(), (3, 0));
    assert!(near(size(&app), 9.0, 4.0, 1.5), "{:?}", size(&app));
    set(&mut app, "base_w", "40");
    app.doc.features[2].recipe.set_number("sz", 2.0);
    assert_eq!(app.rebuild_parametric_features(), (3, 0));
    assert!(near(size(&app), 6.0, 4.0, 6.0), "{:?}", size(&app));

    // Steps are switched off and on, rolled back, and do not take others down with them.
    let last = app.doc.features[2].id;
    app.doc
        .toggle_suppress_feature(last, &app.eng.formulas)
        .unwrap();
    assert_eq!(app.doc.features[2].status, FeatureStatus::Suppressed);
    assert!(near(size(&app), 6.0, 4.0, 3.0));
    app.run_action("undo");
    assert!(!app.doc.features[2].suppressed && near(size(&app), 6.0, 4.0, 6.0));
    assert_eq!(
        app.doc.set_rollback_limit(Some(1), &app.eng.formulas),
        (1, 0)
    );
    assert_eq!(app.doc.features[1].status, FeatureStatus::RolledBack);
    assert!(app.doc.bodies[0].cache.aabb_max.x < 4.0);
    assert_eq!(app.doc.set_rollback_limit(None, &app.eng.formulas), (3, 0));
    let mut broken = ParametricFeature::new(FeatureRecipe::Command(
        r#"{"op":"offset_curve","id":999,"distance":1}"#.into(),
    ));
    broken.id = 999;
    app.doc.features.push(broken);
    assert_eq!(app.rebuild_parametric_features(), (3, 1));
    assert!(app.doc.features[3].status.is_error() && near(size(&app), 6.0, 4.0, 6.0));
    assert_eq!(app.doc.delete_feature(999, &app.eng.formulas), Some((3, 0)));

    // 3. Multi-Variant Design Configurations / Part Family Table (Compact / Default / Heavy-Duty + Suppression)
    let gen_msg = app
        .eng
        .configs
        .generate_three_size_family(&app.eng.formulas);
    assert!(gen_msg.contains("Generated"), "msg={gen_msg}");
    assert_eq!(app.eng.configs.configs.len(), 3);

    // The last step is off in one of them
    let last_step = app.doc.features[2].id;
    let compact_id = app
        .eng
        .configs
        .configs
        .iter()
        .find(|c| c.name == "Compact")
        .unwrap()
        .id;
    let default_id = app
        .eng
        .configs
        .configs
        .iter()
        .find(|c| c.name == "Default")
        .unwrap()
        .id;
    let heavy_id = app
        .eng
        .configs
        .configs
        .iter()
        .find(|c| c.name == "Heavy-Duty")
        .unwrap()
        .id;
    app.eng
        .configs
        .configs
        .iter_mut()
        .find(|c| c.id == compact_id)
        .unwrap()
        .suppressed_features
        .insert(last_step, true);

    app.evaluate_all_configurations();
    let c_compact = app
        .eng
        .configs
        .configs
        .iter()
        .find(|c| c.id == compact_id)
        .unwrap();
    let c_default = app
        .eng
        .configs
        .configs
        .iter()
        .find(|c| c.id == default_id)
        .unwrap();
    let c_heavy = app
        .eng
        .configs
        .configs
        .iter()
        .find(|c| c.id == heavy_id)
        .unwrap();
    assert_eq!(c_compact.cached_errors, 0);
    assert_eq!(c_default.cached_errors, 0);
    assert_eq!(c_heavy.cached_errors, 0);
    assert!(
        c_heavy.cached_mass_g.unwrap() > c_default.cached_mass_g.unwrap(),
        "Heavy-Duty ({:?}g) must outweigh Default ({:?}g)",
        c_heavy.cached_mass_g,
        c_default.cached_mass_g
    );

    // Switching to Heavy-Duty activates its part number and rebuilds cleanly
    app.activate_configuration(heavy_id);
    assert_eq!(app.eng.configs.active_id, heavy_id);
    assert_eq!(
        app.eng.configs.active_config().unwrap().part_number,
        "AETH-100-HD"
    );

    // 4. Design Table CSV Export & Roundtrip Import
    let csv = app
        .eng
        .configs
        .export_csv(&app.eng.formulas, &app.doc.features);
    assert!(csv.contains("$base_w") && csv.contains("Heavy-Duty") && csv.contains("AETH-100-SM"));
    let mut fresh_cfg = ConfigurationTableState::default();
    fresh_cfg.capture_baseline_formulas(&app.eng.formulas);
    let imported = fresh_cfg.import_csv(&csv).expect("CSV import");
    assert_eq!(imported, 3);
    let imp_compact = fresh_cfg
        .configs
        .iter()
        .find(|c| c.name == "Compact")
        .unwrap();
    assert_eq!(imp_compact.suppressed_features.get(&last_step), Some(&true));

    // 5. Batch Export All Configurations (STEP AP242 & Binary STL)
    let batch_dir = std::env::temp_dir().join("aether_m13_batch_configs_test");
    let _ = std::fs::remove_dir_all(&batch_dir);
    let (n_step, step_files) = app
        .eng
        .configs
        .batch_export_to_dir(
            &batch_dir,
            BatchExportFormat::StepAp242,
            &mut app.doc,
            &mut app.eng.formulas,
        )
        .expect("batch STEP export");
    assert_eq!(n_step, 3, "Expected 3 STEP files: {step_files:?}");
    let (n_stl, stl_files) = app
        .eng
        .configs
        .batch_export_to_dir(
            &batch_dir,
            BatchExportFormat::BinaryStl,
            &mut app.doc,
            &mut app.eng.formulas,
        )
        .expect("batch STL export");
    assert_eq!(n_stl, 3, "Expected 3 STL files: {stl_files:?}");
    assert_eq!(
        app.eng.configs.active_id, heavy_id,
        "Batch export must restore active config"
    );
    let _ = std::fs::remove_dir_all(&batch_dir);

    // 6. .aetherproj round trip keeps the steps and the Configurations Table
    let bytes = encode_project(&app.doc, &app.cam, &app.named_views, &app.eng);
    let mut reloaded = StudioApp::new_headless();
    reloaded
        .load_project_bytes("Configs", &bytes)
        .expect("decode with the configurations");
    assert_eq!(reloaded.eng.configs.configs.len(), 3);
    assert_eq!(reloaded.eng.configs.active_id, heavy_id);
    assert_eq!(
        reloaded.doc.features[0].bindings,
        app.doc.features[0].bindings
    );
    set(&mut reloaded, "base_d", "50");
    assert_eq!(reloaded.rebuild_parametric_features(), (3, 0));
    assert!((size(&reloaded).y - 8.0).abs() < 1e-9);

    // 7. Headless egui pass across Design Table window, Browser Features Config switcher, Feature Editor
    app.ol_tab = OutlinerTab::Features;
    app.editing_feature_id = Some(app.doc.features[1].id);
    app.eng.configs.open = true;
    let ctx = egui::Context::default();
    install_studio_fonts(&ctx);
    for preset in [ThemePreset::DarkSlate, ThemePreset::DaylightStudio] {
        app.set_theme_preset(preset);
        apply_studio_preset(&ctx, preset);
        let input = egui::RawInput {
            screen_rect: Some(Rect::from_min_size(Pos2::ZERO, Vec2::new(1440.0, 900.0))),
            ..Default::default()
        };
        let mut out = ctx.run_ui(input, |ui| {
            let c = ui.ctx().clone();
            app.show_ribbon(&c);
            app.show_outliner(&c);
            app.show_inspector(&c);
            app.show_engineering_windows(&c);
        });
        assert!(
            !out.shapes.is_empty(),
            "Milestone 13 UI pass ({preset:?}) must emit shapes cleanly"
        );
        out.textures_delta.clear();
    }
}

#[test]
fn milestone_18_pbr_materials_draggable_section_caps_and_real_world_step() {
    use crate::analysis::section::compute_live_section_data;
    use crate::document::material::PbrMaterialPreset;
    use crate::io::project::encode_project;

    let mut app = StudioApp::new_headless();
    assert!(app.exec_cmd(r#"{"op":"preset","preset":"empty"}"#, false));
    assert!(app.exec_cmd(
        r#"{"op":"create_box","w":4.0,"d":4.0,"h":4.0,"x":0,"y":0,"z":0}"#,
        false
    ));
    let box_id = app.doc.bodies.last().unwrap().id;
    assert!(app.exec_cmd(
        r#"{"op":"create_box","w":2.0,"d":2.0,"h":2.0,"x":6,"y":0,"z":0}"#,
        false
    ));
    let glass_id = app.doc.bodies.last().unwrap().id;

    // 1. Per-Body PBR Material Library + Command Palette + Viewport Draw Params + .aetherproj v4 Round-Trip
    assert!(app.exec_cmd(
        &format!(r#"{{"op":"set_material","id":{box_id},"material":"polished_brass"}}"#),
        false,
    ));
    app.select_body(glass_id, false);
    app.run_action("mat_clear_glass");
    assert_eq!(
        app.doc
            .bodies
            .iter()
            .find(|b| b.id == box_id)
            .unwrap()
            .material,
        PbrMaterialPreset::PolishedBrass
    );
    assert_eq!(
        app.doc
            .bodies
            .iter()
            .find(|b| b.id == glass_id)
            .unwrap()
            .material,
        PbrMaterialPreset::ClearGlass
    );

    let test_rect = Rect::from_min_size(Pos2::ZERO, Vec2::new(1280.0, 720.0));
    let frame_pbr = app.build_viewport_frame(test_rect);
    let cmd_brass = frame_pbr.bodies.iter().find(|b| b.id == box_id).unwrap();
    let cmd_glass = frame_pbr.bodies.iter().find(|b| b.id == glass_id).unwrap();
    assert!(
        cmd_brass.pbr_params[0] > 0.90,
        "Polished Brass must have metallic > 0.90"
    );
    assert!(
        cmd_glass.alpha < 0.50,
        "Optical Glass must route to translucent alpha blend pass"
    );

    let proj_bytes = encode_project(&app.doc, &app.cam, &app.named_views, &app.eng);
    let mut reloaded = StudioApp::new_headless();
    reloaded
        .load_project_bytes("pbr_test", &proj_bytes)
        .expect("reload v4 project with PBR materials");
    assert_eq!(
        reloaded
            .doc
            .bodies
            .iter()
            .find(|b| b.id == box_id)
            .unwrap()
            .material,
        PbrMaterialPreset::PolishedBrass
    );
    assert_eq!(
        reloaded
            .doc
            .bodies
            .iter()
            .find(|b| b.id == glass_id)
            .unwrap()
            .material,
        PbrMaterialPreset::ClearGlass
    );

    // 2. Cross-section caps, open where the object is hollow + Draggable Section Plane Handle
    assert!(app.exec_cmd(r#"{"op":"preset","preset":"empty"}"#, false));
    assert!(app.exec_cmd(
        r#"{"op":"create_box","w":4.0,"d":4.0,"h":4.0,"x":0,"y":0,"z":0}"#,
        false
    ));
    // A smaller box that is turned inside out makes it hollow.
    assert!(app.exec_cmd(
        r#"{"op":"create_box","w":3.0,"d":3.0,"h":3.0,"x":0,"y":0,"z":0.5}"#,
        false
    ));
    let inner = app.doc.bodies.pop().unwrap().kind;
    let (BodyKind::Surfaces { faces }, BodyKind::Surfaces { faces: inner }) =
        (&mut app.doc.bodies[0].kind, inner)
    else {
        panic!("boxes are surfaces")
    };
    faces.extend(inner.iter().map(|f| f.reversed()));
    app.doc.bodies[0].cache = crate::objects::display::build_display_cache(&app.doc.bodies[0].kind);

    let sec = compute_live_section_data(&app.doc, &mut Default::default(), 3, 2.0, 1.0);
    assert!(
        !sec.contour_segs.is_empty(),
        "Section must produce contour segments"
    );
    assert!(
        !sec.cap_tris.is_empty(),
        "Section must triangulate solid cross-section caps"
    );
    assert!(
        !sec.hatch_segs.is_empty(),
        "Section must emit 45° ANSI hatch segments"
    );
    let cap_tri_area: f64 = sec
        .cap_tris
        .iter()
        .map(|t| {
            0.5 * (t.positions[1] - t.positions[0])
                .cross(t.positions[2] - t.positions[0])
                .length()
        })
        .sum();
    assert!(
        (cap_tri_area - 7.0).abs() < 0.25,
        "Shelled hollow cross-section cap area must equal ring area 4² - 3² = 7.0 (hole preserved!), got {cap_tri_area:.3}"
    );

    app.section_axis = 3;
    app.section_pos = 2.0;
    app.section_sign = 1.0;
    let sec_handles = app.active_gizmo_handles();
    let sec_h = sec_handles
        .iter()
        .find(|h| matches!(h.kind, GizmoKind::SectionPlane { axis: 3, .. }))
        .expect("Active section cutaway must expose draggable GizmoKind::SectionPlane handle")
        .clone();
    // Single-clicking the Section Plane handle flips cutaway direction cleanly
    app.start_modal_from_gizmo_handle(&sec_h);
    assert_eq!(app.section_sign, -1.0);
    let frame_sec = app.build_viewport_frame(test_rect);
    assert!(
        !frame_sec.dyn_color_tris.is_empty(),
        "ViewportFrame must contain solid cross-section cap triangles"
    );

    // 3. Real-World STEP AP242 Import in StudioDoc (Inch 2-Cap Curved Cylinder + Multi-Instance Assembly)
    let inch_cyl_step = r#"ISO-10303-21;
HEADER;
FILE_DESCRIPTION(('Inch curved cylinder'),'2;1');
FILE_NAME('bushing.step','2026-12-20',(''),(''),'','','');
FILE_SCHEMA(('AP242_MANAGED_MODEL_BASED_3D_ENGINEERING_MIM_LF'));
ENDSEC;
DATA;
#1 = ( LENGTH_UNIT() NAMED_UNIT(*) SI_UNIT(.MILLI.,.METRE.) );
#2 = LENGTH_MEASURE_WITH_UNIT(LENGTH_MEASURE(25.4),#1);
#3 = ( CONVERSION_BASED_UNIT('INCH',#2) LENGTH_UNIT() NAMED_UNIT(*) );
#10 = CARTESIAN_POINT('',(0.,0.,0.));
#11 = CARTESIAN_POINT('',(0.,0.,2.0));
#12 = CARTESIAN_POINT('',(.5,0.,0.));
#13 = CARTESIAN_POINT('',(.5,0.,2.0));
#14 = DIRECTION('',(0.,0.,1.));
#15 = DIRECTION('',(1.,0.,0.));
#16 = AXIS2_PLACEMENT_3D('',#10,#14,#15);
#17 = AXIS2_PLACEMENT_3D('',#11,#14,#15);
#18 = CYLINDRICAL_SURFACE('',#16,.5);
#19 = PLANE('',#16);
#20 = PLANE('',#17);
#21 = CIRCLE('',#16,.5);
#22 = CIRCLE('',#17,.5);
#23 = VERTEX_POINT('',#12);
#24 = VERTEX_POINT('',#13);
#25 = EDGE_CURVE('',#23,#23,#21,.T.);
#26 = EDGE_CURVE('',#24,#24,#22,.T.);
#27 = ORIENTED_EDGE('',*,*,#25,.T.);
#28 = ORIENTED_EDGE('',*,*,#26,.T.);
#29 = ORIENTED_EDGE('',*,*,#25,.F.);
#30 = EDGE_LOOP('',(#27));
#31 = EDGE_LOOP('',(#28));
#32 = EDGE_LOOP('',(#29));
#33 = FACE_BOUND('',#30,.T.);
#34 = FACE_BOUND('',#31,.T.);
#35 = ADVANCED_FACE('',(#33,#34),#18,.T.);
#36 = FACE_OUTER_BOUND('',#32,.T.);
#37 = ADVANCED_FACE('',(#36),#19,.F.);
#38 = FACE_OUTER_BOUND('',#31,.T.);
#39 = ADVANCED_FACE('',(#38),#20,.T.);
#40 = CLOSED_SHELL('',(#35,#37,#39));
#41 = MANIFOLD_SOLID_BREP('Bushing',#40);
ENDSEC;
END-ISO-10303-21;"#;

    let msg = app
        .doc
        .import_step("bushing.step", inch_cyl_step)
        .expect("StudioDoc imports inch curved STEP cleanly");
    assert!(
        msg.contains("in→mm"),
        "Status message must note unit conversion: {msg}"
    );
    let imported = app.doc.bodies.last().unwrap();
    assert!(
        matches!(&imported.kind, BodyKind::Surfaces { faces } if faces.len() == 3),
        "the faces of the solid are one object"
    );
    let dims = imported.cache.aabb_max - imported.cache.aabb_min;
    assert!(
        (dims.x - 25.4).abs() < 0.5 && (dims.z - 50.8).abs() < 0.5,
        "Inch cylinder must import at 25.4 x 25.4 x 50.8 mm, got {dims:?}"
    );
}
