//! The panels, themes, windows and tabs.

use std::time::{Duration, Instant};

use eframe::egui::{self, Pos2, Rect, Vec2};

use crate::app::options::CreateTool;
use crate::app::preferences::StudioPrefs;
use crate::app::state::{StudioApp, TopPopover};
use crate::app::workbench::ActiveWorkbench;
use crate::document::state::StudioDoc;
use crate::objects::kind::BodyKind;
use crate::ui::navigator::NavWidgetMode;
use crate::ui::ribbon::tabs::RibbonTab;
use crate::ui::status::show_viewport_scale_bar;
use crate::ui::theme::{StudioTheme, ThemeMode, apply_theme, install_studio_fonts};

#[test]
fn every_theme_draws_the_whole_window() {
    let mut app = StudioApp::new_headless();
    assert_eq!(app.theme_mode, ThemeMode::Dark);
    assert_eq!(app.nav_mode, NavWidgetMode::Cube);

    let vp_rect = Rect::from_min_size(Pos2::ZERO, Vec2::new(1440.0, 900.0));
    let dark_frame = app.build_viewport_frame(vp_rect);
    assert!(
        dark_frame.backdrop_center[0] < 0.35,
        "dark backdrop should be dark ({:?})",
        dark_frame.backdrop_center
    );

    // Toggle to the light theme & 6-Axis View Compass & Turn Around 180°
    let yaw_before = app.cam.yaw;
    app.run_action("toggle_theme");
    app.run_action("toggle_nav_mode");
    app.run_action("turn_around");
    assert_eq!(app.theme_mode, ThemeMode::Light);
    assert!(app.theme_dirty);
    assert_eq!(app.nav_mode, NavWidgetMode::Compass);
    assert!((app.cam.yaw - (yaw_before + std::f64::consts::PI)).abs() < 1e-9);

    let light_frame = app.build_viewport_frame(vp_rect);
    assert!(
        light_frame.backdrop_center[0] > 0.85,
        "light backdrop should be bright ({:?})",
        light_frame.backdrop_center
    );

    // Enable persistent status pill overrides & verify headless egui layout passes cleanly in BOTH themes
    app.section_axis = 3;
    app.section_pos = 1.25;
    app.cam.ortho = true;
    app.shader_mode = 1;
    app.show_wire = true;
    app.select_body(1, false);
    app.toggle_construction_plane();
    app.open_popover = Some(TopPopover::Shade);

    let ctx = egui::Context::default();
    install_studio_fonts(&ctx);
    for mode in [ThemeMode::Dark, ThemeMode::Light] {
        app.theme_mode = mode;
        crate::ui::theme::apply_theme(&ctx, mode);
        let input = egui::RawInput {
            screen_rect: Some(vp_rect),
            ..Default::default()
        };
        let mut out = ctx.run_ui(input, |ui| {
            let c = ui.ctx().clone();
            app.show_app_bar(&c);
            app.show_ribbon(&c);
            app.show_viewport_status_bar(&c);
            app.show_outliner(&c);
            app.show_top_right_rig(&c);
            app.show_top_popovers(&c);
            app.show_inspector(&c);
            app.show_viewport_nav_bar(&c);
            app.show_history_timeline_bar(&c);
        });
        assert!(
            !out.shapes.is_empty(),
            "egui must emit UI shapes in {mode:?}"
        );
        out.textures_delta.clear();
    }

    app.clear_selection();
    assert!(app.selected_ids.is_empty());
    assert!(app.picked_edges.is_none());
    assert!(app.picked_face.is_none());
    assert!(app.picked_cv.is_none());
}

#[test]
fn files_inspection_and_both_workbenches() {
    let mut app = StudioApp::new_headless();
    let vp_rect = Rect::from_min_size(Pos2::ZERO, Vec2::new(1480.0, 920.0));
    app.last_viewport_rect = vp_rect;
    app.last_vp = app.cam.view_proj(vp_rect.width() / vp_rect.height());

    let [vase, block, curve] = [0, 1, 2].map(|i| app.doc.bodies[i].clone());
    app.select_body(block.id, false);

    // 1. Symbolic Formula Sheet (`ParamSheet`)
    assert!(app.eng.formulas.error.is_none());
    assert!((app.eng.formulas.evaluated["flange_h"] - 20.0).abs() < 1e-9);
    app.eng.formulas.open = true;

    // 2. Exact files keep the surfaces and curves, mesh files the triangles
    for iges in [false, true] {
        let text = if iges {
            app.doc.export_iges(None)
        } else {
            app.doc.export_step(None)
        }
        .expect("export")
        .1;
        let mut doc = StudioDoc::new();
        doc.load_preset("empty").unwrap();
        if iges {
            doc.import_iges_text("again", &text)
        } else {
            doc.import_step("again", &text)
        }
        .expect("import");
        let count = |d: &StudioDoc| {
            let faces: usize = d.bodies.iter().map(|b| b.kind.faces().len()).sum();
            (
                faces,
                d.bodies
                    .iter()
                    .filter(|b| matches!(b.kind, BodyKind::Curve3D { .. }))
                    .count(),
            )
        };
        assert_eq!(count(&doc), count(&app.doc), "iges: {iges}");
    }
    let (_, tm_bytes) = app.doc.export_3mf(Some(block.id)).expect("export 3MF");
    assert_eq!(&tm_bytes[0..4], b"PK\x03\x04");
    assert_eq!(
        &app.doc.export_glb(None).expect("export GLB").1[0..4],
        b"glTF"
    );
    assert!(app.doc.export_stl(None).expect("export STL").1.len() > 84);
    let (_, obj) = app.doc.export_obj(Some(block.id)).expect("export OBJ");
    app.doc.import_obj_text("obj", &obj).expect("import OBJ");
    let (_, ply) = app.doc.export_ply(Some(vase.id), true).expect("export PLY");
    app.doc.import_ply_bytes("ply", &ply).expect("import PLY");
    let mesh = app.doc.bodies.last().unwrap().id;
    assert!(
        app.doc.export_step(Some(mesh)).is_err(),
        "a mesh has no surfaces"
    );

    // 3. Mass, sections, distances and mesh tools
    app.set_workbench(ActiveWorkbench::Inspect);
    app.eng.inspect.measure_volume(&block).expect("volume");
    app.eng.inspect.measure_section(&block).expect("section");
    app.eng
        .inspect
        .measure_distance(&block, &vase)
        .expect("shortest distance");
    assert!(!app.build_viewport_frame(vp_rect).dyn_lines.is_empty());
    app.eng
        .inspect
        .run_qem_decimate(&mut app.doc, mesh)
        .expect("decimate");
    app.eng
        .inspect
        .run_isotropic_remesh(&mut app.doc, mesh)
        .expect("remesh");
    app.sync_doc_changed();
    assert!(app.doc.bodies.iter().any(|b| b.id == curve.id));

    // 4. The whole window in both workbenches
    app.eng.shortcuts_open = true;
    app.eng.about_open = true;
    let ctx = egui::Context::default();
    install_studio_fonts(&ctx);
    apply_theme(&ctx, ThemeMode::Dark);
    for wb in ActiveWorkbench::ALL {
        app.set_workbench(wb);
        let input = egui::RawInput {
            screen_rect: Some(vp_rect),
            ..Default::default()
        };
        let mut out = ctx.run_ui(input, |ui| {
            let c = ui.ctx().clone();
            app.show_app_bar(&c);
            app.show_ribbon(&c);
            app.show_outliner(&c);
            app.show_top_right_rig(&c);
            app.show_inspector(&c);
            app.show_viewport_nav_bar(&c);
            app.show_history_timeline_bar(&c);
            app.show_engineering_windows(&c);
            app.show_help_modals(&c);
        });
        assert!(
            !out.shapes.is_empty(),
            "Headless egui frame empty for workbench {wb:?}"
        );
        out.textures_delta.clear();
    }
}

#[test]
fn icons_fonts_and_ribbon_tabs() {
    use crate::ui::icons::draw::rasterize_icon;
    use crate::ui::icons::studio::StudioIcon;

    // 1. Every icon has a picture in dark and light
    for icon in StudioIcon::ALL {
        for dark in [false, true] {
            let img = rasterize_icon(icon, icon.default_accent(), dark, 64);
            assert_eq!(img.resolution(), [64, 64]);
            let non_empty = img.pixels().iter().filter(|p| p.a() > 20).count();
            assert!(
                non_empty >= 48,
                "StudioIcon::{icon:?} (dark={dark}) rendered too few opaque pixels ({non_empty})"
            );
        }
    }
    // 2. Auto-hiding Right Inspector stays hidden when idle in Modeling, pops open on selection/tool/workbench
    let mut app = StudioApp::new_headless();
    assert!(
        !app.inspector_visible(),
        "Inspector should auto-hide when idle in Modeling"
    );
    app.select_body(1, false);
    assert!(
        app.inspector_visible(),
        "Inspector should appear when a body is selected"
    );
    app.clear_selection();
    assert!(
        !app.inspector_visible(),
        "Inspector should auto-hide again after clearing selection"
    );
    app.open_tool(CreateTool::Box);
    assert!(
        app.inspector_visible(),
        "Inspector should appear when a creation tool is opened"
    );
    app.create_tool = None;
    app.set_workbench(ActiveWorkbench::Inspect);
    assert!(
        app.inspector_visible(),
        "Inspector should appear in Engineering workbenches"
    );
    app.set_workbench(ActiveWorkbench::Modeling);
    assert!(!app.inspector_visible());

    // 3. Render complete The window across both themes & all 8 RibbonTabs + Dropdowns
    let vp_rect = Rect::from_min_size(Pos2::ZERO, Vec2::new(1480.0, 920.0));
    let ctx = egui::Context::default();
    install_studio_fonts(&ctx);
    for mode in ThemeMode::ALL {
        app.theme_mode = mode;
        apply_theme(&ctx, mode);
        let frame = app.build_viewport_frame(vp_rect);
        if mode == ThemeMode::Light {
            assert!(frame.backdrop_center[0] > 0.85);
        } else {
            assert!(frame.backdrop_center[0] < 0.35);
        }
        for tab in RibbonTab::ALL {
            app.select_ribbon_tab(tab);
            app.open_ribbon_group = Some("__workspace");
            let input = egui::RawInput {
                screen_rect: Some(vp_rect),
                ..Default::default()
            };
            let mut out = ctx.run_ui(input, |ui| {
                let c = ui.ctx().clone();
                app.show_app_bar(&c);
                app.show_ribbon(&c);
                app.show_outliner(&c);
                app.show_top_right_rig(&c);
                app.show_inspector(&c);
                app.show_viewport_nav_bar(&c);
                app.show_history_timeline_bar(&c);
            });
            assert!(
                !out.shapes.is_empty(),
                "The window failed for preset {mode:?} / tab {tab:?}"
            );
            out.textures_delta.clear();
        }
    }
}

#[test]
fn tabs_preferences_camera_names_and_history() {
    let mut app = StudioApp::new_headless();
    let vp_rect = Rect::from_min_size(Pos2::ZERO, Vec2::new(1480.0, 920.0));

    // 1. Persistent User Preferences round-trip & recent-file deduplication
    let mut prefs = StudioPrefs {
        theme: ThemeMode::Light,
        unit: crate::app::workbench::LengthUnit::Inch,
        nav_mode: NavWidgetMode::Compass,
        ..Default::default()
    };
    prefs.record_recent("C:\\parts\\gearbox.step");
    prefs.record_recent("C:\\parts\\bracket.aetherproj");
    prefs.record_recent("C:\\parts\\gearbox.step");
    assert_eq!(prefs.recent_files.len(), 2);
    assert_eq!(prefs.recent_files[0], "C:\\parts\\gearbox.step");
    let parsed = StudioPrefs::from_text(&prefs.to_text());
    assert_eq!(parsed, prefs);
    // Names of themes from before there were only two.
    for (name, mode) in [
        ("Dark", ThemeMode::Dark),
        ("DarkSlate", ThemeMode::Dark),
        ("Graphite", ThemeMode::Dark),
        ("Blueprint", ThemeMode::Dark),
        ("DaylightStudio", ThemeMode::Light),
    ] {
        assert_eq!(StudioPrefs::from_text(&format!("theme={name}")).theme, mode);
    }

    // 2. Multi-Document Tabs: spawn second tab, create box in Tab 2, switch back to Tab 1 & verify isolation
    let tab1_id = app.active_tab_id;
    let tab1_bodies = app.doc.bodies.len();
    app.new_document_tab("empty");
    let tab2_id = app.active_tab_id;
    assert_ne!(tab1_id, tab2_id);
    assert_eq!(app.tab_summaries().len(), 2);
    assert_eq!(app.doc.bodies.len(), 0);
    assert!(app.exec_cmd(r#"{"op":"create_box","w":4,"d":3,"h":2}"#, false));
    assert_eq!(app.doc.bodies.len(), 1);
    app.switch_to_tab(tab1_id);
    assert_eq!(app.doc.bodies.len(), tab1_bodies);
    app.switch_to_tab(tab2_id);
    assert_eq!(app.doc.bodies.len(), 1);

    // 3. Inline Body Rename + Appearance Color Swatch + Operation History Timeline Scrubbing
    let box_id = app.doc.bodies[0].id;
    app.start_rename_body(box_id);
    app.rename_buf = "Main Housing".into();
    app.commit_rename_body();
    assert_eq!(app.doc.bodies[0].name, "Main Housing");
    assert!(app.exec_cmd(
        &format!(r#"{{"op":"set_color","id":{box_id},"r":0.74,"g":0.48,"b":0.46}}"#),
        false
    ));
    let (past, future) = app.doc.history_timeline();
    assert_eq!(
        past.len(),
        3,
        "box + rename + set_color = 3 tracked history ops"
    );
    assert!(future.is_empty());
    // Scrub all the way back to step 0, then roll forward to step 2 (renamed, before color)!
    assert_eq!(app.doc.jump_to_history(0), 3);
    assert!(app.doc.bodies.is_empty());
    assert_eq!(app.doc.jump_to_history(2), 2);
    assert_eq!(app.doc.bodies.len(), 1);
    assert_eq!(app.doc.bodies[0].name, "Main Housing");
    app.sync_doc_changed();

    // 4. Smooth Animated Camera Transitions + Metric Scale computation
    app.cam.snap_view_animated("top");
    assert!(app.cam.is_animating());
    let _ = app.cam.step_animation();
    assert!(app.cam.pixels_per_world_unit(vp_rect.height()) > 5.0);

    // 5. Live 3D Wireframe Ghost Previews + Hover Pre-Selection + Contact Shadow Disk
    app.select_body(box_id, false);
    app.hover_body_id = Some(box_id);
    for tool in [
        CreateTool::Box,
        CreateTool::Cylinder,
        CreateTool::Sphere,
        CreateTool::Mirror,
        CreateTool::Array,
    ] {
        app.create_tool = Some(tool);
        let frame = app.build_viewport_frame(vp_rect);
        assert!(
            !frame.dyn_lines.is_empty(),
            "CreateTool::{tool:?} must emit live 3D wireframe ghost preview lines"
        );
        assert!(
            frame.shadow_disk[3] > 0.0,
            "Contact shadow disk should be active"
        );
    }
    app.create_tool = None;

    // 6. Headless egui pass for Multi-Tab App Bar, Context Menu, Scale Bar & History Scrubber
    let ctx = egui::Context::default();
    install_studio_fonts(&ctx);
    apply_theme(&ctx, ThemeMode::Dark);
    app.context_menu_pos = Some(Pos2::new(500.0, 400.0));
    let input = egui::RawInput {
        screen_rect: Some(vp_rect),
        ..Default::default()
    };
    let mut out = ctx.run_ui(input, |ui| {
        let c = ui.ctx().clone();
        let t = app.theme();
        app.show_app_bar(&c);
        app.show_ribbon(&c);
        app.show_outliner(&c);
        app.show_inspector(&c);
        app.show_viewport_nav_bar(&c);
        app.show_viewport_context_menu(&c);
        app.show_history_timeline_bar(&c);
        show_viewport_scale_bar(&c, &app.cam, vp_rect, app.eng.unit, &t, false);
    });
    assert!(!out.shapes.is_empty());
    out.textures_delta.clear();

    // Close Tab 2 cleanly -> returns to Tab 1
    app.close_tab(tab2_id);
    assert_eq!(app.tab_summaries().len(), 1);
    assert_eq!(app.active_tab_id, tab1_id);
}

#[test]
fn themes_units_messages_and_dialogs_in_narrow_windows() {
    use crate::app::workbench::LengthUnit;

    // 1. StudioTheme::from_ctx finds the theme in use
    let ctx = egui::Context::default();
    install_studio_fonts(&ctx);
    for mode in ThemeMode::ALL {
        apply_theme(&ctx, mode);
        let expected = StudioTheme::for_mode(mode);
        let resolved = StudioTheme::from_ctx(&ctx);
        assert_eq!(
            resolved.accent, expected.accent,
            "from_ctx accent mismatch for {mode:?}"
        );
        assert_eq!(
            resolved.ribbon_bg, expected.ribbon_bg,
            "from_ctx ribbon_bg mismatch for {mode:?}"
        );
        assert_eq!(
            resolved.app_bar_bg, expected.app_bar_bg,
            "from_ctx app_bar_bg mismatch for {mode:?}"
        );
    }

    // 2. Auto-expiring toast lifecycle
    let mut app = StudioApp::new_headless();
    app.set_toast("Saved part", false);
    assert!(app.toast_opacity() > 0.9);
    app.toast_until = Some(Instant::now() - Duration::from_secs(1));
    app.clear_expired_toast();
    assert!(app.toast.is_empty());
    assert_eq!(app.toast_opacity(), 0.0);

    // 3. Quick .aetherproj save directly to active_file_path
    let tmp_proj = std::env::temp_dir().join("aether_studio_quick_save_test.aetherproj");
    app.active_file_path = Some(tmp_proj.to_string_lossy().to_string());
    app.save_project_quick();
    assert!(!app.toast_err, "quick project save failed: {}", app.toast);
    let saved_bytes = std::fs::read(&tmp_proj).expect("quick-saved .aetherproj exists");
    let _ = std::fs::remove_file(&tmp_proj);
    assert!(crate::io::project::decode_project(&saved_bytes).is_ok());

    // 4. Narrow 1024x720 window stress pass: 6 open tabs, both themes,
    //    collapsed/expanded Browser nodes, and ALL 20 2-col CreateTool dialogs!
    for _ in 0..5 {
        app.new_document_tab("empty");
    }
    assert_eq!(app.tab_summaries().len(), 6);
    app.eng.unit = LengthUnit::Inch;
    app.section_axis = 1;
    app.section_pos = 2.0;

    let narrow_rect = Rect::from_min_size(Pos2::ZERO, Vec2::new(1024.0, 720.0));
    app.last_viewport_rect = narrow_rect;
    app.last_vp = app
        .cam
        .view_proj(narrow_rect.width() / narrow_rect.height());

    let all_tools = [
        CreateTool::CurveSpline,
        CreateTool::CurveCircle,
        CreateTool::CurveSlot,
        CreateTool::CurveLine,
        CreateTool::Box,
        CreateTool::Cylinder,
        CreateTool::Sphere,
        CreateTool::Loft,
        CreateTool::Sweep,
        CreateTool::Square,
        CreateTool::Network,
        CreateTool::ExtendSurface,
        CreateTool::RebuildSurface,
        CreateTool::TrimSurface,
        CreateTool::Symmetry,
        CreateTool::Revolve,
        CreateTool::ClassA,
        CreateTool::Mirror,
        CreateTool::Array,
        CreateTool::Thicken,
        CreateTool::OffsetSurface,
        CreateTool::Flat,
        CreateTool::SurfaceCurves,
        CreateTool::DivideSurface,
        CreateTool::SurfaceFillet,
        CreateTool::FreeformBlend,
        CreateTool::TubeOffset,
        CreateTool::CornerBlend,
        CreateTool::EnergyPatch,
        CreateTool::Match,
        CreateTool::Smooth,
        CreateTool::Evaluate,
    ];
    for (idx, tool) in all_tools.into_iter().enumerate() {
        let mode = ThemeMode::ALL[idx % ThemeMode::ALL.len()];
        app.theme_mode = mode;
        apply_theme(&ctx, mode);
        app.browser_doc_nodes_open = idx % 2 == 1;
        app.create_tool = Some(tool);
        let input = egui::RawInput {
            screen_rect: Some(narrow_rect),
            ..Default::default()
        };
        let mut out = ctx.run_ui(input, |ui| {
            let c = ui.ctx().clone();
            app.show_app_bar(&c);
            app.show_ribbon(&c);
            app.show_viewport_status_bar(&c);
            app.show_outliner(&c);
            app.show_top_right_rig(&c);
            app.show_inspector(&c);
            app.show_viewport_nav_bar(&c);
            app.show_history_timeline_bar(&c);
        });
        assert!(
            !out.shapes.is_empty(),
            "empty frame for narrow window / {tool:?}"
        );
        out.textures_delta.clear();
    }
    app.create_tool = None;
}

#[test]
fn formulas_selecting_all_and_closing_changed_tabs() {
    // 2. FormulaSheetState::eval_expr algebraic evaluation against ParamSheet vars
    let mut app = StudioApp::new_headless();
    let val = app
        .eng
        .formulas
        .eval_expr("=base_w / 10 + wall_t")
        .expect("eval formula");
    assert!((val - 6.0).abs() < 1e-9, "40/10 + 2.0 = 6.0, got {val}");
    assert!(app.eng.formulas.eval_expr("unknown_var + 1").is_err());

    // 3. Ctrl+A Select All respects visibility & lock state
    let total_starter = app.doc.bodies.len();
    assert!(total_starter >= 1);
    app.doc.bodies[0].locked = true;
    app.select_all_bodies();
    assert_eq!(app.selected_ids.len(), total_starter - 1);
    app.doc.bodies[0].locked = false;
    app.select_all_bodies();
    assert_eq!(app.selected_ids.len(), total_starter);

    // 4. Dirty-Tab Close Guard: clean tab closes directly; dirty tab opens confirmation modal!
    app.new_document_tab("empty");
    let clean_tab = app.active_tab_id;
    app.request_close_tab(clean_tab);
    assert!(
        app.pending_close_tab.is_none(),
        "clean tab should close without prompting"
    );
    assert_eq!(app.tab_summaries().len(), 1);

    app.new_document_tab("empty");
    let dirty_tab = app.active_tab_id;
    assert!(app.exec_cmd(r#"{"op":"create_box","w":4,"d":3,"h":2}"#, false));
    app.request_close_tab(dirty_tab);
    assert_eq!(
        app.pending_close_tab,
        Some(dirty_tab),
        "dirty tab must trigger confirmation modal"
    );

    // 5. Headless egui pass rendering: Dirty-Tab Confirm Modal, Interactive Live Modal Strip
    //    (Move) and the radial pie menu
    let vp_rect = Rect::from_min_size(Pos2::ZERO, Vec2::new(1440.0, 900.0));
    let ctx = egui::Context::default();
    install_studio_fonts(&ctx);
    apply_theme(&ctx, ThemeMode::Dark);

    let body = app.doc.bodies[0].clone();
    app.select_body(body.id, false);
    app.start_modal_move();
    app.pie_open = true;

    let input = egui::RawInput {
        screen_rect: Some(vp_rect),
        ..Default::default()
    };
    let mut out = ctx.run_ui(input, |ui| {
        let c = ui.ctx().clone();
        app.show_viewport_nav_bar(&c);
        app.show_close_tab_confirm_modal(&c);
        app.show_pie_menu(&c);
        app.show_engineering_windows(&c);
    });
    assert!(
        !out.shapes.is_empty(),
        "P2 interactive overlays must emit shapes cleanly"
    );
    out.textures_delta.clear();
}

#[test]
fn contrast_ribbon_palette_empty_states_and_escape() {
    use crate::ui::ribbon::tabs::RibbonTab;
    use crate::ui::theme::{GOLD, GREEN, ORANGE, StudioTheme, TEAL, ThemeMode};

    // 1. Light-Mode WCAG semantic accent readability (`StudioTheme::readable_accent`)
    let dark = StudioTheme::for_mode(ThemeMode::Dark);
    let light = StudioTheme::for_mode(ThemeMode::Light);
    let luma = |c: egui::Color32| {
        0.299 * f32::from(c.r()) + 0.587 * f32::from(c.g()) + 0.114 * f32::from(c.b())
    };
    assert_eq!(dark.readable_accent(GOLD), GOLD);
    assert_eq!(dark.readable_accent(TEAL), TEAL);
    for bright in [GOLD, TEAL, GREEN, ORANGE] {
        let darkened = light.readable_accent(bright);
        assert!(
            luma(darkened) < luma(bright) && luma(darkened) <= 122.0,
            "Light readable_accent must darken bright hue {bright:?} -> {darkened:?} (luma {:.1})",
            luma(darkened)
        );
    }

    // 2. Deterministic 5-Stage `Esc` Step-Back Cascade
    let mut app = StudioApp::new_headless();
    assert!(!app.doc.bodies.is_empty());
    let b0 = app.doc.bodies[0].id;
    app.selected_ids = vec![b0];
    app.create_tool = Some(CreateTool::Box);
    app.eng.shortcuts_open = true;
    app.open_popover = Some(TopPopover::Shade);

    // Stage 1: dismisses transient popover while preserving help modal, create tool & selection
    app.handle_escape_cascade();
    assert!(app.open_popover.is_none());
    assert!(app.eng.shortcuts_open);
    assert_eq!(app.create_tool, Some(CreateTool::Box));
    assert_eq!(app.selected_ids, vec![b0]);

    // Stage 2: closes help modal while preserving create tool & selection
    app.handle_escape_cascade();
    assert!(!app.eng.shortcuts_open);
    assert_eq!(app.create_tool, Some(CreateTool::Box));
    assert_eq!(app.selected_ids, vec![b0]);

    // Stage 3: exits active create tool while preserving selection
    app.handle_escape_cascade();
    assert!(app.create_tool.is_none());
    assert_eq!(app.selected_ids, vec![b0]);

    // Stage 4: clears selection cleanly
    app.handle_escape_cascade();
    assert!(app.selected_ids.is_empty());

    // 3. Command Palette action enforces popover mutual exclusion & same-frame guard
    app.open_popover = Some(TopPopover::Snap);
    app.open_ribbon_group = Some("Create");
    app.run_action("search");
    assert!(app.palette_open);
    assert!(app.popover_opened_this_frame);
    assert!(app.open_popover.is_none());
    assert!(app.open_ribbon_group.is_none());

    // 4. Headless egui pass across narrow (960x660) & wide (1440x900) windows, both themes,
    //    all 8 RibbonTabs, empty/filtered Outliner states, collapsed Inspector reopen pill,
    //    Command Palette (populated + empty query), wrapped long toast & F1/About modals
    let ctx = egui::Context::default();
    install_studio_fonts(&ctx);
    for (mode, size) in [
        (ThemeMode::Dark, Vec2::new(1440.0, 900.0)),
        (ThemeMode::Light, Vec2::new(960.0, 660.0)),
        (ThemeMode::Light, Vec2::new(1100.0, 720.0)),
        (ThemeMode::Dark, Vec2::new(1280.0, 800.0)),
    ] {
        app.theme_mode = mode;
        apply_theme(&ctx, mode);

        // Empty-filter Outliner + collapsed Inspector reopen pill + populated Command Palette
        app.search_query = "__no_such_body_xyz__".into();
        app.insp_collapsed = true;
        app.palette_open = true;
        app.palette_query = "sheet".into();
        app.set_toast(
                "Long engineering kernel diagnostic toast message verifying graceful multi-line wrapping inside the centered bottom toast pill without overflowing narrow viewports",
                false,
            );
        let input = egui::RawInput {
            screen_rect: Some(Rect::from_min_size(Pos2::ZERO, size)),
            ..Default::default()
        };
        let mut out = ctx.run_ui(input.clone(), |ui| {
            let c = ui.ctx().clone();
            app.show_app_bar(&c);
            app.show_ribbon(&c);
            app.show_history_timeline_bar(&c);
            app.show_outliner(&c);
            app.show_inspector(&c);
            app.show_viewport_nav_bar(&c);
            app.show_command_palette(&c);
        });
        assert!(
            !out.shapes.is_empty(),
            "Preset {mode:?} narrow/wide pass must emit shapes"
        );
        out.textures_delta.clear();

        // Expanded Inspector utility header + zero-match Command Palette + F1/About modals
        app.insp_collapsed = false;
        app.inspector_pinned = true;
        app.palette_query = "zzzz_nonexistent_cmd".into();
        app.eng.shortcuts_open = true;
        app.eng.about_open = true;
        let mut out2 = ctx.run_ui(input, |ui| {
            let c = ui.ctx().clone();
            app.show_inspector(&c);
            app.show_command_palette(&c);
            app.show_help_modals(&c);
        });
        assert!(!out2.shapes.is_empty());
        out2.textures_delta.clear();
        app.eng.shortcuts_open = false;
        app.eng.about_open = false;
        app.palette_open = false;
        app.search_query.clear();
    }

    // Empty-scene Outliner quick-create card + all 8 RibbonTabs on narrow 960px screen
    assert!(app.exec_cmd(r#"{"op":"preset","preset":"empty"}"#, true));
    assert!(app.doc.bodies.is_empty());
    let narrow = egui::RawInput {
        screen_rect: Some(Rect::from_min_size(Pos2::ZERO, Vec2::new(960.0, 660.0))),
        ..Default::default()
    };
    for tab in RibbonTab::ALL {
        app.select_ribbon_tab(tab);
        let mut out = ctx.run_ui(narrow.clone(), |ui| {
            let c = ui.ctx().clone();
            app.show_ribbon(&c);
            app.show_outliner(&c);
        });
        assert!(
            !out.shapes.is_empty(),
            "Narrow RibbonTab::{tab:?} + empty Outliner must emit shapes"
        );
        out.textures_delta.clear();
    }
}

#[test]
fn a_row_of_the_browser_takes_clicks_beside_the_name() {
    let mut app = StudioApp::new_headless();
    let ctx = egui::Context::default();
    install_studio_fonts(&ctx);
    apply_theme(&ctx, ThemeMode::Dark);
    let frame = |app: &mut StudioApp, events: Vec<egui::Event>| {
        let input = egui::RawInput {
            screen_rect: Some(Rect::from_min_size(Pos2::ZERO, Vec2::new(1440.0, 900.0))),
            events,
            ..Default::default()
        };
        let mut out = ctx.run_ui(input, |ui| {
            let c = ui.ctx().clone();
            app.show_outliner(&c);
        });
        out.textures_delta.clear();
    };
    frame(&mut app, Vec::new());
    let mut picked = std::collections::BTreeSet::new();
    for k in 0..30 {
        let pos = Pos2::new(185.0, 325.0 + 5.0 * k as f32);
        frame(&mut app, vec![egui::Event::PointerMoved(pos)]);
        for pressed in [true, false] {
            let click = egui::Event::PointerButton {
                pos,
                button: egui::PointerButton::Primary,
                pressed,
                modifiers: Default::default(),
            };
            frame(&mut app, vec![click]);
        }
        picked.extend(app.selected_ids.iter().copied());
    }
    assert_eq!(picked.len(), app.doc.bodies.len());
}

#[test]
fn a_sample_scene_never_takes_the_place_of_work() {
    let mut app = StudioApp::new_headless();
    app.open_sample("mouse");
    assert_eq!(app.tab_summaries().len(), 1);
    assert_eq!(app.active_tab_title, "Computer Mouse");
    assert!(!app.check_modified());
    // An open file, and one with changes, keep their tabs.
    app.active_file_path = Some("mine.aetherproj".into());
    app.open_sample("surfacing");
    assert_eq!(app.tab_summaries().len(), 2);
    assert!(app.active_file_path.is_none());
    assert!(app.exec_cmd(r#"{"op":"create_box","w":4,"d":3,"h":2}"#, false));
    app.open_sample("starter");
    assert_eq!(app.tab_summaries().len(), 3);
}
