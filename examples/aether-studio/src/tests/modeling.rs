//! Moving, measuring and selecting in the view.

use eframe::egui::{self, Pos2, Rect, Sense, Vec2};
use kernel_math::DVec3;

use crate::app::options::CreateTool;
use crate::app::state::{OutlinerTab, StudioApp, TopPopover};
use crate::selection::gizmo::GizmoDrag;
use crate::selection::gizmo_pick::{GizmoKind, GizmoMode, pick_gizmo};
use crate::selection::marquee::select_bodies_in_marquee;
use crate::selection::modal::{ModalAxis, ModalKind};
use crate::selection::points::More;
use crate::selection::state::{PickedCv, SelectMode};
use crate::ui::theme::{ThemeMode, apply_theme, install_studio_fonts};
use crate::view::camera::project_to_screen;
use crate::view::paint::paint_live_viewport_hud;
use crate::view::snap::{SnapSettings, snap_3d_object_point};

#[test]
fn moving_things_and_the_plane_they_lie_on() {
    let mut app = StudioApp::new_headless();
    assert!(!app.doc.bodies.is_empty());

    // Select the starter object, convert selection to edges,
    let brep_id = app
        .doc
        .bodies
        .iter()
        .find(|b| !b.cache.edges_meta.is_empty())
        .expect("an object with edges")
        .id;
    app.select_body(brep_id, false);
    app.convert_selection(SelectMode::Edge);
    assert_eq!(app.select_mode, SelectMode::Edge);
    assert!(
        app.picked_edges
            .as_ref()
            .is_some_and(|p| !p.edge_indices.is_empty())
    );

    // Toggle construction plane & build full GPU viewport frame
    app.toggle_construction_plane();
    assert!(app.cplane.is_some());
    let vp_rect = Rect::from_min_size(Pos2::ZERO, Vec2::new(1440.0, 900.0));
    let frame = app.build_viewport_frame(vp_rect);
    assert!(!frame.bodies.is_empty());
    assert!(
        !frame.dyn_lines.is_empty(),
        "CPlane + picked edges should emit overlay line batches"
    );

    // Exercise modal Move commit via panic-safe exec_cmd
    app.convert_selection(SelectMode::Body);
    app.start_modal_move();
    if let Some(m) = &mut app.modal
        && let ModalKind::Move { vec, value, .. } = &mut m.kind
    {
        *vec = DVec3::new(1.5, 0.0, 0.0);
        *value = 1.5;
    }
    app.confirm_modal();
    assert!(app.modal.is_none());
    assert!(!app.toast_err, "modal move should succeed: {}", app.toast);

    // Exercise command palette action (creates curve & switches shader mode)
    app.run_action("sh_10");
    assert_eq!(app.shader_mode, 10);
    app.run_action("toggle_combs");
    assert!(app.show_combs);
}

#[test]
fn measuring_selecting_views_and_saving() {
    use crate::io::project::{decode_project, encode_project};
    use crate::view::snap::{MeasurePoint, MeasureSnapKind};

    let mut app = StudioApp::new_headless();
    let vp_rect = Rect::from_min_size(Pos2::ZERO, Vec2::new(1480.0, 920.0));
    app.last_vp = app.cam.view_proj(vp_rect.width() / vp_rect.height());

    // 1. 3D Point-to-Point Caliper / Measure tool snapping + 2-click pin + 3D overlays
    app.run_action("measure");
    assert!(app.measure.active);
    assert!(app.inspector_visible(), "Measure inspector must auto-open");
    let p_a = MeasurePoint {
        pos: DVec3::new(0.0, 0.0, 0.0),
        kind: MeasureSnapKind::Vertex,
    };
    let p_b = MeasurePoint {
        pos: DVec3::new(3.0, 4.0, 0.0),
        kind: MeasureSnapKind::EdgeMidpoint,
    };
    assert!(app.measure.click_point(p_a).is_none());
    let entry = app
        .measure
        .click_point(p_b)
        .expect("2nd click pins caliper measurement");
    assert!((entry.distance() - 5.0).abs() < 1e-12);
    assert!(entry.elevation_angle_deg().abs() < 1e-12);
    app.measure.hover = Some(p_b);
    let frame = app.build_viewport_frame(vp_rect);
    assert!(!frame.dyn_lines.is_empty() && !frame.dyn_points.is_empty());

    // 2. Window (L->R) vs Crossing (R->L) Marquee Box Selection
    let full_window = select_bodies_in_marquee(
        &app.doc,
        &app.last_vp,
        vp_rect,
        Pos2::new(10.0, 10.0),
        Pos2::new(1470.0, 910.0),
    );
    assert_eq!(
        full_window.len(),
        app.doc.bodies.len(),
        "Full-viewport L->R window marquee must select all visible unlocked bodies"
    );
    let center_cross = select_bodies_in_marquee(
        &app.doc,
        &app.last_vp,
        vp_rect,
        Pos2::new(920.0, 620.0),
        Pos2::new(560.0, 300.0),
    );
    assert!(
        !center_cross.is_empty(),
        "R->L crossing marquee over scene center must select touched bodies"
    );

    // 3. Full Multi-Body .aetherproj round-trip (curves, surfaces, Class A, views and formulas)
    assert!(app.exec_cmd(r#"{"op":"create_curve","kind":"circle","r":1.5}"#, false));
    assert!(app.exec_cmd(
        r#"{"op":"create_class_a","crown_a":0.3,"crown_b":-0.5,"continuity":"G3","fair":true}"#,
        false
    ));
    app.save_named_view();
    app.cam.snap_view("top");
    app.save_named_view();
    assert_eq!(app.named_views.len(), 2);

    let orig_count = app.doc.bodies.len();
    let orig_names: Vec<String> = app.doc.bodies.iter().map(|b| b.name.clone()).collect();
    let bytes = encode_project(&app.doc, &app.cam, &app.named_views, &app.eng);

    // Verify IEEE CRC-32 catches corruption cleanly
    let mut corrupt = bytes.clone();
    corrupt[10] ^= 0xFF;
    assert!(
        decode_project(&corrupt).is_err(),
        "Corrupt .aetherproj must be rejected"
    );

    // Reload into a brand-new StudioApp and verify lossless preservation
    let mut reloaded = StudioApp::new_headless();
    reloaded
        .load_project_bytes("ReloadedAssembly", &bytes)
        .expect("decode .aetherproj");
    assert_eq!(reloaded.doc.bodies.len(), orig_count);
    let new_names: Vec<String> = reloaded.doc.bodies.iter().map(|b| b.name.clone()).collect();
    assert_eq!(new_names, orig_names);
    assert_eq!(reloaded.named_views.len(), 2);
    assert_eq!(reloaded.active_tab_title, "ReloadedAssembly");

    // 4. Headless egui pass exercising Measure Inspector, Live Viewport HUD, Marquee & 2-col Tool Dialog
    app.marquee_drag = Some((Pos2::new(300.0, 200.0), Pos2::new(620.0, 480.0)));
    app.create_tool = Some(CreateTool::Box);
    let ctx = egui::Context::default();
    install_studio_fonts(&ctx);
    apply_theme(&ctx, ThemeMode::Dark);
    let input = egui::RawInput {
        screen_rect: Some(vp_rect),
        ..Default::default()
    };
    let mut out = ctx.run_ui(input, |ui| {
        let c = ui.ctx().clone();
        let t = app.theme();
        paint_live_viewport_hud(&app, ui.painter(), &app.last_vp, vp_rect, &t);
        app.show_viewport_status_bar(&c);
        app.show_outliner(&c);
        app.show_inspector(&c);
        app.show_viewport_nav_bar(&c);
    });
    assert!(!out.shapes.is_empty());
    out.textures_delta.clear();
}

#[test]
fn handles_snapping_and_the_bars_in_the_view() {
    let mut app = StudioApp::new_headless();
    let rect = Rect::from_min_size(Pos2::ZERO, Vec2::new(1440.0, 900.0));
    app.last_viewport_rect = rect;
    app.last_vp = app.cam.view_proj(rect.width() / rect.height());

    // 1. Multi-mode 3D Gizmo generation across Universal / Translate / Rotate / Scale / Off
    let body_id = app
        .doc
        .bodies
        .iter()
        .find(|b| !b.cache.edges_meta.is_empty() && !b.cache.faces_meta.is_empty())
        .expect("an object with faces")
        .id;
    app.select_mode = SelectMode::Body;
    app.select_body(body_id, false);

    app.gizmo_mode = GizmoMode::Universal;
    let univ = app.active_gizmo_handles();
    assert_eq!(
        univ.len(),
        9,
        "Universal gizmo must expose 3 arrows + 3 planes + 3 rotate arcs"
    );
    assert!(
        univ.iter()
            .any(|h| matches!(h.kind, GizmoKind::TranslateAxis))
    );
    assert!(
        univ.iter()
            .any(|h| matches!(h.kind, GizmoKind::TranslatePlane { .. }))
    );
    assert!(univ.iter().any(|h| matches!(
            h.kind,
            GizmoKind::RotateRing { start_rad, end_rad, .. } if (end_rad - start_rad) < std::f64::consts::FRAC_PI_2
        )), "Universal mode must render sleek compact quarter-arcs, not giant 360° wire cages");

    // Constant compact screen-space size even when zoomed right up close
    let prev_dist = app.cam.dist;
    app.cam.dist = 3.5;
    let close_vp = app.cam.view_proj(rect.width() / rect.height());
    let close_z = app
        .active_gizmo_handles()
        .into_iter()
        .find(|h| h.axis_name == "Z")
        .unwrap();
    let (p0_close, _) = project_to_screen(close_z.origin, &close_vp, rect).unwrap();
    let (p1_close, _) = project_to_screen(close_z.tip, &close_vp, rect).unwrap();
    let px_len = (p1_close - p0_close).length();
    assert!(
        px_len <= 72.0,
        "Modern gizmo must stay compact (<= 72px) even when zoomed in closely, got {px_len:.1}px"
    );
    app.cam.dist = prev_dist;

    app.gizmo_mode = GizmoMode::Translate;
    assert_eq!(
        app.active_gizmo_handles().len(),
        6,
        "Translate mode: 3 axes + 3 planes"
    );

    app.gizmo_mode = GizmoMode::Rotate;
    let rot_handles = app.active_gizmo_handles();
    assert_eq!(rot_handles.len(), 3, "Rotate mode: 3 full rings");
    assert!(rot_handles.iter().all(|h| matches!(
        h.kind,
        GizmoKind::RotateRing { start_rad, end_rad, .. } if (end_rad - start_rad) > 6.0
    )));

    app.gizmo_mode = GizmoMode::Scale;
    let scl_handles = app.active_gizmo_handles();
    assert_eq!(
        scl_handles.len(),
        4,
        "Scale mode: 3 axis cubes + 1 uniform diamond"
    );
    assert!(
        scl_handles
            .iter()
            .any(|h| matches!(h.kind, GizmoKind::ScaleUniform { .. }))
    );

    // Uniform scale diamond must be pickable at projected origin
    let uni_h = scl_handles
        .iter()
        .find(|h| matches!(h.kind, GizmoKind::ScaleUniform { .. }))
        .unwrap();
    let (sp_center, _) = project_to_screen(uni_h.origin, &app.last_vp, rect).unwrap();
    let picked_uni = pick_gizmo(&scl_handles, &app.last_vp, rect, sp_center);
    assert_eq!(picked_uni.as_ref().map(|h| h.axis_name), Some("Scale XYZ"));

    app.gizmo_mode = GizmoMode::Off;
    assert!(
        app.active_gizmo_handles().is_empty(),
        "Off mode hides body transform gizmos"
    );

    // 2. Click-Gizmo-to-Type launches pre-locked Modal with numeric focus
    app.gizmo_mode = GizmoMode::Universal;
    let xy_handle = app
        .active_gizmo_handles()
        .into_iter()
        .find(|h| h.axis_name == "XY")
        .expect("XY planar handle");
    app.start_modal_from_gizmo_handle(&xy_handle);
    assert!(app.modal.as_ref().is_some_and(|m| m.focus_num
        && matches!(
            m.kind,
            ModalKind::Move {
                axis: ModalAxis::Xy,
                ..
            }
        )));
    app.cancel_modal(true);

    let rotz_handle = app
        .active_gizmo_handles()
        .into_iter()
        .find(|h| h.axis_name == "Rot Z")
        .expect("Rot Z ring handle");
    app.start_modal_from_gizmo_handle(&rotz_handle);
    assert!(app.modal.as_ref().is_some_and(|m| m.focus_num
        && matches!(
            m.kind,
            ModalKind::Rotate {
                axis: ModalAxis::Z,
                ..
            }
        )));
    app.cancel_modal(true);

    // 4. 3D Object Snap Settings quantization & vertex snapping excluding moving body
    app.snap = SnapSettings::default();
    assert!((app.snap.quantize_linear(0.39, false) - 0.50).abs() < 1e-6);
    assert!((app.snap.quantize_linear(0.39, true) - 0.40).abs() < 1e-6);
    assert!((app.snap.quantize_angle(23.0, false) - 30.0).abs() < 1e-6);
    assert!((app.snap.quantize_angle(23.0, true) - 23.0).abs() < 1e-6);
    assert!((app.snap.quantize_scale(1.16, false) - 1.20).abs() < 1e-6);
    app.snap.enabled = false;
    assert!((app.snap.quantize_linear(0.373, false) - 0.373).abs() < 1e-6);
    app.snap.enabled = true;

    // Create a second box via quick create tool & verify 3D object snap targets it while excluding body 1
    let before_cnt = app.doc.bodies.len();
    app.create_tool = Some(CreateTool::Box);
    app.place_on_canvas = true;
    app.params.pos_x = 4.5;
    app.params.pos_y = 0.0;
    app.params.pos_z = 0.0;
    app.confirm_live_command();
    assert_eq!(app.doc.bodies.len(), before_cnt + 1);
    let box2 = app.doc.bodies.last().unwrap().clone();
    let vtx_target = box2.cache.edges_meta[0].start();
    let (vtx_sp, _) = project_to_screen(vtx_target, &app.last_vp, rect).unwrap();
    let snapped = snap_3d_object_point(
        &app.doc,
        &app.cam,
        &app.last_vp,
        rect,
        vtx_sp,
        &app.snap,
        Some(body_id),
    )
    .expect("must snap to box2 vertex while excluding body 1");
    assert!((snapped.pos - vtx_target).length() < 1e-9);
    assert_eq!(snapped.kind, crate::view::snap::MeasureSnapKind::Vertex);
    // While the next one follows the cursor:
    app.open_tool(CreateTool::Box);
    assert!(app.place_on_canvas);
    app.active_snap_pt = Some(snapped);

    // Escape cascade clears place_on_canvas + create_tool + active_snap_pt
    app.handle_escape_cascade();
    assert!(app.create_tool.is_none());
    assert!(!app.place_on_canvas);
    assert!(app.active_snap_pt.is_none());

    // 5. Build ViewportFrame with live RotateRing drag sweep wedge & verify dynamic geometry
    app.gizmo_mode = GizmoMode::Universal;
    app.select_body(body_id, false);
    let rot_h = app
        .active_gizmo_handles()
        .into_iter()
        .find(|h| h.axis_name == "Rot Z")
        .unwrap();
    app.gizmo_drag = Some(GizmoDrag {
        handle: rot_h,
        start_pos: Pos2::new(640.0, 400.0),
        screen_axis: Vec2::new(1.0, 0.0),
        start_angle_rad: 0.0,
        start_value: 0.0,
        value: 45.0,
        delta_vec: DVec3::ZERO,
        snap_hit: Some(snapped),
    });
    let frame = app.build_viewport_frame(rect);
    assert!(
        !frame.dyn_lines.is_empty(),
        "Universal gizmo + rotation arc wedge must emit 3D line batches"
    );

    // 6. Headless egui passes covering Contextual Action Bar, Command Assist Strip, Snap Popover & Hover HUD
    let ctx = egui::Context::default();
    install_studio_fonts(&ctx);
    for mode in [ThemeMode::Dark, ThemeMode::Light] {
        app.theme_mode = mode;
        apply_theme(&ctx, mode);

        // Pass A: Active Gizmo Drag + Command Assist + Live HUD callout
        let input = egui::RawInput {
            screen_rect: Some(rect),
            ..Default::default()
        };
        let mut out_a = ctx.run_ui(input.clone(), |ui| {
            let c = ui.ctx().clone();
            let t = app.theme();
            app.show_command_assist_bar(&c);
            app.show_viewport_nav_bar(&c);
            paint_live_viewport_hud(&app, ui.painter(), &app.last_vp, rect, &t);
        });
        assert!(!out_a.shapes.is_empty());
        out_a.textures_delta.clear();

        // Pass B: Single Body -> Contextual Action Bar + Hover Face + Snap Popover
        app.gizmo_drag = None;
        app.hover_face = Some((body_id, 0));
        app.active_snap_pt = Some(snapped);
        assert!(app.has_contextual_action_bar());
        let mut out_b = ctx.run_ui(input.clone(), |ui| {
            let c = ui.ctx().clone();
            let t = app.theme();
            app.show_contextual_action_bar(&c);
            app.show_viewport_nav_bar(&c);
            paint_live_viewport_hud(&app, ui.painter(), &app.last_vp, rect, &t);
        });
        assert!(!out_b.shapes.is_empty());
        out_b.textures_delta.clear();

        // Pass C: 2 Bodies Contextual Bar + Snap Popover hides Contextual Bar cleanly (no overlap!)
        app.selected_ids = vec![body_id, box2.id];
        assert!(app.has_contextual_action_bar());
        app.open_popover = Some(TopPopover::Snap);
        assert!(
            !app.has_contextual_action_bar(),
            "Snap popover must auto-hide contextual bar"
        );
        let mut out_c = ctx.run_ui(input.clone(), |ui| {
            let c = ui.ctx().clone();
            app.show_top_popovers(&c);
            app.show_viewport_nav_bar(&c);
        });
        assert!(!out_c.shapes.is_empty());
        out_c.textures_delta.clear();
        app.open_popover = None;

        // Pass D: Active Modal -> Quick Preset Chips in Command Assist + Live Modal Strip
        app.selected_ids = vec![body_id];
        app.start_modal_scale();
        let mut out_d = ctx.run_ui(input, |ui| {
            let c = ui.ctx().clone();
            let t = app.theme();
            app.show_command_assist_bar(&c);
            app.show_viewport_nav_bar(&c);
            paint_live_viewport_hud(&app, ui.painter(), &app.last_vp, rect, &t);
        });
        assert!(!out_d.shapes.is_empty());
        out_d.textures_delta.clear();
        app.cancel_modal(true);

        // Pass E: Generous & User-Resized Floating Side Panels (Browser Scene/Features/Assets + Inspector)
        app.inspector_pinned = true;
        app.ol_height = Some(620.0);
        app.ol_width = Some(300.0);
        app.insp_height = Some(540.0);
        app.insp_width = Some(320.0);
        for tab in [
            OutlinerTab::Scene,
            OutlinerTab::Features,
            OutlinerTab::Assets,
        ] {
            app.ol_tab = tab;
            let mut out_e = ctx.run_ui(
                egui::RawInput {
                    screen_rect: Some(rect),
                    ..Default::default()
                },
                |ui| {
                    let c = ui.ctx().clone();
                    app.show_app_bar(&c);
                    app.show_outliner(&c);
                    app.show_inspector(&c);
                },
            );
            assert!(
                !out_e.shapes.is_empty(),
                "Resized side panels ({tab:?}, {mode:?}) must render cleanly"
            );
            out_e.textures_delta.clear();
        }
        app.ol_height = None;
        app.ol_width = None;
        app.insp_height = None;
        app.insp_width = None;
    }

    // 7. Verify LMB Drag -> Marquee Box Select (no camera orbit) & MMB Drag -> Camera Orbit!
    app.selected_ids.clear();
    app.box_select_mode = false;
    let yaw_before = app.cam.yaw;
    let pitch_before = app.cam.pitch;
    let run_vp_frame = |app: &mut StudioApp, events: Vec<egui::Event>| {
        let mut out = ctx.run_ui(
            egui::RawInput {
                screen_rect: Some(rect),
                events,
                ..Default::default()
            },
            |ui| {
                let c = ui.ctx().clone();
                egui::CentralPanel::no_frame().show(ui, |ui| {
                    let r = ui.max_rect();
                    let resp = ui.allocate_rect(r, Sense::click_and_drag());
                    app.handle_viewport_input(&c, r, &resp);
                });
            },
        );
        out.textures_delta.clear();
    };
    // Warm up CentralPanel viewport rect so egui registers its hit-test area before pointer press
    run_vp_frame(
        &mut app,
        vec![egui::Event::PointerMoved(Pos2::new(200.0, 200.0))],
    );
    run_vp_frame(
        &mut app,
        vec![egui::Event::PointerButton {
            pos: Pos2::new(200.0, 200.0),
            button: egui::PointerButton::Primary,
            pressed: true,
            modifiers: egui::Modifiers::NONE,
        }],
    );
    run_vp_frame(
        &mut app,
        vec![egui::Event::PointerMoved(Pos2::new(340.0, 320.0))],
    );
    assert!(
        app.marquee_drag.is_some(),
        "LMB drag on canvas must start marquee box selection"
    );
    assert!(
        (app.cam.yaw - yaw_before).abs() < 1e-6 && (app.cam.pitch - pitch_before).abs() < 1e-6,
        "LMB drag must NOT orbit the camera"
    );
    run_vp_frame(
        &mut app,
        vec![egui::Event::PointerButton {
            pos: Pos2::new(340.0, 320.0),
            button: egui::PointerButton::Primary,
            pressed: false,
            modifiers: egui::Modifiers::NONE,
        }],
    );
    assert!(app.marquee_drag.is_none());

    // MMB drag must orbit the 3D camera directly
    run_vp_frame(
        &mut app,
        vec![egui::Event::PointerMoved(Pos2::new(500.0, 400.0))],
    );
    run_vp_frame(
        &mut app,
        vec![egui::Event::PointerButton {
            pos: Pos2::new(500.0, 400.0),
            button: egui::PointerButton::Middle,
            pressed: true,
            modifiers: egui::Modifiers::NONE,
        }],
    );
    run_vp_frame(
        &mut app,
        vec![egui::Event::PointerMoved(Pos2::new(620.0, 430.0))],
    );
    assert!(
        (app.cam.yaw - yaw_before).abs() > 0.05,
        "MMB drag must orbit the 3D camera directly"
    );
}

#[test]
fn a_box_selects_edges_faces_and_points() {
    let mut app = StudioApp::new_headless();
    assert!(app.exec_cmd(r#"{"op":"preset","preset":"empty"}"#, false));
    assert!(app.exec_cmd(
        r#"{"op":"create_box","w":4.0,"d":4.0,"h":2.0,"x":0,"y":0,"z":0}"#,
        true
    ));
    let box_id = app.doc.bodies.last().unwrap().id;
    let rect = Rect::from_min_size(Pos2::ZERO, Vec2::new(1280.0, 800.0));
    app.last_viewport_rect = rect;
    app.cam.frame_scene(&app.doc, &[box_id]);
    app.cam.dist = 14.0;
    app.last_vp = app.cam.view_proj(rect.width() / rect.height());

    // 1. Edge Mode (2): Full Window Marquee selects all 12 edges
    app.select_mode = SelectMode::Edge;
    app.apply_3d_marquee_selection(rect, Pos2::new(20.0, 20.0), Pos2::new(1260.0, 780.0), false);
    let pe = app
        .picked_edges
        .clone()
        .expect("Window marquee must select edges in Edge mode");
    assert_eq!(pe.body_id, box_id);
    assert_eq!(
        pe.edge_indices.len(),
        12,
        "Full window marquee over box must pick all 12 edges"
    );

    // Tight Crossing (R->L) marquee over one specific edge midpoint selects >= 1 edge
    let edge0 = app.doc.bodies[0].cache.edges_meta[0].clone();
    let (mid_sp, _) = project_to_screen(edge0.middle(), &app.last_vp, rect).unwrap();
    app.apply_3d_marquee_selection(
        rect,
        Pos2::new(mid_sp.x + 12.0, mid_sp.y - 12.0),
        Pos2::new(mid_sp.x - 12.0, mid_sp.y + 12.0),
        false,
    );
    let pe_cross = app
        .picked_edges
        .clone()
        .expect("Crossing marquee over edge midpoint must match");
    assert!(pe_cross.edge_indices.contains(&edge0.edge_index));

    // Shift additive marquee merges additional edge(s)
    let edge1 = app.doc.bodies[0].cache.edges_meta[1].clone();
    let (mid1, _) = project_to_screen(edge1.middle(), &app.last_vp, rect).unwrap();
    app.apply_3d_marquee_selection(
        rect,
        Pos2::new(mid1.x + 12.0, mid1.y - 12.0),
        Pos2::new(mid1.x - 12.0, mid1.y + 12.0),
        true,
    );
    let pe_merged = app.picked_edges.clone().unwrap();
    assert!(pe_merged.edge_indices.contains(&edge0.edge_index));
    assert!(pe_merged.edge_indices.contains(&edge1.edge_index));

    // They become curves.
    app.run_action("extract_edge_curve");
    assert!(!app.toast_err, "{}", app.toast);

    // 2. Face Mode (3): Window marquee selects multiple faces into PickedFace
    assert!(app.exec_cmd(r#"{"op":"preset","preset":"empty"}"#, false));
    assert!(app.exec_cmd(
        r#"{"op":"create_box","w":4.0,"d":4.0,"h":3.0,"x":0,"y":0,"z":0}"#,
        true
    ));
    let box2_id = app.doc.bodies.last().unwrap().id;
    app.cam.frame_scene(&app.doc, &[box2_id]);
    app.cam.dist = 14.0;
    app.last_vp = app.cam.view_proj(rect.width() / rect.height());
    app.select_mode = SelectMode::Face;
    app.apply_3d_marquee_selection(rect, Pos2::new(20.0, 20.0), Pos2::new(1260.0, 780.0), false);
    let pf = app
        .picked_face
        .clone()
        .expect("Window marquee must select faces in Face mode");
    assert_eq!(pf.body_id, box2_id);
    assert_eq!(
        pf.len(),
        6,
        "Full window marquee over box must capture all 6 planar faces"
    );

    // 3. CV Mode (1): Marquee selects multiple NURBS Curve CVs + moves all of them together!
    assert!(app.exec_cmd(r#"{"op":"preset","preset":"empty"}"#, false));
    assert!(app.exec_cmd(
        r#"{"op":"create_curve","kind":"spline","len":5.0,"amp":1.0}"#,
        true
    ));
    let cv_body_id = app.doc.bodies.last().unwrap().id;
    let orig_cvs = app.doc.bodies.last().unwrap().cache.cv_points.clone();
    assert!(orig_cvs.len() >= 3);
    app.cam.frame_scene(&app.doc, &[cv_body_id]);
    app.last_vp = app.cam.view_proj(rect.width() / rect.height());
    app.select_mode = SelectMode::Cv;
    app.apply_3d_marquee_selection(rect, Pos2::new(20.0, 20.0), Pos2::new(1260.0, 780.0), false);
    let pcv = app
        .picked_cv
        .clone()
        .expect("Window marquee must select CVs in CV mode");
    assert_eq!(pcv.body_id, cv_body_id);
    assert_eq!(
        pcv.len(),
        orig_cvs.len(),
        "Window marquee must select all curve CVs"
    );

    app.start_modal_move();
    if let Some(m) = &mut app.modal
        && let ModalKind::MoveCv { vec, .. } = &mut m.kind
    {
        *vec = DVec3::new(0.0, 0.0, 0.75);
    }
    app.confirm_modal();
    assert!(!app.toast_err, "Multi-CV move failed: {}", app.toast);
    let moved_cvs = &app.doc.bodies.last().unwrap().cache.cv_points;
    for (a, b) in orig_cvs.iter().zip(moved_cvs.iter()) {
        assert!(
            ((b.z - a.z) - 0.75).abs() < 1e-4,
            "Every marquee-selected CV must translate by +0.75 Z (got Δz={:.4})",
            b.z - a.z
        );
    }
}

/// Points go out of the surface, take their neighbours along and the step opens again.
#[test]
fn points_move_along_the_surface_and_the_step_opens_again() {
    let mut app = StudioApp::new_headless();
    app.exec_cmd(r#"{"op":"preset","preset":"surface_tools"}"#, true);
    let id = (app.doc.bodies.iter())
        .find(|b| b.name == "Panel A")
        .unwrap()
        .id;
    app.set_select_mode(SelectMode::Cv);
    let before = app.doc.body(id).unwrap().cache.cv_points.clone();
    app.picked_cv = Some(PickedCv::single(id, 9, before[9]));
    app.selected_ids = vec![id];
    app.start_modal_move();
    app.set_command_value("axis", 1.0);
    app.set_command_value("soft", 2.0);
    app.set_command_value("hold", 2.0);
    app.set_command_value("distance", 0.4);
    app.confirm_modal();
    assert!(!app.toast_err, "{}", app.toast);
    let after = app.doc.body(id).unwrap().cache.cv_points.clone();
    let far = |k: usize| (after[k] - before[k]).length();
    assert!((far(9) - 0.4).abs() < 1e-4, "{}", far(9));
    let moved = (0..after.len()).filter(|k| far(*k) > 1e-6).count();
    assert!(moved < after.len() && far(0) < 1e-9);

    // The step has its dialog back, with the same values.
    let step = app.doc.features.last().unwrap().id;
    app.reopen_feature(step);
    let spec = app.live_spec().unwrap();
    assert_eq!(spec.tool, "move_cv");
    for (key, value) in [
        ("axis", 1.0),
        ("soft", 2.0),
        ("hold", 2.0),
        ("distance", 0.4),
    ] {
        assert_eq!(spec.get(key).unwrap().value, value, "{key}");
    }
    app.set_command_value("distance", -0.2);
    app.confirm_live_command();
    assert!(!app.toast_err, "{}", app.toast);
    let again = app.doc.body(id).unwrap().cache.cv_points[9];
    assert!(((again - before[9]).length() - 0.2).abs() < 1e-4);

    // The arrow keys go on from there; another way is another step.
    app.picked_cv = Some(PickedCv::single(id, 9, again));
    app.start_modal_move();
    let steps = app.doc.features.len();
    for key in [
        egui::Key::ArrowUp,
        egui::Key::ArrowUp,
        egui::Key::ArrowRight,
    ] {
        app.step_points(key, false);
    }
    assert_eq!(app.doc.features.len(), steps + 1);
    let Some(ModalKind::MoveCv { value, .. }) = app.modal.as_ref().map(|m| &m.kind) else {
        panic!("the tool goes on");
    };
    assert!((value - app.snap.linear_step).abs() < 1e-9);
    app.cancel_modal(true);

    app.pick_more_points(More::AlongV);
    let row = app.picked_cv.as_ref().unwrap().len();
    app.pick_more_points(More::All);
    assert!(row > 1 && app.picked_cv.as_ref().unwrap().len() == before.len());
}

/// With an object selected only its points are there, and a click changes to another object.
#[test]
fn only_the_selected_object_shows_its_points() {
    let mut app = StudioApp::new_headless();
    app.exec_cmd(r#"{"op":"preset","preset":"surface_tools"}"#, true);
    let rect = Rect::from_min_size(Pos2::ZERO, Vec2::new(1480.0, 920.0));
    app.last_vp = app.cam.view_proj(rect.width() / rect.height());
    app.set_select_mode(SelectMode::Cv);
    let of = |app: &StudioApp, name: &str| {
        let b = app.doc.bodies.iter().find(|b| b.name == name).unwrap();
        let p = b.cache.cv_points[14];
        (b.id, project_to_screen(p, &app.last_vp, rect).unwrap().0)
    };
    let (a, at_a) = of(&app, "Panel A");
    let (b, at_b) = of(&app, "Panel B");
    assert_eq!(app.point_at(rect, at_a).unwrap().0, a);
    assert_eq!(app.point_at(rect, at_b).unwrap().0, b);
    app.selected_ids = vec![a];
    assert!(app.point_at(rect, at_a).is_some() && app.point_at(rect, at_b).is_none());
    app.handle_viewport_click(rect, Pos2::new(3.0, 3.0), false);
    assert!(app.selected_ids.is_empty() && app.point_at(rect, at_b).is_some());
}
