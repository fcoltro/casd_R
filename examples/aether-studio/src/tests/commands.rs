//! The commands of a document.

use std::f64::consts::PI;

use kernel_geom::ParametricCurve;
use kernel_math::DVec3;

use crate::curves::shape;
use crate::document::state::StudioDoc;
use crate::objects::kind::BodyKind;

/// The volume inside, negative if the faces look inwards.
fn mesh_signed_volume(c: &crate::objects::display::DisplayCache) -> f64 {
    let p = |i: u32| c.positions[i as usize];
    c.triangles
        .iter()
        .map(|&[a, b, c]| p(a).dot(p(b).cross(p(c))) / 6.0)
        .sum()
}

#[test]
fn groups_locks_isolation_and_moving_several() {
    let mut doc = StudioDoc::new();
    assert_eq!(doc.bodies.len(), 3);

    // 1. Outliner Group (`Ctrl+G`) & Ungroup (`Alt+G`)
    doc.execute_command(r#"{"op":"group","ids":[1,2],"name":"Housing"}"#)
        .expect("group succeeds");
    assert_eq!(doc.bodies[0].group.as_deref(), Some("Housing"));
    assert_eq!(doc.bodies[1].group.as_deref(), Some("Housing"));
    assert_eq!(doc.bodies[2].group, None);

    // 2. Lock / Unlock toggle
    doc.execute_command(r#"{"op":"set_locked","id":2,"locked":true}"#)
        .expect("set_locked succeeds");
    assert!(doc.bodies[1].locked);

    // 3. Isolate toggle (`.`): hides all non-selected, calling again restores all!
    doc.execute_command(r#"{"op":"isolate","ids":[1]}"#)
        .expect("isolate enters");
    assert!(doc.bodies[0].visible);
    assert!(!doc.bodies[1].visible);
    assert!(!doc.bodies[2].visible);
    doc.execute_command(r#"{"op":"isolate","ids":[1]}"#)
        .expect("isolate exits");
    assert!(doc.bodies.iter().all(|b| b.visible));

    // 4. Hide selected (`H`) & Unhide All (`Alt+H`)
    doc.execute_command(r#"{"op":"hide_selected","ids":[2,3]}"#)
        .expect("hide_selected succeeds");
    assert!(!doc.bodies[1].visible && !doc.bodies[2].visible);
    doc.execute_command(r#"{"op":"show_all"}"#)
        .expect("show_all succeeds");
    assert!(doc.bodies.iter().all(|b| b.visible));

    // 5. Multi-body modal translate / rotate / scale
    doc.execute_command(r#"{"op":"translate","ids":[1,2],"dx":0.5,"dy":0.0,"dz":0.0}"#)
        .expect("multi-body translate succeeds");
    doc.execute_command(r#"{"op":"rotate","ids":[1,2],"axis":"z","deg":15.0}"#)
        .expect("multi-body rotate succeeds");
    doc.execute_command(r#"{"op":"scale","ids":[1,2],"sx":1.1,"sy":1.1,"sz":1.1}"#)
        .expect("multi-body scale succeeds");

    // 7. Ungroup restores group = None
    doc.execute_command(r#"{"op":"ungroup","ids":[1,2]}"#)
        .expect("ungroup succeeds");
    assert!(doc.bodies[0].group.is_none() && doc.bodies[1].group.is_none());
}

#[test]
fn curves_cv_drag_mirror_arrays_pipe_assets_and_svg() {
    let mut doc = StudioDoc::new();
    doc.execute_command(r#"{"op":"preset","preset":"empty"}"#)
        .expect("clear scene");

    // 1. First-class 3D Curves (Slot, Circle, Spline, Helix) + Curvature Combs
    doc.execute_command(r#"{"op":"create_curve","kind":"slot","len":4.4,"w":1.4}"#)
        .expect("create slot curve");
    let slot_id = doc.bodies.last().unwrap().id;
    assert!(
        !doc.bodies.last().unwrap().cache.triangles.is_empty(),
        "closed slot emits clickable region mesh"
    );
    assert!(
        !doc.bodies.last().unwrap().cache.comb_lines.is_empty(),
        "curved slot emits curvature comb lines"
    );

    // The closed slot with its ends closes off a volume.
    doc.execute_command(&format!(
        r#"{{"op":"extrude_curve","id":{slot_id},"depth":1.5,"draft_deg":2.0}}"#
    ))
    .expect("extrude closed slot curve");
    assert!(doc.bodies.last().unwrap().cache.closed);
    // The curve is now in that object, so the next commands take a new one.
    doc.execute_command(r#"{"op":"create_curve","kind":"slot","len":4.4,"w":1.4}"#)
        .expect("create slot curve");
    let slot_id = doc.bodies.last().unwrap().id;

    // Offset Curve + Rebuild Curve + Bridge 2 Splines
    doc.execute_command(&format!(
        r#"{{"op":"offset_curve","id":{slot_id},"distance":0.35}}"#
    ))
    .expect("offset_curve succeeds");
    doc.execute_command(r#"{"op":"create_curve","kind":"spline","len":4.0,"amp":0.8,"oz":0.5}"#)
        .expect("create spline A");
    let sp_a = doc.bodies.last().unwrap().id;
    doc.execute_command(
        r#"{"op":"create_curve","kind":"spline","len":4.0,"amp":0.6,"ox":5.5,"oz":1.0}"#,
    )
    .expect("create spline B");
    let sp_b = doc.bodies.last().unwrap().id;
    doc.execute_command(&format!(
        r#"{{"op":"bridge_curves","ids":[{sp_a},{sp_b}],"tension":0.45}}"#
    ))
    .expect("bridge_curves succeeds");
    doc.execute_command(&format!(
        r#"{{"op":"rebuild_curve","id":{sp_a},"degree":3,"spans":5}}"#
    ))
    .expect("rebuild_curve succeeds");

    // Live 3D CV Drag Editing (`move_cv`) on Curve3D!
    let before_cv = doc
        .bodies
        .iter()
        .find(|b| b.id == sp_a)
        .unwrap()
        .cache
        .cv_points[2];
    doc.execute_command(&format!(
        r#"{{"op":"move_cv","id":{sp_a},"cv_index":2,"dx":0.0,"dy":0.25,"dz":0.75}}"#
    ))
    .expect("move_cv on Curve3D succeeds");
    let after_cv = doc
        .bodies
        .iter()
        .find(|b| b.id == sp_a)
        .unwrap()
        .cache
        .cv_points[2];
    assert!((after_cv.z - (before_cv.z + 0.75)).abs() < 1e-6);

    // Pipe (`P`) along 3D Spline -> exact Bishop-RMF NURBS Tube!
    doc.execute_command(&format!(
        r#"{{"op":"pipe","curve_id":{sp_a},"radius":0.32}}"#
    ))
    .expect("pipe");
    assert!(doc.bodies.last().unwrap().cache.closed, "it has ends");

    // Exact Mirror (`Alt+X`) which still looks outwards
    doc.execute_command(r#"{"op":"create_box","w":2.0,"d":2.0,"h":2.0,"x":3.0,"y":0.0,"z":0.0}"#)
        .expect("create box for mirror");
    let mbox_id = doc.bodies.last().unwrap().id;
    doc.execute_command(&format!(
        r#"{{"op":"mirror","ids":[{mbox_id}],"plane":"yz","keep_original":true}}"#
    ))
    .expect("mirror across YZ succeeds");
    let mirrored = doc.bodies.last().unwrap();
    assert!(mirrored.cache.closed);
    let volume = mesh_signed_volume(&mirrored.cache);
    assert!((volume - 8.0).abs() < 1e-9, "turned inside out: {volume}");

    // Rectangular, Radial & Curve Arrays!
    let pre_arr = doc.bodies.len();
    doc.execute_command(&format!(
        r#"{{"op":"array_linear","ids":[{mbox_id}],"count":3,"dx":2.5,"dy":0,"dz":0}}"#
    ))
    .expect("array_linear succeeds");
    assert_eq!(doc.bodies.len(), pre_arr + 2);
    doc.execute_command(&format!(
        r#"{{"op":"array_radial","ids":[{mbox_id}],"count":4,"axis":"z","total_deg":360}}"#
    ))
    .expect("array_radial succeeds");
    assert_eq!(doc.bodies.len(), pre_arr + 5);
    doc.execute_command(&format!(
        r#"{{"op":"array_curve","ids":[{mbox_id},{sp_b}],"count":4}}"#
    ))
    .expect("array_curve succeeds");
    assert_eq!(doc.bodies.len(), pre_arr + 9);

    // Assets: Save custom asset + Re-spawn + Delete custom
    doc.execute_command(&format!(
        r#"{{"op":"save_asset","id":{mbox_id},"name":"Custom Block","category":"User"}}"#
    ))
    .expect("save custom asset");
    let saved_key = doc.custom_assets[0].key.clone();
    doc.execute_command(&format!(
        r#"{{"op":"spawn_asset","key":"{saved_key}","x":-4,"y":5,"z":0}}"#
    ))
    .expect("spawn saved user asset");
    doc.execute_command(&format!(r#"{{"op":"delete_asset","key":"{saved_key}"}}"#))
        .expect("delete custom asset");

    // Hidden-Line 2D Technical Vector Drawing (.SVG) Export!
    let (_, svg) = doc
        .export_svg(None, 0.72, 0.48, true)
        .expect("export_svg succeeds");
    assert!(svg.contains("<svg "), "missing svg root");
    assert!(
        svg.contains(r#"id="visible-lines""#),
        "missing visible-lines layer"
    );
    assert!(
        svg.contains(r#"id="hidden-lines""#),
        "missing occluded dashed hidden-lines layer"
    );
}

#[test]
fn loft_sweep_square_xnurbs_thicken_and_combs() {
    let mut doc = StudioDoc::new();
    doc.execute_command(r#"{"op":"preset","preset":"surfacing"}"#)
        .expect("load surfacing showcase preset");
    assert!(
        doc.bodies.len() >= 5,
        "surfacing preset has 3 curves and 2 patches"
    );

    // 1. Loft the 3 selected curves -> Exact NURBS Surface with analytical curvature combs!
    let sections: Vec<u64> = doc.bodies[..3].iter().map(|b| b.id).collect();
    let loft_msg = doc
        .execute_command(&format!(r#"{{"op":"loft","ids":{sections:?}}}"#))
        .expect("loft 3 curves succeeds");
    assert!(
        loft_msg.contains("through 3 curves"),
        "loft_msg = {loft_msg}"
    );
    let loft_id = doc.bodies.last().unwrap().id;
    assert!(
        !doc.bodies.last().unwrap().cache.comb_lines.is_empty(),
        "Loft NURBS surface must generate auto-scale analytical curvature combs"
    );

    // 2. Live 3D CV editing on a NURBS surface (`move_cv`) + Thicken into 6-patch closed NURBS shell + Unjoin + Re-Join!
    doc.execute_command(&format!(
        r#"{{"op":"move_cv","id":{loft_id},"cv_index":4,"dx":0,"dy":0,"dz":0.6}}"#
    ))
    .expect("move_cv on NURBS surface succeeds");
    doc.execute_command(&format!(
        r#"{{"op":"thicken","id":{loft_id},"thickness":0.25}}"#
    ))
    .expect("thicken NURBS sheet succeeds");
    assert!(doc.bodies.last().unwrap().cache.closed);
    let thick_id = doc.bodies.last().unwrap().id;
    let (_, step_thick) = doc
        .export_step(Some(thick_id))
        .expect("thickened NURBS exports to STEP AP242");
    assert!(step_thick.contains("B_SPLINE_SURFACE"));
    let pre_unjoin = doc.bodies.len();
    doc.execute_command(&format!(r#"{{"op":"unjoin_body","id":{thick_id}}}"#))
        .expect("unjoin 6-patch NURBS succeeds");
    assert_eq!(doc.bodies.len(), pre_unjoin + 5);
    let last_two: Vec<u64> = doc.bodies[doc.bodies.len() - 2..]
        .iter()
        .map(|b| b.id)
        .collect();
    doc.execute_command(&format!(
        r#"{{"op":"join_bodies","ids":[{},{}]}}"#,
        last_two[0], last_two[1]
    ))
    .expect("join 2 NURBS sheets succeeds");

    // 3. 1-Rail & 2-Rail Sweep + Square Coons Patch
    let p = |x: f64, y: f64| DVec3::new(x, y, 0.3 * x * y);
    let sides = [
        [p(0.0, 0.0), p(4.0, 0.0)],
        [p(0.0, 3.0), p(4.0, 3.0)],
        [p(0.0, 0.0), p(0.0, 3.0)],
        [p(4.0, 0.0), p(4.0, 3.0)],
    ]
    .map(|e| {
        doc.add_body(
            "Side",
            BodyKind::Curve3D {
                curve: shape::through(&e, 1).unwrap(),
                closed: false,
            },
        )
    });
    for (op, ids) in [("sweep", &sides[..3]), ("square_patch", &sides)] {
        doc.execute_command(&format!(r#"{{"op":"{op}","ids":{ids:?}}}"#))
            .unwrap_or_else(|e| panic!("{op}: {e}"));
        let c = &doc.bodies.last().unwrap().cache;
        assert!(
            (c.aabb_max - p(4.0, 3.0)).length() < 1e-6,
            "{op}: {:?}",
            c.aabb_max
        );
    }

    // 4. Adaptive 4-sided xNURBS + Genuine 5-sided Ribbon xNURBS + Live Bubble Sculpt
    let xn4 = doc
        .execute_command(
            r#"{"op":"xnurbs_patch","sides":4,"continuity":"G2","bubble":0.5,"tension":0.55}"#,
        )
        .expect("4-sided adaptive xNURBS succeeds");
    assert!(xn4.contains("G2"), "xn4 = {xn4}");
    let xn5 = doc
        .execute_command(
            r#"{"op":"xnurbs_patch","sides":5,"continuity":"G2","bubble":0.65,"tension":0.50}"#,
        )
        .expect("5-sided Várady-Salvi-Vaitkus xNURBS succeeds");
    assert!(
        matches!(doc.bodies.last().unwrap().kind, BodyKind::MultiSided { .. }),
        "xn5 = {xn5}"
    );
    let xn5_id = doc.bodies.last().unwrap().id;
    doc.execute_command(&format!(
        r#"{{"op":"update_multisided","id":{xn5_id},"bubble":0.95,"fullness":0.62}}"#
    ))
    .expect("live update_multisided sculpt succeeds");
    doc.execute_command(&format!(
        r#"{{"op":"move_cv","id":{xn5_id},"cv_index":0,"dx":0,"dy":0,"dz":0.2}}"#
    ))
    .expect("live CV drag on MultiSided bubble center succeeds");

    // 6. Symmetric & Collinear Class-A Edge Align modes
    doc.execute_command(
        r#"{"op":"create_class_a","crown_a":0.4,"crown_b":-0.7,"continuity":"G2","fair":true}"#,
    )
    .expect("create_class_a succeeds");
    let ca_id = doc.bodies.last().unwrap().id;
    doc.execute_command(&format!(
        r#"{{"op":"align_class_a","id":{ca_id},"continuity":"G3","mode":"symmetric","fair":true}}"#
    ))
    .expect("symmetric Class-A edge align succeeds");
    doc.execute_command(&format!(
        r#"{{"op":"align_class_a","id":{ca_id},"continuity":"G2","mode":"collinear","fair":true}}"#
    ))
    .expect("collinear Class-A edge align succeeds");
}

#[test]
fn curve_commands_arrays_mirrors_patches_and_measures() {
    let mut doc = StudioDoc::new();
    doc.execute_command(r#"{"op":"preset","preset":"empty"}"#)
        .unwrap();

    // Edges become curves
    doc.execute_command(r#"{"op":"create_box","w":3.0,"d":3.0,"h":2.5,"x":0.0,"y":8.0,"z":0.0}"#)
        .unwrap();
    let dbox_id = doc.bodies.last().unwrap().id;
    let ext_c_msg = doc
        .execute_command(&format!(
            r#"{{"op":"extract_edge_curve","id":{dbox_id},"edges":[0,1]}}"#
        ))
        .expect("extract_edge_curve succeeds");
    assert!(
        matches!(doc.bodies.last().unwrap().kind, BodyKind::Curve3D { .. }),
        "{ext_c_msg}"
    );

    // 4. Open Curve Extrude -> Ruled NURBS Sheet + Split Curve -> Join Curves + Flip Curve
    doc.execute_command(r#"{"op":"create_curve","kind":"arc","r":2.0,"sweep_deg":120}"#)
        .unwrap();
    let arc_id = doc.bodies.last().unwrap().id;
    doc.execute_command(&format!(
        r#"{{"op":"extrude_curve","id":{arc_id},"depth":2.0}}"#
    ))
    .expect("open curve extrude into ruled NURBS sheet must succeed!");
    let sheet = doc.bodies.last().unwrap();
    assert!(sheet.kind.faces().len() == 1 && !sheet.cache.closed);
    doc.execute_command(r#"{"op":"create_curve","kind":"arc","r":2.0,"sweep_deg":120}"#)
        .unwrap();
    let arc_id = doc.bodies.last().unwrap().id;

    // Offset open curve on VERTICAL XZ plane (previously hardcoded DVec3::Z!)
    doc.execute_command(
        r#"{"op":"create_curve","kind":"arc","r":2.0,"sweep_deg":90,"nx":0,"ny":1,"nz":0}"#,
    )
    .unwrap();
    let xz_arc_id = doc.bodies.last().unwrap().id;
    doc.execute_command(&format!(
        r#"{{"op":"offset_curve","id":{xz_arc_id},"distance":0.4}}"#
    ))
    .expect("offset open curve in vertical XZ CPlane succeeds");
    let off_xz = doc.bodies.last().unwrap();
    // Every point of the offset curve on XZ plane must stay in y ≈ 0 (NOT kicked out along Y)!
    if let BodyKind::Curve3D { curve, .. } = &off_xz.kind {
        let p_mid = curve.evaluate(0.5).point;
        assert!(
            p_mid.y.abs() < 1e-3,
            "XZ open curve offset left its plane! p_mid={p_mid:?}"
        );
    }

    // Offset closed degree-1 rectangle must stay exact degree-1 sharp polygon!
    doc.execute_command(r#"{"op":"create_curve","kind":"rect","w":4.0,"h":2.0}"#)
        .unwrap();
    let rect_cid = doc.bodies.last().unwrap().id;
    doc.execute_command(&format!(
        r#"{{"op":"offset_curve","id":{rect_cid},"distance":0.5}}"#
    ))
    .expect("sharp polygon offset succeeds");
    if let BodyKind::Curve3D { curve, closed } = &doc.bodies.last().unwrap().kind {
        assert!(
            *closed && curve.degree() == 1,
            "closed rect offset must stay degree-1 sharp polygon"
        );
    }

    // Split -> Flip -> Join curves back together
    doc.execute_command(&format!(r#"{{"op":"split_curve","id":{arc_id},"t":0.5}}"#))
        .unwrap();
    let arc_b_id = doc.bodies.last().unwrap().id;
    doc.execute_command(&format!(r#"{{"op":"flip_curve","ids":[{arc_b_id}]}}"#))
        .unwrap();
    let join_msg = doc
        .execute_command(&format!(
            r#"{{"op":"join_curves","ids":[{arc_id},{arc_b_id}]}}"#
        ))
        .expect("join_curves after split & flip succeeds");
    assert!(join_msg.contains("Joined 2 curves"), "join_msg={join_msg}");

    // 5. A revolved curve
    doc.execute_command(r#"{"op":"create_curve","kind":"rect","w":1.0,"h":2.0,"ox":2.0,"oy":0.0,"oz":1.0,"nx":0,"ny":1,"nz":0}"#).unwrap();
    let prof_cid = doc.bodies.last().unwrap().id;
    doc.execute_command(&format!(
        r#"{{"op":"revolve_curve","id":{prof_cid},"axis":"z","angle_deg":360,"solid":true}}"#
    ))
    .expect("revolve_curve succeeds");
    let ring = doc.bodies.last().unwrap();
    assert!(ring.cache.closed);
    // The area of the profile along the way of its middle.
    let volume = doc.measure_selection(&[ring.id], None).volume.unwrap();
    assert!((volume - 2.0 * 2.0 * PI * 2.0).abs() < 0.1, "{volume}");

    // 6. Bishop-Frame Array Curve must ROTATE instances along a 90° curved arc!
    doc.execute_command(r#"{"op":"create_box","w":1.6,"d":0.3,"h":0.3,"x":0.0,"y":0.0,"z":0.0}"#)
        .unwrap();
    let bar_id = doc.bodies.last().unwrap().id;
    doc.execute_command(r#"{"op":"create_curve","kind":"arc","r":4.0,"sweep_deg":90}"#)
        .unwrap();
    let path_arc_id = doc.bodies.last().unwrap().id;
    doc.execute_command(&format!(
        r#"{{"op":"array_curve","ids":[{bar_id},{path_arc_id}],"count":3}}"#
    ))
    .expect("Bishop-frame curve array succeeds");
    let inst0 = &doc.bodies[doc.bodies.len() - 3];
    let inst_last = doc.bodies.last().unwrap();
    let dim0 = inst0.cache.aabb_max - inst0.cache.aabb_min;
    let dim_last = inst_last.cache.aabb_max - inst_last.cache.aabb_min;
    // Over a 90° turn, X and Y extents of the elongated bar swap (proving real Bishop rotation!)
    assert!(
        (dim0.x - dim_last.x).abs() > 0.8 && (dim0.y - dim_last.y).abs() > 0.8,
        "Curve Array must rotate instances into Bishop frame! dim0={dim0:?}, dim_last={dim_last:?}"
    );

    use kernel_geom::ParametricSurface as _;
    // 7. Mirror NURBS surface preserves outward normal direction (does NOT flip inside-out!)
    let (sheet, normal) = doc
        .bodies
        .iter()
        .find_map(|b| match b.kind.faces().as_slice() {
            [f] => Some((b.id, f.surface.evaluate(0.5, 0.5).normal().unwrap())),
            _ => None,
        })
        .unwrap();
    doc.execute_command(&format!(
        r#"{{"op":"mirror","ids":[{sheet}],"plane":"yz","keep_original":true}}"#
    ))
    .unwrap();
    let mirrored = doc.bodies.last().unwrap().kind.faces()[0].clone();
    let got = mirrored.surface.evaluate(0.5, 0.5).normal().unwrap();
    assert!(
        got.dot(DVec3::new(-normal.x, normal.y, normal.z)) > 0.99,
        "{got:?} {normal:?}"
    );

    // 8. Real-Curve xNURBS Patch across 4 actual user curves!
    doc.execute_command(r#"{"op":"preset","preset":"empty"}"#)
        .unwrap();
    let make_edge_curve = |doc: &mut StudioDoc, a: DVec3, b: DVec3| -> u64 {
        let mid = (a + b) * 0.5 + DVec3::new(0.0, 0.0, 0.3);
        let c = shape::through(&[a, mid, b], 2).unwrap();
        doc.add_body(
            "Edge",
            BodyKind::Curve3D {
                curve: c,
                closed: false,
            },
        )
    };
    let p0 = DVec3::new(-2.0, -2.0, 0.0);
    let p1 = DVec3::new(2.0, -2.0, 0.0);
    let p2 = DVec3::new(2.0, 2.0, 0.0);
    let p3 = DVec3::new(-2.0, 2.0, 0.0);
    let c0 = make_edge_curve(&mut doc, p0, p1);
    let c1 = make_edge_curve(&mut doc, p1, p2);
    let c2 = make_edge_curve(&mut doc, p2, p3);
    let c3 = make_edge_curve(&mut doc, p3, p0);
    let xn_msg = doc
            .execute_command(&format!(
                r#"{{"op":"xnurbs_patch","ids":[{c0},{c1},{c2},{c3}],"continuity":"G2","bubble":0.4,"tension":0.55}}"#
            ))
            .expect("xNURBS fit across 4 real user boundary curves succeeds");
    assert!(xn_msg.contains("4 user boundary curves"), "xn_msg={xn_msg}");

    // 9. Exact Mass Properties & Measurement
    doc.execute_command(r#"{"op":"create_box","w":2.0,"d":3.0,"h":4.0,"x":0.0,"y":0.0,"z":0.0}"#)
        .unwrap();
    let mb1 = doc.bodies.last().unwrap().id;
    doc.execute_command(r#"{"op":"create_box","w":2.0,"d":3.0,"h":4.0,"x":5.0,"y":0.0,"z":0.0}"#)
        .unwrap();
    let mb2 = doc.bodies.last().unwrap().id;
    let m1 = doc.measure_selection(&[mb1], None);
    assert!((m1.volume.unwrap() - 24.0).abs() < 1e-4);
    assert!((m1.surface_area.unwrap() - 52.0).abs() < 1e-4);
    let m12 = doc.measure_selection(&[mb1, mb2], None);
    assert!((m12.pair_distance.unwrap() - 5.0).abs() < 1e-4);
    assert!((m12.pair_min_clearance.unwrap() - 3.0).abs() < 1e-4);
}
