//! Body panels from nothing: the car fender of the sample scenes.

use super::mouse::named;
use super::*;
use crate::app::state::StudioApp;

/// The largest gap between the ends of a surface and another one that it runs into, and the
/// largest angle there in degrees.
fn seam(doc: &StudioDoc, [from, to]: [&str; 2]) -> [f64; 2] {
    let a = &faces(doc, named(doc, from))[0].surface;
    let b = &faces(doc, named(doc, to))[0].surface;
    let near = NearestOn::new(b);
    let (u, v) = (a.domain_u(), a.domain_v());
    let side = |k: usize, t: f64| match k {
        0 => a.evaluate(u.0, v.0 + (v.1 - v.0) * t),
        1 => a.evaluate(u.1, v.0 + (v.1 - v.0) * t),
        2 => a.evaluate(u.0 + (u.1 - u.0) * t, v.0),
        _ => a.evaluate(u.0 + (u.1 - u.0) * t, v.1),
    };
    let off = |k: usize| {
        (0..=60).fold([0.0_f64; 2], |most, i| {
            let e = side(k, f64::from(i) / 60.0);
            let (q, p) = near.find(e.point);
            let n = b.evaluate(q.x, q.y).normal().unwrap();
            let turn = n.cross(e.normal().unwrap()).length().asin().to_degrees();
            [most[0].max((p - e.point).length()), most[1].max(turn)]
        })
    };
    (0..4)
        .map(off)
        .min_by(|x, y| x[0].total_cmp(&y[0]))
        .unwrap()
}

fn is_whole(doc: &StudioDoc) {
    for f in &doc.features {
        assert!(!f.status.is_error(), "{}: {:?}", f.op, f.status);
        assert!(!f.name.contains("WARNING"), "{}", f.name);
    }
    for pair in [
        ["Shoulder", "Side"],
        ["Shoulder", "Top"],
        ["Arch Lip", "Side"],
        ["Side", "Nose"],
        ["Shoulder", "Nose"],
        ["Top", "Nose"],
    ] {
        let [gap, turn] = seam(doc, pair);
        assert!(gap < 2e-4 && turn < 0.1, "{pair:?}: {gap:.1e}, {turn:.3}°");
    }
    let [gap, _] = seam(doc, ["Arch Flange", "Arch Lip"]);
    assert!(gap < 1e-4, "flange: {gap:.1e}");
}

#[test]
fn a_car_fender_from_nothing_stays_whole_when_a_panel_moves() {
    let mut doc = StudioDoc::new();
    doc.load_preset("fender").unwrap();
    is_whole(&doc);
    let [gap, turn] = seam(&doc, ["Door", "Side"]);
    assert!(gap < 1e-4 && turn < 0.05, "door: {gap:.1e}, {turn:.3}°");
    for (name, by) in [
        ("Side", r#""dx":0,"dy":0.05,"dz":0.08"#),
        ("Top", r#""dx":0,"dy":0,"dz":0.1"#),
    ] {
        let id = named(&doc, name);
        let said = run(&mut doc, &format!(r#"{{"op":"translate","id":{id},{by}}}"#));
        assert!(!said.contains("cannot follow"), "{said}");
        is_whole(&doc);
    }
}

#[test]
fn what_is_made_from_an_edge_follows_also_after_its_dialog() {
    let mut app = StudioApp::new_headless();
    app.exec_cmd(r#"{"op":"preset","preset":"empty"}"#, false);
    let mut run = |json: &str| {
        app.exec_cmd(json, false);
        assert!(!app.toast_err, "{json}: {}", app.toast);
        app.doc.bodies.last().unwrap().id
    };
    let line =
        run(r#"{"op":"create_curve","kind":"polyline","points3":[0,0,0,4,0,0],"closed":false}"#);
    let sheet = run(&format!(
        r#"{{"op":"extrude_curve","id":{line},"depth":3,"dir_x":0,"dir_y":1,"dir_z":0}}"#
    ));
    let edge = run(&format!(
        r#"{{"op":"extract_edge_curve","id":{sheet},"at":[0,0.5,1],"edges":[0],"live":true}}"#
    ));
    let wall = run(&format!(
        r#"{{"op":"extrude_curve","id":{edge},"depth":1,"dir_x":0,"dir_y":0,"dir_z":1}}"#
    ));
    // The line itself is not an edge of anything.
    assert!(app.doc.follows(sheet).is_none() && app.doc.follows(wall).is_some());
    let step = app.doc.features.last().unwrap().id;
    app.reopen_feature(step);
    app.set_command_value("depth", 2.0);
    app.confirm_live_command();
    assert!(!app.toast_err, "{}", app.toast);
    assert!(app.doc.follows(wall).is_some());
    app.exec_cmd(
        &format!(r#"{{"op":"translate","id":{sheet},"dx":0,"dy":0,"dz":5}}"#),
        false,
    );
    let b = app.doc.bodies.iter().find(|b| b.id == wall).unwrap();
    let (low, high) = (b.cache.aabb_min.z, b.cache.aabb_max.z);
    assert!(
        (low - 5.0).abs() < 1e-6 && (high - 7.0).abs() < 1e-6,
        "{low} {high}"
    );
}
