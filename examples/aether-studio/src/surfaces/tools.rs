//! NURBS surface tools on the bodies of a document: surface fillet, freeform blend, tubular offset,
//! corner blend and energy patch. They run as `StudioDoc` commands, so undo, the feature history
//! and the command palette treat them like every other operation.

use kernel_class_a::Continuity;
use kernel_geom::{NurbsCurve, NurbsSurface};
use kernel_math::DVec3;

use crate::document::json::{json_f64, json_str};
use crate::document::state::StudioDoc;
use crate::objects::kind::BodyKind;
use crate::surfaces::blends::{
    run_corner_blend, run_freeform_blend, run_surface_fillet, run_tube_offset,
};
use crate::surfaces::edges::picked;
use crate::surfaces::energy::run_energy_patch;

/// Commands handled by [`run`].
pub const OPS: [&str; 5] = [
    "surface_fillet",
    "freeform_blend",
    "tube_offset",
    "corner_blend",
    "fill_surface",
];

pub(crate) fn parse_continuity(json: &str, key: &str) -> Result<Continuity, String> {
    match json_str(json, key, "G2").as_str() {
        "G0" => Ok(Continuity::G0),
        "G1" => Ok(Continuity::G1),
        "G2" => Ok(Continuity::G2),
        "G3" => Ok(Continuity::G3),
        other => Err(format!("Unknown continuity '{other}'")),
    }
}

pub(crate) fn positive(json: &str, key: &str, default: f64) -> Result<f64, String> {
    let x = json_f64(json, key, default);
    if x.is_finite() && x > 0.0 {
        Ok(x)
    } else {
        Err(format!("'{key}' must be larger than zero"))
    }
}

/// A distance or an angle that should be nothing, for a message.
pub(crate) fn off(value: f64) -> String {
    match value.abs() {
        x if x < 1e-6 => "0".into(),
        x if x < 1e-3 => format!("{value:.6}"),
        x if x < 1.0 => format!("{value:.4}"),
        _ => format!("{value:.2}"),
    }
}

/// Said after the message when a result misses its tolerances.
pub(crate) fn verdict(converged: bool) -> &'static str {
    if converged {
        ""
    } else {
        " · WARNING: outside tolerance, check with Evaluate"
    }
}

/// Runs one of [`OPS`]. The document is unchanged if it fails.
pub fn run(doc: &mut StudioDoc, op: &str, json: &str) -> Result<String, String> {
    let picks = picked(doc, json)?;
    match op {
        "surface_fillet" => run_surface_fillet(doc, &picks, json),
        "freeform_blend" => run_freeform_blend(doc, &picks, json),
        "tube_offset" => run_tube_offset(doc, &picks, json),
        "corner_blend" => run_corner_blend(doc, &picks, json),
        "fill_surface" => run_energy_patch(doc, &picks, json),
        _ => Err(format!("Unknown surface tool '{op}'")),
    }
}

/// Sample scene with something to try each tool on: an inner corner, two panels with a gap and a
/// curve on one of them, and a frame of curves.
pub fn sample_scene() -> Vec<(String, BodyKind)> {
    let v = DVec3::new;
    // Sheet from `o` spanned by `a` and `b`. Its middle is pulled towards `bulge`, while it leaves
    // its edges flat, so that fillets end square at them.
    let sheet = |o: DVec3, a: DVec3, b: DVec3, bulge: DVec3| {
        let knots = [[0.0; 6], [1.0; 6]].concat();
        let points: Vec<DVec3> = (0..36)
            .map(|k| {
                let (i, j) = (k / 6, k % 6);
                let inner = (2..4).contains(&i) && (2..4).contains(&j);
                let p = o + a * (f64::from(i) / 5.0) + b * (f64::from(j) / 5.0);
                if inner { p + bulge } else { p }
            })
            .collect();
        NurbsSurface::new(5, 5, knots.clone(), knots, 6, 6, &points, &[1.0; 36])
    };
    let mut out = Vec::new();
    let mut add = |name: &str, s: &Result<NurbsSurface, _>| {
        if let Ok(s) = s {
            out.push((name.to_string(), BodyKind::surface(s.clone())));
        }
    };
    let o = v(-6.0, -2.0, 0.0);
    let (x, y, z) = (v(4.0, 0.0, 0.0), v(0.0, 4.0, 0.0), v(0.0, 0.0, 3.0));
    add("Corner Floor", &sheet(o, x, y, v(0.0, 0.0, 0.6)));
    add("Corner Wall 1", &sheet(o, y, z, v(0.6, 0.0, 0.0)));
    add("Corner Wall 2", &sheet(o, z, x, v(0.0, 0.6, 0.0)));
    let panel = sheet(v(0.0, -2.0, 0.0), v(2.5, 0.0, 0.0), y, v(0.0, 0.0, 1.2));
    add("Panel A", &panel);
    add(
        "Panel B",
        &sheet(v(4.5, -2.0, 1.2), v(2.5, 0.0, 0.0), y, v(0.0, 0.0, 1.2)),
    );
    if let Some(curve) = panel.ok().and_then(|p| p.extract_iso_u(0.5).ok()) {
        out.push((
            "Curve on Panel A".into(),
            BodyKind::Curve3D {
                curve,
                closed: false,
            },
        ));
    }
    let corner = |k: u32| {
        let a = std::f64::consts::TAU * f64::from(k % 5) / 5.0;
        v(
            3.5 + 1.8 * a.cos(),
            -5.0 + 1.8 * a.sin(),
            0.5 + 0.4 * f64::from(k % 5 % 2),
        )
    };
    for k in 0..5 {
        let (a, b) = (corner(k), corner(k + 1));
        let middle = (a + b) * 0.5 + v(0.0, 0.0, 0.5);
        let knots = vec![0.0, 0.0, 0.0, 1.0, 1.0, 1.0];
        if let Ok(curve) = NurbsCurve::new(2, knots, &[a, middle, b], &[1.0; 3]) {
            out.push((
                format!("Frame {}", k + 1),
                BodyKind::Curve3D {
                    curve,
                    closed: false,
                },
            ));
        }
    }
    out
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::surfaces::energy::EdgePick;
    use kernel_diag::EvalFace;
    use kernel_geom::ParametricSurface;
    use kernel_geom::{EdgeSide, TrimmedNurbsSurface};
    use kernel_math::DVec2;

    use crate::analysis::evaluate::{EvaluateOptions, Measurement, evaluate};
    use crate::app::options::CreateTool;
    use crate::app::state::StudioApp;
    use crate::app::workbench::LengthUnit;
    use crate::surfaces::edges::edges;

    fn v(x: f64, y: f64, z: f64) -> DVec3 {
        DVec3::new(x, y, z)
    }

    /// Flat rectangle from `o` spanned by `a` and `b`.
    fn flat(o: DVec3, a: DVec3, b: DVec3) -> NurbsSurface {
        let k = vec![0.0, 0.0, 1.0, 1.0];
        NurbsSurface::new(
            1,
            1,
            k.clone(),
            k,
            2,
            2,
            &[o, o + b, o + a, o + a + b],
            &[1.0; 4],
        )
        .unwrap()
    }

    fn polyline(a: DVec3, b: DVec3) -> NurbsCurve {
        NurbsCurve::new(1, vec![0.0, 0.0, 1.0, 1.0], &[a, b], &[1.0; 2]).unwrap()
    }

    fn empty() -> StudioDoc {
        let mut doc = StudioDoc::new();
        doc.bodies.clear();
        doc
    }

    fn add(doc: &mut StudioDoc, s: NurbsSurface) -> u64 {
        doc.add_body("Sheet", BodyKind::surface(s))
    }

    fn add_curve(doc: &mut StudioDoc, curve: NurbsCurve) -> u64 {
        doc.add_body(
            "Curve",
            BodyKind::Curve3D {
                curve,
                closed: false,
            },
        )
    }

    fn command(doc: &mut StudioDoc, op: &str, ids: &[u64], rest: &str) -> Result<String, String> {
        let ids = StudioApp::ids_json(ids);
        doc.execute_command(&format!(r#"{{"op":"{op}","ids":{ids}{rest}}}"#))
    }

    fn faces(doc: &StudioDoc, id: u64) -> Vec<TrimmedNurbsSurface> {
        doc.bodies[doc.find_idx(id).unwrap()].kind.faces()
    }

    fn last(doc: &StudioDoc) -> u64 {
        doc.bodies.last().unwrap().id
    }

    /// Floor and wall meeting along the y axis.
    fn floor_and_wall(doc: &mut StudioDoc) -> [u64; 2] {
        let floor = add(doc, flat(DVec3::ZERO, v(4.0, 0.0, 0.0), v(0.0, 4.0, 0.0)));
        [
            floor,
            add(doc, flat(DVec3::ZERO, v(0.0, 4.0, 0.0), v(0.0, 0.0, 4.0))),
        ]
    }

    fn graded(doc: &StudioDoc, ids: &[u64], target: Continuity) -> Vec<(String, bool)> {
        let options = EvaluateOptions {
            target,
            ..Default::default()
        };
        let e = evaluate(
            doc,
            ids,
            Measurement::Continuity,
            &options,
            LengthUnit::default(),
        )
        .unwrap();
        e.meetings
            .iter()
            .map(|m| (format!("{:?} {:?}", m.names, m.readings), m.good))
            .collect()
    }

    #[test]
    fn surface_fillet_trims_both_sides_and_undoes() {
        for (section, level) in [
            ("linear", Continuity::G0),
            ("circular", Continuity::G1),
            ("g1", Continuity::G1),
            ("g2", Continuity::G2),
            ("g3", Continuity::G3),
        ] {
            let mut doc = empty();
            let ids = floor_and_wall(&mut doc);
            let rest = format!(r#","section":"{section}","r_start":0.5,"form":1.3"#);
            let msg = command(&mut doc, "surface_fillet", &ids, &rest).unwrap();
            assert!(
                !msg.contains("WARNING") && !msg.contains("not trimmed"),
                "{msg}"
            );
            for id in ids {
                assert!(matches!(&faces(&doc, id)[..], [f] if !f.is_whole()));
            }
            let fillet = last(&doc);
            for id in ids {
                let seams = graded(&doc, &[id, fillet], level);
                assert!(
                    !seams.is_empty() && seams.iter().all(|s| s.1),
                    "{section}: {seams:?}"
                );
            }
            doc.execute_command(r#"{"op":"undo"}"#).unwrap();
            assert_eq!(doc.bodies.len(), 2);
            assert!(matches!(&faces(&doc, ids[0])[..], [f] if f.is_whole()));
        }
    }

    #[test]
    fn every_tool_works_on_the_sample_scene() {
        let mut doc = StudioDoc::new();
        doc.load_preset("surface_tools").unwrap();
        let id = |name: &str| doc.bodies.iter().find(|b| b.name == name).unwrap().id;
        let walls = ["Corner Floor", "Corner Wall 1", "Corner Wall 2"].map(id);
        let [a, b, curve] = ["Panel A", "Panel B", "Curve on Panel A"].map(id);
        let frame: Vec<u64> = (1..=5).map(|k| id(&format!("Frame {k}"))).collect();
        let mut ok = |op: &str, ids: &[u64], rest: &str| {
            let msg = command(&mut doc, op, ids, rest).unwrap();
            assert!(
                !msg.contains("WARNING") && !msg.contains("not trimmed"),
                "{msg}"
            );
            last(&doc)
        };
        let mut corner = Vec::new();
        for (i, j) in [(0, 1), (1, 2), (2, 0)] {
            corner.push(ok(
                "surface_fillet",
                &[walls[i], walls[j]],
                r#","r_start":0.5,"trim":false"#,
            ));
        }
        corner.extend(walls);
        ok("corner_blend", &corner, r#","continuity":"G1""#);
        ok("surface_fillet", &walls[..2], r#","r_start":0.5"#);
        ok("freeform_blend", &[a, b], "");
        ok("tube_offset", &[a, curve], r#","trim":true"#);
        ok("fill_surface", &frame, "");
    }

    #[test]
    fn a_fillet_that_does_not_fit_changes_nothing() {
        let mut doc = empty();
        let ids = floor_and_wall(&mut doc);
        let before = doc.undo_depth();
        assert!(command(&mut doc, "surface_fillet", &ids, r#","r_start":50"#).is_err());
        assert!(command(&mut doc, "surface_fillet", &ids[..1], "").is_err());
        assert!(command(&mut doc, "surface_fillet", &ids, r#","r_start":-1"#).is_err());
        assert_eq!((doc.bodies.len(), doc.undo_depth()), (2, before));
    }

    #[test]
    fn a_group_keeps_its_other_surfaces_when_one_is_trimmed() {
        let mut doc = empty();
        let group = doc.add_body(
            "Group",
            BodyKind::surfaces(vec![
                flat(DVec3::ZERO, v(4.0, 0.0, 0.0), v(0.0, 4.0, 0.0)),
                flat(DVec3::ZERO, v(0.0, 4.0, 0.0), v(0.0, 0.0, 4.0)),
                flat(v(20.0, 0.0, 0.0), v(4.0, 0.0, 0.0), v(0.0, 4.0, 0.0)),
            ]),
        );
        command(&mut doc, "surface_fillet", &[group], r#","r_start":0.5"#).unwrap();
        assert_eq!(doc.bodies.len(), 2);
        let whole: Vec<bool> = faces(&doc, group)
            .iter()
            .map(TrimmedNurbsSurface::is_whole)
            .collect();
        assert_eq!(whole, [false, false, true]);
    }

    #[test]
    fn freeform_blend_takes_the_facing_edges() {
        let mut doc = empty();
        let a = add(
            &mut doc,
            flat(DVec3::ZERO, v(2.0, 0.0, 0.0), v(0.0, 3.0, 0.0)),
        );
        let b = add(
            &mut doc,
            flat(v(4.0, 0.0, 1.0), v(2.0, 0.0, 0.0), v(0.0, 3.0, 0.0)),
        );
        let msg = command(
            &mut doc,
            "freeform_blend",
            &[a, b],
            r#","cont_a":"G3","cont_b":"G1""#,
        )
        .unwrap();
        assert!(
            msg.contains("U1") && msg.contains("U0") && !msg.contains("WARNING"),
            "{msg}"
        );
        let blend = last(&doc);
        assert!(graded(&doc, &[a, blend], Continuity::G3)[0].1);
        assert!(graded(&doc, &[b, blend], Continuity::G1)[0].1);

        // To a curve, and with an edge chosen by hand.
        let c = add_curve(&mut doc, polyline(v(-2.0, 0.0, 1.0), v(-2.0, 3.0, 1.0)));
        let msg = command(&mut doc, "freeform_blend", &[a, c], "").unwrap();
        assert!(msg.contains("U0") && msg.contains("curve G0"), "{msg}");
        let msg = command(&mut doc, "freeform_blend", &[a, b], r#","edge_a":"v1""#).unwrap();
        assert!(msg.contains("V1"), "{msg}");
    }

    #[test]
    fn freeform_blend_goes_all_around_between_two_tubes() {
        let mut doc = empty();
        for (z, r) in [(0.0, 1.0), (5.0, 0.6)] {
            let json =
                format!(r#"{{"op":"create_curve","kind":"circle","r":{r},"x":0,"y":0,"z":{z}}}"#);
            doc.execute_command(&json).unwrap();
            let id = doc.bodies.last().unwrap().id;
            let json = format!(r#"{{"op":"extrude_curve","id":{id},"depth":2,"cap":false}}"#);
            doc.execute_command(&json).unwrap();
        }
        let tubes: Vec<_> = (doc.bodies.iter())
            .filter(|b| !b.kind.faces().is_empty())
            .collect();
        let pick = |k: usize, top: bool| {
            let c = &tubes[k].cache;
            let edges = c.edges_meta.iter().filter(|e| e.start().z == e.end().z);
            let sign = if top { 1.0 } else { -1.0 };
            let e = edges.max_by(|a, b| (sign * a.start().z).total_cmp(&(sign * b.start().z)));
            EdgePick {
                body: tubes[k].id,
                face: 0,
                at: e.unwrap().at,
                level: 2,
            }
        };
        let picks = [pick(0, true), pick(1, false)];
        let ids = picks.map(|p| p.body);
        let more = format!(r#","edges":{}"#, EdgePick::write(&picks));
        let msg = command(&mut doc, "freeform_blend", &ids, &more).unwrap();
        assert!(!msg.contains("WARNING"), "{msg}");
        let c = &doc.bodies.last().unwrap().cache;
        assert!((c.aabb_min.z - 2.0).abs() < 1e-3 && (c.aabb_max.z - 5.0).abs() < 1e-3);
        assert!((c.aabb_max.x - 1.0).abs() < 0.05);
    }

    #[test]
    fn tube_offset_makes_rails_and_cuts_the_strip() {
        let mut doc = empty();
        let s = add(
            &mut doc,
            flat(DVec3::ZERO, v(4.0, 0.0, 0.0), v(0.0, 4.0, 0.0)),
        );
        let c = add_curve(&mut doc, polyline(v(2.0, 0.0, 0.0), v(2.0, 4.0, 0.0)));
        let msg = command(
            &mut doc,
            "tube_offset",
            &[c, s],
            r#","radius":0.5,"trim":true,"keep_tube":true"#,
        )
        .unwrap();
        assert!(
            msg.contains("2 edge curve(s)") && !msg.contains("WARNING"),
            "{msg}"
        );
        assert_eq!(doc.bodies.len(), 5);
        let pieces = faces(&doc, s);
        assert_eq!(pieces.len(), 2);
        let covers = |x: f64| {
            pieces
                .iter()
                .any(|f| EvalFace::from(f).contains(DVec2::new(x / 4.0, 0.5)))
        };
        assert!(covers(1.0) && covers(3.0) && !covers(1.6) && !covers(2.4));
        // Without a curve there is nothing to follow.
        assert!(command(&mut doc, "tube_offset", &[s], "").is_err());
    }

    #[test]
    fn corner_blend_sorts_the_surfaces_by_itself() {
        let mut doc = empty();
        let (x, y, z) = (v(4.0, 0.0, 0.0), v(0.0, 4.0, 0.0), v(0.0, 0.0, 4.0));
        let walls = [
            flat(DVec3::ZERO, x, y),
            flat(DVec3::ZERO, y, z),
            flat(DVec3::ZERO, z, x),
        ]
        .map(|s| add(&mut doc, s));
        let mut fillets = Vec::new();
        for (i, j) in [(0, 1), (1, 2), (2, 0)] {
            let rest = r#","section":"circular","r_start":0.5,"trim":false"#;
            command(&mut doc, "surface_fillet", &[walls[i], walls[j]], rest).unwrap();
            fillets.push(last(&doc));
        }
        // Every order of the three surfaces gives the same corner.
        for order in [
            [0, 1, 2],
            [0, 2, 1],
            [1, 0, 2],
            [1, 2, 0],
            [2, 0, 1],
            [2, 1, 0],
        ] {
            let mut ids = fillets.clone();
            ids.extend(order.map(|k| walls[k]));
            let msg = command(&mut doc, "corner_blend", &ids, r#","continuity":"G1""#).unwrap();
            assert!(!msg.contains("WARNING"), "{msg}");
            let corner = last(&doc);
            for id in &fillets {
                assert!(graded(&doc, &[*id, corner], Continuity::G1)[0].1);
            }
            doc.execute_command(r#"{"op":"undo"}"#).unwrap();
        }
        // The fillets alone will do as well, in any order.
        for order in [[0, 1, 2], [2, 0, 1], [1, 0, 2]] {
            let ids = order.map(|k| fillets[k]);
            let msg = command(&mut doc, "corner_blend", &ids, r#","continuity":"G1""#).unwrap();
            assert!(!msg.contains("WARNING"), "{msg}");
            let corner = last(&doc);
            for id in &fillets {
                assert!(graded(&doc, &[*id, corner], Continuity::G1)[0].1);
            }
            doc.execute_command(r#"{"op":"undo"}"#).unwrap();
        }
        assert!(command(&mut doc, "corner_blend", &fillets[..2], "").is_err());
        assert!(command(&mut doc, "corner_blend", &walls, "").is_err());
    }

    /// Four walls of a box without floor and lid.
    fn box_walls(doc: &mut StudioDoc) -> Vec<u64> {
        let z = v(0.0, 0.0, 2.0);
        let c = [
            v(0.0, 0.0, 0.0),
            v(3.0, 0.0, 0.0),
            v(3.0, 3.0, 0.0),
            v(0.0, 3.0, 0.0),
        ];
        // Out of order on purpose.
        [0, 2, 1, 3]
            .map(|i| add(doc, flat(c[i], c[(i + 1) % 4] - c[i], z)))
            .to_vec()
    }

    #[test]
    fn fill_finds_the_openings_between_surfaces() {
        let mut doc = empty();
        let walls = box_walls(&mut doc);
        let mut heights = Vec::new();
        for k in 0..2 {
            let rest = format!(r#","continuity":"G0","loop":{k}"#);
            let msg = command(&mut doc, "fill_surface", &walls, &rest).unwrap();
            assert!(
                msg.contains("4 sides") && msg.contains("of 2)") && !msg.contains("WARNING"),
                "{msg}"
            );
            let f = &faces(&doc, last(&doc))[0];
            let s = &f.surface;
            let (u, v) = (s.domain_u(), s.domain_v());
            heights.push(s.evaluate(0.5 * (u.0 + u.1), 0.5 * (v.0 + v.1)).point.z);
        }
        heights.sort_by(f64::total_cmp);
        assert!(
            heights[0].abs() < 1e-6 && (heights[1] - 2.0).abs() < 1e-6,
            "{heights:?}"
        );
    }

    #[test]
    fn fill_closes_curves_and_rejects_open_loops() {
        let mut doc = empty();
        let p: Vec<DVec3> = (0..5)
            .map(|k| {
                let a = std::f64::consts::TAU * f64::from(k) / 5.0;
                v(2.0 * a.cos(), 2.0 * a.sin(), 0.3 * f64::from(k % 2))
            })
            .collect();
        let ids: Vec<u64> = [3, 0, 2, 4, 1]
            .map(|k| add_curve(&mut doc, polyline(p[k], p[(k + 1) % 5])))
            .to_vec();
        command(&mut doc, "fill_surface", &ids, "").unwrap();
        assert!(matches!(&faces(&doc, last(&doc))[..], [f] if !f.is_whole()));
        command(&mut doc, "fill_surface", &ids, r#","patches":true"#).unwrap();
        assert_eq!(faces(&doc, last(&doc)).len(), 5);
        let err = command(&mut doc, "fill_surface", &ids[..4], "").unwrap_err();
        assert!(err.contains("closed loop"), "{err}");
    }

    #[test]
    fn only_the_kept_part_of_an_edge_is_used() {
        let mut doc = empty();
        let [floor, wall] = floor_and_wall(&mut doc);
        command(
            &mut doc,
            "surface_fillet",
            &[floor, wall],
            r#","r_start":0.5"#,
        )
        .unwrap();
        let fillet = last(&doc);
        let edges = edges(&faces(&doc, floor)[0]);
        assert_eq!(
            edges.iter().map(|e| e.side).collect::<Vec<_>>(),
            [EdgeSide::U1, EdgeSide::V0, EdgeSide::V1]
        );
        for e in &edges[1..] {
            assert!((e.from - 0.125).abs() < 1e-4 && e.to == 1.0, "{e:?}");
        }
        // Close the open end of the channel: floor, fillet, wall and two straight curves.
        let a = add_curve(&mut doc, polyline(v(4.0, 0.0, 0.0), v(4.0, 0.0, 4.0)));
        let b = add_curve(&mut doc, polyline(v(4.0, 0.0, 4.0), v(0.0, 0.0, 4.0)));
        let msg = command(
            &mut doc,
            "fill_surface",
            &[a, wall, floor, b, fillet],
            r#","continuity":"G0""#,
        )
        .unwrap();
        assert!(msg.contains("5 sides") && !msg.contains("WARNING"), "{msg}");
        let cap = &faces(&doc, last(&doc))[0];
        assert!(
            EvalFace::from(cap)
                .samples(4)
                .iter()
                .all(|p| EvalFace::from(cap).eval(*p).point.y.abs() < 1e-3)
        );
    }

    /// Number of lines and points drawn on top of the model.
    fn marks(app: &mut StudioApp) -> usize {
        let frame = app.build_viewport_frame(app.last_viewport_rect);
        frame
            .dyn_lines
            .iter()
            .map(|l| l.segments.len())
            .sum::<usize>()
            + frame
                .dyn_points
                .iter()
                .map(|p| p.points.len())
                .sum::<usize>()
    }

    #[test]
    fn every_measurement_reports_and_draws() {
        let mut app = StudioApp::new_headless();
        app.doc = empty();
        let floor = add(
            &mut app.doc,
            flat(DVec3::ZERO, v(4.0, 0.0, 0.0), v(0.0, 4.0, 0.0)),
        );
        let above = add(
            &mut app.doc,
            flat(v(0.0, 0.0, 0.25), v(4.0, 0.0, 0.0), v(0.0, 4.0, 0.0)),
        );
        let wall = add(
            &mut app.doc,
            flat(v(4.0, 0.0, 0.0), v(0.0, 4.0, 0.0), v(0.0, 0.0, 2.0)),
        );
        let arch = NurbsCurve::new(
            2,
            vec![0.0, 0.0, 0.0, 1.0, 1.0, 1.0],
            &[v(0.0, 0.0, 5.0), v(1.0, 0.0, 7.0), v(2.0, 0.0, 5.0)],
            &[1.0; 3],
        );
        let arch = add_curve(&mut app.doc, arch.unwrap());
        app.sync_doc_changed();
        app.open_tool(CreateTool::Evaluate);
        for (m, ids, says) in [
            (Measurement::Continuity, vec![floor, wall], "G0"),
            (Measurement::Deviation, vec![floor, above], "0.25"),
            (Measurement::Comb, vec![arch], "R min"),
            (Measurement::Radius, vec![arch, floor], "no bend"),
            (Measurement::Draft, vec![floor, wall], "good"),
            (Measurement::Highlight, vec![floor], "lines at"),
        ] {
            app.selected_ids = ids;
            app.eng.evaluate.result = None;
            let plain = marks(&mut app);
            app.run_evaluation(m);
            let e = app
                .eng
                .evaluate
                .current(app.doc_rev)
                .unwrap_or_else(|| panic!("{m:?}: {}", app.toast));
            assert!(
                e.rows.iter().any(|r| r.text.contains(says))
                    || (e.meetings.iter()).any(|m| format!("{:?}", m.level).contains(says)),
                "{m:?}: {:?}",
                e.rows
            );
            assert!(marks(&mut app) > plain, "{m:?} draws nothing");
        }
        // Old marks go when the model changes.
        app.sync_doc_changed();
        assert!(app.eng.evaluate.current(app.doc_rev).is_none());
    }

    #[test]
    fn a_cylinder_gets_a_round_edge_and_stays_closed() {
        let mut doc = empty();
        doc.execute_command(r#"{"op":"create_cylinder","r":2,"h":3}"#)
            .unwrap();
        let id = last(&doc);
        let msg = command(
            &mut doc,
            "surface_fillet",
            &[id],
            r#","section":"circular","r_start":0.5"#,
        )
        .unwrap();
        assert!(
            !msg.contains("WARNING") && !msg.contains("not trimmed"),
            "{msg}"
        );
        let fillet = last(&doc);
        command(&mut doc, "join_bodies", &[id, fillet], "").unwrap();
        assert_eq!(faces(&doc, id).len(), 4);
        // Both ends are trimmed by circles, one of them by that of the fillet.
        let radii: Vec<f64> = faces(&doc, id)
            .iter()
            .filter(|f| !f.is_whole())
            .map(|f| {
                let p = f.outer_loop.points_uv[0];
                let p = f.surface.evaluate(p.x, p.y).point;
                p.x.hypot(p.y)
            })
            .collect();
        assert!(
            radii.iter().any(|r| (r - 1.5).abs() < 1e-3)
                && radii.iter().any(|r| (r - 2.0).abs() < 1e-3),
            "{radii:?}"
        );
    }
}
