//! Fillets, blends, patches and files.

use super::*;

#[test]
fn fillets_between_hills_and_a_horn_are_tangent() {
    for section in ["circular", "g1", "g2", "g3"] {
        let mut doc = empty();
        let ground = put(&mut doc, "Hills", vec![hills()]);
        let id = horn(&mut doc, false);
        let walls = [ground, id].map(|id| faces(&doc, id)[0].surface.clone());
        run(
            &mut doc,
            &format!(
                r#"{{"op":"surface_fillet","ids":[{ground},{id}],"section":"{section}","r_start":0.3,"live":true}}"#
            ),
        );
        let f = faces(&doc, last(&doc))[0].surface.clone();
        for wall in &walls {
            let (gap, angle) = seam(&f, wall);
            assert!(gap < 1e-3 && angle < 0.3, "{section}: {gap}, {angle}°");
        }
        assert!(
            [ground, id]
                .iter()
                .all(|id| !faces(&doc, *id)[0].is_whole()),
            "both are trimmed"
        );
        if section == "g2" {
            // It follows the ground.
            run(
                &mut doc,
                &format!(r#"{{"op":"translate","ids":[{ground}],"dz":0.3}}"#),
            );
            no_errors(&doc);
        }
    }
}

#[test]
fn files_keep_trimmed_organic_shapes() {
    let mut doc = empty();
    let ground = put(&mut doc, "Hills", vec![hills()]);
    let id = horn(&mut doc, false);
    run(
        &mut doc,
        &format!(
            r#"{{"op":"trim_surface","id":{id},"face":1,"by":[{ground}],"at":[0.9,0.4,2.9],"keep":"rest"}}"#
        ),
    );
    run(
        &mut doc,
        &format!(
            r#"{{"op":"surface_fillet","ids":[{ground},{id}],"section":"g2","r_start":0.25}}"#
        ),
    );
    let all = |doc: &StudioDoc| -> Vec<TrimmedNurbsSurface> {
        (doc.bodies.iter().filter(|b| b.in_scene()))
            .flat_map(|b| b.kind.faces())
            .collect()
    };
    let (n, a) = (all(&doc).len(), area(&all(&doc)));
    let step = doc.export_step(None).unwrap().1;
    let iges = doc.export_iges(None).unwrap().1;
    let mut from_step = empty();
    from_step.import_step("organic", &step).unwrap();
    let mut from_iges = empty();
    from_iges.import_iges_text("organic", &iges).unwrap();
    for (kind, again) in [("STEP", &from_step), ("IGES", &from_iges)] {
        let got = all(again);
        assert_eq!(got.len(), n, "{kind}");
        let b = area(&got);
        assert!((a / b - 1.0).abs() < 1e-3, "{kind}: {a} {b}");
        let near: Vec<_> = got.iter().map(|g| NearestOn::new(&g.surface)).collect();
        for f in all(&doc) {
            let points = cut_points(&f);
            let on = |n: &NearestOn<_>| points.iter().step_by(7).all(|p| n.distance(*p) < 1e-5);
            assert!(near.iter().any(on), "{kind}");
        }
    }
}

#[test]
fn hills_grow_into_their_mirror_image_and_into_a_neighbour() {
    let mut doc = empty();
    let id = put(&mut doc, "Hills", vec![hills()]);
    let far = put(&mut doc, "Saddle", vec![saddle()]);
    run(
        &mut doc,
        &format!(r#"{{"op":"translate","ids":[{far}],"dx":8.5,"dz":0.5}}"#),
    );
    run(
        &mut doc,
        &format!(
            r#"{{"op":"freeform_blend","ids":[{id},{far}],"cont_a":"G2","cont_b":"G2","edge_a":"u1","edge_b":"u0","live":true}}"#
        ),
    );
    let blend = last(&doc);
    let smooth = |doc: &StudioDoc| {
        let of = |id: u64| faces(doc, id)[0].surface.clone();
        for wall in [id, far] {
            let (gap, angle) = seam(&of(blend), &of(wall));
            assert!(gap < 1e-3 && angle < 0.3, "{gap}, {angle}°");
        }
    };
    smooth(&doc);
    run(
        &mut doc,
        &format!(r#"{{"op":"move_cv","id":{id},"cv_index":76,"dz":0.7}}"#),
    );
    no_errors(&doc);
    smooth(&doc);
}

/// The piece of a surface between shares of its parameters.
fn piece(s: &NurbsSurface, u: [f64; 2], v: [f64; 2]) -> NurbsSurface {
    s.sub_patch(u[0], u[1], v[0], v[1])
}

#[test]
fn a_hole_in_hills_is_filled_as_they_were() {
    let s = hills();
    let mut doc = empty();
    let (a, b) = (0.35, 0.65);
    let ids = [
        put(&mut doc, "Left", vec![piece(&s, [0.0, a], [a, b])]),
        put(&mut doc, "Right", vec![piece(&s, [b, 1.0], [a, b])]),
        put(&mut doc, "Front", vec![piece(&s, [a, b], [0.0, a])]),
        put(&mut doc, "Back", vec![piece(&s, [a, b], [b, 1.0])]),
    ];
    for continuity in ["G1", "G2", "G3"] {
        let message = run(
            &mut doc,
            &format!(
                r#"{{"op":"fill_surface","ids":{ids:?},"continuity":"{continuity}","live":true}}"#
            ),
        );
        let f = faces(&doc, last(&doc))[0].clone();
        for id in ids {
            let (gap, angle) = seam(&f.surface, &faces(&doc, id)[0].surface);
            assert!(
                gap < 1e-3 && angle < 0.3,
                "{continuity}: {gap}, {angle}° {message}"
            );
        }
        let near = NearestOn::new(&s);
        let off = (f.tessellate(16, 16).positions.iter())
            .map(|p| near.distance(*p))
            .fold(0.0, f64::max);
        assert!(off < 0.1, "{continuity}: {off}");
    }
}

#[test]
fn patches_through_bent_lines_keep_to_them() {
    let s = hills();
    for n in [3_usize, 4, 5, 6] {
        let mut doc = empty();
        // Straight lines between corners in the parameter plane are bent in space.
        let corner = |k: usize| {
            let t = (k % n) as f64 / n as f64 * TAU + 0.3;
            DVec2::new(0.5 + 0.35 * t.cos(), 0.5 + 0.3 * t.sin())
        };
        let lines: Vec<NurbsCurve> = (0..n)
            .map(|k| {
                let (a, b) = (corner(k), corner(k + 1));
                let at = |i: u32| a + (b - a) * (f64::from(i) / 12.0);
                let p: Vec<DVec3> = (0..=12)
                    .map(|i| s.evaluate(at(i).x, at(i).y).point)
                    .collect();
                through(&p, 3).unwrap()
            })
            .collect();
        let ids: Vec<u64> = lines
            .iter()
            .map(|c| put_curve(&mut doc, c.clone()))
            .collect();
        run(
            &mut doc,
            &format!(
                r#"{{"op":"xnurbs_patch","ids":{ids:?},"continuity":"G2","bubble":0.0,"tension":0.5}}"#
            ),
        );
        let cache = &doc.bodies.last().unwrap().cache;
        // The border of its picture lies on the lines.
        let mut count = std::collections::HashMap::new();
        for t in &cache.triangles {
            for k in 0..3 {
                let (a, b) = (t[k], t[(k + 1) % 3]);
                *count.entry((a.min(b), a.max(b))).or_insert(0) += 1;
            }
        }
        let dense: Vec<Vec<DVec3>> = lines.iter().map(|c| points_on(c, 300)).collect();
        let mut border = 0;
        for ((a, _), _) in count.iter().filter(|(_, n)| **n == 1) {
            let p = cache.positions[*a as usize];
            let off = dense.iter().map(|l| to_line(p, l)).fold(f64::MAX, f64::min);
            assert!(off < 1e-3, "{n}: {off}");
            border += 1;
        }
        assert!(border > 4 * n);
        // It does not go far from the hills that the lines lie on.
        let near = NearestOn::new(&s);
        for p in cache.positions.iter().step_by(9) {
            assert!(near.distance(*p) < 0.3, "{n}: {}", near.distance(*p));
        }
        if n == 4 {
            let ids = [ids[2], ids[0], ids[1], ids[3]];
            run(
                &mut doc,
                &format!(r#"{{"op":"square_patch","ids":{ids:?}}}"#),
            );
            let patch = faces(&doc, last(&doc))[0].surface.clone();
            let near = NearestOn::new(&patch);
            for p in dense.iter().flatten().step_by(20) {
                assert!(near.distance(*p) < 1e-3, "{}", near.distance(*p));
            }
        }
    }
}

#[test]
fn three_bent_walls_meet_in_a_smooth_corner() {
    let mut doc = empty();
    let wave = |x: f64, y: f64| 0.15 * (1.3 * x + 0.5).sin() * (1.1 * y).cos();
    let at = |x: f64, y: f64| (1.75 + 2.25 * x, 1.75 + 2.25 * y);
    let walls = [
        sheet(7, |x, y| {
            let (x, y) = at(x, y);
            DVec3::new(x, y, wave(x, y))
        }),
        sheet(7, |x, y| {
            let (x, y) = at(x, y);
            DVec3::new(wave(x, y), x, y)
        }),
        sheet(7, |x, y| {
            let (x, y) = at(x, y);
            DVec3::new(y, wave(x, y), x)
        }),
    ];
    let w = walls.clone().map(|s| put(&mut doc, "Wall", vec![s]));
    let mut fillets = Vec::new();
    for (a, b) in [(0, 1), (1, 2), (2, 0)] {
        // The side of the corner where the room is.
        let id = (1..=4).find_map(|side| {
            doc.run(
                &format!(r#"{{"op":"surface_fillet","ids":[{},{}],"section":"g2","r_start":0.5,"side":{side},"trim":false,"live":true}}"#, w[a], w[b]),
                &Default::default(),
            )
            .ok()?;
            let id = last(&doc);
            let m = faces(&doc, id)[0].surface.clone();
            let p = m.evaluate(0.5 * (m.domain_u().0 + m.domain_u().1), 0.5 * (m.domain_v().0 + m.domain_v().1)).point;
            let others: Vec<f64> = [p.x, p.y, p.z].to_vec();
            if others.iter().all(|x| *x > 0.05) {
                return Some(id);
            }
            doc.execute_command(r#"{"op":"undo"}"#).unwrap();
            None
        });
        fillets.push(id.expect("a fillet in the room"));
    }
    let ids: Vec<u64> = fillets.iter().chain(&w).copied().collect();
    run(
        &mut doc,
        &format!(r#"{{"op":"corner_blend","ids":{ids:?},"continuity":"G1","live":true}}"#),
    );
    let cap = faces(&doc, last(&doc));
    // Its border lies on the walls and the fillets.
    let around: Vec<NurbsSurface> = ids
        .iter()
        .map(|id| faces(&doc, *id)[0].surface.clone())
        .collect();
    let near: Vec<_> = around.iter().map(NearestOn::new).collect();
    let f = &cap[0];
    let l = &f.outer_loop.points_uv;
    for p in l.iter().step_by(1 + l.len() / 90) {
        let e = f.surface.evaluate(p.x, p.y);
        let best = (near.iter().zip(&around))
            .map(|(n, s)| {
                let (uv, at) = n.find(e.point);
                let cos = s
                    .evaluate(uv.x, uv.y)
                    .normal()
                    .unwrap()
                    .dot(e.normal().unwrap());
                (
                    (at - e.point).length(),
                    cos.abs().min(1.0).acos().to_degrees(),
                )
            })
            .filter(|(far, _)| *far < 2e-3)
            .map(|(_, angle)| angle)
            .fold(f64::MAX, f64::min);
        assert!(best < 1.0, "{best}° at {:?}", e.point);
    }
}

#[test]
fn a_matched_neighbour_and_a_mirror_image_join_smoothly() {
    let s = hills();
    let mut doc = empty();
    let a = put(&mut doc, "Left", vec![piece(&s, [0.0, 0.3], [0.3, 0.6])]);
    // The neighbour is a bit off.
    let mut off = piece(&s, [0.3, 0.6], [0.3, 0.6]);
    off.control_points_hom_mut()
        .iter_mut()
        .enumerate()
        .for_each(|(k, h)| {
            h.z += h.w * 0.08 * (k as f64).sin();
            h.x += h.w * 0.05;
        });
    let b = put(&mut doc, "Right", vec![off]);
    for continuity in ["G1", "G2", "G3"] {
        let mut doc = doc.clone();
        let message = run(
            &mut doc,
            &format!(
                r#"{{"op":"match_class_a_pair","target_id":{a},"slave_id":{b},"continuity":"{continuity}"}}"#
            ),
        );
        run(
            &mut doc,
            &format!(r#"{{"op":"promote_to_class_a","id":{a},"deg_u":5,"deg_v":5}}"#),
        );
        let (gap, angle) = seam(&faces(&doc, b)[0].surface, &faces(&doc, a)[0].surface);
        assert!(gap < 1e-6 && angle < 1e-2, "{gap} {angle}° {message}");
    }
    let mut doc = empty();
    let id = put(&mut doc, "Hills", vec![hills()]);
    run(
        &mut doc,
        &format!(r#"{{"op":"translate","ids":[{id}],"dx":4.3}}"#),
    );
    for continuity in ["G1", "G2", "G3"] {
        let mut doc = doc.clone();
        run(
            &mut doc,
            &format!(
                r#"{{"op":"align_symmetry","id":{id},"plane":"yz","continuity":"{continuity}"}}"#
            ),
        );
        let [one, other] = [id, last(&doc)].map(|id| faces(&doc, id)[0].surface.clone());
        let (gap, angle) = seam(&one, &other);
        assert!(gap < 1e-7 && angle < 1e-3, "{gap} {angle}°");
        assert!((area(&faces(&doc, id)) / area(&faces(&doc, last(&doc))) - 1.0).abs() < 1e-3);
    }
}

#[test]
fn a_tube_along_a_horn_leaves_two_rails_at_its_radius() {
    let mut doc = empty();
    let id = horn(&mut doc, false);
    let s = faces(&doc, id)[0].surface.clone();
    let p: Vec<DVec3> = (0..=14)
        .map(|k| {
            let t = f64::from(k) / 14.0;
            s.evaluate(0.3 + 0.1 * (4.0 * t).sin(), 0.1 + 0.75 * t)
                .point
        })
        .collect();
    let line = through(&p, 3).unwrap();
    let curve = put_curve(&mut doc, line.clone());
    let whole = area(&faces(&doc, id));
    run(
        &mut doc,
        &format!(r#"{{"op":"tube_offset","ids":[{id},{curve}],"radius":0.15}}"#),
    );
    let (near, line) = (NearestOn::new(&s), points_on(&line, 800));
    let rails: Vec<NurbsCurve> = (doc.bodies.iter().rev().take(2))
        .map(|b| match &b.kind {
            BodyKind::Curve3D { curve, .. } => curve.clone(),
            _ => panic!("two rails"),
        })
        .collect();
    for rail in rails {
        let n = 40;
        for p in &points_on(&rail, n)[2..n as usize - 2] {
            assert!(near.distance(*p) < 1e-3, "{}", near.distance(*p));
            assert!(
                (to_line(*p, &line) - 0.15).abs() < 2e-3,
                "{}",
                to_line(*p, &line)
            );
        }
    }
    assert!((area(&faces(&doc, id)) / whole - 1.0).abs() < 1e-9);
}
