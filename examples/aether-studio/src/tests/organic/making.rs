//! Surfaces from curves, and changed ones.

use super::*;

#[test]
fn a_loft_goes_through_rings_that_are_neither_round_nor_flat() {
    let mut doc = empty();
    let id = horn(&mut doc, true);
    let all = faces(&doc, id);
    let walls: Vec<_> = all.iter().map(|f| NearestOn::new(&f.surface)).collect();
    for (k, ring) in horn_rings().iter().enumerate() {
        let (a, b) = ring.domain();
        for i in 0..40 {
            let p = ring.evaluate(a + (b - a) * f64::from(i) / 40.0).point;
            let off = (walls.iter())
                .map(|w| w.distance(p))
                .fold(f64::MAX, f64::min);
            assert!(off < 1e-6, "ring {k}: {off}");
        }
    }
    // Smooth all around, also over the seam.
    let s = &all[0].surface;
    let (u, v) = (s.domain_u(), s.domain_v());
    for i in 1..20 {
        let y = v.0 + (v.1 - v.0) * f64::from(i) / 20.0;
        let [a, b] = [u.0, u.1].map(|x| s.evaluate(x, y).normal().unwrap());
        assert!(a.dot(b) > 0.99999, "{}", a.dot(b));
    }
    assert!(volume(&all).abs() > 5.0);
    let cache = &doc.bodies.iter().find(|b| b.id == id).unwrap().cache;
    assert!(cache.closed, "it closes off a volume");
}

#[test]
fn a_thick_saddle_has_the_same_thickness_everywhere() {
    for s in [saddle(), hills()] {
        let mut doc = empty();
        let id = put(&mut doc, "Sheet", vec![s.clone()]);
        run(
            &mut doc,
            &format!(r#"{{"op":"thicken","id":{id},"thickness":0.2}}"#),
        );
        let all = faces(&doc, last(&doc));
        assert_eq!(all.len(), 6);
        let mut sides = 0;
        let middle = NearestOn::new(&s);
        for f in &all {
            let m = f.tessellate(14, 14);
            let far: Vec<f64> = m.positions.iter().map(|p| middle.distance(*p)).collect();
            if far.iter().all(|d| *d > 0.09) {
                sides += 1;
                assert!(far.iter().all(|d| (d - 0.1).abs() < 1e-3));
            }
        }
        assert_eq!(sides, 2);
        let wanted = 0.2 * area(&[TrimmedNurbsSurface::untrimmed(s)]);
        let v = volume(&all);
        assert!((v / wanted - 1.0).abs() < 0.02, "{v} instead of {wanted}");
    }
}

#[test]
fn a_net_of_lines_of_a_surface_gives_it_back() {
    for s in [saddle(), hills()] {
        let mut doc = empty();
        let (u, v) = (s.domain_u(), s.domain_v());
        let at = |d: (f64, f64), k: usize| d.0 + (d.1 - d.0) * k as f64 / 8.0;
        let mut ids = Vec::new();
        for k in 0..9 {
            ids.push(put_curve(&mut doc, s.extract_iso_u(at(u, k)).unwrap()));
            ids.push(put_curve(&mut doc, s.extract_iso_v(at(v, k)).unwrap()));
        }
        run(
            &mut doc,
            &format!(r#"{{"op":"network_surface","ids":{ids:?}}}"#),
        );
        let net = faces(&doc, last(&doc))[0].clone();
        let near = NearestOn::new(&s);
        let off = (net.tessellate(20, 20).positions.iter())
            .map(|p| near.distance(*p))
            .fold(0.0, f64::max);
        assert!(off < 2e-2, "{off}");
    }
}

#[test]
fn rebuilt_and_promoted_shapes_stay_close() {
    let mut doc = empty();
    let s = hills();
    let id = put(&mut doc, "Hills", vec![s.clone()]);
    let off = |doc: &StudioDoc| {
        let m = tessellate_faces(&faces(doc, id), 24, 24);
        let near = NearestOn::new(&s);
        m.positions
            .iter()
            .map(|p| near.distance(*p))
            .fold(0.0, f64::max)
    };
    let message = run(
        &mut doc,
        &format!(
            r#"{{"op":"rebuild_surface","id":{id},"spans_u":7,"spans_v":7,"deg_u":5,"deg_v":5}}"#
        ),
    );
    let said: f64 = message.rsplit(' ').next().unwrap().parse().unwrap();
    assert!(
        off(&doc) < 0.02 && off(&doc) < said * 1.5 + 1e-5,
        "{message} {}",
        off(&doc)
    );
    let mut doc = empty();
    let id = put(&mut doc, "Saddle", vec![saddle()]);
    run(
        &mut doc,
        &format!(r#"{{"op":"promote_to_class_a","id":{id},"deg_u":6,"deg_v":6}}"#),
    );
    let s = saddle();
    let near = NearestOn::new(&s);
    for p in tessellate_faces(&faces(&doc, id), 24, 24).positions {
        assert!(near.distance(p) < 0.03, "{}", near.distance(p));
    }
}

#[test]
fn the_picture_lies_on_the_shape() {
    let mut doc = empty();
    let ids = [
        put(&mut doc, "Hills", vec![hills()]),
        put(
            &mut doc,
            "Pebble",
            vec![pebble(DVec3::new(9.0, 0.0, 0.0), 1.5)],
        ),
        horn(&mut doc, true),
    ];
    for id in ids {
        let b = doc.bodies.iter().find(|b| b.id == id).unwrap();
        let (c, all) = (&b.cache, b.kind.faces());
        let size = (c.aabb_max - c.aabb_min).length();
        let near: Vec<_> = all.iter().map(|f| NearestOn::new(&f.surface)).collect();
        for (t, face) in c.triangles.iter().zip(&c.tri_face_idx).step_by(11) {
            let [p, q, r] = t.map(|i| c.positions[i as usize]);
            let s = &all[*face as usize].surface;
            let middle = (p + q + r) / 3.0;
            let (uv, at) = near[*face as usize].find(middle);
            assert!((at - middle).length() < 4e-3 * size, "{}", b.name);
            let n = (q - p).cross(r - p);
            if let Some(m) = s
                .evaluate(uv.x, uv.y)
                .normal()
                .filter(|_| n.length() > 1e-8)
            {
                assert!(n.normalize().dot(m).abs() > 0.9, "{}", b.name);
            }
        }
    }
}

#[test]
fn a_bent_profile_swept_along_a_bent_path_stays_whole() {
    let mut doc = empty();
    let path: Vec<DVec3> = (0..12)
        .map(|k| {
            let t = f64::from(k) * 0.5;
            DVec3::new(
                3.0 * t.cos(),
                3.0 * t.sin(),
                0.5 * t + 0.3 * (2.0 * t).sin(),
            )
        })
        .collect();
    let rail = through(&path, 3).unwrap();
    let id = put_curve(&mut doc, rail.clone());
    run(
        &mut doc,
        &format!(r#"{{"op":"pipe","curve_id":{id},"radius":0.4}}"#),
    );
    let tube = faces(&doc, last(&doc));
    let line = points_on(&rail, 2000);
    for p in tube[0].tessellate(24, 48).positions {
        assert!(
            (to_line(p, &line) - 0.4).abs() < 4e-3,
            "{}",
            to_line(p, &line)
        );
    }
    // The ends are flat and close it.
    let length: f64 = line.windows(2).map(|w| (w[1] - w[0]).length()).sum();
    let v = volume(&tube);
    let wanted = std::f64::consts::PI * 0.16 * length;
    assert!((v / wanted - 1.0).abs() < 0.01, "{v} {wanted}");
}

#[test]
fn sweeps_and_revolves_of_bent_lines_keep_to_them() {
    let mut doc = empty();
    let bent = |f: &dyn Fn(f64) -> DVec3| {
        let p: Vec<DVec3> = (0..=14).map(|k| f(f64::from(k) / 14.0)).collect();
        through(&p, 3).unwrap()
    };
    let a = bent(&|t| DVec3::new(0.3 * (4.0 * t).sin(), 6.0 * t, 0.8 * (3.0 * t).cos()));
    let b = bent(&|t| DVec3::new(2.5 + 0.6 * (5.0 * t).cos(), 6.0 * t, 0.5 * (4.0 * t).sin()));
    let (p, q) = (
        a.evaluate(a.domain().0).point,
        b.evaluate(b.domain().0).point,
    );
    let profile =
        bent(&|t| p + (q - p) * t + DVec3::new(0.0, 0.0, 0.7 * (std::f64::consts::PI * t).sin()));
    // However the lines were drawn, also with the profile at the far end.
    let far = {
        let (p, q) = (
            a.evaluate(a.domain().1).point,
            b.evaluate(b.domain().1).point,
        );
        bent(&|t| p + (q - p) * t + DVec3::new(0.0, 0.4, 0.7) * (std::f64::consts::PI * t).sin())
    };
    for (b, profile) in [
        (b.clone(), profile.clone()),
        (b.reverse(), profile.clone()),
        (b.clone(), profile.reverse()),
        (b.reverse(), far),
    ] {
        let ids = [&a, &b, &profile].map(|c| put_curve(&mut doc, c.clone()));
        run(&mut doc, &format!(r#"{{"op":"sweep","ids":{ids:?}}}"#));
        let s = faces(&doc, last(&doc))[0].surface.clone();
        let near = NearestOn::new(&s);
        for (k, c) in [&a, &b, &profile].into_iter().enumerate() {
            for p in points_on(c, 60) {
                assert!(near.distance(p) < 2e-3, "{k}: {}", near.distance(p));
            }
        }
    }
    // A line that bends out of the plane, turned around the z axis.
    let line = bent(&|t| DVec3::new(2.0 + 0.6 * (5.0 * t).sin(), 0.5 * t, 4.0 * t));
    let id = put_curve(&mut doc, line.clone());
    for angle in [140.0_f64, 360.0] {
        run(
            &mut doc,
            &format!(r#"{{"op":"revolve_curve","id":{id},"axis":"z","angle_deg":{angle}}}"#),
        );
        let all = faces(&doc, last(&doc));
        let walls: Vec<_> = all.iter().map(|f| NearestOn::new(&f.surface)).collect();
        for share in [0.0, 0.3, 0.77, 1.0] {
            let (sin, cos) = (share * angle).to_radians().sin_cos();
            for p in points_on(&line, 25) {
                let p = DVec3::new(cos * p.x - sin * p.y, sin * p.x + cos * p.y, p.z);
                let off = walls.iter().map(|w| w.distance(p)).fold(f64::MAX, f64::min);
                assert!(off < 1e-6, "{angle} {share}: {off}");
            }
        }
    }
}

#[test]
fn a_loop_goes_up_leaning_and_gets_even_offsets() {
    let points: Vec<DVec3> = (0..=30)
        .map(|k| {
            let t = f64::from(k % 30) * TAU / 30.0;
            let r = 2.0 + 0.35 * (3.0 * t).sin() + 0.2 * (2.0 * t).cos();
            DVec3::new(1.2 * r * t.cos(), r * t.sin(), 0.5)
        })
        .collect();
    // One closes with a slight corner, the other one without.
    let corner = through(&points, 3).unwrap();
    let smooth = NurbsCurve::closed_through(&points[..30]).unwrap();
    let line = points_on(&corner, 1500);
    let mut doc = empty();
    let id = put_curve(&mut doc, corner);
    for distance in [0.3, -0.3] {
        run(
            &mut doc,
            &format!(r#"{{"op":"offset_curve","id":{id},"distance":{distance}}}"#),
        );
        let BodyKind::Curve3D { curve, closed } = &doc.bodies.last().unwrap().kind else {
            panic!("a curve");
        };
        assert!(closed);
        for p in points_on(curve, 200) {
            assert!(
                (to_line(p, &line) - 0.3).abs() < 2e-3,
                "{}",
                to_line(p, &line)
            );
        }
    }
    let line = points_on(&smooth, 1500);
    let id = put_curve(&mut doc, smooth);
    let inside = |line: &[DVec3]| {
        line.windows(2)
            .map(|w| 0.5 * (w[0].x * w[1].y - w[1].x * w[0].y))
            .sum::<f64>()
            .abs()
    };
    let length: f64 = line.windows(2).map(|w| (w[1] - w[0]).length()).sum();
    for lean in [0.0_f64, 8.0] {
        run(
            &mut doc,
            &format!(r#"{{"op":"extrude_curve","id":{id},"depth":1.5,"draft_deg":{lean}}}"#),
        );
        let all = faces(&doc, last(&doc));
        assert!(doc.bodies.last().unwrap().cache.closed);
        // Steiner: an offset by d changes the area by length · d + pi · d².
        let k = lean.to_radians().tan();
        let wanted = inside(&line) * 1.5 - length * k * 1.5_f64.powi(2) / 2.0
            + std::f64::consts::PI * k * k * 1.5_f64.powi(3) / 3.0;
        let v = volume(&all);
        assert!((v / wanted - 1.0).abs() < 3e-3, "{lean}: {v} {wanted}");
        for f in &all {
            let m = f.tessellate(40, 5);
            for (_, n) in m.positions.iter().zip(&m.normals) {
                let flat = n.z.abs() > 0.999;
                let angle = n.z.asin().to_degrees();
                assert!(flat || (angle - lean).abs() < 0.05, "{lean}: {angle}");
            }
        }
    }
}

#[test]
fn copies_of_organic_shapes_have_their_size() {
    let mut doc = empty();
    let id = horn(&mut doc, true);
    let (v, a) = (volume(&faces(&doc, id)), area(&faces(&doc, id)));
    assert!(v > 0.0, "it looks outwards");
    for (json, size) in [
        (
            format!(r#"{{"op":"mirror","ids":[{id}],"plane":"yz"}}"#),
            1.0,
        ),
        (
            format!(
                r#"{{"op":"array_radial","ids":[{id}],"count":3,"angle_deg":360,"axis":"z","px":5}}"#
            ),
            1.0,
        ),
        (
            format!(r#"{{"op":"rotate","ids":[{id}],"axis":"y","deg":33}}"#),
            1.0,
        ),
        (
            format!(r#"{{"op":"scale","ids":[{id}],"sx":1.5,"sy":1.5,"sz":1.5}}"#),
            1.5,
        ),
    ] {
        let mut doc = doc.clone();
        run(&mut doc, &json);
        let now = if json.contains("mirror") || json.contains("array") {
            last(&doc)
        } else {
            id
        };
        let f = faces(&doc, now);
        assert!(
            (volume(&f) / v / f64::powi(size, 3) - 1.0).abs() < 1e-3,
            "{json} {}",
            volume(&f)
        );
        assert!(
            (area(&f) / a / f64::powi(size, 2) - 1.0).abs() < 1e-3,
            "{json}"
        );
    }
}

#[test]
fn a_pipe_follows_a_line_with_many_turns() {
    let mut doc = empty();
    run(
        &mut doc,
        r#"{"op":"create_curve","kind":"helix","r":1.2,"pitch":0.8,"turns":9,"widen":0.9}"#,
    );
    let id = last(&doc);
    let BodyKind::Curve3D { curve, .. } = doc.bodies.last().unwrap().kind.clone() else {
        panic!("a curve");
    };
    run(
        &mut doc,
        &format!(r#"{{"op":"pipe","curve_id":{id},"radius":0.2}}"#),
    );
    let line = points_on(&curve, 6000);
    for p in faces(&doc, last(&doc))[0].tessellate(8, 150).positions {
        assert!(
            (to_line(p, &line) - 0.2).abs() < 2e-3,
            "{}",
            to_line(p, &line)
        );
    }
}

#[test]
fn an_offset_has_the_same_distance_everywhere() {
    for s in [saddle(), hills()] {
        let mut doc = empty();
        let id = put(&mut doc, "Sheet", vec![s.clone()]);
        let on = NearestOn::new(&s);
        for d in [0.15, -0.15] {
            run(
                &mut doc,
                &format!(r#"{{"op":"offset_surface","id":{id},"distance":{d}}}"#),
            );
            let all = faces(&doc, last(&doc));
            assert_eq!(all.len(), 1);
            let (n, e) = (s.evaluate(0.5, 0.5), all[0].surface.evaluate(0.5, 0.5));
            assert!((e.point - n.point).dot(n.du.cross(n.dv)) * d > 0.0);
            for p in all[0].tessellate(14, 14).positions {
                assert!((on.distance(p) - d.abs()).abs() < 2e-3);
            }
        }
        assert_eq!(doc.bodies.len(), 3);
        run(
            &mut doc,
            &format!(r#"{{"op":"offset_surface","id":{id},"distance":0.1,"keep":false}}"#),
        );
        assert_eq!(doc.bodies.len(), 3, "in its own place");
    }
    // Inwards, a ball of radius 1 has no surface at a distance of 1.5.
    let mut doc = empty();
    run(&mut doc, r#"{"op":"create_sphere","r":1}"#);
    let id = last(&doc);
    let mut say = |d: f64| {
        let json = format!(r#"{{"op":"offset_surface","id":{id},"distance":{d}}}"#);
        doc.execute_command(&json).unwrap()
    };
    let (outside, near, far) = (say(1.5), say(-0.5), say(-1.5));
    assert!(
        !outside.contains("folds") && !near.contains("folds"),
        "{outside} {near}"
    );
    assert!(far.contains("folds"), "{far}");
    // The sides of a box come apart, and that is said.
    let mut doc = empty();
    run(&mut doc, r#"{"op":"create_box","w":1,"d":1,"h":1}"#);
    let id = last(&doc);
    let said = doc
        .execute_command(&format!(
            r#"{{"op":"offset_surface","id":{id},"distance":0.2}}"#
        ))
        .unwrap();
    assert!(said.contains("come apart"), "{said}");
}

#[test]
fn a_thickness_goes_to_the_chosen_side() {
    let s = saddle();
    for (side, low, high) in [
        ("front", 0.0, 0.2),
        ("back", -0.2, 0.0),
        ("both", -0.1, 0.1),
    ] {
        let mut doc = empty();
        let id = put(&mut doc, "Sheet", vec![s.clone()]);
        run(
            &mut doc,
            &format!(r#"{{"op":"thicken","id":{id},"thickness":0.2,"side":"{side}"}}"#),
        );
        let e = s.evaluate(0.5, 0.5);
        let normal = e.du.cross(e.dv).normalize();
        let heights: Vec<f64> = faces(&doc, last(&doc))
            .iter()
            .map(|f| (f.surface.evaluate(0.5, 0.5).point - e.point).dot(normal))
            .collect();
        for wanted in [low, high] {
            assert!(
                heights.iter().any(|h| (h - wanted).abs() < 1e-3),
                "{side}: {heights:?}"
            );
        }
    }
}
