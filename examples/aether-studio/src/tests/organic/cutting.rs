//! Trims and longer edges.

use super::*;

#[test]
fn a_horn_and_hills_cut_each_other() {
    let mut doc = empty();
    let ground = put(&mut doc, "Hills", vec![hills()]);
    let id = horn(&mut doc, false);
    let (whole_horn, whole_ground) = (area(&faces(&doc, id)), area(&faces(&doc, ground)));
    let tip = faces(&doc, id)[0].surface.evaluate(0.0, 1.0).point;
    let trim = |id: u64, by: u64, at: DVec3, keep: &str| {
        format!(
            r#"{{"op":"trim_surface","id":{id},"face":1,"by":[{by}],"at":[{},{},{}],"keep":"{keep}","live":true}}"#,
            at.x, at.y, at.z
        )
    };
    run(&mut doc, &trim(id, ground, tip, "both"));
    let top = last(&doc);
    let both = area(&faces(&doc, id)) + area(&faces(&doc, top));
    assert!(
        (both / whole_horn - 1.0).abs() < 2e-3,
        "{both} {whole_horn}"
    );
    let rim = |doc: &StudioDoc, id: u64| -> Vec<DVec3> {
        faces(doc, id).iter().flat_map(cut_points).collect()
    };
    let on_ground = |doc: &StudioDoc, id: u64| {
        let s = faces(doc, ground)[0].surface.clone();
        let points = rim(doc, id);
        assert!(points.len() > 20);
        let s = NearestOn::new(&s);
        for p in points {
            assert!(s.distance(p) < 1e-4, "{}", s.distance(p));
        }
    };
    on_ground(&doc, id);
    on_ground(&doc, top);
    let rim = rim(&doc, id);
    // The ground moves, tilts and is pulled up at a point.
    for json in [
        format!(r#"{{"op":"translate","ids":[{ground}],"dx":0.2,"dz":0.6}}"#),
        format!(r#"{{"op":"rotate","ids":[{ground}],"axis":"x","deg":12}}"#),
        format!(r#"{{"op":"move_cv","id":{ground},"cv_index":40,"dz":0.8}}"#),
    ] {
        let message = run(&mut doc, &json);
        assert!(message.contains("followed"), "{message}");
        no_errors(&doc);
        on_ground(&doc, id);
        on_ground(&doc, top);
        let both = area(&faces(&doc, id)) + area(&faces(&doc, top));
        assert!(
            (both / whole_horn - 1.0).abs() < 2e-3,
            "{both} {whole_horn}"
        );
    }
    // The other way round there is a hole in the hills, where the rim of the horn was.
    let mut doc = empty();
    let ground = put(&mut doc, "Hills", vec![hills()]);
    let id = horn(&mut doc, false);
    let middle = rim.iter().fold(DVec3::ZERO, |s, p| s + *p) / rim.len() as f64;
    run(&mut doc, &trim(ground, id, middle, "rest"));
    let f = &faces(&doc, ground)[0];
    assert_eq!(f.inner_loops.len(), 1);
    let gone = whole_ground - area(&faces(&doc, ground));
    assert!((1.0..8.0).contains(&gone), "{gone}");
    let wall = &faces(&doc, id)[0].surface;
    let wall = NearestOn::new(wall);
    assert!(cut_points(f).iter().all(|p| wall.distance(*p) < 1e-4));
}

#[test]
fn a_loop_drawn_above_cuts_a_pebble() {
    let mut doc = empty();
    let id = put(&mut doc, "Pebble", vec![pebble(DVec3::ZERO, 2.0)]);
    let whole = area(&faces(&doc, id));
    let points: Vec<DVec3> = (0..=24)
        .map(|k| {
            let t = f64::from(k % 24) * TAU / 24.0;
            let r = 0.7 + 0.15 * (3.0 * t).sin();
            DVec3::new(r * t.cos(), r * t.sin(), 4.0)
        })
        .collect();
    let curve = through(&points, 3).unwrap();
    let ring = put_curve(&mut doc, curve.clone());
    run(
        &mut doc,
        &format!(
            r#"{{"op":"trim_surface","id":{id},"face":1,"by":[{ring}],"at":[0,0,1.4],"along":"z","keep":"both","live":true}}"#
        ),
    );
    let cap = last(&doc);
    let (rest, piece) = (area(&faces(&doc, id)), area(&faces(&doc, cap)));
    assert!(
        ((rest + piece) / whole - 1.0).abs() < 3e-3,
        "{rest} + {piece} is not {whole}"
    );
    let above = points_on(&curve, 400);
    for p in faces(&doc, cap).iter().flat_map(cut_points) {
        let off = to_line(DVec3::new(p.x, p.y, 4.0), &above);
        assert!(off < 2e-3, "{off}");
    }
}

#[test]
fn hills_go_on_at_cut_edges_with_an_even_width() {
    let mut doc = empty();
    let id = put(&mut doc, "Hills", vec![hills()]);
    let line: Vec<DVec3> = (0..9)
        .map(|k| {
            let x = f64::from(k) - 4.0;
            DVec3::new(1.2 * x, 1.0 + 0.5 * (0.8 * x).sin(), 0.0)
        })
        .collect();
    let curve = put_curve(&mut doc, through(&line, 3).unwrap());
    run(
        &mut doc,
        &format!(
            r#"{{"op":"trim_surface","id":{id},"face":1,"by":[{curve}],"at":[0,3,0],"along":"z"}}"#
        ),
    );
    let cut = faces(&doc, id)[0].clone();
    let old = cut_points(&cut);
    let edge = {
        let b = doc.bodies.iter().find(|b| b.id == id).unwrap();
        let far = |p: DVec2| (p.x - 0.5).abs() + (p.y - 0.62).abs();
        let e = b.cache.edges_meta.iter();
        e.min_by(|a, b| far(a.at).total_cmp(&far(b.at))).unwrap().at
    };
    for (shape, lengths) in [
        ("natural", &[0.4, 2.4][..]),
        ("line", &[2.4]),
        ("arc", &[2.4]),
    ] {
        for &length in lengths {
            let mut doc = doc.clone();
            run(
                &mut doc,
                &format!(
                    r#"{{"op":"extend_surface","id":{id},"face":1,"edge":"click","edge_at":[{},{}],"length":{length},"shape":"{shape}"}}"#,
                    edge.x, edge.y
                ),
            );
            let f = &faces(&doc, id)[0];
            assert!(
                area(std::slice::from_ref(f)) > area(std::slice::from_ref(&cut)) + 5.0 * length
            );
            // What was there stays exactly.
            let now = NearestOn::new(&f.surface);
            for p in old.iter().step_by(4) {
                assert!(now.distance(*p) < 1e-7);
            }
            // The chord is a little shorter than the way along the hills.
            let ends = cut_points(f);
            let border: Vec<DVec3> = ends
                .into_iter()
                .filter(|p| p.x.abs() < 2.5 && p.y > 0.3)
                .collect();
            assert!(border.len() > 5, "{shape} {length}");
            for p in border {
                let off = to_line(p, &old);
                assert!(
                    off < 1.005 * length && off > 0.8 * length,
                    "{shape}: {off} of {length}"
                );
            }
        }
    }
}

#[test]
fn a_loop_pulled_onto_a_horn_cuts_also_over_the_seam() {
    for turn in [0.0, 1.6, 3.1] {
        let mut doc = empty();
        let id = horn(&mut doc, false);
        let whole = area(&faces(&doc, id));
        let s = faces(&doc, id)[0].surface.clone();
        // A bent loop just outside the wall.
        let points: Vec<DVec3> = (0..=20)
            .map(|k| {
                let t = f64::from(k % 20) * TAU / 20.0;
                let u = (turn + 0.45 * t.cos()) / TAU;
                let e = s.evaluate(u.rem_euclid(1.0), 0.45 + 0.12 * t.sin());
                e.point + e.normal().unwrap() * 0.02
            })
            .collect();
        let ring = put_curve(&mut doc, through(&points, 3).unwrap());
        let at = s.evaluate(turn / TAU, 0.45).point;
        run(
            &mut doc,
            &format!(
                r#"{{"op":"trim_surface","id":{id},"face":1,"by":[{ring}],"at":[{},{},{}],"keep":"both","along":"normal","live":true}}"#,
                at.x, at.y, at.z
            ),
        );
        let (rest, piece) = (area(&faces(&doc, id)), area(&faces(&doc, last(&doc))));
        assert!(
            ((rest + piece) / whole - 1.0).abs() < 3e-3,
            "{turn}: {rest} + {piece} is not {whole}"
        );
        assert!(
            piece < 0.2 * whole && piece > 0.01 * whole,
            "{turn}: {piece} of {whole}"
        );
    }
}
