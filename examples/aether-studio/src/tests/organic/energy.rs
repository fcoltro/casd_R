//! The Energy Patch: three or more edges, up to G3, and the least bending inside.

use kernel_geom::{EdgeSide, TrimLoop2D, principal_curvatures};

use super::*;
use crate::surfaces::energy::EdgePick;

/// The edge of an object that passes a point.
fn edge_at(doc: &StudioDoc, body: u64, near: DVec3, level: usize) -> EdgePick {
    let b = doc.bodies.iter().find(|b| b.id == body).unwrap();
    let edge = (b.cache.edges_meta.iter())
        .min_by(|a, b| to_line(near, &a.points).total_cmp(&to_line(near, &b.points)))
        .unwrap();
    EdgePick {
        body,
        face: edge.face_index,
        at: edge.at,
        level,
    }
}

fn patch(doc: &mut StudioDoc, picks: &[EdgePick], more: &str) -> String {
    let mut ids: Vec<u64> = picks.iter().map(|p| p.body).collect();
    ids.dedup();
    let edges = EdgePick::write(picks);
    run(
        doc,
        &format!(
            r#"{{"op":"fill_surface","ids":{ids:?},"edges":{edges},"tolerance":0.002,"live":true{more}}}"#
        ),
    )
}

/// Hills with a hole of `n` sides, cut by trims that are slightly bent, and points half-way along
/// the sides of the hole.
fn holed(doc: &mut StudioDoc, n: usize) -> (u64, NurbsSurface, Vec<DVec3>) {
    let s = hills();
    let corner = |k: usize| {
        let t = (k % n) as f64 / n as f64 * TAU + 0.3;
        DVec2::new(0.5 + 0.22 * t.cos(), 0.5 + 0.2 * t.sin())
    };
    let side = |k: usize, t: f64| {
        let (a, b) = (corner(k), corner(k + 1));
        let d = b - a;
        a + d * t + DVec2::new(d.y, -d.x) * (0.25 * t * (1.0 - t))
    };
    let hole: Vec<DVec2> = (0..n)
        .flat_map(|k| (0..60).map(move |i| (k, f64::from(i) / 60.0)))
        .map(|(k, t)| side(k, t))
        .collect();
    let middles = (0..n)
        .map(|k| side(k, 0.5))
        .map(|p| s.evaluate(p.x, p.y).point);
    let middles = middles.collect();
    let (u, v) = (s.domain_u(), s.domain_v());
    let outer = TrimLoop2D::rectangle(u, v, true).unwrap();
    let hole = TrimLoop2D {
        points_uv: hole.into_iter().rev().collect(),
        is_outer: false,
    };
    let face = TrimmedNurbsSurface::with_trim_loops(s.clone(), outer, vec![hole]).unwrap();
    let id = doc.add_body("Hills", BodyKind::Surfaces { faces: vec![face] });
    doc.feature_seed_bodies = doc.bodies.clone();
    doc.feature_seed_next_id = doc.next_id;
    (id, s, middles)
}

/// The largest gap, angle and difference in curvature between a patch and the surface around it.
fn fit(f: &TrimmedNurbsSurface, wall: &NurbsSurface) -> [f64; 3] {
    let near = NearestOn::new(wall);
    let border: Vec<DVec2> = if f.is_whole() {
        let (u, v) = (f.surface.domain_u(), f.surface.domain_v());
        let at = |d: (f64, f64), t: f64| d.0 + (d.1 - d.0) * t;
        (1..40)
            .map(|k| f64::from(k) / 40.0)
            .flat_map(|t| {
                [
                    DVec2::new(u.0, at(v, t)),
                    DVec2::new(u.1, at(v, t)),
                    DVec2::new(at(u, t), v.0),
                    DVec2::new(at(u, t), v.1),
                ]
            })
            .collect()
    } else {
        f.outer_loop.points_uv.clone()
    };
    let mut worst = [0.0_f64; 3];
    for p in border {
        let e = f.surface.evaluate(p.x, p.y);
        let (at, ..) = near.find(e.point);
        let o = wall.evaluate(at.x, at.y);
        let cos = e.normal().unwrap().dot(o.normal().unwrap());
        // Whichever way the normal points.
        let bend = |e: &SurfaceEval, sign: f64| {
            let (a, b) = principal_curvatures(e).unwrap();
            let (a, b) = (a * sign, b * sign);
            [a.min(b), a.max(b)]
        };
        let (a, b) = (bend(&e, cos.signum()), bend(&o, 1.0));
        let off = [
            (e.point - o.point).length(),
            cos.abs().min(1.0).acos().to_degrees(),
            (a[0] - b[0]).abs().max((a[1] - b[1]).abs()),
        ];
        for (w, o) in worst.iter_mut().zip(off) {
            *w = w.max(o);
        }
    }
    worst
}

#[test]
fn a_cut_hole_with_any_number_of_sides_closes_up_to_g3() {
    let check = |n: usize, level: usize| {
        let mut doc = empty();
        let (id, s, middles) = holed(&mut doc, n);
        let picks: Vec<EdgePick> = (middles.iter())
            .map(|p| edge_at(&doc, id, *p, level))
            .collect();
        let message = patch(&mut doc, &picks, "");
        assert!(message.contains(&format!("{n} sides")), "{message}");
        let f = &faces(&doc, last(&doc))[0];
        let [gap, angle, bend] = fit(f, &s);
        assert!(gap < 1e-4, "{n} sides, G{level}: {gap}");
        assert!(level < 1 || angle < 0.05, "{n} sides, G{level}: {angle}°");
        assert!(level < 2 || bend < 0.01, "{n} sides, G{level}: {bend}");
        assert!(!message.contains("WARNING"), "{message}");
    };
    std::thread::scope(|all| {
        for n in [3, 4, 5, 6, 8] {
            all.spawn(move || (0..=3).for_each(|level| check(n, level)));
        }
    });
}

#[test]
fn each_edge_has_its_own_continuity() {
    let mut doc = empty();
    let s = hills();
    let (a, b) = (0.35, 0.65);
    // One joined object around the opening.
    let walls = [
        ([0.0, a], [0.0, 1.0]),
        ([b, 1.0], [0.0, 1.0]),
        ([a, b], [0.0, a]),
        ([a, b], [b, 1.0]),
    ]
    .map(|(u, v)| s.sub_patch(u[0], u[1], v[0], v[1]));
    // The whole sides of the long ones reach past the opening, so those are cut to it.
    let short = |w: &NurbsSurface| w.sub_patch(w.domain_u().0, w.domain_u().1, a, b);
    let walls = vec![
        short(&walls[0]),
        short(&walls[1]),
        walls[2].clone(),
        walls[3].clone(),
    ];
    let id = put(&mut doc, "Walls", walls);
    let middle = 0.5 * (a + b);
    let sides = [
        (EdgeSide::U0, DVec2::new(a, middle)),
        (EdgeSide::U1, DVec2::new(b, middle)),
        (EdgeSide::V0, DVec2::new(middle, a)),
        (EdgeSide::V1, DVec2::new(middle, b)),
    ];
    let levels = [0, 1, 2, 3];
    let picks: Vec<EdgePick> = (sides.iter().zip(levels))
        .map(|((_, p), level)| edge_at(&doc, id, s.evaluate(p.x, p.y).point, level))
        .collect();
    for bulge in [0.0, 0.4, -0.8] {
        let message = patch(&mut doc, &picks, &format!(r#","bubble":{bulge}"#));
        println!("{message}");
        assert!(!message.contains("WARNING"), "{message}");
    }
    let f = faces(&doc, last(&doc))[0].surface.clone();
    let angle = |at: DVec2| {
        let o = s.evaluate(at.x, at.y);
        let p = NearestOn::new(&f).find(o.point).0;
        let cos = f
            .evaluate(p.x, p.y)
            .normal()
            .unwrap()
            .dot(o.normal().unwrap());
        cos.abs().min(1.0).acos().to_degrees()
    };
    let angles = sides.map(|(_, p)| angle(p));
    // Pushed up in the middle, only the free side leaves at an angle.
    assert!(angles[0] > 3.0, "{angles:?}");
    assert!(angles[1..].iter().all(|a| *a < 0.3), "{angles:?}");
}

/// What the patch makes as small as it can.
fn bending(s: &NurbsSurface) -> f64 {
    let n = 60;
    let mid = |k: i32| (f64::from(k) + 0.5) / f64::from(n);
    let (u, v) = (s.domain_u(), s.domain_v());
    (0..n * n)
        .map(|k| {
            let e = s.evaluate(
                u.0 + (u.1 - u.0) * mid(k / n),
                v.0 + (v.1 - v.0) * mid(k % n),
            );
            let (a, b) = principal_curvatures(&e).unwrap();
            (a * a + b * b) * e.du.cross(e.dv).length()
        })
        .sum::<f64>()
        / f64::from(n * n)
        * (u.1 - u.0)
        * (v.1 - v.0)
}

#[test]
fn it_bends_less_than_an_even_mix_of_the_sides() {
    let mut doc = empty();
    let p = |x: f64, y: f64, z: f64| DVec3::new(x, y, z);
    let lines = [
        [
            p(0.0, 0.0, 0.0),
            p(1.5, -0.3, 1.2),
            p(3.0, 0.2, -0.4),
            p(4.0, 0.0, 0.5),
        ],
        [
            p(4.0, 0.0, 0.5),
            p(4.4, 1.0, 0.9),
            p(3.8, 2.0, 0.1),
            p(4.0, 3.5, 0.0),
        ],
        [
            p(4.0, 3.5, 0.0),
            p(2.7, 3.8, 1.0),
            p(1.2, 3.2, 1.1),
            p(0.0, 3.0, 0.0),
        ],
        [
            p(0.0, 3.0, 0.0),
            p(-0.4, 2.0, 0.8),
            p(0.3, 1.0, -0.5),
            p(0.0, 0.0, 0.0),
        ],
    ];
    let ids = lines.map(|l| put_curve(&mut doc, through(&l, 3).unwrap()));
    let mut least = Vec::new();
    for energy in [false, true] {
        run(
            &mut doc,
            &format!(r#"{{"op":"square_patch","ids":{ids:?},"energy":{energy}}}"#),
        );
        let s = faces(&doc, last(&doc))[0].surface.clone();
        let near = NearestOn::new(&s);
        for id in ids {
            let BodyKind::Curve3D { curve, .. } =
                &doc.bodies.iter().find(|b| b.id == id).unwrap().kind
            else {
                panic!()
            };
            for q in points_on(curve, 20) {
                assert!(near.distance(q) < 1e-3, "{}", near.distance(q));
            }
        }
        least.push(bending(&s));
    }
    assert!(least[1] < 0.95 * least[0], "{least:?}");
}

#[test]
fn a_patch_follows_the_surface_that_it_closes() {
    let mut doc = empty();
    let (id, _, middles) = holed(&mut doc, 5);
    let picks: Vec<EdgePick> = middles.iter().map(|p| edge_at(&doc, id, *p, 2)).collect();
    patch(&mut doc, &picks, "");
    let of = |doc: &StudioDoc| fit(&faces(doc, last(doc))[0], &faces(doc, id)[0].surface);
    assert!(of(&doc)[1] < 0.5);
    run(
        &mut doc,
        &format!(r#"{{"op":"move_cv","id":{id},"cv_index":39,"dz":0.6}}"#),
    );
    no_errors(&doc);
    let [gap, angle, _] = of(&doc);
    assert!(gap < 2e-3 && angle < 0.5, "{gap}, {angle}°");
}

#[test]
fn what_it_cannot_close_is_said() {
    let mut doc = empty();
    let (id, _, middles) = holed(&mut doc, 5);
    let picks: Vec<EdgePick> = middles.iter().map(|p| edge_at(&doc, id, *p, 1)).collect();
    let mut said = |picks: &[EdgePick]| {
        let edges = EdgePick::write(picks);
        let json = format!(r#"{{"op":"fill_surface","ids":[{id}],"edges":{edges}}}"#);
        let before = doc.bodies.len();
        let e = doc.execute_command(&json).unwrap_err();
        assert_eq!(doc.bodies.len(), before);
        e
    };
    assert!(said(&picks[..2]).contains("three or more"));
    assert!(said(&picks[..4]).contains("closed loop"));
    let mut lost = picks.clone();
    lost[0].face = 7;
    assert!(said(&lost).contains("no longer has"));
}

#[test]
fn a_box_gets_a_dome_over_its_walls() {
    let check = |level: usize| {
        for bulge in [0.0, 0.5] {
            let mut doc = empty();
            run(&mut doc, r#"{"op":"create_box","w":3,"d":3,"h":2}"#);
            let id = last(&doc);
            let cache = &doc.bodies[0].cache;
            let top = cache.aabb_max.z;
            let picks: Vec<EdgePick> = (cache.edges_meta.iter())
                .filter(|e| e.points.iter().all(|p| p.z > top - 1e-6))
                .map(|e| EdgePick {
                    body: id,
                    face: e.face_index,
                    at: e.at,
                    level,
                })
                .collect();
            let message = patch(&mut doc, &picks, &format!(r#","bubble":{bulge}"#));
            let s = faces(&doc, last(&doc))[0].surface.clone();
            let height = doc.bodies.last().unwrap().cache.aabb_max.z - top;
            if level == 0 {
                assert!((height - bulge).abs() < 0.01, "{height}");
                continue;
            }
            // It goes up along the walls, but at the corners two of them contradict each other.
            assert!(message.contains("90° apart"), "{message}");
            assert!(
                height > 0.5 + 0.9 * bulge && height < 1.0 + bulge,
                "{height}"
            );
            for side in 0..4 {
                let n = on_side(&s, side, 0.5).normal().unwrap();
                assert!(n.z.abs() < 0.01, "G{level}, {bulge}: {n:?}");
            }
        }
    };
    std::thread::scope(|all| {
        for level in 0..=3 {
            all.spawn(move || check(level));
        }
    });
}
