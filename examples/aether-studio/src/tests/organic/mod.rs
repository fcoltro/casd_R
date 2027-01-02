//! The tools on freely curved shapes: hills, pebbles, horns. All of them are measured.

use std::f64::consts::TAU;

use kernel_geom::{
    Axis3, NearestOn, NurbsCurve, NurbsSurface, ParametricCurve, ParametricSurface, SurfaceEval,
    TrimmedNurbsSurface, tessellate_faces,
};
use kernel_math::{DVec2, DVec3};

mod cutting;
mod energy;
mod fender;
mod joining;
mod making;
mod mouse;

use crate::curves::shape::{mapped, through};
use crate::document::state::StudioDoc;
use crate::objects::kind::BodyKind;

fn empty() -> StudioDoc {
    let mut doc = StudioDoc::new();
    doc.load_preset("empty").unwrap();
    doc
}

fn run(doc: &mut StudioDoc, json: &str) -> String {
    doc.run(json, &Default::default())
        .unwrap_or_else(|e| panic!("{json}: {e}"))
}

fn last(doc: &StudioDoc) -> u64 {
    doc.bodies.last().unwrap().id
}

fn faces(doc: &StudioDoc, id: u64) -> Vec<TrimmedNurbsSurface> {
    doc.bodies.iter().find(|b| b.id == id).unwrap().kind.faces()
}

/// Puts a surface into the scene, as if it had been opened from a file.
fn put(doc: &mut StudioDoc, name: &str, faces: Vec<NurbsSurface>) -> u64 {
    let faces = faces.into_iter().map(TrimmedNurbsSurface::untrimmed);
    let id = doc.add_body(
        name,
        BodyKind::Surfaces {
            faces: faces.collect(),
        },
    );
    doc.feature_seed_bodies = doc.bodies.clone();
    doc.feature_seed_next_id = doc.next_id;
    id
}

fn put_curve(doc: &mut StudioDoc, curve: NurbsCurve) -> u64 {
    let closed = crate::curves::shape::is_closed(&curve);
    let id = doc.add_body("Curve", BodyKind::Curve3D { curve, closed });
    doc.feature_seed_bodies = doc.bodies.clone();
    doc.feature_seed_next_id = doc.next_id;
    id
}

/// A cubic surface with control points in even steps over a square, moved by `bend`.
fn sheet(n: usize, bend: impl Fn(f64, f64) -> DVec3) -> NurbsSurface {
    let mut knots = vec![0.0; 3];
    knots.extend((0..=n - 3).map(|k| k as f64 / (n - 3) as f64));
    knots.extend([1.0; 3]);
    let at = |k: usize| k as f64 / (n - 1) as f64 * 2.0 - 1.0;
    let points: Vec<DVec3> = (0..n)
        .flat_map(|i| (0..n).map(move |j| (i, j)))
        .map(|(i, j)| bend(at(i), at(j)))
        .collect();
    NurbsSurface::new(3, 3, knots.clone(), knots, n, n, &points, &vec![1.0; n * n]).unwrap()
}

/// Soft hills over about 8 by 8.
fn hills() -> NurbsSurface {
    sheet(9, |x, y| {
        let z = 0.7 * (2.1 * x + 0.4).sin() * (1.7 * y).cos() + 0.35 * (3.0 * y + x).sin();
        DVec3::new(
            4.0 * x + 0.3 * (2.0 * y).sin(),
            4.0 * y + 0.25 * (2.5 * x).cos(),
            z,
        )
    })
}

/// Bent up one way and down the other.
fn saddle() -> NurbsSurface {
    sheet(6, |x, y| {
        DVec3::new(
            3.0 * x,
            3.0 * y + 0.4 * x * x,
            0.9 * (x * x - y * y) + 0.3 * x * y,
        )
    })
}

/// A ring that is not round and not flat.
fn ring(frame: Axis3, r: f64, turn: f64) -> NurbsCurve {
    let circle = NurbsCurve::circle(Axis3::world(DVec3::ZERO), r).unwrap();
    // A smooth map of the plane that keeps the circle smooth: lengthened and sheared.
    mapped(&circle, |p| {
        let (x, y) = (1.3 * p.x + 0.2 * p.y, 0.8 * p.y);
        let (s, c) = turn.sin_cos();
        frame.to_world_point(DVec3::new(c * x - s * y, s * x + c * y, 0.15 * p.x))
    })
}

/// A horn along a bent and twisted line, getting thinner.
fn horn_rings() -> Vec<NurbsCurve> {
    (0..7)
        .map(|k| {
            let t = f64::from(k) / 6.0;
            let at = DVec3::new(
                1.6 * (1.0 - (1.5 * t).cos()),
                0.5 * (2.0 * t).sin(),
                5.0 * t - 2.0,
            );
            let way = DVec3::new(2.4 * (1.5 * t).sin(), (2.0 * t).cos(), 5.0);
            let frame = Axis3::from_origin_z(at, way).unwrap();
            ring(frame, 1.2 - 0.8 * t, 0.4 * t)
        })
        .collect()
}

fn horn(doc: &mut StudioDoc, ends: bool) -> u64 {
    let ids: Vec<u64> = (horn_rings().into_iter())
        .map(|c| put_curve(doc, c))
        .collect();
    run(
        doc,
        &format!(r#"{{"op":"loft","ids":{ids:?},"solid":{ends}}}"#),
    );
    last(doc)
}

/// A ball pressed, leaned and pulled into an egg.
fn pebble(at: DVec3, size: f64) -> NurbsSurface {
    let ball = NurbsSurface::sphere(Axis3::world(DVec3::ZERO), 1.0).unwrap();
    let map = |p: DVec3| at + DVec3::new(1.4 * p.x + 0.3 * p.z, p.y + 0.2 * p.x, 0.7 * p.z) * size;
    let n = ball.nu() * ball.nv();
    let hom = ball.control_points_hom();
    let points: Vec<DVec3> = hom.iter().map(|h| map(h.truncate() / h.w)).collect();
    let weights: Vec<f64> = hom.iter().map(|h| h.w).collect();
    assert_eq!(points.len(), n);
    let (ku, kv) = (ball.knots_u().to_vec(), ball.knots_v().to_vec());
    NurbsSurface::new(
        ball.deg_u(),
        ball.deg_v(),
        ku,
        kv,
        ball.nu(),
        ball.nv(),
        &points,
        &weights,
    )
    .unwrap()
}

fn area(faces: &[TrimmedNurbsSurface]) -> f64 {
    let m = tessellate_faces(faces, 48, 48);
    (m.triangles.iter())
        .map(|t| {
            let [a, b, c] = t.map(|i| m.positions[i as usize]);
            0.5 * (b - a).cross(c - a).length()
        })
        .sum()
}

fn points_on(c: &NurbsCurve, n: u32) -> Vec<DVec3> {
    let (a, b) = c.domain();
    let at = |k: u32| a + (b - a) * f64::from(k) / f64::from(n);
    (0..=n).map(|k| c.evaluate(at(k)).point).collect()
}

fn to_line(p: DVec3, line: &[DVec3]) -> f64 {
    line.windows(2)
        .map(|w| {
            let d = w[1] - w[0];
            let t = ((p - w[0]).dot(d) / d.length_squared().max(1e-300)).clamp(0.0, 1.0);
            (w[0] + d * t - p).length()
        })
        .fold(f64::MAX, f64::min)
}

/// Points along the trims of a face that do not lie on a side of its surface.
fn cut_points(f: &TrimmedNurbsSurface) -> Vec<DVec3> {
    let (u, v) = (f.surface.domain_u(), f.surface.domain_v());
    let on = |x: f64, d: (f64, f64)| (x - d.0).min(d.1 - x) < 1e-7 * (d.1 - d.0);
    f.loops()
        .flat_map(|l| &l.points_uv)
        .filter(|p| !on(p.x, u) && !on(p.y, v))
        .map(|p| f.surface.evaluate(p.x, p.y).point)
        .collect()
}

/// A point on one of the four sides of a surface.
fn on_side(s: &NurbsSurface, side: usize, t: f64) -> SurfaceEval {
    let (u, v) = (s.domain_u(), s.domain_v());
    let at = |d: (f64, f64)| d.0 + (d.1 - d.0) * t;
    match side {
        0 => s.evaluate(u.0, at(v)),
        1 => s.evaluate(u.1, at(v)),
        2 => s.evaluate(at(u), v.0),
        _ => s.evaluate(at(u), v.1),
    }
}

/// The side of a surface that lies on another one, with the largest gap and the largest angle
/// between the two along it.
fn seam(s: &NurbsSurface, wall: &NurbsSurface) -> (f64, f64) {
    let near = NearestOn::new(wall);
    let gap = |side: usize, n: u32| {
        (0..=n)
            .map(|i| near.distance(on_side(s, side, f64::from(i) / f64::from(n)).point))
            .fold(0.0, f64::max)
    };
    let side = (0..4)
        .min_by(|a, b| gap(*a, 4).total_cmp(&gap(*b, 4)))
        .unwrap();
    let angle = (1..30)
        .map(|i| {
            let e = on_side(s, side, f64::from(i) / 30.0);
            let uv = near.find(e.point).0;
            let other = wall.evaluate(uv.x, uv.y).normal().unwrap();
            let cos = e.normal().unwrap().dot(other);
            cos.abs().min(1.0).acos().to_degrees()
        })
        .fold(0.0, f64::max);
    (gap(side, 30), angle)
}

fn no_errors(doc: &StudioDoc) {
    for f in &doc.features {
        assert!(!f.status.is_error(), "{}: {:?}", f.name, f.status);
    }
}

/// A volume closed by triangles that all look outwards.
fn volume(faces: &[TrimmedNurbsSurface]) -> f64 {
    let m = tessellate_faces(faces, 48, 48);
    (m.triangles.iter())
        .map(|t| {
            let [a, b, c] = t.map(|i| m.positions[i as usize]);
            a.dot(b.cross(c)) / 6.0
        })
        .sum()
}
