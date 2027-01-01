//! Pure NURBS exchange through IGES 5.3 and STEP: exact round trips of our
//! own files, and hand-written files that use what other systems use.

use std::collections::{HashMap, HashSet};
use std::f64::consts::{PI, TAU};

use kernel_geom::{
    Axis3, NurbsCurve, NurbsSurface, ParametricCurve, ParametricSurface, TrimLoop2D,
    TrimmedNurbsSurface,
};
use kernel_io::{
    NurbsModelRef, export_nurbs_model_iges, export_nurbs_model_step, import_iges_file,
    import_step_nurbs,
};
use kernel_math::{DVec2, DVec3, DVec4};

fn v(x: f64, y: f64, z: f64) -> DVec3 {
    DVec3::new(x, y, z)
}

fn frame(origin: DVec3) -> Axis3 {
    Axis3 {
        origin,
        x_axis: DVec3::X,
        y_axis: DVec3::Y,
        z_axis: DVec3::Z,
    }
}

fn circle_uv(c: (f64, f64), r: (f64, f64), n: usize) -> Vec<DVec2> {
    let at = |i: usize| {
        let (s, k) = (TAU * i as f64 / n as f64).sin_cos();
        DVec2::new(c.0 + r.0 * k, c.1 + r.1 * s)
    };
    (0..n).map(at).collect()
}

/// A wavy rational surface with uneven inner knots, and numbers that need all their digits.
fn wavy() -> NurbsSurface {
    let (nu, nv) = (6, 5);
    let (mut p, mut w) = (Vec::new(), Vec::new());
    for i in 0..nu {
        for j in 0..nv {
            let (x, y) = (f64::from(i) * 10.0 / 3.0, f64::from(j) * 7.0 / 3.0);
            p.push(v(x, y, (x * 0.7).sin() * 1.1 + (y * 0.9).cos() / 3.0));
            w.push(1.0 + 0.3 * ((i * j) as f64).sin());
        }
    }
    let ku = vec![-1.0, -1.0, -1.0, -1.0, 0.1, 1.0 / 3.0, 2.0, 2.0, 2.0, 2.0];
    let kv = vec![0.0, 0.0, 0.0, PI / 3.0, PI / 1.5, 3.0, 3.0, 3.0];
    NurbsSurface::new(3, 2, ku, kv, nu as usize, nv as usize, &p, &w).unwrap()
}

fn trimmed_wavy() -> TrimmedNurbsSurface {
    let outer = circle_uv((0.5, 1.5), (1.4, 1.45), 180);
    let holes = [
        circle_uv((0.0, 1.4), (0.3, 0.3), 72),
        vec![
            DVec2::new(1.0, 1.0),
            DVec2::new(1.3, 1.0),
            DVec2::new(1.3, 1.7),
        ],
    ];
    let outer = TrimLoop2D::new(outer, true).unwrap();
    let holes = holes.map(|h| TrimLoop2D::new(h, false).unwrap()).to_vec();
    TrimmedNurbsSurface::with_trim_loops(wavy(), outer, holes).unwrap()
}

fn arc() -> NurbsCurve {
    NurbsCurve::arc(frame(v(1.0, 2.0, 3.0)), 7.0 / 3.0, 0.3, 4.0).unwrap()
}

/// Largest difference between two lists of homogeneous points.
fn apart(a: &[DVec4], b: &[DVec4]) -> f64 {
    assert_eq!(a.len(), b.len());
    let d = |a: &DVec4, b: &DVec4| (a.truncate() - b.truncate()).length() + (a.w - b.w).abs();
    a.iter().zip(b).map(|(a, b)| d(a, b)).fold(0.0, f64::max)
}

#[track_caller]
fn same_surface(a: &NurbsSurface, b: &NurbsSurface) {
    assert_eq!(
        (a.deg_u(), a.deg_v(), a.nu(), a.nv()),
        (b.deg_u(), b.deg_v(), b.nu(), b.nv())
    );
    assert_eq!((a.knots_u(), a.knots_v()), (b.knots_u(), b.knots_v()));
    // Points are stored divided by their weight, which rounds the last digit.
    assert!(apart(a.control_points_hom(), b.control_points_hom()) < 1e-14);
}

#[track_caller]
fn same_curve(a: &NurbsCurve, b: &NurbsCurve) {
    assert_eq!((a.degree(), a.knots()), (b.degree(), b.knots()));
    assert!(apart(a.control_points_hom(), b.control_points_hom()) < 1e-14);
}

/// Loops agree up to where they start, and up to added points on their sides.
#[track_caller]
fn same_trim(a: &TrimmedNurbsSurface, b: &TrimmedNurbsSurface, tol: f64) {
    assert_eq!(a.inner_loops.len(), b.inner_loops.len());
    let (mut la, mut lb) = (vec![&a.outer_loop], vec![&b.outer_loop]);
    la.extend(&a.inner_loops);
    lb.extend(&b.inner_loops);
    for (a, b) in la.iter().zip(&lb) {
        assert!((a.signed_area() - b.signed_area()).abs() <= tol * a.signed_area().abs());
        let to_side = |p: DVec2, l: &TrimLoop2D| {
            let q = &l.points_uv;
            let d = |i: usize| {
                let (o, e) = (q[i], q[(i + 1) % q.len()] - q[i]);
                let t = ((p - o).dot(e) / e.length_squared()).clamp(0.0, 1.0);
                (p - o - t * e).length()
            };
            (0..q.len()).map(d).fold(f64::INFINITY, f64::min)
        };
        assert!(a.points_uv.iter().all(|&p| to_side(p, b) <= tol));
        assert!(b.points_uv.iter().all(|&p| to_side(p, a) <= tol));
    }
}

#[test]
fn iges_round_trip_is_exact() {
    let (s, t, c) = (wavy(), trimmed_wavy(), arc());
    let model = NurbsModelRef {
        surfaces: &[&s],
        trimmed: &[&t],
        curves: &[&c],
    };
    let text = export_nurbs_model_iges("Kotflügel, links; 1", &model);
    assert!(text.lines().all(|l| l.len() == 80 && l.is_ascii()));
    let r = import_iges_file(&text).unwrap();
    assert!(
        r.warnings.is_empty() && r.skipped.is_empty(),
        "{:?}",
        r.warnings
    );
    assert_eq!(
        (r.surfaces.len(), r.trimmed.len(), r.curves.len()),
        (1, 1, 1)
    );
    same_surface(&r.surfaces[0], &s);
    same_surface(&r.trimmed[0].surface, &t.surface);
    same_curve(&r.curves[0], &c);
    same_trim(&t, &r.trimmed[0], 1e-15);
}

/// Checks the sections, pointers and counts of an IGES file against the format rules, and returns
/// the parameters of every entity by directory pointer.
fn read_strictly(text: &str) -> HashMap<usize, (usize, String, Vec<f64>)> {
    let section = |c: char| -> Vec<&str> {
        let lines: Vec<&str> = text
            .lines()
            .filter(|l| l.as_bytes()[72] as char == c)
            .collect();
        for (i, l) in lines.iter().enumerate() {
            assert_eq!(l[73..80].trim().parse(), Ok(i + 1));
        }
        lines
    };
    let order: String = text.lines().map(|l| l.as_bytes()[72] as char).collect();
    assert_eq!(
        order
            .trim_start_matches('S')
            .trim_start_matches('G')
            .trim_start_matches('D')
            .trim_start_matches('P'),
        "T"
    );
    let (d, p) = (section('D'), section('P'));
    let term = section('T')[0];
    let counts = [section('S').len(), section('G').len(), d.len(), p.len()];
    let expect: String = "SGDP"
        .chars()
        .zip(counts)
        .map(|(c, n)| format!("{c}{n:>7}"))
        .collect();
    assert_eq!(term[..32], expect);
    let mut out = HashMap::new();
    let mut next = 1;
    for (i, e) in d.chunks(2).enumerate() {
        let f = |l: usize, k: usize| e[l][8 * k..8 * k + 8].trim().parse::<usize>().unwrap();
        assert_eq!((f(0, 0), f(0, 1)), (f(1, 0), next));
        let cards = &p[next - 1..next - 1 + f(1, 3)];
        next += f(1, 3);
        assert!(
            cards
                .iter()
                .all(|c| c[65..72].trim().parse() == Ok(2 * i + 1))
        );
        let data: String = cards.iter().map(|c| c[..64].trim_end()).collect();
        let data = data.strip_suffix(';').unwrap();
        let data: Vec<f64> = data.split(',').map(|t| t.parse().unwrap()).collect();
        assert_eq!(data[0], f(0, 0) as f64);
        out.insert(2 * i + 1, (f(0, 0), e[0][64..72].to_string(), data));
    }
    assert_eq!(next, p.len() + 1);
    out
}

#[test]
fn iges_trim_curves_lie_on_the_surface() {
    let t = trimmed_wavy();
    let model = NurbsModelRef {
        trimmed: &[&t],
        ..NurbsModelRef::default()
    };
    let e = read_strictly(&export_nurbs_model_iges("part", &model));
    let face = e.values().find(|e| e.0 == 144).unwrap();
    assert_eq!(
        (face.1.as_str(), face.2[2], face.2[3]),
        ("00000000", 1.0, 2.0)
    );
    let curve = |id: f64| {
        let d = &e[&(id as usize)].2;
        let (n, deg) = (d[1] as usize + 1, d[2] as usize);
        let (k, w) = (7 + n + deg + 1, 7 + n + deg + 1 + n);
        assert_eq!(
            d.len(),
            w + 3 * n + 5,
            "parameter count of a type 126 entity"
        );
        let pts: Vec<DVec3> = d[w..w + 3 * n]
            .chunks(3)
            .map(|c| v(c[0], c[1], c[2]))
            .collect();
        NurbsCurve::new(deg, d[7..k].to_vec(), &pts, &d[k..w]).unwrap()
    };
    for &l in &face.2[4..] {
        let (kind, status, d) = &e[&(l as usize)];
        assert_eq!((*kind, status.as_str(), d[2]), (142, "00010000", face.2[1]));
        assert_eq!(e[&(d[3] as usize)].1, "00010500");
        let (uv, space) = (curve(d[3]), curve(d[4]));
        assert_eq!(uv.domain(), space.domain());
        let (a, b) = uv.domain();
        for i in 0..=997 {
            let x = a + (b - a) * f64::from(i) / 997.0;
            let p = uv.evaluate(x).point;
            let gap = t.surface.evaluate(p.x, p.y).point - space.evaluate(x).point;
            assert!(gap.length() < 1e-6, "{}", gap.length());
        }
    }
}

/// Checks that every reference resolves and returns the records by id.
fn step_records(text: &str) -> HashMap<usize, String> {
    let data = text
        .split("DATA;")
        .nth(1)
        .unwrap()
        .split("ENDSEC;")
        .next()
        .unwrap();
    let record = |l: &str| {
        let (id, body) = l.trim().trim_end_matches(';').split_once('=').unwrap();
        (id.trim()[1..].parse().unwrap(), body.trim().to_string())
    };
    let all: HashMap<usize, String> = data
        .lines()
        .filter(|l| !l.trim().is_empty())
        .map(record)
        .collect();
    for body in all.values() {
        assert_eq!(body.matches('(').count(), body.matches(')').count());
        for r in body.split('#').skip(1) {
            let n: String = r.chars().take_while(char::is_ascii_digit).collect();
            assert!(all.contains_key(&n.parse().unwrap()), "dangling #{n}");
        }
    }
    all
}

#[test]
fn step_round_trip_is_exact() {
    let (s, t, c) = (wavy(), trimmed_wavy(), arc());
    let model = NurbsModelRef {
        surfaces: &[&s],
        trimmed: &[&t],
        curves: &[&c],
    };
    let text = export_nurbs_model_step("it's a \\ part", &model);
    let records = step_records(&text);
    let count = |n: &str| {
        records
            .values()
            .filter(|r| r.starts_with(&format!("{n}(")))
            .count()
    };
    assert_eq!(
        (
            count("ADVANCED_FACE"),
            count("FACE_OUTER_BOUND"),
            count("FACE_BOUND")
        ),
        (1, 1, 2)
    );
    // The ring and the round hole are one edge each, the triangle is three.
    assert_eq!(
        (count("EDGE_CURVE"), count("PCURVE"), count("VERTEX_POINT")),
        (5, 5, 5)
    );
    let r = import_step_nurbs(&text).unwrap();
    assert!(
        r.warnings.is_empty() && r.skipped_faces.is_empty(),
        "{:?}",
        r.warnings
    );
    assert_eq!(
        (r.surfaces.len(), r.bodies.len(), r.curves.len()),
        (1, 1, 1)
    );
    assert_eq!((r.unit_name.as_str(), r.length_scale_to_mm), ("mm", 1.0));
    same_surface(&r.surfaces[0], &s);
    same_surface(&r.bodies[0][0].surface, &t.surface);
    same_curve(&r.curves[0], &c);
    same_trim(&t, &r.bodies[0][0], 1e-14);
}

#[test]
fn closed_surfaces_with_natural_edges_round_trip() {
    let shapes = [
        NurbsSurface::cylinder(frame(DVec3::ZERO), 3.0, 8.0).unwrap(),
        NurbsSurface::sphere(frame(v(1.0, 0.0, 0.0)), 4.0).unwrap(),
        NurbsSurface::torus(frame(DVec3::ZERO), 10.0, 3.0).unwrap(),
    ];
    for s in shapes {
        let t = TrimmedNurbsSurface::untrimmed(s);
        let model = NurbsModelRef {
            trimmed: &[&t],
            ..NurbsModelRef::default()
        };
        let iges = import_iges_file(&export_nurbs_model_iges("closed", &model)).unwrap();
        let text = export_nurbs_model_step("closed", &model);
        let step = import_step_nurbs(&text).unwrap();
        assert!(
            iges.warnings.is_empty() && step.warnings.is_empty(),
            "{:?}",
            step.warnings
        );
        for back in [&iges.trimmed[0], &step.bodies[0][0]] {
            same_surface(&back.surface, &t.surface);
            same_trim(&t, back, 1e-12);
        }
        // The same file without its curves on the surface: the trim must follow from 3D alone.
        let blind = text
            .replace("SURFACE_CURVE('', #", "SURFACE_CURVE('blind', #")
            .replace("PCURVE('', #", "PCURVE('', $, #");
        let step = import_step_nurbs(&blind).unwrap();
        assert!(step.warnings.is_empty(), "{:?}", step.warnings);
        same_trim(&t, &step.bodies[0][0], 1e-6);
    }
}

#[test]
fn trims_without_surface_curves_are_projected() {
    let t = trimmed_wavy();
    let model = NurbsModelRef {
        trimmed: &[&t],
        ..NurbsModelRef::default()
    };
    let step = export_nurbs_model_step("p", &model).replace("PCURVE('', #", "PCURVE('', $, #");
    let r = import_step_nurbs(&step).unwrap();
    assert!(r.warnings.is_empty(), "{:?}", r.warnings);
    same_trim(&t, &r.bodies[0][0], 2e-4);
}

/// Lays entities out as an IGES file with the given delimiters, so that tests can write files as
/// other systems do. Each entity is `(type, form, transformation, status, parameters)`.
fn iges_file(global: &str, entities: &[(usize, usize, usize, &str, &str)]) -> String {
    let (mut d, mut p) = (String::new(), String::new());
    let (mut nd, mut np) = (0, 0);
    for (kind, form, tf, status, params) in entities {
        let cards: Vec<&[u8]> = params.as_bytes().chunks(64).collect();
        let (start, pointer) = (np + 1, nd + 1);
        for c in &cards {
            np += 1;
            p += &format!(
                "{:<64}{pointer:>8}P{np:>7}\n",
                std::str::from_utf8(c).unwrap()
            );
        }
        d += &format!(
            "{kind:>8}{start:>8}{:>8}{:>8}{:>8}{:>8}{tf:>8}{:>8}{status:>8}D{:>7}\n",
            0,
            0,
            0,
            0,
            0,
            nd + 1
        );
        d += &format!(
            "{kind:>8}{:>8}{:>8}{:>8}{form:>8}{:>32}D{:>7}\n",
            0,
            0,
            cards.len(),
            "",
            nd + 2
        );
        nd += 2;
    }
    let g: String = global
        .as_bytes()
        .chunks(72)
        .enumerate()
        .map(|(i, c)| format!("{:<72}G{:>7}\n", std::str::from_utf8(c).unwrap(), i + 1))
        .collect();
    format!(
        "{:<72}S{:>7}\n{g}{d}{p}{:<72}T{:>7}\n",
        "made by hand", 1, "", 1
    )
}

const MM: &str = ",,4Hpart,8Hpart.igs,3Hsys,3Hpre,32,38,6,308,15,4Hpart,1.,2,2HMM,1,.1,,,,,,11,0;";

#[test]
fn iges_from_other_systems_is_read() {
    // Inches, `/` and `#` as delimiters, a name that holds both, Fortran exponents, blanks, omitted
    // parameters, a boundary made of lines and an arc, and a moved surface.
    let global = "1H//1H#/6Ha/b#c;/4Hfile/3Hsys/3Hpre/32/38/6/308/15/1Hx/1./1/4HINCH/1/.1#";
    let surface = "128/1/1/1/1/0/0/1/0/0/ 0./0./4./4./0.D0/0/2.D0/2.0D+0/1./1/1/1/\
                   0/0/0/ 4/0/0/ /2/0/ 4/2//0./4./0./2.#";
    let entities = [
        (128, 0, 3, "00010000", surface),
        (124, 0, 0, "00000000", "124/1./0/0/10./0/1./0/0/0/0/1./5.#"),
        // Parameter space: three lines and a half circle bulging to the right.
        (110, 0, 0, "00010500", "110/2./.5/0/.5/.5/0#"),
        (110, 0, 0, "00010500", "110/.5/.5/0/.5/1.5/0#"),
        (110, 0, 0, "00010500", "110/.5/1.5/0/2./1.5/0#"),
        (100, 0, 0, "00010500", "100/0/2./1./2./.5/2./1.5#"),
        (102, 0, 0, "00010500", "102/4/11/9/7/5#"),
        (142, 0, 0, "00010000", "142/0/1/13/0/1#"),
        (144, 0, 0, "00000000", "144/1/1/0/15#"),
        (110, 0, 0, "00000000", "110/0/0/0/1./0/0#"),
        (116, 0, 0, "00000000", "116/0/0/0/0#"),
    ];
    // The composite must run in order: here the arc comes first and the lines follow reversed, as
    // some writers do not care. Write it properly instead.
    let mut entities = entities.to_vec();
    entities[2].4 = "110/2./1.5/0/.5/1.5/0#";
    entities[3].4 = "110/.5/1.5/0/.5/.5/0#";
    entities[4].4 = "110/.5/.5/0/2./.5/0#";
    entities[6].4 = "102/4/11/5/7/9#";
    let r = import_iges_file(&iges_file(global, &entities)).unwrap();
    assert!(r.warnings.is_empty(), "{:?}", r.warnings);
    assert_eq!(
        (r.trimmed.len(), r.surfaces.len(), r.curves.len()),
        (1, 0, 1)
    );
    assert_eq!(r.skipped.get(&116), Some(&1));
    let t = &r.trimmed[0];
    let p = t.surface.evaluate(4.0, 2.0).point;
    assert!((p - v(14.0, 2.0, 5.0) * 25.4).length() < 1e-9, "{p:?}");
    let area = 1.5 + PI * 0.125;
    assert!(
        (t.outer_loop.signed_area() - area).abs() < 1e-5,
        "{}",
        t.outer_loop.signed_area()
    );
    assert!(t.contains_uv(2.4, 1.0) && !t.contains_uv(2.6, 1.0) && !t.contains_uv(0.4, 1.0));
    assert!((r.curves[0].evaluate(1.0).point - v(25.4, 0.0, 0.0)).length() < 1e-12);
}

const SQUARE: &str =
    "128,1,1,1,1,0,0,1,0,0,0,0,4,4,0,0,2,2,1,1,1,1,0,0,0,4,0,0,0,2,0,4,2,0,0,4,0,2;";

#[test]
fn iges_keeps_going_past_bad_entities() {
    let file = |e: &[(usize, usize, usize, &str, &str)]| import_iges_file(&iges_file(MM, e));
    // Only a 3D curve: a circle of radius 0.5. Then an outer boundary that is the surface edge.
    let circle = "100,0,2,1,2.5,1,2.5,1;";
    let r = file(&[
        (128, 0, 0, "00010000", SQUARE),
        (100, 0, 0, "00010000", circle),
        (142, 0, 0, "00010000", "142,0,1,0,3,2;"),
        (144, 0, 0, "00000000", "144,1,0,1,0,5;"),
    ])
    .unwrap();
    assert!(r.warnings.is_empty(), "{:?}", r.warnings);
    let t = &r.trimmed[0];
    assert!(!t.contains_uv(2.0, 1.0) && t.contains_uv(2.6, 1.0) && t.contains_uv(0.0, 0.0));
    assert!((t.inner_loops[0].signed_area() + PI / 4.0).abs() < 1e-4);

    // A trim that leaves the surface: the surface is kept whole, and the result says so.
    let r = file(&[
        (128, 0, 0, "00010000", SQUARE),
        (100, 0, 0, "00010000", "100,0,9,1,9.5,1,9.5,1;"),
        (142, 0, 0, "00010000", "142,0,1,3,0,1;"),
        (144, 0, 0, "00000000", "144,1,1,0,5;"),
        (126, 0, 0, "00000000", "126,999999999,3,0,0,0,0,1.;"),
        (
            126,
            0,
            0,
            "00000000",
            "126,1,1,0,0,1,0,0,0,1,1,1,1,0,0,0,8,0,0,.25,.5,0,0,1;",
        ),
    ])
    .unwrap();
    assert_eq!(
        (
            r.trimmed.len(),
            r.surfaces.len(),
            r.curves.len(),
            r.warnings.len()
        ),
        (0, 1, 1, 2)
    );
    // The last curve uses only a part of its knots.
    let c = &r.curves[0];
    assert!((c.domain().0 - 0.25).abs() < 1e-15 && (c.evaluate(0.5).point.x - 4.0).abs() < 1e-12);

    assert!(file(&[(128, 0, 0, "00000000", "128,1,1;")]).is_err());
    assert!(import_iges_file("nothing of the kind").is_err());
    assert!(import_iges_file("").is_err());
    // A curve on a surface that is not a trimmed surface leaves the surface in the model.
    let r = file(&[
        (128, 0, 0, "00000000", SQUARE),
        (110, 0, 0, "00010500", "110,1,1,0,2,1,0;"),
        (142, 0, 0, "00000000", "142,0,1,3,0,1;"),
    ]);
    assert_eq!(r.unwrap().surfaces.len(), 1);
}

fn step_file(unit: &str, data: &str) -> String {
    format!(
        "ISO-10303-21;\nHEADER;\nFILE_SCHEMA(('AP214'));\nENDSEC;\nDATA;\n#900={unit};\n{data}\nENDSEC;\nEND-ISO-10303-21;\n"
    )
}

const METRE: &str = "(LENGTH_UNIT() NAMED_UNIT(*) SI_UNIT($,.METRE.))";
const MILLI: &str = "(LENGTH_UNIT() NAMED_UNIT(*) SI_UNIT(.MILLI.,.METRE.))";

/// A quarter of a cylinder of radius 2 and height 3 as a quadratic surface, with its rim as
/// circles, its sides as lines, and no curves on the surface.
const QUARTER: &str = "
#1=CARTESIAN_POINT('',(2.,0.,0.)); #2=CARTESIAN_POINT('',(2.,0.,3.));
#3=CARTESIAN_POINT('',(2.,2.,0.)); #4=CARTESIAN_POINT('',(2.,2.,3.));
#5=CARTESIAN_POINT('',(0.,2.,0.)); #6=CARTESIAN_POINT('',(0.,2.,3.));
#10=(BOUNDED_SURFACE() B_SPLINE_SURFACE(2,1,((#1,#2),(#3,#4),(#5,#6)),.UNSPECIFIED.,.F.,.F.,.F.)
 B_SPLINE_SURFACE_WITH_KNOTS((3,3),(2,2),(0.,1.),(0.,1.),.UNSPECIFIED.) GEOMETRIC_REPRESENTATION_ITEM()
 RATIONAL_B_SPLINE_SURFACE(((1.,1.),(0.70710678118654757,0.70710678118654757),(1.,1.))) REPRESENTATION_ITEM('') SURFACE());
#11=CARTESIAN_POINT('',(0.,0.,1.)); #12=CARTESIAN_POINT('',(0.,0.,3.));
#13=CARTESIAN_POINT('',(2.,0.,1.)); #14=CARTESIAN_POINT('',(0.,2.,1.));
#15=DIRECTION('',(0.,0.,1.)); #16=DIRECTION('',(1.,0.,0.));
#17=AXIS2_PLACEMENT_3D('',#11,#15,#16); #18=AXIS2_PLACEMENT_3D('',#12,#15,#16);
#19=CIRCLE('',#17,2.); #20=CIRCLE('',#18,2.); #21=VECTOR('',#15,1.);
#22=LINE('',#13,#21); #23=LINE('',#14,#21);
#24=VERTEX_POINT('',#13); #25=VERTEX_POINT('',#14); #26=VERTEX_POINT('',#2); #27=VERTEX_POINT('',#6);
#28=EDGE_CURVE('',#24,#25,#19,.T.); #29=EDGE_CURVE('',#26,#27,#20,.T.);
#30=EDGE_CURVE('',#24,#26,#22,.T.); #31=EDGE_CURVE('',#25,#27,#23,.T.);
#32=ORIENTED_EDGE('',*,*,#28,.T.); #33=ORIENTED_EDGE('',*,*,#31,.T.);
#34=ORIENTED_EDGE('',*,*,#29,.F.); #35=ORIENTED_EDGE('',*,*,#30,.F.);
#36=EDGE_LOOP('',(#32,#33,#34,#35)); #37=FACE_OUTER_BOUND('',#36,.T.);";

#[test]
fn step_faces_from_other_systems_are_read() {
    let face = |sense: &str| {
        let more = format!(
            "#38=ADVANCED_FACE('',(#37),#10,.{sense}.); #39=OPEN_SHELL('',(#38));
             #40=SHELL_BASED_SURFACE_MODEL('',(#39));"
        );
        let r = import_step_nurbs(&step_file(METRE, &format!("{QUARTER}{more}"))).unwrap();
        assert!(r.warnings.is_empty(), "{:?}", r.warnings);
        assert_eq!(
            (r.bodies.len(), r.surfaces.len(), r.curves.len()),
            (1, 0, 0)
        );
        r.bodies[0][0].clone()
    };
    // The face starts at a third of the height of its surface. Metres become millimetres.
    let t = face("T");
    assert!((t.outer_loop.signed_area() - 2.0 / 3.0).abs() < 1e-9);
    assert!((t.surface.evaluate(0.0, 1.0).point - v(2000.0, 0.0, 3000.0)).length() < 1e-9);
    // A reversed face has the opposite normal at the same points.
    let f = face("F");
    assert!((f.outer_loop.signed_area() - 2.0 / 3.0).abs() < 1e-9 && f.outer_loop.is_ccw());
    let (a, b) = (t.surface.evaluate(0.25, 0.5), f.surface.evaluate(0.75, 0.5));
    assert!((a.point - b.point).length() < 1e-9);
    assert!(a.normal().unwrap().dot(b.normal().unwrap()) < -0.999_999);
}

#[test]
fn step_planes_circles_and_assemblies_are_read() {
    // A plate 10 x 6 with a round hole, placed twice; and a cylinder face without an end, which cannot be read.
    let data = "
#1=CARTESIAN_POINT('',(0.,0.,0.)); #2=CARTESIAN_POINT('',(10.,0.,0.));
#3=CARTESIAN_POINT('',(10.,6.,0.)); #4=CARTESIAN_POINT('',(0.,6.,0.));
#5=DIRECTION('',(0.,0.,1.)); #6=DIRECTION('',(1.,0.,0.));
#7=AXIS2_PLACEMENT_3D('',#1,#5,#6); #8=PLANE('',#7);
#9=VECTOR('',#6,1.); #10=LINE('',#1,#9);
#11=VERTEX_POINT('',#1); #12=VERTEX_POINT('',#2); #13=VERTEX_POINT('',#3); #14=VERTEX_POINT('',#4);
#15=EDGE_CURVE('',#11,#12,#10,.T.); #16=EDGE_CURVE('',#12,#13,#10,.T.);
#17=EDGE_CURVE('',#13,#14,#10,.T.); #18=EDGE_CURVE('',#14,#11,#10,.T.);
#19=ORIENTED_EDGE('',*,*,#15,.T.); #20=ORIENTED_EDGE('',*,*,#16,.T.);
#21=ORIENTED_EDGE('',*,*,#17,.T.); #22=ORIENTED_EDGE('',*,*,#18,.T.);
#23=EDGE_LOOP('',(#19,#20,#21,#22)); #24=FACE_BOUND('',#23,.T.);
#25=CARTESIAN_POINT('',(4.,3.,0.)); #26=AXIS2_PLACEMENT_3D('',#25,#5,#6); #27=CIRCLE('',#26,2.);
#28=CARTESIAN_POINT('',(6.,3.,0.)); #29=VERTEX_POINT('',#28); #30=EDGE_CURVE('',#29,#29,#27,.T.);
#31=ORIENTED_EDGE('',*,*,#30,.F.); #32=EDGE_LOOP('',(#31)); #33=FACE_BOUND('',#32,.T.);
#34=ADVANCED_FACE('',(#33,#24),#8,.T.);
#35=CYLINDRICAL_SURFACE('',#26,2.); #36=ADVANCED_FACE('',(#33),#35,.T.);
#37=OPEN_SHELL('',(#34,#36)); #38=SHELL_BASED_SURFACE_MODEL('',(#37));
#40=MANIFOLD_SURFACE_SHAPE_REPRESENTATION('',(#38,#7),$);
#41=REPRESENTATION_MAP(#7,#40);
#42=CARTESIAN_POINT('',(100.,0.,0.)); #43=AXIS2_PLACEMENT_3D('',#42,#5,#6);
#44=DIRECTION('',(0.,1.,0.)); #45=AXIS2_PLACEMENT_3D('',#42,#44,#6);
#46=MAPPED_ITEM('',#41,#43); #47=MAPPED_ITEM('',#41,#45);
#48=SHAPE_REPRESENTATION('',(#46,#47),$);";
    let r = import_step_nurbs(&step_file(MILLI, data)).unwrap();
    assert_eq!(r.warnings.len(), 2, "{:?}", r.warnings);
    assert_eq!(r.bodies.iter().map(Vec::len).collect::<Vec<_>>(), [1, 1]);
    for (t, far) in r
        .bodies
        .iter()
        .flatten()
        .zip([v(110.0, 6.0, 0.0), v(110.0, 0.0, -6.0)])
    {
        assert!((t.outer_loop.signed_area() - 60.0).abs() < 1e-9);
        assert_eq!(t.inner_loops.len(), 1);
        assert!((t.inner_loops[0].signed_area() + 4.0 * PI).abs() < 2e-2);
        assert!(!t.contains_uv(4.0, 3.0) && t.contains_uv(1.0, 1.0));
        assert!((t.surface.evaluate(10.0, 6.0).point - far).length() < 1e-9);
    }
}

#[test]
fn step_free_geometry_is_separated_from_trim_curves() {
    let (s, c) = (wavy(), arc());
    let t = trimmed_wavy();
    let (pair, curves) = ([&s, &s], [&c, &c, &c]);
    let model = NurbsModelRef {
        surfaces: &pair,
        trimmed: &[&t],
        curves: &curves,
    };
    let r = import_step_nurbs(&export_nurbs_model_step("m", &model)).unwrap();
    assert_eq!(
        (r.surfaces.len(), r.bodies.len(), r.curves.len()),
        (2, 1, 3)
    );
    // Plain forms, and a curve whose only user is a layer.
    let data = "
#1=CARTESIAN_POINT('',(0.,0.,0.)); #2=CARTESIAN_POINT('',(1.,0.,0.)); #3=CARTESIAN_POINT('',(1.,1.,0.));
#4=BEZIER_CURVE('',2,(#1,#2,#3),.UNSPECIFIED.,.F.,.F.);
#5=B_SPLINE_CURVE_WITH_KNOTS('',1,(#1,#2,#3),.UNSPECIFIED.,.F.,.F.,(2,1,2),(0.,1.,2.),.UNSPECIFIED.);
#6=PRESENTATION_LAYER_ASSIGNMENT('1','',(#5));
#7=B_SPLINE_CURVE_WITH_KNOTS('',1,(#1,#2),.UNSPECIFIED.,.F.,.F.,(2,1,2),(0.,1.,2.),.UNSPECIFIED.);";
    let r = import_step_nurbs(&step_file(MILLI, data)).unwrap();
    assert_eq!((r.curves.len(), r.warnings.len()), (2, 1));
    assert!(import_step_nurbs("no step").is_err());
    let ids: HashSet<usize> = r.curves.iter().map(NurbsCurve::degree).collect();
    assert_eq!(ids, HashSet::from([1, 2]));
}
