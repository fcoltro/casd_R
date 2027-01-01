//! Alias *Evaluate* tools checked against shapes whose readings are known exactly.

use std::f64::consts::{FRAC_PI_4, PI};

use kernel_class_a::Continuity;
use kernel_diag::{
    ContinuityOptions, DeviationOptions, DraftClass, EvalFace, ShadingMode, ZebraConfig,
    closure_continuity, curvature_comb_report, curve_curve_deviation, curve_inflections,
    curve_surface_deviation, draft_angle_report, locate_curve_continuity,
    locate_surface_continuity, min_curve_radius, min_surface_radius, shade_face, shade_point,
    surface_surface_deviation,
};
use kernel_geom::{
    Axis3, CurveEnd, NurbsCurve, NurbsSurface, ParametricSurface, TrimLoop2D, TrimmedNurbsSurface,
};
use kernel_math::{DVec2, DVec3};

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

fn bezier(points: &[DVec3]) -> NurbsCurve {
    let n = points.len();
    let knots = [vec![0.0; n], vec![1.0; n]].concat();
    NurbsCurve::new(n - 1, knots, points, &vec![1.0; n]).unwrap()
}

/// Flat sheet `z = height` over the given rectangle.
fn sheet(x: (f64, f64), y: (f64, f64), height: f64) -> NurbsSurface {
    NurbsSurface::plane(v(0.0, 0.0, height), DVec3::X, DVec3::Y, x, y).unwrap()
}

/// Cylinder-like sheet over `y` in `0..width` whose section in `x, z` is the given curve.
fn extrude(c: &NurbsCurve, width: f64) -> NurbsSurface {
    let hom = c.control_points_hom();
    let pts: Vec<DVec3> = hom.iter().map(|h| h.truncate() / h.w).collect();
    let pts: Vec<DVec3> = pts
        .iter()
        .flat_map(|&p| [p, p + DVec3::Y * width])
        .collect();
    let w: Vec<f64> = hom.iter().flat_map(|h| [h.w, h.w]).collect();
    let kv = vec![0.0, 0.0, 1.0, 1.0];
    NurbsSurface::new(
        c.degree(),
        1,
        c.knots().to_vec(),
        kv,
        hom.len(),
        2,
        &pts,
        &w,
    )
    .unwrap()
}

/// Arc in the plane `y = 0` from the origin, leaving along `+x` and bending up (`r > 0`) or down.
fn arc_xz(r: f64, angle: f64) -> NurbsCurve {
    let side = if r > 0.0 { DVec3::Z } else { -DVec3::Z };
    let f = Axis3 {
        origin: side * r.abs(),
        x_axis: -side,
        y_axis: DVec3::X,
        z_axis: (-side).cross(DVec3::X),
    };
    NurbsCurve::arc(f, r.abs(), 0.0, angle).unwrap()
}

#[track_caller]
fn close(a: f64, b: f64, tol: f64) {
    assert!(
        (a - b).abs() <= tol,
        "{a} differs from {b} by {}",
        (a - b).abs()
    );
}

#[test]
fn curve_locator_reads_each_level_exactly() {
    let o = ContinuityOptions::default();
    let line = NurbsCurve::line(v(-5.0, 0.0, 0.0), DVec3::ZERO).unwrap();
    let (r20, r25) = (arc_xz(20.0, 0.4), arc_xz(25.0, 0.4));
    let back = |c: &NurbsCurve| {
        // Mirrored in x, so that it arrives at the origin.
        let hom = c.control_points_hom();
        let p: Vec<DVec3> = hom
            .iter()
            .map(|h| h.truncate() / h.w)
            .map(|p| v(-p.x, p.y, p.z))
            .collect();
        let w: Vec<f64> = hom.iter().map(|h| h.w).collect();
        NurbsCurve::new(c.degree(), c.knots().to_vec(), &p, &w).unwrap()
    };

    // A line into an arc: tangent, and the whole curvature is missing.
    let j = locate_curve_continuity(&[&line, &r20], &o);
    assert_eq!(j.len(), 1);
    assert_eq!((j[0].a, j[0].b), ((0, CurveEnd::End), (1, CurveEnd::Start)));
    assert_eq!(j[0].level, Some(Continuity::G1));
    close(j[0].readout.curvature_percent.value, 100.0, 1e-9);
    close(j[0].readout.curvature.value, 1.0 / 20.0, 1e-12);

    // Radius 20 into 25: a 20% step in curvature. The ends are met start to start.
    let j = locate_curve_continuity(&[&back(&r20), &r25], &o);
    assert_eq!((j.len(), j[0].level), (1, Some(Continuity::G1)));
    close(j[0].readout.curvature_percent.value, 20.0, 1e-9);

    // Two parts of one arc are continuous at every level, whatever their parameterization.
    let j = locate_curve_continuity(&[&back(&r20), &arc_xz(20.0, 1.1)], &o);
    assert_eq!(j[0].level, Some(Continuity::G3));
    assert!(j[0].readout.rate_percent.value < 1e-6);

    // A kink of 3 degrees, and a gap of 0.05.
    let (s, c) = 3f64.to_radians().sin_cos();
    let kinked = NurbsCurve::line(DVec3::ZERO, v(5.0 * c, 0.0, 5.0 * s)).unwrap();
    let j = locate_curve_continuity(&[&line, &kinked], &o);
    assert_eq!(j[0].level, Some(Continuity::G0));
    close(j[0].readout.angle_deg.value, 3.0, 1e-9);
    let moved = NurbsCurve::line(v(0.0, 0.05, 0.0), v(5.0, 0.05, 0.0)).unwrap();
    let j = locate_curve_continuity(&[&line, &moved], &o);
    assert_eq!(j[0].level, None);
    close(j[0].readout.gap.value, 0.05, 1e-12);
    let far = NurbsCurve::line(v(0.0, 0.5, 0.0), v(5.0, 0.5, 0.0)).unwrap();
    assert!(locate_curve_continuity(&[&line, &far], &o).is_empty());

    // y = x^3 and y = x^3 on one side only: equal curvature (zero), different rate.
    let cubic = bezier(&[
        DVec3::ZERO,
        v(1.0, 0.0, 0.0),
        v(2.0, 0.0, 0.0),
        v(3.0, 0.27, 0.0),
    ]);
    let j = locate_curve_continuity(&[&line, &cubic], &o);
    assert_eq!(j[0].level, Some(Continuity::G2));
    close(j[0].readout.rate.value, 0.06, 1e-12);
    // A closed curve meets itself.
    let ring = NurbsCurve::circle(frame(DVec3::ZERO), 3.0).unwrap();
    let j = locate_curve_continuity(&[&ring], &o);
    assert_eq!((j.len(), j[0].level), (1, Some(Continuity::G3)));
}

#[test]
fn surface_locator_finds_seams_and_reads_each_level() {
    let o = ContinuityOptions::default();
    let flat = sheet((-10.0, 0.0), (0.0, 30.0), 0.0);
    let bent = extrude(&arc_xz(20.0, 0.6), 30.0);
    let run =
        |a: &NurbsSurface, b: &NurbsSurface| locate_surface_continuity(&[a.into(), b.into()], &o);

    let s = run(&flat, &bent);
    assert_eq!((s.len(), s[0].level), (1, Some(Continuity::G1)));
    close(s[0].readout.curvature_percent.value, 100.0, 1e-7);
    close(s[0].readout.curvature.value, 0.05, 1e-10);
    assert!(s[0].readout.angle_deg.value < 1e-7 && s[0].readout.gap.value < 1e-10);
    assert!(
        s[0].points
            .iter()
            .all(|p| p.x.abs() < 1e-9 && p.z.abs() < 1e-9)
    );

    // Reversed parameters on either side change nothing.
    for b in [
        bent.reverse_u(),
        bent.reverse_v(),
        bent.reverse_u().reverse_v(),
    ] {
        let r = run(&flat, &b);
        assert_eq!((r.len(), r[0].level), (1, Some(Continuity::G1)));
        close(r[0].readout.curvature.value, 0.05, 1e-10);
    }

    // The two halves of a cylinder are G3; so is a seam that covers only part of an edge.
    let whole = extrude(&arc_xz(20.0, 1.2), 30.0);
    let (left, right) = whole.split_u(0.37).unwrap();
    let s = run(&left, &right);
    assert_eq!((s.len(), s[0].level), (1, Some(Continuity::G3)));
    let part = right.sub_patch(0.37, 1.0, 0.2, 0.6);
    let s = run(&left, &part);
    assert_eq!(
        (s.len(), s[0].level),
        (1, Some(Continuity::G3)),
        "{:?}",
        s[0].readout
    );

    // A kink, and the same sheet folded back onto itself.
    let (sn, cs) = 2f64.to_radians().sin_cos();
    let kink = NurbsSurface::plane(
        DVec3::ZERO,
        v(cs, 0.0, sn),
        DVec3::Y,
        (0.0, 9.0),
        (0.0, 30.0),
    )
    .unwrap();
    let s = run(&flat, &kink);
    assert_eq!(s[0].level, Some(Continuity::G0));
    close(s[0].readout.angle_deg.value, 2.0, 1e-9);
    let fold = NurbsSurface::plane(
        DVec3::ZERO,
        v(-cs, 0.0, sn),
        DVec3::Y,
        (0.0, 9.0),
        (0.0, 30.0),
    )
    .unwrap();
    close(run(&flat, &fold)[0].readout.angle_deg.value, 178.0, 1e-9);

    // A wedge-shaped gap reports its wide end.
    let skew = NurbsSurface::plane(
        DVec3::ZERO,
        DVec3::X,
        v(0.002, 1.0, 0.0),
        (0.0, 9.0),
        (0.0, 30.0),
    )
    .unwrap();
    let s = run(&flat, &skew);
    assert_eq!(s[0].level, None);
    close(s[0].readout.gap.value, 0.06, 1e-4);
    assert!(s[0].readout.gap.point.y > 29.9);

    // Nothing for sheets that touch at a corner or are apart.
    assert!(run(&flat, &sheet((0.0, 10.0), (30.0, 40.0), 0.0)).is_empty());
    assert!(run(&flat, &sheet((0.0, 10.0), (-10.0, 0.0), 0.0)).is_empty());
    assert!(run(&flat, &sheet((1.0, 10.0), (0.0, 30.0), 0.0)).is_empty());
    // Of four sheets around a point, only neighbours form seams.
    let four = [
        sheet((0.0, 5.0), (0.0, 5.0), 0.0),
        sheet((5.0, 10.0), (0.0, 5.0), 0.0),
        sheet((0.0, 5.0), (5.0, 10.0), 0.0),
        sheet((5.0, 10.0), (5.0, 10.0), 0.0),
    ];
    let faces: Vec<EvalFace<'_>> = four.iter().map(Into::into).collect();
    let pairs: Vec<_> = locate_surface_continuity(&faces, &o)
        .iter()
        .map(|s| (s.a, s.b))
        .collect();
    assert_eq!(pairs, [(0, 1), (0, 2), (1, 3), (2, 3)]);
}

#[test]
fn surface_locator_sees_curvature_rate() {
    // Sections y = x^3 / 100 against a flat sheet: curvature matches, its rate does not.
    let c = bezier(&[
        DVec3::ZERO,
        v(2.0, 0.0, 0.0),
        v(4.0, 0.0, 0.0),
        v(6.0, 0.0, 2.16),
    ]);
    let (flat, s) = (sheet((-5.0, 0.0), (0.0, 8.0), 0.0), extrude(&c, 8.0));
    let o = ContinuityOptions::default();
    let r = locate_surface_continuity(&[(&flat).into(), (&s).into()], &o);
    assert_eq!(r[0].level, Some(Continuity::G2));
    close(r[0].readout.rate.value, 0.06, 1e-9);
    close(r[0].readout.rate_percent.value, 100.0, 1e-6);

    let tube = NurbsSurface::torus(frame(DVec3::ZERO), 10.0, 3.0).unwrap();
    for in_u in [true, false] {
        assert_eq!(
            closure_continuity(&tube, in_u, &o).level(&o),
            Some(Continuity::G3)
        );
    }
}

fn disc_trim(c: DVec2, r: f64, outer: bool, n: usize) -> TrimLoop2D {
    let at = |i: usize| {
        let (y, x) = (2.0 * PI * i as f64 / n as f64).sin_cos();
        c + DVec2::new(r * x, r * y)
    };
    TrimLoop2D::new((0..n).map(at).collect(), outer).unwrap()
}

#[test]
fn surface_locator_follows_trimmed_edges() {
    // A disc in a hole of the same size, raised by 0.01.
    let base = sheet((-10.0, 10.0), (-10.0, 10.0), 0.0);
    let hole = disc_trim(DVec2::ZERO, 4.0, false, 96);
    let outer = TrimmedNurbsSurface::untrimmed(base.clone()).outer_loop;
    let plate = TrimmedNurbsSurface::with_trim_loops(base.clone(), outer, vec![hole]).unwrap();
    let raised = sheet((-10.0, 10.0), (-10.0, 10.0), 0.01);
    let disc = disc_trim(DVec2::ZERO, 4.0, true, 96);
    let disc = TrimmedNurbsSurface::with_trim_loops(raised, disc, vec![]).unwrap();
    let o = ContinuityOptions::default();
    let s = locate_surface_continuity(&[(&plate).into(), (&disc).into()], &o);
    assert_eq!((s.len(), s[0].level), (1, None));
    close(s[0].readout.gap.value, 0.01, 1e-9);
    assert!(s[0].readout.angle_deg.value < 1e-9);
    assert!(s[0].points.len() >= 96);
}

#[test]
fn deviation_between_curves_and_surfaces_is_exact() {
    let o = DeviationOptions::default();
    let circle = |r: f64, x: f64| NurbsCurve::circle(frame(v(x, 0.0, 0.0)), r).unwrap();
    // Concentric circles are 1 apart everywhere, shifted ones from 0.7 to 1.3.
    let r = curve_curve_deviation(&circle(5.0, 0.0), &circle(4.0, 0.0), &o).unwrap();
    close(r.max.distance, 1.0, 1e-9);
    close(r.min.distance, 1.0, 1e-9);
    let r = curve_curve_deviation(&circle(5.0, 0.3), &circle(4.0, 0.0), &o).unwrap();
    close(r.max.distance, 1.3, 1e-9);
    close(r.min.distance, 0.7, 1e-9);
    assert!((r.max.point - v(5.3, 0.0, 0.0)).length() < 1e-4);

    // The part of a line that runs past the reference does not count, unless asked for.
    let long = NurbsCurve::line(v(0.0, 2.0, 0.0), v(20.0, 2.0, 0.0)).unwrap();
    let short = NurbsCurve::line(DVec3::ZERO, v(10.0, 0.0, 0.0)).unwrap();
    let r = curve_curve_deviation(&long, &short, &o).unwrap();
    close(r.max.distance, 2.0, 1e-7);
    assert!(r.overrun > 0);
    let all = DeviationOptions {
        include_overrun: true,
        ..o
    };
    let r = curve_curve_deviation(&long, &short, &all).unwrap();
    close(r.max.distance, 104f64.sqrt(), 1e-6);

    // An arc over a plane, and a sphere against a larger concentric one.
    let ground = sheet((-30.0, 30.0), (-30.0, 30.0), 0.0);
    let bow = arc_xz(20.0, 1.0);
    let r = curve_surface_deviation(&bow, (&ground).into(), &o).unwrap();
    close(r.max.distance, 20.0 * (1.0 - 1f64.cos()), 1e-6);
    close(r.min.distance, 0.0, 1e-9);
    let ball = |r: f64, z: f64| NurbsSurface::sphere(frame(v(0.0, 0.0, z)), r).unwrap();
    let (a, b) = (ball(5.0, 0.2), ball(6.0, 0.0));
    let r = surface_surface_deviation(
        (&a).into(),
        (&b).into(),
        &DeviationOptions { stations: 5, ..o },
    )
    .unwrap();
    close(r.max.distance, 1.2, 1e-6);
    close(r.min.distance, 0.8, 1e-6);
    assert!(
        (r.min.point - v(0.0, 0.0, 5.2)).length() < 1e-2,
        "{:?}",
        r.min
    );
}

#[test]
fn deviation_respects_trims() {
    let o = DeviationOptions::default();
    // The sheet slopes up; only its trimmed part near the origin is measured.
    let slope = NurbsSurface::plane(
        DVec3::ZERO,
        v(1.0, 0.0, 0.1),
        DVec3::Y,
        (0.0, 10.0),
        (-5.0, 5.0),
    )
    .unwrap();
    let ground = sheet((-20.0, 20.0), (-20.0, 20.0), 0.0);
    let lp = disc_trim(DVec2::new(3.0, 0.0), 2.0, true, 200);
    let part = TrimmedNurbsSurface::with_trim_loops(slope, lp, vec![]).unwrap();
    let r = surface_surface_deviation((&part).into(), (&ground).into(), &o).unwrap();
    close(r.max.distance, 0.5, 1e-6);
    close(r.min.distance, 0.1, 1e-4);
    // Points above a hole of the reference have nothing to compare with.
    let hole = disc_trim(DVec2::ZERO, 8.0, false, 64);
    let outer = TrimmedNurbsSurface::untrimmed(ground.clone()).outer_loop;
    let holed = TrimmedNurbsSurface::with_trim_loops(ground, outer, vec![hole]).unwrap();
    assert!(surface_surface_deviation((&part).into(), (&holed).into(), &o).is_none());
}

#[test]
fn combs_find_inflections_and_the_tightest_bend() {
    // y = x^3 turns at the origin; y = x^4 is flat there but does not turn.
    let cubic = bezier(&[
        v(-1.0, -1.0, 0.0),
        v(-1.0 / 3.0, 1.0, 0.0),
        v(1.0 / 3.0, -1.0, 0.0),
        v(1.0, 1.0, 0.0),
    ]);
    let i = curve_inflections(&cubic);
    assert_eq!(i.len(), 1);
    assert!(i[0].point.length() < 1e-6 && !i[0].jump, "{i:?}");
    let quartic = bezier(&[
        v(-1.0, 1.0, 0.0),
        v(-0.5, -1.0, 0.0),
        v(0.0, 1.0, 0.0),
        v(0.5, -1.0, 0.0),
        v(1.0, 1.0, 0.0),
    ]);
    assert!(curve_inflections(&quartic).is_empty());
    assert!(curve_inflections(&NurbsCurve::line(DVec3::ZERO, DVec3::X).unwrap()).is_empty());
    assert!(curve_inflections(&NurbsCurve::circle(frame(DVec3::ZERO), 2.0).unwrap()).is_empty());

    // Two arcs joined as an S: one knot, where the curvature jumps from one side to the other.
    let h = FRAC_PI_4.cos();
    let s = NurbsCurve::new(
        2,
        vec![0.0, 0.0, 0.0, 1.0, 1.0, 2.0, 2.0, 2.0],
        &[
            v(-2.0, 2.0, 0.0),
            v(0.0, 2.0, 0.0),
            DVec3::ZERO,
            v(0.0, -2.0, 0.0),
            v(2.0, -2.0, 0.0),
        ],
        &[1.0, h, 1.0, h, 1.0],
    )
    .unwrap();
    let r = curvature_comb_report(&s, 9, 2.0);
    assert_eq!(r.inflections.len(), 1);
    assert!(r.inflections[0].jump && r.inflections[0].point.length() < 1e-6);
    close(r.min_radius.unwrap().radius, 2.0, 1e-9);
    assert!(
        r.samples
            .iter()
            .all(|t| ((t.comb_tip - t.point).length() - 1.0).abs() < 1e-9)
    );
    assert_eq!(r.samples.len(), 18);

    // A twisted cubic always bends and twists, and has no inflection.
    let twisted = bezier(&[
        DVec3::ZERO,
        v(1.0, 0.0, 0.0),
        v(2.0, 1.0, 0.0),
        v(3.0, 3.0, 3.0),
    ]);
    assert!(curve_inflections(&twisted).is_empty());

    // Parabola y = x^2 has radius 1/2 at its tip; it does not lie at a sample.
    let p = bezier(&[v(-1.3, 1.69, 0.0), v(-0.15, -1.3, 0.0), v(1.0, 1.0, 0.0)]);
    let m = min_curve_radius(&p).unwrap();
    close(m.radius, 0.5, 1e-9);
    assert!(m.point.length() < 1e-5);
}

#[test]
fn minimum_radius_reads_both_sides_and_stays_on_the_face() {
    // Inside a torus the tube (3) bends one way, and the throat (10 - 3) the other.
    let t = NurbsSurface::torus(frame(DVec3::ZERO), 10.0, 3.0).unwrap();
    let r = min_surface_radius((&t).into(), 7);
    close(r.min.unwrap().radius, 3.0, 1e-7);
    let other = [r.towards_normal, r.away_from_normal].map(|m| m.unwrap().radius);
    close(other[0].max(other[1]), 7.0, 1e-6);
    let flipped = t.reverse_u();
    let f = min_surface_radius((&flipped).into(), 7);
    close(
        f.towards_normal.unwrap().radius,
        r.away_from_normal.unwrap().radius,
        1e-6,
    );

    let flat = sheet((0.0, 1.0), (0.0, 1.0), 0.0);
    assert!(min_surface_radius((&flat).into(), 5).min.is_none());

    // z = x^2 over x in -2..2, cut off at x = 1: the radius there is (1 + 4)^1.5 / 2.
    let c = bezier(&[v(-2.0, 0.0, 4.0), v(0.0, 0.0, -4.0), v(2.0, 0.0, 4.0)]);
    let s = extrude(&c, 3.0);
    let keep = TrimLoop2D::rectangle((0.75, 1.0), (0.0, 1.0), true).unwrap();
    let cut = TrimmedNurbsSurface::with_trim_loops(s.clone(), keep, vec![]).unwrap();
    close(
        min_surface_radius((&s).into(), 6).min.unwrap().radius,
        0.5,
        1e-9,
    );
    close(
        min_surface_radius((&cut).into(), 6).min.unwrap().radius,
        5f64.powf(1.5) / 2.0,
        1e-7,
    );
}

#[test]
fn draft_angles_and_undercuts_are_classified() {
    // A cone that narrows upwards by 5 degrees.
    let h = 10.0;
    let d = 5f64.to_radians();
    let ring = |z: f64, r: f64| NurbsCurve::circle(frame(v(0.0, 0.0, z)), r).unwrap();
    let wall = |r1: f64| {
        let (a, b) = (ring(0.0, 8.0), ring(h, r1));
        let pts: Vec<DVec3> = a
            .control_points_hom()
            .iter()
            .zip(b.control_points_hom())
            .flat_map(|(p, q)| [p.truncate() / p.w, q.truncate() / q.w])
            .collect();
        let w: Vec<f64> = a
            .control_points_hom()
            .iter()
            .flat_map(|p| [p.w, p.w])
            .collect();
        let n = a.control_points_hom().len();
        NurbsSurface::new(
            2,
            1,
            a.knots().to_vec(),
            vec![0.0, 0.0, 1.0, 1.0],
            n,
            2,
            &pts,
            &w,
        )
        .unwrap()
    };
    let cone = wall(8.0 - h * d.tan());
    let r = draft_angle_report((&cone).into(), DVec3::Z, 3.0, false, 5).unwrap();
    close(r.min.angle_deg, 5.0, 1e-9);
    close(r.max.angle_deg, 5.0, 1e-9);
    close(r.good_area, 1.0, 1e-12);
    let r = draft_angle_report((&cone).into(), DVec3::Z, 7.0, false, 5).unwrap();
    close(r.low_area, 1.0, 1e-12);
    // Pulled down, or seen from inside, the whole wall is an undercut.
    for (pull, flip) in [(-DVec3::Z, false), (DVec3::Z, true)] {
        let r = draft_angle_report((&cone).into(), pull, 3.0, flip, 5).unwrap();
        close(r.undercut_area, 1.0, 1e-12);
        close(r.min.angle_deg, -5.0, 1e-9);
        assert!(r.samples.iter().all(|s| s.class == DraftClass::Undercut));
    }

    // A ball: from -90 to 90 degrees, and half of it is an undercut. The part with less than 30
    // degrees lies between heights 0 and r/2, which is a quarter of the area.
    let ball = NurbsSurface::sphere(frame(DVec3::ZERO), 4.0).unwrap();
    let out = {
        let e = ball.evaluate(0.3, 0.6);
        e.normal().unwrap().dot(e.point) > 0.0
    };
    let r = draft_angle_report((&ball).into(), DVec3::Z, 30.0, !out, 24).unwrap();
    close(r.undercut_area, 0.5, 0.01);
    close(r.low_area, 0.25, 0.01);
    close(r.min.angle_deg, -90.0, 0.1);
    close(r.max.angle_deg, 90.0, 0.1);
    assert!(draft_angle_report((&ball).into(), DVec3::ZERO, 1.0, false, 5).is_none());
}

#[test]
fn shading_shows_breaks_at_the_right_level() {
    let modes = [
        ShadingMode::Zebra(ZebraConfig::default()),
        ShadingMode::Highlight {
            origin: v(0.0, 0.0, 50.0),
            plane_normal: DVec3::Z,
            line: DVec3::Y,
            spacing: 4.0,
        },
        ShadingMode::Isophote {
            light: v(0.3, 0.1, 1.0),
            step_deg: 2.0,
        },
    ];
    let flat = sheet((-10.0, 0.0), (0.0, 8.0), 0.0);
    let bent = extrude(&arc_xz(20.0, 0.6), 8.0);
    let (sn, cs) = 2f64.to_radians().sin_cos();
    let kink = NurbsSurface::plane(
        DVec3::ZERO,
        v(cs, 0.0, sn),
        DVec3::Y,
        (0.0, 9.0),
        (0.0, 8.0),
    )
    .unwrap();
    for m in &modes {
        let at = |s: &NurbsSurface, u: f64| {
            shade_point(&s.evaluate(u, 0.5 * (s.domain_v().0 + s.domain_v().1)), m)
                .unwrap()
                .stripe
        };
        // Across a tangent join the stripes meet, and at a kink they break.
        close(at(&flat, 0.0), at(&bent, 0.0), 1e-9);
        assert!((at(&flat, 0.0) - at(&kink, 0.0)).abs() > 0.05, "{m:?}");
        // The tangent join has a corner in the stripes: their slope jumps.
        let slope = |s: &NurbsSurface, a: f64, b: f64| {
            let p = |u: f64| s.evaluate(u, 0.0).point;
            (at(s, b) - at(s, a)) / (p(b) - p(a)).length()
        };
        assert!(
            (slope(&flat, -1e-4, 0.0) - slope(&bent, 0.0, 1e-5)).abs() > 0.05,
            "{m:?}"
        );
    }
    // Highlight lines from above on a flat sheet are 4 apart and lie under the light lines.
    let s = shade_point(&flat.evaluate(-8.0, 1.0), &modes[1]).unwrap();
    close(s.stripe.abs(), 2.0, 1e-12);
    close(s.intensity, 1.0, 1e-9);
    // On a sphere, isophotes are circles at equal steps of latitude.
    let ball = NurbsSurface::sphere(frame(DVec3::ZERO), 4.0).unwrap();
    let iso = ShadingMode::Isophote {
        light: DVec3::Z,
        step_deg: 10.0,
    };
    for (u, w) in [(0.1, 0.55), (0.7, 0.55), (0.4, 0.8)] {
        let e = ball.evaluate(u, w);
        let from_top = (e.point.z / 4.0).acos().to_degrees();
        let angle = 10.0 * shade_point(&e, &iso).unwrap().stripe;
        assert!(
            (angle - from_top)
                .abs()
                .min((180.0 - angle - from_top).abs())
                < 1e-6
        );
    }

    // On a trimmed face, only the part inside is shaded.
    let keep = TrimLoop2D::rectangle((-10.0, -5.0), (0.0, 8.0), true).unwrap();
    let half = TrimmedNurbsSurface::with_trim_loops(flat.clone(), keep, vec![]).unwrap();
    let on = |f: EvalFace<'_>| shade_face(f, &modes[0], 11, 5).iter().flatten().count();
    assert_eq!((on((&flat).into()), on((&half).into())), (55, 30));
}
