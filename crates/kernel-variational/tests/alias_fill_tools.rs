//! Verification suite for the N-sided fill (`fill_surface`): 3-, 4-, 5- and 6-sided loops of
//! curves, surface edges and curves-on-surface at `G0`–`G3`, guides, bubble, tension, fullness,
//! the crossing-loop layout, and conversion to a four-sided patch network.

use std::f64::consts::TAU;

use kernel_class_a::{Continuity, SurfaceSeamReport, measure_cos_seam, measure_parametric_seam};
use kernel_geom::{
    Axis3, EdgeSide, NurbsCurve, NurbsSurface, ParametricCurve, ParametricSurface,
    interpolate_surface_grid,
};
use kernel_math::DVec3;
use kernel_variational::{
    FillBoundary, FillDomain, FillError, FillOptions, FillResult, FillSide, fill_surface,
};

const LEVELS: [Continuity; 3] = [Continuity::G1, Continuity::G2, Continuity::G3];

/// Smooth quintic surface over `[-4, 4]²`.
fn wavy() -> NurbsSurface {
    let n = 9;
    let params: Vec<f64> = (0..n).map(|k| k as f64 / 8.0).collect();
    let mut pts = Vec::new();
    for i in 0..n {
        for j in 0..n {
            let (x, y) = (i as f64 - 4.0, j as f64 - 4.0);
            let z = 0.5 * (0.5 * x).sin() + 0.3 * (0.6 * y).cos() + 0.04 * x * y;
            pts.push(DVec3::new(x, y, z));
        }
    }
    interpolate_surface_grid(n, n, 5, 5, &params, &params, &pts).unwrap()
}

fn ring(n: usize, radius: f64) -> Vec<DVec3> {
    (0..n)
        .map(|i| {
            let a = TAU * (i as f64 + 0.2) / n as f64;
            DVec3::new(radius * a.cos(), radius * a.sin(), 0.0)
        })
        .collect()
}

fn line(a: DVec3, b: DVec3) -> NurbsCurve {
    NurbsCurve::line(a, b).unwrap()
}

/// Loop of `n` curves on `surface`, around the projection of a regular polygon.
fn cos_loop(surface: &NurbsSurface, n: usize, radius: f64, level: Continuity) -> Vec<FillSide> {
    let p: Vec<DVec3> = ring(n, radius)
        .into_iter()
        .map(|q| surface.closest_point(q).2)
        .collect();
    (0..n)
        .map(|i| FillSide::curve_on_surface(surface.clone(), line(p[i], p[(i + 1) % n]), level))
        .collect()
}

fn polygon_sides(p: &[DVec3]) -> Vec<FillSide> {
    (0..p.len())
        .map(|i| FillSide::curve(line(p[i], p[(i + 1) % p.len()])))
        .collect()
}

fn center(r: &FillResult) -> DVec3 {
    let s = &r.surface.surface;
    let (u, v) = (s.domain_u(), s.domain_v());
    s.evaluate(0.5 * (u.0 + u.1), 0.5 * (v.0 + v.1)).point
}

fn assert_seam(name: &str, seam: &SurfaceSeamReport, level: Continuity) {
    let g2 = level < Continuity::G2 || seam.max_normal_curvature_diff < 1e-2;
    let g3 = level < Continuity::G3 || seam.max_cross_curvature_rate_diff < 5e-2;
    assert!(
        seam.max_position_gap < 1e-4 && seam.max_normal_angle_deg < 0.05 && g2 && g3,
        "{name} {level:?}: {seam:?}"
    );
}

/// The four edges around the middle of `s`, taken from the surrounding pieces.
fn frame_sides(s: &NurbsSurface) -> [(NurbsSurface, EdgeSide); 4] {
    let (a, b) = (0.3, 0.7);
    [
        (s.sub_patch(a, b, 0.0, a), EdgeSide::V1),
        (s.sub_patch(b, 1.0, a, b), EdgeSide::U0),
        (s.sub_patch(a, b, b, 1.0), EdgeSide::V0),
        (s.sub_patch(0.0, a, a, b), EdgeSide::U1),
    ]
}

#[test]
fn four_sided_fill_matches_neighbour_surfaces_g1_to_g3() {
    let s = wavy();
    for level in LEVELS {
        let around = frame_sides(&s);
        let sides: Vec<FillSide> = around
            .iter()
            .map(|(n, e)| FillSide::surface_edge(n.clone(), *e, level))
            .collect();
        let r = fill_surface(&sides, &FillOptions::default()).unwrap();
        assert!(r.converged && r.is_four_sided, "{level:?}: {:?}", r.sides);
        assert!(r.max_corner_mismatch_deg < 1e-9);

        // Check with the class-a seam measurement, which knows nothing about the solver. Side k
        // lies on the k-th edge of the unit square counter-clockwise from (0, 0).
        let edges = [EdgeSide::V0, EdgeSide::U1, EdgeSide::V1, EdgeSide::U0];
        for (k, (n, e)) in around.iter().enumerate() {
            let seam = measure_parametric_seam(n, *e, &r.surface.surface, edges[k], false, 41);
            // The rate along parameter lines depends on the layout, so compare up to G2 here.
            assert_seam("four-sided", &seam.summary, level.min(Continuity::G2));
        }
    }
}

#[test]
fn trimmed_three_and_six_sided_fills_match_curves_on_surface() {
    let s = wavy();
    std::thread::scope(|scope| {
        for (n, level) in [3, 6].into_iter().flat_map(|n| LEVELS.map(|l| (n, l))) {
            let s = &s;
            scope.spawn(move || {
                let r = fill_surface(&cos_loop(s, n, 2.2, level), &FillOptions::default()).unwrap();
                assert!(
                    r.converged && !r.is_four_sided,
                    "{n} {level:?}: {:?}",
                    r.sides
                );
                assert_eq!(r.sides.len(), n);
                for side in &r.sides {
                    assert_seam("trimmed", &side.seam, level);
                }
                // Independent check at the trim loop: the fill and the source agree there.
                for uv in r.surface.outer_loop.points_uv.iter().step_by(7) {
                    let e = r.surface.surface.evaluate(uv.x, uv.y);
                    let (u, v, p, gap) = s.closest_point(e.point);
                    let (a, b) = (e.normal().unwrap(), s.evaluate(u, v).normal().unwrap());
                    assert!(gap < 1e-4, "gap {gap} at {p:?}");
                    assert!(a.cross(b).length().asin().to_degrees() < 0.05);
                }
            });
        }
    });
}

fn tube_cap(level: Continuity, fullness: Option<f64>) -> FillResult {
    let tube = NurbsSurface::cylinder(Axis3::world(DVec3::ZERO), 2.0, 5.0).unwrap();
    let sides: Vec<FillSide> = (0..4)
        .map(|i| {
            let q = f64::from(i) / 4.0;
            let mut side = FillSide::new(
                FillBoundary::SurfaceEdge {
                    surface: tube.clone(),
                    edge: EdgeSide::V1,
                    range: Some((q, q + 0.25)),
                },
                level,
            );
            side.fullness = fullness;
            side
        })
        .collect();
    fill_surface(&sides, &FillOptions::default()).unwrap()
}

/// The neighbour is perpendicular to the loop plane here, so the fill cannot be a graph over it,
/// and the four tangent corners rule out a four-sided layout.
#[test]
fn tube_end_cap_is_smooth_and_bulges_outward() {
    let tube = NurbsSurface::cylinder(Axis3::world(DVec3::ZERO), 2.0, 5.0).unwrap();
    let rim = tube.extract_iso_v(tube.domain_v().1).unwrap();
    for level in [Continuity::G1, Continuity::G2] {
        let r = tube_cap(level, None);
        assert!(r.converged && !r.is_four_sided, "{level:?}: {:?}", r.sides);
        let fill = &r.surface.surface;
        let seam = measure_cos_seam(&tube, EdgeSide::V1, fill, &rim, None, false, 41).unwrap();
        assert_seam("tube cap", &seam, level);
        let top = center(&r);
        assert!(top.x.hypot(top.y) < 1e-3 && top.z > 5.3, "apex at {top:?}");
    }
    let low = center(&tube_cap(Continuity::G1, Some(0.6))).z;
    let high = center(&tube_cap(Continuity::G1, Some(1.4))).z;
    assert!(
        high > low + 0.3,
        "fullness must raise the cap: {low} -> {high}"
    );
}

#[test]
fn guides_bubble_and_tension_shape_the_interior_only() {
    let flat = ring(5, 3.0);
    let sides = polygon_sides(&flat);
    let base = fill_surface(&sides, &FillOptions::default()).unwrap();
    assert!(base.converged);
    assert!(center(&base).z.abs() < 1e-9, "a planar loop fills flat");

    for height in [0.8, -0.5] {
        let options = FillOptions {
            bubble: height,
            ..Default::default()
        };
        let r = fill_surface(&sides, &options).unwrap();
        assert!(r.converged);
        let s = &r.surface.surface;
        let peak = (0..=40)
            .flat_map(|i| (0..=40).map(move |j| (f64::from(i) / 40.0, f64::from(j) / 40.0)))
            .map(|(a, b)| (a * s.domain_u().1, b * s.domain_v().1))
            .filter_map(|(u, v)| r.surface.evaluate_if_inside(u, v))
            .map(|e| e.point.z * height.signum())
            .fold(0.0, f64::max);
        assert!(
            (peak - height.abs()).abs() < 0.03,
            "bubble {height} gave {peak}"
        );
    }

    let options = FillOptions {
        guide_points: vec![DVec3::new(0.3, -0.2, 0.7)],
        guide_curves: vec![line(DVec3::new(-1.0, 1.0, 0.5), DVec3::new(0.5, 1.2, 0.5))],
        ..Default::default()
    };
    let r = fill_surface(&sides, &options).unwrap();
    assert!(r.converged, "guide gap {} {:?}", r.max_guide_gap, r.sides);
    let (_, _, _, d) = r.surface.surface.closest_point(DVec3::new(0.3, -0.2, 0.7));
    assert!(d < 1e-4);

    // Held up by one point, a thin plate forms a dome and a taut membrane hangs like a tent, so
    // tension lowers the surface halfway to the rim.
    let heights = [0.0, 20.0, 500.0].map(|tension| {
        let options = FillOptions {
            tension,
            // Enough spans to resolve the membrane's peak at the guide.
            initial_spans: 12,
            guide_points: vec![DVec3::Z],
            ..Default::default()
        };
        let r = fill_surface(&sides, &options).unwrap();
        assert!(r.converged, "tension {tension}: {:?}", r.sides);
        let s = &r.surface.surface;
        let (du, dv) = (s.domain_u().1 / 80.0, s.domain_v().1 / 80.0);
        let off = |p: DVec3| (p.x - 1.2).hypot(p.y);
        (0..=6560)
            .map(|k| {
                s.evaluate(f64::from(k / 81) * du, f64::from(k % 81) * dv)
                    .point
            })
            .min_by(|a, b| off(*a).total_cmp(&off(*b)))
            .map_or(f64::NAN, |p| p.z)
    });
    assert!(
        heights[0] > heights[1] + 0.02 && heights[1] > heights[2] + 0.02,
        "tension must flatten the dome: {heights:?}"
    );
}

#[test]
fn four_sided_fill_honours_guide_points() {
    let p = [
        DVec3::ZERO,
        DVec3::new(4.0, 0.0, 0.5),
        DVec3::new(4.2, 3.0, 0.0),
        DVec3::new(0.0, 3.0, 0.4),
    ];
    let guide = DVec3::new(2.0, 1.4, 1.1);
    let options = FillOptions {
        guide_points: vec![guide],
        ..Default::default()
    };
    let r = fill_surface(&polygon_sides(&p), &options).unwrap();
    assert!(
        r.is_four_sided && r.converged,
        "{} {:?}",
        r.max_guide_gap,
        r.sides
    );
    assert!(r.surface.surface.closest_point(guide).3 < 1e-4);
}

#[test]
fn pentagon_fill_splits_into_watertight_smooth_patches() {
    let sphere = NurbsSurface::sphere(Axis3::world(DVec3::ZERO), 4.0).unwrap();
    let p: Vec<DVec3> = ring(5, 1.8)
        .iter()
        .map(|q| *q + DVec3::Z * (16.0 - 1.8 * 1.8_f64).sqrt())
        .collect();
    let sides: Vec<FillSide> = (0..5)
        .map(|i| {
            let chord = line(p[i], p[(i + 1) % 5]);
            FillSide::curve_on_surface(sphere.clone(), chord, Continuity::G2)
        })
        .collect();
    let r = fill_surface(&sides, &FillOptions::default()).unwrap();
    assert!(r.converged, "{:?}", r.sides);
    // Matching curvature all around the hole nearly restores the sphere.
    assert!((center(&r).length() - 4.0).abs() < 0.02);

    let net = r.to_patches(1e-4).unwrap();
    assert_eq!(net.patches.len(), 5);
    assert!(net.max_deviation <= 1e-4);
    for i in 0..5 {
        let (a, b) = (&net.patches[i], &net.patches[(i + 1) % 5]);
        for k in 0..a.nv() {
            let gap = a.cp_hom(a.nu() - 1, k).truncate() - b.cp_hom(k, b.nv() - 1).truncate();
            assert!(
                gap.length() < 1e-12,
                "patches {i} and next are not watertight"
            );
        }
        let seam = measure_parametric_seam(a, EdgeSide::U1, b, EdgeSide::V1, false, 33).summary;
        assert!(seam.max_normal_angle_deg < 0.1, "patch seam {i}: {seam:?}");
    }
}

/// A loop folded over itself has no one-to-one projection; it still fills.
#[test]
fn loop_that_crosses_itself_in_projection_still_fills() {
    let p = [
        DVec3::new(-2.0, -1.0, 0.0),
        DVec3::new(2.0, 1.0, 3.0),
        DVec3::new(2.0, -1.0, 3.0),
        DVec3::new(0.0, 3.0, 1.5),
        DVec3::new(-2.0, 1.0, 0.0),
    ];
    let r = fill_surface(&polygon_sides(&p), &FillOptions::default()).unwrap();
    assert!(r.converged, "{:?}", r.sides);
}

#[test]
fn side_directions_are_detected_and_bad_input_is_rejected() {
    let p = ring(3, 2.0);
    let mixed = vec![
        FillSide::curve(line(p[1], p[0])),
        FillSide::curve(line(p[1], p[2])),
        FillSide::curve(line(p[0], p[2])),
    ];
    let defaults = FillOptions::default();
    assert!(fill_surface(&mixed, &defaults).unwrap().converged);

    let mut open = polygon_sides(&p);
    open[1] = FillSide::curve(line(p[1], p[2] + DVec3::Z * 0.1));
    assert!(matches!(
        fill_surface(&open, &defaults),
        Err(FillError::OpenLoop { side: 1, .. })
    ));

    let invalid = |sides: &[FillSide], o: &FillOptions| {
        matches!(fill_surface(sides, o), Err(FillError::InvalidInput(_)))
    };
    let tri = polygon_sides(&p);
    assert!(invalid(&tri[..2], &defaults));
    let mut g1_curve = tri.clone();
    g1_curve[0].continuity = Continuity::G1;
    assert!(invalid(&g1_curve, &defaults));
    let with = |f: fn(&mut FillOptions)| {
        let mut o = FillOptions::default();
        f(&mut o);
        o
    };
    assert!(invalid(&tri, &with(|o| o.domain = FillDomain::FourSided)));
    assert!(invalid(&tri, &with(|o| o.degree = 7)));
    assert!(invalid(&tri, &with(|o| o.tol_position = 0.0)));
    assert!(invalid(
        &tri,
        &with(|o| o.guide_points = vec![DVec3::new(9.0, 0.0, 0.0)])
    ));
    let g3 = cos_loop(&wavy(), 3, 2.0, Continuity::G3);
    assert!(invalid(&g3, &with(|o| o.degree = 3)));
}

/// Two planes meeting at a crease cannot both be matched at the corner they share. The fill must
/// say so rather than report success.
#[test]
fn incompatible_corner_is_reported() {
    let p = ring(4, 2.0);
    let wall = |a: DVec3, b: DVec3, tilt: DVec3| {
        NurbsSurface::new(
            1,
            1,
            vec![0.0, 0.0, 1.0, 1.0],
            vec![0.0, 0.0, 1.0, 1.0],
            2,
            2,
            &[a + tilt, b + tilt, a, b],
            &[1.0; 4],
        )
        .unwrap()
    };
    let sides: Vec<FillSide> = (0..4)
        .map(|i| {
            let (a, b) = (p[i], p[(i + 1) % 4]);
            let out = (a + b) * 0.5;
            let s = wall(a, b, out + DVec3::Z * if i == 0 { -2.0 } else { 0.0 });
            FillSide::surface_edge(s, EdgeSide::U1, Continuity::G1)
        })
        .collect();
    let options = FillOptions {
        max_spans: 10,
        ..Default::default()
    };
    let r = fill_surface(&sides, &options).unwrap();
    assert!(r.max_corner_mismatch_deg > 10.0);
    assert!(!r.converged);
    for s in &r.sides {
        assert!(s.seam.max_position_gap < 1e-3, "{:?}", s.seam);
    }
}

#[test]
fn curved_free_sides_are_interpolated() {
    // Curved free sides: the fill reproduces each boundary curve within tolerance.
    let p = ring(3, 2.0);
    let sides: Vec<NurbsCurve> = (0..3)
        .map(|i| {
            let (a, b) = (p[i], p[(i + 1) % 3]);
            let m = (a + b) * 0.7 + DVec3::Z;
            NurbsCurve::new(
                2,
                vec![0., 0., 0., 1., 1., 1.],
                &[a, m, b],
                &[1.0, 1.4, 1.0],
            )
            .unwrap()
        })
        .collect();
    let specs: Vec<FillSide> = sides.iter().cloned().map(FillSide::curve).collect();
    let r = fill_surface(&specs, &FillOptions::default()).unwrap();
    assert!(r.converged, "{:?}", r.sides);
    for c in &sides {
        for k in 0..=10 {
            let q = c.evaluate(f64::from(k) / 10.0).point;
            assert!(r.surface.surface.closest_point(q).3 < 1e-4);
        }
    }
}
