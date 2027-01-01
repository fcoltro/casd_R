//! Alias *Surface Fillet*, *Freeform Blend*, *Tubular Offset* and *Corner Blend* on plain NURBS
//! surfaces. Where an exact answer exists (torus, sphere, parallel line) the result is compared
//! with it, and continuity is measured with `kernel-class-a` rather than taken from the report.

use std::f64::consts::TAU;

use kernel_class_a::{Continuity, measure_cos_seam, measure_parametric_seam};
use kernel_fillet::{
    BlendRail, BlendSide, BlendTolerances, CornerBlendOptions, CornerFillet, FilletError,
    FilletSection, FreeformBlendOptions, SizeLaw, SurfaceFilletOptions, SurfaceFilletResult,
    corner_blend, freeform_blend, surface_fillet, tubular_offset,
};
use kernel_geom::{
    Axis3, EdgeSide, NurbsCurve, NurbsSurface, ParametricCurve, ParametricSurface, TrimLoop2D,
    TrimmedNurbsSurface,
};
use kernel_math::{DVec2, DVec3};
use kernel_variational::FillBoundary;

fn v(x: f64, y: f64, z: f64) -> DVec3 {
    DVec3::new(x, y, z)
}

/// Flat rectangle from `o` spanned by `a` and `b`, with normal `a × b`.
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

/// Bicubic sheet over `[0, 4] × [0, 4]` with the given height.
fn sheet(height: impl Fn(f64, f64) -> f64) -> NurbsSurface {
    let k = vec![0.0, 0.0, 0.0, 0.0, 1.0, 1.0, 1.0, 1.0];
    let mut p = Vec::new();
    for i in 0..4 {
        for j in 0..4 {
            let (x, y) = (f64::from(i) * 4.0 / 3.0, f64::from(j) * 4.0 / 3.0);
            p.push(v(x, y, height(x, y)));
        }
    }
    NurbsSurface::new(3, 3, k.clone(), k, 4, 4, &p, &[1.0; 16]).unwrap()
}

/// The same kind of sheet standing up at `x = 0`, facing `+x`.
fn wall(offset: impl Fn(f64, f64) -> f64) -> NurbsSurface {
    let k = vec![0.0, 0.0, 0.0, 0.0, 1.0, 1.0, 1.0, 1.0];
    let mut p = Vec::new();
    for i in 0..4 {
        for j in 0..4 {
            let (y, z) = (f64::from(i) * 4.0 / 3.0, f64::from(j) * 4.0 / 3.0 - 1.0);
            p.push(v(offset(y, z), y, z));
        }
    }
    NurbsSurface::new(3, 3, k.clone(), k, 4, 4, &p, &[1.0; 16]).unwrap()
}

fn curved_pair() -> (NurbsSurface, NurbsSurface) {
    (
        sheet(|x, y| 0.1 * (x - 1.0) * (y - 2.0) + 0.05 * y * y - 0.2),
        wall(|y, z| 0.08 * y * (4.0 - y) + 0.1 * z * z),
    )
}

fn options(section: FilletSection, size: f64) -> SurfaceFilletOptions {
    SurfaceFilletOptions::new(section, SizeLaw::Constant(size))
}

fn curvature(continuity: Continuity, form_factor: f64) -> FilletSection {
    FilletSection::Curvature {
        continuity,
        form_factor,
    }
}

/// Radius of the circle through three points.
fn circumradius(a: DVec3, b: DVec3, c: DVec3) -> f64 {
    let (x, y, z) = ((b - a).length(), (c - b).length(), (a - c).length());
    x * y * z / (2.0 * (b - a).cross(c - a).length())
}

fn section_radius(s: &NurbsSurface, t: f64) -> f64 {
    let p = |u: f64| s.evaluate(u, t).point;
    circumradius(p(0.0), p(0.45), p(1.0))
}

fn uv_area(t: &TrimmedNurbsSurface) -> f64 {
    let holes: f64 = t.inner_loops.iter().map(|l| l.signed_area().abs()).sum();
    t.outer_loop.signed_area().abs() - holes
}

fn assert_rails_on_surfaces(r: &SurfaceFilletResult, a: &NurbsSurface, b: &NurbsSurface) {
    for (rail, s) in [(&r.rail_a, a), (&r.rail_b, b)] {
        let cos = rail.to_curve_on_surface(s);
        assert!(
            cos.max_distance < 2e-5,
            "rail off its surface by {}",
            cos.max_distance
        );
    }
    for (x, y) in r.rail_a.params.iter().zip(&r.rail_b.params) {
        assert_eq!(x, y, "rails must share their parameters");
    }
}

#[test]
fn fillet_between_planes_is_exact_and_trims_both() {
    let floor = flat(DVec3::ZERO, DVec3::X * 4.0, DVec3::Y * 5.0);
    let side = flat(DVec3::ZERO, DVec3::Y * 5.0, DVec3::Z * 3.0);
    let r = surface_fillet(&floor, &side, &options(FilletSection::Circular, 0.5)).unwrap();
    assert!(r.converged && !r.is_closed);
    assert_eq!(
        (r.surface.deg_u(), r.surface.deg_v(), r.surface.nv()),
        (2, 1, 2)
    );
    for i in 0..=8 {
        for j in 0..=8 {
            let p = r
                .surface
                .evaluate(f64::from(i) / 8.0, f64::from(j) / 8.0)
                .point;
            assert!(((p.x - 0.5).hypot(p.z - 0.5) - 0.5).abs() < 1e-12);
            assert!(p.x <= 0.5 + 1e-12 && p.z <= 0.5 + 1e-12);
        }
    }
    let ends = [0.0, 1.0].map(|t| r.surface.evaluate(0.5, t).point.y);
    assert!(
        (ends[0] - ends[1]).abs() > 5.0 - 1e-6,
        "must run the full length: {ends:?}"
    );
    assert_rails_on_surfaces(&r, &floor, &side);
    let (ta, tb) = (
        r.rail_a.trim(&floor).unwrap(),
        r.rail_b.trim(&side).unwrap(),
    );
    assert!((uv_area(&ta) - 3.5 / 4.0).abs() < 1e-6);
    assert!((uv_area(&tb) - 2.5 / 3.0).abs() < 1e-6);
    assert!(ta.contains_uv(0.5, 0.5) && !ta.contains_uv(0.05, 0.5));
    assert!(tb.contains_uv(0.5, 0.5) && !tb.contains_uv(0.5, 0.05));
}

#[test]
fn trimmed_faces_are_cut_again() {
    let floor = flat(DVec3::ZERO, DVec3::X * 4.0, DVec3::Y * 5.0);
    let side = flat(DVec3::ZERO, DVec3::Y * 5.0, DVec3::Z * 3.0);
    let rail = surface_fillet(&floor, &side, &options(FilletSection::Circular, 0.5))
        .unwrap()
        .rail_a;
    let uv = |points: &[(f64, f64)]| {
        points
            .iter()
            .map(|p| DVec2::new(p.0, p.1))
            .collect::<Vec<_>>()
    };
    let face = |outer: &[(f64, f64)], holes: Vec<TrimLoop2D>| {
        let rim = TrimLoop2D::new(uv(outer), true).unwrap();
        TrimmedNurbsSurface::with_trim_loops(floor.clone(), rim, holes).unwrap()
    };
    let hole = TrimLoop2D::new(uv(&[(0.5, 0.4), (0.5, 0.6), (0.7, 0.5)]), false).unwrap();
    // The rail is at u = 0.125. A triangle that reaches over it loses its tip.
    let cut = rail
        .trim_face(&face(
            &[(0.0, 0.5), (1.0, 0.0), (1.0, 1.0)],
            vec![hole.clone()],
        ))
        .unwrap();
    assert_eq!((cut.len(), cut[0].inner_loops.len()), (1, 1));
    assert!((uv_area(&cut[0]) - (0.5 - 0.5 * 0.125 * 0.125 - 0.02)).abs() < 1e-6);
    // A notch from the other side leaves two pieces.
    let notched = [
        (0.0, 0.0),
        (1.0, 0.0),
        (1.0, 0.4),
        (0.1, 0.4),
        (0.1, 0.6),
        (1.0, 0.6),
        (1.0, 1.0),
        (0.0, 1.0),
    ];
    let cut = rail.trim_face(&face(&notched, Vec::new())).unwrap();
    assert_eq!(cut.len(), 2);
    assert!(cut.iter().all(|f| (uv_area(f) - 0.875 * 0.4).abs() < 1e-6));
    assert!(
        rail.trim_face(&face(&[(0.5, 0.0), (1.0, 0.0), (1.0, 1.0)], Vec::new()))
            .is_err()
    );
}

#[test]
fn fillet_around_a_cylinder_is_a_closed_torus() {
    let base = flat(v(-4.0, -4.0, 0.0), DVec3::X * 8.0, DVec3::Y * 8.0);
    let post = NurbsSurface::cylinder(Axis3::world(v(0.0, 0.0, -1.0)), 1.5, 4.0).unwrap();
    let r = surface_fillet(&post, &base, &options(FilletSection::Circular, 0.4)).unwrap();
    assert!(r.converged && r.is_closed, "{:?} {:?}", r.seam_a, r.seam_b);
    for i in 0..=8 {
        for j in 0..=97 {
            let p = r
                .surface
                .evaluate(f64::from(i) / 8.0, f64::from(j) / 97.0)
                .point;
            let d = (p.x.hypot(p.y) - 1.9).hypot(p.z - 0.4);
            assert!((d - 0.4).abs() < 2e-5, "off the torus by {}", d - 0.4);
        }
    }
    let seam = measure_parametric_seam(
        &r.surface,
        EdgeSide::V1,
        &r.surface,
        EdgeSide::V0,
        false,
        21,
    );
    assert!(seam.summary.max_position_gap < 1e-11, "{:?}", seam.summary);
    assert!(
        seam.summary.max_normal_angle_deg < 1e-6,
        "{:?}",
        seam.summary
    );
    assert!(
        seam.summary.max_normal_curvature_diff < 1e-6,
        "{:?}",
        seam.summary
    );
    assert_rails_on_surfaces(&r, &post, &base);

    // The plane keeps its outside, the post the part above the fillet.
    let tb = r.rail_b.trim(&base).unwrap();
    assert_eq!(tb.inner_loops.len(), 1);
    assert!((uv_area(&tb) * 64.0 - (64.0 - TAU / 2.0 * 1.9 * 1.9)).abs() < 0.02);
    let ta = r.rail_a.trim(&post).unwrap();
    let (_, top, ..) = post.closest_point(v(1.5, 0.1, 2.0));
    let (u, low, ..) = post.closest_point(v(1.5, 0.1, 0.2));
    assert!(ta.contains_uv(u, top) && !ta.contains_uv(u, low));
}

#[test]
fn rails_across_the_seam_of_a_closed_surface_trim_it() {
    // A post through a torus ring, on the torus' own seam.
    let ring = NurbsSurface::torus(Axis3::world(DVec3::ZERO), 3.0, 1.0).unwrap();
    for x in [v(3.0, 0.0, 0.0), v(0.0, 3.0, 0.0)] {
        let post = NurbsSurface::cylinder(Axis3::world(x), 0.5, 4.0).unwrap();
        let r = surface_fillet(&ring, &post, &options(FilletSection::Circular, 0.2)).unwrap();
        assert!(r.converged && r.is_closed);
        let t = r.rail_a.trim(&ring).unwrap();
        for i in 0..40 {
            for j in 0..40 {
                let (u, w) = (ring.domain_u(), ring.domain_v());
                let q = DVec2::new(
                    u.0 + (u.1 - u.0) * (f64::from(i) + 0.5) / 40.0,
                    w.0 + (w.1 - w.0) * (f64::from(j) + 0.5) / 40.0,
                );
                let p = ring.evaluate(q.x, q.y).point;
                // The contact curve surrounds the post at 0.5 to 0.7 from its axis.
                let d = (p.x - x.x).hypot(p.y - x.y);
                if p.z > 0.0 && d < 0.5 {
                    assert!(!t.contains_uv(q.x, q.y), "kept {p:?} under the blend");
                } else if p.z < 0.0 || d > 0.7 {
                    assert!(t.contains_uv(q.x, q.y), "dropped {p:?}");
                }
            }
        }
    }
}

#[test]
fn fillets_do_not_depend_on_the_model_scale() {
    let columns = [0.01, 1.0, 100.0].map(|s| {
        let frame = Axis3::from_origin_z(DVec3::X * (-5.0 * s), DVec3::X).unwrap();
        let main = NurbsSurface::cylinder(frame, 2.0 * s, 10.0 * s).unwrap();
        let branch = Axis3::world(v(0.0, 0.0, 0.5 * s));
        let branch = NurbsSurface::cylinder(branch, s, 5.0 * s).unwrap();
        let mut o = options(curvature(Continuity::G3, 1.0), 0.4 * s);
        o.tolerances.position = 1e-5 * s;
        let r = surface_fillet(&main, &branch, &o).unwrap();
        assert!(
            r.converged && r.is_closed,
            "scale {s}: {:?} {:?}",
            r.seam_a,
            r.seam_b
        );
        r.rail_a.trim(&main).unwrap();
        r.rail_b.trim(&branch).unwrap();
        r.surface.nv()
    });
    assert!(
        columns[0] == columns[1] && columns[1] == columns[2],
        "{columns:?}"
    );
}

#[test]
fn curvature_fillets_reach_g2_and_g3_on_curved_surfaces() {
    let (a, b) = curved_pair();
    for level in [Continuity::G2, Continuity::G3] {
        let r = surface_fillet(&a, &b, &options(curvature(level, 1.0), 0.5)).unwrap();
        assert!(r.converged, "{level:?}: {:?} {:?}", r.seam_a, r.seam_b);
        assert_rails_on_surfaces(&r, &a, &b);
        for (rail, edge, s) in [(&r.rail_a, EdgeSide::U0, &a), (&r.rail_b, EdgeSide::U1, &b)] {
            let m = measure_cos_seam(&r.surface, edge, s, &rail.curve, None, false, 40).unwrap();
            assert!(m.max_position_gap < 2e-5, "{m:?}");
            assert!(m.max_normal_angle_deg < 0.05, "{m:?}");
            assert!(m.max_normal_curvature_diff < 1e-2, "{m:?}");
        }
        let worst = r
            .seam_a
            .max_cross_curvature_rate_diff
            .max(r.seam_b.max_cross_curvature_rate_diff);
        if level == Continuity::G3 {
            assert!(worst < 5e-2, "{worst}");
        } else {
            assert!(worst > 0.5, "G2 must not be confused with G3: {worst}");
        }
    }
    // A circular fillet is only tangent there.
    let r = surface_fillet(&a, &b, &options(FilletSection::Circular, 0.5)).unwrap();
    assert!(r.converged);
    assert!(r.seam_a.max_normal_curvature_diff > 1.0);
    assert!((section_radius(&r.surface, 0.4) - 0.5).abs() < 1e-4);
}

#[test]
fn form_factor_moves_the_fillet_towards_the_corner() {
    let floor = flat(DVec3::ZERO, DVec3::X * 4.0, DVec3::Y * 4.0);
    let side = flat(DVec3::ZERO, DVec3::Y * 4.0, DVec3::Z * 4.0);
    for level in [Continuity::G2, Continuity::G3] {
        let depth: Vec<f64> = [0.1, 0.5, 1.0, 1.5, 2.0]
            .iter()
            .map(|f| {
                let r = surface_fillet(&floor, &side, &options(curvature(level, *f), 1.0)).unwrap();
                assert!(r.converged);
                // No folds: the section turns one way all along.
                for i in 1..40 {
                    let e = r.surface.evaluate(f64::from(i) / 40.0, 0.5);
                    assert!(e.du.x < 1e-9 && e.du.z > -1e-9, "section folds at form {f}");
                }
                let p = r.surface.evaluate(0.5, 0.5).point;
                p.x.hypot(p.z)
            })
            .collect();
        assert!(depth.windows(2).all(|w| w[1] < w[0] - 0.02), "{depth:?}");
        let arc = 2.0_f64.sqrt() - 1.0;
        assert!(
            (depth[2] - arc).abs() < 0.12,
            "form 1 must be near the arc: {depth:?}"
        );
    }
}

#[test]
fn linear_and_conic_fillets_meet_curved_surfaces() {
    let (a, b) = curved_pair();
    let middle = |r: &SurfaceFilletResult| {
        let at = |u: f64| r.surface.evaluate(u, 0.5).point;
        (at(0.5) - 0.5 * (at(0.0) + at(1.0))).length()
    };
    let linear = surface_fillet(&a, &b, &options(FilletSection::Linear, 0.5)).unwrap();
    assert!(linear.converged && middle(&linear) < 1e-12);
    assert_eq!(linear.surface.deg_u(), 1);
    assert_rails_on_surfaces(&linear, &a, &b);
    let arc = surface_fillet(&a, &b, &options(FilletSection::Circular, 0.5)).unwrap();
    let mut height = 0.0;
    for form_factor in [0.3, 1.0, 1.7] {
        let r =
            surface_fillet(&a, &b, &options(FilletSection::Conic { form_factor }, 0.5)).unwrap();
        assert!(r.converged, "{form_factor}");
        assert!(
            r.seam_a
                .max_normal_angle_deg
                .max(r.seam_b.max_normal_angle_deg)
                < 0.02
        );
        assert!(middle(&r) > height);
        height = middle(&r);
        if form_factor == 1.0 {
            for (u, v) in [(0.3, 0.2), (0.5, 0.6), (0.8, 0.9)] {
                assert!(
                    (r.surface.evaluate(u, v).point - arc.surface.evaluate(u, v).point).length()
                        < 1e-9
                );
            }
        }
    }
}

#[test]
fn chordal_fillet_keeps_its_width_where_the_angle_changes() {
    // A wall that leans more and more along y.
    let floor = flat(v(-4.0, 0.0, 0.0), DVec3::X * 8.0, DVec3::Y * 4.0);
    let lean = wall(|y, z| 0.25 * y * z);
    let r = surface_fillet(&floor, &lean, &options(FilletSection::Chordal, 0.8)).unwrap();
    assert!(r.converged, "{:?} {:?}", r.seam_a, r.seam_b);
    for i in 0..=30 {
        let t = f64::from(i) / 30.0;
        let w = (r.surface.evaluate(0.0, t).point - r.surface.evaluate(1.0, t).point).length();
        assert!((w - 0.8).abs() < 3e-5, "width {w}");
    }
    let radii = [0.0, 1.0].map(|t| section_radius(&r.surface, t));
    assert!(
        (radii[0] - radii[1]).abs() > 0.1,
        "radius must follow the angle: {radii:?}"
    );
}

#[test]
fn variable_radius_follows_its_keys() {
    let (a, b) = curved_pair();
    let keys = vec![(0.0, 0.3), (0.5, 0.6), (1.0, 0.4)];
    let mut o = options(FilletSection::Circular, 1.0);
    o.size = SizeLaw::Keys(keys.clone());
    let r = surface_fillet(&a, &b, &o).unwrap();
    assert!(r.converged, "{:?} {:?}", r.seam_a, r.seam_b);
    for (t, size) in keys {
        let found = section_radius(&r.surface, t);
        // The path may end a little inside the guide where the ball is larger than its mean.
        assert!(
            (found - size).abs() < 5e-3,
            "radius {found} at {t}, wanted {size}"
        );
    }
    // On a closed rail the two ends must match.
    let base = flat(v(-4.0, -4.0, 0.0), DVec3::X * 8.0, DVec3::Y * 8.0);
    let post = NurbsSurface::cylinder(Axis3::world(v(0.0, 0.0, -1.0)), 1.5, 4.0).unwrap();
    o.size = SizeLaw::Linear {
        start: 0.3,
        end: 0.5,
    };
    assert!(surface_fillet(&post, &base, &o).is_err());
    o.size = SizeLaw::Keys(vec![(0.0, 0.3), (0.5, 0.5), (1.0, 0.3)]);
    let r = surface_fillet(&post, &base, &o).unwrap();
    assert!(r.converged && r.is_closed, "{:?} {:?}", r.seam_a, r.seam_b);
}

#[test]
fn fillet_bridges_a_gap_and_rejects_balls_that_do_not_fit() {
    // The wall stops short of the floor, a ball can still touch both.
    let floor = flat(v(0.3, 0.0, 0.0), DVec3::X * 4.0, DVec3::Y * 4.0);
    let side = flat(v(0.0, 0.0, 0.3), DVec3::Y * 4.0, DVec3::Z * 4.0);
    let r = surface_fillet(&floor, &side, &options(FilletSection::Circular, 1.0)).unwrap();
    assert!(r.converged);
    assert_eq!(
        surface_fillet(&floor, &side, &options(FilletSection::Circular, 0.2)).unwrap_err(),
        FilletError::DoesNotFit
    );
    // Inside a pipe of radius 1 a ball must be smaller than the pipe.
    let pipe = NurbsSurface::cylinder(Axis3::world(v(0.0, 0.0, -2.0)), 1.0, 4.0).unwrap();
    let base = flat(v(-4.0, -4.0, 0.0), DVec3::X * 8.0, DVec3::Y * 8.0);
    let mut o = options(FilletSection::Circular, 0.4);
    o.flip_a = true;
    let r = surface_fillet(&pipe, &base, &o).unwrap();
    assert!(r.converged && r.is_closed);
    let p = r.surface.evaluate(1.0, 0.3).point;
    assert!((p.x.hypot(p.y) - 0.6).abs() < 1e-5);
    o.size = SizeLaw::Constant(1.3);
    assert!(surface_fillet(&pipe, &base, &o).is_err());
    o.size = SizeLaw::Constant(-1.0);
    assert_eq!(
        surface_fillet(&pipe, &base, &o).unwrap_err(),
        FilletError::InvalidRadius
    );
}

#[test]
fn freeform_blend_meets_each_side_at_its_own_level() {
    let left = sheet(|x, y| 0.1 * x * x + 0.05 * y * y);
    let right = {
        let s = sheet(|x, y| 1.5 + 0.1 * x * y - 0.08 * x * x);
        let k = s.knots_u().to_vec();
        let p: Vec<DVec3> = s
            .control_points_hom()
            .iter()
            .map(|h| h.truncate() + v(7.0, 0.0, 0.0))
            .collect();
        NurbsSurface::new(3, 3, k.clone(), k, 4, 4, &p, &[1.0; 16]).unwrap()
    };
    for (ca, cb) in [
        (Continuity::G1, Continuity::G1),
        (Continuity::G2, Continuity::G3),
        (Continuity::G3, Continuity::G0),
    ] {
        // The second surface is given backwards, which must not twist the blend.
        for other in [right.clone(), right.reverse_v()] {
            let r = freeform_blend(
                &BlendSide::edge(left.clone(), EdgeSide::U1, ca),
                &BlendSide::edge(other.clone(), EdgeSide::U0, cb),
                &FreeformBlendOptions::default(),
            )
            .unwrap();
            assert!(r.converged, "{ca:?}-{cb:?}: {:?}", r.seams);
            assert_eq!(r.surface.nu(), r.surface.deg_u() + 1, "one span across");
            for (rail, edge, s, c) in [
                (&r.rails[0], EdgeSide::U0, &left, ca),
                (&r.rails[1], EdgeSide::U1, &other, cb),
            ] {
                let curve = &rail.as_ref().unwrap().curve;
                let m = measure_cos_seam(&r.surface, edge, s, curve, None, false, 33).unwrap();
                assert!(m.max_position_gap < 2e-5, "{m:?}");
                assert!(
                    c < Continuity::G1 || m.max_normal_angle_deg < 0.05,
                    "{c:?} {m:?}"
                );
                assert!(
                    c < Continuity::G2 || m.max_normal_curvature_diff < 1e-2,
                    "{c:?} {m:?}"
                );
            }
        }
    }
}

#[test]
fn freeform_blend_shape_controls_work_and_stay_light() {
    let left = flat(v(-2.0, 0.0, 0.0), DVec3::X * 2.0, DVec3::Y * 3.0);
    let right = flat(v(2.0, 0.0, 2.0), DVec3::Z * 2.0, DVec3::Y * 3.0);
    let blend = |scale: f64, crown: f64| {
        let mut a = BlendSide::edge(left.clone(), EdgeSide::U1, Continuity::G2);
        a.tangent_scale = scale;
        a.crown = crown;
        let b = BlendSide::edge(right.clone(), EdgeSide::U0, Continuity::G2);
        let r = freeform_blend(&a, &b, &FreeformBlendOptions::default()).unwrap();
        assert!(r.converged, "{:?}", r.seams);
        r.surface
    };
    let base = blend(1.0, 0.0);
    assert_eq!(
        (base.nu(), base.nv()),
        (6, 2),
        "straight edges need no spans along them"
    );
    let x = |s: &NurbsSurface| s.evaluate(0.5, 0.5).point.x;
    assert!(x(&blend(1.5, 0.0)) > x(&base) + 0.05);
    assert!(x(&blend(0.5, 0.0)) < x(&base) - 0.05);
    assert!(x(&blend(1.0, 1.0)) > x(&base) + 0.05);
    assert!(x(&blend(1.0, -1.0)) < x(&base) - 0.05);
}

#[test]
fn freeform_blend_joins_closed_edges_and_curves_on_surfaces() {
    // Two pipes of different size whose seams point in different directions.
    let axis = |o: DVec3, x: DVec3| Axis3 {
        origin: o,
        x_axis: x,
        y_axis: DVec3::Z.cross(x),
        z_axis: DVec3::Z,
    };
    let low = NurbsSurface::cylinder(axis(DVec3::ZERO, DVec3::X), 1.0, 1.0).unwrap();
    let high = NurbsSurface::cylinder(axis(v(0.0, 0.0, 3.0), v(0.6, 0.8, 0.0)), 2.0, 1.0).unwrap();
    let r = freeform_blend(
        &BlendSide::edge(low.clone(), EdgeSide::V1, Continuity::G2),
        &BlendSide::edge(high, EdgeSide::V0, Continuity::G2),
        &FreeformBlendOptions::default(),
    )
    .unwrap();
    assert!(r.converged && r.is_closed, "{:?}", r.seams);
    // Without twist every section stays in a plane through the axis.
    for i in 0..20 {
        let t = f64::from(i) / 20.0;
        let (p, q) = (
            r.surface.evaluate(0.0, t).point,
            r.surface.evaluate(1.0, t).point,
        );
        let turn = (p.x * q.y - p.y * q.x) / (p.x.hypot(p.y) * q.x.hypot(q.y));
        assert!(turn.abs() < 0.02, "twist {turn} at {t}");
    }

    // From a curve drawn on a surface to a free curve.
    let ground = sheet(|x, y| 0.1 * x * y);
    let line = |x: f64| {
        let p = |y: f64| ground.closest_point(v(x, y, 0.1 * x * y)).2;
        NurbsCurve::line(p(0.5), p(3.5)).unwrap()
    };
    let r = freeform_blend(
        &BlendSide::new(
            FillBoundary::CurveOnSurface {
                surface: ground.clone(),
                curve: line(1.0),
                range: None,
            },
            Continuity::G2,
        ),
        &BlendSide::new(
            FillBoundary::Curve(NurbsCurve::line(v(3.0, 0.5, 2.0), v(3.0, 3.5, 2.0)).unwrap()),
            Continuity::G0,
        ),
        &FreeformBlendOptions::default(),
    )
    .unwrap();
    assert!(r.converged, "{:?}", r.seams);
    assert!(r.rails[1].is_none());
    assert!(
        r.surface.evaluate(0.1, 0.5).point.x > 1.0,
        "must leave towards the other side"
    );
    assert!((r.surface.evaluate(1.0, 0.5).point - v(3.0, 2.0, 2.0)).length() < 1e-5);
}

#[test]
fn tubular_offset_rails_keep_their_distance() {
    // On a plane the rails are parallel lines.
    let plane = flat(v(-2.0, -2.0, 0.0), DVec3::X * 4.0, DVec3::Y * 4.0);
    let line = NurbsCurve::line(v(0.0, -2.0, 0.0), v(0.0, 2.0, 0.0)).unwrap();
    let tol = BlendTolerances::default();
    let r = tubular_offset(&plane, &line, 0.5, &tol).unwrap();
    assert!(r.max_tube_deviation < 1e-12);
    for (rail, x) in [(r.left.unwrap(), -0.5), (r.right.unwrap(), 0.5)] {
        assert!(rail.converged && rail.range == (0.0, 1.0));
        assert!(
            rail.rail
                .params
                .iter()
                .all(|t| (rail.rail.curve.evaluate(*t).point.x - x).abs() < 1e-12)
        );
        let kept = rail.rail.trim(&plane).unwrap();
        assert!((uv_area(&kept) - 1.5 / 4.0).abs() < 1e-9);
    }

    // On a curved sheet, and with a rail that leaves the surface partway.
    let ground = sheet(|x, y| 0.2 * x * (4.0 - x) + 0.1 * y * x);
    let across = |a: DVec2, b: DVec2| {
        let pts: Vec<DVec3> = (0..=12)
            .map(|i| a + (b - a) * (f64::from(i) / 12.0))
            .map(|q| ground.evaluate(q.x, q.y).point)
            .collect();
        kernel_geom::interpolate_ep_curve(&pts, 3, kernel_geom::Parameterization::ChordLength)
            .unwrap()
    };
    let path = across(DVec2::new(0.1, 0.5), DVec2::new(0.9, 0.02));
    let r = tubular_offset(&ground, &path, 0.4, &tol).unwrap();
    assert!(r.max_tube_deviation < 1e-5);
    let (left, right) = (r.left.unwrap(), r.right.unwrap());
    assert!(
        left.range == (0.0, 1.0) && right.range.1 < 0.9,
        "{:?} {:?}",
        left.range,
        right.range
    );
    for rail in [&left, &right] {
        assert!(rail.converged && rail.max_surface_gap < 2e-5, "{rail:?}");
        for t in &rail.rail.params {
            let p = rail.rail.curve.evaluate(*t).point;
            assert!((path.closest_point(p).2 - 0.4).abs() < 2e-5);
        }
    }

    // Around a cylinder: a closed curve gives closed rails that cross the seam.
    let post = NurbsSurface::cylinder(Axis3::world(DVec3::ZERO), 1.0, 4.0).unwrap();
    let ring = NurbsCurve::circle(Axis3::world(v(0.0, 0.0, 2.0)), 1.0).unwrap();
    let r = tubular_offset(&post, &ring, 0.5, &tol).unwrap();
    assert!(r.is_closed);
    let heights = [r.left.unwrap(), r.right.unwrap()].map(|x| {
        assert!(x.converged && x.rail.is_closed);
        let kept = x.rail.trim(&post).unwrap();
        assert!((uv_area(&kept) / (post.domain_u().1 * post.domain_v().1) - 0.375).abs() < 1e-5);
        x.rail.curve.evaluate(0.37).point.z
    });
    assert!((heights[0] + heights[1] - 4.0).abs() < 1e-5);
    assert!(((heights[0] - heights[1]).abs() - 1.0).abs() < 1e-5);
    assert!(tubular_offset(&post, &ring, 0.0, &tol).is_err());
}

/// The three inner faces of a box corner at the origin, and its three fillets in order.
fn box_corner(radii: [f64; 3], section: FilletSection) -> (Vec<NurbsSurface>, Vec<CornerFillet>) {
    let (x, y, z) = (DVec3::X * 4.0, DVec3::Y * 4.0, DVec3::Z * 4.0);
    let o = DVec3::ZERO;
    // faces[i] is the one between fillets i and i + 1.
    let faces = vec![flat(o, x, y), flat(o, y, z), flat(o, z, x)];
    let fillets = (0..3)
        .map(|i| {
            let r = surface_fillet(&faces[(i + 2) % 3], &faces[i], &options(section, radii[i]))
                .unwrap();
            assert!(r.converged);
            let near = |t: f64| r.surface.evaluate(0.5, t).point.length();
            CornerFillet {
                end: if near(0.0) < near(1.0) {
                    EdgeSide::V0
                } else {
                    EdgeSide::V1
                },
                surface: r.surface,
                setback: 0.0,
            }
        })
        .collect();
    (faces, fillets)
}

#[test]
fn ball_corner_is_close_to_the_sphere() {
    let (faces, fillets) = box_corner([0.8; 3], FilletSection::Circular);
    let r = corner_blend(&fillets, &faces, &CornerBlendOptions::default()).unwrap();
    assert!(r.patch.converged, "{:?}", r.patch.sides);
    assert!(r.face_curves.iter().all(Option::is_none));
    assert!((r.ball_radius.unwrap() - 0.8).abs() < 1e-6);
    let c = v(0.8, 0.8, 0.8);
    let net = r.patch.to_patches(1e-4).unwrap();
    assert_eq!(net.patches.len(), 3);
    for p in &net.patches {
        for i in 0..=100 {
            let q = p
                .evaluate(f64::from(i % 10) / 9.0, f64::from(i / 10) / 10.0)
                .point;
            let off = (q - c).length() - 0.8;
            assert!(off.abs() < 0.01 * 0.8, "off the ball by {off}");
        }
    }
    // The fillets end exactly at the ball.
    for f in &r.fillets {
        let end = [0.0, 1.0].map(|t| {
            f.evaluate(0.5, f.domain_v().0 + t * (f.domain_v().1 - f.domain_v().0))
                .point
        });
        assert!(end.iter().any(|p| ((*p - c).length() - 0.8).abs() < 1e-6));
    }
}

#[test]
fn setback_and_unequal_corners_are_smooth() {
    let (faces, mut fillets) = box_corner([0.6; 3], curvature(Continuity::G2, 1.0));
    for f in &mut fillets {
        f.setback = 0.5;
    }
    let mut o = CornerBlendOptions {
        continuity: Continuity::G2,
        ..Default::default()
    };
    let r = corner_blend(&fillets, &faces, &o).unwrap();
    assert!(r.patch.converged, "{:?}", r.patch.sides);
    assert_eq!(r.patch.sides.len(), 6);
    assert_eq!(r.face_curves.iter().flatten().count(), 3);

    let (faces, fillets) = box_corner([0.5, 0.7, 0.9], FilletSection::Circular);
    o.continuity = Continuity::G1;
    let r = corner_blend(&fillets, &faces, &o).unwrap();
    assert!(
        r.patch.converged,
        "{:?} {}",
        r.patch.sides, r.patch.max_corner_mismatch_deg
    );
    assert!(r.ball_radius.is_none());

    let mut long = fillets.clone();
    long[0].setback = 10.0;
    assert_eq!(
        corner_blend(&long, &faces, &o).unwrap_err(),
        FilletError::DoesNotFit
    );
    assert!(corner_blend(&fillets[..2], &faces[..2], &o).is_err());
}

#[test]
fn rails_that_end_inside_a_surface_cannot_trim_it() {
    // The floor is longer than the wall, so the fillet stops in its middle.
    let floor = flat(DVec3::ZERO, DVec3::X * 4.0, DVec3::Y * 8.0);
    let side = flat(v(0.0, 2.0, 0.0), DVec3::Y * 3.0, DVec3::Z * 3.0);
    let r = surface_fillet(&floor, &side, &options(FilletSection::Circular, 0.5)).unwrap();
    assert!(r.converged);
    let trim = |rail: &BlendRail, s| rail.trim(s).map(|t| uv_area(&t));
    assert_eq!(
        trim(&r.rail_a, &floor),
        Err(FilletError::RailDoesNotDivideSurface)
    );
    assert!((trim(&r.rail_b, &side).unwrap() - 2.5 / 3.0).abs() < 1e-6);
}
