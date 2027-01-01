//! Verification suite for Task 2 (`kernel-geom`):
//! - Certified sub-domain spatial & Gauss-map normal-cone enclosures across all curve/surface types
//! - Exact rational NURBS primitives (line, conic with rho, circular arc, full circle)
//! - Exact multi-span rational degree elevation & Piegl & Tiller A5.8 knot removal
//! - Alias AutoStudio curve tools: EP Curve, Blend Curve (G0–G3), Curve Fillet (G1 & G2 Form Factor),
//!   Extend Curve (Linear / Circular / Natural), Explicit Control Rebuild, Attach, Offset + Cusp, CoS Project

use std::f64::consts::{FRAC_PI_2, PI, TAU};

use kernel_geom::{
    AttachMode, Axis3, BezierCurve, BezierSurface, BlendCurveConfig, Cone, CurveContinuity,
    CurveEnd, CurveExtendMode, CurveFilletMode, Cylinder, NurbsCurve, NurbsSurface,
    Parameterization, ParametricCurve, ParametricSurface, Plane, ProjectMode, Sphere, Torus,
    attach_curves, blend_curves, extend_curve, fillet_curves, interpolate_ep_curve,
    offset_curve_nurbs, project_curve_onto_surface_directed, rebuild_curve,
};
use kernel_math::{DVec3, Interval};

fn curvature_vec(d1: DVec3, d2: DVec3) -> DVec3 {
    let s2 = d1.length_squared();
    let s = s2.sqrt();
    let t = d1 / s;
    (d2 - t * d2.dot(t)) / s2
}

fn curvature_rate_ds(d1: DVec3, d2: DVec3, d3: DVec3) -> (f64, f64) {
    let c = d1.cross(d2);
    let cl = c.length();
    let s = d1.length();
    let kappa = cl / (s * s * s);
    let torsion = if cl > 1e-12 {
        c.dot(d3) / (cl * cl)
    } else {
        0.0
    };
    (kappa, torsion)
}

#[test]
fn certified_enclosures_strictly_contain_points_and_normals() {
    let surfaces: Vec<Box<dyn ParametricSurface>> = vec![
        Box::new(
            Plane::from_origin_normal(DVec3::new(1e6, -2e6, 3.0), DVec3::new(1.0, 2.0, 3.0))
                .unwrap()
                .with_bounds((-4.0, 5.0), (-2.0, 3.0)),
        ),
        Box::new(Cylinder::new(DVec3::new(1e5, 2e5, -5.0), 2.5, 6.0).unwrap()),
        Box::new(Sphere::new(DVec3::new(-10.0, 20.0, 5.0), 3.0).unwrap()),
        Box::new(Cone::new(DVec3::ZERO, 0.45, 5.0).unwrap()),
        Box::new(Torus::new(DVec3::new(1.0, -2.0, 3.0), 4.0, 1.1).unwrap()),
        Box::new({
            let mut grid = Vec::new();
            for i in 0..=3 {
                for j in 0..=3 {
                    let u = i as f64 / 3.0;
                    let v = j as f64 / 3.0;
                    grid.push(DVec3::new(
                        1e6 + 5.0 * u,
                        -1e6 + 5.0 * v,
                        0.8 * (u * u - v * v) + 0.4 * u * v,
                    ));
                }
            }
            BezierSurface::new(3, 3, grid).unwrap()
        }),
        Box::new({
            // Rational quarter-cylinder NURBS surface shifted to 1e6 coordinates
            let w = std::f64::consts::FRAC_1_SQRT_2;
            let shift = DVec3::new(1e6, 2e6, -1e6);
            let pts = vec![
                shift + DVec3::new(2.0, 0.0, 0.0),
                shift + DVec3::new(2.0, 0.0, 3.0),
                shift + DVec3::new(2.0, 2.0, 0.0),
                shift + DVec3::new(2.0, 2.0, 3.0),
                shift + DVec3::new(0.0, 2.0, 0.0),
                shift + DVec3::new(0.0, 2.0, 3.0),
            ];
            let wts = vec![1.0, 1.0, w, w, 1.0, 1.0];
            NurbsSurface::new(
                2,
                1,
                vec![0.0, 0.0, 0.0, 1.0, 1.0, 1.0],
                vec![0.0, 0.0, 1.0, 1.0],
                3,
                2,
                &pts,
                &wts,
            )
            .unwrap()
        }),
    ];

    for (idx, surf) in surfaces.iter().enumerate() {
        let (u0, u1) = surf.domain_u();
        let (v0, v1) = surf.domain_v();
        let sub_u = Interval::new(u0 + 0.15 * (u1 - u0), u0 + 0.65 * (u1 - u0));
        let sub_v = Interval::new(v0 + 0.2 * (v1 - v0), v0 + 0.75 * (v1 - v0));
        let bounds = surf.sub_bounds(sub_u, sub_v);
        assert!(
            bounds.is_certified,
            "surface #{idx} must report certified bounds"
        );
        for iu in 0..=12 {
            let u = sub_u.min + sub_u.width() * (iu as f64) / 12.0;
            for iv in 0..=12 {
                let v = sub_v.min + sub_v.width() * (iv as f64) / 12.0;
                let e = surf.evaluate(u, v);
                assert!(
                    bounds.bbox.contains_point(e.point),
                    "surface #{idx} point {:?} escaped certified bbox {:?}",
                    e.point,
                    bounds.bbox
                );
                if let Some(n) = e.normal() {
                    let dot = n.dot(bounds.avg_normal);
                    assert!(
                        dot >= bounds.cos_cone_half_angle - 1e-10,
                        "surface #{idx} normal dot {dot} < cone bound {}",
                        bounds.cos_cone_half_angle
                    );
                }
            }
        }
    }

    // Rational curve sub-bounding box containment
    let circle = NurbsCurve::circle(Axis3::world(DVec3::new(1e5, -1e5, 2.0)), 3.0).unwrap();
    let sub_t = Interval::new(0.1, 0.45);
    let cbb = circle.sub_bounding_box(sub_t);
    for k in 0..=32 {
        let t = sub_t.min + sub_t.width() * (k as f64) / 32.0;
        assert!(cbb.contains_point(circle.evaluate(t).point));
    }
}

#[test]
fn exact_rational_conic_arc_circle_degree_elevation_and_knot_removal() {
    // 1. Conic shoulder point property: C(0.5) = (1 - rho)*mid(p0,p2) + rho*p1
    let p0 = DVec3::new(0.0, 0.0, 0.0);
    let p1 = DVec3::new(2.0, 4.0, 0.0);
    let p2 = DVec3::new(6.0, 0.0, 0.0);
    for rho in [0.25, 0.5, 0.72] {
        let conic = NurbsCurve::conic(p0, p1, p2, rho).unwrap();
        let expected_mid = (0.5 * (p0 + p2)) * (1.0 - rho) + p1 * rho;
        assert!((conic.evaluate(0.5).point - expected_mid).length() < 1e-12);
    }

    // 2. Full circle & arbitrary tilted arc: exact radius & arc length
    let frame = Axis3::from_origin_z(DVec3::new(1.0, 2.0, 3.0), DVec3::new(1.0, 1.0, 2.0)).unwrap();
    let r = 2.75;
    let circle = NurbsCurve::circle(frame, r).unwrap();
    for k in 0..=64 {
        let t = (k as f64) / 64.0;
        let p = circle.evaluate(t).point;
        assert!(((p - frame.origin).length() - r).abs() < 1e-12);
        assert!((p - frame.origin).dot(frame.z_axis).abs() < 1e-12);
    }
    assert!((circle.arc_length(64) - TAU * r).abs() < 1e-7);

    // 3. Multi-span rational degree elevation (deg 2 -> deg 3 -> deg 4) preserves exact circle
    let elev3 = circle.elevate_degree().unwrap();
    assert_eq!(elev3.degree(), 3);
    let elev4 = elev3.elevate_degree().unwrap();
    assert_eq!(elev4.degree(), 4);
    for k in 0..=40 {
        let t = (k as f64) / 40.0;
        let p0 = circle.evaluate(t).point;
        let p3 = elev3.evaluate(t).point;
        let p4 = elev4.evaluate(t).point;
        assert!((p0 - p3).length() < 1e-10);
        assert!((p0 - p4).length() < 1e-9);
    }

    // 4. Knot insertion followed by Piegl & Tiller A5.8 knot removal recovers exact geometry
    let inserted = elev3.insert_knot(0.125).unwrap();
    assert_eq!(
        inserted.control_points_hom().len(),
        elev3.control_points_hom().len() + 1
    );
    let (cleaned, removed) = inserted.remove_knot(0.125, 1, 1e-10).unwrap();
    assert_eq!(removed, 1);
    assert_eq!(
        cleaned.control_points_hom().len(),
        elev3.control_points_hom().len()
    );
    for k in 0..=32 {
        let t = (k as f64) / 32.0;
        assert!((cleaned.evaluate(t).point - circle.evaluate(t).point).length() < 1e-10);
    }

    // 5. Reparameterization
    let remap = circle.reparameterize(-2.0, 6.0).unwrap();
    assert_eq!(remap.domain(), (-2.0, 6.0));
    assert!((remap.evaluate(2.0).point - circle.evaluate(0.5).point).length() < 1e-12);
}

#[test]
fn alias_ep_curve_and_g0_g1_g2_g3_blend_curves() {
    let eps = vec![
        DVec3::new(0.0, 0.0, 0.0),
        DVec3::new(1.0, 1.2, 0.3),
        DVec3::new(2.5, 1.8, -0.4),
        DVec3::new(4.0, 0.5, 0.6),
        DVec3::new(5.5, 0.0, 0.0),
    ];
    for mode in [
        Parameterization::Uniform,
        Parameterization::ChordLength,
        Parameterization::Centripetal,
    ] {
        let c = interpolate_ep_curve(&eps, 3, mode).unwrap();
        for &pt in &eps {
            let (_, _, dist) = c.closest_point(pt);
            assert!(dist < 1e-10, "EP curve missed edit point by {dist}");
        }
    }

    // Two 3D non-planar cubic curves with non-zero curvature & torsion
    let ca = BezierCurve::new(vec![
        DVec3::new(-4.0, 0.0, 0.0),
        DVec3::new(-3.0, 1.2, 0.5),
        DVec3::new(-1.5, 1.4, -0.2),
        DVec3::new(0.0, 0.8, 0.1),
    ])
    .unwrap()
    .to_nurbs();
    let cb = BezierCurve::new(vec![
        DVec3::new(3.0, 1.1, 0.4),
        DVec3::new(4.2, 1.6, 0.9),
        DVec3::new(5.5, 0.9, 0.2),
        DVec3::new(7.0, 0.0, -0.3),
    ])
    .unwrap()
    .to_nurbs();

    let bridge = blend_curves(
        &ca,
        &cb,
        BlendCurveConfig {
            end_a: CurveEnd::End,
            end_b: CurveEnd::Start,
            continuity_a: CurveContinuity::G3,
            continuity_b: CurveContinuity::G3,
            scale_a: 0.9,
            scale_b: 1.1,
            min_degree: 7,
        },
    )
    .unwrap();
    assert_eq!(bridge.degree(), 7);

    let ea = ca.evaluate(1.0);
    let eb0 = bridge.evaluate(0.0);
    assert!((ea.point - eb0.point).length() < 1e-12, "G0 start mismatch");
    assert!(
        ea.d1.normalize().dot(eb0.d1.normalize()) > 1.0 - 1e-12,
        "G1 start mismatch"
    );
    assert!(
        (curvature_vec(ea.d1, ea.d2) - curvature_vec(eb0.d1, eb0.d2)).length() < 1e-10,
        "G2 start mismatch"
    );
    let (ka, ta) = curvature_rate_ds(ea.d1, ea.d2, ea.d3);
    let (kb0, tb0) = curvature_rate_ds(eb0.d1, eb0.d2, eb0.d3);
    assert!((ka - kb0).abs() < 1e-10);
    assert!(
        (ta - tb0).abs() < 1e-8,
        "G3 start torsion mismatch: {ta} vs {tb0}"
    );

    let eb = cb.evaluate(0.0);
    let eb1 = bridge.evaluate(1.0);
    assert!((eb.point - eb1.point).length() < 1e-12, "G0 end mismatch");
    assert!(
        eb.d1.normalize().dot(eb1.d1.normalize()) > 1.0 - 1e-12,
        "G1 end mismatch"
    );
    assert!(
        (curvature_vec(eb.d1, eb.d2) - curvature_vec(eb1.d1, eb1.d2)).length() < 1e-10,
        "G2 end mismatch"
    );
    let (_, tb) = curvature_rate_ds(eb.d1, eb.d2, eb.d3);
    let (_, tb1) = curvature_rate_ds(eb1.d1, eb1.d2, eb1.d3);
    assert!(
        (tb - tb1).abs() < 1e-8,
        "G3 end torsion mismatch: {tb} vs {tb1}"
    );
}

#[test]
fn alias_curve_fillet_extend_rebuild_attach_offset_and_directed_cos() {
    // 1. Curve Fillet: G1 circular & G2 Form-Factor on 90° L-corner
    let l1 = NurbsCurve::line(DVec3::new(0.0, 0.0, 0.0), DVec3::new(5.0, 0.0, 0.0)).unwrap();
    let l2 = NurbsCurve::line(DVec3::new(5.0, 0.0, 0.0), DVec3::new(5.0, 5.0, 0.0)).unwrap();

    let f_g1 = fillet_curves(&l1, &l2, CurveFilletMode::CircularG1 { radius: 1.0 }).unwrap();
    assert!((f_g1.fillet.arc_length(32) - FRAC_PI_2).abs() < 1e-6);
    assert!((f_g1.fillet.evaluate(0.0).point - DVec3::new(4.0, 0.0, 0.0)).length() < 1e-9);
    assert!((f_g1.fillet.evaluate(1.0).point - DVec3::new(5.0, 1.0, 0.0)).length() < 1e-9);

    let f_g2 = fillet_curves(
        &l1,
        &l2,
        CurveFilletMode::CurvatureG2 {
            radius: 1.0,
            form_factor: 0.9,
        },
    )
    .unwrap();
    assert_eq!(f_g2.fillet.degree(), 5);
    // G2 fillet into straight lines must have zero curvature at both ends!
    let k0 = curvature_vec(f_g2.fillet.evaluate(0.0).d1, f_g2.fillet.evaluate(0.0).d2).length();
    let k1 = curvature_vec(f_g2.fillet.evaluate(1.0).d1, f_g2.fillet.evaluate(1.0).d2).length();
    assert!(
        k0 < 1e-9 && k1 < 1e-9,
        "G2 curve fillet end curvature = {k0}, {k1}"
    );

    // 2. Curve Extend: Circular extension of a quarter circle extends into a half circle!
    let qarc = NurbsCurve::arc(Axis3::world(DVec3::ZERO), 2.0, 0.0, FRAC_PI_2).unwrap();
    let ext_circ = extend_curve(&qarc, CurveEnd::End, PI, CurveExtendMode::Circular).unwrap();
    assert!((ext_circ.arc_length(64) - 2.0 * PI).abs() < 1e-5);
    let end_p = ext_circ.evaluate(ext_circ.domain().1).point;
    assert!((end_p - DVec3::new(-2.0, 0.0, 0.0)).length() < 1e-6);

    let ext_lin = extend_curve(&qarc, CurveEnd::End, 1.5, CurveExtendMode::Linear).unwrap();
    assert!((ext_lin.arc_length(64) - (PI + 1.5)).abs() < 1e-5);

    let ext_nat = extend_curve(&qarc, CurveEnd::End, 0.5, CurveExtendMode::Natural).unwrap();
    assert!(ext_nat.arc_length(64) > PI + 0.3);

    // 3. Explicit Control Rebuild (refit rational quarter circle to single-span deg 5)
    let reb = rebuild_curve(&qarc, 5, 1, Parameterization::ChordLength).unwrap();
    assert_eq!(reb.curve.degree(), 5);
    assert_eq!(reb.curve.control_points_hom().len(), 6);
    assert!(
        reb.max_position_deviation < 1e-4,
        "deg-5 single-span quarter circle deviation = {}",
        reb.max_position_deviation
    );
    assert!(
        reb.max_tangent_deviation_deg < 0.05,
        "tangent deviation deg = {}",
        reb.max_tangent_deviation_deg
    );

    // 4. Attach (Connect & Blend)
    let seg_a = NurbsCurve::line(DVec3::ZERO, DVec3::new(2.0, 0.0, 0.0)).unwrap();
    let seg_b = NurbsCurve::line(DVec3::new(4.0, 1.0, 0.0), DVec3::new(6.0, 1.0, 0.0)).unwrap();
    let attached = attach_curves(
        &seg_a,
        &seg_b,
        AttachMode::Blend {
            continuity: CurveContinuity::G2,
            tangent_scale: 0.8,
        },
    )
    .unwrap();
    assert!((attached.evaluate(attached.domain().0).point - DVec3::ZERO).length() < 1e-10);
    assert!(
        (attached.evaluate(attached.domain().1).point - DVec3::new(6.0, 1.0, 0.0)).length() < 1e-10
    );

    // 5. Adaptive Offset Curve + cusp detection
    let off_ok = offset_curve_nurbs(&qarc, DVec3::Z, -0.5, 1e-4, None).unwrap();
    assert!(!off_ok.has_cusp_warning);
    assert!(
        off_ok.max_deviation < 1e-4,
        "offset deviation = {}",
        off_ok.max_deviation
    );
    // Distance 2.5 > R = 2.0 must trigger cusp/evolute warning
    let off_cusp = offset_curve_nurbs(&qarc, DVec3::Z, 2.5, 1e-3, None).unwrap();
    assert!(off_cusp.has_cusp_warning);

    // 6. Directed Curve-on-Surface Projection along -Z onto a sphere dome
    let sphere = Sphere::new(DVec3::ZERO, 3.0).unwrap();
    let sky_line =
        NurbsCurve::line(DVec3::new(-1.0, -0.5, 5.0), DVec3::new(1.0, 0.8, 5.0)).unwrap();
    let cos = project_curve_onto_surface_directed(
        &sky_line,
        &sphere,
        ProjectMode::Direction(DVec3::new(0.0, 0.0, -1.0)),
        24,
    )
    .unwrap();
    assert!(
        cos.max_distance < 1e-9,
        "ray projection err = {}",
        cos.max_distance
    );
    for (k, &pt) in cos.points_3d.iter().enumerate() {
        let t = (k as f64) / 23.0;
        let orig = sky_line.evaluate(t).point;
        assert!((pt.x - orig.x).abs() < 1e-8);
        assert!((pt.y - orig.y).abs() < 1e-8);
        assert!((pt.length() - 3.0).abs() < 1e-8);
    }
}
