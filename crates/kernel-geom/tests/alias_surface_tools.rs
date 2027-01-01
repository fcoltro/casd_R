//! Verification suite for Task 4 (`kernel-geom`):
//! - Exact rational `NurbsSurface` primitives (`plane`, `cylinder`, `sphere`, `cone`, `torus`, `revolve`)
//!   and surface refinement (`reparameterize`, multi-span rational `elevate_u` / `elevate_v`)
//! - Alias AutoStudio primary surface & surface-edit tools (`surface_tools`):
//!   - **Square** (`square_surface`): `Free` / `G0` / `G1` / `G2` (adjacent surface & cross-tangent)
//!   - **Draft** (`draft_surface`): exact 3D draft angle & crown
//!   - **Flange** (`flange_surface`): boundary edge & curve-on-surface with angle & crown
//!   - **Surface Extend** (`extend_surface`): `Linear` (including rational past projective horizon),
//!     `Circular` (`G2`), and `Natural` (exact analytic continuation) across all 4 `EdgeSide`s
//!   - **Explicit Control Surface Rebuild** (`rebuild_surface`)
//!   - **Surface Offset + Curvature Validity** (`offset_surface_nurbs`, `principal_curvatures`,
//!     `min_principal_radius`)
//! - Pure-NURBS Trimmed Surfaces & Alias **Trim Convert** (`trimmed_nurbs`):
//!   - `TrimLoop2D`, `TrimmedNurbsSurface`, and `trim_convert_four_sided`

use std::f64::consts::{FRAC_PI_2, FRAC_PI_4, FRAC_PI_6, PI, TAU};

use kernel_geom::{
    Axis3, BoundaryContinuity, EdgeSide, FlangeEdge, NurbsCurve, NurbsSurface, ParametricCurve,
    ParametricSurface, Sphere, SquareEdgeConstraint, SurfaceExplicitControl, SurfaceExtendMode,
    TrimLoop2D, TrimmedNurbsSurface, draft_surface, extend_surface, flange_surface,
    min_principal_radius, offset_surface_nurbs, principal_curvatures, rebuild_surface,
    square_surface, trim_convert_four_sided,
};
use kernel_math::{DVec2, DVec3};

/// Builds a smooth polynomial bicubic `NurbsSurface` representing `z(x, y) = f(x, y)` over
/// `x ∈ [x0, x1]`, `y ∈ [y0, y1]` (exact for any polynomial of degree <= 3 in x and y).
fn poly_surface(
    x0: f64,
    x1: f64,
    y0: f64,
    y1: f64,
    z_fn: impl Fn(f64, f64) -> f64 + Send + Sync,
) -> NurbsSurface {
    // Fit exact degree-(3, 3), 1×1 span surface via rebuild_surface from an analytic wrapper.
    struct Graph<F> {
        x0: f64,
        x1: f64,
        y0: f64,
        y1: f64,
        z_fn: F,
    }
    impl<F: Fn(f64, f64) -> f64 + Send + Sync> ParametricSurface for Graph<F> {
        fn domain_u(&self) -> (f64, f64) {
            (0.0, 1.0)
        }
        fn domain_v(&self) -> (f64, f64) {
            (0.0, 1.0)
        }
        fn evaluate(&self, u: f64, v: f64) -> kernel_geom::SurfaceEval {
            let x = self.x0 + u * (self.x1 - self.x0);
            let y = self.y0 + v * (self.y1 - self.y0);
            let z = (self.z_fn)(x, y);
            kernel_geom::SurfaceEval {
                point: DVec3::new(x, y, z),
                du: DVec3::X,
                dv: DVec3::Y,
                duu: DVec3::ZERO,
                duv: DVec3::ZERO,
                dvv: DVec3::ZERO,
                duuu: DVec3::ZERO,
                duuv: DVec3::ZERO,
                duvv: DVec3::ZERO,
                dvvv: DVec3::ZERO,
            }
        }
        fn bounding_box(&self) -> kernel_math::IntervalBox3 {
            kernel_math::IntervalBox3::from_points(&[DVec3::ZERO])
        }
    }
    let g = Graph {
        x0,
        x1,
        y0,
        y1,
        z_fn,
    };
    rebuild_surface(&g, SurfaceExplicitControl::new(3, 3, 1, 1))
        .unwrap()
        .surface
}

/// Numerical arc length along a `u`-iso-curve `u ∈ [u_a, u_b]` at fixed `v`.
fn iso_v_arc_length(s: &NurbsSurface, u_a: f64, u_b: f64, v: f64, steps: usize) -> f64 {
    let mut len = 0.0;
    let mut prev = s.evaluate(u_a, v).point;
    for k in 1..=steps {
        let u = u_a + (u_b - u_a) * (k as f64) / (steps as f64);
        let cur = s.evaluate(u, v).point;
        len += (cur - prev).length();
        prev = cur;
    }
    len
}

// =====================================================================================
// 1. Exact rational NURBS primitives & surface refinement
// =====================================================================================

#[test]
fn rational_nurbs_primitives_exact_geometry_and_curvatures() {
    let frame =
        Axis3::from_origin_z(DVec3::new(-3.0, 4.5, 2.0), DVec3::new(1.0, -2.0, 3.0)).unwrap();

    // Plane
    let plane = NurbsSurface::plane(
        frame.origin,
        frame.x_axis,
        frame.y_axis,
        (-1.5, 3.5),
        (2.0, 6.0),
    )
    .unwrap();
    assert_eq!(plane.domain_u(), (-1.5, 3.5));
    assert_eq!(plane.domain_v(), (2.0, 6.0));
    for iu in 0..=8 {
        let u = -1.5 + 5.0 * (iu as f64) / 8.0;
        for iv in 0..=8 {
            let v = 2.0 + 4.0 * (iv as f64) / 8.0;
            let ev = plane.evaluate(u, v);
            let exp = frame.origin + u * frame.x_axis + v * frame.y_axis;
            assert!((ev.point - exp).length() < 1e-12);
            assert!((ev.normal().unwrap() - frame.z_axis).length() < 1e-12);
            let (k1, k2) = principal_curvatures(&ev).unwrap();
            assert!(k1.abs() < 1e-12 && k2.abs() < 1e-12);
        }
    }

    // Cylinder: exact radius < 1e-12 and principal curvatures {0, -1/R}
    let cyl_r = 2.75;
    let cyl_h = 5.5;
    let cyl = NurbsSurface::cylinder(frame, cyl_r, cyl_h).unwrap();
    for iu in 0..=20 {
        let u = (iu as f64) / 20.0;
        for iv in 0..=8 {
            let v = (iv as f64) / 8.0;
            let ev = cyl.evaluate(u, v);
            let rel = ev.point - frame.origin;
            let lx = rel.dot(frame.x_axis);
            let ly = rel.dot(frame.y_axis);
            let lz = rel.dot(frame.z_axis);
            assert!((lx.hypot(ly) - cyl_r).abs() < 1e-12);
            assert!((lz - cyl_h * v).abs() < 1e-12);
            let n_exp = (lx * frame.x_axis + ly * frame.y_axis).normalize();
            assert!((ev.normal().unwrap() - n_exp).length() < 1e-11);
            let (k1, k2) = principal_curvatures(&ev).unwrap();
            assert!(k1.abs() < 1e-10, "expected k1≈0 on cylinder, got {k1}");
            assert!(
                (k2 + 1.0 / cyl_r).abs() < 1e-10,
                "expected k2≈-1/R on cylinder, got {k2}"
            );
        }
    }

    // Sphere: exact radius < 1e-12 everywhere & umbilic principal curvatures -1/R
    let sph_r = 3.5;
    let sphere = NurbsSurface::sphere(frame, sph_r).unwrap();
    for iu in 0..=20 {
        let u = (iu as f64) / 20.0;
        for iv in 0..=20 {
            let v = (iv as f64) / 20.0;
            let ev = sphere.evaluate(u, v);
            let r = (ev.point - frame.origin).length();
            assert!(
                (r - sph_r).abs() < 1e-12,
                "sphere radius error: {}",
                r - sph_r
            );
            if iv > 0 && iv < 20 {
                let n_exp = (ev.point - frame.origin).normalize();
                assert!((ev.normal().unwrap() - n_exp).length() < 1e-11);
                let (k1, k2) = principal_curvatures(&ev).unwrap();
                assert!((k1 + 1.0 / sph_r).abs() < 1e-10);
                assert!((k2 + 1.0 / sph_r).abs() < 1e-10);
            }
        }
    }

    // Cone: frustum, top-apex, bottom-apex, and error when both radii zero
    let frustum = NurbsSurface::cone(frame, 3.0, 1.25, 4.0).unwrap();
    let top_apex = NurbsSurface::cone(frame, 2.5, 0.0, 6.0).unwrap();
    let bot_apex = NurbsSurface::cone(frame, 0.0, 2.0, 5.0).unwrap();
    assert!(NurbsSurface::cone(frame, 0.0, 0.0, 5.0).is_err());
    assert!(NurbsSurface::cone(frame, -1.0, 2.0, 5.0).is_err());
    for (surf, rb, rt, h) in [
        (&frustum, 3.0, 1.25, 4.0),
        (&top_apex, 2.5, 0.0, 6.0),
        (&bot_apex, 0.0, 2.0, 5.0),
    ] {
        for iu in 0..=16 {
            let u = (iu as f64) / 16.0;
            for iv in 0..=8 {
                let v = (iv as f64) / 8.0;
                let rel = surf.evaluate(u, v).point - frame.origin;
                let r_act = rel.dot(frame.x_axis).hypot(rel.dot(frame.y_axis));
                let r_exp = (1.0 - v) * rb + v * rt;
                assert!((r_act - r_exp).abs() < 1e-12);
                assert!((rel.dot(frame.z_axis) - v * h).abs() < 1e-12);
            }
        }
    }

    // Torus: exact tube radius < 1e-12 & exact principal curvatures at outer/inner equators
    let big_r = 5.0;
    let small_r = 1.5;
    let torus = NurbsSurface::torus(frame, big_r, small_r).unwrap();
    assert!(NurbsSurface::torus(frame, 2.0, 2.0).is_err());
    assert!(NurbsSurface::torus(frame, 1.0, 1.5).is_err());
    for iu in 0..=20 {
        let u = (iu as f64) / 20.0;
        for iv in 0..=20 {
            let v = (iv as f64) / 20.0;
            let rel = torus.evaluate(u, v).point - frame.origin;
            let lx = rel.dot(frame.x_axis);
            let ly = rel.dot(frame.y_axis);
            let lz = rel.dot(frame.z_axis);
            let tube_r = (lx.hypot(ly) - big_r).hypot(lz);
            assert!((tube_r - small_r).abs() < 1e-12);
        }
    }
    // Outer equator (v = 0): both principal curvatures negative: -1/(R+r) and -1/r
    let (k1_out, k2_out) = principal_curvatures(&torus.evaluate(0.1, 0.0)).unwrap();
    assert!((k1_out + 1.0 / (big_r + small_r)).abs() < 1e-10);
    assert!((k2_out + 1.0 / small_r).abs() < 1e-10);
    // Inner equator (v = 0.5): hyperbolic saddle: +1/(R-r) and -1/r
    let (k1_in, k2_in) = principal_curvatures(&torus.evaluate(0.1, 0.5)).unwrap();
    assert!((k1_in - 1.0 / (big_r - small_r)).abs() < 1e-10);
    assert!((k2_in + 1.0 / small_r).abs() < 1e-10);
    assert!((min_principal_radius(&torus, 49) - small_r).abs() < 1e-8);
}

#[test]
fn rational_revolve_reparameterize_and_multi_span_degree_elevation() {
    // 1. Full revolution of rational arc -> exact sphere (< 1e-12)
    let center = DVec3::new(1.0, -2.0, 3.0);
    let meridian_frame = Axis3 {
        origin: center,
        x_axis: DVec3::X,
        y_axis: DVec3::Z,
        z_axis: -DVec3::Y,
    };
    let meridian = NurbsCurve::arc(meridian_frame, 2.4, -FRAC_PI_2, PI).unwrap();
    let rev = NurbsSurface::revolve(&meridian, center, DVec3::Z, TAU).unwrap();
    for iu in 0..=16 {
        let u = (iu as f64) / 16.0;
        for iv in 0..=16 {
            let v = (iv as f64) / 16.0;
            let p = rev.evaluate(u, v).point;
            assert!(((p - center).length() - 2.4).abs() < 1e-12);
        }
    }

    // 2. Partial revolution of a rational skew cubic profile around an oblique axis
    let prof = NurbsCurve::new(
        3,
        vec![0.0, 0.0, 0.0, 0.0, 1.0, 1.0, 1.0, 1.0],
        &[
            DVec3::new(1.5, 0.0, 0.0),
            DVec3::new(2.2, 0.4, 1.0),
            DVec3::new(1.8, -0.3, 2.2),
            DVec3::new(2.6, 0.2, 3.0),
        ],
        &[1.0, 1.3, 0.75, 1.0],
    )
    .unwrap();
    let partial = NurbsSurface::revolve(&prof, DVec3::ZERO, DVec3::Z, -FRAC_PI_2).unwrap();
    for iv in 0..=12 {
        let v = (iv as f64) / 12.0;
        let p0 = prof.evaluate(v).point;
        assert!((partial.evaluate(0.0, v).point - p0).length() < 1e-12);
        let p_end = partial.evaluate(1.0, v).point;
        let expected = DVec3::new(p0.y, -p0.x, p0.z);
        assert!((p_end - expected).length() < 1e-12);
    }
    // Reject on-axis profile and zero sweep
    let on_axis = NurbsCurve::line(DVec3::ZERO, DVec3::new(0.0, 0.0, 5.0)).unwrap();
    assert!(NurbsSurface::revolve(&on_axis, DVec3::ZERO, DVec3::Z, PI).is_err());
    assert!(NurbsSurface::revolve(&prof, DVec3::ZERO, DVec3::Z, 0.0).is_err());

    // 3. Reparameterize onto small and negative domains preserves geometry identically
    let rep = rev.reparameterize(-5.0, -1.0, 0.0, 1e-3).unwrap();
    assert_eq!(rep.domain_u(), (-5.0, -1.0));
    assert_eq!(rep.domain_v(), (0.0, 1e-3));
    for iu in 0..=10 {
        let s = (iu as f64) / 10.0;
        for iv in 0..=10 {
            let t = (iv as f64) / 10.0;
            let a = rev.evaluate(s, t).point;
            let b = rep.evaluate(-5.0 + 4.0 * s, 1e-3 * t).point;
            assert!((a - b).length() < 1e-12);
        }
    }

    // 4. Multi-span rational surface degree elevation in U and V (including knot unification)
    let torus = NurbsSurface::torus(Axis3::world(DVec3::ZERO), 4.0, 1.2).unwrap();
    let torus_u = torus.elevate_u().unwrap();
    let torus_uv = torus_u.elevate_v().unwrap();
    assert_eq!((torus_uv.deg_u(), torus_uv.deg_v()), (3, 3));
    for iu in 0..=14 {
        let u = (iu as f64) / 14.0;
        for iv in 0..=14 {
            let v = (iv as f64) / 14.0;
            let e0 = torus.evaluate(u, v);
            let e1 = torus_uv.evaluate(u, v);
            assert!((e0.point - e1.point).length() < 1e-11);
            assert!((e0.du - e1.du).length() < 1e-9);
            assert!((e0.dv - e1.dv).length() < 1e-9);
        }
    }
}

// =====================================================================================
// 2. Alias Square (`square_surface`)
// =====================================================================================

#[test]
fn square_surface_g0_g1_g2_adjacent_and_cross_tangent() {
    // 1. G2 continuation across U0 from a smooth curved parabolic surface z = 0.25 x² - 0.15 y²
    //    Adjacent covers x ∈ [-2, 0], y ∈ [0, 2]; Square covers x ∈ [0, 2], y ∈ [0, 2].
    let z_fn = |x: f64, y: f64| 0.25 * x * x - 0.15 * (y - 1.0) * (y - 1.0);
    let adj = poly_surface(-2.0, 0.0, 0.0, 2.0, z_fn);
    let full = poly_surface(0.0, 2.0, 0.0, 2.0, z_fn);

    let c_u0 = full.extract_iso_u(0.0).unwrap();
    // Deliberately reverse c_u1 and c_v1 to verify automatic orientation detection!
    let c_u1 = full.extract_iso_u(1.0).unwrap().reverse();
    let c_v0 = full.extract_iso_v(0.0).unwrap();
    let c_v1 = full.extract_iso_v(1.0).unwrap().reverse();

    let constraints_g2 = [
        SquareEdgeConstraint::adjacent(adj.clone(), EdgeSide::U1, BoundaryContinuity::G2),
        SquareEdgeConstraint::g0(),
        SquareEdgeConstraint::g0(),
        SquareEdgeConstraint::g0(),
    ];
    let ctrl = SurfaceExplicitControl::new(5, 3, 2, 2);
    let res = square_surface([&c_u0, &c_u1, &c_v0, &c_v1], &constraints_g2, ctrl).unwrap();
    assert_eq!(res.surface.deg_u(), 5);
    assert_eq!(res.surface.deg_v(), 3);
    assert_eq!(res.surface.nu(), 7);
    assert_eq!(res.surface.nv(), 5);
    assert!(
        res.max_boundary_gap < 1e-10,
        "G2 square boundary gap too large: {:e}",
        res.max_boundary_gap
    );
    assert!(
        res.max_g1_deg < 1e-5,
        "G2 square G1 deviation too large: {:e} deg",
        res.max_g1_deg
    );
    assert!(
        res.max_g2_err < 1e-4,
        "G2 square G2 curvature error too large: {:e}",
        res.max_g2_err
    );

    // Independent verification along the U0 seam against `adj`'s U1 edge
    for k in 0..=20 {
        let v = (k as f64) / 20.0;
        let e_adj = adj.evaluate(1.0, v);
        let e_sq = res.surface.evaluate(0.0, v);
        assert!((e_adj.point - e_sq.point).length() < 1e-10);
        let n_adj = e_adj.normal().unwrap();
        let n_sq = e_sq.normal().unwrap();
        let ang_deg = n_adj.dot(n_sq).abs().clamp(0.0, 1.0).acos().to_degrees();
        assert!(
            ang_deg < 1e-4,
            "independent G1 check failed at v={v}: {ang_deg} deg"
        );
        let k_adj = n_adj.dot(e_adj.duu) / e_adj.du.length_squared();
        let k_sq = n_sq.dot(e_sq.duu) / e_sq.du.length_squared();
        let sign = if n_adj.dot(n_sq) < 0.0 { -1.0 } else { 1.0 };
        assert!(
            (k_sq - sign * k_adj).abs() < 1e-4,
            "independent G2 check failed at v={v}: k_sq={k_sq}, k_adj={k_adj}"
        );
    }

    // 2. Cross-tangent G2 constraint (prescribed direction +X and curvature κ = 0.3) + Free edge
    let u0_line = NurbsCurve::line(DVec3::new(0.0, 0.0, 0.0), DVec3::new(0.0, 2.0, 0.0)).unwrap();
    let u1_line = NurbsCurve::line(DVec3::new(2.0, 0.0, 0.6), DVec3::new(2.0, 2.0, 0.6)).unwrap();
    // Side curves matching z = 0.15 * x² (tangent +X at x=0, normal curvature κ = 0.3 at x=0)
    let v0_curve = poly_surface(0.0, 2.0, 0.0, 2.0, |x, _| 0.15 * x * x)
        .extract_iso_v(0.0)
        .unwrap();
    let v1_curve = poly_surface(0.0, 2.0, 0.0, 2.0, |x, _| 0.15 * x * x)
        .extract_iso_v(1.0)
        .unwrap();
    let res_ct = square_surface(
        [&u0_line, &u1_line, &v0_curve, &v1_curve],
        &[
            SquareEdgeConstraint::cross_tangent(DVec3::X, 0.3, BoundaryContinuity::G2),
            SquareEdgeConstraint::free(),
            SquareEdgeConstraint::g0(),
            SquareEdgeConstraint::g0(),
        ],
        SurfaceExplicitControl::new(4, 2, 1, 1),
    )
    .unwrap();
    assert!(
        res_ct.max_g1_deg < 1e-6,
        "cross-tangent G1 err: {:e}",
        res_ct.max_g1_deg
    );
    assert!(
        res_ct.max_g2_err < 1e-6,
        "cross-tangent G2 err: {:e}",
        res_ct.max_g2_err
    );

    // 3. Error validation: degree 1 cannot satisfy G2
    assert!(
        square_surface(
            [&u0_line, &u1_line, &v0_curve, &v1_curve],
            &[
                SquareEdgeConstraint::cross_tangent(DVec3::X, 0.3, BoundaryContinuity::G2),
                SquareEdgeConstraint::g0(),
                SquareEdgeConstraint::g0(),
                SquareEdgeConstraint::g0(),
            ],
            SurfaceExplicitControl::new(1, 2, 1, 1),
        )
        .is_err()
    );
}

// =====================================================================================
// 3. Alias Draft & Flange (`draft_surface`, `flange_surface`)
// =====================================================================================

#[test]
fn draft_surface_exact_angle_and_crown() {
    // 1. Planar circle drafted along +Z at 15° -> exact frustum
    let r0 = 3.0;
    let angle = 15.0_f64.to_radians();
    let length = 4.0;
    let circle = NurbsCurve::circle(Axis3::world(DVec3::ZERO), r0).unwrap();
    let draft = draft_surface(&circle, DVec3::Z, angle, length, 0.0).unwrap();

    for k in 0..=24 {
        let u = (k as f64) / 24.0;
        let p_c = circle.evaluate(u).point;
        let e0 = draft.evaluate(u, 0.0);
        let e1 = draft.evaluate(u, 1.0);
        // Exact v = 0 match to input rational circle
        assert!((e0.point - p_c).length() < 1e-12);
        // Exact ruling length
        assert!(((e1.point - e0.point).length() - length).abs() < 1e-7);
        // Exact frustum outer radius & height
        let r_top = e1.point.x.hypot(e1.point.y);
        assert!((r_top - (r0 + length * angle.sin())).abs() < 1e-7);
        assert!((e1.point.z - length * angle.cos()).abs() < 1e-7);
        // Exact draft angle between pull Z and tangent plane: arcsin(|N·Z|) == 15°
        let n = e0.normal().unwrap();
        let measured = n.dot(DVec3::Z).abs().clamp(0.0, 1.0).asin();
        assert!((measured - angle).abs() < 1e-7);
    }

    // 2. Non-planar 3D cubic curve drafted at 10° with crown = 0.25
    let curve_3d = NurbsCurve::new(
        3,
        vec![0.0, 0.0, 0.0, 0.0, 1.0, 1.0, 1.0, 1.0],
        &[
            DVec3::new(0.0, 0.0, 0.0),
            DVec3::new(1.5, 0.6, 0.3),
            DVec3::new(3.0, -0.4, 0.6),
            DVec3::new(4.5, 0.2, 0.2),
        ],
        &[1.0; 4],
    )
    .unwrap();
    let angle_3d = 10.0_f64.to_radians();
    let crown = 0.25;
    let d_flat = draft_surface(&curve_3d, DVec3::Z, angle_3d, 2.5, 0.0).unwrap();
    let d_crown = draft_surface(&curve_3d, DVec3::Z, angle_3d, 2.5, crown).unwrap();
    for k in 0..=16 {
        let u = (k as f64) / 16.0;
        assert!((d_crown.evaluate(u, 0.0).point - curve_3d.evaluate(u).point).length() < 1e-12);
        // Check exact 3D draft angle along the parting curve v = 0 (tangent plane = span(T, D))
        let n = d_flat.evaluate(u, 0.0).normal().unwrap();
        let ang = n.dot(DVec3::Z).abs().clamp(0.0, 1.0).asin();
        assert!(
            (ang - angle_3d).abs() < 1e-6,
            "3D draft angle mismatch at u={u}: got {} deg",
            ang.to_degrees()
        );
        // Mid-span crown bulge equals `crown`
        let p_mid_flat = d_flat.evaluate(u, 0.5).point;
        let p_mid_crown = d_crown.evaluate(u, 0.5).point;
        assert!(
            ((p_mid_crown - p_mid_flat).length() - crown).abs() < 1e-7,
            "crown bulge mismatch at u={u}"
        );
    }
}

#[test]
fn flange_surface_boundary_and_cos_angles_and_crown() {
    let base = poly_surface(0.0, 4.0, 0.0, 3.0, |x, y| 0.1 * x * x - 0.08 * y * y);

    // 1. Boundary flange at angle = 0° (tangent continuation -> G1 along U1)
    let fl_tan = flange_surface(&base, FlangeEdge::Boundary(EdgeSide::U1), 0.0, 1.5, 0.0).unwrap();
    for k in 0..=16 {
        let t = (k as f64) / 16.0;
        let eb = base.evaluate(1.0, t);
        let ef0 = fl_tan.evaluate(t, 0.0);
        let ef1 = fl_tan.evaluate(t, 1.0);
        assert!((eb.point - ef0.point).length() < 1e-12);
        assert!(((ef1.point - ef0.point).length() - 1.5).abs() < 1e-7);
        let nb = eb.normal().unwrap();
        let nf = ef0.normal().unwrap();
        let g1_deg = nb.cross(nf).length().atan2(nb.dot(nf).abs()).to_degrees();
        assert!(g1_deg < 1e-7, "tangent flange G1 error {g1_deg} deg");
        // Outward direction check: ruling moves in +X (away from base interior)
        assert!((ef1.point - ef0.point).dot(eb.du) > 0.0);
    }

    // 2. Boundary flange flipped by +90° vs -90° along V0
    let fl_pos = flange_surface(
        &base,
        FlangeEdge::Boundary(EdgeSide::V0),
        FRAC_PI_2,
        2.0,
        0.0,
    )
    .unwrap();
    let fl_neg = flange_surface(
        &base,
        FlangeEdge::Boundary(EdgeSide::V0),
        -FRAC_PI_2,
        2.0,
        0.0,
    )
    .unwrap();
    for k in 0..=12 {
        let t = (k as f64) / 12.0;
        let eb = base.evaluate(t, 0.0);
        let nb = eb.normal().unwrap();
        let d_pos = (fl_pos.evaluate(t, 1.0).point - fl_pos.evaluate(t, 0.0).point).normalize();
        let d_neg = (fl_neg.evaluate(t, 1.0).point - fl_neg.evaluate(t, 0.0).point).normalize();
        assert!((d_pos - nb).length() < 1e-7);
        assert!((d_neg + nb).length() < 1e-7);
    }

    // 3. Curve-on-Surface flange on an exact rational cylinder at 30° with crown
    let cyl = NurbsSurface::cylinder(Axis3::world(DVec3::ZERO), 2.5, 6.0).unwrap();
    let cos_ring = cyl.extract_iso_v(0.5).unwrap();
    let fl_cos = flange_surface(
        &cyl,
        FlangeEdge::CurveOnSurface(&cos_ring),
        FRAC_PI_6,
        1.2,
        0.15,
    )
    .unwrap();
    let fl_cos_flat = flange_surface(
        &cyl,
        FlangeEdge::CurveOnSurface(&cos_ring),
        FRAC_PI_6,
        1.2,
        0.0,
    )
    .unwrap();
    for k in 0..=16 {
        let t = (k as f64) / 16.0;
        let ec = cos_ring.evaluate(t);
        let e0 = fl_cos_flat.evaluate(t, 0.0);
        let e1 = fl_cos_flat.evaluate(t, 1.0);
        assert!((e0.point - ec.point).length() < 1e-12);
        assert!(
            ((e1.point - e0.point).length() - 1.2).abs() < 1e-7,
            "CoS flange length mismatch at t={t}: got {} (err {:e})",
            (e1.point - e0.point).length(),
            ((e1.point - e0.point).length() - 1.2).abs()
        );
        let nb = DVec3::new(ec.point.x, ec.point.y, 0.0).normalize();
        let dir = (e1.point - e0.point).normalize();
        assert!((dir.dot(nb) - FRAC_PI_6.sin()).abs() < 1e-7);
        let bulge = (fl_cos.evaluate(t, 0.5).point - fl_cos_flat.evaluate(t, 0.5).point).length();
        assert!((bulge - 0.15).abs() < 1e-7);
    }
}

// =====================================================================================
// 4. Alias Surface Extend (`extend_surface`)
// =====================================================================================

#[test]
fn extend_surface_linear_circular_natural_and_rational_horizon() {
    // 1. Linear extend on a rational quarter-cylinder PAST the old 2.414*R projective horizon!
    let w = std::f64::consts::FRAC_1_SQRT_2;
    let r = 2.0;
    let qcyl = NurbsSurface::new(
        2,
        1,
        vec![0.0, 0.0, 0.0, 1.0, 1.0, 1.0],
        vec![0.0, 0.0, 1.0, 1.0],
        3,
        2,
        &[
            DVec3::new(r, 0.0, 0.0),
            DVec3::new(r, 0.0, 3.0),
            DVec3::new(r, r, 0.0),
            DVec3::new(r, r, 3.0),
            DVec3::new(0.0, r, 0.0),
            DVec3::new(0.0, r, 3.0),
        ],
        &[1.0, 1.0, w, w, 1.0, 1.0],
    )
    .unwrap();
    let dist_far = 5.0 * r; // > (1 + sqrt(2)) * r ≈ 2.414 * r
    let lin_u1 = extend_surface(&qcyl, EdgeSide::U1, dist_far, SurfaceExtendMode::Linear).unwrap();
    let (u0, u1) = lin_u1.domain_u();
    assert!((u0 - 0.0).abs() < 1e-12 && u1 > 1.0);
    for iv in 0..=8 {
        let v = (iv as f64) / 8.0;
        // Original domain [0, 1] preserved identically
        for iu in 0..=8 {
            let u = (iu as f64) / 8.0;
            assert!((lin_u1.evaluate(u, v).point - qcyl.evaluate(u, v).point).length() < 1e-12);
        }
        // Straight tangent extension in -X by exact `dist_far`
        let end_pt = lin_u1.evaluate(u1, v).point;
        let expected_end = DVec3::new(-dist_far, r, 3.0 * v);
        assert!(
            (end_pt - expected_end).length() < 1e-10,
            "rational linear extend far endpoint mismatch: {:?} vs {:?}",
            end_pt,
            expected_end
        );
        // Zero curvature in the linear extension strip
        let mid_ev = lin_u1.evaluate(0.5 * (1.0 + u1), v);
        assert!(mid_ev.duu.length() < 1e-10);
        // Exact G1 across the joint
        let n_orig = qcyl.evaluate(1.0, v).normal().unwrap();
        let n_ext = mid_ev.normal().unwrap();
        assert!(n_orig.dot(n_ext).clamp(-1.0, 1.0).acos().to_degrees() < 1e-9);
    }

    // 2. Test all 4 EdgeSides (U0, U1, V0, V1) in Linear mode on a curved bicubic patch
    let z_fn = |x: f64, y: f64| 0.2 * x * x - 0.15 * y * y + 0.05 * x * y;
    let patch = poly_surface(0.0, 2.0, 0.0, 2.0, z_fn);
    for side in [EdgeSide::U0, EdgeSide::U1, EdgeSide::V0, EdgeSide::V1] {
        let ext = extend_surface(&patch, side, 1.25, SurfaceExtendMode::Linear).unwrap();
        let (eu0, eu1) = ext.domain_u();
        let (ev0, ev1) = ext.domain_v();
        match side {
            EdgeSide::U0 => assert!(eu0 < 0.0 && (eu1 - 1.0).abs() < 1e-12),
            EdgeSide::U1 => assert!((eu0 - 0.0).abs() < 1e-12 && eu1 > 1.0),
            EdgeSide::V0 => assert!(ev0 < 0.0 && (ev1 - 1.0).abs() < 1e-12),
            EdgeSide::V1 => assert!((ev0 - 0.0).abs() < 1e-12 && ev1 > 1.0),
        }
        // Original [0, 1]^2 unchanged
        for i in 0..=6 {
            let u = (i as f64) / 6.0;
            for j in 0..=6 {
                let v = (j as f64) / 6.0;
                assert!((ext.evaluate(u, v).point - patch.evaluate(u, v).point).length() < 1e-11);
            }
        }
    }

    // 3. Circular extend (G2 constant normal curvature) on the rational quarter-cylinder
    let circ_dist = FRAC_PI_4 * r; // extend 45° around the exact radius-r circle!
    let circ = extend_surface(&qcyl, EdgeSide::U1, circ_dist, SurfaceExtendMode::Circular).unwrap();
    let (_, cu1) = circ.domain_u();
    for iv in 0..=8 {
        let v = (iv as f64) / 8.0;
        // Original quarter-cylinder preserved
        assert!((circ.evaluate(0.5, v).point - qcyl.evaluate(0.5, v).point).length() < 1e-11);
        // Extension continues the exact circle of radius `r` around Z!
        for k in 1..=10 {
            let u = 1.0 + (cu1 - 1.0) * (k as f64) / 10.0;
            let ev = circ.evaluate(u, v);
            let rad = ev.point.x.hypot(ev.point.y);
            assert!(
                (rad - r).abs() < 5e-4,
                "circular extend radius drift at u={u}: {rad} vs {r}"
            );
            assert!((ev.point.z - 3.0 * v).abs() < 1e-9);
        }
        // G2 normal curvature continuity right across the joint (u = 1.0+)
        let e_after = circ.evaluate(1.0 + 1e-6 * (cu1 - 1.0), v);
        let n_after = e_after.normal().unwrap();
        let k_after = n_after.dot(e_after.duu) / e_after.du.length_squared();
        assert!(
            (k_after + 1.0 / r).abs() < 1e-3,
            "circular extend G2 normal curvature mismatch: {k_after} vs {}",
            -1.0 / r
        );
        // Arc length of extension matches `circ_dist`
        let arc_len = iso_v_arc_length(&circ, 1.0, cu1, v, 200);
        assert!(
            (arc_len - circ_dist).abs() < 5e-3,
            "circular extend arc length {arc_len} vs {circ_dist}"
        );
    }

    // 4. Natural extend: exact analytic continuation of polynomial patch z = 0.2 x² - 0.15 y² + 0.05 xy
    let nat_dist = 1.5;
    let nat = extend_surface(&patch, EdgeSide::U1, nat_dist, SurfaceExtendMode::Natural).unwrap();
    let (_, nu1) = nat.domain_u();
    let mut mean_arc = 0.0;
    for iv in 0..=10 {
        let v = (iv as f64) / 10.0;
        for k in 0..=10 {
            let u = 1.0 + (nu1 - 1.0) * (k as f64) / 10.0;
            let p = nat.evaluate(u, v).point;
            let z_expected = z_fn(p.x, p.y);
            assert!(
                (p.z - z_expected).abs() < 1e-10,
                "natural extend deviates from exact analytic polynomial: {} vs {}",
                p.z,
                z_expected
            );
        }
        mean_arc += iso_v_arc_length(&nat, 1.0, nu1, v, 200);
    }
    mean_arc /= 11.0;
    assert!(
        (mean_arc - nat_dist).abs() < 1e-3,
        "natural extend mean arc length {mean_arc} vs {nat_dist}"
    );

    // 5. Non-separable rational weights in Linear extend + decreasing weights in Natural extend
    //    (weights decrease along u: 2.0 -> 1.0 on row v=0, 1.5 -> 1.0 on row v=1 -> non-separable!)
    let nonsep = NurbsSurface::new(
        2,
        1,
        vec![0.0, 0.0, 0.0, 1.0, 1.0, 1.0],
        vec![0.0, 0.0, 1.0, 1.0],
        3,
        2,
        &[
            DVec3::new(0.0, 0.0, 0.0),
            DVec3::new(0.0, 2.0, 0.0),
            DVec3::new(1.0, 0.0, 0.3),
            DVec3::new(1.0, 2.0, 0.4),
            DVec3::new(2.0, 0.0, 0.1),
            DVec3::new(2.0, 2.0, 0.2),
        ],
        &[1.0, 1.0, 2.0, 1.5, 1.0, 1.0],
    )
    .unwrap();
    let lin_ns = extend_surface(&nonsep, EdgeSide::U1, 4.0, SurfaceExtendMode::Linear).unwrap();
    let (_, lns_u1) = lin_ns.domain_u();
    for iv in 0..=6 {
        let v = (iv as f64) / 6.0;
        let n0 = nonsep.evaluate(1.0, v).normal().unwrap();
        let n1 = lin_ns.evaluate(0.5 * (1.0 + lns_u1), v).normal().unwrap();
        let g1_deg = n0.cross(n1).length().atan2(n0.dot(n1).abs()).to_degrees();
        assert!(
            g1_deg < 1e-4,
            "non-separable linear extend G1 err {g1_deg} deg"
        );
        assert!(lin_ns.evaluate(0.5 * (1.0 + lns_u1), v).duu.length() < 1e-10);
    }
    // Natural extend with decreasing weights (w_prev = 2.0 > w_end = 1.0) has a rational pole;
    // small reachable distance succeeds cleanly via pole back-off during bracketing.
    let nat_ns = extend_surface(&nonsep, EdgeSide::U1, 0.4, SurfaceExtendMode::Natural).unwrap();
    let (_, nns_u1) = nat_ns.domain_u();
    assert!(nns_u1 > 1.0);
    let e_before = nonsep.evaluate(1.0, 0.5);
    let e_after = nat_ns.evaluate(1.0 + 1e-7 * (nns_u1 - 1.0), 0.5);
    let g1_nat = e_before
        .normal()
        .unwrap()
        .cross(e_after.normal().unwrap())
        .length()
        .atan2(
            e_before
                .normal()
                .unwrap()
                .dot(e_after.normal().unwrap())
                .abs(),
        )
        .to_degrees();
    assert!(g1_nat < 1e-3, "rational natural extend G1 err {g1_nat} deg");
}

// =====================================================================================
// 5. Explicit Control Surface Rebuild (`rebuild_surface`)
// =====================================================================================

#[test]
fn rebuild_surface_explicit_control_and_convergence() {
    // 1. Exact reproduction of a bicubic polynomial surface
    let poly = poly_surface(-1.0, 2.0, 0.5, 3.0, |x, y| {
        0.1 * x * x * x - 0.2 * x * y + 0.15 * y * y - 0.05 * y * y * y
    });
    let reb_exact = rebuild_surface(&poly, SurfaceExplicitControl::new(3, 3, 2, 2)).unwrap();
    assert_eq!(
        (
            reb_exact.surface.deg_u(),
            reb_exact.surface.deg_v(),
            reb_exact.surface.nu(),
            reb_exact.surface.nv()
        ),
        (3, 3, 5, 5)
    );
    assert!(reb_exact.max_position_deviation < 1e-11);
    assert!(reb_exact.max_normal_deviation_deg < 1e-9);

    // 2. Rebuild an analytic Sphere patch (any ParametricSurface!) with locked corners & convergence
    let analytic_sphere = Sphere::new(DVec3::new(1.0, -1.0, 0.5), 3.0).unwrap();
    let coarse =
        rebuild_surface(&analytic_sphere, SurfaceExplicitControl::new(3, 3, 4, 4)).unwrap();
    let fine = rebuild_surface(&analytic_sphere, SurfaceExplicitControl::new(3, 3, 8, 8)).unwrap();
    assert_eq!((fine.surface.nu(), fine.surface.nv()), (11, 11));
    assert!(fine.max_position_deviation < coarse.max_position_deviation);
    assert!(
        fine.max_position_deviation < 5e-3,
        "sphere rebuild position dev too large: {:e}",
        fine.max_position_deviation
    );
    // Corners locked identically
    let (u0, u1) = analytic_sphere.domain_u();
    let (v0, v1) = analytic_sphere.domain_v();
    for &(u, v) in &[(u0, v0), (u0, v1), (u1, v0), (u1, v1)] {
        let d = (fine.surface.evaluate(u, v).point - analytic_sphere.evaluate(u, v).point).length();
        assert!(d < 1e-12, "rebuilt corner ({u},{v}) drifted by {d:e}");
    }
}

// =====================================================================================
// 6. Surface Offset + Curvature Validity (`offset_surface_nurbs`)
// =====================================================================================

#[test]
fn offset_surface_exact_plane_cylinder_sphere_and_self_intersection_risk() {
    // 1. Exact plane offset: R_min = infinity, zero risk, < 1e-12 deviation
    let plane = NurbsSurface::plane(
        DVec3::new(1.0, 2.0, 3.0),
        DVec3::X,
        DVec3::Y,
        (0.0, 4.0),
        (0.0, 5.0),
    )
    .unwrap();
    let off_plane = offset_surface_nurbs(&plane, 2.25, 1e-6, None).unwrap();
    assert!(off_plane.min_radius_of_curvature.is_infinite());
    assert!(!off_plane.has_self_intersection_risk);
    assert!(off_plane.max_deviation < 1e-12);
    assert!((off_plane.surface.evaluate(2.0, 2.5).point.z - 5.25).abs() < 1e-12);

    // 2. Cylinder R = 3.0: safe outward (+0.5) & inward (-1.0) offsets vs unsafe (-3.5)
    let cyl = NurbsSurface::cylinder(Axis3::world(DVec3::ZERO), 3.0, 5.0).unwrap();
    let off_out = offset_surface_nurbs(&cyl, 0.5, 5e-4, None).unwrap();
    assert!((off_out.min_radius_of_curvature - 3.0).abs() < 1e-9);
    assert!(!off_out.has_self_intersection_risk);
    assert!(
        off_out.max_deviation <= 5e-4,
        "cylinder outward offset dev {:e} > tol",
        off_out.max_deviation
    );
    for iu in 0..=16 {
        let u = (iu as f64) / 16.0;
        let p = off_out.surface.evaluate(u, 0.5).point;
        assert!((p.x.hypot(p.y) - 3.5).abs() < 1e-3);
    }

    let off_in = offset_surface_nurbs(&cyl, -1.0, 5e-4, None).unwrap();
    assert!(!off_in.has_self_intersection_risk);
    assert!(off_in.max_deviation <= 5e-4);
    for iu in 0..=16 {
        let u = (iu as f64) / 16.0;
        let p = off_in.surface.evaluate(u, 0.5).point;
        assert!((p.x.hypot(p.y) - 2.0).abs() < 1e-3);
    }

    // Exceeding R_min = 3.0 triggers `has_self_intersection_risk`!
    let off_risk = offset_surface_nurbs(
        &cyl,
        -3.5,
        1e-2,
        Some(SurfaceExplicitControl::new(3, 1, 8, 1)),
    )
    .unwrap();
    assert!(off_risk.has_self_intersection_risk);
    assert!((off_risk.min_radius_of_curvature - 3.0).abs() < 1e-9);

    // 3. Sphere R = 4.0: adaptive full-sphere offset + explicit-control quadrant offset + risk flag
    let sphere = NurbsSurface::sphere(Axis3::world(DVec3::ZERO), 4.0).unwrap();
    let off_sph = offset_surface_nurbs(&sphere, 0.8, 5e-4, None).unwrap();
    assert!(
        (off_sph.min_radius_of_curvature - 4.0).abs() < 1e-8,
        "sphere R_min mismatch: got {} (err {:e})",
        off_sph.min_radius_of_curvature,
        (off_sph.min_radius_of_curvature - 4.0).abs()
    );
    assert!(!off_sph.has_self_intersection_risk);
    assert!(
        off_sph.max_deviation <= 5e-4,
        "sphere adaptive offset max_deviation too high: {:e}",
        off_sph.max_deviation
    );
    for iu in 0..=16 {
        let u = (iu as f64) / 16.0;
        for iv in 0..=16 {
            let v = (iv as f64) / 16.0;
            let r = off_sph.surface.evaluate(u, v).point.length();
            assert!(
                (r - 4.8).abs() < 1e-3,
                "offset sphere radius error at ({u},{v}): {r}"
            );
        }
    }

    // Explicit Control offset on a single smooth rational sphere quadrant
    let sph_quad = sphere.sub_patch(0.0, 0.25, 0.0, 0.5);
    let off_quad = offset_surface_nurbs(
        &sph_quad,
        0.8,
        1e-3,
        Some(SurfaceExplicitControl::new(3, 3, 8, 8)),
    )
    .unwrap();
    assert_eq!((off_quad.surface.deg_u(), off_quad.surface.deg_v()), (3, 3));
    assert_eq!((off_quad.surface.nu(), off_quad.surface.nv()), (11, 11));
    assert!(
        off_quad.max_deviation < 2e-4,
        "sphere quadrant explicit offset max_deviation too high: {:e}",
        off_quad.max_deviation
    );

    let off_sph_risk = offset_surface_nurbs(
        &sphere,
        -4.1,
        1e-2,
        Some(SurfaceExplicitControl::new(3, 3, 8, 6)),
    )
    .unwrap();
    assert!(off_sph_risk.has_self_intersection_risk);
}

// =====================================================================================
// 7. Trimmed NURBS & Alias Trim Convert (`trimmed_nurbs`)
// =====================================================================================

#[test]
fn trimmed_nurbs_loops_holes_untrim_and_trim_convert() {
    // 1. Non-convex outer loop + two interior holes + untrim
    let sphere = NurbsSurface::sphere(Axis3::world(DVec3::ZERO), 3.0).unwrap();
    let outer_l = TrimLoop2D::new(
        vec![
            DVec2::new(0.05, 0.05),
            DVec2::new(0.95, 0.05),
            DVec2::new(0.95, 0.45),
            DVec2::new(0.50, 0.45),
            DVec2::new(0.50, 0.95),
            DVec2::new(0.05, 0.95),
        ],
        true,
    )
    .unwrap();
    assert!(outer_l.is_ccw());
    // Pass hole in CCW order -> must auto-normalize to CW
    let hole1 = TrimLoop2D::rectangle((0.15, 0.35), (0.15, 0.35), true).unwrap();
    let hole2 = TrimLoop2D::rectangle((0.15, 0.35), (0.60, 0.80), false).unwrap();

    let mut trimmed =
        TrimmedNurbsSurface::with_trim_loops(sphere.clone(), outer_l, vec![hole1]).unwrap();
    assert!(!trimmed.inner_loops[0].is_ccw());
    trimmed.add_hole_loop(hole2).unwrap();

    // Inside active region (including ray-grazing at v = 0.45!)
    assert!(trimmed.contains_uv(0.40, 0.45));
    assert!(trimmed.evaluate_if_inside(0.40, 0.45).is_some());
    assert!(trimmed.contains_uv(0.75, 0.25));
    // Inside cutout notch of L-shape (outside outer loop)
    assert!(!trimmed.contains_uv(0.75, 0.75));
    assert!(trimmed.evaluate_if_inside(0.75, 0.75).is_none());
    // Inside holes
    assert!(!trimmed.contains_uv(0.25, 0.25));
    assert!(trimmed.evaluate_if_inside(0.25, 0.25).is_none());
    assert!(!trimmed.contains_uv(0.25, 0.70));
    // Outside UV domain
    assert!(!trimmed.contains_uv(-0.1, 0.2));
    // Invalid holes rejected: outside outer loop, edge cutting outside L-notch, and overlapping existing hole
    let bad_hole = TrimLoop2D::rectangle((0.60, 0.85), (0.60, 0.85), false).unwrap();
    assert!(trimmed.add_hole_loop(bad_hole).is_err());
    let notch_cutting_hole = TrimLoop2D::new(
        vec![
            DVec2::new(0.40, 0.85),
            DVec2::new(0.85, 0.40),
            DVec2::new(0.40, 0.40),
        ],
        false,
    )
    .unwrap();
    assert!(trimmed.add_hole_loop(notch_cutting_hole).is_err());
    let overlapping_hole = TrimLoop2D::rectangle((0.25, 0.45), (0.25, 0.40), false).unwrap();
    assert!(trimmed.add_hole_loop(overlapping_hole).is_err());

    // Lossless untrim
    assert_eq!(trimmed.untrim(), sphere);

    // 2. Alias Trim Convert on a curved 4-sided trimmed region inside a smooth cylinder quadrant
    let cyl = NurbsSurface::cylinder(Axis3::world(DVec3::ZERO), 2.5, 6.0).unwrap();
    let n = 49usize;
    let u0_v: Vec<DVec2> = (0..n)
        .map(|k| {
            let t = (k as f64) / ((n - 1) as f64);
            DVec2::new(0.03 + 0.015 * (PI * t).sin(), 0.15 + 0.70 * t)
        })
        .collect();
    let u1_v: Vec<DVec2> = (0..n)
        .map(|k| {
            let t = (k as f64) / ((n - 1) as f64);
            DVec2::new(0.22 - 0.015 * (PI * t).sin(), 0.15 + 0.70 * t)
        })
        .collect();
    let v0_u: Vec<DVec2> = (0..n)
        .map(|k| {
            let s = (k as f64) / ((n - 1) as f64);
            DVec2::new(0.03 + 0.19 * s, 0.15 + 0.04 * (PI * s).sin())
        })
        .collect();
    // Deliberately reversed to verify auto-orientation!
    let v1_u_rev: Vec<DVec2> = (0..n)
        .rev()
        .map(|k| {
            let s = (k as f64) / ((n - 1) as f64);
            DVec2::new(0.03 + 0.19 * s, 0.85 - 0.04 * (PI * s).sin())
        })
        .collect();

    let conv_coarse =
        trim_convert_four_sided(&cyl, [&u0_v, &u1_v, &v0_u, &v1_u_rev], 3, 3, 2, 2).unwrap();
    let conv_fine =
        trim_convert_four_sided(&cyl, [&u0_v, &u1_v, &v0_u, &v1_u_rev], 3, 3, 4, 4).unwrap();
    assert_eq!(
        (conv_fine.surface.deg_u(), conv_fine.surface.deg_v()),
        (3, 3)
    );
    assert_eq!((conv_fine.surface.nu(), conv_fine.surface.nv()), (7, 7));
    assert!(
        conv_fine.max_boundary_deviation < 5e-4,
        "Trim Convert boundary dev too high: {:e}",
        conv_fine.max_boundary_deviation
    );
    assert!(
        conv_fine.max_surface_deviation < 5e-4,
        "Trim Convert surface dev too high: {:e}",
        conv_fine.max_surface_deviation
    );
    assert!(conv_fine.max_surface_deviation < conv_coarse.max_surface_deviation);

    // Every point on the converted untrimmed surface lies on the radius-2.5 cylinder!
    for iu in 0..=10 {
        let s = (iu as f64) / 10.0;
        for iv in 0..=10 {
            let t = (iv as f64) / 10.0;
            let p = conv_fine.surface.evaluate(s, t).point;
            assert!(
                (p.x.hypot(p.y) - 2.5).abs() < 5e-4,
                "converted cylinder radius drift: {}",
                p.x.hypot(p.y)
            );
        }
    }
}
