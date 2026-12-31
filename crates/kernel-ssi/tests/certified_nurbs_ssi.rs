//! Certified NURBS SSI verification suite (Task 3):
//! 1. Small closed loop isolation (`r = 0.02` sphere-cap intersection when nominal `step_size = 0.08`)
//! 2. Deflated singular isolation & ΔII classification:
//!    - Isolated elliptic tangency (`SingularKind::IsolatedTangent`)
//!    - Hyperbolic saddle crossing (`SingularKind::Saddle` with analytical asymptotic branch tangents)
//!    - Parabolic tangent curve (`SingularKind::TangentCurveOrHigherOrder`)
//! 3. Pure rational NURBS vs NURBS surface intersection & fitted CoS NURBS curve accuracy
//! 4. Alias Cross Sections across a multi-surface network

use kernel_geom::{
    Axis3, BezierSurface, Cylinder, NurbsSurface, ParametricCurve, Plane, Sphere,
};
use kernel_math::DVec3;
use kernel_ssi::{
    SingularKind, SsiConfig, intersect_surfaces, section_surfaces_with_planes,
};

#[test]
fn small_closed_loop_isolated_and_traced_accurately() {
    // Sphere of radius 2.0 sliced at z = 1.9999 -> tiny closed circle of radius sqrt(4 - 1.9999^2) ≈ 0.0199997!
    // Nominal step_size is 0.08 (4x larger than the loop radius!), testing adaptive small-loop isolation!
    let sphere = Sphere::new(DVec3::ZERO, 2.0).unwrap();
    let z_cut: f64 = 1.9999;
    let expected_r = (4.0_f64 - z_cut * z_cut).sqrt();
    let plane = Plane::from_origin_normal(DVec3::new(0.0, 0.0, z_cut), DVec3::Z)
        .unwrap()
        .with_bounds((-3.0, 3.0), (-3.0, 3.0));

    let res = intersect_surfaces(
        &sphere,
        &plane,
        SsiConfig {
            step_size: 0.08,
            ..SsiConfig::default()
        },
    );
    assert_eq!(
        res.curves.len(),
        1,
        "Small closed loop (r={expected_r:.5}) must be isolated cleanly, got {} curves",
        res.curves.len()
    );
    assert!(res.curves[0].is_closed, "Small loop must close!");
    assert!(res.curves[0].points.len() >= 10);
    assert!(res.max_residual < 1e-10, "residual = {}", res.max_residual);
    for pt in &res.curves[0].points {
        let r = pt.point.x.hypot(pt.point.y);
        assert!(
            (r - expected_r).abs() < 1e-8,
            "small loop point radius {r} != {expected_r}"
        );
    }
}

#[test]
fn deflated_newton_isolates_and_classifies_isolated_tangent_saddle_and_tangent_line() {
    // 1. Elliptic Isolated Tangent: paraboloid z = 0.5*(x^2 + y^2) tangent to plane z = 0 at (0, 0, 0)
    let mut paraboloid_grid = Vec::new();
    for i in 0..=2 {
        let u = i as f64 / 2.0;
        for j in 0..=2 {
            let v = j as f64 / 2.0;
            let x = 2.0 * (u - 0.5);
            let y = 2.0 * (v - 0.5);
            // Quadratic Bézier control grid reproducing z = 0.5*(x^2 + y^2) exactly:
            // On [-1, 1], x^2 has Bézier coeffs [1, -1, 1] -> 0.5*(bx + by)
            let bx = [1.0, -1.0, 1.0][i];
            let by = [1.0, -1.0, 1.0][j];
            let z = 0.5 * (bx + by);
            paraboloid_grid.push(DVec3::new(x, y, z));
        }
    }
    let paraboloid = BezierSurface::new(2, 2, paraboloid_grid).unwrap();
    let z_plane = Plane::from_origin_normal(DVec3::ZERO, DVec3::Z)
        .unwrap()
        .with_bounds((-2.0, 2.0), (-2.0, 2.0));

    let res_tan = intersect_surfaces(&paraboloid, &z_plane, SsiConfig::default());
    assert!(
        res_tan
            .singular_points
            .iter()
            .any(|sp| sp.kind == SingularKind::IsolatedTangent && sp.point.length() < 1e-8),
        "Paraboloid tangent to plane must report IsolatedTangent at origin, got {:?}",
        res_tan.singular_points
    );

    // 2. Hyperbolic Saddle: z = x^2 - y^2 intersecting z = 0 at origin -> exact branches y = ±x!
    let mut saddle_grid = Vec::new();
    for i in 0..=2 {
        let u = i as f64 / 2.0;
        for j in 0..=2 {
            let v = j as f64 / 2.0;
            let x = 2.0 * (u - 0.5);
            let y = 2.0 * (v - 0.5);
            let bx = [1.0, -1.0, 1.0][i];
            let by = [1.0, -1.0, 1.0][j];
            saddle_grid.push(DVec3::new(x, y, bx - by));
        }
    }
    let saddle = BezierSurface::new(2, 2, saddle_grid).unwrap();
    let res_sad = intersect_surfaces(&saddle, &z_plane, SsiConfig::default());
    let saddle_sp = res_sad
        .singular_points
        .iter()
        .find(|sp| sp.kind == SingularKind::Saddle)
        .expect("Hyperbolic saddle z = x^2 - y^2 ∩ z = 0 must isolate SingularKind::Saddle");
    assert!(saddle_sp.point.length() < 1e-9);
    assert_eq!(saddle_sp.branch_tangents.len(), 2);
    for &vt in &saddle_sp.branch_tangents {
        // Asymptotic branches of x^2 - y^2 = 0 are |x| == |y|, z == 0!
        assert!(
            (vt.x.abs() - vt.y.abs()).abs() < 1e-6 && vt.z.abs() < 1e-6,
            "Unexpected saddle asymptotic tangent {vt:?}"
        );
    }
    assert!(
        res_sad.curves.len() >= 2,
        "Saddle crossing must trace both branches, got {}",
        res_sad.curves.len()
    );

    // 3. Parabolic Tangent Curve: two parallel cylinders externally tangent along x = 1, y = 0
    let c1 = Cylinder::new(DVec3::new(0.0, 0.0, 0.0), 1.0, 3.0).unwrap();
    let c2 = Cylinder::new(DVec3::new(2.0, 0.0, 0.0), 1.0, 3.0).unwrap();
    let res_cyl = intersect_surfaces(&c1, &c2, SsiConfig::default());
    assert!(
        res_cyl.singular_points.iter().any(|sp| {
            sp.kind == SingularKind::TangentCurveOrHigherOrder
                && (sp.point.x - 1.0).abs() < 1e-6
                && sp.point.y.abs() < 1e-6
        }),
        "Externally tangent cylinders must detect TangentCurveOrHigherOrder along x=1,y=0, got {:?}",
        res_cyl.singular_points
    );
}

#[test]
fn pure_rational_nurbs_ssi_and_alias_cross_sections() {
    // Rational NURBS quarter-cylinder (R = 2.0, Z in [0, 4]) intersected with tilted NURBS surface
    let w = std::f64::consts::FRAC_1_SQRT_2;
    let cyl_nurbs = NurbsSurface::new(
        2,
        1,
        vec![0.0, 0.0, 0.0, 1.0, 1.0, 1.0],
        vec![0.0, 0.0, 1.0, 1.0],
        3,
        2,
        &[
            DVec3::new(2.0, 0.0, 0.0),
            DVec3::new(2.0, 0.0, 4.0),
            DVec3::new(2.0, 2.0, 0.0),
            DVec3::new(2.0, 2.0, 4.0),
            DVec3::new(0.0, 2.0, 0.0),
            DVec3::new(0.0, 2.0, 4.0),
        ],
        &[1.0, 1.0, w, w, 1.0, 1.0],
    )
    .unwrap();

    let tilted_nurbs = NurbsSurface::new(
        1,
        1,
        vec![0.0, 0.0, 1.0, 1.0],
        vec![0.0, 0.0, 1.0, 1.0],
        2,
        2,
        &[
            DVec3::new(-1.0, -1.0, 1.5),
            DVec3::new(-1.0, 3.0, 1.5),
            DVec3::new(3.0, -1.0, 2.5),
            DVec3::new(3.0, 3.0, 2.5),
        ],
        &[1.0, 1.0, 1.0, 1.0],
    )
    .unwrap();

    let ssi = intersect_surfaces(&cyl_nurbs, &tilted_nurbs, SsiConfig::default());
    assert_eq!(ssi.curves.len(), 1);
    assert!(ssi.max_residual < 1e-10);
    let fitted = ssi.curves[0].to_nurbs_curve().unwrap();
    for k in 0..=20 {
        let t = k as f64 / 20.0;
        let p = fitted.evaluate(t).point;
        assert!((p.x.hypot(p.y) - 2.0).abs() < 1e-5);
        // Plane equation: z = 1.5 + 0.25 * (x + 1)
        let expected_z = 1.5 + 0.25 * (p.x + 1.0);
        assert!((p.z - expected_z).abs() < 1e-5);
    }

    // Alias Cross Sections: slice the NURBS quarter-cylinder with 3 horizontal Z-planes
    let planes: Vec<Plane> = [1.0, 2.0, 3.0]
        .iter()
        .map(|&z| Plane::from_origin_normal(DVec3::new(0.0, 0.0, z), DVec3::Z).unwrap())
        .collect();
    let sections = section_surfaces_with_planes(&[&cyl_nurbs], &planes, SsiConfig::default());
    assert_eq!(sections.len(), 3);
    for (idx, sec) in sections.iter().enumerate() {
        assert_eq!(sec.plane_index, idx);
        let z_exp = (idx + 1) as f64;
        assert!(sec.max_residual < 1e-10);
        assert!((sec.curve.arc_length(32) - std::f64::consts::PI).abs() < 1e-3);
        let mid = sec.curve.evaluate(0.5).point;
        assert!((mid.z - z_exp).abs() < 1e-6);
        assert!((mid.x.hypot(mid.y) - 2.0).abs() < 1e-5);
    }

    // Keep unused import check clean with Axis3 sanity
    let _ = Axis3::world(DVec3::ZERO);
}
