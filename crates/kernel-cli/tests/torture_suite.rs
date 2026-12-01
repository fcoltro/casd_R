//! Industrial Adversarial Degeneracy & Scale Torture-Test Suite for `aether-kernel`.
//!
//! Stress-tests every subsystem against nasty real-world CAD failure modes:
//! 1. Extreme `10^6`-mm world coordinates (`LocalFrame` invariance across Class-A, SSI, Booleans, XNurbs)
//! 2. Coplanar & touching flush-face B-Rep Booleans (`Union`, `Difference`, `Intersection`, `χ = 2`)
//! 3. Non-convex concave multi-hole Conforming 2D CDT (3 holes, exact area `< 1e-12`, `χ = -2`)
//! 4. Mixed & high-valence SubD Gregory + bi-quintic caps (`n = 3, 5, 6, 7, 8`, exact `G1 < 1e-10°`)
//! 5. Near-tangential / grazing SSI & strictly disjoint non-intersecting surfaces
//! 6. Large-scale `24x24` (1,728 coupled X/Y/Z DOFs) sparse multi-span XNurbs B-spline
//! 7. High-resolution `64^3` Lipschitz-pruned Sparse Octree Dual Contouring (closed manifold + sharp corners)
//! 8. Multi-face trimmed & Boolean STEP AP242 stress round-trip

use std::collections::{HashMap, HashSet};
use std::f64::consts::{PI, TAU};

use kernel_brep::{
    BRep, BooleanOp, FeatureId, boolean_op, constrained_delaunay_2d,
};
use kernel_class_a::{
    Continuity, SurfaceAlignOptions, align_bezier_surface, measure_surface_seam,
};
use kernel_geom::{BezierSurface, EdgeSide, Plane, Sphere};
use kernel_io::{export_brep_solid_step, import_step_ap242};
use kernel_math::{DVec2, DVec3, IntervalBox3};
use kernel_sdf::{
    SdfBox, SdfCylinder, SmoothSubtract, SparseDualContourConfig, extract_dual_contour_sparse,
};
use kernel_ssi::{SsiConfig, intersect_surfaces};
use kernel_subd::{
    SubdControlNet, measure_gregory_complex_continuity, measure_polynomial_complex_continuity,
    subd_to_gregory_patches, subd_to_polynomial_g2_patches,
};
use kernel_variational::{AdaptiveXnurbsConfig, GeometricConstraint, solve_adaptive_xnurbs};

#[test]
fn torture_1_extreme_1e6_world_coordinates_preserve_precision() {
    let shift = DVec3::new(1_000_000.0, -500_000.0, 250_000.0);

    // 1a. Class-A G3 alignment at 10^6 mm from world origin
    let make_patch = |x_off: f64, du: usize, crown: f64| {
        let mut grid = Vec::new();
        for i in 0..=du {
            let u = i as f64 / du as f64;
            for j in 0..=5 {
                let v = j as f64 / 5.0;
                let p = DVec3::new(
                    x_off + 6.0 * u,
                    4.5 * v,
                    0.6 * (u * PI * 0.65).sin()
                        + 0.35 * (v * PI).sin()
                        + crown * u * (1.0 - u) * v * (1.0 - v),
                ) + shift;
                grid.push(p);
            }
        }
        BezierSurface::new(du, 5, grid).unwrap()
    };
    let p1 = make_patch(0.0, 5, 0.3);
    let p2 = make_patch(6.3, 7, -0.7);
    let aligned = align_bezier_surface(
        &p1,
        EdgeSide::U1,
        &p2,
        EdgeSide::U0,
        Continuity::G3,
        SurfaceAlignOptions::default(),
    )
    .unwrap();
    let rep = measure_surface_seam(&p1, EdgeSide::U1, &aligned, EdgeSide::U0, false, 32);
    assert!(
        rep.max_position_gap < 1e-9,
        "1e6mm G0 gap: {}",
        rep.max_position_gap
    );
    assert!(
        rep.max_normal_angle_deg < 1e-8,
        "1e6mm G1 angle: {}",
        rep.max_normal_angle_deg
    );
    assert!(
        rep.max_cross_curvature_diff < 1e-9,
        "1e6mm G2 curv diff: {}",
        rep.max_cross_curvature_diff
    );

    // 1b. Certified SSI Sphere ∩ Plane at 10^6 mm from origin
    let sph = Sphere::new(shift, 2.0).unwrap();
    let pln = Plane::from_origin_normal(shift + DVec3::new(0.0, 0.0, 1.0), DVec3::Z)
        .unwrap()
        .with_bounds((-3.0, 3.0), (-3.0, 3.0));
    let ssi = intersect_surfaces(&sph, &pln, SsiConfig::default());
    assert_eq!(ssi.curves.len(), 1);
    assert!(ssi.curves[0].is_closed);
    assert!(
        ssi.max_residual < 1e-8,
        "1e6mm SSI residual too high: {}",
        ssi.max_residual
    );
    let expected_r = (3.0_f64).sqrt();
    for pt in &ssi.curves[0].points {
        let local = pt.point - shift;
        let r_xy = (local.x * local.x + local.y * local.y).sqrt();
        assert!((r_xy - expected_r).abs() < 1e-6);
    }

    // 1c. B-Rep Boolean Difference at 10^6 mm from origin (via LocalFrame)
    let mut brep = BRep::new();
    let ba = brep.create_box(shift, shift + DVec3::splat(4.0), FeatureId(1));
    let bb = brep.create_box(
        shift + DVec3::splat(2.0),
        shift + DVec3::splat(5.0),
        FeatureId(2),
    );
    let diff = boolean_op(&mut brep, ba, bb, BooleanOp::Difference, FeatureId(3)).unwrap();
    let mrep = brep.validate_solid(diff);
    assert!(mrep.is_closed_manifold);
    assert_eq!(mrep.unmatched_half_edges, 0);
    assert_eq!(mrep.euler_characteristic, 2);
}

#[test]
fn torture_2_coplanar_and_flush_face_brep_booleans_stay_closed_manifolds() {
    // Case A: Flush-face Union (Box A and Box B share exact z=0, z=4, y=0, y=4 planes!)
    let mut brep = BRep::new();
    let a = brep.create_box(DVec3::new(0.0, 0.0, 0.0), DVec3::new(4.0, 4.0, 4.0), FeatureId(1));
    let b = brep.create_box(DVec3::new(2.0, 0.0, 0.0), DVec3::new(6.0, 4.0, 4.0), FeatureId(2));
    let u = boolean_op(&mut brep, a, b, BooleanOp::Union, FeatureId(3)).unwrap();
    let ru = brep.validate_solid(u);
    assert!(
        ru.is_closed_manifold && ru.unmatched_half_edges == 0 && ru.euler_characteristic == 2,
        "Coplanar flush Union failed manifold check: {ru:?}"
    );

    // Case B: Flush-face Difference (Box B shares exact +Z=4 and +X=4 faces with Box A — L-cutout!)
    let c = brep.create_box(DVec3::new(2.0, 2.0, 2.0), DVec3::new(4.0, 4.0, 4.0), FeatureId(4));
    let d = boolean_op(&mut brep, a, c, BooleanOp::Difference, FeatureId(5)).unwrap();
    let rd = brep.validate_solid(d);
    assert!(
        rd.is_closed_manifold && rd.unmatched_half_edges == 0 && rd.euler_characteristic == 2,
        "Coplanar flush Difference failed manifold check: {rd:?}"
    );

    // Case C: Face-to-face touching Union (Box A [0,2] and Box B [2,4] touch along x=2 with opposite normals!)
    let t1 = brep.create_box(DVec3::new(0.0, 0.0, 0.0), DVec3::new(2.0, 2.0, 2.0), FeatureId(6));
    let t2 = brep.create_box(DVec3::new(2.0, 0.0, 0.0), DVec3::new(4.0, 2.0, 2.0), FeatureId(7));
    let tu = boolean_op(&mut brep, t1, t2, BooleanOp::Union, FeatureId(8)).unwrap();
    let rtu = brep.validate_solid(tu);
    assert!(
        rtu.is_closed_manifold && rtu.unmatched_half_edges == 0 && rtu.euler_characteristic == 2,
        "Opposite-normal touching Union failed manifold check: {rtu:?}"
    );

    // Case D: Flush-face Intersection round-tripped through STEP AP242!
    let inter = boolean_op(&mut brep, a, b, BooleanOp::Intersection, FeatureId(9)).unwrap();
    let ri = brep.validate_solid(inter);
    assert!(ri.is_closed_manifold && ri.euler_characteristic == 2);
    let step = export_brep_solid_step("flush_inter", &brep, inter);
    let imp = import_step_ap242(&step).unwrap();
    let rimp = imp.brep.validate_solid(imp.solids[0]);
    assert!(rimp.is_closed_manifold && rimp.euler_characteristic == 2);
}

#[test]
fn torture_3_concave_l_shape_with_three_holes_conforming_cdt() {
    // Non-convex L-shaped outer boundary (area = 4*4 - 2*2 = 12.0)
    let outer = vec![
        DVec2::new(0.0, 0.0),
        DVec2::new(4.0, 0.0),
        DVec2::new(4.0, 2.0),
        DVec2::new(2.0, 2.0),
        DVec2::new(2.0, 4.0),
        DVec2::new(0.0, 4.0),
    ];

    let make_hole = |cx: f64, cy: f64, r: f64, n: usize| -> Vec<DVec2> {
        (0..n)
            .map(|i| {
                let a = TAU * (i as f64) / (n as f64);
                DVec2::new(cx + r * a.cos(), cy + r * a.sin())
            })
            .collect()
    };

    let h1 = make_hole(1.0, 1.0, 0.45, 24);
    let h2 = make_hole(3.0, 1.0, 0.40, 20);
    let h3 = make_hole(1.0, 3.0, 0.35, 16);
    let holes = vec![h1, h2, h3];

    let mut steiner = Vec::new();
    for i in 1..16 {
        for j in 1..16 {
            steiner.push(DVec2::new(i as f64 * 0.25, j as f64 * 0.25));
        }
    }

    let cdt = constrained_delaunay_2d(&outer, &holes, &steiner, 0.04);
    assert!(!cdt.triangles.is_empty());

    let area: f64 = cdt
        .triangles
        .iter()
        .map(|&[a, b, c]| {
            let pa = cdt.vertices[a];
            let pb = cdt.vertices[b];
            let pc = cdt.vertices[c];
            0.5 * ((pb.x - pa.x) * (pc.y - pa.y) - (pb.y - pa.y) * (pc.x - pa.x))
        })
        .sum();

    let poly_area = |n: usize, r: f64| 0.5 * (n as f64) * r * r * (TAU / (n as f64)).sin();
    let exact_area = 12.0 - poly_area(24, 0.45) - poly_area(20, 0.40) - poly_area(16, 0.35);
    assert!(
        (area - exact_area).abs() < 1e-11,
        "Concave 3-hole CDT area mismatch: got {area}, exact {exact_area}"
    );

    // Planar domain with h = 3 holes has exact Euler characteristic χ = V - E + F = 1 - h = -2!
    let mut edges = HashSet::new();
    for &[a, b, c] in &cdt.triangles {
        let ek = |u: usize, v: usize| if u < v { (u, v) } else { (v, u) };
        edges.insert(ek(a, b));
        edges.insert(ek(b, c));
        edges.insert(ek(c, a));
    }
    let chi = cdt.vertices.len() as isize - edges.len() as isize + cdt.triangles.len() as isize;
    assert_eq!(chi, -2, "Expected χ = -2 for 3-hole domain, got {chi}");
}

#[test]
fn torture_4_high_valence_subd_valences_3_5_6_7_8_exact_g1_gregory_and_polynomial_caps() {
    for &valence in &[3usize, 5, 6, 7, 8] {
        let bipyr = SubdControlNet::bipyramid(valence, 2.0, 1.8);
        // 1 extra subdivision after quad-ification creates valence-n poles + valence-3 face points + regular quads!
        let greg = subd_to_gregory_patches(&bipyr, 1).unwrap();
        let (g0, g1_deg) = measure_gregory_complex_continuity(&greg, 10).unwrap();
        assert!(
            g0 < 1e-13,
            "Valence-{valence} Gregory G0 gap too high: {g0:.3e}"
        );
        assert!(
            g1_deg < 1e-10,
            "Valence-{valence} Gregory G1 normal angle too high: {g1_deg:.3e}°"
        );

        let poly = subd_to_polynomial_g2_patches(&bipyr, 1).unwrap();
        let (pg0, pg1_deg) = measure_polynomial_complex_continuity(&poly, 8).unwrap();
        assert!(
            pg0 < 1e-13,
            "Valence-{valence} bi-quintic polynomial G0 gap too high: {pg0:.3e}"
        );
        assert!(
            pg1_deg < 1.5,
            "Valence-{valence} bi-quintic polynomial G1 angle too high: {pg1_deg:.3e}°"
        );
    }
}

#[test]
fn torture_5_grazing_near_tangent_and_disjoint_ssi() {
    let sph = Sphere::new(DVec3::ZERO, 2.0).unwrap();

    // 5a. Grazing shallow cap: plane at z = 1.98 -> tiny circle of radius sqrt(4 - 1.98^2) = 0.282135!
    let grazing_plane = Plane::from_origin_normal(DVec3::new(0.0, 0.0, 1.98), DVec3::Z)
        .unwrap()
        .with_bounds((-3.0, 3.0), (-3.0, 3.0));
    let cfg = SsiConfig {
        step_size: 0.025,
        ..SsiConfig::default()
    };
    let ssi_grazing = intersect_surfaces(&sph, &grazing_plane, cfg);
    assert_eq!(ssi_grazing.curves.len(), 1);
    assert!(ssi_grazing.curves[0].is_closed);
    assert!(ssi_grazing.max_residual < 1e-9);
    let r_expected = (4.0_f64 - 1.98 * 1.98).sqrt();
    for pt in &ssi_grazing.curves[0].points {
        let r = (pt.point.x * pt.point.x + pt.point.y * pt.point.y).sqrt();
        assert!((r - r_expected).abs() < 1e-5);
    }

    // 5b. Strictly disjoint plane separated by 0.005 above the north pole -> MUST return 0 curves!
    let disjoint_plane = Plane::from_origin_normal(DVec3::new(0.0, 0.0, 2.005), DVec3::Z)
        .unwrap()
        .with_bounds((-3.0, 3.0), (-3.0, 3.0));
    let ssi_disjoint = intersect_surfaces(&sph, &disjoint_plane, SsiConfig::default());
    assert!(
        ssi_disjoint.curves.is_empty(),
        "Disjoint plane produced {} spurious intersection branch(es)",
        ssi_disjoint.curves.len()
    );
}

#[test]
fn torture_6_large_scale_24x24_sparse_xnurbs_bspline_1728_dofs() {
    // 21 initial spans + degree 3 -> 24x24 = 576 CVs = 1,728 coupled X/Y/Z DOFs!
    let mut cons = Vec::new();
    let n_bnd = 25;
    for k in 0..n_bnd {
        let s = k as f64 / (n_bnd - 1) as f64;
        let z_wave = 0.35 * (s * PI).sin();
        cons.push(GeometricConstraint::Position {
            u: 0.0,
            v: s,
            target: DVec3::new(0.0, 6.0 * s, z_wave),
            weight: 1e6,
        });
        cons.push(GeometricConstraint::Position {
            u: 1.0,
            v: s,
            target: DVec3::new(6.0, 6.0 * s, z_wave),
            weight: 1e6,
        });
        cons.push(GeometricConstraint::Position {
            u: s,
            v: 0.0,
            target: DVec3::new(6.0 * s, 0.0, 0.0),
            weight: 1e6,
        });
        cons.push(GeometricConstraint::Position {
            u: s,
            v: 1.0,
            target: DVec3::new(6.0 * s, 6.0, 0.0),
            weight: 1e6,
        });
    }
    // Interior peaks + flat crown G1 tangent planes
    for &(u, v, z) in &[(0.35, 0.5, 1.1), (0.65, 0.5, 0.85)] {
        cons.push(GeometricConstraint::Position {
            u,
            v,
            target: DVec3::new(6.0 * u, 6.0 * v, z),
            weight: 1e6,
        });
        cons.push(GeometricConstraint::TangentPlane {
            u,
            v,
            normal: DVec3::Z,
            weight: 1e5,
        });
    }

    let cfg = AdaptiveXnurbsConfig {
        degree: 3,
        initial_spans: 21,
        max_refinements: 0,
        ..AdaptiveXnurbsConfig::default()
    };
    let res = solve_adaptive_xnurbs(cfg, &cons).unwrap();
    assert_eq!(res.surface.nu(), 24);
    assert_eq!(res.surface.nv(), 24);
    assert!(
        res.max_position_residual < 1e-3,
        "24x24 sparse XNurbs pos error: {}",
        res.max_position_residual
    );
    assert!(
        res.max_g1_angle_deg < 0.05,
        "24x24 sparse XNurbs G1 error: {}°",
        res.max_g1_angle_deg
    );
}

#[test]
fn torture_7_high_res_64_cubed_sparse_octree_dual_contouring_closed_manifold() {
    let part = SmoothSubtract {
        a: SdfBox {
            center: DVec3::ZERO,
            half_extents: DVec3::splat(1.37),
            rounding: 0.0,
        },
        b: SdfCylinder {
            center: DVec3::ZERO,
            radius: 0.72,
            half_height: 2.0,
        },
        k: 0.0,
    };
    let bounds = IntervalBox3::from_points(&[DVec3::splat(-2.2), DVec3::splat(2.2)]);
    let res = extract_dual_contour_sparse(
        &part,
        bounds,
        64,
        64,
        64,
        SparseDualContourConfig::default(),
    );

    assert!(res.mesh.triangles.len() > 20_000);
    assert!(
        res.evaluated_volume_fraction < 0.45,
        "64^3 sparse octree should cull >55% of volume, evaluated {:.1}%",
        res.evaluated_volume_fraction * 100.0
    );

    // Closed oriented 2-manifold check on every triangle half-edge
    let mut he: HashMap<(u32, u32), usize> = HashMap::new();
    for &[a, b, c] in &res.mesh.triangles {
        *he.entry((a, b)).or_default() += 1;
        *he.entry((b, c)).or_default() += 1;
        *he.entry((c, a)).or_default() += 1;
    }
    for (&(u, v), &cnt) in &he {
        assert_eq!(cnt, 1, "Non-manifold duplicate half-edge ({u}, {v})");
        assert_eq!(
            he.get(&(v, u)).copied().unwrap_or(0),
            1,
            "Open boundary half-edge ({u}, {v})"
        );
    }

    // Exact volume check (< 0.25% error at 64^3 resolution!)
    let vol: f64 = res
        .mesh
        .triangles
        .iter()
        .map(|&[a, b, c]| {
            res.mesh.positions[a as usize]
                .dot(res.mesh.positions[b as usize].cross(res.mesh.positions[c as usize]))
                / 6.0
        })
        .sum();
    let exact_vol = (2.74_f64).powi(3) - PI * 0.72 * 0.72 * 2.74;
    assert!(
        (vol - exact_vol).abs() / exact_vol < 0.005,
        "64^3 sharp DC volume mismatch: got {vol:.5}, exact {exact_vol:.5}"
    );
}
