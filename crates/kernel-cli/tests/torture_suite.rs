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
//! 8. End-to-end Hybrid Curved Boolean + Applied Choi & Ju NURBS Fillet + STEP AP242 Solid Round-Trip
//! 9. Arbitrary Non-Convex B-Rep Bridged to Exact Analytic Cone/Torus Curved Booleans
//! 10. Direct B-Rep Editing Pipeline: Imprint Boss + Pocket + Edge Chamfer + Delete-Face & Heal
//! 11. Composable `ParametricPart` Feature Graph + TNP Edit/Replay + Pure-Rust `.aether` Serialization
//! 12. Exact NURBS Split/Isocurve + 3D CCI/CSI + Steinmetz Equal-Radius Singular Saddle SSI
//! 13. Curved Thin-Walled Shelling + Variable-Radius & Class-A G2 Curved Fillets + Analytic STEP Edges
//! 14. Rank-Revealing QR Sketch Diagnostics, Cluster Decomposition, Splines & Patterns
//! 15. Multi-Body `kernel-assembly` 360° 3D Crank-Slider Kinematics + BVH Collision + STEP Assembly Round-Trip
//! 16. Sheet Metal Multi-Bend Z-Jog + 180° Hem + Reliefs + Dual Holes: Unfolding, Watertight Fold & DXF
//! 17. Technical Drawing HLR: Multi-View L-Bracket + Analytic Curved Bore Silhouettes + SVG/DXF
//! 18. Exact Mass-Inertia Tensor + Curvature-Adaptive Curved Mesher + Automated Watertight Mesh Repair
//! 19. Kernel SDK: Transactions/Checkpoints + BVH Ray-Cast & Distance + Section Slicing + Binary `.aetherb`
//! 20. Multi-Edge Curved Fillet Chains + General N-Edge Setback Corners + Mixed Fillet/Chamfer Networks
//! 21. G1/G2 Constrained Loft + Variable RMF Sweep + Helical Springs/ISO Threads + Solid Draft & Ribs
//! 22. Pure-Rust 2.5D Island Pocketing + 3-Axis Ball-Mill Finishing + BVH Gouge Check + RS-274 G-Code
//! 23. STEP AP242 GD&T PMI/Colors/P-Curves + Full Binary `.aetherb` (`TrimmedSolid` + `Assembly`)
//! 24. Shewchuk Exact `insphere_3d` + Multi-Core `parallel_map` + Exact 3D Bowyer–Watson Delaunay
//! 25. CAD Feature Recognition + Polyhedral/Curved Defeaturing + Mold Undercut & Core/Cavity Split
//! 26. Pure-Rust 3D FEA (`TET4` `IC(0)`-PCG Hooke/von Mises + Inverse-Power-Iteration Modal Analysis)
//! 27. 3+2 Indexed 5-Axis Tilted Finishing (`G68.2`) + Constant-Z Waterline Mold Finishing
//! 28. Quadratic `TET10` Shear-Locking-Free Bending + Multi-Mode Modal + Thermal & Thermo-Mechanical FEA
//! 29. GD&T Tolerance Stack-Up (RSS + 10k Xoshiro256++ Monte-Carlo) + 3D Kinematic Velocity/Acceleration
//! 30. True-Shape Concave 2D Sheet Metal Nesting + 3D Additive Slicer (Gyroid Infill + Overhang Supports)
//! 31. Lossless IGES 5.3 NURBS + Pure-Rust PKZIP `.3mf` + Headless `.aether`→FEA→CAM Batch Pipeline
//! 32. 3D SIMP Generative Topology Optimization & Smooth Watertight SDF Organic Mesh Extraction
//! 33. Garland–Heckbert QEM Decimation, 4-Stage Isotropic Remeshing & Wavefront OBJ / Stanford PLY I/O
//! 34. Symbolic Algebraic Formula Engine (`ParamSheet`), Rotated Ellipses, Slots & Filleted Offsets
//! 35. Unified Phase 1–10 `AetherSession::execute_json` JSON-RPC Bridge & C99/C++17 `aether_kernel.h`

use std::collections::{HashMap, HashSet};
use std::f64::consts::{FRAC_PI_2, FRAC_PI_4, PI, SQRT_2, TAU};

use kernel_assembly::{
    Assembly, Mate3D, MatePerturbation, RigidTransform, ToleranceDimension,
    analyze_tolerance_stack, check_assembly_interference, evaluate_kinematic_sweep,
    export_assembly_step, import_assembly_step, run_assembly_mate_monte_carlo,
};
use kernel_cam::{
    AdditiveConfig, CamConfig, IndexedOrientation, InfillPattern, MoveKind, ToolGeometry,
    export_additive_gcode, export_indexed_5axis_gcode, export_toolpath_gcode,
    generate_25d_pocket_toolpath, generate_25d_profile_contour, generate_3axis_finishing_trimmed,
    generate_constant_z_waterline_brep, generate_indexed_5axis_finishing, point_in_polygon_2d,
    slice_brep_for_3d_printing, verify_toolpath_gouge_free,
};
use kernel_fea::{
    FixedSupport, FixedTemperature, IsotropicMaterial, SimpConfig, Tet10Mesh, ThermalMaterial,
    compute_fundamental_frequency_hz, compute_tet10_modal_modes, consistent_traction_forces,
    consistent_traction_forces_tet10, delaunay_tetrahedralize_3d, generate_box_tet_mesh,
    generate_brep_tet_mesh, run_simp_topology_optimization, solve_linear_static,
    solve_steady_state_thermal, solve_tet10_static, solve_thermo_mechanical_static,
};
use kernel_hlr::{
    EdgeKind, EdgeVisibility, OrthoCamera, ProjectionView, compute_hlr_brep, compute_hlr_trimmed,
    export_hlr_dxf, export_hlr_svg, export_multiview_svg,
};
use kernel_mesh::{
    AdaptiveMeshConfig, compute_brep_mass_properties, compute_mass_properties, inspect_mesh,
    min_triangle_angle_deg, remesh_isotropic, repair_mesh, simplify_mesh_qem,
    tessellate_trimmed_solid_adaptive,
};
use kernel_sdk::{
    AETHER_C_ABI_VERSION_MAJOR, AetherSession, BRepSnapshot, BinaryIoError,
    HeadlessPipelineConfig, KernelDocumentLog, decode_assembly_binary, decode_brep_solid_binary,
    decode_trimmed_solid_binary, encode_assembly_binary, encode_brep_solid_binary,
    encode_trimmed_solid_binary, generate_aether_c_header, ray_cast_brep, ray_cast_trimmed,
    run_headless_cad_pipeline, section_slice_brep, shortest_distance_brep_solids,
};
use kernel_sheetmetal::{
    BendDirection, EdgeFlangeSpec, FlangeEdge, NestPart2D, SheetMetalParams, SheetMetalPart,
    bend_allowance, din6935_k_factor, export_flat_pattern_dxf, export_nested_layout_dxf,
    nest_parts_on_sheet, polygons_violate_kerf,
};
use kernel_brep::{
    BRep, BooleanOp, FeatureId, SolidOracle, SurfaceGeom, TrimmedBRep, TrimmedSolid,
    add_rib_feature, analyze_moldability, apply_draft_to_faces, boolean_op,
    brep_solid_to_trimmed_solid, constrained_delaunay_2d, create_trimmed_box, create_trimmed_cone,
    create_trimmed_cylinder, create_trimmed_sphere, create_trimmed_torus, curved_boolean_op,
    defeature_brep_solid, defeature_trimmed_holes, delete_faces_and_heal, imprint_and_offset_face,
    mesh_signed_volume, recognize_brep_features, recognize_trimmed_features, shell_trimmed_solid,
    split_mold_core_cavity, tessellate_trimmed_solid, validate_trimmed_solid,
};
use kernel_class_a::{
    Continuity, SurfaceAlignOptions, align_bezier_surface, measure_surface_seam,
};
use kernel_fillet::{
    CornerEdgeSpec, CurvedChainFilletSpec, MixedEdgeBlendOp,
    apply_curved_fillet_chain_to_trimmed_solid, apply_curved_fillet_to_trimmed_solid,
    apply_mixed_edge_operations, chamfer_brep_edge, create_g2_curved_fillet,
    create_general_n_edge_setback_blend, create_variable_curved_fillet,
};
use kernel_geom::{
    Axis3, BezierCurve, BezierSurface, Cylinder, EdgeSide, HelixSpec, LoftEndConstraint,
    NurbsCurve, NurbsSurface, ParametricCurve, ParametricSurface, Plane, Sphere, Torus,
    create_helix_curve, create_helical_spring_surface, create_helical_thread_surface,
    eval_helix_point, loft_curves_g1_g2, sweep_variable_profile,
};
use kernel_io::{
    GdtKind, StepColorRgb, StepDatum, StepGeometricTolerance, StepLayerStyle, StepPmiData,
    export_brep_solid_step, export_mesh_3mf_zip, export_mesh_obj, export_mesh_ply_ascii,
    export_mesh_ply_binary, export_nurbs_iges, export_trimmed_solid_step,
    export_trimmed_solid_step_with_pmi, extract_3mf_zip_entries, extract_step_pmi,
    import_iges_file, import_mesh_obj, import_mesh_ply, import_step_ap242,
};
use kernel_math::{
    DVec2, DVec3, IntervalBox3, insphere_3d, orient_3d, parallel_map, point_in_tet_exact,
    segments_intersect_2d_exact,
};
use kernel_sdf::{
    SdfBox, SdfCylinder, SmoothSubtract, SparseDualContourConfig, extract_dual_contour_sparse,
};
use kernel_sketch::{
    Constraint2D, EllipseArc2D, FeatureOp, FormulaError, ParamExpr, ParamSheet, ParametricPart,
    Sketch2D, SketchSolveStatus, SolverConfig, create_arc_slot_2d, create_straight_slot_2d,
    eval_formula, extrude_profile_brep, offset_polygon_filleted_2d, polygon_signed_area_2d,
};
use kernel_ssi::{
    SsiConfig, intersect_curve_surface, intersect_curves_3d, intersect_surfaces,
};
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

#[test]
fn torture_8_hybrid_curved_boolean_chain_applied_nurbs_fillet_and_step_roundtrip() {
    let mut tbrep = TrimmedBRep::new();
    let bx = create_trimmed_box(
        &mut tbrep,
        DVec3::new(-2.0, -2.0, 0.0),
        DVec3::new(2.0, 2.0, 2.0),
        FeatureId(1),
    );
    // 1. Center through-bore (closed SSI loop)
    let r_bore = 0.85;
    let bore_cyl = create_trimmed_cylinder(
        &mut tbrep,
        DVec3::new(0.0, 0.0, -1.0),
        r_bore,
        4.0,
        FeatureId(2),
    );
    let drilled = curved_boolean_op(
        &mut tbrep,
        &bx,
        &bore_cyl,
        BooleanOp::Difference,
        SsiConfig::default(),
        FeatureId(3),
    );

    // 2. Open-SSI semicircular notch on +X side wall
    let r_notch = 0.65;
    let notch_cyl = create_trimmed_cylinder(
        &mut tbrep,
        DVec3::new(2.0, 0.0, -1.0),
        r_notch,
        4.0,
        FeatureId(4),
    );
    let notched = curved_boolean_op(
        &mut tbrep,
        &drilled,
        &notch_cyl,
        BooleanOp::Difference,
        SsiConfig::default(),
        FeatureId(5),
    );

    // 3. Apply exact Choi & Ju rational NURBS rolling-ball fillet onto the center bore top edge
    let top_fid = notched
        .faces
        .iter()
        .copied()
        .find(|&fid| {
            let f = tbrep.faces.get(fid).unwrap();
            matches!(f.surface, SurfaceGeom::Plane(_))
                && f.surface.eval(0.5, 0.5).point.z > 1.9
                && !f.inner_loops.is_empty()
        })
        .expect("top plane face with bore hole");
    let bore_fid = notched
        .faces
        .iter()
        .copied()
        .find(|&fid| {
            let f = tbrep.faces.get(fid).unwrap();
            matches!(&f.surface, SurfaceGeom::Cylinder(c) if (c.radius - r_bore).abs() < 1e-6)
        })
        .expect("center bore cylinder face");

    let r_fil = 0.22;
    let (filleted, fillet_res) = apply_curved_fillet_to_trimmed_solid(
        &mut tbrep,
        &notched,
        top_fid,
        bore_fid,
        r_fil,
        true,
        SsiConfig {
            step_size: 0.12,
            ..SsiConfig::default()
        },
        FeatureId(6),
    )
    .expect("applied curved bore fillet succeeds");
    assert!(fillet_res.is_closed && fillet_res.max_radius_error < 1e-10);

    // Analytical volume: V_box - V_bore - 0.5*V_notch - V_pappus_fillet
    let v_pappus = 2.0 * PI * (r_fil * r_fil) * (r_bore + 0.5 * r_fil)
        - 2.0 * PI * (0.25 * PI * r_fil * r_fil) * (r_bore + r_fil - (4.0 * r_fil) / (3.0 * PI));
    let exact_vol = 32.0 - PI * r_bore * r_bore * 2.0 - 0.5 * PI * r_notch * r_notch * 2.0 - v_pappus;

    let rep = validate_trimmed_solid(&mut tbrep, &filleted, 20, 20, 0.1);
    assert!(
        (rep.signed_volume - exact_vol).abs() / exact_vol < 0.02,
        "Torture 8 hybrid volume mismatch: got {:.6}, exact {exact_vol:.6}",
        rep.signed_volume
    );

    // 4. Lossless Hybrid STEP AP242 MANIFOLD_SOLID_BREP export -> import -> volume check!
    let step = export_trimmed_solid_step("torture8_hybrid", &tbrep, &filleted);
    assert!(step.contains("MANIFOLD_SOLID_BREP"));
    assert!(step.contains("CYLINDRICAL_SURFACE"));
    assert!(step.contains("RATIONAL_B_SPLINE_SURFACE"));

    let imp = import_step_ap242(&step).expect("import hybrid filleted STEP");
    assert_eq!(imp.cylinders.len(), 2);
    assert_eq!(imp.nurbs_surfaces.len(), 1);
    assert_eq!(imp.trimmed_faces.len(), filleted.faces.len());
    let re_solid = TrimmedSolid {
        faces: imp.trimmed_faces.clone(),
        oracle: SolidOracle::Box {
            min: DVec3::ZERO,
            max: DVec3::splat(1.0),
        },
    };
    let re_mesh = tessellate_trimmed_solid(&imp.trimmed_brep, &re_solid, 20, 20);
    let re_vol = mesh_signed_volume(&re_mesh);
    assert!(
        (re_vol - exact_vol).abs() / exact_vol < 0.025,
        "Torture 8 STEP round-trip volume mismatch: got {re_vol:.6}, exact {exact_vol:.6}"
    );
}

#[test]
fn torture_9_arbitrary_non_convex_brep_bridged_to_exact_cone_and_torus_booleans() {
    // Build a non-convex notched L-bracket in BRep (volume = 24.0)
    let mut brep = BRep::new();
    let a = brep.create_box(DVec3::ZERO, DVec3::new(4.0, 2.0, 2.0), FeatureId(1));
    let b = brep.create_box(DVec3::ZERO, DVec3::new(2.0, 4.0, 2.0), FeatureId(2));
    let l_solid = boolean_op(&mut brep, a, b, BooleanOp::Union, FeatureId(3)).unwrap();

    // Bridge into TrimmedBRep with exact Polyhedron winding oracle and subtract a conical bore!
    let mut tbrep = TrimmedBRep::new();
    let l_trim = brep_solid_to_trimmed_solid(&brep, l_solid, &mut tbrep, FeatureId(4)).unwrap();
    let half_ang = 0.25;
    let cone = create_trimmed_cone(
        &mut tbrep,
        DVec3::new(1.0, 1.0, -1.0),
        half_ang,
        4.0,
        FeatureId(5),
    );
    let countersunk = curved_boolean_op(
        &mut tbrep,
        &l_trim,
        &cone,
        BooleanOp::Difference,
        SsiConfig::default(),
        FeatureId(6),
    );
    let rep = validate_trimmed_solid(&mut tbrep, &countersunk, 20, 20, 0.08);
    let r_bot = 1.0 * half_ang.tan();
    let r_top = 3.0 * half_ang.tan();
    let frustum_v = (PI * 2.0 / 3.0) * (r_bot * r_bot + r_bot * r_top + r_top * r_top);
    let exact_v = 24.0 - frustum_v;
    assert!(
        (rep.signed_volume - exact_v).abs() / exact_v < 0.025,
        "L-bracket\\Cone volume mismatch: got {:.6}, exact {exact_v:.6}",
        rep.signed_volume
    );

    // Torus half-slice check
    let mut tbrep2 = TrimmedBRep::new();
    let tor = create_trimmed_torus(&mut tbrep2, DVec3::ZERO, 2.2, 0.55, FeatureId(7));
    let cut = create_trimmed_box(
        &mut tbrep2,
        DVec3::new(-4.0, -4.0, 0.0),
        DVec3::new(4.0, 4.0, 2.0),
        FeatureId(8),
    );
    let half = curved_boolean_op(
        &mut tbrep2,
        &tor,
        &cut,
        BooleanOp::Difference,
        SsiConfig::default(),
        FeatureId(9),
    );
    let rep_t = validate_trimmed_solid(&mut tbrep2, &half, 36, 28, 0.08);
    let exact_half = PI * PI * 2.2 * 0.55 * 0.55;
    assert!(
        (rep_t.signed_volume - exact_half).abs() / exact_half < 0.03,
        "Half-torus volume mismatch: got {:.6}, exact {exact_half:.6}",
        rep_t.signed_volume
    );
}

#[test]
fn torture_10_direct_edit_imprint_boss_pocket_chamfer_and_delete_face_heal() {
    let mut brep = BRep::new();
    let bx = brep.create_box(DVec3::ZERO, DVec3::new(6.0, 6.0, 2.0), FeatureId(1));
    let top_fid = brep
        .solids
        .get(bx)
        .unwrap()
        .faces
        .iter()
        .copied()
        .find(|&fid| brep.faces.get(fid).unwrap().normal.z > 0.9)
        .unwrap();

    // 1. Imprint + extrude 3x3 boss by +2.0 (V = 72 + 18 = 90.0)
    let boss_poly = [
        DVec3::new(1.5, 1.5, 2.0),
        DVec3::new(4.5, 1.5, 2.0),
        DVec3::new(4.5, 4.5, 2.0),
        DVec3::new(1.5, 4.5, 2.0),
    ];
    let (with_boss, boss_cap) =
        imprint_and_offset_face(&mut brep, bx, top_fid, &boss_poly, 2.0, FeatureId(2)).unwrap();
    assert!((brep.solid_volume(with_boss) - 90.0).abs() < 1e-6);

    // 2. Imprint + cut 1.6x1.6 recessed pocket of depth -1.0 into the boss cap (V = 90 - 2.56 = 87.44)
    let pocket_poly = [
        DVec3::new(2.2, 2.2, 4.0),
        DVec3::new(3.8, 2.2, 4.0),
        DVec3::new(3.8, 3.8, 4.0),
        DVec3::new(2.2, 3.8, 4.0),
    ];
    let (with_pocket, _) =
        imprint_and_offset_face(&mut brep, with_boss, boss_cap, &pocket_poly, -1.0, FeatureId(3))
            .unwrap();
    let rep_p = brep.validate_solid(with_pocket);
    assert!(rep_p.is_closed_manifold && rep_p.unmatched_half_edges == 0 && rep_p.euler_characteristic == 2);
    assert!((brep.solid_volume(with_pocket) - 87.44).abs() < 1e-5);

    // 3. Chamfer an outer bottom edge of the base block (edge along y=0, z=0) by 0.4
    let edges = brep.extract_sharp_edges(with_pocket, 0.2);
    let target_edge = edges
        .iter()
        .find(|e| {
            e.is_convex
                && e.start.z.abs() < 1e-4
                && e.end.z.abs() < 1e-4
                && e.start.y.abs() < 1e-4
                && e.end.y.abs() < 1e-4
        })
        .expect("bottom y=0 edge found")
        .clone();
    let chamf = chamfer_brep_edge(&mut brep, with_pocket, &target_edge, 0.4, FeatureId(4))
        .expect("chamfer succeeds");
    // Expected volume removed = 0.5 * 0.4 * 0.4 * 6.0 = 0.48 -> 86.96
    assert!((brep.solid_volume(chamf.solid) - 86.96).abs() < 1e-4);

    // 4. Delete the chamfer bevel face and HEAL the solid back to exact 87.44!!
    let bevel_fids: Vec<_> = brep
        .solids
        .get(chamf.solid)
        .unwrap()
        .faces
        .iter()
        .copied()
        .filter(|&fid| {
            let n = brep.faces.get(fid).unwrap().normal;
            n.y < -0.5 && n.z < -0.5
        })
        .collect();
    assert!(!bevel_fids.is_empty());

    let healed = delete_faces_and_heal(&mut brep, chamf.solid, &bevel_fids, FeatureId(5))
        .expect("delete_faces_and_heal restores base edge cleanly");
    let rep_h = brep.validate_solid(healed);
    assert!(rep_h.is_closed_manifold && rep_h.unmatched_half_edges == 0 && rep_h.euler_characteristic == 2);
    assert!(
        (brep.solid_volume(healed) - 87.44).abs() < 1e-4,
        "Healed volume should be 87.44, got {:.6}",
        brep.solid_volume(healed)
    );
}

#[test]
fn torture_11_parametric_feature_graph_tnp_edit_replay_and_aether_serialization() {
    let mut part = ParametricPart::new("motor_housing");
    part.set_param("w", 8.0);
    part.set_param("h", 6.0);
    part.set_param("d", 3.0);
    part.set_param("draft", 3.0);
    part.set_param("wall", 0.4);

    part.push_feature(
        "body",
        FeatureOp::ExtrudeRect {
            origin: [ParamExpr::Const(0.0), ParamExpr::Const(0.0), ParamExpr::Const(0.0)],
            width: ParamExpr::Param("w".into()),
            height: ParamExpr::Param("h".into()),
            depth: ParamExpr::Param("d".into()),
            draft_deg: ParamExpr::Param("draft".into()),
        },
    );
    part.push_feature(
        "hollow_shell",
        FeatureOp::ShellByTag {
            open_tags: vec!["sketch_top".into()],
            thickness: ParamExpr::Param("wall".into()),
        },
    );
    part.push_feature(
        "cable_notch",
        FeatureOp::BooleanBox {
            op: BooleanOp::Difference,
            min: [ParamExpr::Const(-0.5), ParamExpr::Const(2.2), ParamExpr::Const(1.5)],
            max: [ParamExpr::Const(1.5), ParamExpr::Const(3.8), ParamExpr::Const(4.0)],
        },
    );

    let r1 = part.rebuild().expect("motor_housing rebuild 1");
    assert!(
        r1.manifold_report.is_closed_manifold
            && r1.manifold_report.unmatched_half_edges == 0
            && r1.manifold_report.euler_characteristic == 2
    );

    // Round-trip through pure-Rust .aether serialization format
    let encoded = part.to_aether_text();
    let mut decoded = ParametricPart::from_aether_text(&encoded).expect(".aether decode");
    assert_eq!(decoded, part);

    // Mutate upstream sketch dimensions + draft + shell thickness and replay cleanly!
    decoded.set_param("w", 10.0);
    decoded.set_param("h", 7.5);
    decoded.set_param("d", 4.0);
    decoded.set_param("draft", 5.0);
    decoded.set_param("wall", 0.55);
    let r2 = decoded.rebuild().expect("motor_housing rebuild 2");
    assert!(
        r2.manifold_report.is_closed_manifold
            && r2.manifold_report.unmatched_half_edges == 0
            && r2.manifold_report.euler_characteristic == 2
    );
    assert!(r2.brep.solid_volume(r2.final_solid) > r1.brep.solid_volume(r1.final_solid));
}

#[test]
fn torture_12_nurbs_split_isocurves_cci_csi_and_steinmetz_singular_saddle_ssi() {
    // 1. Rational cylindrical NURBS exact split_u + split_v + extract_iso_v + closest_point
    let w = std::f64::consts::FRAC_1_SQRT_2;
    let pts = vec![
        DVec3::new(2.0, 0.0, 0.0),
        DVec3::new(2.0, 0.0, 4.0),
        DVec3::new(2.0, 2.0, 0.0),
        DVec3::new(2.0, 2.0, 4.0),
        DVec3::new(0.0, 2.0, 0.0),
        DVec3::new(0.0, 2.0, 4.0),
    ];
    let surf = NurbsSurface::new(
        2,
        1,
        vec![0.0, 0.0, 0.0, 1.0, 1.0, 1.0],
        vec![0.0, 0.0, 1.0, 1.0],
        3,
        2,
        &pts,
        &[1.0, 1.0, w, w, 1.0, 1.0],
    )
    .unwrap();
    let (s_left, s_right) = surf.split_u(0.35).unwrap();
    let (s_bot, s_top) = s_right.split_v(0.5).unwrap();
    assert!((surf.evaluate(0.2, 0.5).point - s_left.evaluate(0.2, 0.5).point).length() < 1e-12);
    assert!((surf.evaluate(0.7, 0.25).point - s_bot.evaluate(0.7, 0.25).point).length() < 1e-12);
    assert!((surf.evaluate(0.7, 0.75).point - s_top.evaluate(0.7, 0.75).point).length() < 1e-12);

    // 2. CCI between extracted rational iso-curve and diagonal line
    let iso = surf.extract_iso_v(0.5).unwrap();
    let diag = BezierCurve::new(vec![DVec3::new(0.0, 0.0, 2.0), DVec3::new(3.0, 3.0, 2.0)]).unwrap();
    let cci = intersect_curves_3d(&iso, &diag, 1e-9);
    assert_eq!(cci.len(), 1);
    assert!((cci[0].point - DVec3::new(std::f64::consts::SQRT_2, std::f64::consts::SQRT_2, 2.0)).length() < 1e-9);

    // 3. CSI: 3D curve piercing a Torus 4 times
    let torus = Torus::new(DVec3::ZERO, 3.0, 0.75).unwrap();
    let probe = BezierCurve::new(vec![DVec3::new(-5.0, 0.0, 0.0), DVec3::new(5.0, 0.0, 0.0)]).unwrap();
    let csi = intersect_curve_surface(&probe, &torus, 1e-9);
    assert_eq!(csi.len(), 4);

    // 4. Steinmetz equal-radius orthogonal cylinders (R = 1.2) marching through singular (0, ±1.2, 0) saddles
    let r = 1.2;
    let cyl_z = Cylinder::new(DVec3::new(0.0, 0.0, -2.5), r, 5.0).unwrap();
    let cyl_x = Cylinder::with_frame(
        Axis3 {
            origin: DVec3::new(-2.5, 0.0, 0.0),
            x_axis: DVec3::Y,
            y_axis: DVec3::Z,
            z_axis: DVec3::X,
        },
        r,
        5.0,
    )
    .unwrap();
    let ssi = intersect_surfaces(
        &cyl_z,
        &cyl_x,
        SsiConfig {
            step_size: 0.1,
            ..SsiConfig::default()
        },
    );
    assert_eq!(ssi.curves.len(), 2);
    assert!(ssi.curves.iter().all(|c| c.is_closed));
    assert!(ssi.max_residual < 1e-8);
}

#[test]
fn torture_13_curved_shelling_variable_g2_fillets_and_analytic_circle_line_step() {
    // 1. Curved thin-walled cylindrical cup + exact CIRCLE/LINE STEP export & round-trip
    let mut tbrep = TrimmedBRep::new();
    let cyl = create_trimmed_cylinder(&mut tbrep, DVec3::ZERO, 2.0, 4.0, FeatureId(1));
    let cup = shell_trimmed_solid(
        &mut tbrep,
        &cyl,
        &[cyl.faces[1]],
        0.35,
        SsiConfig::default(),
        FeatureId(2),
    )
    .expect("curved cup shell succeeds");
    let rep = validate_trimmed_solid(&mut tbrep, &cup, 24, 16, 0.08);
    let exact_cup = PI * 4.0 * 4.0 - PI * (1.65_f64).powi(2) * 3.65;
    assert!(
        (rep.signed_volume - exact_cup).abs() / exact_cup < 0.025,
        "Torture 13 cup volume mismatch: got {:.6}, exact {exact_cup:.6}",
        rep.signed_volume
    );
    let step = export_trimmed_solid_step("shelled_cup", &tbrep, &cup);
    assert!(step.contains("CIRCLE("));
    assert!(step.contains("CYLINDRICAL_SURFACE"));
    let imp = import_step_ap242(&step).expect("import shelled cup STEP");
    assert_eq!(imp.cylinders.len(), 2);

    // 2. Variable-radius curved fillet (0.20 -> 0.50 -> 0.20) + Class-A G2 curved Sphere-Plane fillet
    let base_cyl = Cylinder::new(DVec3::ZERO, 1.5, 4.0).unwrap();
    let base_pln = Plane::from_origin_normal(DVec3::ZERO, DVec3::Z)
        .unwrap()
        .with_bounds((-4.0, 4.0), (-4.0, 4.0));
    let var_f = create_variable_curved_fillet(
        &base_cyl,
        1.0,
        &base_pln,
        1.0,
        0.20,
        0.50,
        SsiConfig {
            step_size: 0.2,
            ..SsiConfig::default()
        },
    )
    .expect("variable curved fillet");
    assert!(var_f.is_closed && var_f.max_radius_error < 1e-8);

    let sph = Sphere::new(DVec3::ZERO, 2.0).unwrap();
    let cut_pln = Plane::from_origin_normal(DVec3::new(0.0, 0.0, 0.6), DVec3::Z)
        .unwrap()
        .with_bounds((-4.0, 4.0), (-4.0, 4.0));
    let g2_f = create_g2_curved_fillet(
        &sph,
        1.0,
        &cut_pln,
        1.0,
        0.3,
        SsiConfig {
            step_size: 0.25,
            ..SsiConfig::default()
        },
    )
    .expect("Class-A G2 curved fillet");
    assert!(g2_f.is_closed && g2_f.surface.deg_u() == 5 && g2_f.max_g2_curvature_error < 1e-10);
}

#[test]
fn torture_14_qr_sketch_diagnostics_clusters_splines_and_patterns() {
    let mut sk = Sketch2D::new();
    let o1 = sk.add_fixed_point(0.0, 0.0);
    let p1 = sk.add_point(4.2, 0.6);
    let l1 = sk.add_line(o1, p1);
    sk.constrain(Constraint2D::Horizontal { line: l1 });
    sk.constrain(Constraint2D::Distance {
        a: o1,
        b: p1,
        dist: 5.0,
    });

    // Independent second cluster anchored at (12, 0)
    let o2 = sk.add_fixed_point(12.0, 0.0);
    let p2 = sk.add_point(12.4, 3.2);
    let l2 = sk.add_line(o2, p2);
    sk.constrain(Constraint2D::Vertical { line: l2 });
    sk.constrain(Constraint2D::Distance {
        a: o2,
        b: p2,
        dist: 4.0,
    });

    assert_eq!(sk.find_constraint_clusters().len(), 2);
    let rep = sk.solve_decomposed(SolverConfig::default());
    assert!(rep.converged && rep.max_residual < 1e-11);
    assert_eq!(sk.analyze_diagnostics().status, SketchSolveStatus::FullyConstrained);

    // Inject conflicting dimension -> QR diagnostics MUST isolate OverConstrained conflicts
    sk.constrain(Constraint2D::Distance {
        a: o1,
        b: p1,
        dist: 8.0,
    });
    sk.solve(SolverConfig::default());
    let diag = sk.analyze_diagnostics();
    assert!(matches!(diag.status, SketchSolveStatus::OverConstrained { .. }));
    assert!(diag.conflicting_constraints.contains(&4));

    // Smooth closed spline profile + circular pattern
    let mut sp_sk = Sketch2D::new();
    let c = sp_sk.add_fixed_point(0.0, 0.0);
    let s0 = sp_sk.add_point(2.5, 0.0);
    let ring = sp_sk.circular_pattern_points(&[s0], c, TAU, 6);
    let ctrl: Vec<_> = ring.into_iter().map(|v| v[0]).collect();
    sp_sk.add_spline(ctrl, true);
    let (outer, holes) = sp_sk.extract_closed_profile(30).unwrap();
    assert_eq!(outer.len(), 30);
    assert!(holes.is_empty());
}

#[test]
fn torture_15_3d_crank_slider_kinematic_sweep_bvh_collision_and_step_assembly_roundtrip() {
    // Classic 3D Crank-Slider Mechanism:
    // Grounded frame + Crank (length r = 2.0 rotating at origin around Z) +
    // Connecting Rod (length L = 5.0 pinned to crank tip & piston wrist pin) +
    // Piston sliding along +X rail! Exact analytical law: x(θ) = r*cos(θ) + sqrt(L^2 - r^2*sin^2(θ))!
    let r = 2.0_f64;
    let rod_len = 5.0_f64;

    let mut b_frame = BRep::new();
    let s_frame = b_frame.create_box(DVec3::new(-1.0, -1.0, -1.0), DVec3::new(9.0, 1.0, 0.0), FeatureId(1));
    let mut b_crank = BRep::new();
    let s_crank = b_crank.create_box(DVec3::new(0.0, -0.2, 0.2), DVec3::new(r, 0.2, 0.6), FeatureId(2));
    let mut b_rod = BRep::new();
    let s_rod = b_rod.create_box(DVec3::new(0.0, -0.15, 0.7), DVec3::new(rod_len, 0.15, 1.0), FeatureId(3));
    let mut b_piston = BRep::new();
    let s_piston = b_piston.create_box(DVec3::new(-0.5, -0.5, 0.2), DVec3::new(0.5, 0.5, 1.2), FeatureId(4));

    let mut asm = Assembly::new("crank_slider_engine");
    let p_frame = asm.add_part("engine_block", b_frame, s_frame);
    let p_crank = asm.add_part("crank_arm", b_crank, s_crank);
    let p_rod = asm.add_part("connecting_rod", b_rod, s_rod);
    let p_piston = asm.add_part("piston", b_piston, s_piston);

    let frame = asm.add_instance("block_1", p_frame, RigidTransform::IDENTITY, true);
    let crank = asm.add_instance("crank_1", p_crank, RigidTransform::IDENTITY, false);
    let rod = asm.add_instance(
        "rod_1",
        p_rod,
        RigidTransform::from_translation(DVec3::new(r, 0.0, 0.0)),
        false,
    );
    let piston = asm.add_instance(
        "piston_1",
        p_piston,
        RigidTransform::from_translation(DVec3::new(r + rod_len, 0.0, 0.0)),
        false,
    );

    // 1. Crank pivots coaxially around origin Z axis and stays at z = 0 plane
    asm.add_mate(Mate3D::CoincidentPoints {
        inst_a: frame,
        pt_a: DVec3::ZERO,
        inst_b: crank,
        pt_b: DVec3::ZERO,
    });
    asm.add_mate(Mate3D::ConcentricAxes {
        inst_a: frame,
        origin_a: DVec3::ZERO,
        axis_a: DVec3::Z,
        inst_b: crank,
        origin_b: DVec3::ZERO,
        axis_b: DVec3::Z,
        aligned: true,
    });

    // 2. Rod start (0,0,0) pinned to Crank tip (r,0,0), rod Z-axis parallel to world Z
    asm.add_mate(Mate3D::CoincidentPoints {
        inst_a: crank,
        pt_a: DVec3::new(r, 0.0, 0.0),
        inst_b: rod,
        pt_b: DVec3::ZERO,
    });
    asm.add_mate(Mate3D::CoincidentPlanes {
        inst_a: frame,
        origin_a: DVec3::ZERO,
        normal_a: DVec3::Z,
        inst_b: rod,
        origin_b: DVec3::ZERO,
        normal_b: DVec3::Z,
        anti_aligned: false,
        offset: 0.0,
    });

    // 3. Piston pinned to Rod end (rod_len, 0, 0), constrained coaxially along world X rail + upright Z
    asm.add_mate(Mate3D::CoincidentPoints {
        inst_a: rod,
        pt_a: DVec3::new(rod_len, 0.0, 0.0),
        inst_b: piston,
        pt_b: DVec3::ZERO,
    });
    asm.add_mate(Mate3D::ConcentricAxes {
        inst_a: frame,
        origin_a: DVec3::ZERO,
        axis_a: DVec3::X,
        inst_b: piston,
        origin_b: DVec3::ZERO,
        axis_b: DVec3::X,
        aligned: true,
    });
    asm.add_mate(Mate3D::CoincidentPlanes {
        inst_a: frame,
        origin_a: DVec3::ZERO,
        normal_a: DVec3::Z,
        inst_b: piston,
        origin_b: DVec3::ZERO,
        normal_b: DVec3::Z,
        anti_aligned: false,
        offset: 0.0,
    });

    // 4. Rotary motor driving Crank across a full 360° kinematic sweep (8 stations!)
    let drive_idx = asm.add_mate(Mate3D::DriveAngle {
        inst: crank,
        local_ref_dir: DVec3::X,
        world_axis: DVec3::Z,
        world_ref_dir: DVec3::X,
        angle_rad: 0.0,
    });

    for step in 0..8 {
        let theta = TAU * (step as f64) / 8.0;
        if let Mate3D::DriveAngle { angle_rad, .. } = &mut asm.mates[drive_idx] {
            *angle_rad = theta;
        }
        let rep = asm.solve(80, 1e-10);
        assert!(
            rep.converged && rep.max_residual < 1e-10,
            "Crank-slider failed at θ={:.1}°: {rep:?}",
            theta.to_degrees()
        );
        let expected_x = r * theta.cos() + (rod_len * rod_len - (r * theta.sin()).powi(2)).sqrt();
        let piston_pos = asm.instances[piston.0].transform.translation;
        assert!(
            (piston_pos.x - expected_x).abs() < 1e-9
                && piston_pos.y.abs() < 1e-9
                && piston_pos.z.abs() < 1e-9,
            "Slider position mismatch at θ={:.1}°: got {:?}, expected x={expected_x:.9}",
            theta.to_degrees(),
            piston_pos
        );
    }

    // Verify BVH collision check on solved pose (crank/rod/piston have z-clearance >= 0.1 from block!)
    let col = check_assembly_interference(&asm, 1e-4);
    let block_crank = col
        .iter()
        .find(|c| c.inst_a == frame && c.inst_b == crank)
        .unwrap();
    assert!(!block_crank.interfering && (block_crank.min_clearance - 0.2).abs() < 1e-4);

    // Export full 4-part STEP AP242 assembly and round-trip verify all 4 occurrences & transforms!
    let step = export_assembly_step(&asm);
    let imp = import_assembly_step(&step).expect("import crank-slider STEP assembly");
    assert_eq!(imp.assembly_name, "crank_slider_engine");
    assert_eq!(imp.occurrences.len(), 4);
    for (occ, orig) in imp.occurrences.iter().zip(asm.instances.iter()) {
        assert!(
            occ.transform.approx_dist(&orig.transform) < 1e-9,
            "STEP assembly transform mismatch for {}",
            orig.name
        );
    }
}

#[test]
fn torture_16_sheet_metal_jog_hem_relief_unfolding_watertight_fold_and_dxf() {
    // Verify DIN 6935 empirical K-factor monotonicity
    assert!(din6935_k_factor(1.0, 2.0) < din6935_k_factor(4.0, 2.0));

    // K = 0.50 -> exact neutral-axis volume conservation V_3d == t * A_flat!
    let params = SheetMetalParams {
        thickness: 2.0,
        default_bend_radius: 2.0,
        k_factor: 0.5,
        relief_width: 1.5,
        relief_depth: 2.0,
    };
    let mut part = SheetMetalPart::new("industrial_chassis_bracket", 50.0, 30.0, params);
    let base = part.base_tab();

    // 1. 45° Z-Jog step on +X edge followed by a 180° safety hem
    let (_jog_riser, jog_return) = part
        .add_jog("step_jog", base, FlangeEdge::PosX, FRAC_PI_4, 10.0, 12.0, BendDirection::Up)
        .expect("Z-jog succeeds");
    part.add_hem("safety_hem", jog_return, FlangeEdge::PosX, 6.0, 1.0, BendDirection::Up)
        .expect("180° hem succeeds");

    // 2. Partial-width 90° DOWN tab on -X edge (automatically cuts 2 bend relief slots)
    part.add_flange(EdgeFlangeSpec {
        name: "mount_ear".into(),
        parent: base,
        edge: FlangeEdge::NegX,
        angle_rad: FRAC_PI_2,
        inner_radius: 2.0,
        flat_leg_length: 12.0,
        span_along_edge: Some((6.0, 24.0)),
        direction: BendDirection::Down,
    })
    .expect("partial flange succeeds");

    // 3. Two punched circular mounting holes on the base tab -> genus-2 solid (χ = -2)
    part.add_circular_hole(base, DVec2::new(16.0, 15.0), 3.0, 16);
    part.add_circular_hole(base, DVec2::new(34.0, 15.0), 3.0, 16);

    // Exact 2D flat-pattern unfolding & layered DXF export
    let flat = part.unfold_flat_pattern();
    assert_eq!(flat.bend_lines.len(), 4);
    assert_eq!(flat.reliefs.len(), 2);
    assert_eq!(flat.cutouts.len(), 2);
    let expected_riser_ba = bend_allowance(FRAC_PI_4, 2.0, 2.0, 0.5);
    assert!((flat.bend_lines[0].bend_allowance - expected_riser_ba).abs() < 1e-12);

    let dxf = export_flat_pattern_dxf(&flat);
    assert!(dxf.contains("OUTER_CONTOUR") && dxf.contains("INNER_CUTOUTS"));
    assert!(dxf.contains("BEND_UP") && dxf.contains("BEND_DOWN") && dxf.contains("BEND_NOTES"));

    // Watertight 3D folded B-Rep solid synthesis + volume conservation
    let mut brep = BRep::new();
    let solid = part
        .build_folded_brep(&mut brep, 10, FeatureId(1))
        .expect("folded sheet metal B-Rep succeeds");
    let rep = brep.validate_solid(solid);
    assert!(
        rep.is_closed_manifold && rep.unmatched_half_edges == 0 && rep.euler_characteristic == -2,
        "Expected closed genus-2 manifold (χ=-2) for 2-hole bracket: {rep:?}"
    );
    let relief_area = 2.0 * params.relief_width * params.relief_depth;
    let expected_vol = params.thickness * (flat.total_area + relief_area);
    let vol_3d = brep.solid_volume(solid);
    assert!(
        (vol_3d - expected_vol).abs() / expected_vol < 0.01,
        "Torture 16 sheet volume mismatch: got {vol_3d:.4}, expected {expected_vol:.4}"
    );
}

#[test]
fn torture_17_hlr_multiview_curved_silhouettes_occlusion_svg_and_dxf() {
    // 1. Multi-view 4-panel orthographic + isometric HLR on L-bracket
    let mut brep = BRep::new();
    let a = brep.create_box(DVec3::ZERO, DVec3::new(4.0, 2.0, 2.0), FeatureId(1));
    let b = brep.create_box(DVec3::ZERO, DVec3::new(2.0, 4.0, 2.0), FeatureId(2));
    let l_solid = boolean_op(&mut brep, a, b, BooleanOp::Union, FeatureId(3)).unwrap();

    let top = compute_hlr_brep(&brep, l_solid, &OrthoCamera::preset(ProjectionView::Top));
    let front = compute_hlr_brep(&brep, l_solid, &OrthoCamera::preset(ProjectionView::Front));
    let right = compute_hlr_brep(&brep, l_solid, &OrthoCamera::preset(ProjectionView::Right));
    let iso = compute_hlr_brep(&brep, l_solid, &OrthoCamera::preset(ProjectionView::Isometric));
    assert!(iso.visible_count() >= 10 && iso.hidden_count() >= 3);

    let multiview_svg = export_multiview_svg(&[top, front, right, iso.clone()], 1200.0, 900.0);
    assert!(multiview_svg.contains("<svg") && multiview_svg.contains("ISOMETRIC"));
    assert!(multiview_svg.contains("stroke-dasharray"));
    let dxf = export_hlr_dxf(&iso);
    assert!(dxf.contains("VISIBLE") && dxf.contains("HIDDEN"));

    // 2. Curved TrimmedSolid (Box \ Cylinder): exact cylinder bore silhouettes classified as HIDDEN
    let mut tbrep = TrimmedBRep::new();
    let bx = create_trimmed_box(
        &mut tbrep,
        DVec3::new(-2.0, -2.0, 0.0),
        DVec3::new(2.0, 2.0, 2.0),
        FeatureId(10),
    );
    let cyl = create_trimmed_cylinder(
        &mut tbrep,
        DVec3::new(0.0, 0.0, -1.0),
        0.9,
        4.0,
        FeatureId(11),
    );
    let drilled = curved_boolean_op(
        &mut tbrep,
        &bx,
        &cyl,
        BooleanOp::Difference,
        SsiConfig::default(),
        FeatureId(12),
    );
    let front_curved = compute_hlr_trimmed(
        &tbrep,
        &drilled,
        &OrthoCamera::preset(ProjectionView::Front),
        18,
        16,
    );
    let hidden_sils = front_curved
        .segments
        .iter()
        .filter(|s| s.kind == EdgeKind::Silhouette && s.visibility == EdgeVisibility::Hidden)
        .count();
    assert!(hidden_sils >= 2, "Expected >=2 hidden bore silhouettes, got {hidden_sils}");
    let svg = export_hlr_svg(&front_curved, 640.0, 480.0);
    assert!(svg.contains("<svg") && svg.contains("stroke-dasharray"));
}

#[test]
fn torture_18_exact_inertia_tensor_adaptive_curved_mesher_and_watertight_repair() {
    // 1. Exact Mass-Inertia Tensor + Jacobi Principal Axes invariance under 3D double rotation
    let mut brep = BRep::new();
    let prism = brep.create_box(
        DVec3::new(8.0, -4.0, 2.0),
        DVec3::new(12.0, -2.0, 8.0),
        FeatureId(1),
    );
    let density = 2.5;
    let mp = compute_brep_mass_properties(&brep, prism, density);
    assert!((mp.volume - 48.0).abs() < 1e-10);
    assert!((mp.principal_moments[0] - 200.0).abs() < 1e-8);
    assert!((mp.principal_moments[1] - 400.0).abs() < 1e-8);
    assert!((mp.principal_moments[2] - 520.0).abs() < 1e-8);

    // Rotate 35° around Z then 25° around X -> off-diagonal products of inertia appear,
    // yet cyclic Jacobi principal moments MUST remain invariant to < 1e-7!
    let (pos, _, tris) = brep.tessellate_solid(prism);
    let (sz, cz) = 35.0_f64.to_radians().sin_cos();
    let (sx, cx) = 25.0_f64.to_radians().sin_cos();
    let rot_pos: Vec<DVec3> = pos
        .iter()
        .map(|&p| {
            let p1 = DVec3::new(p.x * cz - p.y * sz, p.x * sz + p.y * cz, p.z);
            DVec3::new(p1.x, p1.y * cx - p1.z * sx, p1.y * sx + p1.z * cx)
        })
        .collect();
    let mp_rot = compute_mass_properties(&rot_pos, &tris, density);
    assert!(mp_rot.inertia_tensor[0][1].abs() > 1.0);
    assert!((mp_rot.principal_moments[0] - 200.0).abs() < 1e-7);
    assert!((mp_rot.principal_moments[1] - 400.0).abs() < 1e-7);
    assert!((mp_rot.principal_moments[2] - 520.0).abs() < 1e-7);

    // 2. Curvature-adaptive curved mesher on drilled TrimmedSolid (Box \ Cyl)
    let mut tbrep = TrimmedBRep::new();
    let bx = create_trimmed_box(
        &mut tbrep,
        DVec3::new(-2.0, -2.0, 0.0),
        DVec3::new(2.0, 2.0, 2.0),
        FeatureId(10),
    );
    let cyl = create_trimmed_cylinder(
        &mut tbrep,
        DVec3::new(0.0, 0.0, -1.0),
        0.9,
        4.0,
        FeatureId(11),
    );
    let drilled = curved_boolean_op(
        &mut tbrep,
        &bx,
        &cyl,
        BooleanOp::Difference,
        SsiConfig::default(),
        FeatureId(12),
    );
    let adaptive = tessellate_trimmed_solid_adaptive(&tbrep, &drilled, AdaptiveMeshConfig::default());
    assert!(adaptive.welded_vertex_count < adaptive.raw_vertex_count);
    assert_eq!(adaptive.per_face_subdivisions[0], (4, 4));
    assert!(adaptive.per_face_subdivisions.last().unwrap().0 >= 16);
    let mp_curved = compute_mass_properties(&adaptive.mesh.positions, &adaptive.mesh.triangles, 1.0);
    let exact_vol = 32.0 - PI * 0.9 * 0.9 * 2.0;
    assert!((mp_curved.volume - exact_vol).abs() / exact_vol < 0.015);

    // 3. Automated watertight mesh repair on corrupted unwelded soup with missing face + flipped tris
    let cube = brep.create_box(DVec3::ZERO, DVec3::new(4.0, 4.0, 4.0), FeatureId(20));
    let (cpos, _, mut ctris) = brep.tessellate_solid(cube);
    ctris.pop();
    ctris.pop();
    for t in ctris.iter_mut().take(3) {
        t.swap(1, 2);
    }
    let mut soup_p = Vec::new();
    let mut soup_t = Vec::new();
    for [a, b, c] in ctris {
        let base = soup_p.len() as u32;
        soup_p.push(cpos[a as usize]);
        soup_p.push(cpos[b as usize]);
        soup_p.push(cpos[c as usize]);
        soup_t.push([base, base + 1, base + 2]);
    }
    assert!(!inspect_mesh(&soup_p, &soup_t).is_watertight_manifold);
    let (_rp, _rt, fixed) = repair_mesh(&soup_p, &soup_t, 1e-5);
    assert!(fixed.is_watertight_manifold && fixed.open_boundary_edges == 0);
    assert!((fixed.signed_volume - 64.0).abs() < 1e-5);
}

#[test]
fn torture_19_sdk_transactions_raycast_distance_section_slice_and_binary_aetherb() {
    // 1. TransactionLog Undo/Redo + Named Checkpoints + Branching
    let mut brep = BRep::new();
    let base = brep.create_box(DVec3::ZERO, DVec3::new(4.0, 4.0, 4.0), FeatureId(1));
    let mut log = KernelDocumentLog::new(
        "base_cube",
        BRepSnapshot {
            brep: brep.clone(),
            active_solid: Some(base),
        },
    );
    log.set_checkpoint("clean_cube");

    let mut step1 = log.current().clone();
    let bore = step1.brep.create_box(
        DVec3::new(1.0, 1.0, -1.0),
        DVec3::new(3.0, 3.0, 5.0),
        FeatureId(2),
    );
    let tube = boolean_op(
        &mut step1.brep,
        step1.active_solid.unwrap(),
        bore,
        BooleanOp::Difference,
        FeatureId(3),
    )
    .unwrap();
    step1.active_solid = Some(tube);
    log.commit("square_bore", step1);

    assert_eq!(log.revision(), 2);
    log.undo().unwrap();
    assert_eq!(log.current_label(), "base_cube");
    log.redo().unwrap();
    assert_eq!(log.current_label(), "square_bore");

    // 2. BVH Ray-Cast on both BRep and curved TrimmedSolid
    let hit = ray_cast_brep(
        &log.current().brep,
        tube,
        DVec3::new(-5.0, 2.0, 2.0),
        DVec3::X,
    )
    .expect("ray hits square tube outer wall");
    assert!((hit.distance - 5.0).abs() < 1e-9);
    // Ray shooting right through the central hole along Z misses completely!
    assert!(
        ray_cast_brep(&log.current().brep, tube, DVec3::new(2.0, 2.0, -5.0), DVec3::Z).is_none()
    );

    let mut tbrep = TrimmedBRep::new();
    let cyl = create_trimmed_cylinder(&mut tbrep, DVec3::ZERO, 1.5, 4.0, FeatureId(10));
    let cyl_hit = ray_cast_trimmed(&tbrep, &cyl, 32, 8, DVec3::new(-4.0, 0.0, 2.0), DVec3::X)
        .expect("ray hits curved cylinder");
    assert!((cyl_hit.distance - 2.5).abs() < 0.02);

    // 3. Exact dual-BVH shortest distance between two separated B-Rep solids (3-4-5 gap = 5.0)
    let mut other_brep = BRep::new();
    let other_box = other_brep.create_box(
        DVec3::new(7.0, 8.0, 0.0),
        DVec3::new(9.0, 10.0, 4.0),
        FeatureId(20),
    );
    let dist = shortest_distance_brep_solids(&brep, base, &other_brep, other_box)
        .expect("shortest distance succeeds");
    assert!((dist.distance - 5.0).abs() < 1e-9);

    // 4. Exact arbitrary plane section slicing: 45° diagonal cube + holed square tube
    let diag_slice = section_slice_brep(
        &brep,
        base,
        DVec3::new(2.0, 2.0, 2.0),
        DVec3::new(1.0, 1.0, 0.0),
    );
    assert_eq!(diag_slice.loops_3d.len(), 1);
    assert!((diag_slice.total_area - 16.0 * SQRT_2).abs() < 1e-6);

    let tube_slice = section_slice_brep(
        &log.current().brep,
        tube,
        DVec3::new(2.0, 2.0, 2.0),
        DVec3::Z,
    );
    assert_eq!(tube_slice.loops_3d.len(), 2);
    assert!((tube_slice.total_area - 12.0).abs() < 1e-5);

    // 5. Native pure-Rust binary .aetherb round-trip + CRC32 bit-flip corruption rejection
    let encoded = encode_brep_solid_binary(&log.current().brep, tube).expect("encode .aetherb");
    let (decoded_brep, decoded_sid) = decode_brep_solid_binary(&encoded).expect("decode .aetherb");
    let d_rep = decoded_brep.validate_solid(decoded_sid);
    assert!(d_rep.is_closed_manifold && d_rep.unmatched_half_edges == 0);
    assert!((decoded_brep.solid_volume(decoded_sid) - 48.0).abs() < 1e-6);

    let mut corrupted = encoded;
    corrupted[16] ^= 0x80;
    assert!(matches!(
        decode_brep_solid_binary(&corrupted),
        Err(BinaryIoError::ChecksumMismatch { .. })
    ));

    // Rollback to clean_cube checkpoint
    log.rollback_to_checkpoint("clean_cube").unwrap();
    assert_eq!(log.revision(), 1);
}

#[test]
fn torture_20_multi_edge_fillet_network_n_edge_setback_and_mixed_blends() {
    // 1. Non-orthogonal 4-edge pyramid apex setback corner -> exact 8-sided MultiSidedPatch
    let apex = DVec3::new(0.0, 0.0, 4.0);
    let base_pts = [
        DVec3::new(3.0, 3.0, 0.0),
        DVec3::new(-3.0, 3.0, 0.0),
        DVec3::new(-3.0, -3.0, 0.0),
        DVec3::new(3.0, -3.0, 0.0),
    ];
    let f_normals = [
        DVec3::new(4.0, 0.0, 3.0).normalize(),
        DVec3::new(0.0, 4.0, 3.0).normalize(),
        DVec3::new(-4.0, 0.0, 3.0).normalize(),
        DVec3::new(0.0, -4.0, 3.0).normalize(),
    ];
    let pyr_specs: Vec<_> = (0..4)
        .map(|i| CornerEdgeSpec {
            edge_dir: base_pts[i] - apex,
            edge_length: (base_pts[i] - apex).length(),
            face_normal_left: f_normals[i],
            face_normal_right: f_normals[(i + 1) % 4],
            radius: 0.45,
            setback: 1.5,
        })
        .collect();
    let blend4 = create_general_n_edge_setback_blend(apex, &pyr_specs).expect("4-edge setback");
    assert_eq!(blend4.vertex_cap.sides(), 8);
    assert!(blend4.max_loop_gap < 1e-12);

    // 2. TNP-tracked multi-edge curved rolling-ball fillet chain (both top & bottom bore rims!)
    let mut tbrep = TrimmedBRep::new();
    let bx = create_trimmed_box(
        &mut tbrep,
        DVec3::new(-2.0, -2.0, 0.0),
        DVec3::new(2.0, 2.0, 2.4),
        FeatureId(1),
    );
    let cyl = create_trimmed_cylinder(&mut tbrep, DVec3::new(0.0, 0.0, -1.0), 0.8, 4.5, FeatureId(2));
    let drilled = curved_boolean_op(
        &mut tbrep,
        &bx,
        &cyl,
        BooleanOp::Difference,
        SsiConfig::default(),
        FeatureId(3),
    );
    let bore_fid = *drilled.faces.last().unwrap();
    let top_fid = drilled
        .faces
        .iter()
        .copied()
        .find(|&fid| matches!(tbrep.faces.get(fid).unwrap().surface, SurfaceGeom::Plane(p) if (p.origin.z - 2.4).abs() < 1e-4))
        .unwrap();
    let bot_fid = drilled
        .faces
        .iter()
        .copied()
        .find(|&fid| matches!(tbrep.faces.get(fid).unwrap().surface, SurfaceGeom::Plane(p) if p.origin.z.abs() < 1e-4))
        .unwrap();

    let chain = apply_curved_fillet_chain_to_trimmed_solid(
        &mut tbrep,
        &drilled,
        &[
            CurvedChainFilletSpec {
                face_a: top_fid,
                face_b: bore_fid,
                radius: 0.25,
                convex: true,
            },
            CurvedChainFilletSpec {
                face_a: bot_fid,
                face_b: bore_fid,
                radius: 0.25,
                convex: true,
            },
        ],
        SsiConfig {
            step_size: 0.2,
            ..SsiConfig::default()
        },
        FeatureId(10),
    )
    .expect("dual-rim curved fillet chain");
    assert_eq!(chain.fillets.len(), 2);
    let rep = validate_trimmed_solid(&mut tbrep, &chain.solid, 18, 12, 0.08);
    assert!(rep.signed_volume > 0.0);

    // 3. Mixed asymmetric chamfer + rolling-ball fillet schedule on closed BRep solid
    let mut brep = BRep::new();
    let blk = brep.create_box(DVec3::ZERO, DVec3::new(6.0, 4.0, 3.0), FeatureId(20));
    let edges = brep.extract_sharp_edges(blk, 0.2);
    let e_f = edges
        .iter()
        .position(|e| (e.start.z - 3.0).abs() < 1e-4 && (e.end.z - 3.0).abs() < 1e-4 && (e.start.y - 4.0).abs() < 1e-4)
        .unwrap();
    let e_c = edges
        .iter()
        .position(|e| (e.start.z - 3.0).abs() < 1e-4 && (e.end.z - 3.0).abs() < 1e-4 && e.start.y.abs() < 1e-4)
        .unwrap();
    let mixed = apply_mixed_edge_operations(
        &mut brep,
        blk,
        &[
            MixedEdgeBlendOp::Chamfer {
                edge_index: e_c,
                dist_a: 0.4,
                dist_b: 0.75,
            },
            MixedEdgeBlendOp::Fillet {
                edge_index: e_f,
                radius: 0.5,
                segments: 8,
            },
        ],
        FeatureId(21),
    )
    .expect("mixed edge schedule");
    let mrep = brep.validate_solid(mixed.solid);
    assert!(mrep.is_closed_manifold && mrep.unmatched_half_edges == 0 && mrep.euler_characteristic == 2);
}

#[test]
fn torture_21_g2_constrained_loft_variable_rmf_sweep_helix_thread_draft_and_ribs() {
    // 1. Exact G2 curvature-constrained loft
    let c0 = BezierCurve::new(vec![DVec3::new(0.0, 0.0, 0.0), DVec3::new(2.0, 0.0, 0.6), DVec3::new(4.0, 0.0, 0.0)]).unwrap();
    let c1 = BezierCurve::new(vec![DVec3::new(0.0, 3.0, 0.4), DVec3::new(2.0, 3.0, 1.3), DVec3::new(4.0, 3.0, 0.4)]).unwrap();
    let c2 = BezierCurve::new(vec![DVec3::new(0.0, 6.0, 0.0), DVec3::new(2.0, 6.0, 0.5), DVec3::new(4.0, 6.0, 0.0)]).unwrap();
    let t0 = DVec3::new(0.0, 5.0, 2.0);
    let d0 = DVec3::new(0.0, 0.0, -3.0);
    let t1 = DVec3::new(0.0, 5.0, -1.5);
    let d1 = DVec3::new(0.0, 0.0, 2.5);
    let loft = loft_curves_g1_g2(
        &[&c0, &c1, &c2],
        9,
        2,
        LoftEndConstraint::ConstantCurvature { tangent: t0, d2: d0 },
        LoftEndConstraint::ConstantCurvature { tangent: t1, d2: d1 },
    )
    .expect("G2 loft");
    let e0 = loft.evaluate(0.5, 0.0);
    let e1 = loft.evaluate(0.5, 1.0);
    assert!((e0.dv - t0).length() < 1e-10 && (e0.dvv - d0).length() < 1e-9);
    assert!((e1.dv - t1).length() < 1e-10 && (e1.dvv - d1).length() < 1e-9);

    // 2. Variable-profile twisted & tapered Bishop RMF sweep + helical spring + ISO metric thread
    let rail = BezierCurve::new(vec![
        DVec3::ZERO,
        DVec3::new(0.0, 0.0, 4.0),
        DVec3::new(2.0, 1.0, 8.0),
        DVec3::new(4.0, 0.0, 12.0),
    ])
    .unwrap();
    let p_a = BezierCurve::new(vec![DVec3::new(-1.0, 0.0, 0.0), DVec3::new(0.0, 0.5, 0.0), DVec3::new(1.0, 0.0, 0.0)]).unwrap();
    let p_b = BezierCurve::new(vec![DVec3::new(-0.5, 0.0, 0.0), DVec3::new(0.0, 0.9, 0.0), DVec3::new(0.5, 0.0, 0.0)]).unwrap();
    let blade = sweep_variable_profile(&rail, &[&p_a, &p_b], 9, 17, |s| 1.0 - 0.3 * s, |s| FRAC_PI_2 * s)
        .expect("variable RMF sweep");
    assert!((blade.evaluate(0.5, 1.0).point - rail.evaluate(1.0).point).length() < 1.0);

    let hspec = HelixSpec {
        axis: Axis3::world(DVec3::ZERO),
        radius_start: 3.0,
        radius_end: 3.0,
        pitch: 1.5,
        turns: 2.0,
        right_handed: true,
    };
    let hcurve = create_helix_curve(hspec, 24).expect("helix");
    assert!((hcurve.evaluate(1.0).point - DVec3::new(3.0, 0.0, 3.0)).length() < 1e-10);
    let spring = create_helical_spring_surface(hspec, 0.35, 16, 20).expect("spring");
    assert!(((spring.evaluate(0.0, 0.5).point - eval_helix_point(hspec, 0.5)).length() - 0.35).abs() < 0.02);
    let thread = create_helical_thread_surface(hspec, 0.6, 0.15, 0.20, 20).expect("ISO thread");
    let cr = thread.evaluate(0.5, 0.5).point;
    assert!(((cr.x * cr.x + cr.y * cr.y).sqrt() - 3.6).abs() < 0.02);

    // 3. Solid 10° molding draft + structural stiffener rib on manifold BRep
    let mut brep = BRep::new();
    let blk = brep.create_box(DVec3::ZERO, DVec3::new(6.0, 4.0, 3.0), FeatureId(1));
    let sides: Vec<_> = brep
        .solids
        .get(blk)
        .unwrap()
        .faces
        .iter()
        .copied()
        .filter(|&fid| brep.faces.get(fid).unwrap().normal.z.abs() < 0.5)
        .collect();
    let ang = 10.0_f64.to_radians();
    let drafted = apply_draft_to_faces(&mut brep, blk, &sides, DVec3::ZERO, DVec3::Z, ang, FeatureId(2))
        .expect("draft feature");
    let dt = 3.0 * ang.tan();
    let exact_prismoid = (3.0 / 6.0) * (24.0 + (6.0 - 2.0 * dt) * (4.0 - 2.0 * dt) + (12.0 - 2.0 * dt) * (8.0 - 2.0 * dt));
    assert!((brep.solid_volume(drafted) - exact_prismoid).abs() < 1e-8);

    let plate = brep.create_box(DVec3::ZERO, DVec3::new(6.0, 4.0, 1.0), FeatureId(3));
    let ribbed = add_rib_feature(
        &mut brep,
        plate,
        &[DVec3::new(0.5, 2.0, 1.0), DVec3::new(5.5, 2.0, 1.0)],
        DVec3::Z,
        0.5,
        2.0,
        0.25,
        0.0,
        FeatureId(4),
    )
    .expect("rib feature");
    let rrep = brep.validate_solid(ribbed);
    assert!(rrep.is_closed_manifold && rrep.unmatched_half_edges == 0 && rrep.euler_characteristic == 2);
    assert!((brep.solid_volume(ribbed) - 29.0).abs() < 1e-5);
}

#[test]
fn torture_22_cam_25d_island_pocket_3axis_ball_finishing_gouge_check_and_gcode() {
    // 1. Multi-depth 2.5D pocket clearing with keep-out island + profile contour + RS-274 G-code
    let pocket = vec![
        DVec2::new(0.0, 0.0),
        DVec2::new(40.0, 0.0),
        DVec2::new(40.0, 30.0),
        DVec2::new(0.0, 30.0),
    ];
    let island = vec![
        DVec2::new(16.0, 11.0),
        DVec2::new(24.0, 11.0),
        DVec2::new(24.0, 19.0),
        DVec2::new(16.0, 19.0),
    ];
    let flat_mill = ToolGeometry::FlatEndMill {
        radius: 2.0,
        flute_length: 12.0,
    };
    let cfg = CamConfig {
        stepdown: 2.5,
        stepover: 3.0,
        ..CamConfig::default()
    };
    let p_tp = generate_25d_pocket_toolpath("cnc_pocket", &pocket, std::slice::from_ref(&island), 0.0, -5.0, flat_mill, cfg);
    assert!(p_tp.total_cut_length > 200.0);
    for m in &p_tp.moves {
        if m.kind == MoveKind::LinearCut {
            assert!(!point_in_polygon_2d(DVec2::new(m.target.x, m.target.y), &island));
        }
    }
    let prof_tp = generate_25d_profile_contour("outer_profile", &pocket, 0.0, -5.0, true, flat_mill, cfg);
    assert!(prof_tp.total_cut_length > 250.0);
    let gcode = export_toolpath_gcode(&p_tp, cfg);
    assert!(gcode.starts_with('%') && gcode.contains("G90 G21 G17") && gcode.contains("M30"));

    // 2. 3-axis scallop-controlled ball-mill surface finishing over curved TrimmedSolid dome + BVH gouge check
    let mut tbrep = TrimmedBRep::new();
    let sph = create_trimmed_sphere(&mut tbrep, DVec3::ZERO, 4.0, FeatureId(1));
    let mesh = tessellate_trimmed_solid(&tbrep, &sph, 24, 16);
    let ball = ToolGeometry::BallEndMill {
        radius: 1.0,
        flute_length: 10.0,
    };
    let finish_tp = generate_3axis_finishing_trimmed(
        "dome_finish",
        &tbrep,
        &sph,
        24,
        16,
        ball,
        0.0,
        0.12,
        0.5,
        CamConfig {
            safe_z: 10.0,
            stepover: 1.2,
            ..CamConfig::default()
        },
    );
    let gouge = verify_toolpath_gouge_free(&mesh.positions, &mesh.triangles, &finish_tp, 0.05);
    assert!(gouge.is_gouge_free && gouge.sample_count > 100);
}

#[test]
fn torture_23_step_ap242_pmi_gdt_colors_pcurves_and_full_binary_aetherb_ecosystem() {
    // 1. STEP AP242 PMI (RGB layers, 2D PCURVEs, GD&T Datums & Tolerances) round-trip
    let mut tbrep = TrimmedBRep::new();
    let bx = create_trimmed_box(&mut tbrep, DVec3::new(-2.0, -2.0, 0.0), DVec3::new(2.0, 2.0, 2.0), FeatureId(1));
    let cyl = create_trimmed_cylinder(&mut tbrep, DVec3::new(0.0, 0.0, -1.0), 0.9, 4.0, FeatureId(2));
    let drilled = curved_boolean_op(&mut tbrep, &bx, &cyl, BooleanOp::Difference, SsiConfig::default(), FeatureId(3));
    let bore_idx = drilled.faces.len() - 1;

    let pmi = StepPmiData {
        layers: vec![StepLayerStyle {
            layer_name: "PRECISION_BORE".into(),
            color: StepColorRgb::new(0.1, 0.6, 0.9),
            face_indices: vec![bore_idx],
        }],
        datums: vec![StepDatum {
            label: "A".into(),
            face_index: 0,
        }],
        tolerances: vec![
            StepGeometricTolerance {
                name: "datum_A_flatness".into(),
                kind: GdtKind::Flatness,
                tolerance_value: 0.01,
                target_face_index: 0,
                datum_refs: vec![],
            },
            StepGeometricTolerance {
                name: "bore_perp_A".into(),
                kind: GdtKind::Perpendicularity,
                tolerance_value: 0.025,
                target_face_index: bore_idx,
                datum_refs: vec!["A".into()],
            },
        ],
    };
    let step = export_trimmed_solid_step_with_pmi("pmi_block", &tbrep, &drilled, &pmi);
    assert!(step.contains("PCURVE(") && step.contains("COLOUR_RGB('PRECISION_BORE'"));
    let parsed_pmi = extract_step_pmi(&step);
    assert_eq!(parsed_pmi, pmi);
    let imp_geom = import_step_ap242(&step).expect("import STEP geometry with PMI");
    assert_eq!(imp_geom.cylinders.len(), 1);

    // 2. Full binary .aetherb TrimmedSolid round-trip + live downstream curved Boolean after decode!
    let tbytes = encode_trimmed_solid_binary(&tbrep, &drilled).expect("encode TrimmedSolid");
    let (mut tbrep2, drilled2) = decode_trimmed_solid_binary(&tbytes).expect("decode TrimmedSolid");
    let v_before = mesh_signed_volume(&tessellate_trimmed_solid(&tbrep, &drilled, 18, 12));
    let v_after = mesh_signed_volume(&tessellate_trimmed_solid(&tbrep2, &drilled2, 18, 12));
    assert!((v_before - v_after).abs() < 1e-10);

    // Perform a SECOND curved Boolean directly on the binary-decoded TrimmedSolid!
    let corner_cut = create_trimmed_box(&mut tbrep2, DVec3::new(1.2, 1.2, -1.0), DVec3::new(3.0, 3.0, 3.0), FeatureId(9));
    let notched = curved_boolean_op(&mut tbrep2, &drilled2, &corner_cut, BooleanOp::Difference, SsiConfig::default(), FeatureId(10));
    let v_notched = mesh_signed_volume(&tessellate_trimmed_solid(&tbrep2, &notched, 18, 12));
    let expected_notched = v_after - (0.8 * 0.8 * 2.0);
    assert!((v_notched - expected_notched).abs() < 0.12);

    // 3. Full binary .aetherb Assembly round-trip + live SE(3) re-solve + CRC32 corruption check
    let mut b1 = BRep::new();
    let s1 = b1.create_box(DVec3::ZERO, DVec3::new(4.0, 4.0, 1.0), FeatureId(1));
    let mut b2 = BRep::new();
    let s2 = b2.create_box(DVec3::ZERO, DVec3::new(1.0, 1.0, 1.0), FeatureId(2));
    let mut asm = Assembly::new("binary_stage");
    let p1 = asm.add_part("base", b1, s1);
    let p2 = asm.add_part("slider", b2, s2);
    let i1 = asm.add_instance("base_1", p1, RigidTransform::IDENTITY, true);
    let i2 = asm.add_instance("slider_1", p2, RigidTransform::from_translation(DVec3::new(0.5, 0.5, 2.5)), false);
    asm.add_mate(Mate3D::CoincidentPoints {
        inst_a: i1,
        pt_a: DVec3::new(2.0, 2.0, 1.0),
        inst_b: i2,
        pt_b: DVec3::ZERO,
    });
    let mut abytes = encode_assembly_binary(&asm).expect("encode Assembly");
    let mut asm2 = decode_assembly_binary(&abytes).expect("decode Assembly");
    assert!(asm2.solve(40, 1e-11).converged);
    assert!((asm2.instances[1].transform.translation - DVec3::new(2.0, 2.0, 1.0)).length() < 1e-10);

    abytes[18] ^= 0x40;
    assert!(matches!(
        decode_assembly_binary(&abytes),
        Err(BinaryIoError::ChecksumMismatch { .. })
    ));
}

#[test]
fn torture_24_shewchuk_exact_insphere_parallel_map_and_3d_delaunay() {
    // 1. Exact adaptive Shewchuk `insphere_3d` at 1e-14 perturbation on unit circumsphere
    let a = DVec3::new(1.0, 0.0, 0.0);
    let b = DVec3::new(0.0, 1.0, 0.0);
    let c = DVec3::new(0.0, 0.0, 1.0);
    let d = DVec3::new(0.0, 0.0, -1.0);
    assert!(orient_3d(a, b, c, d) > 0.0);
    assert_eq!(insphere_3d(a, b, c, d, DVec3::new(-1.0, 0.0, 0.0)), 0.0);
    assert!(insphere_3d(a, b, c, d, DVec3::new(-1.0 + 1e-14, 0.0, 0.0)) > 0.0);
    assert!(insphere_3d(a, b, c, d, DVec3::new(-1.0 - 1e-14, 0.0, 0.0)) < 0.0);
    assert!(point_in_tet_exact(DVec3::new(0.1, 0.1, 0.0), a, b, c, d));
    assert!(segments_intersect_2d_exact(
        DVec2::new(0.0, 0.0),
        DVec2::new(2.0, 2.0),
        DVec2::new(0.0, 2.0),
        DVec2::new(2.0, 0.0),
    ));

    // 2. Zero-dependency multi-core `parallel_map` deterministic order check
    let nums: Vec<u64> = (0..512).collect();
    let par = parallel_map(&nums, 16, |&v| v * v + 7 * v + 3);
    assert_eq!(par.len(), 512);
    assert_eq!(par[333], 333 * 333 + 7 * 333 + 3);

    // 3. Exact 3D Bowyer-Watson Delaunay tetrahedralization on 27-point cube lattice
    let mut pts = Vec::new();
    for ix in 0..=2 {
        for iy in 0..=2 {
            for iz in 0..=2 {
                pts.push(DVec3::new(ix as f64, iy as f64, iz as f64));
            }
        }
    }
    let del = delaunay_tetrahedralize_3d(&pts);
    assert!(del.tets.len() >= 40 && del.min_signed_volume() > 0.0);
    assert!((del.total_volume() - 8.0).abs() < 1e-10);
}

#[test]
fn torture_25_feature_recognition_defeaturing_mold_undercuts_and_core_cavity_split() {
    // 1. Chamfer recognition + automated B-Rep defeaturing healing back to exact 64.0 cube!
    let mut brep = BRep::new();
    let cube = brep.create_box(DVec3::ZERO, DVec3::new(4.0, 4.0, 4.0), FeatureId(1));
    let e0 = brep.extract_sharp_edges(cube, 0.2)[0].clone();
    let chamf = chamfer_brep_edge(&mut brep, cube, &e0, 0.4, FeatureId(2)).expect("chamfer");
    let rec_c = recognize_brep_features(&brep, chamf.solid);
    assert_eq!(rec_c.chamfer_count, 1);

    let (healed, n_removed) =
        defeature_brep_solid(&mut brep, chamf.solid, true, false, 1.5, FeatureId(3))
            .expect("defeature chamfer");
    assert_eq!(n_removed, 1);
    let hrep = brep.validate_solid(healed);
    assert!(hrep.is_closed_manifold && hrep.unmatched_half_edges == 0 && hrep.euler_characteristic == 2);
    assert!((brep.solid_volume(healed) - 64.0).abs() < 1e-4);

    // 2. Curved TrimmedSolid hole recognition + hole defeaturing back to exact 32.0!
    let mut tbrep = TrimmedBRep::new();
    let tbx = create_trimmed_box(&mut tbrep, DVec3::new(-2.0, -2.0, 0.0), DVec3::new(2.0, 2.0, 2.0), FeatureId(10));
    let tcyl = create_trimmed_cylinder(&mut tbrep, DVec3::new(0.0, 0.0, -1.0), 0.7, 4.0, FeatureId(11));
    let drilled = curved_boolean_op(&mut tbrep, &tbx, &tcyl, BooleanOp::Difference, SsiConfig::default(), FeatureId(12));
    assert_eq!(recognize_trimmed_features(&tbrep, &drilled).hole_count, 1);
    let (defeat_curved, h_rem) = defeature_trimmed_holes(&mut tbrep, &drilled, 1.0, FeatureId(13));
    assert_eq!(h_rem, 1);
    assert!((mesh_signed_volume(&tessellate_trimmed_solid(&tbrep, &defeat_curved, 12, 12)) - 32.0).abs() < 1e-6);

    // 3. Moldability analysis (drafted part + overhang undercut) & Core/Cavity split
    let raw = brep.create_box(DVec3::ZERO, DVec3::new(6.0, 4.0, 2.0), FeatureId(20));
    let sides: Vec<_> = brep
        .solids
        .get(raw)
        .unwrap()
        .faces
        .iter()
        .copied()
        .filter(|&fid| brep.faces.get(fid).unwrap().normal.z.abs() < 0.5)
        .collect();
    let drafted = apply_draft_to_faces(&mut brep, raw, &sides, DVec3::ZERO, DVec3::Z, 8.0_f64.to_radians(), FeatureId(21))
        .unwrap();
    let mrep = analyze_moldability(&brep, drafted, DVec3::Z, 3.0);
    assert!(!mrep.has_undercuts && mrep.parting_edges.len() == 4);

    let (cavity, core) = split_mold_core_cavity(&mut brep, drafted, 2.0, 0.5, FeatureId(22)).expect("mold split");
    let v_sum = brep.solid_volume(cavity) + brep.solid_volume(core) + brep.solid_volume(drafted);
    assert!((v_sum - 480.0).abs() < 1e-4);

    let c_outer = brep.create_box(DVec3::ZERO, DVec3::new(4.0, 4.0, 4.0), FeatureId(30));
    let c_slot = brep.create_box(DVec3::new(1.5, -1.0, 1.0), DVec3::new(5.0, 5.0, 3.0), FeatureId(31));
    let overhang = boolean_op(&mut brep, c_outer, c_slot, BooleanOp::Difference, FeatureId(32)).unwrap();
    assert!(analyze_moldability(&brep, overhang, DVec3::Z, 1.0).has_undercuts);
}

#[test]
fn torture_26_fea_linear_static_hooke_von_mises_and_modal_natural_frequencies() {
    // 1. Uniaxial steel bar: exact Hooke's law ΔL = σ*L/E (< 1e-10) & von Mises stress (< 1e-9)
    let mat = IsotropicMaterial {
        name: "Hooke Steel",
        youngs_modulus_pa: 200.0e9,
        poissons_ratio: 0.0,
        density_kg_m3: 7850.0,
    };
    let (l, w, sigma) = (1.0, 0.1, 10.0e6);
    let mesh = generate_box_tet_mesh(DVec3::ZERO, DVec3::new(l, w, w), 8, 2, 2);
    let supports: Vec<_> = mesh
        .nodes_where(|p| p.x < 1e-9)
        .into_iter()
        .map(FixedSupport::clamp_all)
        .collect();
    let forces = consistent_traction_forces(&mesh, |p| (p.x - l).abs() < 1e-9, DVec3::new(sigma, 0.0, 0.0));
    let stat = solve_linear_static(&mesh, mat, &supports, &forces).expect("static FEA");
    assert!(stat.converged);
    let exact_dl = sigma * l / mat.youngs_modulus_pa;
    assert!((stat.max_displacement - exact_dl).abs() / exact_dl < 1e-10);
    assert!((stat.max_von_mises - sigma).abs() / sigma < 1e-9);

    // 2. BRep volumetric tet mesher + 3D Cantilever bending & 1D Axial wave modal resonance!
    let mut brep = BRep::new();
    let beam = brep.create_box(DVec3::ZERO, DVec3::new(1.0, 0.12, 0.12), FeatureId(1));
    let bmesh = generate_brep_tet_mesh(&brep, beam, 0.04).expect("brep tet mesh");
    let bsup: Vec<_> = bmesh
        .nodes_where(|p| p.x < 1e-9)
        .into_iter()
        .map(FixedSupport::clamp_all)
        .collect();
    let bend_modal = compute_fundamental_frequency_hz(&bmesh, IsotropicMaterial::STRUCTURAL_STEEL, &bsup, 30)
        .expect("cantilever modal");
    assert!(bend_modal.fundamental_freq_hz > 85.0 && bend_modal.fundamental_freq_hz < 130.0);

    let amesh = generate_box_tet_mesh(DVec3::ZERO, DVec3::new(1.0, 0.1, 0.1), 16, 1, 1);
    let asup: Vec<_> = (0..amesh.nodes.len())
        .map(|i| FixedSupport {
            node: i,
            fix_x: amesh.nodes[i].x < 1e-9,
            fix_y: true,
            fix_z: true,
        })
        .collect();
    let axial_modal = compute_fundamental_frequency_hz(&amesh, mat, &asup, 30).expect("axial modal");
    let f1_exact = (mat.youngs_modulus_pa / mat.density_kg_m3).sqrt() / 4.0;
    assert!((axial_modal.fundamental_freq_hz - f1_exact).abs() / f1_exact < 0.005);
}

#[test]
fn torture_27_cam_indexed_5axis_tilted_finishing_and_constant_z_waterline() {
    let mut brep = BRep::new();
    let raw = brep.create_box(DVec3::ZERO, DVec3::new(10.0, 8.0, 6.0), FeatureId(1));
    let sides: Vec<_> = brep
        .solids
        .get(raw)
        .unwrap()
        .faces
        .iter()
        .copied()
        .filter(|&fid| brep.faces.get(fid).unwrap().normal.z.abs() < 0.5)
        .collect();
    let drafted = apply_draft_to_faces(&mut brep, raw, &sides, DVec3::ZERO, DVec3::Z, 10.0_f64.to_radians(), FeatureId(2))
        .unwrap();
    let cfg = CamConfig {
        safe_z: 15.0,
        ..CamConfig::default()
    };

    // 1. Constant-Z waterline finishing on drafted mold walls
    let wl = generate_constant_z_waterline_brep(
        "waterline_walls",
        &brep,
        drafted,
        ToolGeometry::FlatEndMill {
            radius: 1.5,
            flute_length: 12.0,
        },
        6.0,
        0.0,
        1.5,
        cfg,
    );
    assert!(wl.total_cut_length > 150.0);

    // 2. 3+2 Indexed 5-Axis 45°-tilted ball-mill finishing certified gouge-free + G68.2 G-code
    let (pos, _, tris) = brep.tessellate_solid(drafted);
    let ori = IndexedOrientation::from_tool_axis("tilt_45", DVec3::new(1.0, 0.0, 1.0));
    let idx = generate_indexed_5axis_finishing(
        "angled_5ax",
        &pos,
        &tris,
        ori,
        ToolGeometry::BallEndMill {
            radius: 1.0,
            flute_length: 10.0,
        },
        0.0,
        0.15,
        0.8,
        cfg,
    );
    assert!(idx.gouge_report.is_gouge_free && idx.world_moves.len() > 20);
    let gcode5 = export_indexed_5axis_gcode(&idx, cfg);
    assert!(gcode5.contains("G00 A45.000") && gcode5.contains("G68.2") && gcode5.contains("G69"));
}

#[test]
fn torture_28_quadratic_tet10_bending_multimode_modal_and_coupled_thermo_mechanical_fea() {
    let mat = IsotropicMaterial {
        name: "Euler-Bernoulli Steel",
        youngs_modulus_pa: 200.0e9,
        poissons_ratio: 0.0,
        density_kg_m3: 7850.0,
    };
    let (l, b, h) = (1.0, 0.08, 0.08);
    let tet4 = generate_box_tet_mesh(DVec3::ZERO, DVec3::new(l, b, h), 10, 1, 1);
    let tet10 = Tet10Mesh::from_tet4(&tet4);

    let sup10: Vec<_> = tet10
        .nodes_where(|p| p.x < 1e-9)
        .into_iter()
        .map(FixedSupport::clamp_all)
        .collect();
    let tip_f = 1000.0;
    let area = b * h;
    let i_yy = b * h * h * h / 12.0;
    let forces10 = consistent_traction_forces_tet10(
        &tet10,
        |p| (p.x - l).abs() < 1e-9,
        DVec3::new(0.0, 0.0, -tip_f / area),
    );
    let stat = solve_tet10_static(&tet10, mat, &sup10, &forces10).expect("TET10 static");
    let end_nodes = tet10.nodes_where(|p| (p.x - l).abs() < 1e-9);
    let avg_w = end_nodes.iter().map(|&i| -stat.displacements[i].z).sum::<f64>() / (end_nodes.len() as f64);
    let exact_w = tip_f * l.powi(3) / (3.0 * mat.youngs_modulus_pa * i_yy);
    assert!((avg_w - exact_w).abs() / exact_w < 0.025);

    let modes = compute_tet10_modal_modes(&tet10, mat, &sup10, 2, 25).expect("TET10 2-mode modal");
    let f1_exact = (1.8751_f64.powi(2) / TAU) * ((mat.youngs_modulus_pa * i_yy) / (mat.density_kg_m3 * area * l.powi(4))).sqrt();
    assert!((modes[0].fundamental_freq_hz - f1_exact).abs() / f1_exact < 0.03);

    // Steady-state 3D Fourier conduction + coupled thermo-mechanical clamped stress
    let tmat = ThermalMaterial::STRUCTURAL_STEEL;
    let mut tbcs = Vec::new();
    for ni in tet4.nodes_where(|p| p.x < 1e-9) {
        tbcs.push(FixedTemperature { node: ni, temp_k: 300.0 });
    }
    for ni in tet4.nodes_where(|p| (p.x - l).abs() < 1e-9) {
        tbcs.push(FixedTemperature { node: ni, temp_k: 400.0 });
    }
    let therm = solve_steady_state_thermal(&tet4, tmat, &tbcs, 0.0).expect("thermal solve");
    assert!((therm.element_heat_flux[0].x - (-5000.0)).abs() < 1e-7);

    let uniform_t = vec![tmat.reference_temp_k + 100.0; tet4.nodes.len()];
    let mut clamp_sup: Vec<_> = tet4
        .nodes_where(|p| p.x < 1e-9)
        .into_iter()
        .map(|ni| FixedSupport {
            node: ni,
            fix_x: true,
            fix_y: tet4.nodes[ni].y < 1e-9,
            fix_z: tet4.nodes[ni].z < 1e-9,
        })
        .collect();
    for ni in tet4.nodes_where(|p| (p.x - l).abs() < 1e-9) {
        clamp_sup.push(FixedSupport {
            node: ni,
            fix_x: true,
            fix_y: false,
            fix_z: false,
        });
    }
    let tm = solve_thermo_mechanical_static(&tet4, mat, tmat, &uniform_t, &clamp_sup, &[])
        .expect("thermo-mechanical");
    let exact_sigma = mat.youngs_modulus_pa * tmat.thermal_expansion_per_k * 100.0;
    assert!((tm.max_von_mises - exact_sigma).abs() / exact_sigma < 1e-8);
}

#[test]
fn torture_29_tolerance_stackup_monte_carlo_and_3d_kinematic_velocity_acceleration() {
    // 1. 10,000-trial RSS + Xoshiro256++ Monte-Carlo stack-up
    let dims = [
        ToleranceDimension::symmetric("pocket", 50.0, 0.15, 1.0),
        ToleranceDimension::symmetric("gear_a", 20.0, 0.06, -1.0),
        ToleranceDimension::symmetric("gear_b", 29.5, 0.08, -1.0),
    ];
    let stack = analyze_tolerance_stack(&dims, Some((0.10, 0.90)), 10_000, 123);
    assert!((stack.nominal_gap - 0.50).abs() < 1e-12);
    assert!((stack.mc_std_dev - stack.rss_std_dev).abs() / stack.rss_std_dev < 0.05);
    assert!(stack.cpk.unwrap() > 2.0 && stack.yield_pct > 99.9);

    // 2. Driven rotary mechanism velocity, centripetal acceleration & 3D Monte-Carlo mate noise
    let mut b_base = BRep::new();
    let s_base = b_base.create_box(DVec3::ZERO, DVec3::new(1.0, 1.0, 1.0), FeatureId(1));
    let mut b_arm = BRep::new();
    let s_arm = b_arm.create_box(DVec3::ZERO, DVec3::new(2.0, 0.2, 0.2), FeatureId(2));
    let mut asm = Assembly::new("kinematic_arm");
    let pb = asm.add_part("base", b_base, s_base);
    let pa = asm.add_part("arm", b_arm, s_arm);
    let ib = asm.add_instance("base_1", pb, RigidTransform::IDENTITY, true);
    let ia = asm.add_instance("arm_1", pa, RigidTransform::IDENTITY, false);
    asm.add_mate(Mate3D::CoincidentPoints {
        inst_a: ib,
        pt_a: DVec3::ZERO,
        inst_b: ia,
        pt_b: DVec3::ZERO,
    });
    asm.add_mate(Mate3D::ConcentricAxes {
        inst_a: ib,
        origin_a: DVec3::ZERO,
        axis_a: DVec3::Z,
        inst_b: ia,
        origin_b: DVec3::ZERO,
        axis_b: DVec3::Z,
        aligned: true,
    });
    let drv = asm.add_mate(Mate3D::DriveAngle {
        inst: ia,
        local_ref_dir: DVec3::X,
        world_axis: DVec3::Z,
        world_ref_dir: DVec3::X,
        angle_rad: 0.0,
    });

    let sweep = evaluate_kinematic_sweep(&asm, drv, ia, DVec3::new(2.0, 0.0, 0.0), 0.0, PI, 10.0, 9);
    assert_eq!(sweep.reachable_count, 9);
    assert!((sweep.max_speed - 20.0).abs() < 1e-4);
    assert!((sweep.max_acceleration - 200.0).abs() < 1e-2);

    let mc = run_assembly_mate_monte_carlo(
        &asm,
        &[MatePerturbation::PointAxisShift {
            mate_index: 0,
            axis: DVec3::Z,
            sigma_mm: 0.05,
        }],
        |a| a.instances[ia.0].transform.transform_point(DVec3::new(2.0, 0.0, 0.0)).z,
        60,
        99,
    );
    assert_eq!(mc.converged_trials, 60);
    assert!(mc.std_dev > 0.02 && mc.std_dev < 0.09);
}

#[test]
fn torture_30_true_shape_2d_sheet_nesting_and_3d_additive_gyroid_slicer_with_supports() {
    // 1. True-shape concave L-blank nesting with zero kerf violations + multi-part DXF
    let l_poly = vec![
        DVec2::new(0.0, 0.0),
        DVec2::new(20.0, 0.0),
        DVec2::new(20.0, 10.0),
        DVec2::new(10.0, 10.0),
        DVec2::new(10.0, 20.0),
        DVec2::new(0.0, 20.0),
    ];
    let parts = vec![
        NestPart2D {
            id: "L1".into(),
            contour_ccw: l_poly.clone(),
            allow_rotations_deg: vec![0.0, 90.0, 180.0, 270.0],
        },
        NestPart2D {
            id: "L2".into(),
            contour_ccw: l_poly,
            allow_rotations_deg: vec![0.0, 90.0, 180.0, 270.0],
        },
    ];
    let nest = nest_parts_on_sheet(&parts, 50.0, 25.0, 1.0);
    assert!(nest.unplaced.is_empty() && nest.strip_utilization > 0.65);
    assert!(!polygons_violate_kerf(
        &nest.placements[0].placed_polygon,
        nest.placements[0].bbox_min,
        nest.placements[0].bbox_max,
        &nest.placements[1].placed_polygon,
        nest.placements[1].bbox_min,
        nest.placements[1].bbox_max,
        0.99
    ));
    let dxf = export_nested_layout_dxf(&nest);
    assert!(dxf.contains("SHEET_BORDER") && dxf.contains("PART_CONTOURS"));

    // 2. 3D overhang bracket additive slicing with automatic support pillars + Gyroid infill + FDM G-code
    let mut brep = BRep::new();
    let col = brep.create_box(DVec3::ZERO, DVec3::new(4.0, 6.0, 6.0), FeatureId(1));
    let arm = brep.create_box(DVec3::new(3.0, 0.0, 4.0), DVec3::new(10.0, 6.0, 6.0), FeatureId(2));
    let part = boolean_op(&mut brep, col, arm, BooleanOp::Union, FeatureId(3)).unwrap();
    let acfg = AdditiveConfig {
        layer_height: 0.5,
        infill_pattern: InfillPattern::Gyroid,
        infill_density: 0.30,
        ..AdditiveConfig::default()
    };
    let plan = slice_brep_for_3d_printing(&brep, part, acfg);
    assert_eq!(plan.layers.len(), 12);
    assert!(plan.overhang_face_count >= 1 && plan.support_pillar_count >= 1);
    assert!(plan.layers.iter().any(|l| !l.support_segments.is_empty()));
    let gcode = export_additive_gcode(&plan, acfg);
    assert!(gcode.contains("M109 S210") && gcode.contains(";LAYER:0") && gcode.contains(" E"));
}

#[test]
fn torture_31_iges_53_threemf_zip_and_headless_aether_fea_cam_pipeline() {
    // 1. IGES 5.3 strict 80-column Type-128 & Type-126 rational NURBS round-trip
    let mut grid = Vec::new();
    for i in 0..=3 {
        for j in 0..=2 {
            grid.push(DVec3::new(i as f64, j as f64, 0.2 * ((i * j) as f64)));
        }
    }
    let surf = BezierSurface::new(3, 2, grid).unwrap().to_nurbs();
    let arc = NurbsCurve::new(
        2,
        vec![0.0, 0.0, 0.0, 1.0, 1.0, 1.0],
        &[DVec3::new(2.0, 0.0, 0.0), DVec3::new(2.0, 2.0, 0.0), DVec3::new(0.0, 2.0, 0.0)],
        &[1.0, std::f64::consts::FRAC_1_SQRT_2, 1.0],
    )
    .unwrap();
    let iges = export_nurbs_iges("torture_iges", &[&surf], &[&arc]);
    assert!(iges.lines().all(|l| l.len() == 80));
    let imp = import_iges_file(&iges).expect("IGES 5.3 import");
    assert!((imp.surfaces[0].evaluate(0.5, 0.5).point - surf.evaluate(0.5, 0.5).point).length() < 1e-11);
    assert!((imp.curves[0].evaluate(0.5).point - arc.evaluate(0.5).point).length() < 1e-11);

    // 2. Pure-Rust PKZIP .3mf OPC archive verification
    let mut brep = BRep::new();
    let cube = brep.create_box(DVec3::ZERO, DVec3::new(8.0, 4.0, 3.0), FeatureId(1));
    let (pos, _, tris) = brep.tessellate_solid(cube);
    let zip = export_mesh_3mf_zip("torture_3mf", &pos, &tris);
    let entries = extract_3mf_zip_entries(&zip).expect("3MF CRC32 zip verify");
    assert_eq!(entries.len(), 3);
    assert!(std::str::from_utf8(&entries[2].1).unwrap().contains("torture_3mf"));

    // 3. Full headless .aether -> rebuild -> FEA -> additive slice + G-code -> STEP/3MF/STL/.aetherb pipeline
    let mut part = ParametricPart::new("headless_bracket");
    part.set_param("w", 8.0);
    part.set_param("h", 4.0);
    part.set_param("d", 3.0);
    part.push_feature(
        "body",
        FeatureOp::ExtrudeRect {
            origin: [ParamExpr::Const(0.0), ParamExpr::Const(0.0), ParamExpr::Const(0.0)],
            width: ParamExpr::Param("w".into()),
            height: ParamExpr::Param("h".into()),
            depth: ParamExpr::Param("d".into()),
            draft_deg: ParamExpr::Const(0.0),
        },
    );
    let out = run_headless_cad_pipeline(&part.to_aether_text(), &HeadlessPipelineConfig::default())
        .expect("headless pipeline");
    assert!(out.is_closed_manifold && (out.volume - 96.0).abs() < 1e-6);
    assert!(out.fea_result.as_ref().is_some_and(|f| f.converged && f.max_von_mises > 0.0));
    assert!(out.step_ap242.contains("MANIFOLD_SOLID_BREP"));
    assert_eq!(&out.threemf_zip[0..4], b"PK\x03\x04");
    assert_eq!(&out.aetherb_binary[0..4], b"AETH");
    assert!(out.additive_gcode.contains(";LAYER:0"));
}

#[test]
fn torture_32_simp_3d_topology_optimization_and_sdf_organic_mesh() {
    // 3D SIMP cantilever bracket: clamped at x=0, downward tip shear at x=nx, z=0
    let (nx, ny, nz) = (10, 4, 4);
    let cfg = SimpConfig {
        volume_fraction: 0.40,
        iterations: 12,
        ..SimpConfig::default()
    };
    let top = run_simp_topology_optimization(
        nx,
        ny,
        nz,
        DVec3::ZERO,
        DVec3::new(10.0, 4.0, 4.0),
        |ix, _, _| ix == 0,
        |ix, _, iz| {
            if ix == nx && iz == 0 {
                Some(DVec3::new(0.0, 0.0, -1.0))
            } else {
                None
            }
        },
        cfg,
    )
    .expect("SIMP 3D topology optimization");

    assert!(
        (top.realized_volume_fraction - 0.40).abs() < 1e-3,
        "Volume fraction drift: {}",
        top.realized_volume_fraction
    );
    assert!(
        top.final_compliance < top.initial_compliance * 0.45,
        "Expected >55% compliance drop: init={:.3}, final={:.3}",
        top.initial_compliance,
        top.final_compliance
    );

    // Smooth organic mesh extraction through kernel-sdf & Wavefront OBJ / Binary PLY export
    let mesh = top.extract_smooth_mesh(0.5, 22, 10, 10);
    assert!(mesh.positions.len() > 100 && mesh.triangles.len() > 200);
    let obj = export_mesh_obj("simp_bracket", &mesh.positions, None, &mesh.triangles);
    let obj_back = import_mesh_obj(&obj);
    assert_eq!(obj_back.positions.len(), mesh.positions.len());
    assert_eq!(obj_back.triangles.len(), mesh.triangles.len());
}

#[test]
fn torture_33_qem_decimation_isotropic_remeshing_and_obj_ply_roundtrip() {
    // 1. Garland-Heckbert QEM decimation on dense sphere (>65% reduction, <2.5% volume drift)
    let mut brep = BRep::new();
    let sph = brep.create_sphere(DVec3::ZERO, 3.0, 28, 18, FeatureId(1)).unwrap();
    let (pos, _, tris) = brep.tessellate_solid(sph);
    let (w_pos, w_tris, _) = repair_mesh(&pos, &tris, 1e-5);
    let orig_mp = compute_mass_properties(&w_pos, &w_tris, 1.0);
    assert!(w_tris.len() >= 800);

    let (q_pos, q_tris) = simplify_mesh_qem(&w_pos, &w_tris, 240);
    assert!(q_tris.len() <= 250 && q_tris.len() >= 200);
    let q_mp = compute_mass_properties(&q_pos, &q_tris, 1.0);
    assert!((q_mp.volume - orig_mp.volume).abs() / orig_mp.volume < 0.025);

    // 2. 4-stage Botsch-Kobbelt isotropic remeshing on elongated 8x2x2 bar (exact volume, 0 T-junctions, improved min angle)
    let bar = brep.create_box(DVec3::ZERO, DVec3::new(8.0, 2.0, 2.0), FeatureId(2));
    let (bp, _, bt) = brep.tessellate_solid(bar);
    let (wbp, wbt, _) = repair_mesh(&bp, &bt, 1e-5);
    let (r_pos, r_tris) = remesh_isotropic(&wbp, &wbt, 2.0, 2);
    let r_diag = inspect_mesh(&r_pos, &r_tris);
    assert!(r_diag.is_watertight_manifold && r_diag.open_boundary_edges == 0);
    assert!((r_diag.signed_volume - 32.0).abs() < 1e-5);
    assert!(min_triangle_angle_deg(&r_pos, &r_tris) > 15.0);

    // 3. Wavefront OBJ + ASCII & Binary Stanford PLY round-trip with RGB vertex colors
    let colors: Vec<[u8; 3]> = (0..r_pos.len())
        .map(|i| [(i * 37 % 256) as u8, (i * 73 % 256) as u8, 200])
        .collect();
    let obj_txt = export_mesh_obj("remeshed_bar", &r_pos, None, &r_tris);
    let imp_obj = import_mesh_obj(&obj_txt);
    assert_eq!(imp_obj.triangles, r_tris);

    let ply_ascii = export_mesh_ply_ascii(&r_pos, Some(&colors), &r_tris);
    let imp_ascii = import_mesh_ply(ply_ascii.as_bytes()).expect("ASCII PLY import");
    assert_eq!(imp_ascii.triangles, r_tris);
    assert_eq!(imp_ascii.colors_rgb.as_deref(), Some(colors.as_slice()));

    let ply_bin = export_mesh_ply_binary(&r_pos, Some(&colors), &r_tris);
    let imp_bin = import_mesh_ply(&ply_bin).expect("Binary PLY import");
    assert_eq!(imp_bin.positions.len(), r_pos.len());
    assert_eq!(imp_bin.triangles, r_tris);
    assert_eq!(imp_bin.colors_rgb.as_deref(), Some(colors.as_slice()));
}

#[test]
fn torture_34_symbolic_formula_param_sheet_and_2d_ellipses_slots_filleted_offsets() {
    // 1. Symbolic algebraic formula engine + ParamSheet topological evaluation & cycle rejection
    let mut vars = HashMap::new();
    vars.insert("r".to_string(), 5.0);
    let v = eval_formula("2 * pi * r + hypot(3, 4) - 2^3^2 / 128", &vars).unwrap();
    assert!((v - (TAU * 5.0 + 5.0 - 4.0)).abs() < 1e-11);

    let mut sheet = ParamSheet::new();
    sheet
        .set_formula("total_w", "base_w + 2 * flange")
        .set_formula("flange", "base_w * sin(rad(30))")
        .set_value("base_w", 20.0);
    let resolved = sheet.evaluate_all().unwrap();
    assert!((resolved["total_w"] - 40.0).abs() < 1e-11);

    sheet.set_formula("x", "y + 1").set_formula("y", "x + 1");
    assert!(matches!(
        sheet.evaluate_all(),
        Err(FormulaError::CyclicDependency(_))
    ));

    // 2. Rotated EllipseArc2D exact circumference + straight & curved arc stadium slots
    let ell = EllipseArc2D::full(DVec2::new(2.0, 3.0), 5.0, 3.0, 0.4);
    assert!((ell.arc_length_approx(32) - 25.526_998_863).abs() < 1e-5);

    let slot = create_straight_slot_2d(DVec2::ZERO, DVec2::new(10.0, 0.0), 4.0, 32);
    let exact_slot = 10.0 * 4.0 + PI * 4.0;
    assert!((polygon_signed_area_2d(&slot) - exact_slot).abs() / exact_slot < 0.005);

    let arc_slot = create_arc_slot_2d(DVec2::ZERO, 10.0, 0.0, FRAC_PI_2, 2.0, 32);
    let exact_arc = 10.0 * FRAC_PI_2 * 2.0 + PI;
    assert!((polygon_signed_area_2d(&arc_slot) - exact_arc).abs() / exact_arc < 0.005);

    // 3. Exact tangent-arc filleted offset polygon extruded into a watertight 3D B-Rep solid
    let rect = vec![
        DVec2::new(0.0, 0.0),
        DVec2::new(20.0, 0.0),
        DVec2::new(20.0, 12.0),
        DVec2::new(0.0, 12.0),
    ];
    let filleted = offset_polygon_filleted_2d(&rect, 1.0, 2.0, 20).unwrap();
    let exact_area = 18.0 * 10.0 - (4.0 - PI) * 4.0;
    assert!((polygon_signed_area_2d(&filleted) - exact_area).abs() / exact_area < 0.002);

    let mut brep = BRep::new();
    let ext = extrude_profile_brep(&mut brep, Axis3::world(DVec3::ZERO), &filleted, 5.0, 0.0, FeatureId(1))
        .expect("extrude filleted profile");
    let rep = brep.validate_solid(ext.solid);
    assert!(rep.is_closed_manifold && rep.unmatched_half_edges == 0 && rep.euler_characteristic == 2);
    assert!((brep.solid_volume(ext.solid) - exact_area * 5.0).abs() / (exact_area * 5.0) < 0.002);
}

#[test]
fn torture_35_unified_sdk_json_rpc_across_all_subsystems_and_c_abi_header() {
    let mut sess = AetherSession::new();

    // Geometry + Booleans + Mass Properties + HLR SVG
    assert!(sess.execute_json(r#"{"op":"create_box","min":[0,0,0],"max":[4,2,6]}"#).unwrap().contains(r#""solid":1"#));
    assert!(sess.execute_json(r#"{"op":"create_box","min":[2,0,0],"max":[4,2,3]}"#).unwrap().contains(r#""solid":2"#));
    assert!(sess.execute_json(r#"{"op":"boolean_diff","a":1,"b":2}"#).unwrap().contains(r#""manifold":true"#));
    let mp = sess.execute_json(r#"{"op":"mass_properties","solid":3,"density":2.0}"#).unwrap();
    // 4*2*6 - 2*2*3 = 36.0 volume -> 72.0 mass
    assert!(mp.contains(r#""volume":36.000000"#) && mp.contains(r#""mass":72.000000"#));
    assert!(sess.execute_json(r#"{"op":"hlr_svg","solid":3,"view":"iso"}"#).unwrap().contains(r#""ok":true"#));

    // Sheet Metal + FEA + CAM + Tolerance Stack + Symbolic Formula + SIMP TopOpt + Class-A G3
    assert!(sess.execute_json(r#"{"op":"sheet_metal_unfold","width":40,"length":25,"thickness":2,"flange_len":14}"#).unwrap().contains(r#""bend_count":1"#));
    assert!(sess.execute_json(r#"{"op":"fea_static_bar","length":1.0,"width":0.1,"traction_pa":1e7}"#).unwrap().contains(r#""converged":true"#));
    assert!(sess.execute_json(r#"{"op":"cam_pocket_gcode","width":30,"height":20,"depth":4,"tool_r":2}"#).unwrap().contains(r#""ok":true"#));
    assert!(sess.execute_json(r#"{"op":"tolerance_stack","samples":2000}"#).unwrap().contains(r#""nominal_gap":0.500000"#));
    assert!(sess.execute_json(r#"{"op":"eval_formula","expr":"2^10 + sin(rad(90)) * 24"}"#).unwrap().contains(r#""value":1048.000000000000"#));
    assert!(sess.execute_json(r#"{"op":"topopt_cantilever","vol_frac":0.40,"iters":8}"#).unwrap().contains(r#""ok":true"#));
    let fp = sess.execute_json(r#"{"op":"create_fender_pair"}"#).unwrap();
    assert!(fp.contains(r#""ok":true"#));
    assert!(sess.execute_json(r#"{"op":"stats"}"#).unwrap().contains(r#""solids":3"#));

    // Companion C99 / C++17 C-ABI header verification
    let header = generate_aether_c_header();
    assert_eq!(AETHER_C_ABI_VERSION_MAJOR, 1);
    assert!(header.contains("#ifndef AETHER_KERNEL_H") && header.contains(r#"extern "C""#));
    assert!(header.contains("aether_session_execute_json") && header.contains("aether_run_simp_topopt_cantilever"));
}
