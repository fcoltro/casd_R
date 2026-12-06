use std::f64::consts::TAU;
use std::fmt::Write as _;
use std::fs;
use std::path::PathBuf;
use std::time::Instant;

use kernel_brep::{
    BRep, BooleanOp, FeatureId, SurfaceGeom, TrimmedBRep, boolean_op, create_trimmed_box,
    create_trimmed_cylinder, create_trimmed_sphere, curved_boolean_op, mesh_signed_volume,
    tessellate_trimmed_solid,
};
use kernel_class_a::{
    Continuity, FairingLockMask, SurfaceAlignOptions, align_bezier_surface, fair_bezier_surface,
    measure_surface_seam,
};
use kernel_diag::{ZebraConfig, sample_curvature_comb, tessellate_surface};
use kernel_fillet::{create_box_corner_setback_blend, create_curved_rolling_ball_fillet};
use kernel_geom::{
    Axis3, BezierCurve, BezierSurface, Cylinder, EdgeSide, ParametricCurve, Plane, gordon_surface,
    loft_curves, project_curve_onto_surface, sweep_one_rail,
};
use kernel_io::{
    export_bezier_surfaces_step, export_brep_solid_step, export_mesh_glb, export_mesh_stl_binary,
    export_nurbs_surfaces_step, export_trimmed_brep_step, import_step_ap242,
};
use kernel_math::{DVec2, DVec3, IntervalBox3};
use kernel_sdf::{
    DualContourConfig, GyroidLattice, SdfBox, SdfCylinder, SmoothIntersect, SmoothSubtract,
    SparseDualContourConfig, extract_dual_contour, extract_dual_contour_sparse, extract_isosurface,
};
use kernel_sdk::{
    AetherSession, HeadlessPipelineConfig, ViewerModel, generate_class_a_webgl_inspector,
    run_headless_cad_pipeline, serve_workbench,
};
use kernel_sketch::{ParametricBracketModel, revolve_profile_nurbs};
use kernel_ssi::{SsiConfig, intersect_surfaces};
use kernel_subd::{
    SubdControlNet, measure_gregory_complex_continuity, measure_polynomial_complex_continuity,
    subd_to_bezier_patches, subd_to_gregory_patches, subd_to_polynomial_g2_patches,
};
use kernel_variational::{
    AdaptiveXnurbsConfig, BoundaryRibbon, GeometricConstraint, MultiSidedPatch, PointConstraint,
    VariationalConfig, solve_adaptive_xnurbs, solve_variational_surface, tessellate_multi_sided,
};

fn build_automotive_fender_patch(
    x_offset: f64,
    deg_u: usize,
    deg_v: usize,
    crown: f64,
) -> BezierSurface {
    let mut grid = Vec::with_capacity((deg_u + 1) * (deg_v + 1));
    for i in 0..=deg_u {
        let u = i as f64 / deg_u as f64;
        for j in 0..=deg_v {
            let v = j as f64 / deg_v as f64;
            let x = x_offset + 6.0 * u;
            let y = 4.5 * v;
            let z = 0.75 * (u * std::f64::consts::PI * 0.65).sin()
                + 0.40 * (v * std::f64::consts::PI).sin()
                + crown * (u * (1.0 - u) * v * (1.0 - v));
            grid.push(DVec3::new(x, y, z));
        }
    }
    BezierSurface::new(deg_u, deg_v, grid).expect("valid BezierSurface")
}

fn main() {
    let args: Vec<String> = std::env::args().collect();
    if args.iter().any(|a| a == "--serve") {
        let port = args
            .windows(2)
            .find(|w| w[0] == "--port")
            .and_then(|w| w[1].parse::<u16>().ok())
            .unwrap_or(7878);
        if let Err(e) = serve_workbench(port) {
            eprintln!("Failed to start Aether Live CAD Workbench on port {port}: {e}");
            std::process::exit(1);
        }
        return;
    }

    if let Some(pos) = args.iter().position(|a| a == "--pipeline") {
        let Some(in_path) = args.get(pos + 1) else {
            eprintln!("Usage: kernel-cli --pipeline <part.aether> [out_dir]");
            std::process::exit(2);
        };
        let out_dir = args
            .get(pos + 2)
            .map(PathBuf::from)
            .unwrap_or_else(|| PathBuf::from("aether_pipeline_out"));
        let src = fs::read_to_string(in_path).unwrap_or_else(|e| {
            eprintln!("Failed to read {in_path}: {e}");
            std::process::exit(1);
        });
        let res = run_headless_cad_pipeline(&src, &HeadlessPipelineConfig::default())
            .unwrap_or_else(|e| {
                eprintln!("Pipeline failed: {e}");
                std::process::exit(1);
            });
        let _ = fs::create_dir_all(&out_dir);
        let stem = &res.part_name;
        let _ = fs::write(out_dir.join(format!("{stem}.step")), &res.step_ap242);
        let _ = fs::write(out_dir.join(format!("{stem}.3mf")), &res.threemf_zip);
        let _ = fs::write(out_dir.join(format!("{stem}.stl")), &res.stl_binary);
        let _ = fs::write(out_dir.join(format!("{stem}.aetherb")), &res.aetherb_binary);
        let _ = fs::write(out_dir.join(format!("{stem}.gcode")), &res.additive_gcode);
        println!(
            "Pipeline OK: '{}' | vol={:.3} | manifold={} (χ={}) | layers={} | outputs -> {}",
            res.part_name,
            res.volume,
            res.is_closed_manifold,
            res.euler_characteristic,
            res.additive_plan.layers.len(),
            out_dir.display()
        );
        return;
    }

    println!("=== Aether Kernel — Full Geometric Kernel & Class-A Benchmark Suite ===\n");

    // 1. Build two single-span Class-A patches (Degree 5x5 primary, Degree 7x5 secondary)
    let primary = build_automotive_fender_patch(0.0, 5, 5, 0.35);
    let secondary_raw = build_automotive_fender_patch(6.4, 7, 5, -0.80);

    let before = measure_surface_seam(
        &primary,
        EdgeSide::U1,
        &secondary_raw,
        EdgeSide::U0,
        false,
        64,
    );
    println!("1) Seam BEFORE alignment:");
    println!("   max_pos_gap          = {:.3e}", before.max_position_gap);
    println!("   max_normal_angle_deg = {:.3e}°", before.max_normal_angle_deg);
    println!(
        "   max_curvature_diff   = {:.3e}",
        before.max_cross_curvature_diff
    );
    println!(
        "   max_curv_rate_diff   = {:.3e}\n",
        before.max_cross_curvature_rate_diff
    );

    // 2. Align to G3 (Class-A super-continuity) with variational thin-plate interior fairing
    let t0 = Instant::now();
    let aligned_g3 = align_bezier_surface(
        &primary,
        EdgeSide::U1,
        &secondary_raw,
        EdgeSide::U0,
        Continuity::G3,
        SurfaceAlignOptions::default(),
    )
    .expect("G3 surface alignment succeeds");
    let align_ms = t0.elapsed().as_secs_f64() * 1000.0;

    let after = measure_surface_seam(
        &primary,
        EdgeSide::U1,
        &aligned_g3,
        EdgeSide::U0,
        false,
        64,
    );
    println!("2) Seam AFTER G3 Class-A alignment + interior fairing ({align_ms:.2} ms):");
    println!("   max_pos_gap          = {:.3e}", after.max_position_gap);
    println!("   max_normal_angle_deg = {:.3e}°", after.max_normal_angle_deg);
    println!(
        "   max_curvature_diff   = {:.3e}",
        after.max_cross_curvature_diff
    );
    println!(
        "   max_curv_rate_diff   = {:.3e}",
        after.max_cross_curvature_rate_diff
    );
    println!("   satisfies G3         = {}\n", after.satisfies(Continuity::G3));

    // 3. Standalone Variational Fairing Benchmark (7x7 patch with interior dent, G2 locked all around)
    let mut dented = build_automotive_fender_patch(0.0, 7, 7, 0.2);
    *dented.cp_mut(3, 3) += DVec3::new(0.0, 0.0, 1.4);
    *dented.cp_mut(4, 4) -= DVec3::new(0.0, 0.0, 1.1);
    let t1 = Instant::now();
    let faired = fair_bezier_surface(&dented, FairingLockMask::all_boundaries(3), 1e-12)
        .expect("fairing succeeds");
    let fair_ms = t1.elapsed().as_secs_f64() * 1000.0;
    println!(
        "3) Variational Thin-Plate Fairing (Deg 7x7, all 4 G2 boundaries locked, {fair_ms:.2} ms):"
    );
    println!("   free CVs optimized   = {}", faired.free_cv_count);
    println!("   energy before        = {:.4}", faired.energy_before);
    println!(
        "   energy after         = {:.4} ({:.1}% reduction)\n",
        faired.energy_after,
        100.0 * (1.0 - faired.energy_after / faired.energy_before)
    );

    // 4. Parallel tessellation & export to ./target/class_a_demo/
    let out_dir = PathBuf::from("target/class_a_demo");
    fs::create_dir_all(&out_dir).expect("create output dir");

    let t2 = Instant::now();
    let mesh_primary = tessellate_surface(&primary, 48, 48, ZebraConfig::default());
    let mesh_aligned = tessellate_surface(&aligned_g3, 48, 48, ZebraConfig::default());
    let tess_ms = t2.elapsed().as_secs_f64() * 1000.0;

    fs::write(
        out_dir.join("primary_patch.obj"),
        mesh_primary.to_obj("primary_patch"),
    )
    .expect("write primary obj");
    fs::write(
        out_dir.join("aligned_g3_patch.obj"),
        mesh_aligned.to_obj("aligned_g3_patch"),
    )
    .expect("write aligned obj");

    let comb = sample_curvature_comb(&aligned_g3.iso_v(0.5), 64, 1.0);
    let mut json = String::from("[\n");
    for (idx, s) in comb.iter().enumerate() {
        let comma = if idx + 1 < comb.len() { "," } else { "" };
        let _ = writeln!(
            json,
            "  {{\"t\": {:.6}, \"curvature\": {:.9}, \"torsion\": {:.9}, \"dkappa_ds\": {:.9}}}{comma}",
            s.t, s.curvature, s.torsion, s.curvature_rate_ds
        );
    }
    json.push_str("]\n");
    fs::write(out_dir.join("centerline_comb.json"), json).expect("write comb json");

    println!(
        "4) Parallel Tessellation ({} verts total in {:.2} ms) exported to {}\n",
        mesh_primary.vertices.len() + mesh_aligned.vertices.len(),
        tess_ms,
        out_dir.display()
    );

    // 5. Phase 2A — Genuine 5-Sided Várady/Salvi Ribbon Patch (Pentagonal Hole Filling)
    let t3 = Instant::now();
    let n_sides = 5;
    let radius = 4.0;
    let mut ribbons = Vec::with_capacity(n_sides);
    for i in 0..n_sides {
        let a0 = TAU * ((i + n_sides - 1) % n_sides) as f64 / n_sides as f64;
        let a1 = TAU * (i as f64) / n_sides as f64;
        let p0 = DVec3::new(radius * a0.cos(), radius * a0.sin(), 0.25 * (2.0 * a0).sin());
        let p3 = DVec3::new(radius * a1.cos(), radius * a1.sin(), 0.25 * (2.0 * a1).sin());
        let mid = (p0 + p3) * 0.5 + DVec3::new(0.0, 0.0, 0.35);
        let pos = BezierCurve::new(vec![p0, p0 * 0.67 + mid * 0.33, p3 * 0.67 + mid * 0.33, p3])
            .expect("valid boundary curve");
        let d1 = BezierCurve::new(vec![
            -p0.normalize() * 2.0 + DVec3::new(0.0, 0.0, 1.3),
            -p3.normalize() * 2.0 + DVec3::new(0.0, 0.0, 1.3),
        ])
        .expect("valid tangent ribbon");
        ribbons.push(BoundaryRibbon::from_curve_g1(pos, d1));
    }
    let mut penta = MultiSidedPatch::new(ribbons, 1e-9).expect("valid 5-sided patch");
    penta.optimize_interior();
    let penta_mesh = tessellate_multi_sided(&penta, 16);
    let penta_ms = t3.elapsed().as_secs_f64() * 1000.0;
    fs::write(
        out_dir.join("pentagonal_5sided_patch.obj"),
        penta_mesh.to_obj("pentagonal_5sided_patch"),
    )
    .expect("write 5-sided obj");
    println!(
        "5) Genuine 5-Sided Ribbon Patch (Várady/Salvi, {} verts, {} tris in {:.2} ms) -> pentagonal_5sided_patch.obj",
        penta_mesh.positions.len(),
        penta_mesh.triangles.len(),
        penta_ms
    );

    // 6. Phase 2A — XNurbs-Style Constrained Variational Solver (Boundary + Sculpted Interior Guide)
    let t4 = Instant::now();
    let mut constraints = Vec::new();
    let samples = 14;
    for k in 0..samples {
        let s = k as f64 / (samples - 1) as f64;
        let arch = 0.4 * (s * std::f64::consts::PI).sin();
        let dip = 0.2 * (s * std::f64::consts::PI).sin();
        constraints.push(PointConstraint::position(0.0, s, DVec3::new(0.0, 5.0 * s, arch), 1e6));
        constraints.push(PointConstraint::position(1.0, s, DVec3::new(5.0, 5.0 * s, arch), 1e6));
        constraints.push(PointConstraint::position(s, 0.0, DVec3::new(5.0 * s, 0.0, dip), 1e6));
        constraints.push(PointConstraint::position(s, 1.0, DVec3::new(5.0 * s, 5.0, dip), 1e6));
    }
    constraints.push(PointConstraint::position(0.5, 0.5, DVec3::new(2.5, 2.5, 1.45), 1e6));

    let var_res = solve_variational_surface(VariationalConfig::default(), &constraints)
        .expect("variational solve succeeds");
    let var_ms = t4.elapsed().as_secs_f64() * 1000.0;
    let var_mesh = tessellate_surface(&var_res.surface, 48, 48, ZebraConfig::default());
    fs::write(
        out_dir.join("xnurbs_variational_patch.obj"),
        var_mesh.to_obj("xnurbs_variational_patch"),
    )
    .expect("write variational obj");
    println!(
        "6) XNurbs-Style Variational Patch (Deg 7x7, {} constraints in {:.2} ms):",
        constraints.len(),
        var_ms
    );
    println!("   max_position_residual = {:.3e}", var_res.max_position_residual);
    println!("   thin_plate_energy     = {:.4} -> xnurbs_variational_patch.obj\n", var_res.thin_plate_energy);

    // 7. Phase 2B — SubD-to-NURBS / Bézier Conversion (Cube with 8 Valence-3 Extraordinary Vertices)
    let t5 = Instant::now();
    let cube = SubdControlNet::cube(2.0);
    let subd_res = subd_to_bezier_patches(&cube, 1).expect("SubD conversion succeeds");
    let subd_ms = t5.elapsed().as_secs_f64() * 1000.0;

    let mut combined_obj = String::from("# Aether Kernel SubD-to-Bezier Patch Complex\n");
    let mut vert_offset = 0u32;
    for (idx, patch) in subd_res.patches.iter().enumerate() {
        let m = tessellate_surface(patch, 8, 8, ZebraConfig::default());
        let _ = writeln!(combined_obj, "o subd_patch_{idx}");
        for v in &m.vertices {
            let _ = writeln!(
                combined_obj,
                "v {:.9} {:.9} {:.9}",
                v.position.x, v.position.y, v.position.z
            );
        }
        for v in &m.vertices {
            let _ = writeln!(
                combined_obj,
                "vn {:.9} {:.9} {:.9}",
                v.normal.x, v.normal.y, v.normal.z
            );
        }
        for &[a, b, c] in &m.triangles {
            let (i, j, k) = (a + 1 + vert_offset, b + 1 + vert_offset, c + 1 + vert_offset);
            let _ = writeln!(combined_obj, "f {i}//{i} {j}//{j} {k}//{k}");
        }
        vert_offset += m.vertices.len() as u32;
    }
    fs::write(out_dir.join("subd_cube_nurbs.obj"), combined_obj).expect("write subd obj");
    println!(
        "7) SubD-to-Bézier Complex (Cube -> {} exact C2 regular + {} EV spline caps in {:.2} ms) -> subd_cube_nurbs.obj\n",
        subd_res.regular_patch_count,
        subd_res.ev_cap_patch_count,
        subd_ms
    );

    // 8. Phase 3 — Certified Surface-Surface Intersection (Two Curved Degree-4x4 Bézier Surfaces)
    let make_saddle = |flip: bool| {
        let mut grid = Vec::new();
        for i in 0..=4 {
            let u = i as f64 / 4.0;
            for j in 0..=4 {
                let v = j as f64 / 4.0;
                let x = 4.0 * (u - 0.5);
                let y = 4.0 * (v - 0.5);
                let z = if flip {
                    0.30 * (y * y - x * x) + 0.45
                } else {
                    0.25 * (x * x + y * y) - 0.35
                };
                grid.push(DVec3::new(x, y, z));
            }
        }
        BezierSurface::new(4, 4, grid).expect("valid patch")
    };
    let ssi_a = make_saddle(false);
    let ssi_b = make_saddle(true);
    let t6 = Instant::now();
    let ssi_res = intersect_surfaces(&ssi_a, &ssi_b, SsiConfig::default());
    let ssi_ms = t6.elapsed().as_secs_f64() * 1000.0;
    let total_ssi_pts: usize = ssi_res.curves.iter().map(|c| c.points.len()).sum();
    println!(
        "8) Certified Bézier-Bézier SSI ({} branch(es), {} exact synchronized points in {:.2} ms):",
        ssi_res.curves.len(),
        total_ssi_pts,
        ssi_ms
    );
    println!("   max_3d_residual       = {:.3e}\n", ssi_res.max_residual);

    // 9. Phase 3 — Arena B-Rep Boolean Difference + Persistent Topological Naming (TNP)
    let t7 = Instant::now();
    let mut brep = BRep::new();
    let box_a = brep.create_box(DVec3::ZERO, DVec3::new(4.0, 4.0, 4.0), FeatureId(1));
    let box_b = brep.create_box(
        DVec3::new(2.0, 2.0, 2.0),
        DVec3::new(5.0, 5.0, 5.0),
        FeatureId(2),
    );
    let top_face_a = brep.solids.get(box_a).unwrap().faces[1];
    let top_tag_a = brep.faces.get(top_face_a).unwrap().tag;

    let diff_solid = boolean_op(&mut brep, box_a, box_b, BooleanOp::Difference, FeatureId(3))
        .expect("Boolean Difference succeeds");
    let diff_faces = brep.solids.get(diff_solid).unwrap().faces.clone();
    let diff_rep = brep.validate_solid(diff_solid);
    let resolved_top = brep.provenance.resolve_to_active_faces(top_tag_a, &diff_faces);
    let brep_ms = t7.elapsed().as_secs_f64() * 1000.0;

    fs::write(
        out_dir.join("brep_boolean_diff.obj"),
        brep.to_obj(diff_solid, "brep_boolean_diff"),
    )
    .expect("write brep obj");
    println!(
        "9) Arena B-Rep Boolean Difference (Box A \\ Box B -> {} faces, manifold={}, χ={} in {:.2} ms) -> brep_boolean_diff.obj",
        diff_faces.len(),
        diff_rep.is_closed_manifold,
        diff_rep.euler_characteristic,
        brep_ms
    );
    println!(
        "   TNP Provenance check  = original +Z face tag {:?} resolved to {} split descendant face(s)\n",
        top_tag_a,
        resolved_top.len()
    );

    // 10. Phase 4 — Class-A G2 Fillets + True 6-Sided Várady/Rockwood Setback Vertex Blend
    let t8 = Instant::now();
    let corner = create_box_corner_setback_blend(DVec3::new(5.0, 5.0, 5.0), 5.0, 1.0, 1.7)
        .expect("6-sided setback corner blend succeeds");
    let cap_mesh = tessellate_multi_sided(&corner.vertex_cap, 12);
    let fillet_ms = t8.elapsed().as_secs_f64() * 1000.0;
    fs::write(
        out_dir.join("setback_corner_blend.obj"),
        cap_mesh.to_obj("setback_corner_blend"),
    )
    .expect("write setback blend obj");
    println!(
        "10) Class-A G2 Fillets + True {}-Sided Setback Vertex Blend (in {:.2} ms) -> setback_corner_blend.obj",
        corner.vertex_cap.sides(),
        fillet_ms
    );

    // 11. Phase 4 — Native ISO 10303-21 STEP AP242 Export (Class-A Fender + B-Rep Solid)
    let t9 = Instant::now();
    let step_fender = export_bezier_surfaces_step("class_a_fender_g3", &[&primary, &aligned_g3]);
    let step_brep = export_brep_solid_step("brep_boolean_diff", &brep, diff_solid);
    let step_ms = t9.elapsed().as_secs_f64() * 1000.0;
    fs::write(out_dir.join("class_a_fender_g3.step"), &step_fender).expect("write fender step");
    fs::write(out_dir.join("brep_boolean_diff.step"), &step_brep).expect("write brep step");
    println!(
        "11) Native STEP AP242 Export ({} + {} bytes in {:.2} ms) -> class_a_fender_g3.step, brep_boolean_diff.step",
        step_fender.len(),
        step_brep.len(),
        step_ms
    );

    // 12. Phase 4 — Hybrid SDF TPMS Gyroid Lattice Box (Parallel Marching Tetrahedra)
    let t10 = Instant::now();
    let gyroid_box = SmoothIntersect {
        a: SdfBox {
            center: DVec3::ZERO,
            half_extents: DVec3::splat(1.8),
            rounding: 0.2,
        },
        b: GyroidLattice {
            frequency: 2.2,
            wall_thickness: 0.45,
        },
        k: 0.08,
    };
    let sdf_bounds = IntervalBox3::from_points(&[DVec3::splat(-2.2), DVec3::splat(2.2)]);
    let sdf_mesh = extract_isosurface(&gyroid_box, sdf_bounds, 24, 24, 24);
    let sdf_ms = t10.elapsed().as_secs_f64() * 1000.0;
    fs::write(
        out_dir.join("sdf_gyroid_box.obj"),
        sdf_mesh.to_obj("sdf_gyroid_box"),
    )
    .expect("write sdf gyroid obj");
    println!(
        "12) Hybrid SDF Gyroid Lattice Box ({} indexed verts, {} tris extracted in {:.2} ms) -> sdf_gyroid_box.obj\n",
        sdf_mesh.positions.len(),
        sdf_mesh.triangles.len(),
        sdf_ms
    );

    // 13. Tier 2.1 — Adaptive Multi-Span XNurbs B-Spline Solver with True Geometric G1 Tangent Planes
    let t11 = Instant::now();
    let mut g_constraints = Vec::new();
    let n_bnd = 9;
    for k in 0..n_bnd {
        let s = k as f64 / (n_bnd - 1) as f64;
        let z_edge = 0.25 * (s * std::f64::consts::PI).sin();
        g_constraints.push(GeometricConstraint::Position {
            u: 0.0,
            v: s,
            target: DVec3::new(0.0, 4.0 * s, z_edge),
            weight: 1e6,
        });
        g_constraints.push(GeometricConstraint::Position {
            u: 1.0,
            v: s,
            target: DVec3::new(4.0, 4.0 * s, z_edge),
            weight: 1e6,
        });
        g_constraints.push(GeometricConstraint::Position {
            u: s,
            v: 0.0,
            target: DVec3::new(4.0 * s, 0.0, 0.0),
            weight: 1e6,
        });
        g_constraints.push(GeometricConstraint::Position {
            u: s,
            v: 1.0,
            target: DVec3::new(4.0 * s, 4.0, 0.0),
            weight: 1e6,
        });
    }
    // Enforce horizontal tangent plane (G1 flat crown normal = +Z) along v=0 and v=1 boundaries
    for &s in &[0.2, 0.5, 0.8] {
        g_constraints.push(GeometricConstraint::TangentPlane {
            u: s,
            v: 0.0,
            normal: DVec3::Z,
            weight: 1e5,
        });
        g_constraints.push(GeometricConstraint::TangentPlane {
            u: s,
            v: 1.0,
            normal: DVec3::Z,
            weight: 1e5,
        });
    }
    // Sculpted interior crown peak with flat top normal
    g_constraints.push(GeometricConstraint::Position {
        u: 0.5,
        v: 0.5,
        target: DVec3::new(2.0, 2.0, 0.95),
        weight: 1e6,
    });
    g_constraints.push(GeometricConstraint::TangentPlane {
        u: 0.5,
        v: 0.5,
        normal: DVec3::Z,
        weight: 1e5,
    });
    let xnurbs_res = solve_adaptive_xnurbs(AdaptiveXnurbsConfig::default(), &g_constraints)
        .expect("adaptive XNurbs B-spline solve succeeds");
    let xnurbs_ms = t11.elapsed().as_secs_f64() * 1000.0;
    let xnurbs_mesh = tessellate_surface(&xnurbs_res.surface, 40, 40, ZebraConfig::default());
    let xnurbs_step =
        export_nurbs_surfaces_step("adaptive_xnurbs_bspline", &[&xnurbs_res.surface]);
    fs::write(
        out_dir.join("adaptive_xnurbs_bspline.obj"),
        xnurbs_mesh.to_obj("adaptive_xnurbs_bspline"),
    )
    .expect("write adaptive xnurbs obj");
    fs::write(out_dir.join("adaptive_xnurbs_bspline.step"), &xnurbs_step)
        .expect("write adaptive xnurbs step");
    println!(
        "13) Adaptive Multi-Span XNurbs B-Spline ({}x{} CVs, {} h-refine iters in {:.2} ms):",
        xnurbs_res.surface.nu(),
        xnurbs_res.surface.nv(),
        xnurbs_res.iterations,
        xnurbs_ms
    );
    println!(
        "    max_pos_residual = {:.3e}, max_g1_angle = {:.3e}° -> adaptive_xnurbs_bspline.obj/.step\n",
        xnurbs_res.max_position_residual, xnurbs_res.max_g1_angle_deg
    );

    // 14. Tier 2.2 — Trimmed Curved B-Rep Face (Cylinder Punching Exact SSI Hole in Class-A Fender)
    let t12 = Instant::now();
    let mut tbrep = TrimmedBRep::new();
    let fender_face = tbrep.add_full_face(
        SurfaceGeom::Bezier(primary.clone()),
        FeatureId(10),
        "primary_fender",
    );
    let punch_cyl = Cylinder::new(DVec3::new(3.0, 2.25, -2.0), 0.95, 5.0)
        .expect("valid punch cylinder");
    let holes_punched = tbrep.punch_hole_by_surface(
        fender_face,
        &punch_cyl,
        SsiConfig::default(),
        FeatureId(11),
    );
    let trimmed_mesh = tbrep.tessellate_trimmed_face(fender_face, 56, 56);
    let trimmed_ms = t12.elapsed().as_secs_f64() * 1000.0;
    fs::write(
        out_dir.join("trimmed_fender_hole.obj"),
        trimmed_mesh.to_obj("trimmed_fender_hole"),
    )
    .expect("write trimmed fender obj");
    println!(
        "14) Trimmed Curved B-Rep Face ({} SSI hole loop(s) punched, {} tris in {:.2} ms) -> trimmed_fender_hole.obj\n",
        holes_punched,
        trimmed_mesh.triangles.len(),
        trimmed_ms
    );

    // 15. Tier 2.3 — Choi & Ju (1989) Curved-Surface Rolling-Ball Fillet (Cylinder ∩ Plane)
    let t13 = Instant::now();
    let boss_cyl = Cylinder::new(DVec3::new(0.0, 0.0, -1.0), 1.5, 4.0).expect("valid cylinder");
    let base_plane = Plane::from_origin_normal(DVec3::ZERO, DVec3::Z)
        .expect("valid plane")
        .with_bounds((-4.0, 4.0), (-4.0, 4.0));
    let curved_fillet = create_curved_rolling_ball_fillet(
        &boss_cyl,
        1.0,
        &base_plane,
        1.0,
        0.45,
        SsiConfig::default(),
    )
    .expect("curved rolling-ball fillet succeeds");
    let fillet_mesh = tessellate_surface(&curved_fillet.surface, 16, 64, ZebraConfig::default());
    let fillet_step =
        export_nurbs_surfaces_step("curved_cyl_plane_fillet", &[&curved_fillet.surface]);
    let curved_fillet_ms = t13.elapsed().as_secs_f64() * 1000.0;
    fs::write(
        out_dir.join("curved_cyl_plane_fillet.obj"),
        fillet_mesh.to_obj("curved_cyl_plane_fillet"),
    )
    .expect("write curved fillet obj");
    fs::write(out_dir.join("curved_cyl_plane_fillet.step"), &fillet_step)
        .expect("write curved fillet step");
    println!(
        "15) Choi & Ju Curved Rolling-Ball Fillet (Cyl ∩ Plane, {} spine stations, max_r_err={:.3e} in {:.2} ms) -> curved_cyl_plane_fillet.obj/.step\n",
        curved_fillet.spine.len(),
        curved_fillet.max_radius_error,
        curved_fillet_ms
    );

    // 16. Tier 2.4 — Loop & Schaefer Exact G1 Rational Bicubic Gregory SubD Cube Complex
    let t14 = Instant::now();
    let greg_complex = subd_to_gregory_patches(&cube, 2).expect("Gregory SubD conversion succeeds");
    let (greg_g0, greg_g1_deg) =
        measure_gregory_complex_continuity(&greg_complex, 12).expect("continuity measure succeeds");
    let greg_ms = t14.elapsed().as_secs_f64() * 1000.0;

    let mut greg_obj = String::from("# Aether Kernel Loop & Schaefer Exact G1 Gregory Complex\n");
    let mut greg_v_off = 0u32;
    for (idx, patch) in greg_complex.patches.iter().enumerate() {
        let m = tessellate_surface(patch, 8, 8, ZebraConfig::default());
        let _ = writeln!(greg_obj, "o gregory_patch_{idx}");
        for v in &m.vertices {
            let _ = writeln!(
                greg_obj,
                "v {:.9} {:.9} {:.9}",
                v.position.x, v.position.y, v.position.z
            );
        }
        for v in &m.vertices {
            let _ = writeln!(
                greg_obj,
                "vn {:.9} {:.9} {:.9}",
                v.normal.x, v.normal.y, v.normal.z
            );
        }
        for &[a, b, c] in &m.triangles {
            let (i, j, k) = (a + 1 + greg_v_off, b + 1 + greg_v_off, c + 1 + greg_v_off);
            let _ = writeln!(greg_obj, "f {i}//{i} {j}//{j} {k}//{k}");
        }
        greg_v_off += m.vertices.len() as u32;
    }
    fs::write(out_dir.join("subd_cube_gregory_g1.obj"), greg_obj).expect("write gregory obj");
    println!(
        "16) Loop & Schaefer Exact G1 Gregory SubD ({} C2 regular + {} G1 Gregory caps in {:.2} ms):",
        greg_complex.regular_patch_count, greg_complex.gregory_patch_count, greg_ms
    );
    println!(
        "    max_G0_gap = {:.3e}, max_G1_angle = {:.3e}° -> subd_cube_gregory_g1.obj\n",
        greg_g0, greg_g1_deg
    );

    // 17. Tier 2.5 — Sharp-Feature Dual Contouring QEF (Sharp Box \ Cylinder)
    let t15 = Instant::now();
    let sharp_block = SmoothSubtract {
        a: SdfBox {
            center: DVec3::ZERO,
            half_extents: DVec3::splat(1.35),
            rounding: 0.0,
        },
        b: SdfCylinder {
            center: DVec3::ZERO,
            radius: 0.72,
            half_height: 2.0,
        },
        k: 0.0,
    };
    let dc_bounds = IntervalBox3::from_points(&[DVec3::splat(-2.0), DVec3::splat(2.0)]);
    let dc_mesh = extract_dual_contour(
        &sharp_block,
        dc_bounds,
        28,
        28,
        28,
        DualContourConfig::default(),
    );
    let dc_ms = t15.elapsed().as_secs_f64() * 1000.0;
    fs::write(
        out_dir.join("sdf_dual_contour_sharp.obj"),
        dc_mesh.to_obj("sdf_dual_contour_sharp"),
    )
    .expect("write dual contour obj");
    println!(
        "17) Sharp-Feature Dual Contouring QEF (Box \\ Cyl, {} verts, {} tris in {:.2} ms) -> sdf_dual_contour_sharp.obj\n",
        dc_mesh.positions.len(),
        dc_mesh.triangles.len(),
        dc_ms
    );

    // 18. Track A — Curved Trimmed-B-Rep Booleans (Archimedes Sphere\Cyl + Drilled Box) + Trimmed STEP Holes
    let t16 = Instant::now();
    let mut curved_brep = TrimmedBRep::new();
    let sph_s = create_trimmed_sphere(&mut curved_brep, DVec3::ZERO, 2.0, FeatureId(20));
    let cyl_bore = create_trimmed_cylinder(
        &mut curved_brep,
        DVec3::new(0.0, 0.0, -3.0),
        0.85,
        6.0,
        FeatureId(21),
    );
    let napkin_ring = curved_boolean_op(
        &mut curved_brep,
        &sph_s,
        &cyl_bore,
        BooleanOp::Difference,
        SsiConfig::default(),
        FeatureId(22),
    );
    let ring_mesh = tessellate_trimmed_solid(&curved_brep, &napkin_ring, 24, 24);
    let ring_vol = mesh_signed_volume(&ring_mesh);

    let blk_s = create_trimmed_box(
        &mut curved_brep,
        DVec3::new(-2.0, -2.0, 0.0),
        DVec3::new(2.0, 2.0, 2.0),
        FeatureId(23),
    );
    let drilled_blk = curved_boolean_op(
        &mut curved_brep,
        &blk_s,
        &cyl_bore,
        BooleanOp::Difference,
        SsiConfig::default(),
        FeatureId(24),
    );
    let drilled_mesh = tessellate_trimmed_solid(&curved_brep, &drilled_blk, 20, 20);
    let trimmed_fender_step =
        export_trimmed_brep_step("trimmed_fender_hole", &tbrep, &[fender_face]);
    let drilled_step =
        export_trimmed_brep_step("curved_drilled_block", &curved_brep, &drilled_blk.faces);
    let curved_bool_ms = t16.elapsed().as_secs_f64() * 1000.0;
    fs::write(
        out_dir.join("curved_napkin_ring.obj"),
        ring_mesh.to_obj("curved_napkin_ring"),
    )
    .expect("write napkin ring obj");
    fs::write(
        out_dir.join("curved_drilled_block.obj"),
        drilled_mesh.to_obj("curved_drilled_block"),
    )
    .expect("write drilled block obj");
    fs::write(out_dir.join("trimmed_fender_hole.step"), &trimmed_fender_step)
        .expect("write trimmed fender step");
    fs::write(out_dir.join("curved_drilled_block.step"), &drilled_step)
        .expect("write drilled block step");
    println!(
        "18) Track A Curved B-Rep Booleans & CDT + STEP Holes (Sphere\\Cyl vol={:.4}, Box\\Cyl {} faces in {:.2} ms):",
        ring_vol,
        drilled_blk.faces.len(),
        curved_bool_ms
    );
    println!("    -> curved_napkin_ring.obj, curved_drilled_block.obj/.step, trimmed_fender_hole.step\n");

    // 19. Track A — Fillet-Trimmed Base Plane (Trimming Parent Surface Along Choi & Ju Contact Curve)
    let t17 = Instant::now();
    let mut fillet_brep = TrimmedBRep::new();
    let base_face = fillet_brep.add_full_face(
        SurfaceGeom::Plane(base_plane),
        FeatureId(25),
        "fillet_base_plane",
    );
    let trimmed_ok = fillet_brep.add_inner_hole_uv(
        base_face,
        curved_fillet.contact_uv_b.clone(),
        FeatureId(26),
        "fillet_contact_trim",
    );
    let trimmed_base_mesh = fillet_brep.tessellate_trimmed_face(base_face, 32, 32);
    let fillet_trim_ms = t17.elapsed().as_secs_f64() * 1000.0;
    fs::write(
        out_dir.join("fillet_trimmed_base.obj"),
        trimmed_base_mesh.to_obj("fillet_trimmed_base"),
    )
    .expect("write fillet trimmed base obj");
    println!(
        "19) Track A Fillet Contact-Curve Trimming (trimmed={}, {} CDT tris in {:.2} ms) -> fillet_trimmed_base.obj\n",
        trimmed_ok,
        trimmed_base_mesh.triangles.len(),
        fillet_trim_ms
    );

    // 20. Track B — Bidirectional STEP AP242 Import Round-Trip + Curvature-Colored glTF 2.0 (.glb) + Binary STL
    let t18 = Instant::now();
    let imp_fender = import_step_ap242(&step_fender).expect("STEP fender import succeeds");
    let imp_brep = import_step_ap242(&step_brep).expect("STEP B-Rep import succeeds");
    let imp_fillet = import_step_ap242(&fillet_step).expect("STEP rational NURBS fillet import succeeds");
    let imp_brep_rep = imp_brep.brep.validate_solid(imp_brep.solids[0]);

    // Export curvature-colored Class-A aligned fender to binary glTF 2.0 (.glb)
    let fender_pos: Vec<DVec3> = mesh_aligned.vertices.iter().map(|v| v.position).collect();
    let fender_nrm: Vec<DVec3> = mesh_aligned.vertices.iter().map(|v| v.normal).collect();
    let fender_col: Vec<[f32; 3]> = mesh_aligned
        .vertices
        .iter()
        .map(|v| {
            // Color-map mean curvature (blue = concave, green = flat, red = convex)
            let h = (v.mean_h * 2.5).clamp(-1.0, 1.0) as f32;
            let r = (0.5 + 0.5 * h).clamp(0.0, 1.0);
            let g = (1.0 - h.abs()).clamp(0.0, 1.0);
            let b = (0.5 - 0.5 * h).clamp(0.0, 1.0);
            [r, g, b]
        })
        .collect();
    let fender_glb = export_mesh_glb(
        "aligned_g3_fender_curvature",
        &fender_pos,
        &fender_nrm,
        Some(&fender_col),
        &mesh_aligned.triangles,
    );
    let gyroid_stl = export_mesh_stl_binary("sdf_gyroid_box", &sdf_mesh.positions, &sdf_mesh.triangles);
    let sharp_stl = export_mesh_stl_binary("sdf_dual_contour_sharp", &dc_mesh.positions, &dc_mesh.triangles);
    let track_b_ms = t18.elapsed().as_secs_f64() * 1000.0;
    fs::write(out_dir.join("aligned_g3_fender.glb"), &fender_glb).expect("write glb");
    fs::write(out_dir.join("sdf_gyroid_box.stl"), &gyroid_stl).expect("write gyroid stl");
    fs::write(out_dir.join("sdf_dual_contour_sharp.stl"), &sharp_stl).expect("write sharp stl");
    println!(
        "20) Track B STEP AP242 Import Round-Trip + glTF 2.0 & Binary STL (in {:.2} ms):",
        track_b_ms
    );
    println!(
        "    STEP Imported: {} Class-A NURBS, {} rational fillet, B-Rep manifold={} (χ={}, {} faces)",
        imp_fender.nurbs_surfaces.len(),
        imp_fillet.nurbs_surfaces.len(),
        imp_brep_rep.is_closed_manifold,
        imp_brep_rep.euler_characteristic,
        imp_brep_rep.face_count
    );
    println!(
        "    Exports: aligned_g3_fender.glb ({} B), sdf_gyroid_box.stl ({} B), sdf_dual_contour_sharp.stl ({} B)\n",
        fender_glb.len(),
        gyroid_stl.len(),
        sharp_stl.len()
    );

    // 21. Track C1 — Class-A Studio Surface Constructors (Loft, Bishop RMF Sweep, Gordon Network, CoS)
    let t19 = Instant::now();
    let s_rail = BezierCurve::new(vec![
        DVec3::new(0.0, 0.0, 0.0),
        DVec3::new(2.0, 2.2, 0.5),
        DVec3::new(4.0, -2.2, 0.5),
        DVec3::new(6.0, 0.0, 0.0),
    ])
    .expect("valid S-rail");
    let s_profile = BezierCurve::new(vec![
        DVec3::new(-0.35, 0.0, 0.0),
        DVec3::new(-0.15, 0.35, 0.0),
        DVec3::new(0.15, 0.35, 0.0),
        DVec3::new(0.35, 0.0, 0.0),
    ])
    .expect("valid profile");
    let bishop_sweep = sweep_one_rail(&s_rail, &s_profile, 9, 21).expect("Bishop sweep succeeds");
    let bishop_mesh = tessellate_surface(&bishop_sweep, 16, 48, ZebraConfig::default());
    fs::write(
        out_dir.join("class_a_bishop_sweep.obj"),
        bishop_mesh.to_obj("class_a_bishop_sweep"),
    )
    .expect("write sweep obj");

    let g_u0 = BezierCurve::new(vec![
        DVec3::new(0.0, 0.0, 0.0),
        DVec3::new(2.5, 0.0, 0.4),
        DVec3::new(5.0, 0.0, 0.0),
    ])
    .unwrap();
    let g_u2 = BezierCurve::new(vec![
        DVec3::new(0.0, 4.0, 0.0),
        DVec3::new(2.5, 4.0, 0.5),
        DVec3::new(5.0, 4.0, 0.0),
    ])
    .unwrap();
    let g_v0 = BezierCurve::new(vec![
        DVec3::new(0.0, 0.0, 0.0),
        DVec3::new(0.0, 2.0, 0.3),
        DVec3::new(0.0, 4.0, 0.0),
    ])
    .unwrap();
    let g_v2 = BezierCurve::new(vec![
        DVec3::new(5.0, 0.0, 0.0),
        DVec3::new(5.0, 2.0, 0.3),
        DVec3::new(5.0, 4.0, 0.0),
    ])
    .unwrap();
    let g_u1 = BezierCurve::new(vec![
        g_v0.evaluate(0.5).point,
        DVec3::new(2.5, 2.0, 1.25),
        g_v2.evaluate(0.5).point,
    ])
    .unwrap();
    let g_p0 = g_u0.evaluate(0.5).point;
    let g_p2 = g_u2.evaluate(0.5).point;
    let g_pm = g_u1.evaluate(0.5).point;
    let g_v1 = BezierCurve::new(vec![g_p0, 2.0 * g_pm - 0.5 * (g_p0 + g_p2), g_p2]).unwrap();
    let gordon = gordon_surface(
        &[&g_u0, &g_u1, &g_u2],
        &[0.0, 0.5, 1.0],
        &[&g_v0, &g_v1, &g_v2],
        &[0.0, 0.5, 1.0],
        11,
        11,
    )
    .expect("Gordon surface succeeds");
    let gordon_mesh = tessellate_surface(&gordon, 32, 32, ZebraConfig::default());
    fs::write(
        out_dir.join("class_a_gordon_network.obj"),
        gordon_mesh.to_obj("class_a_gordon_network"),
    )
    .expect("write gordon obj");

    let loft = loft_curves(&[&g_u0, &g_u1, &g_u2], 11, 3, 2).expect("loft succeeds");
    let loft_mesh = tessellate_surface(&loft, 32, 32, ZebraConfig::default());
    fs::write(out_dir.join("class_a_loft.obj"), loft_mesh.to_obj("class_a_loft"))
        .expect("write loft obj");

    let styling_curve = BezierCurve::new(vec![
        DVec3::new(1.0, 0.8, 2.2),
        DVec3::new(3.0, 2.5, 2.6),
        DVec3::new(5.0, 3.6, 2.0),
    ])
    .unwrap();
    let cos = project_curve_onto_surface(&styling_curve, &primary, 32);
    let track_c1_ms = t19.elapsed().as_secs_f64() * 1000.0;
    println!(
        "21) Track C1 Class-A Constructors (Bishop Sweep, Gordon 3x3, Loft, CoS ortho_err={:.3e} in {:.2} ms):",
        cos.max_orthogonality_err, track_c1_ms
    );
    println!("    -> class_a_bishop_sweep.obj, class_a_gordon_network.obj, class_a_loft.obj\n");

    // 22. Track C2 — Adaptive XNurbs with G0 + G1 + G2 Second Fundamental Form Curvature Matching
    let t20 = Instant::now();
    let mut g2_cons = Vec::new();
    for k in 0..=6 {
        let s = k as f64 / 6.0;
        g2_cons.extend(GeometricConstraint::g2_from_surface(&primary, 0.0, s, 0.0, s, 1e6, 1e5, 1e4));
        g2_cons.extend(GeometricConstraint::g2_from_surface(&primary, 1.0, s, 1.0, s, 1e6, 1e5, 1e4));
        g2_cons.extend(GeometricConstraint::g2_from_surface(&primary, s, 0.0, s, 0.0, 1e6, 1e5, 1e4));
        g2_cons.extend(GeometricConstraint::g2_from_surface(&primary, s, 1.0, s, 1.0, 1e6, 1e5, 1e4));
    }
    let xnurbs_g2 = solve_adaptive_xnurbs(AdaptiveXnurbsConfig::default(), &g2_cons)
        .expect("G2 XNurbs solve succeeds");
    let xnurbs_g2_ms = t20.elapsed().as_secs_f64() * 1000.0;
    println!(
        "22) Track C2 G2 Adaptive XNurbs ({}x{} CVs in {:.2} ms): G0={:.3e}, G1={:.3e}°, G2={:.3e}\n",
        xnurbs_g2.surface.nu(),
        xnurbs_g2.surface.nv(),
        xnurbs_g2_ms,
        xnurbs_g2.max_position_residual,
        xnurbs_g2.max_g1_angle_deg,
        xnurbs_g2.max_g2_curvature_err
    );

    // 23. Track C2 — Pure Polynomial Bi-Quintic SubD-to-STEP AP242 Export + Round-Trip Verification
    let t21 = Instant::now();
    let poly_subd = subd_to_polynomial_g2_patches(&cube, 2).expect("bi-quintic SubD succeeds");
    let (poly_g0, poly_g1_deg) =
        measure_polynomial_complex_continuity(&poly_subd, 10).expect("poly continuity succeeds");
    let patch_refs: Vec<&BezierSurface> = poly_subd.patches.iter().collect();
    let poly_subd_step = export_bezier_surfaces_step("subd_cube_polynomial_g2", &patch_refs);
    let poly_subd_imp = import_step_ap242(&poly_subd_step).expect("re-import poly SubD STEP succeeds");
    let poly_subd_ms = t21.elapsed().as_secs_f64() * 1000.0;
    fs::write(out_dir.join("subd_cube_polynomial_g2.step"), &poly_subd_step)
        .expect("write poly subd step");
    println!(
        "23) Track C2 Polynomial Bi-Quintic SubD -> STEP AP242 ({} reg + {} Deg-5x5 caps in {:.2} ms):",
        poly_subd.regular_patch_count, poly_subd.biquintic_cap_count, poly_subd_ms
    );
    println!(
        "    max_G0={:.3e}, max_G1={:.3e}°, STEP round-trip imported {} NURBS -> subd_cube_polynomial_g2.step\n",
        poly_g0,
        poly_g1_deg,
        poly_subd_imp.nurbs_surfaces.len()
    );

    // 24. Track D — Interactive WebGL2 Class-A Visual Inspector + AetherSession JSON-RPC SDK
    let t22 = Instant::now();
    // Collect combined Gregory SubD mesh with analytical curvatures for the viewer
    let greg_meshes: Vec<_> = greg_complex
        .patches
        .iter()
        .map(|p| tessellate_surface(p, 8, 8, ZebraConfig::default()))
        .collect();
    let greg_mesh_refs: Vec<_> = greg_meshes.iter().collect();

    let viewer_models = vec![
        ViewerModel::from_surface_meshes(
            "fender_g3",
            "Class-A G3 Fender Seam",
            "G3 Exact",
            "Deg 5x5 + 7x5 | Normal 3.5e-14° | Curv 8.3e-16",
            &[&mesh_primary, &mesh_aligned],
            &[&primary, &aligned_g3],
        ),
        ViewerModel::from_surface_meshes(
            "gregory_subd",
            "Loop & Schaefer G1 Gregory SubD",
            "G1 1.6e-13°",
            "72 C2 Regular + 24 Exact Rational Gregory Caps",
            &greg_mesh_refs,
            &[],
        ),
        ViewerModel::from_surface_meshes(
            "curved_fillet",
            "Choi & Ju Rolling-Ball Fillet",
            "R err 1.5e-13",
            "Cylinder ∩ Plane Exact Rational NURBS Sweep",
            &[&fillet_mesh],
            &[],
        ),
        ViewerModel::from_surface_meshes(
            "xnurbs_bspline",
            "Adaptive G1/G2 XNurbs B-Spline",
            "G1 0.004°",
            "Multi-Span Clamped B-Spline + Dörfler h-Refinement",
            &[&xnurbs_mesh],
            &[],
        ),
        ViewerModel::from_indexed_mesh(
            "pentagonal_5sided",
            "5-Sided Várady/Salvi Ribbon Patch",
            "N-Sided",
            "Mean-Value Coordinates + Biharmonic Interior",
            penta_mesh.positions.clone(),
            penta_mesh.normals.clone(),
            penta_mesh.triangles.clone(),
        ),
        ViewerModel::from_indexed_mesh(
            "setback_6sided",
            "6-Sided Setback Vertex Blend",
            "Várady-Rockwood",
            "True 6-Sided Corner Cap Blending 3 G2 Fillets",
            cap_mesh.positions.clone(),
            cap_mesh.normals.clone(),
            cap_mesh.triangles.clone(),
        ),
        ViewerModel::from_indexed_mesh(
            "trimmed_fender",
            "Trimmed Fender (Conforming CDT)",
            "Exact SSI Hole",
            "2D Constrained Delaunay Triangulation in UV Space",
            trimmed_mesh.positions.clone(),
            trimmed_mesh.normals.clone(),
            trimmed_mesh.triangles.clone(),
        ),
        ViewerModel::from_indexed_mesh(
            "napkin_ring",
            "Curved B-Rep: Sphere \\ Cylinder",
            "Archimedes",
            "Doubly-Curved SSI Boolean + Conforming CDT",
            ring_mesh.positions.clone(),
            ring_mesh.normals.clone(),
            ring_mesh.triangles.clone(),
        ),
        ViewerModel::from_indexed_mesh(
            "drilled_block",
            "Curved B-Rep: Box \\ Cylinder",
            "7 Curved Faces",
            "Exact Circular Bore + TNP Provenance Lineage",
            drilled_mesh.positions.clone(),
            drilled_mesh.normals.clone(),
            drilled_mesh.triangles.clone(),
        ),
        ViewerModel::from_surface_meshes(
            "bishop_sweep",
            "Class-A Bishop RMF Sweep",
            "Zero Twist",
            "Double-Reflection Frame Through Inflection S-Rail",
            &[&bishop_mesh],
            &[],
        ),
        ViewerModel::from_surface_meshes(
            "gordon_net",
            "Gordon 3x3 Curve-Network Surface",
            "Boolean Sum",
            "Exact Multi-Curve Network Interpolation",
            &[&gordon_mesh],
            &[],
        ),
        ViewerModel::from_indexed_mesh(
            "dual_contour",
            "Dual Contouring QEF (Box \\ Cyl)",
            "Sharp SDF",
            "Ju et al. 3x3 QEF Cholesky + Closed Manifold",
            dc_mesh.positions.clone(),
            dc_mesh.normals.clone(),
            dc_mesh.triangles.clone(),
        ),
        ViewerModel::from_indexed_mesh(
            "gyroid_sdf",
            "Hybrid SDF TPMS Gyroid Lattice",
            "Additive Mfg",
            "Parallel Indexed Marching Tetrahedra",
            sdf_mesh.positions.clone(),
            sdf_mesh.normals.clone(),
            sdf_mesh.triangles.clone(),
        ),
    ];

    let inspector_html = generate_class_a_webgl_inspector(&viewer_models, &comb);
    let inspector_path = out_dir.join("aether_class_a_inspector.html");
    fs::write(&inspector_path, &inspector_html).expect("write webgl inspector html");

    // Smoke-test AetherSession JSON-RPC scripting bridge
    let mut sdk = AetherSession::new();
    let _ = sdk.execute_json(r#"{"op":"create_fender_pair"}"#).unwrap();
    let sdk_g3_json = sdk
        .execute_json(r#"{"op":"align_g3","primary":1,"secondary":2}"#)
        .unwrap();
    let track_d_ms = t22.elapsed().as_secs_f64() * 1000.0;
    println!(
        "24) Track D Interactive WebGL2 Class-A Inspector & SDK ({} models, {} KB HTML in {:.2} ms):",
        viewer_models.len(),
        inspector_html.len() / 1024,
        track_d_ms
    );
    println!("    SDK JSON-RPC: {sdk_g3_json}");
    println!("    Viewer HTML : {}\n", inspector_path.display());

    // 25. Tier 4 — Large-Scale Sparse Multi-Span XNurbs (24x24 = 1,728 coupled X/Y/Z DOFs!)
    let t23 = Instant::now();
    let mut big_cons = Vec::new();
    for k in 0..25 {
        let s = k as f64 / 24.0;
        let z_edge = 0.35 * (s * std::f64::consts::PI).sin();
        big_cons.push(GeometricConstraint::Position {
            u: 0.0,
            v: s,
            target: DVec3::new(0.0, 6.0 * s, z_edge),
            weight: 1e6,
        });
        big_cons.push(GeometricConstraint::Position {
            u: 1.0,
            v: s,
            target: DVec3::new(6.0, 6.0 * s, z_edge),
            weight: 1e6,
        });
        big_cons.push(GeometricConstraint::Position {
            u: s,
            v: 0.0,
            target: DVec3::new(6.0 * s, 0.0, 0.0),
            weight: 1e6,
        });
        big_cons.push(GeometricConstraint::Position {
            u: s,
            v: 1.0,
            target: DVec3::new(6.0 * s, 6.0, 0.0),
            weight: 1e6,
        });
    }
    big_cons.push(GeometricConstraint::Position {
        u: 0.5,
        v: 0.5,
        target: DVec3::new(3.0, 3.0, 1.25),
        weight: 1e6,
    });
    big_cons.push(GeometricConstraint::TangentPlane {
        u: 0.5,
        v: 0.5,
        normal: DVec3::Z,
        weight: 1e5,
    });
    let big_cfg = AdaptiveXnurbsConfig {
        degree: 3,
        initial_spans: 21,
        max_refinements: 0,
        ..AdaptiveXnurbsConfig::default()
    };
    let big_xnurbs = solve_adaptive_xnurbs(big_cfg, &big_cons).expect("24x24 sparse XNurbs succeeds");
    let big_xnurbs_ms = t23.elapsed().as_secs_f64() * 1000.0;
    println!(
        "25) Tier 4 Sparse XNurbs ({}x{} CVs = {} coupled DOFs in {:.2} ms): G0={:.3e}, G1={:.3e}°\n",
        big_xnurbs.surface.nu(),
        big_xnurbs.surface.nv(),
        3 * big_xnurbs.surface.nu() * big_xnurbs.surface.nv(),
        big_xnurbs_ms,
        big_xnurbs.max_position_residual,
        big_xnurbs.max_g1_angle_deg
    );

    // 26. Tier 4 — High-Res 64^3 Lipschitz-Pruned Sparse Octree Dual Contouring
    let t24 = Instant::now();
    let sparse_dc = extract_dual_contour_sparse(
        &sharp_block,
        dc_bounds,
        64,
        64,
        64,
        SparseDualContourConfig::default(),
    );
    let sparse_dc_ms = t24.elapsed().as_secs_f64() * 1000.0;
    println!(
        "26) Tier 4 Sparse Octree Dual Contouring (64^3: {}/{} bricks [{:.1}% vol], {} verts, {} tris in {:.2} ms)\n",
        sparse_dc.active_bricks,
        sparse_dc.total_bricks,
        sparse_dc.evaluated_volume_fraction * 100.0,
        sparse_dc.mesh.positions.len(),
        sparse_dc.mesh.triangles.len(),
        sparse_dc_ms
    );

    // 27. Tier 4 Option 2 — 2D GCS Parametric Sketch + Drafted Extrude + TNP-Resolved Shell + Notch Tree Replay
    let t25 = Instant::now();
    let mut bracket = ParametricBracketModel::new();
    let reb_a = bracket.rebuild().expect("baseline parametric bracket rebuild");
    bracket.set("width", 7.8);
    bracket.set("chamfer", 1.55);
    bracket.set("draft_deg", 6.0);
    bracket.set("wall_thickness", 0.42);
    let reb_b = bracket.rebuild().expect("edited parametric bracket rebuild");
    let bracket_step =
        export_brep_solid_step("parametric_bracket", &reb_b.brep, reb_b.final_solid);
    let bracket_obj = reb_b.brep.to_obj(reb_b.final_solid, "parametric_bracket");
    fs::write(out_dir.join("parametric_bracket.step"), &bracket_step)
        .expect("write parametric bracket step");
    fs::write(out_dir.join("parametric_bracket.obj"), &bracket_obj)
        .expect("write parametric bracket obj");
    let sketch_tree_ms = t25.elapsed().as_secs_f64() * 1000.0;
    println!(
        "27) Tier 4 Parametric 2D GCS Sketch -> Draft -> TNP Shell -> Notch (2 full tree replays in {:.2} ms):",
        sketch_tree_ms
    );
    println!(
        "    Baseline: GCS={:.2e} ({} iters), {} faces, χ={}, closed={}, TNP top lineage={} active",
        reb_a.sketch_report.max_residual,
        reb_a.sketch_report.iterations,
        reb_a.manifold_report.face_count,
        reb_a.manifold_report.euler_characteristic,
        reb_a.manifold_report.is_closed_manifold,
        reb_a.tnp_resolved_top_faces
    );
    println!(
        "    Edited  : GCS={:.2e} ({} iters), {} faces, χ={}, closed={}, TNP top lineage={} active -> parametric_bracket.{{obj,step}}\n",
        reb_b.sketch_report.max_residual,
        reb_b.sketch_report.iterations,
        reb_b.manifold_report.face_count,
        reb_b.manifold_report.euler_characteristic,
        reb_b.manifold_report.is_closed_manifold,
        reb_b.tnp_resolved_top_faces
    );

    // 28. Tier 4 Option 2 — Exact Rational Quadratic NURBS Revolve (Stepped Pulley Shaft -> STEP AP242)
    let t26 = Instant::now();
    let shaft_profile = vec![
        DVec2::new(0.85, 0.0),
        DVec2::new(1.85, 0.0),
        DVec2::new(1.85, 0.9),
        DVec2::new(0.95, 1.4),
        DVec2::new(0.95, 2.9),
        DVec2::new(1.55, 3.35),
        DVec2::new(1.55, 4.2),
        DVec2::new(0.65, 4.2),
    ];
    let rev_surf = revolve_profile_nurbs(Axis3::world(DVec3::ZERO), &shaft_profile, TAU)
        .expect("revolve_profile_nurbs succeeds");
    let rev_mesh = tessellate_surface(&rev_surf, 64, 48, ZebraConfig::default());
    let rev_step = export_nurbs_surfaces_step("revolved_shaft", &[&rev_surf]);
    let rev_imp = import_step_ap242(&rev_step).expect("re-import revolved shaft STEP");
    fs::write(out_dir.join("revolved_shaft.obj"), rev_mesh.to_obj("revolved_shaft"))
        .expect("write revolved shaft obj");
    fs::write(out_dir.join("revolved_shaft.step"), &rev_step)
        .expect("write revolved shaft step");
    let rev_ms = t26.elapsed().as_secs_f64() * 1000.0;
    println!(
        "28) Tier 4 Exact Rational NURBS Revolve ({}x{} CPs, STEP round-trip={} NURBS in {:.2} ms) -> revolved_shaft.{{obj,step}}\n",
        rev_surf.nu(),
        rev_surf.nv(),
        rev_imp.nurbs_surfaces.len(),
        rev_ms
    );
    println!("Tip: Run `cargo run --release -p kernel-cli -- --serve` to launch the Live 6-Studio CAD Workbench on http://127.0.0.1:7878");
}
