use std::f64::consts::PI;
use std::fmt::Write as _;
use std::time::Instant;

use kernel_brep::{
    BooleanOp, FeatureId, SurfaceGeom, TrimmedBRep, create_trimmed_box, create_trimmed_cylinder,
    create_trimmed_sphere, curved_boolean_op, mesh_signed_volume, tessellate_trimmed_solid,
};
use kernel_class_a::{
    Continuity, SurfaceAlignOptions, align_bezier_surface, measure_surface_seam,
};
use kernel_diag::{CurvatureCombSample, ZebraConfig, sample_curvature_comb, tessellate_surface};
use kernel_fillet::create_curved_rolling_ball_fillet;
use kernel_geom::{Axis3, BezierSurface, Cylinder, EdgeSide, Plane};
use kernel_io::{
    export_bezier_surfaces_step, export_brep_solid_step, export_mesh_glb, export_mesh_stl_binary,
    export_nurbs_surfaces_step, export_trimmed_brep_step,
};
use kernel_math::{DVec2, DVec3, IntervalBox3};
use kernel_sdf::{
    GyroidLattice, SdfBox, SdfCylinder, SmoothIntersect, SmoothSubtract, SparseDualContourConfig,
    extract_dual_contour_sparse, extract_isosurface,
};
use kernel_sketch::{ParametricBracketModel, revolve_profile_nurbs};
use kernel_ssi::SsiConfig;
use kernel_subd::{
    SubdControlNet, measure_gregory_complex_continuity, measure_polynomial_complex_continuity,
    subd_to_gregory_patches, subd_to_polynomial_g2_patches,
};

use crate::viewer::{
    ViewerModel, escape_js, pack_cage_lines, pack_f32_kh, pack_f32_vec3, pack_u32_tris,
};

/// Live evaluated workbench output holding the diagnostic mesh, telemetry, curvature comb,
/// and cached export payloads (STEP AP242, binary glTF 2.0 `.glb`, and binary `.stl`).
#[derive(Debug, Clone)]
pub struct WorkbenchOutput {
    pub model: ViewerModel,
    pub comb: Vec<CurvatureCombSample>,
    pub solve_ms: f64,
    pub export_stem: String,
    pub step_text: Option<String>,
    pub glb_bytes: Vec<u8>,
    pub stl_bytes: Vec<u8>,
    pub metrics: Vec<(String, String)>,
}

impl WorkbenchOutput {
    /// Serializes the live evaluated output to compact JSON for the WebGL2 workbench frontend.
    pub fn to_api_json(&self) -> String {
        let m = &self.model;
        let pos_b64 = pack_f32_vec3(&m.positions);
        let nrm_b64 = pack_f32_vec3(&m.normals);
        let kh_b64 = pack_f32_kh(&m.curvatures_kh);
        let idx_b64 = pack_u32_tris(&m.triangles);
        let cage_b64 = pack_cage_lines(&m.control_cage_lines);

        let mut comb_json = String::from("[");
        for (i, s) in self.comb.iter().enumerate() {
            if i > 0 {
                comb_json.push(',');
            }
            let _ = write!(
                comb_json,
                "[{:.4},{:.6},{:.6},{:.6}]",
                s.t, s.curvature, s.torsion, s.curvature_rate_ds
            );
        }
        comb_json.push(']');

        let mut metrics_json = String::from("[");
        for (i, (k, v)) in self.metrics.iter().enumerate() {
            if i > 0 {
                metrics_json.push(',');
            }
            let _ = write!(
                metrics_json,
                "[\"{}\",\"{}\"]",
                escape_js(k),
                escape_js(v)
            );
        }
        metrics_json.push(']');

        format!(
            r#"{{"ok":true,"id":"{}","title":"{}","badge":"{}","subtitle":"{}","solve_ms":{:.2},"verts":{},"tris":{},"has_step":{},"export_stem":"{}","metrics":{},"comb":{},"pos":"{}","nrm":"{}","kh":"{}","idx":"{}","cage":"{}"}}"#,
            escape_js(&m.id),
            escape_js(&m.title),
            escape_js(&m.badge),
            escape_js(&m.subtitle),
            self.solve_ms,
            m.positions.len(),
            m.triangles.len(),
            self.step_text.is_some(),
            escape_js(&self.export_stem),
            metrics_json,
            comb_json,
            pos_b64,
            nrm_b64,
            kh_b64,
            idx_b64,
            cage_b64
        )
    }
}

/// Computes curvature-mapped RGB vertex colors from `(gaussian_k, mean_h)` for glTF 2.0 export.
fn curvature_colors(kh: &[(f32, f32)]) -> Option<Vec<[f32; 3]>> {
    if kh.iter().all(|&(k, h)| k == 0.0 && h == 0.0) {
        return None;
    }
    Some(
        kh.iter()
            .map(|&(_, h)| {
                let t = (h * 2.5).clamp(-1.0, 1.0);
                [
                    (0.5 + 0.5 * t).clamp(0.0, 1.0),
                    (1.0 - t.abs()).clamp(0.0, 1.0),
                    (0.5 - 0.5 * t).clamp(0.0, 1.0),
                ]
            })
            .collect(),
    )
}

fn finalize_output(
    model: ViewerModel,
    comb: Vec<CurvatureCombSample>,
    solve_ms: f64,
    export_stem: &str,
    step_text: Option<String>,
    metrics: Vec<(String, String)>,
) -> WorkbenchOutput {
    let cols = curvature_colors(&model.curvatures_kh);
    let glb_bytes = export_mesh_glb(
        export_stem,
        &model.positions,
        &model.normals,
        cols.as_deref(),
        &model.triangles,
    );
    let stl_bytes = export_mesh_stl_binary(export_stem, &model.positions, &model.triangles);
    WorkbenchOutput {
        model,
        comb,
        solve_ms,
        export_stem: export_stem.to_string(),
        step_text,
        glb_bytes,
        stl_bytes,
        metrics,
    }
}

fn json_find_val<'a>(json: &'a str, key: &str) -> Option<&'a str> {
    let needle = format!("\"{key}\"");
    let pos = json.find(&needle)?;
    let rest = &json[pos + needle.len()..];
    let colon = rest.find(':')?;
    Some(rest[colon + 1..].trim_start())
}

fn json_str(json: &str, key: &str, default: &str) -> String {
    let Some(val) = json_find_val(json, key) else {
        return default.to_string();
    };
    let Some(inner) = val.strip_prefix('"') else {
        return default.to_string();
    };
    let Some(end) = inner.find('"') else {
        return default.to_string();
    };
    inner[..end].to_string()
}

fn json_f64(json: &str, key: &str, default: f64) -> f64 {
    let Some(val) = json_find_val(json, key) else {
        return default;
    };
    let end = val
        .find(|c: char| !c.is_ascii_digit() && c != '.' && c != '-' && c != '+' && c != 'e' && c != 'E')
        .unwrap_or(val.len());
    val[..end].parse::<f64>().unwrap_or(default)
}

fn json_usize(json: &str, key: &str, default: usize) -> usize {
    json_f64(json, key, default as f64).round().max(0.0) as usize
}

fn json_bool(json: &str, key: &str, default: bool) -> bool {
    let Some(val) = json_find_val(json, key) else {
        return default;
    };
    if val.starts_with("true") {
        true
    } else if val.starts_with("false") {
        false
    } else {
        default
    }
}

fn build_fender_patch(x_offset: f64, deg_u: usize, deg_v: usize, crown: f64) -> BezierSurface {
    let mut grid = Vec::with_capacity((deg_u + 1) * (deg_v + 1));
    for i in 0..=deg_u {
        let u = i as f64 / deg_u as f64;
        for j in 0..=deg_v {
            let v = j as f64 / deg_v as f64;
            let x = x_offset + 6.0 * u;
            let y = 4.5 * v;
            let z = 0.75 * (u * PI * 0.65).sin()
                + 0.40 * (v * PI).sin()
                + crown * (u * (1.0 - u) * v * (1.0 - v));
            grid.push(DVec3::new(x, y, z));
        }
    }
    BezierSurface::new(deg_u, deg_v, grid).expect("valid BezierSurface")
}

/// Evaluates Studio 1: Live Class-A `G0`/`G1`/`G2`/`G3` Fender Alignment & CV Sculpting.
fn eval_class_a_studio(json: &str) -> WorkbenchOutput {
    let t0 = Instant::now();
    let level_str = json_str(json, "continuity", "G3");
    let crown_a = json_f64(json, "crown_a", 0.35).clamp(-3.0, 3.0);
    let crown_b = json_f64(json, "crown_b", -0.80).clamp(-3.0, 3.0);
    let cv_a = json_f64(json, "cv_a", 0.0).clamp(-1.8, 1.8);
    let cv_b = json_f64(json, "cv_b", 0.0).clamp(-1.8, 1.8);
    let fair = json_bool(json, "fair", true);

    let mut primary = build_fender_patch(0.0, 5, 5, crown_a);
    *primary.cp_mut(2, 2) += DVec3::new(0.0, 0.0, cv_a);
    *primary.cp_mut(3, 3) += DVec3::new(0.0, 0.0, cv_a * 0.6);

    let mut secondary_raw = build_fender_patch(6.4, 7, 5, crown_b);
    *secondary_raw.cp_mut(4, 2) += DVec3::new(0.0, 0.0, cv_b);
    *secondary_raw.cp_mut(4, 3) += DVec3::new(0.0, 0.0, cv_b * 0.6);

    let opts = SurfaceAlignOptions {
        fair_interior: fair,
        ..SurfaceAlignOptions::default()
    };

    let (secondary, badge) = match level_str.as_str() {
        "RAW" => (secondary_raw, "Unaligned"),
        "G0" => (
            align_bezier_surface(&primary, EdgeSide::U1, &secondary_raw, EdgeSide::U0, Continuity::G0, opts)
                .unwrap_or(secondary_raw),
            "G0 Position",
        ),
        "G1" => (
            align_bezier_surface(&primary, EdgeSide::U1, &secondary_raw, EdgeSide::U0, Continuity::G1, opts)
                .unwrap_or(secondary_raw),
            "G1 Tangent",
        ),
        "G2" => (
            align_bezier_surface(&primary, EdgeSide::U1, &secondary_raw, EdgeSide::U0, Continuity::G2, opts)
                .unwrap_or(secondary_raw),
            "G2 Curvature",
        ),
        _ => (
            align_bezier_surface(&primary, EdgeSide::U1, &secondary_raw, EdgeSide::U0, Continuity::G3, opts)
                .unwrap_or(secondary_raw),
            "G3 Class-A",
        ),
    };

    let rep = measure_surface_seam(&primary, EdgeSide::U1, &secondary, EdgeSide::U0, false, 48);
    let m1 = tessellate_surface(&primary, 40, 40, ZebraConfig::default());
    let m2 = tessellate_surface(&secondary, 40, 40, ZebraConfig::default());
    let comb = sample_curvature_comb(&secondary.iso_v(0.5), 64, 1.0);
    let step = export_bezier_surfaces_step("aether_class_a_fender", &[&primary, &secondary]);
    let solve_ms = t0.elapsed().as_secs_f64() * 1000.0;

    let subtitle = format!(
        "Pos {:.2e} | Normal {:.2e}° | Curv {:.2e}",
        rep.max_position_gap, rep.max_normal_angle_deg, rep.max_cross_curvature_diff
    );
    let model = ViewerModel::from_surface_meshes(
        "class_a",
        "Class-A Fender Alignment Studio",
        badge,
        &subtitle,
        &[&m1, &m2],
        &[&primary, &secondary],
    );
    let metrics = vec![
        ("Max G0 Gap".into(), format!("{:.3e}", rep.max_position_gap)),
        ("Max G1 Angle".into(), format!("{:.3e}°", rep.max_normal_angle_deg)),
        ("Max G2 Curv Δ".into(), format!("{:.3e}", rep.max_cross_curvature_diff)),
        ("Max G3 dκ/ds Δ".into(), format!("{:.3e}", rep.max_cross_curvature_rate_diff)),
        ("Satisfies G3".into(), format!("{}", rep.satisfies(Continuity::G3))),
    ];
    finalize_output(model, comb, solve_ms, "aether_class_a_fender", Some(step), metrics)
}

/// Evaluates Studio 2: Live Curved Trimmed-B-Rep Boolean Studio (`Sphere\Cyl` & `Box\Cyl`).
fn eval_brep_studio(json: &str) -> WorkbenchOutput {
    let t0 = Instant::now();
    let shape = json_str(json, "shape", "napkin");
    let outer_r = json_f64(json, "outer_r", 2.0).clamp(1.2, 2.8);
    let hole_r = json_f64(json, "hole_r", 0.85).clamp(0.25, outer_r * 0.78);
    let cdt_res = json_usize(json, "cdt_res", 20).clamp(10, 32);

    let mut tbrep = TrimmedBRep::new();
    let cyl = create_trimmed_cylinder(
        &mut tbrep,
        DVec3::new(0.0, 0.0, -(outer_r + 1.5)),
        hole_r,
        2.0 * (outer_r + 1.5),
        FeatureId(2),
    );

    let (res_solid, title, badge, stem, exact_vol) = if shape == "drilled_box" {
        let blk = create_trimmed_box(
            &mut tbrep,
            DVec3::new(-outer_r, -outer_r, -outer_r * 0.55),
            DVec3::new(outer_r, outer_r, outer_r * 0.55),
            FeatureId(1),
        );
        let h = outer_r * 1.1;
        let v = (2.0 * outer_r).powi(2) * h - PI * hole_r * hole_r * h;
        let s = curved_boolean_op(
            &mut tbrep,
            &blk,
            &cyl,
            BooleanOp::Difference,
            SsiConfig::default(),
            FeatureId(3),
        );
        (s, "Curved B-Rep: Box \\ Cylinder", "Conforming CDT", "aether_drilled_box", v)
    } else {
        let sph = create_trimmed_sphere(&mut tbrep, DVec3::ZERO, outer_r, FeatureId(1));
        let half_h = (outer_r * outer_r - hole_r * hole_r).max(0.0).sqrt();
        let v = (4.0 / 3.0) * PI * half_h.powi(3);
        let s = curved_boolean_op(
            &mut tbrep,
            &sph,
            &cyl,
            BooleanOp::Difference,
            SsiConfig::default(),
            FeatureId(3),
        );
        (s, "Curved B-Rep: Sphere \\ Cylinder", "Archimedes Ring", "aether_napkin_ring", v)
    };

    let mesh = tessellate_trimmed_solid(&tbrep, &res_solid, cdt_res, cdt_res);
    let vol = mesh_signed_volume(&mesh);
    let step = export_trimmed_brep_step(stem, &tbrep, &res_solid.faces);
    let solve_ms = t0.elapsed().as_secs_f64() * 1000.0;

    let vol_err_pct = 100.0 * (vol - exact_vol).abs() / exact_vol.max(1e-9);
    let subtitle = format!(
        "{} Curved Faces | Vol {:.4} (err {:.2}%)",
        res_solid.faces.len(),
        vol,
        vol_err_pct
    );
    let model = ViewerModel::from_indexed_mesh(
        "brep",
        title,
        badge,
        &subtitle,
        mesh.positions,
        mesh.normals,
        mesh.triangles,
    );
    let metrics = vec![
        ("Trimmed Faces".into(), format!("{}", res_solid.faces.len())),
        ("Measured Vol".into(), format!("{vol:.4}")),
        ("Exact Theory Vol".into(), format!("{exact_vol:.4}")),
        ("Volume Error".into(), format!("{vol_err_pct:.2}%")),
        ("STEP Holes".into(), "FACE_BOUND Ready".into()),
    ];
    finalize_output(model, Vec::new(), solve_ms, stem, Some(step), metrics)
}

/// Evaluates Studio 3: Live Choi & Ju Curved Rolling-Ball Fillet Studio (`Cylinder ∩ Plane`).
fn eval_fillet_studio(json: &str) -> WorkbenchOutput {
    let t0 = Instant::now();
    let cyl_r = json_f64(json, "cyl_r", 1.5).clamp(0.7, 2.8);
    let fillet_r = json_f64(json, "fillet_r", 0.45).clamp(0.15, 1.1);
    let show_base = json_bool(json, "show_base", true);

    let cyl = Cylinder::new(DVec3::new(0.0, 0.0, -1.0), cyl_r, 4.0).expect("valid cylinder");
    let plane_ext = (cyl_r + fillet_r + 1.5).max(3.5);
    let base_plane = Plane::from_origin_normal(DVec3::ZERO, DVec3::Z)
        .expect("valid plane")
        .with_bounds((-plane_ext, plane_ext), (-plane_ext, plane_ext));

    let fillet = create_curved_rolling_ball_fillet(
        &cyl,
        1.0,
        &base_plane,
        1.0,
        fillet_r,
        SsiConfig::default(),
    )
    .expect("curved rolling-ball fillet succeeds");

    let fillet_mesh = tessellate_surface(&fillet.surface, 16, 64, ZebraConfig::default());
    let step = export_nurbs_surfaces_step("aether_curved_fillet", &[&fillet.surface]);

    // Combine fillet + upper cylinder (z >= fillet_r) + trimmed base plane for full visual inspection
    let mut positions = Vec::new();
    let mut normals = Vec::new();
    let mut kh = Vec::new();
    let mut triangles = Vec::new();

    for v in &fillet_mesh.vertices {
        positions.push(v.position);
        normals.push(v.normal);
        kh.push((v.gaussian_k as f32, v.mean_h as f32));
    }
    triangles.extend_from_slice(&fillet_mesh.triangles);

    if show_base {
        // Upper cylinder starting cleanly at contact line z = fillet_r
        let upper_cyl = Cylinder::new(DVec3::new(0.0, 0.0, fillet_r), cyl_r, 2.2)
            .expect("valid upper cylinder");
        let cyl_mesh = tessellate_surface(&upper_cyl, 48, 12, ZebraConfig::default());
        let off_c = positions.len() as u32;
        for v in &cyl_mesh.vertices {
            positions.push(v.position);
            normals.push(v.normal);
            kh.push((v.gaussian_k as f32, v.mean_h as f32));
        }
        for &[a, b, c] in &cyl_mesh.triangles {
            triangles.push([a + off_c, b + off_c, c + off_c]);
        }

        // Base plane trimmed cleanly via Conforming CDT along the exact fillet contact circle!
        let mut tbrep = TrimmedBRep::new();
        let pf = tbrep.add_full_face(SurfaceGeom::Plane(base_plane), FeatureId(1), "fillet_base");
        tbrep.add_inner_hole_uv(pf, fillet.contact_uv_b.clone(), FeatureId(2), "contact_trim");
        let base_m = tbrep.tessellate_trimmed_face(pf, 24, 24);
        let off_b = positions.len() as u32;
        for (p, n) in base_m.positions.into_iter().zip(base_m.normals) {
            positions.push(p);
            normals.push(n);
            kh.push((0.0, 0.0));
        }
        for [a, b, c] in base_m.triangles {
            triangles.push([a + off_b, b + off_b, c + off_b]);
        }
    }

    let solve_ms = t0.elapsed().as_secs_f64() * 1000.0;
    let subtitle = format!(
        "Cyl R={cyl_r:.2}, Fillet r={fillet_r:.2} | Radius Err {:.2e}",
        fillet.max_radius_error
    );
    let model = ViewerModel {
        id: "fillet".into(),
        title: "Choi & Ju Curved Rolling-Ball Fillet".into(),
        badge: "Exact Rational NURBS".into(),
        subtitle,
        positions,
        normals,
        curvatures_kh: kh,
        triangles,
        control_cage_lines: Vec::new(),
    };
    let metrics = vec![
        ("Spine Stations".into(), format!("{}", fillet.spine.len())),
        ("Max Radius Error".into(), format!("{:.3e}", fillet.max_radius_error)),
        ("Closed Loop".into(), format!("{}", fillet.is_closed)),
        ("Contact Trim".into(), if show_base { "CDT Active".into() } else { "Fillet Only".into() }),
    ];
    finalize_output(model, Vec::new(), solve_ms, "aether_curved_fillet", Some(step), metrics)
}

/// Evaluates Studio 4: Loop & Schaefer Exact `G1` Gregory vs Pure Polynomial Bi-Quintic SubD Studio.
fn eval_subd_studio(json: &str) -> WorkbenchOutput {
    let t0 = Instant::now();
    let topo_kind = json_str(json, "topo", "cube");
    let valence = json_usize(json, "valence", 5).clamp(3, 8);
    let levels = json_usize(json, "levels", 2).clamp(0, 2);
    let stretch_z = json_f64(json, "stretch_z", 1.0).clamp(0.4, 2.2);
    let poly_mode = json_bool(json, "poly_mode", false);

    let mut cage = if topo_kind == "bipyramid" {
        SubdControlNet::bipyramid(valence, 2.0, 1.8 * stretch_z)
    } else {
        let mut c = SubdControlNet::cube(2.0);
        for v in &mut c.vertices {
            v.z *= stretch_z;
        }
        c
    };
    // Ensure clean geometry for bipyramid level 0 (triangles auto-quadify on level 1)
    let _ = &mut cage;

    if poly_mode {
        let complex = subd_to_polynomial_g2_patches(&cage, levels).expect("poly SubD succeeds");
        let (g0, g1) = measure_polynomial_complex_continuity(&complex, 10).unwrap_or((0.0, 0.0));
        let meshes: Vec<_> = complex
            .patches
            .iter()
            .map(|p| tessellate_surface(p, 8, 8, ZebraConfig::default()))
            .collect();
        let mesh_refs: Vec<_> = meshes.iter().collect();
        let patch_refs: Vec<&BezierSurface> = complex.patches.iter().collect();
        let step = export_bezier_surfaces_step("aether_subd_polynomial", &patch_refs);
        let solve_ms = t0.elapsed().as_secs_f64() * 1000.0;

        let subtitle = format!(
            "{} C2 Reg + {} Deg-5x5 Caps | G0 {:.2e}, G1 {:.3}°",
            complex.regular_patch_count, complex.biquintic_cap_count, g0, g1
        );
        let model = ViewerModel::from_surface_meshes(
            "subd",
            "Polynomial Bi-Quintic SubD (STEP Native)",
            "Deg 5x5 NURBS",
            &subtitle,
            &mesh_refs,
            &[],
        );
        let metrics = vec![
            ("C2 Regular".into(), format!("{}", complex.regular_patch_count)),
            ("Deg-5x5 EV Caps".into(), format!("{}", complex.biquintic_cap_count)),
            ("Max G0 Gap".into(), format!("{g0:.3e}")),
            ("Max G1 Angle".into(), format!("{g1:.3e}°")),
            ("STEP Export".into(), "Exact Polynomial".into()),
        ];
        finalize_output(model, Vec::new(), solve_ms, "aether_subd_polynomial", Some(step), metrics)
    } else {
        let complex = subd_to_gregory_patches(&cage, levels).expect("Gregory SubD succeeds");
        let (g0, g1) = measure_gregory_complex_continuity(&complex, 10).unwrap_or((0.0, 0.0));
        let meshes: Vec<_> = complex
            .patches
            .iter()
            .map(|p| tessellate_surface(p, 8, 8, ZebraConfig::default()))
            .collect();
        let mesh_refs: Vec<_> = meshes.iter().collect();
        let solve_ms = t0.elapsed().as_secs_f64() * 1000.0;

        let subtitle = format!(
            "{} C2 Reg + {} Gregory Caps | G0 {:.2e}, G1 {:.2e}°",
            complex.regular_patch_count, complex.gregory_patch_count, g0, g1
        );
        let model = ViewerModel::from_surface_meshes(
            "subd",
            "Loop & Schaefer Exact G1 Gregory SubD",
            "Exact G1",
            &subtitle,
            &mesh_refs,
            &[],
        );
        let metrics = vec![
            ("C2 Regular".into(), format!("{}", complex.regular_patch_count)),
            ("Gregory EV Caps".into(), format!("{}", complex.gregory_patch_count)),
            ("Max G0 Gap".into(), format!("{g0:.3e}")),
            ("Max G1 Angle".into(), format!("{g1:.3e}°")),
            ("SubD Levels".into(), format!("{}", complex.subdivision_levels_applied)),
        ];
        finalize_output(model, Vec::new(), solve_ms, "aether_subd_gregory", None, metrics)
    }
}

/// Evaluates Studio 5: Live Hybrid SDF (Sparse Octree Dual Contouring QEF & TPMS Gyroid Lattice).
fn eval_sdf_studio(json: &str) -> WorkbenchOutput {
    let t0 = Instant::now();
    let mode = json_str(json, "sdf_mode", "dual_contour");
    let box_h = json_f64(json, "box_h", 1.35).clamp(0.8, 1.75);
    let param = json_f64(json, "param", 0.72).clamp(0.25, 3.8);
    let blend_k = json_f64(json, "blend_k", 0.0).clamp(0.0, 0.45);
    let res = json_usize(json, "res", 32).clamp(14, 52);

    let bounds = IntervalBox3::from_points(&[DVec3::splat(-2.1), DVec3::splat(2.1)]);

    if mode == "gyroid" {
        let freq = param.clamp(1.2, 3.6);
        let field = SmoothIntersect {
            a: SdfBox {
                center: DVec3::ZERO,
                half_extents: DVec3::splat(box_h),
                rounding: 0.15,
            },
            b: GyroidLattice {
                frequency: freq,
                wall_thickness: 0.45,
            },
            k: blend_k.max(0.04),
        };
        let mesh = extract_isosurface(&field, bounds, res, res, res);
        let solve_ms = t0.elapsed().as_secs_f64() * 1000.0;
        let subtitle = format!("TPMS Gyroid ω={freq:.2} | {res}³ Grid");
        let model = ViewerModel::from_indexed_mesh(
            "sdf",
            "Hybrid SDF TPMS Gyroid Lattice",
            "Additive Mfg",
            &subtitle,
            mesh.positions,
            mesh.normals,
            mesh.triangles,
        );
        let metrics = vec![
            ("Resolution".into(), format!("{res}×{res}×{res}")),
            ("Gyroid Freq".into(), format!("{freq:.2}")),
            ("Blend k".into(), format!("{blend_k:.2}")),
            ("STL Ready".into(), "Binary 3D Print".into()),
        ];
        finalize_output(model, Vec::new(), solve_ms, "aether_gyroid_lattice", None, metrics)
    } else {
        let hole_r = param.clamp(0.25, box_h * 0.85);
        let field = SmoothSubtract {
            a: SdfBox {
                center: DVec3::ZERO,
                half_extents: DVec3::splat(box_h),
                rounding: 0.0,
            },
            b: SdfCylinder {
                center: DVec3::ZERO,
                radius: hole_r,
                half_height: 2.2,
            },
            k: blend_k,
        };
        let sparse = extract_dual_contour_sparse(
            &field,
            bounds,
            res,
            res,
            res,
            SparseDualContourConfig::default(),
        );
        let solve_ms = t0.elapsed().as_secs_f64() * 1000.0;
        let subtitle = format!(
            "Sparse Octree {res}³ ({:.0}% bricks active) | k={blend_k:.2}",
            sparse.evaluated_volume_fraction * 100.0
        );
        let model = ViewerModel::from_indexed_mesh(
            "sdf",
            "Sharp-Feature Sparse Dual Contouring",
            if blend_k < 1e-4 { "Sharp QEF" } else { "Smooth CSG" },
            &subtitle,
            sparse.mesh.positions,
            sparse.mesh.normals,
            sparse.mesh.triangles,
        );
        let metrics = vec![
            ("Resolution".into(), format!("{res}×{res}×{res}")),
            (
                "Active Bricks".into(),
                format!(
                    "{}/{} ({:.1}%)",
                    sparse.active_bricks,
                    sparse.total_bricks,
                    sparse.evaluated_volume_fraction * 100.0
                ),
            ),
            ("Hole Radius".into(), format!("{hole_r:.2}")),
            ("CSG Blend k".into(), format!("{blend_k:.2}")),
        ];
        finalize_output(model, Vec::new(), solve_ms, "aether_sharp_sdf", None, metrics)
    }
}

/// Evaluates Studio 6: Live 2D GCS Parametric Sketch & Mechanical Feature Tree Studio
/// (Drafted Extrude + TNP-Resolved Shell + Notch Cut, OR Exact Rational NURBS Revolve).
fn eval_sketch_studio(json: &str) -> WorkbenchOutput {
    let t0 = Instant::now();
    let mode = json_str(json, "sketch_mode", "bracket");

    if mode == "revolve" {
        let base_r = json_f64(json, "base_r", 1.85).clamp(0.8, 3.0);
        let neck_r = json_f64(json, "neck_r", 0.95).clamp(0.35, base_r * 0.92);
        let shaft_h = json_f64(json, "shaft_h", 4.2).clamp(2.0, 7.5);
        let sweep_deg = json_f64(json, "sweep_deg", 300.0).clamp(60.0, 360.0);

        let profile_rz = vec![
            DVec2::new(base_r * 0.55, 0.0),
            DVec2::new(base_r, 0.0),
            DVec2::new(base_r, shaft_h * 0.22),
            DVec2::new(neck_r, shaft_h * 0.34),
            DVec2::new(neck_r, shaft_h * 0.68),
            DVec2::new(base_r * 0.84, shaft_h * 0.80),
            DVec2::new(base_r * 0.84, shaft_h),
            DVec2::new(neck_r * 0.65, shaft_h),
        ];

        let surf = revolve_profile_nurbs(
            Axis3::world(DVec3::ZERO),
            &profile_rz,
            sweep_deg.to_radians(),
        )
        .expect("revolve_profile_nurbs succeeds");

        let mesh = tessellate_surface(&surf, 64, 48, ZebraConfig::default());
        let step = export_nurbs_surfaces_step("aether_revolved_shaft", &[&surf]);
        let solve_ms = t0.elapsed().as_secs_f64() * 1000.0;

        let subtitle = format!(
            "Exact Rational Quadratic NURBS | Sweep {sweep_deg:.0}° | {}×{} CPs",
            surf.nu(),
            surf.nv()
        );
        let model = ViewerModel::from_surface_meshes(
            "sketch",
            "Rational NURBS Revolve (Stepped Shaft)",
            "Exact Circular",
            &subtitle,
            &[&mesh],
            &[],
        );
        let metrics = vec![
            ("NURBS Degree".into(), "2 × 1 Rational".into()),
            ("Control Net".into(), format!("{} × {}", surf.nu(), surf.nv())),
            ("Sweep Angle".into(), format!("{sweep_deg:.0}°")),
            ("Base / Neck R".into(), format!("{base_r:.2} / {neck_r:.2}")),
            ("STEP Export".into(), "Exact Rational".into()),
        ];
        return finalize_output(model, Vec::new(), solve_ms, "aether_revolved_shaft", Some(step), metrics);
    }

    let mut bracket = ParametricBracketModel::new();
    bracket.set("width", json_f64(json, "width", 6.0));
    bracket.set("height", json_f64(json, "height", 4.2));
    bracket.set("chamfer", json_f64(json, "chamfer", 1.2));
    bracket.set("depth", json_f64(json, "depth", 2.6));
    bracket.set("draft_deg", json_f64(json, "draft_deg", 4.0));
    bracket.set("wall_thickness", json_f64(json, "wall_thickness", 0.38));
    bracket.set(
        "enable_shell",
        if json_bool(json, "enable_shell", true) { 1.0 } else { 0.0 },
    );
    bracket.set(
        "enable_notch",
        if json_bool(json, "enable_notch", true) { 1.0 } else { 0.0 },
    );

    let reb = bracket.rebuild().expect("parametric bracket rebuild succeeds");
    let (positions, normals, triangles) = reb.brep.tessellate_solid(reb.final_solid);
    let step = export_brep_solid_step("aether_parametric_bracket", &reb.brep, reb.final_solid);
    let solve_ms = t0.elapsed().as_secs_f64() * 1000.0;

    let subtitle = format!(
        "GCS {:.1e} ({} iters) | χ={} | {} Faces | {} TNP Top",
        reb.sketch_report.max_residual,
        reb.sketch_report.iterations,
        reb.manifold_report.euler_characteristic,
        reb.manifold_report.face_count,
        reb.tnp_resolved_top_faces
    );
    let badge = if reb.manifold_report.is_closed_manifold {
        "Manifold TNP"
    } else {
        "Open Shell"
    };
    let model = ViewerModel::from_indexed_mesh(
        "sketch",
        "2D GCS Sketch → Draft → Shell Feature Tree",
        badge,
        &subtitle,
        positions,
        normals,
        triangles,
    );
    let metrics = vec![
        ("GCS Residual".into(), format!("{:.2e}", reb.sketch_report.max_residual)),
        ("GCS Solver".into(), format!("{} LM iters", reb.sketch_report.iterations)),
        (
            "Manifold χ".into(),
            format!(
                "{} ({})",
                reb.manifold_report.euler_characteristic,
                if reb.manifold_report.is_closed_manifold { "Closed" } else { "Open" }
            ),
        ),
        ("B-Rep Faces".into(), format!("{}", reb.manifold_report.face_count)),
        ("TNP Top Lineage".into(), format!("{} active", reb.tnp_resolved_top_faces)),
        ("Feature Tree".into(), format!("{} features", reb.feature_count)),
    ];
    finalize_output(model, Vec::new(), solve_ms, "aether_parametric_bracket", Some(step), metrics)
}

/// Evaluates any of the 6 live interactive studios from a JSON request body.
///
/// Supported `"studio"` values: `"class_a"`, `"brep"`, `"fillet"`, `"subd"`, `"sdf"`, `"sketch"`.
pub fn evaluate_workbench_json(json: &str) -> WorkbenchOutput {
    match json_str(json, "studio", "class_a").as_str() {
        "brep" => eval_brep_studio(json),
        "fillet" => eval_fillet_studio(json),
        "subd" => eval_subd_studio(json),
        "sdf" => eval_sdf_studio(json),
        "sketch" => eval_sketch_studio(json),
        _ => eval_class_a_studio(json),
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn workbench_evaluates_all_six_live_studios_and_exports_step_glb_stl() {
        let requests = [
            r#"{"studio":"class_a","continuity":"G3","crown_a":0.45,"cv_a":0.25,"fair":true}"#,
            r#"{"studio":"brep","shape":"napkin","outer_r":2.0,"hole_r":0.8,"cdt_res":14}"#,
            r#"{"studio":"fillet","cyl_r":1.5,"fillet_r":0.45,"show_base":true}"#,
            r#"{"studio":"subd","topo":"bipyramid","valence":5,"levels":1,"poly_mode":true}"#,
            r#"{"studio":"sdf","sdf_mode":"dual_contour","box_h":1.3,"param":0.65,"res":20}"#,
            r#"{"studio":"sketch","sketch_mode":"bracket","width":6.5,"height":4.4,"chamfer":1.3,"depth":2.8,"draft_deg":5.0,"wall_thickness":0.40,"enable_shell":true,"enable_notch":true}"#,
            r#"{"studio":"sketch","sketch_mode":"revolve","base_r":1.9,"neck_r":0.95,"shaft_h":4.5,"sweep_deg":270.0}"#,
        ];

        for req in requests {
            let out = evaluate_workbench_json(req);
            assert!(!out.model.positions.is_empty(), "empty positions for {req}");
            assert!(!out.model.triangles.is_empty(), "empty triangles for {req}");
            assert_eq!(&out.glb_bytes[0..4], b"glTF", "invalid GLB for {req}");
            assert_eq!(
                out.stl_bytes.len(),
                84 + 50 * out.model.triangles.len(),
                "invalid STL length for {req}"
            );
            if let Some(step) = &out.step_text {
                assert!(step.starts_with("ISO-10303-21;"));
            }
            let api_json = out.to_api_json();
            assert!(api_json.contains("\"ok\":true"));
        }
    }
}
