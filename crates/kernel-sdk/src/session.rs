use std::collections::HashMap;
use std::f64::consts::FRAC_PI_2;
use std::fmt;

use kernel_assembly::{ToleranceDimension, analyze_tolerance_stack};
use kernel_brep::{BRep, BooleanOp, FeatureId, ManifoldReport, SolidId, boolean_op};
use kernel_cam::{CamConfig, ToolGeometry, export_toolpath_gcode, generate_25d_pocket_toolpath};
use kernel_class_a::{
    Continuity, SurfaceAlignOptions, SurfaceSeamReport, align_bezier_surface,
    measure_surface_seam,
};
use kernel_fea::{
    FixedSupport, IsotropicMaterial, SimpConfig, consistent_traction_forces, generate_box_tet_mesh,
    run_simp_topology_optimization, solve_linear_static,
};
use kernel_geom::{BezierSurface, EdgeSide};
use kernel_hlr::{OrthoCamera, ProjectionView, compute_hlr_brep, export_hlr_svg};
use kernel_io::{
    StepImportResult, export_bezier_surfaces_step, export_brep_solid_step, import_step_ap242,
};
use kernel_math::{DVec2, DVec3};
use kernel_mesh::compute_brep_mass_properties;
use kernel_sheetmetal::{
    BendDirection, EdgeFlangeSpec, FlangeEdge, SheetMetalParams, SheetMetalPart,
    export_flat_pattern_dxf,
};
use kernel_sketch::eval_formula;

/// Opaque surface handle returned by `AetherSession`.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub struct SurfaceHandle(pub u64);

/// Opaque B-Rep solid handle returned by `AetherSession`.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub struct SolidHandle(pub u64);

/// Error returned by `AetherSession` operations or JSON-RPC commands.
#[derive(Debug, Clone, PartialEq, Eq)]
pub enum SdkError {
    InvalidHandle(u64),
    OperationFailed(String),
    InvalidCommand(String),
}

impl fmt::Display for SdkError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::InvalidHandle(id) => write!(f, "invalid kernel handle {id}"),
            Self::OperationFailed(msg) => write!(f, "kernel operation failed: {msg}"),
            Self::InvalidCommand(msg) => write!(f, "invalid SDK command: {msg}"),
        }
    }
}

impl std::error::Error for SdkError {}

/// High-level, handle-based, zero-`unsafe` SDK facade over all `aether-kernel` subsystems.
/// Suitable for Rust embedding, CLI JSON-RPC piping, WebAssembly JS bridges, and Python/C wrappers.
#[derive(Debug, Default)]
pub struct AetherSession {
    next_id: u64,
    next_feature: u64,
    surfaces: HashMap<SurfaceHandle, BezierSurface>,
    brep: BRep,
    solids: HashMap<SolidHandle, SolidId>,
}

impl AetherSession {
    pub fn new() -> Self {
        Self::default()
    }

    fn alloc_id(&mut self) -> u64 {
        self.next_id += 1;
        self.next_id
    }

    fn next_feat(&mut self) -> FeatureId {
        self.next_feature += 1;
        FeatureId(self.next_feature)
    }

    pub fn insert_bezier_surface(&mut self, surf: BezierSurface) -> SurfaceHandle {
        let h = SurfaceHandle(self.alloc_id());
        self.surfaces.insert(h, surf);
        h
    }

    pub fn get_bezier_surface(&self, h: SurfaceHandle) -> Result<&BezierSurface, SdkError> {
        self.surfaces.get(&h).ok_or(SdkError::InvalidHandle(h.0))
    }

    pub fn align_surfaces(
        &mut self,
        primary: SurfaceHandle,
        primary_edge: EdgeSide,
        secondary: SurfaceHandle,
        secondary_edge: EdgeSide,
        continuity: Continuity,
    ) -> Result<SurfaceHandle, SdkError> {
        let p = self.get_bezier_surface(primary)?.clone();
        let s = self.get_bezier_surface(secondary)?.clone();
        let aligned = align_bezier_surface(
            &p,
            primary_edge,
            &s,
            secondary_edge,
            continuity,
            SurfaceAlignOptions::default(),
        )
        .map_err(|e| SdkError::OperationFailed(e.to_string()))?;
        Ok(self.insert_bezier_surface(aligned))
    }

    pub fn measure_seam(
        &self,
        a: SurfaceHandle,
        edge_a: EdgeSide,
        b: SurfaceHandle,
        edge_b: EdgeSide,
        samples: usize,
    ) -> Result<SurfaceSeamReport, SdkError> {
        let sa = self.get_bezier_surface(a)?;
        let sb = self.get_bezier_surface(b)?;
        Ok(measure_surface_seam(sa, edge_a, sb, edge_b, false, samples))
    }

    pub fn create_box_solid(&mut self, min: DVec3, max: DVec3) -> SolidHandle {
        let feat = self.next_feat();
        let sid = self.brep.create_box(min, max, feat);
        let h = SolidHandle(self.alloc_id());
        self.solids.insert(h, sid);
        h
    }

    pub fn boolean_solid(
        &mut self,
        a: SolidHandle,
        b: SolidHandle,
        op: BooleanOp,
    ) -> Result<SolidHandle, SdkError> {
        let sa = *self.solids.get(&a).ok_or(SdkError::InvalidHandle(a.0))?;
        let sb = *self.solids.get(&b).ok_or(SdkError::InvalidHandle(b.0))?;
        let feat = self.next_feat();
        let res = boolean_op(&mut self.brep, sa, sb, op, feat)
            .ok_or_else(|| SdkError::OperationFailed("boolean operation produced empty solid".into()))?;
        let h = SolidHandle(self.alloc_id());
        self.solids.insert(h, res);
        Ok(h)
    }

    pub fn validate_solid(&self, s: SolidHandle) -> Result<ManifoldReport, SdkError> {
        let sid = *self.solids.get(&s).ok_or(SdkError::InvalidHandle(s.0))?;
        Ok(self.brep.validate_solid(sid))
    }

    pub fn export_solid_step(&self, s: SolidHandle, name: &str) -> Result<String, SdkError> {
        let sid = *self.solids.get(&s).ok_or(SdkError::InvalidHandle(s.0))?;
        Ok(export_brep_solid_step(name, &self.brep, sid))
    }

    pub fn export_surfaces_step(
        &self,
        handles: &[SurfaceHandle],
        name: &str,
    ) -> Result<String, SdkError> {
        let mut refs = Vec::with_capacity(handles.len());
        for &h in handles {
            refs.push(self.get_bezier_surface(h)?);
        }
        Ok(export_bezier_surfaces_step(name, &refs))
    }

    pub fn import_step(&self, step_text: &str) -> Result<StepImportResult, SdkError> {
        import_step_ap242(step_text).map_err(|e| SdkError::OperationFailed(e.to_string()))
    }

    /// Executes a lightweight zero-dependency JSON command string and returns a JSON response.
    ///
    /// Supported verbs (`"op"`):
    /// - `"create_box"` (`min`: `[x,y,z]`, `max`: `[x,y,z]`)
    /// - `"boolean_diff"` (`a`: handle, `b`: handle)
    /// - `"validate_solid"` (`solid`: handle)
    /// - `"mass_properties"` (`solid`: handle, optional `density`)
    /// - `"hlr_svg"` (`solid`: handle, optional `view`: `"iso"|"top"|"front"|"right"`)
    /// - `"sheet_metal_unfold"` (`width`, `length`, `thickness`, `flange_len`, optional `k_factor`)
    /// - `"fea_static_bar"` (`length`, `width`, `traction_pa`)
    /// - `"cam_pocket_gcode"` (`width`, `height`, `depth`, `tool_r`)
    /// - `"tolerance_stack"` (optional `samples`, optional `seed`)
    /// - `"eval_formula"` (`expr`)
    /// - `"topopt_cantilever"` (optional `vol_frac`, optional `iters`)
    /// - `"create_fender_pair"`
    /// - `"align_g3"` (`primary`: handle, `secondary`: handle)
    /// - `"measure_seam"` (`a`: handle, `b`: handle)
    /// - `"stats"`
    pub fn execute_json(&mut self, cmd: &str) -> Result<String, SdkError> {
        let op = extract_json_str(cmd, "op")
            .ok_or_else(|| SdkError::InvalidCommand("missing \"op\" field".into()))?;

        match op.as_str() {
            "stats" => Ok(format!(
                r#"{{"ok":true,"surfaces":{},"solids":{}}}"#,
                self.surfaces.len(),
                self.solids.len()
            )),
            "create_box" => {
                let min = extract_json_vec3(cmd, "min")
                    .ok_or_else(|| SdkError::InvalidCommand("missing \"min\" [x,y,z]".into()))?;
                let max = extract_json_vec3(cmd, "max")
                    .ok_or_else(|| SdkError::InvalidCommand("missing \"max\" [x,y,z]".into()))?;
                let h = self.create_box_solid(min, max);
                Ok(format!(r#"{{"ok":true,"solid":{}}}"#, h.0))
            }
            "boolean_diff" => {
                let a = extract_json_u64(cmd, "a")
                    .ok_or_else(|| SdkError::InvalidCommand("missing \"a\"".into()))?;
                let b = extract_json_u64(cmd, "b")
                    .ok_or_else(|| SdkError::InvalidCommand("missing \"b\"".into()))?;
                let h = self.boolean_solid(SolidHandle(a), SolidHandle(b), BooleanOp::Difference)?;
                let rep = self.validate_solid(h)?;
                Ok(format!(
                    r#"{{"ok":true,"solid":{},"faces":{},"manifold":{},"euler":{}}}"#,
                    h.0, rep.face_count, rep.is_closed_manifold, rep.euler_characteristic
                ))
            }
            "validate_solid" => {
                let s = extract_json_u64(cmd, "solid")
                    .ok_or_else(|| SdkError::InvalidCommand("missing \"solid\"".into()))?;
                let rep = self.validate_solid(SolidHandle(s))?;
                Ok(format!(
                    r#"{{"ok":true,"vertices":{},"edges":{},"faces":{},"euler":{},"manifold":{}}}"#,
                    rep.vertex_count,
                    rep.undirected_edge_count,
                    rep.face_count,
                    rep.euler_characteristic,
                    rep.is_closed_manifold
                ))
            }
            "mass_properties" => {
                let s = extract_json_u64(cmd, "solid")
                    .ok_or_else(|| SdkError::InvalidCommand("missing \"solid\"".into()))?;
                let sid = *self
                    .solids
                    .get(&SolidHandle(s))
                    .ok_or(SdkError::InvalidHandle(s))?;
                let density = extract_json_f64(cmd, "density").unwrap_or(1.0);
                let mp = compute_brep_mass_properties(&self.brep, sid, density);
                Ok(format!(
                    r#"{{"ok":true,"volume":{:.6},"mass":{:.6},"surface_area":{:.6},"centroid":[{:.6},{:.6},{:.6}],"principal_moments":[{:.6},{:.6},{:.6}]}}"#,
                    mp.volume,
                    mp.mass,
                    mp.surface_area,
                    mp.centroid.x,
                    mp.centroid.y,
                    mp.centroid.z,
                    mp.principal_moments[0],
                    mp.principal_moments[1],
                    mp.principal_moments[2],
                ))
            }
            "hlr_svg" => {
                let s = extract_json_u64(cmd, "solid")
                    .ok_or_else(|| SdkError::InvalidCommand("missing \"solid\"".into()))?;
                let sid = *self
                    .solids
                    .get(&SolidHandle(s))
                    .ok_or(SdkError::InvalidHandle(s))?;
                let view_str = extract_json_str(cmd, "view").unwrap_or_else(|| "iso".into());
                let view = match view_str.as_str() {
                    "top" => ProjectionView::Top,
                    "front" => ProjectionView::Front,
                    "right" => ProjectionView::Right,
                    _ => ProjectionView::Isometric,
                };
                let drawing = compute_hlr_brep(&self.brep, sid, &OrthoCamera::preset(view));
                let svg = export_hlr_svg(&drawing, 800.0, 600.0);
                Ok(format!(
                    r#"{{"ok":true,"visible_edges":{},"hidden_edges":{},"svg_bytes":{}}}"#,
                    drawing.visible_count(),
                    drawing.hidden_count(),
                    svg.len()
                ))
            }
            "sheet_metal_unfold" => {
                let width = extract_json_f64(cmd, "width").unwrap_or(40.0);
                let length = extract_json_f64(cmd, "length").unwrap_or(25.0);
                let thickness = extract_json_f64(cmd, "thickness").unwrap_or(2.0);
                let flange_len = extract_json_f64(cmd, "flange_len").unwrap_or(12.0);
                let k_factor = extract_json_f64(cmd, "k_factor").unwrap_or(0.45);
                let params = SheetMetalParams {
                    thickness,
                    default_bend_radius: thickness,
                    k_factor,
                    relief_width: thickness * 0.75,
                    relief_depth: thickness,
                };
                let mut part = SheetMetalPart::new("rpc_bracket", width, length, params);
                let base = part.base_tab();
                part.add_flange(EdgeFlangeSpec {
                    name: "flange_1".into(),
                    parent: base,
                    edge: FlangeEdge::PosX,
                    angle_rad: FRAC_PI_2,
                    inner_radius: thickness,
                    flat_leg_length: flange_len,
                    span_along_edge: None,
                    direction: BendDirection::Up,
                })
                .map_err(|e| SdkError::OperationFailed(e.to_string()))?;
                let flat = part.unfold_flat_pattern();
                let dxf = export_flat_pattern_dxf(&flat);
                Ok(format!(
                    r#"{{"ok":true,"bend_count":{},"flat_area":{:.4},"dxf_bytes":{}}}"#,
                    flat.bend_lines.len(),
                    flat.total_area,
                    dxf.len()
                ))
            }
            "fea_static_bar" => {
                let length = extract_json_f64(cmd, "length").unwrap_or(1.0);
                let width = extract_json_f64(cmd, "width").unwrap_or(0.1);
                let traction_pa = extract_json_f64(cmd, "traction_pa").unwrap_or(10.0e6);
                let mesh = generate_box_tet_mesh(DVec3::ZERO, DVec3::new(length, width, width), 6, 2, 2);
                let supports: Vec<FixedSupport> = mesh
                    .nodes_where(|p| p.x < 1e-9)
                    .into_iter()
                    .map(FixedSupport::clamp_all)
                    .collect();
                let forces = consistent_traction_forces(
                    &mesh,
                    |p| (p.x - length).abs() < 1e-9,
                    DVec3::new(traction_pa, 0.0, 0.0),
                );
                let res = solve_linear_static(
                    &mesh,
                    IsotropicMaterial::STRUCTURAL_STEEL,
                    &supports,
                    &forces,
                )
                .map_err(|e| SdkError::OperationFailed(e.to_string()))?;
                Ok(format!(
                    r#"{{"ok":true,"converged":{},"elements":{},"max_displacement":{:.6e},"max_von_mises":{:.6e}}}"#,
                    res.converged,
                    mesh.tets.len(),
                    res.max_displacement,
                    res.max_von_mises
                ))
            }
            "cam_pocket_gcode" => {
                let width = extract_json_f64(cmd, "width").unwrap_or(30.0);
                let height = extract_json_f64(cmd, "height").unwrap_or(20.0);
                let depth = extract_json_f64(cmd, "depth").unwrap_or(4.0).abs();
                let tool_r = extract_json_f64(cmd, "tool_r").unwrap_or(2.0);
                let pocket = vec![
                    DVec2::new(0.0, 0.0),
                    DVec2::new(width, 0.0),
                    DVec2::new(width, height),
                    DVec2::new(0.0, height),
                ];
                let tool = ToolGeometry::FlatEndMill {
                    radius: tool_r,
                    flute_length: depth * 2.0 + 4.0,
                };
                let cfg = CamConfig {
                    stepdown: (depth * 0.5).max(0.5),
                    stepover: tool_r * 1.4,
                    ..CamConfig::default()
                };
                let tp = generate_25d_pocket_toolpath(
                    "rpc_pocket",
                    &pocket,
                    &[],
                    0.0,
                    -depth,
                    tool,
                    cfg,
                );
                let gcode = export_toolpath_gcode(&tp, cfg);
                Ok(format!(
                    r#"{{"ok":true,"cut_length":{:.3},"move_count":{},"gcode_lines":{},"gcode_bytes":{}}}"#,
                    tp.total_cut_length,
                    tp.moves.len(),
                    gcode.lines().count(),
                    gcode.len()
                ))
            }
            "tolerance_stack" => {
                let samples = extract_json_u64(cmd, "samples").unwrap_or(4000) as usize;
                let seed = extract_json_u64(cmd, "seed").unwrap_or(42);
                let dims = [
                    ToleranceDimension::symmetric("housing_slot", 50.0, 0.15, 1.0),
                    ToleranceDimension::symmetric("gear_a", 20.0, 0.06, -1.0),
                    ToleranceDimension::symmetric("gear_b", 29.5, 0.08, -1.0),
                ];
                let rep = analyze_tolerance_stack(&dims, Some((0.10, 0.90)), samples, seed);
                Ok(format!(
                    r#"{{"ok":true,"nominal_gap":{:.6},"worst_case_min":{:.6},"worst_case_max":{:.6},"rss_std_dev":{:.6},"mc_std_dev":{:.6},"yield_pct":{:.3}}}"#,
                    rep.nominal_gap,
                    rep.worst_case_min,
                    rep.worst_case_max,
                    rep.rss_std_dev,
                    rep.mc_std_dev,
                    rep.yield_pct
                ))
            }
            "eval_formula" => {
                let expr = extract_json_str(cmd, "expr")
                    .ok_or_else(|| SdkError::InvalidCommand("missing \"expr\"".into()))?;
                let val = eval_formula(&expr, &HashMap::new())
                    .map_err(|e| SdkError::OperationFailed(e.to_string()))?;
                Ok(format!(r#"{{"ok":true,"value":{val:.12}}}"#))
            }
            "topopt_cantilever" => {
                let vol_frac = extract_json_f64(cmd, "vol_frac").unwrap_or(0.40);
                let iters = extract_json_u64(cmd, "iters").unwrap_or(8) as usize;
                let (nx, ny, nz) = (8, 3, 3);
                let cfg = SimpConfig {
                    volume_fraction: vol_frac,
                    iterations: iters,
                    ..SimpConfig::default()
                };
                let top = run_simp_topology_optimization(
                    nx,
                    ny,
                    nz,
                    DVec3::ZERO,
                    DVec3::new(8.0, 3.0, 3.0),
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
                .map_err(|e| SdkError::OperationFailed(e.to_string()))?;
                let mesh = top.extract_smooth_mesh(0.5, 16, 8, 8);
                Ok(format!(
                    r#"{{"ok":true,"initial_compliance":{:.6},"final_compliance":{:.6},"realized_volume_fraction":{:.6},"mesh_triangles":{}}}"#,
                    top.initial_compliance,
                    top.final_compliance,
                    top.realized_volume_fraction,
                    mesh.triangles.len()
                ))
            }
            "create_fender_pair" => {
                let make = |x_off: f64, du: usize, crown: f64| {
                    let mut grid = Vec::new();
                    for i in 0..=du {
                        let u = i as f64 / du as f64;
                        for j in 0..=5 {
                            let v = j as f64 / 5.0;
                            let x = x_off + 6.0 * u;
                            let y = 4.5 * v;
                            let z = 0.75 * (u * std::f64::consts::PI * 0.65).sin()
                                + 0.40 * (v * std::f64::consts::PI).sin()
                                + crown * (u * (1.0 - u) * v * (1.0 - v));
                            grid.push(DVec3::new(x, y, z));
                        }
                    }
                    BezierSurface::new(du, 5, grid).expect("valid Bezier")
                };
                let h1 = self.insert_bezier_surface(make(0.0, 5, 0.35));
                let h2 = self.insert_bezier_surface(make(6.4, 7, -0.80));
                Ok(format!(r#"{{"ok":true,"primary":{},"secondary":{}}}"#, h1.0, h2.0))
            }
            "align_g3" => {
                let p = extract_json_u64(cmd, "primary")
                    .ok_or_else(|| SdkError::InvalidCommand("missing \"primary\"".into()))?;
                let s = extract_json_u64(cmd, "secondary")
                    .ok_or_else(|| SdkError::InvalidCommand("missing \"secondary\"".into()))?;
                let h = self.align_surfaces(
                    SurfaceHandle(p),
                    EdgeSide::U1,
                    SurfaceHandle(s),
                    EdgeSide::U0,
                    Continuity::G3,
                )?;
                let rep = self.measure_seam(SurfaceHandle(p), EdgeSide::U1, h, EdgeSide::U0, 32)?;
                Ok(format!(
                    r#"{{"ok":true,"aligned":{},"max_pos_gap":{:.3e},"max_normal_deg":{:.3e},"satisfies_g3":{}}}"#,
                    h.0,
                    rep.max_position_gap,
                    rep.max_normal_angle_deg,
                    rep.satisfies(Continuity::G3)
                ))
            }
            "measure_seam" => {
                let a = extract_json_u64(cmd, "a")
                    .ok_or_else(|| SdkError::InvalidCommand("missing \"a\"".into()))?;
                let b = extract_json_u64(cmd, "b")
                    .ok_or_else(|| SdkError::InvalidCommand("missing \"b\"".into()))?;
                let rep = self.measure_seam(SurfaceHandle(a), EdgeSide::U1, SurfaceHandle(b), EdgeSide::U0, 32)?;
                Ok(format!(
                    r#"{{"ok":true,"max_pos_gap":{:.3e},"max_normal_deg":{:.3e},"max_curv_diff":{:.3e},"satisfies_g3":{}}}"#,
                    rep.max_position_gap,
                    rep.max_normal_angle_deg,
                    rep.max_cross_curvature_diff,
                    rep.satisfies(Continuity::G3)
                ))
            }
            other => Err(SdkError::InvalidCommand(format!("unknown op '{other}'"))),
        }
    }
}

fn find_json_value<'a>(json: &'a str, key: &str) -> Option<&'a str> {
    let needle = format!("\"{key}\"");
    let pos = json.find(&needle)?;
    let rest = &json[pos + needle.len()..];
    let colon = rest.find(':')?;
    Some(rest[colon + 1..].trim_start())
}

fn extract_json_str(json: &str, key: &str) -> Option<String> {
    let val = find_json_value(json, key)?;
    let inner = val.strip_prefix('"')?;
    let end = inner.find('"')?;
    Some(inner[..end].to_string())
}

fn extract_json_u64(json: &str, key: &str) -> Option<u64> {
    let val = find_json_value(json, key)?;
    let end = val
        .find(|c: char| !c.is_ascii_digit())
        .unwrap_or(val.len());
    val[..end].parse::<u64>().ok()
}

fn extract_json_f64(json: &str, key: &str) -> Option<f64> {
    let val = find_json_value(json, key)?;
    let end = val
        .find(|c: char| {
            !(c.is_ascii_digit() || matches!(c, '.' | '-' | '+' | 'e' | 'E'))
        })
        .unwrap_or(val.len());
    val[..end].parse::<f64>().ok()
}

fn extract_json_vec3(json: &str, key: &str) -> Option<DVec3> {
    let val = find_json_value(json, key)?;
    let inner = val.strip_prefix('[')?;
    let end = inner.find(']')?;
    let parts: Vec<f64> = inner[..end]
        .split(',')
        .filter_map(|s| s.trim().parse::<f64>().ok())
        .collect();
    if parts.len() == 3 {
        Some(DVec3::new(parts[0], parts[1], parts[2]))
    } else {
        None
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn sdk_session_json_rpc_drives_booleans_and_class_a_g3_alignment() {
        let mut sess = AetherSession::new();

        let r1 = sess
            .execute_json(r#"{"op":"create_box","min":[0,0,0],"max":[4,4,4]}"#)
            .unwrap();
        assert!(r1.contains(r#""solid":1"#));
        let r2 = sess
            .execute_json(r#"{"op":"create_box","min":[2,2,2],"max":[5,5,5]}"#)
            .unwrap();
        assert!(r2.contains(r#""solid":2"#));
        let r_diff = sess
            .execute_json(r#"{"op":"boolean_diff","a":1,"b":2}"#)
            .unwrap();
        assert!(r_diff.contains(r#""manifold":true"#));
        assert!(r_diff.contains(r#""euler":2"#));

        let r_fender = sess.execute_json(r#"{"op":"create_fender_pair"}"#).unwrap();
        assert!(r_fender.contains(r#""primary":4"#));
        assert!(r_fender.contains(r#""secondary":5"#));
        let r_g3 = sess
            .execute_json(r#"{"op":"align_g3","primary":4,"secondary":5}"#)
            .unwrap();
        assert!(r_g3.contains(r#""satisfies_g3":true"#));

        let step = sess.export_solid_step(SolidHandle(3), "sdk_diff").unwrap();
        let imp = sess.import_step(&step).unwrap();
        assert_eq!(imp.solids.len(), 1);
    }

    #[test]
    fn sdk_session_json_rpc_drives_all_phase_6_to_10_engineering_subsystems() {
        let mut sess = AetherSession::new();
        let _ = sess
            .execute_json(r#"{"op":"create_box","min":[0,0,0],"max":[4,2,6]}"#)
            .unwrap();

        let r_mp = sess
            .execute_json(r#"{"op":"mass_properties","solid":1,"density":2.5}"#)
            .unwrap();
        assert!(r_mp.contains(r#""volume":48.000000"#) && r_mp.contains(r#""mass":120.000000"#));

        let r_hlr = sess
            .execute_json(r#"{"op":"hlr_svg","solid":1,"view":"iso"}"#)
            .unwrap();
        assert!(r_hlr.contains(r#""ok":true"#) && r_hlr.contains(r#""visible_edges""#));

        let r_sm = sess
            .execute_json(
                r#"{"op":"sheet_metal_unfold","width":40,"length":25,"thickness":2,"flange_len":14}"#,
            )
            .unwrap();
        assert!(r_sm.contains(r#""bend_count":1"#) && r_sm.contains(r#""dxf_bytes""#));

        let r_fea = sess
            .execute_json(r#"{"op":"fea_static_bar","length":1.0,"width":0.1,"traction_pa":1e7}"#)
            .unwrap();
        assert!(r_fea.contains(r#""converged":true"#));

        let r_cam = sess
            .execute_json(
                r#"{"op":"cam_pocket_gcode","width":30,"height":20,"depth":4,"tool_r":2}"#,
            )
            .unwrap();
        assert!(r_cam.contains(r#""ok":true"#) && r_cam.contains(r#""gcode_lines""#));

        let r_tol = sess
            .execute_json(r#"{"op":"tolerance_stack","samples":2000}"#)
            .unwrap();
        assert!(r_tol.contains(r#""nominal_gap":0.500000"#));

        let r_expr = sess
            .execute_json(r#"{"op":"eval_formula","expr":"sqrt(3^2 + 4^2) * cos(rad(60))"}"#)
            .unwrap();
        assert!(r_expr.contains(r#""value":2.500000000000"#));

        let r_top = sess
            .execute_json(r#"{"op":"topopt_cantilever","vol_frac":0.4,"iters":8}"#)
            .unwrap();
        assert!(r_top.contains(r#""ok":true"#) && r_top.contains(r#""mesh_triangles""#));
    }
}
