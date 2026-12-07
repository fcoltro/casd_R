//! Pure-Rust Engineering Workbenches State & Live 3D Viewport Overlay Generator for Aether Studio.
//! Surfaces Phases 6–10 of `aether-kernel` (`kernel-sheetmetal`, `kernel-assembly`, `kernel-hlr`,
//! `kernel-cam`, `kernel-fea`, `kernel-mesh`, `kernel-brep` recognition/mold, `kernel-sketch` formulas,
//! and `kernel-sdk` queries) directly inside the interactive desktop studio.

use std::collections::HashMap;
use std::f64::consts::{FRAC_PI_2, PI};

use eframe::egui::Color32;
use kernel_assembly::{
    Assembly, KinematicSweepReport, Mate3D, PairInterferenceReport, RigidTransform,
    ToleranceDimension, ToleranceStackReport, analyze_tolerance_stack, check_assembly_interference,
    evaluate_kinematic_sweep, export_assembly_step,
};
use kernel_brep::{
    BRep, FeatureId, FeatureRecognitionReport, MoldAnalysisReport, analyze_moldability,
    defeature_brep_solid, recognize_brep_features, split_mold_core_cavity,
};
use kernel_cam::{
    AdditiveConfig, AdditiveSlicePlan, CamConfig, GougeCheckReport, IndexedOrientation,
    IndexedToolpath, InfillPattern, MoveKind, ToolGeometry, Toolpath, export_additive_gcode,
    export_indexed_5axis_gcode, export_toolpath_gcode, generate_25d_pocket_toolpath,
    generate_3axis_parallel_finishing, generate_constant_z_waterline_brep,
    generate_indexed_5axis_finishing, slice_brep_for_3d_printing, verify_toolpath_gouge_free,
};
use kernel_fea::{
    FeaStaticResult, FixedSupport, FixedTemperature, IsotropicMaterial, SimpConfig, Tet10Mesh,
    TetMesh, ThermalMaterial, ThermalResult, TopOptResult, compute_fundamental_frequency_hz,
    compute_tet10_modal_modes, consistent_traction_forces, consistent_traction_forces_tet10,
    generate_box_tet_mesh, generate_brep_tet_mesh, run_simp_topology_optimization,
    solve_linear_static, solve_steady_state_thermal, solve_tet10_static,
};
use kernel_hlr::{
    HlrDrawing, OrthoCamera, ProjectionView, compute_hlr_brep, compute_hlr_trimmed,
    export_hlr_dxf, export_multiview_svg,
};
use kernel_math::{DVec2, DVec3};
use kernel_mesh::{
    MassProperties, MeshDiagnostics, compute_mass_properties, inspect_mesh, min_triangle_angle_deg,
    remesh_isotropic, repair_mesh, simplify_mesh_qem,
};
use kernel_sdk::{
    DistanceQueryResult, SectionSlice, section_slice_mesh, shortest_distance_meshes,
};
use kernel_sheetmetal::{
    BendDirection, EdgeFlangeSpec, FlangeEdge, FlatPattern2D, NestPart2D, NestingReport,
    SheetMetalParams, SheetMetalPart, din6935_k_factor, export_flat_pattern_dxf,
    export_nested_layout_dxf, nest_parts_on_sheet,
};
use kernel_sketch::ParamSheet;

use crate::camera::MAT4_IDENTITY;
use crate::document::{BodyKind, SceneBody, StudioDoc};
use crate::theme::{ACCENT, GOLD, GREEN, ORANGE, RED, TEAL, VIOLET};
use crate::viewport::{DynamicLineBatch, DynamicPointBatch};

/// Active high-level CAD / CAE / CAM desktop workbench.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub enum ActiveWorkbench {
    #[default]
    Modeling,
    SheetMetal,
    Assembly,
    Drawing,
    Cam,
    Fea,
    Inspect,
}

impl ActiveWorkbench {
    pub const ALL: [Self; 7] = [
        Self::Modeling,
        Self::SheetMetal,
        Self::Assembly,
        Self::Drawing,
        Self::Cam,
        Self::Fea,
        Self::Inspect,
    ];

    pub fn label(self) -> &'static str {
        match self {
            Self::Modeling => "Model",
            Self::SheetMetal => "Sheet Metal",
            Self::Assembly => "Assembly",
            Self::Drawing => "Drawing",
            Self::Cam => "CAM / Print",
            Self::Fea => "FEA / TopOpt",
            Self::Inspect => "Inspect",
        }
    }

    pub fn title(self) -> &'static str {
        match self {
            Self::Modeling => "Direct & NURBS Modeling",
            Self::SheetMetal => "Sheet Metal & 2D Nesting",
            Self::Assembly => "3D Assembly, Kinematics & GD&T",
            Self::Drawing => "Technical Drawings (HLR)",
            Self::Cam => "CNC CAM & 3D Printing Slicer",
            Self::Fea => "FEA, Thermal & Generative TopOpt",
            Self::Inspect => "Inspect, Mold, Defeature & Mesh",
        }
    }

    pub fn accent(self) -> Color32 {
        match self {
            Self::Modeling => ACCENT,
            Self::SheetMetal => TEAL,
            Self::Assembly => GOLD,
            Self::Drawing => VIOLET,
            Self::Cam => ORANGE,
            Self::Fea => RED,
            Self::Inspect => GREEN,
        }
    }

    pub fn shortcut(self) -> &'static str {
        match self {
            Self::Modeling => "Alt+1",
            Self::SheetMetal => "Alt+2",
            Self::Assembly => "Alt+3",
            Self::Drawing => "Alt+4",
            Self::Cam => "Alt+5",
            Self::Fea => "Alt+6",
            Self::Inspect => "Alt+7",
        }
    }
}

/// Display unit system shown in the desktop menu bar and status bar.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub enum LengthUnit {
    #[default]
    Mm,
    Cm,
    M,
    Inch,
}

impl LengthUnit {
    pub const ALL: [Self; 4] = [Self::Mm, Self::Cm, Self::M, Self::Inch];

    pub fn suffix(self) -> &'static str {
        match self {
            Self::Mm => "mm",
            Self::Cm => "cm",
            Self::M => "m",
            Self::Inch => "in",
        }
    }

    pub fn factor(self) -> f64 {
        match self {
            Self::Mm => 1.0,
            Self::Cm => 0.1,
            Self::M => 0.001,
            Self::Inch => 1.0 / 25.4,
        }
    }
}

/// Interactive 2D vector canvas camera (cursor-anchored zoom + pan) shared by the
/// 4-View HLR Technical Drawing and Sheet Metal Flat Pattern / Nesting viewers.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Canvas2DView {
    pub zoom: f32,
    pub pan_x: f32,
    pub pan_y: f32,
}

impl Default for Canvas2DView {
    fn default() -> Self {
        Self {
            zoom: 1.0,
            pan_x: 0.0,
            pan_y: 0.0,
        }
    }
}

impl Canvas2DView {
    pub fn reset(&mut self) {
        *self = Self::default();
    }

    pub fn zoom_by(&mut self, factor: f32, pivot_rel: [f32; 2]) {
        let old = self.zoom;
        let next = (old * factor).clamp(0.25, 16.0);
        let ratio = next / old;
        self.pan_x = pivot_rel[0] - (pivot_rel[0] - self.pan_x) * ratio;
        self.pan_y = pivot_rel[1] - (pivot_rel[1] - self.pan_y) * ratio;
        self.zoom = next;
    }

    pub fn pan_by(&mut self, dx: f32, dy: f32) {
        self.pan_x += dx;
        self.pan_y += dy;
    }
}

/// One row in the interactive `fx` Symbolic Formula Sheet (`ParamSheet`).
#[derive(Debug, Clone)]
pub struct FormulaRow {
    pub name: String,
    pub expr: String,
}

/// Live symbolic equation table powered by `kernel_sketch::ParamSheet`.
#[derive(Debug, Clone)]
pub struct FormulaSheetState {
    pub open: bool,
    pub rows: Vec<FormulaRow>,
    pub evaluated: HashMap<String, f64>,
    pub error: Option<String>,
    pub new_name: String,
    pub new_expr: String,
}

impl Default for FormulaSheetState {
    fn default() -> Self {
        let mut s = Self {
            open: false,
            rows: vec![
                FormulaRow { name: "base_w".into(), expr: "40".into() },
                FormulaRow { name: "base_d".into(), expr: "25".into() },
                FormulaRow { name: "wall_t".into(), expr: "2.0".into() },
                FormulaRow { name: "flange_h".into(), expr: "base_w * sin(rad(30))".into() },
                FormulaRow { name: "bolt_r".into(), expr: "min(wall_t * 1.5, 4.0)".into() },
                FormulaRow { name: "total_span".into(), expr: "base_w + 2 * flange_h".into() },
            ],
            evaluated: HashMap::new(),
            error: None,
            new_name: String::new(),
            new_expr: String::new(),
        };
        s.recompute();
        s
    }
}

impl FormulaSheetState {
    pub fn recompute(&mut self) {
        let mut sheet = ParamSheet::new();
        for row in &self.rows {
            let name = row.name.trim();
            let expr = row.expr.trim();
            if name.is_empty() || expr.is_empty() {
                continue;
            }
            if let Ok(v) = expr.parse::<f64>() {
                sheet.set_value(name, v);
            } else {
                sheet.set_formula(name, expr);
            }
        }
        match sheet.evaluate_all() {
            Ok(vals) => {
                self.evaluated = vals;
                self.error = None;
            }
            Err(e) => {
                self.error = Some(e.to_string());
            }
        }
    }

    /// Evaluates an arbitrary algebraic expression (`=base_w * 0.5`, `wall_t + 1.5`, etc.)
    /// against all current `ParamSheet` variables.
    pub fn eval_expr(&self, expr: &str) -> Result<f64, String> {
        let cleaned = expr.trim().trim_start_matches('=').trim();
        if cleaned.is_empty() {
            return Err("Empty expression".into());
        }
        if let Ok(v) = cleaned.parse::<f64>() {
            return Ok(v);
        }
        let mut sheet = ParamSheet::new();
        for row in &self.rows {
            let name = row.name.trim();
            let ex = row.expr.trim();
            if name.is_empty() || ex.is_empty() {
                continue;
            }
            if let Ok(v) = ex.parse::<f64>() {
                sheet.set_value(name, v);
            } else {
                sheet.set_formula(name, ex);
            }
        }
        sheet.set_formula("__eval_tmp", cleaned);
        let vals = sheet.evaluate_all().map_err(|e| e.to_string())?;
        vals.get("__eval_tmp")
            .copied()
            .filter(|v| v.is_finite())
            .ok_or_else(|| "Expression did not evaluate to a finite number".into())
    }
}

/// Interactive Sheet Metal & 2D True-Shape Nesting workbench state.
#[derive(Debug, Clone)]
pub struct SheetMetalState {
    pub base_width: f64,
    pub base_length: f64,
    pub thickness: f64,
    pub bend_radius: f64,
    pub auto_din_k: bool,
    pub k_factor: f64,
    pub right_flange_len: f64,
    pub left_flange_len: f64,
    pub add_top_hem: bool,
    pub hole_radius: f64,
    pub sheet_w: f64,
    pub sheet_h: f64,
    pub kerf_mm: f64,
    pub flat_pattern: Option<FlatPattern2D>,
    pub nesting: Option<NestingReport>,
    pub preview_open: bool,
    pub show_nesting_tab: bool,
    pub view: Canvas2DView,
    pub last_summary: String,
}

impl Default for SheetMetalState {
    fn default() -> Self {
        Self {
            base_width: 40.0,
            base_length: 25.0,
            thickness: 2.0,
            bend_radius: 2.0,
            auto_din_k: true,
            k_factor: 0.45,
            right_flange_len: 14.0,
            left_flange_len: 10.0,
            add_top_hem: true,
            hole_radius: 3.0,
            sheet_w: 80.0,
            sheet_h: 50.0,
            kerf_mm: 1.0,
            flat_pattern: None,
            nesting: None,
            preview_open: false,
            show_nesting_tab: false,
            view: Canvas2DView::default(),
            last_summary: "Configure flanges and click Fold 3D or Unfold 2D".into(),
        }
    }
}

impl SheetMetalState {
    pub fn build_part(&self) -> Result<SheetMetalPart, String> {
        let k = if self.auto_din_k {
            din6935_k_factor(self.bend_radius, self.thickness)
        } else {
            self.k_factor.clamp(0.1, 0.9)
        };
        let params = SheetMetalParams {
            thickness: self.thickness.clamp(0.2, 12.0),
            default_bend_radius: self.bend_radius.clamp(0.2, 20.0),
            k_factor: k,
            relief_width: (self.thickness * 0.75).max(0.5),
            relief_depth: self.thickness.max(0.8),
        };
        let mut part = SheetMetalPart::new("studio_bracket", self.base_width, self.base_length, params);
        let base = part.base_tab();
        if self.right_flange_len > 0.5 {
            let rf = part
                .add_flange(EdgeFlangeSpec {
                    name: "right_wall".into(),
                    parent: base,
                    edge: FlangeEdge::PosX,
                    angle_rad: FRAC_PI_2,
                    inner_radius: params.default_bend_radius,
                    flat_leg_length: self.right_flange_len,
                    span_along_edge: None,
                    direction: BendDirection::Up,
                })
                .map_err(|e| format!("Right flange error: {e}"))?;
            if self.add_top_hem {
                let _ = part.add_hem("top_hem", rf, FlangeEdge::PosX, 5.0, 1.0, BendDirection::Up);
            }
        }
        if self.left_flange_len > 0.5 {
            let margin = (self.base_length * 0.18).min(5.0);
            part.add_flange(EdgeFlangeSpec {
                name: "mount_tab".into(),
                parent: base,
                edge: FlangeEdge::NegX,
                angle_rad: FRAC_PI_2,
                inner_radius: params.default_bend_radius,
                flat_leg_length: self.left_flange_len,
                span_along_edge: Some((margin, (self.base_length - margin).max(margin + 4.0))),
                direction: BendDirection::Down,
            })
            .map_err(|e| format!("Left flange error: {e}"))?;
        }
        if self.hole_radius > 0.25 {
            part.add_circular_hole(
                base,
                DVec2::new(self.base_width * 0.5, self.base_length * 0.5),
                self.hole_radius.min(self.base_length * 0.35),
                16,
            );
        }
        Ok(part)
    }

    pub fn unfold_now(&mut self) -> Result<String, String> {
        let part = self.build_part()?;
        let flat = part.unfold_flat_pattern();
        let msg = format!(
            "Unfolded flat pattern: {} bends, {} reliefs, area={:.1} mm²",
            flat.bend_lines.len(),
            flat.reliefs.len(),
            flat.total_area
        );
        self.flat_pattern = Some(flat);
        self.last_summary = msg.clone();
        self.preview_open = true;
        self.show_nesting_tab = false;
        Ok(msg)
    }

    pub fn fold_into_doc(&mut self, doc: &mut StudioDoc) -> Result<(u64, String), String> {
        let part = self.build_part()?;
        let flat = part.unfold_flat_pattern();
        let mut brep = BRep::new();
        let solid = part
            .build_folded_brep(&mut brep, 10, FeatureId(1))
            .map_err(|e| format!("Folded 3D B-Rep error: {e}"))?;
        // Scale from mm to studio display units (1:10) so it frames comfortably alongside starter solids
        let scale = 0.1;
        let vids: Vec<_> = brep.vertices.iter().map(|(id, _)| id).collect();
        for vid in vids {
            if let Some(v) = brep.vertices.get_mut(vid) {
                v.point = v.point * scale;
            }
        }
        let vol = brep.solid_volume(solid);
        let id = doc.insert_brep_solid("Sheet Metal Bracket", brep, solid);
        let msg = format!(
            "Folded watertight Sheet Metal B-Rep (#{id}, {} bends, vol={vol:.3})",
            flat.bend_lines.len()
        );
        self.flat_pattern = Some(flat);
        self.last_summary = msg.clone();
        Ok((id, msg))
    }

    pub fn run_nesting(&mut self) -> String {
        let l_shape = vec![
            DVec2::new(0.0, 0.0),
            DVec2::new(22.0, 0.0),
            DVec2::new(22.0, 11.0),
            DVec2::new(11.0, 11.0),
            DVec2::new(11.0, 22.0),
            DVec2::new(0.0, 22.0),
        ];
        let tab = vec![
            DVec2::new(0.0, 0.0),
            DVec2::new(14.0, 0.0),
            DVec2::new(14.0, 9.0),
            DVec2::new(0.0, 9.0),
        ];
        let parts = vec![
            NestPart2D {
                id: "L_Bracket_A".into(),
                contour_ccw: l_shape.clone(),
                allow_rotations_deg: vec![0.0, 90.0, 180.0, 270.0],
            },
            NestPart2D {
                id: "L_Bracket_B".into(),
                contour_ccw: l_shape,
                allow_rotations_deg: vec![0.0, 90.0, 180.0, 270.0],
            },
            NestPart2D {
                id: "Mount_Tab_1".into(),
                contour_ccw: tab.clone(),
                allow_rotations_deg: vec![0.0, 90.0],
            },
            NestPart2D {
                id: "Mount_Tab_2".into(),
                contour_ccw: tab,
                allow_rotations_deg: vec![0.0, 90.0],
            },
        ];
        let rep = nest_parts_on_sheet(&parts, self.sheet_w, self.sheet_h, self.kerf_mm);
        let msg = format!(
            "Nested {}/{} blanks · strip utilization {:.1}% · {} unplaced",
            rep.placements.len(),
            parts.len(),
            rep.strip_utilization * 100.0,
            rep.unplaced.len()
        );
        self.nesting = Some(rep);
        self.last_summary = msg.clone();
        self.preview_open = true;
        self.show_nesting_tab = true;
        msg
    }

    pub fn export_dxf(&self) -> Result<(String, String), String> {
        if self.show_nesting_tab
            && let Some(nest) = &self.nesting
        {
            return Ok(("sheet_nested_layout".into(), export_nested_layout_dxf(nest)));
        }
        if let Some(flat) = &self.flat_pattern {
            Ok(("sheet_flat_pattern".into(), export_flat_pattern_dxf(flat)))
        } else {
            Err("Unfold a flat pattern or run 2D nesting first".into())
        }
    }
}

/// Interactive 3D Assembly, Kinematics & GD&T Tolerance Stack-Up state.
#[derive(Debug, Clone)]
pub struct AssemblyState {
    pub drive_angle_deg: f64,
    pub gear_ratio: f64,
    pub omega_rad_s: f64,
    pub show_overlay: bool,
    pub assembly: Option<Assembly>,
    pub collisions: Vec<PairInterferenceReport>,
    pub sweep: Option<KinematicSweepReport>,
    // 1D Tolerance stack-up parameters
    pub pocket_nom: f64,
    pub pocket_tol: f64,
    pub gear_a_nom: f64,
    pub gear_a_tol: f64,
    pub gear_b_nom: f64,
    pub gear_b_tol: f64,
    pub lsl: f64,
    pub usl: f64,
    pub mc_samples: usize,
    pub tol_report: Option<ToleranceStackReport>,
    pub tol_histogram: Vec<usize>,
    pub hist_open: bool,
    pub last_summary: String,
}

impl Default for AssemblyState {
    fn default() -> Self {
        Self {
            drive_angle_deg: 45.0,
            gear_ratio: -2.0,
            omega_rad_s: 10.0,
            show_overlay: true,
            assembly: None,
            collisions: Vec::new(),
            sweep: None,
            pocket_nom: 50.0,
            pocket_tol: 0.15,
            gear_a_nom: 20.0,
            gear_a_tol: 0.06,
            gear_b_nom: 29.5,
            gear_b_tol: 0.08,
            lsl: 0.10,
            usl: 0.90,
            mc_samples: 10_000,
            tol_report: None,
            tol_histogram: Vec::new(),
            hist_open: false,
            last_summary: "Click Solve Gearbox Assembly or Run Tolerance Stack-Up".into(),
        }
    }
}

impl AssemblyState {
    pub fn solve_gearbox(&mut self) -> String {
        let mut b_base = BRep::new();
        let s_base = b_base.create_box(DVec3::ZERO, DVec3::new(6.0, 4.0, 1.0), FeatureId(1));
        let mut b_gear = BRep::new();
        let s_gear = b_gear
            .create_cylinder(DVec3::ZERO, DVec3::Z, 0.92, 1.0, 20, FeatureId(2))
            .expect("gear cyl");

        let mut asm = Assembly::new("aether_gearbox");
        let p_base = asm.add_part("housing", b_base, s_base);
        let p_gear = asm.add_part("spur_gear", b_gear, s_gear);
        let h = asm.add_instance("housing_1", p_base, RigidTransform::IDENTITY, true);
        let ga = asm.add_instance(
            "gear_a",
            p_gear,
            RigidTransform::from_translation(DVec3::new(1.8, 2.2, 1.4)),
            false,
        );
        let gb = asm.add_instance(
            "gear_b",
            p_gear,
            RigidTransform::from_translation(DVec3::new(4.2, 1.8, 1.4)),
            false,
        );
        asm.add_mate(Mate3D::CoincidentPlanes {
            inst_a: h,
            origin_a: DVec3::new(2.0, 2.0, 1.0),
            normal_a: DVec3::Z,
            inst_b: ga,
            origin_b: DVec3::ZERO,
            normal_b: -DVec3::Z,
            anti_aligned: true,
            offset: 0.0,
        });
        asm.add_mate(Mate3D::ConcentricAxes {
            inst_a: h,
            origin_a: DVec3::new(2.0, 2.0, 1.0),
            axis_a: DVec3::Z,
            inst_b: ga,
            origin_b: DVec3::ZERO,
            axis_b: DVec3::Z,
            aligned: true,
        });
        asm.add_mate(Mate3D::CoincidentPlanes {
            inst_a: h,
            origin_a: DVec3::new(4.0, 2.0, 1.0),
            normal_a: DVec3::Z,
            inst_b: gb,
            origin_b: DVec3::ZERO,
            normal_b: -DVec3::Z,
            anti_aligned: true,
            offset: 0.0,
        });
        asm.add_mate(Mate3D::ConcentricAxes {
            inst_a: h,
            origin_a: DVec3::new(4.0, 2.0, 1.0),
            axis_a: DVec3::Z,
            inst_b: gb,
            origin_b: DVec3::ZERO,
            axis_b: DVec3::Z,
            aligned: true,
        });
        let drive_idx = asm.add_mate(Mate3D::DriveAngle {
            inst: ga,
            local_ref_dir: DVec3::X,
            world_axis: DVec3::Z,
            world_ref_dir: DVec3::X,
            angle_rad: self.drive_angle_deg.to_radians(),
        });
        asm.add_mate(Mate3D::GearRatio {
            inst_a: ga,
            local_ref_a: DVec3::X,
            world_axis_a: DVec3::Z,
            world_ref_a: DVec3::X,
            inst_b: gb,
            local_ref_b: DVec3::X,
            world_axis_b: DVec3::Z,
            world_ref_b: DVec3::X,
            ratio: self.gear_ratio,
            phase_offset: 0.0,
        });

        let rep = asm.solve(60, 1e-10);
        let cols = check_assembly_interference(&asm, 1e-4);
        let sweep = evaluate_kinematic_sweep(
            &asm,
            drive_idx,
            ga,
            DVec3::new(0.92, 0.0, 0.5),
            0.0,
            PI,
            self.omega_rad_s,
            9,
        );
        let hits = cols.iter().filter(|c| c.interfering).count();
        let min_clr = cols
            .iter()
            .filter(|c| c.inst_a != h && c.inst_b != h)
            .map(|c| c.min_clearance)
            .fold(f64::INFINITY, f64::min);
        let msg = format!(
            "SE(3) {} ({} iters, res {:.1e}) · {} hits · gear gap {:.3} · vmax={:.1}",
            if rep.converged { "converged" } else { "unconverged" },
            rep.iterations,
            rep.max_residual,
            hits,
            if min_clr.is_finite() { min_clr } else { 0.0 },
            sweep.max_speed
        );
        self.assembly = Some(asm);
        self.collisions = cols;
        self.sweep = Some(sweep);
        self.last_summary = msg.clone();
        msg
    }

    pub fn run_tolerance_analysis(&mut self) -> String {
        let dims = [
            ToleranceDimension::symmetric("Housing Pocket", self.pocket_nom, self.pocket_tol, 1.0),
            ToleranceDimension::symmetric("Gear A Width", self.gear_a_nom, self.gear_a_tol, -1.0),
            ToleranceDimension::symmetric("Gear B Width", self.gear_b_nom, self.gear_b_tol, -1.0),
        ];
        let rep = analyze_tolerance_stack(&dims, Some((self.lsl, self.usl)), self.mc_samples, 42);
        // Synthesize 24-bin Gaussian distribution curve matching mc_mean & mc_std_dev for clean UI chart
        let bins = 24usize;
        let lo = rep.worst_case_min.min(self.lsl) - 0.05;
        let hi = rep.worst_case_max.max(self.usl) + 0.05;
        let span = (hi - lo).max(1e-6);
        let sig = rep.mc_std_dev.max(1e-6);
        let mut hist = vec![0usize; bins];
        for (i, slot) in hist.iter_mut().enumerate() {
            let x = lo + ((i as f64 + 0.5) / bins as f64) * span;
            let z = (x - rep.mc_mean) / sig;
            *slot = ((-0.5 * z * z).exp() * 1000.0).round() as usize;
        }
        let msg = format!(
            "Gap {:.3} mm · WC [{:.3}, {:.3}] · Cpk {:.2} · Yield {:.2}%",
            rep.nominal_gap,
            rep.worst_case_min,
            rep.worst_case_max,
            rep.cpk.unwrap_or(0.0),
            rep.yield_pct
        );
        self.tol_report = Some(rep);
        self.tol_histogram = hist;
        self.hist_open = true;
        self.last_summary = msg.clone();
        msg
    }

    pub fn export_step(&self) -> Result<(String, String), String> {
        let Some(asm) = &self.assembly else {
            return Err("Solve or load an Assembly first".into());
        };
        Ok(("aether_assembly".into(), export_assembly_step(asm)))
    }
}

/// Interactive 4-View HLR Technical Drawing workbench state.
#[derive(Debug, Clone)]
pub struct DrawingState {
    pub views: Vec<HlrDrawing>,
    pub show_hidden: bool,
    pub preview_open: bool,
    pub view: Canvas2DView,
    pub part_title: String,
    pub last_summary: String,
}

impl Default for DrawingState {
    fn default() -> Self {
        Self {
            views: Vec::new(),
            show_hidden: true,
            preview_open: false,
            view: Canvas2DView::default(),
            part_title: "Aether Part".into(),
            last_summary: "Select a B-Rep or Curved Solid and click Generate 4-View Drawing".into(),
        }
    }
}

impl DrawingState {
    pub fn generate_for_body(&mut self, body: &SceneBody) -> Result<String, String> {
        let presets = [
            ProjectionView::Top,
            ProjectionView::Front,
            ProjectionView::Right,
            ProjectionView::Isometric,
        ];
        let views: Vec<HlrDrawing> = match &body.kind {
            BodyKind::SolidBRep { brep, solid } => presets
                .iter()
                .map(|&pv| compute_hlr_brep(brep, *solid, &OrthoCamera::preset(pv)))
                .collect(),
            BodyKind::CurvedTrimmed { tbrep, solid } => presets
                .iter()
                .map(|&pv| compute_hlr_trimmed(tbrep, solid, &OrthoCamera::preset(pv), 18, 14))
                .collect(),
            _ => {
                return Err(
                    "Select a B-Rep or Curved Solid (or convert a mesh to B-Rep) for HLR drawings"
                        .into(),
                );
            }
        };
        let vis: usize = views.iter().map(HlrDrawing::visible_count).sum();
        let hid: usize = views.iter().map(HlrDrawing::hidden_count).sum();
        let sil: usize = views.iter().map(HlrDrawing::silhouette_count).sum();
        self.part_title = body.name.clone();
        self.views = views;
        self.preview_open = true;
        let msg = format!(
            "HLR 4-View '{}': {} visible, {} hidden, {} silhouettes",
            body.name, vis, hid, sil
        );
        self.last_summary = msg.clone();
        Ok(msg)
    }

    pub fn export_svg(&self) -> Result<(String, String), String> {
        if self.views.is_empty() {
            return Err("Generate a 4-View HLR drawing first".into());
        }
        Ok((
            format!("{}_4view", self.part_title.replace(' ', "_")),
            export_multiview_svg(&self.views, 1200.0, 860.0),
        ))
    }

    pub fn export_dxf(&self) -> Result<(String, String), String> {
        let Some(iso) = self.views.last() else {
            return Err("Generate a 4-View HLR drawing first".into());
        };
        Ok((
            format!("{}_hlr", self.part_title.replace(' ', "_")),
            export_hlr_dxf(iso),
        ))
    }
}

/// Active CAM / Additive sub-mode.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum CamSubMode {
    Pocket25D,
    Surface3Axis,
    Waterline,
    Indexed5Axis,
    Additive3DPrint,
}

/// Interactive CNC CAM & 3D Printing Additive Slicer state.
#[derive(Debug, Clone)]
pub struct CamState {
    pub mode: CamSubMode,
    pub tool_radius: f64,
    pub stepdown: f64,
    pub stepover: f64,
    pub safe_z: f64,
    pub tilt_deg: f64,
    // Additive slicing parameters
    pub layer_height: f64,
    pub infill_gyroid: bool,
    pub infill_density: f64,
    pub active_layer: usize,
    pub show_all_layers: bool,
    pub show_overlay: bool,
    // Results
    pub toolpath: Option<Toolpath>,
    pub indexed: Option<IndexedToolpath>,
    pub gouge: Option<GougeCheckReport>,
    pub additive_plan: Option<AdditiveSlicePlan>,
    pub gcode_preview: String,
    pub last_summary: String,
}

impl Default for CamState {
    fn default() -> Self {
        Self {
            mode: CamSubMode::Surface3Axis,
            tool_radius: 0.35,
            stepdown: 0.5,
            stepover: 0.45,
            safe_z: 5.0,
            tilt_deg: 35.0,
            layer_height: 0.25,
            infill_gyroid: true,
            infill_density: 0.25,
            active_layer: 0,
            show_all_layers: false,
            show_overlay: true,
            toolpath: None,
            indexed: None,
            gouge: None,
            additive_plan: None,
            gcode_preview: String::new(),
            last_summary: "Select a solid and generate CNC toolpaths or 3D Print slices".into(),
        }
    }
}

impl CamState {
    pub fn generate_for_body(&mut self, body: &SceneBody) -> Result<String, String> {
        let c = &body.cache;
        if c.positions.is_empty() || c.triangles.is_empty() {
            return Err("Selected body has no surface triangles for CAM/slicing".into());
        }
        let z_min = c.aabb_min.z;
        let z_max = c.aabb_max.z;
        let cfg = CamConfig {
            safe_z: (z_max + 1.5).max(self.safe_z),
            stepdown: self.stepdown.clamp(0.08, 4.0),
            stepover: self.stepover.clamp(0.08, 4.0),
            ..CamConfig::default()
        };
        self.toolpath = None;
        self.indexed = None;
        self.gouge = None;
        self.additive_plan = None;

        match self.mode {
            CamSubMode::Pocket25D => {
                let pocket = vec![
                    DVec2::new(c.aabb_min.x, c.aabb_min.y),
                    DVec2::new(c.aabb_max.x, c.aabb_min.y),
                    DVec2::new(c.aabb_max.x, c.aabb_max.y),
                    DVec2::new(c.aabb_min.x, c.aabb_max.y),
                ];
                let tool = ToolGeometry::FlatEndMill {
                    radius: self.tool_radius.clamp(0.05, 3.0),
                    flute_length: (z_max - z_min + 2.0).max(2.0),
                };
                let tp = generate_25d_pocket_toolpath(
                    &body.name,
                    &pocket,
                    &[],
                    z_max,
                    z_min,
                    tool,
                    cfg,
                );
                let gcode = export_toolpath_gcode(&tp, cfg);
                let msg = format!(
                    "2.5D Pocket: {} moves · cut {:.1} · est {:.1} min",
                    tp.moves.len(),
                    tp.total_cut_length,
                    tp.estimated_time_min
                );
                self.gcode_preview = gcode;
                self.toolpath = Some(tp);
                self.last_summary = msg.clone();
                Ok(msg)
            }
            CamSubMode::Surface3Axis => {
                let tool = ToolGeometry::BallEndMill {
                    radius: self.tool_radius.clamp(0.05, 3.0),
                    flute_length: (z_max - z_min + 2.0).max(2.0),
                };
                let tp = generate_3axis_parallel_finishing(
                    &body.name,
                    &c.positions,
                    &c.triangles,
                    tool,
                    0.0,
                    0.05,
                    self.stepover.clamp(0.15, 2.0),
                    cfg,
                );
                let gouge = verify_toolpath_gouge_free(&c.positions, &c.triangles, &tp, 0.04);
                let gcode = export_toolpath_gcode(&tp, cfg);
                let msg = format!(
                    "3-Axis Finish: {} moves · cut {:.1} · {}",
                    tp.moves.len(),
                    tp.total_cut_length,
                    if gouge.is_gouge_free {
                        "0 GOUGES (OK)"
                    } else {
                        "GOUGE WARNING"
                    }
                );
                self.gcode_preview = gcode;
                self.toolpath = Some(tp);
                self.gouge = Some(gouge);
                self.last_summary = msg.clone();
                Ok(msg)
            }
            CamSubMode::Waterline => {
                let BodyKind::SolidBRep { brep, solid } = &body.kind else {
                    return Err("Constant-Z Waterline requires a B-Rep solid".into());
                };
                let tool = ToolGeometry::FlatEndMill {
                    radius: self.tool_radius.clamp(0.05, 3.0),
                    flute_length: (z_max - z_min + 2.0).max(2.0),
                };
                let tp = generate_constant_z_waterline_brep(
                    &body.name,
                    brep,
                    *solid,
                    tool,
                    z_max,
                    z_min,
                    cfg.stepdown,
                    cfg,
                );
                let gcode = export_toolpath_gcode(&tp, cfg);
                let msg = format!(
                    "Waterline Z: {} moves · cut {:.1}",
                    tp.moves.len(),
                    tp.total_cut_length
                );
                self.gcode_preview = gcode;
                self.toolpath = Some(tp);
                self.last_summary = msg.clone();
                Ok(msg)
            }
            CamSubMode::Indexed5Axis => {
                let rad = self.tilt_deg.clamp(5.0, 75.0).to_radians();
                let ori = IndexedOrientation::from_tool_axis(
                    "tilt_x",
                    DVec3::new(rad.sin(), 0.0, rad.cos()),
                );
                let tool = ToolGeometry::BallEndMill {
                    radius: self.tool_radius.clamp(0.05, 3.0),
                    flute_length: (z_max - z_min + 2.0).max(2.0),
                };
                let idx = generate_indexed_5axis_finishing(
                    &body.name,
                    &c.positions,
                    &c.triangles,
                    ori,
                    tool,
                    0.0,
                    0.08,
                    self.stepover.clamp(0.2, 2.0),
                    cfg,
                );
                let gcode = export_indexed_5axis_gcode(&idx, cfg);
                let msg = format!(
                    "3+2 5-Axis (A={:.1}°): {} moves · {}",
                    idx.orientation.tilt_a_deg,
                    idx.world_moves.len(),
                    if idx.gouge_report.is_gouge_free {
                        "0 GOUGES (G68.2 OK)"
                    } else {
                        "GOUGE WARNING"
                    }
                );
                self.gouge = Some(idx.gouge_report);
                self.gcode_preview = gcode;
                self.indexed = Some(idx);
                self.last_summary = msg.clone();
                Ok(msg)
            }
            CamSubMode::Additive3DPrint => {
                let BodyKind::SolidBRep { brep, solid } = &body.kind else {
                    return Err("3D Print Slicer currently slices B-Rep solids (convert curved/mesh to B-Rep first)".into());
                };
                let acfg = AdditiveConfig {
                    layer_height: self.layer_height.clamp(0.08, 1.5),
                    infill_pattern: if self.infill_gyroid {
                        InfillPattern::Gyroid
                    } else {
                        InfillPattern::Rectilinear
                    },
                    infill_density: self.infill_density.clamp(0.05, 0.85),
                    ..AdditiveConfig::default()
                };
                let plan = slice_brep_for_3d_printing(brep, *solid, acfg);
                let gcode = export_additive_gcode(&plan, acfg);
                let n_layers = plan.layers.len();
                self.active_layer = n_layers / 2;
                let msg = format!(
                    "Sliced {n_layers} layers · {} overhangs · {} support pillars · {:.1} mm filament",
                    plan.overhang_face_count, plan.support_pillar_count, plan.total_filament_mm
                );
                self.gcode_preview = gcode;
                self.additive_plan = Some(plan);
                self.last_summary = msg.clone();
                Ok(msg)
            }
        }
    }
}

/// Active FEA / Thermal / Topology Optimization sub-mode.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum FeaSubMode {
    StaticModal,
    Thermal,
    TopOpt,
}

/// Interactive 3D FEA, Thermal & Generative SIMP Topology Optimization state.
#[derive(Debug, Clone)]
pub struct FeaState {
    pub mode: FeaSubMode,
    pub material_idx: usize, // 0 = Steel, 1 = Al 6061, 2 = Ti-6Al-4V
    pub use_tet10: bool,
    pub traction_mpa: f64,
    pub temp_cold_k: f64,
    pub temp_hot_k: f64,
    pub simp_vol_frac: f64,
    pub simp_iters: usize,
    pub show_overlay: bool,
    pub deform_scale: f64,
    // Results
    pub tet_mesh: Option<TetMesh>,
    pub static_res: Option<FeaStaticResult>,
    pub modal_freqs_hz: Vec<f64>,
    pub thermal_res: Option<ThermalResult>,
    pub topopt_res: Option<TopOptResult>,
    pub last_summary: String,
}

impl Default for FeaState {
    fn default() -> Self {
        Self {
            mode: FeaSubMode::StaticModal,
            material_idx: 0,
            use_tet10: false,
            traction_mpa: 25.0,
            temp_cold_k: 300.0,
            temp_hot_k: 450.0,
            simp_vol_frac: 0.40,
            simp_iters: 10,
            show_overlay: true,
            deform_scale: 400.0,
            tet_mesh: None,
            static_res: None,
            modal_freqs_hz: Vec::new(),
            thermal_res: None,
            topopt_res: None,
            last_summary: "Select a B-Rep solid to run 3D FEA, Thermal, or Generative SIMP TopOpt".into(),
        }
    }
}

impl FeaState {
    pub fn material(&self) -> IsotropicMaterial {
        match self.material_idx {
            1 => IsotropicMaterial::ALUMINUM_6061,
            2 => IsotropicMaterial::TITANIUM_TI6AL4V,
            _ => IsotropicMaterial::STRUCTURAL_STEEL,
        }
    }

    pub fn material_label(idx: usize) -> &'static str {
        match idx {
            1 => "Aluminum 6061-T6 (69 GPa)",
            2 => "Titanium Ti-6Al-4V (114 GPa)",
            _ => "Structural Steel (200 GPa)",
        }
    }

    pub fn run_static_and_modal(&mut self, body: &SceneBody) -> Result<String, String> {
        let mat = self.material();
        let mesh = match &body.kind {
            BodyKind::SolidBRep { brep, solid } => {
                let diag = (body.cache.aabb_max - body.cache.aabb_min).length().max(0.5);
                generate_brep_tet_mesh(brep, *solid, (diag / 7.5).max(0.25))
                    .ok_or_else(|| "Failed to tetrahedralize selected B-Rep solid".to_string())?
            }
            _ => generate_box_tet_mesh(body.cache.aabb_min, body.cache.aabb_max, 6, 2, 2),
        };
        let x_min = body.cache.aabb_min.x;
        let x_max = body.cache.aabb_max.x;
        let tol = ((x_max - x_min) * 0.03).max(1e-4);
        let traction = DVec3::new(self.traction_mpa * 1.0e6, 0.0, 0.0);

        if self.use_tet10 {
            let t10 = Tet10Mesh::from_tet4(&mesh);
            let supports: Vec<_> = t10
                .nodes_where(|p| (p.x - x_min).abs() < tol)
                .into_iter()
                .map(FixedSupport::clamp_all)
                .collect();
            let forces = consistent_traction_forces_tet10(
                &t10,
                |p| (p.x - x_max).abs() < tol,
                traction,
            );
            let stat = solve_tet10_static(&t10, mat, &supports, &forces)
                .map_err(|e| format!("TET10 FEA failed: {e}"))?;
            let modes = compute_tet10_modal_modes(&t10, mat, &supports, 2, 18)
                .unwrap_or_default();
            let freqs: Vec<f64> = modes.iter().map(|m| m.fundamental_freq_hz).collect();
            let msg = format!(
                "TET10 Static ({} tets): max_u={:.3e} · σ_vM={:.1} MPa · f1={:.1} Hz",
                t10.tets.len(),
                stat.max_displacement,
                stat.max_von_mises / 1.0e6,
                freqs.first().copied().unwrap_or(0.0)
            );
            self.tet_mesh = Some(mesh);
            self.static_res = Some(stat);
            self.modal_freqs_hz = freqs;
            self.last_summary = msg.clone();
            Ok(msg)
        } else {
            let supports: Vec<_> = mesh
                .nodes_where(|p| (p.x - x_min).abs() < tol)
                .into_iter()
                .map(FixedSupport::clamp_all)
                .collect();
            let forces = consistent_traction_forces(
                &mesh,
                |p| (p.x - x_max).abs() < tol,
                traction,
            );
            let stat = solve_linear_static(&mesh, mat, &supports, &forces)
                .map_err(|e| format!("TET4 FEA failed: {e}"))?;
            let modal = compute_fundamental_frequency_hz(&mesh, mat, &supports, 20).ok();
            let freqs = modal.map(|m| vec![m.fundamental_freq_hz]).unwrap_or_default();
            let msg = format!(
                "TET4 Static ({} tets): max_u={:.3e} · σ_vM={:.1} MPa · f1={:.1} Hz",
                mesh.tets.len(),
                stat.max_displacement,
                stat.max_von_mises / 1.0e6,
                freqs.first().copied().unwrap_or(0.0)
            );
            self.tet_mesh = Some(mesh);
            self.static_res = Some(stat);
            self.modal_freqs_hz = freqs;
            self.last_summary = msg.clone();
            Ok(msg)
        }
    }

    pub fn run_thermal(&mut self, body: &SceneBody) -> Result<String, String> {
        let mesh = generate_box_tet_mesh(body.cache.aabb_min, body.cache.aabb_max, 8, 2, 2);
        let x_min = body.cache.aabb_min.x;
        let x_max = body.cache.aabb_max.x;
        let tol = ((x_max - x_min) * 0.03).max(1e-4);
        let mut bcs = Vec::new();
        for ni in mesh.nodes_where(|p| (p.x - x_min).abs() < tol) {
            bcs.push(FixedTemperature {
                node: ni,
                temp_k: self.temp_cold_k,
            });
        }
        for ni in mesh.nodes_where(|p| (p.x - x_max).abs() < tol) {
            bcs.push(FixedTemperature {
                node: ni,
                temp_k: self.temp_hot_k,
            });
        }
        let tmat = match self.material_idx {
            1 => ThermalMaterial::ALUMINUM_6061,
            2 => ThermalMaterial::COPPER,
            _ => ThermalMaterial::STRUCTURAL_STEEL,
        };
        let res = solve_steady_state_thermal(&mesh, tmat, &bcs, 0.0)
            .map_err(|e| format!("Thermal FEA failed: {e}"))?;
        let max_flux = res
            .element_heat_flux
            .iter()
            .map(|q| q.length())
            .fold(0.0_f64, f64::max);
        let msg = format!(
            "Thermal 3D: T=[{:.1}..{:.1}] K · max |q|={:.1} W/m²",
            res.min_temp_k, res.max_temp_k, max_flux
        );
        self.tet_mesh = Some(mesh);
        self.thermal_res = Some(res);
        self.last_summary = msg.clone();
        Ok(msg)
    }

    pub fn run_simp_topopt(&mut self) -> Result<String, String> {
        let (nx, ny, nz) = (10, 4, 4);
        let cfg = SimpConfig {
            volume_fraction: self.simp_vol_frac.clamp(0.20, 0.75),
            iterations: self.simp_iters.clamp(5, 16),
            ..SimpConfig::default()
        };
        let res = run_simp_topology_optimization(
            nx,
            ny,
            nz,
            DVec3::new(-4.0, -1.6, 0.0),
            DVec3::new(4.0, 1.6, 3.2),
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
        .map_err(|e| format!("SIMP TopOpt failed: {e}"))?;
        let drop_pct = (1.0 - res.final_compliance / res.initial_compliance.max(1e-12)) * 100.0;
        let msg = format!(
            "SIMP 3D ({} iters): compliance -{drop_pct:.1}% · vol frac {:.2}",
            res.compliance_history.len(),
            res.realized_volume_fraction
        );
        self.topopt_res = Some(res);
        self.last_summary = msg.clone();
        Ok(msg)
    }

    pub fn insert_topopt_mesh_into_doc(&self, doc: &mut StudioDoc) -> Result<(u64, String), String> {
        let Some(top) = &self.topopt_res else {
            return Err("Run 3D SIMP Topology Optimization first".into());
        };
        let mesh = top.extract_smooth_mesh(0.5, 22, 10, 10);
        let n_tris = mesh.triangles.len();
        let id = doc.insert_polygon_mesh(
            "SIMP Generative Bracket",
            mesh.positions,
            mesh.normals,
            mesh.triangles,
            "3D SIMP TopOpt SDF",
        );
        Ok((id, format!("Inserted smooth organic SIMP bracket (#{id}, {n_tris} tris)")))
    }
}

/// Interactive Inspect, Moldability, Defeaturing & Mesh Processing workbench state.
#[derive(Debug, Clone)]
pub struct InspectState {
    pub density: f64,
    pub mass_props: Option<MassProperties>,
    pub show_principal_axes: bool,
    pub distance_res: Option<DistanceQueryResult>,
    pub section_z: f64,
    pub section_slice: Option<SectionSlice>,
    pub rec_report: Option<FeatureRecognitionReport>,
    pub mold_report: Option<MoldAnalysisReport>,
    pub min_draft_deg: f64,
    pub qem_keep_ratio: f64,
    pub remesh_target_edge: f64,
    pub mesh_diag: Option<MeshDiagnostics>,
    pub min_angle_deg: Option<f64>,
    pub last_summary: String,
}

impl Default for InspectState {
    fn default() -> Self {
        Self {
            density: 7.85,
            mass_props: None,
            show_principal_axes: true,
            distance_res: None,
            section_z: 1.0,
            section_slice: None,
            rec_report: None,
            mold_report: None,
            min_draft_deg: 2.0,
            qem_keep_ratio: 0.35,
            remesh_target_edge: 0.75,
            mesh_diag: None,
            min_angle_deg: None,
            last_summary: "Select 1 body to inspect Mass/Mold/Mesh, or 2 bodies to Measure Distance".into(),
        }
    }
}

impl InspectState {
    pub fn compute_mass(&mut self, body: &SceneBody) -> String {
        let mp = compute_mass_properties(&body.cache.positions, &body.cache.triangles, self.density);
        let msg = format!(
            "Mass {:.2} · Vol {:.3} · Area {:.2} · CoM ({:.2}, {:.2}, {:.2})",
            mp.mass, mp.volume, mp.surface_area, mp.centroid.x, mp.centroid.y, mp.centroid.z
        );
        self.mass_props = Some(mp);
        self.last_summary = msg.clone();
        msg
    }

    pub fn measure_between(&mut self, a: &SceneBody, b: &SceneBody) -> Result<String, String> {
        let res = shortest_distance_meshes(
            &a.cache.positions,
            &a.cache.triangles,
            &b.cache.positions,
            &b.cache.triangles,
        )
        .ok_or_else(|| "Selected bodies have no triangles to measure".to_string())?;
        let msg = format!(
            "Shortest distance '{}' ↔ '{}' = {:.4}",
            a.name, b.name, res.distance
        );
        self.distance_res = Some(res);
        self.last_summary = msg.clone();
        Ok(msg)
    }

    pub fn compute_section(&mut self, body: &SceneBody) -> String {
        let slice = section_slice_mesh(
            &body.cache.positions,
            &body.cache.triangles,
            DVec3::new(0.0, 0.0, self.section_z),
            DVec3::Z,
        );
        let msg = format!(
            "Section Z={:.2}: {} loops · area={:.3}",
            self.section_z,
            slice.loops_3d.len(),
            slice.total_area
        );
        self.section_slice = Some(slice);
        self.last_summary = msg.clone();
        msg
    }

    pub fn analyze_features_and_mold(&mut self, body: &SceneBody) -> Result<String, String> {
        let BodyKind::SolidBRep { brep, solid } = &body.kind else {
            return Err("Feature Recognition & Moldability operate on B-Rep solids".into());
        };
        let rec = recognize_brep_features(brep, *solid);
        let mold = analyze_moldability(brep, *solid, DVec3::Z, self.min_draft_deg);
        let msg = format!(
            "Features: {} chamfers, {} fillets, {} holes · Mold: {} undercuts, {} parting edges",
            rec.chamfer_count,
            rec.fillet_count,
            rec.hole_count,
            if mold.has_undercuts { mold.undercut_faces.len() } else { 0 },
            mold.parting_edges.len()
        );
        self.rec_report = Some(rec);
        self.mold_report = Some(mold);
        self.last_summary = msg.clone();
        Ok(msg)
    }

    pub fn defeature_body(&mut self, doc: &mut StudioDoc, id: u64) -> Result<String, String> {
        let body = doc
            .bodies
            .iter()
            .find(|b| b.id == id)
            .ok_or_else(|| "Select a B-Rep solid first".to_string())?;
        let BodyKind::SolidBRep { brep, solid } = &body.kind else {
            return Err("Defeaturing requires a B-Rep solid".into());
        };
        let mut cloned = brep.clone();
        let (healed, count) = defeature_brep_solid(&mut cloned, *solid, true, true, 1.5, FeatureId(999))
            .map_err(|e| format!("Defeature failed: {e}"))?;
        let msg = format!("Defeatured & healed {count} blend feature(s) cleanly");
        doc.replace_body_brep(id, cloned, healed, msg.clone())?;
        self.last_summary = msg.clone();
        Ok(msg)
    }

    pub fn split_mold_into_doc(&mut self, doc: &mut StudioDoc, id: u64) -> Result<String, String> {
        let body = doc
            .bodies
            .iter()
            .find(|b| b.id == id)
            .ok_or_else(|| "Select a B-Rep solid first".to_string())?;
        let bname = body.name.clone();
        let BodyKind::SolidBRep { brep, solid } = &body.kind else {
            return Err("Mold Core/Cavity split requires a B-Rep solid".into());
        };
        let mut b_cav = brep.clone();
        let (cavity, core) = split_mold_core_cavity(&mut b_cav, *solid, 0.8, 0.5, FeatureId(998))
            .map_err(|e| format!("Core/Cavity split failed: {e}"))?;
        let b_core = b_cav.clone();
        let cid = doc.insert_brep_solid(format!("{bname} (Cavity)"), b_cav, cavity);
        let kid = doc.insert_brep_solid(format!("{bname} (Core)"), b_core, core);
        let msg = format!("Split Mold Cavity (#{cid}) & Core (#{kid}) into scene");
        self.last_summary = msg.clone();
        Ok(msg)
    }

    pub fn inspect_mesh_quality(&mut self, body: &SceneBody) -> String {
        let diag = inspect_mesh(&body.cache.positions, &body.cache.triangles);
        let ang = min_triangle_angle_deg(&body.cache.positions, &body.cache.triangles);
        let msg = format!(
            "Mesh: {} tris · {} · open={} · min_ang={:.1}°",
            diag.triangle_count,
            if diag.is_watertight_manifold { "Watertight" } else { "Open/Non-Manifold" },
            diag.open_boundary_edges,
            ang
        );
        self.mesh_diag = Some(diag);
        self.min_angle_deg = Some(ang);
        self.last_summary = msg.clone();
        msg
    }

    pub fn run_qem_decimate(&mut self, doc: &mut StudioDoc, id: u64) -> Result<String, String> {
        let body = doc
            .bodies
            .iter()
            .find(|b| b.id == id)
            .ok_or_else(|| "Select a body to decimate".to_string())?;
        let (wp, wt, _) = repair_mesh(&body.cache.positions, &body.cache.triangles, 1e-5);
        let target = ((wt.len() as f64) * self.qem_keep_ratio.clamp(0.10, 0.90)).round() as usize;
        let (qp, qt) = simplify_mesh_qem(&wp, &wt, target.max(12));
        let msg = format!("QEM Decimated {} → {} triangles", wt.len(), qt.len());
        doc.replace_body_mesh(id, qp, Vec::new(), qt, "QEM Decimated Mesh", msg.clone())?;
        self.last_summary = msg.clone();
        Ok(msg)
    }

    pub fn run_isotropic_remesh(&mut self, doc: &mut StudioDoc, id: u64) -> Result<String, String> {
        let body = doc
            .bodies
            .iter()
            .find(|b| b.id == id)
            .ok_or_else(|| "Select a body to remesh".to_string())?;
        let (wp, wt, _) = repair_mesh(&body.cache.positions, &body.cache.triangles, 1e-5);
        let (rp, rt) = remesh_isotropic(&wp, &wt, self.remesh_target_edge.clamp(0.15, 4.0), 2);
        let ang = min_triangle_angle_deg(&rp, &rt);
        let msg = format!("Isotropic Remesh: {} → {} tris (min angle {:.1}°)", wt.len(), rt.len(), ang);
        doc.replace_body_mesh(id, rp, Vec::new(), rt, "Botsch-Kobbelt Remesh", msg.clone())?;
        self.min_angle_deg = Some(ang);
        self.last_summary = msg.clone();
        Ok(msg)
    }

    pub fn run_mesh_repair(&mut self, doc: &mut StudioDoc, id: u64) -> Result<String, String> {
        let body = doc
            .bodies
            .iter()
            .find(|b| b.id == id)
            .ok_or_else(|| "Select a body to repair".to_string())?;
        let (rp, rt, diag) = repair_mesh(&body.cache.positions, &body.cache.triangles, 1e-5);
        let msg = format!(
            "Repaired Mesh: {} tris · watertight={} · open={}",
            rt.len(),
            diag.is_watertight_manifold,
            diag.open_boundary_edges
        );
        doc.replace_body_mesh(id, rp, Vec::new(), rt, "Watertight Repaired Mesh", msg.clone())?;
        self.mesh_diag = Some(diag);
        self.last_summary = msg.clone();
        Ok(msg)
    }
}

/// Unified container for all desktop engineering workbenches, overlays, and dialogs.
#[derive(Debug, Default)]
pub struct EngineeringState {
    pub workbench: ActiveWorkbench,
    pub unit: LengthUnit,
    pub shortcuts_open: bool,
    pub about_open: bool,
    pub formulas: FormulaSheetState,
    pub sheet_metal: SheetMetalState,
    pub assembly: AssemblyState,
    pub drawing: DrawingState,
    pub cam: CamState,
    pub fea: FeaState,
    pub inspect: InspectState,
}

impl EngineeringState {
    /// Emits live 3D engineering overlays (CNC toolpaths, additive slicer layers/infill/supports,
    /// FEA tet/deformed wireframes, Assembly wireframe, Principal Inertia Axes, Shortest-Distance
    /// calipers, Section Slice contours, and Mold Parting Lines) directly into the `wgpu` viewport.
    pub fn emit_3d_overlays(
        &self,
        dyn_lines: &mut Vec<DynamicLineBatch>,
        dyn_points: &mut Vec<DynamicPointBatch>,
    ) {
        // 1. CAM CNC Toolpaths & Additive 3D Print Slicer Overlays
        if self.workbench == ActiveWorkbench::Cam && self.cam.show_overlay {
            if let Some(tp) = &self.cam.toolpath {
                let mut rapids = Vec::new();
                let mut cuts = Vec::new();
                let mut prev: Option<DVec3> = None;
                for m in &tp.moves {
                    if let Some(p0) = prev {
                        match m.kind {
                            MoveKind::Rapid => rapids.push([p0, m.target]),
                            MoveKind::LinearCut | MoveKind::Plunge => cuts.push([p0, m.target]),
                        }
                    }
                    prev = Some(m.target);
                }
                if !rapids.is_empty() {
                    dyn_lines.push(DynamicLineBatch {
                        segments: rapids,
                        model: MAT4_IDENTITY,
                        color: [0.22, 0.88, 0.48, 0.55],
                        width_px: 1.2,
                        depth_test: true,
                    });
                }
                if !cuts.is_empty() {
                    dyn_lines.push(DynamicLineBatch {
                        segments: cuts,
                        model: MAT4_IDENTITY,
                        color: [0.18, 0.92, 1.0, 0.95],
                        width_px: 2.0,
                        depth_test: true,
                    });
                }
            }
            if let Some(idx) = &self.cam.indexed {
                let mut segs = Vec::new();
                let mut prev: Option<DVec3> = None;
                for mv in &idx.world_moves {
                    if let Some(p0) = prev
                        && mv.kind != MoveKind::Rapid
                    {
                        segs.push([p0, mv.target]);
                    }
                    prev = Some(mv.target);
                }
                if !segs.is_empty() {
                    dyn_lines.push(DynamicLineBatch {
                        segments: segs,
                        model: MAT4_IDENTITY,
                        color: [1.0, 0.62, 0.18, 0.95],
                        width_px: 2.0,
                        depth_test: true,
                    });
                }
            }
            if let Some(plan) = &self.cam.additive_plan {
                let mut perim_segs = Vec::new();
                let mut infill_segs = Vec::new();
                let mut sup_segs = Vec::new();
                let layer_indices: Vec<usize> = if self.cam.show_all_layers {
                    (0..plan.layers.len()).collect()
                } else if !plan.layers.is_empty() {
                    vec![self.cam.active_layer.min(plan.layers.len() - 1)]
                } else {
                    Vec::new()
                };
                for li in layer_indices {
                    let layer = &plan.layers[li];
                    let z = layer.z;
                    for loop2 in &layer.perimeters {
                        for k in 0..loop2.len() {
                            let a = loop2[k];
                            let b = loop2[(k + 1) % loop2.len()];
                            perim_segs.push([DVec3::new(a.x, a.y, z), DVec3::new(b.x, b.y, z)]);
                        }
                    }
                    for &[a, b] in &layer.infill_segments {
                        infill_segs.push([DVec3::new(a.x, a.y, z), DVec3::new(b.x, b.y, z)]);
                    }
                    for &[a, b] in &layer.support_segments {
                        sup_segs.push([DVec3::new(a.x, a.y, z), DVec3::new(b.x, b.y, z)]);
                    }
                }
                if !perim_segs.is_empty() {
                    dyn_lines.push(DynamicLineBatch {
                        segments: perim_segs,
                        model: MAT4_IDENTITY,
                        color: [1.0, 0.56, 0.16, 1.0],
                        width_px: 2.4,
                        depth_test: false,
                    });
                }
                if !infill_segs.is_empty() {
                    dyn_lines.push(DynamicLineBatch {
                        segments: infill_segs,
                        model: MAT4_IDENTITY,
                        color: [0.22, 0.88, 0.98, 0.90],
                        width_px: 1.6,
                        depth_test: false,
                    });
                }
                if !sup_segs.is_empty() {
                    dyn_lines.push(DynamicLineBatch {
                        segments: sup_segs,
                        model: MAT4_IDENTITY,
                        color: [0.98, 0.80, 0.18, 0.90],
                        width_px: 1.8,
                        depth_test: false,
                    });
                }
            }
        }

        // 2. FEA Tetrahedral Wireframe & Deformed Shape Overlay
        if self.workbench == ActiveWorkbench::Fea && self.fea.show_overlay
            && let Some(mesh) = &self.fea.tet_mesh
        {
            let mut undeformed = Vec::new();
            let mut deformed = Vec::new();
            let disp = self.fea.static_res.as_ref().map(|r| &r.displacements);
            let scale = self.fea.deform_scale;
            for &[a, b, c, d] in &mesh.tets {
                for (u, v) in [(a, b), (b, c), (c, a), (a, d), (b, d), (c, d)] {
                    undeformed.push([mesh.nodes[u], mesh.nodes[v]]);
                    if let Some(ds) = disp
                        && u < ds.len()
                        && v < ds.len()
                    {
                        deformed.push([mesh.nodes[u] + ds[u] * scale, mesh.nodes[v] + ds[v] * scale]);
                    }
                }
            }
            if !undeformed.is_empty() {
                dyn_lines.push(DynamicLineBatch {
                    segments: undeformed,
                    model: MAT4_IDENTITY,
                    color: [0.65, 0.72, 0.85, 0.35],
                    width_px: 1.0,
                    depth_test: true,
                });
            }
            if !deformed.is_empty() {
                dyn_lines.push(DynamicLineBatch {
                    segments: deformed,
                    model: MAT4_IDENTITY,
                    color: [0.98, 0.38, 0.42, 0.88],
                    width_px: 1.5,
                    depth_test: false,
                });
            }
        }

        // 3. Assembly Live Kinematic Wireframe Overlay
        if self.workbench == ActiveWorkbench::Assembly && self.assembly.show_overlay
            && let Some(asm) = &self.assembly.assembly
        {
            for (idx, inst) in asm.instances.iter().enumerate() {
                let part = &asm.parts[inst.part.0];
                let sharp = part.brep.extract_sharp_edges(part.solid, 0.25);
                let segs: Vec<[DVec3; 2]> = sharp
                    .into_iter()
                    .map(|e| [inst.transform.transform_point(e.start), inst.transform.transform_point(e.end)])
                    .collect();
                let col = match idx {
                    0 => [0.55, 0.72, 0.96, 0.90],
                    1 => [0.98, 0.78, 0.18, 1.0],
                    _ => [0.22, 0.90, 0.76, 1.0],
                };
                if !segs.is_empty() {
                    dyn_lines.push(DynamicLineBatch {
                        segments: segs,
                        model: MAT4_IDENTITY,
                        color: col,
                        width_px: 2.2,
                        depth_test: false,
                    });
                }
            }
        }

        // 4. Inspect Overlays: Mass Principal Axes, Shortest Distance Caliper, Section Loops, Mold Parting Line
        if self.workbench == ActiveWorkbench::Inspect {
            if self.inspect.show_principal_axes
                && let Some(mp) = &self.inspect.mass_props
            {
                let c = mp.centroid;
                let len = mp.volume.abs().cbrt().max(0.8) * 0.85;
                let cols = [
                    [0.98, 0.32, 0.36, 1.0],
                    [0.24, 0.92, 0.50, 1.0],
                    [0.26, 0.66, 1.0, 1.0],
                ];
                for k in 0..3 {
                    dyn_lines.push(DynamicLineBatch {
                        segments: vec![[c - mp.principal_axes[k] * len, c + mp.principal_axes[k] * len]],
                        model: MAT4_IDENTITY,
                        color: cols[k],
                        width_px: 2.6,
                        depth_test: false,
                    });
                }
                dyn_points.push(DynamicPointBatch {
                    points: vec![c],
                    color: [1.0, 0.86, 0.20, 1.0],
                    size_px: 12.0,
                });
            }
            if let Some(dist) = &self.inspect.distance_res {
                dyn_lines.push(DynamicLineBatch {
                    segments: vec![[dist.point_a, dist.point_b]],
                    model: MAT4_IDENTITY,
                    color: [0.18, 0.98, 0.82, 1.0],
                    width_px: 3.0,
                    depth_test: false,
                });
                dyn_points.push(DynamicPointBatch {
                    points: vec![dist.point_a, dist.point_b],
                    color: [0.18, 0.98, 0.82, 1.0],
                    size_px: 11.0,
                });
            }
            if let Some(slice) = &self.inspect.section_slice {
                let mut segs = Vec::new();
                for lp in &slice.loops_3d {
                    for k in 0..lp.len() {
                        segs.push([lp[k], lp[(k + 1) % lp.len()]]);
                    }
                }
                if !segs.is_empty() {
                    dyn_lines.push(DynamicLineBatch {
                        segments: segs,
                        model: MAT4_IDENTITY,
                        color: [0.98, 0.26, 0.86, 1.0],
                        width_px: 2.8,
                        depth_test: false,
                    });
                }
            }
            if let Some(mold) = &self.inspect.mold_report
                && !mold.parting_edges.is_empty()
            {
                dyn_lines.push(DynamicLineBatch {
                    segments: mold.parting_edges.clone(),
                    model: MAT4_IDENTITY,
                    color: [1.0, 0.84, 0.14, 1.0],
                    width_px: 3.0,
                    depth_test: false,
                });
            }
        }
    }
}
