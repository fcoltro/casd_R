//! Pure-Rust Engineering Workbenches State & Live 3D Viewport Overlay Generator for Aether Studio.
//! Surfaces Phases 6–10 of `aether-kernel` (`kernel-sheetmetal`, `kernel-assembly`, `kernel-hlr`,
//! `kernel-cam`, `kernel-fea`, `kernel-mesh`, `kernel-brep` recognition/mold, `kernel-sketch` formulas,
//! and `kernel-sdk` queries) directly inside the interactive desktop studio.

use std::collections::{HashMap, HashSet};
use std::f64::consts::{FRAC_PI_2, PI};

use eframe::egui::Color32;
use kernel_assembly::{
    Assembly, KinematicSweepReport, Mate3D, PairInterferenceReport, RigidTransform,
    ToleranceDimension, ToleranceStackReport, analyze_tolerance_stack, check_assembly_interference,
    check_world_meshes_interference, evaluate_kinematic_sweep, export_assembly_step,
};
use kernel_brep::{
    BRep, FeatureId, FeatureRecognitionReport, MoldAnalysisReport, RecognizedFeature, SurfaceGeom,
    analyze_moldability, defeature_brep_solid, recognize_brep_features, recognize_trimmed_features,
    split_mold_core_cavity,
};
use kernel_cam::{
    AdditiveConfig, AdditiveSlicePlan, CamConfig, GougeCheckReport, IndexedOrientation,
    IndexedToolpath, InfillPattern, MoveKind, PostProcessor, SetupOperationProgram, ToolGeometry,
    Toolpath, ToolpathMove, export_additive_gcode, export_indexed_5axis_gcode,
    export_multi_op_setup_gcode, export_toolpath_gcode, generate_25d_pocket_toolpath,
    generate_25d_profile_contour, generate_3axis_parallel_finishing,
    generate_constant_z_waterline_brep, generate_face_milling_toolpath,
    generate_indexed_5axis_finishing, generate_peck_drilling_toolpath, slice_brep_for_3d_printing,
    verify_toolpath_gouge_free,
};
use kernel_class_a::{
    Continuity, DetailedSeamReport, detect_closest_surface_seam, measure_parametric_seam,
};
use kernel_fea::{
    FeaStaticResult, FixedSupport, FixedTemperature, IsotropicMaterial, ModalResult, NodalForce,
    SimpConfig, Tet10Mesh, TetMesh, ThermalMaterial, ThermalResult, TopOptResult,
    compute_tet4_modal_modes, compute_tet10_modal_modes, consistent_traction_forces,
    consistent_traction_forces_tet10, generate_box_tet_mesh, generate_brep_tet_mesh,
    run_simp_topology_optimization, solve_linear_static, solve_steady_state_thermal,
    solve_tet10_static, solve_thermo_mechanical_static,
};
use kernel_geom::{BezierSurface, EdgeSide, NurbsSurface, ParametricSurface};
use kernel_hlr::{
    CenterMark2D, DrawingAnnotations, GdtCallout2D, GdtSymbol, HlrDrawing, LinearDim2D,
    OrthoCamera, ProjectionView, SheetStandard, compute_auto_overall_dims,
    compute_auto_radial_dims, compute_detail_view_2d, compute_hlr_brep, compute_hlr_trimmed,
    compute_section_view_2d, detect_view_center_marks, export_annotated_sheet_dxf,
    export_annotated_sheet_svg,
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
    BendDirection, BendTableRow, EdgeFlangeSpec, FlangeEdge, FlangeId, FlatPattern2D, NestPart2D,
    NestingReport, SheetMetalParams, SheetMetalPart, compute_bend_table, din6935_k_factor,
    export_bend_table_csv, export_flat_pattern_dxf, export_flat_pattern_svg,
    export_nested_layout_dxf, nest_parts_on_sheet,
};
use kernel_sketch::ParamSheet;

use crate::camera::{MAT4_IDENTITY, Mat4, mat4_mul, mat4_translate};
use crate::document::{BodyKind, SceneBody, StudioDoc};
use crate::theme::{ACCENT, GOLD, GREEN, ORANGE, RED, TEAL, VIOLET};
use crate::viewport::{DynamicColorTri, DynamicLineBatch, DynamicPointBatch};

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
/// Industrial sheet-metal material gauge presets `(label, thickness_mm, default_bend_r_mm, k_factor)`.
pub const SHEET_GAUGE_PRESETS: [(&str, f64, f64, f64); 5] = [
    ("16 GA Mild Steel (1.52 mm)", 1.52, 1.52, 0.44),
    ("14 GA Mild Steel (1.90 mm)", 1.90, 2.00, 0.45),
    ("18 GA Stainless 304 (1.22 mm)", 1.22, 1.50, 0.46),
    ("2.0 mm Aluminum 5052-H32", 2.00, 2.00, 0.42),
    ("3.0 mm Aluminum 6061-T6", 3.00, 3.50, 0.45),
];

/// Feature type inside the dynamic Sheet Metal Flange Tree.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum SheetOpKind {
    EdgeFlange,
    Hem180,
    ZJog,
}

impl SheetOpKind {
    pub fn label(self) -> &'static str {
        match self {
            Self::EdgeFlange => "Edge Flange",
            Self::Hem180 => "180° Hem",
            Self::ZJog => "Z-Jog",
        }
    }
}

/// One bend/flange node inside the dynamic Sheet Metal Flange Tree.
#[derive(Debug, Clone)]
pub struct SheetFlangeNode {
    pub id: u64,
    pub name: String,
    pub kind: SheetOpKind,
    pub enabled: bool,
    /// `0` attaches to the root Base Tab; `1..` attaches to an earlier flange node index (`parent_idx - 1`).
    pub parent_idx: usize,
    pub edge: FlangeEdge,
    pub direction: BendDirection,
    pub angle_deg: f64,
    pub leg_len: f64,
    pub jog_return_len: f64,
    pub partial_span: bool,
    pub span_margin: f64,
}

/// Punch cutout type placed in the base tab's local `(u, v)` frame.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum SheetCutoutKind {
    Circle,
    RectWindow,
    ObroundSlot,
}

impl SheetCutoutKind {
    pub fn label(self) -> &'static str {
        match self {
            Self::Circle => "Circle Hole",
            Self::RectWindow => "Rect Window",
            Self::ObroundSlot => "Obround Slot",
        }
    }
}

/// One punch cutout row inside the Sheet Metal workbench.
#[derive(Debug, Clone)]
pub struct SheetCutoutNode {
    pub id: u64,
    pub name: String,
    pub enabled: bool,
    pub kind: SheetCutoutKind,
    pub u_frac: f64,
    pub v_frac: f64,
    /// Radius (for `Circle`) or Length (for `RectWindow` / `ObroundSlot`).
    pub param_a: f64,
    /// Width (for `RectWindow` / `ObroundSlot`).
    pub param_b: f64,
}

/// Active tab inside the floating Sheet Metal 2D Viewer window.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub enum Sheet2DTab {
    #[default]
    FlatPattern,
    NestedSheet,
    BendTable,
}

/// Interactive Sheet Metal Flange Tree, Press-Brake Bend Table & Real-Part 2D Nesting workbench state.
#[derive(Debug, Clone)]
pub struct SheetMetalState {
    pub gauge_idx: usize,
    pub base_width: f64,
    pub base_length: f64,
    pub thickness: f64,
    pub bend_radius: f64,
    pub auto_din_k: bool,
    pub k_factor: f64,
    // Classic quick-edit fields (preserved for backward compatibility & Formula Sheet apply)
    pub right_flange_len: f64,
    pub left_flange_len: f64,
    pub add_top_hem: bool,
    pub hole_radius: f64,
    // Dynamic Flange & Cutout Tree
    pub use_flange_tree: bool,
    pub flange_tree: Vec<SheetFlangeNode>,
    pub cutout_tree: Vec<SheetCutoutNode>,
    next_node_id: u64,
    // Real-Part 2D True-Shape Nesting
    pub sheet_w: f64,
    pub sheet_h: f64,
    pub kerf_mm: f64,
    pub nest_qty: usize,
    pub nest_use_current_part: bool,
    // Computed outputs
    pub flat_pattern: Option<FlatPattern2D>,
    pub bend_table: Vec<BendTableRow>,
    pub nesting: Option<NestingReport>,
    pub preview_open: bool,
    pub show_nesting_tab: bool,
    pub active_2d_tab: Sheet2DTab,
    pub view: Canvas2DView,
    pub last_summary: String,
}

impl Default for SheetMetalState {
    fn default() -> Self {
        let mut s = Self {
            gauge_idx: 3, // 2.0 mm Aluminum 5052-H32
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
            use_flange_tree: false,
            flange_tree: Vec::new(),
            cutout_tree: Vec::new(),
            next_node_id: 1,
            sheet_w: 140.0,
            sheet_h: 90.0,
            kerf_mm: 1.0,
            nest_qty: 3,
            nest_use_current_part: true,
            flat_pattern: None,
            bend_table: Vec::new(),
            nesting: None,
            preview_open: false,
            show_nesting_tab: false,
            active_2d_tab: Sheet2DTab::FlatPattern,
            view: Canvas2DView::default(),
            last_summary: "Configure gauge & flange tree, then Fold 3D or Unfold 2D".into(),
        };
        s.seed_default_tree_from_quick();
        s
    }
}

impl SheetMetalState {
    pub fn effective_k_factor(&self) -> f64 {
        if self.auto_din_k {
            din6935_k_factor(self.bend_radius.clamp(0.2, 20.0), self.thickness.clamp(0.2, 12.0))
        } else {
            self.k_factor.clamp(0.1, 0.9)
        }
    }

    pub fn apply_gauge_preset(&mut self, idx: usize) {
        if let Some(&(_, t, r, k)) = SHEET_GAUGE_PRESETS.get(idx) {
            self.gauge_idx = idx;
            self.thickness = t;
            self.bend_radius = r;
            self.k_factor = k;
        }
    }

    fn alloc_id(&mut self) -> u64 {
        let id = self.next_node_id;
        self.next_node_id += 1;
        id
    }

    fn seed_default_tree_from_quick(&mut self) {
        self.flange_tree.clear();
        self.cutout_tree.clear();
        self.next_node_id = 1;
        let id1 = self.alloc_id();
        self.flange_tree.push(SheetFlangeNode {
            id: id1,
            name: "Right Wall (+X)".into(),
            kind: SheetOpKind::EdgeFlange,
            enabled: true,
            parent_idx: 0,
            edge: FlangeEdge::PosX,
            direction: BendDirection::Up,
            angle_deg: 90.0,
            leg_len: self.right_flange_len,
            jog_return_len: 8.0,
            partial_span: false,
            span_margin: 4.0,
        });
        let id2 = self.alloc_id();
        self.flange_tree.push(SheetFlangeNode {
            id: id2,
            name: "Top Safety Hem".into(),
            kind: SheetOpKind::Hem180,
            enabled: self.add_top_hem,
            parent_idx: 1, // Child of Right Wall!
            edge: FlangeEdge::PosX,
            direction: BendDirection::Up,
            angle_deg: 180.0,
            leg_len: 5.0,
            jog_return_len: 5.0,
            partial_span: false,
            span_margin: 0.0,
        });
        let id3 = self.alloc_id();
        self.flange_tree.push(SheetFlangeNode {
            id: id3,
            name: "Mount Tab (-X)".into(),
            kind: SheetOpKind::EdgeFlange,
            enabled: true,
            parent_idx: 0,
            edge: FlangeEdge::NegX,
            direction: BendDirection::Down,
            angle_deg: 90.0,
            leg_len: self.left_flange_len,
            jog_return_len: 8.0,
            partial_span: true,
            span_margin: 4.5,
        });
        let cid1 = self.alloc_id();
        self.cutout_tree.push(SheetCutoutNode {
            id: cid1,
            name: "Center Bore".into(),
            enabled: true,
            kind: SheetCutoutKind::Circle,
            u_frac: 0.50,
            v_frac: 0.50,
            param_a: self.hole_radius,
            param_b: 4.0,
        });
    }

    pub fn load_preset_u_channel(&mut self) {
        self.use_flange_tree = true;
        self.base_width = 45.0;
        self.base_length = 28.0;
        self.seed_default_tree_from_quick();
    }

    pub fn load_preset_z_jog_bracket(&mut self) {
        self.use_flange_tree = true;
        self.base_width = 40.0;
        self.base_length = 26.0;
        self.flange_tree.clear();
        self.cutout_tree.clear();
        self.next_node_id = 1;
        let id1 = self.alloc_id();
        self.flange_tree.push(SheetFlangeNode {
            id: id1,
            name: "Step Z-Jog (+X)".into(),
            kind: SheetOpKind::ZJog,
            enabled: true,
            parent_idx: 0,
            edge: FlangeEdge::PosX,
            direction: BendDirection::Up,
            angle_deg: 90.0,
            leg_len: 9.0,
            jog_return_len: 12.0,
            partial_span: false,
            span_margin: 0.0,
        });
        let id2 = self.alloc_id();
        self.flange_tree.push(SheetFlangeNode {
            id: id2,
            name: "Anchor Wall (-X)".into(),
            kind: SheetOpKind::EdgeFlange,
            enabled: true,
            parent_idx: 0,
            edge: FlangeEdge::NegX,
            direction: BendDirection::Down,
            angle_deg: 90.0,
            leg_len: 12.0,
            jog_return_len: 8.0,
            partial_span: true,
            span_margin: 4.0,
        });
        let cid1 = self.alloc_id();
        self.cutout_tree.push(SheetCutoutNode {
            id: cid1,
            name: "Mount Slot".into(),
            enabled: true,
            kind: SheetCutoutKind::ObroundSlot,
            u_frac: 0.50,
            v_frac: 0.50,
            param_a: 12.0,
            param_b: 4.5,
        });
    }

    pub fn load_preset_box_tray(&mut self) {
        self.use_flange_tree = true;
        self.base_width = 46.0;
        self.base_length = 32.0;
        self.flange_tree.clear();
        self.cutout_tree.clear();
        self.next_node_id = 1;
        for (edge, lbl) in [
            (FlangeEdge::PosX, "Wall +X"),
            (FlangeEdge::NegX, "Wall -X"),
            (FlangeEdge::PosY, "Wall +Y"),
            (FlangeEdge::NegY, "Wall -Y"),
        ] {
            let id = self.alloc_id();
            self.flange_tree.push(SheetFlangeNode {
                id,
                name: lbl.into(),
                kind: SheetOpKind::EdgeFlange,
                enabled: true,
                parent_idx: 0,
                edge,
                direction: BendDirection::Up,
                angle_deg: 90.0,
                leg_len: 11.0,
                jog_return_len: 8.0,
                partial_span: false,
                span_margin: 0.0,
            });
        }
        let cid = self.alloc_id();
        self.cutout_tree.push(SheetCutoutNode {
            id: cid,
            name: "Vent Window".into(),
            enabled: true,
            kind: SheetCutoutKind::RectWindow,
            u_frac: 0.50,
            v_frac: 0.50,
            param_a: 14.0,
            param_b: 8.0,
        });
    }

    pub fn add_flange_node(&mut self, kind: SheetOpKind) {
        self.use_flange_tree = true;
        let id = self.alloc_id();
        let used_edges: Vec<FlangeEdge> = self
            .flange_tree
            .iter()
            .filter(|f| f.parent_idx == 0)
            .map(|f| f.edge)
            .collect();
        let next_edge = [
            FlangeEdge::PosX,
            FlangeEdge::NegX,
            FlangeEdge::PosY,
            FlangeEdge::NegY,
        ]
        .into_iter()
        .find(|e| !used_edges.contains(e))
        .unwrap_or(FlangeEdge::PosY);
        let parent_idx = if kind == SheetOpKind::Hem180 && !self.flange_tree.is_empty() {
            self.flange_tree.len()
        } else {
            0
        };
        let edge = if parent_idx > 0 { FlangeEdge::PosX } else { next_edge };
        self.flange_tree.push(SheetFlangeNode {
            id,
            name: format!("{} #{id}", kind.label()),
            kind,
            enabled: true,
            parent_idx,
            edge,
            direction: BendDirection::Up,
            angle_deg: if kind == SheetOpKind::Hem180 { 180.0 } else { 90.0 },
            leg_len: if kind == SheetOpKind::Hem180 { 5.0 } else { 12.0 },
            jog_return_len: 10.0,
            partial_span: false,
            span_margin: 4.0,
        });
    }

    pub fn add_cutout_node(&mut self, kind: SheetCutoutKind) {
        self.use_flange_tree = true;
        let id = self.alloc_id();
        let n = self.cutout_tree.len();
        self.cutout_tree.push(SheetCutoutNode {
            id,
            name: format!("{} #{id}", kind.label()),
            enabled: true,
            kind,
            u_frac: (0.30 + 0.22 * (n % 3) as f64).min(0.80),
            v_frac: 0.50,
            param_a: match kind {
                SheetCutoutKind::Circle => 3.0,
                SheetCutoutKind::RectWindow => 10.0,
                SheetCutoutKind::ObroundSlot => 12.0,
            },
            param_b: 4.5,
        });
    }

    pub fn sync_next_node_id(&mut self) {
        let max_f = self.flange_tree.iter().map(|n| n.id).max().unwrap_or(0);
        let max_c = self.cutout_tree.iter().map(|n| n.id).max().unwrap_or(0);
        self.next_node_id = max_f.max(max_c) + 1;
    }

    pub fn build_part(&self) -> Result<SheetMetalPart, String> {
        let k = self.effective_k_factor();
        let params = SheetMetalParams {
            thickness: self.thickness.clamp(0.2, 12.0),
            default_bend_radius: self.bend_radius.clamp(0.2, 20.0),
            k_factor: k,
            relief_width: (self.thickness * 0.75).max(0.5),
            relief_depth: self.thickness.max(0.8),
        };
        let mut part = SheetMetalPart::new("studio_bracket", self.base_width, self.base_length, params);
        let base = part.base_tab();

        if self.use_flange_tree {
            let mut node_to_fid: Vec<Option<FlangeId>> = vec![None; self.flange_tree.len()];
            for (idx, node) in self.flange_tree.iter().enumerate() {
                if !node.enabled || node.leg_len <= 0.3 {
                    continue;
                }
                let parent = if node.parent_idx == 0 {
                    base
                } else {
                    node_to_fid
                        .get(node.parent_idx - 1)
                        .and_then(|o| *o)
                        .unwrap_or(base)
                };
                let edge = if parent == base { node.edge } else { FlangeEdge::PosX };
                let edge_len = if parent == base {
                    match edge {
                        FlangeEdge::PosX | FlangeEdge::NegX => self.base_length,
                        FlangeEdge::PosY | FlangeEdge::NegY => self.base_width,
                    }
                } else {
                    self.base_length
                };
                let span = if node.partial_span && parent == base {
                    let m = node.span_margin.clamp(1.0, (edge_len * 0.35).max(1.5));
                    Some((m, (edge_len - m).max(m + 3.0)))
                } else {
                    None
                };
                match node.kind {
                    SheetOpKind::EdgeFlange => {
                        let ang = node.angle_deg.clamp(15.0, 175.0).to_radians();
                        let fid = part
                            .add_flange(EdgeFlangeSpec {
                                name: node.name.clone(),
                                parent,
                                edge,
                                angle_rad: ang,
                                inner_radius: params.default_bend_radius,
                                flat_leg_length: node.leg_len,
                                span_along_edge: span,
                                direction: node.direction,
                            })
                            .map_err(|e| format!("Flange '{}' error: {e}", node.name))?;
                        node_to_fid[idx] = Some(fid);
                    }
                    SheetOpKind::Hem180 => {
                        let fid = part
                            .add_hem(
                                node.name.clone(),
                                parent,
                                edge,
                                node.leg_len.max(2.0),
                                (params.thickness * 0.5).max(0.6),
                                node.direction,
                            )
                            .map_err(|e| format!("Hem '{}' error: {e}", node.name))?;
                        node_to_fid[idx] = Some(fid);
                    }
                    SheetOpKind::ZJog => {
                        let ang = node.angle_deg.clamp(20.0, 120.0).to_radians();
                        let (_, f2) = part
                            .add_jog(
                                node.name.clone(),
                                parent,
                                edge,
                                ang,
                                node.leg_len.max(2.0),
                                node.jog_return_len.max(2.0),
                                node.direction,
                            )
                            .map_err(|e| format!("Z-Jog '{}' error: {e}", node.name))?;
                        node_to_fid[idx] = Some(f2);
                    }
                }
            }

            for cut in &self.cutout_tree {
                if !cut.enabled {
                    continue;
                }
                let cen = DVec2::new(
                    self.base_width * cut.u_frac.clamp(0.1, 0.9),
                    self.base_length * cut.v_frac.clamp(0.1, 0.9),
                );
                let max_r = (self.base_width.min(self.base_length) * 0.36).max(0.5);
                match cut.kind {
                    SheetCutoutKind::Circle => {
                        part.add_circular_hole(base, cen, cut.param_a.clamp(0.4, max_r), 16);
                    }
                    SheetCutoutKind::RectWindow => {
                        part.add_rect_cutout(
                            base,
                            cen,
                            cut.param_a.clamp(1.0, self.base_width * 0.65),
                            cut.param_b.clamp(1.0, self.base_length * 0.65),
                        );
                    }
                    SheetCutoutKind::ObroundSlot => {
                        part.add_obround_slot(
                            base,
                            cen,
                            cut.param_a.clamp(2.0, self.base_width * 0.70),
                            cut.param_b.clamp(1.0, self.base_length * 0.55),
                            8,
                        );
                    }
                }
            }
            return Ok(part);
        }

        // Classic quick-bracket mode (preserves exact compatibility with Formula Sheet & existing tests)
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
        let table = compute_bend_table(&flat, part.params.thickness, part.params.k_factor);
        let msg = format!(
            "Unfolded {:.1}×{:.1} mm blank: {} bends, {} reliefs, area={:.1} mm²",
            flat.blank_width(),
            flat.blank_height(),
            flat.bend_lines.len(),
            flat.reliefs.len(),
            flat.total_area
        );
        self.flat_pattern = Some(flat);
        self.bend_table = table;
        self.last_summary = msg.clone();
        self.preview_open = true;
        self.show_nesting_tab = false;
        self.active_2d_tab = Sheet2DTab::FlatPattern;
        Ok(msg)
    }

    pub fn fold_into_doc(&mut self, doc: &mut StudioDoc) -> Result<(u64, String), String> {
        let part = self.build_part()?;
        let flat = part.unfold_flat_pattern();
        let table = compute_bend_table(&flat, part.params.thickness, part.params.k_factor);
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
        self.bend_table = table;
        self.last_summary = msg.clone();
        Ok((id, msg))
    }

    pub fn run_nesting(&mut self) -> String {
        let mut sw = self.sheet_w.max(30.0);
        let mut sh = self.sheet_h.max(20.0);

        let parts: Vec<NestPart2D> = if self.nest_use_current_part {
            if self.flat_pattern.is_none() {
                let _ = self.unfold_now();
            }
            if let Some(flat) = &self.flat_pattern {
                let hull = flat.outer_blank_contour_ccw();
                let bw = flat.blank_width();
                let bh = flat.blank_height();
                // Ensure the sheet is large enough to hold at least the unfolded blank cleanly
                if sw < bw + self.kerf_mm * 2.0 {
                    sw = (bw * 2.1 + self.kerf_mm * 4.0).ceil();
                    self.sheet_w = sw;
                }
                if sh < bh + self.kerf_mm * 2.0 {
                    sh = (bh * 2.1 + self.kerf_mm * 4.0).ceil();
                    self.sheet_h = sh;
                }
                let qty = self.nest_qty.clamp(1, 12);
                (1..=qty)
                    .map(|k| NestPart2D {
                        id: format!("Blank_{k}"),
                        contour_ccw: hull.clone(),
                        allow_rotations_deg: vec![0.0, 90.0, 180.0, 270.0],
                    })
                    .collect()
            } else {
                Vec::new()
            }
        } else {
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
            vec![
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
            ]
        };

        let rep = nest_parts_on_sheet(&parts, sw, sh, self.kerf_mm);
        let scrap = ((1.0 - rep.strip_utilization).max(0.0)) * 100.0;
        let msg = format!(
            "Nested {}/{} blanks on {:.0}×{:.0} mm · util {:.1}% (scrap {scrap:.1}%) · {} unplaced",
            rep.placements.len(),
            parts.len(),
            sw,
            sh,
            rep.strip_utilization * 100.0,
            rep.unplaced.len()
        );
        self.nesting = Some(rep);
        self.last_summary = msg.clone();
        self.preview_open = true;
        self.show_nesting_tab = true;
        self.active_2d_tab = Sheet2DTab::NestedSheet;
        msg
    }

    pub fn export_dxf(&self) -> Result<(String, String), String> {
        if (self.show_nesting_tab || self.active_2d_tab == Sheet2DTab::NestedSheet)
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

    pub fn export_svg(&self) -> Result<(String, String), String> {
        let Some(flat) = &self.flat_pattern else {
            return Err("Unfold a 2D flat pattern first".into());
        };
        Ok((
            "sheet_flat_pattern".into(),
            export_flat_pattern_svg(flat, &self.bend_table, 1080.0, 720.0),
        ))
    }

    pub fn export_bend_table_csv(&self) -> Result<(String, String), String> {
        if self.bend_table.is_empty() {
            return Err("Unfold a sheet metal part to generate a Press-Brake Bend Table".into());
        }
        Ok(("sheet_bend_table".into(), export_bend_table_csv(&self.bend_table)))
    }
}

/// Mechanical mate type binding two real scene bodies inside `kernel-assembly`'s `SE(3)` solver.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum SceneMateKind {
    Coincident,
    Concentric,
    Offset,
    RigidLock,
    Gear,
    RackPinion,
}

impl SceneMateKind {
    pub fn label(self) -> &'static str {
        match self {
            Self::Coincident => "Coincident",
            Self::Concentric => "Concentric",
            Self::Offset => "Offset",
            Self::RigidLock => "Lock",
            Self::Gear => "Gear",
            Self::RackPinion => "Rack/Pin",
        }
    }
}

/// Real scene assembly constraint linking two `StudioDoc` body IDs with full parametric controls.
#[derive(Debug, Clone)]
pub struct SceneMate {
    pub id: u64,
    pub kind: SceneMateKind,
    pub body_a: u64,
    pub body_b: u64,
    /// Primary alignment axis (`0 = X`, `1 = Y`, `2 = Z`).
    pub axis: usize,
    /// Axial separation offset (kernel units) or Gear phase offset (degrees).
    pub offset: f64,
    /// When true on `Concentric`, drives `body_b`'s rotation angle from `drive_angle_deg`.
    pub driven: bool,
    /// Suppress/unsuppress mate without deleting it.
    pub enabled: bool,
    /// Mechanical coupling ratio (`θ_b = ratio * θ_a` for Gear, or pitch radius `R` for RackPinion).
    pub ratio: f64,
    /// Enables inequality stroke limits (`[limit_min, limit_max]`).
    pub limit_enabled: bool,
    /// Lower joint stroke limit (degrees for Concentric, kernel length for Offset / RackPinion).
    pub limit_min: f64,
    /// Upper joint stroke limit (degrees for Concentric, kernel length for Offset / RackPinion).
    pub limit_max: f64,
    /// Flips planar mate normal orientation or mechanical coupling direction.
    pub flip_align: bool,
}

/// Pairwise BVH interference & exact minimum clearance result for two real `StudioDoc` bodies.
#[derive(Debug, Clone)]
pub struct SceneInterferencePair {
    pub body_a: u64,
    pub name_a: String,
    pub body_b: u64,
    pub name_b: String,
    pub interfering: bool,
    pub intersecting_tris: usize,
    pub min_clearance: f64,
    pub point_a: DVec3,
    pub point_b: DVec3,
}

/// Single Bill of Materials (BOM) line item computed directly from real scene bodies.
#[derive(Debug, Clone)]
pub struct BomRow {
    pub item_no: usize,
    pub body_id: u64,
    pub name: String,
    pub rep_pill: &'static str,
    pub material: String,
    pub volume: f64,
    pub surface_area: f64,
    pub mass_g: f64,
    pub size: DVec3,
    pub grounded: bool,
    pub colliding: bool,
    pub sub_assembly: Option<String>,
}

/// Engineering material presets `(name, density_g_per_cm3)` for BOM mass calculations.
pub const BOM_MATERIALS: [(&str, f64); 5] = [
    ("Aluminum 6061-T6", 2.70),
    ("Carbon Steel 1045", 7.85),
    ("Titanium Ti-6Al-4V", 4.43),
    ("ABS Engineering Polymer", 1.04),
    ("Free-Machining Brass C360", 8.50),
];

/// Interactive Real-Scene Multi-Body Assembly, BVH Interference, Exploded View, BOM & GD&T state.
#[derive(Debug, Clone)]
pub struct AssemblyState {
    // Real Scene Multi-Body Mates, Poses, BVH Interference, Exploded View & BOM
    pub grounded_ids: HashSet<u64>,
    pub scene_mates: Vec<SceneMate>,
    next_mate_id: u64,
    pub draft_mate_kind: SceneMateKind,
    pub draft_mate_axis: usize,
    pub draft_mate_offset: f64,
    pub draft_mate_driven: bool,
    pub draft_mate_ratio: f64,
    pub draft_mate_limit_enabled: bool,
    pub draft_mate_limit_min: f64,
    pub draft_mate_limit_max: f64,
    pub draft_mate_flip_align: bool,
    /// Currently expanded inline-edited mate ID in the Assembly Inspector.
    pub editing_mate_id: Option<u64>,
    /// Lock bodies sharing the same Outliner `group` together as rigid sub-assemblies during SE(3) solve.
    pub rigid_sub_assemblies: bool,
    /// Live 60 FPS kinematic motion playback state.
    pub anim_playing: bool,
    pub anim_speed_deg_s: f64,
    pub anim_ping_pong: bool,
    pub anim_dir: f64,
    pub anim_min_deg: f64,
    pub anim_max_deg: f64,
    /// Automatically halt kinematic playback and revert to last clear angle upon BVH contact.
    pub stop_on_collision: bool,
    pub collision_stopped: bool,
    /// Last SE(3) solve diagnostics (free DOFs, constraint eqs, max residual, convergence).
    pub last_free_dofs: usize,
    pub last_constraint_eqs: usize,
    pub last_max_residual: f64,
    pub last_converged: bool,
    /// Non-destructive solved `SE(3)` transforms applied live on the GPU per scene body ID.
    pub scene_poses: HashMap<u64, RigidTransform>,
    pub scene_collisions: Vec<SceneInterferencePair>,
    pub explode_factor: f64,
    pub explode_scale: f64,
    pub show_explode_trails: bool,
    pub bom_rows: Vec<BomRow>,
    pub bom_open: bool,
    pub bom_material_idx: usize,
    pub show_gdt_section: bool,
    pub show_demo_gearbox: bool,
    pub demo_overlay_active: bool,

    // Kinematic drive & demo gearbox / tolerance stack-up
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
            grounded_ids: HashSet::new(),
            scene_mates: Vec::new(),
            next_mate_id: 1,
            draft_mate_kind: SceneMateKind::Coincident,
            draft_mate_axis: 2,
            draft_mate_offset: 0.0,
            draft_mate_driven: false,
            draft_mate_ratio: -2.0,
            draft_mate_limit_enabled: false,
            draft_mate_limit_min: -90.0,
            draft_mate_limit_max: 90.0,
            draft_mate_flip_align: false,
            editing_mate_id: None,
            rigid_sub_assemblies: true,
            anim_playing: false,
            anim_speed_deg_s: 45.0,
            anim_ping_pong: true,
            anim_dir: 1.0,
            anim_min_deg: -90.0,
            anim_max_deg: 90.0,
            stop_on_collision: true,
            collision_stopped: false,
            last_free_dofs: 0,
            last_constraint_eqs: 0,
            last_max_residual: 0.0,
            last_converged: true,
            scene_poses: HashMap::new(),
            scene_collisions: Vec::new(),
            explode_factor: 0.0,
            explode_scale: 1.4,
            show_explode_trails: true,
            bom_rows: Vec::new(),
            bom_open: false,
            bom_material_idx: 0,
            show_gdt_section: false,
            show_demo_gearbox: false,
            demo_overlay_active: false,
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
            last_summary: "Shift-select 2 scene bodies to add a Mate, run BVH Interference, or drag Explode %".into(),
        }
    }
}

impl AssemblyState {
    pub fn toggle_ground(&mut self, body_id: u64) -> bool {
        if self.grounded_ids.contains(&body_id) {
            self.grounded_ids.remove(&body_id);
            false
        } else {
            self.grounded_ids.insert(body_id);
            true
        }
    }

    pub fn is_grounded(&self, body_id: u64) -> bool {
        self.grounded_ids.contains(&body_id)
    }

    pub fn is_body_colliding(&self, body_id: u64) -> bool {
        self.scene_collisions
            .iter()
            .any(|p| p.interfering && (p.body_a == body_id || p.body_b == body_id))
    }

    pub fn add_scene_mate(&mut self, body_a: u64, body_b: u64) -> Result<u64, String> {
        if body_a == body_b {
            return Err("Select two distinct scene bodies to add a 3D Mate".into());
        }
        let id = self.next_mate_id;
        self.next_mate_id += 1;
        let ratio = match self.draft_mate_kind {
            SceneMateKind::RackPinion => {
                if self.draft_mate_ratio.abs() < 0.05 {
                    1.0
                } else {
                    self.draft_mate_ratio.abs()
                }
            }
            _ => self.draft_mate_ratio,
        };
        self.scene_mates.push(SceneMate {
            id,
            kind: self.draft_mate_kind,
            body_a,
            body_b,
            axis: self.draft_mate_axis.min(2),
            offset: self.draft_mate_offset,
            driven: self.draft_mate_kind == SceneMateKind::Concentric && self.draft_mate_driven,
            enabled: true,
            ratio,
            limit_enabled: self.draft_mate_limit_enabled,
            limit_min: self.draft_mate_limit_min.min(self.draft_mate_limit_max),
            limit_max: self.draft_mate_limit_min.max(self.draft_mate_limit_max),
            flip_align: self.draft_mate_flip_align,
        });
        Ok(id)
    }

    pub fn remove_scene_mate(&mut self, mate_id: u64) {
        self.scene_mates.retain(|m| m.id != mate_id);
        if self.editing_mate_id == Some(mate_id) {
            self.editing_mate_id = None;
        }
    }

    pub fn toggle_mate_enabled(&mut self, mate_id: u64) -> Option<bool> {
        let m = self.scene_mates.iter_mut().find(|m| m.id == mate_id)?;
        m.enabled = !m.enabled;
        Some(m.enabled)
    }

    /// Computes effective `[min_deg, max_deg]` bounds for kinematic drive playback, respecting any
    /// enabled driven `Concentric` joint limits!
    pub fn effective_drive_bounds(&self) -> (f64, f64) {
        let mut lo = self.anim_min_deg.min(self.anim_max_deg);
        let mut hi = self.anim_min_deg.max(self.anim_max_deg);
        for m in &self.scene_mates {
            if m.enabled && m.kind == SceneMateKind::Concentric && m.driven && m.limit_enabled {
                let mlo = m.limit_min.min(m.limit_max);
                let mhi = m.limit_min.max(m.limit_max);
                lo = lo.max(mlo);
                hi = hi.min(mhi);
            }
        }
        if lo >= hi { (lo, lo + 1.0) } else { (lo, hi) }
    }

    /// Advances live kinematic playback by `dt_sec` seconds, enforcing joint limits and optional
    /// BVH collision-stop protection (reverting to the last collision-free angle on contact!).
    pub fn step_kinematic_animation(&mut self, doc: &StudioDoc, dt_sec: f64) -> Option<String> {
        if !self.anim_playing {
            return None;
        }
        let dt = dt_sec.clamp(0.001, 0.1);
        let (lo, hi) = self.effective_drive_bounds();
        let prev_angle = self.drive_angle_deg;
        let prev_poses = self.scene_poses.clone();
        let prev_collisions = self.scene_collisions.clone();
        let prev_hits = prev_collisions.iter().filter(|p| p.interfering).count();

        let mut next_angle = prev_angle + self.anim_dir * self.anim_speed_deg_s * dt;
        if self.anim_ping_pong {
            if next_angle >= hi {
                next_angle = hi;
                self.anim_dir = -1.0;
            } else if next_angle <= lo {
                next_angle = lo;
                self.anim_dir = 1.0;
            }
        } else if next_angle > hi {
            next_angle = lo + (next_angle - hi);
        } else if next_angle < lo {
            next_angle = hi - (lo - next_angle);
        }

        self.drive_angle_deg = next_angle;
        self.collision_stopped = false;

        let has_driven_scene = self
            .scene_mates
            .iter()
            .any(|m| m.enabled && m.kind == SceneMateKind::Concentric && m.driven);
        if has_driven_scene {
            let _ = self.solve_scene_assembly(doc);
            if self.stop_on_collision {
                let new_hits = self.scene_collisions.iter().filter(|p| p.interfering).count();
                if new_hits > prev_hits {
                    let hit_names = self
                        .scene_collisions
                        .iter()
                        .find(|p| p.interfering)
                        .map(|p| format!("{} ↔ {}", p.name_a, p.name_b))
                        .unwrap_or_else(|| "parts".into());
                    self.drive_angle_deg = prev_angle;
                    self.scene_poses = prev_poses;
                    self.scene_collisions = prev_collisions;
                    self.anim_playing = false;
                    self.collision_stopped = true;
                    let msg = format!(
                        "⚠ Stopped on BVH contact ({hit_names}) at θ = {next_angle:.1}° (held at {prev_angle:.1}°)"
                    );
                    self.last_summary = msg.clone();
                    return Some(msg);
                }
            }
        } else if self.demo_overlay_active {
            let _ = self.solve_gearbox();
        } else {
            self.anim_playing = false;
            return Some("Add a Driven Concentric mate (or enable Demo Gearbox) to animate motion".into());
        }
        None
    }

    pub fn reset_scene_poses(&mut self) {
        self.scene_poses.clear();
        self.explode_factor = 0.0;
        self.demo_overlay_active = false;
        self.anim_playing = false;
        self.collision_stopped = false;
        self.last_summary = "Reset scene assembly poses & collapsed Exploded View".into();
    }

    /// Builds a real `kernel-assembly` `Assembly` from all visible `StudioDoc` bodies, applies
    /// every user-defined `SceneMate`, solves via `SE(3)` Lie-algebra LM optimization, stores
    /// non-destructive live poses in `self.scene_poses`, and refreshes BVH interference + BOM.
    pub fn solve_scene_assembly(&mut self, doc: &StudioDoc) -> String {
        let visible: Vec<&SceneBody> = doc.bodies.iter().filter(|b| b.visible).collect();
        if visible.is_empty() {
            self.last_summary = "No visible bodies in scene to assemble".into();
            return self.last_summary.clone();
        }
        let live_ids: HashSet<u64> = visible.iter().map(|b| b.id).collect();
        self.scene_mates
            .retain(|m| live_ids.contains(&m.body_a) && live_ids.contains(&m.body_b));
        self.grounded_ids.retain(|id| live_ids.contains(id));

        // Ensure at least one body is grounded so the SE(3) solver has a fixed datum frame
        let auto_ground = if self.grounded_ids.is_empty() {
            self.scene_mates
                .first()
                .map(|m| m.body_a)
                .or_else(|| visible.first().map(|b| b.id))
        } else {
            None
        };

        let mut asm = Assembly::new("aether_scene_assembly");
        let mut id_to_inst: HashMap<u64, kernel_assembly::InstanceId> = HashMap::new();
        let mut id_to_body: HashMap<u64, &SceneBody> = HashMap::new();

        for (i, b) in visible.iter().enumerate() {
            let (brep, solid) = match &b.kind {
                BodyKind::SolidBRep { brep, solid } => (brep.clone(), *solid),
                _ => {
                    let mut pb = BRep::new();
                    let mn = b.cache.aabb_min;
                    let mx = b.cache.aabb_max;
                    let eps = DVec3::splat(0.05);
                    let lo = DVec3::new(mn.x.min(mx.x - 0.05), mn.y.min(mx.y - 0.05), mn.z.min(mx.z - 0.05));
                    let hi = mx.max(lo + eps);
                    let s = pb.create_box(lo, hi, FeatureId(i as u64 + 1));
                    (pb, s)
                }
            };
            let part_id = asm.add_part(&b.name, brep, solid);
            let grounded = self.grounded_ids.contains(&b.id) || auto_ground == Some(b.id);
            let init_tf = self
                .scene_poses
                .get(&b.id)
                .copied()
                .unwrap_or(RigidTransform::IDENTITY);
            let inst_id = asm.add_instance_styled(
                &b.name,
                part_id,
                init_tf,
                grounded,
                b.color,
                b.group.clone(),
            );
            id_to_inst.insert(b.id, inst_id);
            id_to_body.insert(b.id, *b);
        }

        let unit_axis = |ax: usize| -> DVec3 {
            match ax {
                0 => DVec3::X,
                1 => DVec3::Y,
                _ => DVec3::Z,
            }
        };
        let ref_perp = |ax: usize| -> DVec3 {
            match ax {
                0 => DVec3::Y,
                1 => DVec3::Z,
                _ => DVec3::X,
            }
        };

        // Rigid Sub-Assemblies: lock all visible bodies sharing a non-empty `group` rigidly to their group leader
        if self.rigid_sub_assemblies {
            let mut group_leader: HashMap<&str, u64> = HashMap::new();
            for b in &visible {
                if let Some(g) = b.group.as_deref().filter(|s| !s.trim().is_empty()) {
                    if let Some(&leader_id) = group_leader.get(g) {
                        if let (Some(&ia), Some(&ib)) = (id_to_inst.get(&leader_id), id_to_inst.get(&b.id)) {
                            let cb = (b.cache.aabb_min + b.cache.aabb_max) * 0.5;
                            // Exact 3-point orthogonal triad enforces T_leader == T_member across all 6 SE(3) DOFs!
                            for pt in [cb, cb + DVec3::X, cb + DVec3::Y] {
                                asm.add_mate(Mate3D::CoincidentPoints {
                                    inst_a: ia,
                                    pt_a: pt,
                                    inst_b: ib,
                                    pt_b: pt,
                                });
                            }
                        }
                    } else {
                        group_leader.insert(g, b.id);
                    }
                }
            }
        }

        let active_mate_count = self.scene_mates.iter().filter(|m| m.enabled).count();
        for mate in &self.scene_mates {
            if !mate.enabled {
                continue;
            }
            let (Some(&ia), Some(&ib)) = (id_to_inst.get(&mate.body_a), id_to_inst.get(&mate.body_b))
            else {
                continue;
            };
            let ba = id_to_body[&mate.body_a];
            let bb = id_to_body[&mate.body_b];
            let ca = (ba.cache.aabb_min + ba.cache.aabb_max) * 0.5;
            let cb = (bb.cache.aabb_min + bb.cache.aabb_max) * 0.5;
            let ax_vec = unit_axis(mate.axis);

            let top_a = match mate.axis {
                0 => DVec3::new(ba.cache.aabb_max.x, ca.y, ca.z),
                1 => DVec3::new(ca.x, ba.cache.aabb_max.y, ca.z),
                _ => DVec3::new(ca.x, ca.y, ba.cache.aabb_max.z),
            };
            let bot_b = match mate.axis {
                0 => DVec3::new(bb.cache.aabb_min.x, cb.y, cb.z),
                1 => DVec3::new(cb.x, bb.cache.aabb_min.y, cb.z),
                _ => DVec3::new(cb.x, cb.y, bb.cache.aabb_min.z),
            };

            match mate.kind {
                SceneMateKind::Coincident | SceneMateKind::Offset => {
                    let eff_off = if mate.limit_enabled {
                        mate.offset.clamp(mate.limit_min.min(mate.limit_max), mate.limit_min.max(mate.limit_max))
                    } else {
                        mate.offset
                    };
                    asm.add_mate(Mate3D::CoincidentPlanes {
                        inst_a: ia,
                        origin_a: top_a,
                        normal_a: ax_vec,
                        inst_b: ib,
                        origin_b: bot_b,
                        normal_b: if mate.flip_align { ax_vec } else { -ax_vec },
                        anti_aligned: !mate.flip_align,
                        offset: eff_off,
                    });
                    if mate.limit_enabled {
                        asm.add_mate(Mate3D::SliderLimit {
                            inst_a: ia,
                            origin_a: top_a,
                            axis_a: ax_vec,
                            inst_b: ib,
                            origin_b: bot_b,
                            min_offset: mate.limit_min,
                            max_offset: mate.limit_max,
                        });
                    }
                }
                SceneMateKind::Concentric => {
                    asm.add_mate(Mate3D::ConcentricAxes {
                        inst_a: ia,
                        origin_a: ca,
                        axis_a: ax_vec,
                        inst_b: ib,
                        origin_b: cb,
                        axis_b: ax_vec,
                        aligned: !mate.flip_align,
                    });
                    let r = ref_perp(mate.axis);
                    if mate.driven {
                        let drv_deg = if mate.limit_enabled {
                            self.drive_angle_deg
                                .clamp(mate.limit_min.min(mate.limit_max), mate.limit_min.max(mate.limit_max))
                        } else {
                            self.drive_angle_deg
                        };
                        asm.add_mate(Mate3D::DriveAngle {
                            inst: ib,
                            local_ref_dir: r,
                            world_axis: ax_vec,
                            world_ref_dir: r,
                            angle_rad: drv_deg.to_radians(),
                        });
                    } else if mate.limit_enabled {
                        asm.add_mate(Mate3D::RevoluteLimit {
                            inst: ib,
                            local_ref_dir: r,
                            world_axis: ax_vec,
                            world_ref_dir: r,
                            min_rad: mate.limit_min.to_radians(),
                            max_rad: mate.limit_max.to_radians(),
                        });
                    }
                }
                SceneMateKind::RigidLock => {
                    for pt in [cb, cb + DVec3::X, cb + DVec3::Y] {
                        asm.add_mate(Mate3D::CoincidentPoints {
                            inst_a: ia,
                            pt_a: pt,
                            inst_b: ib,
                            pt_b: pt,
                        });
                    }
                }
                SceneMateKind::Gear => {
                    let r = ref_perp(mate.axis);
                    let eff_ratio = if mate.flip_align { -mate.ratio } else { mate.ratio };
                    asm.add_mate(Mate3D::GearRatio {
                        inst_a: ia,
                        local_ref_a: r,
                        world_axis_a: ax_vec,
                        world_ref_a: r,
                        inst_b: ib,
                        local_ref_b: r,
                        world_axis_b: ax_vec,
                        world_ref_b: r,
                        ratio: eff_ratio,
                        phase_offset: mate.offset.to_radians(),
                    });
                }
                SceneMateKind::RackPinion => {
                    let r = ref_perp(mate.axis);
                    let slide_ax = r;
                    let pitch_r = mate.ratio.abs().max(0.05) * if mate.flip_align { -1.0 } else { 1.0 };
                    let nom_sep = (cb - ca).dot(slide_ax);
                    // Anchor the rack's linear guide rail to the assembly's grounded datum frame
                    // (NOT the spinning pinion `ia`) so the rack translates purely linearly along `slide_ax`!
                    let rail_inst = asm
                        .instances
                        .iter()
                        .enumerate()
                        .find(|(_, ins)| ins.grounded)
                        .map(|(k, _)| kernel_assembly::InstanceId(k))
                        .unwrap_or(ia);
                    asm.add_mate(Mate3D::ConcentricAxes {
                        inst_a: rail_inst,
                        origin_a: cb,
                        axis_a: slide_ax,
                        inst_b: ib,
                        origin_b: cb,
                        axis_b: slide_ax,
                        aligned: true,
                    });
                    asm.add_mate(Mate3D::AngleAxes {
                        inst_a: rail_inst,
                        axis_a: ax_vec,
                        inst_b: ib,
                        axis_b: ax_vec,
                        radians: 0.0,
                    });
                    asm.add_mate(Mate3D::RackAndPinion {
                        inst_a: ia,
                        local_ref_a: r,
                        world_axis_a: ax_vec,
                        world_ref_a: r,
                        origin_a: ca,
                        inst_b: ib,
                        origin_b: cb,
                        slide_axis_b: slide_ax,
                        pitch_radius: pitch_r,
                        linear_offset: nom_sep + mate.offset,
                    });
                    if mate.limit_enabled {
                        asm.add_mate(Mate3D::SliderLimit {
                            inst_a: rail_inst,
                            origin_a: ca,
                            axis_a: slide_ax,
                            inst_b: ib,
                            origin_b: cb,
                            min_offset: nom_sep + mate.limit_min,
                            max_offset: nom_sep + mate.limit_max,
                        });
                    }
                }
            }
        }

        let rep = asm.solve(80, 1e-10);
        self.last_free_dofs = rep.free_dofs;
        self.last_constraint_eqs = rep.constraint_equations;
        self.last_max_residual = rep.max_residual;
        self.last_converged = rep.converged;
        self.scene_poses.clear();
        for b in &visible {
            if let Some(&iid) = id_to_inst.get(&b.id)
                && let Some(inst) = asm.instances.get(iid.0)
            {
                self.scene_poses.insert(b.id, inst.transform);
            }
        }
        self.assembly = Some(asm);
        self.demo_overlay_active = false;

        let bvh_msg = self.check_scene_interference(doc);
        let msg = format!(
            "Scene SE(3) {} ({active_mate_count}/{} mates, {} iters, res {:.1e}) · {bvh_msg}",
            if rep.converged { "converged" } else { "partial" },
            self.scene_mates.len(),
            rep.iterations,
            rep.max_residual
        );
        self.last_summary = msg.clone();
        msg
    }

    /// Runs exact all-pairs BVH triangle-triangle interference & minimum clearance across every
    /// visible solid/mesh body in `doc` (in their current solved `SE(3)` assembly poses).
    pub fn check_scene_interference(&mut self, doc: &StudioDoc) -> String {
        type ActiveBodyMesh<'a> = (u64, String, Vec<DVec3>, &'a [[u32; 3]]);
        let mut active_bodies: Vec<ActiveBodyMesh<'_>> = Vec::new();
        for b in &doc.bodies {
            if !b.visible
                || matches!(b.kind, BodyKind::Curve3D { .. })
                || b.cache.triangles.is_empty()
            {
                continue;
            }
            let tf = self
                .scene_poses
                .get(&b.id)
                .copied()
                .unwrap_or(RigidTransform::IDENTITY);
            let world_pos: Vec<DVec3> = b
                .cache
                .positions
                .iter()
                .map(|&p| tf.transform_point(p))
                .collect();
            active_bodies.push((b.id, b.name.clone(), world_pos, &b.cache.triangles));
        }

        if active_bodies.len() < 2 {
            self.scene_collisions.clear();
            self.compute_bom(doc);
            let msg = "Need at least 2 visible 3D bodies for pairwise BVH interference".to_string();
            self.last_summary = msg.clone();
            return msg;
        }

        let refs: Vec<(&[DVec3], &[[u32; 3]])> = active_bodies
            .iter()
            .map(|(_, _, pos, tris)| (pos.as_slice(), *tris))
            .collect();
        let raw = check_world_meshes_interference(&refs, 1e-4);

        let mut pairs: Vec<SceneInterferencePair> = raw
            .into_iter()
            .map(|r| {
                let (id_a, ref na, _, _) = active_bodies[r.inst_a.0];
                let (id_b, ref nb, _, _) = active_bodies[r.inst_b.0];
                SceneInterferencePair {
                    body_a: id_a,
                    name_a: na.clone(),
                    body_b: id_b,
                    name_b: nb.clone(),
                    interfering: r.interfering,
                    intersecting_tris: r.intersecting_triangle_pairs,
                    min_clearance: r.min_clearance,
                    point_a: r.closest_point_a,
                    point_b: r.closest_point_b,
                }
            })
            .collect();
        pairs.sort_by(|a, b| {
            b.interfering
                .cmp(&a.interfering)
                .then_with(|| {
                    a.min_clearance
                        .partial_cmp(&b.min_clearance)
                        .unwrap_or(std::cmp::Ordering::Equal)
                })
        });

        let hits = pairs.iter().filter(|p| p.interfering).count();
        let min_gap = pairs
            .iter()
            .filter(|p| !p.interfering)
            .map(|p| p.min_clearance)
            .fold(f64::INFINITY, f64::min);
        self.scene_collisions = pairs;
        self.compute_bom(doc);

        let msg = if hits > 0 {
            format!(
                "⚠ BVH Interference: {hits} collision(s) across {} pairs",
                self.scene_collisions.len()
            )
        } else {
            format!(
                "✓ Zero interference across {} pairs · min clearance {:.3}",
                self.scene_collisions.len(),
                if min_gap.is_finite() { min_gap } else { 0.0 }
            )
        };
        self.last_summary = msg.clone();
        msg
    }

    /// Computes the non-destructive radial Exploded View translation offset for `body_id`.
    pub fn explode_offset_for(&self, doc: &StudioDoc, body_id: u64) -> DVec3 {
        if self.explode_factor <= 1e-5 {
            return DVec3::ZERO;
        }
        let visible: Vec<&SceneBody> = doc.bodies.iter().filter(|b| b.visible).collect();
        if visible.len() < 2 {
            return DVec3::ZERO;
        }
        let has_non_grounded = visible.iter().any(|b| !self.grounded_ids.contains(&b.id));
        if has_non_grounded && self.grounded_ids.contains(&body_id) {
            return DVec3::ZERO;
        }

        let mut centers: Vec<(u64, DVec3, f64)> = Vec::with_capacity(visible.len());
        let mut sum = DVec3::ZERO;
        let mut max_rad = 1.0_f64;
        for b in &visible {
            let tf = self
                .scene_poses
                .get(&b.id)
                .copied()
                .unwrap_or(RigidTransform::IDENTITY);
            let local_c = (b.cache.aabb_min + b.cache.aabb_max) * 0.5;
            let world_c = tf.transform_point(local_c);
            let diag = (b.cache.aabb_max - b.cache.aabb_min).length().max(0.5);
            max_rad = max_rad.max(diag * 0.5);
            sum += world_c;
            centers.push((b.id, world_c, diag));
        }
        let asm_center = sum / (visible.len() as f64);

        let Some(pos_idx) = centers.iter().position(|(id, _, _)| *id == body_id) else {
            return DVec3::ZERO;
        };
        let (_, my_c, my_diag) = centers[pos_idx];
        let delta = my_c - asm_center;
        let dist = delta.length();
        let dir = if dist > 1e-4 {
            delta / dist
        } else {
            // Concentric/coincident parts separate cleanly along Z + radial spread
            let ang = (pos_idx as f64) * 2.094_395_1;
            DVec3::new(0.35 * ang.cos(), 0.35 * ang.sin(), 1.0).normalize()
        };
        let mag = (dist.max(my_diag * 0.55) + max_rad * 0.35)
            * self.explode_factor.clamp(0.0, 1.0)
            * self.explode_scale.clamp(0.25, 4.0);
        dir * mag
    }

    /// Returns the combined non-destructive GPU model matrix `T_explode * T_SE3` for `body_id`.
    pub fn body_assembly_transform(&self, doc: &StudioDoc, body_id: u64) -> Mat4 {
        let pose = self.scene_poses.get(&body_id).copied();
        let explode = self.explode_offset_for(doc, body_id);
        let has_explode = explode.length_squared() > 1e-10;
        match (pose, has_explode) {
            (None, false) => MAT4_IDENTITY,
            (None, true) => mat4_translate(explode),
            (Some(tf), false) => rigid_transform_to_mat4(&tf),
            (Some(tf), true) => mat4_mul(mat4_translate(explode), rigid_transform_to_mat4(&tf)),
        }
    }

    /// Computes a real Bill of Materials (BOM) across all visible scene bodies with exact
    /// mesh volume, surface area, mass (from selected engineering material), and collision status.
    pub fn compute_bom(&mut self, doc: &StudioDoc) -> String {
        let (mat_name, density_g_cm3) = BOM_MATERIALS
            .get(self.bom_material_idx)
            .copied()
            .unwrap_or(BOM_MATERIALS[0]);
        let mut rows = Vec::new();
        let mut total_mass = 0.0_f64;
        let mut total_vol = 0.0_f64;

        for b in &doc.bodies {
            if !b.visible {
                continue;
            }
            let rep = b.kind.rep_info();
            let size = b.cache.aabb_max - b.cache.aabb_min;
            let (vol, area) = if !b.cache.positions.is_empty() && !b.cache.triangles.is_empty() {
                let mp = compute_mass_properties(&b.cache.positions, &b.cache.triangles, 1.0);
                (mp.volume.abs(), mp.surface_area.abs())
            } else {
                (0.0, 0.0)
            };
            // Kernel unit = 1 cm scale proxy for engineering BOM readability (1 unit³ = 1 cm³)
            let mass_g = vol * density_g_cm3;
            total_vol += vol;
            total_mass += mass_g;
            rows.push(BomRow {
                item_no: rows.len() + 1,
                body_id: b.id,
                name: b.name.clone(),
                rep_pill: rep.pill,
                material: mat_name.to_string(),
                volume: vol,
                surface_area: area,
                mass_g,
                size,
                grounded: self.grounded_ids.contains(&b.id),
                colliding: self.is_body_colliding(b.id),
                sub_assembly: b.group.clone(),
            });
        }
        let n = rows.len();
        self.bom_rows = rows;
        format!("BOM: {n} part(s) · Total Vol {total_vol:.2} · Total Mass {total_mass:.1} g ({mat_name})")
    }

    /// Exports the current Bill of Materials (BOM) as RFC-4180 CSV text (including Sub-Assembly column).
    pub fn export_bom_csv(&self) -> String {
        let mut out = String::from(
            "Item,Part Name,Representation,Material,Volume,Surface Area,Mass (g),W,D,H,Grounded,Interference,Sub-Assembly\n",
        );
        for r in &self.bom_rows {
            let safe_name = r.name.replace('"', "\"\"");
            let safe_sub = r.sub_assembly.as_deref().unwrap_or("").replace('"', "\"\"");
            out.push_str(&format!(
                "{},\"{}\",\"{}\",\"{}\",{:.4},{:.4},{:.2},{:.3},{:.3},{:.3},{},{},\"{}\"\n",
                r.item_no,
                safe_name,
                r.rep_pill,
                r.material,
                r.volume,
                r.surface_area,
                r.mass_g,
                r.size.x,
                r.size.y,
                r.size.z,
                if r.grounded { "Yes" } else { "No" },
                if r.colliding { "COLLISION" } else { "Clear" },
                safe_sub,
            ));
        }
        out
    }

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
        self.demo_overlay_active = true;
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

    pub fn sync_next_mate_id(&mut self) {
        self.next_mate_id = self.scene_mates.iter().map(|m| m.id).max().unwrap_or(0) + 1;
    }

    pub fn export_step(&self) -> Result<(String, String), String> {
        let Some(asm) = &self.assembly else {
            return Err("Solve or load an Assembly first".into());
        };
        Ok(("aether_assembly".into(), export_assembly_step(asm)))
    }
}

/// Interactive 4-View Production HLR Technical Drawing workbench state
/// (ISO/ANSI Sheet Border, Editable Title Block, Auto Overall & Ø Radial Dimensions, Circular
/// Center Marks, Interactive 2D Dimension Tool, Hatched Section View A-A, Magnified Detail View B,
/// ASME Y14.5 GD&T Feature Control Frames, and annotated SVG + 6-layer DXF export).
#[derive(Debug, Clone)]
pub struct DrawingState {
    pub views: Vec<HlrDrawing>,
    pub show_hidden: bool,
    pub preview_open: bool,
    pub view: Canvas2DView,
    pub part_title: String,
    pub annotations: DrawingAnnotations,
    /// Interactive 2D point-to-point linear dimension placement tool inside the Blueprint window.
    pub dim_tool_active: bool,
    /// First picked 2D point `(view_idx, model_pt_2d)` while placing an interactive 2D dimension.
    pub dim_pick_first: Option<(usize, DVec2)>,
    // Cached 3D solid mesh for live Section View A-A slicing
    pub source_positions: Vec<DVec3>,
    pub source_triangles: Vec<[u32; 3]>,
    pub source_aabb_min: DVec3,
    pub source_aabb_max: DVec3,
    // Interactive Section View A-A controls
    pub section_enabled: bool,
    pub section_axis: usize, // 0=X, 1=Y, 2=Z
    pub section_pos_frac: f64,
    pub section_hatch_spacing: f64,
    // Interactive Detail View B controls
    pub detail_enabled: bool,
    pub detail_view_idx: usize,
    pub detail_u_frac: f64,
    pub detail_v_frac: f64,
    pub detail_radius_frac: f64,
    pub detail_scale: f64,
    // Interactive GD&T FCF draft fields
    pub draft_gdt_symbol: GdtSymbol,
    pub draft_gdt_tol: String,
    pub draft_gdt_datum_a: String,
    pub draft_gdt_datum_b: String,
    pub draft_gdt_view_idx: usize,
    pub last_unit_factor: f64,
    pub last_unit_suffix: String,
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
            annotations: DrawingAnnotations::default(),
            dim_tool_active: false,
            dim_pick_first: None,
            source_positions: Vec::new(),
            source_triangles: Vec::new(),
            source_aabb_min: DVec3::ZERO,
            source_aabb_max: DVec3::ZERO,
            section_enabled: false,
            section_axis: 1, // Y-plane cut (horizontal cut line across TOP view)
            section_pos_frac: 0.5,
            section_hatch_spacing: 0.28,
            detail_enabled: false,
            detail_view_idx: 0,
            detail_u_frac: 0.65,
            detail_v_frac: 0.65,
            detail_radius_frac: 0.26,
            detail_scale: 2.5,
            draft_gdt_symbol: GdtSymbol::Position,
            draft_gdt_tol: "Ø0.05".into(),
            draft_gdt_datum_a: "A".into(),
            draft_gdt_datum_b: "B".into(),
            draft_gdt_view_idx: 0,
            last_unit_factor: LengthUnit::Mm.factor(),
            last_unit_suffix: LengthUnit::Mm.suffix().into(),
            last_summary: "Select a B-Rep or Curved Solid and click Generate 4-View Drawing".into(),
        }
    }
}

fn push_unique_center_mark(marks: &mut Vec<CenterMark2D>, view_idx: usize, center: DVec2, radius: f64) {
    if !radius.is_finite() || radius < 0.04 {
        return;
    }
    let dup = marks.iter().any(|m| {
        m.view_idx == view_idx && (m.center - center).length() < (radius * 0.15).max(0.05)
    });
    if !dup {
        marks.push(CenterMark2D {
            view_idx,
            center,
            radius,
        });
    }
}

fn suggest_nominal_scale(views: &[HlrDrawing]) -> String {
    let mut max_span = 0.0_f64;
    for v in views.iter().take(3) {
        max_span = max_span
            .max(v.bounds_max.x - v.bounds_min.x)
            .max(v.bounds_max.y - v.bounds_min.y);
    }
    if max_span <= 1.5 {
        "2:1".into()
    } else if max_span <= 15.0 {
        "1:1".into()
    } else if max_span <= 60.0 {
        "1:2".into()
    } else if max_span <= 200.0 {
        "1:5".into()
    } else {
        "1:10".into()
    }
}

impl DrawingState {
    #[cfg(test)]
    pub fn generate_for_body(&mut self, body: &SceneBody) -> Result<String, String> {
        self.generate_for_body_annotated(body, LengthUnit::Mm, BOM_MATERIALS[0].0, BOM_MATERIALS[0].1)
    }

    pub fn generate_for_body_annotated(
        &mut self,
        body: &SceneBody,
        unit: LengthUnit,
        material: &str,
        density_g_cm3: f64,
    ) -> Result<String, String> {
        let presets = [
            ProjectionView::Top,
            ProjectionView::Front,
            ProjectionView::Right,
            ProjectionView::Isometric,
        ];
        let ortho_cams = [
            OrthoCamera::preset(ProjectionView::Top),
            OrthoCamera::preset(ProjectionView::Front),
            OrthoCamera::preset(ProjectionView::Right),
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

        // 1. Automatic Overall Bounding Dimensions (W × D × H across Top / Front / Right)
        let auto_dims = compute_auto_overall_dims(&views, unit.factor(), unit.suffix());

        // 2. Circular Center Marks: 2D loop detector + exact 3D analytic/polygonal bore & boss projection
        let mut center_marks = detect_view_center_marks(&views);
        match &body.kind {
            BodyKind::CurvedTrimmed { tbrep, solid } => {
                for &fid in &solid.faces {
                    let Some(face) = tbrep.faces.get(fid) else {
                        continue;
                    };
                    match &face.surface {
                        SurfaceGeom::Cylinder(cyl) => {
                            let axis = cyl.frame.z_axis.normalize();
                            for (vi, cam) in ortho_cams.iter().enumerate() {
                                if axis.dot(cam.view_dir).abs() > 0.92 {
                                    let (pt2, _) = cam.project(cyl.frame.origin);
                                    push_unique_center_mark(&mut center_marks, vi, pt2, cyl.radius);
                                }
                            }
                        }
                        SurfaceGeom::Sphere(sph) => {
                            for (vi, cam) in ortho_cams.iter().enumerate() {
                                let (pt2, _) = cam.project(sph.frame.origin);
                                push_unique_center_mark(&mut center_marks, vi, pt2, sph.radius);
                            }
                        }
                        SurfaceGeom::Cone(cone) => {
                            let axis = cone.frame.z_axis.normalize();
                            let r = (cone.height * cone.half_angle.tan()).max(0.1);
                            for (vi, cam) in ortho_cams.iter().enumerate() {
                                if axis.dot(cam.view_dir).abs() > 0.92 {
                                    let (pt2, _) = cam.project(cone.frame.origin);
                                    push_unique_center_mark(&mut center_marks, vi, pt2, r);
                                }
                            }
                        }
                        SurfaceGeom::Torus(tor) => {
                            let axis = tor.frame.z_axis.normalize();
                            for (vi, cam) in ortho_cams.iter().enumerate() {
                                if axis.dot(cam.view_dir).abs() > 0.92 {
                                    let (pt2, _) = cam.project(tor.frame.origin);
                                    push_unique_center_mark(
                                        &mut center_marks,
                                        vi,
                                        pt2,
                                        tor.major_radius,
                                    );
                                }
                            }
                        }
                        _ => {}
                    }
                }
            }
            BodyKind::SolidBRep { brep, solid } => {
                if let Some(sol) = brep.solids.get(*solid) {
                    for &fid in &sol.faces {
                        let Some(face) = brep.faces.get(fid) else {
                            continue;
                        };
                        // Analytic surface tags on polyhedral B-Rep faces
                        match &face.surface {
                            SurfaceGeom::Cylinder(cyl) => {
                                let axis = cyl.frame.z_axis.normalize();
                                for (vi, cam) in ortho_cams.iter().enumerate() {
                                    if axis.dot(cam.view_dir).abs() > 0.92 {
                                        let (pt2, _) = cam.project(cyl.frame.origin);
                                        push_unique_center_mark(
                                            &mut center_marks,
                                            vi,
                                            pt2,
                                            cyl.radius,
                                        );
                                    }
                                }
                            }
                            SurfaceGeom::Sphere(sph) => {
                                for (vi, cam) in ortho_cams.iter().enumerate() {
                                    let (pt2, _) = cam.project(sph.frame.origin);
                                    push_unique_center_mark(&mut center_marks, vi, pt2, sph.radius);
                                }
                            }
                            _ => {}
                        }
                        // Also detect circular N-gon planar caps (>= 10 vertices) for extruded/polygonal cylinders
                        if face.vertices.len() >= 10 {
                            let pts: Vec<DVec3> = face
                                .vertices
                                .iter()
                                .filter_map(|&vid| brep.vertices.get(vid).map(|v| v.point))
                                .collect();
                            if pts.len() >= 10 {
                                let cen = pts.iter().copied().fold(DVec3::ZERO, |a, b| a + b)
                                    / (pts.len() as f64);
                                let radii: Vec<f64> =
                                    pts.iter().map(|&p| (p - cen).length()).collect();
                                let mean_r = radii.iter().sum::<f64>() / (radii.len() as f64);
                                let max_dev = radii
                                    .iter()
                                    .map(|&r| (r - mean_r).abs())
                                    .fold(0.0_f64, f64::max);
                                if mean_r > 0.05 && max_dev <= mean_r * 0.05 + 1e-3 {
                                    let nrm = face.normal.normalize();
                                    for (vi, cam) in ortho_cams.iter().enumerate() {
                                        if nrm.dot(cam.view_dir).abs() > 0.92 {
                                            let (pt2, _) = cam.project(cen);
                                            push_unique_center_mark(
                                                &mut center_marks,
                                                vi,
                                                pt2,
                                                mean_r,
                                            );
                                        }
                                    }
                                }
                            }
                        }
                    }
                }
            }
            _ => {}
        }

        // 3. Populate editable Title Block metadata (mass, material, units, scale)
        let mass_g = if !body.cache.positions.is_empty() && !body.cache.triangles.is_empty() {
            let mp = compute_mass_properties(&body.cache.positions, &body.cache.triangles, 1.0);
            mp.volume.abs() * density_g_cm3
        } else {
            0.0
        };
        let mass_label = if mass_g >= 1000.0 {
            format!("{:.3} kg", mass_g * 0.001)
        } else if mass_g > 1e-4 {
            format!("{mass_g:.1} g")
        } else {
            "—".into()
        };
        let same_part = self.part_title == body.name || self.views.is_empty();
        self.annotations.title_block.part_name = body.name.clone();
        if self.annotations.title_block.part_number == "AE-1001"
            || (!same_part && self.annotations.title_block.part_number.starts_with("AE-"))
        {
            self.annotations.title_block.part_number = format!("AE-{:04}", 1000 + body.id);
        }
        self.annotations.title_block.material = material.to_string();
        self.annotations.title_block.mass_label = mass_label;
        self.annotations.title_block.units_label = unit.suffix().to_string();
        self.annotations.title_block.scale_label = suggest_nominal_scale(&views);
        self.annotations.auto_dims = auto_dims;
        self.annotations.radial_dims =
            compute_auto_radial_dims(&center_marks, unit.factor(), unit.suffix());
        self.annotations.center_marks = center_marks;
        if !same_part {
            self.annotations.user_dims.clear();
            self.annotations.gdt_callouts.clear();
        }
        self.dim_pick_first = None;
        self.last_unit_factor = unit.factor();
        self.last_unit_suffix = unit.suffix().to_string();

        // Cache 3D solid mesh for live Section View A-A slicing
        self.source_positions = body.cache.positions.clone();
        self.source_triangles = body.cache.triangles.clone();
        self.source_aabb_min = body.cache.aabb_min;
        self.source_aabb_max = body.cache.aabb_max;

        let vis: usize = views.iter().map(HlrDrawing::visible_count).sum();
        let hid: usize = views.iter().map(HlrDrawing::hidden_count).sum();
        let sil: usize = views.iter().map(HlrDrawing::silhouette_count).sum();
        let ndims = self.annotations.auto_dims.len();
        let ncent = self.annotations.center_marks.len();
        let nrad = self.annotations.radial_dims.len();
        self.part_title = body.name.clone();
        self.views = views;
        self.rebuild_auxiliary_views();
        self.preview_open = true;
        let msg = format!(
            "HLR 4-View '{}': {} vis, {} hid, {} sil · {} auto dims · {} Ø/center marks",
            body.name, vis, hid, sil, ndims, ncent.max(nrad)
        );
        self.last_summary = msg.clone();
        Ok(msg)
    }

    /// Recomputes live **Section View A-A** (45° ANSI/ISO hatching) and **Detail View B**
    /// (magnified circular clip) from cached geometry & current inspector parameters.
    pub fn rebuild_auxiliary_views(&mut self) {
        if self.section_enabled && !self.source_positions.is_empty() && !self.source_triangles.is_empty() {
            let (lo, hi) = match self.section_axis {
                0 => (self.source_aabb_min.x, self.source_aabb_max.x),
                1 => (self.source_aabb_min.y, self.source_aabb_max.y),
                _ => (self.source_aabb_min.z, self.source_aabb_max.z),
            };
            let pos = lo + (hi - lo) * self.section_pos_frac.clamp(0.05, 0.95);
            self.annotations.section_view = compute_section_view_2d(
                &self.source_positions,
                &self.source_triangles,
                self.section_axis,
                pos,
                "A",
                self.section_hatch_spacing.max(0.06),
            );
        } else {
            self.annotations.section_view = None;
        }

        if self.detail_enabled && !self.views.is_empty() {
            let vi = self.detail_view_idx.min(self.views.len().saturating_sub(1));
            let v = &self.views[vi];
            let dx = (v.bounds_max.x - v.bounds_min.x).max(0.1);
            let dy = (v.bounds_max.y - v.bounds_min.y).max(0.1);
            let cx = v.bounds_min.x + dx * self.detail_u_frac.clamp(0.05, 0.95);
            let cy = v.bounds_min.y + dy * self.detail_v_frac.clamp(0.05, 0.95);
            let r = dx.max(dy) * self.detail_radius_frac.clamp(0.10, 0.55);
            self.annotations.detail_view = compute_detail_view_2d(
                &self.views,
                vi,
                DVec2::new(cx, cy),
                r,
                self.detail_scale,
                "B",
            );
        } else {
            self.annotations.detail_view = None;
        }
    }

    /// Adds a custom ASME Y14.5 GD&T Feature Control Frame or Surface Finish callout on `draft_gdt_view_idx`.
    pub fn add_gdt_callout(&mut self) -> Result<String, String> {
        let vi = self.draft_gdt_view_idx.min(self.views.len().saturating_sub(1));
        let Some(v) = self.views.get(vi) else {
            return Err("Generate a 4-View HLR drawing first".into());
        };
        let n_existing = self
            .annotations
            .gdt_callouts
            .iter()
            .filter(|g| g.view_idx == vi)
            .count();
        let dx = (v.bounds_max.x - v.bounds_min.x).max(0.5);
        let dy = (v.bounds_max.y - v.bounds_min.y).max(0.5);
        let anchor = if matches!(
            self.draft_gdt_symbol,
            GdtSymbol::Position | GdtSymbol::Concentricity | GdtSymbol::Cylindricity
        ) && let Some(cm) = self
            .annotations
            .center_marks
            .iter()
            .find(|c| c.view_idx == vi)
        {
            cm.center + DVec2::new(cm.radius, 0.0)
        } else {
            DVec2::new(
                v.bounds_min.x + dx * (0.25 + 0.25 * (n_existing % 3) as f64),
                v.bounds_max.y,
            )
        };
        let elbow = DVec2::new(
            v.bounds_max.x + dx * 0.16,
            v.bounds_max.y - dy * (0.18 * (n_existing as f64)) + dy * 0.22,
        );
        let callout = GdtCallout2D {
            view_idx: vi,
            anchor,
            leader_elbow: elbow,
            symbol: self.draft_gdt_symbol,
            tolerance: self.draft_gdt_tol.trim().to_string(),
            datum_a: self.draft_gdt_datum_a.trim().to_string(),
            datum_b: self.draft_gdt_datum_b.trim().to_string(),
        };
        let txt = callout.display_text();
        self.annotations.gdt_callouts.push(callout);
        self.annotations.show_gdt_callouts = true;
        Ok(format!("Added GD&T FCF: {txt}"))
    }

    /// Populates standard ASME Y14.5 manufacturing GD&T callouts (Flatness Datum A, Perpendicularity,
    /// True Position on circular features, and Ra 1.6 µm machined surface finish).
    pub fn populate_auto_gdt(&mut self) -> Result<String, String> {
        if self.views.len() < 2 {
            return Err("Generate a 4-View HLR drawing first".into());
        }
        self.annotations.gdt_callouts.clear();
        // 1. Flatness Datum A on FRONT view base
        let front = &self.views[1];
        let fdx = (front.bounds_max.x - front.bounds_min.x).max(0.5);
        let fdy = (front.bounds_max.y - front.bounds_min.y).max(0.5);
        self.annotations.gdt_callouts.push(GdtCallout2D {
            view_idx: 1,
            anchor: DVec2::new(0.5 * (front.bounds_min.x + front.bounds_max.x), front.bounds_min.y),
            leader_elbow: DVec2::new(front.bounds_max.x + fdx * 0.16, front.bounds_min.y - fdy * 0.12),
            symbol: GdtSymbol::Flatness,
            tolerance: "0.02".into(),
            datum_a: "A".into(),
            datum_b: String::new(),
        });
        // 2. Machined surface finish Ra 1.6 on FRONT view top surface
        self.annotations.gdt_callouts.push(GdtCallout2D {
            view_idx: 1,
            anchor: DVec2::new(front.bounds_min.x + fdx * 0.3, front.bounds_max.y),
            leader_elbow: DVec2::new(front.bounds_min.x - fdx * 0.12, front.bounds_max.y + fdy * 0.22),
            symbol: GdtSymbol::SurfaceRoughness,
            tolerance: "1.6".into(),
            datum_a: String::new(),
            datum_b: String::new(),
        });
        // 3. True Position on TOP view circular hole/boss (or Perpendicularity if prismatic)
        let top = &self.views[0];
        let tdx = (top.bounds_max.x - top.bounds_min.x).max(0.5);
        let tdy = (top.bounds_max.y - top.bounds_min.y).max(0.5);
        if let Some(cm) = self.annotations.center_marks.iter().find(|c| c.view_idx == 0) {
            self.annotations.gdt_callouts.push(GdtCallout2D {
                view_idx: 0,
                anchor: cm.center + DVec2::new(cm.radius * 0.707, cm.radius * 0.707),
                leader_elbow: DVec2::new(top.bounds_max.x + tdx * 0.14, top.bounds_max.y + tdy * 0.16),
                symbol: GdtSymbol::Position,
                tolerance: "Ø0.05".into(),
                datum_a: "A".into(),
                datum_b: "B".into(),
            });
        } else {
            self.annotations.gdt_callouts.push(GdtCallout2D {
                view_idx: 0,
                anchor: DVec2::new(top.bounds_max.x, 0.5 * (top.bounds_min.y + top.bounds_max.y)),
                leader_elbow: DVec2::new(top.bounds_max.x + tdx * 0.18, top.bounds_max.y + tdy * 0.14),
                symbol: GdtSymbol::Perpendicularity,
                tolerance: "0.05".into(),
                datum_a: "A".into(),
                datum_b: String::new(),
            });
        }
        self.annotations.show_gdt_callouts = true;
        Ok(format!(
            "Applied {} ASME Y14.5 GD&T / Surface Finish callouts",
            self.annotations.gdt_callouts.len()
        ))
    }

    /// Re-formats automatic, radial, and user dimension labels if the active workspace `LengthUnit` changed.
    pub fn sync_units(&mut self, unit: LengthUnit) {
        if (self.last_unit_factor - unit.factor()).abs() < 1e-12
            && self.last_unit_suffix == unit.suffix()
        {
            return;
        }
        self.last_unit_factor = unit.factor();
        self.last_unit_suffix = unit.suffix().to_string();
        self.annotations.title_block.units_label = unit.suffix().to_string();
        if !self.views.is_empty() {
            self.annotations.auto_dims =
                compute_auto_overall_dims(&self.views, unit.factor(), unit.suffix());
        }
        for r in &mut self.annotations.radial_dims {
            let val = if r.is_diameter { 2.0 * r.radius } else { r.radius };
            let prefix = if r.is_diameter { "Ø" } else { "R" };
            r.label = format!("{prefix}{:.2} {}", val * unit.factor(), unit.suffix());
        }
        for d in &mut self.annotations.user_dims {
            let dist = (d.p2 - d.p1).length();
            d.label = format!("{:.2} {}", dist * unit.factor(), unit.suffix());
        }
    }

    /// Adds a user-placed interactive 2D point-to-point linear dimension in view `view_idx`.
    pub fn add_user_dim(
        &mut self,
        view_idx: usize,
        p1: DVec2,
        p2: DVec2,
        unit: LengthUnit,
    ) -> Option<String> {
        let dist = (p2 - p1).length();
        if dist < 1e-5 {
            return None;
        }
        let (span, vcenter) = self
            .views
            .get(view_idx)
            .map(|v| {
                let sp = (v.bounds_max.x - v.bounds_min.x)
                    .max(v.bounds_max.y - v.bounds_min.y)
                    .max(1.0);
                (sp, (v.bounds_min + v.bounds_max) * 0.5)
            })
            .unwrap_or((4.0, DVec2::ZERO));
        // Push the dimension line outward away from the view center
        let dir = (p2 - p1) / dist;
        let n = DVec2::new(-dir.y, dir.x);
        let mid = (p1 + p2) * 0.5;
        let sign = if (mid - vcenter).dot(n) >= 0.0 { 1.0 } else { -1.0 };
        let offset = span * 0.13 * sign;
        let label = format!("{:.2} {}", dist * unit.factor(), unit.suffix());
        self.annotations.user_dims.push(LinearDim2D {
            view_idx,
            p1,
            p2,
            offset,
            label: label.clone(),
            is_auto: false,
        });
        Some(label)
    }

    pub fn clear_user_dims(&mut self) {
        self.annotations.user_dims.clear();
        self.dim_pick_first = None;
    }

    pub fn export_svg(&self) -> Result<(String, String), String> {
        if self.views.is_empty() {
            return Err("Generate a 4-View HLR drawing first".into());
        }
        let (w, h) = match self.annotations.title_block.standard {
            SheetStandard::IsoA3 => (1260.0, 891.0),
            SheetStandard::AnsiB => (1292.0, 836.0),
        };
        Ok((
            format!("{}_sheet", self.part_title.replace(' ', "_")),
            export_annotated_sheet_svg(&self.views, &self.annotations, w, h),
        ))
    }

    pub fn export_dxf(&self) -> Result<(String, String), String> {
        if self.views.is_empty() {
            return Err("Generate a 4-View HLR drawing first".into());
        }
        Ok((
            format!("{}_sheet", self.part_title.replace(' ', "_")),
            export_annotated_sheet_dxf(&self.views, &self.annotations),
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

/// Cutting tool library entry with geometry, spindle RPM, and cutting/plunge feed rates.
#[derive(Debug, Clone)]
pub struct CamToolEntry {
    pub number: u32,
    pub name: String,
    pub tool: ToolGeometry,
    pub spindle_rpm: u32,
    pub feed_mm_min: f64,
    pub plunge_mm_min: f64,
}

impl CamToolEntry {
    pub fn default_library() -> Vec<Self> {
        vec![
            Self {
                number: 1,
                name: "T01 Ø0.70 Flat End Mill".into(),
                tool: ToolGeometry::FlatEndMill { radius: 0.35, flute_length: 6.0 },
                spindle_rpm: 12000,
                feed_mm_min: 1400.0,
                plunge_mm_min: 350.0,
            },
            Self {
                number: 2,
                name: "T02 Ø0.60 Ball End Mill".into(),
                tool: ToolGeometry::BallEndMill { radius: 0.30, flute_length: 6.0 },
                spindle_rpm: 16000,
                feed_mm_min: 1600.0,
                plunge_mm_min: 400.0,
            },
            Self {
                number: 3,
                name: "T03 Ø0.80 Bull-Nose Mill".into(),
                tool: ToolGeometry::BullNoseMill {
                    radius: 0.40,
                    corner_radius: 0.12,
                    flute_length: 6.0,
                },
                spindle_rpm: 14000,
                feed_mm_min: 1500.0,
                plunge_mm_min: 360.0,
            },
            Self {
                number: 4,
                name: "T04 Ø0.50 Peck Drill".into(),
                tool: ToolGeometry::FlatEndMill { radius: 0.25, flute_length: 8.0 },
                spindle_rpm: 6500,
                feed_mm_min: 450.0,
                plunge_mm_min: 220.0,
            },
            Self {
                number: 5,
                name: "T05 Ø1.40 Face Mill".into(),
                tool: ToolGeometry::FlatEndMill { radius: 0.70, flute_length: 4.0 },
                spindle_rpm: 9000,
                feed_mm_min: 2000.0,
                plunge_mm_min: 500.0,
            },
        ]
    }
}

/// Work Coordinate System (WCS) origin placement relative to the billet stock box.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub enum WcsOriginPreset {
    #[default]
    StockTopCenter,
    StockTopMinXy,
    PartOrigin,
}

impl WcsOriginPreset {
    pub fn label(self) -> &'static str {
        match self {
            Self::StockTopCenter => "Stock Top Center",
            Self::StockTopMinXy => "Stock Top Corner (Min XY)",
            Self::PartOrigin => "World Origin (0,0,0)",
        }
    }
}

/// Individual machining operation type inside the Multi-Operation CAM Setup tree.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum CamOpKind {
    FaceMill,
    Pocket25D,
    Contour25D,
    PeckDrill,
    Surface3Axis,
    Waterline,
    Indexed5Axis,
}

impl CamOpKind {
    pub fn label(self) -> &'static str {
        match self {
            Self::FaceMill => "Face Mill",
            Self::Pocket25D => "2.5D Pocket",
            Self::Contour25D => "2.5D Contour",
            Self::PeckDrill => "Peck Drill",
            Self::Surface3Axis => "3-Axis Finish",
            Self::Waterline => "Waterline Z",
            Self::Indexed5Axis => "3+2 5-Axis",
        }
    }

    pub fn default_tool_idx(self) -> usize {
        match self {
            Self::FaceMill => 4,
            Self::Pocket25D | Self::Contour25D => 0,
            Self::PeckDrill => 3,
            Self::Surface3Axis | Self::Indexed5Axis => 1,
            Self::Waterline => 2,
        }
    }
}

/// Single operation row inside a Multi-Operation CNC Setup Tree.
#[derive(Debug, Clone)]
pub struct CamOperation {
    pub id: u64,
    pub name: String,
    pub kind: CamOpKind,
    pub enabled: bool,
    pub tool_idx: usize,
    pub stepover: f64,
    pub stepdown: f64,
    pub tilt_deg: f64,
    pub toolpath: Option<Toolpath>,
    pub indexed: Option<IndexedToolpath>,
    pub gouge: Option<GougeCheckReport>,
    pub summary: String,
}

/// Interactive Multi-Operation CNC CAM Setup, Stock/WCS, Tool Library & 3D Printing Slicer state.
#[derive(Debug, Clone)]
pub struct CamState {
    pub mode: CamSubMode,
    pub setup_view_open: bool,
    pub tool_radius: f64,
    pub stepdown: f64,
    pub stepover: f64,
    pub safe_z: f64,
    pub tilt_deg: f64,
    // Stock Box & WCS Origin
    pub stock_pad_xy: f64,
    pub stock_pad_z_top: f64,
    pub stock_pad_z_bot: f64,
    pub stock_min: DVec3,
    pub stock_max: DVec3,
    pub has_stock: bool,
    pub show_stock_box: bool,
    pub wcs_preset: WcsOriginPreset,
    pub wcs_code_idx: usize, // 0=G54, 1=G55, 2=G56
    pub wcs_origin: DVec3,
    pub show_wcs_triad: bool,
    // Tool Library & Multi-Op Setup Tree
    pub tools: Vec<CamToolEntry>,
    pub active_tool_idx: usize,
    pub operations: Vec<CamOperation>,
    next_op_id: u64,
    pub post_processor: PostProcessor,
    pub use_coolant: bool,
    pub total_setup_time_min: f64,
    pub total_setup_gouges: usize,
    // Additive slicing parameters
    pub layer_height: f64,
    pub infill_gyroid: bool,
    pub infill_density: f64,
    pub active_layer: usize,
    pub show_all_layers: bool,
    pub show_overlay: bool,
    pub sim_playing: bool,
    pub sim_progress: f64,
    pub sim_speed: f64,
    // Results (unified playback / quick op)
    pub toolpath: Option<Toolpath>,
    pub indexed: Option<IndexedToolpath>,
    pub gouge: Option<GougeCheckReport>,
    pub additive_plan: Option<AdditiveSlicePlan>,
    pub gcode_preview: String,
    pub last_summary: String,
}

impl Default for CamState {
    fn default() -> Self {
        let mut s = Self {
            mode: CamSubMode::Surface3Axis,
            setup_view_open: true,
            tool_radius: 0.35,
            stepdown: 0.5,
            stepover: 0.45,
            safe_z: 5.0,
            tilt_deg: 35.0,
            stock_pad_xy: 0.35,
            stock_pad_z_top: 0.25,
            stock_pad_z_bot: 0.15,
            stock_min: DVec3::ZERO,
            stock_max: DVec3::ZERO,
            has_stock: false,
            show_stock_box: true,
            wcs_preset: WcsOriginPreset::StockTopCenter,
            wcs_code_idx: 0,
            wcs_origin: DVec3::ZERO,
            show_wcs_triad: true,
            tools: CamToolEntry::default_library(),
            active_tool_idx: 0,
            operations: Vec::new(),
            next_op_id: 1,
            post_processor: PostProcessor::FanucIso,
            use_coolant: true,
            total_setup_time_min: 0.0,
            total_setup_gouges: 0,
            layer_height: 0.25,
            infill_gyroid: true,
            infill_density: 0.25,
            active_layer: 0,
            show_all_layers: false,
            show_overlay: true,
            sim_playing: false,
            sim_progress: 1.0,
            sim_speed: 0.14,
            toolpath: None,
            indexed: None,
            gouge: None,
            additive_plan: None,
            gcode_preview: String::new(),
            last_summary: "Select a solid to generate Multi-Op CNC Setup or 3D Print slices".into(),
        };
        s.add_default_setup_ops();
        s
    }
}

fn detect_drill_holes_for_body(body: &SceneBody) -> Vec<DVec2> {
    let mut holes: Vec<DVec2> = Vec::new();
    let push_unique = |list: &mut Vec<DVec2>, pt: DVec2| {
        if !list.iter().any(|&q| (q - pt).length() < 0.12) {
            list.push(pt);
        }
    };
    match &body.kind {
        BodyKind::CurvedTrimmed { tbrep, solid } => {
            let rec = recognize_trimmed_features(tbrep, solid);
            for f in rec.features {
                if let RecognizedFeature::CylindricalHole {
                    axis_origin,
                    axis_dir,
                    ..
                } = f
                    && axis_dir.normalize().z.abs() > 0.90
                {
                    push_unique(&mut holes, DVec2::new(axis_origin.x, axis_origin.y));
                }
            }
        }
        BodyKind::SolidBRep { brep, solid } => {
            if let Some(sol) = brep.solids.get(*solid) {
                for &fid in &sol.faces {
                    if let Some(face) = brep.faces.get(fid)
                        && face.normal.z.abs() > 0.90
                        && face.vertices.len() >= 10
                    {
                        let pts: Vec<DVec3> = face
                            .vertices
                            .iter()
                            .filter_map(|&v| brep.vertices.get(v).map(|vt| vt.point))
                            .collect();
                        let cen = pts.iter().copied().fold(DVec3::ZERO, |a, b| a + b)
                            / (pts.len() as f64);
                        push_unique(&mut holes, DVec2::new(cen.x, cen.y));
                    }
                }
            }
        }
        _ => {}
    }
    if holes.is_empty() {
        let min = body.cache.aabb_min;
        let max = body.cache.aabb_max;
        let inset_x = (max.x - min.x) * 0.22;
        let inset_y = (max.y - min.y) * 0.22;
        holes = vec![
            DVec2::new(min.x + inset_x, min.y + inset_y),
            DVec2::new(max.x - inset_x, min.y + inset_y),
            DVec2::new(max.x - inset_x, max.y - inset_y),
            DVec2::new(min.x + inset_x, max.y - inset_y),
        ];
    }
    holes
}

impl CamState {
    pub fn wcs_code(&self) -> &'static str {
        match self.wcs_code_idx {
            1 => "G55",
            2 => "G56",
            _ => "G54",
        }
    }

    pub fn compute_stock_and_wcs(&mut self, body: &SceneBody) {
        let pad_xy = self.stock_pad_xy.clamp(0.0, 10.0);
        let pad_top = self.stock_pad_z_top.clamp(0.0, 10.0);
        let pad_bot = self.stock_pad_z_bot.clamp(0.0, 10.0);
        self.stock_min = DVec3::new(
            body.cache.aabb_min.x - pad_xy,
            body.cache.aabb_min.y - pad_xy,
            body.cache.aabb_min.z - pad_bot,
        );
        self.stock_max = DVec3::new(
            body.cache.aabb_max.x + pad_xy,
            body.cache.aabb_max.y + pad_xy,
            body.cache.aabb_max.z + pad_top,
        );
        self.has_stock = true;
        self.wcs_origin = match self.wcs_preset {
            WcsOriginPreset::StockTopCenter => DVec3::new(
                0.5 * (self.stock_min.x + self.stock_max.x),
                0.5 * (self.stock_min.y + self.stock_max.y),
                self.stock_max.z,
            ),
            WcsOriginPreset::StockTopMinXy => {
                DVec3::new(self.stock_min.x, self.stock_min.y, self.stock_max.z)
            }
            WcsOriginPreset::PartOrigin => DVec3::ZERO,
        };
    }

    pub fn add_operation(&mut self, kind: CamOpKind) -> u64 {
        let id = self.next_op_id;
        self.next_op_id += 1;
        let tool_idx = kind.default_tool_idx().min(self.tools.len().saturating_sub(1));
        self.operations.push(CamOperation {
            id,
            name: format!("Op{id}: {}", kind.label()),
            kind,
            enabled: true,
            tool_idx,
            stepover: self.stepover.clamp(0.15, 2.0),
            stepdown: self.stepdown.clamp(0.15, 2.5),
            tilt_deg: self.tilt_deg,
            toolpath: None,
            indexed: None,
            gouge: None,
            summary: "Pending".into(),
        });
        id
    }

    pub fn sync_next_op_id(&mut self) {
        self.next_op_id = self.operations.iter().map(|o| o.id).max().unwrap_or(0) + 1;
    }

    pub fn add_default_setup_ops(&mut self) {
        self.operations.clear();
        self.next_op_id = 1;
        self.add_operation(CamOpKind::FaceMill);
        self.add_operation(CamOpKind::Contour25D);
        self.add_operation(CamOpKind::Surface3Axis);
    }

    /// Generates all enabled operations in the Multi-Operation CAM Setup Tree against `body`,
    /// verifies every milling operation for BVH gouges, stitches a continuous animated simulation
    /// timeline across all ops, and post-processes WCS-shifted multi-tool G-code!
    pub fn generate_setup_for_body(&mut self, body: &SceneBody) -> Result<String, String> {
        let c = &body.cache;
        if c.positions.is_empty() || c.triangles.is_empty() {
            return Err("Selected body has no surface triangles for CAM Setup".into());
        }
        if self.operations.iter().all(|o| !o.enabled) {
            return Err("Enable or add at least one CAM operation in the Setup Tree".into());
        }
        self.compute_stock_and_wcs(body);
        self.additive_plan = None;
        self.indexed = None;
        self.sim_playing = false;
        self.sim_progress = 1.0;

        let z_part_min = c.aabb_min.z;
        let z_part_max = c.aabb_max.z;
        let z_stock_top = self.stock_max.z;
        let safe_z = (z_stock_top + 1.8).max(self.safe_z);
        let holes_xy = detect_drill_holes_for_body(body);
        let part_rect_ccw = vec![
            DVec2::new(c.aabb_min.x, c.aabb_min.y),
            DVec2::new(c.aabb_max.x, c.aabb_min.y),
            DVec2::new(c.aabb_max.x, c.aabb_max.y),
            DVec2::new(c.aabb_min.x, c.aabb_max.y),
        ];

        let mut total_time = 0.0_f64;
        let mut total_gouges = 0usize;
        let mut combined_moves: Vec<ToolpathMove> = Vec::new();
        let mut op_cfgs: Vec<(usize, CamConfig)> = Vec::new();
        let mut planned_count = 0usize;

        for oi in 0..self.operations.len() {
            if !self.operations[oi].enabled {
                self.operations[oi].toolpath = None;
                self.operations[oi].indexed = None;
                self.operations[oi].gouge = None;
                self.operations[oi].summary = "Suppressed".into();
                continue;
            }
            let tool_idx = self.operations[oi]
                .tool_idx
                .min(self.tools.len().saturating_sub(1));
            let t_entry = self.tools[tool_idx].clone();
            let cfg = CamConfig {
                feed_rate_mm_min: t_entry.feed_mm_min,
                plunge_rate_mm_min: t_entry.plunge_mm_min,
                spindle_rpm: t_entry.spindle_rpm,
                safe_z,
                rapid_clearance_z: z_stock_top + 0.6,
                stepdown: self.operations[oi].stepdown.clamp(0.1, 4.0),
                stepover: self.operations[oi].stepover.clamp(0.1, 4.0),
            };
            let op_name = self.operations[oi].name.clone();
            let op_kind = self.operations[oi].kind;
            let op_tilt = self.operations[oi].tilt_deg;

            let (tp_res, idx_res, gouge_res) = match op_kind {
                CamOpKind::FaceMill => {
                    let tp = generate_face_milling_toolpath(
                        &op_name,
                        DVec2::new(self.stock_min.x, self.stock_min.y),
                        DVec2::new(self.stock_max.x, self.stock_max.y),
                        z_stock_top,
                        z_part_max,
                        t_entry.tool,
                        cfg,
                    );
                    let g = verify_toolpath_gouge_free(&c.positions, &c.triangles, &tp, 0.05);
                    (Some(tp), None, Some(g))
                }
                CamOpKind::Pocket25D => {
                    let tp = generate_25d_pocket_toolpath(
                        &op_name,
                        &part_rect_ccw,
                        &[],
                        z_part_max,
                        z_part_min + (z_part_max - z_part_min) * 0.35,
                        t_entry.tool,
                        cfg,
                    );
                    (Some(tp), None, None)
                }
                CamOpKind::Contour25D => {
                    // Add 0.02 radial wall clearance (stock-to-leave) so vertical wall top edges stay strictly outside R
                    let clear_rect = vec![
                        DVec2::new(c.aabb_min.x - 0.02, c.aabb_min.y - 0.02),
                        DVec2::new(c.aabb_max.x + 0.02, c.aabb_min.y - 0.02),
                        DVec2::new(c.aabb_max.x + 0.02, c.aabb_max.y + 0.02),
                        DVec2::new(c.aabb_min.x - 0.02, c.aabb_max.y + 0.02),
                    ];
                    let tp = generate_25d_profile_contour(
                        &op_name,
                        &clear_rect,
                        z_part_max,
                        z_part_min,
                        true,
                        t_entry.tool,
                        cfg,
                    );
                    let g = verify_toolpath_gouge_free(&c.positions, &c.triangles, &tp, 0.05);
                    (Some(tp), None, Some(g))
                }
                CamOpKind::PeckDrill => {
                    let tp = generate_peck_drilling_toolpath(
                        &op_name,
                        &holes_xy,
                        z_part_max,
                        z_part_min,
                        cfg.stepdown,
                        t_entry.tool,
                        cfg,
                    );
                    (Some(tp), None, None)
                }
                CamOpKind::Surface3Axis => {
                    let tp = generate_3axis_parallel_finishing(
                        &op_name,
                        &c.positions,
                        &c.triangles,
                        t_entry.tool,
                        0.0,
                        0.05,
                        cfg.stepover.clamp(0.18, 2.0),
                        cfg,
                    );
                    let g = verify_toolpath_gouge_free(&c.positions, &c.triangles, &tp, 0.05);
                    (Some(tp), None, Some(g))
                }
                CamOpKind::Waterline => {
                    let tp = if let BodyKind::SolidBRep { brep, solid } = &body.kind {
                        generate_constant_z_waterline_brep(
                            &op_name,
                            brep,
                            *solid,
                            t_entry.tool,
                            z_part_max,
                            z_part_min,
                            cfg.stepdown,
                            cfg,
                        )
                    } else {
                        generate_25d_profile_contour(
                            &op_name,
                            &part_rect_ccw,
                            z_part_max,
                            z_part_min,
                            true,
                            t_entry.tool,
                            cfg,
                        )
                    };
                    let g = verify_toolpath_gouge_free(&c.positions, &c.triangles, &tp, 0.06);
                    (Some(tp), None, Some(g))
                }
                CamOpKind::Indexed5Axis => {
                    let rad = op_tilt.clamp(5.0, 75.0).to_radians();
                    let ori = IndexedOrientation::from_tool_axis(
                        "tilt_x",
                        DVec3::new(rad.sin(), 0.0, rad.cos()),
                    );
                    let idx = generate_indexed_5axis_finishing(
                        &op_name,
                        &c.positions,
                        &c.triangles,
                        ori,
                        t_entry.tool,
                        0.0,
                        0.08,
                        cfg.stepover.clamp(0.22, 2.0),
                        cfg,
                    );
                    let tp = Toolpath::from_moves(
                        &op_name,
                        t_entry.tool,
                        idx.world_moves.clone(),
                        cfg,
                    );
                    let g = idx.gouge_report;
                    (Some(tp), Some(idx), Some(g))
                }
            };

            if let Some(ref g) = gouge_res
                && !g.is_gouge_free
            {
                total_gouges += g.gouge_count;
            }
            if let Some(ref tp) = tp_res {
                total_time += tp.estimated_time_min;
                combined_moves.extend_from_slice(&tp.moves);
                let g_txt = match gouge_res {
                    Some(g) if g.is_gouge_free => "✓ 0 Gouges",
                    Some(_) => "⚠ Gouge",
                    None => "Drill/Pkt",
                };
                self.operations[oi].summary = format!(
                    "T{:02} · {} moves · {:.2} min · {g_txt}",
                    t_entry.number,
                    tp.moves.len(),
                    tp.estimated_time_min
                );
                op_cfgs.push((oi, cfg));
                planned_count += 1;
            }
            self.operations[oi].toolpath = tp_res;
            self.operations[oi].indexed = idx_res;
            self.operations[oi].gouge = gouge_res;
        }

        // Post-process unified WCS-shifted Multi-Operation G-code program
        let programs: Vec<SetupOperationProgram<'_>> = op_cfgs
            .iter()
            .filter_map(|&(oi, cfg)| {
                let op = &self.operations[oi];
                let tp = op.toolpath.as_ref()?;
                let t = &self.tools[op.tool_idx.min(self.tools.len() - 1)];
                Some(SetupOperationProgram {
                    tool_number: t.number,
                    tool_label: t.name.as_str(),
                    toolpath: tp,
                    cfg,
                    use_coolant: self.use_coolant,
                })
            })
            .collect();
        self.gcode_preview = export_multi_op_setup_gcode(
            &format!("{} Setup", body.name),
            self.wcs_origin,
            self.wcs_code(),
            self.post_processor,
            &programs,
        );

        let sim_tool = self.tools[self.active_tool_idx.min(self.tools.len() - 1)].tool;
        self.toolpath = Some(Toolpath::from_moves(
            format!("{} Multi-Op Setup", body.name),
            sim_tool,
            combined_moves,
            CamConfig::default(),
        ));
        self.total_setup_time_min = total_time;
        self.total_setup_gouges = total_gouges;

        let msg = format!(
            "CAM Setup ({} ops, {}, {}): {:.2} min · {}",
            planned_count,
            self.wcs_code(),
            self.post_processor.short_code(),
            total_time,
            if total_gouges == 0 {
                "0 GOUGES (OK)".to_string()
            } else {
                format!("{total_gouges} GOUGE(S)")
            }
        );
        self.last_summary = msg.clone();
        Ok(msg)
    }

    pub fn generate_for_body(&mut self, body: &SceneBody) -> Result<String, String> {
        self.compute_stock_and_wcs(body);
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
        self.sim_playing = false;
        self.sim_progress = 1.0;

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

    /// Advances active CNC toolpath or 3D-print layer playback by `dt_sec`. Returns `true` if animating.
    pub fn step_simulation(&mut self, dt_sec: f64) -> bool {
        if !self.sim_playing {
            return false;
        }
        self.sim_progress = (self.sim_progress + dt_sec.max(0.0) * self.sim_speed).clamp(0.0, 1.0);
        if let Some(plan) = &self.additive_plan
            && !plan.layers.is_empty()
        {
            let max_l = plan.layers.len() - 1;
            self.active_layer = ((self.sim_progress * max_l as f64).round() as usize).min(max_l);
        }
        if self.sim_progress >= 1.0 {
            self.sim_playing = false;
        }
        true
    }

    /// Returns the interpolated active 3D cutter / print-head position and active motion tag.
    pub fn active_tool_pos(&self) -> Option<(DVec3, &'static str)> {
        if let Some(tp) = &self.toolpath {
            return sample_moves_at(&tp.moves, self.sim_progress);
        }
        if let Some(idx) = &self.indexed {
            return sample_moves_at(&idx.world_moves, self.sim_progress);
        }
        if let Some(plan) = &self.additive_plan
            && !plan.layers.is_empty()
        {
            let li = self.active_layer.min(plan.layers.len() - 1);
            let layer = &plan.layers[li];
            if let Some(lp) = layer.perimeters.first()
                && !lp.is_empty()
            {
                let frac = (self.sim_progress * plan.layers.len() as f64).fract();
                let seg_f = frac * lp.len() as f64;
                let idx = (seg_f.floor() as usize) % lp.len();
                let next = (idx + 1) % lp.len();
                let t = seg_f.fract();
                let p = lp[idx] * (1.0 - t) + lp[next] * t;
                return Some((DVec3::new(p.x, p.y, layer.z), "EXTRUDE"));
            }
        }
        None
    }
}

fn sample_moves_at(moves: &[kernel_cam::ToolpathMove], progress: f64) -> Option<(DVec3, &'static str)> {
    if moves.is_empty() {
        return None;
    }
    if moves.len() == 1 {
        let tag = match moves[0].kind {
            MoveKind::Rapid => "G0 RAPID",
            MoveKind::Plunge => "G1 PLUNGE",
            MoveKind::LinearCut => "G1 CUT",
        };
        return Some((moves[0].target, tag));
    }
    let f = progress.clamp(0.0, 1.0) * (moves.len() - 1) as f64;
    let i0 = (f.floor() as usize).min(moves.len() - 2);
    let t = f - i0 as f64;
    let p = moves[i0].target * (1.0 - t) + moves[i0 + 1].target * t;
    let tag = match moves[i0 + 1].kind {
        MoveKind::Rapid => "G0 RAPID",
        MoveKind::Plunge => "G1 PLUNGE",
        MoveKind::LinearCut => "G1 CUT",
    };
    Some((p, tag))
}

/// Active FEA / Thermal / Topology Optimization sub-mode.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum FeaSubMode {
    StaticModal,
    Thermal,
    TopOpt,
}

/// Interactive 3D viewport face-picking mode for assigning FEA boundary conditions directly on a B-Rep solid.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub enum FeaBcPickMode {
    #[default]
    None,
    FixedSupport,
    ForceLoad,
    PressureLoad,
    ThermalCold,
    ThermalHot,
}

impl FeaBcPickMode {
    pub fn label(self) -> &'static str {
        match self {
            Self::None => "Off",
            Self::FixedSupport => "Pick Fixed Face",
            Self::ForceLoad => "Pick Force Face",
            Self::PressureLoad => "Pick Pressure Face",
            Self::ThermalCold => "Pick Cold Face",
            Self::ThermalHot => "Pick Hot Face",
        }
    }
}

/// Mechanical surface load type applied to a picked 3D B-Rep face.
#[derive(Debug, Clone, Copy, PartialEq)]
pub enum FeaLoadKind {
    /// Uniform normal pressure pushing inward (`traction = -normal * mpa * 1e6`).
    PressureNormal { mpa: f64 },
    /// Uniform directional surface traction vector in MPa (`traction = traction_mpa * 1e6`).
    ForceVector { traction_mpa: DVec3 },
}

/// Face-picked Dirichlet clamped support (`u_x = u_y = u_z = 0`).
#[derive(Debug, Clone)]
pub struct FeaFixedFaceBc {
    pub body_id: u64,
    pub face_index: usize,
    pub centroid: DVec3,
    pub normal: DVec3,
    pub boundary_segments: Vec<[DVec3; 2]>,
    pub label: String,
}

/// Face-picked surface force / normal pressure load.
#[derive(Debug, Clone)]
pub struct FeaLoadFaceBc {
    pub body_id: u64,
    pub face_index: usize,
    pub centroid: DVec3,
    pub normal: DVec3,
    pub boundary_segments: Vec<[DVec3; 2]>,
    pub kind: FeaLoadKind,
    pub label: String,
}

/// Face-picked Dirichlet temperature boundary condition (`T = temp_k`).
#[derive(Debug, Clone)]
pub struct FeaThermalFaceBc {
    pub body_id: u64,
    pub face_index: usize,
    pub centroid: DVec3,
    pub normal: DVec3,
    pub boundary_segments: Vec<[DVec3; 2]>,
    pub temp_k: f64,
    pub label: String,
}

/// Scalar field rendered on the shaded 3D FEA contour mesh.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub enum FeaContourField {
    #[default]
    VonMises,
    Displacement,
    SafetyFactor,
    ModalMode,
    Thermal,
}

/// Metadata for the floating 3D Engineering Color-Bar Legend (FEA Stress/Disp/SF/Modal/Thermal or Mold Draft).
#[derive(Debug, Clone)]
pub struct ContourLegendInfo {
    pub title: String,
    pub unit_label: String,
    pub min_val: f64,
    pub max_val: f64,
    pub is_thermal: bool,
    pub is_safety_factor: bool,
    pub is_draft: bool,
    pub draft_min_deg: f32,
    pub badge: Option<(String, Color32)>,
}

/// Interactive 3D FEA, Thermal & Generative SIMP Topology Optimization state.
#[derive(Debug, Clone)]
pub struct FeaState {
    pub mode: FeaSubMode,
    pub contour_field: FeaContourField,
    pub material_idx: usize, // 0 = Steel, 1 = Al 6061, 2 = Ti-6Al-4V
    pub use_tet10: bool,
    pub traction_mpa: f64,
    pub temp_cold_k: f64,
    pub temp_hot_k: f64,
    pub coupled_thermo_mech: bool,
    pub simp_vol_frac: f64,
    pub simp_iters: usize,
    pub topopt_use_body_domain: bool,
    pub topopt_iso_threshold: f64,
    pub topopt_taubin_iters: usize,
    pub show_overlay: bool,
    pub show_contour_mesh: bool,
    pub show_bc_glyphs: bool,
    pub animate_load: bool,
    pub deform_scale: f64,
    // Interactive face-picked Boundary Conditions
    pub bc_pick_mode: FeaBcPickMode,
    pub draft_load_dir: usize, // 0 = -Face Normal, 1 = +X, 2 = -X, 3 = +Y, 4 = -Y, 5 = +Z, 6 = -Z
    pub fixed_faces: Vec<FeaFixedFaceBc>,
    pub load_faces: Vec<FeaLoadFaceBc>,
    pub thermal_faces: Vec<FeaThermalFaceBc>,
    // Results
    pub tet_mesh: Option<TetMesh>,
    pub static_res: Option<FeaStaticResult>,
    pub modal_results: Vec<ModalResult>,
    pub modal_freqs_hz: Vec<f64>,
    pub active_mode_idx: usize,
    pub thermal_res: Option<ThermalResult>,
    pub topopt_res: Option<TopOptResult>,
    pub last_summary: String,
}

impl Default for FeaState {
    fn default() -> Self {
        Self {
            mode: FeaSubMode::StaticModal,
            contour_field: FeaContourField::VonMises,
            material_idx: 0,
            use_tet10: false,
            traction_mpa: 25.0,
            temp_cold_k: 300.0,
            temp_hot_k: 450.0,
            coupled_thermo_mech: true,
            simp_vol_frac: 0.40,
            simp_iters: 10,
            topopt_use_body_domain: true,
            topopt_iso_threshold: 0.48,
            topopt_taubin_iters: 4,
            show_overlay: true,
            show_contour_mesh: true,
            show_bc_glyphs: true,
            animate_load: false,
            deform_scale: 400.0,
            bc_pick_mode: FeaBcPickMode::None,
            draft_load_dir: 6, // -Z downward load default for Force Vector
            fixed_faces: Vec::new(),
            load_faces: Vec::new(),
            thermal_faces: Vec::new(),
            tet_mesh: None,
            static_res: None,
            modal_results: Vec::new(),
            modal_freqs_hz: Vec::new(),
            active_mode_idx: 0,
            thermal_res: None,
            topopt_res: None,
            last_summary: "Pick faces for Fixed Supports / Loads (or use auto-cantilever) and click Solve".into(),
        }
    }
}

fn face_normal_tag(n: DVec3) -> &'static str {
    let ax = n.x.abs();
    let ay = n.y.abs();
    let az = n.z.abs();
    if ax >= ay && ax >= az && ax > 0.85 {
        if n.x >= 0.0 { "+X" } else { "-X" }
    } else if ay >= ax && ay >= az && ay > 0.85 {
        if n.y >= 0.0 { "+Y" } else { "-Y" }
    } else if az > 0.85 {
        if n.z >= 0.0 { "+Z" } else { "-Z" }
    } else {
        "Inclined"
    }
}

/// Checks whether a 3D mesh node `p` lies on a picked B-Rep face patch `(centroid, normal, boundary_segments)`.
fn point_on_face_bc(
    p: DVec3,
    centroid: DVec3,
    normal: DVec3,
    segs: &[[DVec3; 2]],
    tol: f64,
) -> bool {
    let n = if normal.length_squared() > 1e-12 {
        normal.normalize()
    } else {
        DVec3::Z
    };
    if (p - centroid).dot(n).abs() > tol {
        return false;
    }
    if segs.is_empty() {
        return true;
    }
    let mut bmin = DVec3::splat(f64::INFINITY);
    let mut bmax = DVec3::splat(f64::NEG_INFINITY);
    for &[a, b] in segs {
        for q in [a, b] {
            bmin = DVec3::new(bmin.x.min(q.x), bmin.y.min(q.y), bmin.z.min(q.z));
            bmax = DVec3::new(bmax.x.max(q.x), bmax.y.max(q.y), bmax.z.max(q.z));
        }
    }
    let pad = tol * 2.2;
    p.x >= bmin.x - pad
        && p.x <= bmax.x + pad
        && p.y >= bmin.y - pad
        && p.y <= bmax.y + pad
        && p.z >= bmin.z - pad
        && p.z <= bmax.z + pad
}

fn load_dir_unit(dir_idx: usize, face_normal: DVec3) -> DVec3 {
    match dir_idx {
        1 => DVec3::X,
        2 => -DVec3::X,
        3 => DVec3::Y,
        4 => -DVec3::Y,
        5 => DVec3::Z,
        6 => -DVec3::Z,
        _ => {
            if face_normal.length_squared() > 1e-12 {
                -face_normal.normalize()
            } else {
                -DVec3::Z
            }
        }
    }
}

fn load_dir_label(dir_idx: usize) -> &'static str {
    match dir_idx {
        1 => "+X",
        2 => "-X",
        3 => "+Y",
        4 => "-Y",
        5 => "+Z",
        6 => "-Z",
        _ => "-Normal",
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

    pub fn yield_strength_mpa(&self) -> f64 {
        match self.material_idx {
            1 => 276.0, // Aluminum 6061-T6
            2 => 880.0, // Ti-6Al-4V
            _ => 250.0, // A36 / S235 Structural Steel
        }
    }

    pub fn safety_factor(&self) -> Option<f64> {
        let vm_mpa = self.static_res.as_ref()?.max_von_mises / 1.0e6;
        if vm_mpa <= 1e-6 {
            return None;
        }
        Some((self.yield_strength_mpa() / vm_mpa).min(99.9))
    }

    pub fn material_label(idx: usize) -> &'static str {
        match idx {
            1 => "Aluminum 6061-T6 (69 GPa)",
            2 => "Titanium Ti-6Al-4V (114 GPa)",
            _ => "Structural Steel (200 GPa)",
        }
    }

    pub fn load_dir_name(idx: usize) -> &'static str {
        load_dir_label(idx)
    }

    /// Assigns an interactive face-picked Boundary Condition (Fixed Support, Force Vector,
    /// Normal Pressure, Cold Temp, or Hot Temp) on `(body.id, face_index)`.
    pub fn assign_face_bc_from_body(
        &mut self,
        body: &SceneBody,
        face_index: usize,
        mode: FeaBcPickMode,
    ) -> Result<String, String> {
        let fm = body
            .cache
            .faces_meta
            .iter()
            .find(|f| f.face_index == face_index)
            .ok_or_else(|| format!("Face #{face_index} not found on '{}'", body.name))?;
        let nrm = if fm.normal.length_squared() > 1e-12 {
            fm.normal.normalize()
        } else {
            DVec3::Z
        };
        let ntag = face_normal_tag(nrm);
        match mode {
            FeaBcPickMode::None => Err("Select a Boundary Condition pick mode first".into()),
            FeaBcPickMode::FixedSupport => {
                self.fixed_faces
                    .retain(|b| !(b.body_id == body.id && b.face_index == face_index));
                let label = format!("Face #{face_index} ({ntag}) Fixed");
                self.fixed_faces.push(FeaFixedFaceBc {
                    body_id: body.id,
                    face_index,
                    centroid: fm.centroid,
                    normal: nrm,
                    boundary_segments: fm.boundary_segments.clone(),
                    label: label.clone(),
                });
                let msg = format!("Pinned Fixed Support on '{}' {label}", body.name);
                self.last_summary = msg.clone();
                Ok(msg)
            }
            FeaBcPickMode::PressureLoad => {
                self.load_faces
                    .retain(|b| !(b.body_id == body.id && b.face_index == face_index));
                let mpa = self.traction_mpa.max(0.1);
                let label = format!("Face #{face_index} ({ntag}) P={mpa:.1} MPa");
                self.load_faces.push(FeaLoadFaceBc {
                    body_id: body.id,
                    face_index,
                    centroid: fm.centroid,
                    normal: nrm,
                    boundary_segments: fm.boundary_segments.clone(),
                    kind: FeaLoadKind::PressureNormal { mpa },
                    label: label.clone(),
                });
                let msg = format!("Applied Normal Pressure on '{}' {label}", body.name);
                self.last_summary = msg.clone();
                Ok(msg)
            }
            FeaBcPickMode::ForceLoad => {
                self.load_faces
                    .retain(|b| !(b.body_id == body.id && b.face_index == face_index));
                let mpa = self.traction_mpa.max(0.1);
                let dir = load_dir_unit(self.draft_load_dir, nrm);
                let dtag = load_dir_label(self.draft_load_dir);
                let label = format!("Face #{face_index} F={mpa:.1} MPa ({dtag})");
                self.load_faces.push(FeaLoadFaceBc {
                    body_id: body.id,
                    face_index,
                    centroid: fm.centroid,
                    normal: nrm,
                    boundary_segments: fm.boundary_segments.clone(),
                    kind: FeaLoadKind::ForceVector {
                        traction_mpa: dir * mpa,
                    },
                    label: label.clone(),
                });
                let msg = format!("Applied Force Traction on '{}' {label}", body.name);
                self.last_summary = msg.clone();
                Ok(msg)
            }
            FeaBcPickMode::ThermalCold | FeaBcPickMode::ThermalHot => {
                self.thermal_faces
                    .retain(|b| !(b.body_id == body.id && b.face_index == face_index));
                let temp_k = if mode == FeaBcPickMode::ThermalCold {
                    self.temp_cold_k
                } else {
                    self.temp_hot_k
                };
                let label = format!("Face #{face_index} ({ntag}) T={temp_k:.0} K");
                self.thermal_faces.push(FeaThermalFaceBc {
                    body_id: body.id,
                    face_index,
                    centroid: fm.centroid,
                    normal: nrm,
                    boundary_segments: fm.boundary_segments.clone(),
                    temp_k,
                    label: label.clone(),
                });
                let msg = format!("Assigned Thermal BC on '{}' {label}", body.name);
                self.last_summary = msg.clone();
                Ok(msg)
            }
        }
    }

    pub fn clear_bcs(&mut self, body_id: Option<u64>) {
        if let Some(bid) = body_id {
            self.fixed_faces.retain(|b| b.body_id != bid);
            self.load_faces.retain(|b| b.body_id != bid);
            self.thermal_faces.retain(|b| b.body_id != bid);
        } else {
            self.fixed_faces.clear();
            self.load_faces.clear();
            self.thermal_faces.clear();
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
        let diag = (body.cache.aabb_max - body.cache.aabb_min).length().max(0.5);
        let x_min = body.cache.aabb_min.x;
        let x_max = body.cache.aabb_max.x;
        let tol = ((x_max - x_min) * 0.03).max(diag * 0.02).max(1e-3);
        let default_traction = DVec3::new(self.traction_mpa * 1.0e6, 0.0, 0.0);

        let body_fixed: Vec<&FeaFixedFaceBc> = self
            .fixed_faces
            .iter()
            .filter(|b| b.body_id == body.id)
            .collect();
        let body_loads: Vec<&FeaLoadFaceBc> = self
            .load_faces
            .iter()
            .filter(|b| b.body_id == body.id)
            .collect();
        let using_custom_bcs = !body_fixed.is_empty() || !body_loads.is_empty();

        if self.use_tet10 {
            let t10 = Tet10Mesh::from_tet4(&mesh);
            let mut sup_nodes: HashSet<usize> = HashSet::new();
            for bc in &body_fixed {
                for ni in t10.nodes_where(|p| {
                    point_on_face_bc(p, bc.centroid, bc.normal, &bc.boundary_segments, tol)
                }) {
                    sup_nodes.insert(ni);
                }
            }
            if sup_nodes.is_empty() {
                for ni in t10.nodes_where(|p| (p.x - x_min).abs() < tol) {
                    sup_nodes.insert(ni);
                }
            }
            let supports: Vec<_> = sup_nodes.into_iter().map(FixedSupport::clamp_all).collect();

            let mut force_accum: HashMap<usize, DVec3> = HashMap::new();
            for lbc in &body_loads {
                let trac = match lbc.kind {
                    FeaLoadKind::PressureNormal { mpa } => -lbc.normal * (mpa * 1.0e6),
                    FeaLoadKind::ForceVector { traction_mpa } => traction_mpa * 1.0e6,
                };
                for nf in consistent_traction_forces_tet10(
                    &t10,
                    |p| point_on_face_bc(p, lbc.centroid, lbc.normal, &lbc.boundary_segments, tol),
                    trac,
                ) {
                    *force_accum.entry(nf.node).or_insert(DVec3::ZERO) += nf.force;
                }
            }
            let forces: Vec<NodalForce> = if force_accum.is_empty() {
                consistent_traction_forces_tet10(
                    &t10,
                    |p| (p.x - x_max).abs() < tol,
                    default_traction,
                )
            } else {
                force_accum
                    .into_iter()
                    .map(|(node, force)| NodalForce { node, force })
                    .collect()
            };

            let stat = solve_tet10_static(&t10, mat, &supports, &forces)
                .map_err(|e| format!("TET10 FEA failed: {e}"))?;
            let modes = compute_tet10_modal_modes(&t10, mat, &supports, 3, 18)
                .unwrap_or_default();
            let freqs: Vec<f64> = modes.iter().map(|m| m.fundamental_freq_hz).collect();
            let bc_tag = if using_custom_bcs { "face-BCs" } else { "auto-cantilever" };
            let msg = format!(
                "TET10 Static ({} tets, {bc_tag}): max_u={:.3e} · σ_vM={:.1} MPa · f1={:.1} Hz",
                t10.tets.len(),
                stat.max_displacement,
                stat.max_von_mises / 1.0e6,
                freqs.first().copied().unwrap_or(0.0)
            );
            self.tet_mesh = Some(mesh);
            self.static_res = Some(stat);
            self.modal_results = modes;
            self.modal_freqs_hz = freqs;
            self.active_mode_idx = 0;
            if self.contour_field == FeaContourField::Thermal {
                self.contour_field = FeaContourField::VonMises;
            }
            self.show_contour_mesh = true;
            self.last_summary = msg.clone();
            Ok(msg)
        } else {
            let mut sup_nodes: HashSet<usize> = HashSet::new();
            for bc in &body_fixed {
                for ni in mesh.nodes_where(|p| {
                    point_on_face_bc(p, bc.centroid, bc.normal, &bc.boundary_segments, tol)
                }) {
                    sup_nodes.insert(ni);
                }
            }
            if sup_nodes.is_empty() {
                for ni in mesh.nodes_where(|p| (p.x - x_min).abs() < tol) {
                    sup_nodes.insert(ni);
                }
            }
            let supports: Vec<_> = sup_nodes.into_iter().map(FixedSupport::clamp_all).collect();

            let mut force_accum: HashMap<usize, DVec3> = HashMap::new();
            for lbc in &body_loads {
                let trac = match lbc.kind {
                    FeaLoadKind::PressureNormal { mpa } => -lbc.normal * (mpa * 1.0e6),
                    FeaLoadKind::ForceVector { traction_mpa } => traction_mpa * 1.0e6,
                };
                for nf in consistent_traction_forces(
                    &mesh,
                    |p| point_on_face_bc(p, lbc.centroid, lbc.normal, &lbc.boundary_segments, tol),
                    trac,
                ) {
                    *force_accum.entry(nf.node).or_insert(DVec3::ZERO) += nf.force;
                }
            }
            let forces: Vec<NodalForce> = if force_accum.is_empty() {
                consistent_traction_forces(
                    &mesh,
                    |p| (p.x - x_max).abs() < tol,
                    default_traction,
                )
            } else {
                force_accum
                    .into_iter()
                    .map(|(node, force)| NodalForce { node, force })
                    .collect()
            };

            let stat = solve_linear_static(&mesh, mat, &supports, &forces)
                .map_err(|e| format!("TET4 FEA failed: {e}"))?;
            let modes = compute_tet4_modal_modes(&mesh, mat, &supports, 3, 18)
                .unwrap_or_default();
            let freqs: Vec<f64> = modes.iter().map(|m| m.fundamental_freq_hz).collect();
            let bc_tag = if using_custom_bcs { "face-BCs" } else { "auto-cantilever" };
            let msg = format!(
                "TET4 Static ({} tets, {bc_tag}): max_u={:.3e} · σ_vM={:.1} MPa · f1={:.1} Hz",
                mesh.tets.len(),
                stat.max_displacement,
                stat.max_von_mises / 1.0e6,
                freqs.first().copied().unwrap_or(0.0)
            );
            self.tet_mesh = Some(mesh);
            self.static_res = Some(stat);
            self.modal_results = modes;
            self.modal_freqs_hz = freqs;
            self.active_mode_idx = 0;
            if self.contour_field == FeaContourField::Thermal {
                self.contour_field = FeaContourField::VonMises;
            }
            self.show_contour_mesh = true;
            self.last_summary = msg.clone();
            Ok(msg)
        }
    }

    pub fn run_thermal(&mut self, body: &SceneBody) -> Result<String, String> {
        let mesh = match &body.kind {
            BodyKind::SolidBRep { brep, solid } => {
                let diag = (body.cache.aabb_max - body.cache.aabb_min).length().max(0.5);
                generate_brep_tet_mesh(brep, *solid, (diag / 7.5).max(0.25))
                    .unwrap_or_else(|| generate_box_tet_mesh(body.cache.aabb_min, body.cache.aabb_max, 8, 2, 2))
            }
            _ => generate_box_tet_mesh(body.cache.aabb_min, body.cache.aabb_max, 8, 2, 2),
        };
        let diag = (body.cache.aabb_max - body.cache.aabb_min).length().max(0.5);
        let x_min = body.cache.aabb_min.x;
        let x_max = body.cache.aabb_max.x;
        let tol = ((x_max - x_min) * 0.03).max(diag * 0.02).max(1e-3);

        let body_therm: Vec<&FeaThermalFaceBc> = self
            .thermal_faces
            .iter()
            .filter(|b| b.body_id == body.id)
            .collect();
        let mut bcs = Vec::new();
        let mut assigned_nodes: HashSet<usize> = HashSet::new();
        if body_therm.len() >= 2 {
            for tbc in &body_therm {
                for ni in mesh.nodes_where(|p| {
                    point_on_face_bc(p, tbc.centroid, tbc.normal, &tbc.boundary_segments, tol)
                }) {
                    if assigned_nodes.insert(ni) {
                        bcs.push(FixedTemperature {
                            node: ni,
                            temp_k: tbc.temp_k,
                        });
                    }
                }
            }
        }
        if bcs.len() < 2 {
            bcs.clear();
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

        // Optional coupled thermo-mechanical thermal expansion & thermal stress solve
        let mut coupled_note = String::new();
        if self.coupled_thermo_mech {
            let mut sup_nodes: HashSet<usize> = HashSet::new();
            for bc in self.fixed_faces.iter().filter(|b| b.body_id == body.id) {
                for ni in mesh.nodes_where(|p| {
                    point_on_face_bc(p, bc.centroid, bc.normal, &bc.boundary_segments, tol)
                }) {
                    sup_nodes.insert(ni);
                }
            }
            if sup_nodes.is_empty() {
                for ni in mesh.nodes_where(|p| (p.x - x_min).abs() < tol) {
                    sup_nodes.insert(ni);
                }
            }
            let supports: Vec<_> = sup_nodes.into_iter().map(FixedSupport::clamp_all).collect();
            if let Ok(tm_stat) = solve_thermo_mechanical_static(
                &mesh,
                self.material(),
                tmat,
                &res.temperatures_k,
                &supports,
                &[],
            ) {
                coupled_note = format!(" · σ_th={:.1} MPa", tm_stat.max_von_mises / 1.0e6);
                self.static_res = Some(tm_stat);
            }
        }

        let msg = format!(
            "Thermal 3D: T=[{:.1}..{:.1}] K · max |q|={:.1} W/m²{coupled_note}",
            res.min_temp_k, res.max_temp_k, max_flux
        );
        self.tet_mesh = Some(mesh);
        self.thermal_res = Some(res);
        self.contour_field = FeaContourField::Thermal;
        self.show_contour_mesh = true;
        self.last_summary = msg.clone();
        Ok(msg)
    }

    #[cfg(test)]
    pub fn run_simp_topopt(&mut self) -> Result<String, String> {
        self.run_simp_topopt_for_body(None)
    }

    pub fn run_simp_topopt_for_body(&mut self, body: Option<&SceneBody>) -> Result<String, String> {
        let (dmin, dmax, nx, ny, nz, custom_body_id) = if let Some(b) = body
            && self.topopt_use_body_domain
        {
            let size = b.cache.aabb_max - b.cache.aabb_min;
            let max_s = size.x.max(size.y).max(size.z).max(1e-3);
            let nx = ((size.x / max_s) * 10.0).round().clamp(4.0, 10.0) as usize;
            let ny = ((size.y / max_s) * 10.0).round().clamp(3.0, 6.0) as usize;
            let nz = ((size.z / max_s) * 10.0).round().clamp(3.0, 6.0) as usize;
            (b.cache.aabb_min, b.cache.aabb_max, nx, ny, nz, Some(b.id))
        } else {
            (
                DVec3::new(-4.0, -1.6, 0.0),
                DVec3::new(4.0, 1.6, 3.2),
                10usize,
                4usize,
                4usize,
                None,
            )
        };

        let size = dmax - dmin;
        let voxel_tol = (size.x / nx as f64)
            .max(size.y / ny as f64)
            .max(size.z / nz as f64)
            * 0.65;
        let node_pt = |ix: usize, iy: usize, iz: usize| -> DVec3 {
            DVec3::new(
                dmin.x + size.x * (ix as f64 / nx as f64),
                dmin.y + size.y * (iy as f64 / ny as f64),
                dmin.z + size.z * (iz as f64 / nz as f64),
            )
        };

        let body_fixed: Vec<FeaFixedFaceBc> = custom_body_id
            .map(|bid| {
                self.fixed_faces
                    .iter()
                    .filter(|b| b.body_id == bid)
                    .cloned()
                    .collect()
            })
            .unwrap_or_default();
        let body_loads: Vec<FeaLoadFaceBc> = custom_body_id
            .map(|bid| {
                self.load_faces
                    .iter()
                    .filter(|b| b.body_id == bid)
                    .cloned()
                    .collect()
            })
            .unwrap_or_default();

        // Check whether face-picked BCs actually hit voxel grid nodes; otherwise gracefully fall back
        let mut custom_fixed_hits = 0usize;
        let mut custom_load_hits = 0usize;
        for iz in 0..=nz {
            for iy in 0..=ny {
                for ix in 0..=nx {
                    let p = node_pt(ix, iy, iz);
                    if body_fixed.iter().any(|bc| {
                        point_on_face_bc(p, bc.centroid, bc.normal, &bc.boundary_segments, voxel_tol)
                    }) {
                        custom_fixed_hits += 1;
                    }
                    if body_loads.iter().any(|bc| {
                        point_on_face_bc(p, bc.centroid, bc.normal, &bc.boundary_segments, voxel_tol)
                    }) {
                        custom_load_hits += 1;
                    }
                }
            }
        }
        let use_custom_fixed = custom_fixed_hits >= 4;
        let use_custom_loads = custom_load_hits >= 1;

        let cfg = SimpConfig {
            volume_fraction: self.simp_vol_frac.clamp(0.20, 0.75),
            iterations: self.simp_iters.clamp(5, 16),
            ..SimpConfig::default()
        };
        let res = run_simp_topology_optimization(
            nx,
            ny,
            nz,
            dmin,
            dmax,
            |ix, iy, iz| {
                if use_custom_fixed {
                    let p = node_pt(ix, iy, iz);
                    body_fixed.iter().any(|bc| {
                        point_on_face_bc(p, bc.centroid, bc.normal, &bc.boundary_segments, voxel_tol)
                    })
                } else {
                    ix == 0
                }
            },
            |ix, iy, iz| {
                if use_custom_loads {
                    let p = node_pt(ix, iy, iz);
                    let mut sum = DVec3::ZERO;
                    let mut hit = false;
                    for bc in &body_loads {
                        if point_on_face_bc(p, bc.centroid, bc.normal, &bc.boundary_segments, voxel_tol)
                        {
                            let f = match bc.kind {
                                FeaLoadKind::PressureNormal { mpa } => -bc.normal * mpa.max(0.1),
                                FeaLoadKind::ForceVector { traction_mpa } => traction_mpa,
                            };
                            sum += f;
                            hit = true;
                        }
                    }
                    if hit && sum.length_squared() > 1e-12 {
                        Some(sum.normalize())
                    } else {
                        None
                    }
                } else if ix == nx && iz == 0 {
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
            "SIMP 3D ({nx}×{ny}×{nz}, {} iters): compliance -{drop_pct:.1}% · vol frac {:.2}",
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
        let mesh = top.extract_taubin_smoothed_mesh(
            self.topopt_iso_threshold,
            24,
            12,
            12,
            self.topopt_taubin_iters,
        );
        let n_tris = mesh.triangles.len();
        let id = doc.insert_polygon_mesh(
            "SIMP Generative Bracket",
            mesh.positions,
            mesh.normals,
            mesh.triangles,
            "3D SIMP TopOpt Taubin-Smoothed SDF",
        );
        Ok((
            id,
            format!(
                "Inserted Taubin-smoothed SIMP mesh (#{id}, {n_tris} tris, {} smooth passes)",
                self.topopt_taubin_iters
            ),
        ))
    }

    /// Exports the Taubin-smoothed organic SIMP topology optimization result directly as a
    /// watertight smooth-grouped editable **B-Rep solid** ready for Booleans, HLR Drawings & CAM!
    pub fn insert_topopt_as_brep_into_doc(&self, doc: &mut StudioDoc) -> Result<(u64, String), String> {
        let Some(top) = &self.topopt_res else {
            return Err("Run 3D SIMP Topology Optimization first".into());
        };
        let raw = top.extract_taubin_smoothed_mesh(
            self.topopt_iso_threshold,
            20,
            10,
            10,
            self.topopt_taubin_iters,
        );
        let (mut pos, mut tris, _) = repair_mesh(&raw.positions, &raw.triangles, 1e-5);
        if tris.len() > 1400 {
            let (qp, qt) = simplify_mesh_qem(&pos, &tris, 1200);
            let (rp, rt, diag) = repair_mesh(&qp, &qt, 1e-5);
            if diag.is_watertight_manifold && rt.len() >= 12 {
                pos = rp;
                tris = rt;
            }
        }
        let mut brep = BRep::new();
        let sg = brep.alloc_surface_group();
        if let Some(sid) = brep.from_closed_mesh(&pos, &tris, sg, FeatureId(997)) {
            let n_faces = tris.len();
            let id = doc.insert_brep_solid("SIMP Generative B-Rep", brep, sid);
            Ok((
                id,
                format!("Exported Taubin-smoothed SIMP Generative B-Rep (#{id}, {n_faces} faces)"),
            ))
        } else {
            self.insert_topopt_mesh_into_doc(doc)
        }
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

/// Which seam continuity deviation metric is plotted by the 3D seam deviation comb.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub enum SeamCombMetric {
    PositionGap,
    TangentAngle,
    #[default]
    CurvatureJump,
    G3Rate,
}

impl SeamCombMetric {
    pub const ALL: [Self; 4] = [
        Self::PositionGap,
        Self::TangentAngle,
        Self::CurvatureJump,
        Self::G3Rate,
    ];

    pub fn label(self) -> &'static str {
        match self {
            Self::PositionGap => "G0 Gap",
            Self::TangentAngle => "G1 Angle",
            Self::CurvatureJump => "G2 Δκ_n",
            Self::G3Rate => "G3 Δdκ/ds",
        }
    }
}

/// One analyzed parametric surface-to-surface seam in the 3D scene.
#[derive(Debug, Clone)]
pub struct AnalyzedSeam {
    pub label: String,
    pub body_a: u64,
    pub body_b: u64,
    pub report: DetailedSeamReport,
}

/// Stateful Class-A Surfacing & Continuity Diagnostics cockpit (Milestone 10).
#[derive(Debug, Clone)]
pub struct ClassADiagState {
    /// GPU Zebra Stripes band frequency (`4..=48`).
    pub zebra_freq: f32,
    /// GPU Zebra Stripes / Isophote orientation angle in degrees (`0..=180`).
    pub zebra_angle_deg: f32,
    /// Smoothly sweep Zebra/Isophote reflection axis to highlight subtle continuity kinks.
    pub zebra_animate: bool,
    /// GPU Isophote contour frequency (`4..=36`).
    pub isophote_freq: f32,
    /// GPU Gaussian / Mean / Max-Principal curvature shader gain (`0.15..=6.0`).
    pub curv_gain: f32,
    /// Target continuity pass/fail threshold used to color 3D seam overlays (`G0..=G3`).
    pub target_level: Continuity,
    /// Display 3D seam continuity curves, deviation combs, and worst-station pins.
    pub show_seam_overlay: bool,
    /// Display parametric U/V iso-curve grids on Class-A & NURBS surface sheets.
    pub show_iso_grid: bool,
    /// Number of interior iso-curves per parametric direction (`3..=12`).
    pub iso_divisions: usize,
    /// Visual scale multiplier for 3D seam deviation comb needles (`0.2..=5.0`).
    pub comb_scale: f32,
    /// Metric displayed by 3D seam deviation comb spikes.
    pub comb_metric: SeamCombMetric,
    /// Target continuity for interactive Patch Match operations.
    pub match_continuity: Continuity,
    /// Optional explicit G1 tangent scale `β₁` (`0.0` = automatic speed match).
    pub match_beta1: f64,
    /// G2 cross-boundary shape parameter `β₂`.
    pub match_beta2: f64,
    /// G3 cross-boundary shape parameter `β₃`.
    pub match_beta3: f64,
    /// Fair unconstrained interior CVs during Patch Match.
    pub match_fair_interior: bool,
    /// Lock opposite boundary edge during Patch Match interior fairing.
    pub match_lock_opposite: bool,
    /// Boundary rows locked during standalone Thin-Plate Variational Fairing (`0=Free..4=G3`).
    pub fair_lock_rows: usize,
    /// Cross-tangent ribbon scaling factor for Multi-Sided xNURBS edits (`0.25..=2.5`).
    pub ms_tangent_scale: f64,
    /// Live per-station analyzed surface seams.
    pub seam_reports: Vec<AnalyzedSeam>,
    /// Human-readable diagnostic summary.
    pub last_summary: String,
}

impl Default for ClassADiagState {
    fn default() -> Self {
        Self {
            zebra_freq: 16.0,
            zebra_angle_deg: 0.0,
            zebra_animate: false,
            isophote_freq: 14.0,
            curv_gain: 1.0,
            target_level: Continuity::G2,
            show_seam_overlay: true,
            show_iso_grid: false,
            iso_divisions: 6,
            comb_scale: 1.0,
            comb_metric: SeamCombMetric::CurvatureJump,
            match_continuity: Continuity::G2,
            match_beta1: 0.0,
            match_beta2: 0.0,
            match_beta3: 0.0,
            match_fair_interior: true,
            match_lock_opposite: true,
            fair_lock_rows: 3,
            ms_tangent_scale: 1.0,
            seam_reports: Vec::new(),
            last_summary: "Select a Class-A/NURBS pair and click 'Analyze Seams' for live G0–G3 diagnostics."
                .into(),
        }
    }
}

enum SurfRef<'a> {
    Bez(&'a BezierSurface),
    Nurbs(&'a NurbsSurface),
}

impl SurfRef<'_> {
    fn detect_seam(&self, other: &SurfRef<'_>) -> (EdgeSide, EdgeSide, bool, f64) {
        match (self, other) {
            (SurfRef::Bez(a), SurfRef::Bez(b)) => detect_closest_surface_seam(*a, *b),
            (SurfRef::Bez(a), SurfRef::Nurbs(b)) => detect_closest_surface_seam(*a, *b),
            (SurfRef::Nurbs(a), SurfRef::Bez(b)) => detect_closest_surface_seam(*a, *b),
            (SurfRef::Nurbs(a), SurfRef::Nurbs(b)) => detect_closest_surface_seam(*a, *b),
        }
    }

    fn measure_seam(
        &self,
        ea: EdgeSide,
        other: &SurfRef<'_>,
        eb: EdgeSide,
        flip: bool,
        samples: usize,
    ) -> DetailedSeamReport {
        match (self, other) {
            (SurfRef::Bez(a), SurfRef::Bez(b)) => measure_parametric_seam(*a, ea, *b, eb, flip, samples),
            (SurfRef::Bez(a), SurfRef::Nurbs(b)) => measure_parametric_seam(*a, ea, *b, eb, flip, samples),
            (SurfRef::Nurbs(a), SurfRef::Bez(b)) => measure_parametric_seam(*a, ea, *b, eb, flip, samples),
            (SurfRef::Nurbs(a), SurfRef::Nurbs(b)) => measure_parametric_seam(*a, ea, *b, eb, flip, samples),
        }
    }
}

fn body_surfaces(body: &SceneBody) -> Vec<SurfRef<'_>> {
    match &body.kind {
        BodyKind::BezierGroup { patches, .. } => patches.iter().map(SurfRef::Bez).collect(),
        BodyKind::NurbsGroup { surfaces, .. } => surfaces.iter().map(SurfRef::Nurbs).collect(),
        _ => Vec::new(),
    }
}

impl ClassADiagState {
    /// Returns the live Zebra / Isophote reflection angle in degrees (animated when enabled).
    pub fn effective_zebra_angle(&self, elapsed_sec: f32) -> f32 {
        if self.zebra_animate {
            (self.zebra_angle_deg + elapsed_sec * 36.0).rem_euclid(180.0)
        } else {
            self.zebra_angle_deg
        }
    }

    pub fn clear_seams(&mut self) {
        self.seam_reports.clear();
        self.last_summary = "Cleared Class-A seam continuity overlays.".into();
    }

    /// Analyzes G0/G1/G2/G3 boundary continuity on the selected multi-patch surface body,
    /// across two selected surface bodies, or across the first surface pair in the scene.
    pub fn analyze_selection(
        &mut self,
        doc: &StudioDoc,
        selected_ids: &[u64],
    ) -> Result<String, String> {
        let mut results: Vec<AnalyzedSeam> = Vec::new();

        let sel_surf_bodies: Vec<&SceneBody> = selected_ids
            .iter()
            .filter_map(|&id| doc.bodies.iter().find(|b| b.id == id))
            .filter(|b| !body_surfaces(b).is_empty())
            .collect();

        if sel_surf_bodies.len() >= 2 {
            let ba = sel_surf_bodies[0];
            let bb = sel_surf_bodies[1];
            let sa = body_surfaces(ba);
            let sb = body_surfaces(bb);
            let mut best = (0usize, 0usize, EdgeSide::U1, EdgeSide::U0, false, f64::INFINITY);
            for (i, pa) in sa.iter().enumerate() {
                for (j, pb) in sb.iter().enumerate() {
                    let (ea, eb, flip, gap) = pa.detect_seam(pb);
                    if gap < best.5 {
                        best = (i, j, ea, eb, flip, gap);
                    }
                }
            }
            let (i, j, ea, eb, flip, _) = best;
            let report = sa[i].measure_seam(ea, &sb[j], eb, flip, 36);
            results.push(AnalyzedSeam {
                label: format!("{} ({ea:?}) ↔ {} ({eb:?})", ba.name, bb.name),
                body_a: ba.id,
                body_b: bb.id,
                report,
            });
        } else if let Some(&body) = sel_surf_bodies.first() {
            let surfs = body_surfaces(body);
            if surfs.len() >= 2 {
                for k in 0..(surfs.len() - 1) {
                    let (ea, eb, flip, _) = surfs[k].detect_seam(&surfs[k + 1]);
                    let report = surfs[k].measure_seam(ea, &surfs[k + 1], eb, flip, 36);
                    results.push(AnalyzedSeam {
                        label: format!("{} P{k}({ea:?}) ↔ P{}({eb:?})", body.name, k + 1),
                        body_a: body.id,
                        body_b: body.id,
                        report,
                    });
                }
            } else {
                let mut best_other: Option<(&SceneBody, EdgeSide, EdgeSide, bool, usize, f64)> = None;
                for other in &doc.bodies {
                    if other.id == body.id || !other.visible {
                        continue;
                    }
                    let os = body_surfaces(other);
                    for (j, pb) in os.iter().enumerate() {
                        let (ea, eb, flip, gap) = surfs[0].detect_seam(pb);
                        if best_other.as_ref().is_none_or(|b| gap < b.5) {
                            best_other = Some((other, ea, eb, flip, j, gap));
                        }
                    }
                }
                if let Some((other, ea, eb, flip, j, _)) = best_other {
                    let os = body_surfaces(other);
                    let report = surfs[0].measure_seam(ea, &os[j], eb, flip, 36);
                    results.push(AnalyzedSeam {
                        label: format!("{} ({ea:?}) ↔ {} ({eb:?})", body.name, other.name),
                        body_a: body.id,
                        body_b: other.id,
                        report,
                    });
                }
            }
        } else {
            let surf_bodies: Vec<&SceneBody> = doc
                .bodies
                .iter()
                .filter(|b| b.visible && !body_surfaces(b).is_empty())
                .collect();
            if let Some(&multi) = surf_bodies.iter().find(|b| body_surfaces(b).len() >= 2) {
                let surfs = body_surfaces(multi);
                for k in 0..(surfs.len() - 1) {
                    let (ea, eb, flip, _) = surfs[k].detect_seam(&surfs[k + 1]);
                    let report = surfs[k].measure_seam(ea, &surfs[k + 1], eb, flip, 36);
                    results.push(AnalyzedSeam {
                        label: format!("{} P{k}({ea:?}) ↔ P{}({eb:?})", multi.name, k + 1),
                        body_a: multi.id,
                        body_b: multi.id,
                        report,
                    });
                }
            } else if surf_bodies.len() >= 2 {
                let ba = surf_bodies[0];
                let bb = surf_bodies[1];
                let sa = body_surfaces(ba);
                let sb = body_surfaces(bb);
                let (ea, eb, flip, _) = sa[0].detect_seam(&sb[0]);
                let report = sa[0].measure_seam(ea, &sb[0], eb, flip, 36);
                results.push(AnalyzedSeam {
                    label: format!("{} ({ea:?}) ↔ {} ({eb:?})", ba.name, bb.name),
                    body_a: ba.id,
                    body_b: bb.id,
                    report,
                });
            }
        }

        if results.is_empty() {
            return Err("No surface seam found — create a Class-A patch pair or select 2 NURBS/Bézier sheets".into());
        }

        let worst_grade = results
            .iter()
            .map(|r| r.report.achieved_engineering_grade())
            .min()
            .flatten();
        let grade_txt = match worst_grade {
            Some(Continuity::G3) => "G3 PASS",
            Some(Continuity::G2) => "G2 PASS",
            Some(Continuity::G1) => "G1 ONLY",
            Some(Continuity::G0) => "G0 ONLY",
            None => "GAP / OPEN",
        };
        let worst_gap = results
            .iter()
            .map(|r| r.report.summary.max_position_gap)
            .fold(0.0_f64, f64::max);
        let worst_ang = results
            .iter()
            .map(|r| r.report.summary.max_normal_angle_deg)
            .fold(0.0_f64, f64::max);
        let worst_kn = results
            .iter()
            .map(|r| r.report.summary.max_normal_curvature_diff)
            .fold(0.0_f64, f64::max);

        let msg = format!(
            "Seam Check ({} seam(s), {grade_txt}): G0={worst_gap:.2e} · G1={worst_ang:.3}° · G2 Δκ={worst_kn:.2e}",
            results.len()
        );
        self.seam_reports = results;
        self.show_seam_overlay = true;
        self.last_summary = msg.clone();
        Ok(msg)
    }

    fn emit_iso_grid_for_surface<S: ParametricSurface>(
        surf: &S,
        divs: usize,
        segs: &mut Vec<[DVec3; 2]>,
    ) {
        let (u0, u1) = surf.domain_u();
        let (v0, v1) = surf.domain_v();
        let d = divs.clamp(2, 16);
        let steps = 20usize;
        for k in 0..=d {
            let f = k as f64 / d as f64;
            let u_const = u0 + f * (u1 - u0);
            let mut prev = surf.evaluate(u_const, v0).point;
            for s in 1..=steps {
                let v = v0 + (s as f64 / steps as f64) * (v1 - v0);
                let cur = surf.evaluate(u_const, v).point;
                segs.push([prev, cur]);
                prev = cur;
            }
            let v_const = v0 + f * (v1 - v0);
            let mut prev_u = surf.evaluate(u0, v_const).point;
            for s in 1..=steps {
                let u = u0 + (s as f64 / steps as f64) * (u1 - u0);
                let cur = surf.evaluate(u, v_const).point;
                segs.push([prev_u, cur]);
                prev_u = cur;
            }
        }
    }

    /// Emits live 3D seam continuity curves, deviation combs, worst-station pins, and U/V iso-grids.
    pub fn emit_3d_overlays(
        &self,
        doc: &StudioDoc,
        dyn_lines: &mut Vec<DynamicLineBatch>,
        dyn_points: &mut Vec<DynamicPointBatch>,
    ) {
        if self.show_seam_overlay {
            for seam in &self.seam_reports {
                let rep = &seam.report;
                if rep.stations.len() < 2 {
                    continue;
                }
                let meets_target = rep.meets_engineering_grade(self.target_level);
                let grade = rep.achieved_engineering_grade();
                let seam_col = if meets_target {
                    [0.14, 0.90, 0.50, 1.0]
                } else if grade.is_some_and(|g| g >= Continuity::G1) {
                    [0.98, 0.78, 0.16, 1.0]
                } else {
                    [0.98, 0.24, 0.28, 1.0]
                };

                let mut seam_segs = Vec::with_capacity(rep.stations.len());
                for w in rep.stations.windows(2) {
                    let pa = (w[0].point_a + w[0].point_b) * 0.5;
                    let pb = (w[1].point_a + w[1].point_b) * 0.5;
                    seam_segs.push([pa, pb]);
                }
                dyn_lines.push(DynamicLineBatch {
                    segments: seam_segs,
                    model: MAT4_IDENTITY,
                    color: seam_col,
                    width_px: 3.4,
                    depth_test: false,
                });

                let raw_vals: Vec<f64> = rep
                    .stations
                    .iter()
                    .map(|st| match self.comb_metric {
                        SeamCombMetric::PositionGap => st.position_gap,
                        SeamCombMetric::TangentAngle => st.normal_angle_deg,
                        SeamCombMetric::CurvatureJump => st.normal_curvature_diff,
                        SeamCombMetric::G3Rate => st.cross_curvature_rate_diff,
                    })
                    .collect();
                let max_val = raw_vals.iter().copied().fold(0.0_f64, f64::max);
                let seam_len = (rep.stations.last().unwrap().point_a - rep.stations[0].point_a)
                    .length()
                    .max(1.0);
                let max_spike_h = seam_len * 0.18 * (self.comb_scale as f64).clamp(0.15, 5.0);

                if max_val > 1e-10 {
                    let mut comb_segs = Vec::with_capacity(rep.stations.len() * 2);
                    let mut tips = Vec::with_capacity(rep.stations.len());
                    for (st, &v) in rep.stations.iter().zip(raw_vals.iter()) {
                        let base = (st.point_a + st.point_b) * 0.5;
                        let h = (v / max_val) * max_spike_h;
                        let tip = base + st.normal * h;
                        comb_segs.push([base, tip]);
                        tips.push(tip);
                    }
                    for w in tips.windows(2) {
                        comb_segs.push([w[0], w[1]]);
                    }
                    dyn_lines.push(DynamicLineBatch {
                        segments: comb_segs,
                        model: MAT4_IDENTITY,
                        color: [seam_col[0], seam_col[1], seam_col[2], 0.85],
                        width_px: 1.7,
                        depth_test: false,
                    });
                }

                let worst_idx = match self.comb_metric {
                    SeamCombMetric::PositionGap => rep.worst_gap_idx,
                    SeamCombMetric::TangentAngle => rep.worst_tangent_idx,
                    SeamCombMetric::CurvatureJump => rep.worst_curvature_idx,
                    SeamCombMetric::G3Rate => rep.worst_g3_idx,
                }
                .min(rep.stations.len() - 1);
                let wp = (rep.stations[worst_idx].point_a + rep.stations[worst_idx].point_b) * 0.5;
                dyn_points.push(DynamicPointBatch {
                    points: vec![wp],
                    color: if meets_target {
                        [0.20, 1.0, 0.60, 1.0]
                    } else {
                        [1.0, 0.30, 0.30, 1.0]
                    },
                    size_px: 11.5,
                });
            }
        }

        if self.show_iso_grid {
            let mut iso_segs = Vec::new();
            for b in &doc.bodies {
                if !b.visible {
                    continue;
                }
                match &b.kind {
                    BodyKind::BezierGroup { patches, .. } => {
                        for p in patches {
                            Self::emit_iso_grid_for_surface(p, self.iso_divisions, &mut iso_segs);
                        }
                    }
                    BodyKind::NurbsGroup { surfaces, .. } => {
                        for s in surfaces {
                            Self::emit_iso_grid_for_surface(s, self.iso_divisions, &mut iso_segs);
                        }
                    }
                    _ => {}
                }
            }
            if !iso_segs.is_empty() {
                dyn_lines.push(DynamicLineBatch {
                    segments: iso_segs,
                    model: MAT4_IDENTITY,
                    color: [0.34, 0.86, 0.98, 0.62],
                    width_px: 1.25,
                    depth_test: true,
                });
            }
        }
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
    pub configs: crate::configs::ConfigurationTableState,
    pub sheet_metal: SheetMetalState,
    pub assembly: AssemblyState,
    pub drawing: DrawingState,
    pub cam: CamState,
    pub fea: FeaState,
    pub inspect: InspectState,
    pub class_a: ClassADiagState,
}

impl EngineeringState {
    /// Returns the active floating Engineering Color-Bar Legend metadata (if FEA contour or Mold Draft is active).
    pub fn active_contour_legend(&self, shader_mode: i32) -> Option<ContourLegendInfo> {
        if shader_mode == 11 {
            return Some(ContourLegendInfo {
                title: "Mold Draft Analysis (+Z Pull)".into(),
                unit_label: "deg".into(),
                min_val: -self.inspect.min_draft_deg,
                max_val: self.inspect.min_draft_deg,
                is_thermal: false,
                is_safety_factor: false,
                is_draft: true,
                draft_min_deg: self.inspect.min_draft_deg as f32,
                badge: Some((format!("min {:.1}°", self.inspect.min_draft_deg), GREEN)),
            });
        }
        if matches!(shader_mode, 3 | 9 | 10) {
            let g = (self.class_a.curv_gain as f64).max(0.1);
            let (title, span) = match shader_mode {
                3 => ("Gaussian Curvature K", 1.0 / (8.0 * g)),
                9 => ("Mean Curvature H", 1.0 / (3.5 * g)),
                _ => ("Max Principal Curvature κ₁", 1.0 / (2.2 * g)),
            };
            return Some(ContourLegendInfo {
                title: title.into(),
                unit_label: if shader_mode == 3 { "1/u²" } else { "1/u" }.into(),
                min_val: if shader_mode == 10 { 0.0 } else { -span },
                max_val: span,
                is_thermal: false,
                is_safety_factor: false,
                is_draft: false,
                draft_min_deg: 0.0,
                badge: Some((format!("Gain {:.2}×", self.class_a.curv_gain), VIOLET)),
            });
        }
        if self.workbench == ActiveWorkbench::Fea && self.fea.show_contour_mesh && self.fea.tet_mesh.is_some() {
            match self.fea.contour_field {
                FeaContourField::Thermal => {
                    if let Some(th) = &self.fea.thermal_res {
                        return Some(ContourLegendInfo {
                            title: "3D Fourier Temperature".into(),
                            unit_label: "K".into(),
                            min_val: th.min_temp_k,
                            max_val: th.max_temp_k,
                            is_thermal: true,
                            is_safety_factor: false,
                            is_draft: false,
                            draft_min_deg: 0.0,
                            badge: Some(("THERMAL".into(), ORANGE)),
                        });
                    }
                }
                FeaContourField::Displacement => {
                    if let Some(st) = &self.fea.static_res {
                        let u_f = self.unit.factor();
                        return Some(ContourLegendInfo {
                            title: "Total Displacement |u|".into(),
                            unit_label: self.unit.suffix().into(),
                            min_val: 0.0,
                            max_val: st.max_displacement * u_f,
                            is_thermal: false,
                            is_safety_factor: false,
                            is_draft: false,
                            draft_min_deg: 0.0,
                            badge: Some((format!("×{:.0}", self.fea.deform_scale), TEAL)),
                        });
                    }
                }
                FeaContourField::SafetyFactor => {
                    if let Some(sf) = self.fea.safety_factor() {
                        let col = if sf >= 2.0 { GREEN } else if sf >= 1.2 { GOLD } else { RED };
                        return Some(ContourLegendInfo {
                            title: "Safety Factor (σ_y / σ_vM)".into(),
                            unit_label: "SF".into(),
                            min_val: 0.0,
                            max_val: 10.0,
                            is_thermal: false,
                            is_safety_factor: true,
                            is_draft: false,
                            draft_min_deg: 0.0,
                            badge: Some((format!("Min {sf:.2}"), col)),
                        });
                    }
                }
                FeaContourField::ModalMode => {
                    if let Some(m) = self
                        .fea
                        .modal_results
                        .get(self.fea.active_mode_idx)
                        .or_else(|| self.fea.modal_results.first())
                    {
                        let idx = self
                            .fea
                            .active_mode_idx
                            .min(self.fea.modal_results.len().saturating_sub(1));
                        return Some(ContourLegendInfo {
                            title: format!("Modal Mode {} Vibration", idx + 1),
                            unit_label: "|φ|".into(),
                            min_val: 0.0,
                            max_val: 1.0,
                            is_thermal: false,
                            is_safety_factor: false,
                            is_draft: false,
                            draft_min_deg: 0.0,
                            badge: Some((format!("f{}={:.1} Hz", idx + 1, m.fundamental_freq_hz), VIOLET)),
                        });
                    }
                }
                FeaContourField::VonMises => {
                    if let Some(st) = &self.fea.static_res {
                        let badge = self.fea.safety_factor().map(|sf| {
                            let col = if sf >= 2.0 { GREEN } else if sf >= 1.2 { GOLD } else { RED };
                            (format!("SF {sf:.2}"), col)
                        });
                        return Some(ContourLegendInfo {
                            title: "von Mises Stress σ_vM".into(),
                            unit_label: "MPa".into(),
                            min_val: 0.0,
                            max_val: st.max_von_mises / 1.0e6,
                            is_thermal: false,
                            is_safety_factor: false,
                            is_draft: false,
                            draft_min_deg: 0.0,
                            badge,
                        });
                    }
                }
            }
        }
        None
    }

    /// Emits live 3D engineering overlays (CNC toolpaths + live spindle playback, additive slicer
    /// layers/infill/supports + nozzle marker, shaded FEA/Thermal contour meshes + deformed wireframes,
    /// Assembly wireframe, Principal Inertia Axes, Shortest-Distance calipers, Section contours & Mold lines).
    pub fn emit_3d_overlays(
        &self,
        doc: &StudioDoc,
        dyn_color_tris: &mut Vec<DynamicColorTri>,
        dyn_lines: &mut Vec<DynamicLineBatch>,
        dyn_points: &mut Vec<DynamicPointBatch>,
        elapsed_sec: f32,
    ) {
        // 1. CAM Stock Box, WCS Triad, Multi-Op CNC Toolpaths & Additive 3D Print Slicer Overlays + Live Tool Playback
        if self.workbench == ActiveWorkbench::Cam && self.cam.show_overlay {
            // 1a. Billet Stock Box Wireframe (translucent amber box around part)
            if self.cam.has_stock && self.cam.show_stock_box {
                let mn = self.cam.stock_min;
                let mx = self.cam.stock_max;
                let c000 = DVec3::new(mn.x, mn.y, mn.z);
                let c100 = DVec3::new(mx.x, mn.y, mn.z);
                let c110 = DVec3::new(mx.x, mx.y, mn.z);
                let c010 = DVec3::new(mn.x, mx.y, mn.z);
                let c001 = DVec3::new(mn.x, mn.y, mx.z);
                let c101 = DVec3::new(mx.x, mn.y, mx.z);
                let c111 = DVec3::new(mx.x, mx.y, mx.z);
                let c011 = DVec3::new(mn.x, mx.y, mx.z);
                dyn_lines.push(DynamicLineBatch {
                    segments: vec![
                        [c000, c100], [c100, c110], [c110, c010], [c010, c000],
                        [c001, c101], [c101, c111], [c111, c011], [c011, c001],
                        [c000, c001], [c100, c101], [c110, c111], [c010, c011],
                    ],
                    model: MAT4_IDENTITY,
                    color: [0.98, 0.72, 0.22, 0.65],
                    width_px: 1.5,
                    depth_test: true,
                });
            }

            // 1b. Work Coordinate System (WCS G54/G55/G56) Origin Triad
            if self.cam.has_stock && self.cam.show_wcs_triad {
                let o = self.cam.wcs_origin;
                let arm = ((self.cam.stock_max - self.cam.stock_min).length() * 0.18).clamp(0.45, 2.0);
                for (dir, col) in [
                    (DVec3::X, [1.0, 0.24, 0.28, 1.0]),
                    (DVec3::Y, [0.22, 0.94, 0.44, 1.0]),
                    (DVec3::Z, [0.24, 0.64, 1.0, 1.0]),
                ] {
                    dyn_lines.push(DynamicLineBatch {
                        segments: vec![[o, o + dir * arm]],
                        model: MAT4_IDENTITY,
                        color: col,
                        width_px: 2.8,
                        depth_test: false,
                    });
                }
                dyn_points.push(DynamicPointBatch {
                    points: vec![o],
                    color: [1.0, 0.92, 0.30, 1.0],
                    size_px: 10.0,
                });
            }

            if let Some(tp) = &self.cam.toolpath {
                emit_simulated_cnc_moves(
                    &tp.moves,
                    self.cam.sim_progress,
                    self.cam.tool_radius,
                    [0.18, 0.94, 1.0, 0.98],
                    dyn_lines,
                    dyn_points,
                );
            }
            if let Some(idx) = &self.cam.indexed {
                emit_simulated_cnc_moves(
                    &idx.world_moves,
                    self.cam.sim_progress,
                    self.cam.tool_radius,
                    [1.0, 0.62, 0.18, 0.98],
                    dyn_lines,
                    dyn_points,
                );
            }
            if let Some(plan) = &self.cam.additive_plan {
                let mut prev_layers_segs = Vec::new();
                let mut perim_segs = Vec::new();
                let mut infill_segs = Vec::new();
                let mut sup_segs = Vec::new();
                let cur_li = self.cam.active_layer.min(plan.layers.len().saturating_sub(1));
                let layer_indices: Vec<usize> = if self.cam.show_all_layers {
                    (0..plan.layers.len()).collect()
                } else if !plan.layers.is_empty() {
                    // Show previously printed layers dimly beneath the active printing layer!
                    for layer in plan.layers.iter().take(cur_li) {
                        let z = layer.z;
                        for loop2 in &layer.perimeters {
                            for k in 0..loop2.len() {
                                let a = loop2[k];
                                let b = loop2[(k + 1) % loop2.len()];
                                prev_layers_segs.push([DVec3::new(a.x, a.y, z), DVec3::new(b.x, b.y, z)]);
                            }
                        }
                    }
                    vec![cur_li]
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
                if !prev_layers_segs.is_empty() {
                    dyn_lines.push(DynamicLineBatch {
                        segments: prev_layers_segs,
                        model: MAT4_IDENTITY,
                        color: [0.95, 0.56, 0.22, 0.30],
                        width_px: 1.2,
                        depth_test: true,
                    });
                }
                if !perim_segs.is_empty() {
                    dyn_lines.push(DynamicLineBatch {
                        segments: perim_segs,
                        model: MAT4_IDENTITY,
                        color: [1.0, 0.56, 0.16, 1.0],
                        width_px: 2.5,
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
                // Live 3D Extruder Nozzle cone marker during additive preview/playback
                if let Some((tip, _)) = self.cam.active_tool_pos() {
                    emit_cutter_marker(tip, 0.22, 1.1, dyn_lines, dyn_points);
                }
            }
        }

        // 2. FEA 3D Boundary Condition Glyphs + Shaded Contour Mesh (von Mises / Disp / Safety Factor / Modal / Thermal)
        if self.workbench == ActiveWorkbench::Fea {
            if self.fea.show_bc_glyphs {
                emit_fea_bc_glyphs(&self.fea, doc, dyn_lines, dyn_points);
            }

            if let Some(mesh) = &self.fea.tet_mesh {
                let active_modal = self
                    .fea
                    .modal_results
                    .get(self.fea.active_mode_idx)
                    .or_else(|| self.fea.modal_results.first());

                let (disp_slice, eff_scale): (Option<&[DVec3]>, f64) = match self.fea.contour_field {
                    FeaContourField::ModalMode => {
                        let mut bmin = DVec3::splat(f64::INFINITY);
                        let mut bmax = DVec3::splat(f64::NEG_INFINITY);
                        for &p in &mesh.nodes {
                            bmin = DVec3::new(bmin.x.min(p.x), bmin.y.min(p.y), bmin.z.min(p.z));
                            bmax = DVec3::new(bmax.x.max(p.x), bmax.y.max(p.y), bmax.z.max(p.z));
                        }
                        let diag = (bmax - bmin).length().max(0.5);
                        let phase = if self.fea.animate_load {
                            f64::from((elapsed_sec * 5.2).sin())
                        } else {
                            1.0
                        };
                        (
                            active_modal.map(|m| m.mode_shape.as_slice()),
                            diag * 0.14 * phase,
                        )
                    }
                    FeaContourField::Thermal => {
                        if self.fea.coupled_thermo_mech {
                            let anim_mult = if self.fea.animate_load {
                                0.5 + 0.5 * f64::from((elapsed_sec * 3.2).sin())
                            } else {
                                1.0
                            };
                            (
                                self.fea.static_res.as_ref().map(|r| r.displacements.as_slice()),
                                self.fea.deform_scale * 0.25 * anim_mult,
                            )
                        } else {
                            (None, 0.0)
                        }
                    }
                    _ => {
                        let anim_mult = if self.fea.animate_load {
                            0.5 + 0.5 * f64::from((elapsed_sec * 3.2).sin())
                        } else {
                            1.0
                        };
                        (
                            self.fea.static_res.as_ref().map(|r| r.displacements.as_slice()),
                            self.fea.deform_scale * anim_mult,
                        )
                    }
                };

                if self.fea.show_contour_mesh {
                    emit_fea_contour_mesh(
                        mesh,
                        self.fea.contour_field,
                        self.fea.static_res.as_ref(),
                        active_modal,
                        self.fea.thermal_res.as_ref(),
                        self.fea.yield_strength_mpa(),
                        eff_scale,
                        dyn_color_tris,
                    );
                }

                if self.fea.show_overlay {
                    let mut undeformed = Vec::new();
                    let mut deformed = Vec::new();
                    for &[a, b, c, d] in &mesh.tets {
                        for (u, v) in [(a, b), (b, c), (c, a), (a, d), (b, d), (c, d)] {
                            undeformed.push([mesh.nodes[u], mesh.nodes[v]]);
                            if let Some(ds) = disp_slice
                                && u < ds.len()
                                && v < ds.len()
                            {
                                deformed.push([
                                    mesh.nodes[u] + ds[u] * eff_scale,
                                    mesh.nodes[v] + ds[v] * eff_scale,
                                ]);
                            }
                        }
                    }
                    if !undeformed.is_empty() {
                        dyn_lines.push(DynamicLineBatch {
                            segments: undeformed,
                            model: MAT4_IDENTITY,
                            color: [0.65, 0.72, 0.85, 0.28],
                            width_px: 1.0,
                            depth_test: true,
                        });
                    }
                    if !deformed.is_empty() {
                        dyn_lines.push(DynamicLineBatch {
                            segments: deformed,
                            model: MAT4_IDENTITY,
                            color: if self.fea.show_contour_mesh {
                                [0.10, 0.14, 0.22, 0.48]
                            } else {
                                [0.98, 0.38, 0.42, 0.88]
                            },
                            width_px: if self.fea.show_contour_mesh { 1.1 } else { 1.5 },
                            depth_test: true,
                        });
                    }
                }
            }
        }

        // 3. Real Scene Assembly Overlays: Exploded View Trails, BVH Interference Highlights,
        //    Clearance Calipers, Mate Axes & optional Demo Gearbox Wireframe
        if self.assembly.explode_factor > 1e-3 && self.assembly.show_explode_trails {
            let mut trail_segs = Vec::new();
            let mut trail_pts = Vec::new();
            for b in &doc.bodies {
                if !b.visible {
                    continue;
                }
                let off = self.assembly.explode_offset_for(doc, b.id);
                if off.length_squared() < 1e-6 {
                    continue;
                }
                let tf = self
                    .assembly
                    .scene_poses
                    .get(&b.id)
                    .copied()
                    .unwrap_or(RigidTransform::IDENTITY);
                let c0 = tf.transform_point((b.cache.aabb_min + b.cache.aabb_max) * 0.5);
                let c1 = c0 + off;
                // Subdivide into dashed segments for clean CAD explosion guide lines
                let dashes = 9usize;
                for k in 0..dashes {
                    if k % 2 == 0 {
                        let t0 = k as f64 / dashes as f64;
                        let t1 = (k + 1) as f64 / dashes as f64;
                        trail_segs.push([c0 + off * t0, c0 + off * t1]);
                    }
                }
                trail_pts.push(c0);
                trail_pts.push(c1);
            }
            if !trail_segs.is_empty() {
                dyn_lines.push(DynamicLineBatch {
                    segments: trail_segs,
                    model: MAT4_IDENTITY,
                    color: [0.98, 0.78, 0.18, 0.90],
                    width_px: 1.8,
                    depth_test: false,
                });
                dyn_points.push(DynamicPointBatch {
                    points: trail_pts,
                    color: [0.98, 0.78, 0.18, 1.0],
                    size_px: 6.5,
                });
            }
        }

        if self.workbench == ActiveWorkbench::Assembly && self.assembly.show_overlay {
            // 3a. BVH Collision Highlights (crimson crosshairs & contact markers) + Min Clearance Caliper
            let mut hit_segs = Vec::new();
            let mut hit_pts = Vec::new();
            for pair in &self.assembly.scene_collisions {
                let off_a = self.assembly.explode_offset_for(doc, pair.body_a);
                let off_b = self.assembly.explode_offset_for(doc, pair.body_b);
                let pa = pair.point_a + off_a;
                let pb = pair.point_b + off_b;
                if pair.interfering {
                    let mid = (pa + pb) * 0.5;
                    let arm = 0.28;
                    hit_segs.push([mid - DVec3::X * arm, mid + DVec3::X * arm]);
                    hit_segs.push([mid - DVec3::Y * arm, mid + DVec3::Y * arm]);
                    hit_segs.push([mid - DVec3::Z * arm, mid + DVec3::Z * arm]);
                    if (pb - pa).length_squared() > 1e-6 {
                        hit_segs.push([pa, pb]);
                    }
                    hit_pts.push(pa);
                    hit_pts.push(pb);
                }
            }
            if !hit_segs.is_empty() {
                dyn_lines.push(DynamicLineBatch {
                    segments: hit_segs,
                    model: MAT4_IDENTITY,
                    color: [1.0, 0.18, 0.24, 1.0],
                    width_px: 3.0,
                    depth_test: false,
                });
                dyn_points.push(DynamicPointBatch {
                    points: hit_pts,
                    color: [1.0, 0.18, 0.24, 1.0],
                    size_px: 12.0,
                });
            }
            // Show crisp teal minimum-clearance caliper for the closest non-colliding pair
            if let Some(clr) = self
                .assembly
                .scene_collisions
                .iter()
                .find(|p| !p.interfering && p.min_clearance > 1e-4)
            {
                let pa = clr.point_a + self.assembly.explode_offset_for(doc, clr.body_a);
                let pb = clr.point_b + self.assembly.explode_offset_for(doc, clr.body_b);
                dyn_lines.push(DynamicLineBatch {
                    segments: vec![[pa, pb]],
                    model: MAT4_IDENTITY,
                    color: [0.16, 0.94, 0.80, 0.96],
                    width_px: 2.6,
                    depth_test: false,
                });
                dyn_points.push(DynamicPointBatch {
                    points: vec![pa, pb],
                    color: [0.16, 0.94, 0.80, 1.0],
                    size_px: 8.5,
                });
            }

            // 3b. Active Scene Mate Connectors (color-coded by mate type: Gear=Gold, Rack=Orange, Concentric=Violet, Planar=Teal, Lock=Green)
            for mate in &self.assembly.scene_mates {
                let (Some(ba), Some(bb)) = (
                    doc.bodies.iter().find(|x| x.id == mate.body_a && x.visible),
                    doc.bodies.iter().find(|x| x.id == mate.body_b && x.visible),
                ) else {
                    continue;
                };
                let tfa = self.assembly.scene_poses.get(&ba.id).copied().unwrap_or(RigidTransform::IDENTITY);
                let tfb = self.assembly.scene_poses.get(&bb.id).copied().unwrap_or(RigidTransform::IDENTITY);
                let ca = tfa.transform_point((ba.cache.aabb_min + ba.cache.aabb_max) * 0.5)
                    + self.assembly.explode_offset_for(doc, ba.id);
                let cb = tfb.transform_point((bb.cache.aabb_min + bb.cache.aabb_max) * 0.5)
                    + self.assembly.explode_offset_for(doc, bb.id);
                let col = if !mate.enabled {
                    [0.52, 0.55, 0.62, 0.42]
                } else {
                    match mate.kind {
                        SceneMateKind::Coincident | SceneMateKind::Offset => [0.18, 0.88, 0.82, 0.94],
                        SceneMateKind::Concentric => [0.68, 0.48, 1.0, 0.96],
                        SceneMateKind::RigidLock => [0.22, 0.88, 0.46, 0.94],
                        SceneMateKind::Gear => [0.98, 0.80, 0.16, 0.98],
                        SceneMateKind::RackPinion => [0.98, 0.54, 0.18, 0.98],
                    }
                };
                let mut segs = vec![[ca, cb]];
                if mate.enabled && mate.kind == SceneMateKind::Gear {
                    // Emit pitch-circle indicators around Gear A and Gear B perpendicular to mate axis
                    let ax = match mate.axis {
                        0 => DVec3::X,
                        1 => DVec3::Y,
                        _ => DVec3::Z,
                    };
                    let u = match mate.axis {
                        0 => DVec3::Y,
                        1 => DVec3::Z,
                        _ => DVec3::X,
                    };
                    let v = ax.cross(u);
                    let ra = ((ba.cache.aabb_max - ba.cache.aabb_min).length() * 0.28).max(0.35);
                    let rb = ((bb.cache.aabb_max - bb.cache.aabb_min).length() * 0.28).max(0.35);
                    for (cen, rad) in [(ca, ra), (cb, rb)] {
                        let n = 16usize;
                        for k in 0..n {
                            let a0 = (k as f64 / n as f64) * std::f64::consts::TAU;
                            let a1 = ((k + 1) as f64 / n as f64) * std::f64::consts::TAU;
                            let p0 = cen + (u * a0.cos() + v * a0.sin()) * rad;
                            let p1 = cen + (u * a1.cos() + v * a1.sin()) * rad;
                            segs.push([p0, p1]);
                        }
                    }
                }
                dyn_lines.push(DynamicLineBatch {
                    segments: segs,
                    model: MAT4_IDENTITY,
                    color: col,
                    width_px: if mate.enabled { 2.3 } else { 1.3 },
                    depth_test: false,
                });
                dyn_points.push(DynamicPointBatch {
                    points: vec![ca, cb],
                    color: col,
                    size_px: if mate.enabled { 8.0 } else { 5.5 },
                });
            }

            // 3c. Optional Demo Gearbox Kinematic Wireframe Overlay
            if self.assembly.demo_overlay_active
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

        // 5. Class-A Surfacing Seam Continuity Combs, Worst-Station Pins & Parametric U/V Iso-Grids
        if matches!(
            self.workbench,
            ActiveWorkbench::Modeling | ActiveWorkbench::Inspect
        ) {
            self.class_a.emit_3d_overlays(doc, dyn_lines, dyn_points);
        }
    }
}

/// Computes exact 3D cross-section cut contour segments & total planar cross-section area
/// across all visible bodies for the active interactive Section Cutaway Plane (`1=X, 2=Y, 3=Z`).
pub fn compute_live_section_contours(
    doc: &StudioDoc,
    axis: i32,
    pos: f64,
) -> (Vec<[DVec3; 2]>, f64) {
    let (origin, normal) = match axis {
        1 => (DVec3::new(pos, 0.0, 0.0), DVec3::X),
        2 => (DVec3::new(0.0, pos, 0.0), DVec3::Y),
        3 => (DVec3::new(0.0, 0.0, pos), DVec3::Z),
        _ => return (Vec::new(), 0.0),
    };
    let mut segs = Vec::new();
    let mut area = 0.0_f64;
    for b in &doc.bodies {
        if !b.visible || b.cache.triangles.is_empty() || matches!(b.kind, BodyKind::Curve3D { .. }) {
            continue;
        }
        let slice = section_slice_mesh(&b.cache.positions, &b.cache.triangles, origin, normal);
        area += slice.total_area.abs();
        for lp in &slice.loops_3d {
            if lp.len() < 2 {
                continue;
            }
            for k in 0..lp.len() {
                segs.push([lp[k], lp[(k + 1) % lp.len()]]);
            }
        }
    }
    (segs, area)
}

/// Emits CNC toolpath segments split at `sim_progress` into completed cuts, upcoming preview cuts,
/// rapid moves, and a crisp live 3D end-mill spindle/cutter marker at the interpolated tip!
fn emit_simulated_cnc_moves(
    moves: &[kernel_cam::ToolpathMove],
    sim_progress: f64,
    tool_radius: f64,
    cut_color: [f32; 4],
    dyn_lines: &mut Vec<DynamicLineBatch>,
    dyn_points: &mut Vec<DynamicPointBatch>,
) {
    if moves.len() < 2 {
        return;
    }
    let n_segs = moves.len() - 1;
    let exact_pos = sim_progress.clamp(0.0, 1.0) * n_segs as f64;
    let full_segs = exact_pos.floor() as usize;
    let frac = exact_pos - full_segs as f64;

    let mut rapids = Vec::new();
    let mut cuts_done = Vec::new();
    let mut cuts_todo = Vec::new();
    let mut active_tip = moves.last().map(|m| m.target);

    for i in 0..n_segs {
        let p0 = moves[i].target;
        let p1 = moves[i + 1].target;
        let is_rapid = moves[i + 1].kind == MoveKind::Rapid;
        if i < full_segs {
            if is_rapid {
                rapids.push([p0, p1]);
            } else {
                cuts_done.push([p0, p1]);
            }
        } else if i == full_segs && sim_progress < 1.0 {
            let pm = p0 * (1.0 - frac) + p1 * frac;
            active_tip = Some(pm);
            if is_rapid {
                rapids.push([p0, pm]);
            } else {
                cuts_done.push([p0, pm]);
                cuts_todo.push([pm, p1]);
            }
        } else if !is_rapid {
            cuts_todo.push([p0, p1]);
        }
    }

    if !rapids.is_empty() {
        dyn_lines.push(DynamicLineBatch {
            segments: rapids,
            model: MAT4_IDENTITY,
            color: [0.22, 0.88, 0.48, 0.50],
            width_px: 1.2,
            depth_test: true,
        });
    }
    if !cuts_todo.is_empty() {
        dyn_lines.push(DynamicLineBatch {
            segments: cuts_todo,
            model: MAT4_IDENTITY,
            color: [0.55, 0.64, 0.78, 0.28],
            width_px: 1.1,
            depth_test: true,
        });
    }
    if !cuts_done.is_empty() {
        dyn_lines.push(DynamicLineBatch {
            segments: cuts_done,
            model: MAT4_IDENTITY,
            color: cut_color,
            width_px: 2.1,
            depth_test: true,
        });
    }
    if let Some(tip) = active_tip {
        emit_cutter_marker(tip, tool_radius.clamp(0.15, 1.2), 1.8, dyn_lines, dyn_points);
    }
}

/// Renders a crisp 3D CAD End-Mill Cutter / Extruder Nozzle wireframe marker at `tip`.
fn emit_cutter_marker(
    tip: DVec3,
    radius: f64,
    shank_h: f64,
    dyn_lines: &mut Vec<DynamicLineBatch>,
    dyn_points: &mut Vec<DynamicPointBatch>,
) {
    let mut segs = Vec::with_capacity(28);
    let n = 12usize;
    let z_bot = tip.z + 0.04;
    let z_top = tip.z + shank_h;
    for k in 0..n {
        let a0 = (k as f64 / n as f64) * std::f64::consts::TAU;
        let a1 = ((k + 1) as f64 / n as f64) * std::f64::consts::TAU;
        let b0 = DVec3::new(tip.x + a0.cos() * radius, tip.y + a0.sin() * radius, z_bot);
        let b1 = DVec3::new(tip.x + a1.cos() * radius, tip.y + a1.sin() * radius, z_bot);
        let t0 = DVec3::new(tip.x + a0.cos() * radius, tip.y + a0.sin() * radius, z_top);
        let t1 = DVec3::new(tip.x + a1.cos() * radius, tip.y + a1.sin() * radius, z_top);
        segs.push([b0, b1]);
        segs.push([t0, t1]);
        if k % 3 == 0 {
            segs.push([b0, t0]);
        }
    }
    // Center spindle axis line
    segs.push([tip, DVec3::new(tip.x, tip.y, z_top + 0.5)]);
    dyn_lines.push(DynamicLineBatch {
        segments: segs,
        model: MAT4_IDENTITY,
        color: [1.0, 0.84, 0.20, 0.96],
        width_px: 2.0,
        depth_test: false,
    });
    dyn_points.push(DynamicPointBatch {
        points: vec![tip],
        color: [1.0, 0.36, 0.20, 1.0],
        size_px: 10.5,
    });
}

/// Evaluates scientific 5-stop Turbo color ramp (`0.0` deep blue → `1.0` crimson red).
pub fn turbo_rgba(t: f64, alpha: f32) -> [f32; 4] {
    let t = t.clamp(0.0, 1.0) as f32;
    let stops: [[f32; 3]; 5] = [
        [0.08, 0.25, 0.85],
        [0.05, 0.78, 0.82],
        [0.18, 0.82, 0.35],
        [0.98, 0.82, 0.14],
        [0.90, 0.16, 0.14],
    ];
    let s = (t * 4.0).min(3.9999);
    let i = s.floor() as usize;
    let f = s - i as f32;
    let a = stops[i];
    let b = stops[i + 1];
    [
        a[0] + (b[0] - a[0]) * f,
        a[1] + (b[1] - a[1]) * f,
        a[2] + (b[2] - a[2]) * f,
        alpha,
    ]
}

/// Evaluates thermal infrared color ramp (`0.0` deep indigo → `1.0` incandescent gold-white).
pub fn thermal_rgba(t: f64, alpha: f32) -> [f32; 4] {
    let t = t.clamp(0.0, 1.0) as f32;
    let stops: [[f32; 3]; 5] = [
        [0.10, 0.12, 0.56],
        [0.52, 0.12, 0.64],
        [0.88, 0.26, 0.22],
        [0.98, 0.66, 0.14],
        [1.00, 0.96, 0.72],
    ];
    let s = (t * 4.0).min(3.9999);
    let i = s.floor() as usize;
    let f = s - i as f32;
    let a = stops[i];
    let b = stops[i + 1];
    [
        a[0] + (b[0] - a[0]) * f,
        a[1] + (b[1] - a[1]) * f,
        a[2] + (b[2] - a[2]) * f,
        alpha,
    ]
}

/// Evaluates inverted engineering Safety Factor color ramp (`0.0` critical crimson → `1.0` safe deep blue).
pub fn safety_factor_rgba(t: f64, alpha: f32) -> [f32; 4] {
    let t = t.clamp(0.0, 1.0) as f32;
    let stops: [[f32; 3]; 5] = [
        [0.92, 0.12, 0.14], // SF ~ 0..1 (Yielding / Critical)
        [0.98, 0.56, 0.12], // SF ~ 1.5..2.5 (Marginal)
        [0.96, 0.86, 0.18], // SF ~ 3..5 (Caution)
        [0.16, 0.84, 0.44], // SF ~ 5..8 (Safe)
        [0.12, 0.42, 0.92], // SF >= 10 (Over-designed)
    ];
    let s = (t * 4.0).min(3.9999);
    let i = s.floor() as usize;
    let f = s - i as f32;
    let a = stops[i];
    let b = stops[i + 1];
    [
        a[0] + (b[0] - a[0]) * f,
        a[1] + (b[1] - a[1]) * f,
        a[2] + (b[2] - a[2]) * f,
        alpha,
    ]
}

fn orthonormal_basis(dir: DVec3) -> (DVec3, DVec3) {
    let n = if dir.length_squared() > 1e-12 {
        dir.normalize()
    } else {
        DVec3::Z
    };
    let ref_v = if n.x.abs() < 0.85 { DVec3::X } else { DVec3::Y };
    let u = n.cross(ref_v).normalize();
    let v = n.cross(u).normalize();
    (u, v)
}

fn push_3d_arrow(segs: &mut Vec<[DVec3; 2]>, tip: DVec3, dir: DVec3, len: f64) {
    let d = if dir.length_squared() > 1e-12 {
        dir.normalize()
    } else {
        -DVec3::Z
    };
    let tail = tip - d * len;
    let (u, v) = orthonormal_basis(d);
    let head = len * 0.28;
    let rad = len * 0.12;
    let base = tip - d * head;
    segs.push([tail, tip]);
    segs.push([tip, base + u * rad]);
    segs.push([tip, base - u * rad]);
    segs.push([tip, base + v * rad]);
    segs.push([tip, base - v * rad]);
}

/// Emits crisp 3D CAD/CAE Boundary Condition glyphs directly on picked scene B-Rep faces:
/// - Emerald green clamp tripods & outlines for Fixed Supports
/// - Crimson/gold 3D Force/Pressure arrows distributed on loaded faces
/// - Cyan (cold) / incandescent orange (hot) outlines & pins for Thermal BCs
fn emit_fea_bc_glyphs(
    fea: &FeaState,
    doc: &StudioDoc,
    dyn_lines: &mut Vec<DynamicLineBatch>,
    dyn_points: &mut Vec<DynamicPointBatch>,
) {
    let glyph_len = |bid: u64| -> f64 {
        doc.bodies
            .iter()
            .find(|b| b.id == bid)
            .map(|b| ((b.cache.aabb_max - b.cache.aabb_min).length() * 0.16).clamp(0.35, 1.4))
            .unwrap_or(0.65)
    };

    // 1. Fixed Supports (Emerald Green clamp anchor pyramids + face border)
    let mut fix_segs = Vec::new();
    let mut fix_pts = Vec::new();
    for bc in &fea.fixed_faces {
        if !doc.bodies.iter().any(|b| b.id == bc.body_id && b.visible) {
            continue;
        }
        fix_segs.extend_from_slice(&bc.boundary_segments);
        let len = glyph_len(bc.body_id) * 0.55;
        let (u, v) = orthonormal_basis(bc.normal);
        let mut anchors = vec![bc.centroid];
        for seg in bc.boundary_segments.iter().step_by((bc.boundary_segments.len() / 4).max(1)).take(4) {
            anchors.push((seg[0] + seg[1]) * 0.5);
        }
        for c in anchors {
            let base = c + bc.normal * len;
            let r = len * 0.45;
            let k0 = base + u * r;
            let k1 = base - u * r;
            let k2 = base + v * r;
            let k3 = base - v * r;
            fix_segs.push([c, k0]);
            fix_segs.push([c, k1]);
            fix_segs.push([c, k2]);
            fix_segs.push([c, k3]);
            fix_segs.push([k0, k2]);
            fix_segs.push([k2, k1]);
            fix_segs.push([k1, k3]);
            fix_segs.push([k3, k0]);
            fix_pts.push(c);
        }
    }
    if !fix_segs.is_empty() {
        dyn_lines.push(DynamicLineBatch {
            segments: fix_segs,
            model: MAT4_IDENTITY,
            color: [0.16, 0.92, 0.54, 0.96],
            width_px: 2.3,
            depth_test: false,
        });
        dyn_points.push(DynamicPointBatch {
            points: fix_pts,
            color: [0.16, 0.92, 0.54, 1.0],
            size_px: 7.5,
        });
    }

    // 2. Mechanical Force / Normal Pressure Loads (Bold 3D distributed arrows)
    let mut press_segs = Vec::new();
    let mut press_pts = Vec::new();
    let mut force_segs = Vec::new();
    let mut force_pts = Vec::new();
    for bc in &fea.load_faces {
        if !doc.bodies.iter().any(|b| b.id == bc.body_id && b.visible) {
            continue;
        }
        let len = glyph_len(bc.body_id);
        let (dir, is_press) = match bc.kind {
            FeaLoadKind::PressureNormal { .. } => (-bc.normal, true),
            FeaLoadKind::ForceVector { traction_mpa } => (traction_mpa, false),
        };
        let (segs, pts) = if is_press {
            (&mut press_segs, &mut press_pts)
        } else {
            (&mut force_segs, &mut force_pts)
        };
        segs.extend_from_slice(&bc.boundary_segments);
        let mut tips = vec![bc.centroid];
        for seg in bc.boundary_segments.iter().step_by((bc.boundary_segments.len() / 4).max(1)).take(4) {
            let mid = (seg[0] + seg[1]) * 0.5;
            tips.push(bc.centroid * 0.45 + mid * 0.55);
        }
        for tip in tips {
            push_3d_arrow(segs, tip, dir, len);
            pts.push(tip);
        }
    }
    if !press_segs.is_empty() {
        dyn_lines.push(DynamicLineBatch {
            segments: press_segs,
            model: MAT4_IDENTITY,
            color: [1.0, 0.28, 0.28, 0.98],
            width_px: 2.6,
            depth_test: false,
        });
        dyn_points.push(DynamicPointBatch {
            points: press_pts,
            color: [1.0, 0.28, 0.28, 1.0],
            size_px: 7.0,
        });
    }
    if !force_segs.is_empty() {
        dyn_lines.push(DynamicLineBatch {
            segments: force_segs,
            model: MAT4_IDENTITY,
            color: [1.0, 0.78, 0.16, 0.98],
            width_px: 2.6,
            depth_test: false,
        });
        dyn_points.push(DynamicPointBatch {
            points: force_pts,
            color: [1.0, 0.78, 0.16, 1.0],
            size_px: 7.0,
        });
    }

    // 3. Thermal Face BCs (Cold Cyan vs Hot Incandescent Orange)
    let mut cold_segs = Vec::new();
    let mut cold_pts = Vec::new();
    let mut hot_segs = Vec::new();
    let mut hot_pts = Vec::new();
    for bc in &fea.thermal_faces {
        if !doc.bodies.iter().any(|b| b.id == bc.body_id && b.visible) {
            continue;
        }
        let is_hot = bc.temp_k >= 0.5 * (fea.temp_cold_k + fea.temp_hot_k);
        let (segs, pts) = if is_hot {
            (&mut hot_segs, &mut hot_pts)
        } else {
            (&mut cold_segs, &mut cold_pts)
        };
        segs.extend_from_slice(&bc.boundary_segments);
        let len = glyph_len(bc.body_id) * 0.45;
        segs.push([bc.centroid, bc.centroid + bc.normal * len]);
        pts.push(bc.centroid);
    }
    if !cold_segs.is_empty() {
        dyn_lines.push(DynamicLineBatch {
            segments: cold_segs,
            model: MAT4_IDENTITY,
            color: [0.16, 0.86, 1.0, 0.96],
            width_px: 2.5,
            depth_test: false,
        });
        dyn_points.push(DynamicPointBatch {
            points: cold_pts,
            color: [0.16, 0.86, 1.0, 1.0],
            size_px: 8.5,
        });
    }
    if !hot_segs.is_empty() {
        dyn_lines.push(DynamicLineBatch {
            segments: hot_segs,
            model: MAT4_IDENTITY,
            color: [1.0, 0.44, 0.14, 0.96],
            width_px: 2.5,
            depth_test: false,
        });
        dyn_points.push(DynamicPointBatch {
            points: hot_pts,
            color: [1.0, 0.44, 0.14, 1.0],
            size_px: 8.5,
        });
    }
}

/// Extracts outward-oriented exterior boundary triangles of `mesh` and emits per-vertex
/// color-mapped `DynamicColorTri`s for 3D FEA von Mises stress, Displacement, Safety Factor,
/// Modal Vibration Mode, or Fourier Thermal fields.
#[allow(clippy::too_many_arguments)]
fn emit_fea_contour_mesh(
    mesh: &TetMesh,
    field: FeaContourField,
    static_res: Option<&FeaStaticResult>,
    modal_res: Option<&ModalResult>,
    thermal_res: Option<&ThermalResult>,
    yield_mpa: f64,
    deform_scale: f64,
    out: &mut Vec<DynamicColorTri>,
) {
    let n_nodes = mesh.nodes.len();
    if n_nodes == 0 || mesh.tets.is_empty() {
        return;
    }

    // Build per-node normalized [0..1] scalar field + ramp kind (0=Turbo, 1=Thermal, 2=SafetyFactor) + disp
    let (nodal_t, ramp_kind, disp_opt): (Vec<f64>, u8, Option<&[DVec3]>) = match field {
        FeaContourField::Thermal => {
            let Some(th) = thermal_res else { return };
            if th.temperatures_k.len() < n_nodes {
                return;
            }
            let span = (th.max_temp_k - th.min_temp_k).max(1e-6);
            let vals = (0..n_nodes)
                .map(|i| ((th.temperatures_k[i] - th.min_temp_k) / span).clamp(0.0, 1.0))
                .collect();
            let disp = if deform_scale.abs() > 1e-12 {
                static_res
                    .filter(|st| st.displacements.len() >= n_nodes)
                    .map(|st| st.displacements.as_slice())
            } else {
                None
            };
            (vals, 1, disp)
        }
        FeaContourField::Displacement => {
            let Some(st) = static_res else { return };
            if st.displacements.len() < n_nodes {
                return;
            }
            let max_u = st.max_displacement.max(1e-12);
            let vals = (0..n_nodes)
                .map(|i| (st.displacements[i].length() / max_u).clamp(0.0, 1.0))
                .collect();
            (vals, 0, Some(&st.displacements))
        }
        FeaContourField::ModalMode => {
            let Some(m) = modal_res else { return };
            if m.mode_shape.len() < n_nodes {
                return;
            }
            let vals = (0..n_nodes)
                .map(|i| m.mode_shape[i].length().clamp(0.0, 1.0))
                .collect();
            (vals, 0, Some(&m.mode_shape))
        }
        FeaContourField::SafetyFactor => {
            let Some(st) = static_res else { return };
            let mut sum = vec![0.0_f64; n_nodes];
            let mut cnt = vec![0usize; n_nodes];
            for (ti, &[a, b, c, d]) in mesh.tets.iter().enumerate() {
                let vm = st.element_von_mises.get(ti).copied().unwrap_or(0.0);
                for ni in [a, b, c, d] {
                    if ni < n_nodes {
                        sum[ni] += vm;
                        cnt[ni] += 1;
                    }
                }
            }
            let vals = (0..n_nodes)
                .map(|i| {
                    let avg_mpa = if cnt[i] > 0 {
                        (sum[i] / cnt[i] as f64) / 1.0e6
                    } else {
                        0.0
                    };
                    let sf = if avg_mpa > 1e-6 {
                        (yield_mpa / avg_mpa).min(10.0)
                    } else {
                        10.0
                    };
                    (sf / 10.0).clamp(0.0, 1.0)
                })
                .collect();
            let disp = if st.displacements.len() >= n_nodes {
                Some(st.displacements.as_slice())
            } else {
                None
            };
            (vals, 2, disp)
        }
        FeaContourField::VonMises => {
            let Some(st) = static_res else { return };
            let mut sum = vec![0.0_f64; n_nodes];
            let mut cnt = vec![0usize; n_nodes];
            for (ti, &[a, b, c, d]) in mesh.tets.iter().enumerate() {
                let vm = st.element_von_mises.get(ti).copied().unwrap_or(0.0);
                for ni in [a, b, c, d] {
                    if ni < n_nodes {
                        sum[ni] += vm;
                        cnt[ni] += 1;
                    }
                }
            }
            let max_vm = st.max_von_mises.max(1e-6);
            let vals = (0..n_nodes)
                .map(|i| {
                    let avg = if cnt[i] > 0 { sum[i] / cnt[i] as f64 } else { 0.0 };
                    (avg / max_vm).clamp(0.0, 1.0)
                })
                .collect();
            let disp = if st.displacements.len() >= n_nodes {
                Some(st.displacements.as_slice())
            } else {
                None
            };
            (vals, 0, disp)
        }
    };

    // Exterior boundary faces belong to exactly 1 tetrahedron (store opposite 4th node for outward orientation!)
    let mut face_map: HashMap<[usize; 3], (usize, [usize; 3], usize)> = HashMap::new();
    for &[a, b, c, d] in &mesh.tets {
        for (tri, opp) in [
            ([b, c, d], a),
            ([a, d, c], b),
            ([a, b, d], c),
            ([a, c, b], d),
        ] {
            let mut key = tri;
            key.sort_unstable();
            face_map
                .entry(key)
                .and_modify(|e| e.0 += 1)
                .or_insert((1, tri, opp));
        }
    }

    let node_pos = |ni: usize| -> DVec3 {
        let base = mesh.nodes[ni];
        if let Some(ds) = disp_opt
            && ni < ds.len()
        {
            base + ds[ni] * deform_scale
        } else {
            base
        }
    };

    for (_, (count, [i0, i1, i2], opp)) in face_map {
        if count != 1 {
            continue;
        }
        let p0 = node_pos(i0);
        let p1 = node_pos(i1);
        let p2 = node_pos(i2);
        let p_opp = node_pos(opp);
        let mut n = (p1 - p0).cross(p2 - p0);
        let len = n.length();
        if len < 1e-12 {
            continue;
        }
        n = n / len;
        if n.dot(p_opp - p0) > 0.0 {
            n = -n;
        }
        let col = |ni: usize| {
            let t = nodal_t.get(ni).copied().unwrap_or(0.0);
            match ramp_kind {
                1 => thermal_rgba(t, 0.96),
                2 => safety_factor_rgba(t, 0.96),
                _ => turbo_rgba(t, 0.96),
            }
        };
        out.push(DynamicColorTri {
            positions: [p0, p1, p2],
            normal: n,
            colors: [col(i0), col(i1), col(i2)],
        });
    }
}

/// Converts a `kernel_assembly::RigidTransform` (`SE(3)`) into a column-major WGSL `Mat4`.
pub fn rigid_transform_to_mat4(tf: &RigidTransform) -> Mat4 {
    [
        [tf.rot[0].x as f32, tf.rot[0].y as f32, tf.rot[0].z as f32, 0.0],
        [tf.rot[1].x as f32, tf.rot[1].y as f32, tf.rot[1].z as f32, 0.0],
        [tf.rot[2].x as f32, tf.rot[2].y as f32, tf.rot[2].z as f32, 0.0],
        [
            tf.translation.x as f32,
            tf.translation.y as f32,
            tf.translation.z as f32,
            1.0,
        ],
    ]
}
