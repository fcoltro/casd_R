//! Pure-Rust Engineering Workbenches State & Live 3D Viewport Overlay Generator for Aether Studio.
//! Surfaces `kernel-sheetmetal`, `kernel-assembly`, `kernel-mesh`, `kernel-brep` recognition/mold,
//! `kernel-class-a`, `kernel-sketch` formulas, and `kernel-sdk` queries directly inside the
//! interactive desktop studio.

use std::collections::{HashMap, HashSet};
use std::f64::consts::{FRAC_PI_2, PI};

use eframe::egui::Color32;
use kernel_assembly::{
    Assembly, KinematicSweepReport, Mate3D, PairInterferenceReport, RigidTransform,
    ToleranceDimension, ToleranceStackReport, analyze_tolerance_stack, check_assembly_interference,
    check_world_meshes_interference, evaluate_kinematic_sweep, export_assembly_step,
};
use kernel_brep::{
    BRep, FeatureId, FeatureRecognitionReport, MoldAnalysisReport, analyze_moldability,
    constrained_delaunay_2d, defeature_brep_solid, recognize_brep_features, split_mold_core_cavity,
};
use kernel_class_a::{
    Continuity, DetailedSeamReport, detect_closest_surface_seam, measure_parametric_seam,
};
use kernel_geom::{BezierSurface, EdgeSide, NurbsSurface, ParametricSurface};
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
use crate::theme::{ACCENT, GOLD, GREEN, TEAL, VIOLET};
use crate::viewport::{DynamicColorTri, DynamicLineBatch, DynamicPointBatch};

/// Active high-level CAD desktop workbench.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub enum ActiveWorkbench {
    #[default]
    Modeling,
    SheetMetal,
    Assembly,
    Inspect,
}

impl ActiveWorkbench {
    pub const ALL: [Self; 4] = [
        Self::Modeling,
        Self::SheetMetal,
        Self::Assembly,
        Self::Inspect,
    ];

    pub fn label(self) -> &'static str {
        match self {
            Self::Modeling => "Model",
            Self::SheetMetal => "Sheet Metal",
            Self::Assembly => "Assembly",
            Self::Inspect => "Inspect",
        }
    }

    pub fn title(self) -> &'static str {
        match self {
            Self::Modeling => "Direct & NURBS Modeling",
            Self::SheetMetal => "Sheet Metal & 2D Nesting",
            Self::Assembly => "3D Assembly, Kinematics & GD&T",
            Self::Inspect => "Inspect, Mold, Defeature & Mesh",
        }
    }

    pub fn accent(self) -> Color32 {
        match self {
            Self::Modeling => ACCENT,
            Self::SheetMetal => TEAL,
            Self::Assembly => GOLD,
            Self::Inspect => GREEN,
        }
    }

    pub fn shortcut(self) -> &'static str {
        match self {
            Self::Modeling => "Alt+1",
            Self::SheetMetal => "Alt+2",
            Self::Assembly => "Alt+3",
            Self::Inspect => "Alt+4",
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
        let visible: Vec<&SceneBody> = doc.bodies.iter().filter(|b| b.in_scene()).collect();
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
            if !b.in_scene()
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
        let visible: Vec<&SceneBody> = doc.bodies.iter().filter(|b| b.in_scene()).collect();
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
            if !b.in_scene() {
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

/// Metadata for the floating 3D Engineering Color-Bar Legend (Mold Draft or Curvature Map).
#[derive(Debug, Clone)]
pub struct ContourLegendInfo {
    pub title: String,
    pub unit_label: String,
    pub min_val: f64,
    pub max_val: f64,
    pub is_draft: bool,
    pub draft_min_deg: f32,
    pub badge: Option<(String, Color32)>,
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
                    if other.id == body.id || !other.in_scene() {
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
                .filter(|b| b.in_scene() && !body_surfaces(b).is_empty())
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
                if !b.in_scene() {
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
    pub inspect: InspectState,
    pub class_a: ClassADiagState,
    pub evaluate: crate::surface_evaluate::EvaluateState,
}

impl EngineeringState {
    /// Returns the active floating Engineering Color-Bar Legend metadata (if Mold Draft or Curvature Map is active).
    pub fn active_contour_legend(&self, shader_mode: i32) -> Option<ContourLegendInfo> {
        if shader_mode == 11 {
            return Some(ContourLegendInfo {
                title: "Mold Draft Analysis (+Z Pull)".into(),
                unit_label: "deg".into(),
                min_val: -self.inspect.min_draft_deg,
                max_val: self.inspect.min_draft_deg,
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
                is_draft: false,
                draft_min_deg: 0.0,
                badge: Some((format!("Gain {:.2}×", self.class_a.curv_gain), VIOLET)),
            });
        }
        None
    }

    /// Emits live 3D engineering overlays (Assembly exploded trails, BVH interference, clearance
    /// calipers, mate axes, Principal Inertia Axes, Shortest-Distance calipers, Section contours,
    /// Mold parting lines, and Class-A seam continuity combs).
    pub fn emit_3d_overlays(
        &self,
        doc: &StudioDoc,
        _dyn_color_tris: &mut Vec<DynamicColorTri>,
        dyn_lines: &mut Vec<DynamicLineBatch>,
        dyn_points: &mut Vec<DynamicPointBatch>,
        _elapsed_sec: f32,
    ) {

        // 3. Real Scene Assembly Overlays: Exploded View Trails, BVH Interference Highlights,
        //    Clearance Calipers, Mate Axes & optional Demo Gearbox Wireframe
        if self.assembly.explode_factor > 1e-3 && self.assembly.show_explode_trails {
            let mut trail_segs = Vec::new();
            let mut trail_pts = Vec::new();
            for b in &doc.bodies {
                if !b.in_scene() {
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

/// Complete live 3D cross-section cutaway geometry: contour outline segments, 45° ANSI hatch lines,
/// solid cross-section cap triangles (with true hole/cavity cutouts), and exact total net area.
#[derive(Debug, Clone, Default)]
pub struct LiveSectionData {
    pub contour_segs: Vec<[DVec3; 2]>,
    pub hatch_segs: Vec<[DVec3; 2]>,
    pub cap_tris: Vec<DynamicColorTri>,
    pub total_area: f64,
}

fn signed_area_2d(poly: &[DVec2]) -> f64 {
    let mut a = 0.0;
    for i in 0..poly.len() {
        let p = poly[i];
        let q = poly[(i + 1) % poly.len()];
        a += p.x * q.y - q.x * p.y;
    }
    0.5 * a
}

fn point_in_poly_2d(pt: DVec2, poly: &[DVec2]) -> bool {
    let mut inside = false;
    let n = poly.len();
    for i in 0..n {
        let a = poly[i];
        let b = poly[(i + 1) % n];
        if ((a.y > pt.y) != (b.y > pt.y))
            && (pt.x < (b.x - a.x) * (pt.y - a.y) / (b.y - a.y) + a.x)
        {
            inside = !inside;
        }
    }
    inside
}

fn clean_loop_2d(pts: &[DVec2]) -> Vec<DVec2> {
    let mut out: Vec<DVec2> = Vec::with_capacity(pts.len());
    for &p in pts {
        if out.last().is_none_or(|&q| (p - q).length_squared() > 1e-10) {
            out.push(p);
        }
    }
    while out.len() >= 2 && (out[0] - *out.last().unwrap()).length_squared() <= 1e-10 {
        out.pop();
    }
    out
}

/// Fine meshes of curved bodies, so that a cut through them meets the surfaces as they are drawn.
#[derive(Debug, Default)]
pub struct SectionMeshes {
    rev: u64,
    bodies: std::collections::HashMap<u64, (Vec<DVec3>, Vec<[u32; 3]>)>,
}

impl SectionMeshes {
    /// Forgets the meshes when the document is not the same any more.
    pub fn at(&mut self, rev: u64) -> &mut Self {
        if self.rev != rev {
            (self.rev, self.bodies) = (rev, std::collections::HashMap::new());
        }
        self
    }

    fn of<'a>(&'a mut self, body: &'a SceneBody) -> (&'a [DVec3], &'a [[u32; 3]]) {
        let BodyKind::CurvedTrimmed { tbrep, solid } = &body.kind else {
            return (&body.cache.positions, &body.cache.triangles);
        };
        let (positions, triangles) = self.bodies.entry(body.id).or_insert_with(|| {
            let mesh = kernel_brep::tessellate_trimmed_solid(tbrep, solid, 72, 72);
            (mesh.positions, mesh.triangles)
        });
        (positions, triangles)
    }
}

/// Computes exact 3D cross-section contour segments, solid cross-section cap triangles (with
/// even-odd hole/cavity classification), 45° ANSI section hatch lines, and exact net area.
pub fn compute_live_section_data(
    doc: &StudioDoc,
    meshes: &mut SectionMeshes,
    axis: i32,
    pos: f64,
    sign: f32,
) -> LiveSectionData {
    let (origin, normal) = match axis {
        1 => (DVec3::new(pos, 0.0, 0.0), DVec3::X),
        2 => (DVec3::new(0.0, pos, 0.0), DVec3::Y),
        3 => (DVec3::new(0.0, 0.0, pos), DVec3::Z),
        _ => return LiveSectionData::default(),
    };
    let cap_n = normal * if sign >= 0.0 { 1.0 } else { -1.0 };
    let mut out = LiveSectionData::default();

    for b in &doc.bodies {
        if !b.in_scene() || b.cache.triangles.is_empty() || matches!(b.kind, BodyKind::Curve3D { .. }) {
            continue;
        }
        let (positions, triangles) = meshes.of(b);
        let slice = section_slice_mesh(positions, triangles, origin, normal);
        out.total_area += slice.total_area.abs();

        for lp in &slice.loops_3d {
            if lp.len() < 2 {
                continue;
            }
            for k in 0..lp.len() {
                out.contour_segs.push([lp[k], lp[(k + 1) % lp.len()]]);
            }
        }

        // Clean & classify 2D loops by nesting depth (even = outer solid, odd = internal cavity/hole)
        let loops: Vec<(Vec<DVec2>, f64)> = slice
            .loops_2d
            .iter()
            .filter_map(|lp| {
                let c = clean_loop_2d(lp);
                if c.len() < 3 {
                    return None;
                }
                let area = signed_area_2d(&c).abs();
                (area > 1e-7).then_some((c, area))
            })
            .collect();
        if loops.is_empty() {
            continue;
        }

        let mut depths = vec![0usize; loops.len()];
        let mut parent_outer: Vec<Option<usize>> = vec![None; loops.len()];
        for i in 0..loops.len() {
            let probe = loops[i].0[0];
            let mut best_parent: Option<(usize, f64)> = None;
            for j in 0..loops.len() {
                if i == j {
                    continue;
                }
                if loops[j].1 > loops[i].1 && point_in_poly_2d(probe, &loops[j].0) {
                    depths[i] += 1;
                    if best_parent.is_none_or(|(_, ba)| loops[j].1 < ba) {
                        best_parent = Some((j, loops[j].1));
                    }
                }
            }
            parent_outer[i] = best_parent.map(|(j, _)| j);
        }

        // Blend body albedo with warm section-cut orange so multi-body cuts stay distinct
        let cap_col = [
            b.color[0] * 0.42 + 0.94 * 0.58,
            b.color[1] * 0.42 + 0.52 * 0.58,
            b.color[2] * 0.42 + 0.18 * 0.58,
            0.98,
        ];
        let lift_cap = |p2: DVec2| {
            slice.plane_origin + slice.axis_u * p2.x + slice.axis_v * p2.y - cap_n * 0.0018
        };
        let lift_hatch = |p2: DVec2| {
            slice.plane_origin + slice.axis_u * p2.x + slice.axis_v * p2.y - cap_n * 0.0005
        };

        for i in 0..loops.len() {
            if !depths[i].is_multiple_of(2) {
                continue;
            }
            let mut outer = loops[i].0.clone();
            if signed_area_2d(&outer) < 0.0 {
                outer.reverse();
            }
            let mut holes: Vec<Vec<DVec2>> = Vec::new();
            for j in 0..loops.len() {
                if depths[j] % 2 == 1 && parent_outer[j] == Some(i) {
                    let mut h = loops[j].0.clone();
                    if signed_area_2d(&h) > 0.0 {
                        h.reverse();
                    }
                    holes.push(h);
                }
            }

            // Triangulate solid cross-section cap via conforming 2D CDT (preserving all cavities/holes)
            let cdt = constrained_delaunay_2d(&outer, &holes, &[], 1e-6);
            for [ia, ib, ic] in cdt.triangles {
                let mut p0 = lift_cap(cdt.vertices[ia]);
                let mut p1 = lift_cap(cdt.vertices[ib]);
                let mut p2 = lift_cap(cdt.vertices[ic]);
                let tn = (p1 - p0).cross(p2 - p0);
                if tn.length_squared() < 1e-18 {
                    continue;
                }
                if tn.dot(cap_n) < 0.0 {
                    std::mem::swap(&mut p1, &mut p2);
                }
                // Guard against degenerate numeric artifacts
                if p0.x.is_finite() && p1.x.is_finite() && p2.x.is_finite() {
                    let _ = &mut p0;
                    out.cap_tris.push(DynamicColorTri {
                        positions: [p0, p1, p2],
                        normal: cap_n,
                        colors: [cap_col; 3],
                    });
                }
            }

            // 45° ANSI cross-section hatch lines clipped cleanly against outer loop + all holes
            let inv_s2 = std::f64::consts::FRAC_1_SQRT_2;
            let mut t_min = f64::INFINITY;
            let mut t_max = f64::NEG_INFINITY;
            for &p in &outer {
                let t = (-p.x + p.y) * inv_s2;
                t_min = t_min.min(t);
                t_max = t_max.max(t);
            }
            let span = (t_max - t_min).max(0.0);
            if span > 1e-4 {
                let spacing = (span / 16.0).clamp(0.16, 0.85);
                let n_lines = ((span / spacing).ceil() as usize).min(48);
                for k in 1..n_lines {
                    let tk = t_min + spacing * (k as f64);
                    let mut xs: Vec<f64> = Vec::new();
                    let all_rings = std::iter::once(&outer).chain(holes.iter());
                    for ring in all_rings {
                        for e in 0..ring.len() {
                            let a = ring[e];
                            let b = ring[(e + 1) % ring.len()];
                            let ta = (-a.x + a.y) * inv_s2;
                            let tb = (-b.x + b.y) * inv_s2;
                            if (ta <= tk && tb > tk) || (tb <= tk && ta > tk) {
                                let frac = (tk - ta) / (tb - ta);
                                let sa = (a.x + a.y) * inv_s2;
                                let sb = (b.x + b.y) * inv_s2;
                                xs.push(sa + (sb - sa) * frac);
                            }
                        }
                    }
                    xs.sort_by(|a, b| a.partial_cmp(b).unwrap_or(std::cmp::Ordering::Equal));
                    for &[s0, s1] in xs.as_chunks::<2>().0 {
                        if (s1 - s0).abs() > 1e-4 {
                            let pa = DVec2::new(
                                (s0 - tk) * inv_s2,
                                (s0 + tk) * inv_s2,
                            );
                            let pb = DVec2::new(
                                (s1 - tk) * inv_s2,
                                (s1 + tk) * inv_s2,
                            );
                            out.hatch_segs.push([lift_hatch(pa), lift_hatch(pb)]);
                        }
                    }
                }
            }
        }
    }
    out
}

/// Computes exact 3D cross-section cut contour segments & total planar cross-section area
/// across all visible bodies for the active interactive Section Cutaway Plane (`1=X, 2=Y, 3=Z`).
#[cfg_attr(not(test), allow(dead_code))]
pub fn compute_live_section_contours(
    doc: &StudioDoc,
    axis: i32,
    pos: f64,
) -> (Vec<[DVec3; 2]>, f64) {
    let data = compute_live_section_data(doc, &mut SectionMeshes::default(), axis, pos, 1.0);
    (data.contour_segs, data.total_area)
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
