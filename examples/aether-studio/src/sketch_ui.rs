use std::collections::{BTreeMap, HashMap, HashSet};
use std::f64::consts::{PI, TAU};

use eframe::egui::{self, Align2, Color32, CornerRadius, Pos2, Rect, Shape, Stroke, Vec2};
use kernel_geom::Axis3;
use kernel_math::{DVec2, DVec3};
use kernel_sketch::{
    Arc2, Circle2, Circle2Id, Constraint2D, Line2, Line2Id, Point2, Point2Id, Sketch2D,
    SolveReport, SolverConfig, Spline2, Spline2Id, offset_polygon_2d,
};

use crate::camera::{
    Camera, Mat4, pick_curve_body, pick_edge, pick_surface, project_to_screen,
};
use crate::document::{BodyKind, StudioDoc, solve_gcs_preview};
use crate::ribbon::{APP_BAR_H, HISTORY_BAR_H, RIBBON_H, TOP_CHROME_H, flat_svg_btn, ribbon_group_divider, ribbon_tool_btn};
use crate::sketch_import::{SketchImportOptions, import_dxf_into_sketch, import_svg_into_sketch};
use crate::svg_icons::{IconAccent, StudioIcon, paint_studio_icon};
use crate::theme::{
    ACCENT, GOLD, GREEN, ORANGE, RED, StudioTheme, TEAL, ThemeMode, VIOLET, accent_button,
    card_header_band, hairline, prop_row, section_header, soft_button, toggle_button, unit_slider,
    unit_slider_fx,
};
use crate::workbenches::{FormulaSheetState, LengthUnit};

/// Active 2D sketch plane preset.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum SketchPlanePreset {
    WorldXY,
    WorldXZ,
    WorldYZ,
    CPlane,
    Face,
}

/// Target B-Rep face when sketching directly on a 3D solid.
#[derive(Debug, Clone)]
pub struct SketchTargetFace {
    pub body_id: u64,
    pub face_index: usize,
    pub ref_poly: Vec<[f64; 2]>,
}

/// Interactive 2D Sketch tools (matching standard parametric CAD workflows).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum SketchTool {
    Select,
    Line,
    RectCorner,
    RectCenter,
    Circle,
    Arc3Pt,
    Spline,
    Slot,
    Polygon,
    Fillet,
    Chamfer,
    Trim,
    Extend,
    Split,
    Offset,
    Project,
    LinearPattern,
    CircularPattern,
    Dimension,
}

impl SketchTool {
    pub fn label(self) -> &'static str {
        match self {
            Self::Select => "Select",
            Self::Line => "Line",
            Self::RectCorner => "Rect",
            Self::RectCenter => "Center Rect",
            Self::Circle => "Circle",
            Self::Arc3Pt => "3-Pt Arc",
            Self::Spline => "Spline",
            Self::Slot => "Slot",
            Self::Polygon => "Polygon",
            Self::Fillet => "Fillet",
            Self::Chamfer => "Chamfer",
            Self::Trim => "Trim",
            Self::Extend => "Extend",
            Self::Split => "Split",
            Self::Offset => "Offset",
            Self::Project => "Project 3D",
            Self::LinearPattern => "Lin Pattern",
            Self::CircularPattern => "Circ Pattern",
            Self::Dimension => "Dim",
        }
    }

    pub fn hint(self) -> &'static str {
        match self {
            Self::Select => "Click entities, constraint glyphs, or closed regions · Drag box (L→R Window / R→L Crossing) · Drag selected group · Ctrl+C/V/D",
            Self::Line => "Click points for continuous chain (click start to close, Esc/RMB finishes; type length + Enter)",
            Self::RectCorner => "Click corner 1, then corner 2 (type W,H + Enter for exact size)",
            Self::RectCenter => "Click center, then corner (type W,H + Enter for exact size)",
            Self::Circle => "Click center, then rim (type radius + Enter for exact R)",
            Self::Arc3Pt => "Click start point, end point, then bulge point through arc",
            Self::Spline => "Click control points for smooth cubic B-Spline (click start to close loop, Enter/RMB finishes open)",
            Self::Slot => "Click center 1, center 2, then drag slot half-width",
            Self::Polygon => "Click center, then drag outer radius (adjust sides in Sketch Palette)",
            Self::Fillet => "Click any corner vertex shared by 2 lines to insert a tangent fillet arc",
            Self::Chamfer => "Click any corner vertex shared by 2 lines to bevel by Chamfer Distance",
            Self::Trim => "Click any line, circle, or arc segment to trim at intersections or delete",
            Self::Extend => "Click near either end of a line to extend it to the nearest intersecting curve",
            Self::Split => "Click any line, circle, or arc to split it into two connected segments at the cursor",
            Self::Offset => "Click near a closed loop (or Apply in Palette) to create an offset profile",
            Self::Project => "Click any 3D solid edge, curve, or planar face to project locked reference geometry (U)",
            Self::LinearPattern => "Adjust Cols × Rows & Step in Sketch Palette, then click Apply Linear Pattern (Enter)",
            Self::CircularPattern => "Adjust Count, Angle & Center in Sketch Palette, then click Apply Circular Pattern (Enter)",
            Self::Dimension => "Click a line, circle, arc, or 2 points -> move cursor to position (Auto H/V/Aligned) -> click to place · Drag any dimension to move",
        }
    }
}

/// Snap target inferred under the cursor on the 2D sketch plane.
#[derive(Debug, Clone)]
pub struct SnapMatch {
    pub pos: DVec2,
    pub point_id: Option<Point2Id>,
    pub badge: Option<&'static str>,
    pub hv_guides: Vec<(DVec2, DVec2, bool)>, // (from, to, is_horizontal)
    pub auto_h: bool,
    pub auto_v: bool,
}

/// Extracted closed 2D profile loop together with any nested inner hole loops.
#[derive(Debug, Clone)]
pub struct SketchProfile {
    pub outer: Vec<DVec2>,
    pub holes: Vec<Vec<DVec2>>,
}

/// Complete, serializable 2D parametric sketch snapshot stored inside `FeatureRecipe::Sketch*`
/// so finished sketches remain re-editable in the Feature Tree and auto-solve when `fx`
/// Formula Sheet variables change.
#[derive(Debug, Clone)]
pub struct SketchSnapshot {
    pub sketch: Sketch2D,
    /// Constraint index -> symbolic `fx` Formula Sheet expression (e.g., `0 => "base_w / 10"`).
    pub dim_exprs: BTreeMap<usize, String>,
    /// Line indices created by Project 3D Geometry (`U`).
    pub projected_lines: Vec<usize>,
    /// Circle indices created by Project 3D Geometry (`U`).
    pub projected_circles: Vec<usize>,
}

impl SketchSnapshot {
    /// Evaluates every live `fx` Smart Dimension expression against `formulas`, updates
    /// the underlying `Constraint2D` values, re-solves with Levenberg–Marquardt GCS, and
    /// returns freshly extracted closed 2D profiles (with inner holes).
    pub fn apply_formulas_and_solve(
        &mut self,
        formulas: &FormulaSheetState,
    ) -> Result<Vec<SketchProfile>, String> {
        for (&ci, expr) in &self.dim_exprs {
            if ci >= self.sketch.constraints.len() {
                continue;
            }
            let val = formulas
                .eval_expr(expr)
                .map_err(|e| format!("Sketch fx dim #{ci} ('{expr}'): {e}"))?;
            apply_constraint_numeric_value(&mut self.sketch.constraints[ci], val)?;
        }
        if !self.sketch.constraints.is_empty() || !self.sketch.arcs.is_empty() {
            let cfg = SolverConfig {
                max_iterations: 100,
                residual_tol: 1e-10,
                step_tol: 1e-12,
                initial_lambda: 1e-3,
            };
            let rep = self.sketch.solve(cfg);
            if !rep.converged && rep.max_residual > 1e-3 {
                return Err(format!(
                    "2D Sketch GCS did not converge after fx update (residual {:.2e})",
                    rep.max_residual
                ));
            }
        }
        Ok(extract_sketch_profiles(&self.sketch))
    }

    /// Extracts open polylines from the stored 2D sketch.
    pub fn open_polylines(&self) -> Vec<Vec<DVec2>> {
        extract_open_polylines(&self.sketch)
    }
}

#[derive(Debug, Clone)]
struct SketchUndoEntry {
    sketch: Sketch2D,
    dim_exprs: BTreeMap<usize, String>,
    dim_anchors: BTreeMap<usize, DVec2>,
    projected_lines: HashSet<usize>,
    projected_circles: HashSet<usize>,
}

/// Resolved alignment orientation for a 2-point / line Smart Dimension.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum DimOrient {
    Aligned,
    Horizontal,
    Vertical,
}

/// Interactive 2-step Smart Dimension placement state (click entity -> live rubber-band preview -> click to place).
#[derive(Debug, Clone, PartialEq, Eq)]
pub enum PendingDim {
    /// Clicked 1 Line: move cursor to place Length/ΔX/ΔY, or click a 2nd Line for Angle / Parallel Spacing.
    Line(usize),
    /// Clicked 1 Point: click a 2nd Point (or Circle center) to dimension distance.
    Point(usize),
    /// Clicked 2 Points: move cursor to choose Horizontal (ΔX), Vertical (ΔY), or Aligned Distance, then click to place.
    TwoPoints { a: usize, b: usize },
    /// Clicked 2 Non-Parallel Lines: move cursor to place Angle arc, then click to place.
    TwoLinesAngle { l1: usize, l2: usize },
    /// Clicked 2 Parallel Lines: move cursor to place perpendicular spacing, then click to place.
    TwoLinesParallel { l1: usize, l2: usize },
    /// Clicked 1 Circle: move cursor to position Radius/Diameter leader, then click to place.
    Circle(usize),
    /// Clicked 1 Arc: move cursor to position Arc Radius leader, then click to place.
    Arc(usize),
}

/// Selection state inside the active 2D sketch.
#[derive(Debug, Clone, Default)]
pub struct SketchSelection {
    pub points: Vec<usize>,
    pub lines: Vec<usize>,
    pub circles: Vec<usize>,
    pub arcs: Vec<usize>,
    pub splines: Vec<usize>,
    pub constraint: Option<usize>,
}

impl SketchSelection {
    pub fn clear(&mut self) {
        self.points.clear();
        self.lines.clear();
        self.circles.clear();
        self.arcs.clear();
        self.splines.clear();
        self.constraint = None;
    }

    pub fn is_empty(&self) -> bool {
        self.points.is_empty()
            && self.lines.is_empty()
            && self.circles.is_empty()
            && self.arcs.is_empty()
            && self.splines.is_empty()
            && self.constraint.is_none()
    }

    pub fn entity_count(&self) -> usize {
        self.points.len()
            + self.lines.len()
            + self.circles.len()
            + self.arcs.len()
            + self.splines.len()
            + usize::from(self.constraint.is_some())
    }

    pub fn curve_count(&self) -> usize {
        self.lines.len() + self.circles.len() + self.arcs.len() + self.splines.len()
    }
}

/// 2D sketch clipboard payload for `Ctrl+C` / `Ctrl+V` / `Ctrl+D` copy-paste preserving shared vertices.
#[derive(Debug, Clone, Default)]
struct SketchClipboard {
    points: Vec<DVec2>,
    lines: Vec<(usize, usize, bool)>,
    circles: Vec<(usize, f64, bool)>,
    arcs: Vec<(usize, usize, usize, bool)>,
    splines: Vec<(Vec<usize>, bool, bool)>,
    standalone_points: Vec<usize>,
}

/// Active live drag operation inside `SketchTool::Select` or `SketchTool::Dimension`.
#[derive(Debug, Clone)]
enum SketchDrag {
    Point {
        pid: usize,
        was_fixed: bool,
    },
    Line {
        lid: usize,
        start_cursor: DVec2,
        orig_a: DVec2,
        orig_b: DVec2,
    },
    CircleRim {
        cid: usize,
    },
    MultiSelection {
        start_cursor: DVec2,
        orig_points: Vec<(usize, DVec2)>,
    },
    DimensionAnchor {
        ci: usize,
    },
}

/// Action returned when the user finishes / commits the active 2D sketch into 3D modeling.
#[derive(Debug, Clone)]
pub enum SketchSubmitAction {
    ExtrudeProfiles {
        plane: Axis3,
        profiles: Vec<SketchProfile>,
        depth: f64,
        draft_deg: f64,
        symmetric: bool,
        sketch: SketchSnapshot,
        editing_feature_id: Option<u64>,
    },
    SketchOnFace {
        body_id: u64,
        face_index: usize,
        profiles: Vec<SketchProfile>,
        depth: f64,
        draft_deg: f64,
        boss: bool,
        sketch: SketchSnapshot,
        editing_feature_id: Option<u64>,
    },
    RevolveProfile {
        plane: Axis3,
        profile: Vec<DVec2>,
        axis_origin_2d: DVec2,
        axis_dir_2d: DVec2,
        angle_deg: f64,
        sketch: SketchSnapshot,
        editing_feature_id: Option<u64>,
    },
    CommitCurves {
        plane: Axis3,
        closed_loops: Vec<Vec<DVec2>>,
        open_polylines: Vec<Vec<DVec2>>,
        sketch: SketchSnapshot,
        editing_feature_id: Option<u64>,
    },
}

/// Interactive On-Viewport 2D Parametric Sketcher & Live GCS Solver state.
#[derive(Debug, Clone)]
pub struct SketchModalState {
    pub open: bool,
    pub plane: Axis3,
    pub plane_preset: SketchPlanePreset,
    pub plane_label: String,
    pub target_face: Option<SketchTargetFace>,
    pub saved_cam: Option<Camera>,
    pub request_look_at: bool,
    pub face_boss: bool,
    /// When `Some(fid)`, finishing this sketch updates that existing `ParametricFeature` in place!
    pub editing_feature_id: Option<u64>,

    // Real parametric 2D sketch backed by `kernel_sketch::Sketch2D`
    pub sketch: Sketch2D,
    /// Symbolic `fx` Formula Sheet expression bindings per constraint index (`ci -> expr`).
    pub dim_exprs: BTreeMap<usize, String>,
    /// User-placed 2D anchor positions for dimension callouts (`ci -> DVec2`).
    pub dim_anchors: BTreeMap<usize, DVec2>,
    /// Line indices projected from 3D solid edges/faces (rendered in violet).
    pub projected_lines: HashSet<usize>,
    /// Circle indices projected from 3D geometry (rendered in violet).
    pub projected_circles: HashSet<usize>,
    undo_stack: Vec<SketchUndoEntry>,
    redo_stack: Vec<SketchUndoEntry>,
    pub solve_report: SolveReport,
    pub profiles: Vec<SketchProfile>,
    /// Explicitly picked closed profile indices (empty = all detected profiles active).
    pub selected_profiles: HashSet<usize>,
    pub status_msg: String,

    // Active tool & interactive drawing state
    pub tool: SketchTool,
    pub construction_mode: bool,
    pub project_as_construction: bool,
    pub hover_project_segs: Vec<(DVec2, DVec2)>,
    pub tool_pts: Vec<DVec2>,
    pub tool_pt_ids: Vec<Option<Point2Id>>,
    pub chain_start_pid: Option<Point2Id>,
    pub typed_input: String,
    pub hover_snap: Option<SnapMatch>,
    pub hover_screen: Option<Pos2>,
    pub selection: SketchSelection,
    pub marquee_drag: Option<(Pos2, Pos2)>,
    drag: Option<SketchDrag>,
    clipboard: Option<SketchClipboard>,

    // Inline dimension editor & interactive 2-step placement state
    pub pending_dim: Option<PendingDim>,
    pub editing_constraint: Option<usize>,
    pub editing_dim_text: String,
    pub focus_dim_input: bool,
    pub editing_dim_screen_pos: Option<Pos2>,

    // Tool & 2D Pattern parameters
    pub poly_sides: usize,
    pub fillet_r: f64,
    pub chamfer_dist: f64,
    pub offset_dist: f64,
    pub xform_dx: f64,
    pub xform_dy: f64,
    pub xform_rot_deg: f64,
    pub xform_scale: f64,
    pub import_auto_fit: bool,
    pub import_target_span: f64,
    pub import_scale: f64,
    pub pat_nx: usize,
    pub pat_ny: usize,
    pub pat_dx: f64,
    pub pat_dy: f64,
    pub pat_circ_count: usize,
    pub pat_circ_deg: f64,
    pub pat_circ_cx: f64,
    pub pat_circ_cy: f64,

    // Display & Sketch Palette toggles
    pub show_grid: bool,
    pub grid_snap: bool,
    pub grid_step: f64,
    pub show_profiles: bool,
    pub show_points: bool,
    pub show_dims: bool,
    pub show_constraints: bool,
    pub show_construction: bool,
    pub show_coords: bool,
    pub show_templates: bool,

    // 3D Finish parameters
    pub depth: f64,
    pub draft_deg: f64,
    pub symmetric: bool,
    pub revolve_deg: f64,

    // Quick Parametric GCS template fields
    pub gcs_template: String,
    pub gcs_w: f64,
    pub gcs_h: f64,
    pub gcs_chamfer: f64,
    pub gcs_angle_deg: f64,
    pub gcs_stem_w: f64,
    pub gcs_flange_h: f64,
    pub gcs_leg: f64,
    pub gcs_ok: bool,
    pub gcs_status: String,
}

impl Default for SketchModalState {
    fn default() -> Self {
        let mut s = Self {
            open: false,
            plane: Axis3::world(DVec3::ZERO),
            plane_preset: SketchPlanePreset::WorldXY,
            plane_label: "XY (Top)".into(),
            target_face: None,
            saved_cam: None,
            request_look_at: false,
            face_boss: false,
            editing_feature_id: None,
            sketch: Self::fresh_sketch(),
            dim_exprs: BTreeMap::new(),
            dim_anchors: BTreeMap::new(),
            projected_lines: HashSet::new(),
            projected_circles: HashSet::new(),
            undo_stack: Vec::new(),
            redo_stack: Vec::new(),
            solve_report: SolveReport {
                converged: true,
                iterations: 0,
                max_residual: 0.0,
                free_dofs: 0,
                constraint_equations: 0,
                estimated_dof_remaining: 0,
            },
            profiles: Vec::new(),
            selected_profiles: HashSet::new(),
            status_msg: "Ready — pick a tool (L Line, R Rect, C Circle, B Spline, U Project 3D) and draw on the viewport".into(),
            tool: SketchTool::Line,
            construction_mode: false,
            project_as_construction: false,
            hover_project_segs: Vec::new(),
            tool_pts: Vec::new(),
            tool_pt_ids: Vec::new(),
            chain_start_pid: None,
            typed_input: String::new(),
            hover_snap: None,
            hover_screen: None,
            selection: SketchSelection::default(),
            marquee_drag: None,
            drag: None,
            clipboard: None,
            pending_dim: None,
            editing_constraint: None,
            editing_dim_text: String::new(),
            focus_dim_input: false,
            editing_dim_screen_pos: None,
            poly_sides: 6,
            fillet_r: 0.35,
            chamfer_dist: 0.35,
            offset_dist: 0.40,
            xform_dx: 0.0,
            xform_dy: 0.0,
            xform_rot_deg: 45.0,
            xform_scale: 1.0,
            import_auto_fit: true,
            import_target_span: 6.0,
            import_scale: 1.0,
            pat_nx: 3,
            pat_ny: 1,
            pat_dx: 1.5,
            pat_dy: 1.5,
            pat_circ_count: 6,
            pat_circ_deg: 360.0,
            pat_circ_cx: 0.0,
            pat_circ_cy: 0.0,
            show_grid: true,
            grid_snap: true,
            grid_step: 0.25,
            show_profiles: true,
            show_points: true,
            show_dims: true,
            show_constraints: true,
            show_construction: true,
            show_coords: true,
            show_templates: false,
            depth: 1.8,
            draft_deg: 0.0,
            symmetric: false,
            revolve_deg: 360.0,
            gcs_template: "bracket".into(),
            gcs_w: 4.8,
            gcs_h: 3.4,
            gcs_chamfer: 1.0,
            gcs_angle_deg: 45.0,
            gcs_stem_w: 1.6,
            gcs_flange_h: 1.0,
            gcs_leg: 1.3,
            gcs_ok: true,
            gcs_status: "Ready".into(),
        };
        s.recompute();
        s
    }
}

impl SketchModalState {
    /// Creates an empty `Sketch2D` whose Point #0 is always the fixed origin `(0, 0)`.
    pub fn fresh_sketch() -> Sketch2D {
        let mut sk = Sketch2D::new();
        sk.add_fixed_point(0.0, 0.0);
        sk
    }

    pub fn has_geometry(&self) -> bool {
        !self.sketch.lines.is_empty()
            || !self.sketch.circles.is_empty()
            || !self.sketch.arcs.is_empty()
            || !self.sketch.splines.is_empty()
            || self.sketch.points.len() > 1
    }

    pub fn open_world(&mut self, current_cam: &Camera, cplane: Option<Axis3>) {
        self.saved_cam = Some(current_cam.clone());
        self.editing_feature_id = None;
        self.target_face = None;
        if let Some(cp) = cplane {
            self.plane = cp;
            self.plane_preset = SketchPlanePreset::CPlane;
            self.plane_label = "Active CPlane".into();
        } else {
            self.plane = Axis3::world(DVec3::ZERO);
            self.plane_preset = SketchPlanePreset::WorldXY;
            self.plane_label = "XY (Top)".into();
        }
        self.reset_session();
        self.depth = 1.8;
        self.draft_deg = 0.0;
        self.request_look_at = true;
        self.open = true;
    }

    #[allow(clippy::too_many_arguments)]
    pub fn open_on_face(
        &mut self,
        current_cam: &Camera,
        body_id: u64,
        face_index: usize,
        body_name: String,
        face_origin: DVec3,
        face_normal: DVec3,
        ref_poly: Vec<[f64; 2]>,
    ) {
        self.saved_cam = Some(current_cam.clone());
        self.editing_feature_id = None;
        let n = face_normal.normalize();
        let ref_v = if n.x.abs() < 0.9 { DVec3::X } else { DVec3::Y };
        let u_ax = ref_v.cross(n).normalize();
        let v_ax = n.cross(u_ax).normalize();
        self.plane = Axis3 {
            origin: face_origin,
            x_axis: u_ax,
            y_axis: v_ax,
            z_axis: n,
        };
        self.plane_preset = SketchPlanePreset::Face;
        self.plane_label = format!("Face #{face_index} · {body_name}");
        self.target_face = Some(SketchTargetFace {
            body_id,
            face_index,
            ref_poly,
        });
        self.reset_session();
        self.face_boss = false;
        self.depth = 0.9;
        self.draft_deg = 0.0;
        self.request_look_at = true;
        self.open = true;
    }

    /// Captures a complete, serializable `SketchSnapshot` of the active 2D sketch.
    pub fn to_snapshot(&self) -> SketchSnapshot {
        let mut projected_lines: Vec<usize> = self.projected_lines.iter().copied().collect();
        projected_lines.sort_unstable();
        let mut projected_circles: Vec<usize> = self.projected_circles.iter().copied().collect();
        projected_circles.sort_unstable();
        SketchSnapshot {
            sketch: self.sketch.clone(),
            dim_exprs: self.dim_exprs.clone(),
            projected_lines,
            projected_circles,
        }
    }

    /// Re-opens an existing parametric sketch feature directly in the on-viewport 2D Sketcher
    /// so its geometry, constraints, projected references, and `fx` Smart Dimensions can be edited.
    #[allow(clippy::too_many_arguments)]
    pub fn open_edit_feature(
        &mut self,
        current_cam: &Camera,
        feat_id: u64,
        feat_name: &str,
        plane: Axis3,
        target_face: Option<SketchTargetFace>,
        snap: &SketchSnapshot,
        depth: f64,
        draft_deg: f64,
        symmetric: bool,
        face_boss: bool,
        revolve_deg: f64,
    ) {
        self.saved_cam = Some(current_cam.clone());
        self.editing_feature_id = Some(feat_id);
        self.plane = plane;
        self.plane_preset = if target_face.is_some() {
            SketchPlanePreset::Face
        } else {
            SketchPlanePreset::CPlane
        };
        self.plane_label = format!("Edit: {feat_name}");
        self.target_face = target_face;
        self.reset_session();
        self.sketch = snap.sketch.clone();
        if self.sketch.points.is_empty() {
            self.sketch.add_fixed_point(0.0, 0.0);
        }
        self.dim_exprs = snap.dim_exprs.clone();
        self.projected_lines = snap.projected_lines.iter().copied().collect();
        self.projected_circles = snap.projected_circles.iter().copied().collect();
        self.depth = depth;
        self.draft_deg = draft_deg;
        self.symmetric = symmetric;
        self.face_boss = face_boss;
        self.revolve_deg = revolve_deg;
        self.tool = SketchTool::Select;
        self.recompute();
        self.status_msg = format!(
            "Editing Sketch Feature '{feat_name}' — tweak geometry, constraints or =fx dimensions, then click Update Sketch"
        );
        self.request_look_at = true;
        self.open = true;
    }

    fn reset_session(&mut self) {
        self.sketch = Self::fresh_sketch();
        self.dim_exprs.clear();
        self.dim_anchors.clear();
        self.projected_lines.clear();
        self.projected_circles.clear();
        self.hover_project_segs.clear();
        self.undo_stack.clear();
        self.redo_stack.clear();
        self.tool = SketchTool::Line;
        self.construction_mode = false;
        self.cancel_active_tool();
        self.selection.clear();
        self.selected_profiles.clear();
        self.marquee_drag = None;
        self.drag = None;
        self.editing_constraint = None;
        self.editing_dim_screen_pos = None;
        self.recompute();
    }

    pub fn set_plane_preset(&mut self, preset: SketchPlanePreset, cplane: Option<Axis3>) {
        if self.target_face.is_some() {
            return;
        }
        self.plane_preset = preset;
        match preset {
            SketchPlanePreset::WorldXY => {
                self.plane = Axis3::world(DVec3::ZERO);
                self.plane_label = "XY (Top)".into();
            }
            SketchPlanePreset::WorldXZ => {
                self.plane = Axis3 {
                    origin: DVec3::ZERO,
                    x_axis: DVec3::X,
                    y_axis: DVec3::Z,
                    z_axis: -DVec3::Y,
                };
                self.plane_label = "XZ (Front)".into();
            }
            SketchPlanePreset::WorldYZ => {
                self.plane = Axis3 {
                    origin: DVec3::ZERO,
                    x_axis: DVec3::Y,
                    y_axis: DVec3::Z,
                    z_axis: DVec3::X,
                };
                self.plane_label = "YZ (Right)".into();
            }
            SketchPlanePreset::CPlane => {
                self.plane = cplane.unwrap_or_else(|| Axis3::world(DVec3::ZERO));
                self.plane_label = "Active CPlane".into();
            }
            SketchPlanePreset::Face => {}
        }
        self.request_look_at = true;
    }

    pub fn set_tool(&mut self, tool: SketchTool) {
        self.tool = tool;
        self.cancel_active_tool();
        self.status_msg = tool.hint().into();
    }

    pub fn cancel_active_tool(&mut self) {
        self.tool_pts.clear();
        self.tool_pt_ids.clear();
        self.chain_start_pid = None;
        self.typed_input.clear();
        self.pending_dim = None;
        self.marquee_drag = None;
        self.drag = None;
    }

    pub fn push_undo(&mut self) {
        self.undo_stack.push(SketchUndoEntry {
            sketch: self.sketch.clone(),
            dim_exprs: self.dim_exprs.clone(),
            dim_anchors: self.dim_anchors.clone(),
            projected_lines: self.projected_lines.clone(),
            projected_circles: self.projected_circles.clone(),
        });
        if self.undo_stack.len() > 80 {
            self.undo_stack.remove(0);
        }
        self.redo_stack.clear();
    }

    pub fn undo(&mut self) {
        if let Some(prev) = self.undo_stack.pop() {
            self.redo_stack.push(SketchUndoEntry {
                sketch: self.sketch.clone(),
                dim_exprs: self.dim_exprs.clone(),
                dim_anchors: self.dim_anchors.clone(),
                projected_lines: self.projected_lines.clone(),
                projected_circles: self.projected_circles.clone(),
            });
            self.sketch = prev.sketch;
            self.dim_exprs = prev.dim_exprs;
            self.dim_anchors = prev.dim_anchors;
            self.projected_lines = prev.projected_lines;
            self.projected_circles = prev.projected_circles;
            self.cancel_active_tool();
            self.selection.clear();
            self.recompute();
            self.status_msg = "Undo".into();
        }
    }

    pub fn redo(&mut self) {
        if let Some(next) = self.redo_stack.pop() {
            self.undo_stack.push(SketchUndoEntry {
                sketch: self.sketch.clone(),
                dim_exprs: self.dim_exprs.clone(),
                dim_anchors: self.dim_anchors.clone(),
                projected_lines: self.projected_lines.clone(),
                projected_circles: self.projected_circles.clone(),
            });
            self.sketch = next.sketch;
            self.dim_exprs = next.dim_exprs;
            self.dim_anchors = next.dim_anchors;
            self.projected_lines = next.projected_lines;
            self.projected_circles = next.projected_circles;
            self.cancel_active_tool();
            self.selection.clear();
            self.recompute();
            self.status_msg = "Redo".into();
        }
    }

    pub fn clear_sketch(&mut self) {
        self.push_undo();
        self.sketch = Self::fresh_sketch();
        self.dim_exprs.clear();
        self.dim_anchors.clear();
        self.projected_lines.clear();
        self.projected_circles.clear();
        self.cancel_active_tool();
        self.selection.clear();
        self.editing_constraint = None;
        self.editing_dim_screen_pos = None;
        self.recompute();
        self.status_msg = "Cleared sketch geometry".into();
    }

    /// Maps a 2D sketch point `(x, y)` to 3D world space on `self.plane`.
    #[inline]
    pub fn to_world(&self, p: DVec2) -> DVec3 {
        self.plane.origin + self.plane.x_axis * p.x + self.plane.y_axis * p.y
    }

    /// Orthogonally projects a 3D world coordinate onto `self.plane`, returning local 2D `(x, y)`.
    #[inline]
    pub fn project_world_pt(&self, p: DVec3) -> DVec2 {
        let rel = p - self.plane.origin;
        DVec2::new(rel.dot(self.plane.x_axis), rel.dot(self.plane.y_axis))
    }

    /// Intersects a 3D world ray `(origin, dir)` with `self.plane`, returning local 2D `(x, y)`.
    pub fn ray_to_2d(&self, ray_orig: DVec3, ray_dir: DVec3) -> Option<DVec2> {
        let denom = ray_dir.dot(self.plane.z_axis);
        if denom.abs() < 1e-7 {
            return None;
        }
        let t = (self.plane.origin - ray_orig).dot(self.plane.z_axis) / denom;
        let hit = ray_orig + ray_dir * t;
        let rel = hit - self.plane.origin;
        let p = DVec2::new(rel.dot(self.plane.x_axis), rel.dot(self.plane.y_axis));
        (p.x.is_finite() && p.y.is_finite() && p.length() < 1e4).then_some(p)
    }

    /// Runs the real `kernel-sketch` Levenberg–Marquardt GCS solver and extracts all closed profiles + holes!
    pub fn recompute(&mut self) {
        if !self.sketch.constraints.is_empty() || !self.sketch.arcs.is_empty() {
            let cfg = SolverConfig {
                max_iterations: 80,
                residual_tol: 1e-10,
                step_tol: 1e-12,
                initial_lambda: 1e-3,
            };
            self.solve_report = self.sketch.solve(cfg);
        } else {
            let free = self.count_free_dofs();
            self.solve_report = SolveReport {
                converged: true,
                iterations: 0,
                max_residual: 0.0,
                free_dofs: free,
                constraint_equations: 0,
                estimated_dof_remaining: free as isize,
            };
        }
        self.profiles = extract_sketch_profiles(&self.sketch);
        let n_prof = self.profiles.len();
        self.selected_profiles.retain(|&idx| idx < n_prof);
    }

    /// Returns the closed profiles to commit to 3D: explicitly picked regions if any, else all profiles.
    pub fn active_profiles(&self) -> Vec<SketchProfile> {
        if self.selected_profiles.is_empty() {
            return self.profiles.clone();
        }
        let mut idxs: Vec<usize> = self
            .selected_profiles
            .iter()
            .copied()
            .filter(|&i| i < self.profiles.len())
            .collect();
        idxs.sort_unstable();
        idxs.into_iter().map(|i| self.profiles[i].clone()).collect()
    }

    fn count_free_dofs(&self) -> usize {
        let p_dofs = self.sketch.points.iter().filter(|p| !p.fixed).count() * 2;
        let c_dofs = self.sketch.circles.iter().filter(|c| !c.radius_fixed).count();
        p_dofs + c_dofs
    }

    pub fn dof_badge(&self) -> (String, Color32) {
        if !self.has_geometry() {
            return ("No geometry yet".into(), GOLD);
        }
        if !self.solve_report.converged {
            return ("Constraints conflict".into(), RED);
        }
        match self.solve_report.estimated_dof_remaining {
            d if d <= 0 => ("Fully constrained (0 DOF)".into(), GREEN),
            1 => ("1 DOF remaining".into(), ACCENT),
            d => (format!("{d} DOF remaining"), ACCENT),
        }
    }

    /// Finds or adds a sketch point at `pos` (reusing `snap_pid` or any existing point within `1e-4`).
    fn get_or_add_point(&mut self, pos: DVec2, snap_pid: Option<Point2Id>) -> Point2Id {
        if let Some(pid) = snap_pid
            && pid.0 < self.sketch.points.len()
        {
            return pid;
        }
        for (i, pt) in self.sketch.points.iter().enumerate() {
            if (pt.pos - pos).length() < 1e-4 {
                return Point2Id(i);
            }
        }
        self.sketch.add_point(pos.x, pos.y)
    }

    /// Loads a closed 2D polygon into the live `Sketch2D` with optional automatic H/V constraints.
    pub fn load_polygon_into_sketch(&mut self, poly: &[DVec2], auto_hv: bool) {
        if poly.len() < 3 {
            return;
        }
        self.push_undo();
        self.sketch = Self::fresh_sketch();
        let mut pids = Vec::with_capacity(poly.len());
        for &p in poly {
            pids.push(self.sketch.add_point(p.x, p.y));
        }
        for i in 0..pids.len() {
            let a = pids[i];
            let b = pids[(i + 1) % pids.len()];
            let lid = self.sketch.add_line(a, b);
            if auto_hv {
                let d = self.sketch.points[b.0].pos - self.sketch.points[a.0].pos;
                if d.y.abs() < 1e-4 && d.x.abs() > 1e-4 {
                    self.sketch.constrain(Constraint2D::Horizontal { line: lid });
                } else if d.x.abs() < 1e-4 && d.y.abs() > 1e-4 {
                    self.sketch.constrain(Constraint2D::Vertical { line: lid });
                }
            }
        }
        self.cancel_active_tool();
        self.selection.clear();
        self.recompute();
    }

    /// Runs the real `kernel-sketch` parametric GCS template and loads the solved profile into the live sketch!
    pub fn solve_gcs_live(&mut self) {
        let req = format!(
            r#"{{"template":"{}","w":{},"h":{},"chamfer":{},"angle_deg":{},"stem_w":{},"flange_h":{},"leg":{}}}"#,
            self.gcs_template,
            self.gcs_w,
            self.gcs_h,
            self.gcs_chamfer,
            self.gcs_angle_deg,
            self.gcs_stem_w,
            self.gcs_flange_h,
            self.gcs_leg
        );
        match solve_gcs_preview(&req) {
            Ok(json) => {
                if let Some(pts) = parse_points_2d(&json) {
                    self.load_polygon_into_sketch(&pts, true);
                }
                self.gcs_ok = true;
                self.gcs_status = "Converged < 1e-12".into();
                self.status_msg = format!("Loaded parametric GCS template '{}'", self.gcs_template);
            }
            Err(e) => {
                self.gcs_ok = false;
                self.gcs_status = e;
            }
        }
    }

    pub fn load_preset_shape(&mut self, kind: &str) {
        let mut max_ext = 2.2_f64;
        if let Some(tf) = &self.target_face {
            max_ext = 0.6;
            for [x, y] in &tf.ref_poly {
                max_ext = max_ext.max(x.abs()).max(y.abs());
            }
            max_ext *= 0.55;
        }
        let r = (max_ext * 100.0).round() / 100.0;
        match kind {
            "rect" => {
                let pts = vec![
                    DVec2::new(-r, -r * 0.7),
                    DVec2::new(r, -r * 0.7),
                    DVec2::new(r, r * 0.7),
                    DVec2::new(-r, r * 0.7),
                ];
                self.load_polygon_into_sketch(&pts, true);
            }
            "l_shape" => {
                let pts = vec![
                    DVec2::new(-r, -r * 0.8),
                    DVec2::new(r, -r * 0.8),
                    DVec2::new(r, 0.0),
                    DVec2::new(0.0, 0.0),
                    DVec2::new(0.0, r),
                    DVec2::new(-r, r),
                ];
                self.load_polygon_into_sketch(&pts, true);
            }
            "hex" => {
                let pts: Vec<DVec2> = (0..6)
                    .map(|k| {
                        let a = TAU * (k as f64) / 6.0;
                        DVec2::new(r * a.cos(), r * a.sin())
                    })
                    .collect();
                self.load_polygon_into_sketch(&pts, false);
            }
            "plate_hole" => {
                self.push_undo();
                self.sketch = Self::fresh_sketch();
                let w = r;
                let h = r * 0.75;
                let p0 = self.sketch.add_point(-w, -h);
                let p1 = self.sketch.add_point(w, -h);
                let p2 = self.sketch.add_point(w, h);
                let p3 = self.sketch.add_point(-w, h);
                let l0 = self.sketch.add_line(p0, p1);
                let l1 = self.sketch.add_line(p1, p2);
                let l2 = self.sketch.add_line(p2, p3);
                let l3 = self.sketch.add_line(p3, p0);
                self.sketch.constrain(Constraint2D::Horizontal { line: l0 });
                self.sketch.constrain(Constraint2D::Vertical { line: l1 });
                self.sketch.constrain(Constraint2D::Horizontal { line: l2 });
                self.sketch.constrain(Constraint2D::Vertical { line: l3 });
                let c = self.sketch.add_circle(Point2Id(0), r * 0.36);
                self.sketch.constrain(Constraint2D::Radius {
                    circle: c,
                    radius: r * 0.36,
                });
                self.recompute();
            }
            "ellipse" => {
                let ell = kernel_sketch::EllipseArc2D::full(DVec2::ZERO, r * 1.15, r * 0.65, 0.25);
                let pts = ell.sample_closed_polygon(24);
                self.load_polygon_into_sketch(&pts, false);
            }
            "arc_slot" => {
                let pts = kernel_sketch::create_arc_slot_2d(
                    DVec2::ZERO,
                    r * 0.9,
                    -0.3,
                    std::f64::consts::FRAC_PI_2 + 0.3,
                    r * 0.42,
                    16,
                );
                self.load_polygon_into_sketch(&pts, false);
            }
            "filleted_rect" => {
                let rect = vec![
                    DVec2::new(-r, -r * 0.68),
                    DVec2::new(r, -r * 0.68),
                    DVec2::new(r, r * 0.68),
                    DVec2::new(-r, r * 0.68),
                ];
                if let Some(pts) = kernel_sketch::offset_polygon_filleted_2d(&rect, 0.0, r * 0.25, 6) {
                    self.load_polygon_into_sketch(&pts, false);
                }
            }
            _ => {}
        }
        self.status_msg = format!("Loaded preset '{kind}' into live editable sketch");
    }

    // ===================== Snapping & Hit-Testing =====================

    /// Snaps raw 2D cursor coordinate `raw` to origin, existing points, face reference vertices,
    /// line midpoints, H/V alignment guides, and grid (bypassed while holding `Alt`).
    pub fn snap_cursor(
        &self,
        raw: DVec2,
        screen_pos: Pos2,
        vp: &Mat4,
        rect: Rect,
        bypass_snap: bool,
    ) -> SnapMatch {
        let mut out = SnapMatch {
            pos: raw,
            point_id: None,
            badge: None,
            hv_guides: Vec::new(),
            auto_h: false,
            auto_v: false,
        };
        if bypass_snap {
            return out;
        }

        // 1. Existing sketch points (Origin #0 gets slight priority)
        let mut best_pt: Option<(f32, usize, DVec2)> = None;
        for (i, pt) in self.sketch.points.iter().enumerate() {
            if let Some((sp, _)) = project_to_screen(self.to_world(pt.pos), vp, rect) {
                let d = sp.distance(screen_pos);
                let reach = if i == 0 { 13.0 } else { 11.0 };
                let score = if i == 0 { d - 2.0 } else { d };
                if d <= reach && best_pt.is_none_or(|b| score < b.0) {
                    best_pt = Some((score, i, pt.pos));
                }
            }
        }
        if let Some((_, pid, pos)) = best_pt {
            out.pos = pos;
            out.point_id = Some(Point2Id(pid));
            out.badge = Some(if pid == 0 { "Origin" } else { "Coincident" });
            if let Some(&anchor) = self.tool_pts.last() {
                if (pos.y - anchor.y).abs() < 1e-4 && (pos.x - anchor.x).abs() > 1e-3 {
                    out.auto_h = true;
                } else if (pos.x - anchor.x).abs() < 1e-4 && (pos.y - anchor.y).abs() > 1e-3 {
                    out.auto_v = true;
                }
            }
            return out;
        }

        // 2. Projected reference face vertices & midpoints when sketching on a B-Rep face
        if let Some(tf) = &self.target_face {
            for (i, &[rx, ry]) in tf.ref_poly.iter().enumerate() {
                let p = DVec2::new(rx, ry);
                if let Some((sp, _)) = project_to_screen(self.to_world(p), vp, rect)
                    && sp.distance(screen_pos) <= 10.0
                {
                    out.pos = p;
                    out.badge = Some("Face Pt");
                    return out;
                }
                let next = tf.ref_poly[(i + 1) % tf.ref_poly.len()];
                let mid = DVec2::new(0.5 * (rx + next[0]), 0.5 * (ry + next[1]));
                if let Some((sp, _)) = project_to_screen(self.to_world(mid), vp, rect)
                    && sp.distance(screen_pos) <= 9.0
                {
                    out.pos = mid;
                    out.badge = Some("Face Mid");
                    return out;
                }
            }
        }

        // 3. Existing sketch line midpoints
        for line in &self.sketch.lines {
            if line.construction && !self.show_construction {
                continue;
            }
            let a = self.sketch.points[line.start.0].pos;
            let b = self.sketch.points[line.end.0].pos;
            let mid = (a + b) * 0.5;
            if let Some((sp, _)) = project_to_screen(self.to_world(mid), vp, rect)
                && sp.distance(screen_pos) <= 10.0
            {
                out.pos = mid;
                out.badge = Some("Midpoint");
                return out;
            }
        }

        // 4. Horizontal & Vertical inference alignment to previous tool point & existing sketch points
        let mut p = raw;
        let px_per_unit = self.estimate_px_per_unit(vp, rect);
        let hv_tol = (8.5 / px_per_unit.max(10.0)) as f64;

        let mut candidates_h: Vec<DVec2> = self.sketch.points.iter().map(|pt| pt.pos).collect();
        if let Some(&anchor) = self.tool_pts.last() {
            candidates_h.insert(0, anchor);
        }
        let mut best_h: Option<(f64, DVec2, bool)> = None;
        let mut best_v: Option<(f64, DVec2, bool)> = None;
        for (idx, &cp) in candidates_h.iter().enumerate() {
            let is_anchor = idx == 0 && !self.tool_pts.is_empty();
            let dy = (p.y - cp.y).abs();
            let dx = (p.x - cp.x).abs();
            if dy < hv_tol && dx > hv_tol * 0.5 && best_h.is_none_or(|b| dy < b.0) {
                best_h = Some((dy, cp, is_anchor));
            }
            if dx < hv_tol && dy > hv_tol * 0.5 && best_v.is_none_or(|b| dx < b.0) {
                best_v = Some((dx, cp, is_anchor));
            }
        }

        if let Some((_, cp, is_anchor)) = best_h {
            p.y = cp.y;
            out.hv_guides.push((cp, p, true));
            if is_anchor {
                out.auto_h = true;
            }
            out.badge = Some("H");
        }
        if let Some((_, cp, is_anchor)) = best_v {
            p.x = cp.x;
            out.hv_guides.push((cp, p, false));
            if is_anchor {
                out.auto_v = true;
            }
            out.badge = Some(if best_h.is_some() { "H+V" } else { "V" });
        }

        // 5. Sketch Grid Snap (for whichever axis wasn't already snapped by H/V inference)
        if self.show_grid && self.grid_snap && self.grid_step > 1e-4 {
            let s = self.grid_step;
            if best_v.is_none() {
                p.x = (p.x / s).round() * s;
            }
            if best_h.is_none() {
                p.y = (p.y / s).round() * s;
            }
        }

        out.pos = p;
        out
    }

    fn estimate_px_per_unit(&self, vp: &Mat4, rect: Rect) -> f32 {
        let p0 = project_to_screen(self.to_world(DVec2::ZERO), vp, rect);
        let px = project_to_screen(self.to_world(DVec2::new(1.0, 0.0)), vp, rect);
        if let (Some((a, _)), Some((b, _))) = (p0, px) {
            a.distance(b).max(1.0)
        } else {
            40.0
        }
    }

    fn hit_point(&self, screen_pos: Pos2, vp: &Mat4, rect: Rect) -> Option<usize> {
        let mut best: Option<(f32, usize)> = None;
        for (i, pt) in self.sketch.points.iter().enumerate() {
            if let Some((sp, _)) = project_to_screen(self.to_world(pt.pos), vp, rect) {
                let d = sp.distance(screen_pos);
                if d <= 11.0 && best.is_none_or(|b| d < b.0) {
                    best = Some((d, i));
                }
            }
        }
        best.map(|(_, i)| i)
    }

    fn hit_line(&self, screen_pos: Pos2, vp: &Mat4, rect: Rect) -> Option<usize> {
        let mut best: Option<(f32, usize)> = None;
        for (i, line) in self.sketch.lines.iter().enumerate() {
            if line.construction && !self.show_construction {
                continue;
            }
            let (Some((pa, _)), Some((pb, _))) = (
                project_to_screen(self.to_world(self.sketch.points[line.start.0].pos), vp, rect),
                project_to_screen(self.to_world(self.sketch.points[line.end.0].pos), vp, rect),
            ) else {
                continue;
            };
            let d = dist_point_to_seg_2d(screen_pos, pa, pb);
            if d <= 9.0 && best.is_none_or(|b| d < b.0) {
                best = Some((d, i));
            }
        }
        best.map(|(_, i)| i)
    }

    fn hit_circle(&self, screen_pos: Pos2, vp: &Mat4, rect: Rect) -> Option<usize> {
        let mut best: Option<(f32, usize)> = None;
        for (i, c) in self.sketch.circles.iter().enumerate() {
            if c.construction && !self.show_construction {
                continue;
            }
            let cen = self.sketch.points[c.center.0].pos;
            let mut min_d = f32::INFINITY;
            let segs = 32;
            let mut prev = project_to_screen(self.to_world(cen + DVec2::new(c.radius, 0.0)), vp, rect);
            for k in 1..=segs {
                let ang = TAU * (k as f64) / (segs as f64);
                let cur = project_to_screen(
                    self.to_world(cen + DVec2::new(c.radius * ang.cos(), c.radius * ang.sin())),
                    vp,
                    rect,
                );
                if let (Some((a, _)), Some((b, _))) = (prev, cur) {
                    min_d = min_d.min(dist_point_to_seg_2d(screen_pos, a, b));
                }
                prev = cur;
            }
            if min_d <= 9.0 && best.is_none_or(|b| min_d < b.0) {
                best = Some((min_d, i));
            }
        }
        best.map(|(_, i)| i)
    }

    fn hit_arc(&self, screen_pos: Pos2, vp: &Mat4, rect: Rect) -> Option<usize> {
        let mut best: Option<(f32, usize)> = None;
        for (i, arc) in self.sketch.arcs.iter().enumerate() {
            let pts = sample_arc_2d(&self.sketch, arc, 20);
            let mut min_d = f32::INFINITY;
            for w in pts.windows(2) {
                if let (Some((a, _)), Some((b, _))) = (
                    project_to_screen(self.to_world(w[0]), vp, rect),
                    project_to_screen(self.to_world(w[1]), vp, rect),
                ) {
                    min_d = min_d.min(dist_point_to_seg_2d(screen_pos, a, b));
                }
            }
            if min_d <= 9.0 && best.is_none_or(|b| min_d < b.0) {
                best = Some((min_d, i));
            }
        }
        best.map(|(_, i)| i)
    }

    fn hit_spline(&self, screen_pos: Pos2, vp: &Mat4, rect: Rect) -> Option<usize> {
        let mut best: Option<(f32, usize)> = None;
        for (i, sp) in self.sketch.splines.iter().enumerate() {
            if sp.construction && !self.show_construction {
                continue;
            }
            let pts = self.sketch.sample_spline_2d(Spline2Id(i), 28);
            if pts.len() < 2 {
                continue;
            }
            let mut min_d = f32::INFINITY;
            let segs = if sp.closed { pts.len() } else { pts.len() - 1 };
            for k in 0..segs {
                let a2 = pts[k];
                let b2 = pts[(k + 1) % pts.len()];
                if let (Some((a, _)), Some((b, _))) = (
                    project_to_screen(self.to_world(a2), vp, rect),
                    project_to_screen(self.to_world(b2), vp, rect),
                ) {
                    min_d = min_d.min(dist_point_to_seg_2d(screen_pos, a, b));
                }
            }
            if min_d <= 9.0 && best.is_none_or(|b| min_d < b.0) {
                best = Some((min_d, i));
            }
        }
        best.map(|(_, i)| i)
    }

    fn hit_constraint_glyph(&self, screen_pos: Pos2, vp: &Mat4, rect: Rect) -> Option<usize> {
        if !self.show_constraints {
            return None;
        }
        for (ci, con) in self.sketch.constraints.iter().enumerate() {
            if let Some((_, p2)) = constraint_glyph(&self.sketch, con)
                && let Some((sp, _)) = project_to_screen(self.to_world(p2), vp, rect)
            {
                let r = Rect::from_center_size(sp + Vec2::new(0.0, -12.0), Vec2::new(20.0, 17.0));
                if r.contains(screen_pos) {
                    return Some(ci);
                }
            }
        }
        None
    }

    /// Hit-tests which closed profile region contains `p2` (smallest enclosing region wins).
    pub fn hit_profile_region(&self, p2: DVec2) -> Option<usize> {
        let mut best: Option<(f64, usize)> = None;
        for (i, prof) in self.profiles.iter().enumerate() {
            if !kernel_brep::point_in_polygon_2d(p2, &prof.outer) {
                continue;
            }
            let in_hole = prof
                .holes
                .iter()
                .any(|h| kernel_brep::point_in_polygon_2d(p2, h));
            if in_hole {
                continue;
            }
            let area = signed_area_2d(&prof.outer).abs();
            if best.is_none_or(|b| area < b.0) {
                best = Some((area, i));
            }
        }
        best.map(|(_, i)| i)
    }

    /// Collects all unique free (`pid > 0 && !fixed`) point indices owned by the current selection.
    fn selection_free_points(&self) -> Vec<usize> {
        let mut set = HashSet::new();
        for &pid in &self.selection.points {
            if pid > 0 && pid < self.sketch.points.len() && !self.sketch.points[pid].fixed {
                set.insert(pid);
            }
        }
        for &li in &self.selection.lines {
            if let Some(l) = self.sketch.lines.get(li) {
                for pid in [l.start.0, l.end.0] {
                    if pid > 0 && pid < self.sketch.points.len() && !self.sketch.points[pid].fixed {
                        set.insert(pid);
                    }
                }
            }
        }
        for &ci in &self.selection.circles {
            if let Some(c) = self.sketch.circles.get(ci) {
                let pid = c.center.0;
                if pid > 0 && pid < self.sketch.points.len() && !self.sketch.points[pid].fixed {
                    set.insert(pid);
                }
            }
        }
        for &ai in &self.selection.arcs {
            if let Some(a) = self.sketch.arcs.get(ai) {
                for pid in [a.center.0, a.start.0, a.end.0] {
                    if pid > 0 && pid < self.sketch.points.len() && !self.sketch.points[pid].fixed {
                        set.insert(pid);
                    }
                }
            }
        }
        for &si in &self.selection.splines {
            if let Some(sp) = self.sketch.splines.get(si) {
                for &pid in &sp.control_points {
                    if pid.0 > 0
                        && pid.0 < self.sketch.points.len()
                        && !self.sketch.points[pid.0].fixed
                    {
                        set.insert(pid.0);
                    }
                }
            }
        }
        let mut out: Vec<usize> = set.into_iter().collect();
        out.sort_unstable();
        out
    }

    /// Returns true when the current selection contains multiple entities (or an arc/spline) and
    /// `screen_pos` hits one of the currently selected entities so dragging moves the whole group.
    fn is_hit_in_multi_selection(&self, screen_pos: Pos2, vp: &Mat4, rect: Rect) -> bool {
        let multi = self.selection.entity_count() >= 2
            || !self.selection.arcs.is_empty()
            || !self.selection.splines.is_empty();
        if !multi {
            return false;
        }
        if let Some(pid) = self.hit_point(screen_pos, vp, rect)
            && self.selection.points.contains(&pid)
        {
            return true;
        }
        if let Some(lid) = self.hit_line(screen_pos, vp, rect)
            && self.selection.lines.contains(&lid)
        {
            return true;
        }
        if let Some(cid) = self.hit_circle(screen_pos, vp, rect)
            && self.selection.circles.contains(&cid)
        {
            return true;
        }
        if let Some(aid) = self.hit_arc(screen_pos, vp, rect)
            && self.selection.arcs.contains(&aid)
        {
            return true;
        }
        if let Some(sid) = self.hit_spline(screen_pos, vp, rect)
            && self.selection.splines.contains(&sid)
        {
            return true;
        }
        false
    }

    fn resolved_dim_anchor(&self, ci: usize) -> Option<DVec2> {
        let con = self.sketch.constraints.get(ci)?;
        self.dim_anchors
            .get(&ci)
            .copied()
            .or_else(|| constraint_dim_anchor(&self.sketch, con))
    }

    fn hit_dimension_callout(&self, screen_pos: Pos2, vp: &Mat4, rect: Rect) -> Option<usize> {
        if !self.show_dims {
            return None;
        }
        let mut best: Option<(f32, usize)> = None;
        for ci in 0..self.sketch.constraints.len() {
            if let Some(pos_2d) = self.resolved_dim_anchor(ci)
                && let Some((sp, _)) = project_to_screen(self.to_world(pos_2d), vp, rect)
            {
                let d = (screen_pos - sp).length();
                if d <= 26.0 && best.is_none_or(|b| d < b.0) {
                    best = Some((d, ci));
                }
            }
        }
        best.map(|(_, ci)| ci)
    }

    // ===================== Tool Geometry Creation & Editing =====================

    fn commit_line_segment(&mut self, from: DVec2, from_id: Option<Point2Id>, to: DVec2, to_id: Option<Point2Id>, auto_h: bool, auto_v: bool) {
        if (to - from).length() < 1e-4 {
            return;
        }
        self.push_undo();
        let pa = self.get_or_add_point(from, from_id);
        let pb = self.get_or_add_point(to, to_id);
        if pa == pb {
            return;
        }
        let lid = if self.construction_mode {
            self.sketch.add_construction_line(pa, pb)
        } else {
            self.sketch.add_line(pa, pb)
        };
        if auto_h {
            self.sketch.constrain(Constraint2D::Horizontal { line: lid });
        } else if auto_v {
            self.sketch.constrain(Constraint2D::Vertical { line: lid });
        }
        self.recompute();

        // Check if we closed back onto the chain start!
        if self.chain_start_pid == Some(pb) {
            self.cancel_active_tool();
            self.status_msg = format!(
                "Closed profile loop ({} active profile(s))",
                self.profiles.len()
            );
        } else {
            self.tool_pts = vec![self.sketch.points[pb.0].pos];
            self.tool_pt_ids = vec![Some(pb)];
            if self.chain_start_pid.is_none() {
                self.chain_start_pid = Some(pa);
            }
            self.typed_input.clear();
        }
    }

    fn commit_rectangle(&mut self, p0: DVec2, p1: DVec2, centered: bool) {
        let (min_x, max_x, min_y, max_y) = if centered {
            let hx = (p1.x - p0.x).abs();
            let hy = (p1.y - p0.y).abs();
            (p0.x - hx, p0.x + hx, p0.y - hy, p0.y + hy)
        } else {
            (p0.x.min(p1.x), p0.x.max(p1.x), p0.y.min(p1.y), p0.y.max(p1.y))
        };
        if max_x - min_x < 1e-3 || max_y - min_y < 1e-3 {
            return;
        }
        self.push_undo();
        let a = self.get_or_add_point(DVec2::new(min_x, min_y), None);
        let b = self.get_or_add_point(DVec2::new(max_x, min_y), None);
        let c = self.get_or_add_point(DVec2::new(max_x, max_y), None);
        let d = self.get_or_add_point(DVec2::new(min_x, max_y), None);
        let add = |sk: &mut Sketch2D, u, v, constr: bool| {
            if constr {
                sk.add_construction_line(u, v)
            } else {
                sk.add_line(u, v)
            }
        };
        let l0 = add(&mut self.sketch, a, b, self.construction_mode);
        let l1 = add(&mut self.sketch, b, c, self.construction_mode);
        let l2 = add(&mut self.sketch, c, d, self.construction_mode);
        let l3 = add(&mut self.sketch, d, a, self.construction_mode);
        self.sketch.constrain(Constraint2D::Horizontal { line: l0 });
        self.sketch.constrain(Constraint2D::Vertical { line: l1 });
        self.sketch.constrain(Constraint2D::Horizontal { line: l2 });
        self.sketch.constrain(Constraint2D::Vertical { line: l3 });
        self.cancel_active_tool();
        self.recompute();
        self.status_msg = format!(
            "Created Rectangle {:.2} × {:.2}",
            max_x - min_x,
            max_y - min_y
        );
    }

    fn commit_circle(&mut self, center: DVec2, center_id: Option<Point2Id>, radius: f64) {
        if radius < 1e-3 {
            return;
        }
        self.push_undo();
        let cid_pt = self.get_or_add_point(center, center_id);
        let cid = self.sketch.add_circle(cid_pt, radius);
        if self.construction_mode {
            self.sketch.circles[cid.0].construction = true;
        }
        self.cancel_active_tool();
        self.recompute();
        self.status_msg = format!("Created Circle R={radius:.2} (Ø={:.2})", radius * 2.0);
    }

    fn commit_arc_3pt(
        &mut self,
        p0: DVec2,
        id0: Option<Point2Id>,
        p1: DVec2,
        id1: Option<Point2Id>,
        through: DVec2,
    ) {
        let Some((center, _r, ccw)) = circle_through_3_points(p0, through, p1) else {
            self.status_msg = "3 points are collinear — pick a non-collinear bulge point".into();
            return;
        };
        self.push_undo();
        let ps = self.get_or_add_point(p0, id0);
        let pe = self.get_or_add_point(p1, id1);
        let pc = self.sketch.add_point(center.x, center.y);
        self.sketch.add_arc(pc, ps, pe, ccw);
        self.cancel_active_tool();
        self.recompute();
        self.status_msg = "Created 3-Point Circular Arc".into();
    }

    fn commit_slot(&mut self, c1: DVec2, c2: DVec2, half_w: f64) {
        let dir = c2 - c1;
        let len = dir.length();
        let r = half_w.max(0.05);
        if len < 1e-3 {
            return;
        }
        let u = dir / len;
        let n = DVec2::new(-u.y, u.x);
        self.push_undo();
        let pc1 = self.get_or_add_point(c1, None);
        let pc2 = self.get_or_add_point(c2, None);
        let a = self.sketch.add_point(c1.x + n.x * r, c1.y + n.y * r);
        let b = self.sketch.add_point(c2.x + n.x * r, c2.y + n.y * r);
        let c = self.sketch.add_point(c2.x - n.x * r, c2.y - n.y * r);
        let d = self.sketch.add_point(c1.x - n.x * r, c1.y - n.y * r);
        self.sketch.add_line(a, b);
        self.sketch.add_arc(pc2, b, c, false);
        self.sketch.add_line(c, d);
        self.sketch.add_arc(pc1, d, a, false);
        self.cancel_active_tool();
        self.recompute();
        self.status_msg = format!("Created Stadium Slot (L={len:.2}, W={:.2})", r * 2.0);
    }

    fn commit_polygon(&mut self, center: DVec2, rim: DVec2) {
        let r = (rim - center).length();
        if r < 1e-3 {
            return;
        }
        let base_ang = (rim.y - center.y).atan2(rim.x - center.x);
        let n = self.poly_sides.clamp(3, 12);
        self.push_undo();
        let mut pids = Vec::with_capacity(n);
        for k in 0..n {
            let a = base_ang + TAU * (k as f64) / (n as f64);
            let p = center + DVec2::new(r * a.cos(), r * a.sin());
            pids.push(self.sketch.add_point(p.x, p.y));
        }
        for k in 0..n {
            let a = pids[k];
            let b = pids[(k + 1) % n];
            if self.construction_mode {
                self.sketch.add_construction_line(a, b);
            } else {
                self.sketch.add_line(a, b);
            }
        }
        self.cancel_active_tool();
        self.recompute();
        self.status_msg = format!("Created {n}-sided Polygon (R={r:.2})");
    }

    /// Commits the accumulated `tool_pts` control points into a smooth 2D cubic B-Spline (`Spline2`).
    pub fn commit_spline(&mut self, closed: bool) -> Option<usize> {
        if self.tool_pts.len() < 2 {
            self.cancel_active_tool();
            return None;
        }
        if self.tool_pts.len() == 2 {
            let p0 = self.tool_pts[0];
            let p1 = self.tool_pts[1];
            let id0 = self.tool_pt_ids.first().copied().flatten();
            let id1 = self.tool_pt_ids.get(1).copied().flatten();
            self.commit_line_segment(p0, id0, p1, id1, false, false);
            self.cancel_active_tool();
            return None;
        }
        self.push_undo();
        let pts = self.tool_pts.clone();
        let ids = self.tool_pt_ids.clone();
        let mut ctrl = Vec::with_capacity(pts.len());
        for (idx, p) in pts.into_iter().enumerate() {
            let hint = ids.get(idx).copied().flatten();
            let pid = self.get_or_add_point(p, hint);
            if ctrl.last().copied() != Some(pid) {
                ctrl.push(pid);
            }
        }
        if closed && ctrl.len() >= 3 && ctrl.first() == ctrl.last() {
            ctrl.pop();
        }
        if ctrl.len() < 3 {
            self.undo_stack.pop();
            self.cancel_active_tool();
            return None;
        }
        let sid = self.sketch.add_spline(ctrl, closed);
        self.sketch.splines[sid.0].construction = self.construction_mode;
        self.cancel_active_tool();
        self.recompute();
        self.status_msg = format!(
            "Created {} 2D cubic B-Spline ({} control points)",
            if closed { "closed" } else { "open" },
            self.sketch.splines[sid.0].control_points.len()
        );
        Some(sid.0)
    }

    /// Corner chamfer at a sketch vertex shared by 2 lines: trims both legs back by `dist` and inserts a bevel line.
    pub fn apply_corner_chamfer(&mut self, pid: usize, dist: f64) -> bool {
        if pid == 0 || pid >= self.sketch.points.len() || dist <= 1e-4 {
            return false;
        }
        let incident: Vec<usize> = self
            .sketch
            .lines
            .iter()
            .enumerate()
            .filter(|(_, l)| !l.construction && (l.start.0 == pid || l.end.0 == pid))
            .map(|(i, _)| i)
            .collect();
        if incident.len() != 2 {
            self.status_msg = "Chamfer requires clicking a corner vertex shared by 2 lines".into();
            return false;
        }
        let l1 = self.sketch.lines[incident[0]];
        let l2 = self.sketch.lines[incident[1]];
        let other1 = if l1.start.0 == pid { l1.end } else { l1.start };
        let other2 = if l2.start.0 == pid { l2.end } else { l2.start };
        let pv = self.sketch.points[pid].pos;
        let p1 = self.sketch.points[other1.0].pos;
        let p2 = self.sketch.points[other2.0].pos;
        let d1 = p1 - pv;
        let d2 = p2 - pv;
        let len1 = d1.length();
        let len2 = d2.length();
        if len1 < 1e-4 || len2 < 1e-4 {
            return false;
        }
        if dist >= len1 * 0.95 || dist >= len2 * 0.95 {
            self.status_msg = format!("Chamfer {dist:.2} too large for corner legs");
            return false;
        }
        let t1 = pv + (d1 / len1) * dist;
        let t2 = pv + (d2 / len2) * dist;

        self.push_undo();
        let pt1 = self.sketch.add_point(t1.x, t1.y);
        let pt2 = self.sketch.add_point(t2.x, t2.y);
        if self.sketch.lines[incident[0]].start.0 == pid {
            self.sketch.lines[incident[0]].start = pt1;
        } else {
            self.sketch.lines[incident[0]].end = pt1;
        }
        if self.sketch.lines[incident[1]].start.0 == pid {
            self.sketch.lines[incident[1]].start = pt2;
        } else {
            self.sketch.lines[incident[1]].end = pt2;
        }
        self.sketch.add_line(pt1, pt2);
        self.sketch.constraints.retain(|c| !constraint_uses_point(c, Point2Id(pid)));
        self.recompute();
        self.status_msg = format!("Chamfered corner ({dist:.2} × {dist:.2})");
        true
    }

    /// Computes the nearest ray-extension target for line `lid` from whichever endpoint is closer to `click_2d`.
    /// Returns `(extend_start, endpoint_pos, target_hit_pos)`.
    fn compute_extend_target(&self, lid: usize, click_2d: DVec2) -> Option<(bool, DVec2, DVec2)> {
        let l = *self.sketch.lines.get(lid)?;
        let pa = self.sketch.points[l.start.0].pos;
        let pb = self.sketch.points[l.end.0].pos;
        let extend_start = (click_2d - pa).length_squared() < (click_2d - pb).length_squared();
        let (orig, other) = if extend_start { (pa, pb) } else { (pb, pa) };
        let diff = orig - other;
        let len = diff.length();
        if len < 1e-7 {
            return None;
        }
        let dir = diff / len;
        let mut best_t: Option<f64> = None;

        // 1. Intersect ray `(orig, dir)` against all OTHER lines
        for (oi, ol) in self.sketch.lines.iter().enumerate() {
            if oi == lid {
                continue;
            }
            let c = self.sketch.points[ol.start.0].pos;
            let d = self.sketch.points[ol.end.0].pos;
            if let Some(t) = ray_seg_intersect_t(orig, dir, c, d)
                && t > 1e-4
                && best_t.is_none_or(|bt| t < bt)
            {
                best_t = Some(t);
            }
        }
        // 2. Intersect ray against all circles
        for circ in &self.sketch.circles {
            let cen = self.sketch.points[circ.center.0].pos;
            for t in ray_circle_intersect_ts(orig, dir, cen, circ.radius) {
                if t > 1e-4 && best_t.is_none_or(|bt| t < bt) {
                    best_t = Some(t);
                }
            }
        }
        // 3. Intersect ray against all arcs
        for arc in &self.sketch.arcs {
            let cen = self.sketch.points[arc.center.0].pos;
            let ps = self.sketch.points[arc.start.0].pos;
            let pe = self.sketch.points[arc.end.0].pos;
            let r = (ps - cen).length();
            if r < 1e-6 {
                continue;
            }
            for t in ray_circle_intersect_ts(orig, dir, cen, r) {
                if t > 1e-4 && best_t.is_none_or(|bt| t < bt) {
                    let hit = orig + dir * t;
                    if angle_on_arc(hit, cen, ps, pe, arc.ccw) {
                        best_t = Some(t);
                    }
                }
            }
        }
        best_t.map(|t| (extend_start, orig, orig + dir * t))
    }

    /// Extends the clicked end of a line segment to the nearest intersecting sketch curve.
    pub fn apply_extend_at(&mut self, click_2d: DVec2, screen_pos: Pos2, vp: &Mat4, rect: Rect) -> bool {
        let Some(lid) = self.hit_line(screen_pos, vp, rect) else {
            self.status_msg = "Click near either end of a line to extend it".into();
            return false;
        };
        let Some((extend_start, _orig, hit)) = self.compute_extend_target(lid, click_2d) else {
            self.status_msg = "No intersecting boundary curve found along line extension".into();
            return false;
        };
        self.push_undo();
        let new_pt = self.get_or_add_point(hit, None);
        if extend_start {
            self.sketch.lines[lid].start = new_pt;
        } else {
            self.sketch.lines[lid].end = new_pt;
        }
        self.recompute();
        self.status_msg = format!("Extended line to ({:.2}, {:.2})", hit.x, hit.y);
        true
    }

    /// Splits a clicked line, circle, or arc into two connected segments at `click_2d` (snapping to nearby crossings).
    pub fn apply_split_at(&mut self, click_2d: DVec2, screen_pos: Pos2, vp: &Mat4, rect: Rect) -> bool {
        if let Some(lid) = self.hit_line(screen_pos, vp, rect) {
            let l = self.sketch.lines[lid];
            let a = self.sketch.points[l.start.0].pos;
            let b = self.sketch.points[l.end.0].pos;
            let ab = b - a;
            let l2 = ab.length_squared();
            if l2 < 1e-8 {
                return false;
            }
            let mut t = ((click_2d - a).dot(ab) / l2).clamp(0.05, 0.95);
            // Snap split parameter to any intersecting curve within 0.20 units
            let mut best_d = 0.20_f64;
            for (oi, ol) in self.sketch.lines.iter().enumerate() {
                if oi == lid {
                    continue;
                }
                let c = self.sketch.points[ol.start.0].pos;
                let d = self.sketch.points[ol.end.0].pos;
                if let Some(it) = seg_seg_intersect_t(a, b, c, d)
                    && it > 0.02
                    && it < 0.98
                {
                    let dist = ((a + ab * it) - click_2d).length();
                    if dist < best_d {
                        best_d = dist;
                        t = it;
                    }
                }
            }
            let mid = a + ab * t;
            self.push_undo();
            let pm = self.get_or_add_point(mid, None);
            let orig_end = l.end;
            let constr = l.construction;
            self.sketch.lines[lid].end = pm;
            if constr {
                self.sketch.add_construction_line(pm, orig_end);
            } else {
                self.sketch.add_line(pm, orig_end);
            }
            self.recompute();
            self.status_msg = format!("Split line at ({:.2}, {:.2})", mid.x, mid.y);
            return true;
        }
        if let Some(cid) = self.hit_circle(screen_pos, vp, rect) {
            let c = self.sketch.circles[cid];
            let cen = self.sketch.points[c.center.0].pos;
            let d = click_2d - cen;
            let ang = if d.length() > 1e-6 { d.y.atan2(d.x) } else { 0.0 };
            let p1 = cen + DVec2::new(c.radius * ang.cos(), c.radius * ang.sin());
            let p2 = cen - DVec2::new(c.radius * ang.cos(), c.radius * ang.sin());
            self.push_undo();
            let (lm, cm, conm) = delete_entities(&mut self.sketch, &[], &[], &[cid], &[], &[], None);
            self.remap_aux_indices(&lm, &cm, &conm);
            let pc = self.get_or_add_point(cen, None);
            let u1 = self.get_or_add_point(p1, None);
            let u2 = self.get_or_add_point(p2, None);
            self.sketch.add_arc(pc, u1, u2, true);
            self.sketch.add_arc(pc, u2, u1, true);
            self.recompute();
            self.status_msg = "Split circle into two connected 180° arcs".into();
            return true;
        }
        if let Some(aid) = self.hit_arc(screen_pos, vp, rect) {
            let arc = self.sketch.arcs[aid];
            let cen = self.sketch.points[arc.center.0].pos;
            let ps = self.sketch.points[arc.start.0].pos;
            let pe = self.sketch.points[arc.end.0].pos;
            let r = (ps - cen).length();
            if r < 1e-6 {
                return false;
            }
            let dir = (click_2d - cen).normalize();
            let pm_pos = cen + dir * r;
            if (pm_pos - ps).length() < 1e-3 || (pm_pos - pe).length() < 1e-3 {
                self.status_msg = "Click nearer the middle of the arc to split it".into();
                return false;
            }
            self.push_undo();
            let pm = self.get_or_add_point(pm_pos, None);
            let orig_end = arc.end;
            let ccw = arc.ccw;
            let center = arc.center;
            self.sketch.arcs[aid].end = pm;
            self.sketch.add_arc(center, pm, orig_end, ccw);
            self.recompute();
            self.status_msg = "Split arc into two connected sub-arcs".into();
            return true;
        }
        self.status_msg = "Click directly on a line, circle, or arc to split".into();
        false
    }

    // ===================== Multi-Entity Copy / Paste / Transform / Import =====================

    /// Copies the currently selected 2D sketch entities into the sketch clipboard (`Ctrl+C`).
    pub fn copy_selected(&mut self) -> usize {
        if self.selection.is_empty() || (self.selection.curve_count() == 0 && self.selection.points.is_empty()) {
            self.status_msg = "Select sketch entities first to Copy (Ctrl+C)".into();
            return 0;
        }
        let mut cb = SketchClipboard::default();
        let mut pt_map: HashMap<usize, usize> = HashMap::new();
        let mut intern = |pid: usize, sk: &Sketch2D, cb: &mut SketchClipboard| -> usize {
            if let Some(&idx) = pt_map.get(&pid) {
                idx
            } else {
                let idx = cb.points.len();
                cb.points.push(sk.points[pid].pos);
                pt_map.insert(pid, idx);
                idx
            }
        };
        let mut used_pts = HashSet::new();
        for &li in &self.selection.lines {
            if let Some(l) = self.sketch.lines.get(li) {
                let a = intern(l.start.0, &self.sketch, &mut cb);
                let b = intern(l.end.0, &self.sketch, &mut cb);
                used_pts.insert(a);
                used_pts.insert(b);
                cb.lines.push((a, b, l.construction));
            }
        }
        for &ci in &self.selection.circles {
            if let Some(c) = self.sketch.circles.get(ci) {
                let cen = intern(c.center.0, &self.sketch, &mut cb);
                used_pts.insert(cen);
                cb.circles.push((cen, c.radius, c.construction));
            }
        }
        for &ai in &self.selection.arcs {
            if let Some(a) = self.sketch.arcs.get(ai) {
                let cen = intern(a.center.0, &self.sketch, &mut cb);
                let s = intern(a.start.0, &self.sketch, &mut cb);
                let e = intern(a.end.0, &self.sketch, &mut cb);
                used_pts.insert(cen);
                used_pts.insert(s);
                used_pts.insert(e);
                cb.arcs.push((cen, s, e, a.ccw));
            }
        }
        for &si in &self.selection.splines {
            if let Some(sp) = self.sketch.splines.get(si) {
                let mut cps = Vec::with_capacity(sp.control_points.len());
                for &pid in &sp.control_points {
                    let idx = intern(pid.0, &self.sketch, &mut cb);
                    used_pts.insert(idx);
                    cps.push(idx);
                }
                cb.splines.push((cps, sp.closed, sp.construction));
            }
        }
        for &pid in &self.selection.points {
            if pid > 0 && pid < self.sketch.points.len() {
                let idx = intern(pid, &self.sketch, &mut cb);
                if !used_pts.contains(&idx) {
                    cb.standalone_points.push(idx);
                }
            }
        }
        let n = cb.lines.len() + cb.circles.len() + cb.arcs.len() + cb.splines.len() + cb.standalone_points.len();
        self.clipboard = Some(cb);
        self.status_msg = format!("Copied {n} sketch entity(s) to clipboard (Ctrl+V to paste)");
        n
    }

    /// Pastes clipboard entities translated by `offset` and selects the newly inserted entities (`Ctrl+V`).
    pub fn paste_clipboard(&mut self, offset: DVec2) -> usize {
        let Some(cb) = self.clipboard.clone() else {
            self.status_msg = "Sketch clipboard is empty — select entities and press Ctrl+C first".into();
            return 0;
        };
        if cb.points.is_empty() {
            return 0;
        }
        self.push_undo();
        let mut new_pids = Vec::with_capacity(cb.points.len());
        for &p in &cb.points {
            let np = p + offset;
            new_pids.push(self.sketch.add_point(np.x, np.y));
        }
        self.selection.clear();
        for &(a, b, constr) in &cb.lines {
            let lid = if constr {
                self.sketch.add_construction_line(new_pids[a], new_pids[b])
            } else {
                self.sketch.add_line(new_pids[a], new_pids[b])
            };
            self.selection.lines.push(lid.0);
        }
        for &(cen, r, constr) in &cb.circles {
            let cid = self.sketch.add_circle(new_pids[cen], r);
            self.sketch.circles[cid.0].construction = constr;
            self.selection.circles.push(cid.0);
        }
        for &(cen, s, e, ccw) in &cb.arcs {
            let aid = self.sketch.add_arc(new_pids[cen], new_pids[s], new_pids[e], ccw);
            self.selection.arcs.push(aid.0);
        }
        for (cps, closed, constr) in &cb.splines {
            let mapped: Vec<Point2Id> = cps.iter().map(|&idx| new_pids[idx]).collect();
            let sid = self.sketch.add_spline(mapped, *closed);
            self.sketch.splines[sid.0].construction = *constr;
            self.selection.splines.push(sid.0);
        }
        for &idx in &cb.standalone_points {
            self.selection.points.push(new_pids[idx].0);
        }
        // Also select all newly created vertices if no curves were pasted
        let total = self.selection.curve_count() + self.selection.points.len();
        self.recompute();
        self.status_msg = format!("Pasted {total} sketch entity(s) — drag selection to position");
        total
    }

    /// Instantly duplicates the current 2D sketch selection offset by `offset` (`Ctrl+D`).
    pub fn duplicate_selected(&mut self, offset: DVec2) -> usize {
        if self.copy_selected() == 0 {
            return 0;
        }
        self.paste_clipboard(offset)
    }

    /// Translates, rotates (`rot_deg` around selection centroid), and scales (`scale`) all
    /// currently selected 2D sketch entities (or a fresh copy when `copy == true`).
    pub fn transform_selected_2d(
        &mut self,
        dx: f64,
        dy: f64,
        rot_deg: f64,
        scale: f64,
        copy: bool,
    ) -> usize {
        let scale = scale.clamp(0.05, 20.0);
        if copy && self.duplicate_selected(DVec2::ZERO) == 0 {
            return 0;
        }
        let pids = self.selection_free_points();
        if pids.is_empty() {
            self.status_msg = "Select movable sketch entities first to Move / Rotate / Scale".into();
            return 0;
        }
        let centroid = pids
            .iter()
            .map(|&pid| self.sketch.points[pid].pos)
            .fold(DVec2::ZERO, |a, b| a + b)
            / (pids.len() as f64);
        let (sin_a, cos_a) = rot_deg.to_radians().sin_cos();
        let shift = DVec2::new(dx, dy);

        if !copy {
            self.push_undo();
        }
        for &pid in &pids {
            let d = (self.sketch.points[pid].pos - centroid) * scale;
            let rot = DVec2::new(d.x * cos_a - d.y * sin_a, d.x * sin_a + d.y * cos_a);
            self.sketch.points[pid].pos = centroid + rot + shift;
        }
        if (scale - 1.0).abs() > 1e-6 {
            for &ci in &self.selection.circles {
                if let Some(c) = self.sketch.circles.get_mut(ci) {
                    c.radius = (c.radius * scale).max(0.02);
                }
            }
        }
        self.recompute();
        self.status_msg = format!(
            "{} {} point(s) (Δ={dx:+.2},{dy:+.2} · ∠{rot_deg:+.1}° · ×{scale:.2})",
            if copy { "Copied & transformed" } else { "Transformed" },
            pids.len()
        );
        pids.len()
    }

    /// Flips all currently selected 2D sketch entities horizontally or vertically around their centroid.
    pub fn flip_selected_2d(&mut self, horizontal: bool) -> usize {
        let pids = self.selection_free_points();
        if pids.is_empty() {
            self.status_msg = "Select sketch entities first to Flip".into();
            return 0;
        }
        let centroid = pids
            .iter()
            .map(|&pid| self.sketch.points[pid].pos)
            .fold(DVec2::ZERO, |a, b| a + b)
            / (pids.len() as f64);
        self.push_undo();
        for &pid in &pids {
            let mut p = self.sketch.points[pid].pos;
            if horizontal {
                p.x = 2.0 * centroid.x - p.x;
            } else {
                p.y = 2.0 * centroid.y - p.y;
            }
            self.sketch.points[pid].pos = p;
        }
        for &ai in &self.selection.arcs {
            if let Some(a) = self.sketch.arcs.get_mut(ai) {
                a.ccw = !a.ccw;
            }
        }
        self.recompute();
        self.status_msg = format!(
            "Flipped {} point(s) {}",
            pids.len(),
            if horizontal { "horizontally" } else { "vertically" }
        );
        pids.len()
    }

    fn current_import_options(&self) -> SketchImportOptions {
        SketchImportOptions {
            center_on_origin: true,
            auto_fit_span: self.import_auto_fit.then_some(self.import_target_span.clamp(0.5, 50.0)),
            scale: self.import_scale.clamp(0.001, 100.0),
        }
    }

    /// Imports an ASCII `.dxf` string directly into the active 2D sketch.
    pub fn import_dxf_text(&mut self, text: &str) -> Result<String, String> {
        let opts = self.current_import_options();
        self.push_undo();
        match import_dxf_into_sketch(&mut self.sketch, text, opts) {
            Ok(rep) => {
                self.recompute();
                let msg = format!(
                    "Imported DXF into sketch: {} lines, {} circles, {} arcs, {} splines ({} profile(s))",
                    rep.lines,
                    rep.circles,
                    rep.arcs,
                    rep.splines,
                    self.profiles.len()
                );
                self.status_msg = msg.clone();
                Ok(msg)
            }
            Err(e) => {
                self.undo_stack.pop();
                self.status_msg = e.clone();
                Err(e)
            }
        }
    }

    /// Imports a 2D `.svg` document string directly into the active 2D sketch.
    pub fn import_svg_text(&mut self, text: &str) -> Result<String, String> {
        let opts = self.current_import_options();
        self.push_undo();
        match import_svg_into_sketch(&mut self.sketch, text, opts) {
            Ok(rep) => {
                self.recompute();
                let msg = format!(
                    "Imported SVG into sketch: {} lines, {} circles, {} arcs, {} splines ({} profile(s))",
                    rep.lines,
                    rep.circles,
                    rep.arcs,
                    rep.splines,
                    self.profiles.len()
                );
                self.status_msg = msg.clone();
                Ok(msg)
            }
            Err(e) => {
                self.undo_stack.pop();
                self.status_msg = e.clone();
                Err(e)
            }
        }
    }

    /// Opens an OS file dialog to import a 2D `.dxf` or `.svg` drawing directly into the active sketch.
    pub fn import_2d_file_dialog(&mut self) {
        if let Some(path) = rfd::FileDialog::new()
            .add_filter("2D Vector Profiles (.dxf, .svg)", &["dxf", "svg"])
            .pick_file()
        {
            let ext = path
                .extension()
                .and_then(|s| s.to_str())
                .unwrap_or("")
                .to_ascii_lowercase();
            match std::fs::read_to_string(&path) {
                Ok(text) => {
                    let _ = if ext == "svg" {
                        self.import_svg_text(&text)
                    } else {
                        self.import_dxf_text(&text)
                    };
                }
                Err(e) => {
                    self.status_msg = format!("Failed reading {}: {e}", path.display());
                }
            }
        }
    }

    /// Corner fillet at a sketch vertex shared by 2 lines: trims both lines back and inserts a tangent `Arc2`.
    pub fn apply_corner_fillet(&mut self, pid: usize, radius: f64) -> bool {
        if pid == 0 || pid >= self.sketch.points.len() || radius <= 1e-4 {
            return false;
        }
        let incident: Vec<usize> = self
            .sketch
            .lines
            .iter()
            .enumerate()
            .filter(|(_, l)| !l.construction && (l.start.0 == pid || l.end.0 == pid))
            .map(|(i, _)| i)
            .collect();
        if incident.len() != 2 {
            self.status_msg = "Fillet requires clicking a corner vertex shared by 2 lines".into();
            return false;
        }
        let l1 = self.sketch.lines[incident[0]];
        let l2 = self.sketch.lines[incident[1]];
        let other1 = if l1.start.0 == pid { l1.end } else { l1.start };
        let other2 = if l2.start.0 == pid { l2.end } else { l2.start };
        let pv = self.sketch.points[pid].pos;
        let p1 = self.sketch.points[other1.0].pos;
        let p2 = self.sketch.points[other2.0].pos;
        let d1 = p1 - pv;
        let d2 = p2 - pv;
        let len1 = d1.length();
        let len2 = d2.length();
        if len1 < 1e-4 || len2 < 1e-4 {
            return false;
        }
        let u1 = d1 / len1;
        let u2 = d2 / len2;
        let cos_a = u1.dot(u2).clamp(-0.9999, 0.9999);
        let alpha = cos_a.acos(); // interior angle between rays
        let half = 0.5 * alpha;
        let tan_half = half.tan();
        if tan_half.abs() < 1e-4 {
            return false;
        }
        let trim_dist = radius / tan_half;
        if trim_dist >= len1 * 0.95 || trim_dist >= len2 * 0.95 {
            self.status_msg = format!("Fillet R={radius:.2} too large for corner legs");
            return false;
        }
        let t1 = pv + u1 * trim_dist;
        let t2 = pv + u2 * trim_dist;
        let bis = (u1 + u2).normalize();
        let center_dist = radius / half.sin();
        let center = pv + bis * center_dist;
        let cross = cross2(t1 - center, t2 - center);
        let ccw = cross > 0.0;

        self.push_undo();
        let pt1 = self.sketch.add_point(t1.x, t1.y);
        let pt2 = self.sketch.add_point(t2.x, t2.y);
        let pc = self.sketch.add_point(center.x, center.y);
        // Rebind the two incident lines to end at `pt1` and `pt2`
        if self.sketch.lines[incident[0]].start.0 == pid {
            self.sketch.lines[incident[0]].start = pt1;
        } else {
            self.sketch.lines[incident[0]].end = pt1;
        }
        if self.sketch.lines[incident[1]].start.0 == pid {
            self.sketch.lines[incident[1]].start = pt2;
        } else {
            self.sketch.lines[incident[1]].end = pt2;
        }
        self.sketch.add_arc(pc, pt1, pt2, ccw);
        // Remove constraints referencing the now-orphaned corner point `pid`
        self.sketch.constraints.retain(|c| !constraint_uses_point(c, Point2Id(pid)));
        self.recompute();
        self.status_msg = format!("Filleted corner with tangent arc R={radius:.2}");
        true
    }

    /// Trims a clicked line at intersections with other sketch entities, or deletes the entity if un-crossed.
    pub fn apply_trim_at(&mut self, click_2d: DVec2, screen_pos: Pos2, vp: &Mat4, rect: Rect) -> bool {
        if let Some(lid) = self.hit_line(screen_pos, vp, rect) {
            let l = self.sketch.lines[lid];
            let a = self.sketch.points[l.start.0].pos;
            let b = self.sketch.points[l.end.0].pos;
            let ab = b - a;
            let l2 = ab.length_squared();
            if l2 < 1e-10 {
                return false;
            }
            let click_t = ((click_2d - a).dot(ab) / l2).clamp(0.0, 1.0);
            let mut ts = vec![0.0_f64, 1.0_f64];
            // Intersect against all other lines
            for (oi, ol) in self.sketch.lines.iter().enumerate() {
                if oi == lid {
                    continue;
                }
                let c = self.sketch.points[ol.start.0].pos;
                let d = self.sketch.points[ol.end.0].pos;
                if let Some(t) = seg_seg_intersect_t(a, b, c, d)
                    && t > 1e-4
                    && t < 1.0 - 1e-4
                {
                    ts.push(t);
                }
            }
            // Intersect against all circles
            for circ in &self.sketch.circles {
                let cen = self.sketch.points[circ.center.0].pos;
                for t in seg_circle_intersect_ts(a, b, cen, circ.radius) {
                    if t > 1e-4 && t < 1.0 - 1e-4 {
                        ts.push(t);
                    }
                }
            }
            ts.sort_by(|x, y| x.total_cmp(y));
            ts.dedup_by(|x, y| (*x - *y).abs() < 1e-4);

            self.push_undo();
            if ts.len() == 2 {
                // No interior crossings -> delete this line cleanly
                let (lm, cm, conm) = delete_entities(&mut self.sketch, &[], &[lid], &[], &[], &[], None);
                self.remap_aux_indices(&lm, &cm, &conm);
                self.recompute();
                self.status_msg = "Trimmed (deleted) un-crossed line".into();
                return true;
            }
            // Find which interval `[ts[k], ts[k+1]]` contains `click_t` and keep all OTHER intervals!
            let mut drop_k = 0usize;
            for k in 0..(ts.len() - 1) {
                if click_t >= ts[k] && click_t <= ts[k + 1] {
                    drop_k = k;
                    break;
                }
            }
            let constr = l.construction;
            let orig_start = l.start;
            let orig_end = l.end;
            let mut kept_segs: Vec<(DVec2, DVec2, Option<Point2Id>, Option<Point2Id>)> = Vec::new();
            for k in 0..(ts.len() - 1) {
                if k == drop_k {
                    continue;
                }
                let p0 = a + ab * ts[k];
                let p1 = a + ab * ts[k + 1];
                let id0 = if k == 0 { Some(orig_start) } else { None };
                let id1 = if k + 1 == ts.len() - 1 { Some(orig_end) } else { None };
                kept_segs.push((p0, p1, id0, id1));
            }
            let (lm, cm, conm) = delete_entities(&mut self.sketch, &[], &[lid], &[], &[], &[], None);
            self.remap_aux_indices(&lm, &cm, &conm);
            for (p0, p1, id0, id1) in kept_segs {
                let u = self.get_or_add_point(p0, id0);
                let v = self.get_or_add_point(p1, id1);
                if constr {
                    self.sketch.add_construction_line(u, v);
                } else {
                    self.sketch.add_line(u, v);
                }
            }
            self.recompute();
            self.status_msg = "Trimmed line segment at intersection".into();
            return true;
        }
        if let Some(cid) = self.hit_circle(screen_pos, vp, rect) {
            self.push_undo();
            let (lm, cm, conm) = delete_entities(&mut self.sketch, &[], &[], &[cid], &[], &[], None);
            self.remap_aux_indices(&lm, &cm, &conm);
            self.recompute();
            self.status_msg = "Deleted circle".into();
            return true;
        }
        if let Some(aid) = self.hit_arc(screen_pos, vp, rect) {
            self.push_undo();
            let (lm, cm, conm) = delete_entities(&mut self.sketch, &[], &[], &[], &[aid], &[], None);
            self.remap_aux_indices(&lm, &cm, &conm);
            self.recompute();
            self.status_msg = "Deleted arc".into();
            return true;
        }
        if let Some(sid) = self.hit_spline(screen_pos, vp, rect) {
            self.push_undo();
            let (lm, cm, conm) = delete_entities(&mut self.sketch, &[], &[], &[], &[], &[sid], None);
            self.remap_aux_indices(&lm, &cm, &conm);
            self.recompute();
            self.status_msg = "Deleted spline".into();
            return true;
        }
        false
    }

    /// Offsets the closest closed profile loop (or first detected profile) by `self.offset_dist`.
    pub fn apply_offset_profile(&mut self, near: Option<DVec2>) -> bool {
        if self.profiles.is_empty() {
            self.status_msg = "Offset requires at least one closed loop".into();
            return false;
        }
        let target_poly = if let Some(p) = near {
            self.profiles
                .iter()
                .min_by(|a, b| {
                    let ca = poly_centroid(&a.outer);
                    let cb = poly_centroid(&b.outer);
                    (ca - p).length_squared().total_cmp(&(cb - p).length_squared())
                })
                .map(|pr| pr.outer.clone())
        } else {
            Some(self.profiles[0].outer.clone())
        };
        let Some(poly) = target_poly else {
            return false;
        };
        let ccw = ensure_ccw_2d(poly);
        let Ok(off) = offset_polygon_2d(&ccw, -self.offset_dist) else {
            self.status_msg = "Offset collapsed the loop — try a smaller distance".into();
            return false;
        };
        self.push_undo();
        let mut pids = Vec::with_capacity(off.len());
        for p in off {
            pids.push(self.sketch.add_point(p.x, p.y));
        }
        for i in 0..pids.len() {
            let a = pids[i];
            let b = pids[(i + 1) % pids.len()];
            if self.construction_mode {
                self.sketch.add_construction_line(a, b);
            } else {
                self.sketch.add_line(a, b);
            }
        }
        self.recompute();
        self.status_msg = format!("Offset profile by {:+.2}", self.offset_dist);
        true
    }

    /// Mirrors selected (or all non-construction) entities across the construction centerline (or Y axis).
    pub fn apply_mirror_entities(&mut self) -> bool {
        let (ax_orig, ax_dir) = self.find_centerline_axis().unwrap_or((DVec2::ZERO, DVec2::new(0.0, 1.0)));
        let n = DVec2::new(-ax_dir.y, ax_dir.x).normalize();
        let reflect = |p: DVec2| p - n * (2.0 * (p - ax_orig).dot(n));

        let has_explicit = self.selection.curve_count() > 0;
        let line_idxs: Vec<usize> = if has_explicit {
            self.selection.lines.clone()
        } else {
            self.sketch
                .lines
                .iter()
                .enumerate()
                .filter(|(_, l)| !l.construction)
                .map(|(i, _)| i)
                .collect()
        };
        let circ_idxs: Vec<usize> = if has_explicit {
            self.selection.circles.clone()
        } else {
            self.sketch
                .circles
                .iter()
                .enumerate()
                .filter(|(_, c)| !c.construction)
                .map(|(i, _)| i)
                .collect()
        };
        let arc_idxs: Vec<usize> = if has_explicit {
            self.selection.arcs.clone()
        } else {
            (0..self.sketch.arcs.len()).collect()
        };
        let spline_idxs: Vec<usize> = if has_explicit {
            self.selection.splines.clone()
        } else {
            self.sketch
                .splines
                .iter()
                .enumerate()
                .filter(|(_, s)| !s.construction)
                .map(|(i, _)| i)
                .collect()
        };
        if line_idxs.is_empty() && circ_idxs.is_empty() && arc_idxs.is_empty() && spline_idxs.is_empty() {
            self.status_msg = "Nothing to mirror — draw or select sketch curves first".into();
            return false;
        }

        self.push_undo();
        let mut new_lines = Vec::new();
        for li in line_idxs {
            let l = self.sketch.lines[li];
            let pa = reflect(self.sketch.points[l.start.0].pos);
            let pb = reflect(self.sketch.points[l.end.0].pos);
            new_lines.push((pa, pb, l.construction));
        }
        let mut new_circs = Vec::new();
        for ci in circ_idxs {
            let c = self.sketch.circles[ci];
            let pc = reflect(self.sketch.points[c.center.0].pos);
            new_circs.push((pc, c.radius, c.construction));
        }
        let mut new_arcs = Vec::new();
        for ai in arc_idxs {
            let a = self.sketch.arcs[ai];
            new_arcs.push((
                reflect(self.sketch.points[a.center.0].pos),
                reflect(self.sketch.points[a.start.0].pos),
                reflect(self.sketch.points[a.end.0].pos),
                !a.ccw,
            ));
        }
        let mut new_splines = Vec::new();
        for si in spline_idxs {
            let sp = &self.sketch.splines[si];
            let rpts: Vec<DVec2> = sp
                .control_points
                .iter()
                .map(|&pid| reflect(self.sketch.points[pid.0].pos))
                .collect();
            new_splines.push((rpts, sp.closed, sp.construction));
        }
        for (pa, pb, constr) in new_lines {
            let u = self.get_or_add_point(pa, None);
            let v = self.get_or_add_point(pb, None);
            if constr {
                self.sketch.add_construction_line(u, v);
            } else {
                self.sketch.add_line(u, v);
            }
        }
        for (pc, r, constr) in new_circs {
            let u = self.get_or_add_point(pc, None);
            let cid = self.sketch.add_circle(u, r);
            self.sketch.circles[cid.0].construction = constr;
        }
        for (pc, ps, pe, ccw) in new_arcs {
            let u = self.get_or_add_point(pc, None);
            let s = self.get_or_add_point(ps, None);
            let e = self.get_or_add_point(pe, None);
            self.sketch.add_arc(u, s, e, ccw);
        }
        for (rpts, closed, constr) in new_splines {
            let ctrl: Vec<Point2Id> = rpts
                .into_iter()
                .map(|p| self.get_or_add_point(p, None))
                .collect();
            let sid = self.sketch.add_spline(ctrl, closed);
            self.sketch.splines[sid.0].construction = constr;
        }
        self.recompute();
        self.status_msg = "Mirrored sketch entities across centerline".into();
        true
    }

    /// Collects the entity indices `(lines, circles, arcs)` to replicate for 2D patterns
    /// (current selection if non-empty, otherwise all non-origin sketch entities).
    fn pattern_source_indices(&self) -> (Vec<usize>, Vec<usize>, Vec<usize>) {
        let has_sel = !self.selection.lines.is_empty()
            || !self.selection.circles.is_empty()
            || !self.selection.arcs.is_empty();
        if has_sel {
            (
                self.selection.lines.clone(),
                self.selection.circles.clone(),
                self.selection.arcs.clone(),
            )
        } else {
            (
                (0..self.sketch.lines.len()).collect(),
                (0..self.sketch.circles.len()).collect(),
                (0..self.sketch.arcs.len()).collect(),
            )
        }
    }

    /// Replicates selected (or all) 2D sketch entities into an `nx × ny` rectangular grid pattern
    /// with spacing `(dx, dy)`. Returns total entities added.
    pub fn apply_linear_pattern(&mut self) -> usize {
        let nx = self.pat_nx.clamp(1, 12);
        let ny = self.pat_ny.clamp(1, 12);
        if nx * ny <= 1 {
            self.status_msg = "Set Cols or Rows ≥ 2 for Linear Pattern".into();
            return 0;
        }
        let (line_idxs, circ_idxs, arc_idxs) = self.pattern_source_indices();
        if line_idxs.is_empty() && circ_idxs.is_empty() && arc_idxs.is_empty() {
            self.status_msg = "Draw or select sketch entities before creating a 2D pattern".into();
            return 0;
        }
        let src_lines: Vec<(DVec2, DVec2, bool)> = line_idxs
            .iter()
            .filter_map(|&li| self.sketch.lines.get(li))
            .map(|l| {
                (
                    self.sketch.points[l.start.0].pos,
                    self.sketch.points[l.end.0].pos,
                    l.construction,
                )
            })
            .collect();
        let src_circs: Vec<(DVec2, f64, bool)> = circ_idxs
            .iter()
            .filter_map(|&ci| self.sketch.circles.get(ci))
            .map(|c| (self.sketch.points[c.center.0].pos, c.radius, c.construction))
            .collect();
        let src_arcs: Vec<(DVec2, DVec2, DVec2, bool)> = arc_idxs
            .iter()
            .filter_map(|&ai| self.sketch.arcs.get(ai))
            .map(|a| {
                (
                    self.sketch.points[a.center.0].pos,
                    self.sketch.points[a.start.0].pos,
                    self.sketch.points[a.end.0].pos,
                    a.ccw,
                )
            })
            .collect();

        self.push_undo();
        let mut added = 0usize;
        for ix in 0..nx {
            for iy in 0..ny {
                if ix == 0 && iy == 0 {
                    continue;
                }
                let shift = DVec2::new((ix as f64) * self.pat_dx, (iy as f64) * self.pat_dy);
                for &(pa, pb, constr) in &src_lines {
                    let u = self.get_or_add_point(pa + shift, None);
                    let v = self.get_or_add_point(pb + shift, None);
                    if constr {
                        self.sketch.add_construction_line(u, v);
                    } else {
                        self.sketch.add_line(u, v);
                    }
                    added += 1;
                }
                for &(pc, r, constr) in &src_circs {
                    let u = self.get_or_add_point(pc + shift, None);
                    let cid = self.sketch.add_circle(u, r);
                    self.sketch.circles[cid.0].construction = constr;
                    added += 1;
                }
                for &(pc, ps, pe, ccw) in &src_arcs {
                    let u = self.get_or_add_point(pc + shift, None);
                    let s = self.get_or_add_point(ps + shift, None);
                    let e = self.get_or_add_point(pe + shift, None);
                    self.sketch.add_arc(u, s, e, ccw);
                    added += 1;
                }
            }
        }
        self.recompute();
        self.status_msg = format!(
            "2D Linear Pattern ({nx}×{ny}, step {:.2},{:.2}): added {added} entity(s)",
            self.pat_dx, self.pat_dy
        );
        added
    }

    /// Replicates selected (or all) 2D sketch entities circularly around `(pat_circ_cx, pat_circ_cy)`
    /// across `pat_circ_deg` degrees (`pat_circ_count` total instances). Returns total entities added.
    pub fn apply_circular_pattern(&mut self) -> usize {
        let count = self.pat_circ_count.clamp(2, 36);
        let total_deg = self.pat_circ_deg.clamp(15.0, 360.0);
        let center = DVec2::new(self.pat_circ_cx, self.pat_circ_cy);
        let (line_idxs, circ_idxs, arc_idxs) = self.pattern_source_indices();
        if line_idxs.is_empty() && circ_idxs.is_empty() && arc_idxs.is_empty() {
            self.status_msg = "Draw or select sketch entities before creating a circular pattern".into();
            return 0;
        }
        let src_lines: Vec<(DVec2, DVec2, bool)> = line_idxs
            .iter()
            .filter_map(|&li| self.sketch.lines.get(li))
            .map(|l| {
                (
                    self.sketch.points[l.start.0].pos,
                    self.sketch.points[l.end.0].pos,
                    l.construction,
                )
            })
            .collect();
        let src_circs: Vec<(DVec2, f64, bool)> = circ_idxs
            .iter()
            .filter_map(|&ci| self.sketch.circles.get(ci))
            .map(|c| (self.sketch.points[c.center.0].pos, c.radius, c.construction))
            .collect();
        let src_arcs: Vec<(DVec2, DVec2, DVec2, bool)> = arc_idxs
            .iter()
            .filter_map(|&ai| self.sketch.arcs.get(ai))
            .map(|a| {
                (
                    self.sketch.points[a.center.0].pos,
                    self.sketch.points[a.start.0].pos,
                    self.sketch.points[a.end.0].pos,
                    a.ccw,
                )
            })
            .collect();

        let step_deg = if (total_deg - 360.0).abs() < 1e-4 {
            360.0 / (count as f64)
        } else {
            total_deg / ((count - 1) as f64)
        };
        let rot = |p: DVec2, ang: f64| -> DVec2 {
            let d = p - center;
            let (s, c) = ang.sin_cos();
            center + DVec2::new(d.x * c - d.y * s, d.x * s + d.y * c)
        };

        self.push_undo();
        let mut added = 0usize;
        for k in 1..count {
            let ang = (step_deg * (k as f64)).to_radians();
            for &(pa, pb, constr) in &src_lines {
                let u = self.get_or_add_point(rot(pa, ang), None);
                let v = self.get_or_add_point(rot(pb, ang), None);
                if constr {
                    self.sketch.add_construction_line(u, v);
                } else {
                    self.sketch.add_line(u, v);
                }
                added += 1;
            }
            for &(pc, r, constr) in &src_circs {
                let u = self.get_or_add_point(rot(pc, ang), None);
                let cid = self.sketch.add_circle(u, r);
                self.sketch.circles[cid.0].construction = constr;
                added += 1;
            }
            for &(pc, ps, pe, ccw) in &src_arcs {
                let u = self.get_or_add_point(rot(pc, ang), None);
                let s = self.get_or_add_point(rot(ps, ang), None);
                let e = self.get_or_add_point(rot(pe, ang), None);
                self.sketch.add_arc(u, s, e, ccw);
                added += 1;
            }
        }
        self.recompute();
        self.status_msg = format!(
            "2D Circular Pattern ({count}× over {total_deg:.0}°): added {added} entity(s)"
        );
        added
    }

    // ===================== Project 3D Geometry Onto Active Sketch Plane =====================

    /// Projects a single 3D segment onto `self.plane` as a fixed/locked sketch line without pushing undo.
    fn project_3d_segment_raw(&mut self, a3: DVec3, b3: DVec3) -> bool {
        let a2 = self.project_world_pt(a3);
        let b2 = self.project_world_pt(b3);
        if (b2 - a2).length() < 1e-4 {
            return false;
        }
        for l in &self.sketch.lines {
            let pa = self.sketch.points[l.start.0].pos;
            let pb = self.sketch.points[l.end.0].pos;
            let same_fwd = (pa - a2).length() < 1e-3 && (pb - b2).length() < 1e-3;
            let same_rev = (pa - b2).length() < 1e-3 && (pb - a2).length() < 1e-3;
            if same_fwd || same_rev {
                return false;
            }
        }
        let u = self.get_or_add_point(a2, None);
        let v = self.get_or_add_point(b2, None);
        if u == v {
            return false;
        }
        self.sketch.points[u.0].fixed = true;
        self.sketch.points[v.0].fixed = true;
        let lid = if self.project_as_construction {
            self.sketch.add_construction_line(u, v)
        } else {
            self.sketch.add_line(u, v)
        };
        self.projected_lines.insert(lid.0);
        true
    }

    /// Projects a single 3D sharp edge `(body_id, edge_index)` onto the active 2D sketch plane.
    pub fn project_3d_edge_from_doc(
        &mut self,
        doc: &StudioDoc,
        body_id: u64,
        edge_index: usize,
    ) -> usize {
        let Some(body) = doc.bodies.iter().find(|b| b.id == body_id) else {
            return 0;
        };
        let Some(em) = body
            .cache
            .edges_meta
            .iter()
            .find(|e| e.edge_index == edge_index)
        else {
            return 0;
        };
        let (a3, b3) = (em.start, em.end);
        self.push_undo();
        if self.project_3d_segment_raw(a3, b3) {
            self.recompute();
            self.status_msg = format!(
                "Projected 3D Edge #{edge_index} from '{}' onto sketch plane",
                body.name
            );
            1
        } else {
            self.undo_stack.pop();
            self.status_msg = "Edge already projected or perpendicular to sketch plane".into();
            0
        }
    }

    /// Projects every boundary edge of a 3D planar face `(body_id, face_index)` onto the sketch plane.
    pub fn project_3d_face_from_doc(
        &mut self,
        doc: &StudioDoc,
        body_id: u64,
        face_index: usize,
    ) -> usize {
        let segs = collect_3d_face_segments(doc, body_id, face_index);
        if segs.is_empty() {
            self.status_msg = "Selected 3D face has no projectable boundary edges".into();
            return 0;
        }
        let bname = doc
            .bodies
            .iter()
            .find(|b| b.id == body_id)
            .map(|b| b.name.as_str())
            .unwrap_or("Body");
        self.push_undo();
        let mut added = 0usize;
        for (a3, b3) in segs {
            if self.project_3d_segment_raw(a3, b3) {
                added += 1;
            }
        }
        if added > 0 {
            self.recompute();
            self.status_msg = format!(
                "Projected {added} boundary edge(s) from Face #{face_index} of '{bname}'"
            );
        } else {
            self.undo_stack.pop();
            self.status_msg = "Face edges are already projected onto this sketch".into();
        }
        added
    }

    /// Projects a 3D NURBS curve body onto the active 2D sketch plane.
    pub fn project_3d_curve_from_doc(&mut self, doc: &StudioDoc, body_id: u64) -> usize {
        let Some(body) = doc.bodies.iter().find(|b| b.id == body_id) else {
            return 0;
        };
        if !matches!(body.kind, BodyKind::Curve3D { .. }) || body.cache.edge_lines.is_empty() {
            return 0;
        }
        let segs: Vec<(DVec3, DVec3)> = body.cache.edge_lines.iter().map(|&[a, b]| (a, b)).collect();
        self.push_undo();
        let mut added = 0usize;
        for (a3, b3) in segs {
            if self.project_3d_segment_raw(a3, b3) {
                added += 1;
            }
        }
        if added > 0 {
            self.recompute();
            self.status_msg = format!(
                "Projected 3D Curve '{}' ({added} segment(s)) onto sketch plane",
                body.name
            );
        } else {
            self.undo_stack.pop();
        }
        added
    }

    /// Projects the host 3D face's outer boundary loop directly into locked reference geometry
    /// when sketching on a planar B-Rep face.
    pub fn project_host_face_loop(&mut self) -> usize {
        let Some(tf) = self.target_face.clone() else {
            return 0;
        };
        if tf.ref_poly.len() < 3 {
            return 0;
        }
        self.push_undo();
        let mut added = 0usize;
        let n = tf.ref_poly.len();
        for i in 0..n {
            let a = DVec2::new(tf.ref_poly[i][0], tf.ref_poly[i][1]);
            let b = DVec2::new(tf.ref_poly[(i + 1) % n][0], tf.ref_poly[(i + 1) % n][1]);
            let a3 = self.to_world(a);
            let b3 = self.to_world(b);
            if self.project_3d_segment_raw(a3, b3) {
                added += 1;
            }
        }
        if added > 0 {
            self.recompute();
            self.status_msg = format!("Projected {added} host face boundary edge(s) into sketch");
        } else {
            self.undo_stack.pop();
            self.status_msg = "Host face boundary edges are already projected".into();
        }
        added
    }

    /// Finds the first construction line to serve as mirror/revolve centerline.
    pub fn find_centerline_axis(&self) -> Option<(DVec2, DVec2)> {
        for &li in &self.selection.lines {
            if let Some(l) = self.sketch.lines.get(li)
                && l.construction
            {
                let a = self.sketch.points[l.start.0].pos;
                let b = self.sketch.points[l.end.0].pos;
                if (b - a).length() > 1e-6 {
                    return Some((a, (b - a).normalize()));
                }
            }
        }
        for l in &self.sketch.lines {
            if l.construction {
                let a = self.sketch.points[l.start.0].pos;
                let b = self.sketch.points[l.end.0].pos;
                if (b - a).length() > 1e-6 {
                    return Some((a, (b - a).normalize()));
                }
            }
        }
        None
    }

    // ===================== Explicit GCS Constraint Commands =====================

    pub fn apply_constraint_kind(&mut self, kind: &str) {
        match kind {
            "H" => {
                if self.selection.lines.is_empty() {
                    self.status_msg = "Select 1 or more lines for Horizontal (H)".into();
                    return;
                }
                self.push_undo();
                let ls = self.selection.lines.clone();
                for li in ls {
                    self.sketch
                        .constrain(Constraint2D::Horizontal { line: Line2Id(li) });
                }
                self.recompute();
                self.status_msg = "Applied Horizontal (H) constraint".into();
            }
            "V" => {
                if self.selection.lines.is_empty() {
                    self.status_msg = "Select 1 or more lines for Vertical (V)".into();
                    return;
                }
                self.push_undo();
                let ls = self.selection.lines.clone();
                for li in ls {
                    self.sketch
                        .constrain(Constraint2D::Vertical { line: Line2Id(li) });
                }
                self.recompute();
                self.status_msg = "Applied Vertical (V) constraint".into();
            }
            "perp" => {
                if self.selection.lines.len() < 2 {
                    self.status_msg = "Shift+Select 2 lines for Perpendicular (⊥)".into();
                    return;
                }
                self.push_undo();
                self.sketch.constrain(Constraint2D::Perpendicular {
                    l1: Line2Id(self.selection.lines[0]),
                    l2: Line2Id(self.selection.lines[1]),
                });
                self.recompute();
                self.status_msg = "Applied Perpendicular (⊥) constraint".into();
            }
            "par" => {
                if self.selection.lines.len() < 2 {
                    self.status_msg = "Shift+Select 2 lines for Parallel (∥)".into();
                    return;
                }
                self.push_undo();
                self.sketch.constrain(Constraint2D::Parallel {
                    l1: Line2Id(self.selection.lines[0]),
                    l2: Line2Id(self.selection.lines[1]),
                });
                self.recompute();
                self.status_msg = "Applied Parallel (∥) constraint".into();
            }
            "eq" => {
                if self.selection.lines.len() < 2 {
                    self.status_msg = "Shift+Select 2 lines for Equal Length (=)".into();
                    return;
                }
                self.push_undo();
                self.sketch.constrain(Constraint2D::EqualLength {
                    l1: Line2Id(self.selection.lines[0]),
                    l2: Line2Id(self.selection.lines[1]),
                });
                self.recompute();
                self.status_msg = "Applied Equal Length (=) constraint".into();
            }
            "tan" => {
                if self.selection.lines.is_empty() || self.selection.circles.is_empty() {
                    self.status_msg = "Shift+Select 1 Line + 1 Circle for Tangent".into();
                    return;
                }
                self.push_undo();
                self.sketch.constrain(Constraint2D::TangentLineCircle {
                    line: Line2Id(self.selection.lines[0]),
                    circle: Circle2Id(self.selection.circles[0]),
                });
                self.recompute();
                self.status_msg = "Applied Line-Circle Tangent constraint".into();
            }
            "coinc" => {
                if self.selection.points.len() < 2 {
                    self.status_msg = "Shift+Select 2 points for Coincident".into();
                    return;
                }
                self.push_undo();
                self.sketch.constrain(Constraint2D::Coincident {
                    a: Point2Id(self.selection.points[0]),
                    b: Point2Id(self.selection.points[1]),
                });
                self.recompute();
                self.status_msg = "Applied Coincident constraint".into();
            }
            "fix" => {
                if self.selection.points.is_empty() {
                    self.status_msg = "Select 1 or more points to Fix / Unfix (⚓)".into();
                    return;
                }
                self.push_undo();
                let ps = self.selection.points.clone();
                for pi in ps {
                    if pi > 0 && pi < self.sketch.points.len() {
                        self.sketch.points[pi].fixed = !self.sketch.points[pi].fixed;
                    }
                }
                self.recompute();
                self.status_msg = "Toggled Fix (⚓) on selected point(s)".into();
            }
            "sym" => {
                if self.selection.points.len() < 2 || self.selection.lines.is_empty() {
                    self.status_msg = "Shift+Select 2 points + 1 axis line for Symmetry".into();
                    return;
                }
                self.push_undo();
                self.sketch.constrain(Constraint2D::Symmetric {
                    a: Point2Id(self.selection.points[0]),
                    b: Point2Id(self.selection.points[1]),
                    axis: Line2Id(self.selection.lines[0]),
                });
                self.recompute();
                self.status_msg = "Applied Symmetry constraint".into();
            }
            "constr" => {
                if self.selection.lines.is_empty()
                    && self.selection.circles.is_empty()
                    && self.selection.splines.is_empty()
                {
                    self.construction_mode = !self.construction_mode;
                    self.status_msg = if self.construction_mode {
                        "Construction Draw Mode ON (new curves draw as dashed centerlines)".into()
                    } else {
                        "Construction Draw Mode OFF (normal profile geometry)".into()
                    };
                } else {
                    self.push_undo();
                    for &li in &self.selection.lines {
                        if let Some(l) = self.sketch.lines.get_mut(li) {
                            l.construction = !l.construction;
                        }
                    }
                    for &ci in &self.selection.circles {
                        if let Some(c) = self.sketch.circles.get_mut(ci) {
                            c.construction = !c.construction;
                        }
                    }
                    for &si in &self.selection.splines {
                        if let Some(sp) = self.sketch.splines.get_mut(si) {
                            sp.construction = !sp.construction;
                        }
                    }
                    self.recompute();
                    self.status_msg = "Toggled Construction mode on selection".into();
                }
            }
            _ => {}
        }
    }

    pub fn delete_selected(&mut self) {
        if self.selection.is_empty() {
            return;
        }
        self.push_undo();
        let (line_map, circ_map, con_map) = delete_entities(
            &mut self.sketch,
            &self.selection.points,
            &self.selection.lines,
            &self.selection.circles,
            &self.selection.arcs,
            &self.selection.splines,
            self.selection.constraint,
        );
        self.remap_aux_indices(&line_map, &circ_map, &con_map);
        self.selection.clear();
        self.editing_constraint = None;
        self.recompute();
        self.status_msg = "Deleted selected sketch entities".into();
    }

    fn remap_aux_indices(
        &mut self,
        line_map: &[Option<Line2Id>],
        circ_map: &[Option<Circle2Id>],
        con_map: &[Option<usize>],
    ) {
        let mut new_exprs = BTreeMap::new();
        for (old_ci, expr) in std::mem::take(&mut self.dim_exprs) {
            if let Some(Some(new_ci)) = con_map.get(old_ci) {
                new_exprs.insert(*new_ci, expr);
            }
        }
        self.dim_exprs = new_exprs;

        let mut new_anchors = BTreeMap::new();
        for (old_ci, pos) in std::mem::take(&mut self.dim_anchors) {
            if let Some(Some(new_ci)) = con_map.get(old_ci) {
                new_anchors.insert(*new_ci, pos);
            }
        }
        self.dim_anchors = new_anchors;

        let mut new_pl = HashSet::new();
        for old_li in std::mem::take(&mut self.projected_lines) {
            if let Some(Some(new_li)) = line_map.get(old_li) {
                new_pl.insert(new_li.0);
            }
        }
        self.projected_lines = new_pl;

        let mut new_pc = HashSet::new();
        for old_ci in std::mem::take(&mut self.projected_circles) {
            if let Some(Some(new_ci)) = circ_map.get(old_ci) {
                new_pc.insert(new_ci.0);
            }
        }
        self.projected_circles = new_pc;
    }

    /// Commits a placed Smart Dimension at `anchor_2d` (phase 2 of click-entity -> drag/position -> click-to-place).
    pub fn commit_pending_dimension(&mut self, anchor_2d: DVec2, vp: &Mat4, rect: Rect) -> Option<usize> {
        let pending = self.pending_dim.take()?;
        let con_opt: Option<Constraint2D> = match pending {
            PendingDim::Line(lid) => {
                let l = *self.sketch.lines.get(lid)?;
                let pa = self.sketch.points.get(l.start.0)?.pos;
                let pb = self.sketch.points.get(l.end.0)?.pos;
                match infer_dim_orient(pa, pb, anchor_2d) {
                    DimOrient::Horizontal => Some(Constraint2D::HorizontalDistance {
                        a: l.start,
                        b: l.end,
                        dx: pb.x - pa.x,
                    }),
                    DimOrient::Vertical => Some(Constraint2D::VerticalDistance {
                        a: l.start,
                        b: l.end,
                        dy: pb.y - pa.y,
                    }),
                    DimOrient::Aligned => {
                        let dist = (pb - pa).length();
                        (dist > 1e-4).then_some(Constraint2D::Distance {
                            a: l.start,
                            b: l.end,
                            dist,
                        })
                    }
                }
            }
            PendingDim::TwoPoints { a, b } => {
                let pa = self.sketch.points.get(a)?.pos;
                let pb = self.sketch.points.get(b)?.pos;
                match infer_dim_orient(pa, pb, anchor_2d) {
                    DimOrient::Horizontal => Some(Constraint2D::HorizontalDistance {
                        a: Point2Id(a),
                        b: Point2Id(b),
                        dx: pb.x - pa.x,
                    }),
                    DimOrient::Vertical => Some(Constraint2D::VerticalDistance {
                        a: Point2Id(a),
                        b: Point2Id(b),
                        dy: pb.y - pa.y,
                    }),
                    DimOrient::Aligned => {
                        let dist = (pb - pa).length();
                        (dist > 1e-4).then_some(Constraint2D::Distance {
                            a: Point2Id(a),
                            b: Point2Id(b),
                            dist,
                        })
                    }
                }
            }
            PendingDim::TwoLinesAngle { l1, l2 } => {
                let la = *self.sketch.lines.get(l1)?;
                let lb = *self.sketch.lines.get(l2)?;
                let d1 = (self.sketch.points[la.end.0].pos - self.sketch.points[la.start.0].pos).normalize();
                let d2 = (self.sketch.points[lb.end.0].pos - self.sketch.points[lb.start.0].pos).normalize();
                let ang = cross2(d1, d2).atan2(d1.dot(d2));
                Some(Constraint2D::Angle {
                    l1: Line2Id(l1),
                    l2: Line2Id(l2),
                    radians: ang,
                })
            }
            PendingDim::TwoLinesParallel { l1, l2 } => {
                let la = *self.sketch.lines.get(l1)?;
                let lb = *self.sketch.lines.get(l2)?;
                let a1 = self.sketch.points[la.start.0].pos;
                let a2 = self.sketch.points[la.end.0].pos;
                let b1 = self.sketch.points[lb.start.0].pos;
                let dir = (a2 - a1).normalize();
                if dir.y.abs() < 0.05 {
                    // Two horizontal parallel lines -> exact vertical spacing!
                    Some(Constraint2D::VerticalDistance {
                        a: la.start,
                        b: lb.start,
                        dy: b1.y - a1.y,
                    })
                } else if dir.x.abs() < 0.05 {
                    // Two vertical parallel lines -> exact horizontal spacing!
                    Some(Constraint2D::HorizontalDistance {
                        a: la.start,
                        b: lb.start,
                        dx: b1.x - a1.x,
                    })
                } else {
                    let b2 = self.sketch.points[lb.end.0].pos;
                    let target = if (b1 - a1).length() <= (b2 - a1).length() {
                        lb.start
                    } else {
                        lb.end
                    };
                    let dist = (self.sketch.points[target.0].pos - a1).length();
                    (dist > 1e-4).then_some(Constraint2D::Distance {
                        a: la.start,
                        b: target,
                        dist,
                    })
                }
            }
            PendingDim::Circle(cid) => {
                let r = self.sketch.circles.get(cid)?.radius;
                Some(Constraint2D::Radius {
                    circle: Circle2Id(cid),
                    radius: r,
                })
            }
            PendingDim::Arc(aid) => {
                let arc = *self.sketch.arcs.get(aid)?;
                let cen = self.sketch.points.get(arc.center.0)?.pos;
                let st = self.sketch.points.get(arc.start.0)?.pos;
                let r = (st - cen).length();
                (r > 1e-4).then_some(Constraint2D::Distance {
                    a: arc.center,
                    b: arc.start,
                    dist: r,
                })
            }
            PendingDim::Point(_) => None,
        };

        let con = con_opt?;
        self.push_undo();
        self.sketch.constrain(con);
        let idx = self.sketch.constraints.len() - 1;
        self.dim_anchors.insert(idx, anchor_2d);
        self.selection.clear();
        self.recompute();
        self.open_dim_editor_at(idx, vp, rect);
        Some(idx)
    }

    fn place_dimension_from_click(&mut self, screen_pos: Pos2, cursor_2d: DVec2, vp: &Mat4, rect: Rect) {
        // Phase 2: A dimension is already picked and following the cursor -> either upgrade to a 2-entity dim OR place it!
        if let Some(pending) = self.pending_dim.clone() {
            match pending {
                PendingDim::Point(p1) => {
                    if let Some(p2) = self.hit_point(screen_pos, vp, rect)
                        && p2 != p1
                    {
                        self.pending_dim = Some(PendingDim::TwoPoints { a: p1, b: p2 });
                        self.status_msg = "Move cursor to place Horizontal (ΔX), Vertical (ΔY), or Aligned dimension — click to place".into();
                    } else if let Some(cid) = self.hit_circle(screen_pos, vp, rect) {
                        let c_pid = self.sketch.circles[cid].center.0;
                        if c_pid != p1 {
                            self.pending_dim = Some(PendingDim::TwoPoints { a: p1, b: c_pid });
                            self.status_msg = "Move cursor to place Point-to-Center dimension — click to place".into();
                        }
                    } else {
                        self.status_msg = "Click a 2nd point or circle center (Esc cancels)".into();
                    }
                    return;
                }
                PendingDim::Line(l1) => {
                    // Clicking a 2nd distinct line seamlessly upgrades to Angle or Parallel Line Spacing!
                    if let Some(l2) = self.hit_line(screen_pos, vp, rect)
                        && l2 != l1
                    {
                        let la = self.sketch.lines[l1];
                        let lb = self.sketch.lines[l2];
                        let d1 = (self.sketch.points[la.end.0].pos - self.sketch.points[la.start.0].pos).normalize();
                        let d2 = (self.sketch.points[lb.end.0].pos - self.sketch.points[lb.start.0].pos).normalize();
                        if cross2(d1, d2).abs() < 0.03 {
                            self.pending_dim = Some(PendingDim::TwoLinesParallel { l1, l2 });
                            self.status_msg = "Move cursor to place Parallel Line Spacing — click to place".into();
                        } else {
                            self.pending_dim = Some(PendingDim::TwoLinesAngle { l1, l2 });
                            self.status_msg = "Move cursor to choose Angle quadrant — click to place".into();
                        }
                        return;
                    }
                    self.commit_pending_dimension(cursor_2d, vp, rect);
                    return;
                }
                PendingDim::TwoPoints { .. }
                | PendingDim::TwoLinesAngle { .. }
                | PendingDim::TwoLinesParallel { .. }
                | PendingDim::Circle(_)
                | PendingDim::Arc(_) => {
                    self.commit_pending_dimension(cursor_2d, vp, rect);
                    return;
                }
            }
        }

        // Phase 1: No pending dimension yet -> Edit existing pill OR pick Point / Circle / Arc / Line!
        if let Some(ci) = self.hit_dimension_callout(screen_pos, vp, rect) {
            self.open_dim_editor_at(ci, vp, rect);
            return;
        }
        // Check Points FIRST so clicking rectangle corners / circle centers cleanly starts 2-Point Distance!
        if let Some(pid) = self.hit_point(screen_pos, vp, rect) {
            self.selection.clear();
            self.selection.points.push(pid);
            self.pending_dim = Some(PendingDim::Point(pid));
            self.status_msg = "Point 1 picked — click a 2nd point or circle center".into();
            return;
        }
        if let Some(cid) = self.hit_circle(screen_pos, vp, rect) {
            self.selection.clear();
            self.selection.circles.push(cid);
            self.pending_dim = Some(PendingDim::Circle(cid));
            self.status_msg = "Move cursor to position Radius / Diameter leader — click to place".into();
            return;
        }
        if let Some(aid) = self.hit_arc(screen_pos, vp, rect) {
            self.selection.clear();
            self.selection.arcs.push(aid);
            self.pending_dim = Some(PendingDim::Arc(aid));
            self.status_msg = "Move cursor to position Arc Radius leader — click to place".into();
            return;
        }
        if let Some(lid) = self.hit_line(screen_pos, vp, rect) {
            self.selection.clear();
            self.selection.lines.push(lid);
            self.pending_dim = Some(PendingDim::Line(lid));
            self.status_msg = "Move cursor & click to place Length, or click a 2nd line for Angle / Spacing".into();
        }
    }

    fn open_dim_editor(&mut self, ci: usize) {
        if let Some(val) = constraint_numeric_display(&self.sketch.constraints[ci]) {
            self.editing_constraint = Some(ci);
            self.editing_dim_text = if let Some(expr) = self.dim_exprs.get(&ci) {
                format!("={expr}")
            } else {
                format!("{val:.3}")
            };
            self.focus_dim_input = true;
            self.selection.constraint = Some(ci);
        }
    }

    fn open_dim_editor_at(&mut self, ci: usize, vp: &Mat4, rect: Rect) {
        self.open_dim_editor(ci);
        self.editing_dim_screen_pos = self
            .resolved_dim_anchor(ci)
            .and_then(|p2| project_to_screen(self.to_world(p2), vp, rect))
            .map(|(sp, _)| sp);
    }

    pub fn commit_dim_edit(&mut self, formulas: &FormulaSheetState) {
        let Some(ci) = self.editing_constraint else {
            return;
        };
        if ci >= self.sketch.constraints.len() {
            self.editing_constraint = None;
            return;
        }
        let raw = self.editing_dim_text.trim().to_string();
        if raw.is_empty() {
            self.editing_constraint = None;
            return;
        }
        // Support diameter shorthand (`Ø10`, `d10`, `D10`) when editing a Circle Radius dimension!
        let is_radius = matches!(self.sketch.constraints[ci], Constraint2D::Radius { .. });
        let (effective_raw, div_by_2) = if is_radius {
            if let Some(rest) = raw
                .strip_prefix('Ø')
                .or_else(|| raw.strip_prefix('ø'))
                .or_else(|| raw.strip_prefix('D'))
                .or_else(|| raw.strip_prefix('d'))
            {
                let trimmed = rest.trim();
                if trimmed.parse::<f64>().is_ok() {
                    (trimmed.to_string(), true)
                } else {
                    (raw.clone(), false)
                }
            } else {
                (raw.clone(), false)
            }
        } else {
            (raw.clone(), false)
        };
        let is_formula = effective_raw.starts_with('=') || effective_raw.parse::<f64>().is_err();
        let (val, bound_expr) = if is_formula {
            let cleaned = effective_raw.trim_start_matches('=').trim().to_string();
            match formulas.eval_expr(&cleaned) {
                Ok(v) => (v, Some(cleaned)),
                Err(e) => {
                    self.status_msg = format!("Invalid fx dimension '{raw}': {e}");
                    return;
                }
            }
        } else {
            match effective_raw.parse::<f64>() {
                Ok(v) if v.is_finite() => (if div_by_2 { v * 0.5 } else { v }, None),
                _ => {
                    self.status_msg = format!("Invalid numeric dimension '{raw}'");
                    return;
                }
            }
        };

        self.push_undo();
        if let Err(e) = apply_constraint_numeric_value(&mut self.sketch.constraints[ci], val) {
            self.undo_stack.pop();
            self.status_msg = e;
            return;
        }
        if let Some(expr) = bound_expr {
            self.dim_exprs.insert(ci, expr.clone());
            self.status_msg = format!("Bound Smart Dimension = {expr} → {val:.3}");
        } else {
            self.dim_exprs.remove(&ci);
            self.status_msg = if div_by_2 {
                format!("Solved sketch with Ø{:.3} (R {val:.3})", val * 2.0)
            } else {
                format!("Solved sketch with updated dimension = {val:.3}")
            };
        }
        self.editing_constraint = None;
        self.editing_dim_screen_pos = None;
        self.recompute();
    }

    // ===================== Direct Numeric Typed Input While Drawing =====================

    fn commit_typed_input(&mut self) -> bool {
        let raw = self.typed_input.trim().to_string();
        if raw.is_empty() || self.tool_pts.is_empty() {
            return false;
        }
        let anchor = *self.tool_pts.last().unwrap();
        let cursor = self.hover_snap.as_ref().map(|s| s.pos).unwrap_or(anchor + DVec2::new(1.0, 0.0));
        match self.tool {
            SketchTool::Line => {
                if let Ok(len) = raw.parse::<f64>()
                    && len > 1e-4
                {
                    let dir = if (cursor - anchor).length() > 1e-5 {
                        (cursor - anchor).normalize()
                    } else {
                        DVec2::new(1.0, 0.0)
                    };
                    let target = anchor + dir * len;
                    let auto_h = dir.y.abs() < 1e-4;
                    let auto_v = dir.x.abs() < 1e-4;
                    let from_id = *self.tool_pt_ids.last().unwrap_or(&None);
                    self.commit_line_segment(anchor, from_id, target, None, auto_h, auto_v);
                    // Also add exact length constraint automatically!
                    if let Some(last_line) = self.sketch.lines.last().copied() {
                        self.sketch.constrain(Constraint2D::Distance {
                            a: last_line.start,
                            b: last_line.end,
                            dist: len,
                        });
                        self.recompute();
                    }
                    return true;
                }
            }
            SketchTool::Circle => {
                if let Ok(r) = raw.parse::<f64>()
                    && r > 1e-4
                {
                    let cid_pt = self.tool_pt_ids.first().copied().flatten();
                    self.commit_circle(anchor, cid_pt, r);
                    if !self.sketch.circles.is_empty() {
                        let cid = Circle2Id(self.sketch.circles.len() - 1);
                        self.sketch.constrain(Constraint2D::Radius { circle: cid, radius: r });
                        self.recompute();
                    }
                    return true;
                }
            }
            SketchTool::RectCorner | SketchTool::RectCenter => {
                let parts: Vec<f64> = raw
                    .split([',', 'x', 'X', ' '])
                    .filter_map(|s| s.trim().parse::<f64>().ok())
                    .filter(|v| v.abs() > 1e-4)
                    .collect();
                if let Some(&w) = parts.first() {
                    let h = parts.get(1).copied().unwrap_or(w);
                    let sx = if cursor.x < anchor.x { -1.0 } else { 1.0 };
                    let sy = if cursor.y < anchor.y { -1.0 } else { 1.0 };
                    let centered = self.tool == SketchTool::RectCenter;
                    let p1 = if centered {
                        anchor + DVec2::new(w.abs() * 0.5, h.abs() * 0.5)
                    } else {
                        anchor + DVec2::new(w.abs() * sx, h.abs() * sy)
                    };
                    self.commit_rectangle(anchor, p1, centered);
                    return true;
                }
            }
            _ => {}
        }
        false
    }

    // ===================== Viewport Input & Keyboard Handling =====================

    /// Processes keyboard shortcuts while Sketch Mode is active.
    pub fn handle_keyboard(&mut self, ctx: &egui::Context) -> bool {
        if !self.open {
            return false;
        }
        if self.editing_constraint.is_some() {
            if ctx.input(|i| i.key_pressed(egui::Key::Escape)) {
                self.editing_constraint = None;
            }
            return true;
        }
        if ctx.egui_wants_keyboard_input() {
            return false;
        }

        let (mods, events) = ctx.input(|i| (i.modifiers, i.events.clone()));
        for ev in events {
            if let egui::Event::Text(txt) = &ev
                && !self.tool_pts.is_empty()
                && !mods.ctrl
                && !mods.alt
            {
                for ch in txt.chars() {
                    if ch.is_ascii_digit() || matches!(ch, '.' | ',' | '-' | 'x' | 'X') {
                        self.typed_input.push(ch);
                    }
                }
                continue;
            }
            let egui::Event::Key { key, pressed: true, .. } = ev else {
                continue;
            };
            if mods.ctrl && key == egui::Key::Z {
                self.undo();
                continue;
            }
            if mods.ctrl && key == egui::Key::Y {
                self.redo();
                continue;
            }
            if mods.ctrl && key == egui::Key::A {
                self.select_all();
                continue;
            }
            if mods.ctrl && key == egui::Key::C {
                self.copy_selected();
                continue;
            }
            if mods.ctrl && key == egui::Key::V {
                let off = DVec2::new(0.6, 0.6);
                self.paste_clipboard(off);
                continue;
            }
            if mods.ctrl && key == egui::Key::D {
                self.duplicate_selected(DVec2::new(0.6, 0.6));
                continue;
            }
            match key {
                egui::Key::Escape => {
                    if !self.tool_pts.is_empty()
                        || self.pending_dim.is_some()
                        || self.drag.is_some()
                        || self.marquee_drag.is_some()
                    {
                        self.cancel_active_tool();
                    } else if self.tool != SketchTool::Select {
                        self.set_tool(SketchTool::Select);
                    } else {
                        self.selection.clear();
                        self.selected_profiles.clear();
                    }
                }
                egui::Key::Enter => {
                    if self.tool == SketchTool::Spline && self.tool_pts.len() >= 2 {
                        self.commit_spline(false);
                    } else if self.tool == SketchTool::LinearPattern {
                        self.apply_linear_pattern();
                    } else if self.tool == SketchTool::CircularPattern {
                        self.apply_circular_pattern();
                    } else if !self.commit_typed_input() {
                        self.cancel_active_tool();
                    }
                }
                egui::Key::Backspace if !self.typed_input.is_empty() => {
                    self.typed_input.pop();
                }
                egui::Key::Delete | egui::Key::Backspace => {
                    self.delete_selected();
                }
                egui::Key::V => self.set_tool(SketchTool::Select),
                egui::Key::L => self.set_tool(SketchTool::Line),
                egui::Key::R => self.set_tool(SketchTool::RectCorner),
                egui::Key::C => self.set_tool(SketchTool::Circle),
                egui::Key::A => self.set_tool(SketchTool::Arc3Pt),
                egui::Key::B => self.set_tool(SketchTool::Spline),
                egui::Key::S => self.set_tool(SketchTool::Slot),
                egui::Key::P => self.set_tool(SketchTool::Polygon),
                egui::Key::F => self.set_tool(SketchTool::Fillet),
                egui::Key::T => self.set_tool(SketchTool::Trim),
                egui::Key::E => self.set_tool(SketchTool::Extend),
                egui::Key::I => self.set_tool(SketchTool::Split),
                egui::Key::O => self.set_tool(SketchTool::Offset),
                egui::Key::U => self.set_tool(SketchTool::Project),
                egui::Key::M => {
                    self.apply_mirror_entities();
                }
                egui::Key::D => self.set_tool(SketchTool::Dimension),
                egui::Key::X => self.apply_constraint_kind("constr"),
                egui::Key::H if self.tool == SketchTool::Select => self.apply_constraint_kind("H"),
                egui::Key::N => self.request_look_at = true,
                _ => {}
            }
        }
        true
    }

    /// Handles pointer hover, clicking, 3D edge/face projection, and live GCS dragging directly on the 3D viewport!
    pub fn handle_viewport_interaction(
        &mut self,
        ctx: &egui::Context,
        doc: &StudioDoc,
        cam: &Camera,
        vp: &Mat4,
        rect: Rect,
        resp: &egui::Response,
    ) {
        if !self.open {
            return;
        }
        let mods = ctx.input(|i| i.modifiers);
        let ptr_pos = ctx.pointer_hover_pos().or_else(|| resp.interact_pointer_pos());
        self.hover_screen = ptr_pos;

        let raw_2d = ptr_pos.and_then(|pos| {
            let (ro, rd) = cam.ray(rect, pos);
            self.ray_to_2d(ro, rd)
        });
        self.hover_snap = match (raw_2d, ptr_pos) {
            (Some(r2), Some(sp)) => Some(self.snap_cursor(r2, sp, vp, rect, mods.alt)),
            _ => None,
        };

        // Live 3D edge/curve/face projection hover preview when Project (`U`) tool is active
        self.hover_project_segs.clear();
        if self.tool == SketchTool::Project
            && let Some(sp) = ptr_pos
        {
            if let Some((bid, ei)) = pick_edge(doc, cam, vp, rect, sp) {
                if let Some(b) = doc.bodies.iter().find(|x| x.id == bid)
                    && let Some(em) = b.cache.edges_meta.iter().find(|e| e.edge_index == ei)
                {
                    self.hover_project_segs
                        .push((self.project_world_pt(em.start), self.project_world_pt(em.end)));
                }
            } else if let Some(bid) = pick_curve_body(doc, vp, rect, sp) {
                if let Some(b) = doc.bodies.iter().find(|x| x.id == bid) {
                    for &[a3, b3] in &b.cache.edge_lines {
                        self.hover_project_segs
                            .push((self.project_world_pt(a3), self.project_world_pt(b3)));
                    }
                }
            } else if let Some((bid, fi)) = pick_surface(doc, cam, rect, sp)
                && fi >= 0
            {
                for (a3, b3) in collect_3d_face_segments(doc, bid, fi as usize) {
                    self.hover_project_segs
                        .push((self.project_world_pt(a3), self.project_world_pt(b3)));
                }
            }
        }

        // Right-click commits open Spline, finishes active polyline chain / pending dimension / marquee, or returns to Select tool
        if resp.clicked_by(egui::PointerButton::Secondary) {
            if self.tool == SketchTool::Spline && self.tool_pts.len() >= 2 {
                self.commit_spline(false);
            } else if !self.tool_pts.is_empty() || self.pending_dim.is_some() || self.marquee_drag.is_some() {
                self.cancel_active_tool();
            } else if self.tool != SketchTool::Select {
                self.set_tool(SketchTool::Select);
            }
            return;
        }

        // Keep inline dimension editor smoothly anchored next to the edited dimension on pan/zoom
        if let Some(ci) = self.editing_constraint {
            self.editing_dim_screen_pos = self
                .resolved_dim_anchor(ci)
                .and_then(|p2| project_to_screen(self.to_world(p2), vp, rect))
                .map(|(sp, _)| sp);
        }

        // Select & Dimension tools: drag placed dimension callouts smoothly to reposition them;
        // in Select mode also drag vertices/lines/circle rims with live GCS solving, or LMB-drag
        // on empty canvas (or Shift+drag anywhere) for Marquee Box Selection (L→R Window, R→L Crossing)!
        if matches!(self.tool, SketchTool::Select | SketchTool::Dimension) {
            if resp.drag_started_by(egui::PointerButton::Primary)
                && !mods.alt
                && let Some(sp) = resp.interact_pointer_pos()
            {
                let origin = ctx
                    .input(|i| i.pointer.press_origin())
                    .unwrap_or(sp);
                if self.pending_dim.is_none()
                    && !mods.shift
                    && let Some(ci) = self.hit_dimension_callout(origin, vp, rect)
                {
                    self.drag = Some(SketchDrag::DimensionAnchor { ci });
                    self.selection.clear();
                    self.selection.constraint = Some(ci);
                } else if self.tool == SketchTool::Select {
                    if !mods.shift
                        && self.is_hit_in_multi_selection(origin, vp, rect)
                        && let Some(r2) = {
                            let (ro, rd) = cam.ray(rect, origin);
                            self.ray_to_2d(ro, rd).or(raw_2d)
                        }
                    {
                        let pids = self.selection_free_points();
                        if !pids.is_empty() {
                            self.push_undo();
                            let orig_points: Vec<(usize, DVec2)> = pids
                                .into_iter()
                                .map(|pid| (pid, self.sketch.points[pid].pos))
                                .collect();
                            self.drag = Some(SketchDrag::MultiSelection {
                                start_cursor: r2,
                                orig_points,
                            });
                        }
                    } else if !mods.shift
                        && let Some(pid) = self.hit_point(origin, vp, rect)
                        && pid > 0
                    {
                        self.push_undo();
                        self.drag = Some(SketchDrag::Point {
                            pid,
                            was_fixed: self.sketch.points[pid].fixed,
                        });
                        self.selection.clear();
                        self.selection.points.push(pid);
                    } else if !mods.shift
                        && let Some(cid) = self.hit_circle(origin, vp, rect)
                    {
                        self.push_undo();
                        self.drag = Some(SketchDrag::CircleRim { cid });
                        self.selection.clear();
                        self.selection.circles.push(cid);
                    } else if !mods.shift
                        && let Some(lid) = self.hit_line(origin, vp, rect)
                        && let Some(r2) = {
                            let (ro, rd) = cam.ray(rect, origin);
                            self.ray_to_2d(ro, rd).or(raw_2d)
                        }
                    {
                        let l = self.sketch.lines[lid];
                        self.push_undo();
                        self.drag = Some(SketchDrag::Line {
                            lid,
                            start_cursor: r2,
                            orig_a: self.sketch.points[l.start.0].pos,
                            orig_b: self.sketch.points[l.end.0].pos,
                        });
                        self.selection.clear();
                        self.selection.lines.push(lid);
                    } else {
                        // Empty canvas (or Shift+drag): start 2D Marquee Box Selection!
                        self.marquee_drag = Some((origin, sp));
                    }
                }
            }
            if let Some((a, cur_b)) = self.marquee_drag {
                if resp.drag_stopped_by(egui::PointerButton::Primary)
                    || !ctx.input(|i| i.pointer.primary_down())
                {
                    let end = ptr_pos.unwrap_or(cur_b);
                    self.marquee_drag = None;
                    if (end - a).length() >= 4.0 {
                        self.select_in_marquee(vp, rect, a, end, mods.shift);
                    } else if !mods.shift {
                        self.selection.clear();
                    }
                } else if resp.dragged_by(egui::PointerButton::Primary)
                    && let Some(cur) = ptr_pos
                {
                    self.marquee_drag = Some((a, cur));
                }
            }
            if resp.dragged_by(egui::PointerButton::Primary)
                && let Some(drag) = self.drag.clone()
            {
                match drag {
                    SketchDrag::DimensionAnchor { ci } => {
                        if let Some(r2) = raw_2d {
                            self.dim_anchors.insert(ci, r2);
                        }
                    }
                    SketchDrag::Point { pid, was_fixed } => {
                        if let Some(snap) = self.hover_snap.clone()
                            && pid < self.sketch.points.len()
                        {
                            self.sketch.points[pid].pos = snap.pos;
                            self.sketch.points[pid].fixed = true;
                            let trial = self.sketch.clone();
                            let cfg = SolverConfig {
                                max_iterations: 40,
                                residual_tol: 1e-8,
                                step_tol: 1e-10,
                                initial_lambda: 1e-3,
                            };
                            if !self.sketch.solve(cfg).converged {
                                self.sketch = trial;
                                self.sketch.points[pid].fixed = was_fixed;
                                let _ = self.sketch.solve(cfg);
                            } else {
                                self.sketch.points[pid].fixed = was_fixed;
                            }
                            self.recompute();
                        }
                    }
                    SketchDrag::CircleRim { cid } => {
                        if let Some(snap) = self.hover_snap.clone()
                            && cid < self.sketch.circles.len()
                        {
                            let cen = self.sketch.points[self.sketch.circles[cid].center.0].pos;
                            let r = (snap.pos - cen).length().max(0.05);
                            self.sketch.circles[cid].radius = r;
                            self.recompute();
                        }
                    }
                    SketchDrag::Line {
                        lid,
                        start_cursor,
                        orig_a,
                        orig_b,
                    } => {
                        if let Some(snap) = self.hover_snap.clone()
                            && lid < self.sketch.lines.len()
                        {
                            let delta = snap.pos - start_cursor;
                            let l = self.sketch.lines[lid];
                            if !self.sketch.points[l.start.0].fixed {
                                self.sketch.points[l.start.0].pos = orig_a + delta;
                            }
                            if !self.sketch.points[l.end.0].fixed {
                                self.sketch.points[l.end.0].pos = orig_b + delta;
                            }
                            self.recompute();
                        }
                    }
                    SketchDrag::MultiSelection {
                        start_cursor,
                        orig_points,
                    } => {
                        if let Some(snap) = self.hover_snap.clone() {
                            let delta = snap.pos - start_cursor;
                            for (pid, orig) in orig_points {
                                if pid < self.sketch.points.len() && !self.sketch.points[pid].fixed {
                                    self.sketch.points[pid].pos = orig + delta;
                                }
                            }
                            self.recompute();
                        }
                    }
                }
            }
            if resp.drag_stopped_by(egui::PointerButton::Primary) {
                self.drag = None;
            }
        }

        // Primary click handling for all tools
        if resp.clicked_by(egui::PointerButton::Primary)
            && !mods.alt
            && let (Some(sp), Some(snap)) = (resp.interact_pointer_pos(), self.hover_snap.clone())
        {
            match self.tool {
                SketchTool::Select => {
                    if let Some(ci) = self.hit_dimension_callout(sp, vp, rect) {
                        self.open_dim_editor_at(ci, vp, rect);
                        return;
                    }
                    if let Some(ci) = self.hit_constraint_glyph(sp, vp, rect) {
                        self.selection.clear();
                        self.selection.constraint = Some(ci);
                        let desc = self
                            .sketch
                            .constraints
                            .get(ci)
                            .map(constraint_description)
                            .unwrap_or("Constraint");
                        self.status_msg = format!(
                            "Selected Constraint #{}: {desc} — press Delete to remove",
                            ci + 1
                        );
                        return;
                    }
                    if !mods.shift {
                        self.selection.clear();
                    }
                    if let Some(pid) = self.hit_point(sp, vp, rect) {
                        toggle_vec(&mut self.selection.points, pid);
                    } else if let Some(lid) = self.hit_line(sp, vp, rect) {
                        toggle_vec(&mut self.selection.lines, lid);
                    } else if let Some(cid) = self.hit_circle(sp, vp, rect) {
                        toggle_vec(&mut self.selection.circles, cid);
                    } else if let Some(aid) = self.hit_arc(sp, vp, rect) {
                        toggle_vec(&mut self.selection.arcs, aid);
                    } else if let Some(sid) = self.hit_spline(sp, vp, rect) {
                        toggle_vec(&mut self.selection.splines, sid);
                    } else if let Some(p2) = raw_2d
                        && let Some(prof_idx) = self.hit_profile_region(p2)
                    {
                        if !mods.shift {
                            if self.selected_profiles.len() == 1
                                && self.selected_profiles.contains(&prof_idx)
                            {
                                self.selected_profiles.clear();
                            } else {
                                self.selected_profiles.clear();
                                self.selected_profiles.insert(prof_idx);
                            }
                        } else if !self.selected_profiles.remove(&prof_idx) {
                            self.selected_profiles.insert(prof_idx);
                        }
                        if self.selected_profiles.is_empty() {
                            self.status_msg = format!(
                                "All {} closed profile region(s) active for 3D Finish",
                                self.profiles.len()
                            );
                        } else {
                            self.status_msg = format!(
                                "Picked {}/{} closed profile region(s) for selective 3D Extrude/Cut (Shift+Click to add)",
                                self.selected_profiles.len(),
                                self.profiles.len()
                            );
                        }
                    } else if !mods.shift {
                        self.selection.clear();
                        self.selected_profiles.clear();
                    }
                }
                SketchTool::Line => {
                    if let Some(&prev) = self.tool_pts.last() {
                        let prev_id = *self.tool_pt_ids.last().unwrap_or(&None);
                        self.commit_line_segment(
                            prev,
                            prev_id,
                            snap.pos,
                            snap.point_id,
                            snap.auto_h,
                            snap.auto_v,
                        );
                    } else {
                        self.tool_pts.push(snap.pos);
                        self.tool_pt_ids.push(snap.point_id);
                        self.chain_start_pid = snap.point_id;
                    }
                }
                SketchTool::RectCorner | SketchTool::RectCenter => {
                    if let Some(&p0) = self.tool_pts.first() {
                        self.commit_rectangle(p0, snap.pos, self.tool == SketchTool::RectCenter);
                    } else {
                        self.tool_pts.push(snap.pos);
                        self.tool_pt_ids.push(snap.point_id);
                    }
                }
                SketchTool::Circle => {
                    if let Some(&cen) = self.tool_pts.first() {
                        let cid_pt = self.tool_pt_ids.first().copied().flatten();
                        self.commit_circle(cen, cid_pt, (snap.pos - cen).length());
                    } else {
                        self.tool_pts.push(snap.pos);
                        self.tool_pt_ids.push(snap.point_id);
                    }
                }
                SketchTool::Arc3Pt => {
                    if self.tool_pts.len() < 2 {
                        self.tool_pts.push(snap.pos);
                        self.tool_pt_ids.push(snap.point_id);
                    } else {
                        let p0 = self.tool_pts[0];
                        let p1 = self.tool_pts[1];
                        let id0 = self.tool_pt_ids[0];
                        let id1 = self.tool_pt_ids[1];
                        self.commit_arc_3pt(p0, id0, p1, id1, snap.pos);
                    }
                }
                SketchTool::Spline => {
                    // Clicking back on start point closes the spline into a smooth periodic loop!
                    if self.tool_pts.len() >= 3
                        && (snap.pos - self.tool_pts[0]).length() < 0.22
                    {
                        self.commit_spline(true);
                    } else {
                        self.tool_pts.push(snap.pos);
                        self.tool_pt_ids.push(snap.point_id);
                        self.status_msg = format!(
                            "Spline: {} pt(s) — click next point, click start to close, or Enter/RMB to finish open",
                            self.tool_pts.len()
                        );
                    }
                }
                SketchTool::Slot => {
                    if self.tool_pts.len() < 2 {
                        self.tool_pts.push(snap.pos);
                        self.tool_pt_ids.push(snap.point_id);
                    } else {
                        let c1 = self.tool_pts[0];
                        let c2 = self.tool_pts[1];
                        let half_w = dist_point_to_line_2d(snap.pos, c1, c2).max(0.15);
                        self.commit_slot(c1, c2, half_w);
                    }
                }
                SketchTool::Polygon => {
                    if let Some(&cen) = self.tool_pts.first() {
                        self.commit_polygon(cen, snap.pos);
                    } else {
                        self.tool_pts.push(snap.pos);
                        self.tool_pt_ids.push(snap.point_id);
                    }
                }
                SketchTool::Fillet => {
                    if let Some(pid) = self.hit_point(sp, vp, rect) {
                        self.apply_corner_fillet(pid, self.fillet_r);
                    } else {
                        self.status_msg = "Click directly on a corner vertex shared by 2 lines".into();
                    }
                }
                SketchTool::Chamfer => {
                    if let Some(pid) = self.hit_point(sp, vp, rect) {
                        self.apply_corner_chamfer(pid, self.chamfer_dist);
                    } else {
                        self.status_msg = "Click directly on a corner vertex shared by 2 lines".into();
                    }
                }
                SketchTool::Trim => {
                    self.apply_trim_at(snap.pos, sp, vp, rect);
                }
                SketchTool::Extend => {
                    let pos_2d = raw_2d.unwrap_or(snap.pos);
                    self.apply_extend_at(pos_2d, sp, vp, rect);
                }
                SketchTool::Split => {
                    let pos_2d = raw_2d.unwrap_or(snap.pos);
                    self.apply_split_at(pos_2d, sp, vp, rect);
                }
                SketchTool::Offset => {
                    self.apply_offset_profile(Some(snap.pos));
                }
                SketchTool::Project => {
                    if let Some((bid, ei)) = pick_edge(doc, cam, vp, rect, sp) {
                        self.project_3d_edge_from_doc(doc, bid, ei);
                    } else if let Some(bid) = pick_curve_body(doc, vp, rect, sp) {
                        self.project_3d_curve_from_doc(doc, bid);
                    } else if let Some((bid, fi)) = pick_surface(doc, cam, rect, sp)
                        && fi >= 0
                    {
                        self.project_3d_face_from_doc(doc, bid, fi as usize);
                    } else {
                        self.status_msg = "Click directly on a 3D solid edge, curve, or planar face to project".into();
                    }
                }
                SketchTool::LinearPattern | SketchTool::CircularPattern => {}
                SketchTool::Dimension => {
                    let pos_2d = raw_2d.unwrap_or(snap.pos);
                    self.place_dimension_from_click(sp, pos_2d, vp, rect);
                }
            }
        }
    }

    // ===================== On-Viewport 3D-Projected Painting =====================

    /// Paints the entire live 2D sketch (grid, axes, face reference edges, shaded closed profiles,
    /// sketch curves, points, constraint glyphs, dimension callouts, snap guides, rubber-band tool
    /// preview, and live cursor coordinate readout) directly over the `wgpu` 3D viewport!
    pub fn paint_viewport_overlay(
        &self,
        painter: &egui::Painter,
        vp: &Mat4,
        rect: Rect,
        theme: &StudioTheme,
    ) {
        if !self.open {
            return;
        }
        let proj = |p: DVec2| -> Option<Pos2> {
            project_to_screen(self.to_world(p), vp, rect).map(|(sp, _)| sp)
        };
        let is_light = theme.mode == ThemeMode::Light;

        // 1. Sketch Plane Grid & Local X/Y Axes
        if self.show_grid {
            let step = self.grid_step.max(0.25);
            let half_ext = (step * 24.0).clamp(5.0, 14.0);
            let minor_col = if is_light {
                Color32::from_rgba_unmultiplied(30, 41, 59, 24)
            } else {
                Color32::from_rgba_unmultiplied(148, 163, 184, 24)
            };
            let major_col = if is_light {
                Color32::from_rgba_unmultiplied(30, 41, 59, 52)
            } else {
                Color32::from_rgba_unmultiplied(148, 163, 184, 52)
            };
            let n_steps = (half_ext / step).round() as i32;
            for k in -n_steps..=n_steps {
                if k == 0 {
                    continue;
                }
                let v = (k as f64) * step;
                let col = if k % 4 == 0 { major_col } else { minor_col };
                if let (Some(a), Some(b)) = (proj(DVec2::new(v, -half_ext)), proj(DVec2::new(v, half_ext))) {
                    painter.line_segment([a, b], Stroke::new(1.0, col));
                }
                if let (Some(a), Some(b)) = (proj(DVec2::new(-half_ext, v)), proj(DVec2::new(half_ext, v))) {
                    painter.line_segment([a, b], Stroke::new(1.0, col));
                }
            }
            // Local X (red) and Y (green) sketch axes
            if let (Some(a), Some(b)) = (proj(DVec2::new(-half_ext, 0.0)), proj(DVec2::new(half_ext, 0.0))) {
                painter.line_segment([a, b], Stroke::new(1.4, Color32::from_rgba_unmultiplied(239, 68, 68, 130)));
            }
            if let (Some(a), Some(b)) = (proj(DVec2::new(0.0, -half_ext)), proj(DVec2::new(0.0, half_ext))) {
                painter.line_segment([a, b], Stroke::new(1.4, Color32::from_rgba_unmultiplied(34, 197, 94, 130)));
            }
        }

        // 2. Projected B-Rep Face Boundary Reference Geometry (when sketching on a solid face)
        if let Some(tf) = &self.target_face
            && tf.ref_poly.len() >= 3
        {
            let rpts: Vec<Pos2> = tf
                .ref_poly
                .iter()
                .filter_map(|&[x, y]| proj(DVec2::new(x, y)))
                .collect();
            if rpts.len() >= 3 {
                painter.add(Shape::closed_line(
                    rpts,
                    Stroke::new(1.8, Color32::from_rgba_unmultiplied(251, 191, 36, 175)),
                ));
            }
        }

        // 3. Shaded Translucent Closed Profile Regions (with inner hole cutouts & selective region picking!)
        if self.show_profiles {
            let is_cut = self.target_face.is_some() && !self.face_boss;
            let has_region_pick = !self.selected_profiles.is_empty();
            for (pi, prof) in self.profiles.iter().enumerate() {
                let is_picked = !has_region_pick || self.selected_profiles.contains(&pi);
                let fill_col = if is_picked {
                    if has_region_pick {
                        if is_cut {
                            Color32::from_rgba_unmultiplied(249, 115, 22, 82)
                        } else {
                            Color32::from_rgba_unmultiplied(34, 197, 94, 72)
                        }
                    } else if is_cut {
                        Color32::from_rgba_unmultiplied(249, 115, 22, 46)
                    } else {
                        Color32::from_rgba_unmultiplied(59, 130, 246, 52)
                    }
                } else {
                    Color32::from_rgba_unmultiplied(148, 163, 184, 18)
                };
                let cdt = kernel_brep::constrained_delaunay_2d(&prof.outer, &prof.holes, &[], 1e-6);
                let mut mesh = egui::Mesh::default();
                let mut screen_pts = Vec::with_capacity(cdt.vertices.len());
                let mut all_ok = true;
                for &v2 in &cdt.vertices {
                    if let Some(sp) = proj(v2) {
                        screen_pts.push(sp);
                    } else {
                        all_ok = false;
                        break;
                    }
                }
                if all_ok && !cdt.triangles.is_empty() {
                    for sp in screen_pts {
                        mesh.colored_vertex(sp, fill_col);
                    }
                    for [ia, ib, ic] in cdt.triangles {
                        mesh.add_triangle(ia as u32, ib as u32, ic as u32);
                    }
                    painter.add(Shape::mesh(mesh));
                }
            }
        }

        // Highlight entities referenced by a currently selected constraint glyph
        let (con_pts, con_lines, con_circs) = self
            .selection
            .constraint
            .and_then(|ci| self.sketch.constraints.get(ci))
            .map(constraint_related_entities)
            .unwrap_or_default();

        // Color scheme matching parametric CAD convention (under-constrained = blue, fully constrained = ink/green, conflict = red)
        let normal_col = if !self.solve_report.converged {
            RED
        } else if self.solve_report.estimated_dof_remaining <= 0 && self.has_geometry() {
            if is_light { Color32::from_rgb(15, 23, 42) } else { GREEN }
        } else {
            Color32::from_rgb(56, 189, 248)
        };
        let sel_col = GOLD;
        let constr_col = ORANGE;

        // 4. Sketch Lines
        for (i, line) in self.sketch.lines.iter().enumerate() {
            if line.construction && !self.show_construction {
                continue;
            }
            let (Some(pa), Some(pb)) = (
                proj(self.sketch.points[line.start.0].pos),
                proj(self.sketch.points[line.end.0].pos),
            ) else {
                continue;
            };
            let is_sel = self.selection.lines.contains(&i);
            let is_con_hi = con_lines.contains(&i);
            let is_proj = self.projected_lines.contains(&i);
            let proj_col = Color32::from_rgb(192, 132, 252);
            let col = if is_sel {
                sel_col
            } else if is_con_hi {
                TEAL
            } else if is_proj {
                proj_col
            } else if line.construction {
                constr_col
            } else {
                normal_col
            };
            let width = if is_sel || is_con_hi { 3.2 } else if line.construction { 1.5 } else { 2.2 };
            if line.construction {
                draw_dashed_segment(painter, pa, pb, 7.0, 5.0, Stroke::new(width, col));
            } else {
                painter.line_segment([pa, pb], Stroke::new(width, col));
            }
        }

        // 5. Sketch Circles
        for (i, circ) in self.sketch.circles.iter().enumerate() {
            if circ.construction && !self.show_construction {
                continue;
            }
            let cen = self.sketch.points[circ.center.0].pos;
            let is_sel = self.selection.circles.contains(&i);
            let is_con_hi = con_circs.contains(&i);
            let is_proj = self.projected_circles.contains(&i);
            let proj_col = Color32::from_rgb(192, 132, 252);
            let col = if is_sel {
                sel_col
            } else if is_con_hi {
                TEAL
            } else if is_proj {
                proj_col
            } else if circ.construction {
                constr_col
            } else {
                normal_col
            };
            let width = if is_sel || is_con_hi { 3.2 } else if circ.construction { 1.5 } else { 2.2 };
            let segs = 48;
            let pts: Vec<Pos2> = (0..segs)
                .filter_map(|k| {
                    let a = TAU * (k as f64) / (segs as f64);
                    proj(cen + DVec2::new(circ.radius * a.cos(), circ.radius * a.sin()))
                })
                .collect();
            if pts.len() == segs {
                if circ.construction {
                    for k in 0..segs {
                        if k % 2 == 0 {
                            painter.line_segment([pts[k], pts[(k + 1) % segs]], Stroke::new(width, col));
                        }
                    }
                } else {
                    painter.add(Shape::closed_line(pts, Stroke::new(width, col)));
                }
            }
        }

        // 6. Sketch Arcs
        for (i, arc) in self.sketch.arcs.iter().enumerate() {
            let pts: Vec<Pos2> = sample_arc_2d(&self.sketch, arc, 28)
                .into_iter()
                .filter_map(proj)
                .collect();
            if pts.len() >= 2 {
                let is_sel = self.selection.arcs.contains(&i);
                let col = if is_sel { sel_col } else { normal_col };
                painter.add(Shape::line(pts, Stroke::new(if is_sel { 3.0 } else { 2.2 }, col)));
            }
        }

        // 6b. Sketch 2D Cubic B-Splines (with control polygon guide when selected!)
        for (i, sp) in self.sketch.splines.iter().enumerate() {
            if sp.construction && !self.show_construction {
                continue;
            }
            let sampled = self.sketch.sample_spline_2d(Spline2Id(i), 36);
            let pts: Vec<Pos2> = sampled.into_iter().filter_map(proj).collect();
            if pts.len() >= 2 {
                let is_sel = self.selection.splines.contains(&i);
                let col = if is_sel {
                    sel_col
                } else if sp.construction {
                    constr_col
                } else {
                    normal_col
                };
                let w = if is_sel { 3.2 } else if sp.construction { 1.5 } else { 2.3 };
                if sp.closed {
                    painter.add(Shape::closed_line(pts, Stroke::new(w, col)));
                } else {
                    painter.add(Shape::line(pts, Stroke::new(w, col)));
                }
                if is_sel {
                    let ctrl_pts: Vec<Pos2> = sp
                        .control_points
                        .iter()
                        .filter_map(|&pid| self.sketch.points.get(pid.0).and_then(|p| proj(p.pos)))
                        .collect();
                    let hull_stroke = Stroke::new(1.0, Color32::from_rgba_unmultiplied(GOLD.r(), GOLD.g(), GOLD.b(), 140));
                    for seg in ctrl_pts.windows(2) {
                        draw_dashed_segment(painter, seg[0], seg[1], 4.0, 4.0, hull_stroke);
                    }
                }
            }
        }

        // 7. Sketch Points (Origin #0 gets distinct golden crosshair!)
        if self.show_points {
            for (i, pt) in self.sketch.points.iter().enumerate() {
                let Some(sp) = proj(pt.pos) else { continue };
                if i == 0 {
                    painter.circle_stroke(sp, 5.5, Stroke::new(1.5, GOLD));
                    painter.circle_filled(sp, 2.5, GOLD);
                } else {
                    let is_sel = self.selection.points.contains(&i);
                    let is_con_hi = con_pts.contains(&i);
                    let fill = if is_sel {
                        GOLD
                    } else if is_con_hi {
                        TEAL
                    } else if pt.fixed {
                        GREEN
                    } else {
                        Color32::WHITE
                    };
                    let stroke = if is_sel {
                        Stroke::new(2.0, ORANGE)
                    } else if is_con_hi {
                        Stroke::new(2.0, GOLD)
                    } else {
                        Stroke::new(1.3, Color32::from_rgb(15, 23, 42))
                    };
                    painter.circle(sp, if is_sel || is_con_hi { 5.2 } else { 3.8 }, fill, stroke);
                }
            }
        }

        // 8. Constraint Glyphs (`H`, `V`, `⊥`, `∥`, `=`, `T`, `⚓`) & Editable Dimension Callouts
        for (ci, con) in self.sketch.constraints.iter().enumerate() {
            if self.show_constraints
                && let Some((badge, p2)) = constraint_glyph(&self.sketch, con)
                && let Some(sp) = proj(p2)
            {
                let bg = if self.selection.constraint == Some(ci) {
                    GOLD
                } else {
                    Color32::from_rgba_unmultiplied(15, 23, 42, 210)
                };
                let fg = if self.selection.constraint == Some(ci) {
                    Color32::from_rgb(15, 23, 42)
                } else {
                    TEAL
                };
                let r = Rect::from_center_size(sp + Vec2::new(0.0, -12.0), Vec2::new(18.0, 15.0));
                painter.rect_filled(r, CornerRadius::same(3), bg);
                painter.rect_stroke(r, CornerRadius::same(3), Stroke::new(1.0, fg), egui::StrokeKind::Inside);
                painter.text(r.center(), Align2::CENTER_CENTER, badge, egui::FontId::monospace(9.5), fg);
            }
            if self.show_dims
                && let Some(anchor_2d) = self.resolved_dim_anchor(ci)
                && let Some(base_lbl) = constraint_dim_label(con)
            {
                let fx_expr = self.dim_exprs.get(&ci);
                let lbl = if let Some(expr) = fx_expr {
                    format!("fx {base_lbl} (={expr})")
                } else {
                    base_lbl
                };
                let active = self.editing_constraint == Some(ci) || self.selection.constraint == Some(ci);
                paint_sketch_constraint_dim(
                    painter,
                    &self.sketch,
                    con,
                    anchor_2d,
                    &lbl,
                    active,
                    fx_expr.is_some(),
                    false,
                    &proj,
                    theme,
                );
            }
        }

        // 8a. Live Rubber-Band Smart Dimension Placement Preview (ISO extension lines, arrowheads & live value!)
        if self.tool == SketchTool::Dimension
            && let Some(pending) = &self.pending_dim
        {
            let cursor_2d = self
                .hover_snap
                .as_ref()
                .map(|s| s.pos)
                .unwrap_or(DVec2::ZERO);
            paint_pending_dimension_preview(painter, &self.sketch, pending, cursor_2d, &proj, theme);
        }

        // 8b. Live Project 3D hover preview (vivid violet) & 2D Pattern ghost preview (gold dashed)
        if !self.hover_project_segs.is_empty() {
            let proj_hi = Stroke::new(2.8, Color32::from_rgb(216, 180, 254));
            for &(a2, b2) in &self.hover_project_segs {
                if let (Some(sa), Some(sb)) = (proj(a2), proj(b2)) {
                    draw_dashed_segment(painter, sa, sb, 7.0, 3.0, proj_hi);
                }
            }
        }
        if matches!(self.tool, SketchTool::LinearPattern | SketchTool::CircularPattern) {
            let ghost_stroke = Stroke::new(1.4, Color32::from_rgba_unmultiplied(GOLD.r(), GOLD.g(), GOLD.b(), 185));
            let (line_idxs, circ_idxs, arc_idxs) = self.pattern_source_indices();
            if self.tool == SketchTool::LinearPattern {
                let nx = self.pat_nx.clamp(1, 12);
                let ny = self.pat_ny.clamp(1, 12);
                for ix in 0..nx {
                    for iy in 0..ny {
                        if ix == 0 && iy == 0 {
                            continue;
                        }
                        let sh = DVec2::new((ix as f64) * self.pat_dx, (iy as f64) * self.pat_dy);
                        for &li in &line_idxs {
                            if let Some(l) = self.sketch.lines.get(li)
                                && let (Some(sa), Some(sb)) = (
                                    proj(self.sketch.points[l.start.0].pos + sh),
                                    proj(self.sketch.points[l.end.0].pos + sh),
                                )
                            {
                                draw_dashed_segment(painter, sa, sb, 5.0, 4.0, ghost_stroke);
                            }
                        }
                        for &ci in &circ_idxs {
                            if let Some(c) = self.sketch.circles.get(ci) {
                                let cen = self.sketch.points[c.center.0].pos + sh;
                                let pts: Vec<Pos2> = (0..24)
                                    .filter_map(|k| {
                                        let a = TAU * (k as f64) / 24.0;
                                        proj(cen + DVec2::new(c.radius * a.cos(), c.radius * a.sin()))
                                    })
                                    .collect();
                                if pts.len() == 24 {
                                    painter.add(Shape::closed_line(pts, ghost_stroke));
                                }
                            }
                        }
                        for &ai in &arc_idxs {
                            if let Some(arc) = self.sketch.arcs.get(ai) {
                                let pts: Vec<Pos2> = sample_arc_2d(&self.sketch, arc, 16)
                                    .into_iter()
                                    .filter_map(|p| proj(p + sh))
                                    .collect();
                                if pts.len() >= 2 {
                                    painter.add(Shape::line(pts, ghost_stroke));
                                }
                            }
                        }
                    }
                }
            } else {
                let count = self.pat_circ_count.clamp(2, 36);
                let total_deg = self.pat_circ_deg.clamp(15.0, 360.0);
                let center = DVec2::new(self.pat_circ_cx, self.pat_circ_cy);
                if let Some(sc) = proj(center) {
                    painter.circle_stroke(sc, 6.0, Stroke::new(1.6, VIOLET));
                }
                let step_deg = if (total_deg - 360.0).abs() < 1e-4 {
                    360.0 / (count as f64)
                } else {
                    total_deg / ((count - 1) as f64)
                };
                let rot = |p: DVec2, ang: f64| -> DVec2 {
                    let d = p - center;
                    let (s, c) = ang.sin_cos();
                    center + DVec2::new(d.x * c - d.y * s, d.x * s + d.y * c)
                };
                for k in 1..count {
                    let ang = (step_deg * (k as f64)).to_radians();
                    for &li in &line_idxs {
                        if let Some(l) = self.sketch.lines.get(li)
                            && let (Some(sa), Some(sb)) = (
                                proj(rot(self.sketch.points[l.start.0].pos, ang)),
                                proj(rot(self.sketch.points[l.end.0].pos, ang)),
                            )
                        {
                            draw_dashed_segment(painter, sa, sb, 5.0, 4.0, ghost_stroke);
                        }
                    }
                    for &ci in &circ_idxs {
                        if let Some(c) = self.sketch.circles.get(ci) {
                            let cen = rot(self.sketch.points[c.center.0].pos, ang);
                            let pts: Vec<Pos2> = (0..24)
                                .filter_map(|m| {
                                    let a = TAU * (m as f64) / 24.0;
                                    proj(cen + DVec2::new(c.radius * a.cos(), c.radius * a.sin()))
                                })
                                .collect();
                            if pts.len() == 24 {
                                painter.add(Shape::closed_line(pts, ghost_stroke));
                            }
                        }
                    }
                    for &ai in &arc_idxs {
                        if let Some(arc) = self.sketch.arcs.get(ai) {
                            let pts: Vec<Pos2> = sample_arc_2d(&self.sketch, arc, 16)
                                .into_iter()
                                .filter_map(|p| proj(rot(p, ang)))
                                .collect();
                            if pts.len() >= 2 {
                                painter.add(Shape::line(pts, ghost_stroke));
                            }
                        }
                    }
                }
            }
        }

        // 9. Snap Guides, Rubber-Band Tool Preview & Live Cursor Readout
        if let Some(snap) = &self.hover_snap {
            // Dashed H/V alignment inference guides
            for &(from, to, _is_h) in &snap.hv_guides {
                if let (Some(a), Some(b)) = (proj(from), proj(to)) {
                    draw_dashed_segment(painter, a, b, 5.0, 4.0, Stroke::new(1.2, TEAL));
                }
            }

            // Live rubber-band preview for active drawing tool
            let prev_col = if self.construction_mode { ORANGE } else { GOLD };
            let preview_stroke = Stroke::new(2.0, prev_col);
            match self.tool {
                SketchTool::Line if !self.tool_pts.is_empty() => {
                    if let (Some(a), Some(b)) = (proj(*self.tool_pts.last().unwrap()), proj(snap.pos)) {
                        draw_dashed_segment(painter, a, b, 6.0, 4.0, preview_stroke);
                    }
                }
                SketchTool::RectCorner | SketchTool::RectCenter if !self.tool_pts.is_empty() => {
                    let p0 = self.tool_pts[0];
                    let p1 = snap.pos;
                    let (x0, x1, y0, y1) = if self.tool == SketchTool::RectCenter {
                        let hx = (p1.x - p0.x).abs();
                        let hy = (p1.y - p0.y).abs();
                        (p0.x - hx, p0.x + hx, p0.y - hy, p0.y + hy)
                    } else {
                        (p0.x.min(p1.x), p0.x.max(p1.x), p0.y.min(p1.y), p0.y.max(p1.y))
                    };
                    let corners: Vec<Pos2> = [
                        DVec2::new(x0, y0),
                        DVec2::new(x1, y0),
                        DVec2::new(x1, y1),
                        DVec2::new(x0, y1),
                    ]
                    .into_iter()
                    .filter_map(proj)
                    .collect();
                    if corners.len() == 4 {
                        painter.add(Shape::closed_line(corners, preview_stroke));
                    }
                }
                SketchTool::Circle if !self.tool_pts.is_empty() => {
                    let cen = self.tool_pts[0];
                    let r = (snap.pos - cen).length();
                    let pts: Vec<Pos2> = (0..40)
                        .filter_map(|k| {
                            let a = TAU * (k as f64) / 40.0;
                            proj(cen + DVec2::new(r * a.cos(), r * a.sin()))
                        })
                        .collect();
                    if pts.len() == 40 {
                        painter.add(Shape::closed_line(pts, preview_stroke));
                    }
                    if let (Some(a), Some(b)) = (proj(cen), proj(snap.pos)) {
                        draw_dashed_segment(painter, a, b, 4.0, 4.0, Stroke::new(1.2, TEAL));
                    }
                }
                SketchTool::Arc3Pt if self.tool_pts.len() == 1 => {
                    if let (Some(a), Some(b)) = (proj(self.tool_pts[0]), proj(snap.pos)) {
                        draw_dashed_segment(painter, a, b, 5.0, 4.0, preview_stroke);
                    }
                }
                SketchTool::Arc3Pt if self.tool_pts.len() == 2 => {
                    let p0 = self.tool_pts[0];
                    let p1 = self.tool_pts[1];
                    if let Some((cen, r, ccw)) = circle_through_3_points(p0, snap.pos, p1) {
                        let pts: Vec<Pos2> = sample_arc_points(cen, p0, p1, r, ccw, 28)
                            .into_iter()
                            .filter_map(proj)
                            .collect();
                        if pts.len() >= 2 {
                            painter.add(Shape::line(pts, preview_stroke));
                        }
                    }
                }
                SketchTool::Slot if self.tool_pts.len() == 1 => {
                    if let (Some(a), Some(b)) = (proj(self.tool_pts[0]), proj(snap.pos)) {
                        draw_dashed_segment(painter, a, b, 5.0, 4.0, Stroke::new(1.5, ORANGE));
                    }
                }
                SketchTool::Slot if self.tool_pts.len() == 2 => {
                    let c1 = self.tool_pts[0];
                    let c2 = self.tool_pts[1];
                    let r = dist_point_to_line_2d(snap.pos, c1, c2).max(0.15);
                    let dc = c2 - c1;
                    if dc.length_squared() > 1e-10 {
                        let d = dc.normalize();
                        let n = DVec2::new(-d.y, d.x);
                        let a = c1 + n * r;
                        let b = c2 + n * r;
                        let c = c2 - n * r;
                        let dd = c1 - n * r;
                        let mut loop_pts = vec![a, b];
                        loop_pts.extend(sample_arc_points(c2, b, c, r, false, 14));
                        loop_pts.push(dd);
                        loop_pts.extend(sample_arc_points(c1, dd, a, r, false, 14));
                        let sp: Vec<Pos2> = loop_pts.into_iter().filter_map(proj).collect();
                        if sp.len() >= 4 {
                            painter.add(Shape::closed_line(sp, preview_stroke));
                        }
                    }
                }
                SketchTool::Polygon if !self.tool_pts.is_empty() => {
                    let cen = self.tool_pts[0];
                    let r = (snap.pos - cen).length();
                    let base = (snap.pos.y - cen.y).atan2(snap.pos.x - cen.x);
                    let n = self.poly_sides.clamp(3, 12);
                    let pts: Vec<Pos2> = (0..n)
                        .filter_map(|k| {
                            let a = base + TAU * (k as f64) / (n as f64);
                            proj(cen + DVec2::new(r * a.cos(), r * a.sin()))
                        })
                        .collect();
                    if pts.len() == n {
                        painter.add(Shape::closed_line(pts, preview_stroke));
                    }
                }
                SketchTool::Spline if !self.tool_pts.is_empty() => {
                    let mut preview_ctrl = self.tool_pts.clone();
                    let closing = preview_ctrl.len() >= 3
                        && (snap.pos - preview_ctrl[0]).length() < 0.22;
                    if !closing {
                        preview_ctrl.push(snap.pos);
                    }
                    // Dashed control polygon + live smooth cubic B-spline preview
                    let mut tmp = Sketch2D::new();
                    let pids: Vec<Point2Id> = preview_ctrl
                        .iter()
                        .map(|p| tmp.add_point(p.x, p.y))
                        .collect();
                    let hull: Vec<Pos2> = preview_ctrl.iter().filter_map(|&p| proj(p)).collect();
                    for seg in hull.windows(2) {
                        draw_dashed_segment(
                            painter,
                            seg[0],
                            seg[1],
                            4.0,
                            4.0,
                            Stroke::new(1.0, Color32::from_rgba_unmultiplied(TEAL.r(), TEAL.g(), TEAL.b(), 150)),
                        );
                    }
                    for &p in &hull {
                        painter.circle_filled(p, 3.2, GOLD);
                    }
                    if closing && let Some(&s0) = hull.first() {
                        painter.circle_stroke(s0, 8.0, Stroke::new(2.0, GREEN));
                    }
                    if pids.len() >= 3 {
                        let sid = tmp.add_spline(pids, closing);
                        let spts: Vec<Pos2> = tmp
                            .sample_spline_2d(sid, 32)
                            .into_iter()
                            .filter_map(proj)
                            .collect();
                        if spts.len() >= 2 {
                            if closing {
                                painter.add(Shape::closed_line(spts, preview_stroke));
                            } else {
                                painter.add(Shape::line(spts, preview_stroke));
                            }
                        }
                    } else if hull.len() == 2 {
                        painter.line_segment([hull[0], hull[1]], preview_stroke);
                    }
                }
                SketchTool::Extend => {
                    if let Some(sp) = self.hover_screen
                        && let Some(lid) = self.hit_line(sp, vp, rect)
                        && let Some((_, orig, hit)) = self.compute_extend_target(lid, snap.pos)
                        && let (Some(so), Some(sh)) = (proj(orig), proj(hit))
                    {
                        draw_dashed_segment(painter, so, sh, 6.0, 4.0, Stroke::new(2.4, TEAL));
                        painter.circle_stroke(sh, 6.0, Stroke::new(2.0, GREEN));
                        painter.circle_filled(sh, 2.8, GREEN);
                    }
                }
                SketchTool::Split => {
                    if let Some(sp) = self.hover_screen
                        && (self.hit_line(sp, vp, rect).is_some()
                            || self.hit_circle(sp, vp, rect).is_some()
                            || self.hit_arc(sp, vp, rect).is_some())
                    {
                        painter.circle_stroke(sp, 6.0, Stroke::new(1.8, ORANGE));
                        painter.line_segment([sp + Vec2::new(-5.0, -5.0), sp + Vec2::new(5.0, 5.0)], Stroke::new(1.6, ORANGE));
                        painter.line_segment([sp + Vec2::new(-5.0, 5.0), sp + Vec2::new(5.0, -5.0)], Stroke::new(1.6, ORANGE));
                    }
                }
                _ => {}
            }

            // Snap marker & cursor coordinate/dimension readout beside pointer
            if self.marquee_drag.is_none()
                && let Some(sp) = proj(snap.pos)
            {
                if let Some(badge) = snap.badge {
                    painter.circle_stroke(sp, 6.5, Stroke::new(1.8, GREEN));
                    let br = Rect::from_min_size(sp + Vec2::new(10.0, -20.0), Vec2::new(badge.len() as f32 * 6.5 + 10.0, 16.0));
                    painter.rect_filled(br, CornerRadius::same(3), Color32::from_rgba_unmultiplied(15, 23, 42, 220));
                    painter.text(br.center(), Align2::CENTER_CENTER, badge, egui::FontId::monospace(9.5), GREEN);
                } else if self.tool != SketchTool::Select {
                    painter.circle_filled(sp, 3.0, GOLD);
                }

                if self.show_coords {
                    let readout = if !self.typed_input.is_empty() {
                        format!("> {}_", self.typed_input)
                    } else if let Some(&anchor) = self.tool_pts.last() {
                        let d = snap.pos - anchor;
                        match self.tool {
                            SketchTool::Line => {
                                let ang = d.y.atan2(d.x).to_degrees();
                                format!("L {:.2}  ∠ {:.1}°", d.length(), ang)
                            }
                            SketchTool::RectCorner => format!("W {:.2} × H {:.2}", d.x.abs(), d.y.abs()),
                            SketchTool::RectCenter => format!("W {:.2} × H {:.2}", d.x.abs() * 2.0, d.y.abs() * 2.0),
                            SketchTool::Circle | SketchTool::Polygon => {
                                let r = d.length();
                                format!("R {:.2} (Ø {:.2})", r, r * 2.0)
                            }
                            _ => format!("X {:.2}, Y {:.2}", snap.pos.x, snap.pos.y),
                        }
                    } else {
                        format!("X {:.2}, Y {:.2}", snap.pos.x, snap.pos.y)
                    };
                    let rr = Rect::from_min_size(
                        sp + Vec2::new(14.0, 12.0),
                        Vec2::new(readout.len() as f32 * 6.6 + 12.0, 18.0),
                    );
                    painter.rect_filled(rr, CornerRadius::same(4), Color32::from_rgba_unmultiplied(15, 23, 42, 215));
                    painter.text(
                        rr.center(),
                        Align2::CENTER_CENTER,
                        readout,
                        egui::FontId::monospace(10.0),
                        if !self.typed_input.is_empty() { GOLD } else { Color32::from_rgb(226, 232, 240) },
                    );
                }
            }
        }

        // 10. Live 2D Marquee Box Selection rectangle (L→R solid blue Window · R→L dashed green Crossing)
        if let Some((a, b)) = self.marquee_drag
            && (b - a).length() >= 2.0
        {
            let mrect = Rect::from_two_pos(a, b);
            let crossing = b.x < a.x;
            let (col, tag) = if crossing {
                (GREEN, "CROSSING")
            } else {
                (ACCENT, "WINDOW")
            };
            let fill = Color32::from_rgba_unmultiplied(col.r(), col.g(), col.b(), 30);
            painter.rect_filled(mrect, CornerRadius::same(2), fill);
            let stroke = Stroke::new(1.5, col);
            if crossing {
                let tl = mrect.left_top();
                let tr = mrect.right_top();
                let br = mrect.right_bottom();
                let bl = mrect.left_bottom();
                draw_dashed_segment(painter, tl, tr, 6.0, 4.0, stroke);
                draw_dashed_segment(painter, tr, br, 6.0, 4.0, stroke);
                draw_dashed_segment(painter, br, bl, 6.0, 4.0, stroke);
                draw_dashed_segment(painter, bl, tl, 6.0, 4.0, stroke);
            } else {
                painter.rect_stroke(mrect, CornerRadius::same(2), stroke, egui::StrokeKind::Inside);
            }
            let badge_w = tag.len() as f32 * 6.2 + 10.0;
            let badge_pos = Pos2::new(
                mrect.left().max(rect.left() + 4.0),
                (mrect.top() - 18.0).max(rect.top() + 4.0),
            );
            let badge_rect = Rect::from_min_size(badge_pos, Vec2::new(badge_w, 15.0));
            painter.rect_filled(
                badge_rect,
                CornerRadius::same(3),
                Color32::from_rgba_unmultiplied(15, 23, 42, 224),
            );
            painter.rect_stroke(
                badge_rect,
                CornerRadius::same(3),
                Stroke::new(1.0, col),
                egui::StrokeKind::Inside,
            );
            painter.text(
                badge_rect.center(),
                Align2::CENTER_CENTER,
                tag,
                egui::FontId::monospace(8.8),
                col,
            );
        }
    }

    /// Selects all visible sketch entities (lines, circles, arcs, splines, and free points).
    pub fn select_all(&mut self) {
        self.selection.clear();
        for pid in 1..self.sketch.points.len() {
            self.selection.points.push(pid);
        }
        for (li, l) in self.sketch.lines.iter().enumerate() {
            if !l.construction || self.show_construction {
                self.selection.lines.push(li);
            }
        }
        for (ci, c) in self.sketch.circles.iter().enumerate() {
            if !c.construction || self.show_construction {
                self.selection.circles.push(ci);
            }
        }
        for ai in 0..self.sketch.arcs.len() {
            self.selection.arcs.push(ai);
        }
        for (si, sp) in self.sketch.splines.iter().enumerate() {
            if !sp.construction || self.show_construction {
                self.selection.splines.push(si);
            }
        }
        self.status_msg = format!(
            "Selected all sketch entities ({} lines, {} circles, {} arcs, {} splines, {} pts)",
            self.selection.lines.len(),
            self.selection.circles.len(),
            self.selection.arcs.len(),
            self.selection.splines.len(),
            self.selection.points.len()
        );
    }

    /// Evaluates a 2D screen-space Marquee Box Selection from `a` to `b`:
    /// - **Left → Right (`b.x >= a.x`)**: **Window Select** — selects entities completely enclosed in the box.
    /// - **Right → Left (`b.x < a.x`)**: **Crossing Select** — selects entities enclosed in or crossed by the box.
    ///
    /// When `additive` is `true` (Shift held), merges newly matched entities into the existing selection.
    pub fn select_in_marquee(
        &mut self,
        vp: &Mat4,
        rect: Rect,
        a: Pos2,
        b: Pos2,
        additive: bool,
    ) -> usize {
        let mrect = Rect::from_two_pos(a, b);
        let crossing = b.x < a.x;
        let plane = self.plane;
        let proj = |p2: DVec2| {
            let w = plane.origin + plane.x_axis * p2.x + plane.y_axis * p2.y;
            project_to_screen(w, vp, rect).map(|(sp, _)| sp)
        };

        if !additive {
            self.selection.clear();
        }
        self.selection.constraint = None;

        let mut hit_lines = Vec::new();
        for (li, l) in self.sketch.lines.iter().enumerate() {
            if l.construction && !self.show_construction {
                continue;
            }
            let (Some(sa), Some(sb)) = (
                proj(self.sketch.points[l.start.0].pos),
                proj(self.sketch.points[l.end.0].pos),
            ) else {
                continue;
            };
            let matched = if crossing {
                segment_intersects_rect(sa, sb, mrect)
            } else {
                mrect.contains(sa) && mrect.contains(sb)
            };
            if matched {
                hit_lines.push(li);
            }
        }

        let mut hit_circles = Vec::new();
        for (ci, c) in self.sketch.circles.iter().enumerate() {
            if c.construction && !self.show_construction {
                continue;
            }
            let cen = self.sketch.points[c.center.0].pos;
            let n = 24usize;
            let mut spts = Vec::with_capacity(n);
            let mut all_ok = true;
            for k in 0..n {
                let ang = (k as f64 / n as f64) * TAU;
                let p2 = cen + DVec2::new(ang.cos() * c.radius, ang.sin() * c.radius);
                if let Some(sp) = proj(p2) {
                    spts.push(sp);
                } else {
                    all_ok = false;
                    break;
                }
            }
            if !all_ok || spts.is_empty() {
                continue;
            }
            let matched = if crossing {
                (0..spts.len()).any(|k| segment_intersects_rect(spts[k], spts[(k + 1) % spts.len()], mrect))
            } else {
                spts.iter().all(|&sp| mrect.contains(sp))
            };
            if matched {
                hit_circles.push(ci);
            }
        }

        let mut hit_arcs = Vec::new();
        for (ai, arc) in self.sketch.arcs.iter().enumerate() {
            let cen = self.sketch.points[arc.center.0].pos;
            let pa = self.sketch.points[arc.start.0].pos;
            let pb = self.sketch.points[arc.end.0].pos;
            let r = (pa - cen).length();
            if r < 1e-6 {
                continue;
            }
            let sampled = sample_arc_points(cen, pa, pb, r, arc.ccw, 16);
            let mut spts = Vec::with_capacity(sampled.len());
            let mut all_ok = true;
            for p2 in sampled {
                if let Some(sp) = proj(p2) {
                    spts.push(sp);
                } else {
                    all_ok = false;
                    break;
                }
            }
            if !all_ok || spts.len() < 2 {
                continue;
            }
            let matched = if crossing {
                spts.windows(2).any(|w| segment_intersects_rect(w[0], w[1], mrect))
            } else {
                spts.iter().all(|&sp| mrect.contains(sp))
            };
            if matched {
                hit_arcs.push(ai);
            }
        }

        let mut hit_splines = Vec::new();
        for (si, sp) in self.sketch.splines.iter().enumerate() {
            if sp.construction && !self.show_construction {
                continue;
            }
            let sampled = self.sketch.sample_spline_2d(Spline2Id(si), 24);
            let mut spts = Vec::with_capacity(sampled.len());
            let mut all_ok = true;
            for p2 in sampled {
                if let Some(sp2) = proj(p2) {
                    spts.push(sp2);
                } else {
                    all_ok = false;
                    break;
                }
            }
            if !all_ok || spts.len() < 2 {
                continue;
            }
            let matched = if crossing {
                let segs = if sp.closed { spts.len() } else { spts.len() - 1 };
                (0..segs).any(|k| segment_intersects_rect(spts[k], spts[(k + 1) % spts.len()], mrect))
            } else {
                spts.iter().all(|&p| mrect.contains(p))
            };
            if matched {
                hit_splines.push(si);
            }
        }

        // Merge matched curves into selection
        for &li in &hit_lines {
            if !self.selection.lines.contains(&li) {
                self.selection.lines.push(li);
            }
        }
        for &ci in &hit_circles {
            if !self.selection.circles.contains(&ci) {
                self.selection.circles.push(ci);
            }
        }
        for &ai in &hit_arcs {
            if !self.selection.arcs.contains(&ai) {
                self.selection.arcs.push(ai);
            }
        }
        for &si in &hit_splines {
            if !self.selection.splines.contains(&si) {
                self.selection.splines.push(si);
            }
        }

        // Smart Point Selection:
        // - If no curves matched the marquee box, select all enclosed free points (`pid > 0`) so
        //   users can easily box-select corner vertices for Coincident / Fix / Symmetry constraints.
        // - If curves DID match, only include boxed points that are standalone or whose every
        //   attached curve is also selected, so deleting a single window-selected edge never
        //   cascades into deleting adjacent unselected edges!
        let curves_matched = !hit_lines.is_empty()
            || !hit_circles.is_empty()
            || !hit_arcs.is_empty()
            || !hit_splines.is_empty();
        let sel_lines: HashSet<usize> = self.selection.lines.iter().copied().collect();
        let sel_circs: HashSet<usize> = self.selection.circles.iter().copied().collect();
        let sel_arcs: HashSet<usize> = self.selection.arcs.iter().copied().collect();
        let sel_splines: HashSet<usize> = self.selection.splines.iter().copied().collect();
        let mut hit_pts = Vec::new();
        for pid in 1..self.sketch.points.len() {
            let Some(sp) = proj(self.sketch.points[pid].pos) else {
                continue;
            };
            if !mrect.contains(sp) {
                continue;
            }
            if curves_matched {
                let touches_unselected = self.sketch.lines.iter().enumerate().any(|(li, l)| {
                    (l.start.0 == pid || l.end.0 == pid) && !sel_lines.contains(&li)
                }) || self.sketch.circles.iter().enumerate().any(|(ci, c)| {
                    c.center.0 == pid && !sel_circs.contains(&ci)
                }) || self.sketch.arcs.iter().enumerate().any(|(ai, arc)| {
                    (arc.center.0 == pid || arc.start.0 == pid || arc.end.0 == pid)
                        && !sel_arcs.contains(&ai)
                }) || self.sketch.splines.iter().enumerate().any(|(si, sp_ent)| {
                    sp_ent.control_points.iter().any(|p| p.0 == pid)
                        && !sel_splines.contains(&si)
                });
                if touches_unselected {
                    continue;
                }
            }
            hit_pts.push(pid);
            if !self.selection.points.contains(&pid) {
                self.selection.points.push(pid);
            }
        }

        let total_hits =
            hit_lines.len() + hit_circles.len() + hit_arcs.len() + hit_splines.len() + hit_pts.len();
        let mode_lbl = if crossing { "Crossing" } else { "Window" };
        if total_hits == 0 {
            self.status_msg = format!(
                "{mode_lbl} selection: no sketch entities {}",
                if crossing { "crossed" } else { "enclosed" }
            );
        } else {
            let mut parts = Vec::new();
            if !hit_lines.is_empty() {
                parts.push(format!("{} line(s)", hit_lines.len()));
            }
            if !hit_circles.is_empty() {
                parts.push(format!("{} circle(s)", hit_circles.len()));
            }
            if !hit_arcs.is_empty() {
                parts.push(format!("{} arc(s)", hit_arcs.len()));
            }
            if !hit_splines.is_empty() {
                parts.push(format!("{} spline(s)", hit_splines.len()));
            }
            if !hit_pts.is_empty() {
                parts.push(format!("{} pt(s)", hit_pts.len()));
            }
            self.status_msg = format!("{mode_lbl} selected {}", parts.join(", "));
        }
        total_hits
    }
}

// ===================== Top Sketch Ribbon & Right Sketch Palette UI =====================

/// Renders the unified full-width `86px` HiDPI 2D Sketch Ribbon + right-docked Sketch Palette
/// + inline dimension editor. Returns `Some(SketchSubmitAction)` when the user commits into 3D.
pub fn show_sketch_hud(
    ctx: &egui::Context,
    st: &mut SketchModalState,
    cplane: Option<Axis3>,
    theme: &StudioTheme,
    unit: LengthUnit,
    formulas: &FormulaSheetState,
) -> Option<SketchSubmitAction> {
    if !st.open {
        return None;
    }
    let is_dark = theme.mode == ThemeMode::Dark;
    let screen = ctx.content_rect();
    let mut action: Option<SketchSubmitAction> = None;
    let mut close_cancel = false;
    let mut finish_clicked = false;

    // 1. Unified Full-Width Docked `86px` HiDPI 2D Sketch Ribbon (matches Modeling Ribbon geometry)
    let rib_frame = egui::Frame::NONE
        .fill(theme.ribbon_bg)
        .stroke(Stroke::new(1.0, theme.border))
        .inner_margin(egui::Margin::symmetric(8, 4));
    let (dof_txt, dof_col) = st.dof_badge();
    let hole_count: usize = st.profiles.iter().map(|p| p.holes.len()).sum();

    egui::Area::new(egui::Id::unique("aether_sketch_ribbon"))
        .fixed_pos(Pos2::new(screen.left(), screen.top() + APP_BAR_H))
        .order(egui::Order::Middle)
        .show(ctx, |ui| {
            rib_frame.show(ui, |ui| {
                ui.set_width((screen.width() - 16.0).max(320.0));
                ui.set_height(RIBBON_H - 8.0);

                ui.horizontal(|ui| {
                    ui.spacing_mut().item_spacing.x = 8.0;

                    // Left Sketch Mode Tile (74 × 76 — matches Workspace Switcher Tile)
                    let (tile_r, _) = ui.allocate_exact_size(Vec2::new(74.0, 76.0), egui::Sense::hover());
                    ui.painter().rect(
                        tile_r,
                        CornerRadius::same(7),
                        Color32::from_rgba_unmultiplied(GREEN.r(), GREEN.g(), GREEN.b(), 26),
                        Stroke::new(1.0, GREEN),
                        egui::StrokeKind::Inside,
                    );
                    ui.painter().rect_filled(
                        Rect::from_min_size(tile_r.min + Vec2::new(8.0, 2.0), Vec2::new(tile_r.width() - 16.0, 2.5)),
                        CornerRadius::same(2),
                        GREEN,
                    );
                    let ico_r = Rect::from_center_size(
                        Pos2::new(tile_r.center().x, tile_r.top() + 30.0),
                        Vec2::splat(30.0),
                    );
                    paint_studio_icon(ui, ico_r, StudioIcon::NewSketch, Some(IconAccent::Green), is_dark, Color32::WHITE);
                    ui.painter().text(
                        Pos2::new(tile_r.center().x, tile_r.bottom() - 14.0),
                        Align2::CENTER_CENTER,
                        "2D Sketch",
                        egui::FontId::proportional(10.4),
                        theme.text,
                    );

                    // Right of Mode Tile: Top Context Strip + Grouped HiDPI Tools Row
                    ui.vertical(|ui| {
                        ui.spacing_mut().item_spacing.y = 2.0;

                        // Top Row: Active SKETCH tab, live DOF badge, profile summary & Undo/Redo/LookAt
                        ui.horizontal(|ui| {
                            ui.spacing_mut().item_spacing.x = 8.0;
                            let (tr, _) = ui.allocate_exact_size(Vec2::new(56.0, 20.0), egui::Sense::hover());
                            ui.painter().text(
                                tr.center(),
                                Align2::CENTER_CENTER,
                                "Sketch",
                                egui::FontId::proportional(10.8),
                                theme.text,
                            );
                            ui.painter().rect_filled(
                                Rect::from_min_max(
                                    Pos2::new(tr.left() + 4.0, tr.bottom() - 2.2),
                                    Pos2::new(tr.right() - 4.0, tr.bottom()),
                                ),
                                CornerRadius::same(1),
                                GREEN,
                            );
                            ui.label(egui::RichText::new(&dof_txt).strong().size(10.2).color(dof_col));
                            ui.label(
                                egui::RichText::new(format!(
                                    "{} · {} profile(s), {} hole(s)",
                                    st.plane_label,
                                    st.profiles.len(),
                                    hole_count
                                ))
                                .size(9.8)
                                .color(theme.muted),
                            );

                            ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
                                ui.spacing_mut().item_spacing.x = 4.0;
                                if soft_button(ui, "Look At (N)", TEAL).clicked() {
                                    st.request_look_at = true;
                                }
                                if !st.selection.is_empty() {
                                    if ui
                                        .small_button(egui::RichText::new("Delete").color(RED))
                                        .on_hover_text("Delete selected sketch entities (Del)")
                                        .clicked()
                                    {
                                        st.delete_selected();
                                    }
                                    let n_sel = st.selection.entity_count();
                                    ui.label(
                                        egui::RichText::new(format!("{n_sel} sel"))
                                            .monospace()
                                            .size(9.6)
                                            .color(theme.readable_accent(ACCENT)),
                                    );
                                }
                                if flat_svg_btn(ui, StudioIcon::FlatRedo, 20.0, false, is_dark, theme.accent, "Sketch Redo (Ctrl+Y)").clicked() {
                                    st.redo();
                                }
                                if flat_svg_btn(ui, StudioIcon::FlatUndo, 20.0, false, is_dark, theme.accent, "Sketch Undo (Ctrl+Z)").clicked() {
                                    st.undo();
                                }
                            });
                        });

                        let (hr, _) = ui.allocate_exact_size(Vec2::new(ui.available_width().max(100.0), 1.0), egui::Sense::hover());
                        ui.painter().line_segment([hr.left_center(), hr.right_center()], Stroke::new(1.0, theme.divider));

                        // Bottom Row: Grouped HiDPI Sketch Tools + Constraints Matrix + Finish Sketch CTA
                        egui::ScrollArea::horizontal()
                            .id_salt("aether_sc_sketch_ribbon_scroll")
                            .scroll_bar_visibility(egui::scroll_area::ScrollBarVisibility::AlwaysHidden)
                            .show(ui, |ui| {
                                ui.horizontal(|ui| {
                                    ui.spacing_mut().item_spacing.x = 2.0;

                                    // Group 1: Create 2D Geometry
                                    ui.vertical(|ui| {
                                        ui.spacing_mut().item_spacing.y = 1.0;
                                        let row = ui.horizontal(|ui| {
                                            ui.spacing_mut().item_spacing.x = 2.0;
                                            let create_tools: [(SketchTool, StudioIcon, Option<IconAccent>, &str, &str); 8] = [
                                                (SketchTool::Select,     StudioIcon::SelectCursor,  Some(IconAccent::Blue),  "Select",  "Select · Drag Box (L→R Window / R→L Crossing) · Drag Group (V)"),
                                                (SketchTool::Line,       StudioIcon::LinePoly,      Some(IconAccent::Green), "Line",    "2-Point Line Chain (L)"),
                                                (SketchTool::RectCorner, StudioIcon::SketchRect,    Some(IconAccent::Green), "Rect",    "2-Point / Center Rectangle (R)"),
                                                (SketchTool::Circle,     StudioIcon::Circle,        Some(IconAccent::Green), "Circle",  "Center-Radius Circle (C)"),
                                                (SketchTool::Arc3Pt,     StudioIcon::SketchArc,     Some(IconAccent::Teal),  "Arc",     "3-Point Circular Arc (A)"),
                                                (SketchTool::Spline,     StudioIcon::Spline,        Some(IconAccent::Teal),  "Spline",  "2D Cubic B-Spline Curve / Closed Loop (B)"),
                                                (SketchTool::Slot,       StudioIcon::Slot,          Some(IconAccent::Teal),  "Slot",    "Center-to-Center Slot (S)"),
                                                (SketchTool::Polygon,    StudioIcon::SketchPolygon, Some(IconAccent::Teal),  "Polygon", "Regular N-Sided Polygon (P)"),
                                            ];
                                            for (t, ico, acc, lbl, tip) in create_tools {
                                                let active = st.tool == t
                                                    || (t == SketchTool::RectCorner && st.tool == SketchTool::RectCenter);
                                                if ribbon_tool_btn(ui, theme, ico, acc, lbl, active, tip).clicked() {
                                                    st.set_tool(t);
                                                }
                                            }
                                        });
                                        let (fr, _) = ui.allocate_exact_size(Vec2::new(row.response.rect.width().max(56.0), 14.0), egui::Sense::hover());
                                        ui.painter().text(fr.center(), Align2::CENTER_CENTER, "Create", egui::FontId::proportional(9.2), theme.muted);
                                    });

                                    ribbon_group_divider(ui, theme);

                                    // Group 2: Modify & Dimensions
                                    ui.vertical(|ui| {
                                        ui.spacing_mut().item_spacing.y = 1.0;
                                        let row = ui.horizontal(|ui| {
                                            ui.spacing_mut().item_spacing.x = 2.0;
                                            if ribbon_tool_btn(ui, theme, StudioIcon::Fillet, Some(IconAccent::Gold), "Fillet", st.tool == SketchTool::Fillet, "2D Corner Fillet (F)").clicked() {
                                                st.set_tool(SketchTool::Fillet);
                                            }
                                            if ribbon_tool_btn(ui, theme, StudioIcon::Chamfer, Some(IconAccent::Gold), "Chamfer", st.tool == SketchTool::Chamfer, "2D Corner Chamfer").clicked() {
                                                st.set_tool(SketchTool::Chamfer);
                                            }
                                            if ribbon_tool_btn(ui, theme, StudioIcon::SketchTrim, Some(IconAccent::Orange), "Trim", st.tool == SketchTool::Trim, "Trim Segment (T)").clicked() {
                                                st.set_tool(SketchTool::Trim);
                                            }
                                            if ribbon_tool_btn(ui, theme, StudioIcon::PushPull, Some(IconAccent::Teal), "Extend", st.tool == SketchTool::Extend, "Extend Line to Nearest Curve (E)").clicked() {
                                                st.set_tool(SketchTool::Extend);
                                            }
                                            if ribbon_tool_btn(ui, theme, StudioIcon::PlaneCut, Some(IconAccent::Orange), "Split", st.tool == SketchTool::Split, "Split Line, Circle, or Arc at Cursor (I)").clicked() {
                                                st.set_tool(SketchTool::Split);
                                            }
                                            if ribbon_tool_btn(ui, theme, StudioIcon::SketchOffset, Some(IconAccent::Teal), "Offset", st.tool == SketchTool::Offset, "Offset Closed Profile (O)").clicked() {
                                                st.set_tool(SketchTool::Offset);
                                            }
                                            if ribbon_tool_btn(ui, theme, StudioIcon::Mirror, Some(IconAccent::Teal), "Mirror", false, "Mirror Across Centerline / Y Axis (M)").clicked() {
                                                st.apply_mirror_entities();
                                            }
                                            if ribbon_tool_btn(ui, theme, StudioIcon::SketchProject, Some(IconAccent::Violet), "Project", st.tool == SketchTool::Project, "Project 3D Edge, Curve or Face onto Sketch (U)").clicked() {
                                                st.set_tool(SketchTool::Project);
                                            }
                                            if ribbon_tool_btn(ui, theme, StudioIcon::Array, Some(IconAccent::Blue), "Lin Pat", st.tool == SketchTool::LinearPattern, "2D Rectangular / Linear Sketch Pattern").clicked() {
                                                st.set_tool(SketchTool::LinearPattern);
                                            }
                                            if ribbon_tool_btn(ui, theme, StudioIcon::CircularPattern, Some(IconAccent::Blue), "Circ Pat", st.tool == SketchTool::CircularPattern, "2D Circular Sketch Pattern").clicked() {
                                                st.set_tool(SketchTool::CircularPattern);
                                            }
                                            if ribbon_tool_btn(ui, theme, StudioIcon::MeasureDist, Some(IconAccent::Gold), "Dim", st.tool == SketchTool::Dimension, "Smart Driving / =fx Dimension (D)").clicked() {
                                                st.set_tool(SketchTool::Dimension);
                                            }
                                            if ribbon_tool_btn(ui, theme, StudioIcon::ConstructionLine, Some(IconAccent::Orange), "Constr", st.construction_mode, "Toggle Construction / Centerline Geometry (X)").clicked() {
                                                st.apply_constraint_kind("constr");
                                            }
                                            if ribbon_tool_btn(ui, theme, StudioIcon::ExportFile, Some(IconAccent::Blue), "Import", false, "Import 2D .DXF or .SVG Vector Profile Into Sketch").clicked() {
                                                st.import_2d_file_dialog();
                                            }
                                        });
                                        let (fr, _) = ui.allocate_exact_size(Vec2::new(row.response.rect.width().max(56.0), 14.0), egui::Sense::hover());
                                        ui.painter().text(fr.center(), Align2::CENTER_CENTER, "Modify", egui::FontId::proportional(9.2), theme.muted);
                                    });

                                    ribbon_group_divider(ui, theme);

                                    // Group 3: Compact 2-Row GCS Constraints Matrix
                                    ui.vertical(|ui| {
                                        ui.spacing_mut().item_spacing.y = 2.0;
                                        let r1 = ui.horizontal(|ui| {
                                            ui.spacing_mut().item_spacing.x = 2.0;
                                            for (k, lbl, tip) in [
                                                ("H", "H", "Horizontal line"),
                                                ("V", "V", "Vertical line"),
                                                ("perp", "⊥", "Perpendicular (2 lines)"),
                                                ("par", "∥", "Parallel (2 lines)"),
                                                ("eq", "=", "Equal length (2 lines)"),
                                            ] {
                                                if ui.add_sized(Vec2::new(26.0, 20.0), egui::Button::new(egui::RichText::new(lbl).monospace().size(10.0)).corner_radius(CornerRadius::same(4))).on_hover_text(tip).clicked() {
                                                    st.apply_constraint_kind(k);
                                                }
                                            }
                                        });
                                        ui.horizontal(|ui| {
                                            ui.spacing_mut().item_spacing.x = 2.0;
                                            for (k, lbl, tip) in [
                                                ("tan", "Tan", "Tangent (1 line + 1 circle)"),
                                                ("coinc", "Coinc", "Coincident (2 points)"),
                                                ("sym", "Sym", "Symmetric (2 pts + axis line)"),
                                                ("fix", "Fix", "Fix / unfix point"),
                                            ] {
                                                if ui.add_sized(Vec2::new(33.0, 20.0), egui::Button::new(egui::RichText::new(lbl).size(9.4)).corner_radius(CornerRadius::same(4))).on_hover_text(tip).clicked() {
                                                    st.apply_constraint_kind(k);
                                                }
                                            }
                                        });
                                        let (fr, _) = ui.allocate_exact_size(Vec2::new(r1.response.rect.width().max(110.0), 14.0), egui::Sense::hover());
                                        ui.painter().text(fr.center(), Align2::CENTER_CENTER, "Constraints", egui::FontId::proportional(9.2), theme.muted);
                                    });

                                    ribbon_group_divider(ui, theme);

                                    // Group 4: Prominent Finish Sketch & Cancel CTA
                                    ui.vertical(|ui| {
                                        ui.spacing_mut().item_spacing.y = 1.0;
                                        let row = ui.horizontal(|ui| {
                                            ui.spacing_mut().item_spacing.x = 4.0;
                                            let can_finish = !st.profiles.is_empty() || st.has_geometry();
                                            let finish_cta = if st.editing_feature_id.is_some() {
                                                "✓ Update Sketch"
                                            } else {
                                                "✓ Finish Sketch"
                                            };
                                            ui.add_enabled_ui(can_finish, |ui| {
                                                let btn = egui::Button::new(
                                                    egui::RichText::new(finish_cta)
                                                        .strong()
                                                        .size(10.6)
                                                        .color(StudioTheme::contrast_ink(GREEN)),
                                                )
                                                .fill(GREEN)
                                                .stroke(Stroke::new(1.0, GREEN))
                                                .corner_radius(CornerRadius::same(6));
                                                if ui
                                                    .add_sized(Vec2::new(104.0, 42.0), btn)
                                                    .on_hover_cursor(egui::CursorIcon::PointingHand)
                                                    .on_hover_text("Finish 2D Sketch and commit profiles/curves to 3D")
                                                    .clicked()
                                                {
                                                    finish_clicked = true;
                                                }
                                            });
                                            let cbtn = egui::Button::new(
                                                egui::RichText::new("✕ Cancel")
                                                    .strong()
                                                    .size(10.2)
                                                    .color(RED),
                                            )
                                            .fill(Color32::from_rgba_unmultiplied(RED.r(), RED.g(), RED.b(), 28))
                                            .stroke(Stroke::new(1.0, Color32::from_rgba_unmultiplied(RED.r(), RED.g(), RED.b(), 120)))
                                            .corner_radius(CornerRadius::same(6));
                                            if ui
                                                .add_sized(Vec2::new(66.0, 42.0), cbtn)
                                                .on_hover_cursor(egui::CursorIcon::PointingHand)
                                                .on_hover_text("Cancel 2D Sketch and return to 3D")
                                                .clicked()
                                            {
                                                close_cancel = true;
                                            }
                                        });
                                        let (fr, _) = ui.allocate_exact_size(Vec2::new(row.response.rect.width().max(110.0), 14.0), egui::Sense::hover());
                                        ui.painter().text(fr.center(), Align2::CENTER_CENTER, "Finish", egui::FontId::proportional(9.2), GREEN);
                                    });
                                });
                            });
                    });
                });
            });
        });

    // 2. Right-Docked "Sketch Palette" (strictly clamped below View Cube & above History Bar!)
    let palette_top = TOP_CHROME_H + 124.0;
    egui::Area::new(egui::Id::unique("aether_sketch_palette"))
        .anchor(Align2::RIGHT_TOP, Vec2::new(-12.0, palette_top))
        .show(ctx, |ui| {
            theme.modal_frame(10).show(ui, |ui| {
                ui.set_width(284.0);
                egui::ScrollArea::vertical()
                    .max_height((screen.height() - palette_top - HISTORY_BAR_H - 16.0).max(160.0))
                    .show(ui, |ui| {
                        card_header_band(ui, theme, "Sketch Palette", Some((&st.plane_label, TEAL)));

                        // DOF Status + Profile Counter
                        theme.metric_frame().show(ui, |ui| {
                            ui.horizontal(|ui| {
                                ui.label(egui::RichText::new(&dof_txt).strong().size(10.8).color(dof_col));
                                ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
                                    if soft_button(ui, "Look At (N)", TEAL).clicked() {
                                        st.request_look_at = true;
                                    }
                                });
                            });
                            ui.label(
                                egui::RichText::new(format!(
                                    "{} profile(s), {} hole(s) · {} pts, {} lines, {} circ, {} arcs, {} splines, {} cons",
                                    st.profiles.len(),
                                    hole_count,
                                    st.sketch.points.len().saturating_sub(1),
                                    st.sketch.lines.len(),
                                    st.sketch.circles.len(),
                                    st.sketch.arcs.len(),
                                    st.sketch.splines.len(),
                                    st.sketch.constraints.len(),
                                ))
                                .size(9.5)
                                .color(theme.muted),
                            );
                        });

                        // Plane Selector (for world sketches)
                        if st.target_face.is_none() {
                            section_header(ui, "Sketch Plane", None);
                            ui.columns(4, |c| {
                                for (i, (pr, lbl)) in [
                                    (SketchPlanePreset::WorldXY, "XY"),
                                    (SketchPlanePreset::WorldXZ, "XZ"),
                                    (SketchPlanePreset::WorldYZ, "YZ"),
                                    (SketchPlanePreset::CPlane, "CPlane"),
                                ]
                                .into_iter()
                                .enumerate()
                                {
                                    if toggle_button(&mut c[i], theme, lbl, st.plane_preset == pr, TEAL).clicked() {
                                        st.set_plane_preset(pr, cplane);
                                    }
                                }
                            });
                        }

                        // Active Tool Options (Unit-Scaled 2-Column CAD Rows)
                        match st.tool {
                            SketchTool::RectCorner | SketchTool::RectCenter => {
                                section_header(ui, "Rectangle Mode", None);
                                ui.columns(2, |c| {
                                    if toggle_button(&mut c[0], theme, "2-Point Corner", st.tool == SketchTool::RectCorner, theme.accent).clicked() {
                                        st.set_tool(SketchTool::RectCorner);
                                    }
                                    if toggle_button(&mut c[1], theme, "Center Rect", st.tool == SketchTool::RectCenter, theme.accent).clicked() {
                                        st.set_tool(SketchTool::RectCenter);
                                    }
                                });
                            }
                            SketchTool::Polygon => {
                                section_header(ui, "Polygon Options", None);
                                prop_row(ui, theme, "Sides", |ui| ui.add(egui::Slider::new(&mut st.poly_sides, 3..=12)));
                            }
                            SketchTool::Fillet => {
                                section_header(ui, "Corner Fillet Options", None);
                                prop_row(ui, theme, "Radius", |ui| unit_slider_fx(ui, &mut st.fillet_r, 0.05..=2.0, unit, formulas, "sk_fillet_r"));
                            }
                            SketchTool::Chamfer => {
                                section_header(ui, "Corner Chamfer Options", None);
                                prop_row(ui, theme, "Distance", |ui| unit_slider_fx(ui, &mut st.chamfer_dist, 0.05..=2.0, unit, formulas, "sk_chamfer_d"));
                            }
                            SketchTool::Spline => {
                                section_header(ui, "2D Cubic B-Spline (B)", None);
                                ui.label(
                                    egui::RichText::new(format!(
                                        "{} point(s) placed — click start point to close loop, or finish open:",
                                        st.tool_pts.len()
                                    ))
                                    .size(9.6)
                                    .color(theme.muted),
                                );
                                ui.columns(2, |c| {
                                    c[0].add_enabled_ui(st.tool_pts.len() >= 2, |ui| {
                                        if soft_button(ui, "Finish Open", TEAL).clicked() {
                                            st.commit_spline(false);
                                        }
                                    });
                                    c[1].add_enabled_ui(st.tool_pts.len() >= 3, |ui| {
                                        if soft_button(ui, "Close Loop", GREEN).clicked() {
                                            st.commit_spline(true);
                                        }
                                    });
                                });
                            }
                            SketchTool::Offset => {
                                section_header(ui, "Offset Profile Options", None);
                                prop_row(ui, theme, "Offset", |ui| unit_slider_fx(ui, &mut st.offset_dist, -2.0..=2.0, unit, formulas, "sk_offset"));
                                if soft_button(ui, "Offset Closed Profile Now", TEAL).clicked() {
                                    st.apply_offset_profile(None);
                                }
                            }
                            SketchTool::Project => {
                                section_header(ui, "Project 3D Geometry (U)", None);
                                ui.label(
                                    egui::RichText::new("Click any 3D solid edge, curve, or planar face in the viewport to project locked reference edges.")
                                        .size(9.6)
                                        .color(theme.muted),
                                );
                                ui.checkbox(&mut st.project_as_construction, "Project as Construction");
                                if st.target_face.is_some()
                                    && soft_button(ui, "Project Host Face Loop", VIOLET).clicked()
                                {
                                    st.project_host_face_loop();
                                }
                            }
                            SketchTool::LinearPattern => {
                                section_header(ui, "2D Linear Pattern", None);
                                prop_row(ui, theme, "Cols (Nx)", |ui| ui.add(egui::Slider::new(&mut st.pat_nx, 1..=12)));
                                prop_row(ui, theme, "Rows (Ny)", |ui| ui.add(egui::Slider::new(&mut st.pat_ny, 1..=12)));
                                prop_row(ui, theme, "Step X", |ui| unit_slider_fx(ui, &mut st.pat_dx, -10.0..=10.0, unit, formulas, "sk_pat_dx"));
                                prop_row(ui, theme, "Step Y", |ui| unit_slider_fx(ui, &mut st.pat_dy, -10.0..=10.0, unit, formulas, "sk_pat_dy"));
                                if accent_button(ui, "Apply Linear Pattern (Enter)", theme.accent, StudioTheme::contrast_ink(theme.accent)).clicked() {
                                    st.apply_linear_pattern();
                                }
                            }
                            SketchTool::CircularPattern => {
                                section_header(ui, "2D Circular Pattern", None);
                                prop_row(ui, theme, "Count", |ui| ui.add(egui::Slider::new(&mut st.pat_circ_count, 2..=36)));
                                prop_row(ui, theme, "Total Angle", |ui| ui.add(egui::Slider::new(&mut st.pat_circ_deg, 15.0..=360.0).suffix("°")));
                                prop_row(ui, theme, "Center X", |ui| unit_slider_fx(ui, &mut st.pat_circ_cx, -15.0..=15.0, unit, formulas, "sk_pat_cx"));
                                prop_row(ui, theme, "Center Y", |ui| unit_slider_fx(ui, &mut st.pat_circ_cy, -15.0..=15.0, unit, formulas, "sk_pat_cy"));
                                ui.horizontal(|ui| {
                                    if ui.small_button("Center = Origin (0,0)").clicked() {
                                        st.pat_circ_cx = 0.0;
                                        st.pat_circ_cy = 0.0;
                                    }
                                });
                                if accent_button(ui, "Apply Circular Pattern (Enter)", theme.accent, StudioTheme::contrast_ink(theme.accent)).clicked() {
                                    st.apply_circular_pattern();
                                }
                            }
                            _ => {}
                        }

                        // Selected Constraint Glyph Quick-Inspect & Remove Card
                        if let Some(ci) = st.selection.constraint
                            && let Some(con) = st.sketch.constraints.get(ci)
                        {
                            let desc = constraint_description(con);
                            section_header(ui, "Selected Constraint", Some((&format!("#{}", ci + 1), GOLD)));
                            ui.horizontal(|ui| {
                                ui.label(egui::RichText::new(desc).size(10.0).strong().color(theme.text));
                                ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
                                    if ui.small_button(egui::RichText::new("Remove (Del)").color(RED)).clicked() {
                                        st.delete_selected();
                                    }
                                });
                            });
                        }

                        // Multi-Entity Transform, Copy/Paste & Flip Card (when curves/points are selected)
                        if st.selection.curve_count() > 0 || !st.selection.points.is_empty() {
                            section_header(
                                ui,
                                "Transform Selection",
                                Some((&format!("{} sel", st.selection.entity_count()), theme.accent)),
                            );
                            ui.columns(3, |c| {
                                if c[0].small_button("Copy (^C)").clicked() {
                                    st.copy_selected();
                                }
                                if c[1].small_button("Paste (^V)").clicked() {
                                    st.paste_clipboard(DVec2::new(0.6, 0.6));
                                }
                                if c[2].small_button("Dup (^D)").clicked() {
                                    st.duplicate_selected(DVec2::new(0.6, 0.6));
                                }
                            });
                            prop_row(ui, theme, "Move ΔX", |ui| unit_slider(ui, &mut st.xform_dx, -10.0..=10.0, unit));
                            prop_row(ui, theme, "Move ΔY", |ui| unit_slider(ui, &mut st.xform_dy, -10.0..=10.0, unit));
                            prop_row(ui, theme, "Rotate", |ui| ui.add(egui::Slider::new(&mut st.xform_rot_deg, -180.0..=180.0).suffix("°")));
                            prop_row(ui, theme, "Scale", |ui| ui.add(egui::Slider::new(&mut st.xform_scale, 0.2..=4.0).suffix("×")));
                            ui.columns(2, |c| {
                                if accent_button(&mut c[0], "Apply Move/Rot", theme.accent, StudioTheme::contrast_ink(theme.accent)).clicked() {
                                    let (dx, dy, rot, sc) = (st.xform_dx, st.xform_dy, st.xform_rot_deg, st.xform_scale);
                                    st.transform_selected_2d(dx, dy, rot, sc, false);
                                }
                                if soft_button(&mut c[1], "Copy + Xform", TEAL).clicked() {
                                    let (dx, dy, rot, sc) = (st.xform_dx, st.xform_dy, st.xform_rot_deg, st.xform_scale);
                                    st.transform_selected_2d(dx, dy, rot, sc, true);
                                }
                            });
                            ui.columns(3, |c| {
                                if c[0].small_button("Rot 90°").clicked() {
                                    st.transform_selected_2d(0.0, 0.0, 90.0, 1.0, false);
                                }
                                if c[1].small_button("Flip H").clicked() {
                                    st.flip_selected_2d(true);
                                }
                                if c[2].small_button("Flip V").clicked() {
                                    st.flip_selected_2d(false);
                                }
                            });
                        }

                        // Selective Profile Region Picking Bar (when multiple closed regions exist)
                        if st.profiles.len() > 1 {
                            let badge_txt = if st.selected_profiles.is_empty() {
                                format!("All {}", st.profiles.len())
                            } else {
                                format!("{}/{} picked", st.selected_profiles.len(), st.profiles.len())
                            };
                            section_header(ui, "Profile Regions", Some((&badge_txt, GREEN)));
                            ui.horizontal_wrapped(|ui| {
                                ui.spacing_mut().item_spacing.x = 3.0;
                                if toggle_button(ui, theme, "All", st.selected_profiles.is_empty(), GREEN).clicked() {
                                    st.selected_profiles.clear();
                                }
                                for pi in 0..st.profiles.len() {
                                    let sel = st.selected_profiles.contains(&pi);
                                    if toggle_button(ui, theme, &format!("R{}", pi + 1), sel, GREEN).clicked() {
                                        if sel {
                                            st.selected_profiles.remove(&pi);
                                        } else {
                                            st.selected_profiles.insert(pi);
                                        }
                                    }
                                }
                            });
                        }

                        // 2D Vector Import (.DXF / .SVG)
                        section_header(ui, "Import 2D Vector (.DXF / .SVG)", None);
                        ui.horizontal(|ui| {
                            ui.checkbox(&mut st.import_auto_fit, "Auto-Fit");
                            if st.import_auto_fit {
                                ui.add(egui::DragValue::new(&mut st.import_target_span).range(0.5..=40.0).speed(0.2).prefix("Span: "));
                            } else {
                                ui.add(egui::DragValue::new(&mut st.import_scale).range(0.01..=10.0).speed(0.05).prefix("Scale: "));
                            }
                            if soft_button(ui, "Import...", theme.accent).clicked() {
                                st.import_2d_file_dialog();
                            }
                        });

                        // Display & Snapping Toggles
                        section_header(ui, "Sketch Options", None);
                        ui.columns(2, |c| {
                            c[0].checkbox(&mut st.show_grid, "Sketch Grid");
                            c[1].checkbox(&mut st.grid_snap, "Grid Snap");
                            c[0].checkbox(&mut st.show_profiles, "Show Profiles");
                            c[1].checkbox(&mut st.show_points, "Show Points");
                            c[0].checkbox(&mut st.show_dims, "Dimensions");
                            c[1].checkbox(&mut st.show_constraints, "Constraints");
                            c[0].checkbox(&mut st.show_construction, "Construction");
                            c[1].checkbox(&mut st.show_coords, "Cursor Coords");
                        });
                        ui.horizontal(|ui| {
                            ui.label(egui::RichText::new("Grid Step:").size(10.0).color(theme.muted));
                            for step in [0.1, 0.25, 0.5, 1.0] {
                                let step_lbl = format!("{:.2}", step * unit.factor());
                                if ui.selectable_label((st.grid_step - step).abs() < 1e-4, step_lbl).clicked() {
                                    st.grid_step = step;
                                }
                            }
                            ui.label(egui::RichText::new(unit.suffix()).monospace().size(9.4).color(theme.muted));
                        });

                        // Collapsible Quick Templates & Parametric GCS Presets
                        ui.horizontal(|ui| {
                            let lbl = if st.show_templates { "▾ Quick Profiles & GCS Templates" } else { "▸ Quick Profiles & GCS Templates" };
                            if ui.small_button(lbl).clicked() {
                                st.show_templates = !st.show_templates;
                            }
                            ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
                                if ui.small_button(egui::RichText::new("Clear").color(RED)).clicked() {
                                    st.clear_sketch();
                                }
                            });
                        });
                        if st.show_templates {
                            ui.columns(2, |c| {
                                if c[0].button("Rect").clicked() { st.load_preset_shape("rect"); }
                                if c[1].button("Plate + Hole").clicked() { st.load_preset_shape("plate_hole"); }
                                if c[0].button("L-Bracket").clicked() { st.load_preset_shape("l_shape"); }
                                if c[1].button("Hexagon").clicked() { st.load_preset_shape("hex"); }
                                if c[0].button("Ellipse").clicked() { st.load_preset_shape("ellipse"); }
                                if c[1].button("Arc Slot").clicked() { st.load_preset_shape("arc_slot"); }
                            });
                            if ui.button("Filleted Rect Plate").clicked() {
                                st.load_preset_shape("filleted_rect");
                            }
                            let mut changed = false;
                            ui.horizontal(|ui| {
                                for (k, lbl) in [("bracket", "GCS Bracket"), ("t_slot", "T-Slot"), ("l_angle", "L-Angle")] {
                                    if ui.selectable_label(st.gcs_template == k, lbl).clicked() {
                                        st.gcs_template = k.into();
                                        changed = true;
                                    }
                                }
                            });
                            changed |= prop_row(ui, theme, "Template W", |ui| unit_slider(ui, &mut st.gcs_w, 1.6..=8.0, unit)).changed();
                            changed |= prop_row(ui, theme, "Template H", |ui| unit_slider(ui, &mut st.gcs_h, 1.4..=8.0, unit)).changed();
                            if changed || soft_button(ui, "Load Solved GCS Into Sketch", GOLD).clicked() {
                                st.solve_gcs_live();
                            }
                        }

                        hairline(ui, theme);

                        // 3D Finish Controls
                        section_header(ui, "Finish Sketch -> 3D Feature", None);
                        if st.target_face.is_some() {
                            ui.columns(2, |c| {
                                if toggle_button(&mut c[0], theme, "Cut Pocket (−)", !st.face_boss, ORANGE).clicked() {
                                    st.face_boss = false;
                                }
                                if toggle_button(&mut c[1], theme, "Extrude Boss (+)", st.face_boss, theme.accent).clicked() {
                                    st.face_boss = true;
                                }
                            });
                        }
                        prop_row(ui, theme, "Extrude Depth", |ui| unit_slider_fx(ui, &mut st.depth, 0.1..=12.0, unit, formulas, "sk_depth"));
                        prop_row(ui, theme, "Draft Angle", |ui| ui.add(egui::Slider::new(&mut st.draft_deg, 0.0..=15.0).suffix("°")));
                        if st.target_face.is_none() {
                            ui.checkbox(&mut st.symmetric, "Symmetric Both Sides");
                        }

                        let has_profiles = !st.profiles.is_empty();
                        let finish_lbl = if st.editing_feature_id.is_some() {
                            "Update Sketch & Rebuild Feature"
                        } else if st.target_face.is_some() {
                            if st.face_boss { "Finish & Extrude Boss (+)" } else { "Finish & Cut Pocket (−)" }
                        } else {
                            "Finish & Extrude 3D Solid"
                        };
                        ui.add_enabled_ui(has_profiles, |ui| {
                            if accent_button(ui, finish_lbl, GREEN, StudioTheme::contrast_ink(GREEN)).clicked() {
                                finish_clicked = true;
                            }
                        });

                        ui.columns(2, |c| {
                            c[0].add_enabled_ui(has_profiles && st.target_face.is_none(), |ui| {
                                if soft_button(ui, "Revolve Solid", VIOLET)
                                    .on_hover_text("Revolve selected (or first) closed profile around construction centerline or Y axis")
                                    .clicked()
                                {
                                    let active_profs = st.active_profiles();
                                    let (ax_o, ax_d) = st.find_centerline_axis().unwrap_or((DVec2::ZERO, DVec2::new(0.0, 1.0)));
                                    if let Some(p0) = active_profs.first() {
                                        action = Some(SketchSubmitAction::RevolveProfile {
                                            plane: st.plane,
                                            profile: p0.outer.clone(),
                                            axis_origin_2d: ax_o,
                                            axis_dir_2d: ax_d,
                                            angle_deg: st.revolve_deg,
                                            sketch: st.to_snapshot(),
                                            editing_feature_id: st.editing_feature_id,
                                        });
                                    }
                                }
                            });
                            c[1].add_enabled_ui(st.has_geometry(), |ui| {
                                if soft_button(ui, "As 3D Curves", TEAL)
                                    .on_hover_text("Finish sketch as editable 3D Curves on this plane")
                                    .clicked()
                                {
                                    let active_profs = st.active_profiles();
                                    let closed_loops: Vec<Vec<DVec2>> = active_profs
                                        .iter()
                                        .flat_map(|p| {
                                            std::iter::once(p.outer.clone()).chain(p.holes.iter().cloned())
                                        })
                                        .collect();
                                    let open_polylines = extract_open_polylines(&st.sketch);
                                    action = Some(SketchSubmitAction::CommitCurves {
                                        plane: st.plane,
                                        closed_loops,
                                        open_polylines,
                                        sketch: st.to_snapshot(),
                                        editing_feature_id: st.editing_feature_id,
                                    });
                                }
                            });
                        });

                        ui.add_space(4.0);
                        ui.label(
                            egui::RichText::new(format!("[{}] {}", st.tool.label(), st.status_msg))
                                .size(9.5)
                                .color(theme.muted),
                        );
                    });
            });
        });

    if finish_clicked && action.is_none() {
        let snap = st.to_snapshot();
        let edit_fid = st.editing_feature_id;
        let active_profs = st.active_profiles();
        if !active_profs.is_empty() {
            action = if let Some(tf) = &st.target_face {
                Some(SketchSubmitAction::SketchOnFace {
                    body_id: tf.body_id,
                    face_index: tf.face_index,
                    profiles: active_profs,
                    depth: st.depth,
                    draft_deg: st.draft_deg,
                    boss: st.face_boss,
                    sketch: snap,
                    editing_feature_id: edit_fid,
                })
            } else {
                Some(SketchSubmitAction::ExtrudeProfiles {
                    plane: st.plane,
                    profiles: active_profs,
                    depth: st.depth,
                    draft_deg: st.draft_deg,
                    symmetric: st.symmetric,
                    sketch: snap,
                    editing_feature_id: edit_fid,
                })
            };
        } else if st.has_geometry() {
            let open_polylines = extract_open_polylines(&st.sketch);
            action = Some(SketchSubmitAction::CommitCurves {
                plane: st.plane,
                closed_loops: Vec::new(),
                open_polylines,
                sketch: snap,
                editing_feature_id: edit_fid,
            });
        }
    }

    // 3. Inline Smart Dimension & Live `=fx` Formula Editor Modal (anchored right next to the dimension!)
    if let Some(ci) = st.editing_constraint {
        let mut commit = false;
        let mut cancel = false;
        let is_radius = st
            .sketch
            .constraints
            .get(ci)
            .is_some_and(|c| matches!(c, Constraint2D::Radius { .. }));
        let screen = ctx.content_rect();
        let edit_w = 340.0_f32;
        let area = egui::Area::new(egui::Id::unique("aether_sketch_dim_edit"))
            .order(egui::Order::Foreground);
        let area = if let Some(sp) = st.editing_dim_screen_pos {
            let x = (sp.x - edit_w * 0.5).clamp(screen.left() + 12.0, (screen.right() - edit_w - 12.0).max(12.0));
            let y = (sp.y - 54.0).clamp(TOP_CHROME_H + 10.0, (screen.bottom() - 128.0).max(TOP_CHROME_H + 10.0));
            area.fixed_pos(Pos2::new(x, y))
        } else {
            area.anchor(Align2::CENTER_TOP, Vec2::new(0.0, TOP_CHROME_H + 10.0))
        };
        area.show(ctx, |ui| {
                theme.modal_frame(8).show(ui, |ui| {
                    ui.vertical(|ui| {
                        ui.horizontal(|ui| {
                            let hdr = if is_radius { "Radius / Ø:" } else { "Dimension:" };
                            ui.label(egui::RichText::new(hdr).strong().color(theme.readable_accent(GOLD)));
                            let resp = ui.add(
                                egui::TextEdit::singleline(&mut st.editing_dim_text)
                                    .desired_width(136.0)
                                    .hint_text(if is_radius { "2.5, Ø5, or =r_var" } else { "12.5 or =base_w / 10" }),
                            );
                            if st.focus_dim_input {
                                resp.request_focus();
                                st.focus_dim_input = false;
                            }
                            if ui.input(|i| i.key_pressed(egui::Key::Enter)) || ui.button("Apply").clicked() {
                                commit = true;
                            }
                            if ui.button("×").on_hover_text("Keep current value & close (Esc)").clicked() {
                                cancel = true;
                            }
                            if ui.small_button(egui::RichText::new("Remove").color(RED)).clicked() {
                                st.push_undo();
                                let (lm, cm, conm) = delete_entities(&mut st.sketch, &[], &[], &[], &[], &[], Some(ci));
                                st.remap_aux_indices(&lm, &cm, &conm);
                                st.recompute();
                                cancel = true;
                            }
                        });
                        // Live fx evaluation preview + quick one-click variable chips
                        let txt_trim = st.editing_dim_text.trim();
                        if txt_trim.starts_with('=') || txt_trim.parse::<f64>().is_err() {
                            match formulas.eval_expr(txt_trim) {
                                Ok(v) => {
                                    ui.label(
                                        egui::RichText::new(format!("fx → {:.3} {}", v * unit.factor(), unit.suffix()))
                                            .monospace()
                                            .size(9.6)
                                            .color(TEAL),
                                    );
                                }
                                Err(e) if !txt_trim.is_empty() => {
                                    ui.label(egui::RichText::new(format!("⚠ {e}")).size(9.4).color(RED));
                                }
                                _ => {}
                            }
                        }
                        if !formulas.rows.is_empty() {
                            ui.horizontal_wrapped(|ui| {
                                ui.spacing_mut().item_spacing.x = 3.0;
                                ui.label(egui::RichText::new("fx:").monospace().size(9.2).color(TEAL));
                                for row in formulas.rows.iter().take(6) {
                                    let nm = row.name.trim();
                                    if !nm.is_empty()
                                        && ui
                                            .small_button(egui::RichText::new(format!("={nm}")).monospace().size(9.2).color(TEAL))
                                            .on_hover_text(format!("Bind dimension to {nm} ({})", row.expr))
                                            .clicked()
                                    {
                                        st.editing_dim_text = format!("={nm}");
                                        commit = true;
                                    }
                                }
                            });
                        }
                    });
                });
            });
        if commit {
            st.commit_dim_edit(formulas);
        } else if cancel {
            st.editing_constraint = None;
        }
    }

    if close_cancel || action.is_some() {
        st.open = false;
    }
    action
}

// ===================== Geometry, Profile Detection & Compaction Helpers =====================

fn toggle_vec(v: &mut Vec<usize>, item: usize) {
    if let Some(pos) = v.iter().position(|&x| x == item) {
        v.remove(pos);
    } else {
        v.push(item);
    }
}

fn draw_dashed_segment(
    painter: &egui::Painter,
    a: Pos2,
    b: Pos2,
    dash: f32,
    gap: f32,
    stroke: Stroke,
) {
    let diff = b - a;
    let len = diff.length();
    if len < 1.0 {
        return;
    }
    let dir = diff / len;
    let period = (dash + gap).max(2.0);
    let mut t = 0.0_f32;
    while t < len {
        let t1 = (t + dash).min(len);
        painter.line_segment([a + dir * t, a + dir * t1], stroke);
        t += period;
    }
}

fn dist_point_to_seg_2d(p: Pos2, a: Pos2, b: Pos2) -> f32 {
    let v = b - a;
    let l2 = v.length_sq();
    let t = if l2 > 1e-6 {
        ((p - a).dot(v) / l2).clamp(0.0, 1.0)
    } else {
        0.0
    };
    (p - (a + v * t)).length()
}

/// Exact Liang-Barsky 2D segment-vs-axis-aligned-rectangle intersection test.
fn segment_intersects_rect(a: Pos2, b: Pos2, rect: Rect) -> bool {
    if rect.contains(a) || rect.contains(b) {
        return true;
    }
    let dx = b.x - a.x;
    let dy = b.y - a.y;
    let mut t0 = 0.0_f32;
    let mut t1 = 1.0_f32;
    for (p, q) in [
        (-dx, a.x - rect.min.x),
        (dx, rect.max.x - a.x),
        (-dy, a.y - rect.min.y),
        (dy, rect.max.y - a.y),
    ] {
        if p.abs() < 1e-9 {
            if q < 0.0 {
                return false;
            }
        } else {
            let r = q / p;
            if p < 0.0 {
                if r > t1 {
                    return false;
                }
                if r > t0 {
                    t0 = r;
                }
            } else {
                if r < t0 {
                    return false;
                }
                if r < t1 {
                    t1 = r;
                }
            }
        }
    }
    t0 <= t1
}

#[inline]
fn cross2(a: DVec2, b: DVec2) -> f64 {
    a.x * b.y - a.y * b.x
}

fn dist_point_to_line_2d(p: DVec2, a: DVec2, b: DVec2) -> f64 {
    let ab = b - a;
    let len = ab.length();
    if len < 1e-10 {
        return (p - a).length();
    }
    cross2(p - a, ab).abs() / len
}

fn circle_through_3_points(a: DVec2, b: DVec2, c: DVec2) -> Option<(DVec2, f64, bool)> {
    let d = 2.0 * (a.x * (b.y - c.y) + b.x * (c.y - a.y) + c.x * (a.y - b.y));
    if d.abs() < 1e-8 {
        return None;
    }
    let a2 = a.length_squared();
    let b2 = b.length_squared();
    let c2 = c.length_squared();
    let ux = (a2 * (b.y - c.y) + b2 * (c.y - a.y) + c2 * (a.y - b.y)) / d;
    let uy = (a2 * (c.x - b.x) + b2 * (a.x - c.x) + c2 * (b.x - a.x)) / d;
    let center = DVec2::new(ux, uy);
    let r = (a - center).length();
    // Orientation: positive cross `(b - a) × (c - a)` means a -> b -> c is CCW!
    let ccw = cross2(b - a, c - a) > 0.0;
    Some((center, r, ccw))
}

fn sample_arc_points(center: DVec2, start: DVec2, end: DVec2, radius: f64, ccw: bool, segs: usize) -> Vec<DVec2> {
    let a0 = (start.y - center.y).atan2(start.x - center.x);
    let a1 = (end.y - center.y).atan2(end.x - center.x);
    let mut da = a1 - a0;
    if ccw {
        while da <= 1e-6 {
            da += TAU;
        }
    } else {
        while da >= -1e-6 {
            da -= TAU;
        }
    }
    let n = segs.max(6);
    let mut out = Vec::with_capacity(n + 1);
    for k in 0..=n {
        let ang = a0 + da * (k as f64) / (n as f64);
        out.push(center + DVec2::new(radius * ang.cos(), radius * ang.sin()));
    }
    out[0] = start;
    out[n] = end;
    out
}

fn sample_arc_2d(sk: &Sketch2D, arc: &Arc2, segs: usize) -> Vec<DVec2> {
    let cen = sk.points[arc.center.0].pos;
    let ps = sk.points[arc.start.0].pos;
    let pe = sk.points[arc.end.0].pos;
    let r = (ps - cen).length().max(1e-5);
    sample_arc_points(cen, ps, pe, r, arc.ccw, segs)
}

fn seg_seg_intersect_t(a: DVec2, b: DVec2, c: DVec2, d: DVec2) -> Option<f64> {
    let r = b - a;
    let s = d - c;
    let denom = cross2(r, s);
    if denom.abs() < 1e-10 {
        return None;
    }
    let ca = c - a;
    let t = cross2(ca, s) / denom;
    let u = cross2(ca, r) / denom;
    if (0.0..=1.0).contains(&t) && (0.0..=1.0).contains(&u) {
        Some(t)
    } else {
        None
    }
}

fn seg_circle_intersect_ts(a: DVec2, b: DVec2, cen: DVec2, r: f64) -> Vec<f64> {
    let d = b - a;
    let f = a - cen;
    let qa = d.dot(d);
    if qa < 1e-12 {
        return Vec::new();
    }
    let qb = 2.0 * f.dot(d);
    let qc = f.dot(f) - r * r;
    let disc = qb * qb - 4.0 * qa * qc;
    if disc < 0.0 {
        return Vec::new();
    }
    let s = disc.sqrt();
    let mut out = Vec::new();
    for t in [(-qb - s) / (2.0 * qa), (-qb + s) / (2.0 * qa)] {
        if (0.0..=1.0).contains(&t) {
            out.push(t);
        }
    }
    out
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

fn ensure_ccw_2d(mut poly: Vec<DVec2>) -> Vec<DVec2> {
    if signed_area_2d(&poly) < 0.0 {
        poly.reverse();
    }
    poly
}

fn poly_centroid(poly: &[DVec2]) -> DVec2 {
    if poly.is_empty() {
        return DVec2::ZERO;
    }
    poly.iter().copied().fold(DVec2::ZERO, |a, b| a + b) / (poly.len() as f64)
}

/// Extracts ALL closed non-construction 2D loops (lines + arcs + full circles) and classifies
/// outer profile loops vs nested inner holes!
pub fn extract_sketch_profiles(sk: &Sketch2D) -> Vec<SketchProfile> {
    let mut raw_loops: Vec<Vec<DVec2>> = Vec::new();

    // 1. Every non-construction Circle2 is an exact closed loop (32 segments)
    for c in &sk.circles {
        if c.construction || c.radius < 1e-4 {
            continue;
        }
        let cen = sk.points[c.center.0].pos;
        let segs = 32usize;
        let poly: Vec<DVec2> = (0..segs)
            .map(|k| {
                let a = TAU * (k as f64) / (segs as f64);
                cen + DVec2::new(c.radius * a.cos(), c.radius * a.sin())
            })
            .collect();
        raw_loops.push(poly);
    }

    // 1b. Every closed non-construction 2D B-Spline is also a smooth closed profile loop!
    for (sid, sp) in sk.splines.iter().enumerate() {
        if sp.construction || !sp.closed || sp.control_points.len() < 3 {
            continue;
        }
        let sampled = sk.sample_spline_2d(Spline2Id(sid), 36);
        if sampled.len() >= 3 && signed_area_2d(&sampled).abs() > 1e-5 {
            raw_loops.push(ensure_ccw_2d(sampled));
        }
    }

    // 2. Build undirected edge graph of all non-construction Line2 + Arc2 + open Spline2 curves
    //    (welding coincident vertices within 1e-3 so even coincident-constrained loops close!)
    #[derive(Clone)]
    struct EdgeCurve {
        u: usize,
        v: usize,
        pts_uv: Vec<DVec2>, // points from u to v (excluding u, including v)
    }

    let mut weld_pos: Vec<DVec2> = Vec::new();
    let mut pid_to_node: Vec<usize> = vec![0; sk.points.len()];
    for (pi, pt) in sk.points.iter().enumerate() {
        if let Some(ni) = weld_pos.iter().position(|&wp| (wp - pt.pos).length() < 1e-3) {
            pid_to_node[pi] = ni;
        } else {
            pid_to_node[pi] = weld_pos.len();
            weld_pos.push(pt.pos);
        }
    }

    let mut edges: Vec<EdgeCurve> = Vec::new();
    for l in &sk.lines {
        if l.construction {
            continue;
        }
        let u = pid_to_node[l.start.0];
        let v = pid_to_node[l.end.0];
        if u != v {
            edges.push(EdgeCurve {
                u,
                v,
                pts_uv: vec![weld_pos[v]],
            });
        }
    }
    for arc in &sk.arcs {
        let u = pid_to_node[arc.start.0];
        let v = pid_to_node[arc.end.0];
        if u != v {
            let sampled = sample_arc_2d(sk, arc, 16);
            edges.push(EdgeCurve {
                u,
                v,
                pts_uv: sampled[1..].to_vec(),
            });
        }
    }
    for (sid, sp) in sk.splines.iter().enumerate() {
        if sp.construction || sp.closed || sp.control_points.len() < 2 {
            continue;
        }
        let u = pid_to_node[sp.control_points[0].0];
        let v = pid_to_node[sp.control_points[sp.control_points.len() - 1].0];
        if u != v {
            let sampled = sk.sample_spline_2d(Spline2Id(sid), 24);
            if sampled.len() >= 2 {
                edges.push(EdgeCurve {
                    u,
                    v,
                    pts_uv: sampled[1..].to_vec(),
                });
            }
        }
    }

    // Trace simple closed cycles by walking adjacent unused edges (degree-2 chains + greedy turn)
    let mut adj: HashMap<usize, Vec<usize>> = HashMap::new();
    for (ei, e) in edges.iter().enumerate() {
        adj.entry(e.u).or_default().push(ei);
        adj.entry(e.v).or_default().push(ei);
    }
    let mut used = vec![false; edges.len()];
    for start_ei in 0..edges.len() {
        if used[start_ei] {
            continue;
        }
        // Only start from nodes of degree >= 2
        if adj.get(&edges[start_ei].u).map_or(0, Vec::len) < 2
            || adj.get(&edges[start_ei].v).map_or(0, Vec::len) < 2
        {
            continue;
        }
        let start_node = edges[start_ei].u;
        let mut cur_node = edges[start_ei].v;
        let mut trail_edges = vec![start_ei];
        let mut poly = vec![weld_pos[start_node]];
        poly.extend_from_slice(&edges[start_ei].pts_uv);
        let mut local_used = HashSet::new();
        local_used.insert(start_ei);

        let mut closed = false;
        for _ in 0..(edges.len() + 2) {
            if cur_node == start_node {
                closed = true;
                break;
            }
            let Some(inc) = adj.get(&cur_node) else {
                break;
            };
            let next_ei = inc
                .iter()
                .copied()
                .find(|&ei| !used[ei] && !local_used.contains(&ei));
            let Some(ei) = next_ei else {
                break;
            };
            local_used.insert(ei);
            trail_edges.push(ei);
            let e = &edges[ei];
            if e.u == cur_node {
                poly.extend_from_slice(&e.pts_uv);
                cur_node = e.v;
            } else {
                // Traverse reversed
                let mut rev = Vec::with_capacity(e.pts_uv.len());
                for p in e.pts_uv.iter().rev().skip(1) {
                    rev.push(*p);
                }
                rev.push(weld_pos[e.u]);
                poly.extend(rev);
                cur_node = e.u;
            }
        }
        if closed && poly.len() >= 4 {
            poly.pop(); // drop duplicate closing point
            if signed_area_2d(&poly).abs() > 1e-5 {
                for ei in trail_edges {
                    used[ei] = true;
                }
                raw_loops.push(ensure_ccw_2d(poly));
            }
        }
    }

    // 3. Sort loops largest-area first and nest holes cleanly inside enclosing outer loops!
    raw_loops.sort_by(|a, b| {
        signed_area_2d(b)
            .abs()
            .total_cmp(&signed_area_2d(a).abs())
    });

    let mut parent: Vec<Option<usize>> = vec![None; raw_loops.len()];
    for i in 0..raw_loops.len() {
        let probe = raw_loops[i][0];
        // Smallest enclosing loop with strictly larger area is parent
        for j in (0..i).rev() {
            if kernel_brep::point_in_polygon_2d(probe, &raw_loops[j]) {
                parent[i] = Some(j);
                break;
            }
        }
    }

    let mut depth_of = vec![0usize; raw_loops.len()];
    for i in 0..raw_loops.len() {
        let mut d = 0;
        let mut cur = parent[i];
        while let Some(p) = cur {
            d += 1;
            cur = parent[p];
        }
        depth_of[i] = d;
    }

    let mut out = Vec::new();
    for i in 0..raw_loops.len() {
        if depth_of[i].is_multiple_of(2) {
            let mut holes = Vec::new();
            for j in 0..raw_loops.len() {
                if parent[j] == Some(i) {
                    holes.push(raw_loops[j].clone());
                }
            }
            out.push(SketchProfile {
                outer: raw_loops[i].clone(),
                holes,
            });
        }
    }
    out
}

/// Extracts non-construction open polylines (lines & arcs not forming a closed loop) for `CommitCurves`.
pub fn extract_open_polylines(sk: &Sketch2D) -> Vec<Vec<DVec2>> {
    let mut out = Vec::new();
    for l in &sk.lines {
        if !l.construction {
            out.push(vec![sk.points[l.start.0].pos, sk.points[l.end.0].pos]);
        }
    }
    for arc in &sk.arcs {
        out.push(sample_arc_2d(sk, arc, 16));
    }
    for (sid, sp) in sk.splines.iter().enumerate() {
        if !sp.construction && !sp.closed {
            let pts = sk.sample_spline_2d(Spline2Id(sid), 28);
            if pts.len() >= 2 {
                out.push(pts);
            }
        }
    }
    out
}

fn constraint_related_entities(c: &Constraint2D) -> (Vec<usize>, Vec<usize>, Vec<usize>) {
    match *c {
        Constraint2D::FixPoint { pt, .. } => (vec![pt.0], vec![], vec![]),
        Constraint2D::Coincident { a, b }
        | Constraint2D::Distance { a, b, .. }
        | Constraint2D::HorizontalDistance { a, b, .. }
        | Constraint2D::VerticalDistance { a, b, .. } => (vec![a.0, b.0], vec![], vec![]),
        Constraint2D::Horizontal { line } | Constraint2D::Vertical { line } => (vec![], vec![line.0], vec![]),
        Constraint2D::Parallel { l1, l2 }
        | Constraint2D::Perpendicular { l1, l2 }
        | Constraint2D::Angle { l1, l2, .. }
        | Constraint2D::EqualLength { l1, l2 } => (vec![], vec![l1.0, l2.0], vec![]),
        Constraint2D::Radius { circle, .. } => (vec![], vec![], vec![circle.0]),
        Constraint2D::TangentLineCircle { line, circle } => (vec![], vec![line.0], vec![circle.0]),
        Constraint2D::PointOnCircle { pt, circle } => (vec![pt.0], vec![], vec![circle.0]),
        Constraint2D::Symmetric { a, b, axis } => (vec![a.0, b.0], vec![axis.0], vec![]),
    }
}

fn constraint_description(c: &Constraint2D) -> &'static str {
    match *c {
        Constraint2D::FixPoint { .. } => "Fixed Point",
        Constraint2D::Coincident { .. } => "Coincident Points",
        Constraint2D::Horizontal { .. } => "Horizontal (H)",
        Constraint2D::Vertical { .. } => "Vertical (V)",
        Constraint2D::Distance { .. } => "Aligned Distance",
        Constraint2D::HorizontalDistance { .. } => "Horizontal Distance (ΔX)",
        Constraint2D::VerticalDistance { .. } => "Vertical Distance (ΔY)",
        Constraint2D::Parallel { .. } => "Parallel (∥)",
        Constraint2D::Perpendicular { .. } => "Perpendicular (⊥)",
        Constraint2D::Angle { .. } => "Angle (∠)",
        Constraint2D::EqualLength { .. } => "Equal Length (=)",
        Constraint2D::Radius { .. } => "Circle Radius",
        Constraint2D::TangentLineCircle { .. } => "Tangent Line–Circle (T)",
        Constraint2D::PointOnCircle { .. } => "Point On Circle",
        Constraint2D::Symmetric { .. } => "Symmetric (Sym)",
    }
}

/// Ray `(orig + t * dir, t > 0)` vs segment `[c, d]` intersection parameter `t`.
fn ray_seg_intersect_t(orig: DVec2, dir: DVec2, c: DVec2, d: DVec2) -> Option<f64> {
    let cd = d - c;
    let denom = cross2(dir, cd);
    if denom.abs() < 1e-10 {
        return None;
    }
    let oc = c - orig;
    let t = cross2(oc, cd) / denom;
    let u = cross2(oc, dir) / denom;
    if t > 1e-4 && (-1e-5..=1.0 + 1e-5).contains(&u) {
        Some(t)
    } else {
        None
    }
}

/// Ray `(orig + t * dir, t > 0)` vs circle `(cen, r)` intersection parameters `t`.
fn ray_circle_intersect_ts(orig: DVec2, dir: DVec2, cen: DVec2, r: f64) -> Vec<f64> {
    let f = orig - cen;
    let a = dir.length_squared();
    let b = 2.0 * f.dot(dir);
    let c = f.length_squared() - r * r;
    let disc = b * b - 4.0 * a * c;
    if disc < 0.0 || a < 1e-12 {
        return Vec::new();
    }
    let sd = disc.sqrt();
    let mut out = Vec::new();
    for t in [(-b - sd) / (2.0 * a), (-b + sd) / (2.0 * a)] {
        if t > 1e-4 {
            out.push(t);
        }
    }
    out
}

fn angle_on_arc(pt: DVec2, cen: DVec2, start: DVec2, end: DVec2, ccw: bool) -> bool {
    let a0 = (start.y - cen.y).atan2(start.x - cen.x);
    let a1 = (end.y - cen.y).atan2(end.x - cen.x);
    let ap = (pt.y - cen.y).atan2(pt.x - cen.x);
    if ccw {
        let sweep = (a1 - a0).rem_euclid(TAU);
        let rel = (ap - a0).rem_euclid(TAU);
        rel <= sweep + 1e-4
    } else {
        let sweep = (a0 - a1).rem_euclid(TAU);
        let rel = (a0 - ap).rem_euclid(TAU);
        rel <= sweep + 1e-4
    }
}

fn constraint_uses_point(c: &Constraint2D, pid: Point2Id) -> bool {
    match *c {
        Constraint2D::FixPoint { pt, .. } | Constraint2D::PointOnCircle { pt, .. } => pt == pid,
        Constraint2D::Coincident { a, b }
        | Constraint2D::Distance { a, b, .. }
        | Constraint2D::HorizontalDistance { a, b, .. }
        | Constraint2D::VerticalDistance { a, b, .. }
        | Constraint2D::Symmetric { a, b, .. } => a == pid || b == pid,
        _ => false,
    }
}

fn constraint_glyph(sk: &Sketch2D, c: &Constraint2D) -> Option<(&'static str, DVec2)> {
    match *c {
        Constraint2D::Horizontal { line } => {
            let l = sk.lines.get(line.0)?;
            Some(("H", (sk.points[l.start.0].pos + sk.points[l.end.0].pos) * 0.5))
        }
        Constraint2D::Vertical { line } => {
            let l = sk.lines.get(line.0)?;
            Some(("V", (sk.points[l.start.0].pos + sk.points[l.end.0].pos) * 0.5))
        }
        Constraint2D::Perpendicular { l1, .. } => {
            let l = sk.lines.get(l1.0)?;
            Some(("⊥", sk.points[l.end.0].pos))
        }
        Constraint2D::Parallel { l1, .. } => {
            let l = sk.lines.get(l1.0)?;
            Some(("∥", (sk.points[l.start.0].pos + sk.points[l.end.0].pos) * 0.5))
        }
        Constraint2D::EqualLength { l1, .. } => {
            let l = sk.lines.get(l1.0)?;
            Some(("=", (sk.points[l.start.0].pos + sk.points[l.end.0].pos) * 0.5))
        }
        Constraint2D::TangentLineCircle { line, .. } => {
            let l = sk.lines.get(line.0)?;
            Some(("T", (sk.points[l.start.0].pos + sk.points[l.end.0].pos) * 0.5))
        }
        Constraint2D::Symmetric { a, b, .. } => {
            Some(("Sym", (sk.points[a.0].pos + sk.points[b.0].pos) * 0.5))
        }
        _ => None,
    }
}

/// Infers whether a Smart Dimension between `pa` and `pb` should be Horizontal (`ΔX`),
/// Vertical (`ΔY`), or Aligned based on where the user pulls the cursor.
pub fn infer_dim_orient(pa: DVec2, pb: DVec2, cursor: DVec2) -> DimOrient {
    let dx = (pb.x - pa.x).abs();
    let dy = (pb.y - pa.y).abs();
    // Already axis-aligned segments stay crisp Aligned `Distance`
    if dx < 1e-3 || dy < 1e-3 {
        return DimOrient::Aligned;
    }
    let min_x = pa.x.min(pb.x);
    let max_x = pa.x.max(pb.x);
    let min_y = pa.y.min(pb.y);
    let max_y = pa.y.max(pb.y);
    let in_x = cursor.x >= min_x - dx * 0.15 && cursor.x <= max_x + dx * 0.15;
    let in_y = cursor.y >= min_y - dy * 0.15 && cursor.y <= max_y + dy * 0.15;
    if in_x && !in_y {
        DimOrient::Horizontal
    } else if in_y && !in_x {
        DimOrient::Vertical
    } else {
        DimOrient::Aligned
    }
}

fn line_line_intersection_2d(a1: DVec2, a2: DVec2, b1: DVec2, b2: DVec2) -> Option<DVec2> {
    let da = a2 - a1;
    let db = b2 - b1;
    let denom = cross2(da, db);
    if denom.abs() < 1e-8 {
        return None;
    }
    let t = cross2(b1 - a1, db) / denom;
    Some(a1 + da * t)
}

fn paint_dim_arrowhead(painter: &egui::Painter, tip: Pos2, from: Pos2, col: Color32) {
    let v = tip - from;
    let l = v.length();
    if l < 1.0 {
        return;
    }
    let dir = v / l;
    let perp = Vec2::new(-dir.y, dir.x);
    let base = tip - dir * 8.0;
    painter.add(Shape::convex_polygon(
        vec![tip, base + perp * 2.9, base - perp * 2.9],
        col,
        Stroke::NONE,
    ));
}

fn paint_dim_pill(
    painter: &egui::Painter,
    center: Pos2,
    lbl: &str,
    active: bool,
    is_fx: bool,
    is_preview: bool,
    theme: &StudioTheme,
) {
    let pill_w = (lbl.len() as f32 * 6.5 + 14.0).max(40.0);
    let pill_r = Rect::from_center_size(center, Vec2::new(pill_w, 19.0));
    let bg = if active {
        GOLD
    } else if is_preview {
        match theme.mode {
            ThemeMode::Dark => Color32::from_rgba_unmultiplied(15, 23, 42, 235),
            ThemeMode::Light => Color32::from_rgba_unmultiplied(255, 255, 255, 242),
        }
    } else {
        match theme.mode {
            ThemeMode::Dark => Color32::from_rgba_unmultiplied(15, 23, 42, 228),
            ThemeMode::Light => Color32::from_rgba_unmultiplied(255, 255, 255, 236),
        }
    };
    let border = if active {
        GOLD
    } else if is_preview || is_fx {
        TEAL
    } else {
        theme.accent
    };
    let fg = if active {
        Color32::from_rgb(15, 23, 42)
    } else if is_fx || is_preview {
        theme.readable_accent(TEAL)
    } else {
        theme.text
    };
    painter.rect_filled(pill_r, CornerRadius::same(4), bg);
    painter.rect_stroke(
        pill_r,
        CornerRadius::same(4),
        Stroke::new(if active || is_preview { 1.3 } else { 1.0 }, border),
        egui::StrokeKind::Inside,
    );
    painter.text(
        pill_r.center(),
        Align2::CENTER_CENTER,
        lbl,
        egui::FontId::monospace(10.0),
        fg,
    );
}

#[allow(clippy::too_many_arguments)]
fn paint_linear_drafting_dim(
    painter: &egui::Painter,
    pa: DVec2,
    pb: DVec2,
    anchor: DVec2,
    orient: DimOrient,
    lbl: &str,
    active: bool,
    is_fx: bool,
    is_preview: bool,
    proj: &impl Fn(DVec2) -> Option<Pos2>,
    theme: &StudioTheme,
) {
    let (da, db) = match orient {
        DimOrient::Horizontal => (DVec2::new(pa.x, anchor.y), DVec2::new(pb.x, anchor.y)),
        DimOrient::Vertical => (DVec2::new(anchor.x, pa.y), DVec2::new(anchor.x, pb.y)),
        DimOrient::Aligned => {
            let v = pb - pa;
            let len = v.length();
            if len < 1e-6 {
                return;
            }
            let dir = v / len;
            let perp = DVec2::new(-dir.y, dir.x);
            let off = (anchor - pa).dot(perp);
            (pa + perp * off, pb + perp * off)
        }
    };

    let (Some(sa), Some(sb), Some(sda), Some(sdb), Some(s_anc)) =
        (proj(pa), proj(pb), proj(da), proj(db), proj(anchor))
    else {
        return;
    };

    let line_col = if active {
        GOLD
    } else if is_preview || is_fx {
        theme.readable_accent(TEAL)
    } else {
        theme.readable_accent(theme.accent)
    };
    let witness_col = Color32::from_rgba_unmultiplied(
        line_col.r(),
        line_col.g(),
        line_col.b(),
        if is_preview { 165 } else { 135 },
    );
    let witness_stroke = Stroke::new(1.0, witness_col);
    let dim_stroke = Stroke::new(if active || is_preview { 1.5 } else { 1.2 }, line_col);

    // Witness / extension lines with clean ISO gap (4px from vertex) & overshoot (5px past dim line)
    for (p_geom, p_dim) in [(sa, sda), (sb, sdb)] {
        let dv = p_dim - p_geom;
        let dl = dv.length();
        if dl > 6.0 {
            let u = dv / dl;
            let start = p_geom + u * 4.0;
            let end = p_dim + u * 5.0;
            painter.line_segment([start, end], witness_stroke);
        }
    }

    // Main dimension line (extending to anchor if user dragged label outside the segment!)
    let span = (sdb - sda).length();
    if is_preview {
        draw_dashed_segment(painter, sda, sdb, 5.0, 3.0, dim_stroke);
    } else {
        painter.line_segment([sda, sdb], dim_stroke);
    }
    if span >= 22.0 {
        paint_dim_arrowhead(painter, sda, sdb, line_col);
        paint_dim_arrowhead(painter, sdb, sda, line_col);
    } else if span >= 2.0 {
        let dir = (sdb - sda) / span;
        painter.line_segment([sda - dir * 12.0, sda], dim_stroke);
        painter.line_segment([sdb, sdb + dir * 12.0], dim_stroke);
        paint_dim_arrowhead(painter, sda, sda - dir * 12.0, line_col);
        paint_dim_arrowhead(painter, sdb, sdb + dir * 12.0, line_col);
    }

    // Subtle leader tick if label was dragged past either end of the dimension line
    let dim_mid = Pos2::new(0.5 * (sda.x + sdb.x), 0.5 * (sda.y + sdb.y));
    let seg_v = sdb - sda;
    let l2 = seg_v.length_sq();
    let t_proj = if l2 > 1e-4 {
        ((s_anc - sda).dot(seg_v) / l2).clamp(0.0, 1.0)
    } else {
        0.5
    };
    let nearest = sda + seg_v * t_proj;
    if (s_anc - nearest).length() > 14.0 {
        painter.line_segment([nearest, s_anc], witness_stroke);
    } else if (s_anc - dim_mid).length() > span * 0.52 {
        painter.line_segment([nearest, s_anc], dim_stroke);
    }

    paint_dim_pill(painter, s_anc, lbl, active, is_fx, is_preview, theme);
}

#[allow(clippy::too_many_arguments)]
fn paint_radius_drafting_dim(
    painter: &egui::Painter,
    cen: DVec2,
    radius: f64,
    anchor: DVec2,
    lbl: &str,
    active: bool,
    is_fx: bool,
    is_preview: bool,
    proj: &impl Fn(DVec2) -> Option<Pos2>,
    theme: &StudioTheme,
) {
    let dir_raw = anchor - cen;
    let dir = if dir_raw.length() > 1e-5 {
        dir_raw.normalize()
    } else {
        DVec2::new(0.707, 0.707)
    };
    let rim = cen + dir * radius;
    let (Some(s_cen), Some(s_rim), Some(s_anc)) = (proj(cen), proj(rim), proj(anchor)) else {
        return;
    };
    let col = if active {
        GOLD
    } else if is_preview || is_fx {
        theme.readable_accent(TEAL)
    } else {
        theme.readable_accent(theme.accent)
    };
    let stroke = Stroke::new(if active || is_preview { 1.5 } else { 1.2 }, col);
    // Crisp center mark (+)
    painter.line_segment([s_cen - Vec2::new(4.5, 0.0), s_cen + Vec2::new(4.5, 0.0)], Stroke::new(1.0, col));
    painter.line_segment([s_cen - Vec2::new(0.0, 4.5), s_cen + Vec2::new(0.0, 4.5)], Stroke::new(1.0, col));
    // Radial leader line from center through rim to label
    if is_preview {
        draw_dashed_segment(painter, s_cen, s_anc, 5.0, 3.0, stroke);
    } else {
        painter.line_segment([s_cen, s_rim], Stroke::new(1.0, Color32::from_rgba_unmultiplied(col.r(), col.g(), col.b(), 130)));
        painter.line_segment([s_rim, s_anc], stroke);
    }
    paint_dim_arrowhead(painter, s_rim, s_cen, col);
    paint_dim_pill(painter, s_anc, lbl, active, is_fx, is_preview, theme);
}

#[allow(clippy::too_many_arguments)]
fn paint_angle_drafting_dim(
    painter: &egui::Painter,
    a1: DVec2,
    a2: DVec2,
    b1: DVec2,
    b2: DVec2,
    anchor: DVec2,
    lbl: &str,
    active: bool,
    is_fx: bool,
    is_preview: bool,
    proj: &impl Fn(DVec2) -> Option<Pos2>,
    theme: &StudioTheme,
) {
    let vertex = line_line_intersection_2d(a1, a2, b1, b2).unwrap_or(a1);
    let r = (anchor - vertex).length().max(0.35);
    let mut d1 = (a2 - a1).normalize();
    let mut d2 = (b2 - b1).normalize();
    // Point both rays into the half-plane closest to `anchor`
    let to_anc = (anchor - vertex).normalize();
    if d1.dot(to_anc) < 0.0 {
        d1 = -d1;
    }
    if d2.dot(to_anc) < 0.0 {
        d2 = -d2;
    }
    let ang1 = d1.y.atan2(d1.x);
    let mut sweep = cross2(d1, d2).atan2(d1.dot(d2));
    if sweep.abs() < 1e-4 {
        sweep = 0.25;
    }

    let col = if active {
        GOLD
    } else if is_preview || is_fx {
        theme.readable_accent(TEAL)
    } else {
        theme.readable_accent(theme.accent)
    };
    let stroke = Stroke::new(if active || is_preview { 1.5 } else { 1.2 }, col);
    let ext_col = Color32::from_rgba_unmultiplied(col.r(), col.g(), col.b(), 130);

    let arc_end1 = vertex + d1 * r;
    let arc_end2 = vertex + d2 * r;
    if let (Some(sv), Some(se1), Some(se2)) = (proj(vertex), proj(arc_end1), proj(arc_end2)) {
        painter.line_segment([sv, se1], Stroke::new(1.0, ext_col));
        painter.line_segment([sv, se2], Stroke::new(1.0, ext_col));
    }

    let steps = 24usize;
    let mut pts = Vec::with_capacity(steps + 1);
    for k in 0..=steps {
        let a = ang1 + sweep * (k as f64) / (steps as f64);
        let p = vertex + DVec2::new(a.cos(), a.sin()) * r;
        if let Some(sp) = proj(p) {
            pts.push(sp);
        }
    }
    if pts.len() >= 2 {
        painter.add(Shape::line(pts.clone(), stroke));
        paint_dim_arrowhead(painter, pts[0], pts[1], col);
        paint_dim_arrowhead(painter, pts[pts.len() - 1], pts[pts.len() - 2], col);
    }
    if let Some(s_anc) = proj(anchor) {
        paint_dim_pill(painter, s_anc, lbl, active, is_fx, is_preview, theme);
    }
}

#[allow(clippy::too_many_arguments)]
fn paint_sketch_constraint_dim(
    painter: &egui::Painter,
    sk: &Sketch2D,
    con: &Constraint2D,
    anchor: DVec2,
    lbl: &str,
    active: bool,
    is_fx: bool,
    is_preview: bool,
    proj: &impl Fn(DVec2) -> Option<Pos2>,
    theme: &StudioTheme,
) {
    match *con {
        Constraint2D::Distance { a, b, .. } => {
            if let (Some(pa), Some(pb)) = (sk.points.get(a.0), sk.points.get(b.0)) {
                paint_linear_drafting_dim(
                    painter, pa.pos, pb.pos, anchor, DimOrient::Aligned, lbl, active, is_fx, is_preview, proj, theme,
                );
            }
        }
        Constraint2D::HorizontalDistance { a, b, .. } => {
            if let (Some(pa), Some(pb)) = (sk.points.get(a.0), sk.points.get(b.0)) {
                paint_linear_drafting_dim(
                    painter, pa.pos, pb.pos, anchor, DimOrient::Horizontal, lbl, active, is_fx, is_preview, proj, theme,
                );
            }
        }
        Constraint2D::VerticalDistance { a, b, .. } => {
            if let (Some(pa), Some(pb)) = (sk.points.get(a.0), sk.points.get(b.0)) {
                paint_linear_drafting_dim(
                    painter, pa.pos, pb.pos, anchor, DimOrient::Vertical, lbl, active, is_fx, is_preview, proj, theme,
                );
            }
        }
        Constraint2D::Radius { circle, .. } => {
            if let Some(c) = sk.circles.get(circle.0)
                && let Some(cen) = sk.points.get(c.center.0)
            {
                paint_radius_drafting_dim(
                    painter, cen.pos, c.radius, anchor, lbl, active, is_fx, is_preview, proj, theme,
                );
            }
        }
        Constraint2D::Angle { l1, l2, .. } => {
            if let (Some(la), Some(lb)) = (sk.lines.get(l1.0), sk.lines.get(l2.0))
                && let (Some(a1), Some(a2), Some(b1), Some(b2)) = (
                    sk.points.get(la.start.0),
                    sk.points.get(la.end.0),
                    sk.points.get(lb.start.0),
                    sk.points.get(lb.end.0),
                )
            {
                paint_angle_drafting_dim(
                    painter, a1.pos, a2.pos, b1.pos, b2.pos, anchor, lbl, active, is_fx, is_preview, proj, theme,
                );
            }
        }
        _ => {}
    }
}

fn paint_pending_dimension_preview(
    painter: &egui::Painter,
    sk: &Sketch2D,
    pending: &PendingDim,
    cursor: DVec2,
    proj: &impl Fn(DVec2) -> Option<Pos2>,
    theme: &StudioTheme,
) {
    match *pending {
        PendingDim::Point(p1) => {
            if let Some(pt) = sk.points.get(p1)
                && let (Some(sp1), Some(sc)) = (proj(pt.pos), proj(cursor))
            {
                painter.circle_stroke(sp1, 7.5, Stroke::new(2.0, GOLD));
                draw_dashed_segment(painter, sp1, sc, 5.0, 4.0, Stroke::new(1.3, TEAL));
            }
        }
        PendingDim::Line(lid) => {
            if let Some(l) = sk.lines.get(lid)
                && let (Some(pa), Some(pb)) = (sk.points.get(l.start.0), sk.points.get(l.end.0))
            {
                if let (Some(sa), Some(sb)) = (proj(pa.pos), proj(pb.pos)) {
                    painter.line_segment([sa, sb], Stroke::new(3.0, GOLD));
                }
                let orient = infer_dim_orient(pa.pos, pb.pos, cursor);
                let lbl = match orient {
                    DimOrient::Horizontal => format!("ΔX {:.2}", (pb.pos.x - pa.pos.x).abs()),
                    DimOrient::Vertical => format!("ΔY {:.2}", (pb.pos.y - pa.pos.y).abs()),
                    DimOrient::Aligned => format!("{:.2}", (pb.pos - pa.pos).length()),
                };
                paint_linear_drafting_dim(
                    painter, pa.pos, pb.pos, cursor, orient, &lbl, false, false, true, proj, theme,
                );
            }
        }
        PendingDim::TwoPoints { a, b } => {
            if let (Some(pa), Some(pb)) = (sk.points.get(a), sk.points.get(b)) {
                if let Some(sa) = proj(pa.pos) {
                    painter.circle_stroke(sa, 6.5, Stroke::new(2.0, GOLD));
                }
                if let Some(sb) = proj(pb.pos) {
                    painter.circle_stroke(sb, 6.5, Stroke::new(2.0, GOLD));
                }
                let orient = infer_dim_orient(pa.pos, pb.pos, cursor);
                let lbl = match orient {
                    DimOrient::Horizontal => format!("ΔX {:.2}", (pb.pos.x - pa.pos.x).abs()),
                    DimOrient::Vertical => format!("ΔY {:.2}", (pb.pos.y - pa.pos.y).abs()),
                    DimOrient::Aligned => format!("{:.2}", (pb.pos - pa.pos).length()),
                };
                paint_linear_drafting_dim(
                    painter, pa.pos, pb.pos, cursor, orient, &lbl, false, false, true, proj, theme,
                );
            }
        }
        PendingDim::TwoLinesAngle { l1, l2 } => {
            if let (Some(la), Some(lb)) = (sk.lines.get(l1), sk.lines.get(l2))
                && let (Some(a1), Some(a2), Some(b1), Some(b2)) = (
                    sk.points.get(la.start.0),
                    sk.points.get(la.end.0),
                    sk.points.get(lb.start.0),
                    sk.points.get(lb.end.0),
                )
            {
                if let (Some(s1), Some(s2)) = (proj(a1.pos), proj(a2.pos)) {
                    painter.line_segment([s1, s2], Stroke::new(2.8, GOLD));
                }
                if let (Some(s1), Some(s2)) = (proj(b1.pos), proj(b2.pos)) {
                    painter.line_segment([s1, s2], Stroke::new(2.8, GOLD));
                }
                let d1 = (a2.pos - a1.pos).normalize();
                let d2 = (b2.pos - b1.pos).normalize();
                let deg = cross2(d1, d2).atan2(d1.dot(d2)).abs().to_degrees();
                let lbl = format!("{deg:.1}°");
                paint_angle_drafting_dim(
                    painter, a1.pos, a2.pos, b1.pos, b2.pos, cursor, &lbl, false, false, true, proj, theme,
                );
            }
        }
        PendingDim::TwoLinesParallel { l1, l2 } => {
            if let (Some(la), Some(lb)) = (sk.lines.get(l1), sk.lines.get(l2))
                && let (Some(a1), Some(a2), Some(b1)) = (
                    sk.points.get(la.start.0),
                    sk.points.get(la.end.0),
                    sk.points.get(lb.start.0),
                )
            {
                let dir = (a2.pos - a1.pos).normalize();
                let (orient, val) = if dir.y.abs() < 0.05 {
                    (DimOrient::Vertical, (b1.pos.y - a1.pos.y).abs())
                } else if dir.x.abs() < 0.05 {
                    (DimOrient::Horizontal, (b1.pos.x - a1.pos.x).abs())
                } else {
                    (DimOrient::Aligned, (b1.pos - a1.pos).length())
                };
                let lbl = format!("{val:.2}");
                paint_linear_drafting_dim(
                    painter, a1.pos, b1.pos, cursor, orient, &lbl, false, false, true, proj, theme,
                );
            }
        }
        PendingDim::Circle(cid) => {
            if let Some(c) = sk.circles.get(cid)
                && let Some(cen) = sk.points.get(c.center.0)
            {
                let lbl = format!("R {:.2} (Ø {:.2})", c.radius, c.radius * 2.0);
                paint_radius_drafting_dim(
                    painter, cen.pos, c.radius, cursor, &lbl, false, false, true, proj, theme,
                );
            }
        }
        PendingDim::Arc(aid) => {
            if let Some(arc) = sk.arcs.get(aid)
                && let (Some(cen), Some(st)) = (sk.points.get(arc.center.0), sk.points.get(arc.start.0))
            {
                let r = (st.pos - cen.pos).length();
                let lbl = format!("R {r:.2}");
                paint_radius_drafting_dim(
                    painter, cen.pos, r, cursor, &lbl, false, false, true, proj, theme,
                );
            }
        }
    }
}

fn constraint_dim_anchor(sk: &Sketch2D, c: &Constraint2D) -> Option<DVec2> {
    match *c {
        Constraint2D::Distance { a, b, .. } => {
            let pa = sk.points.get(a.0)?.pos;
            let pb = sk.points.get(b.0)?.pos;
            let mid = (pa + pb) * 0.5;
            let d = pb - pa;
            let perp = if d.length() > 1e-6 {
                DVec2::new(-d.y, d.x).normalize() * 0.45
            } else {
                DVec2::new(0.0, 0.45)
            };
            Some(mid + perp)
        }
        Constraint2D::HorizontalDistance { a, b, .. } => {
            let pa = sk.points.get(a.0)?.pos;
            let pb = sk.points.get(b.0)?.pos;
            Some(DVec2::new(0.5 * (pa.x + pb.x), pa.y.max(pb.y) + 0.48))
        }
        Constraint2D::VerticalDistance { a, b, .. } => {
            let pa = sk.points.get(a.0)?.pos;
            let pb = sk.points.get(b.0)?.pos;
            Some(DVec2::new(pa.x.max(pb.x) + 0.55, 0.5 * (pa.y + pb.y)))
        }
        Constraint2D::Radius { circle, .. } => {
            let c = sk.circles.get(circle.0)?;
            let cen = sk.points.get(c.center.0)?.pos;
            Some(cen + DVec2::new(c.radius + 0.45, c.radius * 0.45))
        }
        Constraint2D::Angle { l1, l2, .. } => {
            let la = sk.lines.get(l1.0)?;
            let lb = sk.lines.get(l2.0)?;
            let a1 = sk.points.get(la.start.0)?.pos;
            let a2 = sk.points.get(la.end.0)?.pos;
            let b1 = sk.points.get(lb.start.0)?.pos;
            let b2 = sk.points.get(lb.end.0)?.pos;
            let v = line_line_intersection_2d(a1, a2, b1, b2).unwrap_or(a1);
            let bis = (a2 - a1).normalize() + (b2 - b1).normalize();
            let dir = if bis.length() > 1e-4 { bis.normalize() } else { DVec2::new(0.707, 0.707) };
            Some(v + dir * 0.65)
        }
        _ => None,
    }
}

fn constraint_dim_label(c: &Constraint2D) -> Option<String> {
    match *c {
        Constraint2D::Distance { dist, .. } => Some(format!("{dist:.2}")),
        Constraint2D::HorizontalDistance { dx, .. } => Some(format!("ΔX {dx:.2}")),
        Constraint2D::VerticalDistance { dy, .. } => Some(format!("ΔY {dy:.2}")),
        Constraint2D::Radius { radius, .. } => Some(format!("R {radius:.2}")),
        Constraint2D::Angle { radians, .. } => Some(format!("{:.1}°", radians.to_degrees())),
        _ => None,
    }
}

fn constraint_numeric_display(c: &Constraint2D) -> Option<f64> {
    match *c {
        Constraint2D::Distance { dist, .. } => Some(dist),
        Constraint2D::HorizontalDistance { dx, .. } => Some(dx),
        Constraint2D::VerticalDistance { dy, .. } => Some(dy),
        Constraint2D::Radius { radius, .. } => Some(radius),
        Constraint2D::Angle { radians, .. } => Some(radians.to_degrees()),
        _ => None,
    }
}

fn apply_constraint_numeric_value(c: &mut Constraint2D, v: f64) -> Result<(), String> {
    if !v.is_finite() {
        return Err("Dimension must be finite".into());
    }
    match c {
        Constraint2D::Distance { dist, .. } => {
            if v <= 1e-4 {
                return Err("Distance must be > 0".into());
            }
            *dist = v;
        }
        Constraint2D::HorizontalDistance { dx, .. } => *dx = v,
        Constraint2D::VerticalDistance { dy, .. } => *dy = v,
        Constraint2D::Radius { radius, .. } => {
            if v <= 1e-4 {
                return Err("Radius must be > 0".into());
            }
            *radius = v;
        }
        Constraint2D::Angle { radians, .. } => *radians = v.to_radians(),
        _ => {}
    }
    Ok(())
}

/// Collects 3D boundary edge segments belonging to `(body_id, face_index)` for 3D-to-2D projection.
fn collect_3d_face_segments(doc: &StudioDoc, body_id: u64, face_index: usize) -> Vec<(DVec3, DVec3)> {
    let Some(body) = doc.bodies.iter().find(|b| b.id == body_id) else {
        return Vec::new();
    };
    if let Some(fm) = body
        .cache
        .faces_meta
        .iter()
        .find(|f| f.face_index == face_index)
    {
        if !fm.boundary_segments.is_empty() {
            return fm
                .boundary_segments
                .iter()
                .map(|&[a, b]| (a, b))
                .collect();
        }
        if fm.poly_2d.len() >= 3 {
            let n = fm.normal.normalize();
            let ref_v = if n.x.abs() < 0.9 { DVec3::X } else { DVec3::Y };
            let u = ref_v.cross(n).normalize();
            let v = n.cross(u).normalize();
            let to3 = |p: [f64; 2]| fm.centroid + u * p[0] + v * p[1];
            let k = fm.poly_2d.len();
            return (0..k)
                .map(|i| (to3(fm.poly_2d[i]), to3(fm.poly_2d[(i + 1) % k])))
                .collect();
        }
    }
    Vec::new()
}

type DeleteRemap = (Vec<Option<Line2Id>>, Vec<Option<Circle2Id>>, Vec<Option<usize>>);

/// Safely deletes entities/constraints from `Sketch2D` and remaps all dense indices cleanly,
/// returning `(line_map, circle_map, constraint_map)` so auxiliary metadata stays synchronized.
fn delete_entities(
    sk: &mut Sketch2D,
    del_pts: &[usize],
    del_lines: &[usize],
    del_circs: &[usize],
    del_arcs: &[usize],
    del_splines: &[usize],
    del_con: Option<usize>,
) -> DeleteRemap {
    let pt_del: HashSet<usize> = del_pts.iter().copied().filter(|&p| p > 0).collect();
    let mut line_del: HashSet<usize> = del_lines.iter().copied().collect();
    let mut circ_del: HashSet<usize> = del_circs.iter().copied().collect();
    let mut arc_del: HashSet<usize> = del_arcs.iter().copied().collect();
    let mut spline_del: HashSet<usize> = del_splines.iter().copied().collect();

    for (i, l) in sk.lines.iter().enumerate() {
        if pt_del.contains(&l.start.0) || pt_del.contains(&l.end.0) {
            line_del.insert(i);
        }
    }
    for (i, c) in sk.circles.iter().enumerate() {
        if pt_del.contains(&c.center.0) {
            circ_del.insert(i);
        }
    }
    for (i, a) in sk.arcs.iter().enumerate() {
        if pt_del.contains(&a.center.0) || pt_del.contains(&a.start.0) || pt_del.contains(&a.end.0) {
            arc_del.insert(i);
        }
    }
    for (i, sp) in sk.splines.iter().enumerate() {
        if sp.control_points.iter().any(|p| pt_del.contains(&p.0)) {
            spline_del.insert(i);
        }
    }

    // Build point remap (never delete origin #0)
    let mut pt_map: Vec<Option<Point2Id>> = vec![None; sk.points.len()];
    let mut new_pts: Vec<Point2> = Vec::new();
    for (i, &pt) in sk.points.iter().enumerate() {
        if !pt_del.contains(&i) {
            pt_map[i] = Some(Point2Id(new_pts.len()));
            new_pts.push(pt);
        }
    }

    let mut line_map: Vec<Option<Line2Id>> = vec![None; sk.lines.len()];
    let mut new_lines: Vec<Line2> = Vec::new();
    for (i, &l) in sk.lines.iter().enumerate() {
        if !line_del.contains(&i)
            && let (Some(s), Some(e)) = (pt_map[l.start.0], pt_map[l.end.0])
        {
            line_map[i] = Some(Line2Id(new_lines.len()));
            new_lines.push(Line2 {
                start: s,
                end: e,
                construction: l.construction,
            });
        }
    }

    let mut circ_map: Vec<Option<Circle2Id>> = vec![None; sk.circles.len()];
    let mut new_circs: Vec<Circle2> = Vec::new();
    for (i, &c) in sk.circles.iter().enumerate() {
        if !circ_del.contains(&i)
            && let Some(cen) = pt_map[c.center.0]
        {
            circ_map[i] = Some(Circle2Id(new_circs.len()));
            new_circs.push(Circle2 {
                center: cen,
                radius: c.radius,
                radius_fixed: c.radius_fixed,
                construction: c.construction,
            });
        }
    }

    let mut new_arcs: Vec<Arc2> = Vec::new();
    for (i, &a) in sk.arcs.iter().enumerate() {
        if !arc_del.contains(&i)
            && let (Some(c), Some(s), Some(e)) =
                (pt_map[a.center.0], pt_map[a.start.0], pt_map[a.end.0])
        {
            new_arcs.push(Arc2 {
                center: c,
                start: s,
                end: e,
                ccw: a.ccw,
            });
        }
    }

    let mut new_splines: Vec<Spline2> = Vec::new();
    for (i, sp) in sk.splines.iter().enumerate() {
        if !spline_del.contains(&i) {
            let mapped: Option<Vec<Point2Id>> = sp
                .control_points
                .iter()
                .map(|p| pt_map[p.0])
                .collect();
            if let Some(cps) = mapped
                && cps.len() >= 2
            {
                new_splines.push(Spline2 {
                    control_points: cps,
                    closed: sp.closed,
                    construction: sp.construction,
                });
            }
        }
    }

    let mut con_map: Vec<Option<usize>> = vec![None; sk.constraints.len()];
    let mut new_cons = Vec::new();
    for (ci, &c) in sk.constraints.iter().enumerate() {
        if del_con == Some(ci) {
            continue;
        }
        let mapped = match c {
            Constraint2D::FixPoint { pt, target } => {
                pt_map[pt.0].map(|p| Constraint2D::FixPoint { pt: p, target })
            }
            Constraint2D::Coincident { a, b } => match (pt_map[a.0], pt_map[b.0]) {
                (Some(a), Some(b)) => Some(Constraint2D::Coincident { a, b }),
                _ => None,
            },
            Constraint2D::Horizontal { line } => {
                line_map[line.0].map(|l| Constraint2D::Horizontal { line: l })
            }
            Constraint2D::Vertical { line } => {
                line_map[line.0].map(|l| Constraint2D::Vertical { line: l })
            }
            Constraint2D::Distance { a, b, dist } => match (pt_map[a.0], pt_map[b.0]) {
                (Some(a), Some(b)) => Some(Constraint2D::Distance { a, b, dist }),
                _ => None,
            },
            Constraint2D::HorizontalDistance { a, b, dx } => match (pt_map[a.0], pt_map[b.0]) {
                (Some(a), Some(b)) => Some(Constraint2D::HorizontalDistance { a, b, dx }),
                _ => None,
            },
            Constraint2D::VerticalDistance { a, b, dy } => match (pt_map[a.0], pt_map[b.0]) {
                (Some(a), Some(b)) => Some(Constraint2D::VerticalDistance { a, b, dy }),
                _ => None,
            },
            Constraint2D::Parallel { l1, l2 } => match (line_map[l1.0], line_map[l2.0]) {
                (Some(l1), Some(l2)) => Some(Constraint2D::Parallel { l1, l2 }),
                _ => None,
            },
            Constraint2D::Perpendicular { l1, l2 } => match (line_map[l1.0], line_map[l2.0]) {
                (Some(l1), Some(l2)) => Some(Constraint2D::Perpendicular { l1, l2 }),
                _ => None,
            },
            Constraint2D::Angle { l1, l2, radians } => match (line_map[l1.0], line_map[l2.0]) {
                (Some(l1), Some(l2)) => Some(Constraint2D::Angle { l1, l2, radians }),
                _ => None,
            },
            Constraint2D::EqualLength { l1, l2 } => match (line_map[l1.0], line_map[l2.0]) {
                (Some(l1), Some(l2)) => Some(Constraint2D::EqualLength { l1, l2 }),
                _ => None,
            },
            Constraint2D::Radius { circle, radius } => {
                circ_map[circle.0].map(|c| Constraint2D::Radius { circle: c, radius })
            }
            Constraint2D::TangentLineCircle { line, circle } => {
                match (line_map[line.0], circ_map[circle.0]) {
                    (Some(line), Some(circle)) => {
                        Some(Constraint2D::TangentLineCircle { line, circle })
                    }
                    _ => None,
                }
            }
            Constraint2D::PointOnCircle { pt, circle } => {
                match (pt_map[pt.0], circ_map[circle.0]) {
                    (Some(pt), Some(circle)) => Some(Constraint2D::PointOnCircle { pt, circle }),
                    _ => None,
                }
            }
            Constraint2D::Symmetric { a, b, axis } => {
                match (pt_map[a.0], pt_map[b.0], line_map[axis.0]) {
                    (Some(a), Some(b), Some(axis)) => {
                        Some(Constraint2D::Symmetric { a, b, axis })
                    }
                    _ => None,
                }
            }
        };
        if let Some(mc) = mapped {
            con_map[ci] = Some(new_cons.len());
            new_cons.push(mc);
        }
    }

    sk.points = new_pts;
    sk.lines = new_lines;
    sk.circles = new_circs;
    sk.arcs = new_arcs;
    sk.splines = new_splines;
    sk.constraints = new_cons;
    let _ = PI;
    (line_map, circ_map, con_map)
}

fn parse_points_2d(json: &str) -> Option<Vec<DVec2>> {
    let idx = json.find("\"points\":[")?;
    let rest = &json[idx + 10..];
    let end = rest.find("]]")?;
    let inner = &rest[..end + 1];
    let mut out = Vec::new();
    for pair in inner.split("],[") {
        let cleaned = pair.trim_matches(|c| c == '[' || c == ']' || c == ' ');
        if let Some((a, b)) = cleaned.split_once(',')
            && let (Ok(x), Ok(y)) = (a.trim().parse::<f64>(), b.trim().parse::<f64>())
        {
            out.push(DVec2::new(x, y));
        }
    }
    if out.len() >= 3 { Some(out) } else { None }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn gcs_live_solver_converges_for_all_templates() {
        let mut st = SketchModalState::default();
        for tpl in ["bracket", "t_slot", "l_angle"] {
            st.gcs_template = tpl.into();
            st.solve_gcs_live();
            assert!(st.gcs_ok, "GCS template {tpl} should converge: {}", st.gcs_status);
            assert!(
                !st.profiles.is_empty() && st.profiles[0].outer.len() >= 4,
                "GCS template {tpl} should emit closed profile"
            );
        }
    }

    #[test]
    fn interactive_sketch_tools_profiles_holes_fillet_offset_mirror_and_constraints() {
        let mut st = SketchModalState::default();
        // 1. Draw a 4x3 rectangle + interior bolt-hole circle -> detects 1 profile with 1 inner hole!
        st.commit_rectangle(DVec2::new(-2.0, -1.5), DVec2::new(2.0, 1.5), false);
        assert_eq!(st.profiles.len(), 1);
        assert_eq!(st.profiles[0].holes.len(), 0);
        assert!(st.solve_report.converged);

        st.commit_circle(DVec2::ZERO, Some(Point2Id(0)), 0.6);
        assert_eq!(st.profiles.len(), 1);
        assert_eq!(st.profiles[0].holes.len(), 1, "interior circle must be detected as hole!");

        // 2. Corner Fillet at rectangle vertex #1 inserts tangent Arc2 while keeping closed loop!
        assert!(st.apply_corner_fillet(1, 0.35));
        assert_eq!(st.sketch.arcs.len(), 1);
        assert_eq!(st.profiles.len(), 1, "filleted rectangle must remain a closed profile");
        assert_eq!(st.profiles[0].holes.len(), 1);

        // 3. Offset profile creates second enclosing closed loop
        assert!(st.apply_offset_profile(None));
        assert!(!st.profiles.is_empty());

        // 4. Undo restores previous state cleanly
        let lines_after = st.sketch.lines.len();
        st.undo();
        assert!(st.sketch.lines.len() < lines_after);

        // 5. Slot & 3-Point Arc & Polygon create valid closed loops
        st.clear_sketch();
        st.commit_slot(DVec2::new(-1.5, 0.0), DVec2::new(1.5, 0.0), 0.6);
        assert_eq!(st.sketch.arcs.len(), 2);
        assert_eq!(st.profiles.len(), 1, "stadium slot must detect as closed profile");

        st.clear_sketch();
        st.commit_polygon(DVec2::ZERO, DVec2::new(2.0, 0.0));
        assert_eq!(st.profiles.len(), 1);
        assert_eq!(st.profiles[0].outer.len(), 6);

        // 6. Ray-to-plane projection accuracy on XY and XZ planes
        st.set_plane_preset(SketchPlanePreset::WorldXY, None);
        let hit = st.ray_to_2d(DVec3::new(3.5, -2.25, 10.0), DVec3::new(0.0, 0.0, -1.0)).unwrap();
        assert!((hit - DVec2::new(3.5, -2.25)).length() < 1e-10);
    }

    #[test]
    fn sketch_smart_dimensions_two_step_placement_hv_aligned_angle_diameter_and_drafting_overlay() {
        let mut st = SketchModalState {
            open: true,
            ..SketchModalState::default()
        };
        st.set_tool(SketchTool::Dimension);

        let rect = Rect::from_min_size(Pos2::ZERO, Vec2::new(1280.0, 800.0));
        let mut cam = Camera::default();
        cam.look_at_plane(st.plane.origin, st.plane.z_axis, Some(12.0));
        let vp = cam.view_proj(rect.width() / rect.height());

        // 1. Auto-orientation detection between diagonal points (0,0) and (3,2)
        let pa = DVec2::new(0.0, 0.0);
        let pb = DVec2::new(3.0, 2.0);
        assert_eq!(infer_dim_orient(pa, pb, DVec2::new(1.5, 3.2)), DimOrient::Horizontal);
        assert_eq!(infer_dim_orient(pa, pb, DVec2::new(4.2, 1.0)), DimOrient::Vertical);
        assert_eq!(infer_dim_orient(pa, pb, DVec2::new(4.5, 3.5)), DimOrient::Aligned);

        // 2. Draw rectangle + circle + diagonal line for 2-step placement tests
        st.commit_rectangle(DVec2::new(0.0, 0.0), DVec2::new(4.0, 3.0), false);
        st.commit_circle(DVec2::new(2.0, 1.5), None, 0.75);
        let p_a = st.sketch.add_point(0.0, 0.0);
        let p_b = st.sketch.add_point(3.0, 2.0);
        let diag_lid = st.sketch.add_line(p_a, p_b).0;

        // 3. 2-Point Horizontal vs Vertical placement with custom dim_anchors
        st.pending_dim = Some(PendingDim::TwoPoints { a: p_a.0, b: p_b.0 });
        let ci_h = st
            .commit_pending_dimension(DVec2::new(1.5, 3.5), &vp, rect)
            .expect("commit horizontal distance");
        assert!(matches!(st.sketch.constraints[ci_h], Constraint2D::HorizontalDistance { .. }));
        assert_eq!(st.dim_anchors.get(&ci_h), Some(&DVec2::new(1.5, 3.5)));
        assert_eq!(st.editing_constraint, Some(ci_h));
        assert!(st.editing_dim_screen_pos.is_some());

        // 4. Two Parallel Lines spacing -> VerticalDistance between horizontal top & bottom edges
        st.pending_dim = Some(PendingDim::TwoLinesParallel { l1: 0, l2: 2 });
        let ci_par = st
            .commit_pending_dimension(DVec2::new(5.0, 1.5), &vp, rect)
            .expect("commit parallel line spacing");
        assert!(matches!(st.sketch.constraints[ci_par], Constraint2D::VerticalDistance { .. }));

        // 5. Two Non-Parallel Lines -> Angle constraint
        st.pending_dim = Some(PendingDim::TwoLinesAngle { l1: 0, l2: diag_lid });
        let ci_ang = st
            .commit_pending_dimension(DVec2::new(1.4, 0.5), &vp, rect)
            .expect("commit 2-line angle");
        assert!(matches!(st.sketch.constraints[ci_ang], Constraint2D::Angle { .. }));

        // 6. Circle Radius placement + Diameter shorthand (`Ø2.0` -> Radius 1.0!)
        st.pending_dim = Some(PendingDim::Circle(0));
        let ci_rad = st
            .commit_pending_dimension(DVec2::new(3.4, 2.4), &vp, rect)
            .expect("commit circle radius");
        assert!(matches!(st.sketch.constraints[ci_rad], Constraint2D::Radius { .. }));
        st.editing_dim_text = "Ø2.0".into();
        let formulas = FormulaSheetState::default();
        st.commit_dim_edit(&formulas);
        assert!(
            (st.sketch.circles[0].radius - 1.0).abs() < 1e-4,
            "Typing Ø2.0 in Radius editor must solve circle radius to 1.0, got {}",
            st.sketch.circles[0].radius
        );

        // 7. Repositioned anchor is hit-testable cleanly & drafting overlay renders in Dark + Light themes
        let moved_anchor = DVec2::new(-1.2, 4.2);
        st.dim_anchors.insert(ci_h, moved_anchor);
        let (sp_moved, _) = project_to_screen(st.to_world(moved_anchor), &vp, rect).unwrap();
        assert_eq!(st.hit_dimension_callout(sp_moved, &vp, rect), Some(ci_h));

        // Live preview rendering with pending dimension + placed drafting dimensions
        st.pending_dim = Some(PendingDim::Line(diag_lid));
        st.hover_snap = Some(SnapMatch {
            pos: DVec2::new(1.5, 3.4),
            point_id: None,
            badge: None,
            hv_guides: Vec::new(),
            auto_h: false,
            auto_v: false,
        });
        let ctx = egui::Context::default();
        for preset in [crate::theme::ThemePreset::DarkSlate, crate::theme::ThemePreset::DaylightStudio] {
            let theme = StudioTheme::for_preset(preset);
            let mut out = ctx.run_ui(
                egui::RawInput {
                    screen_rect: Some(rect),
                    ..Default::default()
                },
                |ui| {
                    st.paint_viewport_overlay(ui.painter(), &vp, rect, &theme);
                },
            );
            assert!(
                !out.shapes.is_empty(),
                "ISO sketch drafting dimensions & live preview ({preset:?}) must emit shapes"
            );
            out.textures_delta.clear();
        }
    }

    #[test]
    fn sketch_2d_marquee_window_and_crossing_selection_and_safe_partial_delete() {
        let mut st = SketchModalState {
            open: true,
            ..SketchModalState::default()
        };
        st.set_tool(SketchTool::Select);

        let rect = Rect::from_min_size(Pos2::ZERO, Vec2::new(1280.0, 800.0));
        let mut cam = Camera::default();
        cam.look_at_plane(st.plane.origin, st.plane.z_axis, Some(14.0));
        let vp = cam.view_proj(rect.width() / rect.height());
        let plane = st.plane;
        let proj = |p2: DVec2| {
            let w = plane.origin + plane.x_axis * p2.x + plane.y_axis * p2.y;
            project_to_screen(w, &vp, rect).unwrap().0
        };

        // Draw a 4x2 rectangle centered around X in [-2, 2], Y in [-1, 1] + a circle at (3.8, 0) R=0.6
        st.commit_rectangle(DVec2::new(-2.0, -1.0), DVec2::new(2.0, 1.0), false);
        st.commit_circle(DVec2::new(3.8, 0.0), None, 0.6);
        assert_eq!(st.sketch.lines.len(), 4);
        assert_eq!(st.sketch.circles.len(), 1);

        // 1. L -> R Window Select around ONLY the top horizontal line (Y = +1.0, X in [-2.2, 2.2]):
        //    Must select ONLY that top line (NOT vertical side lines, NOT shared corner points!)
        let tl = proj(DVec2::new(-2.3, 1.3));
        let br = proj(DVec2::new(2.3, 0.7));
        assert!(br.x > tl.x, "Window drag must go left-to-right");
        let hits_win = st.select_in_marquee(&vp, rect, tl, br, false);
        assert_eq!(hits_win, 1, "Window around top edge must match exactly 1 line, got status: {}", st.status_msg);
        assert_eq!(st.selection.lines.len(), 1);
        assert!(st.selection.circles.is_empty());
        assert!(
            st.selection.points.is_empty(),
            "Shared corner endpoints of unselected adjacent lines must NOT be auto-selected"
        );

        // 2. R -> L Crossing Select slicing vertically through BOTH horizontal edges (X in [-0.4, 0.4], Y in [-1.5, 1.5]):
        //    Must select BOTH top and bottom horizontal lines without either endpoint inside the box!
        let cr_start = proj(DVec2::new(0.4, 1.5));
        let cr_end = proj(DVec2::new(-0.4, -1.5));
        assert!(cr_end.x < cr_start.x, "Crossing drag must go right-to-left");
        let hits_cross = st.select_in_marquee(&vp, rect, cr_start, cr_end, false);
        assert_eq!(hits_cross, 2, "Crossing slice must match both horizontal lines");
        assert_eq!(st.selection.lines.len(), 2);

        // 3. Shift + Crossing Select touching only the left rim of the circle at (3.8, 0) adds the circle!
        let c_start = proj(DVec2::new(3.5, 0.9));
        let c_end = proj(DVec2::new(2.9, -0.9));
        assert!(c_end.x < c_start.x);
        let hits_add = st.select_in_marquee(&vp, rect, c_start, c_end, true);
        assert_eq!(hits_add, 1, "Crossing touching circle rim must select circle");
        assert_eq!(st.selection.lines.len(), 2, "Additive Shift marquee must keep previous lines");
        assert_eq!(st.selection.circles, vec![0]);

        // 4. L -> R Window Select strictly around ONLY the top-left corner vertex (-2, 1):
        //    No curves are enclosed, so the smart rule selects that vertex!
        let v_tl = proj(DVec2::new(-2.25, 1.25));
        let v_br = proj(DVec2::new(-1.75, 0.75));
        let hits_pt = st.select_in_marquee(&vp, rect, v_tl, v_br, false);
        assert_eq!(hits_pt, 1, "Window tightly around 1 corner vertex must select that point");
        assert_eq!(st.selection.points.len(), 1);
        assert!(st.selection.lines.is_empty());

        // 5. Deleting a single Window-selected top edge leaves the remaining 3 rectangle lines intact!
        st.select_in_marquee(&vp, rect, tl, br, false);
        assert_eq!(st.selection.lines.len(), 1);
        st.delete_selected();
        assert_eq!(
            st.sketch.lines.len(),
            3,
            "Deleting 1 window-selected edge must leave the other 3 rectangle edges intact"
        );

        // 6. Full Window Select over entire sketch selects all remaining curves & points cleanly
        let all_tl = proj(DVec2::new(-3.0, 2.0));
        let all_br = proj(DVec2::new(5.0, -2.0));
        st.select_in_marquee(&vp, rect, all_tl, all_br, false);
        assert_eq!(st.selection.lines.len(), 3);
        assert_eq!(st.selection.circles.len(), 1);
        assert!(st.selection.points.len() >= 4);

        // 7. Live Marquee overlay paints cleanly for both Window (L->R) and Crossing (R->L) modes
        let ctx = egui::Context::default();
        let theme = StudioTheme::for_preset(crate::theme::ThemePreset::DarkSlate);
        for drag in [(all_tl, all_br), (cr_start, cr_end)] {
            st.marquee_drag = Some(drag);
            let mut out = ctx.run_ui(
                egui::RawInput {
                    screen_rect: Some(rect),
                    ..Default::default()
                },
                |ui| {
                    st.paint_viewport_overlay(ui.painter(), &vp, rect, &theme);
                },
            );
            assert!(!out.shapes.is_empty(), "Marquee overlay must emit painted shapes");
            out.textures_delta.clear();
        }
    }

    #[test]
    fn milestone15_2d_sketcher_power_up_spline_chamfer_extend_split_xform_regions_constraints_and_import() {
        let mut st = SketchModalState {
            open: true,
            ..SketchModalState::default()
        };
        let rect = Rect::from_min_size(Pos2::ZERO, Vec2::new(1280.0, 800.0));
        let mut cam = Camera::default();
        cam.look_at_plane(st.plane.origin, st.plane.z_axis, Some(14.0));
        let vp = cam.view_proj(rect.width() / rect.height());
        let plane = st.plane;
        let proj = |p2: DVec2| {
            let w = plane.origin + plane.x_axis * p2.x + plane.y_axis * p2.y;
            project_to_screen(w, &vp, rect).unwrap().0
        };

        // 1. 2D Cubic B-Spline (closed smooth loop -> closed profile) + Marquee Selection + Copy/Paste + Move/Rotate/Flip
        st.set_tool(SketchTool::Spline);
        st.tool_pts = vec![
            DVec2::new(2.0, 0.0),
            DVec2::new(0.0, 1.8),
            DVec2::new(-2.0, 0.0),
            DVec2::new(0.0, -1.8),
        ];
        st.tool_pt_ids = vec![None; 4];
        let sid = st.commit_spline(true).expect("closed spline");
        assert_eq!(st.sketch.splines.len(), 1);
        assert_eq!(st.profiles.len(), 1, "Closed 2D spline must form a closed extrudable profile");

        // Copy + Paste + Move/Rotate/Scale
        st.selection.clear();
        st.selection.splines.push(sid);
        assert_eq!(st.copy_selected(), 1);
        assert_eq!(st.paste_clipboard(DVec2::new(5.0, 0.0)), 1);
        assert_eq!(st.sketch.splines.len(), 2);
        assert_eq!(st.profiles.len(), 2, "Pasted closed spline must form a 2nd independent closed profile");

        // Selective Profile Region Picking: pick only profile #1 -> active_profiles returns exactly 1!
        let r_idx = st.hit_profile_region(DVec2::new(5.0, 0.0)).expect("hit pasted spline region");
        st.selected_profiles.insert(r_idx);
        assert_eq!(st.active_profiles().len(), 1);
        st.selected_profiles.clear();
        assert_eq!(st.active_profiles().len(), 2);

        // Transform Selection (Move + Rotate 90 + Scale + Flip)
        let moved_pts = st.transform_selected_2d(0.5, -0.5, 90.0, 1.25, false);
        assert_eq!(moved_pts, 4);
        assert_eq!(st.flip_selected_2d(true), 4);

        // 2. Corner Chamfer on a rectangle -> replaces 1 corner with bevel segment while keeping closed loop
        st.clear_sketch();
        st.commit_rectangle(DVec2::new(-2.0, -1.5), DVec2::new(2.0, 1.5), false);
        assert_eq!(st.sketch.lines.len(), 4);
        assert!(st.apply_corner_chamfer(1, 0.4));
        assert_eq!(st.sketch.lines.len(), 5, "Chamfer adds 1 bevel segment to 4-line rectangle");
        assert_eq!(st.profiles.len(), 1, "Chamfered rectangle must remain a closed profile");

        // 3. Extend Tool: horizontal stub extends rightwards to hit vertical boundary wall
        st.clear_sketch();
        let w0 = st.sketch.add_point(3.0, -2.0);
        let w1 = st.sketch.add_point(3.0, 2.0);
        st.sketch.add_line(w0, w1);
        let s0 = st.sketch.add_point(0.0, 0.5);
        let s1 = st.sketch.add_point(1.2, 0.5);
        let stub = st.sketch.add_line(s0, s1);
        st.recompute();
        let click_near_end = DVec2::new(1.1, 0.5);
        assert!(st.apply_extend_at(click_near_end, proj(click_near_end), &vp, rect));
        let extended_end = st.sketch.points[st.sketch.lines[stub.0].end.0].pos;
        assert!(
            (extended_end - DVec2::new(3.0, 0.5)).length() < 1e-4,
            "Line must extend cleanly to vertical wall at (3.0, 0.5), got {extended_end:?}"
        );

        // 4. Split Tool: splits a line into 2 segments and splits a circle into 2 connected 180° arcs
        let split_pt = DVec2::new(1.5, 0.5);
        let lines_before = st.sketch.lines.len();
        assert!(st.apply_split_at(split_pt, proj(split_pt), &vp, rect));
        assert_eq!(st.sketch.lines.len(), lines_before + 1);

        st.commit_circle(DVec2::new(-2.5, 0.0), None, 0.8);
        let circ_rim = DVec2::new(-1.7, 0.0);
        assert!(st.apply_split_at(circ_rim, proj(circ_rim), &vp, rect));
        assert!(st.sketch.circles.is_empty() && st.sketch.arcs.len() == 2);
        assert_eq!(st.profiles.len(), 1, "Split circle (2 connected 180° arcs) must stay a closed profile");

        // 5. Clickable Constraint Glyph Hit-Test & Removal
        st.clear_sketch();
        st.commit_rectangle(DVec2::new(-2.0, -1.0), DVec2::new(2.0, 1.0), false);
        assert!(!st.sketch.constraints.is_empty());
        let (_, glyph_p2) = constraint_glyph(&st.sketch, &st.sketch.constraints[0]).expect("H glyph");
        let glyph_screen = proj(glyph_p2) + Vec2::new(0.0, -12.0);
        let hit_ci = st.hit_constraint_glyph(glyph_screen, &vp, rect).expect("hit constraint glyph");
        st.selection.clear();
        st.selection.constraint = Some(hit_ci);
        let cons_before = st.sketch.constraints.len();
        st.delete_selected();
        assert_eq!(st.sketch.constraints.len(), cons_before - 1);

        // 6. DXF & SVG Import directly into SketchModalState + Headless HUD & Overlay Render Pass
        st.clear_sketch();
        let svg_doc = r#"<svg viewBox="0 0 100 100"><rect x="0" y="0" width="100" height="100"/><circle cx="50" cy="50" r="20"/></svg>"#;
        let imp_msg = st.import_svg_text(svg_doc).expect("SVG import into sketch");
        assert!(imp_msg.contains("1 profile"), "imp_msg={imp_msg}");
        assert_eq!(st.profiles.len(), 1);
        assert_eq!(st.profiles[0].holes.len(), 1);

        let ctx = egui::Context::default();
        let theme = StudioTheme::for_preset(crate::theme::ThemePreset::DarkSlate);
        let formulas = FormulaSheetState::default();
        st.selection.lines.push(0);
        let mut out = ctx.run_ui(
            egui::RawInput {
                screen_rect: Some(rect),
                ..Default::default()
            },
            |ui| {
                st.paint_viewport_overlay(ui.painter(), &vp, rect, &theme);
                let _ = show_sketch_hud(ui.ctx(), &mut st, None, &theme, LengthUnit::Mm, &formulas);
            },
        );
        assert!(!out.shapes.is_empty(), "Milestone 15 Sketch HUD + Overlay must emit shapes");
        out.textures_delta.clear();
    }
}
