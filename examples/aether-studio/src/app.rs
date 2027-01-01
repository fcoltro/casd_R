use std::collections::HashSet;
use std::panic::{AssertUnwindSafe, catch_unwind};
use std::sync::Arc;
use std::time::{Duration, Instant};

use eframe::egui::{self, Pos2, Rect, Sense, Vec2};
use kernel_geom::{Axis3, ParametricCurve};
use kernel_math::DVec3;

use crate::camera::{
    Camera, GizmoHandle, GizmoKind, GizmoMode, MAT4_IDENTITY, Mat4, mat4_rotate_pivot,
    mat4_scale_pivot, mat4_translate, pick_curve_body, pick_cv, pick_edge, pick_gizmo,
    pick_surface, project_to_screen,
};
use crate::document::{BodyKind, StudioDoc};
use crate::measure::{
    MeasurePoint, MeasureToolState, SnapSettings, paint_live_viewport_hud,
    select_bodies_in_marquee, select_cvs_in_marquee, select_edges_in_marquee,
    select_faces_in_marquee, snap_3d_object_point, snap_measure_point,
};
use crate::project_io::NamedCameraView;
use crate::ribbon::RibbonTab;
use crate::sketch_ui::{SketchModalState, SketchSubmitAction, show_sketch_hud};
use crate::theme::{
    StudioTheme, ThemeMode, ThemePreset, apply_studio_preset, install_studio_fonts,
};
use crate::viewport::{
    BodyDrawCmd, BodyUpload, DynamicLineBatch, DynamicPointBatch, ViewportFrame, build_doc_uploads,
    init_viewport_renderer, viewport_paint_callback,
};
use crate::widgets::{NavWidgetMode, show_viewport_scale_bar};
use crate::workbenches::{ActiveWorkbench, EngineeringState};
use crate::workspace::{DocumentTab, StudioPrefs};

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum SelectMode {
    Cv,
    Edge,
    Face,
    Body,
    All,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum OutlinerTab {
    Scene,
    Features,
    Assets,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum TimelineMode {
    Features,
    Undo,
    Bodies,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum RepFilter {
    All,
    Solid,
    Curve,
    Nurbs,
    Subd,
    Polygon,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum TopPopover {
    Shade,
    File,
    Snap,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum CreateTool {
    CurveSpline,
    CurveCircle,
    CurveSlot,
    CurveLine,
    Box,
    Cylinder,
    Sphere,
    Loft,
    Sweep,
    Square,
    Xnurbs,
    G2Fillet,
    Revolve,
    ClassA,
    Subd,
    Sdf,
    Mirror,
    Array,
    PlaneCut,
    Thicken,
    HoleWizard,
    SurfaceFillet,
    FreeformBlend,
    TubeOffset,
    CornerBlend,
    FillSurface,
    Evaluate,
}

impl CreateTool {
    /// Whether the tool works on selected bodies, so that selecting one must not close it.
    pub fn picks_bodies(self) -> bool {
        matches!(
            self,
            Self::SurfaceFillet
                | Self::FreeformBlend
                | Self::TubeOffset
                | Self::CornerBlend
                | Self::FillSurface
                | Self::Evaluate
        )
    }
}

#[derive(Debug, Clone)]
pub struct ConstructionPlane {
    pub origin: DVec3,
    pub u: DVec3,
    pub v: DVec3,
    pub n: DVec3,
    pub label: String,
}

#[derive(Debug, Clone)]
pub struct PickedCv {
    pub body_id: u64,
    pub cv_index: usize,
    pub pt: DVec3,
    pub extra_cvs: Vec<(usize, DVec3)>,
}

impl PickedCv {
    pub fn single(body_id: u64, cv_index: usize, pt: DVec3) -> Self {
        Self {
            body_id,
            cv_index,
            pt,
            extra_cvs: Vec::new(),
        }
    }

    pub fn from_list(body_id: u64, list: Vec<(usize, DVec3)>) -> Option<Self> {
        let mut iter = list.into_iter();
        let (first_idx, first_pt) = iter.next()?;
        let mut extra = Vec::new();
        for (i, p) in iter {
            if i != first_idx && !extra.iter().any(|(ei, _)| *ei == i) {
                extra.push((i, p));
            }
        }
        Some(Self {
            body_id,
            cv_index: first_idx,
            pt: first_pt,
            extra_cvs: extra,
        })
    }

    pub fn all_indices(&self) -> Vec<usize> {
        let mut out = Vec::with_capacity(1 + self.extra_cvs.len());
        out.push(self.cv_index);
        for &(i, _) in &self.extra_cvs {
            if !out.contains(&i) {
                out.push(i);
            }
        }
        out
    }

    pub fn all_points(&self) -> Vec<DVec3> {
        let mut out = Vec::with_capacity(1 + self.extra_cvs.len());
        out.push(self.pt);
        for &(_, p) in &self.extra_cvs {
            out.push(p);
        }
        out
    }

    pub fn len(&self) -> usize {
        1 + self.extra_cvs.len()
    }
}

#[derive(Debug, Clone)]
pub struct PickedFace {
    pub body_id: u64,
    pub face_index: usize,
    pub extra_faces: Vec<usize>,
}

impl PickedFace {
    pub fn single(body_id: u64, face_index: usize) -> Self {
        Self {
            body_id,
            face_index,
            extra_faces: Vec::new(),
        }
    }

    pub fn from_indices(body_id: u64, mut indices: Vec<usize>) -> Option<Self> {
        indices.sort_unstable();
        indices.dedup();
        let first = indices.first().copied()?;
        let extra_faces = indices.into_iter().skip(1).collect();
        Some(Self {
            body_id,
            face_index: first,
            extra_faces,
        })
    }

    pub fn all_indices(&self) -> Vec<usize> {
        let mut out = Vec::with_capacity(1 + self.extra_faces.len());
        out.push(self.face_index);
        for &fi in &self.extra_faces {
            if !out.contains(&fi) {
                out.push(fi);
            }
        }
        out
    }

    pub fn len(&self) -> usize {
        1 + self.extra_faces.len()
    }
}

#[derive(Debug, Clone)]
pub struct PickedEdges {
    pub body_id: u64,
    pub edge_indices: Vec<usize>,
}

#[derive(Debug, Clone)]
pub struct FailFlash {
    pub body_id: u64,
    pub edges: Vec<usize>,
    pub face: Option<usize>,
    pub until: Instant,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum ModalAxis {
    Free,
    X,
    Y,
    Z,
    Xy,
    Xz,
    Yz,
    Xyz,
}

impl ModalAxis {
    pub fn label(self) -> &'static str {
        match self {
            Self::Free => "FREE",
            Self::X => "X",
            Self::Y => "Y",
            Self::Z => "Z",
            Self::Xy => "XY",
            Self::Xz => "XZ",
            Self::Yz => "YZ",
            Self::Xyz => "XYZ",
        }
    }
}

#[derive(Debug, Clone)]
pub enum ModalKind {
    Move { ids: Vec<u64>, pivot: DVec3, axis: ModalAxis, vec: DVec3, value: f64 },
    MoveCv { body_id: u64, cv_index: usize, extra_indices: Vec<usize>, pivot: DVec3, axis: ModalAxis, vec: DVec3, value: f64 },
    Rotate { ids: Vec<u64>, pivot: DVec3, axis: ModalAxis, deg: f64 },
    Scale { ids: Vec<u64>, pivot: DVec3, axis: ModalAxis, factor: f64 },
    Bevel { body_id: u64, edges: Vec<usize>, value: f64, end_value: Option<f64>, segments: usize },
    PushPull { body_id: u64, face_index: usize, normal: DVec3, value: f64 },
    Shell { body_id: u64, face_indices: Vec<usize>, thickness: f64 },
    Draft { body_id: u64, face_index: usize, pull_axis: ModalAxis, angle_deg: f64 },
    ExtrudeCurve { body_id: u64, depth: f64, draft_deg: f64 },
    Pipe { body_id: u64, radius: f64 },
    OffsetCurve { body_id: u64, distance: f64 },
}

#[derive(Debug, Clone)]
pub struct ModalOp {
    pub kind: ModalKind,
    pub start_pos: Pos2,
    pub focus_num: bool,
}

#[derive(Debug, Clone)]
pub struct GizmoDrag {
    pub handle: GizmoHandle,
    pub start_pos: Pos2,
    pub screen_axis: Vec2,
    pub start_angle_rad: f64,
    pub start_value: f64,
    pub value: f64,
    pub delta_vec: DVec3,
    pub snap_hit: Option<MeasurePoint>,
}

/// Persistent parameter values for creation & operation tool forms in the Inspector.
#[derive(Debug, Clone)]
pub struct ToolParams {
    pub box_w: f64,
    pub box_d: f64,
    pub box_h: f64,
    pub pos_x: f64,
    pub pos_y: f64,
    pub pos_z: f64,
    pub cyl_r: f64,
    pub cyl_h: f64,
    pub sph_r: f64,
    pub curve_len: f64,
    pub curve_amp: f64,
    pub curve_r: f64,
    pub curve_w: f64,
    pub curve_subkind: String,
    pub curve_turns: f64,
    pub xnurbs_sides: usize,
    pub xnurbs_cont: String,
    pub xnurbs_bubble: f64,
    pub xnurbs_tension: f64,
    pub g2_mode: String,
    pub g2_r0: f64,
    pub g2_r1: f64,
    pub rev_base_r: f64,
    pub rev_neck_r: f64,
    pub rev_h: f64,
    pub rev_sweep: f64,
    pub ca_crown_a: f64,
    pub ca_crown_b: f64,
    pub ca_cont: String,
    pub subd_topo: String,
    pub subd_valence: usize,
    pub subd_levels: usize,
    pub sdf_mode: String,
    pub sdf_k: f64,
    pub sdf_res: usize,
    pub mirror_plane: String,
    pub mirror_union: bool,
    pub array_radial: bool,
    pub array_count: usize,
    pub array_step: f64,
    pub plane_cut_axis: String,
    pub plane_cut_keep: String,
    pub thicken_val: f64,
    pub keep_tool_bool: bool,
    pub quick_fillet_r: f64,
    pub quick_fillet_segs: usize,
    pub quick_pp_dist: f64,
    pub quick_shell_t: f64,
    pub curve_array_count: usize,
    pub ms_bubble: f64,
    pub ms_fullness: f64,
    pub hole_type: String,
    pub hole_diameter: f64,
    pub hole_depth: f64,
    pub hole_through_all: bool,
    pub hole_cbore_d: f64,
    pub hole_cbore_depth: f64,
    pub hole_csink_d: f64,
    pub hole_csink_angle: f64,
    pub hole_offset_u: f64,
    pub hole_offset_v: f64,
    pub surf: crate::surface_panels::SurfaceToolParams,
}

impl Default for ToolParams {
    fn default() -> Self {
        Self {
            box_w: 3.0,
            box_d: 3.0,
            box_h: 2.0,
            pos_x: 0.0,
            pos_y: 0.0,
            pos_z: 0.0,
            cyl_r: 0.9,
            cyl_h: 3.2,
            sph_r: 1.8,
            curve_len: 4.6,
            curve_amp: 0.9,
            curve_r: 1.8,
            curve_w: 1.4,
            curve_subkind: "rect".into(),
            curve_turns: 2.0,
            xnurbs_sides: 5,
            xnurbs_cont: "G2".into(),
            xnurbs_bubble: 0.60,
            xnurbs_tension: 0.55,
            g2_mode: "g2".into(),
            g2_r0: 0.60,
            g2_r1: 1.05,
            rev_base_r: 1.8,
            rev_neck_r: 0.9,
            rev_h: 3.8,
            rev_sweep: 300.0,
            ca_crown_a: 0.4,
            ca_crown_b: -0.8,
            ca_cont: "G3".into(),
            subd_topo: "bipyramid".into(),
            subd_valence: 5,
            subd_levels: 1,
            sdf_mode: "sharp".into(),
            sdf_k: 0.0,
            sdf_res: 32,
            mirror_plane: "yz".into(),
            mirror_union: false,
            array_radial: true,
            array_count: 6,
            array_step: 3.8,
            plane_cut_axis: "x".into(),
            plane_cut_keep: "both".into(),
            thicken_val: 0.25,
            keep_tool_bool: false,
            quick_fillet_r: 0.20,
            quick_fillet_segs: 14,
            quick_pp_dist: 0.60,
            quick_shell_t: 0.30,
            curve_array_count: 5,
            ms_bubble: 0.50,
            ms_fullness: 0.50,
            hole_type: "simple".into(),
            hole_diameter: 0.60,
            hole_depth: 1.40,
            hole_through_all: false,
            hole_cbore_d: 1.05,
            hole_cbore_depth: 0.35,
            hole_csink_d: 1.10,
            hole_csink_angle: 90.0,
            hole_offset_u: 0.0,
            hole_offset_v: 0.0,
            surf: Default::default(),
        }
    }
}

/// Complete native `wgpu` + `egui` Aether Studio CAD application.
#[derive(Debug)]
pub struct StudioApp {
    pub doc: StudioDoc,
    pub doc_rev: u64,
    pub surface_preview: crate::surface_preview::SurfacePreview,
    pub cached_uploads: Option<Arc<Vec<BodyUpload>>>,
    pub cam: Camera,
    pub last_vp: Mat4,
    pub last_viewport_rect: Rect,
    pub last_pointer: Pos2,
    pub start_time: Instant,
    pub last_frame_time: Instant,
    pub live_section_area: f64,

    // Selection & Modes
    pub select_mode: SelectMode,
    pub selected_ids: Vec<u64>,
    pub picked_cv: Option<PickedCv>,
    pub picked_face: Option<PickedFace>,
    pub picked_edges: Option<PickedEdges>,
    pub tangent_prop: bool,

    // UI State
    pub theme_mode: ThemeMode,
    pub theme_preset: ThemePreset,
    pub theme_dirty: bool,
    pub nav_mode: NavWidgetMode,
    pub ribbon_tab: RibbonTab,
    pub open_ribbon_group: Option<&'static str>,
    pub ribbon_dropdown_x: f32,
    pub inspector_pinned: bool,
    pub timeline_mode: TimelineMode,
    pub editing_feature_id: Option<u64>,
    pub preset_name: String,

    // Multi-Document Tabs & Persistent User Preferences
    pub bg_tabs: Vec<DocumentTab>,
    pub tab_order: Vec<u64>,
    pub active_tab_id: u64,
    pub active_tab_title: String,
    pub active_file_path: Option<String>,
    pub next_tab_id: u64,
    pub pending_close_tab: Option<u64>,
    pub prefs: StudioPrefs,
    pub persist_enabled: bool,

    // Live 3D Hover Pre-Selection, Context Menu, Inline Rename, Caliper & Marquee Select
    pub hover_body_id: Option<u64>,
    pub hover_face: Option<(u64, usize)>,
    pub hover_edge: Option<(u64, usize)>,
    pub context_menu_pos: Option<Pos2>,
    pub renaming_body_id: Option<u64>,
    pub rename_buf: String,
    pub measure: MeasureToolState,
    pub box_select_mode: bool,
    pub marquee_drag: Option<(Pos2, Pos2)>,
    pub named_views: Vec<NamedCameraView>,
    pub ol_tab: OutlinerTab,
    pub rep_filter: RepFilter,
    pub search_query: String,
    pub collapsed_groups: HashSet<String>,
    pub ol_collapsed: bool,
    pub insp_collapsed: bool,
    pub ol_height: Option<f32>,
    pub ol_width: Option<f32>,
    pub insp_height: Option<f32>,
    pub insp_width: Option<f32>,
    pub browser_doc_nodes_open: bool,
    pub open_popover: Option<TopPopover>,
    pub popover_opened_this_frame: bool,
    pub context_menu_opened_this_frame: bool,
    pub create_tool: Option<CreateTool>,
    pub params: ToolParams,

    // Viewport Rendering Settings
    pub shader_mode: i32,
    pub mat_tint: [f32; 3],
    pub show_edges: bool,
    pub show_tangent_edges: bool,
    pub show_wire: bool,
    pub show_cage: bool,
    pub show_combs: bool,
    pub section_axis: i32, // 0=Off, 1=X, 2=Y, 3=Z
    pub section_pos: f32,
    pub section_sign: f32,
    pub cplane: Option<ConstructionPlane>,

    // Interactive Tools
    pub modal: Option<ModalOp>,
    pub gizmo_mode: GizmoMode,
    pub gizmo_drag: Option<GizmoDrag>,
    pub hovered_gizmo_axis: Option<&'static str>,
    pub snap: SnapSettings,
    pub active_snap_pt: Option<MeasurePoint>,
    pub place_on_canvas: bool,
    pub fail_flash: Option<FailFlash>,
    pub toast: String,
    pub toast_err: bool,
    pub toast_until: Option<Instant>,

    // Overlays
    pub palette_open: bool,
    pub palette_query: String,
    pub palette_sel: usize,
    pub pie_open: bool,
    pub pie_center: Pos2,
    pub sketch: SketchModalState,
    pub eng: EngineeringState,
}

impl StudioApp {
    pub fn new(cc: &eframe::CreationContext<'_>) -> Self {
        let prefs = StudioPrefs::load_default();
        install_studio_fonts(&cc.egui_ctx);
        apply_studio_preset(&cc.egui_ctx, prefs.theme_preset);
        if let Some(rs) = &cc.wgpu_render_state {
            init_viewport_renderer(rs);
        }
        let mut app = Self::new_headless();
        app.theme_preset = prefs.theme_preset;
        app.theme_mode = prefs.theme_preset.polarity();
        app.nav_mode = prefs.nav_mode;
        app.eng.unit = prefs.unit;
        app.prefs = prefs;
        app.persist_enabled = true;
        app
    }

    pub fn new_headless() -> Self {
        let doc = StudioDoc::new();
        let mut cam = Camera::default();
        cam.frame_scene(&doc, &[]);
        let uploads = build_doc_uploads(&doc);
        let msg = doc.last_message.clone();
        Self {
            doc,
            doc_rev: 1,
            cached_uploads: Some(uploads),
            cam,
            last_vp: MAT4_IDENTITY,
            last_viewport_rect: Rect::from_min_size(Pos2::ZERO, Vec2::new(1280.0, 800.0)),
            last_pointer: Pos2::new(640.0, 400.0),
            start_time: Instant::now(),
            last_frame_time: Instant::now(),
            live_section_area: 0.0,
            select_mode: SelectMode::Body,
            selected_ids: Vec::new(),
            picked_cv: None,
            picked_face: None,
            picked_edges: None,
            tangent_prop: true,
            theme_mode: ThemeMode::Dark,
            theme_preset: ThemePreset::DarkSlate,
            theme_dirty: false,
            nav_mode: NavWidgetMode::Cube,
            ribbon_tab: RibbonTab::Model,
            open_ribbon_group: None,
            ribbon_dropdown_x: 12.0,
            inspector_pinned: false,
            timeline_mode: TimelineMode::Features,
            editing_feature_id: None,
            preset_name: "starter".into(),
            bg_tabs: Vec::new(),
            tab_order: vec![1],
            active_tab_id: 1,
            active_tab_title: "Starter Mechanical".into(),
            active_file_path: None,
            next_tab_id: 2,
            pending_close_tab: None,
            prefs: StudioPrefs::default(),
            persist_enabled: false,
            hover_body_id: None,
            hover_face: None,
            hover_edge: None,
            context_menu_pos: None,
            renaming_body_id: None,
            rename_buf: String::new(),
            measure: MeasureToolState::default(),
            box_select_mode: false,
            marquee_drag: None,
            named_views: Vec::new(),
            ol_tab: OutlinerTab::Scene,
            rep_filter: RepFilter::All,
            search_query: String::new(),
            collapsed_groups: HashSet::new(),
            ol_collapsed: false,
            insp_collapsed: false,
            ol_height: None,
            ol_width: None,
            insp_height: None,
            insp_width: None,
            browser_doc_nodes_open: false,
            open_popover: None,
            popover_opened_this_frame: false,
            context_menu_opened_this_frame: false,
            create_tool: None,
            params: ToolParams::default(),
            shader_mode: 0,
            mat_tint: [1.0, 1.0, 1.0],
            show_edges: true,
            show_tangent_edges: true,
            show_wire: false,
            show_cage: true,
            show_combs: false,
            section_axis: 0,
            section_pos: 0.0,
            section_sign: 1.0,
            cplane: None,
            modal: None,
            gizmo_mode: GizmoMode::Universal,
            gizmo_drag: None,
            hovered_gizmo_axis: None,
            snap: SnapSettings::default(),
            active_snap_pt: None,
            place_on_canvas: false,
            fail_flash: None,
            toast: msg,
            toast_err: false,
            toast_until: Some(Instant::now() + Duration::from_secs(4)),
            palette_open: false,
            palette_query: String::new(),
            palette_sel: 0,
            pie_open: false,
            pie_center: Pos2::new(640.0, 400.0),
            sketch: SketchModalState::default(),
            eng: EngineeringState::default(),
            surface_preview: Default::default(),
        }
    }

    /// Refreshes GPU uploads and reconciles selection after a direct `StudioDoc` mutation.
    pub fn sync_doc_changed(&mut self) {
        self.doc_rev = self.doc_rev.wrapping_add(1).max(1);
        self.cached_uploads = Some(build_doc_uploads(&self.doc));
        self.reconcile_selection();
    }

    /// Deterministically replays the active document's Parametric Feature Tree against the
    /// current `fx` Formula Sheet, refreshes GPU meshes, and updates status toast.
    pub fn rebuild_parametric_features(&mut self) -> (usize, usize) {
        let (ok, err) = self.doc.rebuild_features(&self.eng.formulas);
        self.sync_doc_changed();
        self.set_toast(self.doc.last_message.clone(), err > 0);
        (ok, err)
    }

    /// Activates a named Design Configuration from the Part Family Table, applying its `fx`
    /// formula overrides & feature suppression matrix, rebuilding via Persistent Topological
    /// Naming (`ProvenanceDag`), and refreshing the 3D scene.
    pub fn activate_configuration(&mut self, cfg_id: u64) {
        match self
            .eng
            .configs
            .apply_to_workspace(cfg_id, &mut self.doc, &mut self.eng.formulas)
        {
            Ok((_, err)) => {
                self.sync_doc_changed();
                self.set_toast(self.eng.configs.last_status.clone(), err > 0);
            }
            Err(e) => self.set_toast(e, true),
        }
    }

    /// Evaluates every configuration in the Part Family Table so mass, volume, and build health
    /// can be compared side-by-side, restoring the active variant afterward.
    pub fn evaluate_all_configurations(&mut self) {
        match self
            .eng
            .configs
            .evaluate_all(&mut self.doc, &mut self.eng.formulas)
        {
            Ok(msg) => {
                self.sync_doc_changed();
                self.set_toast(msg, false);
            }
            Err(e) => self.set_toast(e, true),
        }
    }

    /// Exports the Design Configurations / Part Family Table to a spreadsheet CSV file.
    pub fn export_design_table_csv_dialog(&mut self) {
        let csv = self
            .eng
            .configs
            .export_csv(&self.eng.formulas, &self.doc.features);
        if let Some(path) = rfd::FileDialog::new()
            .set_file_name("aether_design_table.csv")
            .add_filter("Design Table CSV (.csv)", &["csv"])
            .save_file()
        {
            match std::fs::write(&path, csv) {
                Ok(()) => self.set_toast(format!("Exported Design Table CSV to {}", path.display()), false),
                Err(e) => self.set_toast(format!("Failed exporting Design Table CSV: {e}"), true),
            }
        }
    }

    /// Imports Part Family configurations from a spreadsheet CSV file and refreshes the active variant.
    pub fn import_design_table_csv_dialog(&mut self) {
        if let Some(path) = rfd::FileDialog::new()
            .add_filter("Design Table CSV (.csv)", &["csv"])
            .pick_file()
        {
            match std::fs::read_to_string(&path) {
                Ok(text) => match self.eng.configs.import_csv(&text) {
                    Ok(n) => {
                        self.set_toast(
                            format!("Imported {n} configuration(s) from {}", path.display()),
                            false,
                        );
                    }
                    Err(e) => self.set_toast(e, true),
                },
                Err(e) => self.set_toast(format!("Failed reading CSV: {e}"), true),
            }
        }
    }

    /// Batch exports every variant in the Design Table as STEP AP242 or Binary STL into a chosen folder.
    pub fn batch_export_configs_dialog(&mut self, fmt: crate::configs::BatchExportFormat) {
        if let Some(dir) = rfd::FileDialog::new()
            .set_title(format!("Select Folder for Batch {} Export", fmt.label()))
            .pick_folder()
        {
            match self.eng.configs.batch_export_to_dir(
                &dir,
                fmt,
                &mut self.doc,
                &mut self.eng.formulas,
            ) {
                Ok((n, _)) => {
                    self.sync_doc_changed();
                    self.set_toast(
                        format!("Batch exported {n} {} file(s) to {}", fmt.label(), dir.display()),
                        n == 0,
                    );
                }
                Err(e) => self.set_toast(e, true),
            }
        }
    }

    /// Opens the Right Context Inspector in Edit Feature mode for the specified feature ID.
    pub fn open_feature_editor(&mut self, feat_id: u64) {
        self.cancel_modal(true);
        self.create_tool = None;
        self.measure.active = false;
        self.editing_feature_id = Some(feat_id);
        self.insp_collapsed = false;
    }

    /// Switches the active CAD/CAE/CAM desktop workbench and syncs the contextual Ribbon tab.
    pub fn set_workbench(&mut self, wb: ActiveWorkbench) {
        self.eng.workbench = wb;
        self.open_popover = None;
        self.open_ribbon_group = None;
        if wb != ActiveWorkbench::Modeling {
            self.ribbon_tab = RibbonTab::from_workbench(wb);
            self.create_tool = None;
            self.modal = None;
            self.insp_collapsed = false;
        } else if !matches!(self.ribbon_tab, RibbonTab::Model | RibbonTab::Surface) {
            self.ribbon_tab = RibbonTab::Model;
        }
        self.set_toast(format!("Workbench: {}", wb.title()), false);
    }

    /// Selects a contextual Ribbon tab and synchronizes the active CAD/CAE/CAM workbench.
    pub fn select_ribbon_tab(&mut self, tab: RibbonTab) {
        self.ribbon_tab = tab;
        let wb = tab.to_workbench();
        if self.eng.workbench != wb {
            self.eng.workbench = wb;
            self.open_popover = None;
            if wb != ActiveWorkbench::Modeling {
                self.create_tool = None;
                self.modal = None;
                self.insp_collapsed = false;
            }
        }
    }

    /// Returns whether the Right Context Inspector should currently be displayed (auto-hides
    /// when idle in Modeling so the 3D canvas stays unobstructed, unless explicitly pinned).
    pub fn inspector_visible(&self) -> bool {
        if self.modal.is_some() || self.inspector_pinned {
            return true;
        }
        if self.insp_collapsed {
            return false;
        }
        self.create_tool.is_some()
            || self.editing_feature_id.is_some()
            || self.measure.active
            || !self.measure.pinned.is_empty()
            || !self.selected_ids.is_empty()
            || self.picked_face.is_some()
            || self.picked_edges.is_some()
            || self.picked_cv.is_some()
            || !self.eng.class_a.seam_reports.is_empty()
            || self.eng.workbench != ActiveWorkbench::Modeling
    }

    /// Saves the current 3D camera viewpoint as a named bookmark in the left Browser.
    pub fn save_named_view(&mut self) {
        let idx = self.named_views.len() + 1;
        let label = format!("View {idx}");
        self.named_views.push(NamedCameraView::from_camera(&label, &self.cam));
        self.set_toast(format!("Saved camera bookmark '{label}'"), false);
    }

    pub fn theme(&self) -> StudioTheme {
        if self.theme_preset.polarity() == self.theme_mode {
            StudioTheme::for_preset(self.theme_preset)
        } else {
            StudioTheme::for_mode(self.theme_mode)
        }
    }

    pub fn set_theme_preset(&mut self, preset: ThemePreset) {
        self.theme_preset = preset;
        self.theme_mode = preset.polarity();
        self.theme_dirty = true;
        self.persist_prefs();
        self.set_toast(format!("Theme: {}", preset.label()), false);
    }

    /// Starts inline renaming for `body_id` inside the left Browser tree (`F2` or double-click).
    pub fn start_rename_body(&mut self, body_id: u64) {
        if let Some(b) = self.doc.bodies.iter().find(|x| x.id == body_id) {
            self.renaming_body_id = Some(body_id);
            self.rename_buf = b.name.clone();
            self.ol_collapsed = false;
            self.ol_tab = OutlinerTab::Scene;
        }
    }

    /// Commits any in-progress inline body rename via undoable `StudioDoc` command.
    pub fn commit_rename_body(&mut self) {
        let Some(bid) = self.renaming_body_id.take() else {
            return;
        };
        let cleaned = self
            .rename_buf
            .trim()
            .replace(['"', '\\', '\n', '\r'], "");
        if !cleaned.is_empty() {
            self.exec_cmd(&format!(r#"{{"op":"rename","id":{bid},"name":"{cleaned}"}}"#), false);
        }
    }

    pub fn toggle_theme_mode(&mut self) {
        let next = match self.theme_mode {
            ThemeMode::Dark => ThemePreset::DaylightStudio,
            ThemeMode::Light => ThemePreset::DarkSlate,
        };
        self.set_theme_preset(next);
    }

    pub fn clear_selection(&mut self) {
        self.selected_ids.clear();
        self.picked_cv = None;
        self.picked_face = None;
        self.picked_edges = None;
    }

    /// Selects every visible, unlocked body in the active document (`Ctrl+A`).
    pub fn select_all_bodies(&mut self) {
        self.cancel_modal(true);
        self.create_tool = None;
        self.picked_cv = None;
        self.picked_face = None;
        self.picked_edges = None;
        self.selected_ids = self
            .doc
            .bodies
            .iter()
            .filter(|b| b.visible && !b.locked)
            .map(|b| b.id)
            .collect();
        if self.selected_ids.is_empty() {
            self.set_toast("No selectable bodies in scene", false);
        } else {
            self.set_toast(format!("Selected all {} body(s) (Ctrl+A)", self.selected_ids.len()), false);
        }
    }

    pub fn set_toast(&mut self, msg: impl Into<String>, err: bool) {
        self.toast = msg.into();
        self.toast_err = err;
        let ttl = if err { 8 } else { 4 };
        self.toast_until = if self.toast.is_empty() {
            None
        } else {
            Some(Instant::now() + Duration::from_secs(ttl))
        };
    }

    /// Clears expired floating status toasts so the 3D canvas stays unobstructed.
    pub fn clear_expired_toast(&mut self) {
        if let Some(until) = self.toast_until
            && Instant::now() >= until
        {
            self.toast.clear();
            self.toast_err = false;
            self.toast_until = None;
        }
    }

    /// Returns smooth opacity `[0.0..=1.0]` for the active floating status toast (fades in final 0.6s).
    pub fn toast_opacity(&self) -> f32 {
        let Some(until) = self.toast_until else {
            return if self.toast.is_empty() { 0.0 } else { 1.0 };
        };
        let now = Instant::now();
        if now >= until {
            return 0.0;
        }
        let rem = (until - now).as_secs_f32();
        (rem / 0.6).clamp(0.0, 1.0)
    }

    /// Executes any `StudioDoc` command inside a panic-safe snapshot so kernel edge cases never crash the UI.
    pub fn exec_cmd(&mut self, json: &str, reframe: bool) -> bool {
        let mut working = self.doc.clone();
        let outcome = catch_unwind(AssertUnwindSafe(|| working.execute_command(json)));
        match outcome {
            Ok(Ok(msg)) => {
                self.doc = working;
                self.doc_rev = self.doc_rev.wrapping_add(1).max(1);
                self.cached_uploads = Some(build_doc_uploads(&self.doc));
                self.fail_flash = None;
                self.set_toast(msg, false);
                self.reconcile_selection();
                if reframe {
                    self.cam.frame_scene(&self.doc, &self.selected_ids);
                }
                true
            }
            Ok(Err(e)) => {
                self.set_toast(e, true);
                self.trigger_fail_flash_from_selection();
                false
            }
            Err(_) => {
                self.set_toast(
                    "Kernel operation aborted safely (geometry limit reached — try smaller radius)",
                    true,
                );
                self.trigger_fail_flash_from_selection();
                false
            }
        }
    }

    fn trigger_fail_flash_from_selection(&mut self) {
        let until = Instant::now() + Duration::from_millis(1800);
        if let Some(pe) = &self.picked_edges {
            self.fail_flash = Some(FailFlash {
                body_id: pe.body_id,
                edges: pe.edge_indices.clone(),
                face: None,
                until,
            });
        } else if let Some(pf) = &self.picked_face {
            self.fail_flash = Some(FailFlash {
                body_id: pf.body_id,
                edges: Vec::new(),
                face: Some(pf.face_index),
                until,
            });
        }
    }

    fn reconcile_selection(&mut self) {
        let live: HashSet<u64> = self.doc.bodies.iter().map(|b| b.id).collect();
        self.selected_ids.retain(|id| live.contains(id));
        if let Some(fid) = self.editing_feature_id
            && !self.doc.features.iter().any(|f| f.id == fid)
        {
            self.editing_feature_id = None;
        }
        if self.picked_face.as_ref().is_some_and(|p| !live.contains(&p.body_id)) {
            self.picked_face = None;
        }
        if self.picked_edges.as_ref().is_some_and(|p| !live.contains(&p.body_id)) {
            self.picked_edges = None;
        }
        if let Some(cv) = &mut self.picked_cv {
            if let Some(body) = self.doc.bodies.iter().find(|b| b.id == cv.body_id)
                && let Some(&pt) = body.cache.cv_points.get(cv.cv_index)
            {
                cv.pt = pt;
                cv.extra_cvs.retain_mut(|(idx, p)| {
                    if let Some(&np) = body.cache.cv_points.get(*idx) {
                        *p = np;
                        true
                    } else {
                        false
                    }
                });
            } else {
                self.picked_cv = None;
            }
        }
    }

    pub fn select_body(&mut self, id: u64, additive: bool) {
        if additive && !self.selected_ids.is_empty() {
            if self.selected_ids.contains(&id) {
                self.selected_ids.retain(|&x| x != id);
            } else {
                self.selected_ids.push(id);
            }
        } else {
            self.selected_ids = vec![id];
        }
        self.picked_face = None;
        self.picked_edges = None;
        self.picked_cv = None;
        self.sync_multisided_sliders();
    }

    pub fn sync_multisided_sliders(&mut self) {
        if self.selected_ids.len() == 1
            && let Some(b) = self.doc.bodies.iter().find(|x| x.id == self.selected_ids[0])
            && let BodyKind::MultiSided { patch, .. } = &b.kind
        {
            let mut bc = DVec3::ZERO;
            for r in patch.ribbons() {
                bc += r.position.evaluate(0.5).point;
            }
            bc = bc / (patch.sides() as f64);
            self.params.ms_bubble = patch.center_point.z - bc.z;
            self.params.ms_fullness = patch.fullness;
        }
    }

    pub fn selected_curve_ids(&self) -> Vec<u64> {
        self.selected_ids
            .iter()
            .copied()
            .filter(|id| {
                self.doc
                    .bodies
                    .iter()
                    .any(|b| b.id == *id && matches!(b.kind, BodyKind::Curve3D { .. }))
            })
            .collect()
    }

    pub fn ids_json(ids: &[u64]) -> String {
        let inner: Vec<String> = ids.iter().map(u64::to_string).collect();
        format!("[{}]", inner.join(","))
    }

    pub fn usize_json(vals: &[usize]) -> String {
        let inner: Vec<String> = vals.iter().map(usize::to_string).collect();
        format!("[{}]", inner.join(","))
    }

    pub fn cplane_json_fields(&self) -> String {
        if let Some(cp) = &self.cplane {
            format!(
                r#","ox":{:.5},"oy":{:.5},"oz":{:.5},"ux":{:.5},"uy":{:.5},"uz":{:.5},"vx":{:.5},"vy":{:.5},"vz":{:.5},"nx":{:.5},"ny":{:.5},"nz":{:.5}"#,
                cp.origin.x, cp.origin.y, cp.origin.z,
                cp.u.x, cp.u.y, cp.u.z,
                cp.v.x, cp.v.y, cp.v.z,
                cp.n.x, cp.n.y, cp.n.z,
            )
        } else {
            String::new()
        }
    }

    pub fn set_select_mode(&mut self, mode: SelectMode) {
        self.select_mode = mode;
        if !matches!(mode, SelectMode::Cv | SelectMode::All) {
            self.picked_cv = None;
        }
        if !matches!(mode, SelectMode::Face | SelectMode::All) {
            self.picked_face = None;
        }
        if !matches!(mode, SelectMode::Edge | SelectMode::All) {
            self.picked_edges = None;
        }
        let msg = match mode {
            SelectMode::Cv => "CV Mode (1): Click any Curve/NURBS/Bézier/SubD control vertex → press G to drag live in 3D!",
            SelectMode::Edge => "Edge Mode (2): Click sharp edge (Tangent Propagation ON) → press B to drag Fillet (+) or Chamfer (−)",
            SelectMode::Face => "Face Mode (3): Click planar face → Push/Pull (E), Shell (O), Sketch (K), or CPlane (Space)",
            SelectMode::Body => "Body Mode (4): Move (G), Rotate (R), Scale (S), Mirror (Alt+X), Boolean (Q), Loft (L), Pipe (P)",
            SelectMode::All => "Smart All Mode (5): Auto-picks sharp Edges, 3D Curves, Faces & Bodies",
        };
        self.set_toast(msg, false);
    }

    pub fn convert_selection(&mut self, target: SelectMode) {
        if target == SelectMode::Edge {
            if let Some(pf) = &self.picked_face
                && let Some(b) = self.doc.bodies.iter().find(|x| x.id == pf.body_id)
                && let Some(fm) = b.cache.faces_meta.iter().find(|f| f.face_index == pf.face_index)
                && !fm.edge_indices.is_empty()
            {
                let edges = fm.edge_indices.clone();
                let bid = b.id;
                let fi = fm.face_index;
                self.picked_face = None;
                self.picked_edges = Some(PickedEdges { body_id: bid, edge_indices: edges.clone() });
                self.set_select_mode(SelectMode::Edge);
                self.set_toast(format!("Converted Face #{fi} → {} boundary edge(s)", edges.len()), false);
                return;
            }
            if self.selected_ids.len() == 1
                && let Some(b) = self.doc.bodies.iter().find(|x| x.id == self.selected_ids[0])
                && !b.cache.edges_meta.is_empty()
            {
                let edges: Vec<usize> = b.cache.edges_meta.iter().map(|e| e.edge_index).collect();
                let bid = b.id;
                self.picked_face = None;
                self.picked_edges = Some(PickedEdges { body_id: bid, edge_indices: edges.clone() });
                self.set_select_mode(SelectMode::Edge);
                self.set_toast(format!("Converted Body → {} sharp edges", edges.len()), false);
                return;
            }
        } else if target == SelectMode::Body {
            let bid = self
                .picked_edges
                .as_ref()
                .map(|p| p.body_id)
                .or_else(|| self.picked_face.as_ref().map(|p| p.body_id))
                .or_else(|| self.picked_cv.as_ref().map(|p| p.body_id))
                .or_else(|| self.selected_ids.first().copied());
            if let Some(id) = bid {
                self.selected_ids = vec![id];
                self.set_select_mode(SelectMode::Body);
                return;
            }
        }
        self.set_select_mode(target);
    }

    pub fn toggle_construction_plane(&mut self) {
        if self.cplane.is_some() && self.picked_face.is_none() {
            self.cplane = None;
            self.set_toast("Construction Plane reset to World XY", false);
            return;
        }
        if let Some(pf) = &self.picked_face
            && let Some(b) = self.doc.bodies.iter().find(|x| x.id == pf.body_id)
            && let Some(fm) = b.cache.faces_meta.iter().find(|f| f.face_index == pf.face_index)
        {
            let n = fm.normal.normalize();
            let hint = if n.x.abs() < 0.9 { DVec3::X } else { DVec3::Y };
            let u = hint.cross(n).normalize();
            let v = n.cross(u).normalize();
            self.cplane = Some(ConstructionPlane {
                origin: fm.centroid,
                u,
                v,
                n,
                label: format!("Face #{}", fm.face_index),
            });
            self.set_toast(
                format!("Construction Plane aligned to Face #{} (Space resets)", fm.face_index),
                false,
            );
            return;
        }
        if self.selected_ids.len() == 1
            && let Some(b) = self.doc.bodies.iter().find(|x| x.id == self.selected_ids[0])
        {
            let c = DVec3::new(
                0.5 * (b.cache.aabb_min.x + b.cache.aabb_max.x),
                0.5 * (b.cache.aabb_min.y + b.cache.aabb_max.y),
                b.cache.aabb_max.z,
            );
            self.cplane = Some(ConstructionPlane {
                origin: c,
                u: DVec3::X,
                v: DVec3::Y,
                n: DVec3::Z,
                label: format!("{} Top", b.name),
            });
            self.set_toast(format!("Construction Plane placed on top of {} (Z={:.2})", b.name, c.z), false);
            return;
        }
        if self.cplane.is_some() {
            self.cplane = None;
            self.set_toast("Construction Plane reset to World XY", false);
        } else {
            self.cplane = Some(ConstructionPlane {
                origin: DVec3::new(0.0, 0.0, 1.5),
                u: DVec3::X,
                v: DVec3::Z,
                n: -DVec3::Y,
                label: "Front XZ".into(),
            });
            self.set_toast("Construction Plane set to Front XZ (Space resets)", false);
        }
    }

    pub fn open_tool(&mut self, tool: CreateTool) {
        self.modal = None;
        self.create_tool = Some(tool);
        self.insp_collapsed = false;
        if tool == CreateTool::HoleWizard {
            self.params.hole_offset_u = 0.0;
            self.params.hole_offset_v = 0.0;
            if self.picked_face.is_none()
                && let Some((bid, fidx, _, _, _, _, _)) = self.active_hole_frame()
            {
                self.selected_ids = vec![bid];
                self.picked_face = Some(PickedFace::single(bid, fidx));
            }
            self.select_mode = SelectMode::Face;
        }
    }

    /// Resolves the active planar face coordinate frame for the Parametric Hole Wizard:
    /// `(body_id, face_index, hole_origin, u_axis, v_axis, face_normal, through_depth)`.
    pub fn active_hole_frame(&self) -> Option<(u64, usize, DVec3, DVec3, DVec3, DVec3, f64)> {
        let (bid, fidx) = if let Some(pf) = &self.picked_face {
            (pf.body_id, pf.face_index)
        } else {
            let pref = self.selected_ids.first().copied();
            let body = pref
                .and_then(|id| self.doc.bodies.iter().find(|b| b.id == id && !b.cache.faces_meta.is_empty()))
                .or_else(|| self.doc.bodies.iter().find(|b| b.visible && !b.locked && !b.cache.faces_meta.is_empty()))?;
            let top = body
                .cache
                .faces_meta
                .iter()
                .max_by(|a, b| {
                    let a_up = a.normal.z > 0.9;
                    let b_up = b.normal.z > 0.9;
                    a_up.cmp(&b_up)
                        .then_with(|| a.centroid.z.total_cmp(&b.centroid.z))
                        .then_with(|| a.normal.z.total_cmp(&b.normal.z))
                })?;
            (body.id, top.face_index)
        };
        let b = self.doc.bodies.iter().find(|x| x.id == bid)?;
        let fm = b.cache.faces_meta.iter().find(|f| f.face_index == fidx)?;
        let n = fm.normal.normalize();
        let ref_v = if n.x.abs() < 0.9 { DVec3::X } else { DVec3::Y };
        let u_ax = ref_v.cross(n).normalize();
        let v_ax = n.cross(u_ax);
        let hole_origin = fm.centroid + u_ax * self.params.hole_offset_u + v_ax * self.params.hole_offset_v;
        let drill_dir = -n;
        let mut max_proj = 0.25_f64;
        for &pt in &b.cache.positions {
            let p = (pt - hole_origin).dot(drill_dir);
            if p > max_proj {
                max_proj = p;
            }
        }
        Some((bid, fidx, hole_origin, u_ax, v_ax, n, max_proj + 0.14))
    }

    // ===================== Modal Command Lifecycle =====================

    pub fn compute_selection_pivot(&self, ids: &[u64]) -> DVec3 {
        let mut mn = DVec3::splat(f64::INFINITY);
        let mut mx = DVec3::splat(f64::NEG_INFINITY);
        let mut any = false;
        for &id in ids {
            if let Some(b) = self.doc.bodies.iter().find(|x| x.id == id) {
                any = true;
                mn = DVec3::new(mn.x.min(b.cache.aabb_min.x), mn.y.min(b.cache.aabb_min.y), mn.z.min(b.cache.aabb_min.z));
                mx = DVec3::new(mx.x.max(b.cache.aabb_max.x), mx.y.max(b.cache.aabb_max.y), mx.z.max(b.cache.aabb_max.z));
            }
        }
        if any { (mn + mx) * 0.5 } else { DVec3::ZERO }
    }

    pub fn start_modal_move(&mut self) {
        if let Some(cv) = self.picked_cv.clone() {
            self.create_tool = None;
            self.insp_collapsed = false;
            let pts = cv.all_points();
            let pivot = pts.iter().copied().fold(DVec3::ZERO, |a, b| a + b) / (pts.len() as f64);
            let extra_indices: Vec<usize> = cv.extra_cvs.iter().map(|&(i, _)| i).collect();
            self.modal = Some(ModalOp {
                kind: ModalKind::MoveCv {
                    body_id: cv.body_id,
                    cv_index: cv.cv_index,
                    extra_indices,
                    pivot,
                    axis: ModalAxis::Free,
                    vec: DVec3::ZERO,
                    value: 0.0,
                },
                start_pos: self.last_pointer,
                focus_num: false,
            });
            return;
        }
        if self.selected_ids.is_empty() {
            self.set_toast("Select a body or control vertex first", true);
            return;
        }
        self.create_tool = None;
        self.insp_collapsed = false;
        let ids = self.selected_ids.clone();
        let pivot = self.compute_selection_pivot(&ids);
        self.modal = Some(ModalOp {
            kind: ModalKind::Move { ids, pivot, axis: ModalAxis::Free, vec: DVec3::ZERO, value: 0.0 },
            start_pos: self.last_pointer,
            focus_num: false,
        });
    }

    pub fn start_modal_rotate(&mut self) {
        if self.selected_ids.is_empty() {
            self.set_toast("Select a body first", true);
            return;
        }
        self.create_tool = None;
        self.insp_collapsed = false;
        let ids = self.selected_ids.clone();
        let pivot = self.compute_selection_pivot(&ids);
        self.modal = Some(ModalOp {
            kind: ModalKind::Rotate { ids, pivot, axis: ModalAxis::Z, deg: 0.0 },
            start_pos: self.last_pointer,
            focus_num: false,
        });
    }

    pub fn start_modal_scale(&mut self) {
        if self.selected_ids.is_empty() {
            self.set_toast("Select a body first", true);
            return;
        }
        self.create_tool = None;
        self.insp_collapsed = false;
        let ids = self.selected_ids.clone();
        let pivot = self.compute_selection_pivot(&ids);
        self.modal = Some(ModalOp {
            kind: ModalKind::Scale { ids, pivot, axis: ModalAxis::Xyz, factor: 1.0 },
            start_pos: self.last_pointer,
            focus_num: false,
        });
    }

    pub fn start_modal_bevel(&mut self) {
        let Some(pe) = self.picked_edges.clone() else {
            self.set_toast("Select sharp edges in Edge Mode (2) first", true);
            return;
        };
        if pe.edge_indices.is_empty() {
            return;
        }
        self.create_tool = None;
        self.insp_collapsed = false;
        self.modal = Some(ModalOp {
            kind: ModalKind::Bevel {
                body_id: pe.body_id,
                edges: pe.edge_indices,
                value: 0.25,
                end_value: None,
                segments: self.params.quick_fillet_segs.clamp(8, 24),
            },
            start_pos: self.last_pointer,
            focus_num: false,
        });
    }

    pub fn start_modal_push_pull(&mut self) {
        let Some(pf) = self.picked_face.clone() else {
            self.set_toast("Click a planar face in Face Mode (3) first", true);
            return;
        };
        let Some(normal) = self
            .doc
            .bodies
            .iter()
            .find(|b| b.id == pf.body_id)
            .and_then(|b| b.cache.faces_meta.iter().find(|f| f.face_index == pf.face_index))
            .map(|f| f.normal)
        else {
            return;
        };
        self.create_tool = None;
        self.insp_collapsed = false;
        self.modal = Some(ModalOp {
            kind: ModalKind::PushPull {
                body_id: pf.body_id,
                face_index: pf.face_index,
                normal,
                value: 0.50,
            },
            start_pos: self.last_pointer,
            focus_num: false,
        });
    }

    pub fn start_modal_shell(&mut self) {
        let Some(pf) = self.picked_face.clone() else {
            self.set_toast("Click an opening face in Face Mode (3) first", true);
            return;
        };
        self.create_tool = None;
        self.insp_collapsed = false;
        self.modal = Some(ModalOp {
            kind: ModalKind::Shell {
                body_id: pf.body_id,
                face_indices: pf.all_indices(),
                thickness: 0.30,
            },
            start_pos: self.last_pointer,
            focus_num: false,
        });
    }

    pub fn start_modal_draft(&mut self) {
        let Some(pf) = self.picked_face.clone() else {
            self.set_toast("Pick a side planar face in Face Mode (3) first", true);
            return;
        };
        let pull_axis = self
            .doc
            .bodies
            .iter()
            .find(|b| b.id == pf.body_id)
            .and_then(|b| b.cache.faces_meta.iter().find(|f| f.face_index == pf.face_index))
            .map(|fm| {
                if fm.normal.z.abs() > 0.85 {
                    ModalAxis::X
                } else {
                    ModalAxis::Z
                }
            })
            .unwrap_or(ModalAxis::Z);
        self.create_tool = None;
        self.insp_collapsed = false;
        self.modal = Some(ModalOp {
            kind: ModalKind::Draft {
                body_id: pf.body_id,
                face_index: pf.face_index,
                pull_axis,
                angle_deg: 5.0,
            },
            start_pos: self.last_pointer,
            focus_num: false,
        });
    }

    pub fn start_modal_extrude_curve(&mut self, body_id: u64) {
        self.create_tool = None;
        self.insp_collapsed = false;
        self.modal = Some(ModalOp {
            kind: ModalKind::ExtrudeCurve { body_id, depth: 2.0, draft_deg: 0.0 },
            start_pos: self.last_pointer,
            focus_num: false,
        });
    }

    pub fn start_modal_pipe(&mut self, body_id: u64) {
        self.create_tool = None;
        self.insp_collapsed = false;
        self.modal = Some(ModalOp {
            kind: ModalKind::Pipe { body_id, radius: 0.35 },
            start_pos: self.last_pointer,
            focus_num: false,
        });
    }

    pub fn start_modal_offset_curve(&mut self, body_id: u64) {
        self.create_tool = None;
        self.insp_collapsed = false;
        self.modal = Some(ModalOp {
            kind: ModalKind::OffsetCurve { body_id, distance: 0.40 },
            start_pos: self.last_pointer,
            focus_num: false,
        });
    }

    pub fn cancel_modal(&mut self, silent: bool) {
        self.active_snap_pt = None;
        if self.modal.take().is_some() && !silent {
            self.set_toast("Cancelled", false);
        }
    }

    pub fn confirm_modal(&mut self) {
        self.active_snap_pt = None;
        let Some(m) = self.modal.take() else {
            return;
        };
        match m.kind {
            ModalKind::Move { ids, vec, .. } => {
                if vec.length() >= 1e-4 {
                    self.exec_cmd(
                        &format!(
                            r#"{{"op":"translate","ids":{},"dx":{:.5},"dy":{:.5},"dz":{:.5}}}"#,
                            Self::ids_json(&ids),
                            vec.x,
                            vec.y,
                            vec.z
                        ),
                        false,
                    );
                }
            }
            ModalKind::MoveCv { body_id, cv_index, extra_indices, vec, .. } => {
                if vec.length() >= 1e-4 {
                    let mut all_cvs = vec![cv_index];
                    for idx in extra_indices {
                        if !all_cvs.contains(&idx) {
                            all_cvs.push(idx);
                        }
                    }
                    self.exec_cmd(
                        &format!(
                            r#"{{"op":"move_cv","id":{body_id},"cv_index":{cv_index},"cv_indices":{},"dx":{:.5},"dy":{:.5},"dz":{:.5}}}"#,
                            Self::usize_json(&all_cvs),
                            vec.x,
                            vec.y,
                            vec.z
                        ),
                        false,
                    );
                }
            }
            ModalKind::Rotate { ids, axis, deg, .. } => {
                if deg.abs() >= 0.05 {
                    let ax = match axis {
                        ModalAxis::X => "x",
                        ModalAxis::Y => "y",
                        _ => "z",
                    };
                    self.exec_cmd(
                        &format!(
                            r#"{{"op":"rotate","ids":{},"axis":"{ax}","deg":{:.3}}}"#,
                            Self::ids_json(&ids),
                            deg
                        ),
                        false,
                    );
                }
            }
            ModalKind::Scale { ids, axis, factor, .. } => {
                let s = factor.clamp(0.05, 20.0);
                if (s - 1.0).abs() >= 1e-3 {
                    let sx = if matches!(axis, ModalAxis::Xyz | ModalAxis::X) { s } else { 1.0 };
                    let sy = if matches!(axis, ModalAxis::Xyz | ModalAxis::Y) { s } else { 1.0 };
                    let sz = if matches!(axis, ModalAxis::Xyz | ModalAxis::Z) { s } else { 1.0 };
                    self.exec_cmd(
                        &format!(
                            r#"{{"op":"scale","ids":{},"sx":{sx:.4},"sy":{sy:.4},"sz":{sz:.4}}}"#,
                            Self::ids_json(&ids)
                        ),
                        false,
                    );
                }
            }
            ModalKind::Bevel { body_id, edges, value, end_value, segments } => {
                let mag = value.abs();
                if mag >= 0.02 {
                    let ok = if value >= 0.0 {
                        let cmd = if let Some(r_end) = end_value
                            && (r_end.abs() - mag).abs() > 1e-4
                        {
                            format!(
                                r#"{{"op":"fillet_edges","id":{body_id},"edges":{},"radius":{mag:.4},"radius_end":{:.4},"segments":{segments}}}"#,
                                Self::usize_json(&edges),
                                r_end.abs().clamp(0.02, 5.0)
                            )
                        } else {
                            format!(
                                r#"{{"op":"fillet_edges","id":{body_id},"edges":{},"radius":{mag:.4},"segments":{segments}}}"#,
                                Self::usize_json(&edges)
                            )
                        };
                        self.exec_cmd(&cmd, false)
                    } else {
                        self.exec_cmd(
                            &format!(
                                r#"{{"op":"chamfer_edges","id":{body_id},"edges":{},"distance":{mag:.4}}}"#,
                                Self::usize_json(&edges)
                            ),
                            false,
                        )
                    };
                    if ok {
                        self.picked_edges = None;
                    }
                }
            }
            ModalKind::PushPull { body_id, face_index, value, .. } => {
                if value.abs() >= 0.01
                    && self.exec_cmd(
                        &format!(
                            r#"{{"op":"push_pull","id":{body_id},"face_index":{face_index},"distance":{value:.4}}}"#
                        ),
                        false,
                    )
                {
                    self.picked_face = None;
                }
            }
            ModalKind::Shell { body_id, face_indices, thickness } => {
                if thickness >= 0.05
                    && !face_indices.is_empty()
                    && self.exec_cmd(
                        &format!(
                            r#"{{"op":"shell","id":{body_id},"face_index":{},"face_indices":{},"thickness":{thickness:.4}}}"#,
                            face_indices[0],
                            Self::usize_json(&face_indices)
                        ),
                        false,
                    )
                {
                    self.picked_face = None;
                }
            }
            ModalKind::Draft { body_id, face_index, pull_axis, angle_deg } => {
                if angle_deg.abs() >= 0.1 {
                    let ax = match pull_axis {
                        ModalAxis::X => "x",
                        ModalAxis::Y => "y",
                        _ => "z",
                    };
                    if self.exec_cmd(
                        &format!(
                            r#"{{"op":"draft_face","id":{body_id},"face_index":{face_index},"angle_deg":{angle_deg:.3},"axis":"{ax}"}}"#
                        ),
                        false,
                    ) {
                        self.picked_face = None;
                    }
                }
            }
            ModalKind::ExtrudeCurve { body_id, depth, draft_deg } => {
                if self.exec_cmd(
                    &format!(
                        r#"{{"op":"extrude_curve","id":{body_id},"depth":{depth:.4},"draft_deg":{draft_deg:.2}}}"#
                    ),
                    false,
                ) && let Some(last) = self.doc.bodies.last()
                {
                    self.select_body(last.id, false);
                }
            }
            ModalKind::Pipe { body_id, radius } => {
                if self.exec_cmd(
                    &format!(r#"{{"op":"pipe","id":{body_id},"radius":{radius:.4}}}"#),
                    false,
                ) && let Some(last) = self.doc.bodies.last()
                {
                    self.select_body(last.id, false);
                }
            }
            ModalKind::OffsetCurve { body_id, distance } => {
                if distance.abs() >= 0.01
                    && self.exec_cmd(
                        &format!(
                            r#"{{"op":"offset_curve","id":{body_id},"distance":{distance:.4}}}"#
                        ),
                        false,
                    )
                    && let Some(last) = self.doc.bodies.last()
                {
                    self.select_body(last.id, false);
                }
            }
        }
    }

    // ===================== Native OS File Dialogs (`rfd`) =====================

    pub fn import_step_dialog(&mut self) {
        self.open_popover = None;
        if let Some(path) = rfd::FileDialog::new()
            .add_filter("ISO STEP AP242", &["step", "stp"])
            .pick_file()
        {
            match std::fs::read_to_string(&path) {
                Ok(text) => {
                    let fname = path
                        .file_name()
                        .and_then(|s| s.to_str())
                        .unwrap_or("imported.step");
                    let mut working = self.doc.clone();
                    match working.import_step(fname, &text) {
                        Ok(msg) => {
                            self.doc = working;
                            self.doc_rev = self.doc_rev.wrapping_add(1).max(1);
                            self.cached_uploads = Some(build_doc_uploads(&self.doc));
                            self.reconcile_selection();
                            self.cam.frame_scene(&self.doc, &[]);
                            self.set_toast(msg, false);
                        }
                        Err(e) => self.set_toast(e, true),
                    }
                }
                Err(e) => self.set_toast(format!("Failed reading STEP file: {e}"), true),
            }
        }
    }

    pub fn import_aetherb_dialog(&mut self) {
        self.open_popover = None;
        if let Some(path) = rfd::FileDialog::new()
            .add_filter("Aether Binary Solid (.aetherb)", &["aetherb"])
            .pick_file()
        {
            match std::fs::read(&path) {
                Ok(bytes) => {
                    let fname = path.file_stem().and_then(|s| s.to_str()).unwrap_or("solid");
                    match self.doc.import_aetherb_bytes(fname, &bytes) {
                        Ok(msg) => {
                            self.sync_doc_changed();
                            self.cam.frame_scene(&self.doc, &[]);
                            self.set_toast(msg, false);
                        }
                        Err(e) => self.set_toast(e, true),
                    }
                }
                Err(e) => self.set_toast(format!("Failed reading .aetherb: {e}"), true),
            }
        }
    }

    pub fn import_iges_dialog(&mut self) {
        self.open_popover = None;
        if let Some(path) = rfd::FileDialog::new()
            .add_filter("IGES 5.3 NURBS", &["igs", "iges"])
            .pick_file()
        {
            match std::fs::read_to_string(&path) {
                Ok(text) => {
                    let fname = path.file_stem().and_then(|s| s.to_str()).unwrap_or("iges_part");
                    match self.doc.import_iges_text(fname, &text) {
                        Ok(msg) => {
                            self.sync_doc_changed();
                            self.cam.frame_scene(&self.doc, &[]);
                            self.set_toast(msg, false);
                        }
                        Err(e) => self.set_toast(e, true),
                    }
                }
                Err(e) => self.set_toast(format!("Failed reading IGES file: {e}"), true),
            }
        }
    }

    pub fn import_obj_dialog(&mut self) {
        self.open_popover = None;
        if let Some(path) = rfd::FileDialog::new()
            .add_filter("Wavefront OBJ", &["obj"])
            .pick_file()
        {
            match std::fs::read_to_string(&path) {
                Ok(text) => {
                    let fname = path.file_stem().and_then(|s| s.to_str()).unwrap_or("mesh");
                    match self.doc.import_obj_text(fname, &text) {
                        Ok(msg) => {
                            self.sync_doc_changed();
                            self.cam.frame_scene(&self.doc, &[]);
                            self.set_toast(msg, false);
                        }
                        Err(e) => self.set_toast(e, true),
                    }
                }
                Err(e) => self.set_toast(format!("Failed reading OBJ file: {e}"), true),
            }
        }
    }

    pub fn import_ply_dialog(&mut self) {
        self.open_popover = None;
        if let Some(path) = rfd::FileDialog::new()
            .add_filter("Stanford PLY", &["ply"])
            .pick_file()
        {
            match std::fs::read(&path) {
                Ok(bytes) => {
                    let fname = path.file_stem().and_then(|s| s.to_str()).unwrap_or("mesh");
                    match self.doc.import_ply_bytes(fname, &bytes) {
                        Ok(msg) => {
                            self.sync_doc_changed();
                            self.cam.frame_scene(&self.doc, &[]);
                            self.set_toast(msg, false);
                        }
                        Err(e) => self.set_toast(e, true),
                    }
                }
                Err(e) => self.set_toast(format!("Failed reading PLY file: {e}"), true),
            }
        }
    }

    pub fn export_sheet_metal_dxf_dialog(&mut self) {
        match self.eng.sheet_metal.export_dxf() {
            Ok((stem, text)) => self.save_bytes_dialog(&stem, "dxf", text.into_bytes()),
            Err(e) => self.set_toast(e, true),
        }
    }

    pub fn export_sheet_metal_svg_dialog(&mut self) {
        match self.eng.sheet_metal.export_svg() {
            Ok((stem, text)) => self.save_bytes_dialog(&stem, "svg", text.into_bytes()),
            Err(e) => self.set_toast(e, true),
        }
    }

    pub fn export_bend_table_csv_dialog(&mut self) {
        match self.eng.sheet_metal.export_bend_table_csv() {
            Ok((stem, text)) => self.save_bytes_dialog(&stem, "csv", text.into_bytes()),
            Err(e) => self.set_toast(e, true),
        }
    }

    pub fn export_assembly_step_dialog(&mut self) {
        match self.eng.assembly.export_step() {
            Ok((stem, text)) => self.save_bytes_dialog(&stem, "step", text.into_bytes()),
            Err(e) => self.set_toast(e, true),
        }
    }

    fn save_bytes_dialog(&mut self, stem: &str, ext: &str, bytes: Vec<u8>) {
        if let Some(path) = rfd::FileDialog::new()
            .set_file_name(format!("{stem}.{ext}"))
            .add_filter(ext.to_uppercase(), &[ext])
            .save_file()
        {
            match std::fs::write(&path, bytes) {
                Ok(()) => self.set_toast(format!("Exported {}", path.display()), false),
                Err(e) => self.set_toast(format!("Save failed: {e}"), true),
            }
        }
    }

    pub fn export_file_dialog(&mut self, fmt: &str) {
        self.open_popover = None;
        let sel_id = if self.selected_ids.len() == 1 {
            Some(self.selected_ids[0])
        } else {
            None
        };
        let prepared: Result<(String, Vec<u8>, &str), String> = match fmt {
            "step" => self.doc.export_step(sel_id).map(|(s, t)| (s, t.into_bytes(), "step")),
            "igs" => self.doc.export_iges(sel_id).map(|(s, t)| (s, t.into_bytes(), "igs")),
            "aetherb" => self.doc.export_aetherb(sel_id).map(|(s, b)| (s, b, "aetherb")),
            "3mf" => self.doc.export_3mf(sel_id).map(|(s, b)| (s, b, "3mf")),
            "svg" => self
                .doc
                .export_svg(sel_id, self.cam.yaw, self.cam.pitch, true)
                .map(|(s, t)| (s, t.into_bytes(), "svg")),
            "glb" => self.doc.export_glb(sel_id).map(|(s, b)| (s, b, "glb")),
            "stl" => self.doc.export_stl(sel_id).map(|(s, b)| (s, b, "stl")),
            "obj" => self.doc.export_obj(sel_id).map(|(s, t)| (s, t.into_bytes(), "obj")),
            "ply" => self.doc.export_ply(sel_id, true).map(|(s, b)| (s, b, "ply")),
            "h" => Ok((
                "aether_kernel".into(),
                kernel_sdk::generate_aether_c_header().into_bytes(),
                "h",
            )),
            _ => Err("Unknown export format".into()),
        };
        match prepared {
            Ok((stem, bytes, ext)) => self.save_bytes_dialog(&stem, ext, bytes),
            Err(e) => self.set_toast(e, true),
        }
    }

    // ===================== Active 3D Gizmos & Live Preview Matrix =====================

    /// Computes the world-space frame `(center, normal, u_axis, v_axis, half_u, half_v)` for the
    /// active 3D Section Cutaway Plane sized comfortably around visible scene bodies.
    pub fn section_plane_frame(&self) -> Option<(DVec3, DVec3, DVec3, DVec3, f64, f64)> {
        if self.section_axis == 0 {
            return None;
        }
        let mut mn = DVec3::splat(f64::INFINITY);
        let mut mx = DVec3::splat(f64::NEG_INFINITY);
        let mut any = false;
        for b in &self.doc.bodies {
            if b.visible && (!b.cache.positions.is_empty() || !b.cache.edge_lines.is_empty()) {
                any = true;
                mn = mn.min(b.cache.aabb_min);
                mx = mx.max(b.cache.aabb_max);
            }
        }
        if !any {
            mn = DVec3::splat(-2.0);
            mx = DVec3::splat(2.0);
        }
        let mid = (mn + mx) * 0.5;
        let ext = (mx - mn) * 0.5;
        let pos = f64::from(self.section_pos);
        let (center, normal, u_ax, v_ax, hu, hv) = match self.section_axis {
            1 => (
                DVec3::new(pos, mid.y, mid.z),
                DVec3::X,
                DVec3::Y,
                DVec3::Z,
                (ext.y + 0.85).max(1.8),
                (ext.z + 0.85).max(1.8),
            ),
            2 => (
                DVec3::new(mid.x, pos, mid.z),
                DVec3::Y,
                DVec3::X,
                DVec3::Z,
                (ext.x + 0.85).max(1.8),
                (ext.z + 0.85).max(1.8),
            ),
            _ => (
                DVec3::new(mid.x, mid.y, pos),
                DVec3::Z,
                DVec3::X,
                DVec3::Y,
                (ext.x + 0.85).max(1.8),
                (ext.y + 0.85).max(1.8),
            ),
        };
        Some((center, normal, u_ax, v_ax, hu, hv))
    }

    pub fn active_gizmo_handles(&self) -> Vec<GizmoHandle> {
        if self.modal.is_some() {
            return Vec::new();
        }
        let mut handles = self.active_selection_gizmo_handles();
        if let Some((center, normal, u_ax, v_ax, half_u, half_v)) = self.section_plane_frame() {
            let vp_h = self.last_viewport_rect.height().max(240.0);
            let dir = normal * if self.section_sign >= 0.0 { 1.0 } else { -1.0 };
            let anchor = center + u_ax * half_u;
            let arrow_len = self.cam.world_length_for_px(anchor, 52.0, vp_h);
            let axis_name = match self.section_axis {
                1 => "Sec X",
                2 => "Sec Y",
                _ => "Sec Z",
            };
            handles.push(GizmoHandle {
                kind: GizmoKind::SectionPlane {
                    axis: self.section_axis,
                    center,
                    u_axis: u_ax,
                    v_axis: v_ax,
                    half_u,
                    half_v,
                },
                body_id: 0,
                face_index: 0,
                axis_name,
                origin: anchor,
                axis: dir,
                tip: anchor + dir * arrow_len,
                color: [1.0, 0.56, 0.16, 1.0],
            });
        }
        handles
    }

    fn active_selection_gizmo_handles(&self) -> Vec<GizmoHandle> {
        let vp_h = self.last_viewport_rect.height().max(240.0);

        // 0. Parametric Hole Wizard active -> Interactive 3D Depth Arrow & Radial Bore Ø Handle!
        if self.create_tool == Some(CreateTool::HoleWizard)
            && let Some((bid, fidx, hole_origin, u_ax, _v_ax, normal, through_d)) = self.active_hole_frame()
        {
            let drill_dir = -normal;
            let cur_depth = if self.params.hole_through_all {
                through_d
            } else {
                self.params.hole_depth
            };
            let min_d = self.cam.world_length_for_px(hole_origin, 42.0, vp_h);
            let r_bore = (self.params.hole_diameter * 0.5).max(0.05);
            let rim_pt = hole_origin + u_ax * r_bore;
            let diam_len = self.cam.world_length_for_px(rim_pt, 32.0, vp_h);
            return vec![
                GizmoHandle {
                    kind: GizmoKind::HoleDepth,
                    body_id: bid,
                    face_index: fidx,
                    axis_name: "Depth",
                    origin: hole_origin,
                    axis: drill_dir,
                    tip: hole_origin + drill_dir * cur_depth.max(min_d),
                    color: [1.0, 0.54, 0.17, 1.0],
                },
                GizmoHandle {
                    kind: GizmoKind::HoleDiameter,
                    body_id: bid,
                    face_index: fidx,
                    axis_name: "Hole Ø",
                    origin: rim_pt,
                    axis: u_ax,
                    tip: rim_pt + u_ax * diam_len,
                    color: [0.97, 0.78, 0.19, 1.0],
                },
            ];
        }

        // 1. Face picked -> Compact Modern Push/Pull Normal Arrow (~50 px)
        if let Some(pf) = &self.picked_face
            && let Some(b) = self.doc.bodies.iter().find(|x| x.id == pf.body_id)
            && let Some(fm) = b.cache.faces_meta.iter().find(|f| f.face_index == pf.face_index)
        {
            let len = self.cam.world_length_for_px(fm.centroid, 50.0, vp_h);
            return vec![GizmoHandle {
                kind: GizmoKind::PushPullFace,
                body_id: b.id,
                face_index: fm.face_index,
                axis_name: "Normal",
                origin: fm.centroid,
                axis: fm.normal,
                tip: fm.centroid + fm.normal * len,
                color: [1.0, 0.54, 0.17, 1.0],
            }];
        }

        // 2. Sharp Edge(s) picked -> Compact Golden Direct Fillet (+R) / Chamfer (-d) Handle (~42 px)
        if let Some(pe) = &self.picked_edges
            && !pe.edge_indices.is_empty()
            && let Some(b) = self.doc.bodies.iter().find(|x| x.id == pe.body_id)
            && b.visible
            && !b.locked
            && let Some(em) = b.cache.edges_meta.iter().find(|e| e.edge_index == pe.edge_indices[0])
        {
            let mid = (em.start + em.end) * 0.5;
            let body_c = (b.cache.aabb_min + b.cache.aabb_max) * 0.5;
            let edge_raw = em.end - em.start;
            let edge_dir = if edge_raw.length_squared() > 1e-12 {
                edge_raw.normalize()
            } else {
                DVec3::X
            };
            let radial_raw = mid - body_c;
            let ortho = radial_raw - edge_dir * radial_raw.dot(edge_dir);
            let out_dir = if ortho.length_squared() > 1e-6 {
                ortho.normalize()
            } else {
                let fallback = if edge_dir.z.abs() < 0.85 { DVec3::Z } else { DVec3::X };
                edge_dir.cross(fallback).normalize()
            };
            let hlen = self.cam.world_length_for_px(mid, 42.0, vp_h);
            return vec![GizmoHandle {
                kind: GizmoKind::EdgeBevel {
                    edge_indices: pe.edge_indices.clone(),
                },
                body_id: b.id,
                face_index: pe.edge_indices[0],
                axis_name: "Bevel",
                origin: mid,
                axis: out_dir,
                tip: mid + out_dir * hlen,
                color: [0.97, 0.78, 0.19, 1.0],
            }];
        }

        // 3. Single Body Selected -> Compact Constant-Screen-Size Modern 3D Gizmo (~56 px arm)
        if self.gizmo_mode != GizmoMode::Off
            && matches!(self.select_mode, SelectMode::Body | SelectMode::All)
            && self.selected_ids.len() == 1
            && self.picked_edges.is_none()
            && let Some(b) = self.doc.bodies.iter().find(|x| x.id == self.selected_ids[0])
            && b.visible
            && !b.locked
        {
            let c = (b.cache.aabb_min + b.cache.aabb_max) * 0.5;
            let len = self.cam.world_length_for_px(c, 56.0, vp_h);
            let mut out = Vec::with_capacity(9);
            let col_x = [0.96, 0.29, 0.34, 1.0];
            let col_y = [0.16, 0.83, 0.45, 1.0];
            let col_z = [0.22, 0.55, 1.00, 1.0];

            if matches!(self.gizmo_mode, GizmoMode::Universal | GizmoMode::Translate) {
                for (name, axis, color) in [
                    ("X", DVec3::X, col_x),
                    ("Y", DVec3::Y, col_y),
                    ("Z", DVec3::Z, col_z),
                ] {
                    out.push(GizmoHandle {
                        kind: GizmoKind::TranslateAxis,
                        body_id: b.id,
                        face_index: 0,
                        axis_name: name,
                        origin: c,
                        axis,
                        tip: c + axis * len,
                        color,
                    });
                }
                // Sleek compact translucent planar move tiles tucked tightly near origin
                let p_off = len * 0.24;
                let p_sz = len * 0.19;
                for (name, normal, u, v, color) in [
                    ("XY", DVec3::Z, DVec3::X, DVec3::Y, col_z),
                    ("YZ", DVec3::X, DVec3::Y, DVec3::Z, col_x),
                    ("XZ", DVec3::Y, DVec3::X, DVec3::Z, col_y),
                ] {
                    out.push(GizmoHandle {
                        kind: GizmoKind::TranslatePlane {
                            axis_u: u,
                            axis_v: v,
                            offset: p_off,
                            size: p_sz,
                        },
                        body_id: b.id,
                        face_index: 0,
                        axis_name: name,
                        origin: c,
                        axis: normal,
                        tip: c + (u + v) * (p_off + p_sz * 0.5),
                        color,
                    });
                }
            }

            if matches!(self.gizmo_mode, GizmoMode::Universal | GizmoMode::Rotate) {
                let is_full = self.gizmo_mode == GizmoMode::Rotate;
                let r = if is_full { len * 0.86 } else { len * 0.64 };
                let (start_rad, end_rad) = if is_full {
                    (0.0, std::f64::consts::TAU)
                } else {
                    (0.28, std::f64::consts::FRAC_PI_2 - 0.28)
                };
                for (name, axis, u, v, color) in [
                    ("Rot X", DVec3::X, DVec3::Y, DVec3::Z, col_x),
                    ("Rot Y", DVec3::Y, DVec3::Z, DVec3::X, col_y),
                    ("Rot Z", DVec3::Z, DVec3::X, DVec3::Y, col_z),
                ] {
                    out.push(GizmoHandle {
                        kind: GizmoKind::RotateRing {
                            axis_u: u,
                            axis_v: v,
                            radius: r,
                            start_rad,
                            end_rad,
                        },
                        body_id: b.id,
                        face_index: 0,
                        axis_name: name,
                        origin: c,
                        axis,
                        tip: c + u * r,
                        color,
                    });
                }
            }

            if self.gizmo_mode == GizmoMode::Scale {
                let s_len = len * 0.92;
                for (name, axis, color) in [
                    ("Scale X", DVec3::X, col_x),
                    ("Scale Y", DVec3::Y, col_y),
                    ("Scale Z", DVec3::Z, col_z),
                ] {
                    out.push(GizmoHandle {
                        kind: GizmoKind::ScaleAxis,
                        body_id: b.id,
                        face_index: 0,
                        axis_name: name,
                        origin: c,
                        axis,
                        tip: c + axis * s_len,
                        color,
                    });
                }
                out.push(GizmoHandle {
                    kind: GizmoKind::ScaleUniform { radius: len * 0.16 },
                    body_id: b.id,
                    face_index: 0,
                    axis_name: "Scale XYZ",
                    origin: c,
                    axis: DVec3::Z,
                    tip: c,
                    color: [0.97, 0.78, 0.19, 1.0],
                });
            }

            // On a selected 3D Curve, also expose an intuitive orange Extrude drag arrow on the curve rim!
            if matches!(b.kind, BodyKind::Curve3D { .. }) {
                let anchor = b
                    .cache
                    .edge_lines
                    .first()
                    .map(|[a, _]| *a)
                    .unwrap_or_else(|| c + DVec3::new(len * 0.55, 0.0, 0.0));
                let ext_len = self.cam.world_length_for_px(anchor, 46.0, vp_h);
                out.push(GizmoHandle {
                    kind: GizmoKind::ExtrudeCurve,
                    body_id: b.id,
                    face_index: 0,
                    axis_name: "Extrude",
                    origin: anchor,
                    axis: DVec3::Z,
                    tip: anchor + DVec3::Z * ext_len,
                    color: [1.0, 0.54, 0.17, 1.0],
                });
            }
            return out;
        }
        Vec::new()
    }

    fn body_model_matrix(&self, id: u64) -> Mat4 {
        if let Some(gd) = &self.gizmo_drag
            && gd.handle.body_id == id
        {
            match &gd.handle.kind {
                GizmoKind::TranslateAxis | GizmoKind::TranslatePlane { .. } => {
                    return mat4_translate(gd.delta_vec);
                }
                GizmoKind::RotateRing { .. } => {
                    return mat4_rotate_pivot(gd.handle.origin, gd.handle.axis, gd.value.to_radians());
                }
                GizmoKind::ScaleAxis => {
                    let s = gd.value.clamp(0.1, 10.0);
                    let f = DVec3::new(
                        if gd.handle.axis.x.abs() > 0.5 { s } else { 1.0 },
                        if gd.handle.axis.y.abs() > 0.5 { s } else { 1.0 },
                        if gd.handle.axis.z.abs() > 0.5 { s } else { 1.0 },
                    );
                    return mat4_scale_pivot(gd.handle.origin, f);
                }
                GizmoKind::ScaleUniform { .. } => {
                    let s = gd.value.clamp(0.1, 10.0);
                    return mat4_scale_pivot(gd.handle.origin, DVec3::splat(s));
                }
                GizmoKind::PushPullFace
                | GizmoKind::EdgeBevel { .. }
                | GizmoKind::ExtrudeCurve
                | GizmoKind::HoleDepth
                | GizmoKind::HoleDiameter
                | GizmoKind::SectionPlane { .. } => {}
            }
        }
        if let Some(m) = &self.modal {
            match &m.kind {
                ModalKind::Move { ids, vec, .. } if ids.contains(&id) => {
                    return mat4_translate(*vec);
                }
                ModalKind::Rotate { ids, pivot, axis, deg } if ids.contains(&id) => {
                    let ax = match axis {
                        ModalAxis::X => DVec3::X,
                        ModalAxis::Y => DVec3::Y,
                        _ => DVec3::Z,
                    };
                    return mat4_rotate_pivot(*pivot, ax, deg.to_radians());
                }
                ModalKind::Scale { ids, pivot, axis, factor } if ids.contains(&id) => {
                    let s = factor.clamp(0.05, 20.0);
                    let f = DVec3::new(
                        if matches!(axis, ModalAxis::Xyz | ModalAxis::X) { s } else { 1.0 },
                        if matches!(axis, ModalAxis::Xyz | ModalAxis::Y) { s } else { 1.0 },
                        if matches!(axis, ModalAxis::Xyz | ModalAxis::Z) { s } else { 1.0 },
                    );
                    return mat4_scale_pivot(*pivot, f);
                }
                _ => {}
            }
        }
        self.eng.assembly.body_assembly_transform(&self.doc, id)
    }

    /// Assembles the complete immutable `ViewportFrame` for `wgpu` rendering!
    pub(crate) fn build_viewport_frame(&mut self, rect: Rect) -> ViewportFrame {
        let aspect = rect.width() / rect.height().max(1.0);
        let vp = self.cam.view_proj(aspect);
        self.last_vp = vp;
        self.last_viewport_rect = rect;
        let basis = self.cam.basis();

        let now = Instant::now();
        if self.fail_flash.as_ref().is_some_and(|ff| now > ff.until) {
            self.fail_flash = None;
        }
        let elapsed = self.start_time.elapsed().as_secs_f32();
        let theme = self.theme();
        let rep_mode = self.shader_mode == 6;
        let xray = self.shader_mode == 5;
        let sel_curves = self.selected_curve_ids();

        let mut bodies = Vec::with_capacity(self.doc.bodies.len());
        let mut dyn_lines = Vec::new();
        let mut dyn_points = Vec::new();

        // Active Construction Plane grid
        if let Some(cp) = &self.cplane {
            let mut segs = Vec::with_capacity(18);
            for i in -4..=4 {
                let fi = f64::from(i);
                segs.push([
                    cp.origin + cp.u * fi - cp.v * 4.0,
                    cp.origin + cp.u * fi + cp.v * 4.0,
                ]);
                segs.push([
                    cp.origin - cp.u * 4.0 + cp.v * fi,
                    cp.origin + cp.u * 4.0 + cp.v * fi,
                ]);
            }
            dyn_lines.push(DynamicLineBatch {
                segments: segs,
                model: MAT4_IDENTITY,
                color: [0.18, 0.88, 0.82, 0.45],
                width_px: 1.3,
                depth_test: true,
            });
        }

        for b in &self.doc.bodies {
            if !b.visible {
                continue;
            }
            let s_idx = self.selected_ids.iter().position(|&id| id == b.id);
            let is_curve = matches!(b.kind, BodyKind::Curve3D { .. });
            let is_poly = matches!(b.kind, BodyKind::SdfField(_) | BodyKind::PolygonMesh { .. });
            let rep = b.kind.rep_info();
            let model = self.body_model_matrix(b.id);
            let sel_state = if rep_mode {
                0
            } else if s_idx == Some(0) {
                1
            } else if s_idx.is_some() {
                2
            } else {
                0
            };
            let color = if is_curve {
                [0.16, 0.86, 0.90]
            } else if rep_mode {
                rep.rgb
            } else {
                b.color
            };
            let alpha = if is_curve {
                if s_idx.is_some() { 0.30 } else { 0.16 }
            } else if rep_mode {
                1.0
            } else {
                b.material.alpha()
            };
            let pbr_params = if rep_mode || is_curve {
                crate::document::PbrMaterialPreset::Default.pbr_params()
            } else {
                b.material.pbr_params()
            };
            let is_asm_colliding = self.eng.workbench == ActiveWorkbench::Assembly
                && self.eng.assembly.is_body_colliding(b.id);
            let edge_color = if is_curve {
                if s_idx.is_some() {
                    [1.0, 0.85, 0.24, 1.0]
                } else {
                    [0.14, 0.78, 0.86, 0.96]
                }
            } else if is_asm_colliding {
                [1.0, 0.18, 0.24, 1.0]
            } else if self.select_mode == SelectMode::Edge {
                match self.theme_mode {
                    ThemeMode::Dark => [0.26, 0.62, 0.96, 0.90],
                    ThemeMode::Light => [0.16, 0.44, 0.88, 0.90],
                }
            } else if s_idx == Some(0) {
                theme.edge_selected
            } else if s_idx.is_some() {
                theme.edge_secondary
            } else {
                theme.edge_unselected
            };
            let edge_width = if is_curve || is_asm_colliding { 2.4 } else { 1.45 };
            let tan_edge_color = if s_idx == Some(0) {
                theme.tan_edge_selected
            } else if s_idx.is_some() {
                theme.tan_edge_secondary
            } else {
                theme.tan_edge_unselected
            };
            let draw_cvs = self.select_mode == SelectMode::Cv
                || (is_curve && sel_curves.contains(&b.id));

            bodies.push(BodyDrawCmd {
                id: b.id,
                model,
                color,
                alpha,
                pbr_params,
                sel_state,
                is_curve,
                is_polygon: is_poly,
                edge_color,
                edge_width,
                draw_edges: self.show_edges || is_curve,
                tan_edge_color,
                tan_edge_width: 1.05,
                draw_tangent_edges: self.show_edges && self.show_tangent_edges && !is_curve,
                draw_wire: self.show_wire,
                draw_cage: self.show_cage,
                draw_combs: self.show_combs,
                draw_cvs,
                cv_size: if self.select_mode == SelectMode::Cv { 9.0 } else { 6.5 },
            });

            // Picked face boundary (primary + extra multi-selected faces) + live Push/Pull ghost loop
            if let Some(pf) = &self.picked_face
                && pf.body_id == b.id
            {
                for &fi in &pf.all_indices() {
                    if let Some(fm) = b.cache.faces_meta.iter().find(|f| f.face_index == fi) {
                        let is_primary = fi == pf.face_index;
                        dyn_lines.push(DynamicLineBatch {
                            segments: fm.boundary_segments.clone(),
                            model,
                            color: if is_primary {
                                [1.0, 0.56, 0.16, 1.0]
                            } else {
                                [1.0, 0.74, 0.24, 0.94]
                            },
                            width_px: if is_primary { 2.7 } else { 2.3 },
                            depth_test: false,
                        });
                    }
                }
                if let Some(fm) = b.cache.faces_meta.iter().find(|f| f.face_index == pf.face_index) {
                    let ghost = if let Some(gd) = &self.gizmo_drag
                        && gd.handle.is_push_pull()
                        && gd.handle.body_id == b.id
                    {
                        Some(gd.handle.axis * gd.value)
                    } else if let Some(m) = &self.modal
                        && let ModalKind::PushPull { body_id, normal, value, .. } = &m.kind
                        && *body_id == b.id
                    {
                        Some(*normal * *value)
                    } else {
                        None
                    };
                    if let Some(shift) = ghost {
                        dyn_lines.push(DynamicLineBatch {
                            segments: fm.boundary_segments.clone(),
                            model: mat4_translate(shift),
                            color: [0.22, 0.92, 0.99, 1.0],
                            width_px: 2.4,
                            depth_test: false,
                        });
                        // Connecting extrusion side-rails between original face and ghost cap
                        let mut rails = Vec::new();
                        for (k, &[s0, _]) in fm.boundary_segments.iter().enumerate() {
                            if fm.boundary_segments.len() <= 16 || k % 2 == 0 {
                                rails.push([s0, s0 + shift]);
                            }
                        }
                        if !rails.is_empty() {
                            dyn_lines.push(DynamicLineBatch {
                                segments: rails,
                                model: MAT4_IDENTITY,
                                color: [0.22, 0.92, 0.99, 0.62],
                                width_px: 1.5,
                                depth_test: false,
                            });
                        }
                    }
                }
            }

            // Live 3D Ghost Preview for Active Shell, Draft, ExtrudeCurve, and Pipe Modals / Drags!
            if let Some(m) = &self.modal {
                match &m.kind {
                    ModalKind::Shell { body_id, face_indices, thickness } if *body_id == b.id => {
                        let mut inset_segs = Vec::new();
                        for &fi in face_indices {
                            if let Some(fm) = b.cache.faces_meta.iter().find(|f| f.face_index == fi) {
                                let c = fm.centroid;
                                let avg_r = fm
                                    .boundary_segments
                                    .iter()
                                    .map(|[a, _]| (*a - c).length())
                                    .sum::<f64>()
                                    / (fm.boundary_segments.len().max(1) as f64);
                                let frac = if avg_r > 1e-4 {
                                    ((avg_r - *thickness) / avg_r).clamp(0.08, 0.95)
                                } else {
                                    0.75
                                };
                                for &[s0, s1] in &fm.boundary_segments {
                                    inset_segs.push([c + (s0 - c) * frac, c + (s1 - c) * frac]);
                                }
                            }
                        }
                        if !inset_segs.is_empty() {
                            dyn_lines.push(DynamicLineBatch {
                                segments: inset_segs,
                                model,
                                color: [0.16, 0.90, 0.88, 1.0],
                                width_px: 2.5,
                                depth_test: false,
                            });
                        }
                    }
                    ModalKind::Draft { body_id, face_index, pull_axis, angle_deg } if *body_id == b.id => {
                        if let Some(fm) = b.cache.faces_meta.iter().find(|f| f.face_index == *face_index) {
                            let pull = match pull_axis {
                                ModalAxis::X => DVec3::X,
                                ModalAxis::Y => DVec3::Y,
                                _ => DVec3::Z,
                            };
                            let min_h = fm
                                .boundary_segments
                                .iter()
                                .flat_map(|s| s.iter())
                                .map(|p| p.dot(pull))
                                .fold(f64::INFINITY, f64::min);
                            let tan_a = angle_deg.to_radians().tan();
                            let tilt = |p: DVec3| {
                                let h = (p.dot(pull) - min_h).max(0.0);
                                p + fm.normal * (h * tan_a)
                            };
                            let tilted: Vec<[DVec3; 2]> = fm
                                .boundary_segments
                                .iter()
                                .map(|&[a, b]| [tilt(a), tilt(b)])
                                .collect();
                            if !tilted.is_empty() {
                                dyn_lines.push(DynamicLineBatch {
                                    segments: tilted,
                                    model,
                                    color: [1.0, 0.82, 0.20, 1.0],
                                    width_px: 2.6,
                                    depth_test: false,
                                });
                            }
                        }
                    }
                    ModalKind::ExtrudeCurve { body_id, depth, draft_deg } if *body_id == b.id => {
                        let shift = DVec3::Z * *depth;
                        let cen = (b.cache.aabb_min + b.cache.aabb_max) * 0.5;
                        let shrink = (1.0 - depth * draft_deg.to_radians().tan() * 0.25).clamp(0.25, 1.0);
                        let cap_pt = |p: DVec3| {
                            DVec3::new(
                                cen.x + (p.x - cen.x) * shrink,
                                cen.y + (p.y - cen.y) * shrink,
                                p.z + shift.z,
                            )
                        };
                        let mut cap_segs: Vec<[DVec3; 2]> =
                            b.cache.edge_lines.iter().map(|&[p0, p1]| [cap_pt(p0), cap_pt(p1)]).collect();
                        let stride = (b.cache.edge_lines.len() / 8).max(1);
                        for (k, &[p0, _]) in b.cache.edge_lines.iter().enumerate() {
                            if k % stride == 0 {
                                cap_segs.push([p0, cap_pt(p0)]);
                            }
                        }
                        if !cap_segs.is_empty() {
                            dyn_lines.push(DynamicLineBatch {
                                segments: cap_segs,
                                model: MAT4_IDENTITY,
                                color: [0.20, 0.92, 0.98, 0.95],
                                width_px: 2.2,
                                depth_test: false,
                            });
                        }
                    }
                    ModalKind::Pipe { body_id, radius } if *body_id == b.id => {
                        if let BodyKind::Curve3D { curve, .. } = &b.kind {
                            let (u0, u1) = curve.domain();
                            let mut ring_segs = Vec::new();
                            let safe_norm = |v: DVec3| {
                                if v.length_squared() > 1e-12 { v.normalize() } else { DVec3::ZERO }
                            };
                            for st in 0..=4 {
                                let u = u0 + (u1 - u0) * (st as f64) / 4.0;
                                let ev = curve.evaluate(u);
                                let p = ev.point;
                                let t = safe_norm(ev.d1);
                                let ref_v = if t.z.abs() < 0.85 { DVec3::Z } else { DVec3::X };
                                let bx = safe_norm(t.cross(ref_v));
                                let by = safe_norm(t.cross(bx));
                                let n = 16usize;
                                for k in 0..n {
                                    let a0 = std::f64::consts::TAU * (k as f64) / (n as f64);
                                    let a1 = std::f64::consts::TAU * ((k + 1) as f64) / (n as f64);
                                    ring_segs.push([
                                        p + (bx * a0.cos() + by * a0.sin()) * *radius,
                                        p + (bx * a1.cos() + by * a1.sin()) * *radius,
                                    ]);
                                }
                            }
                            if !ring_segs.is_empty() {
                                dyn_lines.push(DynamicLineBatch {
                                    segments: ring_segs,
                                    model: MAT4_IDENTITY,
                                    color: [0.18, 0.90, 0.94, 0.92],
                                    width_px: 1.9,
                                    depth_test: false,
                                });
                            }
                        }
                    }
                    _ => {}
                }
            }

            // Live 3D Ghost Preview while dragging ExtrudeCurve gizmo arrow!
            if let Some(gd) = &self.gizmo_drag
                && matches!(gd.handle.kind, GizmoKind::ExtrudeCurve)
                && gd.handle.body_id == b.id
                && gd.value > 0.05
            {
                let shift = DVec3::Z * gd.value;
                let mut segs: Vec<[DVec3; 2]> =
                    b.cache.edge_lines.iter().map(|&[p0, p1]| [p0 + shift, p1 + shift]).collect();
                let stride = (b.cache.edge_lines.len() / 8).max(1);
                for (k, &[p0, _]) in b.cache.edge_lines.iter().enumerate() {
                    if k % stride == 0 {
                        segs.push([p0, p0 + shift]);
                    }
                }
                dyn_lines.push(DynamicLineBatch {
                    segments: segs,
                    model: MAT4_IDENTITY,
                    color: [0.20, 0.92, 0.98, 0.95],
                    width_px: 2.2,
                    depth_test: false,
                });
            }

            // Picked edge chain highlight
            if let Some(pe) = &self.picked_edges
                && pe.body_id == b.id
                && !pe.edge_indices.is_empty()
            {
                let mut segs = Vec::with_capacity(pe.edge_indices.len());
                for &ei in &pe.edge_indices {
                    if let Some(em) = b.cache.edges_meta.iter().find(|e| e.edge_index == ei) {
                        segs.push([em.start, em.end]);
                    }
                }
                let bevel_preview = if let Some(m) = &self.modal
                    && let ModalKind::Bevel { value, end_value, .. } = &m.kind
                {
                    Some((*value, *end_value))
                } else if let Some(gd) = &self.gizmo_drag
                    && matches!(gd.handle.kind, GizmoKind::EdgeBevel { .. })
                    && gd.value.abs() >= 0.02
                {
                    Some((gd.value, None))
                } else {
                    None
                };
                let col = if let Some((v, _)) = bevel_preview {
                    if v >= 0.0 { [0.22, 0.90, 1.0, 1.0] } else { [1.0, 0.62, 0.16, 1.0] }
                } else {
                    [1.0, 0.82, 0.20, 1.0]
                };
                dyn_lines.push(DynamicLineBatch {
                    segments: segs,
                    model,
                    color: col,
                    width_px: 3.0,
                    depth_test: false,
                });
                // Live tapered dual tangent rails + circular rolling-ball cross-section ribs during Fillet/Chamfer!
                if let Some((v, end_opt)) = bevel_preview
                    && v.abs() >= 0.02
                {
                    let is_fillet = v >= 0.0;
                    let r0 = v.abs().min(1.8);
                    let r1 = if is_fillet {
                        end_opt.map(|e| e.abs().clamp(0.02, 1.8)).unwrap_or(r0)
                    } else {
                        r0
                    };
                    let body_c = (b.cache.aabb_min + b.cache.aabb_max) * 0.5;
                    let metas: Vec<_> = pe
                        .edge_indices
                        .iter()
                        .filter_map(|&ei| b.cache.edges_meta.iter().find(|e| e.edge_index == ei))
                        .collect();
                    let total_l: f64 = metas.iter().map(|e| e.length.max(1e-5)).sum::<f64>().max(1e-5);
                    let is_closed_loop = metas.len() >= 3
                        && (metas.last().unwrap().end - metas[0].start).length() < 1e-2;
                    let eval_r = |u: f64| -> f64 {
                        if (r1 - r0).abs() <= 1e-4 {
                            r0
                        } else if is_closed_loop {
                            let w = 0.5 * (1.0 - (std::f64::consts::TAU * u.clamp(0.0, 1.0)).cos());
                            r0 + (r1 - r0) * w
                        } else {
                            r0 + (r1 - r0) * u.clamp(0.0, 1.0)
                        }
                    };
                    let mut rail_segs = Vec::with_capacity(metas.len() * 10);
                    let safe_norm = |vec: DVec3| {
                        if vec.length_squared() > 1e-12 { vec.normalize() } else { DVec3::ZERO }
                    };
                    let mut acc_l = 0.0_f64;
                    for em in metas {
                        let u0 = acc_l / total_l;
                        acc_l += em.length.max(1e-5);
                        let u1 = acc_l / total_l;
                        let rs = eval_r(u0);
                        let re = eval_r(u1);
                        let ed = safe_norm(em.end - em.start);
                        let mid = (em.start + em.end) * 0.5;
                        let rad = mid - body_c;
                        let out = safe_norm(rad - ed * rad.dot(ed));
                        let side = safe_norm(ed.cross(out));
                        if out.length_squared() > 0.5 && side.length_squared() > 0.5 {
                            let dir_a = -out * 0.707 + side * 0.707;
                            let dir_b = -out * 0.707 - side * 0.707;
                            rail_segs.push([em.start + dir_a * rs, em.end + dir_a * re]);
                            rail_segs.push([em.start + dir_b * rs, em.end + dir_b * re]);
                            // Intermediate circular arc / chamfer bevel cross-section ribs
                            let rib_ts: &[f64] = if em.length > 0.8 { &[0.2, 0.5, 0.8] } else { &[0.5] };
                            for &t in rib_ts {
                                let p_edge = em.start + (em.end - em.start) * t;
                                let rt = rs + (re - rs) * t;
                                let pa = p_edge + dir_a * rt;
                                let pb = p_edge + dir_b * rt;
                                if is_fillet {
                                    let p_mid = p_edge - out * (rt * 0.414);
                                    let p_q1 = (pa + p_mid) * 0.5 + out * (rt * 0.05);
                                    let p_q2 = (pb + p_mid) * 0.5 + out * (rt * 0.05);
                                    rail_segs.push([pa, p_q1]);
                                    rail_segs.push([p_q1, p_mid]);
                                    rail_segs.push([p_mid, p_q2]);
                                    rail_segs.push([p_q2, pb]);
                                } else {
                                    rail_segs.push([pa, pb]);
                                }
                            }
                        }
                    }
                    if !rail_segs.is_empty() {
                        dyn_lines.push(DynamicLineBatch {
                            segments: rail_segs,
                            model,
                            color: [col[0], col[1], col[2], 0.84],
                            width_px: 1.9,
                            depth_test: false,
                        });
                    }
                }
            }

            // Pulsing red visual failure highlight
            if let Some(ff) = &self.fail_flash
                && ff.body_id == b.id
            {
                let pulse = 0.55 + 0.45 * (elapsed * 18.0).sin();
                if !ff.edges.is_empty() {
                    let segs: Vec<[DVec3; 2]> = ff
                        .edges
                        .iter()
                        .filter_map(|&ei| b.cache.edges_meta.iter().find(|e| e.edge_index == ei))
                        .map(|e| [e.start, e.end])
                        .collect();
                    dyn_lines.push(DynamicLineBatch {
                        segments: segs,
                        model,
                        color: [1.0, 0.18, 0.24, pulse],
                        width_px: 3.5,
                        depth_test: false,
                    });
                }
                if let Some(fi) = ff.face
                    && let Some(fm) = b.cache.faces_meta.iter().find(|f| f.face_index == fi)
                {
                    dyn_lines.push(DynamicLineBatch {
                        segments: fm.boundary_segments.clone(),
                        model,
                        color: [1.0, 0.18, 0.24, pulse],
                        width_px: 3.5,
                        depth_test: false,
                    });
                }
            }
        }

        // Live Modal Axis Guideline & CV Displacement Vector
        if let Some(m) = &self.modal {
            let (pivot_opt, axis_opt) = match &m.kind {
                ModalKind::Move { pivot, axis, .. }
                | ModalKind::MoveCv { pivot, axis, .. }
                | ModalKind::Rotate { pivot, axis, .. }
                | ModalKind::Scale { pivot, axis, .. } => (Some(*pivot), Some(*axis)),
                _ => (None, None),
            };
            if let (Some(p), Some(ax)) = (pivot_opt, axis_opt) {
                let axis_vec = match ax {
                    ModalAxis::X => Some((DVec3::X, [0.98, 0.34, 0.38, 0.85])),
                    ModalAxis::Y => Some((DVec3::Y, [0.24, 0.92, 0.52, 0.85])),
                    ModalAxis::Z => Some((DVec3::Z, [0.28, 0.68, 1.00, 0.88])),
                    _ => None,
                };
                if let Some((av, col)) = axis_vec {
                    dyn_lines.push(DynamicLineBatch {
                        segments: vec![[p - av * 25.0, p + av * 25.0]],
                        model: MAT4_IDENTITY,
                        color: col,
                        width_px: 1.8,
                        depth_test: false,
                    });
                }
            }
            if let ModalKind::MoveCv { pivot, vec, .. } = &m.kind {
                dyn_lines.push(DynamicLineBatch {
                    segments: vec![[*pivot, *pivot + *vec]],
                    model: MAT4_IDENTITY,
                    color: [0.22, 0.94, 0.98, 1.0],
                    width_px: 2.5,
                    depth_test: false,
                });
            }
        }

        // Picked CV(s) glowing golden dots
        if let Some(cv) = &self.picked_cv {
            let shift = if let Some(m) = &self.modal
                && let ModalKind::MoveCv { vec, .. } = &m.kind
            {
                *vec
            } else {
                DVec3::ZERO
            };
            let pts: Vec<DVec3> = cv.all_points().into_iter().map(|p| p + shift).collect();
            dyn_points.push(DynamicPointBatch {
                points: pts,
                color: [1.0, 0.85, 0.22, 1.0],
                size_px: 13.5,
            });
        }

        // Subtle 3D reference guideline while actively dragging a Gizmo handle
        // (The modern anti-aliased vector 3D gizmo itself is painted cleanly in `paint_live_viewport_hud`.)
        if let Some(gd) = &self.gizmo_drag {
            match &gd.handle.kind {
                GizmoKind::TranslateAxis | GizmoKind::TranslatePlane { .. }
                    if gd.delta_vec.length() > 1e-4 =>
                {
                    dyn_lines.push(DynamicLineBatch {
                        segments: vec![[gd.handle.origin, gd.handle.origin + gd.delta_vec]],
                        model: MAT4_IDENTITY,
                        color: [0.22, 0.94, 0.98, 0.92],
                        width_px: 2.0,
                        depth_test: false,
                    });
                }
                GizmoKind::RotateRing { .. } => {
                    let ax = gd.handle.axis;
                    let p = gd.handle.origin;
                    dyn_lines.push(DynamicLineBatch {
                        segments: vec![[p - ax * 12.0, p + ax * 12.0]],
                        model: MAT4_IDENTITY,
                        color: [gd.handle.color[0], gd.handle.color[1], gd.handle.color[2], 0.55],
                        width_px: 1.5,
                        depth_test: false,
                    });
                }
                _ => {}
            }
        }

        // Live 3D Engineering Workbench Overlays (CAM playback + spindle marker, 3D Print layers + nozzle,
        // Shaded FEA/Thermal contour meshes, Real-Scene Assembly Explode/BVH/Mates, Principal Axes, Distance & Mold)
        let mut dyn_color_tris = Vec::new();
        self.eng.emit_3d_overlays(
            &self.doc,
            &mut dyn_color_tris,
            &mut dyn_lines,
            &mut dyn_points,
            elapsed,
        );

        if self.create_tool == Some(CreateTool::Evaluate) {
            self.eng.evaluate.emit_3d_overlays(self.doc_rev, &mut dyn_lines, &mut dyn_points);
        }

        if self.create_tool.is_some_and(|t| t.picks_bodies() && t != CreateTool::Evaluate) {
            self.surface_preview.emit(self.doc_rev, &mut dyn_color_tris, &mut dyn_lines);
        }

        // Live 3D Section Cutaway Plane: Solid Cross-Section Caps, 45° ANSI Hatching, Contour Rim & 3D Frame
        if self.section_axis != 0 {
            let sec = crate::workbenches::compute_live_section_data(
                &self.doc,
                self.section_axis,
                f64::from(self.section_pos),
                self.section_sign,
            );
            self.live_section_area = sec.total_area;
            if !sec.cap_tris.is_empty() {
                dyn_color_tris.extend(sec.cap_tris);
            }
            if !sec.hatch_segs.is_empty() {
                dyn_lines.push(DynamicLineBatch {
                    segments: sec.hatch_segs,
                    model: MAT4_IDENTITY,
                    color: [0.24, 0.10, 0.02, 0.58],
                    width_px: 1.15,
                    depth_test: true,
                });
            }
            if !sec.contour_segs.is_empty() {
                dyn_lines.push(DynamicLineBatch {
                    segments: sec.contour_segs,
                    model: MAT4_IDENTITY,
                    color: [1.0, 0.56, 0.16, 1.0],
                    width_px: 2.5,
                    depth_test: false,
                });
            }
            if let Some((center, _normal, u_ax, v_ax, hu, hv)) = self.section_plane_frame() {
                let c0 = center - u_ax * hu - v_ax * hv;
                let c1 = center + u_ax * hu - v_ax * hv;
                let c2 = center + u_ax * hu + v_ax * hv;
                let c3 = center - u_ax * hu + v_ax * hv;
                dyn_lines.push(DynamicLineBatch {
                    segments: vec![[c0, c1], [c1, c2], [c2, c3], [c3, c0]],
                    model: MAT4_IDENTITY,
                    color: [1.0, 0.58, 0.18, 0.52],
                    width_px: 1.4,
                    depth_test: true,
                });
            }
        } else {
            self.live_section_area = 0.0;
        }

        // Interactive 3D Measure / Caliper Tool beams, ΔX/ΔY/ΔZ legs & snap dots
        self.measure.emit_3d_overlays(&mut dyn_lines, &mut dyn_points);

        // Live 3D Hover Pre-Selection Highlight (Edge / Face / Body)
        self.append_hover_preselect(&mut dyn_lines);

        // Live 3D Wireframe Ghost Preview for active Create / Modify Tools (Box, Cyl, Sphere, Cut, Mirror, Array)
        self.append_tool_ghost_preview(&mut dyn_lines);

        // Compute soft ground contact shadow footprint on z = 0 from visible scene bodies
        let mut s_mn = DVec3::splat(f64::INFINITY);
        let mut s_mx = DVec3::splat(f64::NEG_INFINITY);
        let mut s_any = false;
        for b in &self.doc.bodies {
            if b.visible && (!b.cache.positions.is_empty() || !b.cache.edge_lines.is_empty()) {
                s_any = true;
                s_mn = DVec3::new(s_mn.x.min(b.cache.aabb_min.x), s_mn.y.min(b.cache.aabb_min.y), s_mn.z.min(b.cache.aabb_min.z));
                s_mx = DVec3::new(s_mx.x.max(b.cache.aabb_max.x), s_mx.y.max(b.cache.aabb_max.y), s_mx.z.max(b.cache.aabb_max.z));
            }
        }
        let shadow_disk = if s_any {
            let cx = 0.5 * (s_mn.x + s_mx.x);
            let cy = 0.5 * (s_mn.y + s_mx.y);
            let rad = (0.5 * (s_mx.x - s_mn.x).hypot(s_mx.y - s_mn.y)).max(1.2) * 1.45;
            let strength = match self.theme().mode {
                ThemeMode::Dark => 0.34,
                ThemeMode::Light => 0.16,
            };
            [cx as f32, cy as f32, rad as f32, strength]
        } else {
            [0.0, 0.0, 1.0, 0.0]
        };

        ViewportFrame {
            doc_rev: self.doc_rev,
            uploads: self.cached_uploads.clone(),
            vp,
            eye: [basis.eye.x as f32, basis.eye.y as f32, basis.eye.z as f32],
            shader_mode: self.shader_mode,
            rep_mode,
            xray,
            mat_tint: self.mat_tint,
            clip_axis: self.section_axis,
            clip_pos: self.section_pos,
            clip_sign: self.section_sign,
            draft_min_deg: self.eng.inspect.min_draft_deg as f32,
            zebra_freq: self.eng.class_a.zebra_freq,
            zebra_angle_deg: self.eng.class_a.effective_zebra_angle(elapsed),
            curv_gain: self.eng.class_a.curv_gain,
            isophote_freq: self.eng.class_a.isophote_freq,
            backdrop_center: theme.viewport_center,
            backdrop_edge: theme.viewport_edge,
            grid_color: theme.grid_col,
            shadow_disk,
            bodies,
            dyn_color_tris,
            dyn_lines,
            dyn_points,
        }
    }

    fn append_hover_preselect(&self, dyn_lines: &mut Vec<DynamicLineBatch>) {
        if self.modal.is_some() || self.sketch.open {
            return;
        }
        if let Some((bid, eidx)) = self.hover_edge
            && let Some(b) = self.doc.bodies.iter().find(|x| x.id == bid)
            && let Some(em) = b.cache.edges_meta.iter().find(|e| e.edge_index == eidx)
        {
            dyn_lines.push(DynamicLineBatch {
                segments: vec![[em.start, em.end]],
                model: self.body_model_matrix(bid),
                color: [1.0, 0.90, 0.35, 0.92],
                width_px: 3.0,
                depth_test: false,
            });
            return;
        }
        if let Some((bid, fidx)) = self.hover_face
            && let Some(b) = self.doc.bodies.iter().find(|x| x.id == bid)
            && let Some(fm) = b.cache.faces_meta.iter().find(|f| f.face_index == fidx)
            && !fm.boundary_segments.is_empty()
        {
            dyn_lines.push(DynamicLineBatch {
                segments: fm.boundary_segments.clone(),
                model: self.body_model_matrix(bid),
                color: [0.30, 0.92, 1.0, 0.85],
                width_px: 2.4,
                depth_test: false,
            });
            return;
        }
        if let Some(bid) = self.hover_body_id
            && !self.selected_ids.contains(&bid)
            && let Some(b) = self.doc.bodies.iter().find(|x| x.id == bid)
            && b.visible
        {
            let mn = b.cache.aabb_min;
            let mx = b.cache.aabb_max;
            let d = (mx - mn) * 0.16;
            let mut segs = Vec::with_capacity(24);
            for (cx, sx) in [(mn.x, d.x), (mx.x, -d.x)] {
                for (cy, sy) in [(mn.y, d.y), (mx.y, -d.y)] {
                    for (cz, sz) in [(mn.z, d.z), (mx.z, -d.z)] {
                        let c = DVec3::new(cx, cy, cz);
                        segs.push([c, c + DVec3::new(sx, 0.0, 0.0)]);
                        segs.push([c, c + DVec3::new(0.0, sy, 0.0)]);
                        segs.push([c, c + DVec3::new(0.0, 0.0, sz)]);
                    }
                }
            }
            dyn_lines.push(DynamicLineBatch {
                segments: segs,
                model: self.body_model_matrix(bid),
                color: [0.34, 0.82, 1.0, 0.65],
                width_px: 1.7,
                depth_test: true,
            });
        }
    }

    fn append_tool_ghost_preview(&self, dyn_lines: &mut Vec<DynamicLineBatch>) {
        let Some(tool) = self.create_tool else {
            return;
        };
        let ghost_cyan = [0.20, 0.92, 0.96, 0.84];
        let ghost_orange = [1.0, 0.62, 0.18, 0.88];
        let push_box_wire = |segs: &mut Vec<[DVec3; 2]>, mn: DVec3, mx: DVec3| {
            let c = [
                DVec3::new(mn.x, mn.y, mn.z),
                DVec3::new(mx.x, mn.y, mn.z),
                DVec3::new(mx.x, mx.y, mn.z),
                DVec3::new(mn.x, mx.y, mn.z),
                DVec3::new(mn.x, mn.y, mx.z),
                DVec3::new(mx.x, mn.y, mx.z),
                DVec3::new(mx.x, mx.y, mx.z),
                DVec3::new(mn.x, mx.y, mx.z),
            ];
            for (i, j) in [
                (0, 1), (1, 2), (2, 3), (3, 0),
                (4, 5), (5, 6), (6, 7), (7, 4),
                (0, 4), (1, 5), (2, 6), (3, 7),
            ] {
                segs.push([c[i], c[j]]);
            }
        };

        match tool {
            CreateTool::Box => {
                let mut segs = Vec::with_capacity(12);
                let mn = DVec3::new(
                    self.params.pos_x - self.params.box_w * 0.5,
                    self.params.pos_y - self.params.box_d * 0.5,
                    self.params.pos_z,
                );
                let mx = DVec3::new(
                    self.params.pos_x + self.params.box_w * 0.5,
                    self.params.pos_y + self.params.box_d * 0.5,
                    self.params.pos_z + self.params.box_h,
                );
                push_box_wire(&mut segs, mn, mx);
                dyn_lines.push(DynamicLineBatch {
                    segments: segs,
                    model: MAT4_IDENTITY,
                    color: ghost_cyan,
                    width_px: 2.0,
                    depth_test: true,
                });
            }
            CreateTool::Cylinder => {
                let mut segs = Vec::with_capacity(56);
                let n = 24usize;
                let r = self.params.cyl_r;
                let h = self.params.cyl_h;
                let (cx, cy, cz) = (self.params.pos_x, self.params.pos_y, self.params.pos_z);
                for k in 0..n {
                    let a0 = std::f64::consts::TAU * (k as f64) / (n as f64);
                    let a1 = std::f64::consts::TAU * ((k + 1) as f64) / (n as f64);
                    let b0 = DVec3::new(cx + r * a0.cos(), cy + r * a0.sin(), cz);
                    let b1 = DVec3::new(cx + r * a1.cos(), cy + r * a1.sin(), cz);
                    let t0 = b0 + DVec3::Z * h;
                    let t1 = b1 + DVec3::Z * h;
                    segs.push([b0, b1]);
                    segs.push([t0, t1]);
                    if k % 6 == 0 {
                        segs.push([b0, t0]);
                    }
                }
                dyn_lines.push(DynamicLineBatch {
                    segments: segs,
                    model: MAT4_IDENTITY,
                    color: ghost_cyan,
                    width_px: 2.0,
                    depth_test: true,
                });
            }
            CreateTool::Sphere => {
                let mut segs = Vec::with_capacity(96);
                let n = 28usize;
                let r = self.params.sph_r;
                let c = DVec3::new(self.params.pos_x, self.params.pos_y, self.params.pos_z.max(r));
                for k in 0..n {
                    let a0 = std::f64::consts::TAU * (k as f64) / (n as f64);
                    let a1 = std::f64::consts::TAU * ((k + 1) as f64) / (n as f64);
                    segs.push([
                        c + DVec3::new(r * a0.cos(), r * a0.sin(), 0.0),
                        c + DVec3::new(r * a1.cos(), r * a1.sin(), 0.0),
                    ]);
                    segs.push([
                        c + DVec3::new(r * a0.cos(), 0.0, r * a0.sin()),
                        c + DVec3::new(r * a1.cos(), 0.0, r * a1.sin()),
                    ]);
                    segs.push([
                        c + DVec3::new(0.0, r * a0.cos(), r * a0.sin()),
                        c + DVec3::new(0.0, r * a1.cos(), r * a1.sin()),
                    ]);
                }
                dyn_lines.push(DynamicLineBatch {
                    segments: segs,
                    model: MAT4_IDENTITY,
                    color: ghost_cyan,
                    width_px: 1.9,
                    depth_test: true,
                });
            }
            CreateTool::PlaneCut | CreateTool::Mirror => {
                let is_mirror = tool == CreateTool::Mirror;
                let (origin, u, v) = if is_mirror {
                    match self.params.mirror_plane.as_str() {
                        "xz" => (DVec3::ZERO, DVec3::X, DVec3::Z),
                        "xy" => (DVec3::ZERO, DVec3::X, DVec3::Y),
                        _ => (DVec3::ZERO, DVec3::Y, DVec3::Z),
                    }
                } else {
                    let c = self.compute_selection_pivot(&self.selected_ids);
                    match self.params.plane_cut_axis.as_str() {
                        "y" => (c, DVec3::X, DVec3::Z),
                        "z" => (c, DVec3::X, DVec3::Y),
                        _ => (c, DVec3::Y, DVec3::Z),
                    }
                };
                let s = 3.2;
                let mut segs = Vec::with_capacity(14);
                for i in -2..=2 {
                    let fi = f64::from(i) * (s * 0.5);
                    segs.push([origin + u * fi - v * s, origin + u * fi + v * s]);
                    segs.push([origin - u * s + v * fi, origin + u * s + v * fi]);
                }
                dyn_lines.push(DynamicLineBatch {
                    segments: segs,
                    model: MAT4_IDENTITY,
                    color: if is_mirror { ghost_cyan } else { ghost_orange },
                    width_px: 2.0,
                    depth_test: false,
                });
            }
            CreateTool::Array => {
                if let Some(&bid) = self.selected_ids.first()
                    && let Some(b) = self.doc.bodies.iter().find(|x| x.id == bid)
                {
                    let count = self.params.array_count.clamp(2, 16);
                    let mut segs = Vec::new();
                    let mn = b.cache.aabb_min;
                    let mx = b.cache.aabb_max;
                    let cen = (mn + mx) * 0.5;
                    let half = (mx - mn) * 0.5;
                    for k in 1..count {
                        let off = if self.params.array_radial {
                            let ang = std::f64::consts::TAU * (k as f64) / (count as f64);
                            let r = cen.x.hypot(cen.y).max(self.params.array_step * 0.5);
                            let base_a = cen.y.atan2(cen.x);
                            DVec3::new(r * (base_a + ang).cos(), r * (base_a + ang).sin(), cen.z) - cen
                        } else {
                            DVec3::new(self.params.array_step * (k as f64), 0.0, 0.0)
                        };
                        push_box_wire(&mut segs, cen + off - half, cen + off + half);
                    }
                    if !segs.is_empty() {
                        dyn_lines.push(DynamicLineBatch {
                            segments: segs,
                            model: MAT4_IDENTITY,
                            color: ghost_cyan,
                            width_px: 1.6,
                            depth_test: true,
                        });
                    }
                }
            }
            CreateTool::HoleWizard => {
                if let Some((_bid, _fidx, origin, u_ax, v_ax, normal, through_d)) = self.active_hole_frame() {
                    let drill_dir = -normal;
                    let eff_d = if self.params.hole_through_all {
                        through_d
                    } else {
                        self.params.hole_depth.clamp(0.05, 50.0)
                    };
                    let r_bore = (self.params.hole_diameter * 0.5).max(0.04);
                    let mut segs: Vec<[DVec3; 2]> = Vec::with_capacity(96);
                    let push_ring = |segs: &mut Vec<[DVec3; 2]>, center: DVec3, r: f64| {
                        let n = 28usize;
                        for k in 0..n {
                            let a0 = std::f64::consts::TAU * (k as f64) / (n as f64);
                            let a1 = std::f64::consts::TAU * ((k + 1) as f64) / (n as f64);
                            segs.push([
                                center + (u_ax * a0.cos() + v_ax * a0.sin()) * r,
                                center + (u_ax * a1.cos() + v_ax * a1.sin()) * r,
                            ]);
                        }
                    };
                    let top_off = origin + normal * 0.004;
                    let bot_c = origin + drill_dir * eff_d;
                    push_ring(&mut segs, bot_c, r_bore);
                    match self.params.hole_type.as_str() {
                        "counterbore" => {
                            let r_cb = (self.params.hole_cbore_d * 0.5).max(r_bore + 0.04);
                            let d_cb = self.params.hole_cbore_depth.clamp(0.03, (eff_d - 0.03).max(0.04));
                            let step_c = origin + drill_dir * d_cb;
                            push_ring(&mut segs, top_off, r_cb);
                            push_ring(&mut segs, step_c, r_cb);
                            push_ring(&mut segs, step_c, r_bore);
                            for k in 0..4 {
                                let ang = std::f64::consts::FRAC_PI_2 * (k as f64);
                                let dir_r = u_ax * ang.cos() + v_ax * ang.sin();
                                segs.push([top_off + dir_r * r_cb, step_c + dir_r * r_cb]);
                                segs.push([step_c + dir_r * r_bore, bot_c + dir_r * r_bore]);
                            }
                        }
                        "countersink" => {
                            let r_cs = (self.params.hole_csink_d * 0.5).max(r_bore + 0.04);
                            let half_rad = (self.params.hole_csink_angle.clamp(30.0, 150.0) * 0.5).to_radians();
                            let d_cone = ((r_cs - r_bore) / half_rad.tan()).clamp(0.02, (eff_d - 0.03).max(0.03));
                            let cone_c = origin + drill_dir * d_cone;
                            push_ring(&mut segs, top_off, r_cs);
                            push_ring(&mut segs, cone_c, r_bore);
                            for k in 0..6 {
                                let ang = std::f64::consts::TAU * (k as f64) / 6.0;
                                let dir_r = u_ax * ang.cos() + v_ax * ang.sin();
                                segs.push([top_off + dir_r * r_cs, cone_c + dir_r * r_bore]);
                                segs.push([cone_c + dir_r * r_bore, bot_c + dir_r * r_bore]);
                            }
                        }
                        _ => {
                            push_ring(&mut segs, top_off, r_bore);
                            for k in 0..4 {
                                let ang = std::f64::consts::FRAC_PI_2 * (k as f64);
                                let dir_r = u_ax * ang.cos() + v_ax * ang.sin();
                                segs.push([top_off + dir_r * r_bore, bot_c + dir_r * r_bore]);
                            }
                        }
                    }
                    let ch = (r_bore * 1.45).max(0.25);
                    segs.push([top_off - u_ax * ch, top_off + u_ax * ch]);
                    segs.push([top_off - v_ax * ch, top_off + v_ax * ch]);
                    segs.push([origin + normal * 0.18, bot_c + drill_dir * 0.10]);
                    dyn_lines.push(DynamicLineBatch {
                        segments: segs,
                        model: MAT4_IDENTITY,
                        color: ghost_orange,
                        width_px: 2.2,
                        depth_test: false,
                    });
                }
            }
            _ => {}
        }
    }

    // ===================== Viewport Pointer Interaction & Modal Mouse Driving =====================

    fn handle_viewport_input(&mut self, ctx: &egui::Context, rect: Rect, resp: &egui::Response) {
        if let Some(pos) = ctx.pointer_hover_pos() {
            self.last_pointer = pos;
        }
        // Prevent clicks, drags, or scroll wheels from leaking into the 3D scene behind modal overlays
        if self.palette_open
            || self.pie_open
            || self.eng.shortcuts_open
            || self.eng.about_open
            || self.pending_close_tab.is_some()
        {
            return;
        }
        let mods = ctx.input(|i| i.modifiers);
        let ptr_pos = ctx.pointer_interact_pos().or_else(|| ctx.pointer_hover_pos());

        // Middle-Mouse Double-Click -> universal CAD Zoom-to-Fit
        if resp.double_clicked_by(egui::PointerButton::Middle) {
            self.cam.frame_scene_animated(&self.doc, &self.selected_ids);
            return;
        }

        // Scroll wheel zooms smoothly when hovering viewport
        if resp.hovered() {
            let scroll_y = ctx.input(|i| i.smooth_scroll_delta.y);
            if scroll_y.abs() > 0.01 {
                self.cam.zoom(scroll_y);
            }
        }

        // Active On-Viewport 2D Sketch Mode: RMB/MMB pan & orbit, LMB draws/selects/drags on sketch plane!
        if self.sketch.open {
            if resp.dragged_by(egui::PointerButton::Secondary)
                || (resp.dragged_by(egui::PointerButton::Middle) && mods.shift)
                || (resp.dragged_by(egui::PointerButton::Primary) && mods.alt)
            {
                let d = resp.drag_delta();
                self.cam.pan(d.x, d.y);
            } else if resp.dragged_by(egui::PointerButton::Middle) {
                let d = resp.drag_delta();
                self.cam.orbit(d.x, d.y);
            }
            self.sketch
                .handle_viewport_interaction(ctx, &self.doc, &self.cam, &self.last_vp, rect, resp);
            return;
        }

        // Active Modal Command: live mouse driving + LMB/RMB tap confirms!
        if self.modal.is_some() {
            let dragging_cam = resp.dragged_by(egui::PointerButton::Secondary)
                || resp.dragged_by(egui::PointerButton::Middle);
            if dragging_cam {
                let d = resp.drag_delta();
                if resp.dragged_by(egui::PointerButton::Secondary) || mods.shift {
                    self.cam.pan(d.x, d.y);
                } else {
                    self.cam.orbit(d.x, d.y);
                }
            } else if resp.hovered()
                && !ctx.egui_wants_keyboard_input()
                && ctx.input(|i| i.pointer.delta() != Vec2::ZERO)
                && let Some(pos) = ptr_pos
            {
                self.drive_modal_with_pointer(pos, mods.shift);
            }
            if resp.clicked_by(egui::PointerButton::Primary)
                || resp.clicked_by(egui::PointerButton::Secondary)
            {
                self.confirm_modal();
            }
            return;
        }

        // Interactive 3D Measure / Caliper Mode (`M`): smart 3D snap + 2-click distance pin
        if self.measure.active {
            if resp.dragged() {
                let d = resp.drag_delta();
                if resp.dragged_by(egui::PointerButton::Secondary)
                    || (resp.dragged_by(egui::PointerButton::Middle) && mods.shift)
                    || (resp.dragged_by(egui::PointerButton::Primary) && mods.alt)
                {
                    self.cam.pan(d.x, d.y);
                } else if resp.dragged_by(egui::PointerButton::Middle) {
                    self.cam.orbit(d.x, d.y);
                }
                return;
            }
            if resp.hovered()
                && let Some(pos) = ptr_pos
            {
                ctx.set_cursor_icon(egui::CursorIcon::Crosshair);
                self.measure.hover = snap_measure_point(&self.doc, &self.cam, &self.last_vp, rect, pos);
                if resp.clicked_by(egui::PointerButton::Primary)
                    && let Some(pt) = self.measure.hover
                {
                    if let Some(entry) = self.measure.click_point(pt) {
                        let u = self.eng.unit;
                        self.set_toast(
                            format!(
                                "Measured {:.2} {} (ΔX {:+.2}, ΔY {:+.2}, ΔZ {:+.2})",
                                entry.distance() * u.factor(),
                                u.suffix(),
                                entry.delta().x * u.factor(),
                                entry.delta().y * u.factor(),
                                entry.delta().z * u.factor()
                            ),
                            false,
                        );
                    } else {
                        self.set_toast(
                            format!("Caliper Point A snapped ({}) — click Point B", pt.kind.label()),
                            false,
                        );
                    }
                } else if resp.clicked_by(egui::PointerButton::Secondary) {
                    if self.measure.first.is_some() {
                        self.measure.first = None;
                    } else {
                        self.measure.active = false;
                        self.measure.hover = None;
                    }
                }
            }
            return;
        }

        // Active Click-to-Place Mode for Box / Cylinder / Sphere (with live 3D Object Snap!)
        if self.place_on_canvas
            && matches!(
                self.create_tool,
                Some(CreateTool::Box | CreateTool::Cylinder | CreateTool::Sphere)
            )
        {
            if resp.dragged_by(egui::PointerButton::Secondary)
                || (resp.dragged_by(egui::PointerButton::Middle) && mods.shift)
                || (resp.dragged_by(egui::PointerButton::Primary) && mods.alt && mods.shift)
            {
                let d = resp.drag_delta();
                self.cam.pan(d.x, d.y);
                return;
            } else if resp.dragged_by(egui::PointerButton::Middle)
                || (resp.dragged_by(egui::PointerButton::Primary) && mods.alt)
            {
                let d = resp.drag_delta();
                self.cam.orbit(d.x, d.y);
                return;
            }
            if resp.hovered()
                && let Some(pos) = ptr_pos
            {
                ctx.set_cursor_icon(egui::CursorIcon::Crosshair);
                let snapped = snap_3d_object_point(
                    &self.doc,
                    &self.cam,
                    &self.last_vp,
                    rect,
                    pos,
                    &self.snap,
                    None,
                )
                .or_else(|| {
                    let (ro, rd) = self.cam.ray(rect, pos);
                    if rd.z.abs() > 1e-6 {
                        let t = -ro.z / rd.z;
                        if t > 0.0 && t < 1e4 {
                            let p = ro + rd * t;
                            return Some(MeasurePoint {
                                pos: DVec3::new(p.x, p.y, 0.0),
                                kind: crate::measure::MeasureSnapKind::Grid,
                                body_id: None,
                            });
                        }
                    }
                    None
                });
                self.active_snap_pt = snapped;
                if let Some(pt) = snapped {
                    self.params.pos_x = pt.pos.x;
                    self.params.pos_y = pt.pos.y;
                    self.params.pos_z = pt.pos.z;
                }
                if resp.clicked_by(egui::PointerButton::Primary) {
                    self.apply_quick_create_tool();
                    if !mods.shift {
                        self.place_on_canvas = false;
                        self.active_snap_pt = None;
                    }
                } else if resp.clicked_by(egui::PointerButton::Secondary) {
                    self.place_on_canvas = false;
                    self.active_snap_pt = None;
                }
            }
            return;
        }

        // 1. Multi-Mode 3D Gizmo Drag Start (prioritized on LMB drag unless Box-Select lock `V`/`Ctrl` is active)
        if !self.box_select_mode
            && !mods.ctrl
            && !mods.alt
            && self.marquee_drag.is_none()
            && resp.drag_started_by(egui::PointerButton::Primary)
            && let Some(pos) = ptr_pos
        {
            let handles = self.active_gizmo_handles();
            if let Some(gh) = pick_gizmo(&handles, &self.last_vp, rect, pos)
                && let Some((p0, _)) = project_to_screen(gh.origin, &self.last_vp, rect)
            {
                let screen_axis =
                    if let Some((p1, _)) = project_to_screen(gh.origin + gh.axis, &self.last_vp, rect)
                    {
                        let v = p1 - p0;
                        let l2 = v.length_sq().max(1.0);
                        v / l2
                    } else {
                        Vec2::new(0.01, 0.0)
                    };
                let start_angle_rad = f64::from((pos.y - p0.y).atan2(pos.x - p0.x));
                let init_val = match gh.kind {
                    GizmoKind::ScaleAxis | GizmoKind::ScaleUniform { .. } => 1.0,
                    GizmoKind::HoleDepth => self.params.hole_depth,
                    GizmoKind::HoleDiameter => self.params.hole_diameter,
                    GizmoKind::SectionPlane { .. } => f64::from(self.section_pos),
                    _ => 0.0,
                };
                self.gizmo_drag = Some(GizmoDrag {
                    handle: gh,
                    start_pos: pos,
                    screen_axis,
                    start_angle_rad,
                    start_value: init_val,
                    value: init_val,
                    delta_vec: DVec3::ZERO,
                    snap_hit: None,
                });
            }
        }

        // 2. Direct LMB Drag -> Window (L->R) / Crossing (R->L) Marquee Box Selection!
        if self.gizmo_drag.is_none()
            && !mods.alt
            && (resp.drag_started_by(egui::PointerButton::Primary)
                || (self.marquee_drag.is_none() && resp.dragged_by(egui::PointerButton::Primary)))
            && let Some(pos) = ptr_pos
        {
            self.open_popover = None;
            self.open_ribbon_group = None;
            self.context_menu_pos = None;
            let start = ctx.input(|i| i.pointer.press_origin()).unwrap_or(pos);
            self.marquee_drag = Some((start, pos));
        }
        if let Some((_start, end)) = &mut self.marquee_drag {
            if let Some(pos) = ptr_pos {
                *end = pos;
            }
            if resp.drag_stopped() {
                let (a, b) = self.marquee_drag.take().unwrap();
                if (b - a).length() >= 4.0 {
                    self.apply_3d_marquee_selection(rect, a, b, mods.shift);
                    return;
                } else if !resp.clicked_by(egui::PointerButton::Primary) {
                    self.handle_viewport_click(rect, b, mods.shift);
                    return;
                }
            } else {
                return;
            }
        }

        // 3. Active Multi-Mode 3D Gizmo Drag Update / Commit
        if self.gizmo_drag.is_some() {
            let mut live_msg: Option<String> = None;
            let mut live_snap: Option<MeasurePoint> = None;
            if let Some(pos) = ptr_pos {
                let u_scale = self.eng.unit.factor();
                let u_lbl = self.eng.unit.suffix();
                // Resolve optional 3D object snap against OTHER bodies before mutating gizmo_drag
                let exclude_id = self.gizmo_drag.as_ref().map(|g| g.handle.body_id);
                let obj_snap = if self.snap.enabled
                    && matches!(
                        self.gizmo_drag.as_ref().map(|g| &g.handle.kind),
                        Some(GizmoKind::TranslateAxis | GizmoKind::TranslatePlane { .. })
                    ) {
                    snap_3d_object_point(
                        &self.doc,
                        &self.cam,
                        &self.last_vp,
                        rect,
                        pos,
                        &self.snap,
                        exclude_id,
                    )
                    .filter(|s| {
                        matches!(
                            s.kind,
                            crate::measure::MeasureSnapKind::Vertex
                                | crate::measure::MeasureSnapKind::EdgeMidpoint
                                | crate::measure::MeasureSnapKind::FaceCenter
                        )
                    })
                } else {
                    None
                };

                let cam_basis = self.cam.basis();
                let (ro, rd) = self.cam.ray(rect, pos);
                let (ro0, rd0) = if let Some(gd) = &self.gizmo_drag {
                    self.cam.ray(rect, gd.start_pos)
                } else {
                    (ro, rd)
                };
                let origin_screen = self
                    .gizmo_drag
                    .as_ref()
                    .and_then(|gd| project_to_screen(gd.handle.origin, &self.last_vp, rect))
                    .map(|(p, _)| p);

                if let Some(gd) = &mut self.gizmo_drag {
                    let d = pos - gd.start_pos;
                    gd.snap_hit = None;
                    match &gd.handle.kind {
                        GizmoKind::TranslateAxis => {
                            if let Some(sp) = obj_snap {
                                gd.value = (sp.pos - gd.handle.origin).dot(gd.handle.axis);
                                gd.delta_vec = gd.handle.axis * gd.value;
                                gd.snap_hit = Some(sp);
                                live_snap = Some(sp);
                            } else {
                                let raw = f64::from(d.x * gd.screen_axis.x + d.y * gd.screen_axis.y);
                                gd.value = self.snap.quantize_linear(raw, mods.shift);
                                gd.delta_vec = gd.handle.axis * gd.value;
                            }
                            live_msg = Some(format!(
                                "Drag Move {}: {:+.2} {u_lbl}",
                                gd.handle.axis_name,
                                gd.value * u_scale
                            ));
                        }
                        GizmoKind::TranslatePlane { axis_u, axis_v, .. } => {
                            let n = gd.handle.axis;
                            if let Some(sp) = obj_snap {
                                let rel = sp.pos - gd.handle.origin;
                                let du = rel.dot(*axis_u);
                                let dv = rel.dot(*axis_v);
                                gd.delta_vec = *axis_u * du + *axis_v * dv;
                                gd.value = gd.delta_vec.length();
                                gd.snap_hit = Some(sp);
                                live_snap = Some(sp);
                            } else {
                                let denom = rd.dot(n);
                                let denom0 = rd0.dot(n);
                                if denom.abs() > 1e-5 && denom0.abs() > 1e-5 {
                                    let t = (gd.handle.origin - ro).dot(n) / denom;
                                    let t0 = (gd.handle.origin - ro0).dot(n) / denom0;
                                    if t > 0.0 && t0 > 0.0 && t < 1e4 && t0 < 1e4 {
                                        let diff = (ro + rd * t) - (ro0 + rd0 * t0);
                                        let du = self.snap.quantize_linear(diff.dot(*axis_u), mods.shift);
                                        let dv = self.snap.quantize_linear(diff.dot(*axis_v), mods.shift);
                                        gd.delta_vec = *axis_u * du + *axis_v * dv;
                                        gd.value = gd.delta_vec.length();
                                    }
                                }
                            }
                            live_msg = Some(format!(
                                "Drag Plane {}: ({:+.2}, {:+.2}, {:+.2}) {u_lbl}",
                                gd.handle.axis_name,
                                gd.delta_vec.x * u_scale,
                                gd.delta_vec.y * u_scale,
                                gd.delta_vec.z * u_scale
                            ));
                        }
                        GizmoKind::RotateRing { .. } => {
                            let raw_deg = if let Some(pc) = origin_screen {
                                let cur_ang = f64::from((pos.y - pc.y).atan2(pos.x - pc.x));
                                let mut delta_rad = cur_ang - gd.start_angle_rad;
                                while delta_rad > std::f64::consts::PI {
                                    delta_rad -= std::f64::consts::TAU;
                                }
                                while delta_rad < -std::f64::consts::PI {
                                    delta_rad += std::f64::consts::TAU;
                                }
                                let sign = if cam_basis.fwd.dot(gd.handle.axis) >= 0.0 {
                                    1.0
                                } else {
                                    -1.0
                                };
                                (delta_rad * sign).to_degrees()
                            } else {
                                f64::from(d.x) * 0.65
                            };
                            gd.value = self.snap.quantize_angle(raw_deg, mods.shift).clamp(-360.0, 360.0);
                            live_msg = Some(format!("Drag Rotate {}: {:+.1}°", gd.handle.axis_name, gd.value));
                        }
                        GizmoKind::ScaleAxis => {
                            let raw = 1.0 + f64::from(d.x * gd.screen_axis.x + d.y * gd.screen_axis.y) * 0.45;
                            gd.value = self.snap.quantize_scale(raw, mods.shift);
                            live_msg = Some(format!("Drag Scale {}: {:.2}×", gd.handle.axis_name, gd.value));
                        }
                        GizmoKind::ScaleUniform { .. } => {
                            let raw = 1.0 + f64::from(d.x - d.y) * 0.006;
                            gd.value = self.snap.quantize_scale(raw, mods.shift);
                            live_msg = Some(format!("Drag Uniform Scale: {:.2}×", gd.value));
                        }
                        GizmoKind::PushPullFace => {
                            let raw = f64::from(d.x * gd.screen_axis.x + d.y * gd.screen_axis.y);
                            gd.value = self.snap.quantize_linear(raw, mods.shift);
                            live_msg = Some(format!(
                                "Drag Push/Pull Face #{}: {:+.2} {u_lbl}",
                                gd.handle.face_index,
                                gd.value * u_scale
                            ));
                        }
                        GizmoKind::EdgeBevel { .. } => {
                            let raw = f64::from(d.x * gd.screen_axis.x + d.y * gd.screen_axis.y) * 0.45;
                            let step = if mods.shift { 0.01 } else { 0.02 };
                            gd.value = ((raw / step).round() * step).clamp(-1.2, 1.2);
                            let tag = if gd.value >= 0.0 { "Fillet R" } else { "Chamfer d" };
                            live_msg = Some(format!(
                                "Drag Edge {tag}: {:.2} {u_lbl}",
                                gd.value.abs() * u_scale
                            ));
                        }
                        GizmoKind::ExtrudeCurve => {
                            let raw = f64::from(d.x * gd.screen_axis.x + d.y * gd.screen_axis.y);
                            let step = if mods.shift { 0.05 } else { 0.10 };
                            gd.value = ((raw / step).round() * step).clamp(0.10, 20.0);
                            live_msg = Some(format!(
                                "Drag Extrude Curve: {:.2} {u_lbl}",
                                gd.value * u_scale
                            ));
                        }
                        GizmoKind::HoleDepth => {
                            let delta_d = f64::from(d.x * gd.screen_axis.x + d.y * gd.screen_axis.y);
                            let step = if mods.shift { 0.02 } else { 0.05 };
                            let next_d = (((gd.start_value + delta_d) / step).round() * step).clamp(0.08, 30.0);
                            gd.value = next_d;
                            self.params.hole_through_all = false;
                            self.params.hole_depth = next_d;
                            live_msg = Some(format!(
                                "Hole Depth: {:.2} {u_lbl}",
                                next_d * u_scale
                            ));
                        }
                        GizmoKind::HoleDiameter => {
                            let delta_r = f64::from(d.x * gd.screen_axis.x + d.y * gd.screen_axis.y);
                            let step = if mods.shift { 0.02 } else { 0.05 };
                            let next_d = (((gd.start_value + delta_r * 2.0) / step).round() * step).clamp(0.10, 12.0);
                            gd.value = next_d;
                            self.params.hole_diameter = next_d;
                            if self.params.hole_cbore_d < next_d + 0.14 {
                                self.params.hole_cbore_d = next_d + 0.35;
                            }
                            if self.params.hole_csink_d < next_d + 0.14 {
                                self.params.hole_csink_d = next_d + 0.40;
                            }
                            live_msg = Some(format!(
                                "Hole Bore Ø: {:.2} {u_lbl}",
                                next_d * u_scale
                            ));
                        }
                        GizmoKind::SectionPlane { axis, .. } => {
                            let delta_along = f64::from(d.x * gd.screen_axis.x + d.y * gd.screen_axis.y);
                            let sign_f = if self.section_sign >= 0.0 { 1.0 } else { -1.0 };
                            let step = if mods.shift { 0.02 } else { 0.05 };
                            let next_pos = (((gd.start_value + delta_along * sign_f) / step).round() * step)
                                .clamp(-40.0, 40.0);
                            gd.value = next_pos;
                            self.section_pos = next_pos as f32;
                            let ax = match axis {
                                1 => "X",
                                2 => "Y",
                                _ => "Z",
                            };
                            live_msg = Some(format!(
                                "Section {ax}: {:.2} {u_lbl} (Area {:.2} {u_lbl}²)",
                                next_pos * u_scale,
                                self.live_section_area * u_scale * u_scale
                            ));
                        }
                    }
                }
            }
            self.active_snap_pt = live_snap;
            if let Some(msg) = live_msg {
                self.set_toast(msg, false);
            }
            if resp.drag_stopped() {
                self.active_snap_pt = None;
                let gd = self.gizmo_drag.take().unwrap();
                match &gd.handle.kind {
                    GizmoKind::TranslateAxis | GizmoKind::TranslatePlane { .. } => {
                        if gd.delta_vec.length() >= 0.005 {
                            self.exec_cmd(
                                &format!(
                                    r#"{{"op":"translate","ids":[{}],"dx":{:.5},"dy":{:.5},"dz":{:.5}}}"#,
                                    gd.handle.body_id, gd.delta_vec.x, gd.delta_vec.y, gd.delta_vec.z
                                ),
                                false,
                            );
                        }
                    }
                    GizmoKind::RotateRing { .. } => {
                        if gd.value.abs() >= 0.1 {
                            let ax = if gd.handle.axis.x.abs() > 0.5 {
                                "x"
                            } else if gd.handle.axis.y.abs() > 0.5 {
                                "y"
                            } else {
                                "z"
                            };
                            self.exec_cmd(
                                &format!(
                                    r#"{{"op":"rotate","ids":[{}],"axis":"{ax}","deg":{:.3}}}"#,
                                    gd.handle.body_id, gd.value
                                ),
                                false,
                            );
                        }
                    }
                    GizmoKind::ScaleAxis => {
                        if (gd.value - 1.0).abs() >= 0.005 {
                            let sx = if gd.handle.axis.x.abs() > 0.5 { gd.value } else { 1.0 };
                            let sy = if gd.handle.axis.y.abs() > 0.5 { gd.value } else { 1.0 };
                            let sz = if gd.handle.axis.z.abs() > 0.5 { gd.value } else { 1.0 };
                            self.exec_cmd(
                                &format!(
                                    r#"{{"op":"scale","ids":[{}],"sx":{sx:.4},"sy":{sy:.4},"sz":{sz:.4}}}"#,
                                    gd.handle.body_id
                                ),
                                false,
                            );
                        }
                    }
                    GizmoKind::ScaleUniform { .. } => {
                        if (gd.value - 1.0).abs() >= 0.005 {
                            let s = gd.value;
                            self.exec_cmd(
                                &format!(
                                    r#"{{"op":"scale","ids":[{}],"sx":{s:.4},"sy":{s:.4},"sz":{s:.4}}}"#,
                                    gd.handle.body_id
                                ),
                                false,
                            );
                        }
                    }
                    GizmoKind::PushPullFace => {
                        if gd.value.abs() >= 0.01
                            && self.exec_cmd(
                                &format!(
                                    r#"{{"op":"push_pull","id":{},"face_index":{},"distance":{:.4}}}"#,
                                    gd.handle.body_id, gd.handle.face_index, gd.value
                                ),
                                false,
                            )
                        {
                            self.picked_face = None;
                        }
                    }
                    GizmoKind::EdgeBevel { edge_indices } => {
                        let mag = gd.value.abs();
                        if mag >= 0.02 {
                            let ok = if gd.value >= 0.0 {
                                self.exec_cmd(
                                    &format!(
                                        r#"{{"op":"fillet_edges","id":{},"edges":{},"radius":{mag:.4},"segments":{}}}"#,
                                        gd.handle.body_id,
                                        Self::usize_json(edge_indices),
                                        self.params.quick_fillet_segs
                                    ),
                                    false,
                                )
                            } else {
                                self.exec_cmd(
                                    &format!(
                                        r#"{{"op":"chamfer_edges","id":{},"edges":{},"distance":{mag:.4}}}"#,
                                        gd.handle.body_id,
                                        Self::usize_json(edge_indices)
                                    ),
                                    false,
                                )
                            };
                            if ok {
                                self.picked_edges = None;
                            }
                        }
                    }
                    GizmoKind::ExtrudeCurve => {
                        if gd.value >= 0.08
                            && self.exec_cmd(
                                &format!(
                                    r#"{{"op":"extrude_curve","id":{},"depth":{:.4},"draft_deg":0.0}}"#,
                                    gd.handle.body_id, gd.value
                                ),
                                false,
                            )
                            && let Some(last) = self.doc.bodies.last()
                        {
                            self.select_body(last.id, false);
                        }
                    }
                    GizmoKind::HoleDepth | GizmoKind::HoleDiameter | GizmoKind::SectionPlane { .. } => {
                        // Parameters / section position already updated live during drag!
                    }
                }
            }
            return;
        }

        // Hover gizmo & 3D pre-selection feedback
        if resp.hovered()
            && !resp.dragged()
            && let Some(pos) = ptr_pos
        {
            let handles = self.active_gizmo_handles();
            self.hovered_gizmo_axis = pick_gizmo(&handles, &self.last_vp, rect, pos).map(|h| h.axis_name);
            if self.hovered_gizmo_axis.is_some() {
                ctx.set_cursor_icon(egui::CursorIcon::PointingHand);
                self.hover_body_id = None;
                self.hover_face = None;
                self.hover_edge = None;
            } else {
                self.update_viewport_hover(rect, pos);
            }
        } else {
            self.hovered_gizmo_axis = None;
            self.hover_body_id = None;
            self.hover_face = None;
            self.hover_edge = None;
        }

        // Camera Orbit (MMB drag / Alt+LMB fallback) & Pan (RMB drag / Shift+MMB / Alt+Shift+LMB)
        if resp.dragged() {
            let d = resp.drag_delta();
            if resp.dragged_by(egui::PointerButton::Secondary)
                || (resp.dragged_by(egui::PointerButton::Middle) && mods.shift)
                || (resp.dragged_by(egui::PointerButton::Primary) && mods.alt && mods.shift)
            {
                self.context_menu_pos = None;
                self.cam.pan(d.x, d.y);
            } else if resp.dragged_by(egui::PointerButton::Middle)
                || (resp.dragged_by(egui::PointerButton::Primary) && mods.alt)
            {
                self.context_menu_pos = None;
                self.cam.orbit(d.x, d.y);
            }
        }

        // Clean Right-Click (without drag) -> SolidCraft-style 3D Viewport Context Menu!
        if resp.clicked_by(egui::PointerButton::Secondary)
            && let Some(pos) = ptr_pos
        {
            self.open_popover = None;
            self.open_ribbon_group = None;
            self.context_menu_pos = Some(pos);
            self.context_menu_opened_this_frame = true;
        }

        // Primary Double-Click Smart Direct-Modeling Shortcuts (Face -> Push/Pull, Edge -> Bevel, Body -> Fit)
        if resp.double_clicked_by(egui::PointerButton::Primary)
            && !mods.alt
            && let Some(pos) = ptr_pos
        {
            self.handle_viewport_double_click(rect, pos);
            return;
        }

        // Primary Click: Gizmo Click-to-Type OR Geometry Selection (`1` CV, `2` Edge, `3` Face, `4` Body, `5` Smart All)
        if resp.clicked_by(egui::PointerButton::Primary)
            && !mods.alt
            && let Some(pos) = ptr_pos
        {
            // First click outside an open popup/dropdown/context menu dismisses it without wiping selection
            if self.open_popover.is_some()
                || self.open_ribbon_group.is_some()
                || self.context_menu_pos.is_some()
            {
                self.open_popover = None;
                self.open_ribbon_group = None;
                self.context_menu_pos = None;
                return;
            }
            let handles = self.active_gizmo_handles();
            if let Some(gh) = pick_gizmo(&handles, &self.last_vp, rect, pos) {
                self.start_modal_from_gizmo_handle(&gh);
                return;
            }
            self.handle_viewport_click(rect, pos, mods.shift);
        }
    }

    /// Launches a live precision Modal pre-locked to a clicked 3D gizmo handle so users
    /// can either drag freehand OR single-click any gizmo handle to type an exact value.
    pub fn start_modal_from_gizmo_handle(&mut self, gh: &GizmoHandle) {
        match &gh.kind {
            GizmoKind::TranslateAxis => {
                self.start_modal_move();
                if let Some(m) = &mut self.modal {
                    m.focus_num = true;
                    if let ModalKind::Move { axis, .. } = &mut m.kind {
                        *axis = match gh.axis_name {
                            "X" => ModalAxis::X,
                            "Y" => ModalAxis::Y,
                            "Z" => ModalAxis::Z,
                            _ => ModalAxis::Free,
                        };
                    }
                }
            }
            GizmoKind::TranslatePlane { .. } => {
                self.start_modal_move();
                if let Some(m) = &mut self.modal {
                    m.focus_num = true;
                    if let ModalKind::Move { axis, .. } = &mut m.kind {
                        *axis = match gh.axis_name {
                            "XY" => ModalAxis::Xy,
                            "YZ" => ModalAxis::Yz,
                            "XZ" => ModalAxis::Xz,
                            _ => ModalAxis::Free,
                        };
                    }
                }
            }
            GizmoKind::RotateRing { .. } => {
                self.start_modal_rotate();
                if let Some(m) = &mut self.modal {
                    m.focus_num = true;
                    if let ModalKind::Rotate { axis, .. } = &mut m.kind {
                        *axis = match gh.axis_name {
                            "Rot X" => ModalAxis::X,
                            "Rot Y" => ModalAxis::Y,
                            _ => ModalAxis::Z,
                        };
                    }
                }
            }
            GizmoKind::ScaleAxis | GizmoKind::ScaleUniform { .. } => {
                self.start_modal_scale();
                if let Some(m) = &mut self.modal {
                    m.focus_num = true;
                    if let ModalKind::Scale { axis, .. } = &mut m.kind {
                        *axis = match gh.axis_name {
                            "Scale X" => ModalAxis::X,
                            "Scale Y" => ModalAxis::Y,
                            "Scale Z" => ModalAxis::Z,
                            _ => ModalAxis::Xyz,
                        };
                    }
                }
            }
            GizmoKind::PushPullFace => {
                self.start_modal_push_pull();
                if let Some(m) = &mut self.modal {
                    m.focus_num = true;
                }
            }
            GizmoKind::EdgeBevel { .. } => {
                self.start_modal_bevel();
                if let Some(m) = &mut self.modal {
                    m.focus_num = true;
                }
            }
            GizmoKind::ExtrudeCurve => {
                self.start_modal_extrude_curve(gh.body_id);
                if let Some(m) = &mut self.modal {
                    m.focus_num = true;
                }
            }
            GizmoKind::HoleDepth | GizmoKind::HoleDiameter => {
                self.insp_collapsed = false;
            }
            GizmoKind::SectionPlane { axis, .. } => {
                self.section_sign *= -1.0;
                let ax = match axis {
                    1 => "X",
                    2 => "Y",
                    _ => "Z",
                };
                self.set_toast(format!("Flipped Section {ax} cutaway direction"), false);
            }
        }
    }

    /// Instant direct-modeling double-click actions on 3D geometry:
    /// - Edge -> Expand Tangent Chain & open live Fillet/Chamfer (`B`)
    /// - Face -> Open live Push/Pull (`E`)
    /// - Body -> Select & zoom-fit smoothly
    /// - Empty space -> Fit entire scene
    fn handle_viewport_double_click(&mut self, rect: Rect, pos: Pos2) {
        if matches!(self.select_mode, SelectMode::Edge | SelectMode::All)
            && let Some((bid, ei)) = pick_edge(&self.doc, &self.cam, &self.last_vp, rect, pos)
        {
            let group = self.edge_chain_for(bid, ei);
            self.selected_ids = vec![bid];
            self.picked_face = None;
            self.picked_cv = None;
            self.picked_edges = Some(PickedEdges { body_id: bid, edge_indices: group });
            self.start_modal_bevel();
            return;
        }
        if let Some((bid, fidx)) = pick_surface(&self.doc, &self.cam, rect, pos) {
            if matches!(self.select_mode, SelectMode::Face | SelectMode::All) && fidx >= 0 {
                self.selected_ids = vec![bid];
                self.picked_edges = None;
                self.picked_cv = None;
                self.picked_face = Some(PickedFace::single(bid, fidx as usize));
                self.start_modal_push_pull();
            } else {
                self.select_body(bid, false);
                self.cam.frame_scene_animated(&self.doc, &self.selected_ids);
            }
        } else {
            self.cam.frame_scene_animated(&self.doc, &[]);
        }
    }

    /// Commits the active quick primitive/modifier `CreateTool` right from the canvas HUD or Click-to-Place.
    pub fn apply_quick_create_tool(&mut self) {
        let Some(tool) = self.create_tool else {
            return;
        };
        let p = self.params.clone();
        match tool {
            CreateTool::Box => {
                self.exec_cmd(
                    &format!(
                        r#"{{"op":"create_box","w":{:.4},"d":{:.4},"h":{:.4},"x":{:.4},"y":{:.4},"z":{:.4}}}"#,
                        p.box_w, p.box_d, p.box_h, p.pos_x, p.pos_y, p.pos_z
                    ),
                    false,
                );
            }
            CreateTool::Cylinder => {
                self.exec_cmd(
                    &format!(
                        r#"{{"op":"create_cylinder","r":{:.4},"h":{:.4},"x":{:.4},"y":{:.4},"z":{:.4}}}"#,
                        p.cyl_r, p.cyl_h, p.pos_x, p.pos_y, p.pos_z
                    ),
                    false,
                );
            }
            CreateTool::Sphere => {
                self.exec_cmd(
                    &format!(
                        r#"{{"op":"create_sphere","r":{:.4},"x":{:.4},"y":{:.4},"z":{:.4}}}"#,
                        p.sph_r, p.pos_x, p.pos_y, p.pos_z.max(p.sph_r)
                    ),
                    false,
                );
            }
            CreateTool::Mirror if !self.selected_ids.is_empty() => {
                self.exec_cmd(
                    &format!(
                        r#"{{"op":"mirror","ids":{},"plane":"{}","union":{}}}"#,
                        Self::ids_json(&self.selected_ids),
                        p.mirror_plane,
                        p.mirror_union
                    ),
                    false,
                );
            }
            CreateTool::PlaneCut if !self.selected_ids.is_empty() => {
                self.exec_cmd(
                    &format!(
                        r#"{{"op":"plane_cut","ids":{},"axis":"{}","keep":"{}"}}"#,
                        Self::ids_json(&self.selected_ids),
                        p.plane_cut_axis,
                        p.plane_cut_keep
                    ),
                    false,
                );
            }
            CreateTool::Array if !self.selected_ids.is_empty() => {
                self.exec_cmd(
                    &format!(
                        r#"{{"op":"array","ids":{},"radial":{},"count":{},"step":{:.4}}}"#,
                        Self::ids_json(&self.selected_ids),
                        p.array_radial,
                        p.array_count,
                        p.array_step
                    ),
                    false,
                );
            }
            CreateTool::HoleWizard => {
                if let Some((bid, fidx, _, _, _, _, _)) = self.active_hole_frame() {
                    let ok = self.exec_cmd(
                        &format!(
                            r#"{{"op":"hole_wizard","id":{bid},"face_index":{fidx},"hole_type":"{}","diameter":{:.4},"depth":{:.4},"through_all":{},"cbore_diameter":{:.4},"cbore_depth":{:.4},"csink_diameter":{:.4},"csink_angle_deg":{:.2},"offset_u":{:.4},"offset_v":{:.4}}}"#,
                            p.hole_type,
                            p.hole_diameter,
                            p.hole_depth,
                            p.hole_through_all,
                            p.hole_cbore_d,
                            p.hole_cbore_depth,
                            p.hole_csink_d,
                            p.hole_csink_angle,
                            p.hole_offset_u,
                            p.hole_offset_v
                        ),
                        false,
                    );
                    if ok {
                        self.create_tool = None;
                        self.picked_face = None;
                    }
                } else {
                    self.set_toast("Pick a planar face on a solid body for Hole Wizard", true);
                }
            }
            _ => {}
        }
    }

    fn update_viewport_hover(&mut self, rect: Rect, pos: Pos2) {
        self.hover_body_id = None;
        self.hover_face = None;
        self.hover_edge = None;
        match self.select_mode {
            SelectMode::Edge => {
                if let Some((bid, eidx)) = pick_edge(&self.doc, &self.cam, &self.last_vp, rect, pos) {
                    self.hover_edge = Some((bid, eidx));
                    self.hover_body_id = Some(bid);
                }
            }
            SelectMode::Face => {
                if let Some((bid, fidx)) = pick_surface(&self.doc, &self.cam, rect, pos) {
                    self.hover_body_id = Some(bid);
                    if fidx >= 0 {
                        self.hover_face = Some((bid, fidx as usize));
                    }
                }
            }
            SelectMode::All => {
                if let Some((bid, eidx)) = pick_edge(&self.doc, &self.cam, &self.last_vp, rect, pos) {
                    self.hover_edge = Some((bid, eidx));
                    self.hover_body_id = Some(bid);
                } else if let Some((bid, fidx)) = pick_surface(&self.doc, &self.cam, rect, pos) {
                    self.hover_body_id = Some(bid);
                    if fidx >= 0 {
                        self.hover_face = Some((bid, fidx as usize));
                    }
                }
            }
            _ => {
                if let Some((bid, _)) = pick_surface(&self.doc, &self.cam, rect, pos) {
                    self.hover_body_id = Some(bid);
                }
            }
        }
    }

    fn drive_modal_with_pointer(&mut self, pos: Pos2, fine: bool) {
        let basis = self.cam.basis();
        let dist = self.cam.dist;
        let snap_cfg = self.snap.clone();
        // Check 3D object snap when moving body(s) in Modal Move
        let move_exclude = match self.modal.as_ref().map(|m| &m.kind) {
            Some(ModalKind::Move { ids, .. }) if ids.len() == 1 => Some(ids[0]),
            _ => None,
        };
        let move_obj_snap = if matches!(self.modal.as_ref().map(|m| &m.kind), Some(ModalKind::Move { .. }))
            && snap_cfg.enabled
        {
            snap_3d_object_point(
                &self.doc,
                &self.cam,
                &self.last_vp,
                self.last_viewport_rect,
                pos,
                &snap_cfg,
                move_exclude,
            )
            .filter(|s| {
                matches!(
                    s.kind,
                    crate::measure::MeasureSnapKind::Vertex
                        | crate::measure::MeasureSnapKind::EdgeMidpoint
                        | crate::measure::MeasureSnapKind::FaceCenter
                )
            })
        } else {
            None
        };
        self.active_snap_pt = None;

        let Some(m) = &mut self.modal else {
            return;
        };
        let dx = f64::from(pos.x - m.start_pos.x);
        let dy = f64::from(pos.y - m.start_pos.y);
        match &mut m.kind {
            ModalKind::Move { pivot, axis, vec, value, .. } => {
                if let Some(sp) = move_obj_snap {
                    let rel = sp.pos - *pivot;
                    match *axis {
                        ModalAxis::X => { *value = rel.x; *vec = DVec3::new(rel.x, 0.0, 0.0); }
                        ModalAxis::Y => { *value = rel.y; *vec = DVec3::new(0.0, rel.y, 0.0); }
                        ModalAxis::Z => { *value = rel.z; *vec = DVec3::new(0.0, 0.0, rel.z); }
                        ModalAxis::Yz => { *vec = DVec3::new(0.0, rel.y, rel.z); *value = vec.length(); }
                        ModalAxis::Xz => { *vec = DVec3::new(rel.x, 0.0, rel.z); *value = vec.length(); }
                        ModalAxis::Xy => { *vec = DVec3::new(rel.x, rel.y, 0.0); *value = vec.length(); }
                        _ => { *vec = rel; *value = vec.length(); }
                    }
                    self.active_snap_pt = Some(sp);
                } else {
                    let scale = dist * 0.0022;
                    let w = (basis.right * dx - basis.up * dy) * scale;
                    let q = |v: f64| snap_cfg.quantize_linear(v, fine);
                    match *axis {
                        ModalAxis::X => { *value = q(w.x); *vec = DVec3::new(*value, 0.0, 0.0); }
                        ModalAxis::Y => { *value = q(w.y); *vec = DVec3::new(0.0, *value, 0.0); }
                        ModalAxis::Z => { *value = q(w.z); *vec = DVec3::new(0.0, 0.0, *value); }
                        ModalAxis::Yz => { *vec = DVec3::new(0.0, q(w.y), q(w.z)); *value = vec.length(); }
                        ModalAxis::Xz => { *vec = DVec3::new(q(w.x), 0.0, q(w.z)); *value = vec.length(); }
                        ModalAxis::Xy => { *vec = DVec3::new(q(w.x), q(w.y), 0.0); *value = vec.length(); }
                        _ => { *vec = DVec3::new(q(w.x), q(w.y), q(w.z)); *value = vec.length(); }
                    }
                }
            }
            ModalKind::MoveCv { axis, vec, value, .. } => {
                let scale = dist * 0.0022;
                let w = (basis.right * dx - basis.up * dy) * scale;
                let q = |v: f64| snap_cfg.quantize_linear(v, fine);
                match *axis {
                    ModalAxis::X => { *value = q(w.x); *vec = DVec3::new(*value, 0.0, 0.0); }
                    ModalAxis::Y => { *value = q(w.y); *vec = DVec3::new(0.0, *value, 0.0); }
                    ModalAxis::Z => { *value = q(w.z); *vec = DVec3::new(0.0, 0.0, *value); }
                    ModalAxis::Yz => { *vec = DVec3::new(0.0, q(w.y), q(w.z)); *value = vec.length(); }
                    ModalAxis::Xz => { *vec = DVec3::new(q(w.x), 0.0, q(w.z)); *value = vec.length(); }
                    ModalAxis::Xy => { *vec = DVec3::new(q(w.x), q(w.y), 0.0); *value = vec.length(); }
                    _ => { *vec = DVec3::new(q(w.x), q(w.y), q(w.z)); *value = vec.length(); }
                }
            }
            ModalKind::Rotate { deg, .. } => {
                *deg = snap_cfg.quantize_angle(dx * 0.65, fine).clamp(-360.0, 360.0);
            }
            ModalKind::Scale { factor, .. } => {
                *factor = snap_cfg.quantize_scale(1.0 + dx * 0.006, fine).clamp(0.1, 8.0);
            }
            ModalKind::Bevel { value, .. } => {
                let step = if fine { 0.01 } else { 0.02 };
                *value = (((0.25 + dx * 0.004) / step).round() * step).clamp(-1.2, 1.2);
            }
            ModalKind::PushPull { value, .. } => {
                let step = if fine { 0.02 } else { 0.05 };
                *value = (((0.50 - dy * 0.008 + dx * 0.004) / step).round() * step).clamp(-3.0, 3.5);
            }
            ModalKind::Shell { thickness, .. } => {
                let step = if fine { 0.01 } else { 0.02 };
                *thickness = (((0.30 + dx * 0.003) / step).round() * step).clamp(0.06, 1.2);
            }
            ModalKind::Draft { angle_deg, .. } => {
                let step = if fine { 0.5 } else { 1.0 };
                *angle_deg = (((5.0 + dx * 0.12) / step).round() * step).clamp(-35.0, 35.0);
            }
            ModalKind::ExtrudeCurve { depth, .. } => {
                let step = if fine { 0.05 } else { 0.1 };
                *depth = (((2.0 - dy * 0.012 + dx * 0.006) / step).round() * step).clamp(0.15, 12.0);
            }
            ModalKind::Pipe { radius, .. } => {
                let step = if fine { 0.01 } else { 0.02 };
                *radius = (((0.35 + dx * 0.003) / step).round() * step).clamp(0.05, 2.5);
            }
            ModalKind::OffsetCurve { distance, .. } => {
                let step = if fine { 0.02 } else { 0.05 };
                *distance = (((0.40 + dx * 0.005) / step).round() * step).clamp(-4.0, 4.0);
            }
        }
    }

    /// Evaluates 3D Marquee Box Selection (`L->R` Window / `R->L` Crossing) according to the active
    /// `SelectMode`: Edges (`2`), Faces (`3`), CVs (`1`), or Bodies (`4`/`5`), supporting `Shift` add.
    pub fn apply_3d_marquee_selection(&mut self, rect: Rect, a: Pos2, b: Pos2, additive: bool) {
        let mode_name = if b.x < a.x { "Crossing" } else { "Window" };
        match self.select_mode {
            SelectMode::Edge => {
                let pref = self
                    .picked_edges
                    .as_ref()
                    .map(|p| p.body_id)
                    .or_else(|| self.selected_ids.first().copied());
                if let Some((bid, mut edges)) =
                    select_edges_in_marquee(&self.doc, &self.last_vp, rect, a, b, pref)
                {
                    if additive
                        && let Some(pe) = &self.picked_edges
                        && pe.body_id == bid
                    {
                        for &ei in &pe.edge_indices {
                            if !edges.contains(&ei) {
                                edges.push(ei);
                            }
                        }
                        edges.sort_unstable();
                    }
                    let count = edges.len();
                    self.selected_ids = vec![bid];
                    self.picked_face = None;
                    self.picked_cv = None;
                    self.picked_edges = Some(PickedEdges {
                        body_id: bid,
                        edge_indices: edges,
                    });
                    self.set_toast(
                        format!("{mode_name} selected {count} edge(s) on #{bid} — drag bevel handle or press B"),
                        false,
                    );
                } else if !additive {
                    self.picked_edges = None;
                    self.set_toast(format!("{mode_name} selected 0 edges"), false);
                }
            }
            SelectMode::Face => {
                let pref = self
                    .picked_face
                    .as_ref()
                    .map(|p| p.body_id)
                    .or_else(|| self.selected_ids.first().copied());
                if let Some((bid, mut faces)) =
                    select_faces_in_marquee(&self.doc, &self.last_vp, rect, a, b, pref)
                {
                    if additive
                        && let Some(pf) = &self.picked_face
                        && pf.body_id == bid
                    {
                        for fi in pf.all_indices() {
                            if !faces.contains(&fi) {
                                faces.push(fi);
                            }
                        }
                    }
                    if let Some(pf) = PickedFace::from_indices(bid, faces) {
                        let count = pf.len();
                        self.selected_ids = vec![bid];
                        self.picked_edges = None;
                        self.picked_cv = None;
                        self.picked_face = Some(pf);
                        self.set_toast(
                            format!("{mode_name} selected {count} face(s) on #{bid}"),
                            false,
                        );
                    }
                } else if !additive {
                    self.picked_face = None;
                    self.set_toast(format!("{mode_name} selected 0 faces"), false);
                }
            }
            SelectMode::Cv => {
                let pref = self
                    .picked_cv
                    .as_ref()
                    .map(|c| c.body_id)
                    .or_else(|| self.selected_ids.first().copied());
                if let Some((bid, mut cvs)) =
                    select_cvs_in_marquee(&self.doc, &self.last_vp, rect, a, b, pref)
                {
                    if additive
                        && let Some(prev) = &self.picked_cv
                        && prev.body_id == bid
                    {
                        let mut merged = vec![(prev.cv_index, prev.pt)];
                        merged.extend(prev.extra_cvs.iter().copied());
                        for item in cvs {
                            if !merged.iter().any(|(i, _)| *i == item.0) {
                                merged.push(item);
                            }
                        }
                        cvs = merged;
                    }
                    if let Some(pcv) = PickedCv::from_list(bid, cvs) {
                        let count = pcv.len();
                        self.selected_ids = vec![bid];
                        self.picked_face = None;
                        self.picked_edges = None;
                        self.picked_cv = Some(pcv);
                        self.set_toast(
                            format!("{mode_name} selected {count} CV(s) on #{bid} — press G to drag"),
                            false,
                        );
                    }
                } else if !additive {
                    self.picked_cv = None;
                    self.set_toast(format!("{mode_name} selected 0 CVs"), false);
                }
            }
            SelectMode::Body | SelectMode::All => {
                let hits = select_bodies_in_marquee(&self.doc, &self.last_vp, rect, a, b);
                if additive {
                    for id in hits {
                        if !self.selected_ids.contains(&id) {
                            self.selected_ids.push(id);
                        }
                    }
                } else {
                    self.selected_ids = hits;
                }
                self.picked_face = None;
                self.picked_edges = None;
                self.picked_cv = None;
                self.set_toast(
                    format!("{mode_name} selected {} body(s)", self.selected_ids.len()),
                    false,
                );
            }
        }
    }

    fn handle_viewport_click(&mut self, rect: Rect, pos: Pos2, shift: bool) {
        // Click-on-Face interactive hole placement when Hole Wizard is open!
        if self.create_tool == Some(CreateTool::HoleWizard) {
            if let Some((bid, fidx)) = pick_surface(&self.doc, &self.cam, rect, pos)
                && fidx >= 0
                && let Some(b) = self.doc.bodies.iter().find(|x| x.id == bid)
                && let Some(fm) = b.cache.faces_meta.iter().find(|f| f.face_index == fidx as usize)
            {
                let n = fm.normal.normalize();
                let ref_v = if n.x.abs() < 0.9 { DVec3::X } else { DVec3::Y };
                let u_ax = ref_v.cross(n).normalize();
                let v_ax = n.cross(u_ax);
                let (ro, rd) = self.cam.ray(rect, pos);
                let denom = rd.dot(n);
                if denom.abs() > 1e-6 {
                    let t = (fm.centroid - ro).dot(n) / denom;
                    if t > 0.0 && t < 1e4 {
                        let hit = ro + rd * t;
                        let rel = hit - fm.centroid;
                        self.params.hole_offset_u = self.snap.quantize_linear(rel.dot(u_ax), shift);
                        self.params.hole_offset_v = self.snap.quantize_linear(rel.dot(v_ax), shift);
                    }
                }
                self.selected_ids = vec![bid];
                self.picked_face = Some(PickedFace::single(bid, fidx as usize));
                self.picked_edges = None;
                self.picked_cv = None;
                self.set_toast(
                    format!(
                        "Hole positioned on #{bid} Face #{fidx} at ({:+.2}, {:+.2})",
                        self.params.hole_offset_u, self.params.hole_offset_v
                    ),
                    false,
                );
            }
            return;
        }
        if self.select_mode == SelectMode::Cv {
            if let Some((bid, idx, pt)) = pick_cv(&self.doc, &self.last_vp, rect, pos) {
                if shift
                    && let Some(prev) = &mut self.picked_cv
                    && prev.body_id == bid
                {
                    if prev.cv_index == idx {
                        if let Some((ni, np)) = prev.extra_cvs.first().copied() {
                            prev.cv_index = ni;
                            prev.pt = np;
                            prev.extra_cvs.remove(0);
                        } else {
                            self.picked_cv = None;
                        }
                    } else if let Some(p_idx) = prev.extra_cvs.iter().position(|(i, _)| *i == idx) {
                        prev.extra_cvs.remove(p_idx);
                    } else {
                        prev.extra_cvs.push((idx, pt));
                    }
                } else {
                    self.picked_cv = Some(PickedCv::single(bid, idx, pt));
                }
                self.selected_ids = vec![bid];
            } else if !shift {
                self.picked_cv = None;
            }
            return;
        }
        if matches!(self.select_mode, SelectMode::Edge | SelectMode::All) {
            if let Some((bid, ei)) = pick_edge(&self.doc, &self.cam, &self.last_vp, rect, pos) {
                let group = self.edge_chain_for(bid, ei);
                if shift
                    && let Some(pe) = &mut self.picked_edges
                    && pe.body_id == bid
                {
                    if group.iter().all(|g| pe.edge_indices.contains(g)) {
                        pe.edge_indices.retain(|x| !group.contains(x));
                    } else {
                        for g in group {
                            if !pe.edge_indices.contains(&g) {
                                pe.edge_indices.push(g);
                            }
                        }
                    }
                    self.selected_ids = vec![bid];
                } else {
                    self.selected_ids = vec![bid];
                    self.picked_face = None;
                    self.picked_cv = None;
                    if group.len() > 1 {
                        self.set_toast(format!("Tangent Propagation selected {}-edge smooth chain", group.len()), false);
                    }
                    self.picked_edges = Some(PickedEdges { body_id: bid, edge_indices: group });
                }
                return;
            } else if self.select_mode == SelectMode::Edge {
                self.picked_edges = None;
                return;
            }
        }

        if matches!(self.select_mode, SelectMode::Body | SelectMode::All)
            && let Some(cid) = pick_curve_body(&self.doc, &self.last_vp, rect, pos)
        {
            self.select_body(cid, shift);
            return;
        }

        if let Some((bid, fidx)) = pick_surface(&self.doc, &self.cam, rect, pos) {
            if (self.select_mode == SelectMode::Face || (self.select_mode == SelectMode::All && fidx >= 0))
                && fidx >= 0
            {
                let fi = fidx as usize;
                self.selected_ids = vec![bid];
                self.picked_edges = None;
                self.picked_cv = None;
                if shift
                    && let Some(prev) = &mut self.picked_face
                    && prev.body_id == bid
                {
                    if prev.face_index == fi {
                        if let Some(next_fi) = prev.extra_faces.first().copied() {
                            prev.face_index = next_fi;
                            prev.extra_faces.remove(0);
                        } else {
                            self.picked_face = None;
                        }
                    } else if let Some(pos_e) = prev.extra_faces.iter().position(|&x| x == fi) {
                        prev.extra_faces.remove(pos_e);
                    } else {
                        prev.extra_faces.push(fi);
                        prev.extra_faces.sort_unstable();
                    }
                } else {
                    self.picked_face = Some(PickedFace::single(bid, fi));
                }
            } else {
                self.select_body(bid, shift);
            }
        } else {
            self.selected_ids.clear();
            self.picked_face = None;
            self.picked_edges = None;
            self.picked_cv = None;
        }
    }

    pub fn edge_chain_for(&self, body_id: u64, edge_index: usize) -> Vec<usize> {
        if self.tangent_prop
            && let Some(b) = self.doc.bodies.iter().find(|x| x.id == body_id)
            && let Some(em) = b.cache.edges_meta.iter().find(|e| e.edge_index == edge_index)
            && em.tangent_chain.len() > 1
        {
            return em.tangent_chain.clone();
        }
        vec![edge_index]
    }

    // ===================== Global Keyboard Shortcuts =====================

    fn handle_shortcuts(&mut self, ctx: &egui::Context) {
        if self.palette_open || self.sketch.open || ctx.egui_wants_keyboard_input() {
            return;
        }
        let (mods, keys): (egui::Modifiers, Vec<egui::Key>) = ctx.input(|i| {
            let pressed = i
                .events
                .iter()
                .filter_map(|e| match e {
                    egui::Event::Key { key, pressed: true, .. } => Some(*key),
                    _ => None,
                })
                .collect();
            (i.modifiers, pressed)
        });

        for key in keys {
            // Active Modal Hotkeys
            if let Some(m) = &mut self.modal {
                match key {
                    egui::Key::Escape => { self.cancel_modal(false); return; }
                    egui::Key::Enter => { self.confirm_modal(); return; }
                    egui::Key::Tab => { m.focus_num = true; return; }
                    egui::Key::X | egui::Key::Y | egui::Key::Z => {
                        let new_ax = match (key, mods.shift) {
                            (egui::Key::X, true) => ModalAxis::Yz,
                            (egui::Key::Y, true) => ModalAxis::Xz,
                            (egui::Key::Z, true) => ModalAxis::Xy,
                            (egui::Key::X, false) => ModalAxis::X,
                            (egui::Key::Y, false) => ModalAxis::Y,
                            _ => ModalAxis::Z,
                        };
                        match &mut m.kind {
                            ModalKind::Move { axis, .. } | ModalKind::MoveCv { axis, .. } => *axis = new_ax,
                            ModalKind::Rotate { axis, .. } | ModalKind::Scale { axis, .. } if !mods.shift => *axis = new_ax,
                            ModalKind::Draft { pull_axis, .. } if !mods.shift => *pull_axis = new_ax,
                            _ => {}
                        }
                        return;
                    }
                    egui::Key::D => {
                        if let ModalKind::Bevel { segments, .. } = &mut m.kind {
                            let choices = [8, 12, 14, 18, 24];
                            let pos = choices.iter().position(|&s| s == *segments).unwrap_or(2);
                            *segments = choices[(pos + 1) % choices.len()];
                        }
                        return;
                    }
                    _ => continue,
                }
            }

            // Modifier combos
            if mods.ctrl && key == egui::Key::Z { self.exec_cmd(r#"{"op":"undo"}"#, false); continue; }
            if mods.ctrl && key == egui::Key::Y { self.exec_cmd(r#"{"op":"redo"}"#, false); continue; }
            if mods.ctrl && key == egui::Key::N {
                self.preset_name = "empty".into();
                self.exec_cmd(r#"{"op":"preset","preset":"empty"}"#, true);
                continue;
            }
            if mods.ctrl && mods.shift && key == egui::Key::O { self.import_aetherb_dialog(); continue; }
            if mods.ctrl && mods.shift && key == egui::Key::S { self.save_project_dialog(); continue; }
            if mods.ctrl && key == egui::Key::O { self.open_project_dialog(); continue; }
            if mods.ctrl && key == egui::Key::S { self.save_project_quick(); continue; }
            if mods.ctrl && key == egui::Key::K {
                self.pie_open = false;
                self.open_popover = None;
                self.open_ribbon_group = None;
                self.context_menu_pos = None;
                self.palette_open = true;
                self.popover_opened_this_frame = true;
                self.palette_query.clear();
                self.palette_sel = 0;
                continue;
            }
            if mods.ctrl && key == egui::Key::T {
                self.new_document_tab("empty");
                continue;
            }
            if mods.ctrl && key == egui::Key::W {
                self.request_close_tab(self.active_tab_id);
                continue;
            }
            if mods.ctrl && key == egui::Key::A {
                self.select_all_bodies();
                continue;
            }
            if key == egui::Key::F2 && !self.selected_ids.is_empty() {
                let bid = self.selected_ids[0];
                self.start_rename_body(bid);
                continue;
            }
            if key == egui::Key::F1 {
                self.eng.shortcuts_open = !self.eng.shortcuts_open;
                continue;
            }
            if mods.alt {
                let wb_opt = match key {
                    egui::Key::Num1 => Some(ActiveWorkbench::Modeling),
                    egui::Key::Num2 => Some(ActiveWorkbench::SheetMetal),
                    egui::Key::Num3 => Some(ActiveWorkbench::Assembly),
                    egui::Key::Num4 => Some(ActiveWorkbench::Inspect),
                    _ => None,
                };
                if let Some(wb) = wb_opt {
                    self.set_workbench(wb);
                    continue;
                }
            }
            if mods.ctrl && key == egui::Key::G && !self.selected_ids.is_empty() {
                self.exec_cmd(&format!(r#"{{"op":"group","ids":{}}}"#, Self::ids_json(&self.selected_ids)), false);
                continue;
            }
            if mods.alt && key == egui::Key::G && !self.selected_ids.is_empty() {
                self.exec_cmd(&format!(r#"{{"op":"ungroup","ids":{}}}"#, Self::ids_json(&self.selected_ids)), false);
                continue;
            }
            if mods.alt && key == egui::Key::H { self.exec_cmd(r#"{"op":"show_all"}"#, false); continue; }
            if mods.alt && key == egui::Key::X {
                if !self.selected_ids.is_empty() { self.open_tool(CreateTool::Mirror); }
                else { self.set_toast("Select a body to mirror (Alt+X)", true); }
                continue;
            }
            if mods.ctrl && key == egui::Key::Num1 { self.convert_selection(SelectMode::Cv); continue; }
            if mods.ctrl && key == egui::Key::Num2 { self.convert_selection(SelectMode::Edge); continue; }
            if mods.ctrl && key == egui::Key::Num3 { self.convert_selection(SelectMode::Face); continue; }
            if mods.ctrl && key == egui::Key::Num4 { self.convert_selection(SelectMode::Body); continue; }
            if mods.shift && key == egui::Key::Q {
                self.pie_open = !self.pie_open;
                self.pie_center = self.last_pointer;
                continue;
            }
            if mods.shift && key == egui::Key::D && !self.selected_ids.is_empty() {
                self.exec_cmd(&format!(r#"{{"op":"duplicate","ids":{}}}"#, Self::ids_json(&self.selected_ids)), false);
                continue;
            }
            if mods.shift && key == egui::Key::P {
                if self.selected_curve_ids().len() >= 2 {
                    self.exec_cmd(&format!(r#"{{"op":"sweep","ids":{}}}"#, Self::ids_json(&self.selected_ids)), false);
                } else {
                    self.open_tool(CreateTool::Sweep);
                }
                continue;
            }

            // Single-key CAD direct-modeling hotkeys
            match key {
                egui::Key::Escape => {
                    self.handle_escape_cascade();
                }
                egui::Key::M => {
                    self.create_tool = None;
                    self.modal = None;
                    self.box_select_mode = false;
                    self.measure.toggle();
                    self.set_toast(
                        if self.measure.active {
                            "3D Caliper Measure ON (M) — Click 2 points to measure · Esc exits"
                        } else {
                            "3D Caliper Measure OFF"
                        },
                        false,
                    );
                }
                egui::Key::N => {
                    self.snap.enabled = !self.snap.enabled;
                    self.active_snap_pt = None;
                    let u = self.eng.unit;
                    self.set_toast(
                        if self.snap.enabled {
                            format!(
                                "3D Object & Grid Snapping ON ({:.2} {} / {:.0}°)",
                                self.snap.linear_step * u.factor(),
                                u.suffix(),
                                self.snap.angle_step_deg
                            )
                        } else {
                            "3D Snapping OFF (Free precision)".into()
                        },
                        false,
                    );
                }
                egui::Key::V => {
                    self.measure.active = false;
                    self.box_select_mode = !self.box_select_mode;
                    self.set_toast(
                        if self.box_select_mode {
                            "Box Select Lock ON (V) — LMB Drag ignores gizmos (L→R Window / R→L Crossing)"
                        } else {
                            "Box Select Lock OFF (LMB Drag still box-selects off gizmos · MMB orbits)"
                        },
                        false,
                    );
                }
                egui::Key::Num1 => self.set_select_mode(SelectMode::Cv),
                egui::Key::Num2 => self.set_select_mode(SelectMode::Edge),
                egui::Key::Num3 => self.set_select_mode(SelectMode::Face),
                egui::Key::Num4 => self.set_select_mode(SelectMode::Body),
                egui::Key::Num5 => self.set_select_mode(SelectMode::All),
                egui::Key::Space => self.toggle_construction_plane(),
                egui::Key::OpenBracket => self.ol_collapsed = !self.ol_collapsed,
                egui::Key::CloseBracket => {
                    if self.inspector_visible() {
                        self.inspector_pinned = false;
                        self.insp_collapsed = true;
                    } else {
                        self.inspector_pinned = true;
                        self.insp_collapsed = false;
                    }
                }
                egui::Key::F => {
                    if mods.shift {
                        self.cam.frame_scene_animated(&self.doc, &self.selected_ids);
                    } else {
                        self.pie_open = false;
                        self.open_popover = None;
                        self.open_ribbon_group = None;
                        self.context_menu_pos = None;
                        self.palette_open = true;
                        self.popover_opened_this_frame = true;
                        self.palette_query.clear();
                        self.palette_sel = 0;
                    }
                }
                egui::Key::Home => {
                    self.cam.frame_scene_animated(&self.doc, &self.selected_ids);
                }
                egui::Key::G => self.start_modal_move(),
                egui::Key::R => {
                    if !self.selected_ids.is_empty() { self.start_modal_rotate(); }
                    else { self.cam.frame_scene(&self.doc, &self.selected_ids); }
                }
                egui::Key::S if !self.selected_ids.is_empty() => self.start_modal_scale(),
                egui::Key::B if self.picked_edges.as_ref().is_some_and(|p| !p.edge_indices.is_empty()) => {
                    self.start_modal_bevel();
                }
                egui::Key::E => {
                    if self.picked_face.is_some() {
                        self.start_modal_push_pull();
                    } else if let Some(&cid) = self.selected_curve_ids().first() {
                        self.start_modal_extrude_curve(cid);
                    }
                }
                egui::Key::O => {
                    if self.picked_face.is_some() {
                        self.start_modal_shell();
                    } else if let Some(&cid) = self.selected_curve_ids().first() {
                        self.start_modal_offset_curve(cid);
                    }
                }
                egui::Key::P => {
                    if let Some(&cid) = self.selected_curve_ids().first() {
                        self.start_modal_pipe(cid);
                    } else {
                        self.set_toast("Select a 3D Curve for Pipe (P)", true);
                    }
                }
                egui::Key::L => {
                    if self.selected_curve_ids().len() >= 2 {
                        self.exec_cmd(&format!(r#"{{"op":"loft","ids":{}}}"#, Self::ids_json(&self.selected_ids)), false);
                    } else {
                        self.open_tool(CreateTool::Loft);
                    }
                }
                egui::Key::C if self.selected_ids.len() == 1 => self.open_tool(CreateTool::PlaneCut),
                egui::Key::K => self.open_sketch_context(),
                egui::Key::Q if self.selected_ids.len() == 2 => self.do_boolean("difference"),
                egui::Key::H if !self.selected_ids.is_empty() => {
                    self.exec_cmd(&format!(r#"{{"op":"hide_selected","ids":{}}}"#, Self::ids_json(&self.selected_ids)), false);
                }
                egui::Key::Period => {
                    if self.selected_ids.is_empty() {
                        self.exec_cmd(r#"{"op":"show_all"}"#, false);
                    } else {
                        self.exec_cmd(&format!(r#"{{"op":"isolate","ids":{}}}"#, Self::ids_json(&self.selected_ids)), false);
                    }
                }
                egui::Key::Slash => self.cam.frame_scene_animated(&self.doc, &self.selected_ids),
                egui::Key::T => self.shader_mode = if self.shader_mode == 6 { 0 } else { 6 },
                egui::Key::W => self.show_wire = !self.show_wire,
                egui::Key::X | egui::Key::Delete if !self.selected_ids.is_empty() => {
                    self.exec_cmd(&format!(r#"{{"op":"delete","ids":{}}}"#, Self::ids_json(&self.selected_ids)), false);
                }
                _ => {}
            }
        }
    }

    /// Predictable 5-stage CAD `Esc` step-back cascade:
    /// 1. Transient menus/popovers/inline rename -> 2. Help modals -> 3. Active modal ->
    /// 4. Active tool/editor/caliper/picker -> 5. Clear viewport selection.
    pub fn handle_escape_cascade(&mut self) {
        if self.context_menu_pos.is_some()
            || self.pie_open
            || self.open_popover.is_some()
            || self.open_ribbon_group.is_some()
            || self.renaming_body_id.is_some()
        {
            self.context_menu_pos = None;
            self.pie_open = false;
            self.open_popover = None;
            self.open_ribbon_group = None;
            self.renaming_body_id = None;
            return;
        }
        if self.pending_close_tab.is_some() {
            self.pending_close_tab = None;
            return;
        }
        if self.eng.shortcuts_open || self.eng.about_open {
            self.eng.shortcuts_open = false;
            self.eng.about_open = false;
            return;
        }
        if self.modal.is_some() {
            self.cancel_modal(false);
            return;
        }
        if self.measure.active
            || self.box_select_mode
            || self.marquee_drag.is_some()
            || self.create_tool.is_some()
            || self.place_on_canvas
            || self.editing_feature_id.is_some()
        {
            self.measure.active = false;
            self.measure.first = None;
            self.measure.hover = None;
            self.box_select_mode = false;
            self.marquee_drag = None;
            self.create_tool = None;
            self.place_on_canvas = false;
            self.active_snap_pt = None;
            self.editing_feature_id = None;
            return;
        }
        self.selected_ids.clear();
        self.picked_face = None;
        self.picked_edges = None;
        self.picked_cv = None;
    }

    pub fn open_sketch_context(&mut self) {
        self.open_popover = None;
        self.create_tool = None;
        self.modal = None;
        if let Some(pf) = &self.picked_face
            && let Some(b) = self.doc.bodies.iter().find(|x| x.id == pf.body_id)
            && let Some(fm) = b.cache.faces_meta.iter().find(|f| f.face_index == pf.face_index)
        {
            self.sketch.open_on_face(
                &self.cam,
                b.id,
                fm.face_index,
                b.name.clone(),
                fm.centroid,
                fm.normal,
                fm.poly_2d.clone(),
            );
            return;
        }
        let cp_axis = self.cplane.as_ref().map(|cp| Axis3 {
            origin: cp.origin,
            x_axis: cp.u,
            y_axis: cp.v,
            z_axis: cp.n,
        });
        self.sketch.open_world(&self.cam, cp_axis);
    }

    pub fn do_boolean(&mut self, bool_op: &str) {
        if self.selected_ids.len() != 2 {
            return;
        }
        let target_id = self.selected_ids[0];
        let tool_id = self.selected_ids[1];
        let keep = self.params.keep_tool_bool;
        if self.exec_cmd(
            &format!(
                r#"{{"op":"boolean","target_id":{target_id},"tool_id":{tool_id},"bool_op":"{bool_op}","keep_tool":{keep}}}"#
            ),
            false,
        ) {
            self.selected_ids = vec![target_id];
        }
    }

    /// Re-opens an existing Sketch feature from the Parametric Feature Tree directly in the
    /// on-viewport 2D Sketcher so geometry, constraints, projected references, and `=fx` Smart
    /// Dimensions can be edited and regenerated downstream.
    pub fn edit_sketch_feature(&mut self, feat_id: u64) -> bool {
        let Some(feat) = self.doc.features.iter().find(|f| f.id == feat_id).cloned() else {
            return false;
        };
        let Some(snap) = feat.recipe.sketch_snapshot().cloned() else {
            self.set_toast("This feature has no embedded editable 2D sketch snapshot", true);
            return false;
        };
        self.open_popover = None;
        self.create_tool = None;
        self.modal = None;
        self.editing_feature_id = None;

        match feat.recipe {
            crate::features::FeatureRecipe::SketchExtrude {
                plane,
                depth,
                draft_deg,
                symmetric,
                ..
            } => {
                self.sketch.open_edit_feature(
                    &self.cam,
                    feat.id,
                    &feat.name,
                    plane,
                    None,
                    &snap,
                    depth,
                    draft_deg,
                    symmetric,
                    false,
                    360.0,
                );
                true
            }
            crate::features::FeatureRecipe::SketchOnFace {
                body_id,
                face_index,
                depth,
                draft_deg,
                boss,
                ..
            } => {
                let (plane, ref_poly) = self
                    .doc
                    .bodies
                    .iter()
                    .find(|b| b.id == body_id)
                    .and_then(|b| b.cache.faces_meta.iter().find(|f| f.face_index == face_index))
                    .map(|fm| {
                        let n = fm.normal.normalize();
                        let ref_v = if n.x.abs() < 0.9 { DVec3::X } else { DVec3::Y };
                        let u = ref_v.cross(n).normalize();
                        let v = n.cross(u).normalize();
                        (
                            Axis3 {
                                origin: fm.centroid,
                                x_axis: u,
                                y_axis: v,
                                z_axis: n,
                            },
                            fm.poly_2d.clone(),
                        )
                    })
                    .unwrap_or_else(|| (Axis3::world(DVec3::ZERO), Vec::new()));
                let tf = crate::sketch_ui::SketchTargetFace {
                    body_id,
                    face_index,
                    ref_poly,
                };
                self.sketch.open_edit_feature(
                    &self.cam,
                    feat.id,
                    &feat.name,
                    plane,
                    Some(tf),
                    &snap,
                    depth,
                    draft_deg,
                    false,
                    boss,
                    360.0,
                );
                true
            }
            crate::features::FeatureRecipe::SketchRevolve {
                plane, angle_deg, ..
            } => {
                self.sketch.open_edit_feature(
                    &self.cam,
                    feat.id,
                    &feat.name,
                    plane,
                    None,
                    &snap,
                    1.8,
                    0.0,
                    false,
                    false,
                    angle_deg,
                );
                true
            }
            crate::features::FeatureRecipe::SketchCurves { plane, .. } => {
                self.sketch.open_edit_feature(
                    &self.cam,
                    feat.id,
                    &feat.name,
                    plane,
                    None,
                    &snap,
                    1.8,
                    0.0,
                    false,
                    false,
                    360.0,
                );
                true
            }
            _ => false,
        }
    }

    pub fn apply_sketch_submit(&mut self, act: SketchSubmitAction) {
        let edit_fid = match &act {
            SketchSubmitAction::ExtrudeProfiles { editing_feature_id, .. }
            | SketchSubmitAction::SketchOnFace { editing_feature_id, .. }
            | SketchSubmitAction::RevolveProfile { editing_feature_id, .. }
            | SketchSubmitAction::CommitCurves { editing_feature_id, .. } => *editing_feature_id,
        };

        if let Some(fid) = edit_fid {
            let new_recipe = match act {
                SketchSubmitAction::ExtrudeProfiles {
                    plane,
                    profiles,
                    depth,
                    draft_deg,
                    symmetric,
                    sketch,
                    ..
                } => crate::features::FeatureRecipe::SketchExtrude {
                    plane,
                    profiles,
                    depth,
                    draft_deg,
                    symmetric,
                    sketch: Some(sketch),
                },
                SketchSubmitAction::SketchOnFace {
                    body_id,
                    face_index,
                    profiles,
                    depth,
                    draft_deg,
                    boss,
                    sketch,
                    ..
                } => crate::features::FeatureRecipe::SketchOnFace {
                    body_id,
                    face_index,
                    profiles,
                    depth,
                    draft_deg,
                    boss,
                    sketch: Some(sketch),
                },
                SketchSubmitAction::RevolveProfile {
                    plane,
                    profile,
                    axis_origin_2d,
                    axis_dir_2d,
                    angle_deg,
                    sketch,
                    ..
                } => crate::features::FeatureRecipe::SketchRevolve {
                    plane,
                    profile,
                    axis_origin_2d,
                    axis_dir_2d,
                    angle_deg,
                    sketch: Some(sketch),
                },
                SketchSubmitAction::CommitCurves {
                    plane,
                    closed_loops,
                    open_polylines,
                    sketch,
                    ..
                } => crate::features::FeatureRecipe::SketchCurves {
                    plane,
                    closed_loops,
                    open_polylines,
                    sketch: Some(sketch),
                },
            };
            self.sketch.editing_feature_id = None;
            match self.doc.update_sketch_feature(fid, new_recipe, &self.eng.formulas) {
                Ok((_, err)) => {
                    self.sync_doc_changed();
                    if let Some(prev) = self.sketch.saved_cam.take() {
                        self.cam = prev;
                    } else {
                        self.cam.ortho = false;
                        self.cam.snap_view("iso");
                    }
                    self.set_toast(self.doc.last_message.clone(), err > 0);
                }
                Err(e) => self.set_toast(e, true),
            }
            return;
        }

        let (res, snap) = match act {
            SketchSubmitAction::ExtrudeProfiles {
                plane,
                profiles,
                depth,
                draft_deg,
                symmetric,
                sketch,
                ..
            } => (
                self.doc
                    .extrude_sketch_profiles(plane, &profiles, depth, draft_deg, symmetric),
                sketch,
            ),
            SketchSubmitAction::SketchOnFace {
                body_id,
                face_index,
                profiles,
                depth,
                draft_deg,
                boss,
                sketch,
                ..
            } => {
                let r = self
                    .doc
                    .sketch_profiles_on_face(body_id, face_index, &profiles, depth, draft_deg, boss);
                if r.is_ok() {
                    self.picked_face = None;
                }
                (r, sketch)
            }
            SketchSubmitAction::RevolveProfile {
                plane,
                profile,
                axis_origin_2d,
                axis_dir_2d,
                angle_deg,
                sketch,
                ..
            } => (
                self.doc
                    .revolve_sketch_profile(plane, &profile, axis_origin_2d, axis_dir_2d, angle_deg),
                sketch,
            ),
            SketchSubmitAction::CommitCurves {
                plane,
                closed_loops,
                open_polylines,
                sketch,
                ..
            } => (
                self.doc
                    .commit_sketch_curves(plane, &closed_loops, &open_polylines),
                sketch,
            ),
        };
        match res {
            Ok(msg) => {
                self.doc.attach_sketch_snapshot_to_last_feature(snap);
                self.sync_doc_changed();
                if let Some(last) = self.doc.bodies.last()
                    && self.picked_face.is_none()
                {
                    self.select_body(last.id, false);
                }
                // Restore 3D perspective/isometric orientation so user immediately sees the new 3D solid!
                if let Some(prev) = self.sketch.saved_cam.take() {
                    self.cam = prev;
                } else {
                    self.cam.ortho = false;
                    self.cam.snap_view("iso");
                }
                self.set_toast(msg, false);
            }
            Err(e) => self.set_toast(e, true),
        }
    }
}

impl eframe::App for StudioApp {
    fn ui(&mut self, ui: &mut egui::Ui, _frame: &mut eframe::Frame) {
        let ctx = ui.ctx().clone();
        static FOCUS_ONCE: std::sync::atomic::AtomicBool =
            std::sync::atomic::AtomicBool::new(true);
        if FOCUS_ONCE.swap(false, std::sync::atomic::Ordering::Relaxed) {
            ctx.send_viewport_cmd(egui::ViewportCommand::Visible(true));
            ctx.send_viewport_cmd(egui::ViewportCommand::Focus);
        }
        self.popover_opened_this_frame = false;
        self.context_menu_opened_this_frame = false;
        self.clear_expired_toast();
        if self.theme_dirty {
            apply_studio_preset(&ctx, self.theme_preset);
            self.theme_dirty = false;
        }
        let now = Instant::now();
        let dt_sec = now.duration_since(self.last_frame_time).as_secs_f64().clamp(0.0, 0.1);
        self.last_frame_time = now;
        let cam_animating = self.cam.step_animation();
        let asm_anim_active = if self.eng.assembly.anim_playing {
            if let Some(msg) = self.eng.assembly.step_kinematic_animation(&self.doc, dt_sec) {
                self.set_toast(msg, self.eng.assembly.collision_stopped);
            }
            self.eng.assembly.anim_playing
        } else {
            false
        };
        if self.sketch.open {
            if self.sketch.request_look_at {
                let dist = if self.sketch.target_face.is_some() {
                    Some(self.cam.dist.clamp(6.0, 14.0))
                } else {
                    Some(13.5)
                };
                self.cam
                    .look_at_plane(self.sketch.plane.origin, self.sketch.plane.z_axis, dist);
                self.sketch.request_look_at = false;
            }
            self.sketch.handle_keyboard(&ctx);
        } else {
            self.handle_shortcuts(&ctx);
        }

        // SolidCraft-Style 2-Tier Desktop Top Shell & Bottom Feature/Undo History Timeline
        self.show_solidcraft_app_bar(&ctx);
        if !self.sketch.open {
            self.show_solidcraft_ribbon(&ctx);
        }
        self.show_history_timeline_bar(&ctx);

        // Full-bleed wgpu 3D CAD Viewport Canvas
        let theme = self.theme();
        egui::CentralPanel::no_frame().show(ui, |ui| {
            let rect = ui.max_rect();
            self.last_viewport_rect = rect;
            let resp = ui.allocate_rect(rect, Sense::click_and_drag());
            // Keep `last_vp` fresh before sketch ray-snapping so Look At snaps immediately on frame 0!
            self.last_vp = self
                .cam
                .view_proj((rect.width() / rect.height().max(1.0)).max(0.05));
            self.handle_viewport_input(&ctx, rect, &resp);

            let vp_frame = self.build_viewport_frame(rect);
            ui.painter().add(viewport_paint_callback(rect, vp_frame));
            if self.sketch.open {
                self.sketch
                    .paint_viewport_overlay(ui.painter(), &self.last_vp, rect, &theme);
            } else {
                paint_live_viewport_hud(self, ui.painter(), &self.last_vp, rect, &theme);
            }
        });

        // Dynamic Metric Scale Bar (bottom-left architectural ruler; shifts right if Rep or Contour Legend is open)
        let has_left_legend =
            self.shader_mode == 6 || self.eng.active_contour_legend(self.shader_mode).is_some();
        show_viewport_scale_bar(
            &ctx,
            &self.cam,
            self.last_viewport_rect,
            self.eng.unit,
            &theme,
            has_left_legend,
        );
        self.show_engineering_contour_legend(&ctx);

        // Floating HUD Panels (swap Ribbon for dedicated Sketch Ribbon & Palette while Sketching)
        if self.sketch.open {
            self.show_outliner(&ctx);
            self.show_top_right_rig(&ctx);
            self.show_top_popovers(&ctx);
            self.show_viewport_nav_bar(&ctx);
            let was_open = self.sketch.open;
            let cp_axis = self.cplane.as_ref().map(|cp| Axis3 {
                origin: cp.origin,
                x_axis: cp.u,
                y_axis: cp.v,
                z_axis: cp.n,
            });
            if let Some(act) = show_sketch_hud(&ctx, &mut self.sketch, cp_axis, &theme, self.eng.unit, &self.eng.formulas) {
                self.apply_sketch_submit(act);
            } else if was_open && !self.sketch.open {
                // User clicked Cancel Sketch -> restore previous 3D camera cleanly!
                if let Some(prev) = self.sketch.saved_cam.take() {
                    self.cam = prev;
                }
                self.set_toast("Canceled 2D sketch", false);
            }
        } else {
            self.show_viewport_status_bar(&ctx);
            self.show_command_assist_bar(&ctx);
            self.show_outliner(&ctx);
            self.show_top_right_rig(&ctx);
            self.show_top_popovers(&ctx);
            self.show_inspector(&ctx);
            self.show_contextual_action_bar(&ctx);
            self.show_viewport_nav_bar(&ctx);
            self.show_viewport_context_menu(&ctx);
            self.show_command_palette(&ctx);
            self.show_pie_menu(&ctx);
            self.show_engineering_windows(&ctx);
        }
        self.handle_file_drops(&ctx);
        self.show_close_tab_confirm_modal(&ctx);
        self.show_help_modals(&ctx);

        // Keep camera easing, pulsing failure highlight, live modals, assembly motion & sketch preview smooth
        let zebra_animating =
            self.eng.class_a.zebra_animate && matches!(self.shader_mode, 1 | 12);
        if cam_animating
            || self.cam.is_animating()
            || asm_anim_active
            || zebra_animating
            || self.fail_flash.is_some()
            || self.modal.is_some()
            || self.sketch.open
        {
            ctx.request_repaint();
        } else if self.toast_until.is_some() && !self.toast.is_empty() {
            ctx.request_repaint_after(Duration::from_millis(120));
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn studio_app_direct_modeling_modals_cplane_and_frame_generation() {
        let mut app = StudioApp::new_headless();
        assert!(!app.doc.bodies.is_empty());

        // Select starter B-Rep solid, convert selection to edges, launch Bevel modal & confirm
        let brep_id = app
            .doc
            .bodies
            .iter()
            .find(|b| !b.cache.edges_meta.is_empty())
            .expect("starter B-Rep")
            .id;
        app.select_body(brep_id, false);
        app.convert_selection(SelectMode::Edge);
        assert_eq!(app.select_mode, SelectMode::Edge);
        assert!(app.picked_edges.as_ref().is_some_and(|p| !p.edge_indices.is_empty()));

        // Toggle construction plane & build full GPU viewport frame
        app.toggle_construction_plane();
        assert!(app.cplane.is_some());
        let vp_rect = Rect::from_min_size(Pos2::ZERO, Vec2::new(1440.0, 900.0));
        let frame = app.build_viewport_frame(vp_rect);
        assert!(!frame.bodies.is_empty());
        assert!(!frame.dyn_lines.is_empty(), "CPlane + picked edges should emit overlay line batches");

        // Exercise modal Move commit via panic-safe exec_cmd
        app.convert_selection(SelectMode::Body);
        app.start_modal_move();
        if let Some(m) = &mut app.modal
            && let ModalKind::Move { vec, value, .. } = &mut m.kind
        {
            *vec = DVec3::new(1.5, 0.0, 0.0);
            *value = 1.5;
        }
        app.confirm_modal();
        assert!(app.modal.is_none());
        assert!(!app.toast_err, "modal move should succeed: {}", app.toast);

        // Exercise command palette action (creates curve & switches shader mode)
        app.run_action("sh_10");
        assert_eq!(app.shader_mode, 10);
        app.run_action("toggle_combs");
        assert!(app.show_combs);
    }

    #[test]
    fn studio_ui_themes_view_navigator_status_pills_and_headless_egui_pass() {
        let mut app = StudioApp::new_headless();
        assert_eq!(app.theme_mode, ThemeMode::Dark);
        assert_eq!(app.nav_mode, NavWidgetMode::Cube);
        assert_eq!(app.params.quick_fillet_segs, 14);

        let vp_rect = Rect::from_min_size(Pos2::ZERO, Vec2::new(1440.0, 900.0));
        let dark_frame = app.build_viewport_frame(vp_rect);
        assert!(
            dark_frame.backdrop_center[0] < 0.35,
            "dark slate backdrop should be dark ({:?})",
            dark_frame.backdrop_center
        );

        // Toggle to Daylight Light theme & 6-Axis View Compass & Turn Around 180°
        let yaw_before = app.cam.yaw;
        app.run_action("toggle_theme");
        app.run_action("toggle_nav_mode");
        app.run_action("turn_around");
        assert_eq!(app.theme_mode, ThemeMode::Light);
        assert!(app.theme_dirty);
        assert_eq!(app.nav_mode, NavWidgetMode::Compass);
        assert!((app.cam.yaw - (yaw_before + std::f64::consts::PI)).abs() < 1e-9);

        let light_frame = app.build_viewport_frame(vp_rect);
        assert!(
            light_frame.backdrop_center[0] > 0.85,
            "daylight light theme backdrop should be bright ({:?})",
            light_frame.backdrop_center
        );

        // Enable persistent status pill overrides & verify headless egui layout passes cleanly in BOTH themes
        app.section_axis = 3;
        app.section_pos = 1.25;
        app.cam.ortho = true;
        app.shader_mode = 1;
        app.show_wire = true;
        app.select_body(1, false);
        app.toggle_construction_plane();
        app.open_popover = Some(TopPopover::Shade);

        let ctx = egui::Context::default();
        install_studio_fonts(&ctx);
        for mode in [ThemeMode::Dark, ThemeMode::Light] {
            app.theme_mode = mode;
            crate::theme::apply_studio_theme(&ctx, mode);
            let input = egui::RawInput {
                screen_rect: Some(vp_rect),
                ..Default::default()
            };
            let mut out = ctx.run_ui(input, |ui| {
                let c = ui.ctx().clone();
                app.show_solidcraft_app_bar(&c);
                app.show_solidcraft_ribbon(&c);
                app.show_viewport_status_bar(&c);
                app.show_outliner(&c);
                app.show_top_right_rig(&c);
                app.show_top_popovers(&c);
                app.show_inspector(&c);
                app.show_viewport_nav_bar(&c);
                app.show_history_timeline_bar(&c);
            });
            assert!(!out.shapes.is_empty(), "egui must emit UI shapes in {mode:?}");
            out.textures_delta.clear();
        }

        app.clear_selection();
        assert!(app.selected_ids.is_empty());
        assert!(app.picked_edges.is_none());
        assert!(app.picked_face.is_none());
        assert!(app.picked_cv.is_none());
    }

    #[test]
    fn on_viewport_2d_sketcher_extrude_with_holes_revolve_and_headless_ui_pass() {
        let mut app = StudioApp::new_headless();
        app.doc.execute_command(r#"{"op":"preset","preset":"empty"}"#).unwrap();

        // 1. Open on-viewport 2D sketch on World XY, load Plate + Bolt Hole preset (1 profile, 1 hole!)
        app.open_sketch_context();
        assert!(app.sketch.open);
        assert!(app.sketch.request_look_at);
        app.cam.look_at_plane(app.sketch.plane.origin, app.sketch.plane.z_axis, Some(13.5));
        app.sketch.request_look_at = false;
        app.sketch.load_preset_shape("plate_hole");
        assert_eq!(app.sketch.profiles.len(), 1);
        assert_eq!(app.sketch.profiles[0].holes.len(), 1);

        // 2. Render full headless egui Sketch Ribbon + Sketch Palette + 3D Viewport Sketch Overlay!
        let vp_rect = Rect::from_min_size(Pos2::ZERO, Vec2::new(1440.0, 900.0));
        app.last_vp = app.cam.view_proj(vp_rect.width() / vp_rect.height());
        let ctx = egui::Context::default();
        install_studio_fonts(&ctx);
        apply_studio_preset(&ctx, ThemePreset::DarkSlate);
        let theme = app.theme();
        let input = egui::RawInput {
            screen_rect: Some(vp_rect),
            ..Default::default()
        };
        let mut out = ctx.run_ui(input, |ui| {
            let c = ui.ctx().clone();
            app.sketch.paint_viewport_overlay(ui.painter(), &app.last_vp, vp_rect, &theme);
            let _ = show_sketch_hud(&c, &mut app.sketch, None, &theme, app.eng.unit, &app.eng.formulas);
        });
        assert!(!out.shapes.is_empty(), "sketch ribbon, palette & overlay must paint cleanly");
        out.textures_delta.clear();

        // 3. Commit Plate + Hole into 3D -> watertight genus-1 solid (χ = 0) with exact holed volume!
        let profiles = app.sketch.profiles.clone();
        let plane = app.sketch.plane;
        let snap = app.sketch.to_snapshot();
        app.apply_sketch_submit(SketchSubmitAction::ExtrudeProfiles {
            plane,
            profiles,
            depth: 2.0,
            draft_deg: 0.0,
            symmetric: false,
            sketch: snap,
            editing_feature_id: None,
        });
        assert!(!app.toast_err, "plate+hole extrude failed: {}", app.toast);
        let plate_body = app.doc.bodies.last().expect("extruded plate with hole");
        if let BodyKind::SolidBRep { brep, solid } = &plate_body.kind {
            let rep = brep.validate_solid(*solid);
            assert!(
                rep.is_closed_manifold && rep.unmatched_half_edges == 0,
                "holed plate must be watertight: {rep:?}"
            );
            assert_eq!(rep.euler_characteristic, 0, "plate with 1 through-hole must have χ = 0");
            assert!(
                !brep.contains_point(*solid, DVec3::new(0.0, 0.0, 1.0)),
                "center bolt hole must be hollow!"
            );
        } else {
            panic!("expected SolidBRep");
        }

        // 4. Commit a revolved 2D sketch profile directly into a watertight 3D solid!
        app.sketch.load_preset_shape("rect");
        for pt in app.sketch.sketch.points.iter_mut().skip(1) {
            pt.pos.x += 4.0;
        }
        app.sketch.recompute();
        let rev_prof = app.sketch.profiles[0].outer.clone();
        let rev_snap = app.sketch.to_snapshot();
        app.apply_sketch_submit(SketchSubmitAction::RevolveProfile {
            plane: Axis3::world(DVec3::ZERO),
            profile: rev_prof,
            axis_origin_2d: kernel_math::DVec2::ZERO,
            axis_dir_2d: kernel_math::DVec2::new(0.0, 1.0),
            angle_deg: 360.0,
            sketch: rev_snap,
            editing_feature_id: None,
        });
        assert!(!app.toast_err, "sketch revolve failed: {}", app.toast);
        let rev_body = app.doc.bodies.last().expect("revolved sketch solid");
        if let BodyKind::SolidBRep { brep, solid } = &rev_body.kind {
            let rep = brep.validate_solid(*solid);
            assert!(rep.is_closed_manifold && rep.unmatched_half_edges == 0);
        } else {
            panic!("expected SolidBRep from sketch revolve");
        }

        // 5. Phase 10 Sketch curves presets: Ellipse, Arc Slot, Filleted Rect Plate
        for preset in ["ellipse", "arc_slot", "filleted_rect"] {
            app.sketch.load_preset_shape(preset);
            assert!(
                !app.sketch.profiles.is_empty(),
                "Sketch preset '{preset}' must produce a valid closed profile"
            );
        }
    }

    #[test]
    fn desktop_chrome_all_seven_workbenches_2d_viewers_3d_overlays_and_multiformat_io() {
        let mut app = StudioApp::new_headless();
        let vp_rect = Rect::from_min_size(Pos2::ZERO, Vec2::new(1480.0, 920.0));
        app.last_viewport_rect = vp_rect;
        app.last_vp = app.cam.view_proj(vp_rect.width() / vp_rect.height());

        let brep_id = app
            .doc
            .bodies
            .iter()
            .find(|b| matches!(b.kind, BodyKind::SolidBRep { .. }))
            .expect("starter B-Rep")
            .id;
        app.select_body(brep_id, false);
        let target_body = app.doc.bodies.iter().find(|b| b.id == brep_id).unwrap().clone();

        // 1. Symbolic Formula Sheet (`ParamSheet`)
        assert!(app.eng.formulas.error.is_none());
        assert!((app.eng.formulas.evaluated["flange_h"] - 20.0).abs() < 1e-9);
        app.eng.formulas.open = true;

        // 2. Sheet Metal Fold 3D + Unfold 2D + Concave Nesting + DXF
        let (sm_id, _) = app.eng.sheet_metal.fold_into_doc(&mut app.doc).expect("sheet metal fold");
        app.sync_doc_changed();
        assert!(app.doc.bodies.iter().any(|b| b.id == sm_id));
        app.eng.sheet_metal.unfold_now().expect("sheet metal unfold");
        let _ = app.eng.sheet_metal.run_nesting();
        assert!(app.eng.sheet_metal.export_dxf().unwrap().1.contains("PART_CONTOURS"));

        // 3. Assembly Gearbox SE(3) + BVH + Tolerance Stack-Up + STEP Assembly
        let _ = app.eng.assembly.solve_gearbox();
        let _ = app.eng.assembly.run_tolerance_analysis();
        assert!(app.eng.assembly.export_step().unwrap().1.contains("NEXT_ASSEMBLY_USAGE_OCCURRENCE"));

        // 4. Inspect, Mold, QEM Decimation, Isotropic Remeshing & Mass/Distance/Section
        app.set_workbench(ActiveWorkbench::Inspect);
        let _ = app.eng.inspect.compute_mass(&target_body);
        let _ = app.eng.inspect.compute_section(&target_body);
        app.eng.inspect.analyze_features_and_mold(&target_body).expect("features + mold");
        let sm_body = app.doc.bodies.iter().find(|b| b.id == sm_id).unwrap().clone();
        app.eng.inspect.measure_between(&target_body, &sm_body).expect("shortest distance");
        let insp_frame = app.build_viewport_frame(vp_rect);
        assert!(!insp_frame.dyn_lines.is_empty() && !insp_frame.dyn_points.is_empty());

        app.eng.inspect.run_qem_decimate(&mut app.doc, sm_id).expect("QEM decimate");
        app.eng.inspect.run_isotropic_remesh(&mut app.doc, sm_id).expect("isotropic remesh");
        app.sync_doc_changed();

        // 5. Multi-Format StudioDoc I/O Round-Trips (.aetherb, IGES 5.3, .3mf, .obj, .ply Binary)
        let (_, aeth_bytes) = app.doc.export_aetherb(Some(brep_id)).expect("export .aetherb");
        app.doc.import_aetherb_bytes("reopened", &aeth_bytes).expect("import .aetherb");
        let (_, iges_txt) = app.doc.export_iges(Some(brep_id)).expect("export IGES");
        app.doc.import_iges_text("reopened_igs", &iges_txt).expect("import IGES");
        let (_, tm_bytes) = app.doc.export_3mf(Some(brep_id)).expect("export 3MF");
        assert_eq!(&tm_bytes[0..4], b"PK\x03\x04");
        let (_, obj_txt) = app.doc.export_obj(Some(sm_id)).expect("export OBJ");
        app.doc.import_obj_text("reopened_obj", &obj_txt).expect("import OBJ");
        let (_, ply_bytes) = app.doc.export_ply(Some(sm_id), true).expect("export PLY binary");
        app.doc.import_ply_bytes("reopened_ply", &ply_bytes).expect("import PLY binary");
        app.sync_doc_changed();

        // 6. Headless egui rendering pass across ALL 4 workbenches, 2-Tier App Bar + CAD Ribbon,
        //    Floating Browser, View Compass, Nav Pill, History Timeline, Formula Sheet,
        //    Sheet Metal 2D Canvas, Tolerance Histogram & Modals!
        app.eng.shortcuts_open = true;
        app.eng.about_open = true;
        let ctx = egui::Context::default();
        install_studio_fonts(&ctx);
        apply_studio_preset(&ctx, ThemePreset::DarkSlate);
        for wb in ActiveWorkbench::ALL {
            app.set_workbench(wb);
            let input = egui::RawInput {
                screen_rect: Some(vp_rect),
                ..Default::default()
            };
            let mut out = ctx.run_ui(input, |ui| {
                let c = ui.ctx().clone();
                app.show_solidcraft_app_bar(&c);
                app.show_solidcraft_ribbon(&c);
                app.show_outliner(&c);
                app.show_top_right_rig(&c);
                app.show_inspector(&c);
                app.show_viewport_nav_bar(&c);
                app.show_history_timeline_bar(&c);
                app.show_engineering_windows(&c);
                app.show_help_modals(&c);
            });
            assert!(!out.shapes.is_empty(), "Headless egui frame empty for workbench {wb:?}");
            out.textures_delta.clear();
        }
    }

    #[test]
    fn solidcraft_shell_65_hidpi_icons_fonts_four_themes_ribbon_tabs_and_auto_inspector() {
        use crate::svg_icons::{StudioIcon, rasterize_icon};

        // 1. Verify all 100 tiny-skia CAD & monochrome icons rasterize cleanly in Dark & Light
        assert_eq!(StudioIcon::ALL.len(), 100);
        for icon in StudioIcon::ALL {
            for dark in [false, true] {
                let img = rasterize_icon(icon, icon.default_accent(), dark, 64);
                assert_eq!(img.resolution(), [64, 64]);
                let non_empty = img.pixels().iter().filter(|p| p.a() > 20).count();
                assert!(
                    non_empty >= 48,
                    "StudioIcon::{icon:?} (dark={dark}) rendered too few opaque pixels ({non_empty})"
                );
            }
        }
        // Verify previously-shared & newly dedicated CAD icons render distinct artwork
        for (a, b) in [
            (StudioIcon::AetherMark, StudioIcon::WorkspaceDesign),
            (StudioIcon::ClassA, StudioIcon::CoonsSquare),
            (StudioIcon::CamMill, StudioIcon::CamPocket),
            (StudioIcon::CamMill, StudioIcon::CamFiveAxis),
            (StudioIcon::FeaMesh, StudioIcon::FeaThermal),
            (StudioIcon::ZebraStripes, StudioIcon::Isophotes),
            (StudioIcon::SketchRect, StudioIcon::Box),
            (StudioIcon::SketchArc, StudioIcon::Spline),
        ] {
            let ia = rasterize_icon(a, a.default_accent(), true, 64);
            let ib = rasterize_icon(b, b.default_accent(), true, 64);
            assert_ne!(ia.pixels(), ib.pixels(), "Icons {a:?} and {b:?} must render distinct artwork");
        }

        // 2. Auto-hiding Right Inspector stays hidden when idle in Modeling, pops open on selection/tool/workbench
        let mut app = StudioApp::new_headless();
        assert!(!app.inspector_visible(), "Inspector should auto-hide when idle in Modeling");
        app.select_body(1, false);
        assert!(app.inspector_visible(), "Inspector should appear when a body is selected");
        app.clear_selection();
        assert!(!app.inspector_visible(), "Inspector should auto-hide again after clearing selection");
        app.open_tool(CreateTool::Box);
        assert!(app.inspector_visible(), "Inspector should appear when a creation tool is opened");
        app.create_tool = None;
        app.set_workbench(ActiveWorkbench::SheetMetal);
        assert!(app.inspector_visible(), "Inspector should appear in Engineering workbenches");
        app.set_workbench(ActiveWorkbench::Modeling);
        assert!(!app.inspector_visible());

        // 3. Render complete SolidCraft shell across all 4 ThemePresets & all 8 RibbonTabs + Dropdowns
        let vp_rect = Rect::from_min_size(Pos2::ZERO, Vec2::new(1480.0, 920.0));
        let ctx = egui::Context::default();
        install_studio_fonts(&ctx);
        for preset in ThemePreset::ALL {
            app.set_theme_preset(preset);
            apply_studio_preset(&ctx, preset);
            let frame = app.build_viewport_frame(vp_rect);
            if preset == ThemePreset::DaylightStudio {
                assert!(frame.backdrop_center[0] > 0.85);
            } else {
                assert!(frame.backdrop_center[0] < 0.35);
            }
            for tab in RibbonTab::ALL {
                app.select_ribbon_tab(tab);
                app.open_ribbon_group = Some("__workspace");
                let input = egui::RawInput {
                    screen_rect: Some(vp_rect),
                    ..Default::default()
                };
                let mut out = ctx.run_ui(input, |ui| {
                    let c = ui.ctx().clone();
                    app.show_solidcraft_app_bar(&c);
                    app.show_solidcraft_ribbon(&c);
                    app.show_outliner(&c);
                    app.show_top_right_rig(&c);
                    app.show_inspector(&c);
                    app.show_viewport_nav_bar(&c);
                    app.show_history_timeline_bar(&c);
                });
                assert!(
                    !out.shapes.is_empty(),
                    "SolidCraft shell failed for preset {preset:?} / tab {tab:?}"
                );
                out.textures_delta.clear();
            }
        }
    }

    #[test]
    fn workstation_multitabs_prefs_camera_anim_ghosts_rename_history_scrub_and_ctx_menu() {
        let mut app = StudioApp::new_headless();
        let vp_rect = Rect::from_min_size(Pos2::ZERO, Vec2::new(1480.0, 920.0));

        // 1. Persistent User Preferences round-trip & recent-file deduplication
        let mut prefs = StudioPrefs {
            theme_preset: ThemePreset::Blueprint,
            unit: crate::workbenches::LengthUnit::Inch,
            nav_mode: NavWidgetMode::Compass,
            ..Default::default()
        };
        prefs.record_recent("C:\\parts\\gearbox.step");
        prefs.record_recent("C:\\parts\\bracket.aetherb");
        prefs.record_recent("C:\\parts\\gearbox.step");
        assert_eq!(prefs.recent_files.len(), 2);
        assert_eq!(prefs.recent_files[0], "C:\\parts\\gearbox.step");
        let parsed = StudioPrefs::from_text(&prefs.to_text());
        assert_eq!(parsed, prefs);

        // 2. Multi-Document Tabs: spawn second tab, create box in Tab 2, switch back to Tab 1 & verify isolation
        let tab1_id = app.active_tab_id;
        let tab1_bodies = app.doc.bodies.len();
        app.new_document_tab("empty");
        let tab2_id = app.active_tab_id;
        assert_ne!(tab1_id, tab2_id);
        assert_eq!(app.tab_summaries().len(), 2);
        assert_eq!(app.doc.bodies.len(), 0);
        assert!(app.exec_cmd(r#"{"op":"create_box","w":4,"d":3,"h":2}"#, false));
        assert_eq!(app.doc.bodies.len(), 1);
        app.switch_to_tab(tab1_id);
        assert_eq!(app.doc.bodies.len(), tab1_bodies);
        app.switch_to_tab(tab2_id);
        assert_eq!(app.doc.bodies.len(), 1);

        // 3. Inline Body Rename + Appearance Color Swatch + Operation History Timeline Scrubbing
        let box_id = app.doc.bodies[0].id;
        app.start_rename_body(box_id);
        app.rename_buf = "Main Housing".into();
        app.commit_rename_body();
        assert_eq!(app.doc.bodies[0].name, "Main Housing");
        assert!(app.exec_cmd(
            &format!(r#"{{"op":"set_color","id":{box_id},"r":0.74,"g":0.48,"b":0.46}}"#),
            false
        ));
        let (past, future) = app.doc.history_timeline();
        assert_eq!(past.len(), 3, "box + rename + set_color = 3 tracked history ops");
        assert!(future.is_empty());
        // Scrub all the way back to step 0, then roll forward to step 2 (renamed, before color)!
        assert_eq!(app.doc.jump_to_history(0), 3);
        assert!(app.doc.bodies.is_empty());
        assert_eq!(app.doc.jump_to_history(2), 2);
        assert_eq!(app.doc.bodies.len(), 1);
        assert_eq!(app.doc.bodies[0].name, "Main Housing");
        app.sync_doc_changed();

        // 4. Smooth Animated Camera Transitions + Metric Scale computation
        app.cam.snap_view_animated("top");
        assert!(app.cam.is_animating());
        let _ = app.cam.step_animation();
        assert!(app.cam.pixels_per_world_unit(vp_rect.height()) > 5.0);

        // 5. Live 3D Wireframe Ghost Previews + Hover Pre-Selection + Contact Shadow Disk
        app.select_body(box_id, false);
        app.hover_body_id = Some(box_id);
        for tool in [
            CreateTool::Box,
            CreateTool::Cylinder,
            CreateTool::Sphere,
            CreateTool::PlaneCut,
            CreateTool::Mirror,
            CreateTool::Array,
        ] {
            app.create_tool = Some(tool);
            let frame = app.build_viewport_frame(vp_rect);
            assert!(
                !frame.dyn_lines.is_empty(),
                "CreateTool::{tool:?} must emit live 3D wireframe ghost preview lines"
            );
            assert!(frame.shadow_disk[3] > 0.0, "Contact shadow disk should be active");
        }
        app.create_tool = None;

        // 6. Headless egui pass for Multi-Tab App Bar, Context Menu, Scale Bar & History Scrubber
        let ctx = egui::Context::default();
        install_studio_fonts(&ctx);
        apply_studio_preset(&ctx, ThemePreset::DarkSlate);
        app.context_menu_pos = Some(Pos2::new(500.0, 400.0));
        let input = egui::RawInput {
            screen_rect: Some(vp_rect),
            ..Default::default()
        };
        let mut out = ctx.run_ui(input, |ui| {
            let c = ui.ctx().clone();
            let t = app.theme();
            app.show_solidcraft_app_bar(&c);
            app.show_solidcraft_ribbon(&c);
            app.show_outliner(&c);
            app.show_inspector(&c);
            app.show_viewport_nav_bar(&c);
            app.show_viewport_context_menu(&c);
            app.show_history_timeline_bar(&c);
            show_viewport_scale_bar(&c, &app.cam, vp_rect, app.eng.unit, &t, false);
        });
        assert!(!out.shapes.is_empty());
        out.textures_delta.clear();

        // Close Tab 2 cleanly -> returns to Tab 1
        app.close_tab(tab2_id);
        assert_eq!(app.tab_summaries().len(), 1);
        assert_eq!(app.active_tab_id, tab1_id);
    }

    #[test]
    fn measure_caliper_marquee_box_select_named_views_and_aetherproj_roundtrip() {
        use crate::measure::{MeasurePoint, MeasureSnapKind};
        use crate::project_io::{decode_project_bytes, encode_project_bytes};

        let mut app = StudioApp::new_headless();
        let vp_rect = Rect::from_min_size(Pos2::ZERO, Vec2::new(1480.0, 920.0));
        app.last_vp = app.cam.view_proj(vp_rect.width() / vp_rect.height());

        // 1. 3D Point-to-Point Caliper / Measure tool snapping + 2-click pin + 3D overlays
        app.run_action("measure");
        assert!(app.measure.active);
        assert!(app.inspector_visible(), "Measure inspector must auto-open");
        let p_a = MeasurePoint {
            pos: DVec3::new(0.0, 0.0, 0.0),
            kind: MeasureSnapKind::Vertex,
            body_id: Some(1),
        };
        let p_b = MeasurePoint {
            pos: DVec3::new(3.0, 4.0, 0.0),
            kind: MeasureSnapKind::EdgeMidpoint,
            body_id: Some(1),
        };
        assert!(app.measure.click_point(p_a).is_none());
        let entry = app.measure.click_point(p_b).expect("2nd click pins caliper measurement");
        assert!((entry.distance() - 5.0).abs() < 1e-12);
        assert!(entry.elevation_angle_deg().abs() < 1e-12);
        app.measure.hover = Some(p_b);
        let frame = app.build_viewport_frame(vp_rect);
        assert!(!frame.dyn_lines.is_empty() && !frame.dyn_points.is_empty());

        // 2. Window (L->R) vs Crossing (R->L) Marquee Box Selection
        let full_window = select_bodies_in_marquee(
            &app.doc,
            &app.last_vp,
            vp_rect,
            Pos2::new(10.0, 10.0),
            Pos2::new(1470.0, 910.0),
        );
        assert_eq!(
            full_window.len(),
            app.doc.bodies.len(),
            "Full-viewport L->R window marquee must select all visible unlocked bodies"
        );
        let center_cross = select_bodies_in_marquee(
            &app.doc,
            &app.last_vp,
            vp_rect,
            Pos2::new(920.0, 620.0),
            Pos2::new(560.0, 300.0),
        );
        assert!(!center_cross.is_empty(), "R->L crossing marquee over scene center must select touched bodies");

        // 3. Full Multi-Body .aetherproj round-trip (B-Rep, Curved, Curve, NURBS, Bézier, SubD, SDF + Named Views + Formulas)
        assert!(app.exec_cmd(r#"{"op":"create_curve","kind":"circle","r":1.5}"#, false));
        assert!(app.exec_cmd(r#"{"op":"create_revolve","base_r":1.5,"neck_r":0.8,"h":3.0,"sweep_deg":180}"#, false));
        assert!(app.exec_cmd(r#"{"op":"create_class_a","crown_a":0.3,"crown_b":-0.5,"continuity":"G3","fair":true}"#, false));
        assert!(app.exec_cmd(r#"{"op":"create_subd","topo":"cube","valence":4,"levels":1,"polynomial":true}"#, false));
        assert!(app.exec_cmd(r#"{"op":"create_sdf","mode":"sharp","blend_k":0.0,"res":16}"#, false));
        app.save_named_view();
        app.cam.snap_view("top");
        app.save_named_view();
        assert_eq!(app.named_views.len(), 2);

        let orig_count = app.doc.bodies.len();
        let orig_names: Vec<String> = app.doc.bodies.iter().map(|b| b.name.clone()).collect();
        let bytes = encode_project_bytes(
            &app.doc,
            &app.cam,
            &app.named_views,
            &app.eng.formulas.rows,
        )
        .expect("encode .aetherproj");

        // Verify IEEE CRC-32 catches corruption cleanly
        let mut corrupt = bytes.clone();
        corrupt[10] ^= 0xFF;
        assert!(decode_project_bytes(&corrupt).is_err(), "Corrupt .aetherproj must be rejected");

        // Reload into a brand-new StudioApp and verify lossless preservation
        let mut reloaded = StudioApp::new_headless();
        reloaded
            .load_project_bytes("ReloadedAssembly", &bytes)
            .expect("decode .aetherproj");
        assert_eq!(reloaded.doc.bodies.len(), orig_count);
        let new_names: Vec<String> = reloaded.doc.bodies.iter().map(|b| b.name.clone()).collect();
        assert_eq!(new_names, orig_names);
        assert_eq!(reloaded.named_views.len(), 2);
        assert_eq!(reloaded.active_tab_title, "ReloadedAssembly");

        // 4. Headless egui pass exercising Measure Inspector, Live Viewport HUD, Marquee & 2-col Tool Dialog
        app.marquee_drag = Some((Pos2::new(300.0, 200.0), Pos2::new(620.0, 480.0)));
        app.create_tool = Some(CreateTool::Box);
        let ctx = egui::Context::default();
        install_studio_fonts(&ctx);
        apply_studio_preset(&ctx, ThemePreset::DarkSlate);
        let input = egui::RawInput {
            screen_rect: Some(vp_rect),
            ..Default::default()
        };
        let mut out = ctx.run_ui(input, |ui| {
            let c = ui.ctx().clone();
            let t = app.theme();
            paint_live_viewport_hud(&app, ui.painter(), &app.last_vp, vp_rect, &t);
            app.show_viewport_status_bar(&c);
            app.show_outliner(&c);
            app.show_inspector(&c);
            app.show_viewport_nav_bar(&c);
        });
        assert!(!out.shapes.is_empty());
        out.textures_delta.clear();
    }

    #[test]
    fn ui_polish_p0_p1_theme_fidelity_units_toast_narrow_window_sketch_ribbon_and_all_2col_dialogs() {
        use crate::workbenches::LengthUnit;

        // 1. ThemePreset context fidelity: StudioTheme::from_ctx preserves Graphite & Blueprint!
        let ctx = egui::Context::default();
        install_studio_fonts(&ctx);
        for preset in ThemePreset::ALL {
            apply_studio_preset(&ctx, preset);
            let expected = StudioTheme::for_preset(preset);
            let resolved = StudioTheme::from_ctx(&ctx);
            assert_eq!(resolved.accent, expected.accent, "from_ctx accent mismatch for {preset:?}");
            assert_eq!(resolved.ribbon_bg, expected.ribbon_bg, "from_ctx ribbon_bg mismatch for {preset:?}");
            assert_eq!(resolved.app_bar_bg, expected.app_bar_bg, "from_ctx app_bar_bg mismatch for {preset:?}");
        }

        // 2. Auto-expiring toast lifecycle
        let mut app = StudioApp::new_headless();
        app.set_toast("Saved part", false);
        assert!(app.toast_opacity() > 0.9);
        app.toast_until = Some(Instant::now() - Duration::from_secs(1));
        app.clear_expired_toast();
        assert!(app.toast.is_empty());
        assert_eq!(app.toast_opacity(), 0.0);

        // 3. Quick .aetherproj save directly to active_file_path
        let tmp_proj = std::env::temp_dir().join("aether_studio_quick_save_test.aetherproj");
        app.active_file_path = Some(tmp_proj.to_string_lossy().to_string());
        app.save_project_quick();
        assert!(!app.toast_err, "quick project save failed: {}", app.toast);
        let saved_bytes = std::fs::read(&tmp_proj).expect("quick-saved .aetherproj exists");
        let _ = std::fs::remove_file(&tmp_proj);
        assert!(crate::project_io::decode_project_bytes(&saved_bytes).is_ok());

        // 4. Narrow 1024x720 window stress pass: 6 open tabs, Blueprint & Daylight themes,
        //    unified HiDPI Sketch Ribbon, collapsed/expanded Browser nodes, and ALL 20 2-col CreateTool dialogs!
        for _ in 0..5 {
            app.new_document_tab("empty");
        }
        assert_eq!(app.tab_summaries().len(), 6);
        app.eng.unit = LengthUnit::Inch;
        app.section_axis = 1;
        app.section_pos = 2.0;

        let narrow_rect = Rect::from_min_size(Pos2::ZERO, Vec2::new(1024.0, 720.0));
        app.last_viewport_rect = narrow_rect;
        app.last_vp = app.cam.view_proj(narrow_rect.width() / narrow_rect.height());

        let all_tools = [
            CreateTool::CurveSpline,
            CreateTool::CurveCircle,
            CreateTool::CurveSlot,
            CreateTool::CurveLine,
            CreateTool::Box,
            CreateTool::Cylinder,
            CreateTool::Sphere,
            CreateTool::Loft,
            CreateTool::Sweep,
            CreateTool::Square,
            CreateTool::Xnurbs,
            CreateTool::G2Fillet,
            CreateTool::Revolve,
            CreateTool::ClassA,
            CreateTool::Subd,
            CreateTool::Sdf,
            CreateTool::Mirror,
            CreateTool::Array,
            CreateTool::PlaneCut,
            CreateTool::Thicken,
            CreateTool::SurfaceFillet,
            CreateTool::FreeformBlend,
            CreateTool::TubeOffset,
            CreateTool::CornerBlend,
            CreateTool::FillSurface,
            CreateTool::Evaluate,
        ];
        for (idx, tool) in all_tools.into_iter().enumerate() {
            let preset = ThemePreset::ALL[idx % ThemePreset::ALL.len()];
            app.set_theme_preset(preset);
            apply_studio_preset(&ctx, preset);
            app.browser_doc_nodes_open = idx % 2 == 1;
            app.create_tool = Some(tool);
            let input = egui::RawInput {
                screen_rect: Some(narrow_rect),
                ..Default::default()
            };
            let mut out = ctx.run_ui(input, |ui| {
                let c = ui.ctx().clone();
                app.show_solidcraft_app_bar(&c);
                app.show_solidcraft_ribbon(&c);
                app.show_viewport_status_bar(&c);
                app.show_outliner(&c);
                app.show_top_right_rig(&c);
                app.show_inspector(&c);
                app.show_viewport_nav_bar(&c);
                app.show_history_timeline_bar(&c);
            });
            assert!(!out.shapes.is_empty(), "empty frame for narrow window / {tool:?}");
            out.textures_delta.clear();
        }
        app.create_tool = None;

        // 5. Unified Full-Width HiDPI 2D Sketch Ribbon + Sketch Palette on 1024x720 in Blueprint theme
        app.set_theme_preset(ThemePreset::Blueprint);
        apply_studio_preset(&ctx, ThemePreset::Blueprint);
        app.open_sketch_context();
        app.sketch.load_preset_shape("plate_hole");
        let theme = app.theme();
        let input = egui::RawInput {
            screen_rect: Some(narrow_rect),
            ..Default::default()
        };
        let mut out = ctx.run_ui(input, |ui| {
            let c = ui.ctx().clone();
            app.show_solidcraft_app_bar(&c);
            app.show_outliner(&c);
            app.show_top_right_rig(&c);
            app.show_viewport_nav_bar(&c);
            let _ = show_sketch_hud(&c, &mut app.sketch, None, &theme, app.eng.unit, &app.eng.formulas);
            app.show_history_timeline_bar(&c);
        });
        assert!(!out.shapes.is_empty(), "unified HiDPI Sketch Ribbon must render cleanly on 1024x720");
        out.textures_delta.clear();
    }

    #[test]
    fn ui_p2_2d_viewer_zoom_pan_fx_eval_select_all_dirty_tab_guard_modal_strip_and_pie_mesh() {
        use crate::workbenches::Canvas2DView;

        // 1. Canvas2DView cursor-anchored zoom, pan & reset math
        let mut v = Canvas2DView::default();
        assert!((v.zoom - 1.0).abs() < 1e-6);
        v.zoom_by(2.0, [40.0, -20.0]);
        assert!((v.zoom - 2.0).abs() < 1e-6);
        assert!((v.pan_x - (-40.0)).abs() < 1e-5);
        assert!((v.pan_y - 20.0).abs() < 1e-5);
        v.pan_by(15.0, -5.0);
        assert!((v.pan_x - (-25.0)).abs() < 1e-5);
        v.reset();
        assert_eq!(v, Canvas2DView::default());

        // 2. FormulaSheetState::eval_expr algebraic evaluation against ParamSheet vars
        let mut app = StudioApp::new_headless();
        let val = app.eng.formulas.eval_expr("=base_w / 10 + wall_t").expect("eval formula");
        assert!((val - 6.0).abs() < 1e-9, "40/10 + 2.0 = 6.0, got {val}");
        assert!(app.eng.formulas.eval_expr("unknown_var + 1").is_err());

        // 3. Ctrl+A Select All respects visibility & lock state
        let total_starter = app.doc.bodies.len();
        assert!(total_starter >= 1);
        app.doc.bodies[0].locked = true;
        app.select_all_bodies();
        assert_eq!(app.selected_ids.len(), total_starter - 1);
        app.doc.bodies[0].locked = false;
        app.select_all_bodies();
        assert_eq!(app.selected_ids.len(), total_starter);

        // 4. Dirty-Tab Close Guard: clean tab closes directly; dirty tab opens confirmation modal!
        app.new_document_tab("empty");
        let clean_tab = app.active_tab_id;
        app.request_close_tab(clean_tab);
        assert!(app.pending_close_tab.is_none(), "clean tab should close without prompting");
        assert_eq!(app.tab_summaries().len(), 1);

        app.new_document_tab("empty");
        let dirty_tab = app.active_tab_id;
        assert!(app.exec_cmd(r#"{"op":"create_box","w":4,"d":3,"h":2}"#, false));
        app.request_close_tab(dirty_tab);
        assert_eq!(app.pending_close_tab, Some(dirty_tab), "dirty tab must trigger confirmation modal");

        // 5. Headless egui pass rendering: Dirty-Tab Confirm Modal, Interactive Live Modal Strip
        //    (Move / Rotate / Bevel), Quad-Strip Radial Pie Menu, and Sheet Metal Zoom/Pan 2D Viewer!
        let vp_rect = Rect::from_min_size(Pos2::ZERO, Vec2::new(1440.0, 900.0));
        let ctx = egui::Context::default();
        install_studio_fonts(&ctx);
        apply_studio_preset(&ctx, ThemePreset::DarkSlate);

        let body = app.doc.bodies[0].clone();
        app.select_body(body.id, false);
        app.eng.sheet_metal.unfold_now().expect("sheet metal unfold");
        app.eng.sheet_metal.view.zoom_by(1.4, [0.0, 0.0]);
        app.start_modal_move();
        app.pie_open = true;

        let input = egui::RawInput {
            screen_rect: Some(vp_rect),
            ..Default::default()
        };
        let mut out = ctx.run_ui(input, |ui| {
            let c = ui.ctx().clone();
            app.show_viewport_nav_bar(&c);
            app.show_close_tab_confirm_modal(&c);
            app.show_pie_menu(&c);
            app.show_engineering_windows(&c);
        });
        assert!(!out.shapes.is_empty(), "P2 interactive overlays must emit shapes cleanly");
        out.textures_delta.clear();
    }

    #[test]
    fn engineering_viz_gpu_draft_curvature_legend_and_live_section_area() {
        use crate::workbenches::compute_live_section_contours;

        let mut app = StudioApp::new_headless();
        assert!(app.exec_cmd(r#"{"op":"preset","preset":"empty"}"#, true));
        // Create exact 3 x 3 x 2 B-Rep box centered at (0, 0, 1) -> Z in [0, 2], X in [-1.5, 1.5], Y in [-1.5, 1.5]
        assert!(app.exec_cmd(r#"{"op":"create_box","w":3.0,"d":3.0,"h":2.0,"x":0,"y":0,"z":0}"#, false));
        let box_body = app.doc.bodies[0].clone();
        app.select_body(box_body.id, false);
        let vp_rect = Rect::from_min_size(Pos2::ZERO, Vec2::new(1440.0, 900.0));

        // 1. Live Section Cutaway Plane Contour & Exact Cross-Section Area
        let (z_segs, z_area) = compute_live_section_contours(&app.doc, 3, 1.0);
        assert!(!z_segs.is_empty(), "Z=1.0 section cut must emit closed contour segments");
        assert!(
            (z_area - 9.0).abs() < 1e-4,
            "3x3 box sliced at Z=1.0 must have exact area 9.0, got {z_area}"
        );
        let (x_segs, x_area) = compute_live_section_contours(&app.doc, 1, 0.0);
        assert!(!x_segs.is_empty());
        assert!(
            (x_area - 6.0).abs() < 1e-4,
            "3x2 YZ cross-section at X=0.0 must have exact area 6.0, got {x_area}"
        );
        app.section_axis = 3;
        app.section_pos = 1.0;
        let sec_frame = app.build_viewport_frame(vp_rect);
        assert!((app.live_section_area - 9.0).abs() < 1e-4);
        assert!(!sec_frame.dyn_lines.is_empty());
        app.section_axis = 0;

        // 2. Curvature & GPU Mold Draft Analysis (shader_mode = 3 & 11) + Floating Engineering Legends
        app.run_action("sh_3");
        assert_eq!(app.shader_mode, 3);
        let curv_legend = app.eng.active_contour_legend(app.shader_mode).expect("curvature legend");
        assert!(!curv_legend.is_draft && curv_legend.max_val > 0.0);

        app.run_action("sh_11");
        assert_eq!(app.shader_mode, 11);
        let draft_legend = app.eng.active_contour_legend(app.shader_mode).expect("draft legend");
        assert!(draft_legend.is_draft);

        let ctx = egui::Context::default();
        install_studio_fonts(&ctx);
        apply_studio_preset(&ctx, ThemePreset::DarkSlate);
        let input = egui::RawInput {
            screen_rect: Some(vp_rect),
            ..Default::default()
        };
        let mut out = ctx.run_ui(input, |ui| {
            let c = ui.ctx().clone();
            app.show_viewport_status_bar(&c);
            app.show_engineering_contour_legend(&c);
            app.show_inspector(&c);
        });
        assert!(!out.shapes.is_empty());
        out.textures_delta.clear();
    }

    #[test]
    fn parametric_feature_tree_edit_fx_live_regeneration_suppress_error_isolation_and_v2_io() {
        use crate::features::{FeatureRecipe, FeatureStatus};
        use crate::project_io::{decode_project_bytes, encode_project_bytes};

        let mut app = StudioApp::new_headless();
        assert!(app.exec_cmd(r#"{"op":"preset","preset":"empty"}"#, true));
        assert!(app.doc.features.is_empty());

        // Build a 3-feature parametric chain: Box -> Fillet -> Shell
        assert!(app.exec_cmd(r#"{"op":"create_box","w":3.0,"d":3.0,"h":2.0,"x":0,"y":0,"z":0}"#, false));
        let box_id = app.doc.bodies[0].id;
        assert!(app.exec_cmd(
            &format!(r#"{{"op":"fillet_edges","id":{box_id},"edges":[0,1],"radius":0.22,"segments":8}}"#),
            false
        ));
        assert!(app.exec_cmd(
            &format!(r#"{{"op":"shell","id":{box_id},"face_index":1,"thickness":0.18}}"#),
            false
        ));
        assert_eq!(app.doc.features.len(), 3);
        assert!(app.doc.features.iter().all(|f| f.status == FeatureStatus::Ok));

        let x_span = |a: &StudioApp| -> f64 {
            let b = &a.doc.bodies[0];
            b.cache.aabb_max.x - b.cache.aabb_min.x
        };
        let face_count = |a: &StudioApp| -> usize {
            match &a.doc.bodies[0].kind {
                crate::document::BodyKind::SolidBRep { brep, solid } => {
                    brep.solids.get(*solid).map_or(0, |s| s.faces.len())
                }
                _ => 0,
            }
        };
        assert!((x_span(&app) - 3.0).abs() < 1e-3);
        let shelled_faces = face_count(&app);
        assert!(shelled_faces > 10, "filleted + shelled box must have >10 faces, got {shelled_faces}");

        // 1. Direct upstream parameter edit -> automatic downstream regeneration of Fillet + Shell
        if let FeatureRecipe::CreateBox { ref mut w, .. } = app.doc.features[0].recipe {
            *w = 6.0;
        }
        let (ok1, err1) = app.rebuild_parametric_features();
        assert_eq!((ok1, err1), (3, 0));
        assert!(
            (x_span(&app) - 6.0).abs() < 1e-3,
            "Upstream Box edit must regenerate filleted+shelled solid to width 6.0, got {}",
            x_span(&app)
        );
        assert_eq!(face_count(&app), shelled_faces);

        // 2. Live fx Formula Sheet binding -> changing `base_w` regenerates entire chain!
        app.doc.features[0]
            .bindings
            .insert("w".into(), "base_w / 10".into());
        assert!(app.doc.has_fx_bound_features());
        for row in &mut app.eng.formulas.rows {
            if row.name.trim() == "base_w" {
                row.expr = "55".into();
            }
        }
        app.eng.formulas.recompute();
        assert!(app.eng.formulas.error.is_none());
        let (ok2, err2) = app.rebuild_parametric_features();
        assert_eq!((ok2, err2), (3, 0));
        assert!(
            (x_span(&app) - 5.5).abs() < 1e-3,
            "fx binding 'w = base_w / 10' with base_w=55 must rebuild solid to 5.5, got {}",
            x_span(&app)
        );

        // 3. Suppress / Unsuppress & Rollback Bar
        let shell_feat_id = app.doc.features[2].id;
        let (ok_sup, err_sup) = app
            .doc
            .toggle_suppress_feature(shell_feat_id, &app.eng.formulas)
            .expect("toggle suppress shell");
        assert_eq!((ok_sup, err_sup), (2, 0));
        assert_eq!(app.doc.features[2].status, FeatureStatus::Suppressed);
        assert!(face_count(&app) < shelled_faces, "suppressing Shell must reduce face count");

        // Undo restores unsuppressed state & feature tree in lockstep!
        app.run_action("undo");
        assert!(!app.doc.features[2].suppressed);
        assert_eq!(face_count(&app), shelled_faces);

        // Roll back to Feature #1 (Box only)
        let (ok_rb, err_rb) = app.doc.set_rollback_limit(Some(1), &app.eng.formulas);
        assert_eq!((ok_rb, err_rb), (1, 0));
        assert_eq!(app.doc.features[1].status, FeatureStatus::RolledBack);
        assert_eq!(app.doc.features[2].status, FeatureStatus::RolledBack);
        assert_eq!(face_count(&app), 6, "rolled-back Box must have exactly 6 sharp faces");
        let (ok_rf, err_rf) = app.doc.set_rollback_limit(None, &app.eng.formulas);
        assert_eq!((ok_rf, err_rf), (3, 0));
        assert_eq!(face_count(&app), shelled_faces);

        // 4. Failed downstream feature isolation (must not crash or destroy valid upstream geometry)
        app.doc.features.push(crate::features::ParametricFeature {
            id: 999,
            name: "Broken Fillet".into(),
            op: "fillet_edges".into(),
            suppressed: false,
            recipe: FeatureRecipe::FilletEdges {
                body_id: 99999,
                edges: vec![0],
                radius: 0.25,
                radius_end: None,
                segments: 8,
            },
            bindings: std::collections::BTreeMap::new(),
            face_refs: Vec::new(),
            edge_refs: Vec::new(),
            tnp_summary: crate::features::TnpResolutionSummary::default(),
            status: FeatureStatus::Ok,
        });
        let (ok_err, err_cnt) = app.rebuild_parametric_features();
        assert_eq!((ok_err, err_cnt), (3, 1));
        assert!(app.doc.features[3].status.is_error());
        assert_eq!(face_count(&app), shelled_faces);
        let (ok_del, err_del) = app
            .doc
            .delete_feature(999, &app.eng.formulas)
            .expect("delete broken feature");
        assert_eq!((ok_del, err_del), (3, 0));

        // 5. .aetherproj v2 Round-Trip Persistence + Live fx Re-Evaluation after Re-Open + CRC check
        let bytes = encode_project_bytes(
            &app.doc,
            &app.cam,
            &app.named_views,
            &app.eng.formulas.rows,
        )
        .expect("encode v2 .aetherproj");
        let mut tampered = bytes.clone();
        tampered[20] ^= 0x5A;
        assert!(decode_project_bytes(&tampered).is_err(), "CRC must reject corrupt v2 archive");

        let mut reopened = StudioApp::new_headless();
        reopened
            .load_project_bytes("ParametricPart", &bytes)
            .expect("load v2 .aetherproj");
        assert_eq!(reopened.doc.features.len(), 3);
        assert_eq!(
            reopened.doc.features[0].bindings.get("w").map(String::as_str),
            Some("base_w / 10")
        );
        // Edit `base_w` in the reopened document and verify live downstream regeneration works!
        for row in &mut reopened.eng.formulas.rows {
            if row.name.trim() == "base_w" {
                row.expr = "70".into();
            }
        }
        reopened.eng.formulas.recompute();
        let (ok_re, err_re) = reopened.rebuild_parametric_features();
        assert_eq!((ok_re, err_re), (3, 0));
        assert!(
            (x_span(&reopened) - 7.0).abs() < 1e-3,
            "Reopened v2 project must regenerate to width 7.0 when base_w=70, got {}",
            x_span(&reopened)
        );

        // 6. Headless egui pass of Features Browser Tab, Timeline Features Mode, Edit Feature Inspector & fx Sheet
        reopened.ol_tab = OutlinerTab::Features;
        reopened.timeline_mode = TimelineMode::Features;
        reopened.eng.formulas.open = true;
        let f0_id = reopened.doc.features[0].id;
        reopened.open_feature_editor(f0_id);
        assert!(reopened.inspector_visible());

        let ctx = egui::Context::default();
        install_studio_fonts(&ctx);
        apply_studio_preset(&ctx, ThemePreset::DarkSlate);
        let vp_rect = Rect::from_min_size(Pos2::ZERO, Vec2::new(1440.0, 900.0));
        let input = egui::RawInput {
            screen_rect: Some(vp_rect),
            ..Default::default()
        };
        let mut out = ctx.run_ui(input, |ui| {
            let c = ui.ctx().clone();
            reopened.show_outliner(&c);
            reopened.show_history_timeline_bar(&c);
            reopened.show_inspector(&c);
            reopened.show_engineering_windows(&c);
        });
        assert!(!out.shapes.is_empty(), "Parametric Feature Tree UI must emit shapes cleanly");
        out.textures_delta.clear();
    }

    #[test]
    fn advanced_2d_sketcher_project_3d_reeditable_sketches_2d_patterns_and_fx_smart_dims() {
        use crate::project_io::encode_project_bytes;
        use crate::sketch_ui::{SketchSubmitAction, SketchTool};
        use kernel_sketch::Constraint2D;

        let mut app = StudioApp::new_headless();
        assert!(app.exec_cmd(r#"{"op":"preset","preset":"empty"}"#, true));

        // 1. Project 3D Edge & Full 3D Face onto Active 2D Sketch Plane
        assert!(app.exec_cmd(r#"{"op":"create_box","w":4.0,"d":3.0,"h":2.0,"x":0,"y":0,"z":0}"#, false));
        let box_id = app.doc.bodies[0].id;
        app.sketch.open_world(&app.cam, None);
        app.sketch.set_tool(SketchTool::Project);
        let added_edge = app.sketch.project_3d_edge_from_doc(&app.doc, box_id, 0);
        assert_eq!(added_edge, 1, "Project 3D Edge must add 1 locked reference line");
        assert_eq!(app.sketch.projected_lines.len(), 1);
        assert!(app.sketch.sketch.points[1].fixed && app.sketch.sketch.points[2].fixed);

        app.sketch.clear_sketch();
        // Find top planar face (normal +Z) and project its full 4-edge boundary loop
        let top_fi = app.doc.bodies[0]
            .cache
            .faces_meta
            .iter()
            .find(|f| f.normal.z > 0.9)
            .expect("top face")
            .face_index;
        let added_face = app.sketch.project_3d_face_from_doc(&app.doc, box_id, top_fi);
        assert_eq!(added_face, 4, "Projecting top face of box must add all 4 boundary edges");
        assert_eq!(app.sketch.profiles.len(), 1, "4 projected face edges must form a closed 2D profile");
        assert_eq!(app.sketch.projected_lines.len(), 4);

        // 2. 2D Circular Pattern (6-hole bolt flange) & 2D Linear Pattern (2×2 grid)
        app.sketch.clear_sketch();
        let c_orig = kernel_sketch::Point2Id(0);
        app.sketch.sketch.add_circle(c_orig, 2.2);
        let bolt_p = app.sketch.sketch.add_point(1.3, 0.0);
        let bolt_c = app.sketch.sketch.add_circle(bolt_p, 0.22);
        app.sketch.selection.clear();
        app.sketch.selection.circles.push(bolt_c.0);
        app.sketch.pat_circ_count = 6;
        app.sketch.pat_circ_deg = 360.0;
        app.sketch.pat_circ_cx = 0.0;
        app.sketch.pat_circ_cy = 0.0;
        let added_circ = app.sketch.apply_circular_pattern();
        assert_eq!(added_circ, 5, "6× circular pattern of 1 bolt circle must add 5 new circles");
        assert_eq!(app.sketch.profiles.len(), 1, "outer flange with 6 bolt holes is 1 multi-hole profile");
        assert_eq!(
            app.sketch.profiles[0].holes.len(),
            6,
            "circular pattern must generate 6 nested inner bolt holes"
        );

        app.sketch.clear_sketch();
        app.sketch.load_preset_shape("rect");
        app.sketch.selection.clear();
        app.sketch.pat_nx = 2;
        app.sketch.pat_ny = 2;
        app.sketch.pat_dx = 5.0;
        app.sketch.pat_dy = 4.0;
        let added_lin = app.sketch.apply_linear_pattern();
        assert!(added_lin >= 12, "2×2 linear pattern of 4-line rect must add 12 lines");
        assert_eq!(app.sketch.profiles.len(), 4, "2×2 linear pattern must yield 4 closed profiles");

        // 3. Live `=fx` Smart Dimension inside 2D GCS Sketch -> Extrude -> Downstream Fillet -> Auto-Regenerate!
        assert!(app.exec_cmd(r#"{"op":"preset","preset":"empty"}"#, true));
        app.sketch.open_world(&app.cam, None);
        let p0 = app.sketch.sketch.add_fixed_point(0.0, 0.0);
        let p1 = app.sketch.sketch.add_point(3.0, 0.0);
        let p2 = app.sketch.sketch.add_point(3.0, 2.0);
        let p3 = app.sketch.sketch.add_point(0.0, 2.0);
        let l0 = app.sketch.sketch.add_line(p0, p1);
        let l1 = app.sketch.sketch.add_line(p1, p2);
        let l2 = app.sketch.sketch.add_line(p2, p3);
        let l3 = app.sketch.sketch.add_line(p3, p0);
        app.sketch.sketch.constrain(Constraint2D::Horizontal { line: l0 });
        app.sketch.sketch.constrain(Constraint2D::Vertical { line: l1 });
        app.sketch.sketch.constrain(Constraint2D::Horizontal { line: l2 });
        app.sketch.sketch.constrain(Constraint2D::Vertical { line: l3 });
        app.sketch.sketch.constrain(Constraint2D::Distance { a: p0, b: p1, dist: 3.0 });
        let width_ci = app.sketch.sketch.constraints.len() - 1;
        app.sketch.sketch.constrain(Constraint2D::Distance { a: p0, b: p3, dist: 2.0 });
        app.sketch.recompute();

        // Bind Smart Dimension `width_ci` to `=base_w / 10` (base_w = 40 -> 4.0!)
        app.sketch.editing_constraint = Some(width_ci);
        app.sketch.editing_dim_text = "=base_w / 10".into();
        app.sketch.commit_dim_edit(&app.eng.formulas);
        assert_eq!(
            app.sketch.dim_exprs.get(&width_ci).map(String::as_str),
            Some("base_w / 10")
        );
        assert!(
            (app.sketch.sketch.points[p1.0].pos.x - 4.0).abs() < 1e-4,
            "Smart dim '=base_w / 10' must solve rect width to 4.0"
        );

        let snap = app.sketch.to_snapshot();
        app.apply_sketch_submit(SketchSubmitAction::ExtrudeProfiles {
            plane: app.sketch.plane,
            profiles: app.sketch.profiles.clone(),
            depth: 2.0,
            draft_deg: 0.0,
            symmetric: false,
            sketch: snap,
            editing_feature_id: None,
        });
        assert!(!app.toast_err, "extrude failed: {}", app.toast);
        assert_eq!(app.doc.features.len(), 1);
        let sk_feat_id = app.doc.features[0].id;
        assert!(app.doc.features[0].recipe.has_editable_sketch());
        assert!(app.doc.features[0].has_fx_bindings());

        let solid_id = app.doc.bodies[0].id;
        assert!(app.exec_cmd(
            &format!(r#"{{"op":"fillet_edges","id":{solid_id},"edges":[0],"radius":0.22,"segments":8}}"#),
            false
        ));
        assert_eq!(app.doc.features.len(), 2);

        let x_span = |a: &StudioApp| -> f64 {
            let b = &a.doc.bodies[0];
            b.cache.aabb_max.x - b.cache.aabb_min.x
        };
        assert!((x_span(&app) - 4.0).abs() < 1e-3);

        // Update `base_w` in Formula Sheet from 40 -> 60 -> 2D GCS sketch re-solves, re-extrudes, AND re-fillets!
        for row in &mut app.eng.formulas.rows {
            if row.name.trim() == "base_w" {
                row.expr = "60".into();
            }
        }
        app.eng.formulas.recompute();
        let (ok_fx, err_fx) = app.rebuild_parametric_features();
        assert_eq!((ok_fx, err_fx), (2, 0));
        assert!(
            (x_span(&app) - 6.0).abs() < 1e-3,
            "Formula Sheet change base_w=60 must re-solve 2D GCS sketch + downstream Fillet to width 6.0, got {}",
            x_span(&app)
        );

        // 4. Re-Open Sketch Feature for Editing -> Change Smart Dim to 5.0 -> Update In-Place + Replay Downstream Fillet!
        assert!(app.edit_sketch_feature(sk_feat_id));
        assert!(app.sketch.open);
        assert_eq!(app.sketch.editing_feature_id, Some(sk_feat_id));
        assert_eq!(
            app.sketch.dim_exprs.get(&width_ci).map(String::as_str),
            Some("base_w / 10")
        );
        app.sketch.editing_constraint = Some(width_ci);
        app.sketch.editing_dim_text = "5.0".into();
        app.sketch.commit_dim_edit(&app.eng.formulas);
        assert!(!app.sketch.dim_exprs.contains_key(&width_ci));
        let edited_snap = app.sketch.to_snapshot();
        app.apply_sketch_submit(SketchSubmitAction::ExtrudeProfiles {
            plane: app.sketch.plane,
            profiles: app.sketch.profiles.clone(),
            depth: app.sketch.depth,
            draft_deg: app.sketch.draft_deg,
            symmetric: app.sketch.symmetric,
            sketch: edited_snap,
            editing_feature_id: Some(sk_feat_id),
        });
        assert_eq!(app.doc.features.len(), 2, "Editing sketch in-place must NOT duplicate feature");
        assert!(
            (x_span(&app) - 5.0).abs() < 1e-3,
            "In-place sketch edit to 5.0 must regenerate extruded+filleted solid to width 5.0, got {}",
            x_span(&app)
        );

        // 5. .aetherproj v3 Round-Trip Preserves Full Editable SketchSnapshot & Smart Dimension Constraints
        let bytes = encode_project_bytes(
            &app.doc,
            &app.cam,
            &app.named_views,
            &app.eng.formulas.rows,
        )
        .expect("encode v3 .aetherproj");
        let mut reopened = StudioApp::new_headless();
        reopened
            .load_project_bytes("EditableSketchPart", &bytes)
            .expect("load v3 .aetherproj");
        assert_eq!(reopened.doc.features.len(), 2);
        assert!(reopened.doc.features[0].recipe.has_editable_sketch());
        assert!(reopened.edit_sketch_feature(reopened.doc.features[0].id));
        assert!(reopened.sketch.open && reopened.sketch.sketch.lines.len() == 4);

        // 6. Headless egui pass across Project, LinearPattern, CircularPattern, and `=fx` Smart Dim editor
        reopened.sketch.set_tool(SketchTool::CircularPattern);
        reopened.sketch.editing_constraint = Some(width_ci);
        reopened.sketch.editing_dim_text = "=base_w / 10".into();
        let ctx = egui::Context::default();
        install_studio_fonts(&ctx);
        apply_studio_preset(&ctx, ThemePreset::DarkSlate);
        let theme = reopened.theme();
        let vp_rect = Rect::from_min_size(Pos2::ZERO, Vec2::new(1440.0, 900.0));
        let input = egui::RawInput {
            screen_rect: Some(vp_rect),
            ..Default::default()
        };
        let mut out = ctx.run_ui(input, |ui| {
            let c = ui.ctx().clone();
            reopened.sketch.paint_viewport_overlay(ui.painter(), &reopened.last_vp, vp_rect, &theme);
            let _ = show_sketch_hud(&c, &mut reopened.sketch, None, &theme, reopened.eng.unit, &reopened.eng.formulas);
        });
        assert!(!out.shapes.is_empty(), "Advanced 2D Sketcher HUD & previews must emit shapes cleanly");
        out.textures_delta.clear();
    }

    #[test]
    fn real_scene_assembly_mates_bvh_interference_exploded_view_and_bom() {
        use crate::workbenches::SceneMateKind;

        // 1. Starter Scene All-Pairs BVH Interference & Minimum Clearance Check
        //    (Starter scene has Machined Block intersecting Drill Cylinder + separated Shelled GCS Bracket!)
        let mut app = StudioApp::new_headless();
        app.set_workbench(ActiveWorkbench::Assembly);
        let bvh_msg = app.eng.assembly.check_scene_interference(&app.doc);
        assert!(bvh_msg.contains("collision"), "Starter scene must report Block↔Cylinder collision: {bvh_msg}");
        assert_eq!(app.eng.assembly.scene_collisions.len(), 3, "3 visible bodies -> 3 distinct pairs");
        let block_id = app.doc.bodies.iter().find(|b| b.name.contains("Block")).unwrap().id;
        let cyl_id = app.doc.bodies.iter().find(|b| b.name.contains("Drill")).unwrap().id;
        let bracket_id = app.doc.bodies.iter().find(|b| b.name.contains("Bracket")).unwrap().id;
        assert!(app.eng.assembly.is_body_colliding(block_id));
        assert!(app.eng.assembly.is_body_colliding(cyl_id));
        assert!(!app.eng.assembly.is_body_colliding(bracket_id));
        let cleared_pair = app
            .eng
            .assembly
            .scene_collisions
            .iter()
            .find(|p| !p.interfering)
            .expect("Bracket↔Block must have positive clearance");
        assert!(cleared_pair.min_clearance > 0.5);

        // 2. Live Non-Destructive Exploded View (0%–100%) + Grounded Anchor + 3D Trails
        app.eng.assembly.toggle_ground(bracket_id);
        assert!(app.eng.assembly.is_grounded(bracket_id));
        app.eng.assembly.explode_factor = 0.8;
        assert!(app.eng.assembly.explode_offset_for(&app.doc, bracket_id).length() < 1e-9);
        assert!(app.eng.assembly.explode_offset_for(&app.doc, block_id).length() > 0.5);
        let vp_rect = Rect::from_min_size(Pos2::ZERO, Vec2::new(1440.0, 900.0));
        let exp_frame = app.build_viewport_frame(vp_rect);
        // Colliding Block must get vivid crimson edge highlight & explode trails emitted!
        let block_cmd = exp_frame.bodies.iter().find(|c| c.id == block_id).unwrap();
        assert!(block_cmd.edge_color[0] > 0.9 && block_cmd.edge_color[1] < 0.3);
        assert!(!exp_frame.dyn_lines.is_empty() && !exp_frame.dyn_points.is_empty());

        // 3. Bill of Materials (BOM) Computation + RFC-4180 CSV Export
        let bom_msg = app.eng.assembly.compute_bom(&app.doc);
        assert!(bom_msg.contains("3 part(s)"));
        assert_eq!(app.eng.assembly.bom_rows.len(), 3);
        assert!(app.eng.assembly.bom_rows.iter().all(|r| r.volume > 0.5 && r.mass_g > 1.0));
        let csv = app.eng.assembly.export_bom_csv();
        assert!(csv.starts_with("Item,Part Name,Representation,Material"));
        assert!(csv.contains("COLLISION") && csv.contains("Clear"));

        // 4. Real Scene SE(3) Multi-Body Mates (Ground + Coincident + Driven Concentric Revolute + STEP Export)
        let mut mate_app = StudioApp::new_headless();
        assert!(mate_app.exec_cmd(r#"{"op":"preset","preset":"empty"}"#, true));
        assert!(mate_app.exec_cmd(r#"{"op":"create_box","w":4.0,"d":4.0,"h":1.0,"x":0,"y":0,"z":0}"#, false));
        assert!(mate_app.exec_cmd(r#"{"op":"create_box","w":2.0,"d":2.0,"h":1.0,"x":4.0,"y":2.0,"z":3.5}"#, false));
        let base_id = mate_app.doc.bodies[0].id;
        let cap_id = mate_app.doc.bodies[1].id;
        mate_app.eng.assembly.toggle_ground(base_id);

        mate_app.eng.assembly.draft_mate_kind = SceneMateKind::Coincident;
        mate_app.eng.assembly.draft_mate_axis = 2; // Z
        mate_app.eng.assembly.draft_mate_offset = 0.0;
        mate_app.eng.assembly.add_scene_mate(base_id, cap_id).unwrap();

        mate_app.eng.assembly.draft_mate_kind = SceneMateKind::Concentric;
        mate_app.eng.assembly.draft_mate_axis = 2; // Z
        mate_app.eng.assembly.draft_mate_driven = true;
        mate_app.eng.assembly.drive_angle_deg = 45.0;
        mate_app.eng.assembly.add_scene_mate(base_id, cap_id).unwrap();

        let solve_msg = mate_app.eng.assembly.solve_scene_assembly(&mate_app.doc);
        assert!(solve_msg.contains("converged"), "SE(3) scene solve must converge: {solve_msg}");
        let cap_tf = mate_app.eng.assembly.scene_poses[&cap_id];
        let cap_bot_world = cap_tf.transform_point(DVec3::new(4.0, 2.0, 3.5));
        assert!(
            (cap_bot_world.x).abs() < 1e-4
                && (cap_bot_world.y).abs() < 1e-4
                && (cap_bot_world.z - 1.0).abs() < 1e-4,
            "Coincident + Concentric mate must seat cap bottom at (0, 0, 1.0), got {cap_bot_world:?}"
        );
        // Driven 45° rotation around Z must rotate local X axis by 45°
        let rx = cap_tf.transform_dir(DVec3::X);
        assert!((rx.x - 45.0_f64.to_radians().cos()).abs() < 1e-3);
        assert!((rx.y - 45.0_f64.to_radians().sin()).abs() < 1e-3);
        // Seated flush on top face -> zero volumetric interference!
        assert!(!mate_app.eng.assembly.is_body_colliding(cap_id));
        let (_, step_txt) = mate_app.eng.assembly.export_step().expect("STEP AP242 assembly export");
        assert!(step_txt.contains("NEXT_ASSEMBLY_USAGE_OCCURRENCE"));

        // 5. Headless egui pass for upgraded Assembly Inspector & floating BOM spreadsheet window
        app.eng.assembly.bom_open = true;
        let ctx = egui::Context::default();
        install_studio_fonts(&ctx);
        apply_studio_preset(&ctx, ThemePreset::DarkSlate);
        let input = egui::RawInput {
            screen_rect: Some(vp_rect),
            ..Default::default()
        };
        let mut out = ctx.run_ui(input, |ui| {
            let c = ui.ctx().clone();
            app.show_inspector(&c);
            app.show_engineering_windows(&c);
        });
        assert!(!out.shapes.is_empty(), "Assembly Inspector & BOM window must emit shapes cleanly");
        out.textures_delta.clear();
    }

    #[test]
    fn sheet_metal_flange_tree_gauges_bend_table_real_part_nesting_and_svg_csv_export() {
        use crate::workbenches::{
            ActiveWorkbench, Sheet2DTab, SheetCutoutKind, SheetOpKind,
        };

        let mut app = StudioApp::new_headless();
        assert!(app.exec_cmd(r#"{"op":"preset","preset":"empty"}"#, true));
        app.set_workbench(ActiveWorkbench::SheetMetal);

        // 1. Apply 16 GA Mild Steel gauge preset + load Z-Jog Bracket preset + add a 4th Flange & Rect Window
        app.eng.sheet_metal.apply_gauge_preset(0); // 16 GA Mild Steel (1.52 mm)
        assert!((app.eng.sheet_metal.thickness - 1.52).abs() < 1e-6);
        app.eng.sheet_metal.load_preset_z_jog_bracket();
        app.eng.sheet_metal.add_flange_node(SheetOpKind::EdgeFlange);
        app.eng.sheet_metal.add_cutout_node(SheetCutoutKind::RectWindow);

        // 2. Unfold 2D flat pattern & compute Press-Brake Bend Table
        let umsg = app.eng.sheet_metal.unfold_now().expect("unfold flange tree");
        assert!(umsg.contains("Unfolded") && umsg.contains("bends"), "umsg={umsg}");
        assert_eq!(app.eng.sheet_metal.bend_table.len(), 4, "Z-Jog (2) + Anchor (1) + Extra Flange (1) = 4 bends");
        let csv = app.eng.sheet_metal.export_bend_table_csv().expect("bend table csv").1;
        assert!(csv.starts_with("Bend,Feature,Direction") && csv.contains("B1") && csv.contains("B4"));
        let svg = app.eng.sheet_metal.export_svg().expect("flat pattern svg").1;
        assert!(svg.contains("id=\"outer-contour\"") && svg.contains("id=\"bend-table\"") && svg.contains("FLAT BLANK:"));

        // 3. Fold watertight 3D Sheet Metal B-Rep directly into StudioDoc
        let (sm_id, fmsg) = app.eng.sheet_metal.fold_into_doc(&mut app.doc).expect("fold 3D BRep");
        assert!(fmsg.contains("Folded watertight") && app.doc.bodies.iter().any(|b| b.id == sm_id));

        // 4. Real-Part Multi-Quantity 2D True-Shape Nesting of the actual unfolded blank!
        app.eng.sheet_metal.nest_use_current_part = true;
        app.eng.sheet_metal.nest_qty = 3;
        let nmsg = app.eng.sheet_metal.run_nesting();
        assert!(nmsg.contains("Nested 3/3 blanks"), "Expected 3/3 real unfolded blanks placed, got {nmsg}");
        let nest_dxf = app.eng.sheet_metal.export_dxf().expect("nested dxf").1;
        assert!(nest_dxf.contains("PART_CONTOURS") && nest_dxf.contains("Blank_1") && nest_dxf.contains("Blank_3"));

        // 5. Headless egui pass across Sheet Metal Inspector & all 3 tabs of the 2D Viewer (Flat, Nested, Bend Table)
        app.eng.sheet_metal.preview_open = true;
        let ctx = egui::Context::default();
        install_studio_fonts(&ctx);
        apply_studio_preset(&ctx, ThemePreset::DarkSlate);
        let vp_rect = Rect::from_min_size(Pos2::ZERO, Vec2::new(1440.0, 900.0));
        for tab in [Sheet2DTab::FlatPattern, Sheet2DTab::NestedSheet, Sheet2DTab::BendTable] {
            app.eng.sheet_metal.active_2d_tab = tab;
            app.eng.sheet_metal.show_nesting_tab = tab == Sheet2DTab::NestedSheet;
            let input = egui::RawInput {
                screen_rect: Some(vp_rect),
                ..Default::default()
            };
            let mut out = ctx.run_ui(input, |ui| {
                let c = ui.ctx().clone();
                app.show_inspector(&c);
                app.show_engineering_windows(&c);
            });
            assert!(!out.shapes.is_empty(), "Sheet Metal 2D tab {tab:?} must emit shapes cleanly");
            out.textures_delta.clear();
        }
    }

    #[test]
    fn aetherproj_v4_full_multi_workbench_persistence_roundtrip_and_body_id_preservation() {
        use crate::project_io::{decode_project_bytes, encode_project_v4_bytes};
        use crate::workbenches::{
            ActiveWorkbench, LengthUnit, SceneMateKind, SheetCutoutKind,
        };

        // 1. Build multi-body scene with non-sequential Body IDs [id1, id3] by deleting middle Body id2
        let mut app = StudioApp::new_headless();
        assert!(app.exec_cmd(r#"{"op":"preset","preset":"empty"}"#, true));
        assert!(app.exec_cmd(r#"{"op":"create_box","w":4.0,"d":4.0,"h":1.0,"x":0,"y":0,"z":0}"#, false));
        assert!(app.exec_cmd(r#"{"op":"create_box","w":1.0,"d":1.0,"h":1.0,"x":8.0,"y":0,"z":0}"#, false));
        assert!(app.exec_cmd(r#"{"op":"create_box","w":2.0,"d":2.0,"h":1.0,"x":4.0,"y":2.0,"z":3.5}"#, false));
        let id1 = app.doc.bodies[0].id;
        let id2 = app.doc.bodies[1].id;
        let id3 = app.doc.bodies[2].id;
        assert!(app.exec_cmd(&format!(r#"{{"op":"delete","id":{id2}}}"#), false));
        let orig_ids: Vec<u64> = app.doc.bodies.iter().map(|b| b.id).collect();
        assert_eq!(orig_ids, vec![id1, id3], "Surviving bodies must have non-sequential IDs [{id1}, {id3}]");

        // 2. Configure Assembly: Ground id1 + Coincident & Driven Concentric mates (id1 <-> id3) + Explode + BOM
        app.eng.assembly.toggle_ground(id1);
        app.eng.assembly.draft_mate_kind = SceneMateKind::Coincident;
        app.eng.assembly.draft_mate_axis = 2;
        app.eng.assembly.draft_mate_offset = 0.0;
        app.eng.assembly.add_scene_mate(id1, id3).unwrap();
        app.eng.assembly.draft_mate_kind = SceneMateKind::Concentric;
        app.eng.assembly.draft_mate_axis = 2;
        app.eng.assembly.draft_mate_driven = true;
        app.eng.assembly.drive_angle_deg = 30.0;
        app.eng.assembly.add_scene_mate(id1, id3).unwrap();
        app.eng.assembly.explode_factor = 0.45;
        app.eng.assembly.explode_scale = 2.0;
        app.eng.assembly.show_explode_trails = false;
        app.eng.assembly.bom_material_idx = 2;
        let asm_msg = app.eng.assembly.solve_scene_assembly(&app.doc);
        assert!(asm_msg.contains("converged"), "asm_msg={asm_msg}");
        let orig_cap_tf = app.eng.assembly.scene_poses[&id3];

        // 3. Configure Sheet Metal: Non-default Gauge Preset #2 + Z-Jog Bracket Flange/Cutout Tree + Multi-Qty Nesting
        app.eng.sheet_metal.apply_gauge_preset(2);
        let orig_sm_thick = app.eng.sheet_metal.thickness;
        app.eng.sheet_metal.load_preset_z_jog_bracket();
        app.eng.sheet_metal.add_cutout_node(SheetCutoutKind::RectWindow);
        app.eng.sheet_metal.nest_qty = 5;
        app.eng.sheet_metal.kerf_mm = 0.35;
        app.eng.sheet_metal.sheet_w = 500.0;
        app.eng.sheet_metal.nest_use_current_part = true;
        let orig_flanges = app.eng.sheet_metal.flange_tree.len();
        let orig_cutouts = app.eng.sheet_metal.cutout_tree.len();

        // 4. Set Active Workbench & Units, then Encode `.aetherproj` v4 + Verify CRC Tamper Rejection
        app.set_workbench(ActiveWorkbench::SheetMetal);
        app.eng.unit = LengthUnit::Inch;
        let bytes = encode_project_v4_bytes(
            &app.doc,
            &app.cam,
            &app.named_views,
            &app.eng.formulas.rows,
            Some(&app.eng),
        )
        .expect("encode .aetherproj v4");
        assert_eq!(u32::from_le_bytes(bytes[8..12].try_into().unwrap()), 4, "Must emit VERSION_V4");

        let mut tampered = bytes.clone();
        let idx = tampered.len() - 12;
        tampered[idx] ^= 0x5A;
        assert!(decode_project_bytes(&tampered).is_err(), "CRC-32 must reject tampered v4 workbench payload");

        // 5. Reload into a brand-new StudioApp and Verify 100% Full Engineering Workspace Restoration
        let mut reloaded = StudioApp::new_headless();
        let load_msg = reloaded
            .load_project_bytes("V4Workspace", &bytes)
            .expect("decode .aetherproj v4");
        assert!(load_msg.contains("v4 project") && load_msg.contains("all workbenches"), "load_msg={load_msg}");

        // Exact non-sequential Body IDs [id1, id3] preserved!
        let new_ids: Vec<u64> = reloaded.doc.bodies.iter().map(|b| b.id).collect();
        assert_eq!(new_ids, vec![id1, id3], "v4 reload must preserve exact non-sequential Body IDs");
        assert_eq!(reloaded.eng.workbench, ActiveWorkbench::SheetMetal);
        assert_eq!(reloaded.ribbon_tab, RibbonTab::SheetMetal);
        assert_eq!(reloaded.eng.unit, LengthUnit::Inch);

        // Assembly auto re-solved with exact poses & grounded ID id1!
        assert!(reloaded.eng.assembly.is_grounded(id1));
        assert_eq!(reloaded.eng.assembly.scene_mates.len(), 2);
        assert!((reloaded.eng.assembly.drive_angle_deg - 30.0).abs() < 1e-9);
        assert!((reloaded.eng.assembly.explode_factor - 0.45).abs() < 1e-9);
        assert!(!reloaded.eng.assembly.show_explode_trails);
        assert_eq!(reloaded.eng.assembly.bom_material_idx, 2);
        let reloaded_tf = reloaded.eng.assembly.scene_poses[&id3];
        let p_orig = orig_cap_tf.transform_point(DVec3::new(4.0, 2.0, 3.5));
        let p_new = reloaded_tf.transform_point(DVec3::new(4.0, 2.0, 3.5));
        assert!((p_orig - p_new).length() < 1e-4, "Reloaded SE(3) assembly pose must match saved pose");

        // Sheet Metal Gauge + Z-Jog Flange/Cutout Tree + Nesting Params preserved & unfold cleanly
        assert_eq!(reloaded.eng.sheet_metal.gauge_idx, 2);
        assert!((reloaded.eng.sheet_metal.thickness - orig_sm_thick).abs() < 1e-6);
        assert!(reloaded.eng.sheet_metal.use_flange_tree);
        assert_eq!(reloaded.eng.sheet_metal.flange_tree.len(), orig_flanges);
        assert_eq!(reloaded.eng.sheet_metal.cutout_tree.len(), orig_cutouts);
        assert_eq!(reloaded.eng.sheet_metal.nest_qty, 5);
        assert!((reloaded.eng.sheet_metal.kerf_mm - 0.35).abs() < 1e-9);
        let sm_msg = reloaded.eng.sheet_metal.unfold_now().expect("reloaded unfold");
        assert!(sm_msg.contains("Unfolded"));

        // Creating a new body after v4 reload gets ID > id3 (no ID collision!)
        assert!(reloaded.exec_cmd(r#"{"op":"create_box","w":1.0,"d":1.0,"h":1.0,"x":0,"y":0,"z":5}"#, false));
        let newest_id = reloaded.doc.bodies.last().unwrap().id;
        assert!(newest_id > id3, "next_id must stay above max restored ID ({id3}), got {newest_id}");
    }

    #[test]
    fn class_a_surfacing_continuity_analyzer_cross_body_match_fairing_isophotes_and_xnurbs_upgrade() {
        use crate::document::BodyKind;
        use crate::project_io::encode_project_v4_bytes;
        use crate::workbenches::{ActiveWorkbench, SeamCombMetric};
        use kernel_class_a::Continuity;

        let mut app = StudioApp::new_headless();
        assert!(app.exec_cmd(r#"{"op":"preset","preset":"empty"}"#, true));

        // 1. Live Class-A G0-G3 Seam Continuity Analyzer + Variational Fairing + Degree Elevation
        assert!(app.exec_cmd(
            r#"{"op":"create_class_a","crown_a":0.35,"crown_b":-0.65,"continuity":"RAW","fair":false}"#,
            false
        ));
        let ca_id = app.doc.bodies.last().unwrap().id;
        app.selected_ids = vec![ca_id];

        let raw_msg = app.eng.class_a.analyze_selection(&app.doc, &app.selected_ids).expect("RAW seam check");
        assert_eq!(app.eng.class_a.seam_reports.len(), 1);
        assert!(
            !app.eng.class_a.seam_reports[0].report.meets_engineering_grade(Continuity::G2),
            "Unaligned RAW pair must fail G2 check: {raw_msg}"
        );

        // Align to G3 -> must achieve G3 PASS across all 36 stations!
        assert!(app.exec_cmd(
            &format!(r#"{{"op":"align_class_a","id":{ca_id},"continuity":"G3","mode":"asymmetric","fair":true}}"#),
            false
        ));
        let g3_msg = app.eng.class_a.analyze_selection(&app.doc, &app.selected_ids).expect("G3 seam check");
        assert!(g3_msg.contains("G3 PASS"), "Expected G3 PASS after alignment, got {g3_msg}");
        assert!(app.eng.class_a.seam_reports[0].report.meets_engineering_grade(Continuity::G3));

        // Elevate to Deg 7x7, run Thin-Plate Variational Fairing locking G2 boundaries (3 rows)
        assert!(app.exec_cmd(&format!(r#"{{"op":"elevate_class_a","id":{ca_id},"deg_u":7,"deg_v":7}}"#), false));
        if let BodyKind::BezierGroup { patches, .. } = &app.doc.bodies.iter().find(|b| b.id == ca_id).unwrap().kind {
            assert_eq!((patches[0].deg_u(), patches[0].deg_v()), (7, 7));
        } else {
            panic!("Expected BezierGroup");
        }
        assert!(app.exec_cmd(&format!(r#"{{"op":"fair_class_a","id":{ca_id},"lock_rows":3}}"#), false));
        assert!(app.doc.last_message.contains("Faired Class-A") && app.doc.last_message.contains("free CVs"));
        app.eng.class_a.analyze_selection(&app.doc, &app.selected_ids).expect("post-fair seam check");
        assert!(
            app.eng.class_a.seam_reports[0].report.meets_engineering_grade(Continuity::G2),
            "Locking 3 boundary rows during fairing must preserve G2 seam continuity"
        );

        // 2. NURBS -> Class-A Single-Span Promotion + Cross-Body Patch Matching (auto closest-edge detection!)
        assert!(app.exec_cmd(r#"{"op":"create_curve","kind":"spline","z":0.0}"#, false));
        let c1 = app.doc.bodies.last().unwrap().id;
        assert!(app.exec_cmd(r#"{"op":"create_curve","kind":"spline","z":2.2}"#, false));
        let c2 = app.doc.bodies.last().unwrap().id;
        assert!(app.exec_cmd(&format!(r#"{{"op":"loft","ids":[{c1},{c2}]}}"#), false));
        let loft_a = app.doc.bodies.last().unwrap().id;
        assert!(app.exec_cmd(&format!(r#"{{"op":"promote_to_class_a","id":{loft_a},"deg_u":5,"deg_v":5}}"#), false));
        assert!(matches!(
            app.doc.bodies.iter().find(|b| b.id == loft_a).unwrap().kind,
            BodyKind::BezierGroup { .. }
        ));

        // Duplicate loft_a, translate it away in X to create a visible cross-body gap, then Match [B] -> [A] at G2!
        assert!(app.exec_cmd(&format!(r#"{{"op":"duplicate","ids":[{loft_a}]}}"#), false));
        let loft_b = app.doc.bodies.last().unwrap().id;
        assert!(app.exec_cmd(&format!(r#"{{"op":"translate","ids":[{loft_b}],"dx":5.2,"dy":0.0,"dz":0.4}}"#), false));
        app.selected_ids = vec![loft_a, loft_b];
        app.eng.class_a.analyze_selection(&app.doc, &app.selected_ids).expect("cross-body gap check");
        assert!(
            app.eng.class_a.seam_reports[0].report.summary.max_position_gap > 0.2,
            "Offset patch pair must initially have a measurable gap"
        );
        app.eng.class_a.match_continuity = Continuity::G2;
        app.run_action("class_a_match");
        assert!(
            app.eng.class_a.seam_reports[0].report.meets_engineering_grade(Continuity::G2),
            "Cross-body Match [B] -> [A] must achieve exact G2 continuity: {:?}",
            app.eng.class_a.seam_reports[0].report.summary
        );

        // 3. Live Multi-Sided xNURBS Continuity Upgrade (G0 -> G2), Ribbon Scaling & Biharmonic Center Optimization
        assert!(app.exec_cmd(r#"{"op":"xnurbs_patch","sides":5,"continuity":"G0","bubble":0.5,"tension":0.55}"#, false));
        let xn_id = app.doc.bodies.last().unwrap().id;
        assert!(app.exec_cmd(
            &format!(r#"{{"op":"update_multisided","id":{xn_id},"bubble":0.7,"fullness":0.6,"continuity":"G2","tangent_scale":1.2,"optimize":true}}"#),
            false
        ));
        assert!(app.doc.last_message.contains("G2=5/5"), "msg={}", app.doc.last_message);

        // 4. GPU Isophote Shader (mode 12), Custom Zebra Freq/Angle, Curvature Legend, Iso-Grid & v4 Persistence
        app.run_action("sh_12");
        assert_eq!(app.shader_mode, 12);
        app.run_action("toggle_iso_grid");
        assert!(app.eng.class_a.show_iso_grid);
        app.eng.class_a.zebra_freq = 24.0;
        app.eng.class_a.zebra_angle_deg = 45.0;
        app.eng.class_a.curv_gain = 2.5;
        app.eng.class_a.isophote_freq = 18.0;
        app.eng.class_a.comb_metric = SeamCombMetric::TangentAngle;

        let vp_rect = Rect::from_min_size(Pos2::ZERO, Vec2::new(1440.0, 900.0));
        let frame = app.build_viewport_frame(vp_rect);
        assert_eq!(frame.shader_mode, 12);
        assert!((frame.zebra_freq - 24.0).abs() < 1e-5);
        assert!((frame.zebra_angle_deg - 45.0).abs() < 1e-5);
        assert!((frame.curv_gain - 2.5).abs() < 1e-5);
        assert!((frame.isophote_freq - 18.0).abs() < 1e-5);
        assert!(frame.dyn_lines.len() >= 2, "Must emit 3D seam continuity overlay + U/V iso-grid lines");
        assert!(!frame.dyn_points.is_empty(), "Must emit worst-deviation station pin");

        let k_leg = app.eng.active_contour_legend(3).expect("Gaussian K legend");
        assert!(k_leg.title.contains("Gaussian") && k_leg.badge.as_ref().unwrap().0.contains("2.50"));

        // Verify Class-A diagnostics persist cleanly across .aetherproj v4 save/load
        let v4_bytes = encode_project_v4_bytes(
            &app.doc,
            &app.cam,
            &app.named_views,
            &app.eng.formulas.rows,
            Some(&app.eng),
        )
        .expect("encode v4 with Class-A diagnostics");
        let mut reloaded = StudioApp::new_headless();
        reloaded.load_project_bytes("ClassAV4", &v4_bytes).expect("reload v4");
        assert!((reloaded.eng.class_a.zebra_freq - 24.0).abs() < 1e-5);
        assert!((reloaded.eng.class_a.zebra_angle_deg - 45.0).abs() < 1e-5);
        assert!((reloaded.eng.class_a.curv_gain - 2.5).abs() < 1e-5);
        assert!((reloaded.eng.class_a.isophote_freq - 18.0).abs() < 1e-5);
        assert!(reloaded.eng.class_a.show_iso_grid);
        assert_eq!(reloaded.eng.class_a.comb_metric, SeamCombMetric::TangentAngle);

        // 5. Headless egui pass across Surface Ribbon, Cross-Body Match, BezierGroup, MultiSided & Inspect Cockpit
        let ctx = egui::Context::default();
        install_studio_fonts(&ctx);
        apply_studio_preset(&ctx, ThemePreset::DarkSlate);
        app.select_ribbon_tab(RibbonTab::Surface);
        for sel in [vec![loft_a, loft_b], vec![ca_id], vec![xn_id]] {
            app.selected_ids = sel;
            let input = egui::RawInput {
                screen_rect: Some(vp_rect),
                ..Default::default()
            };
            let mut out = ctx.run_ui(input, |ui| {
                let c = ui.ctx().clone();
                app.show_solidcraft_ribbon(&c);
                app.show_inspector(&c);
            });
            assert!(!out.shapes.is_empty(), "Class-A UI pass must emit shapes cleanly");
            out.textures_delta.clear();
        }
        app.set_workbench(ActiveWorkbench::Inspect);
        let input = egui::RawInput {
            screen_rect: Some(vp_rect),
            ..Default::default()
        };
        let mut out = ctx.run_ui(input, |ui| {
            let c = ui.ctx().clone();
            app.show_inspector(&c);
        });
        assert!(!out.shapes.is_empty(), "Inspect cockpit with Class-A diagnostics must emit shapes cleanly");
        out.textures_delta.clear();
    }

    #[test]
    fn parametric_assemblies_gear_rack_pinion_limits_collision_stop_sub_assemblies_and_step_ap242() {
        use crate::project_io::encode_project_v4_bytes;
        use crate::workbenches::{ActiveWorkbench, SceneMateKind};
        use kernel_assembly::import_assembly_step;

        // 1. Gear-Ratio Coupled Real-Scene Assembly + Joint Limits + Inline Suppression
        let mut app = StudioApp::new_headless();
        assert!(app.exec_cmd(r#"{"op":"preset","preset":"empty"}"#, true));
        assert!(app.exec_cmd(r#"{"op":"create_box","w":1.0,"d":1.0,"h":0.5,"x":0,"y":0,"z":0}"#, false));
        let shaft_a = app.doc.bodies.last().unwrap().id;
        assert!(app.exec_cmd(r#"{"op":"create_box","w":1.0,"d":1.0,"h":0.5,"x":4.0,"y":0,"z":0}"#, false));
        let shaft_b = app.doc.bodies.last().unwrap().id;
        assert!(app.exec_cmd(r#"{"op":"create_box","w":1.6,"d":1.6,"h":0.6,"x":0,"y":0,"z":1.5}"#, false));
        let gear_a = app.doc.bodies.last().unwrap().id;
        assert!(app.exec_cmd(r#"{"op":"create_box","w":1.6,"d":1.6,"h":0.6,"x":4.0,"y":0,"z":1.5}"#, false));
        let gear_b = app.doc.bodies.last().unwrap().id;
        assert!(app.exec_cmd(r#"{"op":"create_box","w":2.0,"d":0.6,"h":0.6,"x":0.0,"y":3.5,"z":0.5}"#, false));
        let rack = app.doc.bodies.last().unwrap().id;
        assert!(app.exec_cmd(r#"{"op":"create_box","w":0.5,"d":0.5,"h":0.5,"x":0.0,"y":3.5,"z":1.4}"#, false));
        let indicator = app.doc.bodies.last().unwrap().id;

        // Assign distinct custom colors & put Rack + Indicator into a rigid Sub-Assembly group!
        assert!(app.exec_cmd(&format!(r#"{{"op":"set_color","id":{rack},"r":0.92,"g":0.42,"b":0.16}}"#), false));
        app.doc.bodies.iter_mut().find(|b| b.id == rack).unwrap().group = Some("Rack_SubAsm".into());
        app.doc.bodies.iter_mut().find(|b| b.id == indicator).unwrap().group = Some("Rack_SubAsm".into());

        app.set_workbench(ActiveWorkbench::Assembly);
        app.eng.assembly.toggle_ground(shaft_a);
        app.eng.assembly.toggle_ground(shaft_b);
        app.eng.assembly.rigid_sub_assemblies = true;

        // Seat & drive Gear A around Shaft A with ±60° joint limit
        app.eng.assembly.draft_mate_kind = SceneMateKind::Coincident;
        app.eng.assembly.draft_mate_axis = 2;
        app.eng.assembly.add_scene_mate(shaft_a, gear_a).unwrap();
        app.eng.assembly.draft_mate_kind = SceneMateKind::Concentric;
        app.eng.assembly.draft_mate_driven = true;
        app.eng.assembly.draft_mate_limit_enabled = true;
        app.eng.assembly.draft_mate_limit_min = -60.0;
        app.eng.assembly.draft_mate_limit_max = 60.0;
        app.eng.assembly.add_scene_mate(shaft_a, gear_a).unwrap();

        // Seat Gear B on Shaft B & couple to Gear A with exact Gear Ratio -2.0
        app.eng.assembly.draft_mate_driven = false;
        app.eng.assembly.draft_mate_limit_enabled = false;
        app.eng.assembly.draft_mate_kind = SceneMateKind::Coincident;
        app.eng.assembly.add_scene_mate(shaft_b, gear_b).unwrap();
        app.eng.assembly.draft_mate_kind = SceneMateKind::Concentric;
        app.eng.assembly.add_scene_mate(shaft_b, gear_b).unwrap();
        app.eng.assembly.draft_mate_kind = SceneMateKind::Gear;
        app.eng.assembly.draft_mate_ratio = -2.0;
        let gear_mate_id = app.eng.assembly.add_scene_mate(gear_a, gear_b).unwrap();

        // Couple Rack to Gear A via Rack-and-Pinion (pitch radius R = 1.0)
        app.eng.assembly.draft_mate_kind = SceneMateKind::RackPinion;
        app.eng.assembly.draft_mate_ratio = 1.0;
        app.eng.assembly.add_scene_mate(gear_a, rack).unwrap();

        // Drive Gear A to 30° -> Gear B must counter-rotate to -60°, Rack & rigid Indicator must shift +π/6!
        app.eng.assembly.drive_angle_deg = 30.0;
        let msg = app.eng.assembly.solve_scene_assembly(&app.doc);
        assert!(msg.contains("converged"), "Multi-coupling assembly must converge: {msg}");
        let ga_tf = app.eng.assembly.scene_poses[&gear_a];
        let gb_tf = app.eng.assembly.scene_poses[&gear_b];
        let rk_tf = app.eng.assembly.scene_poses[&rack];
        let ind_tf = app.eng.assembly.scene_poses[&indicator];

        let ang_of = |tf: kernel_assembly::RigidTransform| -> f64 {
            let rx = tf.transform_dir(DVec3::X);
            rx.y.atan2(rx.x).to_degrees()
        };
        assert!((ang_of(ga_tf) - 30.0).abs() < 1e-2, "Gear A must be at +30°, got {}", ang_of(ga_tf));
        assert!((ang_of(gb_tf) - (-60.0)).abs() < 1e-2, "Gear B must be at -60° (ratio -2), got {}", ang_of(gb_tf));
        let expected_dx = 1.0 * 30.0_f64.to_radians();
        assert!((rk_tf.translation.x - expected_dx).abs() < 1e-3, "Rack Δx={:.4} != {expected_dx:.4}", rk_tf.translation.x);
        assert!(
            (ind_tf.translation.x - rk_tf.translation.x).abs() < 1e-3,
            "Rigid Sub-Assembly follower Indicator must translate identically with Rack"
        );

        // Verify ±60° Revolute Joint Limit clamps drive_angle_deg = 95° strictly to 60°!
        app.eng.assembly.drive_angle_deg = 95.0;
        let _ = app.eng.assembly.solve_scene_assembly(&app.doc);
        assert!((ang_of(app.eng.assembly.scene_poses[&gear_a]) - 60.0).abs() < 1e-2, "Driven joint must clamp at +60° limit");

        // Verify Suppressing the Gear mate leaves it disabled in state
        assert_eq!(app.eng.assembly.toggle_mate_enabled(gear_mate_id), Some(false));
        let _ = app.eng.assembly.solve_scene_assembly(&app.doc);
        assert_eq!(app.eng.assembly.toggle_mate_enabled(gear_mate_id), Some(true));

        // 2. STEP AP242 Nested Sub-Assembly Hierarchy + RGB Color Roundtrip & BOM Sub-Assembly CSV
        let (_, step_txt) = app.eng.assembly.export_step().expect("STEP AP242 export");
        assert!(step_txt.contains("COLOUR_RGB") && step_txt.contains("Rack_SubAsm"));
        let imp = import_assembly_step(&step_txt).expect("STEP AP242 import");
        assert!(
            imp.occurrences.iter().any(|o| o.sub_assembly.as_deref() == Some("Rack_SubAsm")),
            "Imported STEP AP242 must preserve Rack_SubAsm nested hierarchy"
        );
        let bom_csv = app.eng.assembly.export_bom_csv();
        assert!(bom_csv.contains("Sub-Assembly") && bom_csv.contains("Rack_SubAsm"));

        // 3. Live Kinematic Playback with BVH Collision-Stop Protection!
        let mut stop_app = StudioApp::new_headless();
        assert!(stop_app.exec_cmd(r#"{"op":"preset","preset":"empty"}"#, true));
        assert!(stop_app.exec_cmd(r#"{"op":"create_box","w":0.8,"d":0.8,"h":0.5,"x":0,"y":0,"z":0}"#, false));
        let pivot = stop_app.doc.bodies.last().unwrap().id;
        // Swing arm centered at (0,0) with long span along X (length 4.0) rotating around Z
        assert!(stop_app.exec_cmd(r#"{"op":"create_box","w":4.4,"d":0.5,"h":0.5,"x":0,"y":0,"z":0.5}"#, false));
        let arm = stop_app.doc.bodies.last().unwrap().id;
        // Stationary obstacle post positioned in the sweep path at (+1.5, +1.5, 0.5) (clear at θ=0°, hit near θ=45°!)
        assert!(stop_app.exec_cmd(r#"{"op":"create_box","w":0.7,"d":0.7,"h":1.2,"x":1.5,"y":1.5,"z":0.2}"#, false));
        let post = stop_app.doc.bodies.last().unwrap().id;

        stop_app.eng.assembly.toggle_ground(pivot);
        stop_app.eng.assembly.toggle_ground(post);
        stop_app.eng.assembly.draft_mate_kind = SceneMateKind::Coincident;
        stop_app.eng.assembly.draft_mate_axis = 2;
        stop_app.eng.assembly.add_scene_mate(pivot, arm).unwrap();
        stop_app.eng.assembly.draft_mate_kind = SceneMateKind::Concentric;
        stop_app.eng.assembly.draft_mate_driven = true;
        stop_app.eng.assembly.add_scene_mate(pivot, arm).unwrap();

        stop_app.eng.assembly.drive_angle_deg = 0.0;
        let _ = stop_app.eng.assembly.solve_scene_assembly(&stop_app.doc);
        assert!(!stop_app.eng.assembly.is_body_colliding(arm), "Arm must start collision-free at θ=0°");

        stop_app.eng.assembly.anim_playing = true;
        stop_app.eng.assembly.stop_on_collision = true;
        stop_app.eng.assembly.anim_speed_deg_s = 100.0;
        stop_app.eng.assembly.anim_min_deg = 0.0;
        stop_app.eng.assembly.anim_max_deg = 90.0;
        let mut stop_msg = None;
        for _ in 0..30 {
            if let Some(m) = stop_app.eng.assembly.step_kinematic_animation(&stop_app.doc, 0.05) {
                stop_msg = Some(m);
                break;
            }
        }
        assert!(
            stop_app.eng.assembly.collision_stopped && !stop_app.eng.assembly.anim_playing,
            "BVH Collision-Stop must halt kinematic playback before penetrating obstacle; msg={stop_msg:?}"
        );
        assert!(stop_app.eng.assembly.drive_angle_deg > 10.0 && stop_app.eng.assembly.drive_angle_deg < 60.0);

        // 4. .aetherproj v4 Roundtrip Preserves Gear/RackPinion/Limits/Suppression & Kinematic Config
        let _ = app.eng.assembly.toggle_mate_enabled(gear_mate_id); // save suppressed state too
        let bytes = encode_project_v4_bytes(
            &app.doc,
            &app.cam,
            &app.named_views,
            &app.eng.formulas.rows,
            Some(&app.eng),
        )
        .expect("encode v4 assembly");
        let mut reloaded = StudioApp::new_headless();
        reloaded.load_project_bytes("AsmV4", &bytes).expect("reload v4 assembly");
        assert!(reloaded.eng.assembly.rigid_sub_assemblies);
        assert!(reloaded.eng.assembly.scene_mates.iter().any(|m| m.kind == SceneMateKind::Gear && !m.enabled && (m.ratio - (-2.0)).abs() < 1e-6));
        assert!(reloaded.eng.assembly.scene_mates.iter().any(|m| m.kind == SceneMateKind::RackPinion && (m.ratio - 1.0).abs() < 1e-6));
        assert!(reloaded.eng.assembly.scene_mates.iter().any(|m| m.limit_enabled && (m.limit_max - 60.0).abs() < 1e-6));

        // 5. Headless egui pass across Assembly Ribbon, Inline Mate Editor & BOM Table with Sub-Asm column
        app.eng.assembly.editing_mate_id = Some(gear_mate_id);
        app.eng.assembly.bom_open = true;
        let ctx = egui::Context::default();
        install_studio_fonts(&ctx);
        apply_studio_preset(&ctx, ThemePreset::DarkSlate);
        let vp_rect = Rect::from_min_size(Pos2::ZERO, Vec2::new(1440.0, 900.0));
        let input = egui::RawInput {
            screen_rect: Some(vp_rect),
            ..Default::default()
        };
        let mut out = ctx.run_ui(input, |ui| {
            let c = ui.ctx().clone();
            app.show_solidcraft_ribbon(&c);
            app.show_inspector(&c);
            app.show_engineering_windows(&c);
        });
        assert!(!out.shapes.is_empty(), "Upgraded Assembly Inspector, Ribbon & BOM must emit shapes cleanly");
        out.textures_delta.clear();
    }

    #[test]
    fn ui_polish_m12_contrast_responsive_ribbon_inspector_reopen_palette_scrim_empty_states_and_esc_cascade() {
        use crate::ribbon::RibbonTab;
        use crate::theme::{GOLD, GREEN, ORANGE, StudioTheme, TEAL, ThemePreset};

        // 1. Light-Mode WCAG semantic accent readability (`StudioTheme::readable_accent`)
        let dark = StudioTheme::for_preset(ThemePreset::DarkSlate);
        let light = StudioTheme::for_preset(ThemePreset::DaylightStudio);
        let luma = |c: egui::Color32| {
            0.299 * f32::from(c.r()) + 0.587 * f32::from(c.g()) + 0.114 * f32::from(c.b())
        };
        assert_eq!(dark.readable_accent(GOLD), GOLD);
        assert_eq!(dark.readable_accent(TEAL), TEAL);
        for bright in [GOLD, TEAL, GREEN, ORANGE] {
            let darkened = light.readable_accent(bright);
            assert!(
                luma(darkened) < luma(bright) && luma(darkened) <= 122.0,
                "Daylight readable_accent must darken bright hue {bright:?} -> {darkened:?} (luma {:.1})",
                luma(darkened)
            );
        }

        // 2. Deterministic 5-Stage `Esc` Step-Back Cascade
        let mut app = StudioApp::new_headless();
        assert!(!app.doc.bodies.is_empty());
        let b0 = app.doc.bodies[0].id;
        app.selected_ids = vec![b0];
        app.create_tool = Some(CreateTool::Box);
        app.eng.shortcuts_open = true;
        app.open_popover = Some(TopPopover::Shade);

        // Stage 1: dismisses transient popover while preserving help modal, create tool & selection
        app.handle_escape_cascade();
        assert!(app.open_popover.is_none());
        assert!(app.eng.shortcuts_open);
        assert_eq!(app.create_tool, Some(CreateTool::Box));
        assert_eq!(app.selected_ids, vec![b0]);

        // Stage 2: closes help modal while preserving create tool & selection
        app.handle_escape_cascade();
        assert!(!app.eng.shortcuts_open);
        assert_eq!(app.create_tool, Some(CreateTool::Box));
        assert_eq!(app.selected_ids, vec![b0]);

        // Stage 3: exits active create tool while preserving selection
        app.handle_escape_cascade();
        assert!(app.create_tool.is_none());
        assert_eq!(app.selected_ids, vec![b0]);

        // Stage 4: clears selection cleanly
        app.handle_escape_cascade();
        assert!(app.selected_ids.is_empty());

        // 3. Command Palette action enforces popover mutual exclusion & same-frame guard
        app.open_popover = Some(TopPopover::File);
        app.open_ribbon_group = Some("Create");
        app.run_action("search");
        assert!(app.palette_open);
        assert!(app.popover_opened_this_frame);
        assert!(app.open_popover.is_none());
        assert!(app.open_ribbon_group.is_none());

        // 4. Headless egui pass across narrow (960x660) & wide (1440x900) windows, all 4 themes,
        //    all 8 RibbonTabs, empty/filtered Outliner states, collapsed Inspector reopen pill,
        //    Command Palette (populated + empty query), wrapped long toast & F1/About modals
        let ctx = egui::Context::default();
        install_studio_fonts(&ctx);
        for (preset, size) in [
            (ThemePreset::DarkSlate, Vec2::new(1440.0, 900.0)),
            (ThemePreset::DaylightStudio, Vec2::new(960.0, 660.0)),
            (ThemePreset::Graphite, Vec2::new(1100.0, 720.0)),
            (ThemePreset::Blueprint, Vec2::new(1280.0, 800.0)),
        ] {
            app.set_theme_preset(preset);
            apply_studio_preset(&ctx, preset);

            // Empty-filter Outliner + collapsed Inspector reopen pill + populated Command Palette
            app.search_query = "__no_such_body_xyz__".into();
            app.insp_collapsed = true;
            app.palette_open = true;
            app.palette_query = "sheet".into();
            app.set_toast(
                "Long engineering kernel diagnostic toast message verifying graceful multi-line wrapping inside the centered bottom toast pill without overflowing narrow viewports",
                false,
            );
            let input = egui::RawInput {
                screen_rect: Some(Rect::from_min_size(Pos2::ZERO, size)),
                ..Default::default()
            };
            let mut out = ctx.run_ui(input.clone(), |ui| {
                let c = ui.ctx().clone();
                app.show_solidcraft_app_bar(&c);
                app.show_solidcraft_ribbon(&c);
                app.show_history_timeline_bar(&c);
                app.show_outliner(&c);
                app.show_inspector(&c);
                app.show_viewport_nav_bar(&c);
                app.show_command_palette(&c);
            });
            assert!(!out.shapes.is_empty(), "Preset {preset:?} narrow/wide pass must emit shapes");
            out.textures_delta.clear();

            // Expanded Inspector utility header + zero-match Command Palette + F1/About modals
            app.insp_collapsed = false;
            app.inspector_pinned = true;
            app.palette_query = "zzzz_nonexistent_cmd".into();
            app.eng.shortcuts_open = true;
            app.eng.about_open = true;
            let mut out2 = ctx.run_ui(input, |ui| {
                let c = ui.ctx().clone();
                app.show_inspector(&c);
                app.show_command_palette(&c);
                app.show_help_modals(&c);
            });
            assert!(!out2.shapes.is_empty());
            out2.textures_delta.clear();
            app.eng.shortcuts_open = false;
            app.eng.about_open = false;
            app.palette_open = false;
            app.search_query.clear();
        }

        // Empty-scene Outliner quick-create card + all 8 RibbonTabs on narrow 960px screen
        assert!(app.exec_cmd(r#"{"op":"preset","preset":"empty"}"#, true));
        assert!(app.doc.bodies.is_empty());
        let narrow = egui::RawInput {
            screen_rect: Some(Rect::from_min_size(Pos2::ZERO, Vec2::new(960.0, 660.0))),
            ..Default::default()
        };
        for tab in RibbonTab::ALL {
            app.select_ribbon_tab(tab);
            let mut out = ctx.run_ui(narrow.clone(), |ui| {
                let c = ui.ctx().clone();
                app.show_solidcraft_ribbon(&c);
                app.show_outliner(&c);
            });
            assert!(!out.shapes.is_empty(), "Narrow RibbonTab::{tab:?} + empty Outliner must emit shapes");
            out.textures_delta.clear();
        }
    }

    #[test]
    fn milestone13_persistent_tnp_survives_topology_shifts_and_multi_variant_design_configurations_table() {
        use crate::configs::{BatchExportFormat, ConfigurationTableState};
        use crate::features::FeatureRecipe;
        use crate::project_io::encode_project_v4_bytes;

        let mut app = StudioApp::new_headless();
        assert!(app.exec_cmd(r#"{"op":"preset","preset":"empty"}"#, true));

        // 1. Build a parametric Box driven by fx Formula Sheet variables (base_w=40, base_d=25, wall_t=2.0)
        assert!(app.exec_cmd(r#"{"op":"create_box","w":6.0,"d":4.0,"h":3.0,"x":0,"y":0,"z":0}"#, false));
        let box_id = app.doc.bodies.last().unwrap().id;
        app.doc.features[0].bindings.insert("w".into(), "base_w * 0.15".into());
        app.doc.features[0].bindings.insert("d".into(), "base_d * 0.16".into());
        app.doc.features[0].bindings.insert("h".into(), "wall_t * 1.5".into());

        // Find the top +X edge (z=3, x=3) and top +Z face on the Box
        let (top_edge_idx, top_face_idx) = match &app.doc.bodies[0].kind {
            BodyKind::SolidBRep { brep, solid } => {
                let edges = brep.extract_edges(*solid);
                let ei = edges
                    .iter()
                    .position(|e| {
                        let m = (e.start + e.end) * 0.5;
                        m.z > 2.5 && m.x > 2.5
                    })
                    .expect("top +X edge");
                let fi = brep
                    .solids
                    .get(*solid)
                    .unwrap()
                    .faces
                    .iter()
                    .position(|&fid| brep.faces.get(fid).unwrap().normal.z > 0.9)
                    .expect("top +Z face");
                (ei, fi)
            }
            _ => panic!("expected SolidBRep"),
        };

        // Apply Fillet on top +X edge & Shell opening the top +Z face -> auto-captures PersistentEdgeRef & PersistentFaceRef!
        assert!(app.exec_cmd(
            &format!(r#"{{"op":"fillet_edges","id":{box_id},"edges":[{top_edge_idx}],"radius":0.35,"segments":8}}"#),
            false
        ));
        assert_eq!(app.doc.features[1].edge_refs.len(), 1, "Fillet must capture PersistentEdgeRef");

        // Re-locate top +Z face index after fillet
        let top_face_after_fillet = match &app.doc.bodies[0].kind {
            BodyKind::SolidBRep { brep, solid } => brep
                .solids
                .get(*solid)
                .unwrap()
                .faces
                .iter()
                .position(|&fid| brep.faces.get(fid).unwrap().normal.z > 0.9)
                .expect("top +Z face after fillet"),
            _ => panic!("expected SolidBRep"),
        };
        assert!(app.exec_cmd(
            &format!(r#"{{"op":"shell","id":{box_id},"face_indices":[{top_face_after_fillet}],"thickness":0.25}}"#),
            false
        ));
        assert_eq!(app.doc.features[2].face_refs.len(), 1, "Shell must capture PersistentFaceRef");
        assert_eq!(app.doc.features[2].face_refs[0].semantic_label, "max_z");

        // 2. Deliberately shift/corrupt raw fallback indices to prove Persistent TNP ignores stale array indices!
        let wrong_edge = if top_edge_idx == 0 { 1 } else { 0 };
        let wrong_face = if top_face_after_fillet == 0 { 1 } else { 0 };
        if let FeatureRecipe::FilletEdges { edges, .. } = &mut app.doc.features[1].recipe {
            *edges = vec![wrong_edge];
        }
        if let FeatureRecipe::Shell { face_indices, .. } = &mut app.doc.features[2].recipe {
            *face_indices = vec![wrong_face];
        }
        app.doc.features[1].edge_refs[0].fallback_index = wrong_edge;
        app.doc.features[2].face_refs[0].fallback_index = wrong_face;
        // Also invalidate origin tags to prove scale-invariant Semantic+Geometric resolution works across fresh upstream regens
        app.doc.features[1].edge_refs[0].face_a.origin_tag = kernel_brep::PersistentTag(888_001);
        app.doc.features[1].edge_refs[0].face_b.origin_tag = kernel_brep::PersistentTag(888_002);
        app.doc.features[2].face_refs[0].origin_tag = kernel_brep::PersistentTag(888_003);
        let _ = top_face_idx;

        let (ok, err) = app.rebuild_parametric_features();
        assert_eq!((ok, err), (3, 0), "Persistent TNP must cleanly resolve shifted indices with zero errors");
        assert!(app.doc.features[1].tnp_summary.has_rebound(), "Fillet TNP must report rebind");
        assert!(app.doc.features[2].tnp_summary.has_rebound(), "Shell TNP must report rebind");
        assert_eq!(app.doc.features[1].tnp_summary.unresolved, 0);
        assert_eq!(app.doc.features[2].tnp_summary.unresolved, 0);

        // 3. Multi-Variant Design Configurations / Part Family Table (Compact / Default / Heavy-Duty + Suppression)
        let gen_msg = app
            .eng
            .configs
            .generate_three_size_family(&app.doc, &app.eng.formulas);
        assert!(gen_msg.contains("Generated"), "msg={gen_msg}");
        assert_eq!(app.eng.configs.configs.len(), 3);

        // Suppress Shell feature #3 in Compact variant so Compact stays solid while Heavy-Duty stays hollowed!
        let shell_feat_id = app.doc.features[2].id;
        let compact_id = app.eng.configs.configs.iter().find(|c| c.name == "Compact").unwrap().id;
        let default_id = app.eng.configs.configs.iter().find(|c| c.name == "Default").unwrap().id;
        let heavy_id = app.eng.configs.configs.iter().find(|c| c.name == "Heavy-Duty").unwrap().id;
        app.eng
            .configs
            .configs
            .iter_mut()
            .find(|c| c.id == compact_id)
            .unwrap()
            .suppressed_features
            .insert(shell_feat_id, true);

        app.evaluate_all_configurations();
        let c_compact = app.eng.configs.configs.iter().find(|c| c.id == compact_id).unwrap();
        let c_default = app.eng.configs.configs.iter().find(|c| c.id == default_id).unwrap();
        let c_heavy = app.eng.configs.configs.iter().find(|c| c.id == heavy_id).unwrap();
        assert_eq!(c_compact.cached_errors, 0);
        assert_eq!(c_default.cached_errors, 0);
        assert_eq!(c_heavy.cached_errors, 0);
        assert!(
            c_heavy.cached_mass_g.unwrap() > c_default.cached_mass_g.unwrap(),
            "Heavy-Duty ({:?}g) must outweigh Default ({:?}g)",
            c_heavy.cached_mass_g,
            c_default.cached_mass_g
        );

        // Switching to Heavy-Duty activates its part number and rebuilds cleanly
        app.activate_configuration(heavy_id);
        assert_eq!(app.eng.configs.active_id, heavy_id);
        assert_eq!(app.eng.configs.active_part_number(), "AETH-100-HD");

        // 4. Design Table CSV Export & Roundtrip Import
        let csv = app.eng.configs.export_csv(&app.eng.formulas, &app.doc.features);
        assert!(csv.contains("$base_w") && csv.contains("Heavy-Duty") && csv.contains("AETH-100-SM"));
        let mut fresh_cfg = ConfigurationTableState::default();
        fresh_cfg.capture_baseline_formulas(&app.eng.formulas);
        let imported = fresh_cfg.import_csv(&csv).expect("CSV import");
        assert_eq!(imported, 3);
        let imp_compact = fresh_cfg.configs.iter().find(|c| c.name == "Compact").unwrap();
        assert_eq!(imp_compact.suppressed_features.get(&shell_feat_id), Some(&true));

        // 5. Batch Export All Configurations (STEP AP242 & Binary STL)
        let batch_dir = std::env::temp_dir().join("aether_m13_batch_configs_test");
        let _ = std::fs::remove_dir_all(&batch_dir);
        let (n_step, step_files) = app
            .eng
            .configs
            .batch_export_to_dir(&batch_dir, BatchExportFormat::StepAp242, &mut app.doc, &mut app.eng.formulas)
            .expect("batch STEP export");
        assert_eq!(n_step, 3, "Expected 3 STEP files: {step_files:?}");
        let (n_stl, stl_files) = app
            .eng
            .configs
            .batch_export_to_dir(&batch_dir, BatchExportFormat::BinaryStl, &mut app.doc, &mut app.eng.formulas)
            .expect("batch STL export");
        assert_eq!(n_stl, 3, "Expected 3 STL files: {stl_files:?}");
        assert_eq!(app.eng.configs.active_id, heavy_id, "Batch export must restore active config");
        let _ = std::fs::remove_dir_all(&batch_dir);

        // 6. .aetherproj v4 Roundtrip Preserves Feature TNP Refs + Design Configurations Table
        let bytes = encode_project_v4_bytes(
            &app.doc,
            &app.cam,
            &app.named_views,
            &app.eng.formulas.rows,
            Some(&app.eng),
        )
        .expect("encode v4 with TNP & Configs");
        let mut reloaded = StudioApp::new_headless();
        reloaded
            .load_project_bytes("TnpConfigs", &bytes)
            .expect("decode v4 with TNP & Configs");
        assert_eq!(reloaded.eng.configs.configs.len(), 3);
        assert_eq!(reloaded.eng.configs.active_id, heavy_id);
        assert_eq!(reloaded.doc.features[1].edge_refs.len(), 1);
        assert_eq!(reloaded.doc.features[2].face_refs.len(), 1);
        assert_eq!(reloaded.doc.features[2].face_refs[0].semantic_label, "max_z");

        // 7. Headless egui pass across Design Table window, Browser Features Config switcher & TNP badges, Feature Editor TNP card
        app.ol_tab = OutlinerTab::Features;
        app.editing_feature_id = Some(app.doc.features[1].id);
        app.eng.configs.open = true;
        let ctx = egui::Context::default();
        install_studio_fonts(&ctx);
        for preset in [ThemePreset::DarkSlate, ThemePreset::DaylightStudio] {
            app.set_theme_preset(preset);
            apply_studio_preset(&ctx, preset);
            let input = egui::RawInput {
                screen_rect: Some(Rect::from_min_size(Pos2::ZERO, Vec2::new(1440.0, 900.0))),
                ..Default::default()
            };
            let mut out = ctx.run_ui(input, |ui| {
                let c = ui.ctx().clone();
                app.show_solidcraft_ribbon(&c);
                app.show_outliner(&c);
                app.show_inspector(&c);
                app.show_engineering_windows(&c);
            });
            assert!(!out.shapes.is_empty(), "Milestone 13 UI pass ({preset:?}) must emit shapes cleanly");
            out.textures_delta.clear();
        }
    }

    #[test]
    fn milestone14_multi_mode_gizmo_snaps_contextual_action_bar_guidance_strip_and_hover_readout() {
        let mut app = StudioApp::new_headless();
        let rect = Rect::from_min_size(Pos2::ZERO, Vec2::new(1440.0, 900.0));
        app.last_viewport_rect = rect;
        app.last_vp = app.cam.view_proj(rect.width() / rect.height());

        // 1. Multi-mode 3D Gizmo generation across Universal / Translate / Rotate / Scale / Off
        let body_id = app
            .doc
            .bodies
            .iter()
            .find(|b| !b.cache.edges_meta.is_empty() && !b.cache.faces_meta.is_empty())
            .expect("starter B-Rep body")
            .id;
        app.select_mode = SelectMode::Body;
        app.select_body(body_id, false);

        app.gizmo_mode = GizmoMode::Universal;
        let univ = app.active_gizmo_handles();
        assert_eq!(univ.len(), 9, "Universal gizmo must expose 3 arrows + 3 planes + 3 rotate arcs");
        assert!(univ.iter().any(|h| matches!(h.kind, GizmoKind::TranslateAxis)));
        assert!(univ.iter().any(|h| matches!(h.kind, GizmoKind::TranslatePlane { .. })));
        assert!(univ.iter().any(|h| matches!(
            h.kind,
            GizmoKind::RotateRing { start_rad, end_rad, .. } if (end_rad - start_rad) < std::f64::consts::FRAC_PI_2
        )), "Universal mode must render sleek compact quarter-arcs, not giant 360° wire cages");

        // Constant compact screen-space size even when zoomed right up close
        let prev_dist = app.cam.dist;
        app.cam.dist = 3.5;
        let close_vp = app.cam.view_proj(rect.width() / rect.height());
        let close_z = app
            .active_gizmo_handles()
            .into_iter()
            .find(|h| h.axis_name == "Z")
            .unwrap();
        let (p0_close, _) = project_to_screen(close_z.origin, &close_vp, rect).unwrap();
        let (p1_close, _) = project_to_screen(close_z.tip, &close_vp, rect).unwrap();
        let px_len = (p1_close - p0_close).length();
        assert!(
            px_len <= 72.0,
            "Modern gizmo must stay compact (<= 72px) even when zoomed in closely, got {px_len:.1}px"
        );
        app.cam.dist = prev_dist;

        app.gizmo_mode = GizmoMode::Translate;
        assert_eq!(app.active_gizmo_handles().len(), 6, "Translate mode: 3 axes + 3 planes");

        app.gizmo_mode = GizmoMode::Rotate;
        let rot_handles = app.active_gizmo_handles();
        assert_eq!(rot_handles.len(), 3, "Rotate mode: 3 full rings");
        assert!(rot_handles.iter().all(|h| matches!(
            h.kind,
            GizmoKind::RotateRing { start_rad, end_rad, .. } if (end_rad - start_rad) > 6.0
        )));

        app.gizmo_mode = GizmoMode::Scale;
        let scl_handles = app.active_gizmo_handles();
        assert_eq!(scl_handles.len(), 4, "Scale mode: 3 axis cubes + 1 uniform diamond");
        assert!(scl_handles.iter().any(|h| matches!(h.kind, GizmoKind::ScaleUniform { .. })));

        // Uniform scale diamond must be pickable at projected origin
        let uni_h = scl_handles.iter().find(|h| matches!(h.kind, GizmoKind::ScaleUniform { .. })).unwrap();
        let (sp_center, _) = project_to_screen(uni_h.origin, &app.last_vp, rect).unwrap();
        let picked_uni = pick_gizmo(&scl_handles, &app.last_vp, rect, sp_center);
        assert_eq!(picked_uni.as_ref().map(|h| h.axis_name), Some("Scale XYZ"));

        app.gizmo_mode = GizmoMode::Off;
        assert!(app.active_gizmo_handles().is_empty(), "Off mode hides body transform gizmos");

        // 2. Click-Gizmo-to-Type launches pre-locked Modal with numeric focus
        app.gizmo_mode = GizmoMode::Universal;
        let xy_handle = app
            .active_gizmo_handles()
            .into_iter()
            .find(|h| h.axis_name == "XY")
            .expect("XY planar handle");
        app.start_modal_from_gizmo_handle(&xy_handle);
        assert!(app.modal.as_ref().is_some_and(|m| m.focus_num
            && matches!(m.kind, ModalKind::Move { axis: ModalAxis::Xy, .. })));
        app.cancel_modal(true);

        let rotz_handle = app
            .active_gizmo_handles()
            .into_iter()
            .find(|h| h.axis_name == "Rot Z")
            .expect("Rot Z ring handle");
        app.start_modal_from_gizmo_handle(&rotz_handle);
        assert!(app.modal.as_ref().is_some_and(|m| m.focus_num
            && matches!(m.kind, ModalKind::Rotate { axis: ModalAxis::Z, .. })));
        app.cancel_modal(true);

        // 3. Picked Face -> PushPullFace handle; Picked Edge -> EdgeBevel direct drag handle
        app.picked_face = Some(PickedFace::single(body_id, 0));
        let f_handles = app.active_gizmo_handles();
        assert_eq!(f_handles.len(), 1);
        assert!(f_handles[0].is_push_pull());
        app.picked_face = None;

        app.picked_edges = Some(PickedEdges { body_id, edge_indices: vec![0] });
        let e_handles = app.active_gizmo_handles();
        assert_eq!(e_handles.len(), 1);
        assert!(matches!(e_handles[0].kind, GizmoKind::EdgeBevel { .. }));
        app.start_modal_from_gizmo_handle(&e_handles[0]);
        assert!(matches!(app.modal.as_ref().map(|m| &m.kind), Some(ModalKind::Bevel { .. })));
        app.cancel_modal(true);
        app.picked_edges = None;

        // 4. 3D Object Snap Settings quantization & vertex snapping excluding moving body
        app.snap = SnapSettings::default();
        assert!((app.snap.quantize_linear(0.39, false) - 0.50).abs() < 1e-6);
        assert!((app.snap.quantize_linear(0.39, true) - 0.40).abs() < 1e-6);
        assert!((app.snap.quantize_angle(23.0, false) - 30.0).abs() < 1e-6);
        assert!((app.snap.quantize_angle(23.0, true) - 23.0).abs() < 1e-6);
        assert!((app.snap.quantize_scale(1.16, false) - 1.20).abs() < 1e-6);
        app.snap.enabled = false;
        assert!((app.snap.quantize_linear(0.373, false) - 0.373).abs() < 1e-6);
        app.snap.enabled = true;

        // Create a second box via quick create tool & verify 3D object snap targets it while excluding body 1
        let before_cnt = app.doc.bodies.len();
        app.create_tool = Some(CreateTool::Box);
        app.place_on_canvas = true;
        app.params.pos_x = 4.5;
        app.params.pos_y = 0.0;
        app.params.pos_z = 0.0;
        app.apply_quick_create_tool();
        assert_eq!(app.doc.bodies.len(), before_cnt + 1);
        let box2 = app.doc.bodies.last().unwrap().clone();
        let vtx_target = box2.cache.edges_meta[0].start;
        let (vtx_sp, _) = project_to_screen(vtx_target, &app.last_vp, rect).unwrap();
        let snapped = snap_3d_object_point(
            &app.doc,
            &app.cam,
            &app.last_vp,
            rect,
            vtx_sp,
            &app.snap,
            Some(body_id),
        )
        .expect("must snap to box2 vertex while excluding body 1");
        assert_eq!(snapped.body_id, Some(box2.id));
        assert_eq!(snapped.kind, crate::measure::MeasureSnapKind::Vertex);
        app.active_snap_pt = Some(snapped);

        // Escape cascade clears place_on_canvas + create_tool + active_snap_pt
        app.handle_escape_cascade();
        assert!(app.create_tool.is_none());
        assert!(!app.place_on_canvas);
        assert!(app.active_snap_pt.is_none());

        // 5. Build ViewportFrame with live RotateRing drag sweep wedge & verify dynamic geometry
        app.gizmo_mode = GizmoMode::Universal;
        app.select_body(body_id, false);
        let rot_h = app.active_gizmo_handles().into_iter().find(|h| h.axis_name == "Rot Z").unwrap();
        app.gizmo_drag = Some(GizmoDrag {
            handle: rot_h,
            start_pos: Pos2::new(640.0, 400.0),
            screen_axis: Vec2::new(1.0, 0.0),
            start_angle_rad: 0.0,
            start_value: 0.0,
            value: 45.0,
            delta_vec: DVec3::ZERO,
            snap_hit: Some(snapped),
        });
        let frame = app.build_viewport_frame(rect);
        assert!(!frame.dyn_lines.is_empty(), "Universal gizmo + rotation arc wedge must emit 3D line batches");

        // 6. Headless egui passes covering Contextual Action Bar, Command Assist Strip, Snap Popover & Hover HUD
        let ctx = egui::Context::default();
        install_studio_fonts(&ctx);
        for preset in [ThemePreset::DarkSlate, ThemePreset::DaylightStudio] {
            app.set_theme_preset(preset);
            apply_studio_preset(&ctx, preset);

            // Pass A: Active Gizmo Drag + Command Assist + Live HUD callout
            let input = egui::RawInput {
                screen_rect: Some(rect),
                ..Default::default()
            };
            let mut out_a = ctx.run_ui(input.clone(), |ui| {
                let c = ui.ctx().clone();
                let t = app.theme();
                app.show_command_assist_bar(&c);
                app.show_viewport_nav_bar(&c);
                paint_live_viewport_hud(&app, ui.painter(), &app.last_vp, rect, &t);
            });
            assert!(!out_a.shapes.is_empty());
            out_a.textures_delta.clear();

            // Pass B: Single Body -> Contextual Action Bar + Hover Face + Snap Popover
            app.gizmo_drag = None;
            app.hover_face = Some((body_id, 0));
            app.active_snap_pt = Some(snapped);
            assert!(app.has_contextual_action_bar());
            let mut out_b = ctx.run_ui(input.clone(), |ui| {
                let c = ui.ctx().clone();
                let t = app.theme();
                app.show_contextual_action_bar(&c);
                app.show_viewport_nav_bar(&c);
                paint_live_viewport_hud(&app, ui.painter(), &app.last_vp, rect, &t);
            });
            assert!(!out_b.shapes.is_empty());
            out_b.textures_delta.clear();

            // Pass C: 2 Bodies Contextual Bar + Snap Popover hides Contextual Bar cleanly (no overlap!)
            app.selected_ids = vec![body_id, box2.id];
            assert!(app.has_contextual_action_bar());
            app.open_popover = Some(TopPopover::Snap);
            assert!(!app.has_contextual_action_bar(), "Snap popover must auto-hide contextual bar");
            let mut out_c = ctx.run_ui(input.clone(), |ui| {
                let c = ui.ctx().clone();
                app.show_top_popovers(&c);
                app.show_viewport_nav_bar(&c);
            });
            assert!(!out_c.shapes.is_empty());
            out_c.textures_delta.clear();
            app.open_popover = None;

            // Pass D: Active Bevel Modal -> Quick Preset Chips in Command Assist + Live Modal Strip
            app.selected_ids = vec![body_id];
            app.picked_edges = Some(PickedEdges { body_id, edge_indices: vec![0] });
            app.start_modal_bevel();
            let mut out_d = ctx.run_ui(input, |ui| {
                let c = ui.ctx().clone();
                let t = app.theme();
                app.show_command_assist_bar(&c);
                app.show_viewport_nav_bar(&c);
                paint_live_viewport_hud(&app, ui.painter(), &app.last_vp, rect, &t);
            });
            assert!(!out_d.shapes.is_empty());
            out_d.textures_delta.clear();
            app.cancel_modal(true);
            app.picked_edges = None;

            // Pass E: Generous & User-Resized Floating Side Panels (Browser Scene/Features/Assets + Inspector)
            app.inspector_pinned = true;
            app.ol_height = Some(620.0);
            app.ol_width = Some(300.0);
            app.insp_height = Some(540.0);
            app.insp_width = Some(320.0);
            for tab in [OutlinerTab::Scene, OutlinerTab::Features, OutlinerTab::Assets] {
                app.ol_tab = tab;
                let mut out_e = ctx.run_ui(
                    egui::RawInput {
                        screen_rect: Some(rect),
                        ..Default::default()
                    },
                    |ui| {
                        let c = ui.ctx().clone();
                        app.show_solidcraft_app_bar(&c);
                        app.show_outliner(&c);
                        app.show_inspector(&c);
                    },
                );
                assert!(!out_e.shapes.is_empty(), "Resized side panels ({tab:?}, {preset:?}) must render cleanly");
                out_e.textures_delta.clear();
            }
            app.ol_height = None;
            app.ol_width = None;
            app.insp_height = None;
            app.insp_width = None;
        }

        // 7. Verify LMB Drag -> Marquee Box Select (no camera orbit) & MMB Drag -> Camera Orbit!
        app.selected_ids.clear();
        app.box_select_mode = false;
        let yaw_before = app.cam.yaw;
        let pitch_before = app.cam.pitch;
        let run_vp_frame = |app: &mut StudioApp, events: Vec<egui::Event>| {
            let mut out = ctx.run_ui(
                egui::RawInput {
                    screen_rect: Some(rect),
                    events,
                    ..Default::default()
                },
                |ui| {
                    let c = ui.ctx().clone();
                    egui::CentralPanel::no_frame().show(ui, |ui| {
                        let r = ui.max_rect();
                        let resp = ui.allocate_rect(r, Sense::click_and_drag());
                        app.handle_viewport_input(&c, r, &resp);
                    });
                },
            );
            out.textures_delta.clear();
        };
        // Warm up CentralPanel viewport rect so egui registers its hit-test area before pointer press
        run_vp_frame(&mut app, vec![egui::Event::PointerMoved(Pos2::new(200.0, 200.0))]);
        run_vp_frame(
            &mut app,
            vec![egui::Event::PointerButton {
                pos: Pos2::new(200.0, 200.0),
                button: egui::PointerButton::Primary,
                pressed: true,
                modifiers: egui::Modifiers::NONE,
            }],
        );
        run_vp_frame(&mut app, vec![egui::Event::PointerMoved(Pos2::new(340.0, 320.0))]);
        assert!(app.marquee_drag.is_some(), "LMB drag on canvas must start marquee box selection");
        assert!(
            (app.cam.yaw - yaw_before).abs() < 1e-6 && (app.cam.pitch - pitch_before).abs() < 1e-6,
            "LMB drag must NOT orbit the camera"
        );
        run_vp_frame(
            &mut app,
            vec![egui::Event::PointerButton {
                pos: Pos2::new(340.0, 320.0),
                button: egui::PointerButton::Primary,
                pressed: false,
                modifiers: egui::Modifiers::NONE,
            }],
        );
        assert!(app.marquee_drag.is_none());

        // MMB drag must orbit the 3D camera directly
        run_vp_frame(&mut app, vec![egui::Event::PointerMoved(Pos2::new(500.0, 400.0))]);
        run_vp_frame(
            &mut app,
            vec![egui::Event::PointerButton {
                pos: Pos2::new(500.0, 400.0),
                button: egui::PointerButton::Middle,
                pressed: true,
                modifiers: egui::Modifiers::NONE,
            }],
        );
        run_vp_frame(&mut app, vec![egui::Event::PointerMoved(Pos2::new(620.0, 430.0))]);
        assert!(
            (app.cam.yaw - yaw_before).abs() > 0.05,
            "MMB drag must orbit the 3D camera directly"
        );
    }

    #[test]
    fn milestone16_3d_subelement_marquee_edges_faces_and_cvs() {
        let mut app = StudioApp::new_headless();
        assert!(app.exec_cmd(r#"{"op":"preset","preset":"empty"}"#, false));
        assert!(app.exec_cmd(r#"{"op":"create_box","w":4.0,"d":4.0,"h":2.0,"x":0,"y":0,"z":0}"#, true));
        let box_id = app.doc.bodies.last().unwrap().id;
        let rect = Rect::from_min_size(Pos2::ZERO, Vec2::new(1280.0, 800.0));
        app.last_viewport_rect = rect;
        app.cam.frame_scene(&app.doc, &[box_id]);
        app.cam.dist = 14.0;
        app.last_vp = app.cam.view_proj(rect.width() / rect.height());

        // 1. Edge Mode (2): Full Window Marquee selects all 12 sharp edges -> batch Fillet succeeds!
        app.select_mode = SelectMode::Edge;
        app.apply_3d_marquee_selection(rect, Pos2::new(20.0, 20.0), Pos2::new(1260.0, 780.0), false);
        let pe = app.picked_edges.clone().expect("Window marquee must select edges in Edge mode");
        assert_eq!(pe.body_id, box_id);
        assert_eq!(pe.edge_indices.len(), 12, "Full window marquee over box must pick all 12 sharp edges");

        // Tight Crossing (R->L) marquee over one specific edge midpoint selects >= 1 edge
        let edge0 = app.doc.bodies[0].cache.edges_meta[0].clone();
        let (mid_sp, _) = project_to_screen((edge0.start + edge0.end) * 0.5, &app.last_vp, rect).unwrap();
        app.apply_3d_marquee_selection(
            rect,
            Pos2::new(mid_sp.x + 12.0, mid_sp.y - 12.0),
            Pos2::new(mid_sp.x - 12.0, mid_sp.y + 12.0),
            false,
        );
        let pe_cross = app.picked_edges.clone().expect("Crossing marquee over edge midpoint must match");
        assert!(pe_cross.edge_indices.contains(&edge0.edge_index));

        // Shift additive marquee merges additional edge(s)
        let edge1 = app.doc.bodies[0].cache.edges_meta[1].clone();
        let (mid1, _) = project_to_screen((edge1.start + edge1.end) * 0.5, &app.last_vp, rect).unwrap();
        app.apply_3d_marquee_selection(
            rect,
            Pos2::new(mid1.x + 12.0, mid1.y - 12.0),
            Pos2::new(mid1.x - 12.0, mid1.y + 12.0),
            true,
        );
        let pe_merged = app.picked_edges.clone().unwrap();
        assert!(pe_merged.edge_indices.contains(&edge0.edge_index));
        assert!(pe_merged.edge_indices.contains(&edge1.edge_index));

        // Batch fillet the marquee-selected edges via ModalKind::Bevel
        app.start_modal_bevel();
        if let Some(m) = &mut app.modal
            && let ModalKind::Bevel { value, .. } = &mut m.kind
        {
            *value = 0.20;
        }
        app.confirm_modal();
        assert!(!app.toast_err, "Batch fillet of marquee-selected edges failed: {}", app.toast);

        // 2. Face Mode (3): Window marquee selects multiple faces into PickedFace + multi-face Shell!
        assert!(app.exec_cmd(r#"{"op":"preset","preset":"empty"}"#, false));
        assert!(app.exec_cmd(r#"{"op":"create_box","w":4.0,"d":4.0,"h":3.0,"x":0,"y":0,"z":0}"#, true));
        let box2_id = app.doc.bodies.last().unwrap().id;
        app.cam.frame_scene(&app.doc, &[box2_id]);
        app.cam.dist = 14.0;
        app.last_vp = app.cam.view_proj(rect.width() / rect.height());
        app.select_mode = SelectMode::Face;
        app.apply_3d_marquee_selection(rect, Pos2::new(20.0, 20.0), Pos2::new(1260.0, 780.0), false);
        let pf = app.picked_face.clone().expect("Window marquee must select faces in Face mode");
        assert_eq!(pf.body_id, box2_id);
        assert_eq!(pf.len(), 6, "Full window marquee over box must capture all 6 planar faces");

        // Keep 2 faces (top + side) and run multi-face Shell via ModalKind::Shell!
        app.picked_face = PickedFace::from_indices(box2_id, vec![1, 2]);
        app.start_modal_shell();
        assert!(matches!(
            app.modal.as_ref().map(|m| &m.kind),
            Some(ModalKind::Shell { face_indices, .. }) if face_indices.len() == 2
        ));
        app.confirm_modal();
        assert!(!app.toast_err, "Multi-face shell failed: {}", app.toast);

        // 3. CV Mode (1): Marquee selects multiple NURBS Curve CVs + moves all of them together!
        assert!(app.exec_cmd(r#"{"op":"preset","preset":"empty"}"#, false));
        assert!(app.exec_cmd(r#"{"op":"create_curve","kind":"spline","len":5.0,"amp":1.0}"#, true));
        let cv_body_id = app.doc.bodies.last().unwrap().id;
        let orig_cvs = app.doc.bodies.last().unwrap().cache.cv_points.clone();
        assert!(orig_cvs.len() >= 3);
        app.cam.frame_scene(&app.doc, &[cv_body_id]);
        app.last_vp = app.cam.view_proj(rect.width() / rect.height());
        app.select_mode = SelectMode::Cv;
        app.apply_3d_marquee_selection(rect, Pos2::new(20.0, 20.0), Pos2::new(1260.0, 780.0), false);
        let pcv = app.picked_cv.clone().expect("Window marquee must select CVs in CV mode");
        assert_eq!(pcv.body_id, cv_body_id);
        assert_eq!(pcv.len(), orig_cvs.len(), "Window marquee must select all curve CVs");

        app.start_modal_move();
        if let Some(m) = &mut app.modal
            && let ModalKind::MoveCv { vec, .. } = &mut m.kind
        {
            *vec = DVec3::new(0.0, 0.0, 0.75);
        }
        app.confirm_modal();
        assert!(!app.toast_err, "Multi-CV move failed: {}", app.toast);
        let moved_cvs = &app.doc.bodies.last().unwrap().cache.cv_points;
        for (a, b) in orig_cvs.iter().zip(moved_cvs.iter()) {
            assert!(
                ((b.z - a.z) - 0.75).abs() < 1e-4,
                "Every marquee-selected CV must translate by +0.75 Z (got Δz={:.4})",
                b.z - a.z
            );
        }
    }

    #[test]
    fn milestone16_parametric_hole_wizard_tnp_fx_and_project_roundtrip() {
        use crate::features::FeatureRecipe;
        use crate::project_io::{decode_project_bytes, encode_project_bytes};

        let mut app = StudioApp::new_headless();
        assert!(app.exec_cmd(r#"{"op":"preset","preset":"empty"}"#, false));
        assert!(app.exec_cmd(r#"{"op":"create_box","w":5.0,"d":5.0,"h":2.0,"x":0,"y":0,"z":0}"#, true));
        let box_id = app.doc.bodies.last().unwrap().id;

        let solid_vol = |app: &StudioApp, id: u64| -> (f64, bool) {
            let b = app.doc.bodies.iter().find(|x| x.id == id).unwrap();
            let BodyKind::SolidBRep { brep, solid } = &b.kind else {
                panic!("expected SolidBRep");
            };
            let rep = brep.validate_solid(*solid);
            let vol: f64 = b
                .cache
                .triangles
                .iter()
                .map(|&[i0, i1, i2]| {
                    let a = b.cache.positions[i0 as usize];
                    let b_pt = b.cache.positions[i1 as usize];
                    let c = b.cache.positions[i2 as usize];
                    a.dot(b_pt.cross(c)) / 6.0
                })
                .sum::<f64>()
                .abs();
            (vol, rep.is_closed_manifold)
        };

        let (v0, closed0) = solid_vol(&app, box_id);
        assert!(closed0 && (v0 - 50.0).abs() < 1e-3, "Initial box volume expected 50.0, got {v0}");

        // Helper: pick the outer top (+Z, max centroid.z) planar face deterministically
        let find_outer_top_face = |app: &StudioApp, id: u64| -> usize {
            app.doc
                .bodies
                .iter()
                .find(|x| x.id == id)
                .unwrap()
                .cache
                .faces_meta
                .iter()
                .filter(|f| f.normal.z > 0.9)
                .max_by(|a, b| a.centroid.z.total_cmp(&b.centroid.z))
                .unwrap()
                .face_index
        };

        // 1. Simple Blind Hole at center (u=0, v=0)
        let top_fi = find_outer_top_face(&app, box_id);
        assert!(app.exec_cmd(
            &format!(r#"{{"op":"hole_wizard","id":{box_id},"face_index":{top_fi},"hole_type":"simple","diameter":0.8,"depth":1.2,"through_all":false,"offset_u":0.0,"offset_v":0.0}}"#),
            false,
        ));
        let (v1, closed1) = solid_vol(&app, box_id);
        assert!(closed1, "Simple blind hole must leave a watertight closed manifold");
        assert!(v1 < v0 - 0.4, "Simple blind hole must remove volume (v0={v0:.3}, v1={v1:.3})");

        // 2. Counterbore Blind Hole at u=+1.4
        let top_fi2 = find_outer_top_face(&app, box_id);
        assert!(app.exec_cmd(
            &format!(r#"{{"op":"hole_wizard","id":{box_id},"face_index":{top_fi2},"hole_type":"counterbore","diameter":0.6,"depth":1.5,"through_all":false,"cbore_diameter":1.15,"cbore_depth":0.4,"offset_u":1.4,"offset_v":0.0}}"#),
            false,
        ));
        let (v2, closed2) = solid_vol(&app, box_id);
        assert!(closed2, "Counterbore hole must leave a watertight closed manifold");
        assert!(v2 < v1 - 0.3, "Counterbore hole must remove volume (v1={v1:.3}, v2={v2:.3})");

        // 3. Countersink Through-All Hole at u=-1.4
        let top_fi3 = find_outer_top_face(&app, box_id);
        assert!(app.exec_cmd(
            &format!(r#"{{"op":"hole_wizard","id":{box_id},"face_index":{top_fi3},"hole_type":"countersink","diameter":0.6,"depth":1.0,"through_all":true,"csink_diameter":1.2,"csink_angle_deg":90.0,"offset_u":-1.4,"offset_v":0.0}}"#),
            false,
        ));
        let (v3, closed3) = solid_vol(&app, box_id);
        assert!(closed3, "Through-all countersink hole must leave a watertight closed manifold");
        assert!(v3 < v2 - 0.4, "Through-all countersink hole must remove volume (v2={v2:.3}, v3={v3:.3})");

        // 4. Parametric fx Formula binding + Upstream Box Resize TNP Survival!
        app.eng.formulas.rows.push(crate::workbenches::FormulaRow {
            name: "hole_d".into(),
            expr: "0.95".into(),
        });
        app.eng.formulas.recompute();
        // Resize upstream box height 2.0 -> 2.8 and bind `diameter = hole_d` on first HoleWizard feature
        for feat in &mut app.doc.features {
            if let FeatureRecipe::CreateBox { h, .. } = &mut feat.recipe {
                *h = 2.8;
            }
            if matches!(feat.recipe, FeatureRecipe::HoleWizard { ref hole_type, .. } if hole_type == "simple") {
                assert!(!feat.face_refs.is_empty(), "HoleWizard must capture PersistentFaceRef TNP");
                feat.bindings.insert("diameter".into(), "hole_d".into());
            }
        }
        let (ok_cnt, err_cnt) = app.rebuild_parametric_features();
        assert_eq!(err_cnt, 0, "All 3 HoleWizard features must survive upstream resize via TNP (ok={ok_cnt}, err={err_cnt})");
        let (v_rebuilt, closed_rebuilt) = solid_vol(&app, box_id);
        assert!(closed_rebuilt && v_rebuilt > v3, "Resized 2.8-tall block with 3 holes must rebuild watertight");

        // 5. `.aetherproj` Binary Round-Trip preserves FeatureRecipe::HoleWizard losslessly!
        let bytes = encode_project_bytes(&app.doc, &app.cam, &app.named_views, &app.eng.formulas.rows)
            .expect("encode .aetherproj with HoleWizard features");
        let loaded = decode_project_bytes(&bytes).expect("decode .aetherproj with HoleWizard features");
        let hole_feats: Vec<&FeatureRecipe> = loaded
            .features
            .iter()
            .map(|f| &f.recipe)
            .filter(|r| matches!(r, FeatureRecipe::HoleWizard { .. }))
            .collect();
        assert_eq!(hole_feats.len(), 3, "All 3 HoleWizard features must round-trip in .aetherproj");
        assert!(matches!(
            hole_feats[0],
            FeatureRecipe::HoleWizard { diameter, .. } if (diameter - 0.95).abs() < 1e-6
        ));
    }

    #[test]
    fn milestone16_interactive_3d_feature_handles_draft_modal_and_ui_render() {
        let mut app = StudioApp::new_headless();
        let rect = Rect::from_min_size(Pos2::ZERO, Vec2::new(1360.0, 860.0));
        app.last_viewport_rect = rect;
        app.last_vp = app.cam.view_proj(rect.width() / rect.height());

        // 1. Hole Wizard exposes interactive 3D Depth & Diameter handles + live 3D wireframe preview!
        app.open_tool(CreateTool::HoleWizard);
        let h_handles = app.active_gizmo_handles();
        assert_eq!(h_handles.len(), 2, "Hole Wizard must expose Depth + Bore Ø 3D handles");
        assert!(h_handles.iter().any(|h| matches!(h.kind, GizmoKind::HoleDepth)));
        assert!(h_handles.iter().any(|h| matches!(h.kind, GizmoKind::HoleDiameter)));
        let f_hole = app.build_viewport_frame(rect);
        assert!(!f_hole.dyn_lines.is_empty(), "Hole Wizard must emit live 3D wireframe preview lines");
        app.params.hole_type = "counterbore".into();
        app.apply_quick_create_tool();
        assert!(!app.toast_err, "Hole Wizard quick commit failed: {}", app.toast);
        assert!(app.create_tool.is_none());

        // 2. Selected 3D Curve exposes direct interactive ExtrudeCurve drag handle!
        assert!(app.exec_cmd(r#"{"op":"create_curve","kind":"circle","r":1.2}"#, false));
        let curve_id = app.doc.bodies.last().unwrap().id;
        app.select_mode = SelectMode::Body;
        app.select_body(curve_id, false);
        let c_handles = app.active_gizmo_handles();
        let ext_h = c_handles
            .iter()
            .find(|h| matches!(h.kind, GizmoKind::ExtrudeCurve))
            .expect("Selected 3D Curve must expose an interactive ExtrudeCurve 3D handle")
            .clone();
        app.start_modal_from_gizmo_handle(&ext_h);
        assert!(matches!(
            app.modal.as_ref().map(|m| &m.kind),
            Some(ModalKind::ExtrudeCurve { body_id, .. }) if *body_id == curve_id
        ));
        let f_ext = app.build_viewport_frame(rect);
        assert!(!f_ext.dyn_lines.is_empty(), "Active ExtrudeCurve modal must emit live 3D cap preview");
        app.confirm_modal();
        assert!(!app.toast_err, "ExtrudeCurve modal confirm failed: {}", app.toast);

        // 3. Interactive Draft Modal (upgraded from hardcoded +5°) with live tilted face preview!
        assert!(app.exec_cmd(r#"{"op":"create_box","w":3.0,"d":3.0,"h":2.5,"x":5.0,"y":0,"z":0}"#, false));
        let dbox_id = app.doc.bodies.last().unwrap().id;
        let side_fi = app
            .doc
            .bodies
            .last()
            .unwrap()
            .cache
            .faces_meta
            .iter()
            .find(|f| f.normal.z.abs() < 0.2)
            .unwrap()
            .face_index;
        app.picked_face = Some(PickedFace::single(dbox_id, side_fi));
        app.run_action("draft_face");
        assert!(
            matches!(app.modal.as_ref().map(|m| &m.kind), Some(ModalKind::Draft { .. })),
            "draft_face action must launch interactive ModalKind::Draft"
        );
        let f_draft = app.build_viewport_frame(rect);
        assert!(!f_draft.dyn_lines.is_empty(), "Active Draft modal must emit live tilted face preview");

        // 4. Headless egui rendering across Dark Slate & Daylight Studio covering Draft Modal,
        // Hole Wizard Inspector + Gizmo HUD, and HoleWizard Edit Feature Inspector!
        let ctx = egui::Context::default();
        install_studio_fonts(&ctx);
        for preset in [ThemePreset::DarkSlate, ThemePreset::DaylightStudio] {
            app.set_theme_preset(preset);
            apply_studio_preset(&ctx, preset);

            // Pass A: Interactive Draft Modal + Live 3D Handle HUD + Command Assist
            let mut out_a = ctx.run_ui(
                egui::RawInput {
                    screen_rect: Some(rect),
                    ..Default::default()
                },
                |ui| {
                    let c = ui.ctx().clone();
                    let t = app.theme();
                    app.show_solidcraft_ribbon(&c);
                    app.show_command_assist_bar(&c);
                    app.show_inspector(&c);
                    app.show_viewport_nav_bar(&c);
                    paint_live_viewport_hud(&app, &c.layer_painter(egui::LayerId::background()), &app.last_vp, rect, &t);
                },
            );
            assert!(!out_a.shapes.is_empty());
            out_a.textures_delta.clear();
        }

        // Commit Draft modal and verify watertight drafted B-Rep!
        if let Some(m) = &mut app.modal
            && let ModalKind::Draft { angle_deg, .. } = &mut m.kind
        {
            *angle_deg = 6.0;
        }
        app.confirm_modal();
        assert!(!app.toast_err, "Interactive Draft modal commit failed: {}", app.toast);

        // Pass B: Open Hole Wizard + Edit Hole Feature Inspector headless render
        app.open_tool(CreateTool::HoleWizard);
        let mut out_b = ctx.run_ui(
            egui::RawInput {
                screen_rect: Some(rect),
                ..Default::default()
            },
            |ui| {
                let c = ui.ctx().clone();
                let t = app.theme();
                app.show_command_assist_bar(&c);
                app.show_inspector(&c);
                paint_live_viewport_hud(&app, &c.layer_painter(egui::LayerId::background()), &app.last_vp, rect, &t);
            },
        );
        assert!(!out_b.shapes.is_empty());
        out_b.textures_delta.clear();

        if let Some(hf_id) = app
            .doc
            .features
            .iter()
            .find(|f| matches!(f.recipe, crate::features::FeatureRecipe::HoleWizard { .. }))
            .map(|f| f.id)
        {
            app.open_feature_editor(hf_id);
            let mut out_c = ctx.run_ui(
                egui::RawInput {
                    screen_rect: Some(rect),
                    ..Default::default()
                },
                |ui| {
                    let c = ui.ctx().clone();
                    app.show_inspector(&c);
                },
            );
            assert!(!out_c.shapes.is_empty());
            out_c.textures_delta.clear();
        }
    }

    #[test]
    fn milestone17_multistep_brep_boolean_shell_fillet_draft_and_variable_fillet() {
        use crate::features::FeatureRecipe;
        use crate::project_io::{decode_project_bytes, encode_project_bytes};

        let assert_watertight = |app: &StudioApp, id: u64, stage: &str| -> (f64, isize) {
            let b = app.doc.bodies.iter().find(|x| x.id == id).expect(stage);
            let BodyKind::SolidBRep { brep, solid } = &b.kind else {
                panic!("{stage}: expected SolidBRep");
            };
            let rep = brep.validate_solid(*solid);
            assert!(
                rep.is_closed_manifold && rep.unmatched_half_edges == 0,
                "{stage}: solid must be watertight closed manifold, got {rep:?}"
            );
            let vol = brep.solid_volume(*solid);
            assert!(vol > 0.1, "{stage}: expected positive volume, got {vol}");
            (vol, rep.euler_characteristic)
        };

        let rect = Rect::from_min_size(Pos2::ZERO, Vec2::new(1360.0, 860.0));
        let mut app = StudioApp::new_headless();
        app.last_viewport_rect = rect;

        // ===== Chain A: Analytic Cylinder (NO manual convert!) -> 360° Variable Fillet + Hole Wizard =====
        assert!(app.exec_cmd(r#"{"op":"preset","preset":"empty"}"#, false));
        assert!(app.exec_cmd(r#"{"op":"create_cylinder","r":1.8,"h":3.2,"x":0,"y":0,"z":0}"#, true));
        let cyl_id = app.doc.bodies.last().unwrap().id;
        app.last_vp = app.cam.view_proj(rect.width() / rect.height());
        {
            let cyl_b = app.doc.bodies.iter().find(|b| b.id == cyl_id).unwrap();
            assert_eq!(
                cyl_b.cache.edges_meta.len(),
                72,
                "Analytic Cylinder must immediately expose 36 top + 36 bottom pickable rim edges"
            );
            assert!(
                cyl_b.cache.faces_meta.len() >= 2,
                "Analytic Cylinder must immediately expose pickable top/bottom planar cap faces"
            );
        }
        // Select ONE top rim edge -> tangent chain grabs all 36 edges -> variable-radius fillet!
        let top_rim_chain = {
            let cyl_b = app.doc.bodies.iter().find(|b| b.id == cyl_id).unwrap();
            let seed = cyl_b
                .cache
                .edges_meta
                .iter()
                .find(|e| (e.start.z - 3.2).abs() < 1e-4 && (e.end.z - 3.2).abs() < 1e-4)
                .unwrap();
            assert_eq!(seed.tangent_chain.len(), 36);
            seed.tangent_chain.clone()
        };
        app.picked_edges = Some(PickedEdges {
            body_id: cyl_id,
            edge_indices: top_rim_chain,
        });
        app.start_modal_bevel();
        if let Some(m) = &mut app.modal
            && let ModalKind::Bevel { value, end_value, segments, .. } = &mut m.kind
        {
            *value = 0.14;
            *end_value = Some(0.38);
            *segments = 8;
        }
        // Live pre-commit variable-radius preview rails & circular ribs must emit!
        let f_var_prev = app.build_viewport_frame(rect);
        assert!(
            f_var_prev.dyn_lines.len() >= 2,
            "Active variable-radius bevel modal must emit edge highlights + live tapered preview ribs"
        );
        // Headless UI pass for Variable-Radius Modal (Dark Slate & Daylight Studio)
        let ctx = egui::Context::default();
        install_studio_fonts(&ctx);
        for preset in [ThemePreset::DarkSlate, ThemePreset::DaylightStudio] {
            app.set_theme_preset(preset);
            apply_studio_preset(&ctx, preset);
            let mut out = ctx.run_ui(
                egui::RawInput {
                    screen_rect: Some(rect),
                    ..Default::default()
                },
                |ui| {
                    let c = ui.ctx().clone();
                    let t = app.theme();
                    app.show_command_assist_bar(&c);
                    app.show_inspector(&c);
                    app.show_viewport_nav_bar(&c);
                    paint_live_viewport_hud(&app, &c.layer_painter(egui::LayerId::background()), &app.last_vp, rect, &t);
                },
            );
            assert!(!out.shapes.is_empty());
            out.textures_delta.clear();
        }
        app.confirm_modal();
        assert!(!app.toast_err, "Direct Cylinder 360° variable fillet failed: {}", app.toast);
        let (_, chi_cyl) = assert_watertight(&app, cyl_id, "Cylinder 360° variable fillet");
        assert_eq!(chi_cyl, 2);

        // Drill a Counterbore Hole right into the filleted Cylinder's top cap!
        let cyl_top_fi = app
            .doc
            .bodies
            .iter()
            .find(|b| b.id == cyl_id)
            .unwrap()
            .cache
            .faces_meta
            .iter()
            .filter(|f| f.normal.z > 0.9)
            .max_by(|a, b| a.centroid.z.total_cmp(&b.centroid.z))
            .unwrap()
            .face_index;
        assert!(app.exec_cmd(
            &format!(r#"{{"op":"hole_wizard","id":{cyl_id},"face_index":{cyl_top_fi},"hole_type":"counterbore","diameter":0.7,"depth":1.8,"through_all":false,"cbore_diameter":1.3,"cbore_depth":0.45}}"#),
            false,
        ));
        assert_watertight(&app, cyl_id, "Cylinder 360° variable fillet -> Counterbore Hole");

        // ===== Chain B: Multi-Step Boolean -> Shell -> Draft -> Variable-Radius Fillet + fx + .aetherproj =====
        assert!(app.exec_cmd(r#"{"op":"preset","preset":"empty"}"#, false));
        assert!(app.exec_cmd(r#"{"op":"create_box","w":5.0,"d":4.0,"h":2.4,"x":0,"y":0,"z":0}"#, false));
        let base_id = app.doc.bodies.last().unwrap().id;
        assert!(app.exec_cmd(r#"{"op":"create_box","w":2.2,"d":2.2,"h":1.0,"x":0,"y":0,"z":2.2}"#, false));
        let boss_id = app.doc.bodies.last().unwrap().id;
        assert!(app.exec_cmd(
            &format!(r#"{{"op":"boolean","target_id":{base_id},"tool_id":{boss_id},"bool_op":"union","keep_tool":false}}"#),
            false,
        ));
        assert_watertight(&app, base_id, "Chain B step 1: Boolean Union");

        // Shell removing bottom -Z face to create an open housing!
        let bot_fi = app
            .doc
            .bodies
            .iter()
            .find(|b| b.id == base_id)
            .unwrap()
            .cache
            .faces_meta
            .iter()
            .min_by(|a, b| a.normal.z.total_cmp(&b.normal.z))
            .unwrap()
            .face_index;
        assert!(app.exec_cmd(
            &format!(r#"{{"op":"shell","id":{base_id},"face_index":{bot_fi},"thickness":0.28}}"#),
            false,
        ));
        assert_watertight(&app, base_id, "Chain B step 2: Boolean -> Shell");

        // Draft an outer +X side face by +4° (pull Z)
        let outer_side_fi = app
            .doc
            .bodies
            .iter()
            .find(|b| b.id == base_id)
            .unwrap()
            .cache
            .faces_meta
            .iter()
            .filter(|f| f.normal.x > 0.9)
            .max_by(|a, b| a.centroid.x.total_cmp(&b.centroid.x))
            .unwrap()
            .face_index;
        assert!(app.exec_cmd(
            &format!(r#"{{"op":"draft_face","id":{base_id},"face_index":{outer_side_fi},"angle_deg":4.0,"axis":"z"}}"#),
            false,
        ));
        assert_watertight(&app, base_id, "Chain B step 3: Boolean -> Shell -> Draft");

        // Variable-Radius Fillet along an outer horizontal top edge of the base housing!
        let outer_edge_idx = app
            .doc
            .bodies
            .iter()
            .find(|b| b.id == base_id)
            .unwrap()
            .cache
            .edges_meta
            .iter()
            .find(|e| {
                e.is_convex
                    && e.length > 3.5
                    && (e.start.z - 2.4).abs() < 0.05
                    && (e.end.z - 2.4).abs() < 0.05
            })
            .expect("outer top edge on drafted housing")
            .edge_index;
        assert!(app.exec_cmd(
            &format!(r#"{{"op":"fillet_edges","id":{base_id},"edges":[{outer_edge_idx}],"radius":0.12,"radius_end":0.30,"segments":8}}"#),
            false,
        ));
        assert_watertight(&app, base_id, "Chain B step 4: Boolean -> Shell -> Draft -> Variable Fillet");

        // Bind fx formula `var_r_end = 0.34` to `radius_end` -> rebuild full parametric Feature Tree!
        app.eng.formulas.rows.push(crate::workbenches::FormulaRow {
            name: "var_r_end".into(),
            expr: "0.34".into(),
        });
        app.eng.formulas.recompute();
        let var_feat_id = {
            let f = app
                .doc
                .features
                .iter_mut()
                .find(|f| matches!(f.recipe, FeatureRecipe::FilletEdges { radius_end: Some(_), .. }))
                .expect("Variable FilletEdges feature recorded");
            f.bindings.insert("radius_end".into(), "var_r_end".into());
            f.id
        };
        let (ok_cnt, err_cnt) = app.rebuild_parametric_features();
        let errs: Vec<String> = app
            .doc
            .features
            .iter()
            .filter_map(|f| f.status.error_msg().map(|m| format!("{}: {m}", f.name)))
            .collect();
        assert_eq!(err_cnt, 0, "Multi-step Boolean->Shell->Draft->VarFillet rebuild failed (ok={ok_cnt}, err={err_cnt}): {errs:?}");
        assert_watertight(&app, base_id, "Chain B step 5: fx Parametric Rebuild");

        // Render Variable Fillet Edit Feature Inspector headlessly
        app.open_feature_editor(var_feat_id);
        let mut out_edit = ctx.run_ui(
            egui::RawInput {
                screen_rect: Some(rect),
                ..Default::default()
            },
            |ui| {
                let c = ui.ctx().clone();
                app.show_inspector(&c);
            },
        );
        assert!(!out_edit.shapes.is_empty());
        out_edit.textures_delta.clear();

        // `.aetherproj` round-trip preserves `FeatureRecipe::FilletEdges { radius_end: Some(0.34) }`!
        let proj_bytes = encode_project_bytes(&app.doc, &app.cam, &app.named_views, &app.eng.formulas.rows)
            .expect("encode .aetherproj with Variable Fillet");
        let loaded = decode_project_bytes(&proj_bytes).expect("decode .aetherproj with Variable Fillet");
        assert!(
            loaded.features.iter().any(|f| matches!(
                f.recipe,
                FeatureRecipe::FilletEdges { radius_end: Some(r1), .. } if (r1 - 0.34).abs() < 1e-6
            )),
            "Variable-radius fillet must round-trip losslessly via FT_FILLET_VAR"
        );

        // ===== Chain C: Box -> Hole Wizard (Through-All) -> Fillet Circular Hole Rim -> Chamfer Outer Edge =====
        assert!(app.exec_cmd(r#"{"op":"preset","preset":"empty"}"#, false));
        assert!(app.exec_cmd(r#"{"op":"create_box","w":4.0,"d":4.0,"h":2.0,"x":0,"y":0,"z":0}"#, false));
        let plate_id = app.doc.bodies.last().unwrap().id;
        let plate_top = app
            .doc
            .bodies
            .last()
            .unwrap()
            .cache
            .faces_meta
            .iter()
            .max_by(|a, b| a.normal.z.total_cmp(&b.normal.z))
            .unwrap()
            .face_index;
        assert!(app.exec_cmd(
            &format!(r#"{{"op":"hole_wizard","id":{plate_id},"face_index":{plate_top},"hole_type":"simple","diameter":0.90,"depth":2.0,"through_all":true}}"#),
            false,
        ));
        let hole_rim_chain = {
            let pb = app.doc.bodies.iter().find(|b| b.id == plate_id).unwrap();
            let seed = pb
                .cache
                .edges_meta
                .iter()
                .find(|e| (e.start.z - 2.0).abs() < 1e-4 && (e.end.z - 2.0).abs() < 1e-4 && e.start.x.hypot(e.start.y) < 0.6)
                .expect("through-hole circular top rim")
                .edge_index;
            pb.cache.edges_meta[seed].tangent_chain.clone()
        };
        assert_eq!(hole_rim_chain.len(), 24);
        assert!(app.exec_cmd(
            &format!(r#"{{"op":"fillet_edges","id":{plate_id},"edges":{},"radius":0.14,"segments":8}}"#, StudioApp::usize_json(&hole_rim_chain)),
            false,
        ));
        let outer_top_edge = app
            .doc
            .bodies
            .iter()
            .find(|b| b.id == plate_id)
            .unwrap()
            .cache
            .edges_meta
            .iter()
            .find(|e| e.length > 3.5 && (e.start.z - 2.0).abs() < 1e-4 && (e.end.z - 2.0).abs() < 1e-4)
            .expect("plate outer top edge")
            .edge_index;
        assert!(app.exec_cmd(
            &format!(r#"{{"op":"chamfer_edges","id":{plate_id},"edges":[{outer_top_edge}],"distance":0.25}}"#),
            false,
        ));
        let (_, chi_plate) = assert_watertight(&app, plate_id, "Chain C: Box -> Thru Hole -> Hole Rim Fillet -> Outer Chamfer");
        assert_eq!(chi_plate, 0, "Through-hole plate with filleted rim & chamfered edge must keep genus 1 (χ = 0)");
    }

    #[test]
    fn milestone_18_pbr_materials_draggable_section_caps_and_real_world_step() {
        use crate::document::PbrMaterialPreset;
        use crate::project_io::encode_project_v4_bytes;
        use crate::workbenches::compute_live_section_data;

        let mut app = StudioApp::new_headless();
        assert!(app.exec_cmd(r#"{"op":"preset","preset":"empty"}"#, false));
        assert!(app.exec_cmd(r#"{"op":"create_box","w":4.0,"d":4.0,"h":4.0,"x":0,"y":0,"z":0}"#, false));
        let box_id = app.doc.bodies.last().unwrap().id;
        assert!(app.exec_cmd(r#"{"op":"create_box","w":2.0,"d":2.0,"h":2.0,"x":6,"y":0,"z":0}"#, false));
        let glass_id = app.doc.bodies.last().unwrap().id;

        // 1. Per-Body PBR Material Library + Command Palette + Viewport Draw Params + .aetherproj v4 Round-Trip
        assert!(app.exec_cmd(
            &format!(r#"{{"op":"set_material","id":{box_id},"material":"polished_brass"}}"#),
            false,
        ));
        app.select_body(glass_id, false);
        app.run_action("mat_clear_glass");
        assert_eq!(
            app.doc.bodies.iter().find(|b| b.id == box_id).unwrap().material,
            PbrMaterialPreset::PolishedBrass
        );
        assert_eq!(
            app.doc.bodies.iter().find(|b| b.id == glass_id).unwrap().material,
            PbrMaterialPreset::ClearGlass
        );

        let test_rect = Rect::from_min_size(Pos2::ZERO, Vec2::new(1280.0, 720.0));
        let frame_pbr = app.build_viewport_frame(test_rect);
        let cmd_brass = frame_pbr.bodies.iter().find(|b| b.id == box_id).unwrap();
        let cmd_glass = frame_pbr.bodies.iter().find(|b| b.id == glass_id).unwrap();
        assert!(cmd_brass.pbr_params[0] > 0.90, "Polished Brass must have metallic > 0.90");
        assert!(cmd_glass.alpha < 0.50, "Optical Glass must route to translucent alpha blend pass");

        let proj_bytes = encode_project_v4_bytes(
            &app.doc,
            &app.cam,
            &app.named_views,
            &app.eng.formulas.rows,
            Some(&app.eng),
        )
        .expect("encode v4 project with PBR materials");
        let mut reloaded = StudioApp::new_headless();
        reloaded
            .load_project_bytes("pbr_test", &proj_bytes)
            .expect("reload v4 project with PBR materials");
        assert_eq!(
            reloaded.doc.bodies.iter().find(|b| b.id == box_id).unwrap().material,
            PbrMaterialPreset::PolishedBrass
        );
        assert_eq!(
            reloaded.doc.bodies.iter().find(|b| b.id == glass_id).unwrap().material,
            PbrMaterialPreset::ClearGlass
        );

        // 2. Solid Cross-Section Caps (with True Hollow Shell Cavity Cutout!) + Draggable Section Plane Handle
        assert!(app.exec_cmd(r#"{"op":"preset","preset":"empty"}"#, false));
        assert!(app.exec_cmd(r#"{"op":"create_box","w":4.0,"d":4.0,"h":4.0,"x":0,"y":0,"z":0}"#, false));
        let shell_id = app.doc.bodies.last().unwrap().id;
        let top_face = app
            .doc
            .bodies
            .last()
            .unwrap()
            .cache
            .faces_meta
            .iter()
            .max_by(|a, b| a.normal.z.total_cmp(&b.normal.z))
            .unwrap()
            .face_index;
        // Shell 4x4x4 box with wall thickness 0.5 -> hollow square ring of outer 4x4 (16.0) minus inner 3x3 (9.0) = 7.0!
        assert!(app.exec_cmd(
            &format!(r#"{{"op":"shell","id":{shell_id},"face_index":{top_face},"thickness":0.5}}"#),
            false,
        ));

        let sec = compute_live_section_data(&app.doc, 3, 2.0, 1.0);
        assert!(!sec.contour_segs.is_empty(), "Section must produce contour segments");
        assert!(!sec.cap_tris.is_empty(), "Section must triangulate solid cross-section caps");
        assert!(!sec.hatch_segs.is_empty(), "Section must emit 45° ANSI hatch segments");
        let cap_tri_area: f64 = sec
            .cap_tris
            .iter()
            .map(|t| 0.5 * (t.positions[1] - t.positions[0]).cross(t.positions[2] - t.positions[0]).length())
            .sum();
        assert!(
            (cap_tri_area - 7.0).abs() < 0.25,
            "Shelled hollow cross-section cap area must equal ring area 4² - 3² = 7.0 (hole preserved!), got {cap_tri_area:.3}"
        );

        app.section_axis = 3;
        app.section_pos = 2.0;
        app.section_sign = 1.0;
        let sec_handles = app.active_gizmo_handles();
        let sec_h = sec_handles
            .iter()
            .find(|h| matches!(h.kind, GizmoKind::SectionPlane { axis: 3, .. }))
            .expect("Active section cutaway must expose draggable GizmoKind::SectionPlane handle")
            .clone();
        // Single-clicking the Section Plane handle flips cutaway direction cleanly
        app.start_modal_from_gizmo_handle(&sec_h);
        assert_eq!(app.section_sign, -1.0);
        let frame_sec = app.build_viewport_frame(test_rect);
        assert!(!frame_sec.dyn_color_tris.is_empty(), "ViewportFrame must contain solid cross-section cap triangles");

        // 3. Real-World STEP AP242 Import in StudioDoc (Inch 2-Cap Curved Cylinder + Multi-Instance Assembly)
        let inch_cyl_step = r#"ISO-10303-21;
HEADER;
FILE_DESCRIPTION(('Inch curved cylinder'),'2;1');
FILE_NAME('bushing.step','2026-12-20',(''),(''),'','','');
FILE_SCHEMA(('AP242_MANAGED_MODEL_BASED_3D_ENGINEERING_MIM_LF'));
ENDSEC;
DATA;
#1 = ( LENGTH_UNIT() NAMED_UNIT(*) SI_UNIT(.MILLI.,.METRE.) );
#2 = LENGTH_MEASURE_WITH_UNIT(LENGTH_MEASURE(25.4),#1);
#3 = ( CONVERSION_BASED_UNIT('INCH',#2) LENGTH_UNIT() NAMED_UNIT(*) );
#10 = CARTESIAN_POINT('',(0.,0.,0.));
#11 = CARTESIAN_POINT('',(0.,0.,2.0));
#12 = CARTESIAN_POINT('',(.5,0.,0.));
#13 = CARTESIAN_POINT('',(.5,0.,2.0));
#14 = DIRECTION('',(0.,0.,1.));
#15 = DIRECTION('',(1.,0.,0.));
#16 = AXIS2_PLACEMENT_3D('',#10,#14,#15);
#17 = AXIS2_PLACEMENT_3D('',#11,#14,#15);
#18 = CYLINDRICAL_SURFACE('',#16,.5);
#19 = PLANE('',#16);
#20 = PLANE('',#17);
#21 = CIRCLE('',#16,.5);
#22 = CIRCLE('',#17,.5);
#23 = VERTEX_POINT('',#12);
#24 = VERTEX_POINT('',#13);
#25 = EDGE_CURVE('',#23,#23,#21,.T.);
#26 = EDGE_CURVE('',#24,#24,#22,.T.);
#27 = ORIENTED_EDGE('',*,*,#25,.T.);
#28 = ORIENTED_EDGE('',*,*,#26,.T.);
#29 = ORIENTED_EDGE('',*,*,#25,.F.);
#30 = EDGE_LOOP('',(#27));
#31 = EDGE_LOOP('',(#28));
#32 = EDGE_LOOP('',(#29));
#33 = FACE_BOUND('',#30,.T.);
#34 = FACE_BOUND('',#31,.T.);
#35 = ADVANCED_FACE('',(#33,#34),#18,.T.);
#36 = FACE_OUTER_BOUND('',#32,.T.);
#37 = ADVANCED_FACE('',(#36),#19,.F.);
#38 = FACE_OUTER_BOUND('',#31,.T.);
#39 = ADVANCED_FACE('',(#38),#20,.T.);
#40 = CLOSED_SHELL('',(#35,#37,#39));
#41 = MANIFOLD_SOLID_BREP('Bushing',#40);
ENDSEC;
END-ISO-10303-21;"#;

        let msg = app
            .doc
            .import_step("bushing.step", inch_cyl_step)
            .expect("StudioDoc imports inch curved STEP cleanly");
        assert!(msg.contains("in→mm"), "Status message must note unit conversion: {msg}");
        let imported = app.doc.bodies.last().unwrap();
        assert!(
            matches!(imported.kind, BodyKind::CurvedTrimmed { .. }),
            "Curved STEP solid must import as exact BodyKind::CurvedTrimmed"
        );
        let dims = imported.cache.aabb_max - imported.cache.aabb_min;
        assert!(
            (dims.x - 25.4).abs() < 0.5 && (dims.z - 50.8).abs() < 0.5,
            "Inch cylinder must import at 25.4 x 25.4 x 50.8 mm, got {dims:?}"
        );
    }
}
