use std::collections::HashSet;
use std::panic::{AssertUnwindSafe, catch_unwind};
use std::sync::Arc;
use std::time::{Duration, Instant};

use eframe::egui::{self, Pos2, Rect, Sense, Vec2};
use kernel_geom::ParametricCurve;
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
use crate::theme::{
    StudioTheme, ThemeMode, ThemePreset, apply_studio_preset, install_studio_fonts,
};
use crate::viewport::{
    BodyDrawCmd, BodyUpload, DynamicLineBatch, DynamicPointBatch, PREVIEW_ID, ViewportFrame,
    build_doc_uploads, init_viewport_renderer, viewport_paint_callback,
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
    Curve,
    Nurbs,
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
    Revolve,
    ClassA,
    Mirror,
    Array,
    Thicken,
    SurfaceFillet,
    FreeformBlend,
    TubeOffset,
    CornerBlend,
    FillSurface,
    TrimCurve,
    ExtendCurve,
    RoundCurves,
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
                | Self::Loft
                | Self::Sweep
                | Self::Square
                | Self::Xnurbs
                | Self::Mirror
                | Self::Array
                | Self::Thicken
                | Self::Revolve
                | Self::ExtendCurve
                | Self::RoundCurves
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

#[derive(Debug, Clone)]
pub enum ModalKind {
    Move {
        ids: Vec<u64>,
        pivot: DVec3,
        axis: ModalAxis,
        vec: DVec3,
        value: f64,
    },
    MoveCv {
        body_id: u64,
        cv_index: usize,
        extra_indices: Vec<usize>,
        pivot: DVec3,
        axis: ModalAxis,
        vec: DVec3,
        value: f64,
    },
    Rotate {
        ids: Vec<u64>,
        pivot: DVec3,
        axis: ModalAxis,
        deg: f64,
    },
    Scale {
        ids: Vec<u64>,
        pivot: DVec3,
        axis: ModalAxis,
        factor: f64,
    },
    ExtrudeCurve {
        body_id: u64,
        depth: f64,
        draft_deg: f64,
        both: bool,
        ends: bool,
    },
    Pipe {
        body_id: u64,
        radius: f64,
        ends: bool,
    },
    OffsetCurve {
        body_id: u64,
        distance: f64,
    },
}

#[derive(Debug, Clone)]
pub struct ModalOp {
    pub kind: ModalKind,
    pub start_pos: Pos2,
    pub focus_num: bool,
    /// The step of the history that is being changed.
    pub feature: Option<u64>,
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
    pub curve_sides: usize,
    pub curve_measure: String,
    pub curve_r2: f64,
    pub curve_widen: f64,
    pub curve_left: bool,
    pub rect_corner: f64,
    pub curve_closed: bool,
    /// Whether a spline runs "through" its points or has them as "control" points.
    pub curve_by: String,
    pub curve_degree: usize,
    pub xnurbs_sides: usize,
    pub xnurbs_cont: String,
    pub xnurbs_bubble: f64,
    pub xnurbs_tension: f64,
    pub ca_crown_a: f64,
    pub ca_crown_b: f64,
    pub ca_cont: String,
    pub mirror_plane: String,
    pub array_radial: bool,
    pub array_count: usize,
    pub array_step: f64,
    pub thicken_val: f64,
    pub curve_array_count: usize,
    pub ms_bubble: f64,
    pub ms_fullness: f64,
    pub rect_w: f64,
    pub rect_h: f64,
    pub curve_sweep: f64,
    pub curve_pitch: f64,
    pub loft_solid: bool,
    pub ca_fair: bool,
    pub mirror_keep: bool,
    pub array_axis: String,
    pub array_deg: f64,
    pub array_dy: f64,
    pub array_dz: f64,
    pub rev_axis: String,
    pub rev_deg: f64,
    pub rev_at: [f64; 3],
    pub rev_ends: bool,
    pub ext_len: f64,
    pub ext_shape: String,
    pub ext_end: String,
    pub round_r: f64,
    pub round_section: String,
    pub round_join: bool,
    /// The curve under the cursor and where on it, from 0 to 1. What lies there is cut off.
    pub trim_at: Option<(u64, f64)>,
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
            curve_sides: 6,
            curve_measure: "corners".into(),
            curve_r2: 1.1,
            curve_widen: 0.0,
            curve_left: false,
            rect_corner: 0.0,
            curve_closed: false,
            curve_by: "through".into(),
            curve_degree: 3,
            xnurbs_sides: 5,
            xnurbs_cont: "G2".into(),
            xnurbs_bubble: 0.60,
            xnurbs_tension: 0.55,
            ca_crown_a: 0.4,
            ca_crown_b: -0.8,
            ca_cont: "G3".into(),
            mirror_plane: "yz".into(),
            array_radial: true,
            array_count: 6,
            array_step: 3.8,
            thicken_val: 0.25,
            curve_array_count: 5,
            ms_bubble: 0.50,
            ms_fullness: 0.50,
            rect_w: 3.6,
            rect_h: 2.4,
            curve_sweep: 120.0,
            curve_pitch: 1.2,
            loft_solid: false,
            ca_fair: true,
            mirror_keep: true,
            array_axis: "z".into(),
            array_deg: 360.0,
            array_dy: 0.0,
            array_dz: 0.0,
            rev_axis: "z".into(),
            rev_deg: 360.0,
            rev_at: [0.0; 3],
            rev_ends: true,
            ext_len: 1.0,
            ext_shape: "natural".into(),
            ext_end: "end".into(),
            round_r: 0.3,
            round_section: "arc".into(),
            round_join: true,
            trim_at: None,
            surf: Default::default(),
        }
    }
}

/// Complete native `wgpu` + `egui` Aether Studio CAD application.
#[derive(Debug)]
pub struct StudioApp {
    pub doc: StudioDoc,
    pub doc_rev: u64,
    section_meshes: crate::workbenches::SectionMeshes,
    pub live_preview: crate::live_preview::LivePreview,
    pub live: crate::live_command::LiveCommand,
    /// The step of the history that the surface tool in `create_tool` is changing.
    pub tool_feature: Option<u64>,
    pub held_pie: Option<crate::pies::HeldPie>,
    /// Middle, first, last, world origin or placed by hand.
    pub pivot_mode: usize,
    pub pivot_custom: Option<DVec3>,
    pub pivot_picking: bool,
    /// `Ctrl` switches snapping over while it is held.
    pub snap_switched: bool,
    pub cached_uploads: Option<Arc<Vec<BodyUpload>>>,
    pub cam: Camera,
    pub last_vp: Mat4,
    pub last_viewport_rect: Rect,
    pub last_pointer: Pos2,
    pub start_time: Instant,
    pub live_section_area: f64,

    // Selection & Modes
    pub select_mode: SelectMode,
    pub selected_ids: Vec<u64>,
    pub picked_cv: Option<PickedCv>,
    /// Whether the running move follows the pressed mouse button.
    pub dragging_cv: bool,
    pub picked_face: Option<PickedFace>,
    pub picked_edges: Option<PickedEdges>,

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
    pub drawn: crate::draw::Drawn,
    /// Where the new body was before it followed the cursor.
    pub place_from: DVec3,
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
        let uploads = build_doc_uploads(&doc, &[]);
        let msg = doc.last_message.clone();
        Self {
            doc,
            doc_rev: 1,
            section_meshes: Default::default(),
            cached_uploads: Some(uploads),
            cam,
            last_vp: MAT4_IDENTITY,
            last_viewport_rect: Rect::from_min_size(Pos2::ZERO, Vec2::new(1280.0, 800.0)),
            last_pointer: Pos2::new(640.0, 400.0),
            start_time: Instant::now(),
            live_section_area: 0.0,
            select_mode: SelectMode::Body,
            selected_ids: Vec::new(),
            picked_cv: None,
            dragging_cv: false,
            picked_face: None,
            picked_edges: None,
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
            active_tab_title: "Starter Scene".into(),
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
            drawn: Default::default(),
            place_from: DVec3::ZERO,
            fail_flash: None,
            toast: msg,
            toast_err: false,
            toast_until: Some(Instant::now() + Duration::from_secs(4)),
            palette_open: false,
            palette_query: String::new(),
            palette_sel: 0,
            pie_open: false,
            pie_center: Pos2::new(640.0, 400.0),
            eng: EngineeringState::default(),
            live_preview: Default::default(),
            live: Default::default(),
            tool_feature: None,
            held_pie: None,
            pivot_mode: 0,
            pivot_custom: None,
            pivot_picking: false,
            snap_switched: false,
        }
    }

    /// Refreshes GPU uploads and reconciles selection after a direct `StudioDoc` mutation.
    pub fn sync_doc_changed(&mut self) {
        self.doc_rev = self.doc_rev.wrapping_add(1).max(1);
        self.cached_uploads = Some(build_doc_uploads(
            &self.doc,
            self.cached_uploads.as_deref().map_or(&[], |u| u),
        ));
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
    /// formula overrides & feature suppression matrix, rebuilding, and refreshing the 3D scene.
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
                Ok(()) => self.set_toast(
                    format!("Exported Design Table CSV to {}", path.display()),
                    false,
                ),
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
                        format!(
                            "Batch exported {n} {} file(s) to {}",
                            fmt.label(),
                            dir.display()
                        ),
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

    /// Switches the active workbench and syncs the contextual Ribbon tab.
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

    /// Selects a contextual Ribbon tab and synchronizes the active workbench.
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
        self.named_views
            .push(NamedCameraView::from_camera(&label, &self.cam));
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
        let cleaned = self.rename_buf.trim().replace(['"', '\\', '\n', '\r'], "");
        if !cleaned.is_empty() {
            self.exec_cmd(
                &format!(r#"{{"op":"rename","id":{bid},"name":"{cleaned}"}}"#),
                false,
            );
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
            .filter(|b| self.doc.pickable(b))
            .map(|b| b.id)
            .collect();
        if self.selected_ids.is_empty() {
            self.set_toast("No selectable bodies in scene", false);
        } else {
            self.set_toast(
                format!("Selected all {} body(s) (Ctrl+A)", self.selected_ids.len()),
                false,
            );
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
        let outcome = catch_unwind(AssertUnwindSafe(|| working.run(json, &self.eng.formulas)));
        match outcome {
            Ok(Ok(msg)) => {
                let old = std::mem::replace(&mut self.doc, working);
                // What is new belongs to the scene, so that is where to go.
                let new = |b: &crate::document::SceneBody| old.bodies.iter().all(|o| o.id != b.id);
                if crate::document::json_str(json, "op", "") != "duplicate"
                    && self.doc.bodies.iter().any(new)
                {
                    self.doc.editing = None;
                }
                self.doc_rev = self.doc_rev.wrapping_add(1).max(1);
                self.cached_uploads = Some(build_doc_uploads(
                    &self.doc,
                    self.cached_uploads.as_deref().map_or(&[], |u| u),
                ));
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
                self.set_toast("Kernel operation aborted safely (try other values)", true);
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

    pub(crate) fn reconcile_selection(&mut self) {
        self.reconcile_edit();
        let live: HashSet<u64> = self
            .doc
            .bodies
            .iter()
            .filter(|b| b.inside.is_none() || self.doc.shown(b))
            .map(|b| b.id)
            .collect();
        self.selected_ids.retain(|id| live.contains(id));
        if let Some(fid) = self.editing_feature_id
            && !self.doc.features.iter().any(|f| f.id == fid)
        {
            self.editing_feature_id = None;
        }
        if self
            .picked_face
            .as_ref()
            .is_some_and(|p| !live.contains(&p.body_id))
        {
            self.picked_face = None;
        }
        if self
            .picked_edges
            .as_ref()
            .is_some_and(|p| !live.contains(&p.body_id))
        {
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
            && let Some(b) = self
                .doc
                .bodies
                .iter()
                .find(|x| x.id == self.selected_ids[0])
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
            SelectMode::Cv => {
                "CV Mode (1): Click a control point of a curve or surface → press G to drag it"
            }
            SelectMode::Edge => {
                "Edge Mode (2): Click an edge → extract it as a curve, or use it for a blend"
            }
            SelectMode::Face => {
                "Face Mode (3): Click a face → put the construction plane on it (Space)"
            }
            SelectMode::Body => {
                "Body Mode (4): Move (G), Rotate (R), Scale (S), Mirror (Alt+X), Fillet (B), Loft (L), Pipe (P)"
            }
            SelectMode::All => "Smart All Mode (5): Picks edges, curves, faces and objects",
        };
        self.set_toast(msg, false);
    }

    pub fn convert_selection(&mut self, target: SelectMode) {
        if target == SelectMode::Edge {
            if let Some(pf) = &self.picked_face
                && let Some(b) = self.doc.bodies.iter().find(|x| x.id == pf.body_id)
                && let edges = b
                    .cache
                    .edges_meta
                    .iter()
                    .filter(|e| e.face_index == pf.face_index)
                && let edges = edges.map(|e| e.edge_index).collect::<Vec<_>>()
                && !edges.is_empty()
            {
                let bid = b.id;
                let fi = pf.face_index;
                self.picked_face = None;
                self.picked_edges = Some(PickedEdges {
                    body_id: bid,
                    edge_indices: edges.clone(),
                });
                self.set_select_mode(SelectMode::Edge);
                self.set_toast(
                    format!("Converted Face #{fi} → {} boundary edge(s)", edges.len()),
                    false,
                );
                return;
            }
            if self.selected_ids.len() == 1
                && let Some(b) = self
                    .doc
                    .bodies
                    .iter()
                    .find(|x| x.id == self.selected_ids[0])
                && !b.cache.edges_meta.is_empty()
            {
                let edges: Vec<usize> = b.cache.edges_meta.iter().map(|e| e.edge_index).collect();
                let bid = b.id;
                self.picked_face = None;
                self.picked_edges = Some(PickedEdges {
                    body_id: bid,
                    edge_indices: edges.clone(),
                });
                self.set_select_mode(SelectMode::Edge);
                self.set_toast(format!("Converted Object → {} edges", edges.len()), false);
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
            && let Some(fm) = b
                .cache
                .faces_meta
                .iter()
                .find(|f| f.face_index == pf.face_index)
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
                format!(
                    "Construction Plane aligned to Face #{} (Space resets)",
                    fm.face_index
                ),
                false,
            );
            return;
        }
        if self.selected_ids.len() == 1
            && let Some(b) = self
                .doc
                .bodies
                .iter()
                .find(|x| x.id == self.selected_ids[0])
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
            self.set_toast(
                format!(
                    "Construction Plane placed on top of {} (Z={:.2})",
                    b.name, c.z
                ),
                false,
            );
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
        self.tool_feature = None;
        // New ones are linked, whatever the step has that was open before.
        self.params.surf.live = true;
        self.start_placing(tool);
        self.insp_collapsed = false;
        if tool.picks_bodies() {
            self.set_select_mode(SelectMode::Body);
        }
    }

    // ===================== Modal Command Lifecycle =====================

    pub fn compute_selection_pivot(&self, ids: &[u64]) -> DVec3 {
        let mut mn = DVec3::splat(f64::INFINITY);
        let mut mx = DVec3::splat(f64::NEG_INFINITY);
        let mut any = false;
        for &id in ids {
            if let Some(b) = self.doc.bodies.iter().find(|x| x.id == id) {
                any = true;
                mn = DVec3::new(
                    mn.x.min(b.cache.aabb_min.x),
                    mn.y.min(b.cache.aabb_min.y),
                    mn.z.min(b.cache.aabb_min.z),
                );
                mx = DVec3::new(
                    mx.x.max(b.cache.aabb_max.x),
                    mx.y.max(b.cache.aabb_max.y),
                    mx.z.max(b.cache.aabb_max.z),
                );
            }
        }
        if any { (mn + mx) * 0.5 } else { DVec3::ZERO }
    }

    /// Says so if all of these follow other objects, and can only be changed when applied.
    fn refuses_change(&mut self, ids: &[u64]) -> bool {
        let held = !ids.is_empty() && ids.iter().all(|id| self.doc.follows(*id).is_some());
        if held {
            self.set_toast("This is live and follows the surfaces it was made from. Press Apply to change it by hand", true);
        }
        held
    }

    /// Lets the selected objects keep their shape, so that they can be changed by hand.
    pub fn apply_selected(&mut self) {
        for id in self.selected_ids.clone() {
            let last = self
                .doc
                .nodes_of(id)
                .last()
                .map(|n| self.doc.features[n.index].id);
            if let Some(step) = last.filter(|_| self.doc.follows(id).is_some()) {
                self.apply_node(step, id);
            }
        }
    }

    pub fn start_modal_move(&mut self) {
        let ids = self
            .picked_cv
            .as_ref()
            .map_or_else(|| self.selected_ids.clone(), |cv| vec![cv.body_id]);
        if self.refuses_change(&ids) {
            return;
        }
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
                feature: None,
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
            kind: ModalKind::Move {
                ids,
                pivot,
                axis: ModalAxis::Free,
                vec: DVec3::ZERO,
                value: 0.0,
            },
            start_pos: self.last_pointer,
            focus_num: false,
            feature: None,
        });
    }

    pub fn start_modal_rotate(&mut self) {
        if self.selected_ids.is_empty() {
            self.set_toast("Select a body first", true);
            return;
        }
        if self.refuses_change(&self.selected_ids.clone()) {
            return;
        }
        self.create_tool = None;
        self.insp_collapsed = false;
        let ids = self.selected_ids.clone();
        let pivot = self.pivot_point(&ids);
        self.modal = Some(ModalOp {
            kind: ModalKind::Rotate {
                ids,
                pivot,
                axis: ModalAxis::Z,
                deg: 0.0,
            },
            start_pos: self.last_pointer,
            focus_num: false,
            feature: None,
        });
    }

    pub fn start_modal_scale(&mut self) {
        if self.selected_ids.is_empty() {
            self.set_toast("Select a body first", true);
            return;
        }
        if self.refuses_change(&self.selected_ids.clone()) {
            return;
        }
        self.create_tool = None;
        self.insp_collapsed = false;
        let ids = self.selected_ids.clone();
        let pivot = self.pivot_point(&ids);
        self.modal = Some(ModalOp {
            kind: ModalKind::Scale {
                ids,
                pivot,
                axis: ModalAxis::Xyz,
                factor: 1.0,
            },
            start_pos: self.last_pointer,
            focus_num: false,
            feature: None,
        });
    }

    pub fn start_modal_extrude_curve(&mut self, body_id: u64) {
        self.create_tool = None;
        self.insp_collapsed = false;
        self.modal = Some(ModalOp {
            kind: ModalKind::ExtrudeCurve {
                body_id,
                depth: 2.0,
                draft_deg: 0.0,
                both: false,
                ends: true,
            },
            start_pos: self.last_pointer,
            focus_num: false,
            feature: None,
        });
    }

    pub fn start_modal_pipe(&mut self, body_id: u64) {
        self.create_tool = None;
        self.insp_collapsed = false;
        self.modal = Some(ModalOp {
            kind: ModalKind::Pipe {
                body_id,
                radius: 0.35,
                ends: true,
            },
            start_pos: self.last_pointer,
            focus_num: false,
            feature: None,
        });
    }

    pub fn start_modal_offset_curve(&mut self, body_id: u64) {
        self.create_tool = None;
        self.insp_collapsed = false;
        self.modal = Some(ModalOp {
            kind: ModalKind::OffsetCurve {
                body_id,
                distance: 0.40,
            },
            start_pos: self.last_pointer,
            focus_num: false,
            feature: None,
        });
    }

    pub fn cancel_modal(&mut self, silent: bool) {
        self.active_snap_pt = None;
        if self.modal.take().is_some() && !silent {
            self.set_toast("Cancelled", false);
        }
    }

    /// Runs the modal command. It stays open if it fails, so that another value can be tried.
    pub fn confirm_modal(&mut self) {
        self.active_snap_pt = None;
        let Some(m) = self.modal.take() else {
            return;
        };
        let Some(json) = self.command_json(&m.kind) else {
            return;
        };
        let done = match m.feature {
            Some(id) => self.change_feature(id, &json),
            None => self.exec_cmd(&json, false),
        };
        if !done {
            self.modal = Some(m);
            return;
        }
        match m.kind {
            _ if m.feature.is_some() => {}
            ModalKind::ExtrudeCurve { .. }
            | ModalKind::Pipe { .. }
            | ModalKind::OffsetCurve { .. } => {
                if let Some(last) = self.doc.bodies.last() {
                    self.select_body(last.id, false);
                }
            }
            _ => {}
        }
    }

    /// The document command of a modal, or `None` if it would change nothing.
    pub fn modal_json(kind: &ModalKind) -> Option<String> {
        let axis_name = |axis: &ModalAxis| match axis {
            ModalAxis::X => "x",
            ModalAxis::Y => "y",
            _ => "z",
        };
        match kind {
            ModalKind::Move { ids, vec, .. } => (vec.length() >= 1e-4).then(|| {
                format!(
                    r#"{{"op":"translate","ids":{},"dx":{:.5},"dy":{:.5},"dz":{:.5}}}"#,
                    Self::ids_json(ids),
                    vec.x,
                    vec.y,
                    vec.z
                )
            }),
            ModalKind::MoveCv { body_id, cv_index, extra_indices, vec, .. } => (vec.length() >= 1e-4).then(|| {
                let mut all_cvs = vec![*cv_index];
                for idx in extra_indices {
                    if !all_cvs.contains(idx) {
                        all_cvs.push(*idx);
                    }
                }
                format!(
                    r#"{{"op":"move_cv","id":{body_id},"cv_index":{cv_index},"cv_indices":{},"dx":{:.5},"dy":{:.5},"dz":{:.5}}}"#,
                    Self::usize_json(&all_cvs),
                    vec.x,
                    vec.y,
                    vec.z
                )
            }),
            ModalKind::Rotate { ids, axis, deg, .. } => (deg.abs() >= 0.05).then(|| {
                format!(
                    r#"{{"op":"rotate","ids":{},"axis":"{}","deg":{deg:.3}}}"#,
                    Self::ids_json(ids),
                    axis_name(axis)
                )
            }),
            ModalKind::Scale { ids, axis, factor, .. } => {
                let s = factor.clamp(0.05, 20.0);
                let on = |a: ModalAxis| if matches!(axis, ModalAxis::Xyz) || *axis == a { s } else { 1.0 };
                let (sx, sy, sz) = (on(ModalAxis::X), on(ModalAxis::Y), on(ModalAxis::Z));
                ((s - 1.0).abs() >= 1e-3).then(|| {
                    format!(
                        r#"{{"op":"scale","ids":{},"sx":{sx:.4},"sy":{sy:.4},"sz":{sz:.4}}}"#,
                        Self::ids_json(ids)
                    )
                })
            }
            ModalKind::ExtrudeCurve { body_id, depth, draft_deg, both, ends } => (depth.abs() >= 0.01).then(|| {
                format!(
                    r#"{{"op":"extrude_curve","id":{body_id},"depth":{depth:.4},"draft_deg":{draft_deg:.2},"symmetric":{both},"solid":{ends}}}"#
                )
            }),
            ModalKind::Pipe { body_id, radius, ends } => {
                Some(format!(r#"{{"op":"pipe","curve_id":{body_id},"radius":{radius:.4},"solid":{ends}}}"#))
            }
            ModalKind::OffsetCurve { body_id, distance } => (distance.abs() >= 0.01)
                .then(|| format!(r#"{{"op":"offset_curve","id":{body_id},"distance":{distance:.4}}}"#)),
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
                            self.cached_uploads = Some(build_doc_uploads(
                                &self.doc,
                                self.cached_uploads.as_deref().map_or(&[], |u| u),
                            ));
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

    pub fn import_iges_dialog(&mut self) {
        self.open_popover = None;
        if let Some(path) = rfd::FileDialog::new()
            .add_filter("IGES 5.3 NURBS", &["igs", "iges"])
            .pick_file()
        {
            match std::fs::read_to_string(&path) {
                Ok(text) => {
                    let fname = path
                        .file_stem()
                        .and_then(|s| s.to_str())
                        .unwrap_or("iges_part");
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

    pub fn import_drawing_dialog(&mut self) {
        self.open_popover = None;
        let Some(path) = rfd::FileDialog::new()
            .add_filter("2D drawing", &["dxf", "svg"])
            .pick_file()
        else {
            return;
        };
        let name = path
            .file_stem()
            .and_then(|s| s.to_str())
            .unwrap_or("drawing")
            .to_owned();
        let svg = path
            .extension()
            .is_some_and(|e| e.eq_ignore_ascii_case("svg"));
        let text = std::fs::read(&path).map_err(|e| format!("The drawing cannot be read: {e}"));
        match text.and_then(|t| {
            self.doc
                .import_drawing(&name, &String::from_utf8_lossy(&t), svg)
        }) {
            Ok(msg) => {
                self.sync_doc_changed();
                self.cam.frame_scene(&self.doc, &[]);
                self.set_toast(msg, false);
            }
            Err(e) => self.set_toast(e, true),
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
            "step" => self
                .doc
                .export_step(sel_id)
                .map(|(s, t)| (s, t.into_bytes(), "step")),
            "igs" => self
                .doc
                .export_iges(sel_id)
                .map(|(s, t)| (s, t.into_bytes(), "igs")),
            "3mf" => self.doc.export_3mf(sel_id).map(|(s, b)| (s, b, "3mf")),
            "svg" => self
                .doc
                .export_svg(sel_id, self.cam.yaw, self.cam.pitch, true)
                .map(|(s, t)| (s, t.into_bytes(), "svg")),
            "glb" => self.doc.export_glb(sel_id).map(|(s, b)| (s, b, "glb")),
            "stl" => self.doc.export_stl(sel_id).map(|(s, b)| (s, b, "stl")),
            "obj" => self
                .doc
                .export_obj(sel_id)
                .map(|(s, t)| (s, t.into_bytes(), "obj")),
            "ply" => self
                .doc
                .export_ply(sel_id, true)
                .map(|(s, b)| (s, b, "ply")),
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
        if self.live_tool().is_some() {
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

        // Single object selected: gizmo of constant size on the screen (~56 px arm)
        if self.gizmo_mode != GizmoMode::Off
            && matches!(self.select_mode, SelectMode::Body | SelectMode::All)
            && self.selected_ids.len() == 1
            && self.picked_edges.is_none()
            && self.picked_face.is_none()
            && let Some(b) = self
                .doc
                .bodies
                .iter()
                .find(|x| x.id == self.selected_ids[0])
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
                    return mat4_rotate_pivot(
                        gd.handle.origin,
                        gd.handle.axis,
                        gd.value.to_radians(),
                    );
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
                GizmoKind::ExtrudeCurve | GizmoKind::SectionPlane { .. } => {}
            }
        }
        if let Some(m) = &self.modal {
            match &m.kind {
                ModalKind::Move { ids, vec, .. } if ids.contains(&id) => {
                    return mat4_translate(*vec);
                }
                ModalKind::Rotate {
                    ids,
                    pivot,
                    axis,
                    deg,
                } if ids.contains(&id) => {
                    let ax = match axis {
                        ModalAxis::X => DVec3::X,
                        ModalAxis::Y => DVec3::Y,
                        _ => DVec3::Z,
                    };
                    return mat4_rotate_pivot(*pivot, ax, deg.to_radians());
                }
                ModalKind::Scale {
                    ids,
                    pivot,
                    axis,
                    factor,
                } if ids.contains(&id) => {
                    let s = factor.clamp(0.05, 20.0);
                    let f = DVec3::new(
                        if matches!(axis, ModalAxis::Xyz | ModalAxis::X) {
                            s
                        } else {
                            1.0
                        },
                        if matches!(axis, ModalAxis::Xyz | ModalAxis::Y) {
                            s
                        } else {
                            1.0
                        },
                        if matches!(axis, ModalAxis::Xyz | ModalAxis::Z) {
                            s
                        } else {
                            1.0
                        },
                    );
                    return mat4_scale_pivot(*pivot, f);
                }
                _ => {}
            }
        }
        MAT4_IDENTITY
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
        // The simple previews below are only needed until the exact one is there.
        let exact_preview = self
            .live_tool()
            .is_some_and(|t| self.live_preview.shown(self.doc_rev, t).is_some());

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

        let locked = self.doc.followers();
        let shows_curves = self
            .doc
            .editing
            .is_some_and(|e| self.doc.bodies.iter().any(|b| b.is_inside(e)));
        for b in &self.doc.bodies {
            if !self.doc.shown(b) {
                continue;
            }
            let (in_edit, inside) = (self.doc.in_edit(b), b.inside.is_some());
            let s_idx = self.selected_ids.iter().position(|&id| id == b.id);
            let is_curve = matches!(b.kind, BodyKind::Curve3D { .. });
            let is_poly = matches!(b.kind, BodyKind::PolygonMesh { .. });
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
            let alpha = if in_edit { alpha } else { alpha.min(0.10) };
            let pbr_params = if rep_mode || is_curve {
                crate::document::PbrMaterialPreset::Default.pbr_params()
            } else {
                b.material.pbr_params()
            };
            let edge_color = if is_curve {
                if s_idx.is_some() {
                    [1.0, 0.85, 0.24, 1.0]
                } else {
                    [0.14, 0.78, 0.86, 0.96]
                }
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
            let edge_width = if is_curve { 2.4 } else { 1.45 };
            let tan_edge_color = if s_idx == Some(0) {
                theme.tan_edge_selected
            } else if s_idx.is_some() {
                theme.tan_edge_secondary
            } else {
                theme.tan_edge_unselected
            };
            // Outside of the edited object everything fades.
            let faded = |c: [f32; 4]| {
                if in_edit {
                    c
                } else {
                    [c[0], c[1], c[2], c[3] * 0.22]
                }
            };
            let (edge_color, tan_edge_color) = (faded(edge_color), faded(tan_edge_color));
            let in_preview = exact_preview
                && self
                    .live_preview
                    .shown(self.doc_rev, self.live_tool().unwrap_or(""))
                    .is_some_and(|(_, g)| g.changed.contains(&b.id));
            if inside && !in_preview {
                let points = b.cache.cv_points.windows(2).map(|p| [p[0], p[1]]).collect();
                for (segments, color, width_px) in [
                    (points, [0.72, 0.55, 1.0, 0.75], 1.2),
                    (b.cache.edge_lines.clone(), edge_color, 2.4),
                ] {
                    dyn_lines.push(DynamicLineBatch {
                        segments,
                        model,
                        color,
                        width_px,
                        depth_test: false,
                    });
                }
            }
            let draw_cvs =
                (self.select_mode == SelectMode::Cv && in_edit && !locked.contains(&b.id))
                    || inside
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
                // The points of its curves are what is changed here.
                draw_cage: self.show_cage && !shows_curves,
                draw_combs: self.show_combs,
                draw_cvs,
                cv_size: if self.select_mode == SelectMode::Cv {
                    9.0
                } else {
                    6.5
                },
            });

            // Picked face boundary (primary + extra multi-selected faces)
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
            }

            // Live 3D Ghost Preview for the running extrude and pipe
            if let Some(m) = self.modal.as_ref().filter(|_| !exact_preview) {
                match &m.kind {
                    ModalKind::ExtrudeCurve {
                        body_id,
                        depth,
                        draft_deg,
                        ..
                    } if *body_id == b.id => {
                        let shift = DVec3::Z * *depth;
                        let cen = (b.cache.aabb_min + b.cache.aabb_max) * 0.5;
                        let shrink =
                            (1.0 - depth * draft_deg.to_radians().tan() * 0.25).clamp(0.25, 1.0);
                        let cap_pt = |p: DVec3| {
                            DVec3::new(
                                cen.x + (p.x - cen.x) * shrink,
                                cen.y + (p.y - cen.y) * shrink,
                                p.z + shift.z,
                            )
                        };
                        let mut cap_segs: Vec<[DVec3; 2]> = b
                            .cache
                            .edge_lines
                            .iter()
                            .map(|&[p0, p1]| [cap_pt(p0), cap_pt(p1)])
                            .collect();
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
                    ModalKind::Pipe {
                        body_id, radius, ..
                    } if *body_id == b.id => {
                        if let BodyKind::Curve3D { curve, .. } = &b.kind {
                            let (u0, u1) = curve.domain();
                            let mut ring_segs = Vec::new();
                            let safe_norm = |v: DVec3| {
                                if v.length_squared() > 1e-12 {
                                    v.normalize()
                                } else {
                                    DVec3::ZERO
                                }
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
                let mut segs: Vec<[DVec3; 2]> = b
                    .cache
                    .edge_lines
                    .iter()
                    .map(|&[p0, p1]| [p0 + shift, p1 + shift])
                    .collect();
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
                        segs.extend(em.segments());
                    }
                }
                dyn_lines.push(DynamicLineBatch {
                    segments: segs,
                    model,
                    color: [1.0, 0.82, 0.20, 1.0],
                    width_px: 3.0,
                    depth_test: false,
                });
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
                        .flat_map(|e| e.segments())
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
                        color: [
                            gd.handle.color[0],
                            gd.handle.color[1],
                            gd.handle.color[2],
                            0.55,
                        ],
                        width_px: 1.5,
                        depth_test: false,
                    });
                }
                _ => {}
            }
        }

        let mut dyn_color_tris = Vec::new();
        self.eng
            .emit_3d_overlays(&self.doc, &mut dyn_lines, &mut dyn_points);

        if self.create_tool == Some(CreateTool::Evaluate) {
            self.eng
                .evaluate
                .emit_3d_overlays(self.doc_rev, &mut dyn_lines, &mut dyn_points);
        }

        // The live preview takes the place of the bodies its command changes.
        let mut preview = None;
        if let Some((serial, ghost)) = self
            .live_tool()
            .and_then(|t| self.live_preview.shown(self.doc_rev, t))
        {
            preview = Some((serial, ghost.uploads.clone()));
            bodies.retain(|b| !ghost.removed.contains(&b.id));
            for b in bodies.iter_mut().filter(|b| ghost.changed.contains(&b.id)) {
                b.id |= PREVIEW_ID;
                b.model = MAT4_IDENTITY;
            }
            for &(id, is_curve) in &ghost.added {
                bodies.push(BodyDrawCmd {
                    id: id | PREVIEW_ID,
                    model: MAT4_IDENTITY,
                    color: if is_curve {
                        [0.16, 0.86, 0.90]
                    } else {
                        [0.20, 0.78, 0.68]
                    },
                    alpha: 1.0,
                    pbr_params: crate::document::PbrMaterialPreset::Default.pbr_params(),
                    sel_state: 0,
                    is_curve,
                    is_polygon: false,
                    edge_color: if is_curve {
                        [0.14, 0.78, 0.86, 0.96]
                    } else {
                        theme.edge_unselected
                    },
                    edge_width: if is_curve { 2.4 } else { 1.45 },
                    draw_edges: self.show_edges || is_curve,
                    tan_edge_color: theme.tan_edge_unselected,
                    tan_edge_width: 1.05,
                    draw_tangent_edges: self.show_edges && self.show_tangent_edges && !is_curve,
                    draw_wire: false,
                    draw_cage: false,
                    draw_combs: self.show_combs,
                    draw_cvs: false,
                    cv_size: 6.5,
                });
            }
            dyn_lines.push(DynamicLineBatch {
                segments: ghost.edges.clone(),
                model: MAT4_IDENTITY,
                color: [0.10, 1.0, 0.82, 1.0],
                width_px: 2.2,
                depth_test: true,
            });
        }

        // Live 3D Section Cutaway Plane: Cross-Section Caps, 45° ANSI Hatching, Contour Rim & 3D Frame
        if self.section_axis != 0 {
            let sec = crate::workbenches::compute_live_section_data(
                &self.doc,
                self.section_meshes.at(self.doc_rev),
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
        self.measure
            .emit_3d_overlays(&mut dyn_lines, &mut dyn_points);

        // Live 3D Hover Pre-Selection Highlight (Edge / Face / Body)
        self.append_hover_preselect(&mut dyn_lines);

        // Live 3D Wireframe Ghost Preview for active Create / Modify Tools (Box, Cyl, Sphere, Mirror, Array)
        self.append_tool_ghost_preview(&mut dyn_lines, exact_preview && !self.place_on_canvas);

        // Compute soft ground contact shadow footprint on z = 0 from visible scene bodies
        let mut s_mn = DVec3::splat(f64::INFINITY);
        let mut s_mx = DVec3::splat(f64::NEG_INFINITY);
        let mut s_any = false;
        for b in &self.doc.bodies {
            if b.visible && (!b.cache.positions.is_empty() || !b.cache.edge_lines.is_empty()) {
                s_any = true;
                s_mn = DVec3::new(
                    s_mn.x.min(b.cache.aabb_min.x),
                    s_mn.y.min(b.cache.aabb_min.y),
                    s_mn.z.min(b.cache.aabb_min.z),
                );
                s_mx = DVec3::new(
                    s_mx.x.max(b.cache.aabb_max.x),
                    s_mx.y.max(b.cache.aabb_max.y),
                    s_mx.z.max(b.cache.aabb_max.z),
                );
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
            preview,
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
        if self.modal.is_some() {
            return;
        }
        if let Some((bid, eidx)) = self.hover_edge
            && let Some(b) = self.doc.bodies.iter().find(|x| x.id == bid)
            && let Some(em) = b.cache.edges_meta.iter().find(|e| e.edge_index == eidx)
        {
            dyn_lines.push(DynamicLineBatch {
                segments: em.segments().collect(),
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

    /// With `exact` the live preview shows the result, and only planes are left to draw.
    fn append_tool_ghost_preview(&self, dyn_lines: &mut Vec<DynamicLineBatch>, exact: bool) {
        let Some(tool) = self.create_tool else {
            return;
        };
        let ghost_cyan = [0.20, 0.92, 0.96, 0.84];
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
                (0, 1),
                (1, 2),
                (2, 3),
                (3, 0),
                (4, 5),
                (5, 6),
                (6, 7),
                (7, 4),
                (0, 4),
                (1, 5),
                (2, 6),
                (3, 7),
            ] {
                segs.push([c[i], c[j]]);
            }
        };

        match tool {
            CreateTool::Box if !exact => {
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
            CreateTool::Cylinder if !exact => {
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
            CreateTool::Sphere if !exact => {
                let mut segs = Vec::with_capacity(96);
                let n = 28usize;
                let r = self.params.sph_r;
                let c = DVec3::new(self.params.pos_x, self.params.pos_y, self.params.pos_z);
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
            CreateTool::Mirror => {
                let (origin, u, v) = match self.params.mirror_plane.as_str() {
                    "xz" => (DVec3::ZERO, DVec3::X, DVec3::Z),
                    "xy" => (DVec3::ZERO, DVec3::X, DVec3::Y),
                    _ => (DVec3::ZERO, DVec3::Y, DVec3::Z),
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
                    color: ghost_cyan,
                    width_px: 2.0,
                    depth_test: false,
                });
            }
            CreateTool::Array if !exact => {
                for b in self
                    .doc
                    .bodies
                    .iter()
                    .filter(|b| self.selected_ids.contains(&b.id))
                {
                    let count = self.params.array_count.clamp(2, 24);
                    let mut segs = Vec::new();
                    let mn = b.cache.aabb_min;
                    let mx = b.cache.aabb_max;
                    let cen = (mn + mx) * 0.5;
                    let half = (mx - mn) * 0.5;
                    for k in 1..count {
                        let off = if self.params.array_radial {
                            let total = self.params.array_deg;
                            let parts = if total > 359.999 { count } else { count - 1 };
                            let (sin, cos) =
                                (total.to_radians() * (k as f64) / (parts as f64)).sin_cos();
                            let turn = |a: f64, b: f64| (a * cos - b * sin, a * sin + b * cos);
                            let mut to = cen;
                            match self.params.array_axis.as_str() {
                                "x" => (to.y, to.z) = turn(cen.y, cen.z),
                                "y" => (to.z, to.x) = turn(cen.z, cen.x),
                                _ => (to.x, to.y) = turn(cen.x, cen.y),
                            }
                            to - cen
                        } else {
                            DVec3::new(
                                self.params.array_step,
                                self.params.array_dy,
                                self.params.array_dz,
                            ) * (k as f64)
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
            || self.held_pie.is_some()
            || self.eng.shortcuts_open
            || self.eng.about_open
            || self.pending_close_tab.is_some()
        {
            return;
        }
        let mods = ctx.input(|i| i.modifiers);
        let ptr_pos = ctx
            .pointer_interact_pos()
            .or_else(|| ctx.pointer_hover_pos());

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

        if self.pivot_picking && resp.clicked_by(egui::PointerButton::Primary) {
            if let Some(pos) = ptr_pos {
                self.pick_pivot(rect, pos);
            }
            return;
        }
        if self.live_command_pointer(ctx, rect, resp) {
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
                self.measure.hover =
                    snap_measure_point(&self.doc, &self.cam, &self.last_vp, rect, pos);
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
                            format!(
                                "Caliper Point A snapped ({}) — click Point B",
                                pt.kind.label()
                            ),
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

        // 1. Multi-Mode 3D Gizmo Drag Start (prioritized on LMB drag unless Box-Select lock `V`/`Ctrl` is active)
        let pressed = ctx.input(|i| i.pointer.press_origin());
        if !mods.alt
            && !mods.ctrl
            && resp.drag_started_by(egui::PointerButton::Primary)
            && let Some(pos) = pressed
            && self.drag_inner_cv(rect, pos)
        {
            return;
        }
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
                let screen_axis = if let Some((p1, _)) =
                    project_to_screen(gh.origin + gh.axis, &self.last_vp, rect)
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
                                let raw =
                                    f64::from(d.x * gd.screen_axis.x + d.y * gd.screen_axis.y);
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
                                        let du = self
                                            .snap
                                            .quantize_linear(diff.dot(*axis_u), mods.shift);
                                        let dv = self
                                            .snap
                                            .quantize_linear(diff.dot(*axis_v), mods.shift);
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
                            gd.value = self
                                .snap
                                .quantize_angle(raw_deg, mods.shift)
                                .clamp(-360.0, 360.0);
                            live_msg = Some(format!(
                                "Drag Rotate {}: {:+.1}°",
                                gd.handle.axis_name, gd.value
                            ));
                        }
                        GizmoKind::ScaleAxis => {
                            let raw = 1.0
                                + f64::from(d.x * gd.screen_axis.x + d.y * gd.screen_axis.y) * 0.45;
                            gd.value = self.snap.quantize_scale(raw, mods.shift);
                            live_msg = Some(format!(
                                "Drag Scale {}: {:.2}×",
                                gd.handle.axis_name, gd.value
                            ));
                        }
                        GizmoKind::ScaleUniform { .. } => {
                            let raw = 1.0 + f64::from(d.x - d.y) * 0.006;
                            gd.value = self.snap.quantize_scale(raw, mods.shift);
                            live_msg = Some(format!("Drag Uniform Scale: {:.2}×", gd.value));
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
                        GizmoKind::SectionPlane { axis, .. } => {
                            let delta_along =
                                f64::from(d.x * gd.screen_axis.x + d.y * gd.screen_axis.y);
                            let sign_f = if self.section_sign >= 0.0 { 1.0 } else { -1.0 };
                            let step = if mods.shift { 0.02 } else { 0.05 };
                            let next_pos =
                                (((gd.start_value + delta_along * sign_f) / step).round() * step)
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
                            let sx = if gd.handle.axis.x.abs() > 0.5 {
                                gd.value
                            } else {
                                1.0
                            };
                            let sy = if gd.handle.axis.y.abs() > 0.5 {
                                gd.value
                            } else {
                                1.0
                            };
                            let sz = if gd.handle.axis.z.abs() > 0.5 {
                                gd.value
                            } else {
                                1.0
                            };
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
                    GizmoKind::SectionPlane { .. } => {
                        // Section position already updated live during drag!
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
            self.hovered_gizmo_axis =
                pick_gizmo(&handles, &self.last_vp, rect, pos).map(|h| h.axis_name);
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
                if mods.alt && resp.dragged_by(egui::PointerButton::Middle) {
                    self.cam.orbit_to_views(d.x, d.y);
                } else {
                    self.cam.orbit(d.x, d.y);
                }
            }
        }

        // A right click without a drag opens the context menu.
        if resp.clicked_by(egui::PointerButton::Secondary)
            && let Some(pos) = ptr_pos
        {
            self.open_popover = None;
            self.open_ribbon_group = None;
            self.context_menu_pos = Some(pos);
            self.context_menu_opened_this_frame = true;
        }

        // Double click: edit an object, or fit the view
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
            // While a command runs, Ctrl changes its selection as well.
            self.handle_viewport_click(
                rect,
                pos,
                mods.shift || (mods.ctrl && self.live_tool().is_some()),
            );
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
            GizmoKind::ExtrudeCurve => {
                self.start_modal_extrude_curve(gh.body_id);
                if let Some(m) = &mut self.modal {
                    m.focus_num = true;
                }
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

    /// A double click opens an object to edit what is in it. Otherwise it fits the view to the
    /// object, or to the scene if there is none.
    fn handle_viewport_double_click(&mut self, rect: Rect, pos: Pos2) {
        if self.double_click_edits(rect, pos) {
            return;
        }
        if let Some((id, _)) = pick_surface(&self.doc, &self.cam, rect, pos) {
            self.select_body(id, false);
            self.cam.frame_scene_animated(&self.doc, &self.selected_ids);
        } else {
            self.cam.frame_scene_animated(&self.doc, &[]);
        }
    }

    fn update_viewport_hover(&mut self, rect: Rect, pos: Pos2) {
        self.hover_body_id = None;
        self.hover_face = None;
        self.hover_edge = None;
        match self.select_mode {
            SelectMode::Edge => {
                if let Some((bid, eidx)) = pick_edge(&self.doc, &self.cam, &self.last_vp, rect, pos)
                {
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
                if let Some((bid, eidx)) = pick_edge(&self.doc, &self.cam, &self.last_vp, rect, pos)
                {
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

    /// Moves, turns or scales with the cursor. The other commands follow it in `live_command`.
    pub(crate) fn drive_modal_with_pointer(&mut self, pos: Pos2, fine: bool) {
        let basis = self.cam.basis();
        let dist = self.cam.dist;
        let mut snap_cfg = self.snap.clone();
        snap_cfg.enabled ^= self.snap_switched;
        // Check 3D object snap when moving body(s) in Modal Move
        let move_exclude = match self.modal.as_ref().map(|m| &m.kind) {
            Some(ModalKind::Move { ids, .. }) if ids.len() == 1 => Some(ids[0]),
            _ => None,
        };
        let move_obj_snap = if matches!(
            self.modal.as_ref().map(|m| &m.kind),
            Some(ModalKind::Move { .. })
        ) && snap_cfg.enabled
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
            ModalKind::Move {
                pivot,
                axis,
                vec,
                value,
                ..
            } => {
                if let Some(sp) = move_obj_snap {
                    let rel = sp.pos - *pivot;
                    match *axis {
                        ModalAxis::X => {
                            *value = rel.x;
                            *vec = DVec3::new(rel.x, 0.0, 0.0);
                        }
                        ModalAxis::Y => {
                            *value = rel.y;
                            *vec = DVec3::new(0.0, rel.y, 0.0);
                        }
                        ModalAxis::Z => {
                            *value = rel.z;
                            *vec = DVec3::new(0.0, 0.0, rel.z);
                        }
                        ModalAxis::Yz => {
                            *vec = DVec3::new(0.0, rel.y, rel.z);
                            *value = vec.length();
                        }
                        ModalAxis::Xz => {
                            *vec = DVec3::new(rel.x, 0.0, rel.z);
                            *value = vec.length();
                        }
                        ModalAxis::Xy => {
                            *vec = DVec3::new(rel.x, rel.y, 0.0);
                            *value = vec.length();
                        }
                        _ => {
                            *vec = rel;
                            *value = vec.length();
                        }
                    }
                    self.active_snap_pt = Some(sp);
                } else {
                    let scale = dist * 0.0022;
                    let w = (basis.right * dx - basis.up * dy) * scale;
                    let q = |v: f64| snap_cfg.quantize_linear(v, fine);
                    match *axis {
                        ModalAxis::X => {
                            *value = q(w.x);
                            *vec = DVec3::new(*value, 0.0, 0.0);
                        }
                        ModalAxis::Y => {
                            *value = q(w.y);
                            *vec = DVec3::new(0.0, *value, 0.0);
                        }
                        ModalAxis::Z => {
                            *value = q(w.z);
                            *vec = DVec3::new(0.0, 0.0, *value);
                        }
                        ModalAxis::Yz => {
                            *vec = DVec3::new(0.0, q(w.y), q(w.z));
                            *value = vec.length();
                        }
                        ModalAxis::Xz => {
                            *vec = DVec3::new(q(w.x), 0.0, q(w.z));
                            *value = vec.length();
                        }
                        ModalAxis::Xy => {
                            *vec = DVec3::new(q(w.x), q(w.y), 0.0);
                            *value = vec.length();
                        }
                        _ => {
                            *vec = DVec3::new(q(w.x), q(w.y), q(w.z));
                            *value = vec.length();
                        }
                    }
                }
            }
            ModalKind::MoveCv {
                axis, vec, value, ..
            } => {
                let scale = dist * 0.0022;
                let w = (basis.right * dx - basis.up * dy) * scale;
                let q = |v: f64| snap_cfg.quantize_linear(v, fine);
                match *axis {
                    ModalAxis::X => {
                        *value = q(w.x);
                        *vec = DVec3::new(*value, 0.0, 0.0);
                    }
                    ModalAxis::Y => {
                        *value = q(w.y);
                        *vec = DVec3::new(0.0, *value, 0.0);
                    }
                    ModalAxis::Z => {
                        *value = q(w.z);
                        *vec = DVec3::new(0.0, 0.0, *value);
                    }
                    ModalAxis::Yz => {
                        *vec = DVec3::new(0.0, q(w.y), q(w.z));
                        *value = vec.length();
                    }
                    ModalAxis::Xz => {
                        *vec = DVec3::new(q(w.x), 0.0, q(w.z));
                        *value = vec.length();
                    }
                    ModalAxis::Xy => {
                        *vec = DVec3::new(q(w.x), q(w.y), 0.0);
                        *value = vec.length();
                    }
                    _ => {
                        *vec = DVec3::new(q(w.x), q(w.y), q(w.z));
                        *value = vec.length();
                    }
                }
            }
            ModalKind::Rotate { deg, .. } => {
                *deg = snap_cfg
                    .quantize_angle(dx * 0.65, fine)
                    .clamp(-360.0, 360.0);
            }
            ModalKind::Scale { factor, .. } => {
                *factor = snap_cfg
                    .quantize_scale(1.0 + dx * 0.006, fine)
                    .clamp(0.1, 8.0);
            }
            _ => {}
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
                        format!("{mode_name} selected {count} edge(s) on #{bid}"),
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
                            format!(
                                "{mode_name} selected {count} CV(s) on #{bid} — press G to drag"
                            ),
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

    pub(crate) fn handle_viewport_click(&mut self, rect: Rect, pos: Pos2, shift: bool) {
        if self.select_mode == SelectMode::Cv || self.inner_cv_at(rect, pos).is_some() {
            if let Some((bid, idx, pt)) = self
                .inner_cv_at(rect, pos)
                .or_else(|| pick_cv(&self.doc, &self.last_vp, rect, pos))
            {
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
                self.selected_ids = vec![bid];
                match &mut self.picked_edges {
                    Some(pe) if shift && pe.body_id == bid => {
                        match pe.edge_indices.iter().position(|e| *e == ei) {
                            Some(k) => _ = pe.edge_indices.remove(k),
                            None => pe.edge_indices.push(ei),
                        }
                    }
                    _ => {
                        self.picked_face = None;
                        self.picked_cv = None;
                        self.picked_edges = Some(PickedEdges {
                            body_id: bid,
                            edge_indices: vec![ei],
                        });
                    }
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
            if (self.select_mode == SelectMode::Face
                || (self.select_mode == SelectMode::All && fidx >= 0))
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

    // ===================== Global Keyboard Shortcuts =====================

    fn handle_shortcuts(&mut self, ctx: &egui::Context) {
        if self.palette_open || ctx.egui_wants_keyboard_input() {
            return;
        }
        if self.held_pie_keys(ctx) {
            return;
        }
        let mods = ctx.input(|i| i.modifiers);
        for key in self.live_command_keys(ctx) {
            if self.modal.is_some() {
                match key {
                    egui::Key::Escape => self.cancel_modal(false),
                    egui::Key::Backtick | egui::Key::Z if self.hold_pie(key, mods) => return,
                    _ => {}
                }
                continue;
            }

            // Modifier combos
            if mods.ctrl && key == egui::Key::Z {
                self.exec_cmd(r#"{"op":"undo"}"#, false);
                continue;
            }
            if mods.ctrl && key == egui::Key::Y {
                self.exec_cmd(r#"{"op":"redo"}"#, false);
                continue;
            }
            if mods.ctrl && key == egui::Key::N {
                self.preset_name = "empty".into();
                self.exec_cmd(r#"{"op":"preset","preset":"empty"}"#, true);
                continue;
            }
            if mods.ctrl && mods.shift && key == egui::Key::S {
                self.save_project_dialog();
                continue;
            }
            if mods.ctrl && key == egui::Key::O {
                self.open_project_dialog();
                continue;
            }
            if mods.ctrl && key == egui::Key::S {
                self.save_project_quick();
                continue;
            }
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
                    egui::Key::Num2 => Some(ActiveWorkbench::Inspect),
                    _ => None,
                };
                if let Some(wb) = wb_opt {
                    self.set_workbench(wb);
                    continue;
                }
            }
            if mods.ctrl && key == egui::Key::G && !self.selected_ids.is_empty() {
                self.exec_cmd(
                    &format!(
                        r#"{{"op":"group","ids":{}}}"#,
                        Self::ids_json(&self.selected_ids)
                    ),
                    false,
                );
                continue;
            }
            if mods.alt && key == egui::Key::G && !self.selected_ids.is_empty() {
                self.exec_cmd(
                    &format!(
                        r#"{{"op":"ungroup","ids":{}}}"#,
                        Self::ids_json(&self.selected_ids)
                    ),
                    false,
                );
                continue;
            }
            if mods.alt && key == egui::Key::H {
                self.exec_cmd(r#"{"op":"show_all"}"#, false);
                continue;
            }
            if mods.alt && key == egui::Key::X {
                if !self.selected_ids.is_empty() {
                    self.open_tool(CreateTool::Mirror);
                } else {
                    self.set_toast("Select a body to mirror (Alt+X)", true);
                }
                continue;
            }
            if mods.ctrl && key == egui::Key::Num1 {
                self.convert_selection(SelectMode::Cv);
                continue;
            }
            if mods.ctrl && key == egui::Key::Num2 {
                self.convert_selection(SelectMode::Edge);
                continue;
            }
            if mods.ctrl && key == egui::Key::Num3 {
                self.convert_selection(SelectMode::Face);
                continue;
            }
            if mods.ctrl && key == egui::Key::Num4 {
                self.convert_selection(SelectMode::Body);
                continue;
            }
            if mods.shift && key == egui::Key::Q {
                self.pie_open = !self.pie_open;
                self.pie_center = self.last_pointer;
                continue;
            }
            if mods.shift && key == egui::Key::D && !self.selected_ids.is_empty() {
                self.duplicate_selected();
                continue;
            }
            if mods.shift && key == egui::Key::P {
                self.open_tool(CreateTool::Sweep);
                continue;
            }

            if self.hold_pie(key, mods) {
                return;
            }
            self.tap_key(self.standard_key(key, mods), mods);
        }
    }

    /// Single-key CAD direct-modeling hotkeys
    pub fn tap_key(&mut self, key: egui::Key, mods: egui::Modifiers) {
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
                if !self.selected_ids.is_empty() {
                    self.start_modal_rotate();
                } else {
                    self.cam.frame_scene(&self.doc, &self.selected_ids);
                }
            }
            egui::Key::S if !self.selected_ids.is_empty() => self.start_modal_scale(),
            egui::Key::B => self.open_tool(CreateTool::SurfaceFillet),
            egui::Key::E => self.run_action("extrude_curve"),
            egui::Key::O => self.run_action("offset_curve"),
            egui::Key::P => {
                if let Some(&cid) = self.selected_curve_ids().first() {
                    self.start_modal_pipe(cid);
                } else {
                    self.set_toast("Select a 3D Curve for Pipe (P)", true);
                }
            }
            egui::Key::L => self.open_tool(CreateTool::Loft),
            egui::Key::H if !self.selected_ids.is_empty() => {
                self.exec_cmd(
                    &format!(
                        r#"{{"op":"hide_selected","ids":{}}}"#,
                        Self::ids_json(&self.selected_ids)
                    ),
                    false,
                );
            }
            egui::Key::Period => {
                if self.selected_ids.is_empty() {
                    self.exec_cmd(r#"{"op":"show_all"}"#, false);
                } else {
                    self.exec_cmd(
                        &format!(
                            r#"{{"op":"isolate","ids":{}}}"#,
                            Self::ids_json(&self.selected_ids)
                        ),
                        false,
                    );
                }
            }
            egui::Key::Slash => self.cam.frame_scene_animated(&self.doc, &self.selected_ids),
            egui::Key::T => self.shader_mode = if self.shader_mode == 6 { 0 } else { 6 },
            egui::Key::W => self.show_wire = !self.show_wire,
            egui::Key::X | egui::Key::Delete if !self.selected_ids.is_empty() => {
                self.exec_cmd(
                    &format!(
                        r#"{{"op":"delete","ids":{}}}"#,
                        Self::ids_json(&self.selected_ids)
                    ),
                    false,
                );
            }
            _ => {}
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
        if self.doc.editing.is_some() {
            self.leave_object();
            return;
        }
        self.selected_ids.clear();
        self.picked_face = None;
        self.picked_edges = None;
        self.picked_cv = None;
    }
}

impl eframe::App for StudioApp {
    fn ui(&mut self, ui: &mut egui::Ui, _frame: &mut eframe::Frame) {
        let ctx = ui.ctx().clone();
        static FOCUS_ONCE: std::sync::atomic::AtomicBool = std::sync::atomic::AtomicBool::new(true);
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
        let cam_animating = self.cam.step_animation();
        self.handle_shortcuts(&ctx);

        self.show_app_bar(&ctx);
        self.show_ribbon(&ctx);
        self.show_history_timeline_bar(&ctx);

        // Full-bleed wgpu 3D CAD Viewport Canvas
        let theme = self.theme();
        egui::CentralPanel::no_frame().show(ui, |ui| {
            let rect = ui.max_rect();
            self.last_viewport_rect = rect;
            let resp = ui.allocate_rect(rect, Sense::click_and_drag());
            self.last_vp = self
                .cam
                .view_proj((rect.width() / rect.height().max(1.0)).max(0.05));
            self.handle_viewport_input(&ctx, rect, &resp);

            let vp_frame = self.build_viewport_frame(rect);
            ui.painter().add(viewport_paint_callback(rect, vp_frame));
            paint_live_viewport_hud(self, ui.painter(), &self.last_vp, rect, &theme);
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

        // Floating panels
        self.show_viewport_status_bar(&ctx);
        self.show_command_assist_bar(&ctx);
        self.show_live_command(&ctx);
        self.show_outliner(&ctx);
        self.show_top_right_rig(&ctx);
        self.show_top_popovers(&ctx);
        self.show_inspector(&ctx);
        self.show_contextual_action_bar(&ctx);
        self.show_viewport_nav_bar(&ctx);
        self.show_viewport_context_menu(&ctx);
        self.show_command_palette(&ctx);
        self.show_pie_menu(&ctx);
        self.show_held_pie(&ctx);
        self.show_engineering_windows(&ctx);
        self.handle_file_drops(&ctx);
        self.show_close_tab_confirm_modal(&ctx);
        self.show_help_modals(&ctx);

        // Keep camera easing, pulsing failure highlight, and live modals smooth
        let zebra_animating = self.eng.class_a.zebra_animate && matches!(self.shader_mode, 1 | 12);
        if cam_animating
            || self.cam.is_animating()
            || zebra_animating
            || self.fail_flash.is_some()
            || self.modal.is_some()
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

        // Select the starter object, convert selection to edges,
        let brep_id = app
            .doc
            .bodies
            .iter()
            .find(|b| !b.cache.edges_meta.is_empty())
            .expect("an object with edges")
            .id;
        app.select_body(brep_id, false);
        app.convert_selection(SelectMode::Edge);
        assert_eq!(app.select_mode, SelectMode::Edge);
        assert!(
            app.picked_edges
                .as_ref()
                .is_some_and(|p| !p.edge_indices.is_empty())
        );

        // Toggle construction plane & build full GPU viewport frame
        app.toggle_construction_plane();
        assert!(app.cplane.is_some());
        let vp_rect = Rect::from_min_size(Pos2::ZERO, Vec2::new(1440.0, 900.0));
        let frame = app.build_viewport_frame(vp_rect);
        assert!(!frame.bodies.is_empty());
        assert!(
            !frame.dyn_lines.is_empty(),
            "CPlane + picked edges should emit overlay line batches"
        );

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
            crate::theme::apply_studio_preset(
                &ctx,
                match mode {
                    ThemeMode::Dark => crate::theme::ThemePreset::DarkSlate,
                    ThemeMode::Light => crate::theme::ThemePreset::DaylightStudio,
                },
            );
            let input = egui::RawInput {
                screen_rect: Some(vp_rect),
                ..Default::default()
            };
            let mut out = ctx.run_ui(input, |ui| {
                let c = ui.ctx().clone();
                app.show_app_bar(&c);
                app.show_ribbon(&c);
                app.show_viewport_status_bar(&c);
                app.show_outliner(&c);
                app.show_top_right_rig(&c);
                app.show_top_popovers(&c);
                app.show_inspector(&c);
                app.show_viewport_nav_bar(&c);
                app.show_history_timeline_bar(&c);
            });
            assert!(
                !out.shapes.is_empty(),
                "egui must emit UI shapes in {mode:?}"
            );
            out.textures_delta.clear();
        }

        app.clear_selection();
        assert!(app.selected_ids.is_empty());
        assert!(app.picked_edges.is_none());
        assert!(app.picked_face.is_none());
        assert!(app.picked_cv.is_none());
    }

    #[test]
    fn files_inspection_and_both_workbenches() {
        let mut app = StudioApp::new_headless();
        let vp_rect = Rect::from_min_size(Pos2::ZERO, Vec2::new(1480.0, 920.0));
        app.last_viewport_rect = vp_rect;
        app.last_vp = app.cam.view_proj(vp_rect.width() / vp_rect.height());

        let [vase, block, curve] = [0, 1, 2].map(|i| app.doc.bodies[i].clone());
        app.select_body(block.id, false);

        // 1. Symbolic Formula Sheet (`ParamSheet`)
        assert!(app.eng.formulas.error.is_none());
        assert!((app.eng.formulas.evaluated["flange_h"] - 20.0).abs() < 1e-9);
        app.eng.formulas.open = true;

        // 2. Exact files keep the surfaces and curves, mesh files the triangles
        for iges in [false, true] {
            let text = if iges {
                app.doc.export_iges(None)
            } else {
                app.doc.export_step(None)
            }
            .expect("export")
            .1;
            let mut doc = StudioDoc::new();
            doc.load_preset("empty").unwrap();
            if iges {
                doc.import_iges_text("again", &text)
            } else {
                doc.import_step("again", &text)
            }
            .expect("import");
            let count = |d: &StudioDoc| {
                let faces: usize = d.bodies.iter().map(|b| b.kind.faces().len()).sum();
                (
                    faces,
                    d.bodies
                        .iter()
                        .filter(|b| matches!(b.kind, BodyKind::Curve3D { .. }))
                        .count(),
                )
            };
            assert_eq!(count(&doc), count(&app.doc), "iges: {iges}");
        }
        let (_, tm_bytes) = app.doc.export_3mf(Some(block.id)).expect("export 3MF");
        assert_eq!(&tm_bytes[0..4], b"PK\x03\x04");
        assert_eq!(
            &app.doc.export_glb(None).expect("export GLB").1[0..4],
            b"glTF"
        );
        assert!(app.doc.export_stl(None).expect("export STL").1.len() > 84);
        let (_, obj) = app.doc.export_obj(Some(block.id)).expect("export OBJ");
        app.doc.import_obj_text("obj", &obj).expect("import OBJ");
        let (_, ply) = app.doc.export_ply(Some(vase.id), true).expect("export PLY");
        app.doc.import_ply_bytes("ply", &ply).expect("import PLY");
        let mesh = app.doc.bodies.last().unwrap().id;
        assert!(
            app.doc.export_step(Some(mesh)).is_err(),
            "a mesh has no surfaces"
        );

        // 3. Mass, sections, distances and mesh tools
        app.set_workbench(ActiveWorkbench::Inspect);
        let _ = app.eng.inspect.compute_mass(&block);
        let _ = app.eng.inspect.compute_section(&block);
        app.eng
            .inspect
            .measure_between(&block, &vase)
            .expect("shortest distance");
        assert!(!app.build_viewport_frame(vp_rect).dyn_lines.is_empty());
        app.eng
            .inspect
            .run_qem_decimate(&mut app.doc, mesh)
            .expect("decimate");
        app.eng
            .inspect
            .run_isotropic_remesh(&mut app.doc, mesh)
            .expect("remesh");
        app.sync_doc_changed();
        assert!(app.doc.bodies.iter().any(|b| b.id == curve.id));

        // 4. The whole window in both workbenches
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
                app.show_app_bar(&c);
                app.show_ribbon(&c);
                app.show_outliner(&c);
                app.show_top_right_rig(&c);
                app.show_inspector(&c);
                app.show_viewport_nav_bar(&c);
                app.show_history_timeline_bar(&c);
                app.show_engineering_windows(&c);
                app.show_help_modals(&c);
            });
            assert!(
                !out.shapes.is_empty(),
                "Headless egui frame empty for workbench {wb:?}"
            );
            out.textures_delta.clear();
        }
    }

    #[test]
    fn hidpi_icons_fonts_four_themes_ribbon_tabs_and_auto_inspector() {
        use crate::svg_icons::{StudioIcon, rasterize_icon};

        // 1. Every icon has a picture in dark and light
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
        // 2. Auto-hiding Right Inspector stays hidden when idle in Modeling, pops open on selection/tool/workbench
        let mut app = StudioApp::new_headless();
        assert!(
            !app.inspector_visible(),
            "Inspector should auto-hide when idle in Modeling"
        );
        app.select_body(1, false);
        assert!(
            app.inspector_visible(),
            "Inspector should appear when a body is selected"
        );
        app.clear_selection();
        assert!(
            !app.inspector_visible(),
            "Inspector should auto-hide again after clearing selection"
        );
        app.open_tool(CreateTool::Box);
        assert!(
            app.inspector_visible(),
            "Inspector should appear when a creation tool is opened"
        );
        app.create_tool = None;
        app.set_workbench(ActiveWorkbench::Inspect);
        assert!(
            app.inspector_visible(),
            "Inspector should appear in Engineering workbenches"
        );
        app.set_workbench(ActiveWorkbench::Modeling);
        assert!(!app.inspector_visible());

        // 3. Render complete The window across all 4 ThemePresets & all 8 RibbonTabs + Dropdowns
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
                    app.show_app_bar(&c);
                    app.show_ribbon(&c);
                    app.show_outliner(&c);
                    app.show_top_right_rig(&c);
                    app.show_inspector(&c);
                    app.show_viewport_nav_bar(&c);
                    app.show_history_timeline_bar(&c);
                });
                assert!(
                    !out.shapes.is_empty(),
                    "The window failed for preset {preset:?} / tab {tab:?}"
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
        prefs.record_recent("C:\\parts\\bracket.aetherproj");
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
        assert_eq!(
            past.len(),
            3,
            "box + rename + set_color = 3 tracked history ops"
        );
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
            CreateTool::Mirror,
            CreateTool::Array,
        ] {
            app.create_tool = Some(tool);
            let frame = app.build_viewport_frame(vp_rect);
            assert!(
                !frame.dyn_lines.is_empty(),
                "CreateTool::{tool:?} must emit live 3D wireframe ghost preview lines"
            );
            assert!(
                frame.shadow_disk[3] > 0.0,
                "Contact shadow disk should be active"
            );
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
            app.show_app_bar(&c);
            app.show_ribbon(&c);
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
        use crate::project_io::{decode_project, encode_project};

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
        };
        let p_b = MeasurePoint {
            pos: DVec3::new(3.0, 4.0, 0.0),
            kind: MeasureSnapKind::EdgeMidpoint,
        };
        assert!(app.measure.click_point(p_a).is_none());
        let entry = app
            .measure
            .click_point(p_b)
            .expect("2nd click pins caliper measurement");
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
        assert!(
            !center_cross.is_empty(),
            "R->L crossing marquee over scene center must select touched bodies"
        );

        // 3. Full Multi-Body .aetherproj round-trip (curves, surfaces, Class A, views and formulas)
        assert!(app.exec_cmd(r#"{"op":"create_curve","kind":"circle","r":1.5}"#, false));
        assert!(app.exec_cmd(
            r#"{"op":"create_class_a","crown_a":0.3,"crown_b":-0.5,"continuity":"G3","fair":true}"#,
            false
        ));
        app.save_named_view();
        app.cam.snap_view("top");
        app.save_named_view();
        assert_eq!(app.named_views.len(), 2);

        let orig_count = app.doc.bodies.len();
        let orig_names: Vec<String> = app.doc.bodies.iter().map(|b| b.name.clone()).collect();
        let bytes = encode_project(&app.doc, &app.cam, &app.named_views, &app.eng);

        // Verify IEEE CRC-32 catches corruption cleanly
        let mut corrupt = bytes.clone();
        corrupt[10] ^= 0xFF;
        assert!(
            decode_project(&corrupt).is_err(),
            "Corrupt .aetherproj must be rejected"
        );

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
    fn ui_polish_p0_p1_theme_fidelity_units_toast_narrow_window_and_all_2col_dialogs() {
        use crate::workbenches::LengthUnit;

        // 1. ThemePreset context fidelity: StudioTheme::from_ctx preserves Graphite & Blueprint!
        let ctx = egui::Context::default();
        install_studio_fonts(&ctx);
        for preset in ThemePreset::ALL {
            apply_studio_preset(&ctx, preset);
            let expected = StudioTheme::for_preset(preset);
            let resolved = StudioTheme::from_ctx(&ctx);
            assert_eq!(
                resolved.accent, expected.accent,
                "from_ctx accent mismatch for {preset:?}"
            );
            assert_eq!(
                resolved.ribbon_bg, expected.ribbon_bg,
                "from_ctx ribbon_bg mismatch for {preset:?}"
            );
            assert_eq!(
                resolved.app_bar_bg, expected.app_bar_bg,
                "from_ctx app_bar_bg mismatch for {preset:?}"
            );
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
        assert!(crate::project_io::decode_project(&saved_bytes).is_ok());

        // 4. Narrow 1024x720 window stress pass: 6 open tabs, Blueprint & Daylight themes,
        //    collapsed/expanded Browser nodes, and ALL 20 2-col CreateTool dialogs!
        for _ in 0..5 {
            app.new_document_tab("empty");
        }
        assert_eq!(app.tab_summaries().len(), 6);
        app.eng.unit = LengthUnit::Inch;
        app.section_axis = 1;
        app.section_pos = 2.0;

        let narrow_rect = Rect::from_min_size(Pos2::ZERO, Vec2::new(1024.0, 720.0));
        app.last_viewport_rect = narrow_rect;
        app.last_vp = app
            .cam
            .view_proj(narrow_rect.width() / narrow_rect.height());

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
            CreateTool::Revolve,
            CreateTool::ClassA,
            CreateTool::Mirror,
            CreateTool::Array,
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
                app.show_app_bar(&c);
                app.show_ribbon(&c);
                app.show_viewport_status_bar(&c);
                app.show_outliner(&c);
                app.show_top_right_rig(&c);
                app.show_inspector(&c);
                app.show_viewport_nav_bar(&c);
                app.show_history_timeline_bar(&c);
            });
            assert!(
                !out.shapes.is_empty(),
                "empty frame for narrow window / {tool:?}"
            );
            out.textures_delta.clear();
        }
        app.create_tool = None;
    }

    #[test]
    fn fx_eval_select_all_dirty_tab_guard_modal_strip_and_pie_mesh() {
        // 2. FormulaSheetState::eval_expr algebraic evaluation against ParamSheet vars
        let mut app = StudioApp::new_headless();
        let val = app
            .eng
            .formulas
            .eval_expr("=base_w / 10 + wall_t")
            .expect("eval formula");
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
        assert!(
            app.pending_close_tab.is_none(),
            "clean tab should close without prompting"
        );
        assert_eq!(app.tab_summaries().len(), 1);

        app.new_document_tab("empty");
        let dirty_tab = app.active_tab_id;
        assert!(app.exec_cmd(r#"{"op":"create_box","w":4,"d":3,"h":2}"#, false));
        app.request_close_tab(dirty_tab);
        assert_eq!(
            app.pending_close_tab,
            Some(dirty_tab),
            "dirty tab must trigger confirmation modal"
        );

        // 5. Headless egui pass rendering: Dirty-Tab Confirm Modal, Interactive Live Modal Strip
        //    (Move) and the radial pie menu
        let vp_rect = Rect::from_min_size(Pos2::ZERO, Vec2::new(1440.0, 900.0));
        let ctx = egui::Context::default();
        install_studio_fonts(&ctx);
        apply_studio_preset(&ctx, ThemePreset::DarkSlate);

        let body = app.doc.bodies[0].clone();
        app.select_body(body.id, false);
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
        assert!(
            !out.shapes.is_empty(),
            "P2 interactive overlays must emit shapes cleanly"
        );
        out.textures_delta.clear();
    }

    #[test]
    fn engineering_viz_gpu_draft_curvature_legend_and_live_section_area() {
        let section = |doc: &StudioDoc, axis, at| {
            let s = crate::workbenches::compute_live_section_data(
                doc,
                &mut Default::default(),
                axis,
                at,
                1.0,
            );
            (s.contour_segs, s.total_area)
        };

        let mut app = StudioApp::new_headless();
        assert!(app.exec_cmd(r#"{"op":"preset","preset":"empty"}"#, true));
        // Create 3 x 3 x 2 box centered at (0, 0, 1) -> Z in [0, 2], X in [-1.5, 1.5], Y in [-1.5, 1.5]
        assert!(app.exec_cmd(
            r#"{"op":"create_box","w":3.0,"d":3.0,"h":2.0,"x":0,"y":0,"z":0}"#,
            false
        ));
        let box_body = app.doc.bodies[0].clone();
        app.select_body(box_body.id, false);
        let vp_rect = Rect::from_min_size(Pos2::ZERO, Vec2::new(1440.0, 900.0));

        // 1. Live Section Cutaway Plane Contour & Exact Cross-Section Area
        let (z_segs, z_area) = section(&app.doc, 3, 1.0);
        assert!(
            !z_segs.is_empty(),
            "Z=1.0 section cut must emit closed contour segments"
        );
        assert!(
            (z_area - 9.0).abs() < 1e-4,
            "3x3 box sliced at Z=1.0 must have exact area 9.0, got {z_area}"
        );
        let (x_segs, x_area) = section(&app.doc, 1, 0.0);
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
        let curv_legend = app
            .eng
            .active_contour_legend(app.shader_mode)
            .expect("curvature legend");
        assert!(!curv_legend.is_draft && curv_legend.max_val > 0.0);

        app.run_action("sh_11");
        assert_eq!(app.shader_mode, 11);
        let draft_legend = app
            .eng
            .active_contour_legend(app.shader_mode)
            .expect("draft legend");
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
    fn class_a_surfacing_continuity_analyzer_cross_body_match_fairing_isophotes_and_xnurbs_upgrade()
    {
        use crate::document::BodyKind;
        use crate::project_io::encode_project;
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

        let raw_msg = app
            .eng
            .class_a
            .analyze_selection(&app.doc, &app.selected_ids)
            .expect("RAW seam check");
        assert_eq!(app.eng.class_a.seam_reports.len(), 1);
        assert!(
            !app.eng.class_a.seam_reports[0]
                .report
                .meets_engineering_grade(Continuity::G2),
            "Unaligned RAW pair must fail G2 check: {raw_msg}"
        );

        // Align to G3 -> must achieve G3 PASS across all 36 stations!
        assert!(app.exec_cmd(
            &format!(r#"{{"op":"align_class_a","id":{ca_id},"continuity":"G3","mode":"asymmetric","fair":true}}"#),
            false
        ));
        let g3_msg = app
            .eng
            .class_a
            .analyze_selection(&app.doc, &app.selected_ids)
            .expect("G3 seam check");
        assert!(
            g3_msg.contains("G3 PASS"),
            "Expected G3 PASS after alignment, got {g3_msg}"
        );
        assert!(
            app.eng.class_a.seam_reports[0]
                .report
                .meets_engineering_grade(Continuity::G3)
        );

        // Elevate to Deg 7x7, run Thin-Plate Variational Fairing locking G2 boundaries (3 rows)
        assert!(app.exec_cmd(
            &format!(r#"{{"op":"elevate_class_a","id":{ca_id},"deg_u":7,"deg_v":7}}"#),
            false
        ));
        if let BodyKind::BezierGroup { patches, .. } =
            &app.doc.bodies.iter().find(|b| b.id == ca_id).unwrap().kind
        {
            assert_eq!((patches[0].deg_u(), patches[0].deg_v()), (7, 7));
        } else {
            panic!("Expected BezierGroup");
        }
        assert!(app.exec_cmd(
            &format!(r#"{{"op":"fair_class_a","id":{ca_id},"lock_rows":3}}"#),
            false
        ));
        assert!(
            app.doc.last_message.contains("Faired Class-A")
                && app.doc.last_message.contains("free CVs")
        );
        app.eng
            .class_a
            .analyze_selection(&app.doc, &app.selected_ids)
            .expect("post-fair seam check");
        assert!(
            app.eng.class_a.seam_reports[0]
                .report
                .meets_engineering_grade(Continuity::G2),
            "Locking 3 boundary rows during fairing must preserve G2 seam continuity"
        );

        // 2. NURBS -> Class-A Single-Span Promotion + Cross-Body Patch Matching (auto closest-edge detection!)
        assert!(app.exec_cmd(r#"{"op":"create_curve","kind":"spline","z":0.0}"#, false));
        let c1 = app.doc.bodies.last().unwrap().id;
        assert!(app.exec_cmd(r#"{"op":"create_curve","kind":"spline","z":2.2}"#, false));
        let c2 = app.doc.bodies.last().unwrap().id;
        assert!(app.exec_cmd(&format!(r#"{{"op":"loft","ids":[{c1},{c2}]}}"#), false));
        let loft_a = app.doc.bodies.last().unwrap().id;
        assert!(app.exec_cmd(
            &format!(r#"{{"op":"promote_to_class_a","id":{loft_a},"deg_u":5,"deg_v":5}}"#),
            false
        ));
        assert!(matches!(
            app.doc.bodies.iter().find(|b| b.id == loft_a).unwrap().kind,
            BodyKind::BezierGroup { .. }
        ));

        // Duplicate loft_a, translate it away in X to create a visible cross-body gap, then Match [B] -> [A] at G2!
        assert!(app.exec_cmd(&format!(r#"{{"op":"duplicate","ids":[{loft_a}]}}"#), false));
        let loft_b = app.doc.bodies.last().unwrap().id;
        assert!(app.exec_cmd(
            &format!(r#"{{"op":"translate","ids":[{loft_b}],"dx":5.2,"dy":0.0,"dz":0.4}}"#),
            false
        ));
        app.selected_ids = vec![loft_a, loft_b];
        app.eng
            .class_a
            .analyze_selection(&app.doc, &app.selected_ids)
            .expect("cross-body gap check");
        assert!(
            app.eng.class_a.seam_reports[0]
                .report
                .summary
                .max_position_gap
                > 0.2,
            "Offset patch pair must initially have a measurable gap"
        );
        app.eng.class_a.match_continuity = Continuity::G2;
        app.run_action("class_a_match");
        assert!(
            app.eng.class_a.seam_reports[0]
                .report
                .meets_engineering_grade(Continuity::G2),
            "Cross-body Match [B] -> [A] must achieve exact G2 continuity: {:?}",
            app.eng.class_a.seam_reports[0].report.summary
        );

        // 3. Live Multi-Sided xNURBS Continuity Upgrade (G0 -> G2), Ribbon Scaling & Biharmonic Center Optimization
        assert!(app.exec_cmd(
            r#"{"op":"xnurbs_patch","sides":5,"continuity":"G0","bubble":0.5,"tension":0.55}"#,
            false
        ));
        let xn_id = app.doc.bodies.last().unwrap().id;
        assert!(app.exec_cmd(
            &format!(r#"{{"op":"update_multisided","id":{xn_id},"bubble":0.7,"fullness":0.6,"continuity":"G2","tangent_scale":1.2,"optimize":true}}"#),
            false
        ));
        assert!(
            app.doc.last_message.contains("G2=5/5"),
            "msg={}",
            app.doc.last_message
        );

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
        assert!(
            frame.dyn_lines.len() >= 2,
            "Must emit 3D seam continuity overlay + U/V iso-grid lines"
        );
        assert!(
            !frame.dyn_points.is_empty(),
            "Must emit worst-deviation station pin"
        );

        let k_leg = app.eng.active_contour_legend(3).expect("Gaussian K legend");
        assert!(
            k_leg.title.contains("Gaussian") && k_leg.badge.as_ref().unwrap().0.contains("2.50")
        );

        // Verify Class-A diagnostics persist cleanly across .aetherproj v4 save/load
        let v4_bytes = encode_project(&app.doc, &app.cam, &app.named_views, &app.eng);
        let mut reloaded = StudioApp::new_headless();
        reloaded
            .load_project_bytes("ClassAV4", &v4_bytes)
            .expect("reload v4");
        assert!((reloaded.eng.class_a.zebra_freq - 24.0).abs() < 1e-5);
        assert!((reloaded.eng.class_a.zebra_angle_deg - 45.0).abs() < 1e-5);
        assert!((reloaded.eng.class_a.curv_gain - 2.5).abs() < 1e-5);
        assert!((reloaded.eng.class_a.isophote_freq - 18.0).abs() < 1e-5);
        assert!(reloaded.eng.class_a.show_iso_grid);
        assert_eq!(
            reloaded.eng.class_a.comb_metric,
            SeamCombMetric::TangentAngle
        );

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
                app.show_ribbon(&c);
                app.show_inspector(&c);
            });
            assert!(
                !out.shapes.is_empty(),
                "Class-A UI pass must emit shapes cleanly"
            );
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
        assert!(
            !out.shapes.is_empty(),
            "Inspect cockpit with Class-A diagnostics must emit shapes cleanly"
        );
        out.textures_delta.clear();
    }

    #[test]
    fn ui_polish_m12_contrast_responsive_ribbon_inspector_reopen_palette_scrim_empty_states_and_esc_cascade()
     {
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
                app.show_app_bar(&c);
                app.show_ribbon(&c);
                app.show_history_timeline_bar(&c);
                app.show_outliner(&c);
                app.show_inspector(&c);
                app.show_viewport_nav_bar(&c);
                app.show_command_palette(&c);
            });
            assert!(
                !out.shapes.is_empty(),
                "Preset {preset:?} narrow/wide pass must emit shapes"
            );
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
                app.show_ribbon(&c);
                app.show_outliner(&c);
            });
            assert!(
                !out.shapes.is_empty(),
                "Narrow RibbonTab::{tab:?} + empty Outliner must emit shapes"
            );
            out.textures_delta.clear();
        }
    }

    #[test]
    fn formulas_steps_and_design_table() {
        use crate::configs::{BatchExportFormat, ConfigurationTableState};
        use crate::features::{FeatureRecipe, FeatureStatus, ParametricFeature};
        use crate::project_io::encode_project;

        let mut app = StudioApp::new_headless();
        assert!(app.exec_cmd(r#"{"op":"preset","preset":"empty"}"#, true));

        // 1. Build a parametric Box driven by fx Formula Sheet variables (base_w=40, base_d=25, wall_t=2.0)
        assert!(app.exec_cmd(
            r#"{"op":"create_box","w":6.0,"d":4.0,"h":3.0,"x":0,"y":0,"z":0}"#,
            false
        ));
        let box_id = app.doc.bodies.last().unwrap().id;
        app.doc.features[0]
            .bindings
            .insert("w".into(), "base_w * 0.15".into());
        app.doc.features[0]
            .bindings
            .insert("d".into(), "base_d * 0.16".into());
        app.doc.features[0]
            .bindings
            .insert("h".into(), "wall_t * 1.5".into());

        assert!(app.exec_cmd(
            &format!(r#"{{"op":"translate","ids":[{box_id}],"dx":10,"dy":0,"dz":0}}"#),
            false
        ));
        assert!(app.exec_cmd(
            &format!(r#"{{"op":"scale","ids":[{box_id}],"sx":1,"sy":1,"sz":0.5}}"#),
            false
        ));
        let size = |a: &StudioApp| a.doc.bodies[0].cache.aabb_max - a.doc.bodies[0].cache.aabb_min;
        let near = |a: DVec3, x: f64, y: f64, z: f64| (a - DVec3::new(x, y, z)).length() < 1e-9;
        assert_eq!(app.rebuild_parametric_features(), (3, 0));
        assert!(near(size(&app), 6.0, 4.0, 1.5), "{:?}", size(&app));

        // 2. A changed formula or number runs all later steps again
        let set = |a: &mut StudioApp, name: &str, expr: &str| {
            a.eng
                .formulas
                .rows
                .iter_mut()
                .find(|r| r.name == name)
                .unwrap()
                .expr = expr.into();
            a.eng.formulas.recompute();
        };
        set(&mut app, "base_w", "60");
        assert_eq!(app.rebuild_parametric_features(), (3, 0));
        assert!(near(size(&app), 9.0, 4.0, 1.5), "{:?}", size(&app));
        set(&mut app, "base_w", "40");
        app.doc.features[2].recipe.set_number("sz", 2.0);
        assert_eq!(app.rebuild_parametric_features(), (3, 0));
        assert!(near(size(&app), 6.0, 4.0, 6.0), "{:?}", size(&app));

        // Steps are switched off and on, rolled back, and do not take others down with them.
        let last = app.doc.features[2].id;
        app.doc
            .toggle_suppress_feature(last, &app.eng.formulas)
            .unwrap();
        assert_eq!(app.doc.features[2].status, FeatureStatus::Suppressed);
        assert!(near(size(&app), 6.0, 4.0, 3.0));
        app.run_action("undo");
        assert!(!app.doc.features[2].suppressed && near(size(&app), 6.0, 4.0, 6.0));
        assert_eq!(
            app.doc.set_rollback_limit(Some(1), &app.eng.formulas),
            (1, 0)
        );
        assert_eq!(app.doc.features[1].status, FeatureStatus::RolledBack);
        assert!(app.doc.bodies[0].cache.aabb_max.x < 4.0);
        assert_eq!(app.doc.set_rollback_limit(None, &app.eng.formulas), (3, 0));
        let mut broken = ParametricFeature::new(FeatureRecipe::Command(
            r#"{"op":"offset_curve","id":999,"distance":1}"#.into(),
        ));
        broken.id = 999;
        app.doc.features.push(broken);
        assert_eq!(app.rebuild_parametric_features(), (3, 1));
        assert!(app.doc.features[3].status.is_error() && near(size(&app), 6.0, 4.0, 6.0));
        assert_eq!(app.doc.delete_feature(999, &app.eng.formulas), Some((3, 0)));

        // 3. Multi-Variant Design Configurations / Part Family Table (Compact / Default / Heavy-Duty + Suppression)
        let gen_msg = app
            .eng
            .configs
            .generate_three_size_family(&app.eng.formulas);
        assert!(gen_msg.contains("Generated"), "msg={gen_msg}");
        assert_eq!(app.eng.configs.configs.len(), 3);

        // The last step is off in one of them
        let last_step = app.doc.features[2].id;
        let compact_id = app
            .eng
            .configs
            .configs
            .iter()
            .find(|c| c.name == "Compact")
            .unwrap()
            .id;
        let default_id = app
            .eng
            .configs
            .configs
            .iter()
            .find(|c| c.name == "Default")
            .unwrap()
            .id;
        let heavy_id = app
            .eng
            .configs
            .configs
            .iter()
            .find(|c| c.name == "Heavy-Duty")
            .unwrap()
            .id;
        app.eng
            .configs
            .configs
            .iter_mut()
            .find(|c| c.id == compact_id)
            .unwrap()
            .suppressed_features
            .insert(last_step, true);

        app.evaluate_all_configurations();
        let c_compact = app
            .eng
            .configs
            .configs
            .iter()
            .find(|c| c.id == compact_id)
            .unwrap();
        let c_default = app
            .eng
            .configs
            .configs
            .iter()
            .find(|c| c.id == default_id)
            .unwrap();
        let c_heavy = app
            .eng
            .configs
            .configs
            .iter()
            .find(|c| c.id == heavy_id)
            .unwrap();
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
        assert_eq!(
            app.eng.configs.active_config().unwrap().part_number,
            "AETH-100-HD"
        );

        // 4. Design Table CSV Export & Roundtrip Import
        let csv = app
            .eng
            .configs
            .export_csv(&app.eng.formulas, &app.doc.features);
        assert!(
            csv.contains("$base_w") && csv.contains("Heavy-Duty") && csv.contains("AETH-100-SM")
        );
        let mut fresh_cfg = ConfigurationTableState::default();
        fresh_cfg.capture_baseline_formulas(&app.eng.formulas);
        let imported = fresh_cfg.import_csv(&csv).expect("CSV import");
        assert_eq!(imported, 3);
        let imp_compact = fresh_cfg
            .configs
            .iter()
            .find(|c| c.name == "Compact")
            .unwrap();
        assert_eq!(imp_compact.suppressed_features.get(&last_step), Some(&true));

        // 5. Batch Export All Configurations (STEP AP242 & Binary STL)
        let batch_dir = std::env::temp_dir().join("aether_m13_batch_configs_test");
        let _ = std::fs::remove_dir_all(&batch_dir);
        let (n_step, step_files) = app
            .eng
            .configs
            .batch_export_to_dir(
                &batch_dir,
                BatchExportFormat::StepAp242,
                &mut app.doc,
                &mut app.eng.formulas,
            )
            .expect("batch STEP export");
        assert_eq!(n_step, 3, "Expected 3 STEP files: {step_files:?}");
        let (n_stl, stl_files) = app
            .eng
            .configs
            .batch_export_to_dir(
                &batch_dir,
                BatchExportFormat::BinaryStl,
                &mut app.doc,
                &mut app.eng.formulas,
            )
            .expect("batch STL export");
        assert_eq!(n_stl, 3, "Expected 3 STL files: {stl_files:?}");
        assert_eq!(
            app.eng.configs.active_id, heavy_id,
            "Batch export must restore active config"
        );
        let _ = std::fs::remove_dir_all(&batch_dir);

        // 6. .aetherproj round trip keeps the steps and the Configurations Table
        let bytes = encode_project(&app.doc, &app.cam, &app.named_views, &app.eng);
        let mut reloaded = StudioApp::new_headless();
        reloaded
            .load_project_bytes("Configs", &bytes)
            .expect("decode with the configurations");
        assert_eq!(reloaded.eng.configs.configs.len(), 3);
        assert_eq!(reloaded.eng.configs.active_id, heavy_id);
        assert_eq!(
            reloaded.doc.features[0].bindings,
            app.doc.features[0].bindings
        );
        set(&mut reloaded, "base_d", "50");
        assert_eq!(reloaded.rebuild_parametric_features(), (3, 0));
        assert!((size(&reloaded).y - 8.0).abs() < 1e-9);

        // 7. Headless egui pass across Design Table window, Browser Features Config switcher, Feature Editor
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
                app.show_ribbon(&c);
                app.show_outliner(&c);
                app.show_inspector(&c);
                app.show_engineering_windows(&c);
            });
            assert!(
                !out.shapes.is_empty(),
                "Milestone 13 UI pass ({preset:?}) must emit shapes cleanly"
            );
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
            .expect("an object with faces")
            .id;
        app.select_mode = SelectMode::Body;
        app.select_body(body_id, false);

        app.gizmo_mode = GizmoMode::Universal;
        let univ = app.active_gizmo_handles();
        assert_eq!(
            univ.len(),
            9,
            "Universal gizmo must expose 3 arrows + 3 planes + 3 rotate arcs"
        );
        assert!(
            univ.iter()
                .any(|h| matches!(h.kind, GizmoKind::TranslateAxis))
        );
        assert!(
            univ.iter()
                .any(|h| matches!(h.kind, GizmoKind::TranslatePlane { .. }))
        );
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
        assert_eq!(
            app.active_gizmo_handles().len(),
            6,
            "Translate mode: 3 axes + 3 planes"
        );

        app.gizmo_mode = GizmoMode::Rotate;
        let rot_handles = app.active_gizmo_handles();
        assert_eq!(rot_handles.len(), 3, "Rotate mode: 3 full rings");
        assert!(rot_handles.iter().all(|h| matches!(
            h.kind,
            GizmoKind::RotateRing { start_rad, end_rad, .. } if (end_rad - start_rad) > 6.0
        )));

        app.gizmo_mode = GizmoMode::Scale;
        let scl_handles = app.active_gizmo_handles();
        assert_eq!(
            scl_handles.len(),
            4,
            "Scale mode: 3 axis cubes + 1 uniform diamond"
        );
        assert!(
            scl_handles
                .iter()
                .any(|h| matches!(h.kind, GizmoKind::ScaleUniform { .. }))
        );

        // Uniform scale diamond must be pickable at projected origin
        let uni_h = scl_handles
            .iter()
            .find(|h| matches!(h.kind, GizmoKind::ScaleUniform { .. }))
            .unwrap();
        let (sp_center, _) = project_to_screen(uni_h.origin, &app.last_vp, rect).unwrap();
        let picked_uni = pick_gizmo(&scl_handles, &app.last_vp, rect, sp_center);
        assert_eq!(picked_uni.as_ref().map(|h| h.axis_name), Some("Scale XYZ"));

        app.gizmo_mode = GizmoMode::Off;
        assert!(
            app.active_gizmo_handles().is_empty(),
            "Off mode hides body transform gizmos"
        );

        // 2. Click-Gizmo-to-Type launches pre-locked Modal with numeric focus
        app.gizmo_mode = GizmoMode::Universal;
        let xy_handle = app
            .active_gizmo_handles()
            .into_iter()
            .find(|h| h.axis_name == "XY")
            .expect("XY planar handle");
        app.start_modal_from_gizmo_handle(&xy_handle);
        assert!(app.modal.as_ref().is_some_and(|m| m.focus_num
            && matches!(
                m.kind,
                ModalKind::Move {
                    axis: ModalAxis::Xy,
                    ..
                }
            )));
        app.cancel_modal(true);

        let rotz_handle = app
            .active_gizmo_handles()
            .into_iter()
            .find(|h| h.axis_name == "Rot Z")
            .expect("Rot Z ring handle");
        app.start_modal_from_gizmo_handle(&rotz_handle);
        assert!(app.modal.as_ref().is_some_and(|m| m.focus_num
            && matches!(
                m.kind,
                ModalKind::Rotate {
                    axis: ModalAxis::Z,
                    ..
                }
            )));
        app.cancel_modal(true);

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
        app.confirm_live_command();
        assert_eq!(app.doc.bodies.len(), before_cnt + 1);
        let box2 = app.doc.bodies.last().unwrap().clone();
        let vtx_target = box2.cache.edges_meta[0].start();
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
        assert!((snapped.pos - vtx_target).length() < 1e-9);
        assert_eq!(snapped.kind, crate::measure::MeasureSnapKind::Vertex);
        // While the next one follows the cursor:
        app.open_tool(CreateTool::Box);
        assert!(app.place_on_canvas);
        app.active_snap_pt = Some(snapped);

        // Escape cascade clears place_on_canvas + create_tool + active_snap_pt
        app.handle_escape_cascade();
        assert!(app.create_tool.is_none());
        assert!(!app.place_on_canvas);
        assert!(app.active_snap_pt.is_none());

        // 5. Build ViewportFrame with live RotateRing drag sweep wedge & verify dynamic geometry
        app.gizmo_mode = GizmoMode::Universal;
        app.select_body(body_id, false);
        let rot_h = app
            .active_gizmo_handles()
            .into_iter()
            .find(|h| h.axis_name == "Rot Z")
            .unwrap();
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
        assert!(
            !frame.dyn_lines.is_empty(),
            "Universal gizmo + rotation arc wedge must emit 3D line batches"
        );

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
            assert!(
                !app.has_contextual_action_bar(),
                "Snap popover must auto-hide contextual bar"
            );
            let mut out_c = ctx.run_ui(input.clone(), |ui| {
                let c = ui.ctx().clone();
                app.show_top_popovers(&c);
                app.show_viewport_nav_bar(&c);
            });
            assert!(!out_c.shapes.is_empty());
            out_c.textures_delta.clear();
            app.open_popover = None;

            // Pass D: Active Modal -> Quick Preset Chips in Command Assist + Live Modal Strip
            app.selected_ids = vec![body_id];
            app.start_modal_scale();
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

            // Pass E: Generous & User-Resized Floating Side Panels (Browser Scene/Features/Assets + Inspector)
            app.inspector_pinned = true;
            app.ol_height = Some(620.0);
            app.ol_width = Some(300.0);
            app.insp_height = Some(540.0);
            app.insp_width = Some(320.0);
            for tab in [
                OutlinerTab::Scene,
                OutlinerTab::Features,
                OutlinerTab::Assets,
            ] {
                app.ol_tab = tab;
                let mut out_e = ctx.run_ui(
                    egui::RawInput {
                        screen_rect: Some(rect),
                        ..Default::default()
                    },
                    |ui| {
                        let c = ui.ctx().clone();
                        app.show_app_bar(&c);
                        app.show_outliner(&c);
                        app.show_inspector(&c);
                    },
                );
                assert!(
                    !out_e.shapes.is_empty(),
                    "Resized side panels ({tab:?}, {preset:?}) must render cleanly"
                );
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
        run_vp_frame(
            &mut app,
            vec![egui::Event::PointerMoved(Pos2::new(200.0, 200.0))],
        );
        run_vp_frame(
            &mut app,
            vec![egui::Event::PointerButton {
                pos: Pos2::new(200.0, 200.0),
                button: egui::PointerButton::Primary,
                pressed: true,
                modifiers: egui::Modifiers::NONE,
            }],
        );
        run_vp_frame(
            &mut app,
            vec![egui::Event::PointerMoved(Pos2::new(340.0, 320.0))],
        );
        assert!(
            app.marquee_drag.is_some(),
            "LMB drag on canvas must start marquee box selection"
        );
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
        run_vp_frame(
            &mut app,
            vec![egui::Event::PointerMoved(Pos2::new(500.0, 400.0))],
        );
        run_vp_frame(
            &mut app,
            vec![egui::Event::PointerButton {
                pos: Pos2::new(500.0, 400.0),
                button: egui::PointerButton::Middle,
                pressed: true,
                modifiers: egui::Modifiers::NONE,
            }],
        );
        run_vp_frame(
            &mut app,
            vec![egui::Event::PointerMoved(Pos2::new(620.0, 430.0))],
        );
        assert!(
            (app.cam.yaw - yaw_before).abs() > 0.05,
            "MMB drag must orbit the 3D camera directly"
        );
    }

    #[test]
    fn milestone16_3d_subelement_marquee_edges_faces_and_cvs() {
        let mut app = StudioApp::new_headless();
        assert!(app.exec_cmd(r#"{"op":"preset","preset":"empty"}"#, false));
        assert!(app.exec_cmd(
            r#"{"op":"create_box","w":4.0,"d":4.0,"h":2.0,"x":0,"y":0,"z":0}"#,
            true
        ));
        let box_id = app.doc.bodies.last().unwrap().id;
        let rect = Rect::from_min_size(Pos2::ZERO, Vec2::new(1280.0, 800.0));
        app.last_viewport_rect = rect;
        app.cam.frame_scene(&app.doc, &[box_id]);
        app.cam.dist = 14.0;
        app.last_vp = app.cam.view_proj(rect.width() / rect.height());

        // 1. Edge Mode (2): Full Window Marquee selects all 12 edges
        app.select_mode = SelectMode::Edge;
        app.apply_3d_marquee_selection(
            rect,
            Pos2::new(20.0, 20.0),
            Pos2::new(1260.0, 780.0),
            false,
        );
        let pe = app
            .picked_edges
            .clone()
            .expect("Window marquee must select edges in Edge mode");
        assert_eq!(pe.body_id, box_id);
        assert_eq!(
            pe.edge_indices.len(),
            12,
            "Full window marquee over box must pick all 12 edges"
        );

        // Tight Crossing (R->L) marquee over one specific edge midpoint selects >= 1 edge
        let edge0 = app.doc.bodies[0].cache.edges_meta[0].clone();
        let (mid_sp, _) = project_to_screen(edge0.middle(), &app.last_vp, rect).unwrap();
        app.apply_3d_marquee_selection(
            rect,
            Pos2::new(mid_sp.x + 12.0, mid_sp.y - 12.0),
            Pos2::new(mid_sp.x - 12.0, mid_sp.y + 12.0),
            false,
        );
        let pe_cross = app
            .picked_edges
            .clone()
            .expect("Crossing marquee over edge midpoint must match");
        assert!(pe_cross.edge_indices.contains(&edge0.edge_index));

        // Shift additive marquee merges additional edge(s)
        let edge1 = app.doc.bodies[0].cache.edges_meta[1].clone();
        let (mid1, _) = project_to_screen(edge1.middle(), &app.last_vp, rect).unwrap();
        app.apply_3d_marquee_selection(
            rect,
            Pos2::new(mid1.x + 12.0, mid1.y - 12.0),
            Pos2::new(mid1.x - 12.0, mid1.y + 12.0),
            true,
        );
        let pe_merged = app.picked_edges.clone().unwrap();
        assert!(pe_merged.edge_indices.contains(&edge0.edge_index));
        assert!(pe_merged.edge_indices.contains(&edge1.edge_index));

        // They become curves.
        app.run_action("extract_edge_curve");
        assert!(!app.toast_err, "{}", app.toast);

        // 2. Face Mode (3): Window marquee selects multiple faces into PickedFace
        assert!(app.exec_cmd(r#"{"op":"preset","preset":"empty"}"#, false));
        assert!(app.exec_cmd(
            r#"{"op":"create_box","w":4.0,"d":4.0,"h":3.0,"x":0,"y":0,"z":0}"#,
            true
        ));
        let box2_id = app.doc.bodies.last().unwrap().id;
        app.cam.frame_scene(&app.doc, &[box2_id]);
        app.cam.dist = 14.0;
        app.last_vp = app.cam.view_proj(rect.width() / rect.height());
        app.select_mode = SelectMode::Face;
        app.apply_3d_marquee_selection(
            rect,
            Pos2::new(20.0, 20.0),
            Pos2::new(1260.0, 780.0),
            false,
        );
        let pf = app
            .picked_face
            .clone()
            .expect("Window marquee must select faces in Face mode");
        assert_eq!(pf.body_id, box2_id);
        assert_eq!(
            pf.len(),
            6,
            "Full window marquee over box must capture all 6 planar faces"
        );

        // 3. CV Mode (1): Marquee selects multiple NURBS Curve CVs + moves all of them together!
        assert!(app.exec_cmd(r#"{"op":"preset","preset":"empty"}"#, false));
        assert!(app.exec_cmd(
            r#"{"op":"create_curve","kind":"spline","len":5.0,"amp":1.0}"#,
            true
        ));
        let cv_body_id = app.doc.bodies.last().unwrap().id;
        let orig_cvs = app.doc.bodies.last().unwrap().cache.cv_points.clone();
        assert!(orig_cvs.len() >= 3);
        app.cam.frame_scene(&app.doc, &[cv_body_id]);
        app.last_vp = app.cam.view_proj(rect.width() / rect.height());
        app.select_mode = SelectMode::Cv;
        app.apply_3d_marquee_selection(
            rect,
            Pos2::new(20.0, 20.0),
            Pos2::new(1260.0, 780.0),
            false,
        );
        let pcv = app
            .picked_cv
            .clone()
            .expect("Window marquee must select CVs in CV mode");
        assert_eq!(pcv.body_id, cv_body_id);
        assert_eq!(
            pcv.len(),
            orig_cvs.len(),
            "Window marquee must select all curve CVs"
        );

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
    fn milestone_18_pbr_materials_draggable_section_caps_and_real_world_step() {
        use crate::document::PbrMaterialPreset;
        use crate::project_io::encode_project;
        use crate::workbenches::compute_live_section_data;

        let mut app = StudioApp::new_headless();
        assert!(app.exec_cmd(r#"{"op":"preset","preset":"empty"}"#, false));
        assert!(app.exec_cmd(
            r#"{"op":"create_box","w":4.0,"d":4.0,"h":4.0,"x":0,"y":0,"z":0}"#,
            false
        ));
        let box_id = app.doc.bodies.last().unwrap().id;
        assert!(app.exec_cmd(
            r#"{"op":"create_box","w":2.0,"d":2.0,"h":2.0,"x":6,"y":0,"z":0}"#,
            false
        ));
        let glass_id = app.doc.bodies.last().unwrap().id;

        // 1. Per-Body PBR Material Library + Command Palette + Viewport Draw Params + .aetherproj v4 Round-Trip
        assert!(app.exec_cmd(
            &format!(r#"{{"op":"set_material","id":{box_id},"material":"polished_brass"}}"#),
            false,
        ));
        app.select_body(glass_id, false);
        app.run_action("mat_clear_glass");
        assert_eq!(
            app.doc
                .bodies
                .iter()
                .find(|b| b.id == box_id)
                .unwrap()
                .material,
            PbrMaterialPreset::PolishedBrass
        );
        assert_eq!(
            app.doc
                .bodies
                .iter()
                .find(|b| b.id == glass_id)
                .unwrap()
                .material,
            PbrMaterialPreset::ClearGlass
        );

        let test_rect = Rect::from_min_size(Pos2::ZERO, Vec2::new(1280.0, 720.0));
        let frame_pbr = app.build_viewport_frame(test_rect);
        let cmd_brass = frame_pbr.bodies.iter().find(|b| b.id == box_id).unwrap();
        let cmd_glass = frame_pbr.bodies.iter().find(|b| b.id == glass_id).unwrap();
        assert!(
            cmd_brass.pbr_params[0] > 0.90,
            "Polished Brass must have metallic > 0.90"
        );
        assert!(
            cmd_glass.alpha < 0.50,
            "Optical Glass must route to translucent alpha blend pass"
        );

        let proj_bytes = encode_project(&app.doc, &app.cam, &app.named_views, &app.eng);
        let mut reloaded = StudioApp::new_headless();
        reloaded
            .load_project_bytes("pbr_test", &proj_bytes)
            .expect("reload v4 project with PBR materials");
        assert_eq!(
            reloaded
                .doc
                .bodies
                .iter()
                .find(|b| b.id == box_id)
                .unwrap()
                .material,
            PbrMaterialPreset::PolishedBrass
        );
        assert_eq!(
            reloaded
                .doc
                .bodies
                .iter()
                .find(|b| b.id == glass_id)
                .unwrap()
                .material,
            PbrMaterialPreset::ClearGlass
        );

        // 2. Cross-section caps, open where the object is hollow + Draggable Section Plane Handle
        assert!(app.exec_cmd(r#"{"op":"preset","preset":"empty"}"#, false));
        assert!(app.exec_cmd(
            r#"{"op":"create_box","w":4.0,"d":4.0,"h":4.0,"x":0,"y":0,"z":0}"#,
            false
        ));
        // A smaller box that is turned inside out makes it hollow.
        assert!(app.exec_cmd(
            r#"{"op":"create_box","w":3.0,"d":3.0,"h":3.0,"x":0,"y":0,"z":0.5}"#,
            false
        ));
        let inner = app.doc.bodies.pop().unwrap().kind;
        let (BodyKind::Surfaces { faces }, BodyKind::Surfaces { faces: inner }) =
            (&mut app.doc.bodies[0].kind, inner)
        else {
            panic!("boxes are surfaces")
        };
        faces.extend(inner.iter().map(|f| f.reversed()));
        app.doc.bodies[0].cache = crate::body::build_display_cache(&app.doc.bodies[0].kind);

        let sec = compute_live_section_data(&app.doc, &mut Default::default(), 3, 2.0, 1.0);
        assert!(
            !sec.contour_segs.is_empty(),
            "Section must produce contour segments"
        );
        assert!(
            !sec.cap_tris.is_empty(),
            "Section must triangulate solid cross-section caps"
        );
        assert!(
            !sec.hatch_segs.is_empty(),
            "Section must emit 45° ANSI hatch segments"
        );
        let cap_tri_area: f64 = sec
            .cap_tris
            .iter()
            .map(|t| {
                0.5 * (t.positions[1] - t.positions[0])
                    .cross(t.positions[2] - t.positions[0])
                    .length()
            })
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
        assert!(
            !frame_sec.dyn_color_tris.is_empty(),
            "ViewportFrame must contain solid cross-section cap triangles"
        );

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
        assert!(
            msg.contains("in→mm"),
            "Status message must note unit conversion: {msg}"
        );
        let imported = app.doc.bodies.last().unwrap();
        assert!(
            matches!(&imported.kind, BodyKind::Surfaces { faces } if faces.len() == 3),
            "the faces of the solid are one object"
        );
        let dims = imported.cache.aabb_max - imported.cache.aabb_min;
        assert!(
            (dims.x - 25.4).abs() < 0.5 && (dims.z - 50.8).abs() < 0.5,
            "Inch cylinder must import at 25.4 x 25.4 x 50.8 mm, got {dims:?}"
        );
    }
}
