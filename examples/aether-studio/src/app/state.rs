//! The state of the application.

use std::collections::HashSet;
use std::sync::Arc;
use std::time::{Duration, Instant};

use eframe::egui::{Pos2, Rect, Vec2};
use kernel_geom::ParametricCurve;
use kernel_math::DVec3;

use crate::analysis::inspect::EngineeringState;
use crate::app::options::{CreateTool, ToolParams};
use crate::app::preferences::StudioPrefs;
use crate::app::run::FailFlash;
use crate::app::tabs::DocumentTab;
use crate::app::workbench::ActiveWorkbench;
use crate::document::state::StudioDoc;
use crate::io::project::NamedCameraView;
use crate::objects::kind::BodyKind;
use crate::render::callback::init_viewport_renderer;
use crate::render::uploads::{BodyUpload, build_doc_uploads};
use crate::selection::gizmo::GizmoDrag;
use crate::selection::gizmo_pick::GizmoMode;
use crate::selection::modal::ModalOp;
use crate::selection::state::{PickedCv, PickedEdges, PickedFace, SelectMode};
use crate::ui::navigator::NavWidgetMode;
use crate::ui::ribbon::tabs::RibbonTab;
use crate::ui::theme::{
    StudioTheme, ThemeMode, ThemePreset, apply_studio_preset, install_studio_fonts,
};
use crate::view::caliper::MeasureToolState;
use crate::view::camera::Camera;
use crate::view::matrix::{MAT4_IDENTITY, Mat4};
use crate::view::plane::ConstructionPlane;
use crate::view::snap::{MeasurePoint, SnapSettings};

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

/// Complete native `wgpu` + `egui` Aether Studio CAD application.
#[derive(Debug)]
pub struct StudioApp {
    pub doc: StudioDoc,
    pub doc_rev: u64,
    pub(crate) section_meshes: crate::analysis::section::SectionMeshes,
    pub live_preview: crate::tools::preview::LivePreview,
    pub live: crate::tools::live::LiveCommand,
    pub(crate) trim_pieces: crate::tools::trim_surface::TrimPieces,
    /// The step of the history that the surface tool in `create_tool` is changing.
    pub tool_feature: Option<u64>,
    pub held_pie: Option<crate::tools::pies::HeldPie>,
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
    pub drawn: crate::tools::draw::Drawn,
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
            trim_pieces: Default::default(),
            live: Default::default(),
            tool_feature: None,
            held_pie: None,
            pivot_mode: 0,
            pivot_custom: None,
            pivot_picking: false,
            snap_switched: false,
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
}
