//! Workspace Management for Aether Studio (`#![forbid(unsafe_code)]`, pure `std`):
//! - Multi-Document Tab snapshots (`DocumentTab`) so users can keep multiple CAD parts/assemblies
//!   open simultaneously with independent undo history, cameras, selections, and workbenches.
//! - Zero-dependency Persistent User Preferences (`StudioPrefs`: theme preset, units, nav mode,
//!   and recent CAD/mesh file paths).
//! - Unified Drag-and-Drop & Recent-File CAD/Mesh Importer (`.aetherb`, `.step`, `.igs`, `.obj`, `.ply`).

use std::path::{Path, PathBuf};

use eframe::egui::{self, Align2, Color32, CornerRadius, Frame, Margin, RichText, Stroke, Vec2};

use crate::app::{ConstructionPlane, SelectMode, StudioApp};
use crate::camera::Camera;
use crate::document::StudioDoc;
use crate::project_io::{NamedCameraView, decode_project_bytes, encode_project_v4_bytes};
use crate::ribbon::RibbonTab;
use crate::theme::{ORANGE, RED, StudioTheme, ThemeMode, ThemePreset, accent_button, card_header_band};
use crate::widgets::NavWidgetMode;
use crate::workbenches::{ActiveWorkbench, EngineeringState, LengthUnit};

/// Suspended state of an inactive CAD document tab in Aether Studio.
#[derive(Debug)]
pub struct DocumentTab {
    pub id: u64,
    pub title: String,
    pub preset_name: String,
    pub file_path: Option<String>,
    pub doc: StudioDoc,
    pub cam: Camera,
    pub select_mode: SelectMode,
    pub selected_ids: Vec<u64>,
    pub cplane: Option<ConstructionPlane>,
    pub named_views: Vec<NamedCameraView>,
    pub eng: EngineeringState,
    pub ribbon_tab: RibbonTab,
}

/// Persistent desktop user preferences serialized via zero-dependency `key=value` lines.
#[derive(Debug, Clone, PartialEq)]
pub struct StudioPrefs {
    pub theme_preset: ThemePreset,
    pub unit: LengthUnit,
    pub nav_mode: NavWidgetMode,
    pub recent_files: Vec<String>,
    /// `Q`, `W`, `E` move, turn and scale, and `1`, `2`, `3` lock an axis, as in Skeema.
    pub skeema_keys: bool,
    /// Arrangement of the command dialogs.
    pub commands: crate::live_command::CommandPrefs,
}

impl Default for StudioPrefs {
    fn default() -> Self {
        Self {
            theme_preset: ThemePreset::DarkSlate,
            unit: LengthUnit::Mm,
            nav_mode: NavWidgetMode::Cube,
            recent_files: Vec::new(),
            skeema_keys: false,
            commands: Default::default(),
        }
    }
}

impl StudioPrefs {
    /// Returns the OS-appropriate config file path (`%LOCALAPPDATA%/AetherStudio/prefs.cfg` on Windows).
    pub fn default_path() -> Option<PathBuf> {
        #[cfg(target_os = "windows")]
        let base = std::env::var_os("LOCALAPPDATA")
            .or_else(|| std::env::var_os("APPDATA"))
            .map(PathBuf::from);
        #[cfg(not(target_os = "windows"))]
        let base = std::env::var_os("XDG_CONFIG_HOME")
            .map(PathBuf::from)
            .or_else(|| std::env::var_os("HOME").map(|h| PathBuf::from(h).join(".config")));
        base.map(|b| b.join("AetherStudio").join("prefs.cfg"))
    }

    pub fn load_default() -> Self {
        let Some(path) = Self::default_path() else {
            return Self::default();
        };
        match std::fs::read_to_string(path) {
            Ok(text) => Self::from_text(&text),
            Err(_) => Self::default(),
        }
    }

    pub fn save_default(&self) {
        let Some(path) = Self::default_path() else {
            return;
        };
        if let Some(parent) = path.parent() {
            let _ = std::fs::create_dir_all(parent);
        }
        let _ = std::fs::write(path, self.to_text());
    }

    pub fn record_recent(&mut self, path: &str) {
        let trimmed = path.trim();
        if trimmed.is_empty() {
            return;
        }
        self.recent_files.retain(|p| p != trimmed);
        self.recent_files.insert(0, trimmed.to_string());
        self.recent_files.truncate(8);
    }

    pub fn to_text(&self) -> String {
        let theme_s = match self.theme_preset {
            ThemePreset::DarkSlate => "DarkSlate",
            ThemePreset::DaylightStudio => "DaylightStudio",
            ThemePreset::Graphite => "Graphite",
            ThemePreset::Blueprint => "Blueprint",
        };
        let unit_s = self.unit.suffix();
        let nav_s = match self.nav_mode {
            NavWidgetMode::Cube => "Cube",
            NavWidgetMode::Compass => "Compass",
        };
        let mut out = format!("theme={theme_s}\nunit={unit_s}\nnav={nav_s}\n");
        for rf in &self.recent_files {
            if !rf.contains('\n') && !rf.contains('\r') {
                out.push_str("recent=");
                out.push_str(rf);
                out.push('\n');
            }
        }
        if self.skeema_keys {
            out += "keys=Skeema\n";
        }
        out += &self.commands.to_lines();
        out
    }

    pub fn from_text(text: &str) -> Self {
        let mut prefs = Self::default();
        for line in text.lines() {
            let Some((k, v)) = line.split_once('=') else {
                continue;
            };
            let v = v.trim();
            match k.trim() {
                "theme" => {
                    prefs.theme_preset = match v {
                        "DaylightStudio" => ThemePreset::DaylightStudio,
                        "Graphite" => ThemePreset::Graphite,
                        "Blueprint" => ThemePreset::Blueprint,
                        _ => ThemePreset::DarkSlate,
                    };
                }
                "unit" => {
                    prefs.unit = match v {
                        "cm" => LengthUnit::Cm,
                        "m" => LengthUnit::M,
                        "in" => LengthUnit::Inch,
                        _ => LengthUnit::Mm,
                    };
                }
                "nav" => {
                    prefs.nav_mode = match v {
                        "Compass" => NavWidgetMode::Compass,
                        _ => NavWidgetMode::Cube,
                    };
                }
                "recent"
                    if !v.is_empty()
                        && prefs.recent_files.len() < 8
                        && !prefs.recent_files.iter().any(|r| r == v) =>
                {
                    prefs.recent_files.push(v.to_string());
                }
                "keys" => prefs.skeema_keys = v == "Skeema",
                k if k.starts_with("cmd.") => prefs.commands.read_line(k, v),
                _ => {}
            }
        }
        prefs
    }
}

/// Summary descriptor for rendering one tab pill in the App Bar without borrowing `StudioApp`.
#[derive(Debug, Clone)]
pub struct TabSummary {
    pub id: u64,
    pub title: String,
    pub dirty: bool,
    pub body_count: usize,
    pub active: bool,
}

impl StudioApp {
    /// Returns ordered summaries of all open document tabs for the App Bar tab strip.
    pub fn tab_summaries(&self) -> Vec<TabSummary> {
        self.tab_order
            .iter()
            .filter_map(|&id| {
                if id == self.active_tab_id {
                    Some(TabSummary {
                        id,
                        title: self.active_tab_title.clone(),
                        dirty: self.doc.undo_depth() > 0,
                        body_count: self.doc.bodies.len(),
                        active: true,
                    })
                } else {
                    self.bg_tabs.iter().find(|t| t.id == id).map(|t| TabSummary {
                        id: t.id,
                        title: t.title.clone(),
                        dirty: t.doc.undo_depth() > 0,
                        body_count: t.doc.bodies.len(),
                        active: false,
                    })
                }
            })
            .collect()
    }

    fn take_active_tab(&mut self) -> DocumentTab {
        DocumentTab {
            id: self.active_tab_id,
            title: std::mem::take(&mut self.active_tab_title),
            preset_name: std::mem::take(&mut self.preset_name),
            file_path: self.active_file_path.take(),
            doc: std::mem::take(&mut self.doc),
            cam: std::mem::take(&mut self.cam),
            select_mode: self.select_mode,
            selected_ids: std::mem::take(&mut self.selected_ids),
            cplane: self.cplane.take(),
            named_views: std::mem::take(&mut self.named_views),
            eng: std::mem::take(&mut self.eng),
            ribbon_tab: self.ribbon_tab,
        }
    }

    fn restore_tab(&mut self, tab: DocumentTab) {
        self.active_tab_id = tab.id;
        self.active_tab_title = tab.title;
        self.preset_name = tab.preset_name;
        self.active_file_path = tab.file_path;
        self.doc = tab.doc;
        self.cam = tab.cam;
        self.select_mode = tab.select_mode;
        self.selected_ids = tab.selected_ids;
        self.cplane = tab.cplane;
        self.named_views = tab.named_views;
        self.eng = tab.eng;
        self.ribbon_tab = tab.ribbon_tab;
        self.picked_cv = None;
        self.picked_face = None;
        self.picked_edges = None;
        self.create_tool = None;
        self.editing_feature_id = None;
        self.modal = None;
        self.open_popover = None;
        self.open_ribbon_group = None;
        self.context_menu_pos = None;
        self.renaming_body_id = None;
        self.sync_doc_changed();
    }

    /// Opens a fresh empty CAD document in a new tab and activates it.
    pub fn new_document_tab(&mut self, preset: &str) {
        let prev = self.take_active_tab();
        self.bg_tabs.push(prev);

        let new_id = self.next_tab_id;
        self.next_tab_id += 1;
        self.tab_order.push(new_id);

        let mut doc = StudioDoc::new();
        let _ = doc.load_preset(preset);
        doc.clear_history();
        let mut cam = Camera::default();
        cam.frame_scene(&doc, &[]);

        let title = if preset == "empty" {
            format!("Part {new_id}")
        } else {
            format!("Part {new_id} ({preset})")
        };

        let fresh = DocumentTab {
            id: new_id,
            title,
            preset_name: preset.to_string(),
            file_path: None,
            doc,
            cam,
            select_mode: SelectMode::Body,
            selected_ids: Vec::new(),
            cplane: None,
            named_views: Vec::new(),
            eng: EngineeringState::default(),
            ribbon_tab: RibbonTab::Model,
        };
        self.restore_tab(fresh);
        self.set_toast(format!("Opened new tab '{}'", self.active_tab_title), false);
    }

    /// Switches cleanly to an existing open document tab by ID.
    pub fn switch_to_tab(&mut self, id: u64) {
        if id == self.active_tab_id {
            return;
        }
        let Some(pos) = self.bg_tabs.iter().position(|t| t.id == id) else {
            return;
        };
        let target = self.bg_tabs.remove(pos);
        let prev = self.take_active_tab();
        self.bg_tabs.push(prev);
        self.restore_tab(target);
        self.set_toast(format!("Switched to '{}'", self.active_tab_title), false);
    }

    /// Requests closing a document tab: closes immediately if clean, or opens an unsaved-changes
    /// confirmation modal if the tab has uncommitted modeling edits (`undo_depth > 0`).
    pub fn request_close_tab(&mut self, id: u64) {
        let is_dirty = if id == self.active_tab_id {
            self.doc.undo_depth() > 0
        } else {
            self.bg_tabs
                .iter()
                .find(|t| t.id == id)
                .is_some_and(|t| t.doc.undo_depth() > 0)
        };
        if is_dirty {
            self.pending_close_tab = Some(id);
        } else {
            self.close_tab(id);
        }
    }

    /// Renders a centered unsaved-changes confirmation modal when closing a modified document tab.
    pub fn show_close_tab_confirm_modal(&mut self, ctx: &egui::Context) {
        let Some(tid) = self.pending_close_tab else {
            return;
        };
        if ctx.input(|i| i.key_pressed(egui::Key::Escape)) {
            self.pending_close_tab = None;
            return;
        }
        let (title, body_count) = if tid == self.active_tab_id {
            (self.active_tab_title.clone(), self.doc.bodies.len())
        } else if let Some(t) = self.bg_tabs.iter().find(|t| t.id == tid) {
            (t.title.clone(), t.doc.bodies.len())
        } else {
            self.pending_close_tab = None;
            return;
        };

        let theme = self.theme();
        let mut do_save = false;
        let mut do_discard = false;
        let mut do_cancel = false;

        let scrim_col = match theme.mode {
            ThemeMode::Dark => Color32::from_black_alpha(115),
            ThemeMode::Light => Color32::from_black_alpha(52),
        };
        ctx.layer_painter(egui::LayerId::new(
            egui::Order::Foreground,
            egui::Id::unique("aether_close_tab_scrim"),
        ))
        .rect_filled(ctx.content_rect(), CornerRadius::ZERO, scrim_col);

        egui::Area::new(egui::Id::unique("aether_close_tab_confirm"))
            .anchor(Align2::CENTER_CENTER, Vec2::ZERO)
            .order(egui::Order::Foreground)
            .show(ctx, |ui| {
                theme.modal_frame(12).show(ui, |ui| {
                    ui.set_width(368.0);
                    card_header_band(ui, &theme, "Unsaved Changes", Some(("MODIFIED", ORANGE)));
                    ui.add_space(6.0);
                    ui.label(
                        RichText::new(format!(
                            "Document '{title}' ({body_count} bodies) has unsaved edits. Save before closing?"
                        ))
                        .size(11.0)
                        .color(theme.text),
                    );
                    ui.add_space(10.0);
                    let red_ink = theme.readable_accent(RED);
                    ui.columns(3, |c| {
                        if accent_button(&mut c[0], "Save Project…", theme.accent, theme.accent_ink).clicked() {
                            do_save = true;
                        }
                        if accent_button(
                            &mut c[1],
                            "Discard & Close",
                            Color32::from_rgba_unmultiplied(red_ink.r(), red_ink.g(), red_ink.b(), 30),
                            red_ink,
                        )
                        .clicked()
                        {
                            do_discard = true;
                        }
                        if accent_button(&mut c[2], "Cancel", theme.control_fill, theme.text).clicked() {
                            do_cancel = true;
                        }
                    });
                });
            });

        if do_cancel {
            self.pending_close_tab = None;
        } else if do_discard {
            self.pending_close_tab = None;
            self.close_tab(tid);
        } else if do_save {
            self.pending_close_tab = None;
            if tid != self.active_tab_id {
                self.switch_to_tab(tid);
            }
            self.save_project_quick();
        }
    }

    /// Closes an open document tab (resets to a fresh empty part if it is the last open tab).
    pub fn close_tab(&mut self, id: u64) {
        if self.tab_order.len() <= 1 {
            self.preset_name = "empty".into();
            self.active_tab_title = "Part 1".into();
            self.active_file_path = None;
            let _ = self.doc.load_preset("empty");
            self.doc.clear_history();
            self.clear_selection();
            self.sync_doc_changed();
            self.set_toast("Cleared workspace to empty part", false);
            return;
        }
        let Some(ord_idx) = self.tab_order.iter().position(|&tid| tid == id) else {
            return;
        };
        self.tab_order.remove(ord_idx);
        if id == self.active_tab_id {
            let next_idx = ord_idx.min(self.tab_order.len() - 1);
            let next_id = self.tab_order[next_idx];
            if let Some(pos) = self.bg_tabs.iter().position(|t| t.id == next_id) {
                let target = self.bg_tabs.remove(pos);
                self.restore_tab(target);
            }
        } else {
            self.bg_tabs.retain(|t| t.id != id);
        }
    }

    /// Saves current theme, unit, nav mode & recent files to OS user preferences.
    pub fn persist_prefs(&mut self) {
        self.prefs.theme_preset = self.theme_preset;
        self.prefs.unit = self.eng.unit;
        self.prefs.nav_mode = self.nav_mode;
        if self.persist_enabled {
            self.prefs.save_default();
        }
    }

    /// Quick-saves directly to the active `.aetherproj` path (`Ctrl+S`), or prompts Save As if unsaved.
    pub fn save_project_quick(&mut self) {
        self.open_popover = None;
        if let Some(path_str) = self.active_file_path.clone()
            && path_str.to_ascii_lowercase().ends_with(".aetherproj")
        {
            match encode_project_v4_bytes(
                &self.doc,
                &self.cam,
                &self.named_views,
                &self.eng.formulas.rows,
                Some(&self.eng),
            ) {
                Ok(bytes) => match std::fs::write(&path_str, &bytes) {
                    Ok(()) => {
                        let short = Path::new(&path_str)
                            .file_name()
                            .and_then(|s| s.to_str())
                            .unwrap_or(&path_str);
                        self.prefs.record_recent(&path_str);
                        self.persist_prefs();
                        self.set_toast(
                            format!("Saved '{short}' ({} KB)", bytes.len().div_ceil(1024)),
                            false,
                        );
                    }
                    Err(e) => self.set_toast(format!("Failed saving project: {e}"), true),
                },
                Err(e) => self.set_toast(e, true),
            }
            return;
        }
        self.save_project_dialog();
    }

    /// Saves the complete multi-body workspace, formulas, camera & named views to `.aetherproj`.
    pub fn save_project_dialog(&mut self) {
        self.open_popover = None;
        let bytes = match encode_project_v4_bytes(
            &self.doc,
            &self.cam,
            &self.named_views,
            &self.eng.formulas.rows,
            Some(&self.eng),
        ) {
            Ok(b) => b,
            Err(e) => {
                self.set_toast(e, true);
                return;
            }
        };
        let default_name = format!(
            "{}.aetherproj",
            self.active_tab_title
                .chars()
                .map(|c| if c.is_ascii_alphanumeric() || c == '_' || c == '-' { c } else { '_' })
                .collect::<String>()
        );
        if let Some(path) = rfd::FileDialog::new()
            .set_file_name(&default_name)
            .add_filter("Aether Studio Project (.aetherproj)", &["aetherproj"])
            .save_file()
        {
            match std::fs::write(&path, &bytes) {
                Ok(()) => {
                    let p_str = path.to_string_lossy().to_string();
                    if let Some(stem) = path.file_stem().and_then(|s| s.to_str()) {
                        self.active_tab_title = stem.to_string();
                    }
                    self.active_file_path = Some(p_str.clone());
                    self.prefs.record_recent(&p_str);
                    self.persist_prefs();
                    self.set_toast(
                        format!("Saved project '{}' ({} KB)", path.display(), bytes.len().div_ceil(1024)),
                        false,
                    );
                }
                Err(e) => self.set_toast(format!("Failed saving project: {e}"), true),
            }
        }
    }

    /// Opens a full `.aetherproj` multi-body engineering workspace via OS file dialog.
    pub fn open_project_dialog(&mut self) {
        self.open_popover = None;
        if let Some(path) = rfd::FileDialog::new()
            .add_filter("Aether Studio Project (.aetherproj)", &["aetherproj"])
            .pick_file()
        {
            self.import_file_by_path(&path);
        }
    }

    /// Applies a decoded `.aetherproj` archive directly to the active document tab.
    pub fn load_project_bytes(&mut self, title: &str, bytes: &[u8]) -> Result<String, String> {
        let proj = decode_project_bytes(bytes)?;
        let n_bodies = proj.bodies.len();
        let n_views = proj.named_views.len();
        let n_feats = proj.features.len();
        let has_v4_wb = proj.workbenches.is_some();
        self.doc.load_project_with_features(
            proj.bodies,
            proj.body_ids.as_deref(),
            proj.feature_seed_bodies,
            proj.feature_seed_next_id,
            proj.features,
            proj.rollback_limit,
        );
        if let Some(mats) = proj.body_materials {
            for (b, m) in self.doc.bodies.iter_mut().zip(mats) {
                b.material = m;
            }
        }
        for (id, inside) in proj.inside {
            if let Some(b) = self.doc.bodies.iter_mut().find(|b| b.id == id) {
                b.inside = Some(inside);
            }
        }
        self.cam = proj.cam;
        self.named_views = proj.named_views;
        if !proj.formulas.is_empty() {
            self.eng.formulas.rows = proj.formulas;
            self.eng.formulas.recompute();
        }
        self.doc.trace_old_steps(&self.eng.formulas);
        if let Some(wb) = proj.workbenches {
            wb.apply_to(&mut self.eng, &self.doc);
            if wb.workbench != ActiveWorkbench::Modeling {
                self.ribbon_tab = RibbonTab::from_workbench(wb.workbench);
                self.insp_collapsed = false;
            } else {
                self.ribbon_tab = RibbonTab::Model;
            }
        }
        self.active_tab_title = title.to_string();
        self.editing_feature_id = None;
        self.clear_selection();
        self.measure.clear_all();
        self.sync_doc_changed();
        if has_v4_wb {
            Ok(format!(
                "Opened v4 project '{title}' ({n_bodies} bodies, {n_feats} features, {n_views} views, all workbenches)"
            ))
        } else if n_feats > 0 {
            Ok(format!(
                "Opened project '{title}' ({n_bodies} bodies, {n_feats} features, {n_views} views)"
            ))
        } else {
            Ok(format!(
                "Opened project '{title}' ({n_bodies} bodies, {n_views} saved views)"
            ))
        }
    }

    /// Imports any supported CAD/Mesh/Project file by path (used by Drag-and-Drop & Recent Files).
    pub fn import_file_by_path(&mut self, path: &Path) -> bool {
        let ext = path
            .extension()
            .and_then(|s| s.to_str())
            .unwrap_or("")
            .to_ascii_lowercase();
        let stem = path
            .file_stem()
            .and_then(|s| s.to_str())
            .unwrap_or("imported");
        let path_str = path.to_string_lossy().to_string();

        if ext == "aetherproj" {
            match std::fs::read(path)
                .map_err(|e| format!("Failed reading .aetherproj: {e}"))
                .and_then(|b| self.load_project_bytes(stem, &b))
            {
                Ok(msg) => {
                    self.active_file_path = Some(path_str.clone());
                    self.prefs.record_recent(&path_str);
                    self.persist_prefs();
                    self.set_toast(msg, false);
                    return true;
                }
                Err(e) => {
                    self.set_toast(e, true);
                    return false;
                }
            }
        }

        let res: Result<String, String> = match ext.as_str() {
            "aetherb" => std::fs::read(path)
                .map_err(|e| format!("Failed reading .aetherb: {e}"))
                .and_then(|b| self.doc.import_aetherb_bytes(stem, &b)),
            "step" | "stp" => std::fs::read_to_string(path)
                .map_err(|e| format!("Failed reading STEP: {e}"))
                .and_then(|t| self.doc.import_step(stem, &t)),
            "igs" | "iges" => std::fs::read_to_string(path)
                .map_err(|e| format!("Failed reading IGES: {e}"))
                .and_then(|t| self.doc.import_iges_text(stem, &t)),
            "obj" => std::fs::read_to_string(path)
                .map_err(|e| format!("Failed reading OBJ: {e}"))
                .and_then(|t| self.doc.import_obj_text(stem, &t)),
            "ply" => std::fs::read(path)
                .map_err(|e| format!("Failed reading PLY: {e}"))
                .and_then(|b| self.doc.import_ply_bytes(stem, &b)),
            _ => Err(format!(
                "Unsupported drop format '.{ext}' (supported: .aetherproj, .aetherb, .step, .igs, .obj, .ply)"
            )),
        };

        match res {
            Ok(msg) => {
                self.sync_doc_changed();
                self.cam.frame_scene_animated(&self.doc, &[]);
                self.active_tab_title = stem.to_string();
                self.active_file_path = Some(path_str.clone());
                self.prefs.record_recent(&path_str);
                self.persist_prefs();
                self.set_toast(msg, false);
                true
            }
            Err(e) => {
                self.set_toast(e, true);
                false
            }
        }
    }

    /// Processes OS drag-and-drop CAD/Mesh file drops onto the viewport & renders a sleek drop overlay.
    pub fn handle_file_drops(&mut self, ctx: &egui::Context) {
        let (hovering, dropped) = ctx.input(|i| {
            (!i.raw.hovered_files.is_empty(), i.raw.dropped_files.clone())
        });
        if hovering {
            let theme: StudioTheme = self.theme();
            let screen = ctx.content_rect();
            egui::Area::new(egui::Id::unique("aether_drop_overlay"))
                .anchor(Align2::CENTER_CENTER, Vec2::ZERO)
                .order(egui::Order::Foreground)
                .interactable(false)
                .show(ctx, |ui| {
                    Frame::NONE
                        .fill(Color32::from_rgba_unmultiplied(
                            theme.panel_bg.r(),
                            theme.panel_bg.g(),
                            theme.panel_bg.b(),
                            245,
                        ))
                        .stroke(Stroke::new(2.0, theme.accent))
                        .corner_radius(CornerRadius::same(12))
                        .inner_margin(Margin::symmetric(28, 20))
                        .show(ui, |ui| {
                            ui.vertical_centered(|ui| {
                                ui.label(
                                    RichText::new("Drop CAD or Mesh File to Import")
                                        .size(16.0)
                                        .strong()
                                        .color(theme.accent),
                                );
                                ui.add_space(4.0);
                                ui.label(
                                    RichText::new("Supports .aetherproj · .aetherb · ISO STEP (.step/.stp) · IGES (.igs) · Wavefront OBJ (.obj) · Stanford PLY (.ply)")
                                        .size(11.0)
                                        .color(theme.muted),
                                );
                            });
                        });
                });
            let _ = screen;
        }
        for file in dropped {
            let path = file.path();
            if !path.as_os_str().is_empty() {
                self.import_file_by_path(path);
            }
        }
    }
}
