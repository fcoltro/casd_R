//! Several documents at the same time, each in a tab.

use eframe::egui::{self, Align2, Color32, CornerRadius, RichText, Vec2};

use crate::analysis::inspect::EngineeringState;
use crate::app::state::StudioApp;
use crate::document::state::StudioDoc;
use crate::io::project::NamedCameraView;
use crate::selection::state::SelectMode;
use crate::ui::ribbon::tabs::RibbonTab;
use crate::ui::theme::{ORANGE, RED, ThemeMode, accent_button, card_header_band};
use crate::view::camera::Camera;
use crate::view::plane::ConstructionPlane;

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
                    self.bg_tabs
                        .iter()
                        .find(|t| t.id == id)
                        .map(|t| TabSummary {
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
}
