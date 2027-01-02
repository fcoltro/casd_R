//! The dialogs that open and save files.

use std::path::Path;

use eframe::egui::{self, Align2, Color32, CornerRadius, Frame, Margin, RichText, Stroke, Vec2};

use crate::app::recovery::write_whole;
use crate::app::state::StudioApp;
use crate::io::project::{decode_project, encode_project};
use crate::ui::ribbon::tabs::RibbonTab;
use crate::ui::theme::StudioTheme;
use crate::ui::theme::font;

impl StudioApp {
    /// Asks for a file of this kind, such as "step", and puts what is in it into the scene.
    pub fn import_dialog(&mut self, kind: &str) {
        self.open_popover = None;
        let (name, endings): (_, &[&str]) = match kind {
            "step" => ("ISO STEP AP242", &["step", "stp"]),
            "iges" => ("IGES 5.3", &["igs", "iges"]),
            "drawing" => ("2D drawing", &["dxf", "svg"]),
            "obj" => ("Wavefront OBJ", &["obj"]),
            _ => ("Stanford PLY", &["ply"]),
        };
        let asked = rfd::FileDialog::new().add_filter(name, endings);
        if let Some(path) = asked.pick_file() {
            self.import_file_by_path(&path);
        }
    }

    fn save_bytes_dialog(&mut self, stem: &str, ext: &str, bytes: Vec<u8>) {
        if let Some(path) = rfd::FileDialog::new()
            .set_file_name(format!("{stem}.{ext}"))
            .add_filter(ext.to_uppercase(), &[ext])
            .save_file()
        {
            match write_whole(&path, &bytes) {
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
}

impl StudioApp {
    /// Quick-saves directly to the active `.aetherproj` path (`Ctrl+S`), or prompts Save As if unsaved.
    /// Saves to the file of the project, or asks for one. Returns whether it is saved.
    pub fn save_project_quick(&mut self) -> bool {
        self.open_popover = None;
        if let Some(path_str) = self.active_file_path.clone()
            && path_str.to_ascii_lowercase().ends_with(".aetherproj")
        {
            let bytes = encode_project(&self.doc, &self.cam, &self.named_views, &self.eng);
            match write_whole(Path::new(&path_str), &bytes) {
                Ok(()) => {
                    let short = Path::new(&path_str)
                        .file_name()
                        .and_then(|s| s.to_str())
                        .unwrap_or(&path_str);
                    let text = format!("Saved '{short}' ({} KB)", bytes.len().div_ceil(1024));
                    self.prefs.record_recent(&path_str);
                    self.persist_prefs();
                    self.mark_saved();
                    self.set_toast(text, false);
                    return true;
                }
                Err(e) => self.set_toast(format!("Failed saving project: {e}"), true),
            }
            return false;
        }
        self.save_project_dialog()
    }

    /// Saves the complete multi-body workspace, formulas, camera & named views to `.aetherproj`.
    pub fn save_project_dialog(&mut self) -> bool {
        self.open_popover = None;
        let bytes = encode_project(&self.doc, &self.cam, &self.named_views, &self.eng);
        let default_name = format!(
            "{}.aetherproj",
            self.active_tab_title
                .chars()
                .map(|c| if c.is_ascii_alphanumeric() || c == '_' || c == '-' {
                    c
                } else {
                    '_'
                })
                .collect::<String>()
        );
        if let Some(path) = rfd::FileDialog::new()
            .set_file_name(&default_name)
            .add_filter("Aether Studio Project (.aetherproj)", &["aetherproj"])
            .save_file()
        {
            match write_whole(&path, &bytes) {
                Ok(()) => {
                    let p_str = path.to_string_lossy().to_string();
                    if let Some(stem) = path.file_stem().and_then(|s| s.to_str()) {
                        self.active_tab_title = stem.to_string();
                    }
                    self.active_file_path = Some(p_str.clone());
                    self.prefs.record_recent(&p_str);
                    self.persist_prefs();
                    self.set_toast(
                        format!(
                            "Saved project '{}' ({} KB)",
                            path.display(),
                            bytes.len().div_ceil(1024)
                        ),
                        false,
                    );
                    self.mark_saved();
                    return true;
                }
                Err(e) => self.set_toast(format!("Failed saving project: {e}"), true),
            }
        }
        false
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
        let proj = decode_project(bytes)?;
        let n_steps = proj.features.len();
        self.doc
            .load_project(proj.bodies, proj.seed, proj.features, proj.rollback_limit);
        let view = proj.view;
        (self.cam.yaw, self.cam.pitch, self.cam.dist) = (view.yaw, view.pitch, view.dist);
        (self.cam.target, self.cam.ortho) = (view.target, view.ortho);
        self.named_views = proj.named_views;
        proj.settings.apply_to(&mut self.eng);
        self.ribbon_tab = RibbonTab::from_workbench(self.eng.workbench);
        self.active_tab_title = title.to_string();
        self.editing_feature_id = None;
        self.clear_selection();
        self.measure.clear_all();
        self.sync_doc_changed();
        let n_bodies = self.listed_count();
        Ok(format!(
            "Opened project '{title}' ({n_bodies} objects, {n_steps} steps)"
        ))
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
            // A project opens in its own tab, unless nothing was done in this one.
            let read = std::fs::read(path)
                .map_err(|e| format!("Failed reading .aetherproj: {e}"))
                .and_then(|b| decode_project(&b).map(|_| b));
            if read.is_ok() && !self.is_untouched() {
                self.new_document_tab("empty");
            }
            match read.and_then(|b| self.load_project_bytes(stem, &b)) {
                Ok(msg) => {
                    self.active_file_path = Some(path_str.clone());
                    self.mark_saved();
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

        let before: Vec<u64> = self.doc.bodies.iter().map(|b| b.id).collect();
        let res: Result<String, String> = match ext.as_str() {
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
            "dxf" | "svg" => std::fs::read(path)
                .map_err(|e| format!("The drawing cannot be read: {e}"))
                .and_then(|b| {
                    let text = String::from_utf8_lossy(&b);
                    self.doc.import_drawing(stem, &text, ext == "svg")
                }),
            _ => Err(format!(
                "Files ending in '.{ext}' cannot be opened. These can: .aetherproj, .step, .igs, .dxf, .svg, .obj, .ply"
            )),
        };

        match res {
            Ok(msg) => {
                self.sync_doc_changed();
                // What came in is selected and in view. The project keeps its name and file.
                let new = self.doc.bodies.iter().map(|b| b.id);
                self.selected_ids = new.filter(|id| !before.contains(id)).collect();
                self.cam.frame_scene_animated(&self.doc, &self.selected_ids);
                if before.is_empty() && self.active_file_path.is_none() {
                    self.active_tab_title = stem.to_string();
                }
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
        let (hovering, dropped) =
            ctx.input(|i| (!i.raw.hovered_files.is_empty(), i.raw.dropped_files.clone()));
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
                                        .size(font::TITLE)
                                        .strong()
                                        .color(theme.accent),
                                );
                                ui.add_space(4.0);
                                ui.label(
                                    RichText::new("Supports .aetherproj · ISO STEP (.step/.stp) · IGES (.igs) · Wavefront OBJ (.obj) · Stanford PLY (.ply)")
                                        .size(font::TEXT)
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
