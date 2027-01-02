//! Keeping work safe: what is not saved yet, copies of it in case the program stops, and the
//! questions before something would be lost.

use std::fs::{File, TryLockError};
use std::io::Write;
use std::path::{Path, PathBuf};
use std::time::{Duration, Instant, SystemTime};

use eframe::egui::{self, Color32, RichText};

use crate::app::preferences::StudioPrefs;
use crate::app::state::StudioApp;
use crate::io::project::{encode_project, fingerprint};
use crate::ui::theme::{ThemeMode, danger_button, font, main_button, soft_button};

/// At most this often copies are written.
const PAUSE: Duration = Duration::from_secs(8);

/// Writes a file so that the old one stays whole until the new one is.
pub fn write_whole(path: &Path, bytes: &[u8]) -> std::io::Result<()> {
    let mut name = path.file_name().unwrap_or_default().to_owned();
    name.push(".new");
    let part = path.with_file_name(name);
    let written = (|| {
        let mut f = File::create(&part)?;
        f.write_all(bytes)?;
        f.sync_all()?;
        std::fs::rename(&part, path)
    })();
    if written.is_err() {
        let _ = std::fs::remove_file(&part);
    }
    written
}

/// A project that was open when the program stopped.
#[derive(Debug, Clone, PartialEq)]
pub struct Lost {
    pub title: String,
    pub path: Option<String>,
    copy: PathBuf,
    at: Option<SystemTime>,
}

/// The folder with the copies of this run of the program.
#[derive(Debug, Default)]
pub struct Recovery {
    root: Option<PathBuf>,
    folder: Option<PathBuf>,
    /// Held as long as the program runs, so that others see that the copies are in use.
    lock: Option<File>,
    written: Option<Instant>,
    /// The state that the copy of the open tab holds.
    copied: Option<(u64, u64)>,
    pub lost: Vec<Lost>,
    lost_folders: Vec<PathBuf>,
    /// Whether the question before closing the window is open, and whether it was answered.
    pub asks_to_quit: bool,
    may_quit: bool,
}

impl Recovery {
    /// Looks for what earlier runs have left in `root`.
    pub fn start(root: PathBuf) -> Self {
        let mut found = Self::default();
        for folder in (std::fs::read_dir(&root).into_iter().flatten())
            .flatten()
            .map(|e| e.path())
            .filter(|p| p.is_dir())
        {
            let Ok(lock) = File::options().write(true).open(folder.join("lock")) else {
                continue;
            };
            if matches!(lock.try_lock(), Err(TryLockError::WouldBlock)) {
                // Another window of the program is at work there.
                continue;
            }
            let mut any = false;
            for note in (std::fs::read_dir(&folder).into_iter().flatten())
                .flatten()
                .map(|e| e.path())
                .filter(|p| p.extension().is_some_and(|e| e == "txt"))
            {
                let copy = note.with_extension("aetherproj");
                let Ok(text) = std::fs::read_to_string(&note) else {
                    continue;
                };
                if !copy.is_file() {
                    continue;
                }
                let mut lines = text.lines();
                let title = lines.next().unwrap_or("Project").to_owned();
                let path = lines.next().filter(|l| !l.is_empty()).map(str::to_owned);
                let at = copy.metadata().and_then(|m| m.modified()).ok();
                found.lost.push(Lost {
                    title,
                    path,
                    copy,
                    at,
                });
                any = true;
            }
            drop(lock);
            if any {
                found.lost_folders.push(folder);
            } else {
                let _ = std::fs::remove_dir_all(&folder);
            }
        }
        found.lost.sort_by_key(|l| l.at);
        found.root = Some(root);
        found
    }

    pub fn default_root() -> Option<PathBuf> {
        StudioPrefs::default_path().map(|p| p.with_file_name("recovery"))
    }

    /// The folder for copies. It is made with the first one.
    fn folder(&mut self) -> std::io::Result<Option<PathBuf>> {
        if let Some(f) = &self.folder {
            return Ok(Some(f.clone()));
        }
        let Some(root) = &self.root else {
            return Ok(None);
        };
        let now = SystemTime::UNIX_EPOCH.elapsed().unwrap_or_default();
        let folder = root.join(format!("{}-{}", now.as_millis(), std::process::id()));
        std::fs::create_dir_all(&folder)?;
        let lock = File::create(folder.join("lock"))?;
        let _ = lock.try_lock();
        self.lock = Some(lock);
        self.folder = Some(folder.clone());
        Ok(Some(folder))
    }

    fn keep(&mut self, tab: u64, title: &str, path: Option<&str>, bytes: &[u8]) -> bool {
        let Ok(Some(folder)) = self.folder() else {
            return false;
        };
        let note = format!("{}\n{}\n", title.replace('\n', " "), path.unwrap_or(""));
        write_whole(&folder.join(format!("{tab}.aetherproj")), bytes)
            .and_then(|()| write_whole(&folder.join(format!("{tab}.txt")), note.as_bytes()))
            .is_ok()
    }

    /// Removes the copy of a tab that is saved or closed.
    pub(crate) fn forget(&mut self, tab: u64) {
        if let Some(folder) = &self.folder {
            for end in ["txt", "aetherproj"] {
                let _ = std::fs::remove_file(folder.join(format!("{tab}.{end}")));
            }
        }
        self.copied = self.copied.filter(|c| c.0 != tab);
    }

    /// The program ends in order, and nothing has to be brought back.
    fn finish(&mut self) {
        self.lock = None;
        if let Some(folder) = self.folder.take() {
            let _ = std::fs::remove_dir_all(folder);
        }
    }

    fn drop_lost(&mut self) {
        self.lost.clear();
        for folder in self.lost_folders.drain(..) {
            let _ = std::fs::remove_dir_all(folder);
        }
    }
}

impl StudioApp {
    /// What a saved file of the open tab would hold, as a number.
    fn state_now(&self) -> u64 {
        fingerprint(&self.doc, &self.named_views, &self.eng)
    }

    /// Takes what is open as saved.
    pub(crate) fn mark_saved(&mut self) {
        self.saved_state = self.state_now();
        self.modified = (self.doc_rev, false);
        self.recovery.forget(self.active_tab_id);
    }

    /// Whether the open tab differs from its file.
    pub fn check_modified(&mut self) -> bool {
        if self.modified.0 != self.doc_rev {
            self.modified = (self.doc_rev, self.state_now() != self.saved_state);
        }
        self.modified.1
    }

    /// Writes a copy of the open tab, if it has changed since the last one.
    pub(crate) fn keep_copy(&mut self) -> bool {
        let state = (self.active_tab_id, self.state_now());
        if self.recovery.copied == Some(state) {
            return true;
        }
        let bytes = encode_project(&self.doc, &self.cam, &self.named_views, &self.eng);
        let path = self.active_file_path.as_deref();
        let kept = (self.recovery).keep(state.0, &self.active_tab_title, path, &bytes);
        if kept {
            self.recovery.copied = Some(state);
        }
        self.recovery.written = Some(Instant::now());
        kept
    }

    /// Keeps copies of what is not saved, a few seconds after a change.
    pub(crate) fn guard_work(&mut self, ctx: &egui::Context) {
        let was = self.modified;
        let modified = self.check_modified();
        if was.0 != self.doc_rev && !modified {
            self.recovery.forget(self.active_tab_id);
        }
        if modified && was.0 != self.doc_rev {
            self.copy_due = true;
        }
        if self.copy_due {
            let wait = (self.recovery.written)
                .map_or(Duration::ZERO, |t| PAUSE.saturating_sub(t.elapsed()));
            if wait.is_zero() {
                self.copy_due = false;
                self.keep_copy();
            } else {
                ctx.request_repaint_after(wait);
            }
        }

        if ctx.input(|i| i.viewport().close_requested()) {
            if !self.recovery.may_quit && self.unsaved_tabs().next().is_some() {
                ctx.send_viewport_cmd(egui::ViewportCommand::CancelClose);
                self.recovery.asks_to_quit = true;
            } else {
                self.recovery.finish();
            }
        }
    }

    /// The names of the tabs that are not saved.
    pub(crate) fn unsaved_tabs(&self) -> impl Iterator<Item = (u64, String)> {
        (self.tab_summaries().into_iter())
            .filter(|t| t.dirty)
            .map(|t| (t.id, t.title))
    }

    /// Opens the projects that were open when the program stopped.
    pub fn bring_back(&mut self) {
        let mut failed = Vec::new();
        let lost = self.recovery.lost.clone();
        for l in &lost {
            let read = std::fs::read(&l.copy).map_err(|e| e.to_string());
            if !self.is_untouched() {
                self.new_document_tab("empty");
            }
            match read.and_then(|b| self.load_project_bytes(&l.title, &b)) {
                Ok(_) => {
                    self.active_file_path.clone_from(&l.path);
                    self.saved_state = 0;
                    self.modified = (self.doc_rev, true);
                    // The old copies may only go once there are new ones.
                    if !self.keep_copy() {
                        failed.push(l.title.clone());
                    }
                }
                Err(_) => failed.push(l.title.clone()),
            }
        }
        if failed.is_empty() {
            self.recovery.drop_lost();
            self.set_toast(
                format!("Brought back {}. Save to keep it", names(&lost)),
                false,
            );
        } else {
            self.recovery.lost.clear();
            self.set_toast(
                format!("These could not be brought back: {}", failed.join(", ")),
                true,
            );
        }
    }

    /// Whether nothing was done yet in the open tab.
    pub(crate) fn is_untouched(&mut self) -> bool {
        self.active_file_path.is_none() && !self.check_modified()
    }

    /// The questions about unsaved and lost work.
    pub(crate) fn show_work_questions(&mut self, ctx: &egui::Context) {
        if !self.recovery.lost.is_empty() {
            let text = format!(
                "The program stopped before {} was saved.",
                names(&self.recovery.lost)
            );
            let buttons = ["Bring Back", "Delete", "Later"];
            match self.ask(ctx, "Bring back your work?", &text, buttons) {
                Some(0) => self.bring_back(),
                Some(1) => self.recovery.drop_lost(),
                // The copies stay for the next start.
                Some(_) => self.recovery.lost.clear(),
                None => {}
            }
        } else if self.recovery.asks_to_quit {
            let open: Vec<(u64, String)> = self.unsaved_tabs().collect();
            let list: Vec<String> = open.iter().map(|t| format!("“{}”", t.1)).collect();
            let text = format!("Not saved yet: {}", list.join(", "));
            match self.ask(
                ctx,
                "Save before closing?",
                &text,
                ["Save", "Do Not Save", "Cancel"],
            ) {
                Some(0) => {
                    self.recovery.asks_to_quit = false;
                    let all = open.into_iter().all(|(id, _)| {
                        self.switch_to_tab(id);
                        self.save_project_quick()
                    });
                    if all {
                        self.quit(ctx);
                    }
                }
                Some(1) => self.quit(ctx),
                Some(_) => self.recovery.asks_to_quit = false,
                None => {}
            }
        }
    }

    /// Whether a question waits for an answer, which takes all keys.
    pub(crate) fn question_open(&self) -> bool {
        !self.recovery.lost.is_empty()
            || self.recovery.asks_to_quit
            || self.pending_close_tab.is_some()
    }

    fn quit(&mut self, ctx: &egui::Context) {
        self.recovery.may_quit = true;
        ctx.send_viewport_cmd(egui::ViewportCommand::Close);
    }

    /// A question over the window, with the safe answer, the one that loses something and the
    /// one that leaves everything as it is. Returns the place of the clicked one.
    pub(crate) fn ask(
        &self,
        ctx: &egui::Context,
        question: &str,
        text: &str,
        [safe, loses, leaves]: [&str; 3],
    ) -> Option<usize> {
        if ctx.input(|i| i.key_pressed(egui::Key::Escape)) {
            return Some(2);
        }
        let theme = self.theme();
        let scrim = match theme.mode {
            ThemeMode::Dark => Color32::from_black_alpha(115),
            ThemeMode::Light => Color32::from_black_alpha(52),
        };
        let mut answer = None;
        // Nothing behind it takes the mouse.
        egui::Modal::new(egui::Id::unique("aether_question"))
            .backdrop_color(scrim)
            .frame(egui::Frame::NONE)
            .show(ctx, |ui| {
                theme.panel_frame(12).show(ui, |ui| {
                    ui.set_width(380.0);
                    let title = RichText::new(question).size(font::HEADING);
                    ui.label(title.color(theme.text));
                    ui.label(RichText::new(text).size(font::TEXT).color(theme.muted));
                    ui.add_space(10.0);
                    // What loses work stands apart, and what is safe is the main button.
                    ui.horizontal(|ui| {
                        if danger_button(ui, loses).clicked() {
                            answer = Some(1);
                        }
                        ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
                            if main_button(ui, safe).clicked() {
                                answer = Some(0);
                            }
                            if soft_button(ui, leaves).clicked() {
                                answer = Some(2);
                            }
                        });
                    });
                });
            });
        answer
    }
}

fn names(lost: &[Lost]) -> String {
    let mut all: Vec<(&str, usize)> = Vec::new();
    for l in lost {
        match all.iter_mut().find(|a| a.0 == l.title) {
            Some(a) => a.1 += 1,
            None => all.push((&l.title, 1)),
        }
    }
    let each = all.iter().map(|(title, n)| match n {
        1 => format!("“{title}”"),
        n => format!("“{title}” ({n} times)"),
    });
    each.collect::<Vec<_>>().join(", ")
}

#[cfg(test)]
mod tests {
    use super::*;

    fn folder(name: &str) -> PathBuf {
        let dir = std::env::temp_dir().join(format!("aether-{name}-{}", std::process::id()));
        let _ = std::fs::remove_dir_all(&dir);
        std::fs::create_dir_all(&dir).unwrap();
        dir
    }

    const BOX: &str = r#"{"op":"create_box","w":4,"d":3,"h":2}"#;

    #[test]
    fn saved_work_is_not_modified_until_it_changes() {
        let dir = folder("saved");
        let mut app = StudioApp::new_headless();
        assert!(!app.check_modified() && app.is_untouched());
        assert!(app.exec_cmd(BOX, false) && app.check_modified());
        // Undone is as before.
        assert!(app.exec_cmd(r#"{"op":"undo"}"#, false));
        assert!(!app.check_modified());
        assert!(app.exec_cmd(BOX, false));
        let path = dir.join("a.aetherproj");
        app.active_file_path = Some(path.to_string_lossy().into());
        assert!(app.save_project_quick() && !app.check_modified());
        assert!(!dir.join("a.aetherproj.new").exists());

        // Another project opens beside this one, and its state is its own.
        app.exec_cmd(BOX, false);
        let (tab, bodies) = (app.active_tab_id, app.doc.bodies.len());
        assert!(app.import_file_by_path(&path));
        assert!(app.active_tab_id != tab && !app.check_modified());
        assert_eq!(app.unsaved_tabs().map(|t| t.0).collect::<Vec<_>>(), [tab]);
        app.switch_to_tab(tab);
        assert!(app.check_modified() && app.doc.bodies.len() == bodies);
        let _ = std::fs::remove_dir_all(dir);
    }

    #[test]
    fn work_comes_back_after_the_program_has_stopped() {
        let dir = folder("lost");
        let mut app = StudioApp::new_headless();
        app.recovery = Recovery::start(dir.clone());
        assert!(app.recovery.lost.is_empty());
        app.exec_cmd(BOX, false);
        app.active_tab_title = "Fender".into();
        app.active_file_path = Some("/somewhere/fender.aetherproj".into());
        let bodies = app.doc.bodies.len();
        assert!(app.keep_copy());

        // While it runs, a second window leaves it alone.
        assert!(Recovery::start(dir.clone()).lost.is_empty());

        // It stops without saying goodbye.
        drop(app);
        let mut app = StudioApp::new_headless();
        app.recovery = Recovery::start(dir.clone());
        assert_eq!(app.recovery.lost.len(), 1);
        app.bring_back();
        assert!(!app.toast_err, "{}", app.toast);
        assert_eq!(
            (app.active_tab_title.as_str(), app.doc.bodies.len()),
            ("Fender", bodies)
        );
        assert_eq!(
            app.active_file_path.as_deref(),
            Some("/somewhere/fender.aetherproj")
        );
        assert!(app.check_modified());

        // Once saved or closed in order, nothing is left.
        app.mark_saved();
        app.recovery.finish();
        drop(app);
        assert!(Recovery::start(dir.clone()).lost.is_empty());
        let _ = std::fs::remove_dir_all(dir);
    }

    #[test]
    fn a_failed_write_leaves_the_old_file() {
        let dir = folder("whole");
        let path = dir.join("x.bin");
        write_whole(&path, b"old").unwrap();
        // The place of the new file is taken by a folder.
        std::fs::create_dir(dir.join("x.bin.new")).unwrap();
        assert!(write_whole(&path, b"new").is_err());
        assert_eq!(std::fs::read(&path).unwrap(), b"old");
        let _ = std::fs::remove_dir_all(dir);
    }
}
