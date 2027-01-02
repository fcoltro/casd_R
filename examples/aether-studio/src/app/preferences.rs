//! The preferences, kept in a file.

use std::path::PathBuf;

use crate::app::state::StudioApp;
use crate::app::workbench::LengthUnit;
use crate::ui::navigator::NavWidgetMode;
use crate::ui::theme::ThemeMode;

/// Persistent desktop user preferences serialized via zero-dependency `key=value` lines.
#[derive(Debug, Clone, PartialEq)]
pub struct StudioPrefs {
    pub theme: ThemeMode,
    pub unit: LengthUnit,
    pub nav_mode: NavWidgetMode,
    pub recent_files: Vec<String>,
    /// `Q`, `W`, `E` move, turn and scale, and `1`, `2`, `3` lock an axis, as in Skeema.
    pub skeema_keys: bool,
    /// Arrangement of the command dialogs.
    pub commands: crate::tools::param::CommandPrefs,
}

impl Default for StudioPrefs {
    fn default() -> Self {
        Self {
            theme: ThemeMode::Dark,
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
        let _ = crate::app::recovery::write_whole(&path, self.to_text().as_bytes());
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
        let theme_s = self.theme.label();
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
                    // The second name is from the time of four themes, of which three were dark.
                    prefs.theme = match v {
                        "Light" | "DaylightStudio" => ThemeMode::Light,
                        _ => ThemeMode::Dark,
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

impl StudioApp {
    /// Saves current theme, unit, nav mode & recent files to OS user preferences.
    pub fn persist_prefs(&mut self) {
        self.prefs.theme = self.theme_mode;
        self.prefs.unit = self.eng.unit;
        self.prefs.nav_mode = self.nav_mode;
        if self.persist_enabled {
            self.prefs.save_default();
        }
    }
}
