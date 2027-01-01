//! The two workbenches, and the units.

use eframe::egui::Color32;

use crate::ui::theme::{ACCENT, GREEN};

/// Active high-level CAD desktop workbench.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub enum ActiveWorkbench {
    #[default]
    Modeling,
    Inspect,
}

impl ActiveWorkbench {
    pub const ALL: [Self; 2] = [Self::Modeling, Self::Inspect];

    pub fn label(self) -> &'static str {
        match self {
            Self::Modeling => "Model",
            Self::Inspect => "Inspect",
        }
    }

    pub fn title(self) -> &'static str {
        match self {
            Self::Modeling => "Curves & Surfaces",
            Self::Inspect => "Inspect & Mesh",
        }
    }

    pub fn accent(self) -> Color32 {
        match self {
            Self::Modeling => ACCENT,
            Self::Inspect => GREEN,
        }
    }

    pub fn shortcut(self) -> &'static str {
        match self {
            Self::Modeling => "Alt+1",
            Self::Inspect => "Alt+2",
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
