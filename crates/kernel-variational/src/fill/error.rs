//! What can go wrong with a fill.

use std::fmt;

use kernel_geom::GeomError;

#[derive(Debug, Clone, PartialEq)]
pub enum FillError {
    /// Options or sides are inconsistent.
    InvalidInput(&'static str),
    /// Consecutive sides do not meet: `gap` is the distance from the end of `side` to the next one.
    OpenLoop {
        side: usize,
        gap: f64,
    },
    /// An adjacent surface has no usable normal along `side`.
    DegenerateSide(usize),
    SolverFailed(&'static str),
    Geometry(GeomError),
}

impl fmt::Display for FillError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::InvalidInput(m) => write!(f, "{m}"),
            Self::OpenLoop { side, gap } => {
                write!(
                    f,
                    "the loop is open after side {} (gap {gap:.1e})",
                    side + 1
                )
            }
            Self::DegenerateSide(s) => write!(
                f,
                "the surface beside side {} has no clear direction there",
                s + 1
            ),
            Self::SolverFailed(m) => {
                write!(f, "there is no smooth surface for these settings ({m})")
            }
            Self::Geometry(e) => write!(f, "{e}"),
        }
    }
}

impl std::error::Error for FillError {}

impl From<GeomError> for FillError {
    fn from(e: GeomError) -> Self {
        Self::Geometry(e)
    }
}
