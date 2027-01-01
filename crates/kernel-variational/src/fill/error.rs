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
            Self::InvalidInput(m) => write!(f, "invalid fill input: {m}"),
            Self::OpenLoop { side, gap } => {
                write!(f, "fill boundary is open after side {side} (gap {gap:.3e})")
            }
            Self::DegenerateSide(s) => write!(f, "adjacent surface is degenerate along side {s}"),
            Self::SolverFailed(m) => write!(f, "fill solver failed: {m}"),
            Self::Geometry(e) => write!(f, "fill geometry error: {e}"),
        }
    }
}

impl std::error::Error for FillError {}

impl From<GeomError> for FillError {
    fn from(e: GeomError) -> Self {
        Self::Geometry(e)
    }
}
