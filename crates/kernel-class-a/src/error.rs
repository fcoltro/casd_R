//! What can go wrong.

use std::fmt;

use crate::continuity::order::Continuity;

#[derive(Debug, Clone, PartialEq, Eq)]
pub enum ClassAError {
    Geom(kernel_geom::GeomError),
    DegenerateTangent,
    InsufficientDegree {
        continuity: Continuity,
        actual: usize,
        required: usize,
    },
    SolverFailed(&'static str),
}

impl From<kernel_geom::GeomError> for ClassAError {
    fn from(err: kernel_geom::GeomError) -> Self {
        Self::Geom(err)
    }
}

impl fmt::Display for ClassAError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::Geom(e) => write!(f, "geometry error: {e}"),
            Self::DegenerateTangent => write!(f, "degenerate tangent vector at alignment boundary"),
            Self::InsufficientDegree {
                continuity,
                actual,
                required,
            } => write!(
                f,
                "insufficient degree {actual} for {continuity:?} alignment (need at least {required})"
            ),
            Self::SolverFailed(msg) => write!(f, "linear solver failed during fairing: {msg}"),
        }
    }
}

impl std::error::Error for ClassAError {}
