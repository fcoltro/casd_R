//! Class-A surfacing engine for Aether Kernel:
//! - Exact G0, G1, G2, G3 geometric continuity measurement
//! - Single-span Bézier curve & surface alignment (Alias-style)
//! - Variational thin-plate energy fairing (`faer`-backed constrained QP)

pub mod align_curve;
pub mod align_surface;
pub mod continuity;
pub mod fairing;

pub use align_curve::{CurveAlignOptions, align_bezier_curve};
pub use align_surface::{SurfaceAlignOptions, align_bezier_surface};
pub use continuity::{
    Continuity, CurveContinuityReport, DetailedSeamReport, SeamStationSample, SurfaceSeamReport,
    detect_closest_surface_seam, measure_curve_continuity, measure_parametric_seam,
    measure_surface_seam,
};
pub use fairing::{
    FairingLockMask, FairingResult, fair_bezier_surface, nurbs_to_single_span_bezier,
    thin_plate_energy,
};

use std::fmt;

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
