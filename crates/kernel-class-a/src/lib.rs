//! Class-A surfacing engine for Aether Kernel:
//! - Exact G0, G1, G2, G3 geometric continuity measurement (parametric, CoS, and symmetry plane)
//! - Single-span Bézier & native multi-span rational NURBS curve/surface alignment (Alias-style)
//! - Variational thin-plate & bending-energy fairing for Bézier and multi-span rational NURBS

pub mod align;
pub mod continuity;
pub mod error;
pub mod fair;

pub use align::bezier_curve::{CurveAlignOptions, align_bezier_curve};
pub use align::bezier_surface::{SurfaceAlignOptions, align_bezier_surface};
pub use align::nurbs_curve::{
    NurbsCurveAlignOptions, NurbsCurveAlignResult, NurbsCurveTarget, align_nurbs_curve,
};
pub use align::nurbs_surface::{
    NurbsSurfaceAlignOptions, NurbsSurfaceAlignResult, align_nurbs_surface,
};
pub use align::on_surface::{SurfaceCosAlignOptions, align_surface_to_cos};
pub use align::symmetry::{
    SurfaceSymmetryOptions, SymmetryPlane, align_surface_symmetry, mirror_nurbs_surface,
};
pub use continuity::boundary::{
    BoundaryMismatch, directional_normal_curvature, measure_boundary_mismatch, path_normal_derivs,
};
pub use continuity::curves::{CurveContinuityReport, curve_invariants, measure_curve_continuity};
pub use continuity::on_surface::measure_cos_seam;
pub use continuity::order::Continuity;
pub use continuity::seams::{
    DetailedSeamReport, SeamStationSample, SurfaceSeamReport, detect_closest_surface_seam,
    measure_parametric_seam, measure_surface_seam,
};
pub use continuity::symmetry::measure_symmetry_seam;
pub use error::ClassAError;
pub use fair::bezier::{FairingLockMask, FairingResult, fair_bezier_surface, thin_plate_energy};
pub use fair::energy::{nurbs_curve_bending_energy, nurbs_thin_plate_energy};
pub use fair::nurbs_curve::{NurbsCurveFairingOptions, NurbsCurveFairingResult, fair_nurbs_curve};
pub use fair::nurbs_surface::{
    NurbsEdgeLock, NurbsFairingOptions, NurbsFairingResult, fair_nurbs_surface,
};
pub use fair::to_bezier::nurbs_to_single_span_bezier;
pub use fair::waves::{Calmed, calm_curve, calm_surface, curve_waves, surface_waves};
