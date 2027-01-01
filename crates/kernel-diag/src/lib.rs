//! Real-time Class-A analytical diagnostics and parallel tessellation:
//! - Curve Frenet frame, curvature, torsion, and curvature-rate (`dκ/ds`) combs
//! - Surface First & Second Fundamental Forms (Gaussian `K`, Mean `H`, Principal `κ1, κ2`)
//! - Reflection / Isophote / Zebra stripe scalar evaluation
//! - Alias *Evaluate* tools on trimmed and untrimmed NURBS: continuity locator, deviation, combs with
//!   inflections, draft angle, minimum radius, and zebra / highlight / isophote shading
//! - Surface tessellation with the analysis of every vertex

pub mod continuity;
pub mod deviation;
pub mod differential;
pub mod face;
pub mod shading;
pub mod shape;
pub mod tessellate;

pub use continuity::curves::{CurveJoint, locate_curve_continuity, measure_curve_joint};
pub use continuity::readout::{ContinuityOptions, ContinuityReadout, Worst};
pub use continuity::surfaces::{SurfaceSeam, closure_continuity, locate_surface_continuity};
pub use deviation::{
    DeviationOptions, DeviationReport, DeviationSample, curve_curve_deviation,
    curve_surface_deviation, surface_surface_deviation,
};
pub use differential::curves::{CurvatureCombSample, CurveDiffGeom, analyze_curve_eval};
pub use differential::surfaces::{SurfaceDiffGeom, ZebraConfig, analyze_surface_eval};
pub use face::EvalFace;
pub use shading::{ShadeValue, ShadingMode, shade_face, shade_point};
pub use shape::curves::{
    CombReport, Inflection, MinRadius, curvature_comb_report, curve_inflections, min_curve_radius,
};
pub use shape::draft::{DraftClass, DraftReport, DraftSample, draft_angle_report};
pub use shape::surfaces::{SurfaceRadius, min_surface_radius};
pub use tessellate::{DiagnosticMesh, DiagnosticVertex, tessellate_surface};
