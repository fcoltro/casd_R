//! Real-time Class-A analytical diagnostics and parallel tessellation:
//! - Curve Frenet frame, curvature, torsion, and curvature-rate (`dκ/ds`) combs
//! - Surface First & Second Fundamental Forms (Gaussian `K`, Mean `H`, Principal `κ1, κ2`)
//! - Reflection / Isophote / Zebra stripe scalar evaluation
//! - Alias *Evaluate* tools on trimmed and untrimmed NURBS: continuity locator, deviation, combs with
//!   inflections, draft angle, minimum radius, and zebra / highlight / isophote shading
//! - Parallel (`rayon`) surface tessellation and `.obj` export

pub mod continuity;
pub mod deviation;
pub mod differential;
pub mod face;
pub mod shading;
pub mod shape;
pub mod tessellate;

pub use differential::{
    CurvatureCombSample, CurveDiffGeom, SurfaceDiffGeom, ZebraConfig, analyze_curve_eval,
    analyze_surface_eval, sample_curvature_comb,
};
pub use continuity::{
    ContinuityOptions, ContinuityReadout, CurveJoint, SurfaceSeam, Worst, closure_continuity, locate_curve_continuity,
    locate_surface_continuity, measure_curve_joint,
};
pub use deviation::{
    DeviationOptions, DeviationReport, DeviationSample, curve_curve_deviation,
    curve_surface_deviation, surface_surface_deviation,
};
pub use face::EvalFace;
pub use shading::{ShadeValue, ShadingMode, shade_face, shade_point};
pub use shape::{
    CombReport, DraftClass, DraftReport, DraftSample, Inflection, MinRadius, SurfaceRadius,
    curvature_comb_report, curve_inflections, draft_angle_report, min_curve_radius,
    min_surface_radius,
};
pub use tessellate::{DiagnosticMesh, DiagnosticVertex, tessellate_surface};
