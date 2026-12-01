//! Real-time Class-A analytical diagnostics and parallel tessellation:
//! - Curve Frenet frame, curvature, torsion, and curvature-rate (`dκ/ds`) combs
//! - Surface First & Second Fundamental Forms (Gaussian `K`, Mean `H`, Principal `κ1, κ2`)
//! - Reflection / Isophote / Zebra stripe scalar evaluation
//! - Parallel (`rayon`) surface tessellation and `.obj` export

pub mod differential;
pub mod tessellate;

pub use differential::{
    CurvatureCombSample, CurveDiffGeom, SurfaceDiffGeom, ZebraConfig, analyze_curve_eval,
    analyze_surface_eval, sample_curvature_comb,
};
pub use tessellate::{DiagnosticMesh, DiagnosticVertex, tessellate_surface};
