//! Certified Surface-Surface Intersection (SSI), Curve-Surface (CSI), Curve-Curve (CCI),
//! Singular/Tangent Deflation, and Alias Cross-Section Slicer for Aether Kernel:
//! - Certified convex-hull & interval-arithmetic bounding-box / Gauss-map normal-cone subdivision
//! - Deflated 5x4 Gauss–Newton singular/tangent isolation + Second Fundamental Form (ΔII) classification
//! - Curvature-adaptive predictor-corrector marching with small closed-loop isolation
//! - Synchronized 3D + 2D `(u_a, v_a)` / `(u_b, v_b)` CoS and NURBS cross-section curves

pub mod curve_curve;
pub mod curve_surface;
pub mod cuts;
pub mod sections;
pub mod surfaces;

pub use curve_curve::{CurveCurveHit, intersect_curves_3d};
pub use curve_surface::{CurveSurfaceHit, intersect_curve_surface};
pub use cuts::{cuts_by_curve, cuts_by_face};
pub use sections::{CrossSectionResult, section_surfaces_with_planes};
pub use surfaces::intersect::{
    IntersectionCurve, IntersectionPoint, SsiConfig, SsiResult, intersect_surfaces,
};
pub use surfaces::singular::{
    SingularKind, SingularPoint, classify_singular_point, isolate_singular_points,
    solve_deflated_singular,
};
pub use surfaces::subdivide::OverlapCell;
