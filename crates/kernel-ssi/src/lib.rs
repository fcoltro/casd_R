//! Certified Surface-Surface Intersection (SSI), Curve-Surface (CSI), Curve-Curve (CCI),
//! Singular/Tangent Deflation, and Alias Cross-Section Slicer for Aether Kernel:
//! - Certified convex-hull & interval-arithmetic bounding-box / Gauss-map normal-cone subdivision
//! - Deflated 5x4 Gauss–Newton singular/tangent isolation + Second Fundamental Form (ΔII) classification
//! - Curvature-adaptive predictor-corrector marching with small closed-loop isolation
//! - Synchronized 3D + 2D `(u_a, v_a)` / `(u_b, v_b)` CoS and NURBS cross-section curves

pub mod intersections;
pub mod march;
pub mod singular;
pub mod subdivide;

pub use intersections::{
    CrossSectionResult, CurveCurveHit, CurveSurfaceHit, intersect_curve_surface,
    intersect_curves_3d, section_surfaces_with_planes,
};
pub use march::{IntersectionCurve, IntersectionPoint, SsiConfig, SsiResult, intersect_surfaces};
pub use singular::{
    SingularKind, SingularPoint, classify_singular_point, isolate_singular_points,
    solve_deflated_singular,
};
pub use subdivide::OverlapCell;
