//! Certified Surface-Surface Intersection (SSI) engine for Aether Kernel:
//! - Interval bounding-box & normal-cone subdivision (Yang, Jia & Yan 2023–2026 principles)
//! - Tangency and overlap cell detection
//! - 4-variable Newton–Raphson minimum-norm projection (`J J^T` Cholesky solve)
//! - Synchronized 3D + 2D `(u_a, v_a)` / `(u_b, v_b)` predictor-corrector marching

pub mod intersections;
pub mod march;
pub mod subdivide;

pub use intersections::{
    CurveCurveHit, CurveSurfaceHit, intersect_curve_surface, intersect_curves_3d,
};
pub use march::{IntersectionCurve, IntersectionPoint, SsiConfig, SsiResult, intersect_surfaces};
pub use subdivide::OverlapCell;
