//! Core numerical foundations for the Aether geometric kernel (zero external dependencies):
//! - Double-precision vector types (`DVec2`, `DVec3`, `DVec4`)
//! - Exact Cholesky linear algebra solver (`solve_spd_multi_rhs`)
//! - Local coordinate frame invariants to prevent catastrophic cancellation
//! - Conservative interval arithmetic & 3D bounding boxes
//! - Stack-allocated Bernstein & B-spline basis evaluators up to 3rd derivative
//! - Rational (NURBS) derivative quotient rule up to 3rd order
//! - Pure-Rust Shewchuk adaptive exact geometric predicates

pub mod basis;
pub mod bvh;
pub mod frame;
pub mod interval;
pub mod linalg;
pub mod parallel;
pub mod predicates;
pub mod sparse;
pub mod vec;

pub use basis::{
    MAX_BEZIER_DEGREE, bernstein_all_derivs, bspline_basis_derivs, bspline_basis_derivs_stack,
    find_knot_span, rational_curve_derivs, rational_surface_derivs,
};
pub use bvh::Bvh3;
pub use frame::LocalFrame;
pub use interval::{Interval, IntervalBox3};
pub use linalg::solve_spd_multi_rhs;
pub use parallel::parallel_map;
pub use predicates::{
    Tolerances, incircle_2d, insphere_3d, orient_2d, orient_3d, point_in_tet_exact,
    segments_intersect_2d_exact,
};
pub use sparse::{CsrMatrix, PcgResult, SparseTripletBuilder};
pub use vec::{DVec2, DVec3, DVec4};
