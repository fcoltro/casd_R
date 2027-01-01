//! Core numerical foundations for the Aether geometric kernel (zero external dependencies):
//! - Double-precision vector types (`DVec2`, `DVec3`, `DVec4`)
//! - Exact Cholesky linear algebra solver (`solve_spd_multi_rhs`)
//! - Local coordinate frame invariants to prevent catastrophic cancellation
//! - Outward-rounded NaN-safe interval arithmetic & 3D interval vector enclosures
//! - Arbitrary-precision exact `Dyadic` arithmetic & exact `Sign` / `Undecided` types
//! - Platform-independent fdlibm deterministic elementary functions (`detmath`)
//! - Stack-allocated Bernstein & B-spline basis evaluators up to 3rd derivative
//! - Rational (NURBS) derivative quotient rule up to 3rd order
//! - Range-guarded Shewchuk + exact `Dyadic` geometric predicates (`orient_2d`, `incircle_2d`)

pub mod basis;
pub mod detmath;
pub mod dyadic;
pub mod frame;
pub mod interval;
pub mod linalg;
pub mod predicates;
pub mod sparse;
pub mod vec;

pub use basis::{
    MAX_BEZIER_DEGREE, bernstein_all_derivs, bspline_basis_derivs, bspline_basis_derivs_stack,
    find_knot_span, rational_curve_derivs, rational_surface_derivs,
};
pub use detmath::{cmax, cmin, det_cos, det_sin, ldexp};
pub use dyadic::{Dyadic, Sign, Undecided};
pub use frame::LocalFrame;
pub use interval::{Interval, IntervalBox3};
pub use linalg::solve_spd_multi_rhs;
pub use predicates::{incircle_2d, incircle_2d_sign, orient_2d, orient_2d_sign};
pub use sparse::{CsrMatrix, PcgResult, SparseTripletBuilder};
pub use vec::{DVec2, DVec3, DVec4};
