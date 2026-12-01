//! SubD-to-NURBS / Class-A Bézier & Exact `G1` Gregory Patch bridge for Aether Kernel:
//! - Arbitrary-valence polyhedral SubD control nets (`SubdControlNet`)
//! - Exact Catmull–Clark subdivision (closed manifolds & boundary-preserving open meshes)
//! - Exact bi-cubic B-spline → `BezierSurface` extraction on regular valence-4 faces
//! - Loop & Schaefer (2008/2009) exact rational bicubic `GregoryPatch` caps around
//!   extraordinary vertices (`valence != 4`), guaranteeing exact `G1` (`0°` normal jump)
//!   across every edge (including EV-to-EV and regular-to-EV seams)

pub mod convert;
pub mod g2_cap;
pub mod gregory;
pub mod mesh;

pub use convert::{SubdConversionResult, SubdError, subd_to_bezier_patches};
pub use g2_cap::{
    SubdPolynomialG2Complex, measure_polynomial_complex_continuity, subd_to_polynomial_g2_patches,
};
pub use gregory::{
    GregoryPatch, SubdGregoryComplex, SubdPatch, measure_gregory_complex_continuity,
    subd_to_gregory_patches,
};
pub use mesh::SubdControlNet;
