//! Surfaces of least bending for Aether Kernel: one NURBS surface that closes a loop of three or
//! more curves, surface edges and curves on surfaces, meeting each side up to G3.

pub(crate) mod band;
pub mod fill;

pub use fill::certify::FillSideReport;
pub use fill::error::FillError;
pub use fill::patches::FillPatchNetwork;
pub use fill::sides::{FillBoundary, FillSide};
pub use fill::surface::{FillDomain, FillOptions, FillResult, fill_surface};
