//! Variational and genuine multi-sided surfacing engine for Aether Kernel:
//! - Regular N-gon domain with Mean-Value generalized barycentric coordinates
//! - Genuine N-sided ribbon-based multi-sided patches (Várady, Salvi & Vaitkus)
//!   with exact G0/G1/G2 boundary interpolation and interior bubble sculpting
//! - xNURBS patches: one NURBS surface of least bending through curves, points and tangents
//! - N-sided fill of NURBS curves, surface edges and curves-on-surface with G0-G3 boundaries
//! - Concentric N-gon watertight tessellation

pub(crate) mod band;
pub mod error;
pub mod fill;
pub mod multi_sided;
pub mod xnurbs;

pub use error::VariationalError;
pub use fill::certify::FillSideReport;
pub use fill::error::FillError;
pub use fill::patches::FillPatchNetwork;
pub use fill::sides::{FillBoundary, FillSide};
pub use fill::surface::{FillDomain, FillOptions, FillResult, fill_surface};
pub use multi_sided::domain::PolygonDomain;
pub use multi_sided::patch::{MultiSidedPatch, MultiSidedPatchError};
pub use multi_sided::ribbon::BoundaryRibbon;
pub use multi_sided::tessellate::{MultiSidedMesh, tessellate_multi_sided};
pub use xnurbs::constraints::GeometricConstraint;
pub use xnurbs::solve::{AdaptiveXnurbsConfig, AdaptiveXnurbsResult, solve_adaptive_xnurbs};
