//! Variational and genuine multi-sided surfacing engine for Aether Kernel:
//! - Regular N-gon domain with Mean-Value generalized barycentric coordinates
//! - Genuine N-sided ribbon-based multi-sided patches (Várady, Salvi & Vaitkus)
//!   with exact G0/G1/G2 boundary interpolation and interior bubble sculpting
//! - xNURBS patches: one NURBS surface of least bending through curves, points and tangents
//! - N-sided fill of NURBS curves, surface edges and curves-on-surface with G0-G3 boundaries
//! - Concentric N-gon watertight tessellation

mod band;
pub mod bspline_xnurbs;
pub mod domain;
mod error;
pub mod fill;
pub mod ribbon;
pub mod tessellate;

pub use bspline_xnurbs::{
    AdaptiveXnurbsConfig, AdaptiveXnurbsResult, GeometricConstraint, solve_adaptive_xnurbs,
};
pub use domain::PolygonDomain;
pub use error::VariationalError;
pub use fill::{
    FillBoundary, FillDomain, FillError, FillOptions, FillPatchNetwork, FillResult, FillSide,
    FillSideReport, fill_surface,
};
pub use ribbon::{BoundaryRibbon, MultiSidedPatch, MultiSidedPatchError};
pub use tessellate::{MultiSidedMesh, tessellate_multi_sided};
