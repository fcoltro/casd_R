//! Variational and genuine multi-sided surfacing engine for Aether Kernel:
//! - Regular N-gon domain with Mean-Value generalized barycentric coordinates
//! - Genuine N-sided ribbon-based multi-sided patches (Várady, Salvi & Vaitkus)
//!   with exact G0/G1/G2 boundary interpolation and interior bubble sculpting
//! - XNurbs-style constrained variational surface solver (thin-plate + MVS energy
//!   minimization with G0/G1/G2 boundary & interior guide constraints)
//! - N-sided fill of NURBS curves, surface edges and curves-on-surface with G0-G3 boundaries
//! - Concentric N-gon watertight tessellation & Wavefront `.obj` export

mod band;
pub mod bspline_xnurbs;
pub mod domain;
pub mod fill;
pub mod ribbon;
pub mod tessellate;
pub mod xnurbs;

pub use bspline_xnurbs::{
    AdaptiveXnurbsConfig, AdaptiveXnurbsResult, GeometricConstraint, solve_adaptive_xnurbs,
};
pub use domain::PolygonDomain;
pub use fill::{
    FillBoundary, FillDomain, FillError, FillOptions, FillPatchNetwork, FillResult, FillSide,
    FillSideReport, fill_surface,
};
pub use ribbon::{BoundaryRibbon, MultiSidedPatch, MultiSidedPatchError};
pub use tessellate::{MultiSidedMesh, tessellate_multi_sided};
pub use xnurbs::{
    PointConstraint, VariationalConfig, VariationalError, VariationalResult,
    solve_variational_surface,
};
