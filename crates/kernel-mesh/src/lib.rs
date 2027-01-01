//! Mesh Repair, Decimation & Exact Mass-Inertia Tensor Engine
//! for Aether Kernel (pure Rust Edition 2024, `#![forbid(unsafe_code)]`, zero external deps):
//! - Exact Mirtich/Eberly polyhedral divergence-theorem Mass, Centroid, 3x3 Inertia Tensor &
//!   cyclic Jacobi Principal Moments / Principal Axes (`compute_mass_properties`)
//! - Mesh diagnostics & automated watertight repair (`inspect_mesh`, `repair_mesh`: welding,
//!   degeneracy removal, BFS winding harmonization, and ear-clipping hole filling)

pub mod edit;
pub mod measure;

pub use edit::remesh::{min_triangle_angle_deg, remesh_isotropic};
pub use edit::repair::{MeshDiagnostics, inspect_mesh, repair_mesh};
pub use edit::simplify::simplify_mesh_qem;
pub use measure::distance::{DistanceQueryResult, shortest_distance_meshes};
pub use measure::inertia::{MassProperties, compute_mass_properties, jacobi_eig_3x3};
pub use measure::section::{SectionSlice, section_slice_mesh};
