//! Hybrid Implicit / Signed Distance Field (SDF) engine for Aether Kernel:
//! - Exact SDF primitives (`SdfSphere`, `SdfBox`, `SdfCylinder`)
//! - Smooth & sharp CSG operations (`SmoothUnion`, `SmoothSubtract`, `SmoothIntersect`)
//! - TPMS Gyroid lattice fields (`GyroidLattice`) for aerospace/additive manufacturing
//! - Parallel (`std::thread::scope`) Marching Tetrahedra watertight isosurface extractor
//! - Sharp-feature **Dual Contouring** (`extract_dual_contour`, Ju et al. SIGGRAPH 2002)
//!   with exact `3x3` QEF Cholesky vertex solving

pub mod dual_contour;
pub mod field;
pub mod mesh;
pub mod octree_dc;

pub use dual_contour::{DualContourConfig, extract_dual_contour};
pub use field::{
    GyroidLattice, SdfBox, SdfCylinder, SdfField, SdfSphere, SmoothIntersect, SmoothSubtract,
    SmoothUnion,
};
pub use mesh::{SdfMesh, extract_isosurface};
pub use octree_dc::{
    SparseDualContourConfig, SparseDualContourResult, extract_dual_contour_sparse,
};
