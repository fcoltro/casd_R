//! Rolling-ball edge fillets & setback vertex blends for Aether Kernel:
//! - Exact rational NURBS G1 rolling-ball fillets (constant & variable radius)
//! - Class-A single-span Degree-5 G2 curvature-continuous surface fillets (Alias-style)
//! - Alias-style NURBS tools: [`surface_fillet()`], [`freeform_blend()`], [`tubular_offset()`] and
//!   [`corner_blend()`], refined until their measured continuity meets the tolerances
//! - Várady & Rockwood setback vertex blends powered by `kernel-variational`'s genuine N-sided patches

pub mod corner_blend;
pub mod curved_fillet;
#[cfg(feature = "brep")]
pub mod edge_ops;
#[cfg(feature = "brep")]
pub mod network;
pub mod freeform_blend;
mod rail;
pub mod rolling_ball;
pub mod setback;
pub mod surface_fillet;
pub mod tubular_offset;

#[cfg(feature = "brep")]
pub use curved_fillet::{
    apply_curved_fillet_to_trimmed_solid, create_curved_rolling_ball_fillet_geoms,
};
pub use curved_fillet::{
    CurvedFilletResult, G2CurvedFilletResult, OffsetSurface, create_curved_rolling_ball_fillet,
    create_g2_curved_fillet, create_variable_curved_fillet,
};
#[cfg(feature = "brep")]
pub use edge_ops::{
    EdgeChamferResult, EdgeFilletResult, chamfer_brep_edge, chamfer_brep_edge_asymmetric,
    chamfer_brep_edges, chamfer_brep_edges_asymmetric, expand_tangent_edge_chain,
    fillet_brep_edge, fillet_brep_edge_variable, fillet_brep_edges, fillet_brep_edges_variable,
};
#[cfg(feature = "brep")]
pub use network::{
    CornerEdgeSpec, CurvedChainFilletSpec, CurvedFilletChainResult, GeneralSetbackBlendResult,
    MixedEdgeBlendOp, MixedEdgeBlendResult, apply_curved_fillet_chain_to_trimmed_solid,
    apply_mixed_edge_operations, create_general_n_edge_setback_blend,
    find_trimmed_solid_face_adjacencies,
};
pub use rolling_ball::{
    FilletError, FilletRadius, create_g1_rolling_ball_fillet, create_g2_class_a_fillet,
};
pub use setback::{SetbackCornerResult, create_box_corner_setback_blend};

pub use corner_blend::{CornerBlendOptions, CornerBlendResult, CornerFillet, corner_blend};
pub use freeform_blend::{BlendSide, FreeformBlendOptions, FreeformBlendResult, freeform_blend};
pub use rail::{BlendRail, BlendTolerances};
pub use surface_fillet::{
    FilletSection, SizeLaw, SurfaceFilletOptions, SurfaceFilletResult, surface_fillet,
};
pub use tubular_offset::{TubeRail, TubularOffsetResult, tubular_offset};
