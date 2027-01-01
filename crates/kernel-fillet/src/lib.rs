//! Blend surfaces between NURBS surfaces: [`surface_fillet()`] between two surfaces,
//! [`freeform_blend()`] between two edges or curves, [`tubular_offset()`] rails along a curve and
//! [`corner_blend()`] between three or more fillets. Each is refined until its measured continuity
//! meets the tolerances, and gives the trims of the surfaces it touches.

pub mod corner_blend;
mod error;
pub mod freeform_blend;
mod offset;
mod rail;
pub mod surface_fillet;
pub mod tubular_offset;

pub use error::FilletError;
pub use corner_blend::{CornerBlendOptions, CornerBlendResult, CornerFillet, corner_blend};
pub use freeform_blend::{BlendSide, FreeformBlendOptions, FreeformBlendResult, freeform_blend};
pub use rail::{BlendRail, BlendTolerances};
pub use surface_fillet::{
    FilletSection, SizeLaw, SurfaceFilletOptions, SurfaceFilletResult, surface_fillet,
};
pub use tubular_offset::{TubeRail, TubularOffsetResult, tubular_offset};
