//! Blend surfaces between NURBS surfaces: [`surface_fillet()`] between two surfaces,
//! [`freeform_blend()`] between two edges or curves, [`tubular_offset()`] rails along a curve and
//! [`corner_blend()`] between three or more fillets. Each is refined until its measured continuity
//! meets the tolerances, and gives the trims of the surfaces it touches.

pub mod corner_blend;
pub mod error;
pub mod freeform_blend;
pub(crate) mod offset;
pub(crate) mod rail;
pub mod surfaces;
pub mod tubular_offset;

pub use corner_blend::{CornerBlendOptions, CornerBlendResult, CornerFillet, corner_blend};
pub use error::FilletError;
pub use freeform_blend::{BlendSide, FreeformBlendOptions, FreeformBlendResult, freeform_blend};
pub use rail::tolerances::BlendTolerances;
pub use rail::trim::BlendRail;
pub use surfaces::fillet::surface_fillet;
pub use surfaces::options::{FilletSection, SizeLaw, SurfaceFilletOptions, SurfaceFilletResult};
pub use tubular_offset::{TubeRail, TubularOffsetResult, tubular_offset};
