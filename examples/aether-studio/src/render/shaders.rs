//! The shaders.

pub(crate) const WGSL_BACKDROP: &str = include_str!("shaders/backdrop.wgsl");

pub(crate) const WGSL_FLOOR: &str = include_str!("shaders/floor.wgsl");

pub(crate) const WGSL_SURFACE: &str = include_str!("shaders/surface.wgsl");

pub(crate) const WGSL_COLOR_MESH: &str = include_str!("shaders/color_mesh.wgsl");

pub(crate) const WGSL_THICK_LINE: &str = include_str!("shaders/thick_line.wgsl");

pub(crate) const WGSL_POINT: &str = include_str!("shaders/point.wgsl");

pub(crate) const WGSL_BLIT: &str = include_str!("shaders/blit.wgsl");

/// The vertex shader, and how a pixel finds its place on the surface. Goes with the shading of
/// the triangles.
pub(crate) const WGSL_EXACT: &str = include_str!("shaders/exact.wgsl");
