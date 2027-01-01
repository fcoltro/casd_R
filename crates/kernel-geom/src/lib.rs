//! Unified geometry engine for Aether Kernel:
//! - First-class Class-A Single-Span Bézier curves & surfaces (Degrees 1..=11)
//! - General rational NURBS curves & surfaces with Boehm knot insertion
//! - Exact analytic primitives (Plane, Cylinder, Sphere, Cone, Torus)
//! - Class-A surface constructors: Loft/Skinning, 1-Rail & 2-Rail Sweep (Bishop RMF),
//!   Coons & Gordon curve networks, and 3D Curve-on-Surface (CoS) projection

pub mod analytic;
pub mod bezier;
pub mod construct;
pub mod curve_tools;
pub mod features;
pub mod nurbs;
pub mod shapes;
pub mod surface_tools;
pub mod traits;
pub mod trimmed_nurbs;

pub use analytic::{Axis3, Cone, Cylinder, Plane, Sphere, Torus};
pub use bezier::{BezierCurve, BezierSurface, CurveEnd, EdgeSide};
pub use construct::{
    BishopFrame, CurveOnSurface, compute_bishop_frames, coons_patch, extrude_curve_to_nurbs,
    gordon_surface, interpolate_surface_grid, join_nurbs_curves, loft_curves,
    project_curve_onto_surface, sweep_one_rail, sweep_one_rail_positioned, sweep_two_rails,
};
pub use curve_tools::{
    AttachMode, BlendCurveConfig, CurveContinuity, CurveExtendMode, CurveFilletMode,
    CurveFilletResult, OffsetCurveResult, Parameterization, ProjectMode, RebuildCurveResult,
    attach_curves, blend_curves, compute_curve_params, extend_curve, fillet_curves,
    interpolate_ep_curve, offset_curve_nurbs, project_curve_onto_surface_directed, rebuild_curve,
};
pub use features::{
    HelixSpec, LoftEndConstraint, create_helix_curve, create_helical_spring_surface,
    create_helical_thread_surface, eval_helix_point, loft_curves_g1_g2, sweep_variable_profile,
};
pub use nurbs::{NurbsCurve, NurbsSurface};
pub use shapes::join_exact;
pub use surface_tools::{
    BoundaryContinuity, CrossBoundarySource, FlangeEdge, OffsetSurfaceResult, RebuildSurfaceResult,
    SquareEdgeConstraint, SquareSurfaceResult, SurfaceExplicitControl, SurfaceExtendMode,
    draft_surface, extend_surface, flange_surface, min_principal_radius, offset_surface_nurbs,
    principal_curvatures, rebuild_surface, square_surface,
};
pub use traits::{
    CertifiedPatchBounds, CurveEval, GeomError, ParametricCurve, ParametricSurface, SurfaceEval,
};
pub use trimmed_nurbs::{
    TrimConvertResult, TrimLoop2D, TrimmedNurbsSurface, trim_convert_four_sided,
};
