//! Unified geometry engine for Aether Kernel:
//! - First-class Class-A Single-Span Bézier curves & surfaces (Degrees 1..=11)
//! - General rational NURBS curves & surfaces with Boehm knot insertion
//! - Exact analytic primitives (Plane, Cylinder, Sphere, Cone, Torus)
//! - Class-A surface constructors: Loft/Skinning, 1-Rail & 2-Rail Sweep (Bishop RMF),
//!   Coons & Gordon curve networks, and 3D Curve-on-Surface (CoS) projection

pub mod curves;
pub mod fitting;
pub mod frame;
pub mod mesh;
pub mod numeric;
pub mod surfaces;
pub mod traits;

pub use curves::attach::{AttachMode, attach_curves};
pub use curves::beside::ruled_beside;
pub use curves::bezier::{BezierCurve, CurveEnd};
pub use curves::blend::{BlendCurveConfig, CurveContinuity, blend_curves};
pub use curves::extend::{CurveExtendMode, extend_curve};
pub use curves::fillet::{CurveFilletMode, CurveFilletResult, fillet_curves};
pub use curves::interpolate::{Parameterization, compute_curve_params, interpolate_ep_curve};
pub use curves::join::{join_exact, join_nurbs_curves};
pub use curves::nurbs::NurbsCurve;
pub use curves::offset::{OffsetCurveResult, offset_curve_nurbs};
pub use curves::on_surface::curve_on_surface;
pub use curves::project::{
    CurveOnSurface, NearestOn, ProjectMode, curve_over_surface, nearest_on_surface,
    project_curve_onto_surface, project_curve_onto_surface_directed,
};
pub use curves::rebuild::{RebuildCurveResult, rebuild_curve};
pub use curves::shapes::HelixSpec;
pub use fitting::{SurfaceExplicitControl, interpolate_surface_grid};
pub use frame::Axis3;
pub use mesh::tessellate::{SurfaceMesh, tessellate_faces};
pub use mesh::triangulate::{CdtMesh2D, constrained_delaunay_2d, point_in_polygon_2d};
pub use surfaces::analytic::{Cone, Cylinder, Plane, Sphere, Torus};
pub use surfaces::basic::BasicSurface;
pub use surfaces::bezier::{BezierSurface, EdgeSide};
pub use surfaces::curvature::{min_principal_radius, principal_curvatures};
pub use surfaces::divide::DividedFace;
pub use surfaces::draft::{FlangeEdge, draft_surface, flange_surface};
pub use surfaces::extend::{SurfaceExtendMode, extend_surface};
pub use surfaces::extrude::extrude_curve_to_nurbs;
pub use surfaces::faces::{box_faces, extrude_faces, flat_face, revolve_faces};
pub use surfaces::grow::{GrowAt, loop_corners};
pub use surfaces::loft::{LeavingLoft, LoftEnd, loft_curves, loft_leaving, loft_loop, loft_strips};
pub use surfaces::network::{NetworkSurface, coons_patch, network_surface};
pub use surfaces::nurbs::NurbsSurface;
pub use surfaces::offset::{OffsetSurfaceResult, offset_surface_nurbs};
pub use surfaces::rebuild::{RebuildSurfaceResult, rebuild_surface};
pub use surfaces::run_on::{RunOn, RunningOn, run_on, side_along};
pub use surfaces::square::{
    BoundaryContinuity, CrossBoundarySource, SquareEdgeConstraint, SquareSurfaceResult,
    square_surface,
};
pub use surfaces::sweep::{
    SweepOptions, SweepSeat, SweepTurn, Swept, frames_along, sweep_one_rail, sweep_two_rails,
    without_weights,
};
pub use surfaces::trim_convert::{TrimConvertResult, trim_convert_four_sided};
pub use surfaces::trimmed::{TrimLoop2D, TrimmedNurbsSurface};
pub use traits::{
    CertifiedPatchBounds, CurveEval, GeomError, ParametricCurve, ParametricSurface, SurfaceEval,
};
