//! 2D Parametric Sketch Geometric Constraint Solver (GCS) & Mechanical CAD Feature Tree
//! for Aether Kernel (pure Rust, `#![forbid(unsafe_code)]`, zero external dependencies):
//! - 2D Sketch entities (`Point2`, `Line2`, `Circle2`, `Arc2`) & 15 geometric/dimensional constraints
//! - Damped Levenberg–Marquardt nonlinear least-squares solver (`Sketch2D::solve`) with DOF analysis
//! - Mechanical 3D Feature Operators: `extrude_profile_brep` (with exact planar **Draft**),
//!   `extrude_profile_with_holes_trimmed` (with CDT holes), exact rational NURBS `revolve_profile_nurbs`,
//!   and watertight thin-walled `shell_brep_solid`
//! - Parametric Feature History Tree (`ParametricBracketModel`) with live replay & `ProvenanceDag` TNP

pub mod curves2d;
pub mod features;
pub mod formula;
pub mod history;
pub mod sketch;

pub use curves2d::{
    EllipseArc2D, create_arc_slot_2d, create_straight_slot_2d, offset_polygon_filleted_2d,
    polygon_signed_area_2d,
};
pub use features::{
    ExtrudeResult, draft_brep_face, extrude_profile_brep, extrude_profile_with_holes_trimmed,
    offset_polygon_2d, revolve_profile_brep, revolve_profile_nurbs, shell_brep_solid,
};
pub use formula::{FormulaError, ParamSheet, eval_formula};
pub use history::{
    FeatureNode, FeatureOp, FeatureTreeRebuild, ParamExpr, ParametricBracketModel, ParametricPart,
    PartRebuildResult,
};
pub use sketch::{
    Arc2, Arc2Id, Circle2, Circle2Id, Constraint2D, Line2, Line2Id, Point2, Point2Id, Sketch2D,
    SketchDiagnostics, SketchError, SketchSolveStatus, SolveReport, SolverConfig, Spline2,
    Spline2Id,
};
