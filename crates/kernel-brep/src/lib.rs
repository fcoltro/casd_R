//! Modern Generational-Arena B-Rep Engine with Built-In Topological Naming (Provenance DAG):
//! - Strongly-typed generational handles (`VertexId`, `FaceId`, `SolidId`, `TrimmedFaceId`)
//! - Built-in Persistent Topological Naming (`ProvenanceDag`) surviving Boolean splits & merges
//! - Euler-Poincaré manifold validator (`validate_solid`)
//! - Exact 3D solid Boolean operations (`Union`, `Difference`, `Intersection`)
//! - Half-edge / Co-edge `TrimmedBRep` with conforming 2D CDT (`constrained_delaunay_2d`)
//!   and curved-surface SSI Booleans (`curved_boolean_op`)

pub mod arena;
pub mod boolean;
pub mod cdt;
pub mod curved_boolean;
pub mod provenance;
pub mod topology;
pub mod trimmed;

pub use arena::{Arena, CoEdgeId, EdgeId, FaceId, FeatureId, LoopId, SolidId, TrimmedFaceId, VertexId};
pub use boolean::{BooleanOp, boolean_op};
pub use cdt::{CdtMesh2D, constrained_delaunay_2d, point_in_polygon_2d};
pub use curved_boolean::{
    SolidOracle, TrimmedSolid, create_trimmed_box, create_trimmed_cylinder,
    create_trimmed_cylinder_with_frame, create_trimmed_sphere, curved_boolean_op,
    mesh_signed_volume, tessellate_trimmed_solid,
};
pub use provenance::{PersistentTag, ProvenanceDag, ProvenanceOp, ProvenanceRecord};
pub use topology::{BRep, Face, ManifoldReport, Solid, SolidEdge, SurfaceGeom, Vertex};
pub use trimmed::{CoEdge, TrimLoop, TrimmedBRep, TrimmedEdge, TrimmedFace, TrimmedFaceMesh};
