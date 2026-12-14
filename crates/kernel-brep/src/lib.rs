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
pub mod curved_ops;
pub mod direct_edit;
pub mod features;
pub mod mold;
pub mod provenance;
pub mod recognition;
pub mod topology;
pub mod trimmed;

pub use arena::{Arena, CoEdgeId, EdgeId, FaceId, FeatureId, LoopId, SolidId, TrimmedFaceId, VertexId};
pub use boolean::{BooleanOp, boolean_op};
pub use cdt::{CdtMesh2D, constrained_delaunay_2d, point_in_polygon_2d};
pub use curved_boolean::{
    FaceSplitRegion, SolidOracle, TrimmedSolid, brep_solid_to_trimmed_solid, create_trimmed_box,
    create_trimmed_cone, create_trimmed_cone_with_frame, create_trimmed_cylinder,
    create_trimmed_cylinder_with_frame, create_trimmed_sphere, create_trimmed_torus,
    create_trimmed_torus_with_frame, curved_boolean_op, intersect_surface_geoms, mesh_centroid,
    mesh_signed_volume, mesh_surface_area, split_trimmed_face_by_pcurves,
    tessellate_trimmed_solid, validate_trimmed_solid,
};
pub use curved_ops::{offset_surface_geom, shell_trimmed_solid};
pub use direct_edit::{delete_faces_and_heal, imprint_and_offset_face, imprint_polygon_on_face};
pub use features::{add_rib_feature, apply_draft_to_faces};
pub use mold::{MoldAnalysisReport, MoldFaceClass, analyze_moldability, split_mold_core_cavity};
pub use provenance::{
    EdgeResolution, FaceResolution, PersistentEdgeRef, PersistentFaceRef, PersistentTag,
    ProvenanceDag, ProvenanceOp, ProvenanceRecord, ResolutionMethod,
};
pub use recognition::{
    FeatureRecognitionReport, RecognizedFeature, defeature_brep_solid, defeature_trimmed_holes,
    recognize_brep_features, recognize_trimmed_features,
};
pub use topology::{BRep, Face, ManifoldReport, Solid, SolidEdge, SurfaceGeom, Vertex};
pub use trimmed::{
    CoEdge, TrimLoop, TrimmedBRep, TrimmedEdge, TrimmedFace, TrimmedFaceMesh, TrimmedSolidReport,
};
