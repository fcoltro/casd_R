//! Native pure-Rust CAD interoperability for Aether Kernel:
//! - Pure NURBS exchange, free of any B-Rep crate: curves, surfaces and trimmed surfaces to and from
//!   **IGES 5.3** ([`export_nurbs_model_iges`], [`import_iges_file`]) and **STEP**
//!   ([`export_nurbs_model_step`], [`import_step_nurbs`])
//! - ISO 10303-21 STEP AP242 **Exporter** (Class-A Bézier, rational NURBS, manifold B-Rep, trimmed holes)
//! - ISO 10303-21 STEP AP242 **Parser / Importer** (`import_step_ap242`) with lossless round-trip
//! - Binary **glTF 2.0 (`.glb`)** exporter with vertex-color curvature / Zebra attributes
//! - Binary **STL** exporter for additive SDF lattices & rapid prototyping

#[cfg(feature = "mesh")]
pub mod gltf;
pub mod iges;
#[cfg(feature = "mesh")]
pub mod mesh_formats;
pub mod nurbs_trim;
mod part21;
#[cfg(feature = "brep")]
pub mod pmi;
#[cfg(feature = "brep")]
pub mod step_ap242;
#[cfg(feature = "brep")]
pub mod step_reader;
pub mod step_nurbs;
pub mod step_writer;
#[cfg(feature = "mesh")]
pub mod stl;
#[cfg(feature = "mesh")]
pub mod threemf;

#[cfg(feature = "mesh")]
pub use gltf::export_mesh_glb;
pub use iges::{IgesError, IgesImportResult, export_nurbs_iges, export_nurbs_model_iges, import_iges_file};
#[cfg(feature = "mesh")]
pub use mesh_formats::{
    IndexedMeshData, export_mesh_obj, export_mesh_ply_ascii, export_mesh_ply_binary,
    import_mesh_obj, import_mesh_ply,
};
#[cfg(feature = "brep")]
pub use pmi::{
    GdtKind, StepColorRgb, StepDatum, StepGeometricTolerance, StepLayerStyle, StepPmiData,
    export_brep_solid_step_with_pmi, export_trimmed_solid_step_with_pmi, extract_step_pmi,
};
#[cfg(feature = "brep")]
pub use step_ap242::{export_brep_solid_step, export_trimmed_brep_step, export_trimmed_solid_step};
#[cfg(feature = "brep")]
pub use step_reader::{StepImportResult, import_step_ap242};
pub use nurbs_trim::NurbsModelRef;
pub use part21::StepImportError;
pub use step_nurbs::{StepNurbsImport, import_step_nurbs};
pub use step_writer::{
    StepWriter, export_bezier_surfaces_step, export_nurbs_model_step, export_nurbs_surfaces_step,
};
#[cfg(feature = "mesh")]
pub use stl::export_mesh_stl_binary;
#[cfg(feature = "mesh")]
pub use threemf::{export_mesh_3mf_model_xml, export_mesh_3mf_zip, extract_3mf_zip_entries};
