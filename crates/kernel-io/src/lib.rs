//! Native pure-Rust CAD interoperability for Aether Kernel:
//! - Curves, surfaces and trimmed surfaces to and from **IGES 5.3** ([`export_nurbs_model_iges`],
//!   [`import_iges_file`]) and **STEP** ([`export_nurbs_model_step`], [`import_step_nurbs`])
//! - Binary **glTF 2.0 (`.glb`)** exporter with vertex-color curvature / Zebra attributes
//! - Binary **STL** exporter for rapid prototyping

pub mod gltf;
pub mod iges;
pub mod mesh_formats;
pub mod nurbs_trim;
mod part21;
mod step_faces;
pub mod step_nurbs;
pub mod step_writer;
pub mod stl;
pub mod threemf;

pub use gltf::export_mesh_glb;
pub use iges::{IgesError, IgesImportResult, export_nurbs_model_iges, import_iges_file};
pub use mesh_formats::{
    IndexedMeshData, export_mesh_obj, export_mesh_ply_ascii, export_mesh_ply_binary,
    import_mesh_obj, import_mesh_ply,
};
pub use nurbs_trim::NurbsModelRef;
pub use part21::StepImportError;
pub use step_nurbs::{StepNurbsImport, import_step_nurbs};
pub use step_writer::{
    StepWriter, export_nurbs_model_step,
};
pub use stl::export_mesh_stl_binary;
pub use threemf::{export_mesh_3mf_model_xml, export_mesh_3mf_zip};
