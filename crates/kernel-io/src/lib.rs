//! Native pure-Rust CAD interoperability for Aether Kernel:
//! - Curves, surfaces and trimmed surfaces to and from **IGES 5.3** ([`export_nurbs_model_iges`],
//!   [`import_iges_file`]) and **STEP** ([`export_nurbs_model_step`], [`import_step_nurbs`])
//! - Binary **glTF 2.0 (`.glb`)** exporter with vertex-color curvature / Zebra attributes
//! - Binary **STL** exporter for rapid prototyping

pub mod iges;
pub mod mesh;
pub mod step;
pub(crate) mod trims;

pub use iges::error::IgesError;
pub use iges::read::{IgesImportResult, import_iges_file};
pub use iges::write::export_nurbs_model_iges;
pub use mesh::data::IndexedMeshData;
pub use mesh::gltf::export_mesh_glb;
pub use mesh::obj::{export_mesh_obj, import_mesh_obj};
pub use mesh::ply::{export_mesh_ply_ascii, export_mesh_ply_binary, import_mesh_ply};
pub use mesh::stl::export_mesh_stl_binary;
pub use mesh::threemf::{export_mesh_3mf_model_xml, export_mesh_3mf_zip};
pub use step::error::StepImportError;
pub use step::read::{StepNurbsImport, import_step_nurbs};
pub use step::write::{StepWriter, export_nurbs_model_step};
pub use trims::NurbsModelRef;
