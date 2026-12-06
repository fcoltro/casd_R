//! Native pure-Rust CAD interoperability for Aether Kernel:
//! - ISO 10303-21 STEP AP242 **Exporter** (Class-A Bézier, rational NURBS, manifold B-Rep, trimmed holes)
//! - ISO 10303-21 STEP AP242 **Parser / Importer** (`import_step_ap242`) with lossless round-trip
//! - Binary **glTF 2.0 (`.glb`)** exporter with vertex-color curvature / Zebra attributes
//! - Binary **STL** exporter for additive SDF lattices & rapid prototyping

pub mod gltf;
pub mod pmi;
pub mod step_ap242;
pub mod step_reader;
pub mod stl;

pub use gltf::export_mesh_glb;
pub use pmi::{
    GdtKind, StepColorRgb, StepDatum, StepGeometricTolerance, StepLayerStyle, StepPmiData,
    export_brep_solid_step_with_pmi, export_trimmed_solid_step_with_pmi, extract_step_pmi,
};
pub use step_ap242::{
    StepWriter, export_bezier_surfaces_step, export_brep_solid_step, export_nurbs_surfaces_step,
    export_trimmed_brep_step, export_trimmed_solid_step,
};
pub use step_reader::{StepImportError, StepImportResult, import_step_ap242};
pub use stl::export_mesh_stl_binary;
