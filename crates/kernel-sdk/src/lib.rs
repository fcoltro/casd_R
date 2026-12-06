//! High-level SDK, JSON-RPC Bridge, Offline WebGL2 Inspector, and Live Interactive CAD Workbench
//! Server for Aether Kernel (100% pure Rust, `#![forbid(unsafe_code)]`, zero external crates):
//! - Handle-based `AetherSession` wrapping Class-A surfacing, B-Rep Booleans, and STEP round-trip
//! - Zero-dependency JSON-RPC command dispatcher (`AetherSession::execute_json`) + companion C header
//! - Self-contained offline HTML5 + WebGL2 Class-A Studio Visual Inspector (`generate_class_a_webgl_inspector`)
//! - Live interactive 5-studio parametric CAD Workbench HTTP/1.1 server (`serve_workbench`) with
//!   real-time CV sculpting, curved B-Rep Booleans, Choi & Ju fillets, SubD, Sparse SDF, and
//!   one-click STEP AP242 / glTF 2.0 (`.glb`) / binary STL export
//! - Snapshot-based Undo / Redo / Named-Checkpoint `TransactionLog` (`transactions`)
//! - BVH-accelerated ray casting, exact shortest-distance queries, and arbitrary plane cross-section
//!   slicing (`queries`)
//! - Lossless CRC32-verified native binary `.aetherb` B-Rep persistence (`binary_io`)

pub mod binary_io;
pub mod c_abi;
pub mod pipeline;
pub mod queries;
pub mod server;
pub mod session;
pub mod transactions;
pub mod viewer;
pub mod workbench;
pub mod workbench_ui;

pub use binary_io::{
    BinaryIoError, DecodedBinarySolid, crc32_ieee, decode_assembly_binary,
    decode_brep_solid_binary, decode_brep_solid_binary_with_labels, decode_trimmed_solid_binary,
    encode_assembly_binary, encode_brep_solid_binary, encode_trimmed_solid_binary,
};
pub use c_abi::{AETHER_C_ABI_VERSION_MAJOR, AETHER_C_ABI_VERSION_MINOR, generate_aether_c_header};
pub use pipeline::{HeadlessPipelineConfig, HeadlessPipelineOutput, run_headless_cad_pipeline};
pub use queries::{
    DistanceQueryResult, RayHit, SectionSlice, ray_cast_brep, ray_cast_mesh, ray_cast_trimmed,
    section_slice_brep, section_slice_mesh, shortest_distance_brep_solids,
    shortest_distance_meshes,
};
pub use server::serve_workbench;
pub use session::{AetherSession, SdkError, SolidHandle, SurfaceHandle};
pub use transactions::{BRepSnapshot, KernelDocumentLog, TransactionEntry, TransactionLog};
pub use viewer::{ViewerModel, base64_encode, generate_class_a_webgl_inspector};
pub use workbench::{WorkbenchOutput, evaluate_workbench_json};
pub use workbench_ui::workbench_html;
