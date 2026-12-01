//! High-level SDK, JSON-RPC Bridge, Offline WebGL2 Inspector, and Live Interactive CAD Workbench
//! Server for Aether Kernel (100% pure Rust, `#![forbid(unsafe_code)]`, zero external crates):
//! - Handle-based `AetherSession` wrapping Class-A surfacing, B-Rep Booleans, and STEP round-trip
//! - Zero-dependency JSON-RPC command dispatcher (`AetherSession::execute_json`) + companion C header
//! - Self-contained offline HTML5 + WebGL2 Class-A Studio Visual Inspector (`generate_class_a_webgl_inspector`)
//! - Live interactive 5-studio parametric CAD Workbench HTTP/1.1 server (`serve_workbench`) with
//!   real-time CV sculpting, curved B-Rep Booleans, Choi & Ju fillets, SubD, Sparse SDF, and
//!   one-click STEP AP242 / glTF 2.0 (`.glb`) / binary STL export

pub mod server;
pub mod session;
pub mod viewer;
pub mod workbench;
pub mod workbench_ui;

pub use server::serve_workbench;
pub use session::{AetherSession, SdkError, SolidHandle, SurfaceHandle};
pub use viewer::{ViewerModel, base64_encode, generate_class_a_webgl_inspector};
pub use workbench::{WorkbenchOutput, evaluate_workbench_json};
pub use workbench_ui::workbench_html;
