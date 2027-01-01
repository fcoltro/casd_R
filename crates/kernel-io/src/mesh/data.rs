//! What is read from a file of triangles.

use kernel_math::DVec3;

/// Portable indexed triangle mesh container for Wavefront `.obj` and Stanford `.ply` exchange.
#[derive(Debug, Clone, Default)]
pub struct IndexedMeshData {
    pub positions: Vec<DVec3>,
    pub normals: Vec<DVec3>,
    pub colors_rgb: Option<Vec<[u8; 3]>>,
    pub triangles: Vec<[u32; 3]>,
}
