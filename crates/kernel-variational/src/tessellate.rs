use std::fmt::Write as _;

use kernel_math::{DVec2, DVec3};

use crate::ribbon::MultiSidedPatch;

/// Watertight triangle mesh generated over an arbitrary `N`-sided patch.
#[derive(Debug, Clone)]
pub struct MultiSidedMesh {
    pub positions: Vec<DVec3>,
    pub normals: Vec<DVec3>,
    pub triangles: Vec<[u32; 3]>,
}

impl MultiSidedMesh {
    /// Exports the `N`-sided mesh to Wavefront `.obj` format.
    pub fn to_obj(&self, object_name: &str) -> String {
        let mut out = String::with_capacity(self.positions.len() * 64);
        let _ = writeln!(out, "# Aether Kernel Genuine N-Sided Multi-Sided Patch");
        let _ = writeln!(out, "o {object_name}");
        for p in &self.positions {
            let _ = writeln!(out, "v {:.9} {:.9} {:.9}", p.x, p.y, p.z);
        }
        for n in &self.normals {
            let _ = writeln!(out, "vn {:.9} {:.9} {:.9}", n.x, n.y, n.z);
        }
        for &[a, b, c] in &self.triangles {
            let (i, j, k) = (a + 1, b + 1, c + 1);
            let _ = writeln!(out, "f {i}//{i} {j}//{j} {k}//{k}");
        }
        out
    }
}

/// Generates a symmetrical, concentric-ring watertight triangle mesh over any `N`-sided
/// `MultiSidedPatch` (`rings >= 2`, total vertices = `1 + N * rings * (rings + 1) / 2`).
pub fn tessellate_multi_sided(patch: &MultiSidedPatch, rings: usize) -> MultiSidedMesh {
    let n = patch.sides();
    let rings = rings.max(2);
    let dom = patch.domain();

    let mut positions = Vec::new();
    let mut normals = Vec::new();
    let mut triangles = Vec::new();

    // Vertex 0: center of the N-gon
    let (c_pos, c_norm) = patch.evaluate_point_normal(DVec2::ZERO);
    positions.push(c_pos);
    normals.push(c_norm);

    // Track starting vertex index of each ring `r in 1..=rings`
    // Ring `r` has `r * n` vertices (each of the N sides subdivided into `r` segments).
    let mut ring_starts = Vec::with_capacity(rings + 1);
    ring_starts.push(0u32);

    for r in 1..=rings {
        ring_starts.push(positions.len() as u32);
        let rad = (r as f64) / (rings as f64);
        for side in 0..n {
            let (va, vb) = dom.edge_vertices(side);
            for k in 0..r {
                let t = (k as f64) / (r as f64);
                let edge_pt = DVec2::new(va.x * (1.0 - t) + vb.x * t, va.y * (1.0 - t) + vb.y * t);
                let dom_pt = DVec2::new(edge_pt.x * rad, edge_pt.y * rad);
                let (pos, norm) = patch.evaluate_point_normal(dom_pt);
                positions.push(pos);
                normals.push(norm);
            }
        }
    }

    // Ring 1 fan triangles around center vertex 0
    let r1 = ring_starts[1];
    for side in 0..n {
        let a = r1 + side as u32;
        let b = r1 + ((side + 1) % n) as u32;
        triangles.push([0, a, b]);
    }

    // Strips between ring `r` and ring `r + 1`
    for r in 1..rings {
        let inner_base = ring_starts[r];
        let outer_base = ring_starts[r + 1];
        let inner_count = (r * n) as u32;
        let outer_count = ((r + 1) * n) as u32;

        for side in 0..n {
            for k in 0..r {
                let i0 = inner_base + ((side * r + k) as u32 % inner_count);
                let i1 = inner_base + ((side * r + k + 1) as u32 % inner_count);
                let o0 = outer_base + ((side * (r + 1) + k) as u32 % outer_count);
                let o1 = outer_base + ((side * (r + 1) + k + 1) as u32 % outer_count);
                let o2 = outer_base + ((side * (r + 1) + k + 2) as u32 % outer_count);

                triangles.push([i0, o0, o1]);
                triangles.push([i0, o1, i1]);
                if k + 1 == r {
                    triangles.push([i1, o1, o2]);
                }
            }
        }
    }

    MultiSidedMesh {
        positions,
        normals,
        triangles,
    }
}
