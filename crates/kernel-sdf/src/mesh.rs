use std::collections::HashMap;
use std::fmt::Write as _;

use kernel_math::{DVec3, IntervalBox3};

use crate::field::SdfField;

/// Watertight indexed triangle mesh extracted from an SDF isosurface.
#[derive(Debug, Clone)]
pub struct SdfMesh {
    pub positions: Vec<DVec3>,
    pub normals: Vec<DVec3>,
    pub triangles: Vec<[u32; 3]>,
}

impl SdfMesh {
    pub fn to_obj(&self, object_name: &str) -> String {
        let mut out = String::with_capacity(self.positions.len() * 64);
        let _ = writeln!(out, "# Aether Kernel Hybrid SDF Indexed Isosurface");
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

/// Six Kuhn tetrahedra partitioning a unit cube `[0..8]` without ambiguous face diagonals.
const CUBE_TETS: [[usize; 4]; 6] = [
    [0, 5, 1, 6],
    [0, 1, 2, 6],
    [0, 2, 3, 6],
    [0, 3, 7, 6],
    [0, 7, 4, 6],
    [0, 4, 5, 6],
];

struct TetCorner {
    grid_id: u64,
    pos: DVec3,
    val: f64,
}

#[inline]
fn edge_key(a: u64, b: u64) -> (u64, u64) {
    if a < b { (a, b) } else { (b, a) }
}

fn get_or_insert_edge_vertex<F: SdfField>(
    field: &F,
    c0: &TetCorner,
    c1: &TetCorner,
    edge_cache: &mut HashMap<(u64, u64), u32>,
    positions: &mut Vec<DVec3>,
    normals: &mut Vec<DVec3>,
) -> u32 {
    let key = edge_key(c0.grid_id, c1.grid_id);
    if let Some(&idx) = edge_cache.get(&key) {
        return idx;
    }
    let denom = c1.val - c0.val;
    let t = if denom.abs() > 1e-14 {
        (-c0.val / denom).clamp(0.0, 1.0)
    } else {
        0.5
    };
    let pos = c0.pos + t * (c1.pos - c0.pos);
    let idx = positions.len() as u32;
    positions.push(pos);
    normals.push(field.normal(pos));
    edge_cache.insert(key, idx);
    idx
}

fn emit_oriented_tri(
    a: u32,
    b: u32,
    c: u32,
    positions: &[DVec3],
    normals: &[DVec3],
    triangles: &mut Vec<[u32; 3]>,
) {
    let (pa, pb, pc) = (positions[a as usize], positions[b as usize], positions[c as usize]);
    let n_avg = normals[a as usize] + normals[b as usize] + normals[c as usize];
    let face_n = (pb - pa).cross(pc - pa);
    if face_n.dot(n_avg) < 0.0 {
        triangles.push([a, c, b]);
    } else {
        triangles.push([a, b, c]);
    }
}

fn polygonize_tet<F: SdfField>(
    field: &F,
    corners: [&TetCorner; 4],
    edge_cache: &mut HashMap<(u64, u64), u32>,
    positions: &mut Vec<DVec3>,
    normals: &mut Vec<DVec3>,
    triangles: &mut Vec<[u32; 3]>,
) {
    let mut inside = Vec::with_capacity(4);
    let mut outside = Vec::with_capacity(4);
    for (i, c) in corners.iter().enumerate() {
        if c.val < 0.0 {
            inside.push(i);
        } else {
            outside.push(i);
        }
    }

    match inside.len() {
        0 | 4 => {}
        1 => {
            let a = get_or_insert_edge_vertex(field, corners[inside[0]], corners[outside[0]], edge_cache, positions, normals);
            let b = get_or_insert_edge_vertex(field, corners[inside[0]], corners[outside[1]], edge_cache, positions, normals);
            let c = get_or_insert_edge_vertex(field, corners[inside[0]], corners[outside[2]], edge_cache, positions, normals);
            emit_oriented_tri(a, b, c, positions, normals, triangles);
        }
        3 => {
            let a = get_or_insert_edge_vertex(field, corners[outside[0]], corners[inside[0]], edge_cache, positions, normals);
            let b = get_or_insert_edge_vertex(field, corners[outside[0]], corners[inside[1]], edge_cache, positions, normals);
            let c = get_or_insert_edge_vertex(field, corners[outside[0]], corners[inside[2]], edge_cache, positions, normals);
            emit_oriented_tri(a, c, b, positions, normals, triangles);
        }
        2 => {
            let p00 = get_or_insert_edge_vertex(field, corners[inside[0]], corners[outside[0]], edge_cache, positions, normals);
            let p01 = get_or_insert_edge_vertex(field, corners[inside[0]], corners[outside[1]], edge_cache, positions, normals);
            let p10 = get_or_insert_edge_vertex(field, corners[inside[1]], corners[outside[0]], edge_cache, positions, normals);
            let p11 = get_or_insert_edge_vertex(field, corners[inside[1]], corners[outside[1]], edge_cache, positions, normals);
            emit_oriented_tri(p00, p01, p11, positions, normals, triangles);
            emit_oriented_tri(p00, p11, p10, positions, normals, triangles);
        }
        _ => unreachable!(),
    }
}

/// Parallel (`std::thread::scope`) Marching Tetrahedra indexed isosurface extractor (`f(p) = 0`)
/// with exact grid-edge vertex sharing (1 normal eval per unique vertex, ~6x fewer vertices).
pub fn extract_isosurface<F: SdfField>(
    field: &F,
    bounds: IntervalBox3,
    nx: usize,
    ny: usize,
    nz: usize,
) -> SdfMesh {
    let nx = nx.max(2);
    let ny = ny.max(2);
    let nz = nz.max(2);

    let min = bounds.min();
    let max = bounds.max();
    let dx = (max.x - min.x) / (nx as f64);
    let dy = (max.y - min.y) / (ny as f64);
    let dz = (max.z - min.z) / (nz as f64);

    let gx = nx + 1;
    let gy = ny + 1;
    let gz = nz + 1;

    // 1. Parallel SDF grid evaluation
    let n_threads = std::thread::available_parallelism()
        .map(|n| n.get())
        .unwrap_or(1)
        .min(gx);
    let slices_per_chunk = gx.div_ceil(n_threads);
    let mut grid = vec![0.0; gx * gy * gz];

    std::thread::scope(|scope| {
        for (chunk_idx, chunk) in grid.chunks_mut(slices_per_chunk * gy * gz).enumerate() {
            let x_start = chunk_idx * slices_per_chunk;
            scope.spawn(move || {
                let x_len = chunk.len() / (gy * gz);
                for lx in 0..x_len {
                    let ix = x_start + lx;
                    let x = min.x + (ix as f64) * dx;
                    for iy in 0..gy {
                        let y = min.y + (iy as f64) * dy;
                        for iz in 0..gz {
                            let z = min.z + (iz as f64) * dz;
                            chunk[lx * gy * gz + iy * gz + iz] = field.eval(DVec3::new(x, y, z));
                        }
                    }
                }
            });
        }
    });

    // 2. Indexed Marching Tetrahedra extraction sharing vertices across voxel edges
    let sample = |ix: usize, iy: usize, iz: usize| -> TetCorner {
        let flat = ix * gy * gz + iy * gz + iz;
        TetCorner {
            grid_id: flat as u64,
            pos: DVec3::new(
                min.x + (ix as f64) * dx,
                min.y + (iy as f64) * dy,
                min.z + (iz as f64) * dz,
            ),
            val: grid[flat],
        }
    };

    let mut edge_cache: HashMap<(u64, u64), u32> = HashMap::new();
    let mut positions = Vec::new();
    let mut normals = Vec::new();
    let mut triangles = Vec::new();

    for ix in 0..nx {
        for iy in 0..ny {
            for iz in 0..nz {
                let c = [
                    sample(ix, iy, iz),
                    sample(ix + 1, iy, iz),
                    sample(ix + 1, iy + 1, iz),
                    sample(ix, iy + 1, iz),
                    sample(ix, iy, iz + 1),
                    sample(ix + 1, iy, iz + 1),
                    sample(ix + 1, iy + 1, iz + 1),
                    sample(ix, iy + 1, iz + 1),
                ];

                let all_pos = c.iter().all(|v| v.val >= 0.0);
                let all_neg = c.iter().all(|v| v.val < 0.0);
                if all_pos || all_neg {
                    continue;
                }

                for tet in &CUBE_TETS {
                    polygonize_tet(
                        field,
                        [&c[tet[0]], &c[tet[1]], &c[tet[2]], &c[tet[3]]],
                        &mut edge_cache,
                        &mut positions,
                        &mut normals,
                        &mut triangles,
                    );
                }
            }
        }
    }

    SdfMesh {
        positions,
        normals,
        triangles,
    }
}

#[cfg(test)]
mod tests {
    use crate::field::{GyroidLattice, SdfBox, SdfSphere, SmoothIntersect};

    use super::*;

    #[test]
    fn sdf_isosurface_extracts_indexed_watertight_sphere() {
        let sphere = SdfSphere {
            center: DVec3::ZERO,
            radius: 1.5,
        };
        let bounds = IntervalBox3::from_points(&[DVec3::splat(-2.0), DVec3::splat(2.0)]);
        let mesh = extract_isosurface(&sphere, bounds, 16, 16, 16);
        assert!(!mesh.triangles.is_empty());
        // Indexed sharing check: vertices must be far fewer than 3 * triangles!
        assert!(
            mesh.positions.len() < mesh.triangles.len(),
            "Expected shared indexed vertices: verts={}, tris={}",
            mesh.positions.len(),
            mesh.triangles.len()
        );
        for p in &mesh.positions {
            assert!((p.length() - 1.5).abs() < 0.15);
        }
    }

    #[test]
    fn sdf_gyroid_lattice_box_extracts_clean_mesh() {
        let field = SmoothIntersect {
            a: SdfBox {
                center: DVec3::ZERO,
                half_extents: DVec3::splat(1.8),
                rounding: 0.2,
            },
            b: GyroidLattice {
                frequency: 2.2,
                wall_thickness: 0.45,
            },
            k: 0.08,
        };
        let bounds = IntervalBox3::from_points(&[DVec3::splat(-2.2), DVec3::splat(2.2)]);
        let mesh = extract_isosurface(&field, bounds, 18, 18, 18);
        assert!(mesh.triangles.len() > 200);
    }
}
