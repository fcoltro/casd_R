//! OBJ files.

use std::fmt::Write as _;

use kernel_math::DVec3;

use crate::mesh::data::IndexedMeshData;

/// Exports an indexed triangle mesh to standard **Wavefront `.obj`** ASCII format.
pub fn export_mesh_obj(
    object_name: &str,
    positions: &[DVec3],
    normals: Option<&[DVec3]>,
    triangles: &[[u32; 3]],
) -> String {
    let mut out = String::with_capacity(positions.len() * 48 + triangles.len() * 32 + 128);
    let _ = writeln!(out, "# Aether Kernel Wavefront OBJ Export");
    let _ = writeln!(out, "o {object_name}");
    for p in positions {
        let _ = writeln!(out, "v {:.9} {:.9} {:.9}", p.x, p.y, p.z);
    }
    let has_n = normals.is_some_and(|n| n.len() == positions.len());
    if let Some(nrms) = normals
        && has_n
    {
        for n in nrms {
            let _ = writeln!(out, "vn {:.9} {:.9} {:.9}", n.x, n.y, n.z);
        }
    }
    for &[a, b, c] in triangles {
        let (i, j, k) = (a + 1, b + 1, c + 1);
        if has_n {
            let _ = writeln!(out, "f {i}//{i} {j}//{j} {k}//{k}");
        } else {
            let _ = writeln!(out, "f {i} {j} {k}");
        }
    }
    out
}

/// Parses a **Wavefront `.obj`** ASCII string (supporting `v`, `vn`, `f i`, `f i/t`, `f i//n`,
/// `f i/t/n`, negative relative indices, and fan triangulation of quads/n-gons).
pub fn import_mesh_obj(obj_text: &str) -> IndexedMeshData {
    let mut positions = Vec::new();
    let mut normals = Vec::new();
    let mut triangles = Vec::new();

    for raw in obj_text.lines() {
        let line = raw.trim();
        if line.is_empty() || line.starts_with('#') {
            continue;
        }
        let mut parts = line.split_whitespace();
        let Some(tag) = parts.next() else {
            continue;
        };
        match tag {
            "v" => {
                let nums: Vec<f64> = parts
                    .take(3)
                    .filter_map(|s| s.parse::<f64>().ok())
                    .collect();
                if nums.len() == 3 {
                    positions.push(DVec3::new(nums[0], nums[1], nums[2]));
                }
            }
            "vn" => {
                let nums: Vec<f64> = parts
                    .take(3)
                    .filter_map(|s| s.parse::<f64>().ok())
                    .collect();
                if nums.len() == 3 {
                    normals.push(DVec3::new(nums[0], nums[1], nums[2]));
                }
            }
            "f" => {
                let n_v = positions.len() as isize;
                let mut face_idx: Vec<u32> = Vec::new();
                for tok in parts {
                    let v_str = tok.split('/').next().unwrap_or("");
                    if let Ok(raw_i) = v_str.parse::<isize>() {
                        let resolved = if raw_i > 0 {
                            raw_i - 1
                        } else if raw_i < 0 {
                            n_v + raw_i
                        } else {
                            continue;
                        };
                        if resolved >= 0 && (resolved as usize) < positions.len() {
                            face_idx.push(resolved as u32);
                        }
                    }
                }
                for k in 1..face_idx.len().saturating_sub(1) {
                    triangles.push([face_idx[0], face_idx[k], face_idx[k + 1]]);
                }
            }
            _ => {}
        }
    }

    IndexedMeshData {
        positions,
        normals,
        colors_rgb: None,
        triangles,
    }
}
