//! PLY files, as text and binary.

use std::fmt::Write as _;

use kernel_math::DVec3;

use crate::mesh::data::IndexedMeshData;

/// Exports an indexed triangle mesh (with optional per-vertex RGB colors) to **Stanford `.ply` ASCII**.
pub fn export_mesh_ply_ascii(
    positions: &[DVec3],
    colors_rgb: Option<&[[u8; 3]]>,
    triangles: &[[u32; 3]],
) -> String {
    let has_c = colors_rgb.is_some_and(|c| c.len() == positions.len());
    let mut out = String::with_capacity(256 + positions.len() * 48 + triangles.len() * 24);
    let _ = writeln!(out, "ply");
    let _ = writeln!(out, "format ascii 1.0");
    let _ = writeln!(out, "comment Aether Kernel Stanford PLY Export");
    let _ = writeln!(out, "element vertex {}", positions.len());
    let _ = writeln!(out, "property float x");
    let _ = writeln!(out, "property float y");
    let _ = writeln!(out, "property float z");
    if has_c {
        let _ = writeln!(out, "property uchar red");
        let _ = writeln!(out, "property uchar green");
        let _ = writeln!(out, "property uchar blue");
    }
    let _ = writeln!(out, "element face {}", triangles.len());
    let _ = writeln!(out, "property list uchar int vertex_indices");
    let _ = writeln!(out, "end_header");

    for (i, p) in positions.iter().enumerate() {
        if let Some(cols) = colors_rgb
            && has_c
        {
            let c = cols[i];
            let _ = writeln!(
                out,
                "{:.7} {:.7} {:.7} {} {} {}",
                p.x, p.y, p.z, c[0], c[1], c[2]
            );
        } else {
            let _ = writeln!(out, "{:.7} {:.7} {:.7}", p.x, p.y, p.z);
        }
    }
    for &[a, b, c] in triangles {
        let _ = writeln!(out, "3 {a} {b} {c}");
    }
    out
}

/// Exports an indexed triangle mesh (with optional per-vertex RGB colors) to **Stanford `.ply` Binary Little-Endian**.
pub fn export_mesh_ply_binary(
    positions: &[DVec3],
    colors_rgb: Option<&[[u8; 3]]>,
    triangles: &[[u32; 3]],
) -> Vec<u8> {
    let has_c = colors_rgb.is_some_and(|c| c.len() == positions.len());
    let mut header = String::with_capacity(256);
    let _ = writeln!(header, "ply");
    let _ = writeln!(header, "format binary_little_endian 1.0");
    let _ = writeln!(header, "comment Aether Kernel Binary PLY Export");
    let _ = writeln!(header, "element vertex {}", positions.len());
    let _ = writeln!(header, "property float x");
    let _ = writeln!(header, "property float y");
    let _ = writeln!(header, "property float z");
    if has_c {
        let _ = writeln!(header, "property uchar red");
        let _ = writeln!(header, "property uchar green");
        let _ = writeln!(header, "property uchar blue");
    }
    let _ = writeln!(header, "element face {}", triangles.len());
    let _ = writeln!(header, "property list uchar int vertex_indices");
    let _ = writeln!(header, "end_header");

    let mut buf = Vec::with_capacity(
        header.len() + positions.len() * (12 + usize::from(has_c) * 3) + triangles.len() * 13,
    );
    buf.extend_from_slice(header.as_bytes());

    for (i, p) in positions.iter().enumerate() {
        buf.extend_from_slice(&(p.x as f32).to_le_bytes());
        buf.extend_from_slice(&(p.y as f32).to_le_bytes());
        buf.extend_from_slice(&(p.z as f32).to_le_bytes());
        if let Some(cols) = colors_rgb
            && has_c
        {
            buf.extend_from_slice(&cols[i]);
        }
    }
    for &[a, b, c] in triangles {
        buf.push(3u8);
        buf.extend_from_slice(&(a as i32).to_le_bytes());
        buf.extend_from_slice(&(b as i32).to_le_bytes());
        buf.extend_from_slice(&(c as i32).to_le_bytes());
    }
    buf
}

/// Parses either ASCII or little-endian Binary **Stanford `.ply`** mesh files (including optional
/// per-vertex `red`/`green`/`blue` RGB colors).
pub fn import_mesh_ply(bytes: &[u8]) -> Result<IndexedMeshData, String> {
    let marker = b"end_header\n";
    let marker_crlf = b"end_header\r\n";
    let (header_end, data_start) =
        if let Some(pos) = bytes.windows(marker.len()).position(|w| w == marker) {
            (pos, pos + marker.len())
        } else if let Some(pos) = bytes
            .windows(marker_crlf.len())
            .position(|w| w == marker_crlf)
        {
            (pos, pos + marker_crlf.len())
        } else {
            return Err("PLY missing end_header".into());
        };

    let header =
        std::str::from_utf8(&bytes[..header_end]).map_err(|_| "invalid UTF-8 PLY header")?;
    let mut is_binary = false;
    let mut n_verts = 0usize;
    let mut n_faces = 0usize;
    let mut has_color = false;
    let mut in_vertex = false;

    for line in header.lines() {
        let t = line.trim();
        if t.starts_with("format binary_little_endian") {
            is_binary = true;
        } else if let Some(rest) = t.strip_prefix("element vertex ") {
            n_verts = rest.trim().parse::<usize>().unwrap_or(0);
            in_vertex = true;
        } else if let Some(rest) = t.strip_prefix("element face ") {
            n_faces = rest.trim().parse::<usize>().unwrap_or(0);
            in_vertex = false;
        } else if in_vertex && t.contains(" red") {
            has_color = true;
        }
    }

    let mut positions = Vec::with_capacity(n_verts);
    let mut colors = if has_color {
        Some(Vec::with_capacity(n_verts))
    } else {
        None
    };
    let mut triangles = Vec::with_capacity(n_faces);

    if !is_binary {
        let body =
            std::str::from_utf8(&bytes[data_start..]).map_err(|_| "invalid UTF-8 PLY body")?;
        let mut lines = body.lines().map(str::trim).filter(|l| !l.is_empty());
        for _ in 0..n_verts {
            let Some(l) = lines.next() else {
                return Err("truncated ASCII PLY vertices".into());
            };
            let toks: Vec<&str> = l.split_whitespace().collect();
            if toks.len() < 3 {
                return Err("malformed ASCII PLY vertex".into());
            }
            let x = toks[0].parse::<f64>().map_err(|_| "bad x")?;
            let y = toks[1].parse::<f64>().map_err(|_| "bad y")?;
            let z = toks[2].parse::<f64>().map_err(|_| "bad z")?;
            positions.push(DVec3::new(x, y, z));
            if let Some(cols) = &mut colors
                && toks.len() >= 6
            {
                let r = toks[3].parse::<u8>().unwrap_or(200);
                let g = toks[4].parse::<u8>().unwrap_or(200);
                let b = toks[5].parse::<u8>().unwrap_or(200);
                cols.push([r, g, b]);
            }
        }
        for _ in 0..n_faces {
            let Some(l) = lines.next() else {
                break;
            };
            let idxs: Vec<u32> = l
                .split_whitespace()
                .filter_map(|s| s.parse::<u32>().ok())
                .collect();
            if idxs.len() >= 4 {
                let cnt = idxs[0] as usize;
                for k in 1..cnt.min(idxs.len() - 1).saturating_sub(1) {
                    triangles.push([idxs[1], idxs[1 + k], idxs[2 + k]]);
                }
            }
        }
    } else {
        let mut cur = data_start;
        let read_f32 = |c: &mut usize| -> Result<f32, String> {
            if *c + 4 > bytes.len() {
                return Err("truncated binary PLY".into());
            }
            let v = f32::from_le_bytes([bytes[*c], bytes[*c + 1], bytes[*c + 2], bytes[*c + 3]]);
            *c += 4;
            Ok(v)
        };
        let read_i32 = |c: &mut usize| -> Result<i32, String> {
            if *c + 4 > bytes.len() {
                return Err("truncated binary PLY".into());
            }
            let v = i32::from_le_bytes([bytes[*c], bytes[*c + 1], bytes[*c + 2], bytes[*c + 3]]);
            *c += 4;
            Ok(v)
        };

        for _ in 0..n_verts {
            let x = f64::from(read_f32(&mut cur)?);
            let y = f64::from(read_f32(&mut cur)?);
            let z = f64::from(read_f32(&mut cur)?);
            positions.push(DVec3::new(x, y, z));
            if let Some(cols) = &mut colors {
                if cur + 3 > bytes.len() {
                    return Err("truncated binary PLY colors".into());
                }
                cols.push([bytes[cur], bytes[cur + 1], bytes[cur + 2]]);
                cur += 3;
            }
        }
        for _ in 0..n_faces {
            if cur >= bytes.len() {
                break;
            }
            let cnt = bytes[cur] as usize;
            cur += 1;
            let mut f = Vec::with_capacity(cnt);
            for _ in 0..cnt {
                f.push(read_i32(&mut cur)? as u32);
            }
            for k in 1..f.len().saturating_sub(1) {
                triangles.push([f[0], f[k], f[k + 1]]);
            }
        }
    }

    Ok(IndexedMeshData {
        positions,
        normals: Vec::new(),
        colors_rgb: colors,
        triangles,
    })
}

#[cfg(test)]
mod tests {
    use kernel_geom::{box_faces, tessellate_faces};

    use super::*;
    use crate::mesh::obj::{export_mesh_obj, import_mesh_obj};

    #[test]
    fn obj_and_ply_ascii_binary_round_trip_preserve_vertices_colors_and_faces() {
        let mesh = tessellate_faces(
            &box_faces(DVec3::ZERO, DVec3::new(5.0, 4.0, 3.0)).unwrap(),
            4,
            4,
        );
        let (pos, nrm, tris) = (mesh.positions, mesh.normals, mesh.triangles);
        let cols: Vec<[u8; 3]> = (0..pos.len()).map(|i| [(i * 17) as u8, 120, 220]).collect();

        // 1. Wavefront OBJ round-trip
        let obj = export_mesh_obj("box_obj", &pos, Some(&nrm), &tris);
        let imp_obj = import_mesh_obj(&obj);
        assert_eq!(imp_obj.positions.len(), pos.len());
        assert_eq!(imp_obj.triangles.len(), tris.len());
        assert!((imp_obj.positions[0] - pos[0]).length() < 1e-8);

        // 2. Stanford PLY ASCII & Binary round-trips with RGB colors
        let ply_a = export_mesh_ply_ascii(&pos, Some(&cols), &tris);
        let imp_a = import_mesh_ply(ply_a.as_bytes()).expect("ASCII PLY import");
        assert_eq!(imp_a.positions.len(), pos.len());
        assert_eq!(imp_a.triangles.len(), tris.len());
        assert_eq!(imp_a.colors_rgb.as_ref().unwrap()[0], cols[0]);

        let ply_b = export_mesh_ply_binary(&pos, Some(&cols), &tris);
        let imp_b = import_mesh_ply(&ply_b).expect("Binary PLY import");
        assert_eq!(imp_b.positions.len(), pos.len());
        assert_eq!(imp_b.triangles.len(), tris.len());
        assert_eq!(imp_b.colors_rgb.as_ref().unwrap()[3], cols[3]);
    }
}
