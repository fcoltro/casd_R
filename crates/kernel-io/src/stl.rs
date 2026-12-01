use kernel_math::DVec3;

/// Standards-compliant binary **STL** exporter (`80`-byte header + `u32` facet count + `50` bytes/triangle)
/// ready for additive manufacturing slicers and mesh verification tools.
pub fn export_mesh_stl_binary(
    header_label: &str,
    positions: &[DVec3],
    triangles: &[[u32; 3]],
) -> Vec<u8> {
    let mut out = Vec::with_capacity(84 + triangles.len() * 50);

    // 80-byte ASCII header padded with zeros (must not begin with "solid ")
    let mut hdr = [0u8; 80];
    let prefix = format!("Aether Kernel Binary STL: {header_label}");
    let raw = prefix.as_bytes();
    let copy_len = raw.len().min(80);
    hdr[..copy_len].copy_from_slice(&raw[..copy_len]);
    out.extend_from_slice(&hdr);

    // 4-byte little-endian triangle count
    out.extend_from_slice(&(triangles.len() as u32).to_le_bytes());

    for &[a, b, c] in triangles {
        let pa = positions[a as usize];
        let pb = positions[b as usize];
        let pc = positions[c as usize];
        let n = (pb - pa).cross(pc - pa).normalize();

        for v in [n, pa, pb, pc] {
            out.extend_from_slice(&(v.x as f32).to_le_bytes());
            out.extend_from_slice(&(v.y as f32).to_le_bytes());
            out.extend_from_slice(&(v.z as f32).to_le_bytes());
        }
        // 2-byte attribute byte count
        out.extend_from_slice(&0u16.to_le_bytes());
    }

    out
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn binary_stl_has_exact_spec_byte_length() {
        let pos = vec![DVec3::ZERO, DVec3::X, DVec3::Y, DVec3::Z];
        let tris = vec![[0, 1, 2], [0, 2, 3], [0, 3, 1], [1, 3, 2]];
        let bytes = export_mesh_stl_binary("tetra", &pos, &tris);
        assert_eq!(bytes.len(), 84 + 4 * 50);
        assert_eq!(u32::from_le_bytes(bytes[80..84].try_into().unwrap()), 4);
    }
}
