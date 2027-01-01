use kernel_math::DVec3;

/// Standards-compliant pure-Rust binary **glTF 2.0 (`.glb`)** exporter supporting
/// indexed `POSITION`, `NORMAL`, optional per-vertex `COLOR_0` (e.g., Gaussian/Mean curvature
/// heatmaps or Zebra reflection diagnostics), and `UNSIGNED_INT` triangle indices.
pub fn export_mesh_glb(
    name: &str,
    positions: &[DVec3],
    normals: &[DVec3],
    colors_rgb: Option<&[[f32; 3]]>,
    triangles: &[[u32; 3]],
) -> Vec<u8> {
    let n_verts = positions.len();
    let n_indices = triangles.len() * 3;
    let has_colors = colors_rgb.is_some_and(|c| c.len() == n_verts);

    // Compute exact POSITION min/max required by the glTF 2.0 specification
    let mut min_p = [f32::INFINITY; 3];
    let mut max_p = [f32::NEG_INFINITY; 3];
    for p in positions {
        let v = [p.x as f32, p.y as f32, p.z as f32];
        for k in 0..3 {
            min_p[k] = min_p[k].min(v[k]);
            max_p[k] = max_p[k].max(v[k]);
        }
    }
    if n_verts == 0 {
        min_p = [0.0; 3];
        max_p = [0.0; 3];
    }

    // Build tightly packed little-endian BIN buffer: [POSITIONS | NORMALS | optional COLORS | INDICES]
    let pos_bytes = n_verts * 12;
    let nrm_bytes = n_verts * 12;
    let col_bytes = if has_colors { n_verts * 12 } else { 0 };
    let idx_bytes = n_indices * 4;
    let raw_bin_len = pos_bytes + nrm_bytes + col_bytes + idx_bytes;
    let padded_bin_len = (raw_bin_len + 3) & !3;

    let mut bin = Vec::with_capacity(padded_bin_len);
    for p in positions {
        bin.extend_from_slice(&(p.x as f32).to_le_bytes());
        bin.extend_from_slice(&(p.y as f32).to_le_bytes());
        bin.extend_from_slice(&(p.z as f32).to_le_bytes());
    }
    for n in normals {
        let u = n.normalize();
        bin.extend_from_slice(&(u.x as f32).to_le_bytes());
        bin.extend_from_slice(&(u.y as f32).to_le_bytes());
        bin.extend_from_slice(&(u.z as f32).to_le_bytes());
    }
    if let Some(cols) = colors_rgb
        && has_colors
    {
        for c in cols {
            bin.extend_from_slice(&c[0].to_le_bytes());
            bin.extend_from_slice(&c[1].to_le_bytes());
            bin.extend_from_slice(&c[2].to_le_bytes());
        }
    }
    for &[a, b, c] in triangles {
        bin.extend_from_slice(&a.to_le_bytes());
        bin.extend_from_slice(&b.to_le_bytes());
        bin.extend_from_slice(&c.to_le_bytes());
    }
    while bin.len() % 4 != 0 {
        bin.push(0);
    }

    // Build minimal, valid glTF 2.0 JSON header
    let nrm_off = pos_bytes;
    let col_off = nrm_off + nrm_bytes;
    let idx_off = col_off + col_bytes;
    let safe_name = name.replace('"', "");

    let (attrs_json, views_json, accessors_json, idx_accessor) = if has_colors {
        (
            r#""POSITION":0,"NORMAL":1,"COLOR_0":2"#.to_string(),
            format!(
                r#"{{"buffer":0,"byteOffset":0,"byteLength":{pos_bytes},"target":34962}},{{"buffer":0,"byteOffset":{nrm_off},"byteLength":{nrm_bytes},"target":34962}},{{"buffer":0,"byteOffset":{col_off},"byteLength":{col_bytes},"target":34962}},{{"buffer":0,"byteOffset":{idx_off},"byteLength":{idx_bytes},"target":34963}}"#
            ),
            format!(
                r#"{{"bufferView":0,"componentType":5126,"count":{n_verts},"type":"VEC3","min":[{},{},{}],"max":[{},{},{}]}},{{"bufferView":1,"componentType":5126,"count":{n_verts},"type":"VEC3"}},{{"bufferView":2,"componentType":5126,"count":{n_verts},"type":"VEC3"}},{{"bufferView":3,"componentType":5125,"count":{n_indices},"type":"SCALAR"}}"#,
                min_p[0], min_p[1], min_p[2], max_p[0], max_p[1], max_p[2]
            ),
            3usize,
        )
    } else {
        (
            r#""POSITION":0,"NORMAL":1"#.to_string(),
            format!(
                r#"{{"buffer":0,"byteOffset":0,"byteLength":{pos_bytes},"target":34962}},{{"buffer":0,"byteOffset":{nrm_off},"byteLength":{nrm_bytes},"target":34962}},{{"buffer":0,"byteOffset":{idx_off},"byteLength":{idx_bytes},"target":34963}}"#
            ),
            format!(
                r#"{{"bufferView":0,"componentType":5126,"count":{n_verts},"type":"VEC3","min":[{},{},{}],"max":[{},{},{}]}},{{"bufferView":1,"componentType":5126,"count":{n_verts},"type":"VEC3"}},{{"bufferView":2,"componentType":5125,"count":{n_indices},"type":"SCALAR"}}"#,
                min_p[0], min_p[1], min_p[2], max_p[0], max_p[1], max_p[2]
            ),
            2usize,
        )
    };

    let mut json = format!(
        r#"{{"asset":{{"version":"2.0","generator":"Aether Kernel v0.1"}},"scene":0,"scenes":[{{"nodes":[0]}}],"nodes":[{{"mesh":0,"name":"{safe_name}"}}],"meshes":[{{"name":"{safe_name}","primitives":[{{"attributes":{{{attrs_json}}},"indices":{idx_accessor},"mode":4}}]}}],"buffers":[{{"byteLength":{}}}],"bufferViews":[{views_json}],"accessors":[{accessors_json}]}}"#,
        bin.len()
    )
    .into_bytes();
    while json.len() % 4 != 0 {
        json.push(b' ');
    }

    let total_len = 12 + 8 + json.len() + 8 + bin.len();
    let mut glb = Vec::with_capacity(total_len);
    // 12-byte GLB header: magic "glTF", version 2, total byte length
    glb.extend_from_slice(&0x4654_6C67u32.to_le_bytes());
    glb.extend_from_slice(&2u32.to_le_bytes());
    glb.extend_from_slice(&(total_len as u32).to_le_bytes());
    // JSON chunk (type = 0x4E4F534A = "JSON")
    glb.extend_from_slice(&(json.len() as u32).to_le_bytes());
    glb.extend_from_slice(&0x4E4F_534Au32.to_le_bytes());
    glb.extend_from_slice(&json);
    // BIN chunk (type = 0x004E4942 = "BIN\0")
    glb.extend_from_slice(&(bin.len() as u32).to_le_bytes());
    glb.extend_from_slice(&0x004E_4942u32.to_le_bytes());
    glb.extend_from_slice(&bin);

    glb
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn glb_export_has_valid_binary_header_and_chunks() {
        let pos = vec![DVec3::ZERO, DVec3::X, DVec3::Y];
        let nrm = vec![DVec3::Z; 3];
        let col = vec![[1.0, 0.2, 0.1]; 3];
        let tris = vec![[0, 1, 2]];

        let bytes = export_mesh_glb("tri", &pos, &nrm, Some(&col), &tris);
        assert_eq!(&bytes[0..4], b"glTF");
        assert_eq!(u32::from_le_bytes(bytes[4..8].try_into().unwrap()), 2);
        assert_eq!(
            u32::from_le_bytes(bytes[8..12].try_into().unwrap()) as usize,
            bytes.len()
        );
        let json_len = u32::from_le_bytes(bytes[12..16].try_into().unwrap()) as usize;
        assert_eq!(&bytes[16..20], b"JSON");
        let json_str = std::str::from_utf8(&bytes[20..20 + json_len]).unwrap();
        assert!(json_str.contains("\"COLOR_0\":2"));
        assert_eq!(&bytes[20 + json_len + 4..20 + json_len + 8], b"BIN\0");
    }
}
