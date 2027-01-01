use std::fmt::Write as _;

use kernel_math::DVec3;

fn crc32_ieee(data: &[u8]) -> u32 {
    let mut crc = 0xFFFF_FFFF_u32;
    for &byte in data {
        crc ^= u32::from(byte);
        for _ in 0..8 {
            let mask = (crc & 1).wrapping_neg();
            crc = (crc >> 1) ^ (0xEDB8_8320 & mask);
        }
    }
    !crc
}

/// Generates a 3MF Core Specification v1.2.3 XML model document (`3D/3dmodel.model`) for an
/// indexed triangle mesh in millimeters.
pub fn export_mesh_3mf_model_xml(
    part_name: &str,
    positions: &[DVec3],
    triangles: &[[u32; 3]],
) -> String {
    let mut xml = String::with_capacity(512 + positions.len() * 48 + triangles.len() * 36);
    let _ = writeln!(xml, r#"<?xml version="1.0" encoding="UTF-8"?>"#);
    let _ = writeln!(
        xml,
        r#"<model unit="millimeter" xml:lang="en-US" xmlns="http://schemas.microsoft.com/3dmanufacturing/core/2015/02">"#
    );
    let _ = writeln!(
        xml,
        r#"  <metadata name="Application">Aether Kernel</metadata>"#
    );
    let _ = writeln!(xml, r#"  <resources>"#);
    let _ = writeln!(
        xml,
        r#"    <object id="1" name="{part_name}" type="model">"#
    );
    let _ = writeln!(xml, r#"      <mesh>"#);
    let _ = writeln!(xml, r#"        <vertices>"#);
    for p in positions {
        let _ = writeln!(
            xml,
            r#"          <vertex x="{:.6}" y="{:.6}" z="{:.6}" />"#,
            p.x, p.y, p.z
        );
    }
    let _ = writeln!(xml, r#"        </vertices>"#);
    let _ = writeln!(xml, r#"        <triangles>"#);
    for &[a, b, c] in triangles {
        let _ = writeln!(xml, r#"          <triangle v1="{a}" v2="{b}" v3="{c}" />"#);
    }
    let _ = writeln!(xml, r#"        </triangles>"#);
    let _ = writeln!(xml, r#"      </mesh>"#);
    let _ = writeln!(xml, r#"    </object>"#);
    let _ = writeln!(xml, r#"  </resources>"#);
    let _ = writeln!(xml, r#"  <build>"#);
    let _ = writeln!(xml, r#"    <item objectid="1" />"#);
    let _ = writeln!(xml, r#"  </build>"#);
    let _ = writeln!(xml, r#"</model>"#);
    xml
}

/// Pure-Rust zero-dependency PKZIP (STORE method 0) archive writer with exact IEEE-802.3 CRC32
/// local headers, Central Directory, and End-Of-Central-Directory (EOCD) record.
fn build_store_zip(entries: &[(&str, &[u8])]) -> Vec<u8> {
    let mut zip =
        Vec::with_capacity(entries.iter().map(|(_, d)| d.len() + 128).sum::<usize>() + 64);
    let mut cd_entries: Vec<(u32, u32, u32, &str)> = Vec::with_capacity(entries.len());

    for &(name, data) in entries {
        let local_offset = zip.len() as u32;
        let crc = crc32_ieee(data);
        let size = data.len() as u32;
        let name_b = name.as_bytes();

        // Local File Header (`PK\x03\x04`)
        zip.extend_from_slice(&0x0403_4B50_u32.to_le_bytes());
        zip.extend_from_slice(&20u16.to_le_bytes()); // version needed: 2.0
        zip.extend_from_slice(&0u16.to_le_bytes()); // flags
        zip.extend_from_slice(&0u16.to_le_bytes()); // method: STORE (0)
        zip.extend_from_slice(&0u16.to_le_bytes()); // mod time
        zip.extend_from_slice(&0u16.to_le_bytes()); // mod date
        zip.extend_from_slice(&crc.to_le_bytes());
        zip.extend_from_slice(&size.to_le_bytes()); // compressed size
        zip.extend_from_slice(&size.to_le_bytes()); // uncompressed size
        zip.extend_from_slice(&(name_b.len() as u16).to_le_bytes());
        zip.extend_from_slice(&0u16.to_le_bytes()); // extra len
        zip.extend_from_slice(name_b);
        zip.extend_from_slice(data);

        cd_entries.push((local_offset, crc, size, name));
    }

    let cd_start = zip.len() as u32;
    for &(local_offset, crc, size, name) in &cd_entries {
        let name_b = name.as_bytes();
        // Central Directory Header (`PK\x01\x02`)
        zip.extend_from_slice(&0x0201_4B50_u32.to_le_bytes());
        zip.extend_from_slice(&20u16.to_le_bytes()); // version made by
        zip.extend_from_slice(&20u16.to_le_bytes()); // version needed
        zip.extend_from_slice(&0u16.to_le_bytes()); // flags
        zip.extend_from_slice(&0u16.to_le_bytes()); // method: STORE
        zip.extend_from_slice(&0u16.to_le_bytes()); // mod time
        zip.extend_from_slice(&0u16.to_le_bytes()); // mod date
        zip.extend_from_slice(&crc.to_le_bytes());
        zip.extend_from_slice(&size.to_le_bytes());
        zip.extend_from_slice(&size.to_le_bytes());
        zip.extend_from_slice(&(name_b.len() as u16).to_le_bytes());
        zip.extend_from_slice(&0u16.to_le_bytes()); // extra len
        zip.extend_from_slice(&0u16.to_le_bytes()); // comment len
        zip.extend_from_slice(&0u16.to_le_bytes()); // disk start
        zip.extend_from_slice(&0u16.to_le_bytes()); // internal attr
        zip.extend_from_slice(&0u32.to_le_bytes()); // external attr
        zip.extend_from_slice(&local_offset.to_le_bytes());
        zip.extend_from_slice(name_b);
    }

    let cd_size = (zip.len() as u32) - cd_start;
    let count = cd_entries.len() as u16;
    // End of Central Directory Record (`PK\x05\x06`)
    zip.extend_from_slice(&0x0605_4B50_u32.to_le_bytes());
    zip.extend_from_slice(&0u16.to_le_bytes()); // disk num
    zip.extend_from_slice(&0u16.to_le_bytes()); // cd start disk
    zip.extend_from_slice(&count.to_le_bytes());
    zip.extend_from_slice(&count.to_le_bytes());
    zip.extend_from_slice(&cd_size.to_le_bytes());
    zip.extend_from_slice(&cd_start.to_le_bytes());
    zip.extend_from_slice(&0u16.to_le_bytes()); // comment len
    zip
}

/// Exports an indexed triangle mesh as a complete standards-compliant **`.3mf` OPC/PKZIP**
/// container (`[Content_Types].xml`, `_rels/.rels`, `3D/3dmodel.model`) with zero external crates!
pub fn export_mesh_3mf_zip(
    part_name: &str,
    positions: &[DVec3],
    triangles: &[[u32; 3]],
) -> Vec<u8> {
    const CONTENT_TYPES: &str = concat!(
        r#"<?xml version="1.0" encoding="UTF-8"?>"#,
        "\n",
        r#"<Types xmlns="http://schemas.openxmlformats.org/package/2006/content-types">"#,
        "\n",
        r#"  <Default Extension="rels" ContentType="application/vnd.openxmlformats-package.relationships+xml" />"#,
        "\n",
        r#"  <Default Extension="model" ContentType="application/vnd.ms-package.3dmanufacturing-3dmodel+xml" />"#,
        "\n",
        r#"</Types>"#,
        "\n"
    );
    const RELS: &str = concat!(
        r#"<?xml version="1.0" encoding="UTF-8"?>"#,
        "\n",
        r#"<Relationships xmlns="http://schemas.openxmlformats.org/package/2006/relationships">"#,
        "\n",
        r#"  <Relationship Target="/3D/3dmodel.model" Id="rel0" Type="http://schemas.microsoft.com/3dmanufacturing/2013/01/3dmodel" />"#,
        "\n",
        r#"</Relationships>"#,
        "\n"
    );
    let model_xml = export_mesh_3mf_model_xml(part_name, positions, triangles);
    build_store_zip(&[
        ("[Content_Types].xml", CONTENT_TYPES.as_bytes()),
        ("_rels/.rels", RELS.as_bytes()),
        ("3D/3dmodel.model", model_xml.as_bytes()),
    ])
}

#[cfg(test)]
mod tests {
    use kernel_geom::{box_faces, tessellate_faces};

    use super::*;

    /// Verifies and extracts all STORE-encoded entries `(filename, bytes)` from a `.3mf` PKZIP archive,
    /// validating every file's IEEE-802.3 CRC32 checksum.
    fn extract_3mf_zip_entries(bytes: &[u8]) -> Option<Vec<(String, Vec<u8>)>> {
        let mut pos = 0usize;
        let mut out = Vec::new();
        while pos + 30 <= bytes.len() {
            let sig =
                u32::from_le_bytes([bytes[pos], bytes[pos + 1], bytes[pos + 2], bytes[pos + 3]]);
            if sig != 0x0403_4B50 {
                break;
            }
            let method = u16::from_le_bytes([bytes[pos + 8], bytes[pos + 9]]);
            if method != 0 {
                return None;
            }
            let crc = u32::from_le_bytes([
                bytes[pos + 14],
                bytes[pos + 15],
                bytes[pos + 16],
                bytes[pos + 17],
            ]);
            let size = u32::from_le_bytes([
                bytes[pos + 18],
                bytes[pos + 19],
                bytes[pos + 20],
                bytes[pos + 21],
            ]) as usize;
            let name_len = u16::from_le_bytes([bytes[pos + 26], bytes[pos + 27]]) as usize;
            let extra_len = u16::from_le_bytes([bytes[pos + 28], bytes[pos + 29]]) as usize;
            let name_start = pos + 30;
            let data_start = name_start + name_len + extra_len;
            if data_start + size > bytes.len() {
                return None;
            }
            let name = std::str::from_utf8(&bytes[name_start..name_start + name_len])
                .ok()?
                .to_string();
            let data = bytes[data_start..data_start + size].to_vec();
            if crc32_ieee(&data) != crc {
                return None;
            }
            out.push((name, data));
            pos = data_start + size;
        }
        Some(out)
    }

    #[test]
    fn threemf_zip_archive_contains_valid_opc_structure_crc32_and_xml_model() {
        let mesh = tessellate_faces(
            &box_faces(DVec3::ZERO, DVec3::new(10.0, 10.0, 10.0)).unwrap(),
            4,
            4,
        );
        let (pos, tris) = (mesh.positions, mesh.triangles);

        let zip = export_mesh_3mf_zip("unit_cube", &pos, &tris);
        assert_eq!(&zip[0..4], b"PK\x03\x04");
        assert!(zip.windows(4).any(|w| w == b"PK\x01\x02"));
        assert!(zip.windows(4).any(|w| w == b"PK\x05\x06"));

        let entries = extract_3mf_zip_entries(&zip).expect("CRC32-verified 3MF zip extraction");
        assert_eq!(entries.len(), 3);
        assert_eq!(entries[0].0, "[Content_Types].xml");
        assert_eq!(entries[1].0, "_rels/.rels");
        assert_eq!(entries[2].0, "3D/3dmodel.model");
        let xml = std::str::from_utf8(&entries[2].1).unwrap();
        assert!(
            xml.contains("<vertex ") && xml.contains("<triangle ") && xml.contains("unit_cube")
        );
    }
}
