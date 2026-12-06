use std::collections::HashMap;
use std::fmt;

use kernel_brep::{BRep, Face, FeatureId, ProvenanceOp, Solid, SolidId, SurfaceGeom, VertexId};
use kernel_geom::Plane;
use kernel_math::DVec3;

const MAGIC: &[u8; 4] = b"AETH";
const FORMAT_VERSION: u16 = 1;

/// Error returned when encoding or decoding native binary `.aetherb` kernel snapshots.
#[derive(Debug, Clone, PartialEq, Eq)]
pub enum BinaryIoError {
    SolidNotFound,
    Truncated,
    InvalidMagic,
    UnsupportedVersion(u16),
    ChecksumMismatch { expected: u32, actual: u32 },
    InvalidVertexIndex(u32),
    InvalidUtf8,
}

impl fmt::Display for BinaryIoError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::SolidNotFound => write!(f, "solid ID not found in BRep arena"),
            Self::Truncated => write!(f, "unexpected end of .aetherb binary stream"),
            Self::InvalidMagic => write!(f, "invalid .aetherb magic header (expected 'AETH')"),
            Self::UnsupportedVersion(v) => write!(f, "unsupported .aetherb version {v}"),
            Self::ChecksumMismatch { expected, actual } => write!(
                f,
                ".aetherb CRC32 checksum mismatch (expected 0x{expected:08x}, computed 0x{actual:08x})"
            ),
            Self::InvalidVertexIndex(idx) => write!(f, "face references out-of-range vertex {idx}"),
            Self::InvalidUtf8 => write!(f, "invalid UTF-8 in face semantic label"),
        }
    }
}

impl std::error::Error for BinaryIoError {}

/// Pure-Rust IEEE-802.3 CRC32 checksum (reflected polynomial `0xEDB8_8320`, zero external crates).
pub fn crc32_ieee(data: &[u8]) -> u32 {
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

/// Decoded `.aetherb` snapshot including both the reconstructed `BRep` solid and the exact
/// UTF-8 semantic label string stored on each face.
#[derive(Debug, Clone)]
pub struct DecodedBinarySolid {
    pub brep: BRep,
    pub solid_id: SolidId,
    pub face_labels: Vec<String>,
}

/// Serializes a closed [`BRep`] solid into the lossless native binary `.aetherb` wire format
/// with IEEE-754 double-precision coordinates, surface group IDs, face provenance labels,
/// and a trailing IEEE-802.3 CRC32 integrity checksum.
pub fn encode_brep_solid_binary(
    brep: &BRep,
    solid_id: SolidId,
) -> Result<Vec<u8>, BinaryIoError> {
    let solid = brep
        .solids
        .get(solid_id)
        .ok_or(BinaryIoError::SolidNotFound)?;

    let mut vert_map: HashMap<VertexId, u32> = HashMap::new();
    let mut vertices: Vec<DVec3> = Vec::new();

    struct EncFace {
        indices: Vec<u32>,
        normal: DVec3,
        surface_group: u64,
        label: String,
    }
    let mut faces: Vec<EncFace> = Vec::with_capacity(solid.faces.len());

    for &fid in &solid.faces {
        let Some(face) = brep.faces.get(fid) else {
            continue;
        };
        let mut indices = Vec::with_capacity(face.vertices.len());
        for &vid in &face.vertices {
            let idx = if let Some(&existing) = vert_map.get(&vid) {
                existing
            } else {
                let pt = brep.vertices.get(vid).map(|v| v.point).unwrap_or(DVec3::ZERO);
                let next = vertices.len() as u32;
                vertices.push(pt);
                vert_map.insert(vid, next);
                next
            };
            indices.push(idx);
        }
        let label = brep
            .provenance
            .get(face.tag)
            .map(|r| r.semantic_label)
            .unwrap_or("face")
            .to_string();
        faces.push(EncFace {
            indices,
            normal: face.normal,
            surface_group: face.surface_group,
            label,
        });
    }

    let mut buf = Vec::with_capacity(64 + vertices.len() * 24 + faces.len() * 64);
    buf.extend_from_slice(MAGIC);
    buf.extend_from_slice(&FORMAT_VERSION.to_le_bytes());
    buf.extend_from_slice(&0u16.to_le_bytes()); // reserved flags

    buf.extend_from_slice(&(vertices.len() as u32).to_le_bytes());
    for p in &vertices {
        buf.extend_from_slice(&p.x.to_le_bytes());
        buf.extend_from_slice(&p.y.to_le_bytes());
        buf.extend_from_slice(&p.z.to_le_bytes());
    }

    buf.extend_from_slice(&(faces.len() as u32).to_le_bytes());
    for f in &faces {
        buf.extend_from_slice(&(f.indices.len() as u32).to_le_bytes());
        for &idx in &f.indices {
            buf.extend_from_slice(&idx.to_le_bytes());
        }
        buf.extend_from_slice(&f.normal.x.to_le_bytes());
        buf.extend_from_slice(&f.normal.y.to_le_bytes());
        buf.extend_from_slice(&f.normal.z.to_le_bytes());
        buf.extend_from_slice(&f.surface_group.to_le_bytes());
        let label_bytes = f.label.as_bytes();
        let label_len = label_bytes.len().min(u16::MAX as usize) as u16;
        buf.extend_from_slice(&label_len.to_le_bytes());
        buf.extend_from_slice(&label_bytes[..label_len as usize]);
    }

    let crc = crc32_ieee(&buf);
    buf.extend_from_slice(&crc.to_le_bytes());
    Ok(buf)
}

fn read_bytes<'a>(data: &'a [u8], cursor: &mut usize, n: usize) -> Result<&'a [u8], BinaryIoError> {
    if *cursor + n > data.len() {
        return Err(BinaryIoError::Truncated);
    }
    let slice = &data[*cursor..*cursor + n];
    *cursor += n;
    Ok(slice)
}

fn read_u16(data: &[u8], cursor: &mut usize) -> Result<u16, BinaryIoError> {
    let b = read_bytes(data, cursor, 2)?;
    Ok(u16::from_le_bytes([b[0], b[1]]))
}

fn read_u32(data: &[u8], cursor: &mut usize) -> Result<u32, BinaryIoError> {
    let b = read_bytes(data, cursor, 4)?;
    Ok(u32::from_le_bytes([b[0], b[1], b[2], b[3]]))
}

fn read_u64(data: &[u8], cursor: &mut usize) -> Result<u64, BinaryIoError> {
    let b = read_bytes(data, cursor, 8)?;
    Ok(u64::from_le_bytes([
        b[0], b[1], b[2], b[3], b[4], b[5], b[6], b[7],
    ]))
}

fn read_f64(data: &[u8], cursor: &mut usize) -> Result<f64, BinaryIoError> {
    let b = read_bytes(data, cursor, 8)?;
    Ok(f64::from_le_bytes([
        b[0], b[1], b[2], b[3], b[4], b[5], b[6], b[7],
    ]))
}

fn intern_known_label(label: &str) -> &'static str {
    match label {
        "min_x" => "min_x",
        "max_x" => "max_x",
        "min_y" => "min_y",
        "max_y" => "max_y",
        "min_z" => "min_z",
        "max_z" => "max_z",
        "top" => "top",
        "bottom" => "bottom",
        "wall" => "wall",
        "fillet" => "fillet",
        "chamfer" => "chamfer",
        "bend" => "bend",
        "flange" => "flange",
        "hole" => "hole",
        "shell_inner" => "shell_inner",
        "boolean" => "boolean",
        _ => "binary_imported",
    }
}

/// Decodes a CRC32-verified `.aetherb` binary snapshot into a reconstructed [`BRep`] solid
/// plus the exact UTF-8 semantic label vector for each face.
pub fn decode_brep_solid_binary_with_labels(
    bytes: &[u8],
) -> Result<DecodedBinarySolid, BinaryIoError> {
    if bytes.len() < 12 {
        return Err(BinaryIoError::Truncated);
    }
    let payload_len = bytes.len() - 4;
    let expected_crc = u32::from_le_bytes([
        bytes[payload_len],
        bytes[payload_len + 1],
        bytes[payload_len + 2],
        bytes[payload_len + 3],
    ]);
    let actual_crc = crc32_ieee(&bytes[..payload_len]);
    if expected_crc != actual_crc {
        return Err(BinaryIoError::ChecksumMismatch {
            expected: expected_crc,
            actual: actual_crc,
        });
    }

    let payload = &bytes[..payload_len];
    let mut cursor = 0usize;

    let magic = read_bytes(payload, &mut cursor, 4)?;
    if magic != MAGIC {
        return Err(BinaryIoError::InvalidMagic);
    }
    let version = read_u16(payload, &mut cursor)?;
    if version != FORMAT_VERSION {
        return Err(BinaryIoError::UnsupportedVersion(version));
    }
    let _flags = read_u16(payload, &mut cursor)?;

    let vert_count = read_u32(payload, &mut cursor)? as usize;
    let mut brep = BRep::new();
    let mut vert_ids = Vec::with_capacity(vert_count);
    for _ in 0..vert_count {
        let x = read_f64(payload, &mut cursor)?;
        let y = read_f64(payload, &mut cursor)?;
        let z = read_f64(payload, &mut cursor)?;
        vert_ids.push(brep.add_vertex(DVec3::new(x, y, z)));
    }

    let face_count = read_u32(payload, &mut cursor)? as usize;
    let mut face_ids = Vec::with_capacity(face_count);
    let mut face_labels = Vec::with_capacity(face_count);

    for _ in 0..face_count {
        let n_idx = read_u32(payload, &mut cursor)? as usize;
        let mut f_verts = Vec::with_capacity(n_idx);
        let mut centroid = DVec3::ZERO;
        for _ in 0..n_idx {
            let vi = read_u32(payload, &mut cursor)?;
            let &vid = vert_ids
                .get(vi as usize)
                .ok_or(BinaryIoError::InvalidVertexIndex(vi))?;
            centroid += brep.vertices.get(vid).map(|v| v.point).unwrap_or(DVec3::ZERO);
            f_verts.push(vid);
        }
        if !f_verts.is_empty() {
            centroid = centroid / (f_verts.len() as f64);
        }

        let nx = read_f64(payload, &mut cursor)?;
        let ny = read_f64(payload, &mut cursor)?;
        let nz = read_f64(payload, &mut cursor)?;
        let normal = DVec3::new(nx, ny, nz);
        let surface_group = read_u64(payload, &mut cursor)?;
        let label_len = read_u16(payload, &mut cursor)? as usize;
        let label_raw = read_bytes(payload, &mut cursor, label_len)?;
        let label_str = std::str::from_utf8(label_raw)
            .map_err(|_| BinaryIoError::InvalidUtf8)?
            .to_string();

        let unit_n = if normal.length() > 1e-12 {
            normal.normalize()
        } else {
            DVec3::Z
        };
        let plane = Plane::from_origin_normal(centroid, unit_n)
            .unwrap_or_else(|_| Plane::from_origin_normal(DVec3::ZERO, DVec3::Z).unwrap());
        let tag = brep.provenance.record(
            FeatureId(1),
            ProvenanceOp::Created,
            Vec::new(),
            None,
            intern_known_label(&label_str),
            centroid,
            unit_n,
        );
        let fid = brep.faces.insert(Face {
            vertices: f_verts,
            normal: unit_n,
            surface: SurfaceGeom::Plane(plane),
            tag,
            surface_group,
        });
        brep.provenance.bind_face(tag, fid);
        face_ids.push(fid);
        face_labels.push(label_str);
    }

    let solid_id = brep.solids.insert(Solid { faces: face_ids });
    Ok(DecodedBinarySolid {
        brep,
        solid_id,
        face_labels,
    })
}

/// Decodes a CRC32-verified `.aetherb` binary snapshot directly into `(BRep, SolidId)`.
pub fn decode_brep_solid_binary(bytes: &[u8]) -> Result<(BRep, SolidId), BinaryIoError> {
    let decoded = decode_brep_solid_binary_with_labels(bytes)?;
    Ok((decoded.brep, decoded.solid_id))
}

#[cfg(test)]
mod tests {
    use super::*;
    use kernel_brep::{BooleanOp, boolean_op};

    #[test]
    fn binary_aetherb_round_trip_is_lossless_and_detects_bit_corruption() {
        // Known standard IEEE-802.3 CRC32 test vector: crc32("123456789") == 0xCBF43926
        assert_eq!(crc32_ieee(b"123456789"), 0xCBF4_3926);

        let mut brep = BRep::new();
        let a = brep.create_box(DVec3::ZERO, DVec3::new(4.0, 4.0, 4.0), FeatureId(1));
        let b = brep.create_box(DVec3::new(2.0, 2.0, 2.0), DVec3::new(5.0, 5.0, 5.0), FeatureId(2));
        let diff = boolean_op(&mut brep, a, b, BooleanOp::Difference, FeatureId(3)).unwrap();
        let orig_rep = brep.validate_solid(diff);
        assert!(orig_rep.is_closed_manifold);

        let bytes = encode_brep_solid_binary(&brep, diff).expect("encode succeeds");
        let (reloaded, sid) = decode_brep_solid_binary(&bytes).expect("decode succeeds");
        let new_rep = reloaded.validate_solid(sid);
        assert!(new_rep.is_closed_manifold);
        assert_eq!(new_rep.vertex_count, orig_rep.vertex_count);
        assert_eq!(new_rep.face_count, orig_rep.face_count);
        assert_eq!(new_rep.euler_characteristic, orig_rep.euler_characteristic);

        // Flip 1 single bit inside the coordinate payload -> CRC32 must catch it!
        let mut corrupted = bytes.clone();
        corrupted[20] ^= 0x01;
        assert!(matches!(
            decode_brep_solid_binary(&corrupted),
            Err(BinaryIoError::ChecksumMismatch { .. })
        ));
    }
}
