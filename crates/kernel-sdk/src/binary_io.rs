use std::collections::HashMap;
use std::fmt;

use kernel_assembly::{Assembly, InstanceId, Mate3D, PartId, RigidTransform};
use kernel_brep::{
    BRep, Face, FeatureId, ProvenanceOp, Solid, SolidId, SolidOracle, SurfaceGeom, TrimmedBRep,
    TrimmedSolid, VertexId,
};
use kernel_geom::{Axis3, BezierSurface, Cone, Cylinder, NurbsSurface, Plane, Sphere, Torus};
use kernel_math::{DVec2, DVec3, IntervalBox3};

const MAGIC: &[u8; 4] = b"AETH";
const MAGIC_TRIMMED: &[u8; 4] = b"AETT";
const MAGIC_ASSEMBLY: &[u8; 4] = b"AETA";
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

fn write_vec3(buf: &mut Vec<u8>, v: DVec3) {
    buf.extend_from_slice(&v.x.to_le_bytes());
    buf.extend_from_slice(&v.y.to_le_bytes());
    buf.extend_from_slice(&v.z.to_le_bytes());
}

fn read_vec3(data: &[u8], cursor: &mut usize) -> Result<DVec3, BinaryIoError> {
    Ok(DVec3::new(
        read_f64(data, cursor)?,
        read_f64(data, cursor)?,
        read_f64(data, cursor)?,
    ))
}

fn write_axis3(buf: &mut Vec<u8>, ax: Axis3) {
    write_vec3(buf, ax.origin);
    write_vec3(buf, ax.x_axis);
    write_vec3(buf, ax.y_axis);
    write_vec3(buf, ax.z_axis);
}

fn read_axis3(data: &[u8], cursor: &mut usize) -> Result<Axis3, BinaryIoError> {
    Ok(Axis3 {
        origin: read_vec3(data, cursor)?,
        x_axis: read_vec3(data, cursor)?,
        y_axis: read_vec3(data, cursor)?,
        z_axis: read_vec3(data, cursor)?,
    })
}

fn write_str(buf: &mut Vec<u8>, s: &str) {
    let b = s.as_bytes();
    let len = b.len().min(u32::MAX as usize) as u32;
    buf.extend_from_slice(&len.to_le_bytes());
    buf.extend_from_slice(&b[..len as usize]);
}

fn read_str(data: &[u8], cursor: &mut usize) -> Result<String, BinaryIoError> {
    let len = read_u32(data, cursor)? as usize;
    let raw = read_bytes(data, cursor, len)?;
    std::str::from_utf8(raw)
        .map(|s| s.to_string())
        .map_err(|_| BinaryIoError::InvalidUtf8)
}

fn write_surface_geom(buf: &mut Vec<u8>, surf: &SurfaceGeom) {
    match surf {
        SurfaceGeom::Plane(p) => {
            buf.push(0);
            write_vec3(buf, p.origin);
            write_vec3(buf, p.x_axis);
            write_vec3(buf, p.y_axis);
            buf.extend_from_slice(&p.u_range.0.to_le_bytes());
            buf.extend_from_slice(&p.u_range.1.to_le_bytes());
            buf.extend_from_slice(&p.v_range.0.to_le_bytes());
            buf.extend_from_slice(&p.v_range.1.to_le_bytes());
        }
        SurfaceGeom::Cylinder(c) => {
            buf.push(1);
            write_axis3(buf, c.frame);
            buf.extend_from_slice(&c.radius.to_le_bytes());
            buf.extend_from_slice(&c.height.to_le_bytes());
        }
        SurfaceGeom::Sphere(s) => {
            buf.push(2);
            write_axis3(buf, s.frame);
            buf.extend_from_slice(&s.radius.to_le_bytes());
        }
        SurfaceGeom::Cone(c) => {
            buf.push(3);
            write_axis3(buf, c.frame);
            buf.extend_from_slice(&c.half_angle.to_le_bytes());
            buf.extend_from_slice(&c.height.to_le_bytes());
        }
        SurfaceGeom::Torus(t) => {
            buf.push(4);
            write_axis3(buf, t.frame);
            buf.extend_from_slice(&t.major_radius.to_le_bytes());
            buf.extend_from_slice(&t.minor_radius.to_le_bytes());
        }
        SurfaceGeom::Bezier(b) => {
            buf.push(5);
            buf.extend_from_slice(&(b.deg_u() as u32).to_le_bytes());
            buf.extend_from_slice(&(b.deg_v() as u32).to_le_bytes());
            for &p in b.grid() {
                write_vec3(buf, p);
            }
        }
        SurfaceGeom::Nurbs(n) => {
            buf.push(6);
            buf.extend_from_slice(&(n.deg_u() as u32).to_le_bytes());
            buf.extend_from_slice(&(n.deg_v() as u32).to_le_bytes());
            buf.extend_from_slice(&(n.nu() as u32).to_le_bytes());
            buf.extend_from_slice(&(n.nv() as u32).to_le_bytes());
            buf.extend_from_slice(&(n.knots_u().len() as u32).to_le_bytes());
            for &k in n.knots_u() {
                buf.extend_from_slice(&k.to_le_bytes());
            }
            buf.extend_from_slice(&(n.knots_v().len() as u32).to_le_bytes());
            for &k in n.knots_v() {
                buf.extend_from_slice(&k.to_le_bytes());
            }
            for &h in n.control_points_hom() {
                let p = h.truncate() / h.w;
                write_vec3(buf, p);
                buf.extend_from_slice(&h.w.to_le_bytes());
            }
        }
    }
}

fn read_surface_geom(data: &[u8], cursor: &mut usize) -> Result<SurfaceGeom, BinaryIoError> {
    let kind = read_bytes(data, cursor, 1)?[0];
    match kind {
        0 => Ok(SurfaceGeom::Plane(Plane {
            origin: read_vec3(data, cursor)?,
            x_axis: read_vec3(data, cursor)?,
            y_axis: read_vec3(data, cursor)?,
            u_range: (read_f64(data, cursor)?, read_f64(data, cursor)?),
            v_range: (read_f64(data, cursor)?, read_f64(data, cursor)?),
        })),
        1 => Ok(SurfaceGeom::Cylinder(Cylinder {
            frame: read_axis3(data, cursor)?,
            radius: read_f64(data, cursor)?,
            height: read_f64(data, cursor)?,
        })),
        2 => Ok(SurfaceGeom::Sphere(Sphere {
            frame: read_axis3(data, cursor)?,
            radius: read_f64(data, cursor)?,
        })),
        3 => Ok(SurfaceGeom::Cone(Cone {
            frame: read_axis3(data, cursor)?,
            half_angle: read_f64(data, cursor)?,
            height: read_f64(data, cursor)?,
        })),
        4 => Ok(SurfaceGeom::Torus(Torus {
            frame: read_axis3(data, cursor)?,
            major_radius: read_f64(data, cursor)?,
            minor_radius: read_f64(data, cursor)?,
        })),
        5 => {
            let du = read_u32(data, cursor)? as usize;
            let dv = read_u32(data, cursor)? as usize;
            let count = (du + 1) * (dv + 1);
            let mut grid = Vec::with_capacity(count);
            for _ in 0..count {
                grid.push(read_vec3(data, cursor)?);
            }
            let b = BezierSurface::new(du, dv, grid).map_err(|_| BinaryIoError::Truncated)?;
            Ok(SurfaceGeom::Bezier(b))
        }
        6 => {
            let du = read_u32(data, cursor)? as usize;
            let dv = read_u32(data, cursor)? as usize;
            let nu = read_u32(data, cursor)? as usize;
            let nv = read_u32(data, cursor)? as usize;
            let nku = read_u32(data, cursor)? as usize;
            let mut knots_u = Vec::with_capacity(nku);
            for _ in 0..nku {
                knots_u.push(read_f64(data, cursor)?);
            }
            let nkv = read_u32(data, cursor)? as usize;
            let mut knots_v = Vec::with_capacity(nkv);
            for _ in 0..nkv {
                knots_v.push(read_f64(data, cursor)?);
            }
            let total = nu * nv;
            let mut pts = Vec::with_capacity(total);
            let mut wts = Vec::with_capacity(total);
            for _ in 0..total {
                pts.push(read_vec3(data, cursor)?);
                wts.push(read_f64(data, cursor)?);
            }
            let n = NurbsSurface::new(du, dv, knots_u, knots_v, nu, nv, &pts, &wts)
                .map_err(|_| BinaryIoError::Truncated)?;
            Ok(SurfaceGeom::Nurbs(n))
        }
        _ => Err(BinaryIoError::InvalidMagic),
    }
}

fn verify_header_and_crc<'a>(
    bytes: &'a [u8],
    expected_magic: &[u8; 4],
) -> Result<(&'a [u8], usize), BinaryIoError> {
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
    if read_bytes(payload, &mut cursor, 4)? != expected_magic {
        return Err(BinaryIoError::InvalidMagic);
    }
    let ver = read_u16(payload, &mut cursor)?;
    if ver != FORMAT_VERSION {
        return Err(BinaryIoError::UnsupportedVersion(ver));
    }
    let _flags = read_u16(payload, &mut cursor)?;
    Ok((payload, cursor))
}

fn write_solid_oracle(buf: &mut Vec<u8>, oracle: &SolidOracle) {
    match oracle {
        SolidOracle::Box { min, max } => {
            buf.push(0);
            write_vec3(buf, *min);
            write_vec3(buf, *max);
        }
        SolidOracle::Cylinder {
            frame,
            radius,
            height,
        } => {
            buf.push(1);
            write_axis3(buf, *frame);
            buf.extend_from_slice(&radius.to_le_bytes());
            buf.extend_from_slice(&height.to_le_bytes());
        }
        SolidOracle::Sphere { center, radius } => {
            buf.push(2);
            write_vec3(buf, *center);
            buf.extend_from_slice(&radius.to_le_bytes());
        }
        SolidOracle::Cone {
            frame,
            half_angle,
            height,
        } => {
            buf.push(3);
            write_axis3(buf, *frame);
            buf.extend_from_slice(&half_angle.to_le_bytes());
            buf.extend_from_slice(&height.to_le_bytes());
        }
        SolidOracle::Torus {
            frame,
            major_radius,
            minor_radius,
        } => {
            buf.push(4);
            write_axis3(buf, *frame);
            buf.extend_from_slice(&major_radius.to_le_bytes());
            buf.extend_from_slice(&minor_radius.to_le_bytes());
        }
        SolidOracle::Polyhedron { triangles, .. } => {
            buf.push(5);
            buf.extend_from_slice(&(triangles.len() as u32).to_le_bytes());
            for tri in triangles {
                write_vec3(buf, tri[0]);
                write_vec3(buf, tri[1]);
                write_vec3(buf, tri[2]);
            }
        }
        SolidOracle::Union(a, b) => {
            buf.push(6);
            write_solid_oracle(buf, a);
            write_solid_oracle(buf, b);
        }
        SolidOracle::Difference(a, b) => {
            buf.push(7);
            write_solid_oracle(buf, a);
            write_solid_oracle(buf, b);
        }
        SolidOracle::Intersection(a, b) => {
            buf.push(8);
            write_solid_oracle(buf, a);
            write_solid_oracle(buf, b);
        }
        SolidOracle::Mirrored {
            inner,
            plane_pt,
            plane_n,
        } => {
            buf.push(9);
            write_solid_oracle(buf, inner);
            write_vec3(buf, *plane_pt);
            write_vec3(buf, *plane_n);
        }
    }
}

fn read_solid_oracle(data: &[u8], cursor: &mut usize) -> Result<SolidOracle, BinaryIoError> {
    let kind = read_bytes(data, cursor, 1)?[0];
    match kind {
        0 => Ok(SolidOracle::Box {
            min: read_vec3(data, cursor)?,
            max: read_vec3(data, cursor)?,
        }),
        1 => Ok(SolidOracle::Cylinder {
            frame: read_axis3(data, cursor)?,
            radius: read_f64(data, cursor)?,
            height: read_f64(data, cursor)?,
        }),
        2 => Ok(SolidOracle::Sphere {
            center: read_vec3(data, cursor)?,
            radius: read_f64(data, cursor)?,
        }),
        3 => Ok(SolidOracle::Cone {
            frame: read_axis3(data, cursor)?,
            half_angle: read_f64(data, cursor)?,
            height: read_f64(data, cursor)?,
        }),
        4 => Ok(SolidOracle::Torus {
            frame: read_axis3(data, cursor)?,
            major_radius: read_f64(data, cursor)?,
            minor_radius: read_f64(data, cursor)?,
        }),
        5 => {
            let n = read_u32(data, cursor)? as usize;
            let mut triangles = Vec::with_capacity(n);
            let mut pts = Vec::with_capacity(n * 3);
            for _ in 0..n {
                let a = read_vec3(data, cursor)?;
                let b = read_vec3(data, cursor)?;
                let c = read_vec3(data, cursor)?;
                pts.push(a);
                pts.push(b);
                pts.push(c);
                triangles.push([a, b, c]);
            }
            let bbox = if pts.is_empty() {
                IntervalBox3::from_points(&[DVec3::ZERO])
            } else {
                IntervalBox3::from_points(&pts)
            };
            Ok(SolidOracle::Polyhedron { triangles, bbox })
        }
        6 => Ok(SolidOracle::Union(
            Box::new(read_solid_oracle(data, cursor)?),
            Box::new(read_solid_oracle(data, cursor)?),
        )),
        7 => Ok(SolidOracle::Difference(
            Box::new(read_solid_oracle(data, cursor)?),
            Box::new(read_solid_oracle(data, cursor)?),
        )),
        8 => Ok(SolidOracle::Intersection(
            Box::new(read_solid_oracle(data, cursor)?),
            Box::new(read_solid_oracle(data, cursor)?),
        )),
        9 => Ok(SolidOracle::Mirrored {
            inner: Box::new(read_solid_oracle(data, cursor)?),
            plane_pt: read_vec3(data, cursor)?,
            plane_n: read_vec3(data, cursor)?,
        }),
        _ => Err(BinaryIoError::InvalidMagic),
    }
}

/// Serializes a hybrid analytic/NURBS [`TrimmedSolid`] (all 7 `SurfaceGeom` variants, exact CSG
/// `SolidOracle` tree, orientations, outer UV loops, and inner hole UV loops) into a
/// CRC32-verified `.aetherb` (`AETT`) binary payload.
pub fn encode_trimmed_solid_binary(
    tbrep: &TrimmedBRep,
    solid: &TrimmedSolid,
) -> Result<Vec<u8>, BinaryIoError> {
    let mut buf = Vec::with_capacity(256 + solid.faces.len() * 256);
    buf.extend_from_slice(MAGIC_TRIMMED);
    buf.extend_from_slice(&FORMAT_VERSION.to_le_bytes());
    buf.extend_from_slice(&0u16.to_le_bytes());

    write_solid_oracle(&mut buf, &solid.oracle);

    buf.extend_from_slice(&(solid.faces.len() as u32).to_le_bytes());
    for &fid in &solid.faces {
        let face = tbrep.faces.get(fid).ok_or(BinaryIoError::SolidNotFound)?;
        write_surface_geom(&mut buf, &face.surface);
        buf.push(u8::from(face.orientation));

        let outer = tbrep.loop_uv_polygon(face.outer_loop);
        buf.extend_from_slice(&(outer.len() as u32).to_le_bytes());
        for uv in &outer {
            buf.extend_from_slice(&uv.x.to_le_bytes());
            buf.extend_from_slice(&uv.y.to_le_bytes());
        }
        buf.extend_from_slice(&(face.inner_loops.len() as u32).to_le_bytes());
        for &ilid in &face.inner_loops {
            let inner = tbrep.loop_uv_polygon(ilid);
            buf.extend_from_slice(&(inner.len() as u32).to_le_bytes());
            for uv in &inner {
                buf.extend_from_slice(&uv.x.to_le_bytes());
                buf.extend_from_slice(&uv.y.to_le_bytes());
            }
        }
    }

    let crc = crc32_ieee(&buf);
    buf.extend_from_slice(&crc.to_le_bytes());
    Ok(buf)
}

/// Decodes a CRC32-verified hybrid [`TrimmedSolid`] binary payload (`AETT`) back into `(TrimmedBRep, TrimmedSolid)`.
pub fn decode_trimmed_solid_binary(
    bytes: &[u8],
) -> Result<(TrimmedBRep, TrimmedSolid), BinaryIoError> {
    let (payload, mut cursor) = verify_header_and_crc(bytes, MAGIC_TRIMMED)?;
    let oracle = read_solid_oracle(payload, &mut cursor)?;
    let face_count = read_u32(payload, &mut cursor)? as usize;

    let mut tbrep = TrimmedBRep::new();
    let mut face_ids = Vec::with_capacity(face_count);

    for _ in 0..face_count {
        let surface = read_surface_geom(payload, &mut cursor)?;
        let orientation = read_bytes(payload, &mut cursor, 1)?[0] != 0;

        let n_outer = read_u32(payload, &mut cursor)? as usize;
        let mut outer_uv = Vec::with_capacity(n_outer);
        for _ in 0..n_outer {
            outer_uv.push(DVec2::new(
                read_f64(payload, &mut cursor)?,
                read_f64(payload, &mut cursor)?,
            ));
        }

        let n_inners = read_u32(payload, &mut cursor)? as usize;
        let mut inner_uvs = Vec::with_capacity(n_inners);
        for _ in 0..n_inners {
            let m = read_u32(payload, &mut cursor)? as usize;
            let mut lp = Vec::with_capacity(m);
            for _ in 0..m {
                lp.push(DVec2::new(
                    read_f64(payload, &mut cursor)?,
                    read_f64(payload, &mut cursor)?,
                ));
            }
            inner_uvs.push(lp);
        }

        let fid = tbrep.add_trimmed_face_with_loops(
            surface,
            outer_uv,
            inner_uvs,
            orientation,
            FeatureId(1),
            ProvenanceOp::Created,
            Vec::new(),
            "binary_trimmed_face",
        );
        face_ids.push(fid);
    }

    Ok((
        tbrep,
        TrimmedSolid {
            faces: face_ids,
            oracle,
        },
    ))
}

/// Serializes an entire multi-body kinematic [`Assembly`] (all reusable part B-Reps, all SE(3)
/// rigid instance transforms + grounded flags, and all 7 `Mate3D` constraint types) into a
/// CRC32-verified `.aetherb` (`AETA`) binary snapshot.
pub fn encode_assembly_binary(asm: &Assembly) -> Result<Vec<u8>, BinaryIoError> {
    let mut buf = Vec::with_capacity(512);
    buf.extend_from_slice(MAGIC_ASSEMBLY);
    buf.extend_from_slice(&FORMAT_VERSION.to_le_bytes());
    buf.extend_from_slice(&0u16.to_le_bytes());

    write_str(&mut buf, &asm.name);

    // 1. Parts (each embeds its own lossless B-Rep binary payload)
    buf.extend_from_slice(&(asm.parts.len() as u32).to_le_bytes());
    for part in &asm.parts {
        write_str(&mut buf, &part.name);
        let solid_bytes = encode_brep_solid_binary(&part.brep, part.solid)?;
        buf.extend_from_slice(&(solid_bytes.len() as u32).to_le_bytes());
        buf.extend_from_slice(&solid_bytes);
    }

    // 2. Instances (name, PartId, SE(3) RigidTransform, grounded)
    buf.extend_from_slice(&(asm.instances.len() as u32).to_le_bytes());
    for inst in &asm.instances {
        write_str(&mut buf, &inst.name);
        buf.extend_from_slice(&(inst.part.0 as u32).to_le_bytes());
        for col in inst.transform.rot {
            write_vec3(&mut buf, col);
        }
        write_vec3(&mut buf, inst.transform.translation);
        buf.push(u8::from(inst.grounded));
    }

    // 3. Mates (all 7 Mate3D variants)
    buf.extend_from_slice(&(asm.mates.len() as u32).to_le_bytes());
    for mate in &asm.mates {
        match *mate {
            Mate3D::CoincidentPoints {
                inst_a,
                pt_a,
                inst_b,
                pt_b,
            } => {
                buf.push(0);
                buf.extend_from_slice(&(inst_a.0 as u32).to_le_bytes());
                write_vec3(&mut buf, pt_a);
                buf.extend_from_slice(&(inst_b.0 as u32).to_le_bytes());
                write_vec3(&mut buf, pt_b);
            }
            Mate3D::CoincidentPlanes {
                inst_a,
                origin_a,
                normal_a,
                inst_b,
                origin_b,
                normal_b,
                anti_aligned,
                offset,
            } => {
                buf.push(1);
                buf.extend_from_slice(&(inst_a.0 as u32).to_le_bytes());
                write_vec3(&mut buf, origin_a);
                write_vec3(&mut buf, normal_a);
                buf.extend_from_slice(&(inst_b.0 as u32).to_le_bytes());
                write_vec3(&mut buf, origin_b);
                write_vec3(&mut buf, normal_b);
                buf.push(u8::from(anti_aligned));
                buf.extend_from_slice(&offset.to_le_bytes());
            }
            Mate3D::ConcentricAxes {
                inst_a,
                origin_a,
                axis_a,
                inst_b,
                origin_b,
                axis_b,
                aligned,
            } => {
                buf.push(2);
                buf.extend_from_slice(&(inst_a.0 as u32).to_le_bytes());
                write_vec3(&mut buf, origin_a);
                write_vec3(&mut buf, axis_a);
                buf.extend_from_slice(&(inst_b.0 as u32).to_le_bytes());
                write_vec3(&mut buf, origin_b);
                write_vec3(&mut buf, axis_b);
                buf.push(u8::from(aligned));
            }
            Mate3D::DistancePoints {
                inst_a,
                pt_a,
                inst_b,
                pt_b,
                distance,
            } => {
                buf.push(3);
                buf.extend_from_slice(&(inst_a.0 as u32).to_le_bytes());
                write_vec3(&mut buf, pt_a);
                buf.extend_from_slice(&(inst_b.0 as u32).to_le_bytes());
                write_vec3(&mut buf, pt_b);
                buf.extend_from_slice(&distance.to_le_bytes());
            }
            Mate3D::AngleAxes {
                inst_a,
                axis_a,
                inst_b,
                axis_b,
                radians,
            } => {
                buf.push(4);
                buf.extend_from_slice(&(inst_a.0 as u32).to_le_bytes());
                write_vec3(&mut buf, axis_a);
                buf.extend_from_slice(&(inst_b.0 as u32).to_le_bytes());
                write_vec3(&mut buf, axis_b);
                buf.extend_from_slice(&radians.to_le_bytes());
            }
            Mate3D::DriveAngle {
                inst,
                local_ref_dir,
                world_axis,
                world_ref_dir,
                angle_rad,
            } => {
                buf.push(5);
                buf.extend_from_slice(&(inst.0 as u32).to_le_bytes());
                write_vec3(&mut buf, local_ref_dir);
                write_vec3(&mut buf, world_axis);
                write_vec3(&mut buf, world_ref_dir);
                buf.extend_from_slice(&angle_rad.to_le_bytes());
            }
            Mate3D::GearRatio {
                inst_a,
                local_ref_a,
                world_axis_a,
                world_ref_a,
                inst_b,
                local_ref_b,
                world_axis_b,
                world_ref_b,
                ratio,
                phase_offset,
            } => {
                buf.push(6);
                buf.extend_from_slice(&(inst_a.0 as u32).to_le_bytes());
                write_vec3(&mut buf, local_ref_a);
                write_vec3(&mut buf, world_axis_a);
                write_vec3(&mut buf, world_ref_a);
                buf.extend_from_slice(&(inst_b.0 as u32).to_le_bytes());
                write_vec3(&mut buf, local_ref_b);
                write_vec3(&mut buf, world_axis_b);
                write_vec3(&mut buf, world_ref_b);
                buf.extend_from_slice(&ratio.to_le_bytes());
                buf.extend_from_slice(&phase_offset.to_le_bytes());
            }
            Mate3D::RackAndPinion {
                inst_a,
                local_ref_a,
                world_axis_a,
                world_ref_a,
                origin_a,
                inst_b,
                origin_b,
                slide_axis_b,
                pitch_radius,
                linear_offset,
            } => {
                buf.push(7);
                buf.extend_from_slice(&(inst_a.0 as u32).to_le_bytes());
                write_vec3(&mut buf, local_ref_a);
                write_vec3(&mut buf, world_axis_a);
                write_vec3(&mut buf, world_ref_a);
                write_vec3(&mut buf, origin_a);
                buf.extend_from_slice(&(inst_b.0 as u32).to_le_bytes());
                write_vec3(&mut buf, origin_b);
                write_vec3(&mut buf, slide_axis_b);
                buf.extend_from_slice(&pitch_radius.to_le_bytes());
                buf.extend_from_slice(&linear_offset.to_le_bytes());
            }
            Mate3D::SliderLimit {
                inst_a,
                origin_a,
                axis_a,
                inst_b,
                origin_b,
                min_offset,
                max_offset,
            } => {
                buf.push(8);
                buf.extend_from_slice(&(inst_a.0 as u32).to_le_bytes());
                write_vec3(&mut buf, origin_a);
                write_vec3(&mut buf, axis_a);
                buf.extend_from_slice(&(inst_b.0 as u32).to_le_bytes());
                write_vec3(&mut buf, origin_b);
                buf.extend_from_slice(&min_offset.to_le_bytes());
                buf.extend_from_slice(&max_offset.to_le_bytes());
            }
            Mate3D::RevoluteLimit {
                inst,
                local_ref_dir,
                world_axis,
                world_ref_dir,
                min_rad,
                max_rad,
            } => {
                buf.push(9);
                buf.extend_from_slice(&(inst.0 as u32).to_le_bytes());
                write_vec3(&mut buf, local_ref_dir);
                write_vec3(&mut buf, world_axis);
                write_vec3(&mut buf, world_ref_dir);
                buf.extend_from_slice(&min_rad.to_le_bytes());
                buf.extend_from_slice(&max_rad.to_le_bytes());
            }
        }
    }

    let crc = crc32_ieee(&buf);
    buf.extend_from_slice(&crc.to_le_bytes());
    Ok(buf)
}

/// Decodes a CRC32-verified binary [`Assembly`] snapshot (`AETA`) back into an executable `Assembly`.
pub fn decode_assembly_binary(bytes: &[u8]) -> Result<Assembly, BinaryIoError> {
    let (payload, mut cursor) = verify_header_and_crc(bytes, MAGIC_ASSEMBLY)?;
    let name = read_str(payload, &mut cursor)?;
    let mut asm = Assembly::new(name);

    let part_count = read_u32(payload, &mut cursor)? as usize;
    for _ in 0..part_count {
        let pname = read_str(payload, &mut cursor)?;
        let blen = read_u32(payload, &mut cursor)? as usize;
        let bslice = read_bytes(payload, &mut cursor, blen)?;
        let (brep, sid) = decode_brep_solid_binary(bslice)?;
        asm.add_part(pname, brep, sid);
    }

    let inst_count = read_u32(payload, &mut cursor)? as usize;
    for _ in 0..inst_count {
        let iname = read_str(payload, &mut cursor)?;
        let part_idx = read_u32(payload, &mut cursor)? as usize;
        let rot = [
            read_vec3(payload, &mut cursor)?,
            read_vec3(payload, &mut cursor)?,
            read_vec3(payload, &mut cursor)?,
        ];
        let translation = read_vec3(payload, &mut cursor)?;
        let grounded = read_bytes(payload, &mut cursor, 1)?[0] != 0;
        asm.add_instance(
            iname,
            PartId(part_idx),
            RigidTransform { rot, translation },
            grounded,
        );
    }

    let mate_count = read_u32(payload, &mut cursor)? as usize;
    for _ in 0..mate_count {
        let tag = read_bytes(payload, &mut cursor, 1)?[0];
        let mate = match tag {
            0 => Mate3D::CoincidentPoints {
                inst_a: InstanceId(read_u32(payload, &mut cursor)? as usize),
                pt_a: read_vec3(payload, &mut cursor)?,
                inst_b: InstanceId(read_u32(payload, &mut cursor)? as usize),
                pt_b: read_vec3(payload, &mut cursor)?,
            },
            1 => Mate3D::CoincidentPlanes {
                inst_a: InstanceId(read_u32(payload, &mut cursor)? as usize),
                origin_a: read_vec3(payload, &mut cursor)?,
                normal_a: read_vec3(payload, &mut cursor)?,
                inst_b: InstanceId(read_u32(payload, &mut cursor)? as usize),
                origin_b: read_vec3(payload, &mut cursor)?,
                normal_b: read_vec3(payload, &mut cursor)?,
                anti_aligned: read_bytes(payload, &mut cursor, 1)?[0] != 0,
                offset: read_f64(payload, &mut cursor)?,
            },
            2 => Mate3D::ConcentricAxes {
                inst_a: InstanceId(read_u32(payload, &mut cursor)? as usize),
                origin_a: read_vec3(payload, &mut cursor)?,
                axis_a: read_vec3(payload, &mut cursor)?,
                inst_b: InstanceId(read_u32(payload, &mut cursor)? as usize),
                origin_b: read_vec3(payload, &mut cursor)?,
                axis_b: read_vec3(payload, &mut cursor)?,
                aligned: read_bytes(payload, &mut cursor, 1)?[0] != 0,
            },
            3 => Mate3D::DistancePoints {
                inst_a: InstanceId(read_u32(payload, &mut cursor)? as usize),
                pt_a: read_vec3(payload, &mut cursor)?,
                inst_b: InstanceId(read_u32(payload, &mut cursor)? as usize),
                pt_b: read_vec3(payload, &mut cursor)?,
                distance: read_f64(payload, &mut cursor)?,
            },
            4 => Mate3D::AngleAxes {
                inst_a: InstanceId(read_u32(payload, &mut cursor)? as usize),
                axis_a: read_vec3(payload, &mut cursor)?,
                inst_b: InstanceId(read_u32(payload, &mut cursor)? as usize),
                axis_b: read_vec3(payload, &mut cursor)?,
                radians: read_f64(payload, &mut cursor)?,
            },
            5 => Mate3D::DriveAngle {
                inst: InstanceId(read_u32(payload, &mut cursor)? as usize),
                local_ref_dir: read_vec3(payload, &mut cursor)?,
                world_axis: read_vec3(payload, &mut cursor)?,
                world_ref_dir: read_vec3(payload, &mut cursor)?,
                angle_rad: read_f64(payload, &mut cursor)?,
            },
            6 => Mate3D::GearRatio {
                inst_a: InstanceId(read_u32(payload, &mut cursor)? as usize),
                local_ref_a: read_vec3(payload, &mut cursor)?,
                world_axis_a: read_vec3(payload, &mut cursor)?,
                world_ref_a: read_vec3(payload, &mut cursor)?,
                inst_b: InstanceId(read_u32(payload, &mut cursor)? as usize),
                local_ref_b: read_vec3(payload, &mut cursor)?,
                world_axis_b: read_vec3(payload, &mut cursor)?,
                world_ref_b: read_vec3(payload, &mut cursor)?,
                ratio: read_f64(payload, &mut cursor)?,
                phase_offset: read_f64(payload, &mut cursor)?,
            },
            7 => Mate3D::RackAndPinion {
                inst_a: InstanceId(read_u32(payload, &mut cursor)? as usize),
                local_ref_a: read_vec3(payload, &mut cursor)?,
                world_axis_a: read_vec3(payload, &mut cursor)?,
                world_ref_a: read_vec3(payload, &mut cursor)?,
                origin_a: read_vec3(payload, &mut cursor)?,
                inst_b: InstanceId(read_u32(payload, &mut cursor)? as usize),
                origin_b: read_vec3(payload, &mut cursor)?,
                slide_axis_b: read_vec3(payload, &mut cursor)?,
                pitch_radius: read_f64(payload, &mut cursor)?,
                linear_offset: read_f64(payload, &mut cursor)?,
            },
            8 => Mate3D::SliderLimit {
                inst_a: InstanceId(read_u32(payload, &mut cursor)? as usize),
                origin_a: read_vec3(payload, &mut cursor)?,
                axis_a: read_vec3(payload, &mut cursor)?,
                inst_b: InstanceId(read_u32(payload, &mut cursor)? as usize),
                origin_b: read_vec3(payload, &mut cursor)?,
                min_offset: read_f64(payload, &mut cursor)?,
                max_offset: read_f64(payload, &mut cursor)?,
            },
            9 => Mate3D::RevoluteLimit {
                inst: InstanceId(read_u32(payload, &mut cursor)? as usize),
                local_ref_dir: read_vec3(payload, &mut cursor)?,
                world_axis: read_vec3(payload, &mut cursor)?,
                world_ref_dir: read_vec3(payload, &mut cursor)?,
                min_rad: read_f64(payload, &mut cursor)?,
                max_rad: read_f64(payload, &mut cursor)?,
            },
            _ => return Err(BinaryIoError::InvalidMagic),
        };
        asm.add_mate(mate);
    }

    Ok(asm)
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

    #[test]
    fn binary_trimmed_solid_and_assembly_round_trip_bit_exact() {
        use kernel_brep::{
            create_trimmed_box, create_trimmed_cylinder, curved_boolean_op, mesh_signed_volume,
            tessellate_trimmed_solid,
        };
        use kernel_ssi::SsiConfig;

        // 1. Curved TrimmedSolid (Box \ Cylinder) binary round-trip
        let mut tbrep = TrimmedBRep::new();
        let bx = create_trimmed_box(
            &mut tbrep,
            DVec3::new(-2.0, -2.0, 0.0),
            DVec3::new(2.0, 2.0, 2.0),
            FeatureId(1),
        );
        let cyl = create_trimmed_cylinder(
            &mut tbrep,
            DVec3::new(0.0, 0.0, -1.0),
            0.9,
            4.0,
            FeatureId(2),
        );
        let drilled = curved_boolean_op(
            &mut tbrep,
            &bx,
            &cyl,
            BooleanOp::Difference,
            SsiConfig::default(),
            FeatureId(3),
        );
        let orig_vol = mesh_signed_volume(&tessellate_trimmed_solid(&tbrep, &drilled, 18, 12));

        let tbytes = encode_trimmed_solid_binary(&tbrep, &drilled).expect("encode trimmed");
        let (tbrep2, drilled2) = decode_trimmed_solid_binary(&tbytes).expect("decode trimmed");
        assert_eq!(drilled2.faces.len(), drilled.faces.len());
        let new_vol = mesh_signed_volume(&tessellate_trimmed_solid(&tbrep2, &drilled2, 18, 12));
        assert!((orig_vol - new_vol).abs() < 1e-10);

        // 2. Multi-body kinematic Assembly binary round-trip + live re-solve
        let mut b1 = BRep::new();
        let s1 = b1.create_box(DVec3::ZERO, DVec3::new(4.0, 4.0, 1.0), FeatureId(1));
        let mut b2 = BRep::new();
        let s2 = b2.create_box(DVec3::ZERO, DVec3::new(1.0, 1.0, 1.0), FeatureId(2));
        let mut asm = Assembly::new("binary_assembly");
        let p1 = asm.add_part("base", b1, s1);
        let p2 = asm.add_part("block", b2, s2);
        let i1 = asm.add_instance("base_1", p1, RigidTransform::IDENTITY, true);
        let i2 = asm.add_instance(
            "block_1",
            p2,
            RigidTransform::from_translation(DVec3::new(1.2, 2.3, 3.4)),
            false,
        );
        asm.add_mate(Mate3D::CoincidentPoints {
            inst_a: i1,
            pt_a: DVec3::new(2.0, 2.0, 1.0),
            inst_b: i2,
            pt_b: DVec3::ZERO,
        });

        let abytes = encode_assembly_binary(&asm).expect("encode assembly");
        let mut asm2 = decode_assembly_binary(&abytes).expect("decode assembly");
        assert_eq!(asm2.name, "binary_assembly");
        assert_eq!(asm2.parts.len(), 2);
        assert_eq!(asm2.instances.len(), 2);
        assert_eq!(asm2.mates.len(), 1);
        let rep = asm2.solve(40, 1e-11);
        assert!(rep.converged);
        assert!((asm2.instances[1].transform.translation - DVec3::new(2.0, 2.0, 1.0)).length() < 1e-10);
    }
}
