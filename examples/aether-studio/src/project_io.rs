//! Native Multi-Body CAD Project Persistence (`.aetherproj`, `#![forbid(unsafe_code)]`, pure Rust)
//! & Named Camera View Bookmarks for Aether Studio.
//!
//! Saves and restores an entire engineering workspace in a single little-endian CRC-verified
//! binary container (`AETHPROJ` v1):
//! - Active Camera `(yaw, pitch, dist, target, ortho)`
//! - Saved Named Camera View Bookmarks (`Vec<NamedCameraView>`)
//! - Symbolic `ParamSheet` formula rows (`Vec<FormulaRow>`)
//! - Every scene body with exact kernel geometry (`SolidBRep`, `CurvedTrimmed`, `Curve3D`,
//!   `NurbsGroup`, `BezierGroup`, `SubdCage`, `SdfField`, `PolygonMesh`, and `MultiSided` mesh)
//!   plus metadata (`name`, `visible`, `locked`, `group`, `color`).

use kernel_geom::{BezierSurface, NurbsCurve, NurbsSurface};
use kernel_math::DVec3;
use kernel_sdk::{
    decode_brep_solid_binary, decode_trimmed_solid_binary, encode_brep_solid_binary,
    encode_trimmed_solid_binary,
};
use kernel_subd::SubdControlNet;

use crate::camera::Camera;
use crate::document::{BodyKind, ProjectBodyRecord, SdfBodySpec, StudioDoc};
use crate::workbenches::FormulaRow;

const MAGIC: &[u8; 8] = b"AETHPROJ";
const VERSION: u32 = 1;

const TAG_BREP: u8 = 1;
const TAG_CURVED_TRIMMED: u8 = 2;
const TAG_CURVE3D: u8 = 3;
const TAG_NURBS_GROUP: u8 = 4;
const TAG_BEZIER_GROUP: u8 = 5;
const TAG_SUBD: u8 = 6;
const TAG_SDF: u8 = 7;
const TAG_POLY_MESH: u8 = 8;

/// Saved camera orientation bookmark shown in the left Browser's `Views` section.
#[derive(Debug, Clone)]
pub struct NamedCameraView {
    pub name: String,
    pub yaw: f64,
    pub pitch: f64,
    pub dist: f64,
    pub target: DVec3,
    pub ortho: bool,
}

impl NamedCameraView {
    pub fn from_camera(name: impl Into<String>, cam: &Camera) -> Self {
        Self {
            name: name.into(),
            yaw: cam.yaw,
            pitch: cam.pitch,
            dist: cam.dist,
            target: cam.target,
            ortho: cam.ortho,
        }
    }

    pub fn apply_animated(&self, cam: &mut Camera) {
        cam.ortho = self.ortho;
        cam.animate_to(self.yaw, self.pitch, self.dist, self.target, 0.24);
    }
}

/// Complete decoded `.aetherproj` engineering workspace payload.
#[derive(Debug)]
pub struct LoadedProject {
    pub cam: Camera,
    pub named_views: Vec<NamedCameraView>,
    pub formulas: Vec<FormulaRow>,
    pub bodies: Vec<ProjectBodyRecord>,
}

/// Encodes the full multi-body workspace, formulas, camera, and named views into `.aetherproj` bytes.
pub fn encode_project_bytes(
    doc: &StudioDoc,
    cam: &Camera,
    named_views: &[NamedCameraView],
    formulas: &[FormulaRow],
) -> Result<Vec<u8>, String> {
    let mut w = BinWriter::new();
    w.bytes(MAGIC);
    w.u32(VERSION);

    // 1. Active Camera
    w.f64(cam.yaw);
    w.f64(cam.pitch);
    w.f64(cam.dist);
    w.vec3(cam.target);
    w.bool(cam.ortho);

    // 2. Named Camera Views
    w.u32(named_views.len() as u32);
    for nv in named_views {
        w.str(&nv.name);
        w.f64(nv.yaw);
        w.f64(nv.pitch);
        w.f64(nv.dist);
        w.vec3(nv.target);
        w.bool(nv.ortho);
    }

    // 3. Symbolic Formula Sheet rows
    w.u32(formulas.len() as u32);
    for fr in formulas {
        w.str(&fr.name);
        w.str(&fr.expr);
    }

    // 4. All Scene Bodies
    w.u32(doc.bodies.len() as u32);
    for b in &doc.bodies {
        w.str(&b.name);
        w.bool(b.visible);
        w.bool(b.locked);
        w.opt_str(b.group.as_deref());
        w.f32(b.color[0]);
        w.f32(b.color[1]);
        w.f32(b.color[2]);

        match &b.kind {
            BodyKind::SolidBRep { brep, solid } => {
                w.u8(TAG_BREP);
                let payload = encode_brep_solid_binary(brep, *solid)
                    .map_err(|e| format!("Failed encoding B-Rep '{}': {e}", b.name))?;
                w.blob(&payload);
            }
            BodyKind::CurvedTrimmed { tbrep, solid } => {
                w.u8(TAG_CURVED_TRIMMED);
                let payload = encode_trimmed_solid_binary(tbrep, solid)
                    .map_err(|e| format!("Failed encoding Curved Solid '{}': {e}", b.name))?;
                w.blob(&payload);
            }
            BodyKind::Curve3D { curve, closed } => {
                w.u8(TAG_CURVE3D);
                w.bool(*closed);
                w.u32(curve.degree() as u32);
                w.f64_slice(curve.knots());
                let hom = curve.control_points_hom();
                w.u32(hom.len() as u32);
                for h in hom {
                    w.f64(h.x);
                    w.f64(h.y);
                    w.f64(h.z);
                    w.f64(h.w);
                }
            }
            BodyKind::NurbsGroup { surfaces, .. } => {
                w.u8(TAG_NURBS_GROUP);
                w.u32(surfaces.len() as u32);
                for s in surfaces {
                    w.u32(s.deg_u() as u32);
                    w.u32(s.deg_v() as u32);
                    w.u32(s.nu() as u32);
                    w.u32(s.nv() as u32);
                    w.f64_slice(s.knots_u());
                    w.f64_slice(s.knots_v());
                    let hom = s.control_points_hom();
                    w.u32(hom.len() as u32);
                    for h in hom {
                        w.f64(h.x);
                        w.f64(h.y);
                        w.f64(h.z);
                        w.f64(h.w);
                    }
                }
            }
            BodyKind::BezierGroup { patches, continuity } => {
                w.u8(TAG_BEZIER_GROUP);
                w.str(continuity);
                w.u32(patches.len() as u32);
                for p in patches {
                    w.u32(p.deg_u() as u32);
                    w.u32(p.deg_v() as u32);
                    let g = p.grid();
                    w.u32(g.len() as u32);
                    for &pt in g {
                        w.vec3(pt);
                    }
                }
            }
            BodyKind::SubdCage { net, levels, polynomial } => {
                w.u8(TAG_SUBD);
                w.u32(*levels as u32);
                w.bool(*polynomial);
                w.u32(net.vertices.len() as u32);
                for &v in &net.vertices {
                    w.vec3(v);
                }
                w.u32(net.faces.len() as u32);
                for f in &net.faces {
                    w.u32(f.len() as u32);
                    for &idx in f {
                        w.u32(idx as u32);
                    }
                }
            }
            BodyKind::SdfField(spec) => {
                w.u8(TAG_SDF);
                w.bool(spec.gyroid);
                w.vec3(spec.center);
                w.f64(spec.size);
                w.f64(spec.param);
                w.f64(spec.blend_k);
                w.u32(spec.res as u32);
            }
            BodyKind::PolygonMesh {
                positions,
                normals,
                triangles,
                source,
            } => {
                w.u8(TAG_POLY_MESH);
                w.str(source);
                write_mesh(&mut w, positions, normals, triangles);
            }
            BodyKind::MultiSided { .. } => {
                w.u8(TAG_POLY_MESH);
                w.str("xNURBS MultiSided");
                write_mesh(
                    &mut w,
                    &b.cache.positions,
                    &b.cache.normals,
                    &b.cache.triangles,
                );
            }
        }
    }

    // Append trailing IEEE CRC-32 checksum over entire payload
    let crc = crc32_ieee(&w.buf);
    w.u32(crc);
    Ok(w.buf)
}

/// Decodes and CRC-verifies a `.aetherproj` binary archive.
pub fn decode_project_bytes(bytes: &[u8]) -> Result<LoadedProject, String> {
    if bytes.len() < 16 {
        return Err("Invalid .aetherproj file (too short)".into());
    }
    let payload_len = bytes.len() - 4;
    let stored_crc = u32::from_le_bytes(
        bytes[payload_len..]
            .try_into()
            .map_err(|_| "Truncated CRC".to_string())?,
    );
    let calc_crc = crc32_ieee(&bytes[..payload_len]);
    if stored_crc != calc_crc {
        return Err(format!(
            "Corrupt .aetherproj archive (CRC mismatch {stored_crc:#010x} != {calc_crc:#010x})"
        ));
    }

    let mut r = BinReader::new(&bytes[..payload_len]);
    if r.bytes(8)? != MAGIC {
        return Err("Not a valid Aether Studio project (.aetherproj) file".into());
    }
    let ver = r.u32()?;
    if ver != VERSION {
        return Err(format!("Unsupported .aetherproj version {ver}"));
    }

    let mut cam = Camera::default();
    cam.yaw = r.f64()?;
    cam.pitch = r.f64()?;
    cam.dist = r.f64()?;
    cam.target = r.vec3()?;
    cam.ortho = r.bool()?;

    let nv_cnt = r.u32()? as usize;
    let mut named_views = Vec::with_capacity(nv_cnt.min(64));
    for _ in 0..nv_cnt {
        named_views.push(NamedCameraView {
            name: r.str()?,
            yaw: r.f64()?,
            pitch: r.f64()?,
            dist: r.f64()?,
            target: r.vec3()?,
            ortho: r.bool()?,
        });
    }

    let fm_cnt = r.u32()? as usize;
    let mut formulas = Vec::with_capacity(fm_cnt.min(256));
    for _ in 0..fm_cnt {
        formulas.push(FormulaRow {
            name: r.str()?,
            expr: r.str()?,
        });
    }

    let body_cnt = r.u32()? as usize;
    let mut bodies = Vec::with_capacity(body_cnt.min(512));
    for _ in 0..body_cnt {
        let name = r.str()?;
        let visible = r.bool()?;
        let locked = r.bool()?;
        let group = r.opt_str()?;
        let color = [r.f32()?, r.f32()?, r.f32()?];
        let tag = r.u8()?;
        let kind = match tag {
            TAG_BREP => {
                let blob = r.blob()?;
                let (brep, solid) = decode_brep_solid_binary(blob)
                    .map_err(|e| format!("Failed decoding B-Rep '{name}': {e}"))?;
                BodyKind::SolidBRep { brep, solid }
            }
            TAG_CURVED_TRIMMED => {
                let blob = r.blob()?;
                let (tbrep, solid) = decode_trimmed_solid_binary(blob)
                    .map_err(|e| format!("Failed decoding Curved Solid '{name}': {e}"))?;
                BodyKind::CurvedTrimmed { tbrep, solid }
            }
            TAG_CURVE3D => {
                let closed = r.bool()?;
                let deg = r.u32()? as usize;
                let knots = r.f64_vec()?;
                let n = r.u32()? as usize;
                let mut pts = Vec::with_capacity(n);
                let mut wts = Vec::with_capacity(n);
                for _ in 0..n {
                    let (hx, hy, hz, w) = (r.f64()?, r.f64()?, r.f64()?, r.f64()?);
                    let w_safe = if w.abs() > 1e-12 { w } else { 1.0 };
                    pts.push(DVec3::new(hx / w_safe, hy / w_safe, hz / w_safe));
                    wts.push(w_safe);
                }
                let curve = NurbsCurve::new(deg, knots, &pts, &wts)
                    .map_err(|e| format!("Invalid NURBS curve '{name}': {e:?}"))?;
                BodyKind::Curve3D { curve, closed }
            }
            TAG_NURBS_GROUP => {
                let sc = r.u32()? as usize;
                let mut surfaces = Vec::with_capacity(sc);
                for _ in 0..sc {
                    let du = r.u32()? as usize;
                    let dv = r.u32()? as usize;
                    let nu = r.u32()? as usize;
                    let nv = r.u32()? as usize;
                    let ku = r.f64_vec()?;
                    let kv = r.f64_vec()?;
                    let n = r.u32()? as usize;
                    let mut pts = Vec::with_capacity(n);
                    let mut wts = Vec::with_capacity(n);
                    for _ in 0..n {
                        let (hx, hy, hz, w) = (r.f64()?, r.f64()?, r.f64()?, r.f64()?);
                        let w_safe = if w.abs() > 1e-12 { w } else { 1.0 };
                        pts.push(DVec3::new(hx / w_safe, hy / w_safe, hz / w_safe));
                        wts.push(w_safe);
                    }
                    let surf = NurbsSurface::new(du, dv, ku, kv, nu, nv, &pts, &wts)
                        .map_err(|e| format!("Invalid NURBS surface '{name}': {e:?}"))?;
                    surfaces.push(surf);
                }
                BodyKind::NurbsGroup {
                    surfaces,
                    extra_mesh: None,
                }
            }
            TAG_BEZIER_GROUP => {
                let continuity = r.str()?;
                let pc = r.u32()? as usize;
                let mut patches = Vec::with_capacity(pc);
                for _ in 0..pc {
                    let du = r.u32()? as usize;
                    let dv = r.u32()? as usize;
                    let gc = r.u32()? as usize;
                    let mut grid = Vec::with_capacity(gc);
                    for _ in 0..gc {
                        grid.push(r.vec3()?);
                    }
                    patches.push(
                        BezierSurface::new(du, dv, grid)
                            .map_err(|e| format!("Invalid Bézier patch '{name}': {e:?}"))?,
                    );
                }
                BodyKind::BezierGroup { patches, continuity }
            }
            TAG_SUBD => {
                let levels = r.u32()? as usize;
                let polynomial = r.bool()?;
                let vc = r.u32()? as usize;
                let mut verts = Vec::with_capacity(vc);
                for _ in 0..vc {
                    verts.push(r.vec3()?);
                }
                let fc = r.u32()? as usize;
                let mut faces = Vec::with_capacity(fc);
                for _ in 0..fc {
                    let k = r.u32()? as usize;
                    let mut face = Vec::with_capacity(k);
                    for _ in 0..k {
                        face.push(r.u32()? as usize);
                    }
                    faces.push(face);
                }
                BodyKind::SubdCage {
                    net: SubdControlNet::new(verts, faces),
                    levels,
                    polynomial,
                }
            }
            TAG_SDF => BodyKind::SdfField(SdfBodySpec {
                gyroid: r.bool()?,
                center: r.vec3()?,
                size: r.f64()?,
                param: r.f64()?,
                blend_k: r.f64()?,
                res: r.u32()? as usize,
            }),
            TAG_POLY_MESH => {
                let source = r.str()?;
                let (positions, normals, triangles) = read_mesh(&mut r)?;
                BodyKind::PolygonMesh {
                    positions,
                    normals,
                    triangles,
                    source,
                }
            }
            other => return Err(format!("Unknown body geometry tag {other} in .aetherproj")),
        };
        bodies.push((name, visible, locked, group, color, kind));
    }

    Ok(LoadedProject {
        cam,
        named_views,
        formulas,
        bodies,
    })
}

fn write_mesh(w: &mut BinWriter, pos: &[DVec3], nrm: &[DVec3], tris: &[[u32; 3]]) {
    w.u32(pos.len() as u32);
    for &p in pos {
        w.vec3(p);
    }
    w.u32(nrm.len() as u32);
    for &n in nrm {
        w.vec3(n);
    }
    w.u32(tris.len() as u32);
    for &[a, b, c] in tris {
        w.u32(a);
        w.u32(b);
        w.u32(c);
    }
}

type DecodedMesh = (Vec<DVec3>, Vec<DVec3>, Vec<[u32; 3]>);

fn read_mesh(r: &mut BinReader<'_>) -> Result<DecodedMesh, String> {
    let pc = r.u32()? as usize;
    let mut pos = Vec::with_capacity(pc);
    for _ in 0..pc {
        pos.push(r.vec3()?);
    }
    let nc = r.u32()? as usize;
    let mut nrm = Vec::with_capacity(nc);
    for _ in 0..nc {
        nrm.push(r.vec3()?);
    }
    let tc = r.u32()? as usize;
    let mut tris = Vec::with_capacity(tc);
    for _ in 0..tc {
        tris.push([r.u32()?, r.u32()?, r.u32()?]);
    }
    Ok((pos, nrm, tris))
}

struct BinWriter {
    buf: Vec<u8>,
}

impl BinWriter {
    fn new() -> Self {
        Self {
            buf: Vec::with_capacity(4096),
        }
    }
    fn u8(&mut self, v: u8) {
        self.buf.push(v);
    }
    fn bool(&mut self, v: bool) {
        self.u8(u8::from(v));
    }
    fn u32(&mut self, v: u32) {
        self.buf.extend_from_slice(&v.to_le_bytes());
    }
    fn f32(&mut self, v: f32) {
        self.buf.extend_from_slice(&v.to_le_bytes());
    }
    fn f64(&mut self, v: f64) {
        self.buf.extend_from_slice(&v.to_le_bytes());
    }
    fn vec3(&mut self, v: DVec3) {
        self.f64(v.x);
        self.f64(v.y);
        self.f64(v.z);
    }
    fn bytes(&mut self, s: &[u8]) {
        self.buf.extend_from_slice(s);
    }
    fn blob(&mut self, s: &[u8]) {
        self.u32(s.len() as u32);
        self.buf.extend_from_slice(s);
    }
    fn str(&mut self, s: &str) {
        self.blob(s.as_bytes());
    }
    fn opt_str(&mut self, s: Option<&str>) {
        if let Some(t) = s {
            self.bool(true);
            self.str(t);
        } else {
            self.bool(false);
        }
    }
    fn f64_slice(&mut self, vals: &[f64]) {
        self.u32(vals.len() as u32);
        for &v in vals {
            self.f64(v);
        }
    }
}

struct BinReader<'a> {
    buf: &'a [u8],
    pos: usize,
}

impl<'a> BinReader<'a> {
    fn new(buf: &'a [u8]) -> Self {
        Self { buf, pos: 0 }
    }
    fn bytes(&mut self, n: usize) -> Result<&'a [u8], String> {
        let end = self
            .pos
            .checked_add(n)
            .ok_or_else(|| "Buffer offset overflow".to_string())?;
        if end > self.buf.len() {
            return Err("Unexpected EOF in .aetherproj archive".into());
        }
        let s = &self.buf[self.pos..end];
        self.pos = end;
        Ok(s)
    }
    fn u8(&mut self) -> Result<u8, String> {
        Ok(self.bytes(1)?[0])
    }
    fn bool(&mut self) -> Result<bool, String> {
        Ok(self.u8()? != 0)
    }
    fn u32(&mut self) -> Result<u32, String> {
        let b: [u8; 4] = self.bytes(4)?.try_into().map_err(|_| "EOF".to_string())?;
        Ok(u32::from_le_bytes(b))
    }
    fn f32(&mut self) -> Result<f32, String> {
        let b: [u8; 4] = self.bytes(4)?.try_into().map_err(|_| "EOF".to_string())?;
        Ok(f32::from_le_bytes(b))
    }
    fn f64(&mut self) -> Result<f64, String> {
        let b: [u8; 8] = self.bytes(8)?.try_into().map_err(|_| "EOF".to_string())?;
        Ok(f64::from_le_bytes(b))
    }
    fn vec3(&mut self) -> Result<DVec3, String> {
        Ok(DVec3::new(self.f64()?, self.f64()?, self.f64()?))
    }
    fn blob(&mut self) -> Result<&'a [u8], String> {
        let n = self.u32()? as usize;
        self.bytes(n)
    }
    fn str(&mut self) -> Result<String, String> {
        let b = self.blob()?;
        String::from_utf8(b.to_vec()).map_err(|_| "Invalid UTF-8 in .aetherproj".into())
    }
    fn opt_str(&mut self) -> Result<Option<String>, String> {
        if self.bool()? {
            Ok(Some(self.str()?))
        } else {
            Ok(None)
        }
    }
    fn f64_vec(&mut self) -> Result<Vec<f64>, String> {
        let n = self.u32()? as usize;
        let mut out = Vec::with_capacity(n.min(4096));
        for _ in 0..n {
            out.push(self.f64()?);
        }
        Ok(out)
    }
}

fn crc32_ieee(data: &[u8]) -> u32 {
    let mut crc = 0xFFFF_FFFF_u32;
    for &b in data {
        crc ^= u32::from(b);
        for _ in 0..8 {
            let mask = (crc & 1).wrapping_neg();
            crc = (crc >> 1) ^ (0xEDB8_8320 & mask);
        }
    }
    !crc
}
