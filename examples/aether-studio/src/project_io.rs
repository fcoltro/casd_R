//! Native Multi-Body CAD Project Persistence (`.aetherproj`, `#![forbid(unsafe_code)]`, pure Rust)
//! & Named Camera View Bookmarks for Aether Studio.
//!
//! Saves and restores an entire engineering workspace in a single little-endian CRC-verified
//! binary container (`AETHPROJ` v2, backward-compatible with v1):
//! - Active Camera `(yaw, pitch, dist, target, ortho)`
//! - Saved Named Camera View Bookmarks (`Vec<NamedCameraView>`)
//! - Symbolic `ParamSheet` formula rows (`Vec<FormulaRow>`)
//! - Every scene body with exact kernel geometry (`SolidBRep`, `CurvedTrimmed`, `Curve3D`,
//!   `NurbsGroup`, `BezierGroup`, `SubdCage`, `SdfField`, `PolygonMesh`, and `MultiSided` mesh)
//!   plus metadata (`name`, `visible`, `locked`, `group`, `color`)
//! - (v2) Base feature seed snapshot + complete Parametric Feature Tree (`Vec<ParametricFeature>`)
//!   with live `fx` Formula Sheet expression bindings, suppression states, and rollback bar!

use std::collections::BTreeMap;

use kernel_geom::{Axis3, BezierSurface, NurbsCurve, NurbsSurface};
use kernel_math::{DVec2, DVec3};
use kernel_sdk::{
    decode_brep_solid_binary, decode_trimmed_solid_binary, encode_brep_solid_binary,
    encode_trimmed_solid_binary,
};
use kernel_sketch::{
    Arc2, Circle2, Circle2Id, Constraint2D, Line2, Line2Id, Point2, Point2Id, Sketch2D,
};
use kernel_subd::SubdControlNet;

use crate::camera::Camera;
use crate::document::{
    BodyKind, DisplayCache, ProjectBodyRecord, SceneBody, SdfBodySpec, StudioDoc,
    build_display_cache,
};
use crate::features::{FeatureRecipe, FeatureStatus, ParametricFeature};
use crate::sketch_ui::{SketchProfile, SketchSnapshot};
use crate::workbenches::FormulaRow;

const MAGIC: &[u8; 8] = b"AETHPROJ";
const VERSION_V1: u32 = 1;
const VERSION_V2: u32 = 2;
const VERSION_V3: u32 = 3;

const TAG_BREP: u8 = 1;
const TAG_CURVED_TRIMMED: u8 = 2;
const TAG_CURVE3D: u8 = 3;
const TAG_NURBS_GROUP: u8 = 4;
const TAG_BEZIER_GROUP: u8 = 5;
const TAG_SUBD: u8 = 6;
const TAG_SDF: u8 = 7;
const TAG_POLY_MESH: u8 = 8;

const FT_BOX: u8 = 1;
const FT_CYLINDER: u8 = 2;
const FT_SPHERE: u8 = 3;
const FT_FILLET: u8 = 4;
const FT_CHAMFER: u8 = 5;
const FT_PUSH_PULL: u8 = 6;
const FT_SHELL: u8 = 7;
const FT_DRAFT: u8 = 8;
const FT_BOOLEAN: u8 = 9;
const FT_PLANE_CUT: u8 = 10;
const FT_MIRROR: u8 = 11;
const FT_ARRAY_LINEAR: u8 = 12;
const FT_ARRAY_RADIAL: u8 = 13;
const FT_TRANSLATE: u8 = 14;
const FT_ROTATE: u8 = 15;
const FT_SCALE: u8 = 16;
const FT_THICKEN: u8 = 17;
const FT_PIPE: u8 = 18;
const FT_EXTRUDE_CURVE: u8 = 19;
const FT_SKETCH_EXTRUDE: u8 = 20;
const FT_SKETCH_ON_FACE: u8 = 21;
const FT_SKETCH_REVOLVE: u8 = 22;
const FT_SKETCH_CURVES: u8 = 23;
const FT_SNAPSHOT_BODIES: u8 = 24;
const FT_REPLACE_BODY: u8 = 25;
const FT_RAW_CMD: u8 = 26;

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
    pub feature_seed_bodies: Vec<SceneBody>,
    pub feature_seed_next_id: u64,
    pub features: Vec<ParametricFeature>,
    pub rollback_limit: Option<usize>,
}

/// Encodes the full multi-body workspace, formulas, camera, named views, and parametric
/// feature tree into CRC-32 verified `.aetherproj` v2 bytes.
pub fn encode_project_bytes(
    doc: &StudioDoc,
    cam: &Camera,
    named_views: &[NamedCameraView],
    formulas: &[FormulaRow],
) -> Result<Vec<u8>, String> {
    let mut w = BinWriter::new();
    w.bytes(MAGIC);
    w.u32(VERSION_V3);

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
        write_body_kind(&mut w, &b.kind, Some(&b.cache), &b.name)?;
    }

    // 5. (v2) Base Seed Snapshot & Parametric Feature Tree
    w.u64(doc.feature_seed_next_id);
    if let Some(lim) = doc.rollback_limit {
        w.bool(true);
        w.u32(lim as u32);
    } else {
        w.bool(false);
    }
    w.u32(doc.feature_seed_bodies.len() as u32);
    for sb in &doc.feature_seed_bodies {
        write_scene_body(&mut w, sb)?;
    }
    w.u32(doc.features.len() as u32);
    for feat in &doc.features {
        write_parametric_feature(&mut w, feat)?;
    }

    // Append trailing IEEE CRC-32 checksum over entire payload
    let crc = crc32_ieee(&w.buf);
    w.u32(crc);
    Ok(w.buf)
}

/// Decodes and CRC-verifies a `.aetherproj` v1 or v2 binary archive.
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
    if ver != VERSION_V1 && ver != VERSION_V2 && ver != VERSION_V3 {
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
        let kind = read_body_kind(&mut r, &name)?;
        bodies.push((name, visible, locked, group, color, kind));
    }

    let (feature_seed_bodies, feature_seed_next_id, features, rollback_limit) = if ver >= VERSION_V2 {
        let seed_next_id = r.u64()?;
        let rollback_limit = if r.bool()? {
            Some(r.u32()? as usize)
        } else {
            None
        };
        let seed_cnt = r.u32()? as usize;
        let mut seed_bodies = Vec::with_capacity(seed_cnt.min(512));
        for _ in 0..seed_cnt {
            seed_bodies.push(read_scene_body(&mut r)?);
        }
        let feat_cnt = r.u32()? as usize;
        let mut feats = Vec::with_capacity(feat_cnt.min(1024));
        for _ in 0..feat_cnt {
            feats.push(read_parametric_feature(&mut r, ver)?);
        }
        (seed_bodies, seed_next_id, feats, rollback_limit)
    } else {
        (Vec::new(), 1, Vec::new(), None)
    };

    Ok(LoadedProject {
        cam,
        named_views,
        formulas,
        bodies,
        feature_seed_bodies,
        feature_seed_next_id,
        features,
        rollback_limit,
    })
}

fn write_scene_body(w: &mut BinWriter, b: &SceneBody) -> Result<(), String> {
    w.u64(b.id);
    w.str(&b.name);
    w.bool(b.visible);
    w.bool(b.locked);
    w.opt_str(b.group.as_deref());
    w.f32(b.color[0]);
    w.f32(b.color[1]);
    w.f32(b.color[2]);
    write_body_kind(w, &b.kind, Some(&b.cache), &b.name)
}

fn read_scene_body(r: &mut BinReader<'_>) -> Result<SceneBody, String> {
    let id = r.u64()?;
    let name = r.str()?;
    let visible = r.bool()?;
    let locked = r.bool()?;
    let group = r.opt_str()?;
    let color = [r.f32()?, r.f32()?, r.f32()?];
    let kind = read_body_kind(r, &name)?;
    let cache = build_display_cache(&kind);
    Ok(SceneBody {
        id,
        name,
        visible,
        locked,
        group,
        color,
        kind,
        cache,
    })
}

fn write_body_kind(
    w: &mut BinWriter,
    kind: &BodyKind,
    cache: Option<&DisplayCache>,
    name: &str,
) -> Result<(), String> {
    match kind {
        BodyKind::SolidBRep { brep, solid } => {
            w.u8(TAG_BREP);
            let payload = encode_brep_solid_binary(brep, *solid)
                .map_err(|e| format!("Failed encoding B-Rep '{name}': {e}"))?;
            w.blob(&payload);
        }
        BodyKind::CurvedTrimmed { tbrep, solid } => {
            w.u8(TAG_CURVED_TRIMMED);
            let payload = encode_trimmed_solid_binary(tbrep, solid)
                .map_err(|e| format!("Failed encoding Curved Solid '{name}': {e}"))?;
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
            write_mesh(w, positions, normals, triangles);
        }
        BodyKind::MultiSided { .. } => {
            w.u8(TAG_POLY_MESH);
            w.str("xNURBS MultiSided");
            if let Some(c) = cache {
                write_mesh(w, &c.positions, &c.normals, &c.triangles);
            } else {
                let tmp = build_display_cache(kind);
                write_mesh(w, &tmp.positions, &tmp.normals, &tmp.triangles);
            }
        }
    }
    Ok(())
}

fn read_body_kind(r: &mut BinReader<'_>, name: &str) -> Result<BodyKind, String> {
    let tag = r.u8()?;
    match tag {
        TAG_BREP => {
            let blob = r.blob()?;
            let (brep, solid) = decode_brep_solid_binary(blob)
                .map_err(|e| format!("Failed decoding B-Rep '{name}': {e}"))?;
            Ok(BodyKind::SolidBRep { brep, solid })
        }
        TAG_CURVED_TRIMMED => {
            let blob = r.blob()?;
            let (tbrep, solid) = decode_trimmed_solid_binary(blob)
                .map_err(|e| format!("Failed decoding Curved Solid '{name}': {e}"))?;
            Ok(BodyKind::CurvedTrimmed { tbrep, solid })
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
            Ok(BodyKind::Curve3D { curve, closed })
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
            Ok(BodyKind::NurbsGroup {
                surfaces,
                extra_mesh: None,
            })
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
            Ok(BodyKind::BezierGroup { patches, continuity })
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
            Ok(BodyKind::SubdCage {
                net: SubdControlNet::new(verts, faces),
                levels,
                polynomial,
            })
        }
        TAG_SDF => Ok(BodyKind::SdfField(SdfBodySpec {
            gyroid: r.bool()?,
            center: r.vec3()?,
            size: r.f64()?,
            param: r.f64()?,
            blend_k: r.f64()?,
            res: r.u32()? as usize,
        })),
        TAG_POLY_MESH => {
            let source = r.str()?;
            let (positions, normals, triangles) = read_mesh(r)?;
            Ok(BodyKind::PolygonMesh {
                positions,
                normals,
                triangles,
                source,
            })
        }
        other => Err(format!("Unknown body geometry tag {other} in .aetherproj")),
    }
}

fn write_parametric_feature(w: &mut BinWriter, feat: &ParametricFeature) -> Result<(), String> {
    w.u64(feat.id);
    w.str(&feat.name);
    w.str(&feat.op);
    w.bool(feat.suppressed);
    w.u32(feat.bindings.len() as u32);
    for (k, v) in &feat.bindings {
        w.str(k);
        w.str(v);
    }
    match &feat.recipe {
        FeatureRecipe::CreateBox { w: bw, d, h, x, y, z } => {
            w.u8(FT_BOX);
            w.f64(*bw);
            w.f64(*d);
            w.f64(*h);
            w.f64(*x);
            w.f64(*y);
            w.f64(*z);
        }
        FeatureRecipe::CreateCylinder { r, h, x, y, z } => {
            w.u8(FT_CYLINDER);
            w.f64(*r);
            w.f64(*h);
            w.f64(*x);
            w.f64(*y);
            w.f64(*z);
        }
        FeatureRecipe::CreateSphere { r, x, y, z } => {
            w.u8(FT_SPHERE);
            w.f64(*r);
            w.f64(*x);
            w.f64(*y);
            w.f64(*z);
        }
        FeatureRecipe::FilletEdges {
            body_id,
            edges,
            radius,
            segments,
        } => {
            w.u8(FT_FILLET);
            w.u64(*body_id);
            w.usize_slice(edges);
            w.f64(*radius);
            w.u32(*segments as u32);
        }
        FeatureRecipe::ChamferEdges { body_id, edges, d1, d2 } => {
            w.u8(FT_CHAMFER);
            w.u64(*body_id);
            w.usize_slice(edges);
            w.f64(*d1);
            w.f64(*d2);
        }
        FeatureRecipe::PushPull {
            body_id,
            face_index,
            distance,
        } => {
            w.u8(FT_PUSH_PULL);
            w.u64(*body_id);
            w.u32(*face_index as u32);
            w.f64(*distance);
        }
        FeatureRecipe::Shell {
            body_id,
            face_indices,
            thickness,
        } => {
            w.u8(FT_SHELL);
            w.u64(*body_id);
            w.usize_slice(face_indices);
            w.f64(*thickness);
        }
        FeatureRecipe::DraftFace {
            body_id,
            face_index,
            angle_deg,
            axis,
        } => {
            w.u8(FT_DRAFT);
            w.u64(*body_id);
            w.u32(*face_index as u32);
            w.f64(*angle_deg);
            w.str(axis);
        }
        FeatureRecipe::Boolean {
            target_id,
            tool_id,
            bool_op,
            keep_tool,
        } => {
            w.u8(FT_BOOLEAN);
            w.u64(*target_id);
            w.u64(*tool_id);
            w.str(bool_op);
            w.bool(*keep_tool);
        }
        FeatureRecipe::PlaneCut {
            body_id,
            axis,
            pos,
            keep,
        } => {
            w.u8(FT_PLANE_CUT);
            w.u64(*body_id);
            w.str(axis);
            if let Some(p) = pos {
                w.bool(true);
                w.f64(*p);
            } else {
                w.bool(false);
            }
            w.str(keep);
        }
        FeatureRecipe::Mirror {
            ids,
            plane,
            keep_original,
            union,
        } => {
            w.u8(FT_MIRROR);
            w.u64_slice(ids);
            w.str(plane);
            w.bool(*keep_original);
            w.bool(*union);
        }
        FeatureRecipe::ArrayLinear {
            ids,
            count,
            dx,
            dy,
            dz,
        } => {
            w.u8(FT_ARRAY_LINEAR);
            w.u64_slice(ids);
            w.u32(*count as u32);
            w.f64(*dx);
            w.f64(*dy);
            w.f64(*dz);
        }
        FeatureRecipe::ArrayRadial {
            ids,
            count,
            axis,
            total_deg,
            cx,
            cy,
            cz,
        } => {
            w.u8(FT_ARRAY_RADIAL);
            w.u64_slice(ids);
            w.u32(*count as u32);
            w.str(axis);
            w.f64(*total_deg);
            w.f64(*cx);
            w.f64(*cy);
            w.f64(*cz);
        }
        FeatureRecipe::Translate { ids, dx, dy, dz } => {
            w.u8(FT_TRANSLATE);
            w.u64_slice(ids);
            w.f64(*dx);
            w.f64(*dy);
            w.f64(*dz);
        }
        FeatureRecipe::Rotate { ids, axis, deg } => {
            w.u8(FT_ROTATE);
            w.u64_slice(ids);
            w.str(axis);
            w.f64(*deg);
        }
        FeatureRecipe::Scale { ids, sx, sy, sz } => {
            w.u8(FT_SCALE);
            w.u64_slice(ids);
            w.f64(*sx);
            w.f64(*sy);
            w.f64(*sz);
        }
        FeatureRecipe::Thicken { body_id, thickness } => {
            w.u8(FT_THICKEN);
            w.u64(*body_id);
            w.f64(*thickness);
        }
        FeatureRecipe::Pipe {
            curve_id,
            radius,
            solid,
        } => {
            w.u8(FT_PIPE);
            w.u64(*curve_id);
            w.f64(*radius);
            w.bool(*solid);
        }
        FeatureRecipe::ExtrudeCurve {
            body_id,
            depth,
            draft_deg,
            symmetric,
        } => {
            w.u8(FT_EXTRUDE_CURVE);
            w.u64(*body_id);
            w.f64(*depth);
            w.f64(*draft_deg);
            w.bool(*symmetric);
        }
        FeatureRecipe::SketchExtrude {
            plane,
            profiles,
            depth,
            draft_deg,
            symmetric,
            sketch,
        } => {
            w.u8(FT_SKETCH_EXTRUDE);
            write_axis3(w, *plane);
            write_sketch_profiles(w, profiles);
            w.f64(*depth);
            w.f64(*draft_deg);
            w.bool(*symmetric);
            write_opt_sketch_snapshot(w, sketch.as_ref());
        }
        FeatureRecipe::SketchOnFace {
            body_id,
            face_index,
            profiles,
            depth,
            draft_deg,
            boss,
            sketch,
        } => {
            w.u8(FT_SKETCH_ON_FACE);
            w.u64(*body_id);
            w.u32(*face_index as u32);
            write_sketch_profiles(w, profiles);
            w.f64(*depth);
            w.f64(*draft_deg);
            w.bool(*boss);
            write_opt_sketch_snapshot(w, sketch.as_ref());
        }
        FeatureRecipe::SketchRevolve {
            plane,
            profile,
            axis_origin_2d,
            axis_dir_2d,
            angle_deg,
            sketch,
        } => {
            w.u8(FT_SKETCH_REVOLVE);
            write_axis3(w, *plane);
            write_vec2_slice(w, profile);
            w.vec2(*axis_origin_2d);
            w.vec2(*axis_dir_2d);
            w.f64(*angle_deg);
            write_opt_sketch_snapshot(w, sketch.as_ref());
        }
        FeatureRecipe::SketchCurves {
            plane,
            closed_loops,
            open_polylines,
            sketch,
        } => {
            w.u8(FT_SKETCH_CURVES);
            write_axis3(w, *plane);
            w.u32(closed_loops.len() as u32);
            for lp in closed_loops {
                write_vec2_slice(w, lp);
            }
            w.u32(open_polylines.len() as u32);
            for pl in open_polylines {
                write_vec2_slice(w, pl);
            }
            write_opt_sketch_snapshot(w, sketch.as_ref());
        }
        FeatureRecipe::SnapshotBodies { bodies } => {
            w.u8(FT_SNAPSHOT_BODIES);
            w.u32(bodies.len() as u32);
            for b in bodies {
                write_scene_body(w, b)?;
            }
        }
        FeatureRecipe::ReplaceBodySnapshot {
            body_id,
            kind,
            label,
        } => {
            w.u8(FT_REPLACE_BODY);
            w.u64(*body_id);
            w.str(label);
            write_body_kind(w, kind.as_ref(), None, label)?;
        }
        FeatureRecipe::RawCommand { op, json } => {
            w.u8(FT_RAW_CMD);
            w.str(op);
            w.str(json);
        }
    }
    Ok(())
}

fn read_parametric_feature(r: &mut BinReader<'_>, ver: u32) -> Result<ParametricFeature, String> {
    let id = r.u64()?;
    let name = r.str()?;
    let op = r.str()?;
    let suppressed = r.bool()?;
    let b_cnt = r.u32()? as usize;
    let mut bindings = BTreeMap::new();
    for _ in 0..b_cnt {
        let k = r.str()?;
        let v = r.str()?;
        bindings.insert(k, v);
    }
    let tag = r.u8()?;
    let recipe = match tag {
        FT_BOX => FeatureRecipe::CreateBox {
            w: r.f64()?,
            d: r.f64()?,
            h: r.f64()?,
            x: r.f64()?,
            y: r.f64()?,
            z: r.f64()?,
        },
        FT_CYLINDER => FeatureRecipe::CreateCylinder {
            r: r.f64()?,
            h: r.f64()?,
            x: r.f64()?,
            y: r.f64()?,
            z: r.f64()?,
        },
        FT_SPHERE => FeatureRecipe::CreateSphere {
            r: r.f64()?,
            x: r.f64()?,
            y: r.f64()?,
            z: r.f64()?,
        },
        FT_FILLET => FeatureRecipe::FilletEdges {
            body_id: r.u64()?,
            edges: r.usize_vec()?,
            radius: r.f64()?,
            segments: r.u32()? as usize,
        },
        FT_CHAMFER => FeatureRecipe::ChamferEdges {
            body_id: r.u64()?,
            edges: r.usize_vec()?,
            d1: r.f64()?,
            d2: r.f64()?,
        },
        FT_PUSH_PULL => FeatureRecipe::PushPull {
            body_id: r.u64()?,
            face_index: r.u32()? as usize,
            distance: r.f64()?,
        },
        FT_SHELL => FeatureRecipe::Shell {
            body_id: r.u64()?,
            face_indices: r.usize_vec()?,
            thickness: r.f64()?,
        },
        FT_DRAFT => FeatureRecipe::DraftFace {
            body_id: r.u64()?,
            face_index: r.u32()? as usize,
            angle_deg: r.f64()?,
            axis: r.str()?,
        },
        FT_BOOLEAN => FeatureRecipe::Boolean {
            target_id: r.u64()?,
            tool_id: r.u64()?,
            bool_op: r.str()?,
            keep_tool: r.bool()?,
        },
        FT_PLANE_CUT => {
            let body_id = r.u64()?;
            let axis = r.str()?;
            let pos = if r.bool()? { Some(r.f64()?) } else { None };
            let keep = r.str()?;
            FeatureRecipe::PlaneCut {
                body_id,
                axis,
                pos,
                keep,
            }
        }
        FT_MIRROR => FeatureRecipe::Mirror {
            ids: r.u64_vec()?,
            plane: r.str()?,
            keep_original: r.bool()?,
            union: r.bool()?,
        },
        FT_ARRAY_LINEAR => FeatureRecipe::ArrayLinear {
            ids: r.u64_vec()?,
            count: r.u32()? as usize,
            dx: r.f64()?,
            dy: r.f64()?,
            dz: r.f64()?,
        },
        FT_ARRAY_RADIAL => FeatureRecipe::ArrayRadial {
            ids: r.u64_vec()?,
            count: r.u32()? as usize,
            axis: r.str()?,
            total_deg: r.f64()?,
            cx: r.f64()?,
            cy: r.f64()?,
            cz: r.f64()?,
        },
        FT_TRANSLATE => FeatureRecipe::Translate {
            ids: r.u64_vec()?,
            dx: r.f64()?,
            dy: r.f64()?,
            dz: r.f64()?,
        },
        FT_ROTATE => FeatureRecipe::Rotate {
            ids: r.u64_vec()?,
            axis: r.str()?,
            deg: r.f64()?,
        },
        FT_SCALE => FeatureRecipe::Scale {
            ids: r.u64_vec()?,
            sx: r.f64()?,
            sy: r.f64()?,
            sz: r.f64()?,
        },
        FT_THICKEN => FeatureRecipe::Thicken {
            body_id: r.u64()?,
            thickness: r.f64()?,
        },
        FT_PIPE => FeatureRecipe::Pipe {
            curve_id: r.u64()?,
            radius: r.f64()?,
            solid: r.bool()?,
        },
        FT_EXTRUDE_CURVE => FeatureRecipe::ExtrudeCurve {
            body_id: r.u64()?,
            depth: r.f64()?,
            draft_deg: r.f64()?,
            symmetric: r.bool()?,
        },
        FT_SKETCH_EXTRUDE => FeatureRecipe::SketchExtrude {
            plane: read_axis3(r)?,
            profiles: read_sketch_profiles(r)?,
            depth: r.f64()?,
            draft_deg: r.f64()?,
            symmetric: r.bool()?,
            sketch: if ver >= VERSION_V3 {
                read_opt_sketch_snapshot(r)?
            } else {
                None
            },
        },
        FT_SKETCH_ON_FACE => FeatureRecipe::SketchOnFace {
            body_id: r.u64()?,
            face_index: r.u32()? as usize,
            profiles: read_sketch_profiles(r)?,
            depth: r.f64()?,
            draft_deg: r.f64()?,
            boss: r.bool()?,
            sketch: if ver >= VERSION_V3 {
                read_opt_sketch_snapshot(r)?
            } else {
                None
            },
        },
        FT_SKETCH_REVOLVE => FeatureRecipe::SketchRevolve {
            plane: read_axis3(r)?,
            profile: read_vec2_vec(r)?,
            axis_origin_2d: r.vec2()?,
            axis_dir_2d: r.vec2()?,
            angle_deg: r.f64()?,
            sketch: if ver >= VERSION_V3 {
                read_opt_sketch_snapshot(r)?
            } else {
                None
            },
        },
        FT_SKETCH_CURVES => {
            let plane = read_axis3(r)?;
            let cl_n = r.u32()? as usize;
            let mut closed_loops = Vec::with_capacity(cl_n);
            for _ in 0..cl_n {
                closed_loops.push(read_vec2_vec(r)?);
            }
            let op_n = r.u32()? as usize;
            let mut open_polylines = Vec::with_capacity(op_n);
            for _ in 0..op_n {
                open_polylines.push(read_vec2_vec(r)?);
            }
            let sketch = if ver >= VERSION_V3 {
                read_opt_sketch_snapshot(r)?
            } else {
                None
            };
            FeatureRecipe::SketchCurves {
                plane,
                closed_loops,
                open_polylines,
                sketch,
            }
        }
        FT_SNAPSHOT_BODIES => {
            let cnt = r.u32()? as usize;
            let mut bodies = Vec::with_capacity(cnt);
            for _ in 0..cnt {
                bodies.push(read_scene_body(r)?);
            }
            FeatureRecipe::SnapshotBodies { bodies }
        }
        FT_REPLACE_BODY => {
            let body_id = r.u64()?;
            let label = r.str()?;
            let kind = Box::new(read_body_kind(r, &label)?);
            FeatureRecipe::ReplaceBodySnapshot {
                body_id,
                kind,
                label,
            }
        }
        FT_RAW_CMD => FeatureRecipe::RawCommand {
            op: r.str()?,
            json: r.str()?,
        },
        other => return Err(format!("Unknown feature recipe tag {other} in .aetherproj")),
    };
    let status = if suppressed {
        FeatureStatus::Suppressed
    } else {
        FeatureStatus::Ok
    };
    Ok(ParametricFeature {
        id,
        name,
        op,
        suppressed,
        recipe,
        bindings,
        status,
    })
}

fn write_axis3(w: &mut BinWriter, a: Axis3) {
    w.vec3(a.origin);
    w.vec3(a.x_axis);
    w.vec3(a.y_axis);
    w.vec3(a.z_axis);
}

fn read_axis3(r: &mut BinReader<'_>) -> Result<Axis3, String> {
    Ok(Axis3 {
        origin: r.vec3()?,
        x_axis: r.vec3()?,
        y_axis: r.vec3()?,
        z_axis: r.vec3()?,
    })
}

fn write_vec2_slice(w: &mut BinWriter, pts: &[DVec2]) {
    w.u32(pts.len() as u32);
    for &p in pts {
        w.vec2(p);
    }
}

fn read_vec2_vec(r: &mut BinReader<'_>) -> Result<Vec<DVec2>, String> {
    let n = r.u32()? as usize;
    let mut out = Vec::with_capacity(n.min(4096));
    for _ in 0..n {
        out.push(r.vec2()?);
    }
    Ok(out)
}

fn write_sketch_profiles(w: &mut BinWriter, profiles: &[SketchProfile]) {
    w.u32(profiles.len() as u32);
    for p in profiles {
        write_vec2_slice(w, &p.outer);
        w.u32(p.holes.len() as u32);
        for h in &p.holes {
            write_vec2_slice(w, h);
        }
    }
}

fn read_sketch_profiles(r: &mut BinReader<'_>) -> Result<Vec<SketchProfile>, String> {
    let n = r.u32()? as usize;
    let mut out = Vec::with_capacity(n.min(128));
    for _ in 0..n {
        let outer = read_vec2_vec(r)?;
        let hn = r.u32()? as usize;
        let mut holes = Vec::with_capacity(hn.min(128));
        for _ in 0..hn {
            holes.push(read_vec2_vec(r)?);
        }
        out.push(SketchProfile { outer, holes });
    }
    Ok(out)
}

fn write_opt_sketch_snapshot(w: &mut BinWriter, snap: Option<&SketchSnapshot>) {
    let Some(s) = snap else {
        w.bool(false);
        return;
    };
    w.bool(true);
    let sk = &s.sketch;
    w.u32(sk.points.len() as u32);
    for p in &sk.points {
        w.vec2(p.pos);
        w.bool(p.fixed);
    }
    w.u32(sk.lines.len() as u32);
    for l in &sk.lines {
        w.u32(l.start.0 as u32);
        w.u32(l.end.0 as u32);
        w.bool(l.construction);
    }
    w.u32(sk.circles.len() as u32);
    for c in &sk.circles {
        w.u32(c.center.0 as u32);
        w.f64(c.radius);
        w.bool(c.radius_fixed);
        w.bool(c.construction);
    }
    w.u32(sk.arcs.len() as u32);
    for a in &sk.arcs {
        w.u32(a.center.0 as u32);
        w.u32(a.start.0 as u32);
        w.u32(a.end.0 as u32);
        w.bool(a.ccw);
    }
    w.u32(sk.constraints.len() as u32);
    for &c in &sk.constraints {
        match c {
            Constraint2D::FixPoint { pt, target } => {
                w.u8(1);
                w.u32(pt.0 as u32);
                w.vec2(target);
            }
            Constraint2D::Coincident { a, b } => {
                w.u8(2);
                w.u32(a.0 as u32);
                w.u32(b.0 as u32);
            }
            Constraint2D::Horizontal { line } => {
                w.u8(3);
                w.u32(line.0 as u32);
            }
            Constraint2D::Vertical { line } => {
                w.u8(4);
                w.u32(line.0 as u32);
            }
            Constraint2D::Distance { a, b, dist } => {
                w.u8(5);
                w.u32(a.0 as u32);
                w.u32(b.0 as u32);
                w.f64(dist);
            }
            Constraint2D::HorizontalDistance { a, b, dx } => {
                w.u8(6);
                w.u32(a.0 as u32);
                w.u32(b.0 as u32);
                w.f64(dx);
            }
            Constraint2D::VerticalDistance { a, b, dy } => {
                w.u8(7);
                w.u32(a.0 as u32);
                w.u32(b.0 as u32);
                w.f64(dy);
            }
            Constraint2D::Parallel { l1, l2 } => {
                w.u8(8);
                w.u32(l1.0 as u32);
                w.u32(l2.0 as u32);
            }
            Constraint2D::Perpendicular { l1, l2 } => {
                w.u8(9);
                w.u32(l1.0 as u32);
                w.u32(l2.0 as u32);
            }
            Constraint2D::Angle { l1, l2, radians } => {
                w.u8(10);
                w.u32(l1.0 as u32);
                w.u32(l2.0 as u32);
                w.f64(radians);
            }
            Constraint2D::EqualLength { l1, l2 } => {
                w.u8(11);
                w.u32(l1.0 as u32);
                w.u32(l2.0 as u32);
            }
            Constraint2D::Radius { circle, radius } => {
                w.u8(12);
                w.u32(circle.0 as u32);
                w.f64(radius);
            }
            Constraint2D::TangentLineCircle { line, circle } => {
                w.u8(13);
                w.u32(line.0 as u32);
                w.u32(circle.0 as u32);
            }
            Constraint2D::PointOnCircle { pt, circle } => {
                w.u8(14);
                w.u32(pt.0 as u32);
                w.u32(circle.0 as u32);
            }
            Constraint2D::Symmetric { a, b, axis } => {
                w.u8(15);
                w.u32(a.0 as u32);
                w.u32(b.0 as u32);
                w.u32(axis.0 as u32);
            }
        }
    }
    w.u32(s.dim_exprs.len() as u32);
    for (&ci, expr) in &s.dim_exprs {
        w.u32(ci as u32);
        w.str(expr);
    }
    w.usize_slice(&s.projected_lines);
    w.usize_slice(&s.projected_circles);
}

fn read_opt_sketch_snapshot(r: &mut BinReader<'_>) -> Result<Option<SketchSnapshot>, String> {
    if !r.bool()? {
        return Ok(None);
    }
    let mut sk = Sketch2D::new();
    let pn = r.u32()? as usize;
    sk.points.reserve(pn.min(4096));
    for _ in 0..pn {
        sk.points.push(Point2 {
            pos: r.vec2()?,
            fixed: r.bool()?,
        });
    }
    let ln = r.u32()? as usize;
    sk.lines.reserve(ln.min(4096));
    for _ in 0..ln {
        sk.lines.push(Line2 {
            start: Point2Id(r.u32()? as usize),
            end: Point2Id(r.u32()? as usize),
            construction: r.bool()?,
        });
    }
    let cn = r.u32()? as usize;
    sk.circles.reserve(cn.min(1024));
    for _ in 0..cn {
        sk.circles.push(Circle2 {
            center: Point2Id(r.u32()? as usize),
            radius: r.f64()?,
            radius_fixed: r.bool()?,
            construction: r.bool()?,
        });
    }
    let an = r.u32()? as usize;
    sk.arcs.reserve(an.min(1024));
    for _ in 0..an {
        sk.arcs.push(Arc2 {
            center: Point2Id(r.u32()? as usize),
            start: Point2Id(r.u32()? as usize),
            end: Point2Id(r.u32()? as usize),
            ccw: r.bool()?,
        });
    }
    let kn = r.u32()? as usize;
    sk.constraints.reserve(kn.min(4096));
    for _ in 0..kn {
        let c = match r.u8()? {
            1 => Constraint2D::FixPoint {
                pt: Point2Id(r.u32()? as usize),
                target: r.vec2()?,
            },
            2 => Constraint2D::Coincident {
                a: Point2Id(r.u32()? as usize),
                b: Point2Id(r.u32()? as usize),
            },
            3 => Constraint2D::Horizontal {
                line: Line2Id(r.u32()? as usize),
            },
            4 => Constraint2D::Vertical {
                line: Line2Id(r.u32()? as usize),
            },
            5 => Constraint2D::Distance {
                a: Point2Id(r.u32()? as usize),
                b: Point2Id(r.u32()? as usize),
                dist: r.f64()?,
            },
            6 => Constraint2D::HorizontalDistance {
                a: Point2Id(r.u32()? as usize),
                b: Point2Id(r.u32()? as usize),
                dx: r.f64()?,
            },
            7 => Constraint2D::VerticalDistance {
                a: Point2Id(r.u32()? as usize),
                b: Point2Id(r.u32()? as usize),
                dy: r.f64()?,
            },
            8 => Constraint2D::Parallel {
                l1: Line2Id(r.u32()? as usize),
                l2: Line2Id(r.u32()? as usize),
            },
            9 => Constraint2D::Perpendicular {
                l1: Line2Id(r.u32()? as usize),
                l2: Line2Id(r.u32()? as usize),
            },
            10 => Constraint2D::Angle {
                l1: Line2Id(r.u32()? as usize),
                l2: Line2Id(r.u32()? as usize),
                radians: r.f64()?,
            },
            11 => Constraint2D::EqualLength {
                l1: Line2Id(r.u32()? as usize),
                l2: Line2Id(r.u32()? as usize),
            },
            12 => Constraint2D::Radius {
                circle: Circle2Id(r.u32()? as usize),
                radius: r.f64()?,
            },
            13 => Constraint2D::TangentLineCircle {
                line: Line2Id(r.u32()? as usize),
                circle: Circle2Id(r.u32()? as usize),
            },
            14 => Constraint2D::PointOnCircle {
                pt: Point2Id(r.u32()? as usize),
                circle: Circle2Id(r.u32()? as usize),
            },
            15 => Constraint2D::Symmetric {
                a: Point2Id(r.u32()? as usize),
                b: Point2Id(r.u32()? as usize),
                axis: Line2Id(r.u32()? as usize),
            },
            other => return Err(format!("Unknown sketch constraint tag {other} in .aetherproj")),
        };
        sk.constraints.push(c);
    }
    let dn = r.u32()? as usize;
    let mut dim_exprs = BTreeMap::new();
    for _ in 0..dn {
        let ci = r.u32()? as usize;
        let expr = r.str()?;
        dim_exprs.insert(ci, expr);
    }
    let projected_lines = r.usize_vec()?;
    let projected_circles = r.usize_vec()?;
    Ok(Some(SketchSnapshot {
        sketch: sk,
        dim_exprs,
        projected_lines,
        projected_circles,
    }))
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
    fn u64(&mut self, v: u64) {
        self.buf.extend_from_slice(&v.to_le_bytes());
    }
    fn f32(&mut self, v: f32) {
        self.buf.extend_from_slice(&v.to_le_bytes());
    }
    fn f64(&mut self, v: f64) {
        self.buf.extend_from_slice(&v.to_le_bytes());
    }
    fn vec2(&mut self, v: DVec2) {
        self.f64(v.x);
        self.f64(v.y);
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
    fn usize_slice(&mut self, vals: &[usize]) {
        self.u32(vals.len() as u32);
        for &v in vals {
            self.u32(v as u32);
        }
    }
    fn u64_slice(&mut self, vals: &[u64]) {
        self.u32(vals.len() as u32);
        for &v in vals {
            self.u64(v);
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
    fn u64(&mut self) -> Result<u64, String> {
        let b: [u8; 8] = self.bytes(8)?.try_into().map_err(|_| "EOF".to_string())?;
        Ok(u64::from_le_bytes(b))
    }
    fn f32(&mut self) -> Result<f32, String> {
        let b: [u8; 4] = self.bytes(4)?.try_into().map_err(|_| "EOF".to_string())?;
        Ok(f32::from_le_bytes(b))
    }
    fn f64(&mut self) -> Result<f64, String> {
        let b: [u8; 8] = self.bytes(8)?.try_into().map_err(|_| "EOF".to_string())?;
        Ok(f64::from_le_bytes(b))
    }
    fn vec2(&mut self) -> Result<DVec2, String> {
        Ok(DVec2::new(self.f64()?, self.f64()?))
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
    fn usize_vec(&mut self) -> Result<Vec<usize>, String> {
        let n = self.u32()? as usize;
        let mut out = Vec::with_capacity(n.min(4096));
        for _ in 0..n {
            out.push(self.u32()? as usize);
        }
        Ok(out)
    }
    fn u64_vec(&mut self) -> Result<Vec<u64>, String> {
        let n = self.u32()? as usize;
        let mut out = Vec::with_capacity(n.min(4096));
        for _ in 0..n {
            out.push(self.u64()?);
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

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn aetherproj_v1_archive_decodes_cleanly_with_empty_feature_tree() {
        let mut w = BinWriter::new();
        w.bytes(MAGIC);
        w.u32(VERSION_V1);
        // Camera (yaw, pitch, dist, target, ortho)
        w.f64(0.8);
        w.f64(0.5);
        w.f64(12.0);
        w.vec3(DVec3::ZERO);
        w.bool(false);
        // 0 named views, 1 formula row, 0 bodies
        w.u32(0);
        w.u32(1);
        w.str("base_w");
        w.str("42");
        w.u32(0);
        let crc = crc32_ieee(&w.buf);
        w.u32(crc);

        let loaded = decode_project_bytes(&w.buf).expect("v1 archive must decode cleanly");
        assert!(loaded.bodies.is_empty());
        assert!(loaded.features.is_empty());
        assert!(loaded.feature_seed_bodies.is_empty());
        assert_eq!(loaded.rollback_limit, None);
        assert_eq!(loaded.formulas.len(), 1);
        assert_eq!(loaded.formulas[0].name, "base_w");
        assert_eq!(loaded.formulas[0].expr, "42");
    }
}
