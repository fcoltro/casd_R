use std::collections::HashMap;

use kernel_brep::{SurfaceGeom, TrimmedBRep, TrimmedFaceMesh, TrimmedSolid};
use kernel_math::DVec3;

/// Configuration for curvature-driven adaptive tessellation & boundary seam stitching.
#[derive(Debug, Clone, Copy)]
pub struct AdaptiveMeshConfig {
    /// Maximum allowable geometric sag / chord error between curved surface and triangle mesh.
    pub chord_tolerance: f64,
    /// Maximum allowable angular turning per triangle edge in degrees.
    pub max_angle_deg: f64,
    /// Minimum UV subdivision steps per face direction (planes use `min_steps`).
    pub min_steps: usize,
    /// Maximum UV subdivision steps cap per face direction.
    pub max_steps: usize,
    /// Spatial vertex welding tolerance across adjacent face seams.
    pub weld_tolerance: f64,
}

impl Default for AdaptiveMeshConfig {
    fn default() -> Self {
        Self {
            chord_tolerance: 0.01,
            max_angle_deg: 15.0,
            min_steps: 4,
            max_steps: 64,
            weld_tolerance: 1e-4,
        }
    }
}

/// Summary report returned alongside an adaptively tessellated mesh.
#[derive(Debug, Clone)]
pub struct AdaptiveMeshOutput {
    pub mesh: TrimmedFaceMesh,
    pub per_face_subdivisions: Vec<(usize, usize)>,
    pub raw_vertex_count: usize,
    pub welded_vertex_count: usize,
}

/// Estimates curvature-driven `(nu_steps, nv_steps)` for a single `SurfaceGeom` using exact
/// First & Second Fundamental Form normal curvatures `κ_u = |duu · n| / |du|^2` and
/// `κ_v = |dvv · n| / |dv|^2`!
pub fn estimate_adaptive_uv_steps(surf: &SurfaceGeom, cfg: AdaptiveMeshConfig) -> (usize, usize) {
    if matches!(surf, SurfaceGeom::Plane(_)) {
        let m = cfg.min_steps.max(4);
        return (m, m);
    }
    let (u0, u1) = surf.domain_u();
    let (v0, v1) = surf.domain_v();
    let du_dom = (u1 - u0).abs();
    let dv_dom = (v1 - v0).abs();

    let mut max_ku = 0.0_f64;
    let mut max_kv = 0.0_f64;
    let mut max_su = 0.0_f64;
    let mut max_sv = 0.0_f64;

    for i in 0..5 {
        let u = u0 + du_dom * (i as f64) * 0.25;
        for j in 0..5 {
            let v = v0 + dv_dom * (j as f64) * 0.25;
            let e = surf.eval(u, v);
            let lu = e.du.length();
            let lv = e.dv.length();
            max_su = max_su.max(lu);
            max_sv = max_sv.max(lv);
            if let Some(n) = e.normal() {
                if lu > 1e-9 {
                    max_ku = max_ku.max(e.duu.dot(n).abs() / (lu * lu));
                }
                if lv > 1e-9 {
                    max_kv = max_kv.max(e.dvv.dot(n).abs() / (lv * lv));
                }
            }
        }
    }

    let arc_u = max_su * du_dom;
    let arc_v = max_sv * dv_dom;
    let max_ang_rad = cfg.max_angle_deg.to_radians().max(1e-3);
    let chord_tol = cfg.chord_tolerance.max(1e-6);

    let steps_for = |arc: f64, kappa: f64| -> usize {
        if kappa < 1e-9 || arc < 1e-9 {
            return cfg.min_steps.max(4);
        }
        // Chord sag bound: ds <= sqrt(8 * tol / kappa)
        let ds_chord = (8.0 * chord_tol / kappa).sqrt();
        // Angular turning bound: kappa * ds <= max_ang_rad
        let ds_ang = max_ang_rad / kappa;
        let ds = ds_chord.min(ds_ang).max(1e-6);
        ((arc / ds).ceil() as usize + 1).clamp(cfg.min_steps.max(4), cfg.max_steps.max(8))
    };

    (steps_for(arc_u, max_ku), steps_for(arc_v, max_kv))
}

/// Tessellates a hybrid `TrimmedSolid` with **curvature-driven adaptive UV density** per face
/// (coarse triangles on flat planes, chord-accurate triangles on curved cylinders/spheres/fillets)
/// and spatially welds coincident seam vertices across face boundaries!
pub fn tessellate_trimmed_solid_adaptive(
    tbrep: &TrimmedBRep,
    solid: &TrimmedSolid,
    cfg: AdaptiveMeshConfig,
) -> AdaptiveMeshOutput {
    let mut raw_pos = Vec::new();
    let mut raw_nrm = Vec::new();
    let mut raw_tris = Vec::new();
    let mut per_face = Vec::with_capacity(solid.faces.len());

    for &fid in &solid.faces {
        let Some(face) = tbrep.faces.get(fid) else {
            continue;
        };
        let (nu, nv) = estimate_adaptive_uv_steps(&face.surface, cfg);
        per_face.push((nu, nv));
        let m = tbrep.tessellate_trimmed_face(fid, nu, nv);
        let off = raw_pos.len() as u32;
        raw_pos.extend_from_slice(&m.positions);
        raw_nrm.extend_from_slice(&m.normals);
        for &[a, b, c] in &m.triangles {
            raw_tris.push([a + off, b + off, c + off]);
        }
    }

    let raw_vertex_count = raw_pos.len();
    let tol = cfg.weld_tolerance.max(1e-8);
    let inv = 1.0 / tol;
    let mut grid: HashMap<(i64, i64, i64), Vec<usize>> = HashMap::new();
    let mut remap = vec![0u32; raw_vertex_count];
    let mut welded_pos: Vec<DVec3> = Vec::with_capacity(raw_vertex_count);
    let mut welded_nrm: Vec<DVec3> = Vec::with_capacity(raw_vertex_count);
    let mut counts: Vec<u32> = Vec::with_capacity(raw_vertex_count);

    for i in 0..raw_vertex_count {
        let p = raw_pos[i];
        let n = raw_nrm[i];
        let bx = (p.x * inv).floor() as i64;
        let by = (p.y * inv).floor() as i64;
        let bz = (p.z * inv).floor() as i64;

        let mut found = None;
        'cell: for dx in -1..=1 {
            for dy in -1..=1 {
                for dz in -1..=1 {
                    if let Some(bucket) = grid.get(&(bx + dx, by + dy, bz + dz)) {
                        for &cand in bucket {
                            if (welded_pos[cand] - p).length() <= tol
                                && welded_nrm[cand].dot(n) > 0.7
                            {
                                found = Some(cand);
                                break 'cell;
                            }
                        }
                    }
                }
            }
        }

        if let Some(idx) = found {
            remap[i] = idx as u32;
            welded_nrm[idx] += n;
            counts[idx] += 1;
        } else {
            let idx = welded_pos.len();
            welded_pos.push(p);
            welded_nrm.push(n);
            counts.push(1);
            grid.entry((bx, by, bz)).or_default().push(idx);
            remap[i] = idx as u32;
        }
    }

    for n in &mut welded_nrm {
        if n.length_squared() > 1e-18 {
            *n = n.normalize();
        }
    }

    let mut triangles = Vec::with_capacity(raw_tris.len());
    for [a, b, c] in raw_tris {
        let ra = remap[a as usize];
        let rb = remap[b as usize];
        let rc = remap[c as usize];
        if ra == rb || rb == rc || rc == ra {
            continue;
        }
        let area2 = (welded_pos[rb as usize] - welded_pos[ra as usize])
            .cross(welded_pos[rc as usize] - welded_pos[ra as usize])
            .length_squared();
        if area2 > 1e-22 {
            triangles.push([ra, rb, rc]);
        }
    }

    let welded_vertex_count = welded_pos.len();
    AdaptiveMeshOutput {
        mesh: TrimmedFaceMesh {
            positions: welded_pos,
            normals: welded_nrm,
            triangles,
        },
        per_face_subdivisions: per_face,
        raw_vertex_count,
        welded_vertex_count,
    }
}
