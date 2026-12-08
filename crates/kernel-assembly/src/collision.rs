use std::f64::consts::PI;

use kernel_math::{Bvh3, DVec3, IntervalBox3};

use crate::solver::{Assembly, InstanceId};

/// Exact BVH-accelerated pairwise interference & minimum clearance report between two instances.
#[derive(Debug, Clone, Copy)]
pub struct PairInterferenceReport {
    pub inst_a: InstanceId,
    pub inst_b: InstanceId,
    /// `true` iff the two part instances strictly penetrate/intersect (or one is enclosed inside the other).
    pub interfering: bool,
    /// Number of strictly intersecting triangle pairs found.
    pub intersecting_triangle_pairs: usize,
    /// Minimum Euclidean clearance distance (`0.0` when touching or interfering).
    pub min_clearance: f64,
    pub closest_point_a: DVec3,
    pub closest_point_b: DVec3,
}

struct WorldSolidMesh {
    tris: Vec<[DVec3; 3]>,
    bvh: Bvh3,
    bbox: IntervalBox3,
}

fn build_world_mesh_from_buffers(
    positions: &[DVec3],
    indices: &[[u32; 3]],
) -> Option<WorldSolidMesh> {
    if positions.is_empty() || indices.is_empty() {
        return None;
    }
    let mut tris = Vec::with_capacity(indices.len());
    let mut bvh_items = Vec::with_capacity(indices.len());
    for &[a, b, c] in indices {
        let (ia, ib, ic) = (a as usize, b as usize, c as usize);
        if ia >= positions.len() || ib >= positions.len() || ic >= positions.len() {
            continue;
        }
        let tri = [positions[ia], positions[ib], positions[ic]];
        let bb = IntervalBox3::from_points(&tri);
        let ti = tris.len();
        tris.push(tri);
        bvh_items.push((ti, bb));
    }
    if tris.is_empty() {
        return None;
    }
    let bvh = Bvh3::build(&bvh_items);
    let bbox = IntervalBox3::from_points(positions);
    Some(WorldSolidMesh { tris, bvh, bbox })
}

fn build_world_mesh(asm: &Assembly, inst_idx: usize) -> Option<WorldSolidMesh> {
    let inst = asm.instances.get(inst_idx)?;
    let part = asm.parts.get(inst.part.0)?;
    let (positions, _normals, indices) = part.brep.tessellate_solid(part.solid);
    if positions.is_empty() || indices.is_empty() {
        return None;
    }
    let world_pts: Vec<DVec3> = positions
        .iter()
        .map(|&p| inst.transform.transform_point(p))
        .collect();
    build_world_mesh_from_buffers(&world_pts, &indices)
}

/// Exact closest point on triangle `(a, b, c)` to point `p`, returning `(closest_pt, dist_sq)`.
fn closest_point_on_triangle(p: DVec3, a: DVec3, b: DVec3, c: DVec3) -> (DVec3, f64) {
    let ab = b - a;
    let ac = c - a;
    let ap = p - a;
    let d1 = ab.dot(ap);
    let d2 = ac.dot(ap);
    if d1 <= 0.0 && d2 <= 0.0 {
        return (a, ap.length_squared());
    }
    let bp = p - b;
    let d3 = ab.dot(bp);
    let d4 = ac.dot(bp);
    if d3 >= 0.0 && d4 <= d3 {
        return (b, bp.length_squared());
    }
    let vc = d1 * d4 - d3 * d2;
    if vc <= 0.0 && d1 >= 0.0 && d3 <= 0.0 {
        let v = d1 / (d1 - d3);
        let q = a + ab * v;
        return (q, (p - q).length_squared());
    }
    let cp = p - c;
    let d5 = ab.dot(cp);
    let d6 = ac.dot(cp);
    if d6 >= 0.0 && d5 <= d6 {
        return (c, cp.length_squared());
    }
    let vb = d5 * d2 - d1 * d6;
    if vb <= 0.0 && d2 >= 0.0 && d6 <= 0.0 {
        let w = d2 / (d2 - d6);
        let q = a + ac * w;
        return (q, (p - q).length_squared());
    }
    let va = d3 * d6 - d5 * d4;
    if va <= 0.0 && (d4 - d3) >= 0.0 && (d5 - d6) >= 0.0 {
        let w = (d4 - d3) / ((d4 - d3) + (d5 - d6));
        let q = b + (c - b) * w;
        return (q, (p - q).length_squared());
    }
    let denom = 1.0 / (va + vb + vc);
    let v = vb * denom;
    let w = vc * denom;
    let q = a + ab * v + ac * w;
    (q, (p - q).length_squared())
}

/// Closest points between 3D segments `(p1, q1)` and `(p2, q2)`, returning `(c1, c2, dist_sq)`.
fn closest_points_segments_3d(p1: DVec3, q1: DVec3, p2: DVec3, q2: DVec3) -> (DVec3, DVec3, f64) {
    let d1 = q1 - p1;
    let d2 = q2 - p2;
    let r = p1 - p2;
    let a = d1.dot(d1);
    let e = d2.dot(d2);
    let f = d2.dot(r);

    let (s, t) = if a <= 1e-24 && e <= 1e-24 {
        (0.0, 0.0)
    } else if a <= 1e-24 {
        (0.0, (f / e).clamp(0.0, 1.0))
    } else {
        let c = d1.dot(r);
        if e <= 1e-24 {
            ((-c / a).clamp(0.0, 1.0), 0.0)
        } else {
            let b = d1.dot(d2);
            let denom = a * e - b * b;
            let mut s = if denom.abs() > 1e-24 {
                ((b * f - c * e) / denom).clamp(0.0, 1.0)
            } else {
                0.0
            };
            let mut t = (b * s + f) / e;
            if t < 0.0 {
                t = 0.0;
                s = (-c / a).clamp(0.0, 1.0);
            } else if t > 1.0 {
                t = 1.0;
                s = ((b - c) / a).clamp(0.0, 1.0);
            }
            (s, t)
        }
    };
    let c1 = p1 + d1 * s;
    let c2 = p2 + d2 * t;
    (c1, c2, (c1 - c2).length_squared())
}

/// Exact strict triangle-triangle intersection test (rejecting mere flush face-to-face touching
/// within `touch_eps` so mated parts resting flush against each other report 0 interference!).
fn triangles_strictly_intersect(t1: &[DVec3; 3], t2: &[DVec3; 3], touch_eps: f64) -> bool {
    let n1 = (t1[1] - t1[0]).cross(t1[2] - t1[0]);
    let n2 = (t2[1] - t2[0]).cross(t2[2] - t2[0]);
    let l1 = n1.length();
    let l2 = n2.length();
    if l1 < 1e-14 || l2 < 1e-14 {
        return false;
    }
    let n1 = n1 / l1;
    let n2 = n2 / l2;

    // Signed distances of t2 vertices to plane of t1
    let d2 = [
        (t2[0] - t1[0]).dot(n1),
        (t2[1] - t1[0]).dot(n1),
        (t2[2] - t1[0]).dot(n1),
    ];
    if (d2[0] >= -touch_eps && d2[1] >= -touch_eps && d2[2] >= -touch_eps)
        || (d2[0] <= touch_eps && d2[1] <= touch_eps && d2[2] <= touch_eps)
    {
        return false;
    }

    // Signed distances of t1 vertices to plane of t2
    let d1 = [
        (t1[0] - t2[0]).dot(n2),
        (t1[1] - t2[0]).dot(n2),
        (t1[2] - t2[0]).dot(n2),
    ];
    if (d1[0] >= -touch_eps && d1[1] >= -touch_eps && d1[2] >= -touch_eps)
        || (d1[0] <= touch_eps && d1[1] <= touch_eps && d1[2] <= touch_eps)
    {
        return false;
    }

    // Compute exact line-of-intersection intervals for both triangles along `dir = n1 × n2`
    let dir = n1.cross(n2);
    if dir.length_squared() < 1e-20 {
        return false;
    }
    let dir = dir.normalize();

    let tri_interval = |tri: &[DVec3; 3], dists: &[f64; 3]| -> Option<(f64, f64)> {
        let mut vals = Vec::with_capacity(4);
        for i in 0..3 {
            let j = (i + 1) % 3;
            let da = dists[i];
            let db = dists[j];
            if (da > 0.0 && db < 0.0) || (da < 0.0 && db > 0.0) {
                let t = da / (da - db);
                let p = tri[i] + (tri[j] - tri[i]) * t;
                vals.push(p.dot(dir));
            } else if da.abs() <= 1e-12 {
                vals.push(tri[i].dot(dir));
            }
        }
        if vals.len() < 2 {
            return None;
        }
        let lo = vals.iter().copied().fold(f64::INFINITY, f64::min);
        let hi = vals.iter().copied().fold(f64::NEG_INFINITY, f64::max);
        Some((lo, hi))
    };

    if let (Some((a0, a1)), Some((b0, b1))) = (tri_interval(t1, &d1), tri_interval(t2, &d2)) {
        let overlap_lo = a0.max(b0);
        let overlap_hi = a1.min(b1);
        overlap_hi - overlap_lo > touch_eps
    } else {
        false
    }
}

/// Exact minimum distance between two 3D triangles returning `(pt_on_t1, pt_on_t2, dist_sq)`.
fn triangle_triangle_distance(t1: &[DVec3; 3], t2: &[DVec3; 3]) -> (DVec3, DVec3, f64) {
    let mut best = (t1[0], t2[0], f64::INFINITY);
    for &v in t1 {
        let (q, d2) = closest_point_on_triangle(v, t2[0], t2[1], t2[2]);
        if d2 < best.2 {
            best = (v, q, d2);
        }
    }
    for &v in t2 {
        let (q, d2) = closest_point_on_triangle(v, t1[0], t1[1], t1[2]);
        if d2 < best.2 {
            best = (q, v, d2);
        }
    }
    for i in 0..3 {
        let a0 = t1[i];
        let a1 = t1[(i + 1) % 3];
        for j in 0..3 {
            let b0 = t2[j];
            let b1 = t2[(j + 1) % 3];
            let (c1, c2, d2) = closest_points_segments_3d(a0, a1, b0, b1);
            if d2 < best.2 {
                best = (c1, c2, d2);
            }
        }
    }
    best
}

/// Exact generalized winding number point-inside-closed-mesh check (catches complete enclosure!).
fn point_strictly_inside_mesh(p: DVec3, tris: &[[DVec3; 3]], tol: f64) -> bool {
    let mut omega = 0.0_f64;
    let mut min_d2 = f64::INFINITY;
    for &[a, b, c] in tris {
        let (_, d2) = closest_point_on_triangle(p, a, b, c);
        if d2 < min_d2 {
            min_d2 = d2;
        }
        let va = a - p;
        let vb = b - p;
        let vc = c - p;
        let la = va.length();
        let lb = vb.length();
        let lc = vc.length();
        if la < 1e-14 || lb < 1e-14 || lc < 1e-14 {
            return false;
        }
        let num = va.dot(vb.cross(vc));
        let den = la * lb * lc + va.dot(vb) * lc + vb.dot(vc) * la + vc.dot(va) * lb;
        omega += 2.0 * num.atan2(den);
    }
    (omega / (4.0 * PI)) > 0.5 && min_d2.sqrt() > tol
}

/// Runs BVH-accelerated pairwise interference & exact minimum clearance analysis across every
/// distinct pair of `PartInstance`s in `asm`.
///
/// Parts resting flush in mated face contact (within `touch_eps`, e.g. `1e-4`) are reported as
/// `interfering = false, min_clearance = 0.0`, while genuine volumetric overlap reports
/// `interfering = true`.
pub fn check_assembly_interference(asm: &Assembly, touch_eps: f64) -> Vec<PairInterferenceReport> {
    let meshes: Vec<Option<WorldSolidMesh>> = (0..asm.instances.len())
        .map(|i| build_world_mesh(asm, i))
        .collect();
    check_world_solid_meshes(&meshes, touch_eps)
}

/// Runs BVH-accelerated pairwise interference & exact minimum clearance analysis across
/// arbitrary world-space triangle meshes `(positions, triangles)` (e.g. mixed B-Rep, Curved,
/// NURBS, SubD, SDF, and Polygon bodies in a live multi-body CAD scene).
pub fn check_world_meshes_interference(
    mesh_buffers: &[(&[DVec3], &[[u32; 3]])],
    touch_eps: f64,
) -> Vec<PairInterferenceReport> {
    let meshes: Vec<Option<WorldSolidMesh>> = mesh_buffers
        .iter()
        .map(|&(pos, idx)| build_world_mesh_from_buffers(pos, idx))
        .collect();
    check_world_solid_meshes(&meshes, touch_eps)
}

fn check_world_solid_meshes(
    meshes: &[Option<WorldSolidMesh>],
    touch_eps: f64,
) -> Vec<PairInterferenceReport> {
    let mut reports = Vec::new();
    let n = meshes.len();

    for i in 0..n {
        let Some(ref ma) = meshes[i] else {
            continue;
        };
        for (j, mb_opt) in meshes.iter().enumerate().skip(i + 1) {
            let Some(ref mb) = *mb_opt else {
                continue;
            };

            let mut intersecting = 0usize;
            let mut hit_pt_a: Option<DVec3> = None;
            let mut hit_pt_b: Option<DVec3> = None;
            if ma.bbox.overlaps(&mb.bbox) {
                let mut pairs = Vec::new();
                Bvh3::query_tree_pairs(&ma.bvh, &mb.bvh, &mut pairs);
                for (ta, tb) in pairs {
                    if triangles_strictly_intersect(&ma.tris[ta], &mb.tris[tb], touch_eps) {
                        if hit_pt_a.is_none() {
                            let ca = (ma.tris[ta][0] + ma.tris[ta][1] + ma.tris[ta][2]) * (1.0 / 3.0);
                            let cb = (mb.tris[tb][0] + mb.tris[tb][1] + mb.tris[tb][2]) * (1.0 / 3.0);
                            hit_pt_a = Some(ca);
                            hit_pt_b = Some(cb);
                        }
                        intersecting += 1;
                    }
                }
            }

            // Also detect complete enclosure (small part totally inside larger part)
            let enclosed = if intersecting == 0 && ma.bbox.overlaps(&mb.bbox) {
                let sample_a = (ma.tris[0][0] + ma.tris[0][1] + ma.tris[0][2]) * (1.0 / 3.0);
                let sample_b = (mb.tris[0][0] + mb.tris[0][1] + mb.tris[0][2]) * (1.0 / 3.0);
                point_strictly_inside_mesh(sample_a, &mb.tris, touch_eps)
                    || point_strictly_inside_mesh(sample_b, &ma.tris, touch_eps)
            } else {
                false
            };

            let interfering = intersecting > 0 || enclosed;
            let (min_clearance, cp_a, cp_b) = if interfering {
                let ca = hit_pt_a.unwrap_or_else(|| (ma.tris[0][0] + ma.tris[0][1] + ma.tris[0][2]) * (1.0 / 3.0));
                let cb = hit_pt_b.unwrap_or_else(|| (mb.tris[0][0] + mb.tris[0][1] + mb.tris[0][2]) * (1.0 / 3.0));
                (0.0, ca, cb)
            } else {
                let mut best = (ma.tris[0][0], mb.tris[0][0], f64::INFINITY);
                for ta in &ma.tris {
                    let bba = IntervalBox3::from_points(ta);
                    for tb in &mb.tris {
                        // Fast AABB lower bound pruning
                        let bbb = IntervalBox3::from_points(tb);
                        let dx = (bba.x.min - bbb.x.max).max(bbb.x.min - bba.x.max).max(0.0);
                        let dy = (bba.y.min - bbb.y.max).max(bbb.y.min - bba.y.max).max(0.0);
                        let dz = (bba.z.min - bbb.z.max).max(bbb.z.min - bba.z.max).max(0.0);
                        if dx * dx + dy * dy + dz * dz >= best.2 {
                            continue;
                        }
                        let (qa, qb, d2) = triangle_triangle_distance(ta, tb);
                        if d2 < best.2 {
                            best = (qa, qb, d2);
                        }
                    }
                }
                let d = best.2.sqrt();
                (if d <= touch_eps { 0.0 } else { d }, best.0, best.1)
            };

            reports.push(PairInterferenceReport {
                inst_a: InstanceId(i),
                inst_b: InstanceId(j),
                interfering,
                intersecting_triangle_pairs: intersecting,
                min_clearance,
                closest_point_a: cp_a,
                closest_point_b: cp_b,
            });
        }
    }

    reports
}
