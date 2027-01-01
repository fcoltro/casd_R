//! Questions about triangle meshes: the shortest distance between two, and cuts with a plane.

use std::collections::HashMap;

use kernel_math::{DVec2, DVec3};

/// Exact shortest Euclidean distance and witness points between two 3D solids or meshes.
#[derive(Debug, Clone, Copy)]
pub struct DistanceQueryResult {
    pub distance: f64,
    pub point_a: DVec3,
    pub point_b: DVec3,
}

/// Exact planar cross-section slice of a 3D solid, containing ordered closed 3D loops,
/// projected 2D loops in the slice plane basis `(axis_u, axis_v)`, and net enclosed area
/// (outer loops positive, internal hole cavities subtracted automatically).
#[derive(Debug, Clone)]
pub struct SectionSlice {
    pub plane_origin: DVec3,
    pub plane_normal: DVec3,
    pub axis_u: DVec3,
    pub axis_v: DVec3,
    pub loops_3d: Vec<Vec<DVec3>>,
    pub loops_2d: Vec<Vec<DVec2>>,
    pub total_area: f64,
}

#[derive(Debug, Clone, Copy)]
struct Aabb3 {
    min: DVec3,
    max: DVec3,
}

impl Aabb3 {
    fn from_tri(v: [DVec3; 3]) -> Self {
        Self {
            min: DVec3::new(
                v[0].x.min(v[1].x).min(v[2].x),
                v[0].y.min(v[1].y).min(v[2].y),
                v[0].z.min(v[1].z).min(v[2].z),
            ),
            max: DVec3::new(
                v[0].x.max(v[1].x).max(v[2].x),
                v[0].y.max(v[1].y).max(v[2].y),
                v[0].z.max(v[1].z).max(v[2].z),
            ),
        }
    }

    fn union(self, other: Self) -> Self {
        Self {
            min: DVec3::new(
                self.min.x.min(other.min.x),
                self.min.y.min(other.min.y),
                self.min.z.min(other.min.z),
            ),
            max: DVec3::new(
                self.max.x.max(other.max.x),
                self.max.y.max(other.max.y),
                self.max.z.max(other.max.z),
            ),
        }
    }

    fn centroid(&self) -> DVec3 {
        (self.min + self.max) * 0.5
    }

    fn dist_sq_to_aabb(&self, other: &Self) -> f64 {
        let dx = (self.min.x - other.max.x).max(other.min.x - self.max.x).max(0.0);
        let dy = (self.min.y - other.max.y).max(other.min.y - self.max.y).max(0.0);
        let dz = (self.min.z - other.max.z).max(other.min.z - self.max.z).max(0.0);
        dx * dx + dy * dy + dz * dz
    }
}

#[derive(Debug, Clone, Copy)]
struct TriPrim {
    verts: [DVec3; 3],
    bounds: Aabb3,
    centroid: DVec3,
}

#[derive(Debug)]
enum BvhNode {
    Leaf {
        bounds: Aabb3,
        start: usize,
        count: usize,
    },
    Internal {
        bounds: Aabb3,
        left: Box<BvhNode>,
        right: Box<BvhNode>,
    },
}

impl BvhNode {
    fn bounds(&self) -> Aabb3 {
        match self {
            Self::Leaf { bounds, .. } | Self::Internal { bounds, .. } => *bounds,
        }
    }
}

struct TriBvh {
    prims: Vec<TriPrim>,
    root: Option<BvhNode>,
}

impl TriBvh {
    fn build(positions: &[DVec3], triangles: &[[u32; 3]]) -> Self {
        let mut prims = Vec::with_capacity(triangles.len());
        for &[a, b, c] in triangles {
            let (ia, ib, ic) = (a as usize, b as usize, c as usize);
            if ia >= positions.len() || ib >= positions.len() || ic >= positions.len() {
                continue;
            }
            let verts = [positions[ia], positions[ib], positions[ic]];
            let bounds = Aabb3::from_tri(verts);
            prims.push(TriPrim {
                verts,
                bounds,
                centroid: bounds.centroid(),
            });
        }
        let n = prims.len();
        let root = if n == 0 {
            None
        } else {
            Some(Self::build_node(&mut prims, 0, n))
        };
        Self { prims, root }
    }

    fn build_node(prims: &mut [TriPrim], start: usize, end: usize) -> BvhNode {
        let mut bounds = prims[start].bounds;
        let mut cmin = prims[start].centroid;
        let mut cmax = prims[start].centroid;
        for p in &prims[start + 1..end] {
            bounds = bounds.union(p.bounds);
            cmin = DVec3::new(
                cmin.x.min(p.centroid.x),
                cmin.y.min(p.centroid.y),
                cmin.z.min(p.centroid.z),
            );
            cmax = DVec3::new(
                cmax.x.max(p.centroid.x),
                cmax.y.max(p.centroid.y),
                cmax.z.max(p.centroid.z),
            );
        }

        let count = end - start;
        if count <= 4 {
            return BvhNode::Leaf {
                bounds,
                start,
                count,
            };
        }

        let ext = cmax - cmin;
        let axis = if ext.x >= ext.y && ext.x >= ext.z {
            0
        } else if ext.y >= ext.z {
            1
        } else {
            2
        };

        let mid = start + count / 2;
        let slice = &mut prims[start..end];
        let local_mid = count / 2;
        slice.select_nth_unstable_by(local_mid, |a, b| {
            let ka = match axis {
                0 => a.centroid.x,
                1 => a.centroid.y,
                _ => a.centroid.z,
            };
            let kb = match axis {
                0 => b.centroid.x,
                1 => b.centroid.y,
                _ => b.centroid.z,
            };
            ka.total_cmp(&kb)
        });

        let left = Box::new(Self::build_node(prims, start, mid));
        let right = Box::new(Self::build_node(prims, mid, end));
        BvhNode::Internal {
            bounds,
            left,
            right,
        }
    }

}

/// Exact closest point on triangle `(a, b, c)` to query point `p` (Ericson Voronoi regions).
fn moller_trumbore(origin: DVec3, dir: DVec3, tri: [DVec3; 3]) -> Option<(f64, DVec3)> {
    let e1 = tri[1] - tri[0];
    let e2 = tri[2] - tri[0];
    let h = dir.cross(e2);
    let det = e1.dot(h);
    if det.abs() < 1e-13 {
        return None;
    }
    let inv_det = 1.0 / det;
    let s = origin - tri[0];
    let u = inv_det * s.dot(h);
    if !(-1e-10..=1.0 + 1e-10).contains(&u) {
        return None;
    }
    let q = s.cross(e1);
    let v = inv_det * dir.dot(q);
    if v < -1e-10 || u + v > 1.0 + 1e-10 {
        return None;
    }
    let t = inv_det * e2.dot(q);
    let n = e1.cross(e2);
    let n_len = n.length();
    if n_len < 1e-15 {
        return None;
    }
    Some((t, n / n_len))
}

fn closest_point_on_triangle(p: DVec3, a: DVec3, b: DVec3, c: DVec3) -> DVec3 {
    let ab = b - a;
    let ac = c - a;
    let ap = p - a;
    let d1 = ab.dot(ap);
    let d2 = ac.dot(ap);
    if d1 <= 0.0 && d2 <= 0.0 {
        return a;
    }

    let bp = p - b;
    let d3 = ab.dot(bp);
    let d4 = ac.dot(bp);
    if d3 >= 0.0 && d4 <= d3 {
        return b;
    }

    let vc = d1 * d4 - d3 * d2;
    if vc <= 0.0 && d1 >= 0.0 && d3 <= 0.0 {
        let v = d1 / (d1 - d3);
        return a + ab * v;
    }

    let cp = p - c;
    let d5 = ab.dot(cp);
    let d6 = ac.dot(cp);
    if d6 >= 0.0 && d5 <= d6 {
        return c;
    }

    let vb = d5 * d2 - d1 * d6;
    if vb <= 0.0 && d2 >= 0.0 && d6 <= 0.0 {
        let w = d2 / (d2 - d6);
        return a + ac * w;
    }

    let va = d3 * d6 - d5 * d4;
    if va <= 0.0 && (d4 - d3) >= 0.0 && (d5 - d6) >= 0.0 {
        let w = (d4 - d3) / ((d4 - d3) + (d5 - d6));
        return b + (c - b) * w;
    }

    let denom = 1.0 / (va + vb + vc);
    let v = vb * denom;
    let w = vc * denom;
    a + ab * v + ac * w
}

/// Exact closest point pair between 3D line segments `[p1, q1]` and `[p2, q2]`.
fn closest_points_seg_seg(p1: DVec3, q1: DVec3, p2: DVec3, q2: DVec3) -> (DVec3, DVec3) {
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
            let mut s = if denom != 0.0 {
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
    (p1 + d1 * s, p2 + d2 * t)
}

fn seg_pierces_tri(p0: DVec3, p1: DVec3, tri: [DVec3; 3]) -> Option<DVec3> {
    let d = p1 - p0;
    let len = d.length();
    if len < 1e-14 {
        return None;
    }
    let (t, _) = moller_trumbore(p0, d / len, tri)?;
    if (0.0..=len).contains(&t) {
        Some(p0 + d * (t / len))
    } else {
        None
    }
}

/// Exact minimum squared distance and closest witness points between two 3D triangles.
fn closest_points_tri_tri(t1: [DVec3; 3], t2: [DVec3; 3]) -> (f64, DVec3, DVec3) {
    // 1. Check exact edge-triangle piercing (distance = 0)
    for k in 0..3 {
        if let Some(hit) = seg_pierces_tri(t1[k], t1[(k + 1) % 3], t2) {
            return (0.0, hit, hit);
        }
        if let Some(hit) = seg_pierces_tri(t2[k], t2[(k + 1) % 3], t1) {
            return (0.0, hit, hit);
        }
    }

    let mut best_d2 = f64::INFINITY;
    let mut best_a = t1[0];
    let mut best_b = t2[0];

    // 2. All 9 edge-edge pairs
    for i in 0..3 {
        let a0 = t1[i];
        let a1 = t1[(i + 1) % 3];
        for j in 0..3 {
            let b0 = t2[j];
            let b1 = t2[(j + 1) % 3];
            let (pa, pb) = closest_points_seg_seg(a0, a1, b0, b1);
            let d2 = (pa - pb).length_squared();
            if d2 < best_d2 {
                best_d2 = d2;
                best_a = pa;
                best_b = pb;
            }
        }
    }

    // 3. All 6 vertex-triangle projections
    for &v in &t1 {
        let q = closest_point_on_triangle(v, t2[0], t2[1], t2[2]);
        let d2 = (v - q).length_squared();
        if d2 < best_d2 {
            best_d2 = d2;
            best_a = v;
            best_b = q;
        }
    }
    for &v in &t2 {
        let q = closest_point_on_triangle(v, t1[0], t1[1], t1[2]);
        let d2 = (q - v).length_squared();
        if d2 < best_d2 {
            best_d2 = d2;
            best_a = q;
            best_b = v;
        }
    }

    (best_d2, best_a, best_b)
}

fn bvh_min_dist(
    bvh_a: &TriBvh,
    node_a: &BvhNode,
    bvh_b: &TriBvh,
    node_b: &BvhNode,
    best_d2: &mut f64,
    best_a: &mut DVec3,
    best_b: &mut DVec3,
) {
    if node_a.bounds().dist_sq_to_aabb(&node_b.bounds()) >= *best_d2 {
        return;
    }
    match (node_a, node_b) {
        (
            BvhNode::Leaf {
                start: sa,
                count: ca,
                ..
            },
            BvhNode::Leaf {
                start: sb,
                count: cb,
                ..
            },
        ) => {
            for pa in &bvh_a.prims[*sa..*sa + *ca] {
                for pb in &bvh_b.prims[*sb..*sb + *cb] {
                    if pa.bounds.dist_sq_to_aabb(&pb.bounds) >= *best_d2 {
                        continue;
                    }
                    let (d2, wa, wb) = closest_points_tri_tri(pa.verts, pb.verts);
                    if d2 < *best_d2 {
                        *best_d2 = d2;
                        *best_a = wa;
                        *best_b = wb;
                        if d2 == 0.0 {
                            return;
                        }
                    }
                }
            }
        }
        (
            BvhNode::Internal {
                left: la,
                right: ra,
                ..
            },
            BvhNode::Leaf { .. },
        ) => {
            let dl = la.bounds().dist_sq_to_aabb(&node_b.bounds());
            let dr = ra.bounds().dist_sq_to_aabb(&node_b.bounds());
            if dl <= dr {
                bvh_min_dist(bvh_a, la, bvh_b, node_b, best_d2, best_a, best_b);
                bvh_min_dist(bvh_a, ra, bvh_b, node_b, best_d2, best_a, best_b);
            } else {
                bvh_min_dist(bvh_a, ra, bvh_b, node_b, best_d2, best_a, best_b);
                bvh_min_dist(bvh_a, la, bvh_b, node_b, best_d2, best_a, best_b);
            }
        }
        (
            BvhNode::Leaf { .. },
            BvhNode::Internal {
                left: lb,
                right: rb,
                ..
            },
        ) => {
            let dl = node_a.bounds().dist_sq_to_aabb(&lb.bounds());
            let dr = node_a.bounds().dist_sq_to_aabb(&rb.bounds());
            if dl <= dr {
                bvh_min_dist(bvh_a, node_a, bvh_b, lb, best_d2, best_a, best_b);
                bvh_min_dist(bvh_a, node_a, bvh_b, rb, best_d2, best_a, best_b);
            } else {
                bvh_min_dist(bvh_a, node_a, bvh_b, rb, best_d2, best_a, best_b);
                bvh_min_dist(bvh_a, node_a, bvh_b, lb, best_d2, best_a, best_b);
            }
        }
        (
            BvhNode::Internal {
                left: la,
                right: ra,
                ..
            },
            BvhNode::Internal {
                left: lb,
                right: rb,
                ..
            },
        ) => {
            let mut pairs = [
                (la.bounds().dist_sq_to_aabb(&lb.bounds()), la, lb),
                (la.bounds().dist_sq_to_aabb(&rb.bounds()), la, rb),
                (ra.bounds().dist_sq_to_aabb(&lb.bounds()), ra, lb),
                (ra.bounds().dist_sq_to_aabb(&rb.bounds()), ra, rb),
            ];
            pairs.sort_by(|x, y| x.0.total_cmp(&y.0));
            for (d, na, nb) in pairs {
                if d < *best_d2 {
                    bvh_min_dist(bvh_a, na, bvh_b, nb, best_d2, best_a, best_b);
                }
            }
        }
    }
}

/// Computes the exact minimum Euclidean distance and closest surface witness points between
/// two indexed triangle meshes using dual-BVH branch-and-bound pruning.
pub fn shortest_distance_meshes(
    pos_a: &[DVec3],
    tris_a: &[[u32; 3]],
    pos_b: &[DVec3],
    tris_b: &[[u32; 3]],
) -> Option<DistanceQueryResult> {
    let bvh_a = TriBvh::build(pos_a, tris_a);
    let bvh_b = TriBvh::build(pos_b, tris_b);
    let root_a = bvh_a.root.as_ref()?;
    let root_b = bvh_b.root.as_ref()?;

    let mut best_d2 = f64::INFINITY;
    let mut best_a = DVec3::ZERO;
    let mut best_b = DVec3::ZERO;
    bvh_min_dist(&bvh_a, root_a, &bvh_b, root_b, &mut best_d2, &mut best_a, &mut best_b);

    if !best_d2.is_finite() {
        return None;
    }
    Some(DistanceQueryResult {
        distance: best_d2.sqrt(),
        point_a: best_a,
        point_b: best_b,
    })
}

fn plane_orthonormal_basis(normal_unit: DVec3) -> (DVec3, DVec3) {
    let ref_axis = if normal_unit.z.abs() < 0.9 {
        DVec3::Z
    } else {
        DVec3::X
    };
    let u = ref_axis.cross(normal_unit).normalize();
    let v = normal_unit.cross(u).normalize();
    (u, v)
}

/// Intersects an indexed closed triangle mesh with an arbitrary 3D plane `(plane_origin, plane_normal)`,
/// chaining oriented cross-section segments into closed 3D & 2D contour loops and computing exact
/// net cross-sectional area (outer loops positive, interior holes subtracted).
pub fn section_slice_mesh(
    positions: &[DVec3],
    triangles: &[[u32; 3]],
    plane_origin: DVec3,
    plane_normal: DVec3,
) -> SectionSlice {
    let n_len = plane_normal.length();
    let n = if n_len > 1e-15 {
        plane_normal / n_len
    } else {
        DVec3::Z
    };
    let (axis_u, axis_v) = plane_orthonormal_basis(n);

    // Collect consistently-oriented 3D cross-section segments using symbolic positive perturbation
    // on exact-plane vertices so every watertight slice yields a clean 1-manifold loop set.
    let mut segments: Vec<(DVec3, DVec3)> = Vec::new();
    const EPS_PERTURB: f64 = 1e-11;

    for &[ia, ib, ic] in triangles {
        let (a, b, c) = (ia as usize, ib as usize, ic as usize);
        if a >= positions.len() || b >= positions.len() || c >= positions.len() {
            continue;
        }
        let pts = [positions[a], positions[b], positions[c]];
        let tn = (pts[1] - pts[0]).cross(pts[2] - pts[0]);
        if tn.length_squared() < 1e-24 {
            continue;
        }

        let mut d = [0.0; 3];
        for k in 0..3 {
            let raw = (pts[k] - plane_origin).dot(n);
            d[k] = if raw.abs() < EPS_PERTURB {
                EPS_PERTURB
            } else {
                raw
            };
        }

        let mut crossings: [DVec3; 2] = [DVec3::ZERO; 2];
        let mut count = 0usize;
        for e in 0..3 {
            let e_next = (e + 1) % 3;
            let da = d[e];
            let db = d[e_next];
            if (da > 0.0 && db < 0.0) || (da < 0.0 && db > 0.0) {
                let t = da / (da - db);
                let p = pts[e] + (pts[e_next] - pts[e]) * t;
                if count < 2 {
                    crossings[count] = p;
                    count += 1;
                }
            }
        }

        if count == 2 {
            let seg = crossings[1] - crossings[0];
            if seg.length_squared() < 1e-20 {
                continue;
            }
            // Orient segment so outer solid boundaries wind CCW in (axis_u, axis_v)
            // and interior cavities/holes wind CW (negative signed shoelace area).
            let desired_dir = n.cross(tn);
            if desired_dir.dot(seg) >= 0.0 {
                segments.push((crossings[0], crossings[1]));
            } else {
                segments.push((crossings[1], crossings[0]));
            }
        }
    }

    // Chain directed segments head-to-tail using quantized spatial lookup + nearest fallback
    let quant = |p: DVec3| -> (i64, i64, i64) {
        (
            (p.x * 1e5).round() as i64,
            (p.y * 1e5).round() as i64,
            (p.z * 1e5).round() as i64,
        )
    };

    let mut start_map: HashMap<(i64, i64, i64), Vec<usize>> = HashMap::new();
    for (idx, &(s, _)) in segments.iter().enumerate() {
        start_map.entry(quant(s)).or_default().push(idx);
    }

    let mut used = vec![false; segments.len()];
    let mut loops_3d: Vec<Vec<DVec3>> = Vec::new();

    for seed in 0..segments.len() {
        if used[seed] {
            continue;
        }
        used[seed] = true;
        let (p_start, mut cur_end) = segments[seed];
        let mut chain = vec![p_start, cur_end];

        loop {
            if (cur_end - p_start).length() < 1e-4 && chain.len() >= 3 {
                chain.pop(); // drop duplicate closing vertex
                break;
            }

            let mut next_seg = None;
            let q = quant(cur_end);
            'search: for dx in -1..=1 {
                for dy in -1..=1 {
                    for dz in -1..=1 {
                        if let Some(cands) = start_map.get(&(q.0 + dx, q.1 + dy, q.2 + dz)) {
                            let mut best_d2 = (2e-4_f64).powi(2);
                            for &ci in cands {
                                if !used[ci] {
                                    let d2 = (segments[ci].0 - cur_end).length_squared();
                                    if d2 < best_d2 {
                                        best_d2 = d2;
                                        next_seg = Some(ci);
                                    }
                                }
                            }
                            if next_seg.is_some() {
                                break 'search;
                            }
                        }
                    }
                }
            }

            let Some(ni) = next_seg else {
                break;
            };
            used[ni] = true;
            cur_end = segments[ni].1;
            chain.push(cur_end);
        }

        if chain.len() >= 3 {
            loops_3d.push(chain);
        }
    }

    let mut loops_2d = Vec::with_capacity(loops_3d.len());
    let mut total_signed_area = 0.0;
    for lp in &loops_3d {
        let pts2: Vec<DVec2> = lp
            .iter()
            .map(|&p| {
                let d = p - plane_origin;
                DVec2::new(d.dot(axis_u), d.dot(axis_v))
            })
            .collect();
        let mut area2 = 0.0;
        for i in 0..pts2.len() {
            let a = pts2[i];
            let b = pts2[(i + 1) % pts2.len()];
            area2 += a.x * b.y - b.x * a.y;
        }
        total_signed_area += 0.5 * area2;
        loops_2d.push(pts2);
    }

    SectionSlice {
        plane_origin,
        plane_normal: n,
        axis_u,
        axis_v,
        loops_3d,
        loops_2d,
        total_area: total_signed_area.abs(),
    }
}
