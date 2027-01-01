//! Fewer triangles with the same shape.

use std::cmp::Ordering;
use std::collections::{BinaryHeap, HashMap, HashSet};

use kernel_math::DVec3;

/// Compact upper-triangle symmetric 4×4 Garland–Heckbert error quadric `Q`:
/// `[a², ab, ac, ad, b², bc, bd, c², cd, d²]`.
#[derive(Debug, Clone, Copy, Default)]
struct SymQuadric([f64; 10]);

impl SymQuadric {
    fn from_plane(n: DVec3, d: f64) -> Self {
        let (a, b, c) = (n.x, n.y, n.z);
        Self([
            a * a,
            a * b,
            a * c,
            a * d,
            b * b,
            b * c,
            b * d,
            c * c,
            c * d,
            d * d,
        ])
    }

    fn add(self, other: Self) -> Self {
        let mut out = [0.0; 10];
        for i in 0..10 {
            out[i] = self.0[i] + other.0[i];
        }
        Self(out)
    }

    fn scale(self, s: f64) -> Self {
        let mut out = [0.0; 10];
        for i in 0..10 {
            out[i] = self.0[i] * s;
        }
        Self(out)
    }

    fn eval(&self, p: DVec3) -> f64 {
        let q = &self.0;
        let v = q[0] * p.x * p.x
            + 2.0 * q[1] * p.x * p.y
            + 2.0 * q[2] * p.x * p.z
            + 2.0 * q[3] * p.x
            + q[4] * p.y * p.y
            + 2.0 * q[5] * p.y * p.z
            + 2.0 * q[6] * p.y
            + q[7] * p.z * p.z
            + 2.0 * q[8] * p.z
            + q[9];
        v.max(0.0)
    }

    /// Computes optimal collapse position `v*` minimizing `v^T Q v`, falling back cleanly to
    /// the best of `{p0, p1, midpoint}` if `A` is near-singular or shifts excessively far.
    fn optimal_point(&self, p0: DVec3, p1: DVec3) -> (DVec3, f64) {
        let q = &self.0;
        let m = [[q[0], q[1], q[2]], [q[1], q[4], q[5]], [q[2], q[5], q[7]]];
        let rhs = [-q[3], -q[6], -q[8]];
        let det = m[0][0] * (m[1][1] * m[2][2] - m[1][2] * m[2][1])
            - m[0][1] * (m[1][0] * m[2][2] - m[1][2] * m[2][0])
            + m[0][2] * (m[1][0] * m[2][1] - m[1][1] * m[2][0]);

        let mid = (p0 + p1) * 0.5;
        let edge_len = (p1 - p0).length().max(1e-9);
        let mut best_p = mid;
        let mut best_e = self.eval(mid);

        for cand in [p0, p1] {
            let e = self.eval(cand);
            if e < best_e {
                best_e = e;
                best_p = cand;
            }
        }

        if det.abs() > 1e-10 {
            let inv = 1.0 / det;
            let dx = rhs[0] * (m[1][1] * m[2][2] - m[1][2] * m[2][1])
                - m[0][1] * (rhs[1] * m[2][2] - m[1][2] * rhs[2])
                + m[0][2] * (rhs[1] * m[2][1] - m[1][1] * rhs[2]);
            let dy = m[0][0] * (rhs[1] * m[2][2] - m[1][2] * rhs[2])
                - rhs[0] * (m[1][0] * m[2][2] - m[1][2] * m[2][0])
                + m[0][2] * (m[1][0] * rhs[2] - rhs[1] * m[2][0]);
            let dz = m[0][0] * (m[1][1] * rhs[2] - rhs[1] * m[2][1])
                - m[0][1] * (m[1][0] * rhs[2] - rhs[1] * m[2][0])
                + rhs[0] * (m[1][0] * m[2][1] - m[1][1] * m[2][0]);
            let p_opt = DVec3::new(dx * inv, dy * inv, dz * inv);
            if p_opt.x.is_finite()
                && p_opt.y.is_finite()
                && p_opt.z.is_finite()
                && (p_opt - mid).length() <= 1.5 * edge_len
            {
                let e = self.eval(p_opt);
                if e <= best_e {
                    best_e = e;
                    best_p = p_opt;
                }
            }
        }
        (best_p, best_e)
    }
}

#[derive(Debug, Clone, Copy)]
struct HeapEdge {
    cost: f64,
    u: usize,
    v: usize,
    ver_u: u32,
    ver_v: u32,
    opt_pt: DVec3,
}

impl PartialEq for HeapEdge {
    fn eq(&self, other: &Self) -> bool {
        self.cost == other.cost && self.u == other.u && self.v == other.v
    }
}

impl Eq for HeapEdge {}

impl PartialOrd for HeapEdge {
    fn partial_cmp(&self, other: &Self) -> Option<Ordering> {
        Some(self.cmp(other))
    }
}

impl Ord for HeapEdge {
    fn cmp(&self, other: &Self) -> Ordering {
        // Min-heap by cost
        other.cost.total_cmp(&self.cost)
    }
}

/// **Garland–Heckbert (1997) Quadric Error Metric (QEM) Mesh Simplification**:
/// decimates an indexed triangle mesh down toward `target_triangles` while preserving sharp
/// features, boundary loops, volume, and outward face orientations (rejecting foldovers).
pub fn simplify_mesh_qem(
    positions: &[DVec3],
    triangles: &[[u32; 3]],
    target_triangles: usize,
) -> (Vec<DVec3>, Vec<[u32; 3]>) {
    let n_verts = positions.len();
    let n_tris = triangles.len();
    if n_tris <= target_triangles.max(4) || n_verts < 4 {
        return (positions.to_vec(), triangles.to_vec());
    }

    let mut pos = positions.to_vec();
    let mut tris: Vec<[usize; 3]> = triangles
        .iter()
        .map(|&[a, b, c]| [a as usize, b as usize, c as usize])
        .collect();
    let mut tri_alive = vec![true; n_tris];
    let mut vert_alive = vec![true; n_verts];
    let mut vert_ver = vec![0u32; n_verts];
    let mut vert_tris: Vec<Vec<usize>> = vec![Vec::new(); n_verts];
    let mut quadrics = vec![SymQuadric::default(); n_verts];

    // Edge-face incidence for boundary penalty detection
    let mut edge_counts: HashMap<(usize, usize), Vec<usize>> = HashMap::new();

    for (ti, &[a, b, c]) in tris.iter().enumerate() {
        if a >= n_verts || b >= n_verts || c >= n_verts || a == b || b == c || c == a {
            tri_alive[ti] = false;
            continue;
        }
        vert_tris[a].push(ti);
        vert_tris[b].push(ti);
        vert_tris[c].push(ti);
        let n = (pos[b] - pos[a]).cross(pos[c] - pos[a]);
        let len = n.length();
        if len > 1e-15 {
            let nu = n / len;
            let d = -nu.dot(pos[a]);
            let q = SymQuadric::from_plane(nu, d);
            quadrics[a] = quadrics[a].add(q);
            quadrics[b] = quadrics[b].add(q);
            quadrics[c] = quadrics[c].add(q);
        }
        for (u, v) in [(a, b), (b, c), (c, a)] {
            let k = if u < v { (u, v) } else { (v, u) };
            edge_counts.entry(k).or_default().push(ti);
        }
    }

    // Add perpendicular boundary penalty planes so open edges stay geometrically anchored
    let mut boundary_verts: HashSet<usize> = HashSet::new();
    for (&(u, v), inc) in &edge_counts {
        if inc.len() == 1 {
            boundary_verts.insert(u);
            boundary_verts.insert(v);
            let [a, b, c] = tris[inc[0]];
            let fn_raw = (pos[b] - pos[a]).cross(pos[c] - pos[a]);
            let edge_vec = pos[v] - pos[u];
            let bn = edge_vec.cross(fn_raw);
            if bn.length() > 1e-15 {
                let bnu = bn.normalize();
                let q_pen = SymQuadric::from_plane(bnu, -bnu.dot(pos[u])).scale(10.0);
                quadrics[u] = quadrics[u].add(q_pen);
                quadrics[v] = quadrics[v].add(q_pen);
            }
        }
    }

    let mut heap: BinaryHeap<HeapEdge> = BinaryHeap::with_capacity(edge_counts.len() * 2);
    for &(u, v) in edge_counts.keys() {
        let q = quadrics[u].add(quadrics[v]);
        let (opt_pt, cost) = q.optimal_point(pos[u], pos[v]);
        heap.push(HeapEdge {
            cost,
            u,
            v,
            ver_u: 0,
            ver_v: 0,
            opt_pt,
        });
    }

    let mut live_tris = tri_alive.iter().filter(|&&a| a).count();

    while live_tris > target_triangles {
        let Some(top) = heap.pop() else {
            break;
        };
        if !vert_alive[top.u]
            || !vert_alive[top.v]
            || vert_ver[top.u] != top.ver_u
            || vert_ver[top.v] != top.ver_v
            || top.u == top.v
        {
            continue;
        }
        // Keep open boundary topology intact when only one endpoint is on boundary
        let bu = boundary_verts.contains(&top.u);
        let bv = boundary_verts.contains(&top.v);
        let target_pt = if bu && !bv {
            pos[top.u]
        } else if bv && !bu {
            pos[top.v]
        } else {
            top.opt_pt
        };

        // Foldover & normal-inversion guard on all surviving neighbor triangles
        let mut would_fold = false;
        let check_side = |vid: usize, other: usize| -> bool {
            for &ti in &vert_tris[vid] {
                if !tri_alive[ti] {
                    continue;
                }
                let t = tris[ti];
                if t.contains(&other) {
                    continue; // will collapse away cleanly
                }
                let p_old = [pos[t[0]], pos[t[1]], pos[t[2]]];
                let n_old = (p_old[1] - p_old[0]).cross(p_old[2] - p_old[0]);
                let mut p_new = p_old;
                for k in 0..3 {
                    if t[k] == vid {
                        p_new[k] = target_pt;
                    }
                }
                let n_new = (p_new[1] - p_new[0]).cross(p_new[2] - p_new[0]);
                let l_old = n_old.length();
                let l_new = n_new.length();
                if l_old > 1e-14 && (l_new < 1e-14 || n_old.dot(n_new) / (l_old * l_new) < 0.25) {
                    return true;
                }
            }
            false
        };
        if check_side(top.u, top.v) || check_side(top.v, top.u) {
            would_fold = true;
        }
        if would_fold {
            continue;
        }

        // Collapse v -> u
        pos[top.u] = target_pt;
        quadrics[top.u] = quadrics[top.u].add(quadrics[top.v]);
        if bv {
            boundary_verts.insert(top.u);
        }
        vert_alive[top.v] = false;
        vert_ver[top.u] += 1;

        let v_tris = std::mem::take(&mut vert_tris[top.v]);
        for ti in v_tris {
            if !tri_alive[ti] {
                continue;
            }
            let t = &mut tris[ti];
            if t.contains(&top.u) {
                tri_alive[ti] = false;
                live_tris = live_tris.saturating_sub(1);
            } else {
                for slot in t.iter_mut() {
                    if *slot == top.v {
                        *slot = top.u;
                    }
                }
                vert_tris[top.u].push(ti);
            }
        }
        vert_tris[top.u].retain(|&ti| tri_alive[ti]);

        // Re-push updated neighbor edges of u into the min-heap
        let mut neighbors: HashSet<usize> = HashSet::new();
        for &ti in &vert_tris[top.u] {
            for &w in &tris[ti] {
                if w != top.u && vert_alive[w] {
                    neighbors.insert(w);
                }
            }
        }
        for w in neighbors {
            let (a, b) = if top.u < w { (top.u, w) } else { (w, top.u) };
            let q = quadrics[a].add(quadrics[b]);
            let (opt_pt, cost) = q.optimal_point(pos[a], pos[b]);
            heap.push(HeapEdge {
                cost,
                u: a,
                v: b,
                ver_u: vert_ver[a],
                ver_v: vert_ver[b],
                opt_pt,
            });
        }
    }

    // Compact live vertices & triangles
    let mut remap: HashMap<usize, u32> = HashMap::new();
    let mut out_pos = Vec::new();
    let mut out_tris = Vec::with_capacity(live_tris);
    for (ti, &t) in tris.iter().enumerate() {
        if !tri_alive[ti] || t[0] == t[1] || t[1] == t[2] || t[2] == t[0] {
            continue;
        }
        let mut nt = [0u32; 3];
        for k in 0..3 {
            let old = t[k];
            let nid = *remap.entry(old).or_insert_with(|| {
                let id = out_pos.len() as u32;
                out_pos.push(pos[old]);
                id
            });
            nt[k] = nid;
        }
        out_tris.push(nt);
    }

    (out_pos, out_tris)
}
