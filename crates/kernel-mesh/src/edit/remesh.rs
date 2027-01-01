//! Even triangles of about one size.

use std::collections::{HashMap, HashSet};

use kernel_math::DVec3;

/// Computes minimum interior triangle angle (in degrees) across an indexed triangle mesh.
pub fn min_triangle_angle_deg(positions: &[DVec3], triangles: &[[u32; 3]]) -> f64 {
    let mut min_ang = 180.0_f64;
    for &[a, b, c] in triangles {
        let p = [
            positions[a as usize],
            positions[b as usize],
            positions[c as usize],
        ];
        for k in 0..3 {
            let e1 = p[(k + 1) % 3] - p[k];
            let e2 = p[(k + 2) % 3] - p[k];
            let denom = e1.length() * e2.length();
            if denom > 1e-18 {
                let ang = (e1.dot(e2) / denom).clamp(-1.0, 1.0).acos().to_degrees();
                min_ang = min_ang.min(ang);
            }
        }
    }
    min_ang
}

fn tri_min_angle_rad(p0: DVec3, p1: DVec3, p2: DVec3) -> f64 {
    let pts = [p0, p1, p2];
    let mut best = std::f64::consts::PI;
    for k in 0..3 {
        let e1 = pts[(k + 1) % 3] - pts[k];
        let e2 = pts[(k + 2) % 3] - pts[k];
        let d = e1.length() * e2.length();
        if d <= 1e-18 {
            return 0.0;
        }
        best = best.min((e1.dot(e2) / d).clamp(-1.0, 1.0).acos());
    }
    best
}

fn split_quad_best_diag(
    pos: &[DVec3],
    q0: u32,
    q1: u32,
    q2: u32,
    q3: u32,
    out: &mut Vec<[u32; 3]>,
) {
    // Quad cycle (q0, q1, q2, q3) CCW: compare diagonal (q0, q2) vs (q1, q3) by worst angle
    let min_02 = tri_min_angle_rad(pos[q0 as usize], pos[q1 as usize], pos[q2 as usize]).min(
        tri_min_angle_rad(pos[q0 as usize], pos[q2 as usize], pos[q3 as usize]),
    );
    let min_13 = tri_min_angle_rad(pos[q1 as usize], pos[q2 as usize], pos[q3 as usize]).min(
        tri_min_angle_rad(pos[q1 as usize], pos[q3 as usize], pos[q0 as usize]),
    );
    if min_02 >= min_13 {
        out.push([q0, q1, q2]);
        out.push([q0, q2, q3]);
    } else {
        out.push([q1, q2, q3]);
        out.push([q1, q3, q0]);
    }
}

/// Performs greedy Delaunay edge flips across smooth (non-crease) manifold edges to maximize
/// the minimum interior triangle angle without altering sharp features or mesh volume.
fn delaunay_edge_flip_pass(pos: &[DVec3], tris: &mut [[u32; 3]]) -> usize {
    let mut edge_to_tris: HashMap<(u32, u32), Vec<(usize, u32)>> = HashMap::new();
    let mut existing_edges: HashSet<(u32, u32)> = HashSet::new();
    for (ti, &[a, b, c]) in tris.iter().enumerate() {
        for (u, v, opp) in [(a, b, c), (b, c, a), (c, a, b)] {
            let k = if u < v { (u, v) } else { (v, u) };
            existing_edges.insert(k);
            edge_to_tris.entry(k).or_default().push((ti, opp));
        }
    }

    let mut flipped_tri = vec![false; tris.len()];
    let mut flips = 0usize;

    for (&(u, v), inc) in &edge_to_tris {
        if inc.len() != 2 {
            continue;
        }
        let (t0, opp0) = inc[0];
        let (t1, opp1) = inc[1];
        if flipped_tri[t0] || flipped_tri[t1] || opp0 == opp1 {
            continue;
        }
        let new_key = if opp0 < opp1 {
            (opp0, opp1)
        } else {
            (opp1, opp0)
        };
        if existing_edges.contains(&new_key) {
            continue;
        }

        // Preserve consistent winding: find which triangle has directed edge u -> v
        let [a0, b0, c0] = tris[t0];
        let has_uv = (a0 == u && b0 == v) || (b0 == u && c0 == v) || (c0 == u && a0 == v);
        let (left_opp, right_opp) = if has_uv { (opp0, opp1) } else { (opp1, opp0) };

        let pu = pos[u as usize];
        let pv = pos[v as usize];
        let pl = pos[left_opp as usize];
        let pr = pos[right_opp as usize];

        let n_old0 = (pv - pu).cross(pl - pu);
        let n_old1 = (pu - pv).cross(pr - pv);
        let l0 = n_old0.length();
        let l1 = n_old1.length();
        if l0 < 1e-14 || l1 < 1e-14 {
            continue;
        }
        // Only flip across smooth / nearly coplanar pairs (never break sharp CAD creases!)
        let cos_dih = n_old0.dot(n_old1) / (l0 * l1);
        if cos_dih < 0.96 {
            continue;
        }

        // Candidate flipped triangles: (u, right_opp, left_opp) and (v, left_opp, right_opp)
        let n_new0 = (pr - pu).cross(pl - pu);
        let n_new1 = (pl - pv).cross(pr - pv);
        let ln0 = n_new0.length();
        let ln1 = n_new1.length();
        if ln0 < 1e-14 || ln1 < 1e-14 {
            continue;
        }
        let n_ref = (n_old0 / l0 + n_old1 / l1).normalize();
        if (n_new0 / ln0).dot(n_ref) < 0.95 || (n_new1 / ln1).dot(n_ref) < 0.95 {
            continue;
        }

        let old_min = tri_min_angle_rad(pu, pv, pl).min(tri_min_angle_rad(pv, pu, pr));
        let new_min = tri_min_angle_rad(pu, pr, pl).min(tri_min_angle_rad(pv, pl, pr));
        if new_min > old_min + 1e-3 {
            tris[t0] = [u, right_opp, left_opp];
            tris[t1] = [v, left_opp, right_opp];
            flipped_tri[t0] = true;
            flipped_tri[t1] = true;
            existing_edges.insert(new_key);
            flips += 1;
        }
    }
    flips
}

struct FeatureClassification {
    rank: Vec<u8>,
    crease_neighbors: Vec<Vec<usize>>,
    sharp_edges: HashSet<(u32, u32)>,
}

/// Classifies each vertex by CAD feature rank:
/// - `0`: smooth interior vertex
/// - `1`: vertex on a straight sharp crease line (2 collinear crease edges)
/// - `2`: pinned corner or open boundary vertex
fn classify_feature_vertices(pos: &[DVec3], tris: &[[u32; 3]]) -> FeatureClassification {
    let mut edge_tris: HashMap<(u32, u32), Vec<usize>> = HashMap::new();
    let mut tri_normals: Vec<DVec3> = Vec::with_capacity(tris.len());
    for (ti, &[a, b, c]) in tris.iter().enumerate() {
        let n = (pos[b as usize] - pos[a as usize]).cross(pos[c as usize] - pos[a as usize]);
        let l = n.length();
        tri_normals.push(if l > 1e-14 { n / l } else { DVec3::ZERO });
        for (u, v) in [(a, b), (b, c), (c, a)] {
            let k = if u < v { (u, v) } else { (v, u) };
            edge_tris.entry(k).or_default().push(ti);
        }
    }

    let mut rank = vec![0u8; pos.len()];
    let mut crease_neighbors: Vec<Vec<usize>> = vec![Vec::new(); pos.len()];
    let mut sharp_edges: HashSet<(u32, u32)> = HashSet::new();

    for (&(u, v), inc) in &edge_tris {
        if inc.len() != 2 {
            rank[u as usize] = 2;
            rank[v as usize] = 2;
            sharp_edges.insert((u, v));
        } else if tri_normals[inc[0]].dot(tri_normals[inc[1]]) < 0.85 {
            sharp_edges.insert((u, v));
            crease_neighbors[u as usize].push(v as usize);
            crease_neighbors[v as usize].push(u as usize);
        }
    }

    for i in 0..pos.len() {
        if rank[i] == 2 {
            continue;
        }
        let cn = &crease_neighbors[i];
        if cn.len() == 1 || cn.len() > 2 {
            rank[i] = 2;
        } else if cn.len() == 2 {
            let d0 = (pos[cn[0]] - pos[i]).normalize();
            let d1 = (pos[cn[1]] - pos[i]).normalize();
            rank[i] = if d0.dot(d1) < -0.995 { 1 } else { 2 };
        }
    }

    FeatureClassification {
        rank,
        crease_neighbors,
        sharp_edges,
    }
}

/// Botsch–Kobbelt short-edge collapse pass (`len < 0.8 * target_edge_len`) with exact
/// manifold link-condition checking, sharp-feature preservation, and anti-foldover guards.
fn collapse_short_edges_pass(
    pos: &mut Vec<DVec3>,
    tris: &mut Vec<[u32; 3]>,
    min_edge_len: f64,
    max_edge_len: f64,
) -> usize {
    let FeatureClassification {
        rank, sharp_edges, ..
    } = classify_feature_vertices(pos, tris);
    let mut tri_alive = vec![true; tris.len()];
    let mut vert_alive = vec![true; pos.len()];
    let mut vert_tris: Vec<Vec<usize>> = vec![Vec::new(); pos.len()];
    let mut edges: Vec<(f64, usize, usize)> = Vec::new();
    let mut seen_edges: HashSet<(usize, usize)> = HashSet::new();

    for (ti, &[a, b, c]) in tris.iter().enumerate() {
        let (au, bu, cu) = (a as usize, b as usize, c as usize);
        vert_tris[au].push(ti);
        vert_tris[bu].push(ti);
        vert_tris[cu].push(ti);
        for (u, v) in [(au, bu), (bu, cu), (cu, au)] {
            let k = if u < v { (u, v) } else { (v, u) };
            if seen_edges.insert(k) {
                let len = (pos[u] - pos[v]).length();
                if len < min_edge_len {
                    edges.push((len, k.0, k.1));
                }
            }
        }
    }
    edges.sort_by(|a, b| a.0.total_cmp(&b.0));

    let mut collapses = 0usize;
    for (_, u0, v0) in edges {
        if !vert_alive[u0] || !vert_alive[v0] {
            continue;
        }
        let len = (pos[u0] - pos[v0]).length();
        if len >= min_edge_len {
            continue;
        }

        // Determine collapse direction & target position respecting CAD feature hierarchy
        let ru = rank[u0];
        let rv = rank[v0];
        let edge_key = if u0 < v0 {
            (u0 as u32, v0 as u32)
        } else {
            (v0 as u32, u0 as u32)
        };
        let is_sharp = sharp_edges.contains(&edge_key);

        let (keep, drop, target_pt) = if ru == 2 && rv == 2 {
            continue;
        } else if ru == 2 && rv == 0 {
            (u0, v0, pos[u0])
        } else if rv == 2 && ru == 0 {
            (v0, u0, pos[v0])
        } else if ru == 1 && rv == 0 {
            (u0, v0, pos[u0])
        } else if rv == 1 && ru == 0 {
            (v0, u0, pos[v0])
        } else if ru == 1 && rv == 1 && is_sharp {
            (u0, v0, (pos[u0] + pos[v0]) * 0.5)
        } else if ru == 2 && rv == 1 && is_sharp {
            (u0, v0, pos[u0])
        } else if rv == 2 && ru == 1 && is_sharp {
            (v0, u0, pos[v0])
        } else if ru == 0 && rv == 0 {
            (u0, v0, (pos[u0] + pos[v0]) * 0.5)
        } else {
            continue;
        };

        // Exact manifold link condition: for an interior manifold edge, u and v share exactly 2 triangles
        // and exactly 2 common neighbor vertices!
        let mut neigh_k: HashSet<usize> = HashSet::new();
        let mut shared_tris = 0usize;
        for &ti in &vert_tris[keep] {
            if !tri_alive[ti] {
                continue;
            }
            let t = tris[ti];
            if t.contains(&(drop as u32)) {
                shared_tris += 1;
            }
            for &w in &t {
                let wu = w as usize;
                if wu != keep && wu != drop {
                    neigh_k.insert(wu);
                }
            }
        }
        if shared_tris != 2 {
            continue;
        }
        let mut common_neigh: HashSet<usize> = HashSet::new();
        for &ti in &vert_tris[drop] {
            if !tri_alive[ti] {
                continue;
            }
            for &w in &tris[ti] {
                let wu = w as usize;
                if wu != keep && wu != drop && neigh_k.contains(&wu) {
                    common_neigh.insert(wu);
                }
            }
        }
        if common_neigh.len() != 2 {
            continue;
        }

        // Check no foldover, no normal inversion, and no excessively long new edges
        let mut ok = true;
        for &vid in &[keep, drop] {
            let other = if vid == keep { drop } else { keep };
            for &ti in &vert_tris[vid] {
                if !tri_alive[ti] {
                    continue;
                }
                let t = tris[ti];
                if t.contains(&(other as u32)) {
                    continue;
                }
                let p_old = [pos[t[0] as usize], pos[t[1] as usize], pos[t[2] as usize]];
                let n_old = (p_old[1] - p_old[0]).cross(p_old[2] - p_old[0]);
                let mut p_new = p_old;
                for slot in 0..3 {
                    if t[slot] as usize == vid {
                        p_new[slot] = target_pt;
                    } else if (p_old[slot] - target_pt).length() > max_edge_len * 1.25 {
                        ok = false;
                        break;
                    }
                }
                if !ok {
                    break;
                }
                let n_new = (p_new[1] - p_new[0]).cross(p_new[2] - p_new[0]);
                let l_old = n_old.length();
                let l_new = n_new.length();
                if l_old > 1e-14 && (l_new < 1e-12 || n_old.dot(n_new) / (l_old * l_new) < 0.92) {
                    ok = false;
                    break;
                }
            }
            if !ok {
                break;
            }
        }
        if !ok {
            continue;
        }

        // Commit collapse: drop -> keep
        pos[keep] = target_pt;
        vert_alive[drop] = false;
        let dropped_tris = std::mem::take(&mut vert_tris[drop]);
        for ti in dropped_tris {
            if !tri_alive[ti] {
                continue;
            }
            let t = &mut tris[ti];
            if t.contains(&(keep as u32)) {
                tri_alive[ti] = false;
            } else {
                for slot in t.iter_mut() {
                    if *slot as usize == drop {
                        *slot = keep as u32;
                    }
                }
                vert_tris[keep].push(ti);
            }
        }
        vert_tris[keep].retain(|&ti| tri_alive[ti]);
        collapses += 1;
    }

    if collapses > 0 {
        let mut remap: HashMap<u32, u32> = HashMap::new();
        let mut new_pos = Vec::new();
        let mut new_tris = Vec::with_capacity(tris.len());
        for (ti, &t) in tris.iter().enumerate() {
            if !tri_alive[ti] || t[0] == t[1] || t[1] == t[2] || t[2] == t[0] {
                continue;
            }
            let mut nt = [0u32; 3];
            for k in 0..3 {
                nt[k] = *remap.entry(t[k]).or_insert_with(|| {
                    let id = new_pos.len() as u32;
                    new_pos.push(pos[t[k] as usize]);
                    id
                });
            }
            new_tris.push(nt);
        }
        *pos = new_pos;
        *tris = new_tris;
    }
    collapses
}

/// **Conforming Isotropic Remeshing** (Botsch & Kobbelt 2004 4-stage pipeline):
/// iteratively runs:
/// 1. Conforming Red-Green edge splitting (`len > 4/3 * target_edge_len`, zero T-junctions)
/// 2. Link-verified short-edge collapsing (`len < 4/5 * target_edge_len`, feature-preserving)
/// 3. Crease-preserving Delaunay edge flipping to maximize minimum interior angles
/// 4. Feature-aware tangential Laplacian relaxation
pub fn remesh_isotropic(
    positions: &[DVec3],
    triangles: &[[u32; 3]],
    target_edge_len: f64,
    smoothing_iters: usize,
) -> (Vec<DVec3>, Vec<[u32; 3]>) {
    let mut pos = positions.to_vec();
    let mut tris = triangles.to_vec();
    let split_thresh = (target_edge_len * (4.0 / 3.0)).max(1e-5);
    let collapse_thresh = (target_edge_len * 0.8).max(1e-6);

    // Up to 4 Botsch-Kobbelt Split -> Collapse -> Flip passes
    for _ in 0..4 {
        let mut edge_mid: HashMap<(u32, u32), u32> = HashMap::new();
        for &[a, b, c] in &tris {
            for (u, v) in [(a, b), (b, c), (c, a)] {
                let k = if u < v { (u, v) } else { (v, u) };
                if !edge_mid.contains_key(&k)
                    && (pos[u as usize] - pos[v as usize]).length() > split_thresh
                {
                    let id = pos.len() as u32;
                    pos.push((pos[u as usize] + pos[v as usize]) * 0.5);
                    edge_mid.insert(k, id);
                }
            }
        }

        if !edge_mid.is_empty() {
            let get_mid = |u: u32, v: u32| -> Option<u32> {
                let k = if u < v { (u, v) } else { (v, u) };
                edge_mid.get(&k).copied()
            };

            let mut next_tris = Vec::with_capacity(tris.len() * 2);
            for &[a, b, c] in &tris {
                let mab = get_mid(a, b);
                let mbc = get_mid(b, c);
                let mca = get_mid(c, a);
                match (mab, mbc, mca) {
                    (None, None, None) => next_tris.push([a, b, c]),
                    (Some(m), None, None) => {
                        next_tris.push([a, m, c]);
                        next_tris.push([m, b, c]);
                    }
                    (None, Some(m), None) => {
                        next_tris.push([a, b, m]);
                        next_tris.push([a, m, c]);
                    }
                    (None, None, Some(m)) => {
                        next_tris.push([a, b, m]);
                        next_tris.push([m, b, c]);
                    }
                    (Some(m0), Some(m1), None) => {
                        next_tris.push([m0, b, m1]);
                        split_quad_best_diag(&pos, a, m0, m1, c, &mut next_tris);
                    }
                    (None, Some(m1), Some(m2)) => {
                        next_tris.push([m1, c, m2]);
                        split_quad_best_diag(&pos, a, b, m1, m2, &mut next_tris);
                    }
                    (Some(m0), None, Some(m2)) => {
                        next_tris.push([a, m0, m2]);
                        split_quad_best_diag(&pos, m0, b, c, m2, &mut next_tris);
                    }
                    (Some(m0), Some(m1), Some(m2)) => {
                        next_tris.push([a, m0, m2]);
                        next_tris.push([m0, b, m1]);
                        next_tris.push([m2, m1, c]);
                        next_tris.push([m0, m1, m2]);
                    }
                }
            }
            tris = next_tris;
        }

        let collapsed =
            collapse_short_edges_pass(&mut pos, &mut tris, collapse_thresh, split_thresh);
        let mut flipped = 0usize;
        for _ in 0..6 {
            let f = delaunay_edge_flip_pass(&pos, &mut tris);
            flipped += f;
            if f == 0 {
                break;
            }
        }
        if edge_mid.is_empty() && collapsed == 0 && flipped == 0 {
            break;
        }
    }

    // Feature-crease & boundary-preserving tangential Laplacian vertex relaxation
    if smoothing_iters > 0 && !pos.is_empty() {
        let FeatureClassification {
            rank,
            crease_neighbors,
            ..
        } = classify_feature_vertices(&pos, &tris);
        let mut adj: Vec<Vec<usize>> = vec![Vec::new(); pos.len()];
        for &[a, b, c] in &tris {
            for (u, v) in [(a, b), (b, c), (c, a)] {
                adj[u as usize].push(v as usize);
                adj[v as usize].push(u as usize);
            }
        }

        for _ in 0..smoothing_iters {
            let mut normals = vec![DVec3::ZERO; pos.len()];
            for &[a, b, c] in &tris {
                let n =
                    (pos[b as usize] - pos[a as usize]).cross(pos[c as usize] - pos[a as usize]);
                normals[a as usize] += n;
                normals[b as usize] += n;
                normals[c as usize] += n;
            }
            let prev = pos.clone();
            for i in 0..pos.len() {
                if rank[i] == 2 || adj[i].is_empty() {
                    continue;
                }
                if rank[i] == 1 && crease_neighbors[i].len() == 2 {
                    let a = prev[crease_neighbors[i][0]];
                    let b = prev[crease_neighbors[i][1]];
                    let mid = (a + b) * 0.5;
                    pos[i] = prev[i] + (mid - prev[i]) * 0.35;
                    continue;
                }
                let n_len = normals[i].length();
                if n_len < 1e-14 {
                    continue;
                }
                let nu = normals[i] / n_len;
                let avg = adj[i].iter().fold(DVec3::ZERO, |acc, &j| acc + prev[j])
                    / (adj[i].len() as f64);
                let delta = avg - prev[i];
                let tangential = delta - nu * delta.dot(nu);
                pos[i] = prev[i] + tangential * 0.35;
            }
        }

        // Final post-relaxation collapse + Delaunay flip polish
        collapse_short_edges_pass(&mut pos, &mut tris, collapse_thresh, split_thresh);
        for _ in 0..6 {
            if delaunay_edge_flip_pass(&pos, &mut tris) == 0 {
                break;
            }
        }
    }

    (pos, tris)
}
