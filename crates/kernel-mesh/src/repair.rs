use std::collections::{HashMap, HashSet, VecDeque};

use kernel_math::DVec3;

/// Topological & geometric health diagnostics for an indexed triangle mesh.
#[derive(Debug, Clone, Copy)]
pub struct MeshDiagnostics {
    pub vertex_count: usize,
    pub triangle_count: usize,
    pub degenerate_triangles: usize,
    pub open_boundary_edges: usize,
    pub non_manifold_edges: usize,
    pub signed_volume: f64,
    pub is_watertight_manifold: bool,
}

/// Inspects an indexed triangle mesh for degeneracies, open boundary half-edges, non-manifold edges,
/// and signed enclosed volume.
pub fn inspect_mesh(positions: &[DVec3], triangles: &[[u32; 3]]) -> MeshDiagnostics {
    let mut degen = 0usize;
    let mut directed: HashMap<(u32, u32), usize> = HashMap::new();
    let mut vol6 = 0.0_f64;

    for &[a, b, c] in triangles {
        if a == b || b == c || c == a {
            degen += 1;
            continue;
        }
        let pa = positions[a as usize];
        let pb = positions[b as usize];
        let pc = positions[c as usize];
        if (pb - pa).cross(pc - pa).length_squared() < 1e-22 {
            degen += 1;
            continue;
        }
        vol6 += pa.dot(pb.cross(pc));
        *directed.entry((a, b)).or_default() += 1;
        *directed.entry((b, c)).or_default() += 1;
        *directed.entry((c, a)).or_default() += 1;
    }

    let mut open = 0usize;
    let mut non_manifold = 0usize;
    for (&(u, v), &cnt) in &directed {
        if cnt > 1 {
            non_manifold += 1;
        }
        if !directed.contains_key(&(v, u)) {
            open += 1;
        }
    }

    let signed_volume = vol6 / 6.0;
    let is_watertight_manifold =
        !triangles.is_empty() && degen == 0 && open == 0 && non_manifold == 0 && signed_volume > 0.0;

    MeshDiagnostics {
        vertex_count: positions.len(),
        triangle_count: triangles.len(),
        degenerate_triangles: degen,
        open_boundary_edges: open,
        non_manifold_edges: non_manifold,
        signed_volume,
        is_watertight_manifold,
    }
}

/// Repairs a broken / non-watertight triangle mesh via:
/// 1. Spatial hash-grid vertex welding within `weld_tol`
/// 2. Degenerate & duplicate triangle purging
/// 3. BFS consistent orientation harmonization (fixing flipped triangle windings + outward volume check)
/// 4. Open boundary loop chaining & ear-clipping hole-filling to restore watertight closed manifoldness!
pub fn repair_mesh(
    positions: &[DVec3],
    triangles: &[[u32; 3]],
    weld_tol: f64,
) -> (Vec<DVec3>, Vec<[u32; 3]>, MeshDiagnostics) {
    // 1. Spatial vertex welding
    let tol = weld_tol.max(1e-9);
    let inv = 1.0 / tol;
    let mut grid: HashMap<(i64, i64, i64), Vec<u32>> = HashMap::new();
    let mut remap = vec![0u32; positions.len()];
    let mut out_pos: Vec<DVec3> = Vec::with_capacity(positions.len());

    for (i, &p) in positions.iter().enumerate() {
        let bx = (p.x * inv).floor() as i64;
        let by = (p.y * inv).floor() as i64;
        let bz = (p.z * inv).floor() as i64;
        let mut found = None;
        'search: for dx in -1..=1 {
            for dy in -1..=1 {
                for dz in -1..=1 {
                    if let Some(bucket) = grid.get(&(bx + dx, by + dy, bz + dz)) {
                        for &vid in bucket {
                            if (out_pos[vid as usize] - p).length() <= tol {
                                found = Some(vid);
                                break 'search;
                            }
                        }
                    }
                }
            }
        }
        if let Some(vid) = found {
            remap[i] = vid;
        } else {
            let vid = out_pos.len() as u32;
            out_pos.push(p);
            grid.entry((bx, by, bz)).or_default().push(vid);
            remap[i] = vid;
        }
    }

    // 2. Purge degenerate and duplicate triangles
    let mut tris: Vec<[u32; 3]> = Vec::with_capacity(triangles.len());
    let mut seen_tris: HashSet<[u32; 3]> = HashSet::new();
    for &[a, b, c] in triangles {
        let ra = remap[a as usize];
        let rb = remap[b as usize];
        let rc = remap[c as usize];
        if ra == rb || rb == rc || rc == ra {
            continue;
        }
        let area2 = (out_pos[rb as usize] - out_pos[ra as usize])
            .cross(out_pos[rc as usize] - out_pos[ra as usize])
            .length_squared();
        if area2 < 1e-22 {
            continue;
        }
        let mut key = [ra, rb, rc];
        key.sort_unstable();
        if seen_tris.insert(key) {
            tris.push([ra, rb, rc]);
        }
    }

    // 3. BFS orientation harmonization across undirected edge adjacency
    let ek = |u: u32, v: u32| if u < v { (u, v) } else { (v, u) };
    let mut edge_to_tris: HashMap<(u32, u32), Vec<usize>> = HashMap::new();
    for (ti, &[a, b, c]) in tris.iter().enumerate() {
        edge_to_tris.entry(ek(a, b)).or_default().push(ti);
        edge_to_tris.entry(ek(b, c)).or_default().push(ti);
        edge_to_tris.entry(ek(c, a)).or_default().push(ti);
    }

    let mut visited = vec![false; tris.len()];
    for start in 0..tris.len() {
        if visited[start] {
            continue;
        }
        let mut comp = Vec::new();
        let mut queue = VecDeque::new();
        visited[start] = true;
        queue.push_back(start);

        while let Some(ti) = queue.pop_front() {
            comp.push(ti);
            let [a, b, c] = tris[ti];
            let edges = [(a, b), (b, c), (c, a)];
            for (u, v) in edges {
                if let Some(adj) = edge_to_tris.get(&ek(u, v))
                    && adj.len() == 2
                {
                    let nb = if adj[0] == ti { adj[1] } else { adj[0] };
                    if visited[nb] {
                        continue;
                    }
                    // Neighbor MUST traverse shared edge in OPPOSITE direction (v -> u); if it has (u -> v), flip it!
                    let [na, nb_v, nc] = tris[nb];
                    let same_dir = (na == u && nb_v == v)
                        || (nb_v == u && nc == v)
                        || (nc == u && na == v);
                    if same_dir {
                        tris[nb].swap(1, 2);
                    }
                    visited[nb] = true;
                    queue.push_back(nb);
                }
            }
        }

        // Ensure positive outward signed volume on this connected shell
        let comp_vol: f64 = comp
            .iter()
            .map(|&ti| {
                let [a, b, c] = tris[ti];
                out_pos[a as usize]
                    .dot(out_pos[b as usize].cross(out_pos[c as usize]))
                    / 6.0
            })
            .sum();
        if comp_vol < 0.0 {
            for &ti in &comp {
                tris[ti].swap(1, 2);
            }
        }
    }

    // 4. Open boundary loop extraction & ear-clipping hole filling!
    let mut directed: HashSet<(u32, u32)> = HashSet::new();
    for &[a, b, c] in &tris {
        directed.insert((a, b));
        directed.insert((b, c));
        directed.insert((c, a));
    }
    // For every open half-edge (u -> v) missing its twin (v -> u), the hole cap MUST contain (v -> u)!
    let mut next_map: HashMap<u32, Vec<u32>> = HashMap::new();
    for &(u, v) in &directed {
        if !directed.contains(&(v, u)) {
            next_map.entry(v).or_default().push(u);
        }
    }

    let mut used_edges: HashSet<(u32, u32)> = HashSet::new();
    let starts: Vec<(u32, u32)> = next_map
        .iter()
        .flat_map(|(&from, tos)| tos.iter().map(move |&to| (from, to)))
        .collect();

    for (s_from, s_to) in starts {
        if used_edges.contains(&(s_from, s_to)) {
            continue;
        }
        let mut loop_vids = vec![s_from];
        let mut cur_from = s_from;
        let mut cur_to = s_to;
        let mut closed = false;

        for _ in 0..1024 {
            used_edges.insert((cur_from, cur_to));
            if cur_to == s_from {
                closed = true;
                break;
            }
            loop_vids.push(cur_to);
            if let Some(cands) = next_map.get(&cur_to) {
                if let Some(&nxt) = cands.iter().find(|&&t| !used_edges.contains(&(cur_to, t))) {
                    cur_from = cur_to;
                    cur_to = nxt;
                } else {
                    break;
                }
            } else {
                break;
            }
        }

        if closed && loop_vids.len() >= 3 {
            // Project loop onto its Newell best-fit plane & ear-clip cleanly!
            let pts: Vec<DVec3> = loop_vids.iter().map(|&v| out_pos[v as usize]).collect();
            let mut n = DVec3::ZERO;
            for i in 0..pts.len() {
                let a = pts[i];
                let b = pts[(i + 1) % pts.len()];
                n.x += (a.y - b.y) * (a.z + b.z);
                n.y += (a.z - b.z) * (a.x + b.x);
                n.z += (a.x - b.x) * (a.y + b.y);
            }
            let n = if n.length_squared() > 1e-18 {
                n.normalize()
            } else {
                DVec3::Z
            };
            let ref_v = if n.x.abs() < 0.9 { DVec3::X } else { DVec3::Y };
            let u_ax = ref_v.cross(n).normalize();
            let v_ax = n.cross(u_ax);
            let pts2: Vec<(f64, f64)> = pts
                .iter()
                .map(|&p| ((p - pts[0]).dot(u_ax), (p - pts[0]).dot(v_ax)))
                .collect();
            for [ia, ib, ic] in ear_clip_hole(&pts2) {
                tris.push([loop_vids[ia], loop_vids[ib], loop_vids[ic]]);
            }
        }
    }

    let diag = inspect_mesh(&out_pos, &tris);
    (out_pos, tris, diag)
}

fn ear_clip_hole(pts: &[(f64, f64)]) -> Vec<[usize; 3]> {
    let mut rem: Vec<usize> = (0..pts.len()).collect();
    let mut tris = Vec::with_capacity(pts.len().saturating_sub(2));
    let cross2 = |a: (f64, f64), b: (f64, f64), c: (f64, f64)| -> f64 {
        (b.0 - a.0) * (c.1 - a.1) - (b.1 - a.1) * (c.0 - a.0)
    };
    let in_tri = |p: (f64, f64), a: (f64, f64), b: (f64, f64), c: (f64, f64)| -> bool {
        cross2(a, b, p) >= -1e-10 && cross2(b, c, p) >= -1e-10 && cross2(c, a, p) >= -1e-10
    };

    let mut guard = rem.len() * rem.len() + 8;
    while rem.len() > 3 && guard > 0 {
        guard -= 1;
        let m = rem.len();
        let mut clipped = false;
        for i in 0..m {
            let p = rem[(i + m - 1) % m];
            let c = rem[i];
            let n = rem[(i + 1) % m];
            if cross2(pts[p], pts[c], pts[n]) <= 1e-10 {
                continue;
            }
            let any_in = rem
                .iter()
                .any(|&idx| idx != p && idx != c && idx != n && in_tri(pts[idx], pts[p], pts[c], pts[n]));
            if !any_in {
                tris.push([p, c, n]);
                rem.remove(i);
                clipped = true;
                break;
            }
        }
        if !clipped {
            break;
        }
    }
    if rem.len() >= 3 {
        for k in 1..(rem.len() - 1) {
            tris.push([rem[0], rem[k], rem[k + 1]]);
        }
    }
    tris
}
