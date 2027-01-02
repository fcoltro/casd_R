//! Conforming Delaunay triangulation of a region with holes in the plane.

use std::collections::{HashMap, HashSet, VecDeque};
use std::hash::{BuildHasherDefault, Hasher};

use kernel_math::{DVec2, incircle_2d, orient_2d};

/// Result of a 2D Constrained Delaunay Triangulation (CDT) in parametric `(u, v)` space.
#[derive(Debug, Clone)]
pub struct CdtMesh2D {
    pub vertices: Vec<DVec2>,
    /// Counter-clockwise triangles indexing into `vertices`.
    pub triangles: Vec<[usize; 3]>,
}

/// Exact test for whether open segments `(a, b)` and `(c, d)` strictly cross in their interiors.
#[inline]
fn segments_strictly_cross(a: DVec2, b: DVec2, c: DVec2, d: DVec2) -> bool {
    let o1 = orient_2d(a, b, c);
    let o2 = orient_2d(a, b, d);
    let o3 = orient_2d(c, d, a);
    let o4 = orient_2d(c, d, b);
    ((o1 > 0.0 && o2 < 0.0) || (o1 < 0.0 && o2 > 0.0))
        && ((o3 > 0.0 && o4 < 0.0) || (o3 < 0.0 && o4 > 0.0))
}

/// Exact test for whether point `p` lies strictly in the open interior of segment `(a, b)`.
#[inline]
fn point_strictly_on_segment(p: DVec2, a: DVec2, b: DVec2) -> bool {
    if orient_2d(a, b, p) != 0.0 {
        return false;
    }
    let min_x = a.x.min(b.x);
    let max_x = a.x.max(b.x);
    let min_y = a.y.min(b.y);
    let max_y = a.y.max(b.y);
    p.x >= min_x
        && p.x <= max_x
        && p.y >= min_y
        && p.y <= max_y
        && (p - a).length_squared() > 0.0
        && (p - b).length_squared() > 0.0
}

/// A quick hash for pairs of indices, which nobody chooses to be slow.
#[derive(Default)]
struct IndexHasher(u64);

type Quick = BuildHasherDefault<IndexHasher>;

impl Hasher for IndexHasher {
    fn finish(&self) -> u64 {
        self.0 ^ (self.0 >> 32)
    }

    fn write(&mut self, bytes: &[u8]) {
        for b in bytes {
            self.write_usize(usize::from(*b));
        }
    }

    fn write_usize(&mut self, i: usize) {
        self.0 = (self.0.rotate_left(26) ^ i as u64).wrapping_mul(0x9E37_79B9_7F4A_7C15);
    }
}

#[inline]
fn edge_key(u: usize, v: usize) -> (usize, usize) {
    if u < v { (u, v) } else { (v, u) }
}

/// Squared distance from point `p` to closed segment `[a, b]`.
#[inline]
fn point_segment_dist_sq(p: DVec2, a: DVec2, b: DVec2) -> f64 {
    let ab = b - a;
    let len_sq = ab.length_squared();
    if len_sq < 1e-28 {
        return (p - a).length_squared();
    }
    let t = ((p - a).dot(ab) / len_sq).clamp(0.0, 1.0);
    let proj = a + t * ab;
    (p - proj).length_squared()
}

/// Ray-casting 2D point-in-polygon test.
pub fn point_in_polygon_2d(p: DVec2, poly: &[DVec2]) -> bool {
    let n = poly.len();
    if n < 3 {
        return false;
    }
    let mut inside = false;
    let mut j = n - 1;
    for i in 0..n {
        let pi = poly[i];
        let pj = poly[j];
        let intersect = ((pi.y > p.y) != (pj.y > p.y))
            && (p.x < (pj.x - pi.x) * (p.y - pi.y) / (pj.y - pi.y + 1e-30) + pi.x);
        if intersect {
            inside = !inside;
        }
        j = i;
    }
    inside
}

/// Incremental 2D Delaunay / Constrained Delaunay Triangulator (Lawson 1977 + Sloan 1993)
/// backed by exact Shewchuk `orient_2d` and `incircle_2d` predicates.
struct Triangulation {
    pts: Vec<DVec2>,
    /// Active CCW triangles (entries set to `None` when removed).
    tris: Vec<Option<[usize; 3]>>,
    /// Directed half-edge `(u, v) -> tri_idx` containing `(u -> v)` in CCW order.
    he_to_tri: HashMap<(usize, usize), usize, Quick>,
    /// Undirected constrained edges that must never be flipped.
    constrained: HashSet<(usize, usize), Quick>,
}

impl Triangulation {
    fn new(super_pts: [DVec2; 3]) -> Self {
        let mut t = Self {
            pts: vec![super_pts[0], super_pts[1], super_pts[2]],
            tris: Vec::new(),
            he_to_tri: HashMap::default(),
            constrained: HashSet::default(),
        };
        t.add_tri([0, 1, 2]);
        t
    }

    fn add_tri(&mut self, tri: [usize; 3]) -> usize {
        let id = self.tris.len();
        self.tris.push(Some(tri));
        self.he_to_tri.insert((tri[0], tri[1]), id);
        self.he_to_tri.insert((tri[1], tri[2]), id);
        self.he_to_tri.insert((tri[2], tri[0]), id);
        id
    }

    fn remove_tri(&mut self, id: usize) -> Option<[usize; 3]> {
        let tri = self.tris[id].take()?;
        if self.he_to_tri.get(&(tri[0], tri[1])) == Some(&id) {
            self.he_to_tri.remove(&(tri[0], tri[1]));
        }
        if self.he_to_tri.get(&(tri[1], tri[2])) == Some(&id) {
            self.he_to_tri.remove(&(tri[1], tri[2]));
        }
        if self.he_to_tri.get(&(tri[2], tri[0])) == Some(&id) {
            self.he_to_tri.remove(&(tri[2], tri[0]));
        }
        Some(tri)
    }

    /// Finds the third vertex `w` of the triangle containing directed edge `(u -> v)`.
    #[inline]
    fn opposite_vertex(&self, u: usize, v: usize) -> Option<(usize, usize)> {
        let &tid = self.he_to_tri.get(&(u, v))?;
        let tri = self.tris[tid]?;
        let w = if tri[0] == u && tri[1] == v {
            tri[2]
        } else if tri[1] == u && tri[2] == v {
            tri[0]
        } else {
            tri[1]
        };
        Some((tid, w))
    }

    /// Walks/locates the triangle containing point `p` (strictly inside or on an edge).
    fn locate_triangle(&self, p: DVec2) -> Option<(usize, Option<(usize, usize)>)> {
        // Start from the most recently created active triangle and walk greedily toward p
        let mut cur = self
            .tris
            .iter()
            .enumerate()
            .rev()
            .find_map(|(i, t)| t.map(|_| i))?;

        for _ in 0..self.tris.len().max(64) {
            let tri = self.tris[cur]?;
            let [a, b, c] = tri;
            let o0 = orient_2d(self.pts[a], self.pts[b], p);
            let o1 = orient_2d(self.pts[b], self.pts[c], p);
            let o2 = orient_2d(self.pts[c], self.pts[a], p);

            if o0 >= 0.0 && o1 >= 0.0 && o2 >= 0.0 {
                if o0 == 0.0 {
                    return Some((cur, Some((a, b))));
                }
                if o1 == 0.0 {
                    return Some((cur, Some((b, c))));
                }
                if o2 == 0.0 {
                    return Some((cur, Some((c, a))));
                }
                return Some((cur, None));
            }

            // Cross the edge with the most negative orientation
            let next_edge = if o0 < o1 && o0 < o2 {
                (b, a)
            } else if o1 < o2 {
                (c, b)
            } else {
                (a, c)
            };

            if let Some(&neighbor) = self.he_to_tri.get(&next_edge) {
                cur = neighbor;
            } else {
                break;
            }
        }

        // Exact linear fallback (guaranteed to find containing triangle)
        for (tid, slot) in self.tris.iter().enumerate() {
            if let Some([a, b, c]) = *slot {
                let o0 = orient_2d(self.pts[a], self.pts[b], p);
                let o1 = orient_2d(self.pts[b], self.pts[c], p);
                let o2 = orient_2d(self.pts[c], self.pts[a], p);
                if o0 >= 0.0 && o1 >= 0.0 && o2 >= 0.0 {
                    let on_edge = if o0 == 0.0 {
                        Some((a, b))
                    } else if o1 == 0.0 {
                        Some((b, c))
                    } else if o2 == 0.0 {
                        Some((c, a))
                    } else {
                        None
                    };
                    return Some((tid, on_edge));
                }
            }
        }
        None
    }

    /// Flips shared edge `(u, v)` to `(w, z)` assuming quad `(u, z, v, w)` is strictly convex.
    fn flip_edge(&mut self, u: usize, v: usize) -> Option<(usize, usize)> {
        let (t1, w) = self.opposite_vertex(u, v)?;
        let (t2, z) = self.opposite_vertex(v, u)?;
        // Check strict convexity of CCW quad (u, z, v, w)
        if orient_2d(self.pts[w], self.pts[u], self.pts[z]) <= 0.0
            || orient_2d(self.pts[z], self.pts[v], self.pts[w]) <= 0.0
        {
            return None;
        }
        self.remove_tri(t1);
        self.remove_tri(t2);
        // New CCW triangles: [u, z, w] and [v, w, z]
        self.add_tri([u, z, w]);
        self.add_tri([v, w, z]);
        Some((w, z))
    }

    /// Restores the Constrained Delaunay property via Lawson edge flips for edges on `stack`.
    fn legalize_edges(&mut self, mut stack: Vec<(usize, usize)>) {
        let mut iter_guard = 0usize;
        let max_flips = self.pts.len() * 16 + 256;
        while let Some((u, v)) = stack.pop() {
            if iter_guard >= max_flips {
                break;
            }
            if self.constrained.contains(&edge_key(u, v)) {
                continue;
            }
            let Some((_, w)) = self.opposite_vertex(u, v) else {
                continue;
            };
            let Some((_, z)) = self.opposite_vertex(v, u) else {
                continue;
            };
            // Exact Shewchuk incircle test: flip iff z lies strictly inside circumcircle of CCW (u, v, w)
            if incircle_2d(self.pts[u], self.pts[v], self.pts[w], self.pts[z]) > 0.0
                && self.flip_edge(u, v).is_some()
            {
                iter_guard += 1;
                stack.push((u, z));
                stack.push((z, v));
                stack.push((v, w));
                stack.push((w, u));
            }
        }
    }

    /// Inserts a new point `p` into the Delaunay triangulation, returning its vertex index.
    /// Inserts the corners of a loop and gives their indices. One after another along the loop each
    /// would turn many edges again, so they are taken from all around it.
    fn insert_loop(&mut self, corners: &[DVec2]) -> Vec<usize> {
        let n = corners.len();
        let mut ids = vec![0; n];
        let mut step = n.next_power_of_two();
        if n > 0 {
            ids[0] = self.insert_point(corners[0]);
        }
        while step > 1 {
            for i in (step / 2..n).step_by(step) {
                ids[i] = self.insert_point(corners[i]);
            }
            step /= 2;
        }
        ids
    }

    fn insert_point(&mut self, p: DVec2) -> usize {
        // Deduplicate against existing vertices
        for (i, &q) in self.pts.iter().enumerate() {
            if (p - q).length_squared() < 1e-20 {
                return i;
            }
        }

        let Some((tid, on_edge)) = self.locate_triangle(p) else {
            return 0;
        };

        let pid = self.pts.len();
        self.pts.push(p);

        let mut flip_stack = Vec::with_capacity(6);
        match on_edge {
            None => {
                let [a, b, c] = self.remove_tri(tid).expect("valid tri");
                self.add_tri([a, b, pid]);
                self.add_tri([b, c, pid]);
                self.add_tri([c, a, pid]);
                flip_stack.push((a, b));
                flip_stack.push((b, c));
                flip_stack.push((c, a));
            }
            Some((u, v)) => {
                // Point lies on edge (u, v): split triangle(s) sharing (u, v)
                let was_constrained = self.constrained.remove(&edge_key(u, v));
                let (t1, w) = self.opposite_vertex(u, v).expect("edge belongs to tri");
                let opp = self.opposite_vertex(v, u);

                self.remove_tri(t1);
                self.add_tri([u, pid, w]);
                self.add_tri([pid, v, w]);
                flip_stack.push((v, w));
                flip_stack.push((w, u));

                if let Some((t2, z)) = opp {
                    self.remove_tri(t2);
                    self.add_tri([v, pid, z]);
                    self.add_tri([pid, u, z]);
                    flip_stack.push((u, z));
                    flip_stack.push((z, v));
                }
                if was_constrained {
                    self.constrained.insert(edge_key(u, pid));
                    self.constrained.insert(edge_key(pid, v));
                }
            }
        }

        self.legalize_edges(flip_stack);
        pid
    }

    /// Enforces a constrained segment `(a, b)` via Sloan (1993) diagonal swapping + Delaunay restoration.
    fn enforce_constraint(&mut self, a: usize, b: usize) {
        if a == b {
            return;
        }
        let target_key = edge_key(a, b);
        if self.he_to_tri.contains_key(&(a, b)) || self.he_to_tri.contains_key(&(b, a)) {
            self.constrained.insert(target_key);
            return;
        }

        // Check if any existing vertex lies strictly on open segment (a, b); if so, split recursively
        let pa = self.pts[a];
        let pb = self.pts[b];
        let mut collinear_mid: Option<(usize, f64)> = None;
        for (idx, &q) in self.pts.iter().enumerate() {
            if idx == a || idx == b || idx < 3 {
                continue;
            }
            if point_strictly_on_segment(q, pa, pb) {
                let d2 = (q - pa).length_squared();
                if collinear_mid.is_none_or(|(_, best)| d2 < best) {
                    collinear_mid = Some((idx, d2));
                }
            }
        }
        if let Some((mid, _)) = collinear_mid {
            self.enforce_constraint(a, mid);
            self.enforce_constraint(mid, b);
            return;
        }

        // Collect all undirected edges strictly crossing segment (a, b)
        let mut seen = HashSet::new();
        let mut intersecting: VecDeque<(usize, usize)> = VecDeque::new();
        for &(u, v) in self.he_to_tri.keys() {
            let k = edge_key(u, v);
            if !seen.insert(k) {
                continue;
            }
            if u == a || u == b || v == a || v == b {
                continue;
            }
            if segments_strictly_cross(pa, pb, self.pts[u], self.pts[v]) {
                intersecting.push_back((u, v));
            }
        }

        let mut new_edges = Vec::new();
        let mut guard = 0usize;
        let max_iters = intersecting.len().pow(2) * 4 + 256;

        while let Some((u, v)) = intersecting.pop_front() {
            if guard >= max_iters {
                break;
            }
            guard += 1;
            if !self.he_to_tri.contains_key(&(u, v)) {
                continue;
            }
            if let Some((w, z)) = self.flip_edge(u, v) {
                if edge_key(w, z) == target_key {
                    continue;
                }
                if w != a
                    && w != b
                    && z != a
                    && z != b
                    && segments_strictly_cross(pa, pb, self.pts[w], self.pts[z])
                {
                    intersecting.push_back((w, z));
                } else {
                    new_edges.push((w, z));
                }
            } else {
                // Non-convex quad: defer until adjacent crossing edges clear it
                intersecting.push_back((u, v));
            }
        }

        self.constrained.insert(target_key);
        self.legalize_edges(new_edges);
    }
}

/// Cleans a closed polygon by removing consecutive duplicates and closing duplicate if present.
fn clean_loop(loop_pts: &[DVec2]) -> Vec<DVec2> {
    let mut out: Vec<DVec2> = Vec::with_capacity(loop_pts.len());
    for &p in loop_pts {
        if out.last().is_none_or(|&q| (p - q).length_squared() > 1e-18) {
            out.push(p);
        }
    }
    while out.len() >= 2 && (out[0] - *out.last().unwrap()).length_squared() <= 1e-18 {
        out.pop();
    }
    out
}

/// Computes an exact **2D Conforming Constrained Delaunay Triangulation** of a planar UV domain
/// bounded by `outer_loop` with zero or more `inner_loops` (holes) and optional `interior_points`
/// (Steiner samples).
///
/// Guarantees:
/// - Every segment of `outer_loop` and every `inner_loop` is preserved verbatim as a mesh edge.
/// - Zero staircase clipping along curved SSI trim holes.
/// - Uses exact Shewchuk `orient_2d` / `incircle_2d` predicates.
pub fn constrained_delaunay_2d(
    outer_loop: &[DVec2],
    inner_loops: &[Vec<DVec2>],
    interior_points: &[DVec2],
    min_boundary_clearance: f64,
) -> CdtMesh2D {
    let outer = clean_loop(outer_loop);
    if outer.len() < 3 {
        return CdtMesh2D {
            vertices: Vec::new(),
            triangles: Vec::new(),
        };
    }
    let holes: Vec<Vec<DVec2>> = inner_loops
        .iter()
        .map(|h| clean_loop(h))
        .filter(|h| h.len() >= 3)
        .collect();

    // Compute bounding box of all boundary points for enclosing super-triangle
    let mut min_x = f64::INFINITY;
    let mut min_y = f64::INFINITY;
    let mut max_x = f64::NEG_INFINITY;
    let mut max_y = f64::NEG_INFINITY;
    for &p in outer.iter().chain(holes.iter().flat_map(|h| h.iter())) {
        min_x = min_x.min(p.x);
        min_y = min_y.min(p.y);
        max_x = max_x.max(p.x);
        max_y = max_y.max(p.y);
    }
    let span = (max_x - min_x).max(max_y - min_y).max(1.0);
    let cx = 0.5 * (min_x + max_x);
    let cy = 0.5 * (min_y + max_y);
    let super_pts = [
        DVec2::new(cx - 20.0 * span, cy - 10.0 * span),
        DVec2::new(cx + 20.0 * span, cy - 10.0 * span),
        DVec2::new(cx, cy + 25.0 * span),
    ];

    let mut dt = Triangulation::new(super_pts);

    // 1. Insert outer loop and all inner hole loop vertices
    let outer_ids: Vec<usize> = dt.insert_loop(&outer);
    let hole_ids: Vec<Vec<usize>> = holes.iter().map(|h| dt.insert_loop(h)).collect();

    // 2. Insert interior Steiner points that are safely inside the domain and away from trim edges
    let clear_sq = min_boundary_clearance.max(0.0).powi(2);
    let far_from_boundary = |p: DVec2| -> bool {
        if clear_sq <= 0.0 {
            return true;
        }
        let check_loop = |lp: &[DVec2]| -> bool {
            let n = lp.len();
            for i in 0..n {
                if point_segment_dist_sq(p, lp[i], lp[(i + 1) % n]) < clear_sq {
                    return false;
                }
            }
            true
        };
        check_loop(&outer) && holes.iter().all(|h| check_loop(h))
    };

    for &p in interior_points {
        if point_in_polygon_2d(p, &outer)
            && holes.iter().all(|h| !point_in_polygon_2d(p, h))
            && far_from_boundary(p)
        {
            dt.insert_point(p);
        }
    }

    // 3. Enforce every outer and inner hole constraint segment exactly
    for i in 0..outer_ids.len() {
        dt.enforce_constraint(outer_ids[i], outer_ids[(i + 1) % outer_ids.len()]);
    }
    for h_ids in &hole_ids {
        for i in 0..h_ids.len() {
            dt.enforce_constraint(h_ids[i], h_ids[(i + 1) % h_ids.len()]);
        }
    }

    // 4. Filter out super-triangle and exterior/hole triangles, compact vertex array
    let mut kept_tris = Vec::new();
    for tri in dt.tris.into_iter().flatten() {
        if tri[0] < 3 || tri[1] < 3 || tri[2] < 3 {
            continue;
        }
        let pa = dt.pts[tri[0]];
        let pb = dt.pts[tri[1]];
        let pc = dt.pts[tri[2]];
        let centroid = (pa + pb + pc) * (1.0 / 3.0);
        if point_in_polygon_2d(centroid, &outer)
            && holes.iter().all(|h| !point_in_polygon_2d(centroid, h))
        {
            kept_tris.push(tri);
        }
    }

    let mut remap: HashMap<usize, usize> = HashMap::new();
    let mut vertices = Vec::new();
    let mut triangles = Vec::with_capacity(kept_tris.len());
    for tri in kept_tris {
        let mut out_tri = [0usize; 3];
        for (slot, &old_id) in out_tri.iter_mut().zip(tri.iter()) {
            let new_id = *remap.entry(old_id).or_insert_with(|| {
                let id = vertices.len();
                vertices.push(dt.pts[old_id]);
                id
            });
            *slot = new_id;
        }
        triangles.push(out_tri);
    }

    CdtMesh2D {
        vertices,
        triangles,
    }
}

#[cfg(test)]
mod tests {
    use std::f64::consts::TAU;

    use super::*;

    #[test]
    fn cdt_square_with_circular_hole_preserves_exact_area_and_conforming_boundary() {
        let outer = vec![
            DVec2::new(0.0, 0.0),
            DVec2::new(1.0, 0.0),
            DVec2::new(1.0, 1.0),
            DVec2::new(0.0, 1.0),
        ];
        let n_hole = 32;
        let r = 0.25;
        let hole: Vec<DVec2> = (0..n_hole)
            .map(|i| {
                let a = TAU * (i as f64) / (n_hole as f64);
                DVec2::new(0.5 + r * a.cos(), 0.5 + r * a.sin())
            })
            .collect();

        let mut steiner = Vec::new();
        for i in 1..10 {
            for j in 1..10 {
                steiner.push(DVec2::new(i as f64 / 10.0, j as f64 / 10.0));
            }
        }

        let mesh = constrained_delaunay_2d(&outer, std::slice::from_ref(&hole), &steiner, 0.02);
        assert!(!mesh.triangles.is_empty());

        // Exact polygon area check: Area(square) - Area(32-gon hole)
        let mesh_area: f64 = mesh
            .triangles
            .iter()
            .map(|&[a, b, c]| {
                let pa = mesh.vertices[a];
                let pb = mesh.vertices[b];
                let pc = mesh.vertices[c];
                0.5 * ((pb.x - pa.x) * (pc.y - pa.y) - (pb.y - pa.y) * (pc.x - pa.x))
            })
            .sum();

        let exact_hole_area = 0.5 * (n_hole as f64) * r * r * (TAU / (n_hole as f64)).sin();
        let exact_area = 1.0 - exact_hole_area;
        assert!(
            (mesh_area - exact_area).abs() < 1e-12,
            "CDT conforming area mismatch: got {mesh_area}, exact {exact_area}"
        );

        // Verify Euler characteristic for annulus (1 outer + 1 inner boundary): V - E + F = 0
        let mut edges = HashSet::new();
        for &[a, b, c] in &mesh.triangles {
            edges.insert(edge_key(a, b));
            edges.insert(edge_key(b, c));
            edges.insert(edge_key(c, a));
        }
        let chi =
            mesh.vertices.len() as isize - edges.len() as isize + mesh.triangles.len() as isize;
        assert_eq!(chi, 0, "Annulus Euler characteristic must be 0, got {chi}");
    }
}
