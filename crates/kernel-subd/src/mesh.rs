use std::collections::HashMap;
use std::f64::consts::TAU;

use kernel_math::DVec3;

/// Polyhedral SubD control net supporting arbitrary-valence vertices and n-gon faces.
/// After a single Catmull–Clark step, every face is guaranteed to be a quad.
#[derive(Debug, Clone)]
pub struct SubdControlNet {
    pub vertices: Vec<DVec3>,
    pub faces: Vec<Vec<usize>>,
}

impl SubdControlNet {
    pub fn new(vertices: Vec<DVec3>, faces: Vec<Vec<usize>>) -> Self {
        Self { vertices, faces }
    }

    /// Creates a unit-centered SubD cube (`8` extraordinary valence-3 vertices, `6` quad faces).
    pub fn cube(half_extent: f64) -> Self {
        let h = half_extent;
        let vertices = vec![
            DVec3::new(-h, -h, -h), // 0
            DVec3::new(h, -h, -h),  // 1
            DVec3::new(h, h, -h),   // 2
            DVec3::new(-h, h, -h),  // 3
            DVec3::new(-h, -h, h),  // 4
            DVec3::new(h, -h, h),   // 5
            DVec3::new(h, h, h),    // 6
            DVec3::new(-h, h, h),   // 7
        ];
        // Outward CCW faces
        let faces = vec![
            vec![0, 3, 2, 1], // -Z
            vec![4, 5, 6, 7], // +Z
            vec![0, 1, 5, 4], // -Y
            vec![2, 3, 7, 6], // +Y
            vec![0, 4, 7, 3], // -X
            vec![1, 2, 6, 5], // +X
        ];
        Self { vertices, faces }
    }

    /// Creates a closed all-regular SubD torus cage (every vertex has valence 4).
    pub fn torus_cage(major_r: f64, minor_r: f64, seg_u: usize, seg_v: usize) -> Self {
        let seg_u = seg_u.max(4);
        let seg_v = seg_v.max(4);
        let mut vertices = Vec::with_capacity(seg_u * seg_v);
        for i in 0..seg_u {
            let u = TAU * (i as f64) / (seg_u as f64);
            let (su, cu) = u.sin_cos();
            for j in 0..seg_v {
                let v = TAU * (j as f64) / (seg_v as f64);
                let (sv, cv) = v.sin_cos();
                let rho = major_r + minor_r * cv;
                vertices.push(DVec3::new(rho * cu, rho * su, minor_r * sv));
            }
        }
        let mut faces = Vec::with_capacity(seg_u * seg_v);
        for i in 0..seg_u {
            let i1 = (i + 1) % seg_u;
            for j in 0..seg_v {
                let j1 = (j + 1) % seg_v;
                faces.push(vec![
                    i * seg_v + j,
                    i1 * seg_v + j,
                    i1 * seg_v + j1,
                    i * seg_v + j1,
                ]);
            }
        }
        Self { vertices, faces }
    }

    /// Creates a closed manifold arbitrary-valence `n_sides`-gonal bipyramid (`n_sides >= 3`)
    /// whose two poles have exact extraordinary valence `n_sides` (testing valences 3, 5, 6, 7, 8+).
    pub fn bipyramid(n_sides: usize, radius: f64, half_height: f64) -> Self {
        let n = n_sides.max(3);
        let mut vertices = Vec::with_capacity(n + 2);
        vertices.push(DVec3::new(0.0, 0.0, half_height)); // 0: north pole (valence n)
        vertices.push(DVec3::new(0.0, 0.0, -half_height)); // 1: south pole (valence n)
        for i in 0..n {
            let a = TAU * (i as f64) / (n as f64);
            vertices.push(DVec3::new(radius * a.cos(), radius * a.sin(), 0.0));
        }
        let mut faces = Vec::with_capacity(2 * n);
        for i in 0..n {
            let curr = 2 + i;
            let next = 2 + (i + 1) % n;
            faces.push(vec![0, curr, next]); // upper triangle (CCW outward)
            faces.push(vec![1, next, curr]); // lower triangle (CCW outward)
        }
        Self { vertices, faces }
    }

    /// Returns true if all faces are quadrilaterals.
    pub fn is_quad_only(&self) -> bool {
        self.faces.iter().all(|f| f.len() == 4)
    }

    /// Performs one exact Catmull–Clark subdivision step (handles both closed and open meshes).
    pub fn subdivide(&self) -> Self {
        let nv = self.vertices.len();
        let nf = self.faces.len();

        // 1. Face points: average of each face's vertices
        let mut face_pts = Vec::with_capacity(nf);
        for f in &self.faces {
            let sum = f.iter().fold(DVec3::ZERO, |acc, &vi| acc + self.vertices[vi]);
            face_pts.push(sum / (f.len() as f64));
        }

        // 2. Build undirected edge -> incident faces map
        let mut edge_faces: HashMap<(usize, usize), Vec<usize>> = HashMap::new();
        for (fi, f) in self.faces.iter().enumerate() {
            let m = f.len();
            for k in 0..m {
                let a = f[k];
                let b = f[(k + 1) % m];
                let key = if a < b { (a, b) } else { (b, a) };
                edge_faces.entry(key).or_default().push(fi);
            }
        }

        // 3. Edge points & edge index lookup
        let mut edge_pts = Vec::with_capacity(edge_faces.len());
        let mut edge_idx_map: HashMap<(usize, usize), usize> = HashMap::new();
        let mut vert_edges: Vec<Vec<(usize, usize)>> = vec![Vec::new(); nv];

        for (&(a, b), inc_faces) in &edge_faces {
            let idx = edge_pts.len();
            edge_idx_map.insert((a, b), idx);
            vert_edges[a].push((a, b));
            vert_edges[b].push((a, b));

            let ep = if inc_faces.len() == 2 {
                (self.vertices[a]
                    + self.vertices[b]
                    + face_pts[inc_faces[0]]
                    + face_pts[inc_faces[1]])
                    * 0.25
            } else {
                // Boundary edge midpoint
                (self.vertices[a] + self.vertices[b]) * 0.5
            };
            edge_pts.push(ep);
        }

        // 4. Incident faces per vertex
        let mut vert_faces: Vec<Vec<usize>> = vec![Vec::new(); nv];
        for (fi, f) in self.faces.iter().enumerate() {
            for &vi in f {
                vert_faces[vi].push(fi);
            }
        }

        // 5. Updated original vertex positions
        let mut new_verts = Vec::with_capacity(nv + nf + edge_pts.len());
        for vi in 0..nv {
            let p = self.vertices[vi];
            let boundary_neighbors: Vec<usize> = vert_edges[vi]
                .iter()
                .filter_map(|&key| {
                    if edge_faces[&key].len() == 1 {
                        Some(if key.0 == vi { key.1 } else { key.0 })
                    } else {
                        None
                    }
                })
                .collect();

            if boundary_neighbors.len() == 2 {
                // Smooth boundary crease rule: (1/8) * (P_prev + P_next) + (3/4) * P
                let updated = 0.75 * p
                    + 0.125
                        * (self.vertices[boundary_neighbors[0]]
                            + self.vertices[boundary_neighbors[1]]);
                new_verts.push(updated);
            } else if !boundary_neighbors.is_empty() {
                // Sharp corner
                new_verts.push(p);
            } else {
                // Interior Catmull-Clark vertex rule: (F + 2R + (n-3)P) / n
                let n = vert_faces[vi].len() as f64;
                if n < 1.0 {
                    new_verts.push(p);
                    continue;
                }
                let f_avg = vert_faces[vi]
                    .iter()
                    .fold(DVec3::ZERO, |acc, &fi| acc + face_pts[fi])
                    / n;
                let r_avg = vert_edges[vi].iter().fold(DVec3::ZERO, |acc, &(a, b)| {
                    acc + (self.vertices[a] + self.vertices[b]) * 0.5
                }) / (vert_edges[vi].len() as f64);
                new_verts.push((f_avg + 2.0 * r_avg + (n - 3.0) * p) / n);
            }
        }

        let face_offset = nv;
        let edge_offset = nv + nf;
        new_verts.extend_from_slice(&face_pts);
        new_verts.extend_from_slice(&edge_pts);

        // 6. Emit subdivided quad faces
        let mut new_faces = Vec::with_capacity(self.faces.iter().map(Vec::len).sum());
        for (fi, f) in self.faces.iter().enumerate() {
            let m = f.len();
            let fp_idx = face_offset + fi;
            for k in 0..m {
                let v_curr = f[k];
                let v_next = f[(k + 1) % m];
                let v_prev = f[(k + m - 1) % m];
                let k_next = if v_curr < v_next {
                    (v_curr, v_next)
                } else {
                    (v_next, v_curr)
                };
                let k_prev = if v_curr < v_prev {
                    (v_curr, v_prev)
                } else {
                    (v_prev, v_curr)
                };
                let e_next = edge_offset + edge_idx_map[&k_next];
                let e_prev = edge_offset + edge_idx_map[&k_prev];
                new_faces.push(vec![v_curr, e_next, fp_idx, e_prev]);
            }
        }

        Self {
            vertices: new_verts,
            faces: new_faces,
        }
    }

    /// Runs `levels` consecutive Catmull–Clark subdivision steps.
    pub fn subdivide_n(&self, levels: usize) -> Self {
        let mut cur = self.clone();
        for _ in 0..levels {
            cur = cur.subdivide();
        }
        cur
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn catmull_clark_cube_subdivision_topology() {
        let cube = SubdControlNet::cube(1.0);
        let s1 = cube.subdivide();
        assert!(s1.is_quad_only());
        assert_eq!(s1.faces.len(), 24);
        assert_eq!(s1.vertices.len(), 26); // 8 orig + 6 face + 12 edge

        let s2 = s1.subdivide();
        assert_eq!(s2.faces.len(), 96);
        // Euler characteristic V - E + F = 2 for closed sphere topology
        // For quad mesh: E = 2 * F -> V = F + 2
        assert_eq!(s2.vertices.len(), s2.faces.len() + 2);
    }
}
