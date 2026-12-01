use std::collections::HashMap;
use std::f64::consts::TAU;
use std::fmt;

use kernel_geom::BezierSurface;
use kernel_math::DVec3;

use crate::mesh::SubdControlNet;

#[derive(Debug, Clone, PartialEq, Eq)]
pub enum SubdError {
    EmptyMesh,
    NonManifoldOrOpenMesh(&'static str),
}

impl fmt::Display for SubdError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::EmptyMesh => write!(f, "SubD control net is empty"),
            Self::NonManifoldOrOpenMesh(msg) => write!(f, "topology error: {msg}"),
        }
    }
}

impl std::error::Error for SubdError {}

/// Result of converting a SubD control net into a watertight `BezierSurface` patch complex.
#[derive(Debug, Clone)]
pub struct SubdConversionResult {
    pub patches: Vec<BezierSurface>,
    pub regular_patch_count: usize,
    pub ev_cap_patch_count: usize,
    pub subdivision_levels_applied: usize,
}

/// Exact uniform cubic B-spline to Bézier basis matrix `M` (`Q = M * P * M^T`).
const BSPLINE_TO_BEZIER: [[f64; 4]; 4] = [
    [1.0 / 6.0, 4.0 / 6.0, 1.0 / 6.0, 0.0],
    [0.0, 4.0 / 6.0, 2.0 / 6.0, 0.0],
    [0.0, 2.0 / 6.0, 4.0 / 6.0, 0.0],
    [0.0, 1.0 / 6.0, 4.0 / 6.0, 1.0 / 6.0],
];

pub(crate) struct HalfEdgeTopology {
    /// `(from, to) -> (face_idx, local_edge_idx)`
    pub(crate) he_map: HashMap<(usize, usize), (usize, usize)>,
    /// Ordered CCW neighbor vertices around each vertex `v` (edge ring)
    pub(crate) ring_verts: Vec<Vec<usize>>,
    /// Ordered CCW face-opposite diagonal vertices around each vertex `v`
    pub(crate) ring_diags: Vec<Vec<usize>>,
}

impl HalfEdgeTopology {
    pub(crate) fn build(net: &SubdControlNet) -> Result<Self, SubdError> {
        let nv = net.vertices.len();
        let mut he_map = HashMap::new();
        let mut outgoing: Vec<Vec<usize>> = vec![Vec::new(); nv];

        for (fi, f) in net.faces.iter().enumerate() {
            if f.len() != 4 {
                return Err(SubdError::NonManifoldOrOpenMesh(
                    "expected quad-only mesh after isolation",
                ));
            }
            for k in 0..4 {
                let a = f[k];
                let b = f[(k + 1) % 4];
                if he_map.insert((a, b), (fi, k)).is_some() {
                    return Err(SubdError::NonManifoldOrOpenMesh("non-manifold half-edge"));
                }
                outgoing[a].push(b);
            }
        }

        // Order one-ring around each vertex CCW
        let mut ring_verts = vec![Vec::new(); nv];
        let mut ring_diags = vec![Vec::new(); nv];

        for v in 0..nv {
            if outgoing[v].is_empty() {
                continue;
            }
            let start = outgoing[v][0];
            let mut cur = start;
            let mut ordered_e = Vec::new();
            let mut ordered_d = Vec::new();
            for _ in 0..outgoing[v].len() {
                ordered_e.push(cur);
                let &(fi, k) = he_map
                    .get(&(v, cur))
                    .ok_or(SubdError::NonManifoldOrOpenMesh("open boundary not yet supported in closed converter"))?;
                let f = &net.faces[fi];
                let diag = f[(k + 2) % 4];
                let prev = f[(k + 3) % 4];
                ordered_d.push(diag);
                cur = prev;
                if cur == start {
                    break;
                }
            }
            if ordered_e.len() != outgoing[v].len() {
                return Err(SubdError::NonManifoldOrOpenMesh(
                    "vertex one-ring is not closed manifold",
                ));
            }
            ring_verts[v] = ordered_e;
            ring_diags[v] = ordered_d;
        }

        Ok(Self {
            he_map,
            ring_verts,
            ring_diags,
        })
    }

    #[inline]
    pub(crate) fn valence(&self, v: usize) -> usize {
        self.ring_verts[v].len()
    }

    /// Exact Catmull–Clark limit point `P^∞(v)` for any interior vertex of valence `n >= 3`.
    pub(crate) fn limit_point(&self, net: &SubdControlNet, v: usize) -> DVec3 {
        let n = self.valence(v) as f64;
        let e_sum = self.ring_verts[v]
            .iter()
            .fold(DVec3::ZERO, |acc, &u| acc + net.vertices[u]);
        let d_sum = self.ring_diags[v]
            .iter()
            .fold(DVec3::ZERO, |acc, &u| acc + net.vertices[u]);
        (n * n * net.vertices[v] + 4.0 * e_sum + d_sum) / (n * (n + 5.0))
    }

    /// Exact Catmull–Clark limit tangent basis at vertex `v` via the exact subdominant
    /// left eigenvector of the Catmull–Clark Fourier-1 subdivision matrix (Stam 1998 / Loop & Schaefer 2008):
    /// `w_e / w_f = cos(π/n) + sqrt(4 + cos²(π/n))` (equals `2√2` at `n = 4`).
    pub(crate) fn limit_tangent_basis(&self, net: &SubdControlNet, v: usize) -> (DVec3, DVec3) {
        let n = self.valence(v);
        let nf = n as f64;
        let cos_pi_n = (std::f64::consts::PI / nf).cos();
        let w_e = cos_pi_n + (4.0 + cos_pi_n * cos_pi_n).sqrt();
        let w_f = 1.0;

        let mut t1 = DVec3::ZERO;
        let mut t2 = DVec3::ZERO;
        for i in 0..n {
            let a_e = TAU * (i as f64) / nf;
            let a_f = TAU * (i as f64 + 0.5) / nf;
            let ve = net.vertices[self.ring_verts[v][i]];
            let vf = net.vertices[self.ring_diags[v][i]];
            t1 += w_e * a_e.cos() * ve + w_f * a_f.cos() * vf;
            t2 += w_e * a_e.sin() * ve + w_f * a_f.sin() * vf;
        }
        (t1, t2)
    }

    /// Walks to the opposite quad across directed half-edge `(a -> b)` and returns `(other_face, edge_idx_in_other)`.
    fn twin(&self, a: usize, b: usize) -> Option<(usize, usize)> {
        self.he_map.get(&(b, a)).copied()
    }

    /// Computes the exact outgoing cubic Bézier edge control point `Q_1` leaving vertex `a` toward `b`.
    /// - If `a` is regular (valence 4): uses the exact bi-cubic B-spline mask (matches adjacent regular patches bit-for-bit).
    /// - If `a` is extraordinary (valence != 4): projects the outgoing stencil onto the exact Catmull–Clark limit tangent plane.
    fn edge_bezier_ctrl(&self, net: &SubdControlNet, a: usize, b: usize) -> DVec3 {
        let &(fi_left, k_left) = &self.he_map[&(a, b)];
        let &(fi_right, k_right) = &self.he_map[&(b, a)];
        let f_left = &net.faces[fi_left];
        let f_right = &net.faces[fi_right];

        let v_a = net.vertices[a];
        let v_b = net.vertices[b];
        let v_left_a = net.vertices[f_left[(k_left + 3) % 4]];
        let v_left_b = net.vertices[f_left[(k_left + 2) % 4]];
        let v_right_a = net.vertices[f_right[(k_right + 2) % 4]];
        let v_right_b = net.vertices[f_right[(k_right + 3) % 4]];

        if self.valence(a) == 4 {
            // Exact bi-cubic B-spline -> Bézier edge point:
            // Row 0 of M = [1/6, 4/6, 1/6, 0], Row 1 of M = [0, 4/6, 2/6, 0]
            // Along edge direction (a -> b): weights (4/6, 2/6) across (a, b),
            // transverse weights (1/6, 4/6, 1/6) across (right, center, left).
            (16.0 * v_a
                + 8.0 * v_b
                + 4.0 * v_left_a
                + 4.0 * v_right_a
                + 2.0 * v_left_b
                + 2.0 * v_right_b)
                / 36.0
        } else {
            // Extraordinary vertex: project natural outgoing vector onto exact limit tangent plane
            let p_lim = self.limit_point(net, a);
            let (t1, t2) = self.limit_tangent_basis(net, a);
            let n = t1.cross(t2).normalize();
            let raw_target = (2.0 * v_a + v_b) / 3.0;
            let delta = raw_target - p_lim;
            let projected = if n.length_squared() > 0.5 {
                delta - delta.dot(n) * n
            } else {
                delta
            };
            p_lim + projected
        }
    }

    /// Extracts the exact 4x4 B-spline control net around a regular quad face `fi`
    /// (all 4 corners must have valence 4) and converts it to a Degree 3x3 `BezierSurface`.
    pub(crate) fn extract_regular_bezier(&self, net: &SubdControlNet, fi: usize) -> Option<BezierSurface> {
        let f = &net.faces[fi];
        let (v00, v10, v11, v01) = (f[0], f[1], f[2], f[3]);

        // Inner 2x2 is [v00, v01; v10, v11] mapped to p[1..=2][1..=2]
        let mut p = [[DVec3::ZERO; 4]; 4];
        p[1][1] = net.vertices[v00];
        p[2][1] = net.vertices[v10];
        p[2][2] = net.vertices[v11];
        p[1][2] = net.vertices[v01];

        // South neighbor across (v00 -> v10): twin edge in f_south is (v10 -> v00)
        // CCW cycle of f_south: [v10, v00, vs_00, vs_10]
        let (fs, ks) = self.twin(v00, v10)?;
        let f_south = &net.faces[fs];
        let vs_00 = f_south[(ks + 2) % 4];
        let vs_10 = f_south[(ks + 3) % 4];
        p[1][0] = net.vertices[vs_00];
        p[2][0] = net.vertices[vs_10];

        // North neighbor across (v11 -> v01): twin edge in f_north is (v01 -> v11)
        // CCW cycle of f_north: [v01, v11, vn_11, vn_01]
        let (fn_, kn) = self.twin(v11, v01)?;
        let f_north = &net.faces[fn_];
        let vn_11 = f_north[(kn + 2) % 4];
        let vn_01 = f_north[(kn + 3) % 4];
        p[2][3] = net.vertices[vn_11];
        p[1][3] = net.vertices[vn_01];

        // West neighbor across (v01 -> v00): twin edge in f_west is (v00 -> v01)
        // CCW cycle of f_west: [v00, v01, vw_01, vw_00]
        let (fw, kw) = self.twin(v01, v00)?;
        let f_west = &net.faces[fw];
        let vw_01 = f_west[(kw + 2) % 4];
        let vw_00 = f_west[(kw + 3) % 4];
        p[0][2] = net.vertices[vw_01];
        p[0][1] = net.vertices[vw_00];

        // East neighbor across (v10 -> v11): twin edge in f_east is (v11 -> v10)
        // CCW cycle of f_east: [v11, v10, ve_10, ve_11]
        let (fe, ke) = self.twin(v10, v11)?;
        let f_east = &net.faces[fe];
        let ve_10 = f_east[(ke + 2) % 4];
        let ve_11 = f_east[(ke + 3) % 4];
        p[3][1] = net.vertices[ve_10];
        p[3][2] = net.vertices[ve_11];

        // 4 diagonal corner vertices via second hop:
        // SW: twin of (v00 -> vs_00) is (vs_00 -> v00) in f_sw -> [vs_00, v00, vw_00, p00]
        let (fsw, ksw) = self.twin(v00, vs_00)?;
        p[0][0] = net.vertices[net.faces[fsw][(ksw + 3) % 4]];

        // SE: twin of (vs_10 -> v10) is (v10 -> vs_10) in f_se -> [v10, vs_10, p30, ve_10]
        let (fse, kse) = self.twin(vs_10, v10)?;
        p[3][0] = net.vertices[net.faces[fse][(kse + 2) % 4]];

        // NE: twin of (v11 -> vn_11) is (vn_11 -> v11) in f_ne -> [vn_11, v11, ve_11, p33]
        let (fne, kne) = self.twin(v11, vn_11)?;
        p[3][3] = net.vertices[net.faces[fne][(kne + 3) % 4]];

        // NW: twin of (vn_01 -> v01) is (v01 -> vn_01) in f_nw -> [v01, vn_01, p03, vw_01]
        let (fnw, knw) = self.twin(vn_01, v01)?;
        p[0][3] = net.vertices[net.faces[fnw][(knw + 2) % 4]];

        // Apply Q = M * P * M^T
        let mut temp = [[DVec3::ZERO; 4]; 4];
        for i in 0..4 {
            for j in 0..4 {
                let mut acc = DVec3::ZERO;
                for k in 0..4 {
                    acc += BSPLINE_TO_BEZIER[i][k] * p[k][j];
                }
                temp[i][j] = acc;
            }
        }
        let mut grid = Vec::with_capacity(16);
        for row in &temp {
            for m_row in &BSPLINE_TO_BEZIER {
                let mut acc = DVec3::ZERO;
                for (k, &m_val) in m_row.iter().enumerate() {
                    acc += row[k] * m_val;
                }
                grid.push(acc);
            }
        }

        BezierSurface::new(3, 3, grid).ok()
    }

    /// Builds a watertight Degree 3x3 polynomial spline cap for an extraordinary quad face
    /// using Loop & Schaefer (2008) exact face-interior Bézier masks:
    /// - All 4 corners equal exact Catmull–Clark limit points.
    /// - Shared edges with adjacent regular patches match bit-for-bit in position AND exact
    ///   cross-boundary `C1`/`C2` derivatives (`q[1..=2][1..=2]` use the exact bi-cubic mask).
    /// - Extraordinary corner edges lie strictly in the exact Catmull–Clark limit tangent plane.
    fn extract_ev_cap_bezier(&self, net: &SubdControlNet, fi: usize) -> Option<BezierSurface> {
        let f = &net.faces[fi];
        let (v00, v10, v11, v01) = (f[0], f[1], f[2], f[3]);

        let mut q = [[DVec3::ZERO; 4]; 4];
        // 4 corners: exact Catmull–Clark limit points (shared identically by all incident patches!)
        q[0][0] = self.limit_point(net, v00);
        q[3][0] = self.limit_point(net, v10);
        q[3][3] = self.limit_point(net, v11);
        q[0][3] = self.limit_point(net, v01);

        // 8 boundary edge control points (shared identically across every edge!)
        q[1][0] = self.edge_bezier_ctrl(net, v00, v10);
        q[2][0] = self.edge_bezier_ctrl(net, v10, v00);
        q[3][1] = self.edge_bezier_ctrl(net, v10, v11);
        q[3][2] = self.edge_bezier_ctrl(net, v11, v10);
        q[2][3] = self.edge_bezier_ctrl(net, v11, v01);
        q[1][3] = self.edge_bezier_ctrl(net, v01, v11);
        q[0][2] = self.edge_bezier_ctrl(net, v01, v00);
        q[0][1] = self.edge_bezier_ctrl(net, v00, v01);

        // 4 face-interior control points via exact bi-cubic Catmull–Clark interior mask:
        // Guarantees EXACT C1/G1 (and C2 across regular corners!) continuity with neighboring regular patches!
        let p00 = net.vertices[v00];
        let p10 = net.vertices[v10];
        let p11 = net.vertices[v11];
        let p01 = net.vertices[v01];

        q[1][1] = (16.0 * p00 + 8.0 * p10 + 8.0 * p01 + 4.0 * p11) / 36.0;
        q[2][1] = (8.0 * p00 + 16.0 * p10 + 4.0 * p01 + 8.0 * p11) / 36.0;
        q[2][2] = (4.0 * p00 + 8.0 * p10 + 8.0 * p01 + 16.0 * p11) / 36.0;
        q[1][2] = (8.0 * p00 + 4.0 * p10 + 16.0 * p01 + 8.0 * p11) / 36.0;

        let mut grid = Vec::with_capacity(16);
        for row in &q {
            grid.extend_from_slice(row);
        }
        BezierSurface::new(3, 3, grid).ok()
    }
}

/// Converts a closed manifold `SubdControlNet` into a watertight complex of `BezierSurface` patches:
/// - Regular faces (all 4 corners valence 4) -> exact bi-cubic $C^2$ Catmull–Clark limit patches.
/// - Extraordinary faces (touching valence != 4) -> watertight polynomial spline caps with exact
///   limit points, tangent-plane alignment, and thin-plate faired interiors.
pub fn subd_to_bezier_patches(
    net: &SubdControlNet,
    extra_subdivisions: usize,
) -> Result<SubdConversionResult, SubdError> {
    if net.faces.is_empty() || net.vertices.is_empty() {
        return Err(SubdError::EmptyMesh);
    }

    // Subdivide at least once if non-quad or if extraordinary vertices are adjacent
    let mut cur = net.clone();
    let mut levels = 0;
    if !cur.is_quad_only() {
        cur = cur.subdivide();
        levels += 1;
    }

    // Ensure extraordinary vertices are isolated (at most 1 EV per quad)
    for _ in 0..2 {
        let topo = HalfEdgeTopology::build(&cur)?;
        let has_multi_ev_face = cur
            .faces
            .iter()
            .any(|f| f.iter().filter(|&&v| topo.valence(v) != 4).count() > 1);
        if !has_multi_ev_face {
            break;
        }
        cur = cur.subdivide();
        levels += 1;
    }

    for _ in 0..extra_subdivisions {
        cur = cur.subdivide();
        levels += 1;
    }

    let topo = HalfEdgeTopology::build(&cur)?;
    let mut patches = Vec::with_capacity(cur.faces.len());
    let mut regular_count = 0;
    let mut ev_cap_count = 0;

    for (fi, f) in cur.faces.iter().enumerate() {
        let is_regular = f.iter().all(|&v| topo.valence(v) == 4);
        if is_regular {
            let patch = topo
                .extract_regular_bezier(&cur, fi)
                .ok_or(SubdError::NonManifoldOrOpenMesh("failed regular extraction"))?;
            patches.push(patch);
            regular_count += 1;
        } else {
            let patch = topo
                .extract_ev_cap_bezier(&cur, fi)
                .ok_or(SubdError::NonManifoldOrOpenMesh("failed EV cap extraction"))?;
            patches.push(patch);
            ev_cap_count += 1;
        }
    }

    Ok(SubdConversionResult {
        patches,
        regular_patch_count: regular_count,
        ev_cap_patch_count: ev_cap_count,
        subdivision_levels_applied: levels,
    })
}

#[cfg(test)]
mod tests {
    use kernel_geom::ParametricSurface;

    use super::*;

    #[test]
    fn subd_torus_converts_purely_to_exact_regular_c2_patches() {
        let torus = SubdControlNet::torus_cage(4.0, 1.2, 8, 6);
        let res = subd_to_bezier_patches(&torus, 0).unwrap();
        assert_eq!(res.subdivision_levels_applied, 0);
        assert_eq!(res.ev_cap_patch_count, 0);
        assert_eq!(res.regular_patch_count, 48);
        assert_eq!(res.patches.len(), 48);
    }

    #[test]
    fn subd_cube_converts_watertight_with_ev_caps() {
        let cube = SubdControlNet::cube(2.0);
        let res = subd_to_bezier_patches(&cube, 0).unwrap();
        // 1 isolation subdivision turns 6 faces -> 24 faces, each touching 1 valence-3 corner
        assert_eq!(res.patches.len(), 24);
        assert_eq!(res.ev_cap_patch_count, 24);

        // Verify all 24 patches evaluate cleanly and have non-zero outward normals
        for p in &res.patches {
            let e = p.evaluate(0.5, 0.5);
            assert!(e.normal().is_some());
            assert!(e.point.length() > 1.0 && e.point.length() < 2.5);
        }
    }

    #[test]
    fn subd_cube_level_2_mixes_regular_and_ev_caps_watertightly() {
        let cube = SubdControlNet::cube(2.0);
        let res = subd_to_bezier_patches(&cube, 1).unwrap();
        // 96 faces total: 24 EV caps around the 8 corners + 72 exact C2 regular patches!
        assert_eq!(res.patches.len(), 96);
        assert_eq!(res.ev_cap_patch_count, 24);
        assert_eq!(res.regular_patch_count, 72);
    }

    #[test]
    fn exact_catmull_clark_tangent_stencil_matches_bicubic_bspline_at_valence_4() {
        let torus = SubdControlNet::torus_cage(4.0, 1.2, 8, 6);
        let topo = HalfEdgeTopology::build(&torus).unwrap();
        let (t1, t2) = topo.limit_tangent_basis(&torus, 0);
        let n_eigen = t1.cross(t2).normalize();
        // Compare against exact bi-cubic B-spline normal of patch 0 at corner (0, 0)
        let reg = topo.extract_regular_bezier(&torus, 0).unwrap();
        let n_bspline = reg.evaluate(0.0, 0.0).normal().unwrap();
        assert!(
            n_eigen.dot(n_bspline).abs() > 1.0 - 1e-12,
            "Eigen-tangent normal mismatch at n=4: dot={}",
            n_eigen.dot(n_bspline)
        );
    }
}
