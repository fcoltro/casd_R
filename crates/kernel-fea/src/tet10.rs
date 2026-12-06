use std::collections::HashMap;
use std::f64::consts::TAU;

use kernel_math::{CsrMatrix, DVec3, SparseTripletBuilder, orient_3d};

use crate::material::IsotropicMaterial;
use crate::solver::{FeaStaticResult, FixedSupport, ModalResult, NodalForce, von_mises_stress};
use crate::tetmesh::TetMesh;

/// Higher-order 10-node quadratic tetrahedron (`TET10`) volumetric mesh.
///
/// Local vertex ordering per tetrahedron:
/// - `0..4`: 4 corner vertices (positively oriented: `orient_3d(0, 1, 2, 3) > 0`)
/// - `4`: midpoint of edge `(0, 1)`
/// - `5`: midpoint of edge `(1, 2)`
/// - `6`: midpoint of edge `(2, 0)`
/// - `7`: midpoint of edge `(0, 3)`
/// - `8`: midpoint of edge `(1, 3)`
/// - `9`: midpoint of edge `(2, 3)`
///
/// Completely eliminates linear `TET4` bending shear locking!
#[derive(Debug, Clone)]
pub struct Tet10Mesh {
    pub nodes: Vec<DVec3>,
    pub tets: Vec<[usize; 10]>,
}

const TET10_EDGES: [(usize, usize); 6] = [(0, 1), (1, 2), (2, 0), (0, 3), (1, 3), (2, 3)];

impl Tet10Mesh {
    /// Elevates any conforming linear `TET4` [`TetMesh`] to a conforming quadratic [`Tet10Mesh`]
    /// by sharing exact midpoint nodes across every unique mesh edge.
    pub fn from_tet4(tet4: &TetMesh) -> Self {
        let mut nodes = tet4.nodes.clone();
        let mut edge_mid: HashMap<(usize, usize), usize> = HashMap::new();
        let mut tets = Vec::with_capacity(tet4.tets.len());

        for &[n0, n1, n2, n3] in &tet4.tets {
            let corners = [n0, n1, n2, n3];
            let mut elem = [0usize; 10];
            elem[..4].copy_from_slice(&corners);
            for (ei, &(a, b)) in TET10_EDGES.iter().enumerate() {
                let va = corners[a];
                let vb = corners[b];
                let key = if va < vb { (va, vb) } else { (vb, va) };
                let mid_id = *edge_mid.entry(key).or_insert_with(|| {
                    let id = nodes.len();
                    nodes.push((nodes[va] + nodes[vb]) * 0.5);
                    id
                });
                elem[4 + ei] = mid_id;
            }
            tets.push(elem);
        }

        Self { nodes, tets }
    }

    /// Returns all node indices satisfying geometric predicate `pred`.
    pub fn nodes_where<F: Fn(DVec3) -> bool>(&self, pred: F) -> Vec<usize> {
        self.nodes
            .iter()
            .enumerate()
            .filter_map(|(i, &p)| if pred(p) { Some(i) } else { None })
            .collect()
    }
}

/// Computes exact consistent `TET10` quadratic nodal force vectors equivalent to a uniform surface
/// traction vector `traction_pa` (Pa) on all exterior boundary 6-node triangles whose corner nodes
/// satisfy `face_pred`!
///
/// Exact quadratic triangle integral of `N_i(L)` over a straight 6-node triangle of area `A`:
/// - Corner nodes receive `0.0` (since `∫ L_i(2L_i - 1) dA = 0`!),
/// - Mid-edge nodes each receive `A / 3.0` (`sum = A`, 100% consistent with quadratic basis!).
pub fn consistent_traction_forces_tet10<F: Fn(DVec3) -> bool>(
    mesh: &Tet10Mesh,
    face_pred: F,
    traction_pa: DVec3,
) -> Vec<NodalForce> {
    // 4 local faces of a TET10: (3 corners, 3 mid-edge nodes)
    const LOCAL_FACES: [([usize; 3], [usize; 3]); 4] = [
        ([1, 2, 3], [5, 9, 8]),
        ([0, 3, 2], [7, 9, 6]),
        ([0, 1, 3], [4, 8, 7]),
        ([0, 2, 1], [6, 5, 4]),
    ];

    let mut face_counts: HashMap<[usize; 3], (usize, [usize; 3], [usize; 3])> = HashMap::new();
    for elem in &mesh.tets {
        for &(lc, lm) in &LOCAL_FACES {
            let c = [elem[lc[0]], elem[lc[1]], elem[lc[2]]];
            let m = [elem[lm[0]], elem[lm[1]], elem[lm[2]]];
            let mut key = c;
            key.sort_unstable();
            face_counts
                .entry(key)
                .and_modify(|e| e.0 += 1)
                .or_insert((1, c, m));
        }
    }

    let mut nodal: HashMap<usize, DVec3> = HashMap::new();
    for (_, (count, c, m)) in face_counts {
        if count != 1 {
            continue;
        }
        let p0 = mesh.nodes[c[0]];
        let p1 = mesh.nodes[c[1]];
        let p2 = mesh.nodes[c[2]];
        if face_pred(p0) && face_pred(p1) && face_pred(p2) {
            let area = 0.5 * (p1 - p0).cross(p2 - p0).length();
            let f_mid = traction_pa * (area / 3.0);
            for mi in m {
                *nodal.entry(mi).or_insert(DVec3::ZERO) += f_mid;
            }
        }
    }

    nodal
        .into_iter()
        .map(|(node, force)| NodalForce { node, force })
        .collect()
}

/// Computes exact barycentric gradients `∇L_k` (`k = 0..4`) and positive volume `V` for the 4 corners.
fn corner_bary_grads_and_vol(pts: [DVec3; 4]) -> Option<([DVec3; 4], f64)> {
    let vol = orient_3d(pts[0], pts[1], pts[2], pts[3]) / 6.0;
    if vol <= 1e-18 {
        return None;
    }
    let opp = [[1, 2, 3], [0, 3, 2], [0, 1, 3], [0, 2, 1]];
    let mut grads = [DVec3::ZERO; 4];
    for i in 0..4 {
        let [j, k, l] = opp[i];
        let n = (pts[k] - pts[j]).cross(pts[l] - pts[j]);
        let denom = n.dot(pts[i] - pts[j]);
        if denom.abs() < 1e-24 {
            return None;
        }
        grads[i] = n / denom;
    }
    Some((grads, vol))
}

/// Evaluates all 10 spatial shape-function gradients `∇N_m` (`m = 0..10`) at barycentric point `l = [L0, L1, L2, L3]`.
fn tet10_shape_grads(l: [f64; 4], gl: [DVec3; 4]) -> [DVec3; 10] {
    let mut g = [DVec3::ZERO; 10];
    for i in 0..4 {
        g[i] = gl[i] * (4.0 * l[i] - 1.0);
    }
    for (ei, &(a, b)) in TET10_EDGES.iter().enumerate() {
        g[4 + ei] = (gl[a] * l[b] + gl[b] * l[a]) * 4.0;
    }
    g
}

/// Builds the 6×30 `TET10` strain-displacement matrix `B` at one quadrature point.
fn tet10_b_matrix(grads: [DVec3; 10]) -> [[f64; 30]; 6] {
    let mut b = [[0.0; 30]; 6];
    for (i, &g) in grads.iter().enumerate() {
        let c = 3 * i;
        b[0][c] = g.x;
        b[1][c + 1] = g.y;
        b[2][c + 2] = g.z;
        b[3][c] = g.y;
        b[3][c + 1] = g.x;
        b[4][c + 1] = g.z;
        b[4][c + 2] = g.y;
        b[5][c] = g.z;
        b[5][c + 2] = g.x;
    }
    b
}

/// Exact 4-point symmetric tetrahedral Gauss quadrature points (exact for degree <= 2 -> exact for TET10!).
fn tet_gauss4_points() -> [[f64; 4]; 4] {
    let s5 = 5.0_f64.sqrt();
    let a = (5.0 + 3.0 * s5) / 20.0;
    let b = (5.0 - s5) / 20.0;
    [[a, b, b, b], [b, a, b, b], [b, b, a, b], [b, b, b, a]]
}

type AssembledTet10System = (CsrMatrix, Vec<Option<usize>>, Vec<f64>);

fn assemble_tet10_system(
    mesh: &Tet10Mesh,
    material: IsotropicMaterial,
    supports: &[FixedSupport],
) -> Result<AssembledTet10System, &'static str> {
    let n_nodes = mesh.nodes.len();
    let n_dofs = n_nodes * 3;
    if n_nodes < 10 || mesh.tets.is_empty() {
        return Err("empty TET10 mesh");
    }

    let mut is_fixed = vec![false; n_dofs];
    for s in supports {
        if s.node < n_nodes {
            if s.fix_x {
                is_fixed[3 * s.node] = true;
            }
            if s.fix_y {
                is_fixed[3 * s.node + 1] = true;
            }
            if s.fix_z {
                is_fixed[3 * s.node + 2] = true;
            }
        }
    }

    let mut dof_to_free = vec![None; n_dofs];
    let mut n_free = 0usize;
    for dof in 0..n_dofs {
        if !is_fixed[dof] {
            dof_to_free[dof] = Some(n_free);
            n_free += 1;
        }
    }
    if n_free == 0 {
        return Err("all DOFs are constrained");
    }

    let d_mat = material.constitutive_matrix_6x6();
    let gauss_pts = tet_gauss4_points();
    let mut triplets = SparseTripletBuilder::with_capacity(n_free, mesh.tets.len() * 465);
    let mut m_diag = vec![0.0; n_free];

    // Hinton–Rock–Zienkiewicz strictly positive diagonal mass lumping for TET10:
    // Corner nodes get 1/20 of element mass each (4 * 1/20 = 4/20),
    // Mid-edge nodes get 16/120 = 2/15 each (6 * 2/15 = 16/20 -> exact total mass = ρ*V!).
    const CORNER_MASS_FRAC: f64 = 1.0 / 20.0;
    const MID_MASS_FRAC: f64 = 2.0 / 15.0;

    for elem in &mesh.tets {
        let c_pts = [
            mesh.nodes[elem[0]],
            mesh.nodes[elem[1]],
            mesh.nodes[elem[2]],
            mesh.nodes[elem[3]],
        ];
        let Some((gl, vol)) = corner_bary_grads_and_vol(c_pts) else {
            continue;
        };

        let mut ke = [[0.0; 30]; 30];
        let w_vol = 0.25 * vol;

        for &gp in &gauss_pts {
            let grads = tet10_shape_grads(gp, gl);
            let b = tet10_b_matrix(grads);
            let mut db = [[0.0; 30]; 6];
            for r in 0..6 {
                for c in 0..30 {
                    let mut sum = 0.0;
                    for k in 0..6 {
                        sum += d_mat[r][k] * b[k][c];
                    }
                    db[r][c] = sum;
                }
            }
            for i in 0..30 {
                for j in i..30 {
                    let mut sum = 0.0;
                    for r in 0..6 {
                        sum += b[r][i] * db[r][j];
                    }
                    ke[i][j] += w_vol * sum;
                }
            }
        }

        let elem_mass = material.density_kg_m3 * vol;
        let mut local_free = [None; 30];
        for i in 0..10 {
            let m_i = elem_mass * if i < 4 { CORNER_MASS_FRAC } else { MID_MASS_FRAC };
            for axis in 0..3 {
                let lf = dof_to_free[3 * elem[i] + axis];
                local_free[3 * i + axis] = lf;
                if let Some(fi) = lf {
                    m_diag[fi] += m_i;
                }
            }
        }

        for r in 0..30 {
            let Some(fr) = local_free[r] else {
                continue;
            };
            for c in r..30 {
                let Some(fc) = local_free[c] else {
                    continue;
                };
                triplets.add_symmetric(fr, fc, ke[r][c]);
            }
        }
    }

    Ok((triplets.build(), dof_to_free, m_diag))
}

/// Solves a 3D **Higher-Order Quadratic `TET10` Linear Static Elasticity** problem (`K u = F`)
/// with exact 4-point tetrahedral Gauss quadrature — completely eliminating linear `TET4`
/// bending shear locking!
pub fn solve_tet10_static(
    mesh: &Tet10Mesh,
    material: IsotropicMaterial,
    supports: &[FixedSupport],
    forces: &[NodalForce],
) -> Result<FeaStaticResult, &'static str> {
    let (k_ff, dof_to_free, _) = assemble_tet10_system(mesh, material, supports)?;
    let n_free = k_ff.dim();
    let n_nodes = mesh.nodes.len();

    let mut rhs = vec![0.0; n_free];
    for f in forces {
        if f.node < n_nodes {
            if let Some(ix) = dof_to_free[3 * f.node] {
                rhs[ix] += f.force.x;
            }
            if let Some(iy) = dof_to_free[3 * f.node + 1] {
                rhs[iy] += f.force.y;
            }
            if let Some(iz) = dof_to_free[3 * f.node + 2] {
                rhs[iz] += f.force.z;
            }
        }
    }

    let pcg = k_ff.solve_pcg_ic0(&rhs, 1e-11, (n_free * 4).max(600))?;
    let (u_free, converged, pcg_iterations) = if pcg.converged {
        (pcg.solution, true, pcg.iterations)
    } else if let Ok(exact) = k_ff.solve_skyline_cholesky(&rhs) {
        (exact, true, pcg.iterations)
    } else {
        (pcg.solution, false, pcg.iterations)
    };

    let mut displacements = vec![DVec3::ZERO; n_nodes];
    let mut max_displacement = 0.0_f64;
    for (i, disp) in displacements.iter_mut().enumerate() {
        let ux = dof_to_free[3 * i].map(|k| u_free[k]).unwrap_or(0.0);
        let uy = dof_to_free[3 * i + 1].map(|k| u_free[k]).unwrap_or(0.0);
        let uz = dof_to_free[3 * i + 2].map(|k| u_free[k]).unwrap_or(0.0);
        *disp = DVec3::new(ux, uy, uz);
        max_displacement = max_displacement.max(disp.length());
    }

    let strain_energy = 0.5
        * u_free
            .iter()
            .zip(rhs.iter())
            .map(|(&u, &f)| u * f)
            .sum::<f64>();

    // Recover element stresses at element centroid L = (0.25, 0.25, 0.25, 0.25)
    let d_mat = material.constitutive_matrix_6x6();
    let mut element_stresses = Vec::with_capacity(mesh.tets.len());
    let mut element_von_mises = Vec::with_capacity(mesh.tets.len());
    let mut max_von_mises = 0.0_f64;

    for elem in &mesh.tets {
        let c_pts = [
            mesh.nodes[elem[0]],
            mesh.nodes[elem[1]],
            mesh.nodes[elem[2]],
            mesh.nodes[elem[3]],
        ];
        let Some((gl, _)) = corner_bary_grads_and_vol(c_pts) else {
            element_stresses.push([0.0; 6]);
            element_von_mises.push(0.0);
            continue;
        };
        let grads = tet10_shape_grads([0.25; 4], gl);
        let b = tet10_b_matrix(grads);
        let mut u_e = [0.0; 30];
        for i in 0..10 {
            let d = displacements[elem[i]];
            u_e[3 * i] = d.x;
            u_e[3 * i + 1] = d.y;
            u_e[3 * i + 2] = d.z;
        }
        let mut strain = [0.0; 6];
        for r in 0..6 {
            let mut sum = 0.0;
            for c in 0..30 {
                sum += b[r][c] * u_e[c];
            }
            strain[r] = sum;
        }
        let mut stress = [0.0; 6];
        for r in 0..6 {
            let mut sum = 0.0;
            for c in 0..6 {
                sum += d_mat[r][c] * strain[c];
            }
            stress[r] = sum;
        }
        let vm = von_mises_stress(stress);
        max_von_mises = max_von_mises.max(vm);
        element_stresses.push(stress);
        element_von_mises.push(vm);
    }

    Ok(FeaStaticResult {
        displacements,
        element_stresses,
        element_von_mises,
        max_displacement,
        max_von_mises,
        strain_energy,
        pcg_iterations,
        converged,
    })
}

/// Computes the lowest `num_modes` natural vibration frequencies & mode shapes of a `TET10`
/// structure via **M-Orthogonal Deflated Inverse Power Iteration** (`K φ_k = ω_k² M φ_k`).
pub fn compute_tet10_modal_modes(
    mesh: &Tet10Mesh,
    material: IsotropicMaterial,
    supports: &[FixedSupport],
    num_modes: usize,
    max_iters_per_mode: usize,
) -> Result<Vec<ModalResult>, &'static str> {
    let (k_ff, dof_to_free, m_diag) = assemble_tet10_system(mesh, material, supports)?;
    let n_free = k_ff.dim();
    let n_nodes = mesh.nodes.len();
    let k_modes = num_modes.clamp(1, n_free.min(8));

    let m_dot = |a: &[f64], b: &[f64]| -> f64 {
        a.iter()
            .zip(b.iter())
            .zip(m_diag.iter())
            .map(|((&ai, &bi), &mi)| ai * mi * bi)
            .sum()
    };

    let mut converged_vecs: Vec<Vec<f64>> = Vec::with_capacity(k_modes);
    let mut results = Vec::with_capacity(k_modes);
    let mut rhs = vec![0.0; n_free];

    for mode_idx in 0..k_modes {
        // Distinct initial trial seed per mode
        let mut v = vec![0.0; n_free];
        for (i, slot) in v.iter_mut().enumerate() {
            let phase = ((i + 1) * (mode_idx + 2)) as f64;
            *slot = (phase * 0.37).sin() + 0.25 * (phase * 0.71).cos();
        }
        // Deflate against all previously found M-orthonormal modes
        for prev in &converged_vecs {
            let proj = m_dot(&v, prev);
            for i in 0..n_free {
                v[i] -= proj * prev[i];
            }
        }
        let n0 = m_dot(&v, &v).max(1e-30).sqrt();
        for x in &mut v {
            *x /= n0;
        }

        let mut omega_sq = 0.0_f64;
        let mut iters = 0usize;

        for iter in 1..=max_iters_per_mode.max(8) {
            iters = iter;
            for i in 0..n_free {
                rhs[i] = m_diag[i] * v[i];
            }
            let pcg = k_ff.solve_pcg_ic0(&rhs, 1e-11, (n_free * 4).max(500))?;
            let mut w = if pcg.converged {
                pcg.solution
            } else {
                k_ff.solve_skyline_cholesky(&rhs)?
            };

            // Re-orthogonalize `w` against all previously converged modes (M-Gram-Schmidt)
            for prev in &converged_vecs {
                let proj = m_dot(&w, prev);
                for i in 0..n_free {
                    w[i] -= proj * prev[i];
                }
            }

            let w_m_v: f64 = w.iter().zip(rhs.iter()).map(|(&wi, &ri)| wi * ri).sum();
            let w_m_w = m_dot(&w, &w).max(1e-30);
            let next_omega_sq = (w_m_v / w_m_w).max(0.0);

            let nw = w_m_w.sqrt();
            for i in 0..n_free {
                v[i] = w[i] / nw;
            }
            if iter > 2 && (next_omega_sq - omega_sq).abs() / next_omega_sq.max(1e-12) < 1e-6 {
                omega_sq = next_omega_sq;
                break;
            }
            omega_sq = next_omega_sq;
        }

        converged_vecs.push(v.clone());

        let mut mode_shape = vec![DVec3::ZERO; n_nodes];
        let mut max_amp = 0.0_f64;
        for (i, slot) in mode_shape.iter_mut().enumerate() {
            let ux = dof_to_free[3 * i].map(|k| v[k]).unwrap_or(0.0);
            let uy = dof_to_free[3 * i + 1].map(|k| v[k]).unwrap_or(0.0);
            let uz = dof_to_free[3 * i + 2].map(|k| v[k]).unwrap_or(0.0);
            *slot = DVec3::new(ux, uy, uz);
            max_amp = max_amp.max(slot.length());
        }
        if max_amp > 1e-18 {
            for slot in &mut mode_shape {
                *slot = *slot / max_amp;
            }
        }

        results.push(ModalResult {
            fundamental_freq_hz: omega_sq.sqrt() / TAU,
            eigenvalue_omega_sq: omega_sq,
            mode_shape,
            iterations: iters,
        });
    }

    results.sort_by(|a, b| a.fundamental_freq_hz.total_cmp(&b.fundamental_freq_hz));
    Ok(results)
}
