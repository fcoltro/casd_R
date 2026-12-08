use std::collections::HashMap;
use std::f64::consts::TAU;

use kernel_math::{CsrMatrix, DVec3, SparseTripletBuilder, orient_3d};

use crate::material::IsotropicMaterial;
use crate::tetmesh::TetMesh;

/// Computes exact consistent `TET4` nodal force vectors equivalent to a uniform surface traction
/// vector `traction_pa` (in `N/m²` = Pascals) applied to all exterior boundary triangles of `mesh`
/// whose 3 vertices satisfy `face_pred`.
pub fn consistent_traction_forces<F: Fn(DVec3) -> bool>(
    mesh: &TetMesh,
    face_pred: F,
    traction_pa: DVec3,
) -> Vec<NodalForce> {
    // Exterior boundary faces appear in exactly 1 tetrahedron
    let mut face_counts: HashMap<[usize; 3], (usize, [usize; 3])> = HashMap::new();
    for &[a, b, c, d] in &mesh.tets {
        for f in [[b, c, d], [a, d, c], [a, b, d], [a, c, b]] {
            let mut key = f;
            key.sort_unstable();
            face_counts
                .entry(key)
                .and_modify(|e| e.0 += 1)
                .or_insert((1, f));
        }
    }

    let mut nodal: HashMap<usize, DVec3> = HashMap::new();
    for (_, (count, [i0, i1, i2])) in face_counts {
        if count != 1 {
            continue;
        }
        let p0 = mesh.nodes[i0];
        let p1 = mesh.nodes[i1];
        let p2 = mesh.nodes[i2];
        if face_pred(p0) && face_pred(p1) && face_pred(p2) {
            let area = 0.5 * (p1 - p0).cross(p2 - p0).length();
            let f_per_node = traction_pa * (area / 3.0);
            for ni in [i0, i1, i2] {
                *nodal.entry(ni).or_insert(DVec3::ZERO) += f_per_node;
            }
        }
    }

    nodal
        .into_iter()
        .map(|(node, force)| NodalForce { node, force })
        .collect()
}

/// Dirichlet fixed-displacement support applied to a mesh node.
#[derive(Debug, Clone, Copy)]
pub struct FixedSupport {
    pub node: usize,
    pub fix_x: bool,
    pub fix_y: bool,
    pub fix_z: bool,
}

impl FixedSupport {
    /// Clamps all 3 translational DOFs `(u_x = u_y = u_z = 0)` on `node`.
    pub const fn clamp_all(node: usize) -> Self {
        Self {
            node,
            fix_x: true,
            fix_y: true,
            fix_z: true,
        }
    }
}

/// Concentrated 3D nodal force applied to a mesh node (in Newtons).
#[derive(Debug, Clone, Copy)]
pub struct NodalForce {
    pub node: usize,
    pub force: DVec3,
}

/// Complete linear-static 3D finite element analysis solution.
#[derive(Debug, Clone)]
pub struct FeaStaticResult {
    pub displacements: Vec<DVec3>,
    /// Per-tetrahedron Cauchy stress `[σ_xx, σ_yy, σ_zz, τ_xy, τ_yz, τ_xz]` (in Pa).
    pub element_stresses: Vec<[f64; 6]>,
    /// Per-tetrahedron von Mises equivalent stress `σ_vm` (in Pa).
    pub element_von_mises: Vec<f64>,
    pub max_displacement: f64,
    pub max_von_mises: f64,
    pub strain_energy: f64,
    pub pcg_iterations: usize,
    pub converged: bool,
}

/// Fundamental structural vibration mode computed via Inverse Power Iteration on `K φ = ω² M φ`.
#[derive(Debug, Clone)]
pub struct ModalResult {
    pub fundamental_freq_hz: f64,
    pub eigenvalue_omega_sq: f64,
    pub mode_shape: Vec<DVec3>,
    pub iterations: usize,
}

/// Computes exact `TET4` shape-function gradients `∇N_i` (`i = 0..4`) and positive element volume `V`.
fn tet4_gradients_and_volume(pts: [DVec3; 4]) -> Option<([DVec3; 4], f64)> {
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

/// Builds the 6×12 `TET4` strain-displacement matrix `B` from shape-function gradients `∇N_i`.
fn tet4_b_matrix(grads: [DVec3; 4]) -> [[f64; 12]; 6] {
    let mut b = [[0.0; 12]; 6];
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

/// Computes `12×12` symmetric element stiffness matrix `K_e = V * B^T * D * B`.
fn tet4_element_stiffness(b: &[[f64; 12]; 6], d: &[[f64; 6]; 6], vol: f64) -> [[f64; 12]; 12] {
    // First compute DB = D * B (6 x 12)
    let mut db = [[0.0; 12]; 6];
    for r in 0..6 {
        for c in 0..12 {
            let mut sum = 0.0;
            for k in 0..6 {
                sum += d[r][k] * b[k][c];
            }
            db[r][c] = sum;
        }
    }
    // K_e = vol * B^T * DB
    let mut ke = [[0.0; 12]; 12];
    for i in 0..12 {
        for j in i..12 {
            let mut sum = 0.0;
            for r in 0..6 {
                sum += b[r][i] * db[r][j];
            }
            let val = vol * sum;
            ke[i][j] = val;
            ke[j][i] = val;
        }
    }
    ke
}

/// Computes von Mises equivalent stress `σ_vm` from Cauchy stress `[σ_x, σ_y, σ_z, τ_xy, τ_yz, τ_xz]`.
#[inline]
pub fn von_mises_stress(s: [f64; 6]) -> f64 {
    let dxy = s[0] - s[1];
    let dyz = s[1] - s[2];
    let dzx = s[2] - s[0];
    let shear = s[3] * s[3] + s[4] * s[4] + s[5] * s[5];
    (0.5 * (dxy * dxy + dyz * dyz + dzx * dzx) + 3.0 * shear)
        .max(0.0)
        .sqrt()
}

type AssembledFreeSystem = (CsrMatrix, Vec<Option<usize>>, Vec<f64>);

/// Assembles the reduced free-DOF global stiffness matrix `K_ff`, free-DOF map `dof_to_free`,
/// and lumped diagonal mass vector `m_diag` for `(mesh, material, supports)`.
fn assemble_free_system(
    mesh: &TetMesh,
    material: IsotropicMaterial,
    supports: &[FixedSupport],
) -> Result<AssembledFreeSystem, &'static str> {
    let n_nodes = mesh.nodes.len();
    let n_dofs = n_nodes * 3;
    if n_nodes < 4 || mesh.tets.is_empty() {
        return Err("empty tetrahedral mesh");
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
    let mut triplets = SparseTripletBuilder::with_capacity(n_free, mesh.tets.len() * 78);
    let mut m_diag = vec![0.0; n_free];

    for &[n0, n1, n2, n3] in &mesh.tets {
        let pts = [mesh.nodes[n0], mesh.nodes[n1], mesh.nodes[n2], mesh.nodes[n3]];
        let Some((grads, vol)) = tet4_gradients_and_volume(pts) else {
            continue;
        };
        let b = tet4_b_matrix(grads);
        let ke = tet4_element_stiffness(&b, &d_mat, vol);
        let elem_nodes = [n0, n1, n2, n3];
        let node_mass = material.density_kg_m3 * vol * 0.25;

        let mut local_free = [None; 12];
        for i in 0..4 {
            for axis in 0..3 {
                let g_dof = 3 * elem_nodes[i] + axis;
                let lf = dof_to_free[g_dof];
                local_free[3 * i + axis] = lf;
                if let Some(f_idx) = lf {
                    m_diag[f_idx] += node_mass;
                }
            }
        }

        for r in 0..12 {
            let Some(fr) = local_free[r] else {
                continue;
            };
            for c in r..12 {
                let Some(fc) = local_free[c] else {
                    continue;
                };
                triplets.add_symmetric(fr, fc, ke[r][c]);
            }
        }
    }

    Ok((triplets.build(), dof_to_free, m_diag))
}

/// Solves a 3D **Linear Static Structural Elasticity** problem (`K u = F`) on a `TET4` mesh
/// using exact static elimination of Dirichlet supports and `kernel-math`'s Incomplete Cholesky
/// `IC(0)` Preconditioned Conjugate Gradient solver (`solve_pcg_ic0`, with Skyline Cholesky fallback).
pub fn solve_linear_static(
    mesh: &TetMesh,
    material: IsotropicMaterial,
    supports: &[FixedSupport],
    forces: &[NodalForce],
) -> Result<FeaStaticResult, &'static str> {
    let (k_ff, dof_to_free, _m_diag) = assemble_free_system(mesh, material, supports)?;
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

    let pcg = k_ff.solve_pcg_ic0(&rhs, 1e-11, (n_free * 4).max(500))?;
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

    // Recover per-element Cauchy stress & von Mises equivalent stress
    let d_mat = material.constitutive_matrix_6x6();
    let mut element_stresses = Vec::with_capacity(mesh.tets.len());
    let mut element_von_mises = Vec::with_capacity(mesh.tets.len());
    let mut max_von_mises = 0.0_f64;

    for &[n0, n1, n2, n3] in &mesh.tets {
        let pts = [mesh.nodes[n0], mesh.nodes[n1], mesh.nodes[n2], mesh.nodes[n3]];
        let Some((grads, _vol)) = tet4_gradients_and_volume(pts) else {
            element_stresses.push([0.0; 6]);
            element_von_mises.push(0.0);
            continue;
        };
        let b = tet4_b_matrix(grads);
        let u_e = [
            displacements[n0].x,
            displacements[n0].y,
            displacements[n0].z,
            displacements[n1].x,
            displacements[n1].y,
            displacements[n1].z,
            displacements[n2].x,
            displacements[n2].y,
            displacements[n2].z,
            displacements[n3].x,
            displacements[n3].y,
            displacements[n3].z,
        ];
        let mut strain = [0.0; 6];
        for r in 0..6 {
            let mut sum = 0.0;
            for c in 0..12 {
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

/// Computes the fundamental (lowest) natural vibration frequency `f_1` (Hz) and mode shape of
/// a supported 3D solid via **Inverse Power Iteration** on the generalized eigenvalue problem
/// `K φ = ω² M φ` with lumped diagonal mass matrix `M`.
pub fn compute_fundamental_frequency_hz(
    mesh: &TetMesh,
    material: IsotropicMaterial,
    supports: &[FixedSupport],
    max_power_iters: usize,
) -> Result<ModalResult, &'static str> {
    let (k_ff, dof_to_free, m_diag) = assemble_free_system(mesh, material, supports)?;
    let n_free = k_ff.dim();
    let n_nodes = mesh.nodes.len();

    // Seed non-symmetric initial mode vector so bending & axial modes both have non-zero projection
    let mut v = vec![0.0; n_free];
    for (i, slot) in v.iter_mut().enumerate() {
        *slot = 1.0 + 0.13 * ((i % 7) as f64) - 0.07 * ((i % 5) as f64);
    }
    let m_norm = |x: &[f64]| -> f64 {
        x.iter()
            .zip(m_diag.iter())
            .map(|(&xi, &mi)| xi * mi * xi)
            .sum::<f64>()
            .max(1e-30)
            .sqrt()
    };
    let n0 = m_norm(&v);
    for x in &mut v {
        *x /= n0;
    }

    let mut omega_sq = 0.0_f64;
    let mut iters = 0usize;
    let mut rhs = vec![0.0; n_free];

    for iter in 1..=max_power_iters.max(5) {
        iters = iter;
        for i in 0..n_free {
            rhs[i] = m_diag[i] * v[i];
        }
        let pcg = k_ff.solve_pcg_ic0(&rhs, 1e-11, (n_free * 4).max(400))?;
        let w = if pcg.converged {
            pcg.solution
        } else {
            k_ff.solve_skyline_cholesky(&rhs)?
        };

        // Since K w = M v, Rayleigh quotient for w is (w^T K w) / (w^T M w) = (w^T M v) / (w^T M w)
        let w_m_v: f64 = w.iter().zip(rhs.iter()).map(|(&wi, &ri)| wi * ri).sum();
        let w_m_w: f64 = w
            .iter()
            .zip(m_diag.iter())
            .map(|(&wi, &mi)| wi * mi * wi)
            .sum::<f64>()
            .max(1e-30);
        let next_omega_sq = (w_m_v / w_m_w).max(0.0);

        let nw = w_m_w.sqrt();
        for i in 0..n_free {
            v[i] = w[i] / nw;
        }

        if iter > 2 && (next_omega_sq - omega_sq).abs() / next_omega_sq.max(1e-12) < 1e-7 {
            omega_sq = next_omega_sq;
            break;
        }
        omega_sq = next_omega_sq;
    }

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

    Ok(ModalResult {
        fundamental_freq_hz: omega_sq.sqrt() / TAU,
        eigenvalue_omega_sq: omega_sq,
        mode_shape,
        iterations: iters,
    })
}

/// Computes the lowest `num_modes` structural natural vibration modes (`K φ = ω² M φ`)
/// on a `TET4` tetrahedral mesh using M-orthogonalized deflated Inverse Power Iteration.
pub fn compute_tet4_modal_modes(
    mesh: &TetMesh,
    material: IsotropicMaterial,
    supports: &[FixedSupport],
    num_modes: usize,
    max_iters_per_mode: usize,
) -> Result<Vec<ModalResult>, &'static str> {
    let (k_ff, dof_to_free, m_diag) = assemble_free_system(mesh, material, supports)?;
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
        let mut v = vec![0.0; n_free];
        for (i, slot) in v.iter_mut().enumerate() {
            let phase = ((i + 1) * (mode_idx + 2)) as f64;
            *slot = (phase * 0.37).sin() + 0.25 * (phase * 0.71).cos();
        }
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
            let pcg = k_ff.solve_pcg_ic0(&rhs, 1e-11, (n_free * 4).max(400))?;
            let mut w = if pcg.converged {
                pcg.solution
            } else {
                k_ff.solve_skyline_cholesky(&rhs)?
            };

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
