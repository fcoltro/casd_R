use kernel_math::{DVec3, SparseTripletBuilder, orient_3d};

use crate::material::IsotropicMaterial;
use crate::solver::{FeaStaticResult, FixedSupport, NodalForce, von_mises_stress};
use crate::tetmesh::TetMesh;

/// Isotropic thermal & thermo-elastic material parameters in consistent SI units (`W/(m·K)`, `1/K`, `K`).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct ThermalMaterial {
    pub name: &'static str,
    /// Thermal conductivity `k` (`W / (m · K)`).
    pub conductivity_w_mk: f64,
    /// Linear coefficient of thermal expansion `α` (`1 / K`).
    pub thermal_expansion_per_k: f64,
    /// Stress-free reference temperature `T_ref` (`K`, e.g., `293.15` = 20°C).
    pub reference_temp_k: f64,
}

impl ThermalMaterial {
    pub const STRUCTURAL_STEEL: Self = Self {
        name: "Structural Steel",
        conductivity_w_mk: 50.0,
        thermal_expansion_per_k: 12.0e-6,
        reference_temp_k: 293.15,
    };

    pub const ALUMINUM_6061: Self = Self {
        name: "Aluminum 6061-T6",
        conductivity_w_mk: 167.0,
        thermal_expansion_per_k: 23.6e-6,
        reference_temp_k: 293.15,
    };

    pub const COPPER: Self = Self {
        name: "Pure Copper",
        conductivity_w_mk: 401.0,
        thermal_expansion_per_k: 16.5e-6,
        reference_temp_k: 293.15,
    };
}

/// Prescribed nodal Dirichlet temperature boundary condition (`T = temp_k`).
#[derive(Debug, Clone, Copy)]
pub struct FixedTemperature {
    pub node: usize,
    pub temp_k: f64,
}

/// Solution of 3D steady-state Fourier heat conduction (`-k ∇²T = q`).
#[derive(Debug, Clone)]
pub struct ThermalResult {
    pub temperatures_k: Vec<f64>,
    /// Per-tetrahedron heat flux vector `q_vec = -k ∇T` (`W/m²`).
    pub element_heat_flux: Vec<DVec3>,
    pub min_temp_k: f64,
    pub max_temp_k: f64,
    pub converged: bool,
}

fn tet4_grads_vol(pts: [DVec3; 4]) -> Option<([DVec3; 4], f64)> {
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

/// Solves 3D **Steady-State Heat Conduction** (`-k ∇²T = volumetric_heat_w_m3`) on a `TET4` mesh
/// with exact non-homogeneous Dirichlet temperature lifting and `IC(0)`-PCG / Skyline Cholesky!
pub fn solve_steady_state_thermal(
    mesh: &TetMesh,
    tmat: ThermalMaterial,
    fixed_temps: &[FixedTemperature],
    volumetric_heat_w_m3: f64,
) -> Result<ThermalResult, &'static str> {
    let n_nodes = mesh.nodes.len();
    if n_nodes < 4 || mesh.tets.is_empty() {
        return Err("empty mesh");
    }

    let mut fixed_val: Vec<Option<f64>> = vec![None; n_nodes];
    for ft in fixed_temps {
        if ft.node < n_nodes {
            fixed_val[ft.node] = Some(ft.temp_k);
        }
    }

    let mut node_to_free: Vec<Option<usize>> = vec![None; n_nodes];
    let mut n_free = 0usize;
    for i in 0..n_nodes {
        if fixed_val[i].is_none() {
            node_to_free[i] = Some(n_free);
            n_free += 1;
        }
    }

    let mut temps = vec![tmat.reference_temp_k; n_nodes];
    for i in 0..n_nodes {
        if let Some(t) = fixed_val[i] {
            temps[i] = t;
        }
    }

    let mut converged = true;
    if n_free > 0 {
        let mut triplets = SparseTripletBuilder::with_capacity(n_free, mesh.tets.len() * 16);
        let mut rhs = vec![0.0; n_free];

        for &[n0, n1, n2, n3] in &mesh.tets {
            let pts = [mesh.nodes[n0], mesh.nodes[n1], mesh.nodes[n2], mesh.nodes[n3]];
            let Some((grads, vol)) = tet4_grads_vol(pts) else {
                continue;
            };
            let elem = [n0, n1, n2, n3];
            let q_node = volumetric_heat_w_m3 * vol * 0.25;

            for i in 0..4 {
                let Some(fi) = node_to_free[elem[i]] else {
                    continue;
                };
                rhs[fi] += q_node;
                for j in 0..4 {
                    let kij = tmat.conductivity_w_mk * vol * grads[i].dot(grads[j]);
                    if let Some(fj) = node_to_free[elem[j]] {
                        if fj >= fi {
                            triplets.add_symmetric(fi, fj, kij);
                        }
                    } else if let Some(t_fixed) = fixed_val[elem[j]] {
                        // Exact Dirichlet lifting: move known boundary column to RHS
                        rhs[fi] -= kij * t_fixed;
                    }
                }
            }
        }

        let k_mat = triplets.build();
        let pcg = k_mat.solve_pcg_ic0(&rhs, 1e-12, (n_free * 4).max(400))?;
        let t_free = if pcg.converged {
            pcg.solution
        } else if let Ok(exact) = k_mat.solve_skyline_cholesky(&rhs) {
            exact
        } else {
            converged = false;
            pcg.solution
        };
        for i in 0..n_nodes {
            if let Some(fi) = node_to_free[i] {
                temps[i] = t_free[fi];
            }
        }
    }

    let mut element_heat_flux = Vec::with_capacity(mesh.tets.len());
    for &[n0, n1, n2, n3] in &mesh.tets {
        let pts = [mesh.nodes[n0], mesh.nodes[n1], mesh.nodes[n2], mesh.nodes[n3]];
        if let Some((grads, _)) = tet4_grads_vol(pts) {
            let grad_t = grads[0] * temps[n0]
                + grads[1] * temps[n1]
                + grads[2] * temps[n2]
                + grads[3] * temps[n3];
            element_heat_flux.push(-grad_t * tmat.conductivity_w_mk);
        } else {
            element_heat_flux.push(DVec3::ZERO);
        }
    }

    let min_temp_k = temps.iter().copied().fold(f64::INFINITY, f64::min);
    let max_temp_k = temps.iter().copied().fold(f64::NEG_INFINITY, f64::max);

    Ok(ThermalResult {
        temperatures_k: temps,
        element_heat_flux,
        min_temp_k,
        max_temp_k,
        converged,
    })
}

/// Solves coupled **3D Thermo-Mechanical Linear Elasticity** (`K u = F_mech + F_thermal`) on a
/// `TET4` mesh given nodal temperatures `temps_k`, computing exact consistent thermal expansion
/// loads `f_th = ∫ B^T D ε_th dV` (`ε_th = α (T - T_ref) [1,1,1,0,0,0]^T`) and exact thermo-elastic
/// Cauchy stress `σ = D (ε_total - ε_th)` & von Mises stress!
pub fn solve_thermo_mechanical_static(
    mesh: &TetMesh,
    mat: IsotropicMaterial,
    tmat: ThermalMaterial,
    temps_k: &[f64],
    supports: &[FixedSupport],
    mech_forces: &[NodalForce],
) -> Result<FeaStaticResult, &'static str> {
    let n_nodes = mesh.nodes.len();
    if temps_k.len() != n_nodes {
        return Err("temperature vector length mismatch");
    }

    let n_dofs = n_nodes * 3;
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

    let d_mat = mat.constitutive_matrix_6x6();
    let mut displacements = vec![DVec3::ZERO; n_nodes];
    let mut max_displacement = 0.0_f64;
    let mut strain_energy = 0.0_f64;
    let mut converged = true;
    let mut pcg_iterations = 0usize;

    if n_free > 0 {
        let mut triplets = SparseTripletBuilder::with_capacity(n_free, mesh.tets.len() * 78);
        let mut rhs = vec![0.0; n_free];

        for f in mech_forces {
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

        for &[n0, n1, n2, n3] in &mesh.tets {
            let pts = [mesh.nodes[n0], mesh.nodes[n1], mesh.nodes[n2], mesh.nodes[n3]];
            let Some((grads, vol)) = tet4_grads_vol(pts) else {
                continue;
            };
            let elem = [n0, n1, n2, n3];
            let avg_dt = 0.25 * (temps_k[n0] + temps_k[n1] + temps_k[n2] + temps_k[n3])
                - tmat.reference_temp_k;
            let eps_th = tmat.thermal_expansion_per_k * avg_dt;

            // Build 6x12 B matrix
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

            // D * eps_th = [s_th, s_th, s_th, 0, 0, 0]
            let s_th = (d_mat[0][0] + d_mat[0][1] + d_mat[0][2]) * eps_th;
            let mut local_free = [None; 12];
            for i in 0..4 {
                for axis in 0..3 {
                    local_free[3 * i + axis] = dof_to_free[3 * elem[i] + axis];
                }
            }

            // Consistent thermal force: f_th[r] = vol * (b[0][r] + b[1][r] + b[2][r]) * s_th
            for r in 0..12 {
                if let Some(fr) = local_free[r] {
                    rhs[fr] += vol * (b[0][r] + b[1][r] + b[2][r]) * s_th;
                }
            }

            // Element stiffness K_e = vol * B^T * D * B
            let mut db = [[0.0; 12]; 6];
            for r in 0..6 {
                for c in 0..12 {
                    let mut s = 0.0;
                    for k in 0..6 {
                        s += d_mat[r][k] * b[k][c];
                    }
                    db[r][c] = s;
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
                    let mut s = 0.0;
                    for k in 0..6 {
                        s += b[k][r] * db[k][c];
                    }
                    triplets.add_symmetric(fr, fc, vol * s);
                }
            }
        }

        let k_ff = triplets.build();
        let pcg = k_ff.solve_pcg_ic0(&rhs, 1e-11, (n_free * 4).max(500))?;
        pcg_iterations = pcg.iterations;
        let u_free = if pcg.converged {
            pcg.solution
        } else if let Ok(exact) = k_ff.solve_skyline_cholesky(&rhs) {
            exact
        } else {
            converged = false;
            pcg.solution
        };
        strain_energy = 0.5
            * u_free
                .iter()
                .zip(rhs.iter())
                .map(|(&u, &f)| u * f)
                .sum::<f64>();

        for (i, disp) in displacements.iter_mut().enumerate() {
            let ux = dof_to_free[3 * i].map(|k| u_free[k]).unwrap_or(0.0);
            let uy = dof_to_free[3 * i + 1].map(|k| u_free[k]).unwrap_or(0.0);
            let uz = dof_to_free[3 * i + 2].map(|k| u_free[k]).unwrap_or(0.0);
            *disp = DVec3::new(ux, uy, uz);
            max_displacement = max_displacement.max(disp.length());
        }
    }

    // Exact thermo-elastic stress recovery: σ = D * (ε_total - ε_th)
    let mut element_stresses = Vec::with_capacity(mesh.tets.len());
    let mut element_von_mises = Vec::with_capacity(mesh.tets.len());
    let mut max_von_mises = 0.0_f64;

    for &[n0, n1, n2, n3] in &mesh.tets {
        let pts = [mesh.nodes[n0], mesh.nodes[n1], mesh.nodes[n2], mesh.nodes[n3]];
        let Some((grads, _)) = tet4_grads_vol(pts) else {
            element_stresses.push([0.0; 6]);
            element_von_mises.push(0.0);
            continue;
        };
        let avg_dt = 0.25 * (temps_k[n0] + temps_k[n1] + temps_k[n2] + temps_k[n3])
            - tmat.reference_temp_k;
        let eps_th = tmat.thermal_expansion_per_k * avg_dt;

        let u_nodes = [
            displacements[n0],
            displacements[n1],
            displacements[n2],
            displacements[n3],
        ];
        let mut exx = 0.0;
        let mut eyy = 0.0;
        let mut ezz = 0.0;
        let mut gxy = 0.0;
        let mut gyz = 0.0;
        let mut gxz = 0.0;
        for i in 0..4 {
            let g = grads[i];
            let u = u_nodes[i];
            exx += g.x * u.x;
            eyy += g.y * u.y;
            ezz += g.z * u.z;
            gxy += g.y * u.x + g.x * u.y;
            gyz += g.z * u.y + g.y * u.z;
            gxz += g.z * u.x + g.x * u.z;
        }
        let mech_strain = [exx - eps_th, eyy - eps_th, ezz - eps_th, gxy, gyz, gxz];
        let mut stress = [0.0; 6];
        for r in 0..6 {
            let mut sum = 0.0;
            for c in 0..6 {
                sum += d_mat[r][c] * mech_strain[c];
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
