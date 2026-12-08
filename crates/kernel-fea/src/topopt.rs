use kernel_math::{DVec3, IntervalBox3, SparseTripletBuilder};
use kernel_sdf::{SdfField, SdfMesh, extract_isosurface};

/// Parameters controlling **3D SIMP (Solid Isotropic Material with Penalization)** generative
/// topology optimization for minimum structural compliance subject to a volume constraint.
#[derive(Debug, Clone, Copy)]
pub struct SimpConfig {
    /// Target material volume fraction in `(0.05, 0.95)` (e.g., `0.40` = 40% mass retained).
    pub volume_fraction: f64,
    /// SIMP penalization exponent `p` (standard `3.0` drives densities cleanly toward `{0, 1}`).
    pub penalty: f64,
    /// Mesh-independence sensitivity convolution filter radius in voxel units (`>= 1.2`).
    pub filter_radius: f64,
    /// Maximum Optimality Criteria (OC) outer iterations.
    pub iterations: usize,
    /// Lower density floor (`e.g. 1e-3`) keeping global stiffness matrix strictly SPD.
    pub min_density: f64,
    /// OC move limit per iteration (`e.g. 0.20`).
    pub move_limit: f64,
    /// Poisson's ratio `ν` of the solid base material.
    pub poissons_ratio: f64,
    /// Young's modulus `E_0` of the solid base material (`Pa`).
    pub youngs_modulus_pa: f64,
}

impl Default for SimpConfig {
    fn default() -> Self {
        Self {
            volume_fraction: 0.40,
            penalty: 3.0,
            filter_radius: 1.5,
            iterations: 18,
            min_density: 1e-3,
            move_limit: 0.20,
            poissons_ratio: 0.30,
            youngs_modulus_pa: 1.0,
        }
    }
}

/// Result of a 3D SIMP generative topology optimization run on an `(nx × ny × nz)` HEX8 voxel domain.
#[derive(Debug, Clone)]
pub struct TopOptResult {
    pub nx: usize,
    pub ny: usize,
    pub nz: usize,
    pub domain_min: DVec3,
    pub domain_max: DVec3,
    /// Optimized per-voxel relative densities `x_e ∈ [min_density, 1.0]` in `(iz * ny + iy) * nx + ix` order.
    pub densities: Vec<f64>,
    /// Structural compliance `C = u^T K u` at iteration 0 (uniform `vol_frac` baseline).
    pub initial_compliance: f64,
    /// Final minimized structural compliance after SIMP iterations.
    pub final_compliance: f64,
    /// Compliance history per iteration.
    pub compliance_history: Vec<f64>,
    /// Final realized average volume fraction `mean(densities)`.
    pub realized_volume_fraction: f64,
}

impl TopOptResult {
    /// Wraps the optimized 3D voxel density field as a smooth trilinearly-interpolated
    /// [`SdfField`] (`iso_threshold - density(p)`) ready for `kernel-sdf` isosurface extraction.
    pub fn as_sdf_field(&self, iso_threshold: f64) -> DensityFieldSdf {
        DensityFieldSdf {
            nx: self.nx,
            ny: self.ny,
            nz: self.nz,
            domain_min: self.domain_min,
            domain_max: self.domain_max,
            densities: self.densities.clone(),
            iso_threshold: iso_threshold.clamp(0.05, 0.95),
        }
    }

    /// Extracts a smooth closed watertight organic 3D CAD surface mesh directly from the
    /// SIMP density field using `kernel-sdf`'s parallel Marching Tetrahedra extractor.
    pub fn extract_smooth_mesh(
        &self,
        iso_threshold: f64,
        res_x: usize,
        res_y: usize,
        res_z: usize,
    ) -> SdfMesh {
        let field = self.as_sdf_field(iso_threshold);
        let pad = (self.domain_max - self.domain_min) * 0.08;
        let bounds = IntervalBox3::from_points(&[self.domain_min - pad, self.domain_max + pad]);
        extract_isosurface(&field, bounds, res_x.max(4), res_y.max(4), res_z.max(4))
    }

    /// Extracts a closed organic 3D CAD mesh and applies volume-preserving **Taubin `λ/μ` low-pass
    /// fairing** (`λ = 0.50`, `μ = -0.53`, zero shrinkage!) with smooth area-weighted vertex normals,
    /// ideal for converting generative topology optimization results back into editable CAD geometry.
    pub fn extract_taubin_smoothed_mesh(
        &self,
        iso_threshold: f64,
        res_x: usize,
        res_y: usize,
        res_z: usize,
        smooth_iters: usize,
    ) -> SdfMesh {
        let mut mesh = self.extract_smooth_mesh(iso_threshold, res_x, res_y, res_z);
        let n = mesh.positions.len();
        if n == 0 || mesh.triangles.is_empty() || smooth_iters == 0 {
            return mesh;
        }

        let mut neighbors: Vec<Vec<usize>> = vec![Vec::new(); n];
        for &[a, b, c] in &mesh.triangles {
            let (ia, ib, ic) = (a as usize, b as usize, c as usize);
            if ia < n && ib < n && ic < n {
                for (u, v) in [(ia, ib), (ib, ic), (ic, ia)] {
                    if !neighbors[u].contains(&v) {
                        neighbors[u].push(v);
                    }
                    if !neighbors[v].contains(&u) {
                        neighbors[v].push(u);
                    }
                }
            }
        }

        let mut scratch = vec![DVec3::ZERO; n];
        let taubin_pass = |pos: &mut [DVec3], tmp: &mut [DVec3], factor: f64| {
            for i in 0..n {
                let nbrs = &neighbors[i];
                if nbrs.is_empty() {
                    tmp[i] = pos[i];
                    continue;
                }
                let avg = nbrs.iter().fold(DVec3::ZERO, |acc, &j| acc + pos[j])
                    / (nbrs.len() as f64);
                tmp[i] = pos[i] + (avg - pos[i]) * factor;
            }
            pos.copy_from_slice(tmp);
        };

        for _ in 0..smooth_iters.min(24) {
            taubin_pass(&mut mesh.positions, &mut scratch, 0.50);
            taubin_pass(&mut mesh.positions, &mut scratch, -0.53);
        }

        // Recompute smooth area-weighted vertex normals
        let mut normals = vec![DVec3::ZERO; n];
        for &[a, b, c] in &mesh.triangles {
            let (ia, ib, ic) = (a as usize, b as usize, c as usize);
            if ia < n && ib < n && ic < n {
                let fnrm = (mesh.positions[ib] - mesh.positions[ia])
                    .cross(mesh.positions[ic] - mesh.positions[ia]);
                normals[ia] += fnrm;
                normals[ib] += fnrm;
                normals[ic] += fnrm;
            }
        }
        for nrm in &mut normals {
            let len = nrm.length();
            *nrm = if len > 1e-12 { *nrm / len } else { DVec3::Z };
        }
        mesh.normals = normals;
        mesh
    }
}

/// Smooth trilinearly-interpolated implicit field derived from a 3D SIMP voxel density grid.
#[derive(Debug, Clone)]
pub struct DensityFieldSdf {
    pub nx: usize,
    pub ny: usize,
    pub nz: usize,
    pub domain_min: DVec3,
    pub domain_max: DVec3,
    pub densities: Vec<f64>,
    pub iso_threshold: f64,
}

impl DensityFieldSdf {
    fn sample_density(&self, ix: isize, iy: isize, iz: isize) -> f64 {
        if ix < 0
            || iy < 0
            || iz < 0
            || (ix as usize) >= self.nx
            || (iy as usize) >= self.ny
            || (iz as usize) >= self.nz
        {
            0.0
        } else {
            self.densities[(iz as usize * self.ny + iy as usize) * self.nx + ix as usize]
        }
    }
}

impl SdfField for DensityFieldSdf {
    fn eval(&self, p: DVec3) -> f64 {
        let size = self.domain_max - self.domain_min;
        let fx = (p.x - self.domain_min.x) / size.x.max(1e-12) * (self.nx as f64) - 0.5;
        let fy = (p.y - self.domain_min.y) / size.y.max(1e-12) * (self.ny as f64) - 0.5;
        let fz = (p.z - self.domain_min.z) / size.z.max(1e-12) * (self.nz as f64) - 0.5;

        let ix = fx.floor() as isize;
        let iy = fy.floor() as isize;
        let iz = fz.floor() as isize;
        let tx = fx - (ix as f64);
        let ty = fy - (iy as f64);
        let tz = fz - (iz as f64);

        let c000 = self.sample_density(ix, iy, iz);
        let c100 = self.sample_density(ix + 1, iy, iz);
        let c010 = self.sample_density(ix, iy + 1, iz);
        let c110 = self.sample_density(ix + 1, iy + 1, iz);
        let c001 = self.sample_density(ix, iy, iz + 1);
        let c101 = self.sample_density(ix + 1, iy, iz + 1);
        let c011 = self.sample_density(ix, iy + 1, iz + 1);
        let c111 = self.sample_density(ix + 1, iy + 1, iz + 1);

        let c00 = c000 * (1.0 - tx) + c100 * tx;
        let c10 = c010 * (1.0 - tx) + c110 * tx;
        let c01 = c001 * (1.0 - tx) + c101 * tx;
        let c11 = c011 * (1.0 - tx) + c111 * tx;
        let c0 = c00 * (1.0 - ty) + c10 * ty;
        let c1 = c01 * (1.0 - ty) + c11 * ty;
        let density = c0 * (1.0 - tz) + c1 * tz;

        self.iso_threshold - density
    }
}

/// Precomputes the exact 24×24 stiffness matrix `K_0` of an axis-aligned 8-node trilinear brick
/// (`HEX8`) with dimensions `(hx, hy, hz)` and unit Young's modulus `E = 1.0` using exact
/// `2×2×2` Gauss quadrature!
fn hex8_unit_stiffness(hx: f64, hy: f64, hz: f64, nu: f64) -> [[f64; 24]; 24] {
    let c = 1.0 / ((1.0 + nu) * (1.0 - 2.0 * nu));
    let diag = c * (1.0 - nu);
    let off = c * nu;
    let shear = c * 0.5 * (1.0 - 2.0 * nu);
    let d_mat = [
        [diag, off, off, 0.0, 0.0, 0.0],
        [off, diag, off, 0.0, 0.0, 0.0],
        [off, off, diag, 0.0, 0.0, 0.0],
        [0.0, 0.0, 0.0, shear, 0.0, 0.0],
        [0.0, 0.0, 0.0, 0.0, shear, 0.0],
        [0.0, 0.0, 0.0, 0.0, 0.0, shear],
    ];

    // Local node signs (xi_i, eta_i, zeta_i) in {-1, +1}
    const SIGNS: [[f64; 3]; 8] = [
        [-1.0, -1.0, -1.0],
        [1.0, -1.0, -1.0],
        [1.0, 1.0, -1.0],
        [-1.0, 1.0, -1.0],
        [-1.0, -1.0, 1.0],
        [1.0, -1.0, 1.0],
        [1.0, 1.0, 1.0],
        [-1.0, 1.0, 1.0],
    ];

    let gp = 1.0 / 3.0_f64.sqrt();
    let jac_det = (hx * hy * hz) * 0.125;
    let inv_hx2 = 2.0 / hx;
    let inv_hy2 = 2.0 / hy;
    let inv_hz2 = 2.0 / hz;

    let mut ke = [[0.0; 24]; 24];
    for &xi in &[-gp, gp] {
        for &eta in &[-gp, gp] {
            for &zeta in &[-gp, gp] {
                let mut b = [[0.0; 24]; 6];
                for (i, &[sx, sy, sz]) in SIGNS.iter().enumerate() {
                    let dnx = 0.125 * sx * (1.0 + sy * eta) * (1.0 + sz * zeta) * inv_hx2;
                    let dny = 0.125 * sy * (1.0 + sx * xi) * (1.0 + sz * zeta) * inv_hy2;
                    let dnz = 0.125 * sz * (1.0 + sx * xi) * (1.0 + sy * eta) * inv_hz2;
                    let col = 3 * i;
                    b[0][col] = dnx;
                    b[1][col + 1] = dny;
                    b[2][col + 2] = dnz;
                    b[3][col] = dny;
                    b[3][col + 1] = dnx;
                    b[4][col + 1] = dnz;
                    b[4][col + 2] = dny;
                    b[5][col] = dnz;
                    b[5][col + 2] = dnx;
                }

                let mut db = [[0.0; 24]; 6];
                for r in 0..6 {
                    for col in 0..24 {
                        let mut s = 0.0;
                        for k in 0..6 {
                            s += d_mat[r][k] * b[k][col];
                        }
                        db[r][col] = s;
                    }
                }
                for r in 0..24 {
                    for col in r..24 {
                        let mut s = 0.0;
                        for k in 0..6 {
                            s += b[k][r] * db[k][col];
                        }
                        ke[r][col] += jac_det * s;
                    }
                }
            }
        }
    }
    for r in 0..24 {
        for col in 0..r {
            ke[r][col] = ke[col][r];
        }
    }
    ke
}

/// Runs **3D SIMP Generative Topology Optimization** on an `(nx × ny × nz)` brick grid spanning
/// `[domain_min, domain_max]`, minimizing structural compliance `C = u^T K u` subject to
/// `mean(x) <= cfg.volume_fraction`, with mesh-independence sensitivity filtering and Optimality
/// Criteria (OC) Lagrange-multiplier bisection!
///
/// - `fixed_node_pred(ix, iy, iz)` clamps all 3 DOFs of matching grid nodes (`0..=nx, 0..=ny, 0..=nz`),
/// - `node_force_fn(ix, iy, iz)` returns an optional 3D force vector applied to grid node `(ix, iy, iz)`.
#[allow(clippy::too_many_arguments)]
pub fn run_simp_topology_optimization<FS, FF>(
    nx: usize,
    ny: usize,
    nz: usize,
    domain_min: DVec3,
    domain_max: DVec3,
    fixed_node_pred: FS,
    node_force_fn: FF,
    cfg: SimpConfig,
) -> Result<TopOptResult, &'static str>
where
    FS: Fn(usize, usize, usize) -> bool,
    FF: Fn(usize, usize, usize) -> Option<DVec3>,
{
    let nx = nx.max(2);
    let ny = ny.max(2);
    let nz = nz.max(2);
    let sx = nx + 1;
    let sy = ny + 1;
    let sz = nz + 1;
    let n_nodes = sx * sy * sz;
    let n_elems = nx * ny * nz;

    let size = domain_max - domain_min;
    let hx = size.x / (nx as f64);
    let hy = size.y / (ny as f64);
    let hz = size.z / (nz as f64);
    if hx <= 1e-9 || hy <= 1e-9 || hz <= 1e-9 {
        return Err("degenerate topology optimization domain");
    }

    let node_id = |ix: usize, iy: usize, iz: usize| -> usize { (iz * sy + iy) * sx + ix };

    // Identify free vs fixed DOFs and external force vector
    let mut dof_to_free = vec![None; n_nodes * 3];
    let mut n_free = 0usize;
    let mut full_force = vec![0.0; n_nodes * 3];

    for iz in 0..sz {
        for iy in 0..sy {
            for ix in 0..sx {
                let nid = node_id(ix, iy, iz);
                let fixed = fixed_node_pred(ix, iy, iz);
                if !fixed {
                    for axis in 0..3 {
                        dof_to_free[3 * nid + axis] = Some(n_free);
                        n_free += 1;
                    }
                }
                if let Some(f) = node_force_fn(ix, iy, iz) {
                    full_force[3 * nid] += f.x;
                    full_force[3 * nid + 1] += f.y;
                    full_force[3 * nid + 2] += f.z;
                }
            }
        }
    }
    if n_free == 0 {
        return Err("no free DOFs in topology optimization");
    }
    let mut rhs = vec![0.0; n_free];
    for (g_dof, &val) in full_force.iter().enumerate() {
        if let Some(f_dof) = dof_to_free[g_dof] {
            rhs[f_dof] = val;
        }
    }

    // Precompute single unit-modulus HEX8 stiffness matrix + per-element free-DOF tables
    let ke0 = hex8_unit_stiffness(hx, hy, hz, cfg.poissons_ratio.clamp(0.0, 0.49));
    let mut elem_free_dofs: Vec<[Option<usize>; 24]> = Vec::with_capacity(n_elems);
    for iz in 0..nz {
        for iy in 0..ny {
            for ix in 0..nx {
                let corner_nodes = [
                    node_id(ix, iy, iz),
                    node_id(ix + 1, iy, iz),
                    node_id(ix + 1, iy + 1, iz),
                    node_id(ix, iy + 1, iz),
                    node_id(ix, iy, iz + 1),
                    node_id(ix + 1, iy, iz + 1),
                    node_id(ix + 1, iy + 1, iz + 1),
                    node_id(ix, iy + 1, iz + 1),
                ];
                let mut edofs = [None; 24];
                for (ci, &cn) in corner_nodes.iter().enumerate() {
                    for axis in 0..3 {
                        edofs[3 * ci + axis] = dof_to_free[3 * cn + axis];
                    }
                }
                elem_free_dofs.push(edofs);
            }
        }
    }

    // Precompute sensitivity convolution filter neighborhoods (O(N * r^3))
    let r_min = cfg.filter_radius.max(1.0);
    let r_ceil = r_min.ceil() as isize;
    let mut filter_neighbors: Vec<Vec<(usize, f64)>> = Vec::with_capacity(n_elems);
    let mut filter_weight_sums = vec![0.0; n_elems];
    for iz in 0..nz {
        for iy in 0..ny {
            for ix in 0..nx {
                let e_idx = (iz * ny + iy) * nx + ix;
                let mut nbrs = Vec::new();
                let mut w_sum = 0.0;
                for dz in -r_ceil..=r_ceil {
                    let jz = iz as isize + dz;
                    if jz < 0 || (jz as usize) >= nz {
                        continue;
                    }
                    for dy in -r_ceil..=r_ceil {
                        let jy = iy as isize + dy;
                        if jy < 0 || (jy as usize) >= ny {
                            continue;
                        }
                        for dx in -r_ceil..=r_ceil {
                            let jx = ix as isize + dx;
                            if jx < 0 || (jx as usize) >= nx {
                                continue;
                            }
                            let dist = ((dx * dx + dy * dy + dz * dz) as f64).sqrt();
                            let w = r_min - dist;
                            if w > 0.0 {
                                let n_idx = (jz as usize * ny + jy as usize) * nx + jx as usize;
                                nbrs.push((n_idx, w));
                                w_sum += w;
                            }
                        }
                    }
                }
                filter_weight_sums[e_idx] = w_sum.max(1e-12);
                filter_neighbors.push(nbrs);
            }
        }
    }

    let vf = cfg.volume_fraction.clamp(0.08, 0.95);
    let x_min = cfg.min_density.clamp(1e-5, 0.05);
    let e_min = cfg.youngs_modulus_pa * 1e-6;
    let e_span = cfg.youngs_modulus_pa - e_min;
    let penal = cfg.penalty.max(1.0);
    let move_lim = cfg.move_limit.clamp(0.05, 0.5);

    let mut x = vec![vf; n_elems];
    let mut compliance_history = Vec::with_capacity(cfg.iterations + 1);
    let mut dc = vec![0.0; n_elems];
    let mut dc_filt = vec![0.0; n_elems];
    let mut x_next = vec![vf; n_elems];

    for iter in 0..=cfg.iterations.max(1) {
        // 1. Assemble global stiffness K(x) = sum_e E(x_e) * K_0
        let mut triplets = SparseTripletBuilder::with_capacity(n_free, n_elems * 300);
        for e in 0..n_elems {
            let e_eff = e_min + x[e].powf(penal) * e_span;
            let edofs = &elem_free_dofs[e];
            for r in 0..24 {
                let Some(fr) = edofs[r] else {
                    continue;
                };
                for c in r..24 {
                    let Some(fc) = edofs[c] else {
                        continue;
                    };
                    triplets.add_symmetric(fr, fc, e_eff * ke0[r][c]);
                }
            }
        }
        let k_mat = triplets.build();
        let pcg = k_mat.solve_pcg_ic0(&rhs, 1e-8, (n_free * 3).max(400))?;
        let u = if pcg.converged {
            pcg.solution
        } else {
            k_mat.solve_skyline_cholesky(&rhs).unwrap_or(pcg.solution)
        };

        // 2. Compute exact compliance C = u^T K u and per-element sensitivities dc/dx_e
        let mut compliance = 0.0;
        for e in 0..n_elems {
            let edofs = &elem_free_dofs[e];
            let mut ue = [0.0; 24];
            for k in 0..24 {
                if let Some(fd) = edofs[k] {
                    ue[k] = u[fd];
                }
            }
            let mut ue_k0_ue = 0.0;
            for r in 0..24 {
                let mut row_s = 0.0;
                for c in 0..24 {
                    row_s += ke0[r][c] * ue[c];
                }
                ue_k0_ue += ue[r] * row_s;
            }
            let e_eff = e_min + x[e].powf(penal) * e_span;
            compliance += e_eff * ue_k0_ue;
            dc[e] = -penal * x[e].powf(penal - 1.0) * e_span * ue_k0_ue;
        }
        compliance_history.push(compliance);

        if iter == cfg.iterations.max(1) {
            break;
        }

        // 3. Sigmund mesh-independence sensitivity filter: dc_f[e] = (sum H_ef x_f dc_f) / (x_e * sum H_ef)
        for e in 0..n_elems {
            let mut num = 0.0;
            for &(nbr, w) in &filter_neighbors[e] {
                num += w * x[nbr] * dc[nbr];
            }
            dc_filt[e] = num / (x[e].max(1e-4) * filter_weight_sums[e]);
        }

        // 4. Optimality Criteria (OC) update with exact bisection for volume fraction target
        let mut l1 = 0.0_f64;
        let mut l2 = 1.0e12_f64;
        while (l2 - l1) / (l1 + l2).max(1e-12) > 1e-6 {
            let lmid = 0.5 * (l1 + l2);
            let mut v_sum = 0.0;
            for e in 0..n_elems {
                let be = (-dc_filt[e] / lmid).max(0.0).sqrt();
                let cand = (x[e] * be)
                    .clamp((x[e] - move_lim).max(x_min), (x[e] + move_lim).min(1.0));
                x_next[e] = cand;
                v_sum += cand;
            }
            if v_sum / (n_elems as f64) > vf {
                l1 = lmid;
            } else {
                l2 = lmid;
            }
        }
        x.copy_from_slice(&x_next);
    }

    let initial_compliance = compliance_history[0];
    let final_compliance = *compliance_history.last().unwrap();
    let realized_volume_fraction = x.iter().sum::<f64>() / (n_elems as f64);

    Ok(TopOptResult {
        nx,
        ny,
        nz,
        domain_min,
        domain_max,
        densities: x,
        initial_compliance,
        final_compliance,
        compliance_history,
        realized_volume_fraction,
    })
}
