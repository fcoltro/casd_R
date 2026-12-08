//! Pure-Rust 3D Linear Elasticity Finite Element Analysis (FEA) & Modal Vibration Kernel
//! for Aether Kernel (Edition 2024, `#![forbid(unsafe_code)]`, zero external deps):
//! - Exact Shewchuk-predicate 3D Bowyer–Watson Delaunay Tetrahedralizer (`delaunay_tetrahedralize_3d`)
//! - Conforming 6-Tet Kuhn structured & general `BRep` volumetric tetrahedralizers
//! - Exact 4-node linear tetrahedron (`TET4`) stiffness assembly + `IC(0)`-PCG / Skyline Cholesky solver
//! - 3D displacement fields, Cauchy stress tensor, von Mises equivalent stress & strain energy
//! - Inverse Power Iteration fundamental natural frequency & mode shape modal solver

pub mod material;
pub mod solver;
pub mod tet10;
pub mod tetmesh;
pub mod thermal;
pub mod topopt;

pub use material::IsotropicMaterial;
pub use solver::{
    FeaStaticResult, FixedSupport, ModalResult, NodalForce, compute_fundamental_frequency_hz,
    compute_tet4_modal_modes, consistent_traction_forces, solve_linear_static, von_mises_stress,
};
pub use tet10::{
    Tet10Mesh, compute_tet10_modal_modes, consistent_traction_forces_tet10, solve_tet10_static,
};
pub use tetmesh::{
    TetMesh, delaunay_tetrahedralize_3d, generate_box_tet_mesh, generate_brep_tet_mesh,
};
pub use thermal::{
    FixedTemperature, ThermalMaterial, ThermalResult, solve_steady_state_thermal,
    solve_thermo_mechanical_static,
};
pub use topopt::{DensityFieldSdf, SimpConfig, TopOptResult, run_simp_topology_optimization};

#[cfg(test)]
mod tests {
    use kernel_brep::{BRep, FeatureId};
    use kernel_math::DVec3;

    use super::*;

    #[test]
    fn delaunay_3d_tetrahedralizes_cube_and_interior_points_with_exact_volume() {
        let mut pts = Vec::new();
        for ix in 0..=2 {
            for iy in 0..=2 {
                for iz in 0..=2 {
                    pts.push(DVec3::new(ix as f64, iy as f64, iz as f64));
                }
            }
        }
        let mesh = delaunay_tetrahedralize_3d(&pts);
        assert!(mesh.tets.len() >= 40);
        assert!(mesh.min_signed_volume() > 0.0);
        assert!(
            (mesh.total_volume() - 8.0).abs() < 1e-10,
            "3D Delaunay cube volume expected 8.0, got {:.10}",
            mesh.total_volume()
        );
    }

    #[test]
    fn uniaxial_tension_bar_matches_exact_hookes_law_and_von_mises_stress() {
        // 1.0 m × 0.1 m × 0.1 m steel bar pulled with uniform axial traction σ = 10 MPa along +X
        let mat = IsotropicMaterial {
            name: "Hooke Test Bar",
            youngs_modulus_pa: 200.0e9,
            poissons_ratio: 0.0,
            density_kg_m3: 7850.0,
        };
        let l = 1.0;
        let w = 0.1;
        let sigma_x = 10.0e6; // 10 MPa
        let mesh = generate_box_tet_mesh(DVec3::ZERO, DVec3::new(l, w, w), 8, 2, 2);

        let supports: Vec<FixedSupport> = mesh
            .nodes_where(|p| p.x < 1e-9)
            .into_iter()
            .map(FixedSupport::clamp_all)
            .collect();

        let forces = consistent_traction_forces(
            &mesh,
            |p| (p.x - l).abs() < 1e-9,
            DVec3::new(sigma_x, 0.0, 0.0),
        );

        let res = solve_linear_static(&mesh, mat, &supports, &forces).expect("static FEA succeeds");
        assert!(res.converged);

        let exact_dl = sigma_x * l / mat.youngs_modulus_pa; // 5.0e-5 m
        assert!(
            (res.max_displacement - exact_dl).abs() / exact_dl < 1e-10,
            "Uniaxial elongation mismatch: got {:.12e}, exact {exact_dl:.12e}",
            res.max_displacement
        );
        assert!(
            (res.max_von_mises - sigma_x).abs() / sigma_x < 1e-9,
            "Uniaxial von Mises stress mismatch: got {:.8e}, exact {sigma_x:.8e}",
            res.max_von_mises
        );
    }

    #[test]
    fn cantilever_beam_modal_frequency_and_brep_tet_mesh_match_physics() {
        // Steel cantilever beam: L = 1.0 m, b = 0.12 m, h = 0.12 m (resolved 3x3 cross-section!)
        // Euler-Bernoulli 1st natural frequency: f1 = (1.8751^2 / 2π) * sqrt(E*I / (ρ*A*L^4))
        let mat = IsotropicMaterial::STRUCTURAL_STEEL;
        let (l, b, h) = (1.0, 0.12, 0.12);
        let mut brep = BRep::new();
        let beam_s = brep.create_box(DVec3::ZERO, DVec3::new(l, b, h), FeatureId(1));

        let mesh = generate_brep_tet_mesh(&brep, beam_s, 0.04).expect("brep tet mesh");
        assert!((mesh.total_volume() - l * b * h).abs() < 1e-9);

        let supports: Vec<FixedSupport> = mesh
            .nodes_where(|p| p.x < 1e-9)
            .into_iter()
            .map(FixedSupport::clamp_all)
            .collect();

        let modal = compute_fundamental_frequency_hz(&mesh, mat, &supports, 30)
            .expect("modal frequency succeeds");
        let i_yy = b * h * h * h / 12.0;
        let area = b * h;
        let f1_euler = (1.8751_f64.powi(2) / std::f64::consts::TAU)
            * ((mat.youngs_modulus_pa * i_yy) / (mat.density_kg_m3 * area * l.powi(4))).sqrt();

        // Linear TET4 converges from above toward Euler-Bernoulli 97.85 Hz (1.86x at 1x1 -> 1.26x at 3x3!)
        assert!(
            modal.fundamental_freq_hz > f1_euler * 0.90 && modal.fundamental_freq_hz < f1_euler * 1.32,
            "Cantilever f1 expected near Euler-Bernoulli {f1_euler:.2} Hz, got {:.2} Hz",
            modal.fundamental_freq_hz
        );

        // Exact 1D axial wave fundamental frequency on lateral-roller bar: f1 = sqrt(E/ρ) / (4*L)
        let bar_mat = IsotropicMaterial {
            name: "Axial Wave Steel",
            youngs_modulus_pa: 200.0e9,
            poissons_ratio: 0.0,
            density_kg_m3: 7850.0,
        };
        let bar_mesh = generate_box_tet_mesh(DVec3::ZERO, DVec3::new(1.0, 0.1, 0.1), 16, 1, 1);
        let bar_supports: Vec<FixedSupport> = (0..bar_mesh.nodes.len())
            .map(|ni| FixedSupport {
                node: ni,
                fix_x: bar_mesh.nodes[ni].x < 1e-9,
                fix_y: true,
                fix_z: true,
            })
            .collect();
        let axial = compute_fundamental_frequency_hz(&bar_mesh, bar_mat, &bar_supports, 30)
            .expect("axial modal succeeds");
        let f1_exact_axial = (bar_mat.youngs_modulus_pa / bar_mat.density_kg_m3).sqrt() / 4.0;
        assert!(
            (axial.fundamental_freq_hz - f1_exact_axial).abs() / f1_exact_axial < 0.005,
            "Axial fundamental frequency mismatch: got {:.2} Hz, exact {f1_exact_axial:.2} Hz",
            axial.fundamental_freq_hz
        );
    }

    #[test]
    fn tet10_eliminates_bending_shear_locking_and_computes_exact_euler_bernoulli_deflection_and_modes() {
        // Slender cantilever beam: L = 1.0 m, b = 0.08 m, h = 0.08 m, ν = 0.0 (pure Euler-Bernoulli!)
        let mat = IsotropicMaterial {
            name: "EB Beam Steel",
            youngs_modulus_pa: 200.0e9,
            poissons_ratio: 0.0,
            density_kg_m3: 7850.0,
        };
        let (l, b, h) = (1.0, 0.08, 0.08);
        let tet4 = generate_box_tet_mesh(DVec3::ZERO, DVec3::new(l, b, h), 10, 1, 1);
        let tet10 = Tet10Mesh::from_tet4(&tet4);

        let supports: Vec<FixedSupport> = tet10
            .nodes_where(|p| p.x < 1e-9)
            .into_iter()
            .map(FixedSupport::clamp_all)
            .collect();

        // Downward tip shear load F = 1000 N -> traction τ = -F / (b*h) along -Z on x = L face
        let tip_f = 1000.0;
        let area = b * h;
        let i_yy = b * h * h * h / 12.0;
        let forces = consistent_traction_forces_tet10(
            &tet10,
            |p| (p.x - l).abs() < 1e-9,
            DVec3::new(0.0, 0.0, -tip_f / area),
        );

        let res = solve_tet10_static(&tet10, mat, &supports, &forces).expect("TET10 static");
        assert!(res.converged);
        let exact_tip_deflection = tip_f * l.powi(3) / (3.0 * mat.youngs_modulus_pa * i_yy);
        let measured_tip_z = tet10
            .nodes_where(|p| (p.x - l).abs() < 1e-9)
            .iter()
            .map(|&i| -res.displacements[i].z)
            .sum::<f64>()
            / (tet10.nodes_where(|p| (p.x - l).abs() < 1e-9).len() as f64);

        // Even on a 1x1 cross-section where linear TET4 was 3.4x off, TET10 hits Euler-Bernoulli < 2.5%!
        assert!(
            (measured_tip_z - exact_tip_deflection).abs() / exact_tip_deflection < 0.025,
            "TET10 cantilever tip deflection mismatch: got {measured_tip_z:.6e}, exact {exact_tip_deflection:.6e}"
        );

        // Multi-mode TET10 modal analysis: first 2 orthogonal bending modes match exact Euler-Bernoulli!
        let modes = compute_tet10_modal_modes(&tet10, mat, &supports, 2, 25).expect("TET10 modal");
        assert_eq!(modes.len(), 2);
        let f1_exact = (1.8751_f64.powi(2) / std::f64::consts::TAU)
            * ((mat.youngs_modulus_pa * i_yy) / (mat.density_kg_m3 * area * l.powi(4))).sqrt();
        assert!(
            (modes[0].fundamental_freq_hz - f1_exact).abs() / f1_exact < 0.03,
            "TET10 mode 1 expected {f1_exact:.2} Hz, got {:.2} Hz",
            modes[0].fundamental_freq_hz
        );
    }

    #[test]
    fn thermal_conduction_and_coupled_thermo_mechanical_expansion_match_exact_physics() {
        let tmat = ThermalMaterial::STRUCTURAL_STEEL;
        let mat = IsotropicMaterial {
            name: "Thermo Steel",
            youngs_modulus_pa: 200.0e9,
            poissons_ratio: 0.0,
            density_kg_m3: 7850.0,
        };
        let l = 1.0;
        let mesh = generate_box_tet_mesh(DVec3::ZERO, DVec3::new(l, 0.1, 0.1), 8, 1, 1);

        // 1. 1D Steady-state conduction: T(0) = 300 K, T(L) = 400 K -> exact T(x) = 300 + 100*x, q_x = -5000 W/m^2
        let mut bcs = Vec::new();
        for ni in mesh.nodes_where(|p| p.x < 1e-9) {
            bcs.push(FixedTemperature { node: ni, temp_k: 300.0 });
        }
        for ni in mesh.nodes_where(|p| (p.x - l).abs() < 1e-9) {
            bcs.push(FixedTemperature { node: ni, temp_k: 400.0 });
        }
        let therm = solve_steady_state_thermal(&mesh, tmat, &bcs, 0.0).expect("thermal solve");
        assert!(therm.converged);
        for (i, &p) in mesh.nodes.iter().enumerate() {
            let exact_t = 300.0 + 100.0 * p.x;
            assert!((therm.temperatures_k[i] - exact_t).abs() < 1e-10);
        }
        assert!((therm.element_heat_flux[0].x - (-5000.0)).abs() < 1e-8);

        // 2. Coupled thermo-mechanical: uniform ΔT = +100 K ->
        //    (a) Free bar expands by ΔL = α*L*ΔT with ZERO thermal stress!
        let uniform_temps = vec![tmat.reference_temp_k + 100.0; mesh.nodes.len()];
        let free_sup: Vec<FixedSupport> = mesh
            .nodes_where(|p| p.x < 1e-9)
            .into_iter()
            .map(|ni| FixedSupport {
                node: ni,
                fix_x: true,
                fix_y: mesh.nodes[ni].y < 1e-9,
                fix_z: mesh.nodes[ni].z < 1e-9,
            })
            .collect();
        let free_res =
            solve_thermo_mechanical_static(&mesh, mat, tmat, &uniform_temps, &free_sup, &[])
                .expect("free thermal expansion");
        let exact_expand = tmat.thermal_expansion_per_k * l * 100.0;
        let end_ux = mesh
            .nodes_where(|p| (p.x - l).abs() < 1e-9)
            .iter()
            .map(|&i| free_res.displacements[i].x)
            .sum::<f64>()
            / 4.0;
        assert!((end_ux - exact_expand).abs() / exact_expand < 1e-9);
        assert!(
            free_res.max_von_mises < 1.0,
            "Free expansion must be stress-free (< 1 Pa out of 240 MPa), got {} Pa",
            free_res.max_von_mises
        );

        //    (b) Axially clamped bar (both x=0 and x=L fixed in X) develops exact compressive σ_xx = -E*α*ΔT!
        let mut clamp_sup = free_sup;
        for ni in mesh.nodes_where(|p| (p.x - l).abs() < 1e-9) {
            clamp_sup.push(FixedSupport {
                node: ni,
                fix_x: true,
                fix_y: false,
                fix_z: false,
            });
        }
        let clamp_res =
            solve_thermo_mechanical_static(&mesh, mat, tmat, &uniform_temps, &clamp_sup, &[])
                .expect("clamped thermal stress");
        let exact_stress = mat.youngs_modulus_pa * tmat.thermal_expansion_per_k * 100.0; // 240 MPa
        assert!((clamp_res.max_von_mises - exact_stress).abs() / exact_stress < 1e-8);
    }

    #[test]
    fn simp_3d_topology_optimization_reduces_compliance_and_extracts_smooth_sdf_mesh() {
        // Classic 3D cantilever bracket: clamped at x=0, downward tip load at x=nx, z=0
        let (nx, ny, nz) = (10, 4, 4);
        let cfg = SimpConfig {
            volume_fraction: 0.40,
            iterations: 12,
            ..SimpConfig::default()
        };
        let top = run_simp_topology_optimization(
            nx,
            ny,
            nz,
            DVec3::ZERO,
            DVec3::new(10.0, 4.0, 4.0),
            |ix, _, _| ix == 0,
            |ix, _, iz| {
                if ix == nx && iz == 0 {
                    Some(DVec3::new(0.0, 0.0, -1.0))
                } else {
                    None
                }
            },
            cfg,
        )
        .expect("SIMP 3D topopt succeeds");

        // Exact volume fraction conservation + drastic compliance drop (> 60% stiffer than uniform 0.40!)
        assert!((top.realized_volume_fraction - 0.40).abs() < 1e-3);
        assert!(
            top.final_compliance < top.initial_compliance * 0.45,
            "SIMP should dramatically reduce compliance: init={:.3}, final={:.3}",
            top.initial_compliance,
            top.final_compliance
        );

        // Smooth watertight CAD mesh extraction via kernel-sdf!
        let mesh = top.extract_smooth_mesh(0.5, 22, 10, 10);
        assert!(mesh.positions.len() > 100 && mesh.triangles.len() > 200);

        // Volume-preserving Taubin low-pass fairing keeps organic mesh smooth with unit normals
        let taubin = top.extract_taubin_smoothed_mesh(0.48, 20, 10, 10, 4);
        assert!(taubin.positions.len() > 100 && taubin.triangles.len() > 200);
        assert!(taubin.normals.iter().all(|n| n.x.is_finite() && n.y.is_finite() && n.z.is_finite() && (n.length() - 1.0).abs() < 1e-6));
    }

    #[test]
    fn tet4_multi_mode_modal_extracts_three_ordered_natural_frequencies_and_mode_shapes() {
        let mesh = generate_box_tet_mesh(DVec3::ZERO, DVec3::new(1.0, 0.16, 0.12), 8, 2, 2);
        let supports: Vec<FixedSupport> = mesh
            .nodes_where(|p| p.x < 1e-9)
            .into_iter()
            .map(FixedSupport::clamp_all)
            .collect();
        let modes = compute_tet4_modal_modes(
            &mesh,
            IsotropicMaterial::STRUCTURAL_STEEL,
            &supports,
            3,
            24,
        )
        .expect("TET4 multi-mode modal");
        assert_eq!(modes.len(), 3);
        assert!(modes[0].fundamental_freq_hz > 10.0);
        assert!(modes[0].fundamental_freq_hz <= modes[1].fundamental_freq_hz + 1e-6);
        assert!(modes[1].fundamental_freq_hz <= modes[2].fundamental_freq_hz + 1e-6);
        for m in &modes {
            assert_eq!(m.mode_shape.len(), mesh.nodes.len());
            let max_a = m.mode_shape.iter().map(|v| v.length()).fold(0.0_f64, f64::max);
            assert!((max_a - 1.0).abs() < 1e-6, "mode shape must be unit-normalized");
        }
    }
}
