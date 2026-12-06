//! Pure-Rust 3D Linear Elasticity Finite Element Analysis (FEA) & Modal Vibration Kernel
//! for Aether Kernel (Edition 2024, `#![forbid(unsafe_code)]`, zero external deps):
//! - Exact Shewchuk-predicate 3D Bowyer–Watson Delaunay Tetrahedralizer (`delaunay_tetrahedralize_3d`)
//! - Conforming 6-Tet Kuhn structured & general `BRep` volumetric tetrahedralizers
//! - Exact 4-node linear tetrahedron (`TET4`) stiffness assembly + `IC(0)`-PCG / Skyline Cholesky solver
//! - 3D displacement fields, Cauchy stress tensor, von Mises equivalent stress & strain energy
//! - Inverse Power Iteration fundamental natural frequency & mode shape modal solver

pub mod material;
pub mod solver;
pub mod tetmesh;

pub use material::IsotropicMaterial;
pub use solver::{
    FeaStaticResult, FixedSupport, ModalResult, NodalForce, compute_fundamental_frequency_hz,
    consistent_traction_forces, solve_linear_static, von_mises_stress,
};
pub use tetmesh::{
    TetMesh, delaunay_tetrahedralize_3d, generate_box_tet_mesh, generate_brep_tet_mesh,
};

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
}
