//! Curvature-Adaptive Watertight Curved Mesher, Mesh Repair & Exact Mass-Inertia Tensor Engine
//! for Aether Kernel (pure Rust Edition 2024, `#![forbid(unsafe_code)]`, zero external deps):
//! - Exact Mirtich/Eberly polyhedral divergence-theorem Mass, Centroid, 3x3 Inertia Tensor &
//!   cyclic Jacobi Principal Moments / Principal Axes (`compute_mass_properties`, `compute_brep_mass_properties`)
//! - Curvature-driven adaptive `TrimmedSolid` mesher with seam vertex welding (`tessellate_trimmed_solid_adaptive`)
//! - Mesh diagnostics & automated watertight repair (`inspect_mesh`, `repair_mesh`: welding,
//!   degeneracy removal, BFS winding harmonization, and ear-clipping hole filling)

pub mod adaptive;
pub mod decimate;
pub mod inertia;
pub mod repair;

pub use adaptive::{
    AdaptiveMeshConfig, AdaptiveMeshOutput, estimate_adaptive_uv_steps,
    tessellate_trimmed_solid_adaptive,
};
pub use decimate::{min_triangle_angle_deg, remesh_isotropic, simplify_mesh_qem};
pub use inertia::{
    MassProperties, compute_brep_mass_properties, compute_mass_properties, jacobi_eig_3x3,
};
pub use repair::{MeshDiagnostics, inspect_mesh, repair_mesh};

#[cfg(test)]
mod tests {
    use std::f64::consts::PI;

    use kernel_brep::{
        BRep, BooleanOp, FeatureId, TrimmedBRep, create_trimmed_box, create_trimmed_cylinder,
        curved_boolean_op,
    };
    use kernel_math::DVec3;
    use kernel_ssi::SsiConfig;

    use super::*;

    #[test]
    fn exact_mass_inertia_tensor_and_jacobi_principal_axes_match_closed_form_physics() {
        // 1. Off-origin rectangular prism: a=4, b=2, c=6, density=2.5 -> m = 120.0
        let mut brep = BRep::new();
        let bx = brep.create_box(
            DVec3::new(10.0, -5.0, 3.0),
            DVec3::new(14.0, -3.0, 9.0),
            FeatureId(1),
        );
        let density = 2.5;
        let mp = compute_brep_mass_properties(&brep, bx, density);
        let m = 4.0 * 2.0 * 6.0 * density;
        assert!((mp.volume - 48.0).abs() < 1e-10);
        assert!((mp.mass - m).abs() < 1e-10);
        assert!((mp.centroid - DVec3::new(12.0, -4.0, 6.0)).length() < 1e-10);

        let i_xx_exact = m * (2.0 * 2.0 + 6.0 * 6.0) / 12.0; // 400.0
        let i_yy_exact = m * (4.0 * 4.0 + 6.0 * 6.0) / 12.0; // 520.0
        let i_zz_exact = m * (4.0 * 4.0 + 2.0 * 2.0) / 12.0; // 200.0
        assert!((mp.inertia_tensor[0][0] - i_xx_exact).abs() < 1e-8);
        assert!((mp.inertia_tensor[1][1] - i_yy_exact).abs() < 1e-8);
        assert!((mp.inertia_tensor[2][2] - i_zz_exact).abs() < 1e-8);
        assert!(mp.inertia_tensor[0][1].abs() < 1e-9);
        assert!((mp.principal_moments[0] - 200.0).abs() < 1e-8);
        assert!((mp.principal_moments[1] - 400.0).abs() < 1e-8);
        assert!((mp.principal_moments[2] - 520.0).abs() < 1e-8);

        // 2. Rotated off-axis prism (rotated 35° around Z) MUST preserve exact principal moments!
        let (pos, _, tris) = brep.tessellate_solid(bx);
        let ang = 35.0_f64.to_radians();
        let (s, c) = ang.sin_cos();
        let rot_pos: Vec<DVec3> = pos
            .iter()
            .map(|&p| DVec3::new(p.x * c - p.y * s, p.x * s + p.y * c, p.z))
            .collect();
        let mp_rot = compute_mass_properties(&rot_pos, &tris, density);
        assert!(mp_rot.inertia_tensor[0][1].abs() > 1.0, "Rotated box has non-zero I_xy!");
        assert!((mp_rot.principal_moments[0] - 200.0).abs() < 1e-7);
        assert!((mp_rot.principal_moments[1] - 400.0).abs() < 1e-7);
        assert!((mp_rot.principal_moments[2] - 520.0).abs() < 1e-7);

        // 3. Solid sphere R=2.0 -> I = 0.4 * m * R^2
        let sph = brep.create_sphere(DVec3::ZERO, 2.0, 36, 24, FeatureId(2)).unwrap();
        let mp_s = compute_brep_mass_properties(&brep, sph, 1.0);
        let i_sph = 0.4 * mp_s.mass * 4.0;
        for &pm in &mp_s.principal_moments {
            assert!(
                (pm - i_sph).abs() / i_sph < 0.02,
                "Sphere inertia mismatch: got {pm}, exact {i_sph}",
            );
        }
    }

    #[test]
    fn adaptive_curved_mesher_refines_cylinder_and_keeps_planes_coarse() {
        let mut tbrep = TrimmedBRep::new();
        let bx = create_trimmed_box(
            &mut tbrep,
            DVec3::new(-2.0, -2.0, 0.0),
            DVec3::new(2.0, 2.0, 2.0),
            FeatureId(1),
        );
        let cyl = create_trimmed_cylinder(
            &mut tbrep,
            DVec3::new(0.0, 0.0, -1.0),
            0.9,
            4.0,
            FeatureId(2),
        );
        let drilled = curved_boolean_op(
            &mut tbrep,
            &bx,
            &cyl,
            BooleanOp::Difference,
            SsiConfig::default(),
            FeatureId(3),
        );

        let out = tessellate_trimmed_solid_adaptive(&tbrep, &drilled, AdaptiveMeshConfig::default());
        assert!(out.welded_vertex_count < out.raw_vertex_count);
        // Planar faces stay at min_steps (4x4), cylinder bore refines u >> 4!
        assert_eq!(out.per_face_subdivisions[0], (4, 4));
        let cyl_sub = out.per_face_subdivisions.last().unwrap();
        assert!(cyl_sub.0 >= 16, "Curved cylinder u should adaptively refine, got {:?}", cyl_sub);

        let mp = compute_mass_properties(&out.mesh.positions, &out.mesh.triangles, 1.0);
        let exact = 32.0 - PI * 0.9 * 0.9 * 2.0;
        assert!((mp.volume - exact).abs() / exact < 0.015);
    }

    #[test]
    fn mesh_repair_welds_harmonizes_flipped_winding_and_fills_missing_face_hole() {
        let mut brep = BRep::new();
        let bx = brep.create_box(DVec3::ZERO, DVec3::new(4.0, 4.0, 4.0), FeatureId(1));
        let (pos, _, mut tris) = brep.tessellate_solid(bx);

        // Corrupt the mesh deliberately:
        // 1) Delete 2 triangles forming a square hole (open boundary loop!)
        tris.pop();
        tris.pop();
        // 2) Flip winding on 3 remaining triangles!
        for t in tris.iter_mut().take(3) {
            t.swap(1, 2);
        }
        // 3) Duplicate vertices per triangle (unwelded soup!)
        let mut soup_pos = Vec::new();
        let mut soup_tris = Vec::new();
        for [a, b, c] in tris {
            let base = soup_pos.len() as u32;
            soup_pos.push(pos[a as usize]);
            soup_pos.push(pos[b as usize]);
            soup_pos.push(pos[c as usize]);
            soup_tris.push([base, base + 1, base + 2]);
        }

        let broken = inspect_mesh(&soup_pos, &soup_tris);
        assert!(!broken.is_watertight_manifold && broken.open_boundary_edges > 0);

        let (_rp, _rt, fixed) = repair_mesh(&soup_pos, &soup_tris, 1e-5);
        assert!(
            fixed.is_watertight_manifold && fixed.open_boundary_edges == 0 && fixed.non_manifold_edges == 0,
            "Mesh repair failed to close hole & fix winding: {fixed:?}"
        );
        assert!(
            (fixed.signed_volume - 64.0).abs() < 1e-5,
            "Repaired box volume expected 64.0, got {}",
            fixed.signed_volume
        );
    }

    #[test]
    fn qem_decimation_preserves_sphere_volume_and_isotropic_remesh_refines_long_edges() {
        let mut brep = BRep::new();
        let sph = brep.create_sphere(DVec3::ZERO, 3.0, 28, 18, FeatureId(1)).unwrap();
        let (pos, _, tris) = brep.tessellate_solid(sph);
        let (w_pos, w_tris, _) = repair_mesh(&pos, &tris, 1e-5);
        let orig_mp = compute_mass_properties(&w_pos, &w_tris, 1.0);
        assert!(w_tris.len() >= 800);

        // 1. Garland-Heckbert QEM: decimate by > 65% down to 240 triangles while keeping volume < 2.5%!
        let (q_pos, q_tris) = simplify_mesh_qem(&w_pos, &w_tris, 240);
        assert!(q_tris.len() <= 250 && q_tris.len() >= 200);
        let q_mp = compute_mass_properties(&q_pos, &q_tris, 1.0);
        assert!(
            (q_mp.volume - orig_mp.volume).abs() / orig_mp.volume < 0.025,
            "QEM decimated sphere volume drift too high: orig={:.3}, qem={:.3}",
            orig_mp.volume,
            q_mp.volume
        );

        // 2. Isotropic remeshing on elongated box splits all edges cleanly with zero T-junctions!
        let bx = brep.create_box(DVec3::ZERO, DVec3::new(8.0, 2.0, 2.0), FeatureId(2));
        let (bp, _, bt) = brep.tessellate_solid(bx);
        let (wbp, wbt, _) = repair_mesh(&bp, &bt, 1e-5);
        let (r_pos, r_tris) = remesh_isotropic(&wbp, &wbt, 2.0, 2);
        assert!(r_tris.len() > wbt.len() * 2);
        let r_diag = inspect_mesh(&r_pos, &r_tris);
        assert!(
            r_diag.is_watertight_manifold && r_diag.open_boundary_edges == 0,
            "Isotropic remeshed box must remain strictly watertight (0 T-junctions): {r_diag:?}"
        );
        let orig_min_ang = min_triangle_angle_deg(&wbp, &wbt);
        let remesh_min_ang = min_triangle_angle_deg(&r_pos, &r_tris);
        assert!(
            remesh_min_ang > 15.0,
            "min_angle too small: orig={orig_min_ang:.2} deg, remeshed={remesh_min_ang:.2} deg, tris={} -> {}",
            wbt.len(),
            r_tris.len()
        );
    }
}
