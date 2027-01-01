//! Mesh Repair, Decimation & Exact Mass-Inertia Tensor Engine
//! for Aether Kernel (pure Rust Edition 2024, `#![forbid(unsafe_code)]`, zero external deps):
//! - Exact Mirtich/Eberly polyhedral divergence-theorem Mass, Centroid, 3x3 Inertia Tensor &
//!   cyclic Jacobi Principal Moments / Principal Axes (`compute_mass_properties`)
//! - Mesh diagnostics & automated watertight repair (`inspect_mesh`, `repair_mesh`: welding,
//!   degeneracy removal, BFS winding harmonization, and ear-clipping hole filling)

pub mod decimate;
pub mod inertia;
pub mod query;
pub mod repair;

pub use decimate::{min_triangle_angle_deg, remesh_isotropic, simplify_mesh_qem};
pub use inertia::{
    MassProperties, compute_mass_properties, jacobi_eig_3x3,
};
pub use query::{DistanceQueryResult, SectionSlice, section_slice_mesh, shortest_distance_meshes};
pub use repair::{MeshDiagnostics, inspect_mesh, repair_mesh};

#[cfg(test)]
mod tests {
    use kernel_geom::{BasicSurface, Sphere};
    use kernel_math::DVec3;

    use super::*;

    type Mesh = (Vec<DVec3>, Vec<[u32; 3]>);

    /// A closed box of two triangles a side.
    fn block(min: DVec3, max: DVec3) -> Mesh {
        let pick = |bit: u32, a: f64, b: f64| if bit == 0 { a } else { b };
        let corner = |i: u32| {
            DVec3::new(pick(i & 1, min.x, max.x), pick(i & 2, min.y, max.y), pick(i & 4, min.z, max.z))
        };
        let sides = [[0, 2, 3, 1], [4, 5, 7, 6], [0, 1, 5, 4], [2, 6, 7, 3], [0, 4, 6, 2], [1, 3, 7, 5]];
        let halves = |[a, b, c, d]: [u32; 4]| [[a, b, c], [a, c, d]];
        ((0..8).map(corner).collect(), sides.into_iter().flat_map(halves).collect())
    }

    fn ball(r: f64) -> Mesh {
        let s = BasicSurface::Sphere(Sphere::new(DVec3::ZERO, r).unwrap());
        let m = s.trimmed(&[], &[], true).unwrap().tessellate(36, 24);
        let (p, t, _) = repair_mesh(&m.positions, &m.triangles, 1e-5);
        (p, t)
    }

    #[test]
    fn distances_and_cuts_of_boxes() {
        let (a, ta) = block(DVec3::ZERO, DVec3::splat(4.0));
        let (b, tb) = block(DVec3::new(7.0, 8.0, 0.0), DVec3::new(9.0, 10.0, 4.0));
        let d = shortest_distance_meshes(&a, &ta, &b, &tb).unwrap();
        assert!((d.distance - 5.0).abs() < 1e-9 && ((d.point_a - d.point_b).length() - 5.0).abs() < 1e-9);
        let cut = section_slice_mesh(&a, &ta, DVec3::splat(2.0), DVec3::new(1.0, 1.0, 0.0));
        assert_eq!(cut.loops_3d.len(), 1);
        assert!((cut.total_area - 16.0 * std::f64::consts::SQRT_2).abs() < 1e-6);
        // A hole, as triangles that look inwards, is not part of the area.
        let (mut p, mut t) = (a, ta);
        let (hole, th) = block(DVec3::new(1.0, 1.0, -1.0), DVec3::new(3.0, 3.0, 5.0));
        t.extend(th.iter().map(|k| [k[0] + 8, k[2] + 8, k[1] + 8]));
        p.extend(hole);
        let cut = section_slice_mesh(&p, &t, DVec3::splat(2.0), DVec3::Z);
        assert!(cut.loops_3d.len() == 2 && (cut.total_area - 12.0).abs() < 1e-5);
    }

    #[test]
    fn exact_mass_inertia_tensor_and_jacobi_principal_axes_match_closed_form_physics() {
        // 1. Off-origin rectangular prism: a=4, b=2, c=6, density=2.5 -> m = 120.0
        let (pos, tris) = block(DVec3::new(10.0, -5.0, 3.0), DVec3::new(14.0, -3.0, 9.0));
        let density = 2.5;
        let mp = compute_mass_properties(&pos, &tris, density);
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
        let (pos, tris) = ball(2.0);
        let mp_s = compute_mass_properties(&pos, &tris, 1.0);
        let i_sph = 0.4 * mp_s.mass * 4.0;
        for &pm in &mp_s.principal_moments {
            assert!(
                (pm - i_sph).abs() / i_sph < 0.02,
                "Sphere inertia mismatch: got {pm}, exact {i_sph}",
            );
        }
    }

    #[test]
    fn mesh_repair_welds_harmonizes_flipped_winding_and_fills_missing_face_hole() {
        let (pos, mut tris) = block(DVec3::ZERO, DVec3::splat(4.0));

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
        let (w_pos, w_tris) = ball(3.0);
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
        let (wbp, wbt) = block(DVec3::ZERO, DVec3::new(8.0, 2.0, 2.0));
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
