//! Continuity of a surface with its own mirror image.

use kernel_geom::{EdgeSide, GeomError, NurbsSurface};
use kernel_math::DVec3;

use crate::ClassAError;
use crate::continuity::seams::{SurfaceSeamReport, measure_parametric_seam};

/// Measures `G0`/`G1`/`G2`/`G3` continuity of `surface` along `edge` against its exact mirror
/// reflection across the symmetry plane `(plane_origin, plane_normal)`.
pub fn measure_symmetry_seam(
    surface: &NurbsSurface,
    edge: EdgeSide,
    plane_origin: DVec3,
    plane_normal: DVec3,
    samples: usize,
) -> Result<SurfaceSeamReport, ClassAError> {
    if !(plane_origin.x.is_finite()
        && plane_origin.y.is_finite()
        && plane_origin.z.is_finite()
        && plane_normal.x.is_finite()
        && plane_normal.y.is_finite()
        && plane_normal.z.is_finite())
    {
        return Err(ClassAError::Geom(GeomError::InvalidParameter(
            "symmetry plane origin and normal must be finite",
        )));
    }
    if plane_normal.length_squared() <= 1e-24 {
        return Err(ClassAError::Geom(GeomError::InvalidParameter(
            "symmetry plane normal cannot be zero",
        )));
    }
    let n = plane_normal.normalize();
    let hom = surface.control_points_hom();
    let mut pts = Vec::with_capacity(hom.len());
    let mut wts = Vec::with_capacity(hom.len());
    for &h in hom {
        let p = h.truncate() / h.w;
        let p_mir = p - 2.0 * (p - plane_origin).dot(n) * n;
        pts.push(p_mir);
        wts.push(h.w);
    }
    let mirrored = NurbsSurface::new(
        surface.deg_u(),
        surface.deg_v(),
        surface.knots_u().to_vec(),
        surface.knots_v().to_vec(),
        surface.nu(),
        surface.nv(),
        &pts,
        &wts,
    )?;

    Ok(measure_parametric_seam(&mirrored, edge, surface, edge, false, samples).summary)
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::continuity::order::Continuity;

    #[test]
    fn measure_symmetry_seam_distinguishes_g0_g1_g2_and_g3() {
        // 1. Even quadratic arch z = 1 - y^2 with U0 on Y = 0 -> exact G3 symmetry!
        let mut pts_even = Vec::new();
        for i in 0..=3 {
            let u = i as f64 / 3.0;
            // Cubic Bernstein representation of (x=v, y=u, z=1 - u^2):
            // B_0=1, B_1=1, B_2=2/3, B_3=0
            let z = [1.0, 1.0, 2.0 / 3.0, 0.0][i];
            for j in 0..=1 {
                pts_even.push(DVec3::new(j as f64 * 4.0, u * 3.0, z));
            }
        }
        let even_surf = NurbsSurface::new(
            3,
            1,
            vec![0.0, 0.0, 0.0, 0.0, 1.0, 1.0, 1.0, 1.0],
            vec![0.0, 0.0, 1.0, 1.0],
            4,
            2,
            &pts_even,
            &[1.0; 8],
        )
        .unwrap();
        let rep_even =
            measure_symmetry_seam(&even_surf, EdgeSide::U0, DVec3::ZERO, DVec3::Y, 17).unwrap();
        assert!(
            rep_even.satisfies(Continuity::G3),
            "even arch should be G3 symmetric: {rep_even:?}"
        );

        // 2. Odd cubic z = u^3 has z(0)=z'(0)=z''(0)=0 but z'''(0)=6 != 0 -> G2 passes, G3 fails!
        let mut pts_odd = Vec::new();
        for i in 0..=3 {
            let u = i as f64 / 3.0;
            let z = [0.0, 0.0, 0.0, 1.0][i];
            for j in 0..=1 {
                pts_odd.push(DVec3::new(j as f64 * 4.0, u * 3.0, z));
            }
        }
        let odd_surf = NurbsSurface::new(
            3,
            1,
            vec![0.0, 0.0, 0.0, 0.0, 1.0, 1.0, 1.0, 1.0],
            vec![0.0, 0.0, 1.0, 1.0],
            4,
            2,
            &pts_odd,
            &[1.0; 8],
        )
        .unwrap();
        let rep_odd =
            measure_symmetry_seam(&odd_surf, EdgeSide::U0, DVec3::ZERO, DVec3::Y, 17).unwrap();
        assert!(rep_odd.satisfies(Continuity::G2));
        assert!(!rep_odd.satisfies(Continuity::G3));
        assert!(rep_odd.max_cross_curvature_rate_diff > 0.1);

        // 3. Tilted 45° roof z = y -> G0 passes, G1 fails with 90° crease!
        let roof = NurbsSurface::plane(
            DVec3::ZERO,
            DVec3::new(0.0, 1.0, 1.0),
            DVec3::X,
            (0.0, 2.0),
            (0.0, 3.0),
        )
        .unwrap();
        let rep_roof =
            measure_symmetry_seam(&roof, EdgeSide::U0, DVec3::ZERO, DVec3::Y, 11).unwrap();
        assert!(rep_roof.satisfies(Continuity::G0));
        assert!((rep_roof.max_normal_angle_deg - 90.0).abs() < 1e-9);
    }
}
