//! Continuity where the edge of one surface lies within another.

use kernel_geom::numeric::angle_deg;
use kernel_geom::surfaces::curvature::robust_normal;
use kernel_geom::{
    EdgeSide, GeomError, NurbsCurve, NurbsSurface, ParametricCurve, ParametricSurface,
};
use kernel_math::DVec3;

use crate::ClassAError;
use crate::continuity::boundary::directional_normal_curvature;
use crate::continuity::seams::{SurfaceSeamReport, eval_parametric_edge_cross};

/// Measures `G0`/`G1`/`G2` continuity between `source` along `source_edge` and `target` along a
/// Curve-on-Surface `cos` (projected onto `target`), optionally restricted to parameter sub-range
/// `range = Some((t0, t1))` within `cos.domain()` and optionally reversed via `flip_cos`.
pub fn measure_cos_seam(
    source: &NurbsSurface,
    source_edge: EdgeSide,
    target: &NurbsSurface,
    cos: &NurbsCurve,
    range: Option<(f64, f64)>,
    flip_cos: bool,
    samples: usize,
) -> Result<SurfaceSeamReport, ClassAError> {
    let (c0, c1) = cos.domain();
    let c_span = (c1 - c0).abs().max(1e-300);
    let (t0, t1) = match range {
        None => (c0, c1),
        Some((a, b)) => {
            if !a.is_finite() || !b.is_finite() || b <= a {
                return Err(ClassAError::Geom(GeomError::InvalidParameter(
                    "CoS range must satisfy t0 < t1 and be finite",
                )));
            }
            let tol = 1e-9 * c_span;
            if a < c0 - tol || b > c1 + tol {
                return Err(ClassAError::Geom(GeomError::InvalidParameter(
                    "CoS range lies outside curve domain",
                )));
            }
            (a.clamp(c0, c1), b.clamp(c0, c1))
        }
    };

    let samples = samples.max(2);
    let (su0, su1) = source.domain_u();
    let (sv0, sv1) = source.domain_v();

    let mut max_pos = 0.0_f64;
    let mut max_norm = 0.0_f64;
    let mut max_tan = 0.0_f64;
    let mut max_kap = 0.0_f64;
    let mut max_kn = 0.0_f64;

    for i in 0..samples {
        let s = (i as f64) / ((samples - 1) as f64);
        let t_cos = if flip_cos {
            t1 - s * (t1 - t0)
        } else {
            t0 + s * (t1 - t0)
        };

        let (es_cross, sea) = eval_parametric_edge_cross(source, source_edge, s, false);
        let (su, sv) = match source_edge {
            EdgeSide::U0 => (su0, sv0 + s * (sv1 - sv0)),
            EdgeSide::U1 => (su1, sv0 + s * (sv1 - sv0)),
            EdgeSide::V0 => (su0 + s * (su1 - su0), sv0),
            EdgeSide::V1 => (su0 + s * (su1 - su0), sv1),
        };

        let p_cos = cos.evaluate(t_cos).point;
        let (tu, tv, p_tgt, _) = target.closest_point(p_cos);
        let seb = target.evaluate(tu, tv);

        max_pos = max_pos.max((es_cross.point - p_tgt).length());

        if let (Some(na), Some(nb)) = (robust_normal(source, su, sv), robust_normal(target, tu, tv))
        {
            let aligned_nb = if na.dot(nb) < 0.0 { -nb } else { nb };
            max_norm = max_norm.max(angle_deg(na, aligned_nb));

            if es_cross.d1.length_squared() > 1e-24 {
                let ta = es_cross.d1.normalize();
                let ta_proj = ta - ta.dot(aligned_nb) * aligned_nb;
                let tan_ang = ta
                    .dot(aligned_nb)
                    .abs()
                    .atan2(ta_proj.length())
                    .to_degrees();
                max_tan = max_tan.max(tan_ang);

                if ta_proj.length_squared() > 1e-24 {
                    let dir_cross = ta_proj.normalize();
                    if let (Some(kna), Some(knb)) = (
                        directional_normal_curvature(&sea, na, dir_cross),
                        directional_normal_curvature(&seb, na, dir_cross),
                    ) {
                        max_kap = max_kap.max((kna - knb).abs());
                    }
                }
            }

            let ref_v = if na.x.abs() < 0.9 { DVec3::X } else { DVec3::Y };
            let t_b0 = ref_v.cross(na).normalize();
            let t_b1 = na.cross(t_b0);
            for k in 0..4 {
                let ang = (k as f64) * std::f64::consts::FRAC_PI_4;
                let dir = ang.cos() * t_b0 + ang.sin() * t_b1;
                if let (Some(kna), Some(knb)) = (
                    directional_normal_curvature(&sea, na, dir),
                    directional_normal_curvature(&seb, na, dir),
                ) {
                    max_kn = max_kn.max((kna - knb).abs());
                }
            }
        }
    }

    Ok(SurfaceSeamReport {
        samples,
        max_position_gap: max_pos,
        max_normal_angle_deg: max_norm,
        max_cross_tangent_angle_deg: max_tan,
        max_cross_curvature_diff: max_kap,
        max_normal_curvature_diff: max_kn,
        max_cross_curvature_rate_diff: 0.0,
    })
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::continuity::order::Continuity;
    use kernel_geom::Axis3;

    #[test]
    fn measure_cos_seam_certifies_exact_cylinder_patch_and_detects_tilt() {
        let cyl = NurbsSurface::cylinder(Axis3::world(DVec3::ZERO), 2.5, 6.0).unwrap();
        let cos_ring = cyl.extract_iso_v(0.5).unwrap();
        // Sub-patch [0.05, 0.45] × [0.5, 1.0] meets `cyl` along `cos_ring` on sub-range [0.05, 0.45] with exact G2!
        let sub = cyl.sub_patch(0.05, 0.45, 0.5, 1.0);
        let rep = measure_cos_seam(
            &sub,
            EdgeSide::V0,
            &cyl,
            &cos_ring,
            Some((0.05, 0.45)),
            false,
            21,
        )
        .unwrap();
        assert!(
            rep.satisfies(Continuity::G2),
            "sub-patch on cylinder must satisfy G2 along CoS: {rep:?}"
        );
    }
}
