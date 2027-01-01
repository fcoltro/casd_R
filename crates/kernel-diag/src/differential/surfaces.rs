//! Curvatures of surfaces, and the values of zebra stripes.

use kernel_geom::SurfaceEval;
use kernel_math::DVec3;

/// Configuration for Zebra / isophote reflection stripe evaluation.
#[derive(Debug, Clone, Copy)]
pub struct ZebraConfig {
    /// Unit view direction pointing from the surface toward the camera.
    pub view_dir: DVec3,
    /// Unit stripe axis in reflection space.
    pub stripe_axis: DVec3,
    /// Angular frequency of reflection bands.
    pub frequency: f64,
}

impl Default for ZebraConfig {
    fn default() -> Self {
        Self {
            view_dir: DVec3::new(0.4, -0.5, 0.768).normalize(),
            stripe_axis: DVec3::Z,
            frequency: 24.0,
        }
    }
}

/// Analytical surface differential geometry via First & Second Fundamental Forms.
#[derive(Debug, Clone, Copy)]
pub struct SurfaceDiffGeom {
    pub point: DVec3,
    pub normal: DVec3,
    /// Gaussian curvature `K = κ1 * κ2`.
    pub gaussian_k: f64,
    /// Mean curvature `H = (κ1 + κ2) / 2`.
    pub mean_h: f64,
    /// Maximum principal curvature `κ1`.
    pub kappa_max: f64,
    /// Minimum principal curvature `κ2`.
    pub kappa_min: f64,
    /// Smooth Zebra stripe intensity in `[-1, 1]`.
    pub zebra: f64,
}

/// Evaluates exact First & Second Fundamental Forms, Gaussian/Mean/Principal curvatures, and Zebra value.
pub fn analyze_surface_eval(eval: &SurfaceEval, zebra_cfg: ZebraConfig) -> SurfaceDiffGeom {
    let Some(n) = eval.normal() else {
        return SurfaceDiffGeom {
            point: eval.point,
            normal: DVec3::Z,
            gaussian_k: 0.0,
            mean_h: 0.0,
            kappa_max: 0.0,
            kappa_min: 0.0,
            zebra: 0.0,
        };
    };

    // First Fundamental Form (E, F, G)
    let e = eval.du.dot(eval.du);
    let f = eval.du.dot(eval.dv);
    let g = eval.dv.dot(eval.dv);
    let det1 = e * g - f * f;

    // Second Fundamental Form (L, M, N)
    let l = eval.duu.dot(n);
    let m = eval.duv.dot(n);
    let n2 = eval.dvv.dot(n);

    let (gaussian_k, mean_h, kappa_max, kappa_min) = if det1.abs() > 1e-24 {
        let k = (l * n2 - m * m) / det1;
        let h = (e * n2 - 2.0 * f * m + g * l) / (2.0 * det1);
        let disc_sq = h * h - k;
        let disc = if disc_sq <= 1e-14 * (h * h + k.abs()) {
            0.0
        } else {
            disc_sq.sqrt()
        };
        (k, h, h + disc, h - disc)
    } else {
        (0.0, 0.0, 0.0, 0.0)
    };

    // Reflection vector R = 2(V·N)N - V; angularly uniform Zebra bands via acos(R·D)
    let v = zebra_cfg.view_dir.normalize();
    let refl = (2.0 * v.dot(n) * n - v).normalize();
    let angle = refl
        .dot(zebra_cfg.stripe_axis.normalize())
        .clamp(-1.0, 1.0)
        .acos();
    let zebra = (zebra_cfg.frequency * angle).cos();

    SurfaceDiffGeom {
        point: eval.point,
        normal: n,
        gaussian_k,
        mean_h,
        kappa_max,
        kappa_min,
        zebra,
    }
}

#[cfg(test)]
mod tests {
    use kernel_geom::{Cylinder, ParametricSurface, Sphere, Torus};

    use super::*;

    #[test]
    fn analytical_curvatures_match_sphere_cylinder_torus() {
        let cfg = ZebraConfig::default();

        // Sphere of radius R = 2.5 -> K = 1/R^2, |H| = 1/R
        let r = 2.5;
        let sphere = Sphere::new(DVec3::ZERO, r).unwrap();
        let sg = analyze_surface_eval(&sphere.evaluate(0.7, 0.4), cfg);
        assert!((sg.gaussian_k - 1.0 / (r * r)).abs() < 1e-12);
        assert!((sg.mean_h.abs() - 1.0 / r).abs() < 1e-12);
        assert!((sg.kappa_max.abs() - 1.0 / r).abs() < 1e-12);
        assert!((sg.kappa_min.abs() - 1.0 / r).abs() < 1e-12);

        // Cylinder of radius R = 3.0 -> K = 0, |H| = 1/(2R)
        let rc = 3.0;
        let cyl = Cylinder::new(DVec3::ZERO, rc, 10.0).unwrap();
        let cg = analyze_surface_eval(&cyl.evaluate(1.2, 4.0), cfg);
        assert!(cg.gaussian_k.abs() < 1e-12);
        assert!((cg.mean_h.abs() - 1.0 / (2.0 * rc)).abs() < 1e-12);

        // Torus (R = 5.0, r = 1.5) -> K(v) = cos(v) / (r * (R + r cos(v)))
        let big_r = 5.0;
        let small_r = 1.5;
        let torus = Torus::new(DVec3::ZERO, big_r, small_r).unwrap();
        for v in [0.0, 0.8, 1.57, 2.5, std::f64::consts::PI] {
            let tg = analyze_surface_eval(&torus.evaluate(0.5, v), cfg);
            let expected_k = v.cos() / (small_r * (big_r + small_r * v.cos()));
            assert!(
                (tg.gaussian_k - expected_k).abs() < 1e-12,
                "v={v}: got {}, expected {expected_k}",
                tg.gaussian_k
            );
        }
    }
}
