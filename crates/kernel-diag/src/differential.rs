use kernel_geom::{CurveEval, ParametricCurve, SurfaceEval};
use kernel_math::DVec3;

/// Analytical Frenet-Serret differential invariants of a 3D curve at a point.
#[derive(Debug, Clone, Copy)]
pub struct CurveDiffGeom {
    pub point: DVec3,
    pub tangent: DVec3,
    pub normal: DVec3,
    pub binormal: DVec3,
    pub curvature: f64,
    pub torsion: f64,
    pub curvature_rate_ds: f64,
}

/// Evaluates exact curvature, torsion, Frenet frame, and arc-length curvature rate `dκ/ds`.
pub fn analyze_curve_eval(eval: &CurveEval) -> CurveDiffGeom {
    let v2 = eval.d1.length_squared();
    if v2 < 1e-28 {
        return CurveDiffGeom {
            point: eval.point,
            tangent: DVec3::X,
            normal: DVec3::Y,
            binormal: DVec3::Z,
            curvature: 0.0,
            torsion: 0.0,
            curvature_rate_ds: 0.0,
        };
    }
    let v = v2.sqrt();
    let v3 = v2 * v;
    let v4 = v2 * v2;
    let v5 = v4 * v;
    let v7 = v5 * v2;

    let tangent = eval.d1 / v;
    let d2_dot_d1 = eval.d2.dot(eval.d1);
    let kappa_vec = eval.d2 / v2 - (d2_dot_d1 / v4) * eval.d1;
    let curvature = kappa_vec.length();

    let cross = eval.d1.cross(eval.d2);
    let cross_sq = cross.length_squared();

    let (normal, binormal, torsion) = if curvature > 1e-13 && cross_sq > 1e-26 {
        let n = kappa_vec / curvature;
        let b = tangent.cross(n);
        let tau = cross.dot(eval.d3) / cross_sq;
        (n, b, tau)
    } else {
        (DVec3::ZERO, DVec3::ZERO, 0.0)
    };

    let dkappa_ds = eval.d3 / v3
        - (3.0 * d2_dot_d1 / v5) * eval.d2
        + ((4.0 * d2_dot_d1 * d2_dot_d1
            - v2 * (eval.d3.dot(eval.d1) + eval.d2.length_squared()))
            / v7)
            * eval.d1;

    // Scalar rate of change of curvature: dκ/ds = (dκ_vec/ds) · N
    let curvature_rate_ds = if curvature > 1e-13 {
        dkappa_ds.dot(normal)
    } else {
        0.0
    };

    CurveDiffGeom {
        point: eval.point,
        tangent,
        normal,
        binormal,
        curvature,
        torsion,
        curvature_rate_ds,
    }
}

/// Single sample along a Class-A curvature comb.
#[derive(Debug, Clone, Copy)]
pub struct CurvatureCombSample {
    pub t: f64,
    pub point: DVec3,
    pub comb_tip: DVec3,
    pub curvature: f64,
    pub torsion: f64,
    pub curvature_rate_ds: f64,
}

/// Samples a curve uniformly to generate a Class-A curvature/torsion comb dataset.
pub fn sample_curvature_comb<C: ParametricCurve>(
    curve: &C,
    samples: usize,
    comb_scale: f64,
) -> Vec<CurvatureCombSample> {
    let samples = samples.max(2);
    let (t0, t1) = curve.domain();
    (0..samples)
        .map(|i| {
            let t = t0 + (t1 - t0) * (i as f64) / ((samples - 1) as f64);
            let dg = analyze_curve_eval(&curve.evaluate(t));
            let comb_tip = dg.point - dg.normal * (dg.curvature * comb_scale);
            CurvatureCombSample {
                t,
                point: dg.point,
                comb_tip,
                curvature: dg.curvature,
                torsion: dg.torsion,
                curvature_rate_ds: dg.curvature_rate_ds,
            }
        })
        .collect()
}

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
