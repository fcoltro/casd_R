//! The curves along which two surfaces meet.

use kernel_geom::{
    GeomError, NurbsCurve, Parameterization, ParametricSurface, interpolate_ep_curve,
};
use kernel_math::{DVec3, LocalFrame};

use crate::surfaces::march::{initial_adaptive_step, march_direction, tangent_to_param_step};
use crate::surfaces::newton::newton_project;
use crate::surfaces::singular::{SingularKind, SingularPoint, isolate_singular_points};
use crate::surfaces::subdivide::{OverlapCell, find_intersection_seeds};

/// Configuration for certified Surface-Surface Intersection (SSI).
#[derive(Debug, Clone, Copy)]
pub struct SsiConfig {
    /// Maximum subdivision depth for certified seed isolation (default `8`).
    pub max_subdivision_depth: usize,
    /// Target 3D intersection residual tolerance (default `1e-10`).
    pub tolerance: f64,
    /// Nominal 3D step size during predictor-corrector marching (default `0.08`).
    pub step_size: f64,
    /// Maximum points per marched intersection branch.
    pub max_steps_per_branch: usize,
}

impl Default for SsiConfig {
    fn default() -> Self {
        Self {
            max_subdivision_depth: 8,
            tolerance: 1e-10,
            step_size: 0.08,
            max_steps_per_branch: 2000,
        }
    }
}

/// Synchronized intersection sample holding exact 3D position and both 2D parameter coordinates.
#[derive(Debug, Clone, Copy)]
pub struct IntersectionPoint {
    pub point: DVec3,
    pub ua: f64,
    pub va: f64,
    pub ub: f64,
    pub vb: f64,
}

/// A traced intersection curve branch between two surfaces.
#[derive(Debug, Clone)]
pub struct IntersectionCurve {
    pub points: Vec<IntersectionPoint>,
    pub is_closed: bool,
}

impl IntersectionCurve {
    /// Fits an Alias-ready smooth 3D `NurbsCurve` interpolating the marched intersection samples.
    pub fn to_nurbs_curve(&self) -> Result<NurbsCurve, GeomError> {
        if self.points.len() < 2 {
            return Err(GeomError::InvalidParameter(
                "intersection curve needs at least 2 points",
            ));
        }
        let mut pts: Vec<DVec3> = self.points.iter().map(|p| p.point).collect();
        if self.is_closed && (pts[0] - *pts.last().unwrap()).length() > 1e-9 {
            pts.push(pts[0]);
        }
        // Filter duplicate consecutive points so the interpolation matrix is strictly non-singular
        let mut clean = Vec::with_capacity(pts.len());
        for p in pts {
            if clean
                .last()
                .is_none_or(|&prev: &DVec3| (p - prev).length() > 1e-9)
            {
                clean.push(p);
            }
        }
        if clean.len() < 2 {
            return Err(GeomError::InvalidParameter("degenerate intersection curve"));
        }
        let deg = 3.min(clean.len() - 1);
        interpolate_ep_curve(&clean, deg, Parameterization::ChordLength)
    }
}

/// Complete output of `intersect_surfaces`.
#[derive(Debug, Clone)]
pub struct SsiResult {
    pub curves: Vec<IntersectionCurve>,
    pub overlap_cells: Vec<OverlapCell>,
    /// Isolated and differentially classified singular/tangent points (deflated Newton + ΔII).
    pub singular_points: Vec<SingularPoint>,
    pub max_residual: f64,
}

/// Computes certified intersection curves, isolated singular/tangent points, and overlap regions
/// between any two `ParametricSurface`s, operating inside a shared `LocalFrame` with certified
/// convex-hull/interval subdivision, deflated singularity classification, curvature-adaptive
/// small-loop marching, periodic wrap, and exact boundary-edge endpoint refinement.
pub fn intersect_surfaces<SA: ParametricSurface, SB: ParametricSurface>(
    surf_a: &SA,
    surf_b: &SB,
    config: SsiConfig,
) -> SsiResult {
    let bb = surf_a.bounding_box().union(&surf_b.bounding_box());
    let frame = LocalFrame::new(0.5 * (bb.min() + bb.max()));

    let (mut seeds, overlap_cells) =
        find_intersection_seeds(surf_a, surf_b, config.max_subdivision_depth);

    // Isolate and classify singular/tangent points via deflated Newton + ΔII
    let singular_points = isolate_singular_points(
        surf_a,
        surf_b,
        frame,
        &overlap_cells,
        config.tolerance,
        (config.step_size * 0.25).max(1e-4),
    );

    // For every detected hyperbolic Saddle singularity, explicitly launch seeds along both
    // analytical asymptotic branch tangents ±v_+, ±v_- so every crossing branch is traced!
    let mut saddle_hints: Vec<(crate::surfaces::subdivide::SeedPair, DVec3)> = Vec::new();
    for sp in &singular_points {
        if sp.kind == SingularKind::Saddle {
            let ea = surf_a.evaluate(sp.ua, sp.va);
            let eb = surf_b.evaluate(sp.ub, sp.vb);
            let eps_step = (config.step_size * 0.25).max(1e-3);
            for &vt in &sp.branch_tangents {
                for dir_sign in [1.0_f64, -1.0_f64] {
                    let step_v = vt * (eps_step * dir_sign);
                    if let (Some((dua, dva)), Some((dub, dvb))) = (
                        tangent_to_param_step(ea.du, ea.dv, step_v),
                        tangent_to_param_step(eb.du, eb.dv, step_v),
                    ) {
                        saddle_hints.push((
                            crate::surfaces::subdivide::SeedPair {
                                ua: sp.ua + dua,
                                va: sp.va + dva,
                                ub: sp.ub + dub,
                                vb: sp.vb + dvb,
                            },
                            vt * dir_sign,
                        ));
                    }
                }
            }
        }
    }

    let mut curves: Vec<IntersectionCurve> = Vec::new();
    let mut max_residual = singular_points
        .iter()
        .map(|s| s.residual)
        .fold(0.0_f64, f64::max);

    let pt_near_curve = |p: DVec3, curve: &IntersectionCurve, thresh_sq: f64| -> bool {
        let pts = &curve.points;
        if pts.is_empty() {
            return false;
        }
        if pts.len() == 1 {
            return (p - pts[0].point).length_squared() < thresh_sq;
        }
        let segs = if curve.is_closed {
            pts.len()
        } else {
            pts.len() - 1
        };
        for i in 0..segs {
            let a = pts[i].point;
            let b = pts[(i + 1) % pts.len()].point;
            let ab = b - a;
            let l2 = ab.length_squared();
            let d2 = if l2 < 1e-24 {
                (p - a).length_squared()
            } else {
                let t = ((p - a).dot(ab) / l2).clamp(0.0, 1.0);
                (p - (a + ab * t)).length_squared()
            };
            if d2 < thresh_sq {
                return true;
            }
        }
        false
    };

    // Process saddle-launched seeds first, then regular subdivision seeds
    let mut all_seeds: Vec<(crate::surfaces::subdivide::SeedPair, Option<DVec3>)> = saddle_hints
        .into_iter()
        .map(|(s, t)| (s, Some(t)))
        .collect();
    all_seeds.extend(seeds.drain(..).map(|s| (s, None)));

    for (seed, hint_tangent) in all_seeds {
        let Some((start, err0)) = newton_project(
            surf_a,
            surf_b,
            frame,
            seed.ua,
            seed.va,
            seed.ub,
            seed.vb,
            config.tolerance,
        ) else {
            continue;
        };

        // Scale deduplication radius to local adaptive step so tiny loops aren't wrongly merged
        let local_step = initial_adaptive_step(surf_a, surf_b, start, config.step_size);
        let dedup_r = (local_step * 0.6).min(config.step_size * 0.6);
        let dedup_r_sq = dedup_r * dedup_r;

        let already_covered = curves
            .iter()
            .any(|c| pt_near_curve(start.point, c, dedup_r_sq));
        if already_covered {
            continue;
        }

        max_residual = max_residual.max(err0);
        let (fwd, closed, err_f) =
            march_direction(surf_a, surf_b, frame, start, 1.0, hint_tangent, config);
        max_residual = max_residual.max(err_f);

        if closed {
            let mut pts = Vec::with_capacity(fwd.len() + 1);
            pts.push(start);
            pts.extend(fwd);
            curves.push(IntersectionCurve {
                points: pts,
                is_closed: true,
            });
        } else {
            let rev_hint = hint_tangent.map(|t| -t);
            let (mut bwd, _, err_b) =
                march_direction(surf_a, surf_b, frame, start, -1.0, rev_hint, config);
            max_residual = max_residual.max(err_b);
            bwd.reverse();
            bwd.push(start);
            bwd.extend(fwd);
            if bwd.len() >= 2 {
                curves.push(IntersectionCurve {
                    points: bwd,
                    is_closed: false,
                });
            }
        }
    }

    SsiResult {
        curves,
        overlap_cells,
        singular_points,
        max_residual,
    }
}

#[cfg(test)]
mod tests {
    use kernel_geom::{BezierSurface, Cylinder, Plane, Sphere};

    use super::*;

    #[test]
    fn certified_ssi_sphere_plane_produces_exact_closed_circle() {
        let sphere = Sphere::new(DVec3::ZERO, 2.0).unwrap();
        let plane = Plane::from_origin_normal(DVec3::new(0.0, 0.0, 1.0), DVec3::Z)
            .unwrap()
            .with_bounds((-3.0, 3.0), (-3.0, 3.0));
        let res = intersect_surfaces(&sphere, &plane, SsiConfig::default());
        assert_eq!(res.curves.len(), 1);
        assert!(
            res.curves[0].is_closed,
            "Sphere ∩ Plane circle must wrap periodically and close!"
        );
        assert!(res.max_residual < 1e-10, "residual = {}", res.max_residual);
        let expected_r = (3.0_f64).sqrt();
        for pt in &res.curves[0].points {
            assert!((pt.point.z - 1.0).abs() < 1e-9);
            let r_xy = (pt.point.x * pt.point.x + pt.point.y * pt.point.y).sqrt();
            assert!((r_xy - expected_r).abs() < 1e-9);
        }
    }

    #[test]
    fn certified_ssi_two_curved_bezier_surfaces_hit_exact_boundaries() {
        let make_patch = |flip_z: bool| {
            let mut grid = Vec::new();
            for i in 0..=4 {
                let u = i as f64 / 4.0;
                for j in 0..=4 {
                    let v = j as f64 / 4.0;
                    let x = 4.0 * (u - 0.5);
                    let y = 4.0 * (v - 0.5);
                    let z = if flip_z {
                        0.3 * (y * y - x * x) + 0.45
                    } else {
                        0.25 * (x * x + y * y) - 0.35
                    };
                    grid.push(DVec3::new(x, y, z));
                }
            }
            BezierSurface::new(4, 4, grid).unwrap()
        };
        let s1 = make_patch(false);
        let s2 = make_patch(true);
        let res = intersect_surfaces(&s1, &s2, SsiConfig::default());
        assert!(!res.curves.is_empty());
        assert!(res.max_residual < 1e-10, "residual = {}", res.max_residual);
        for c in &res.curves {
            if !c.is_closed {
                for &ep in &[c.points[0], *c.points.last().unwrap()] {
                    let dist_to_edge = ep
                        .ua
                        .min(1.0 - ep.ua)
                        .min(ep.va)
                        .min(1.0 - ep.va)
                        .min(ep.ub)
                        .min(1.0 - ep.ub)
                        .min(ep.vb)
                        .min(1.0 - ep.vb);
                    assert!(
                        dist_to_edge < 1e-5,
                        "Open SSI branch stopped short of boundary by {dist_to_edge}"
                    );
                }
            }
        }
    }

    #[test]
    fn certified_ssi_cylinder_plane_closed_ellipse() {
        let cyl = Cylinder::new(DVec3::ZERO, 1.5, 4.0).unwrap();
        let plane =
            Plane::from_origin_normal(DVec3::new(0.0, 0.0, 2.0), DVec3::new(-0.2, 0.0, 1.0))
                .unwrap()
                .with_bounds((-3.0, 3.0), (-3.0, 3.0));
        let res = intersect_surfaces(&cyl, &plane, SsiConfig::default());
        assert_eq!(res.curves.len(), 1);
        assert!(res.curves[0].is_closed);
        assert!(res.max_residual < 1e-10);
    }

    #[test]
    fn certified_ssi_cone_and_torus_with_plane_hit_exact_curves() {
        use kernel_geom::{Cone, Torus};

        let cone = Cone::new(DVec3::ZERO, 0.4, 4.0).unwrap();
        let plane_z = Plane::from_origin_normal(DVec3::new(0.0, 0.0, 2.0), DVec3::Z)
            .unwrap()
            .with_bounds((-4.0, 4.0), (-4.0, 4.0));
        let res_cone = intersect_surfaces(&cone, &plane_z, SsiConfig::default());
        assert_eq!(res_cone.curves.len(), 1);
        assert!(res_cone.curves[0].is_closed);
        assert!(res_cone.max_residual < 1e-9);
        let expected_r = 2.0 * 0.4_f64.tan();
        for pt in &res_cone.curves[0].points {
            assert!((pt.point.z - 2.0).abs() < 1e-8);
            assert!((pt.point.x.hypot(pt.point.y) - expected_r).abs() < 1e-8);
        }

        let torus = Torus::new(DVec3::ZERO, 3.0, 0.8).unwrap();
        let plane_mid = Plane::from_origin_normal(DVec3::ZERO, DVec3::Z)
            .unwrap()
            .with_bounds((-5.0, 5.0), (-5.0, 5.0));
        let res_torus = intersect_surfaces(&torus, &plane_mid, SsiConfig::default());
        assert_eq!(res_torus.curves.len(), 2);
        assert!(res_torus.curves.iter().all(|c| c.is_closed));
        assert!(res_torus.max_residual < 1e-9);
    }

    #[test]
    fn certified_ssi_steinmetz_equal_radius_cylinders_march_through_singular_saddle() {
        use kernel_geom::Axis3;

        let cyl_z = Cylinder::new(DVec3::new(0.0, 0.0, -2.0), 1.0, 4.0).unwrap();
        let cyl_x = Cylinder::with_frame(
            Axis3 {
                origin: DVec3::new(-2.0, 0.0, 0.0),
                x_axis: DVec3::Y,
                y_axis: DVec3::Z,
                z_axis: DVec3::X,
            },
            1.0,
            4.0,
        )
        .unwrap();
        let res = intersect_surfaces(
            &cyl_z,
            &cyl_x,
            SsiConfig {
                step_size: 0.09,
                ..SsiConfig::default()
            },
        );
        assert_eq!(
            res.curves.len(),
            2,
            "Steinmetz equal-radius cylinders should yield 2 closed ellipses, got {}",
            res.curves.len()
        );
        assert!(res.curves.iter().all(|c| c.is_closed));
        assert!(res.max_residual < 1e-8);
        for c in &res.curves {
            for pt in &c.points {
                assert!((pt.point.x.abs() - pt.point.z.abs()).abs() < 1e-6);
                assert!((pt.point.x * pt.point.x + pt.point.y * pt.point.y - 1.0).abs() < 1e-6);
            }
        }
    }
}
