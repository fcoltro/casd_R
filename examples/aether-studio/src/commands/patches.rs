//! xNURBS patches and patches with any number of sides.

use std::f64::consts::{PI, TAU};

use kernel_class_a::Continuity;
use kernel_geom::{BezierCurve, NurbsCurve, ParametricCurve};
use kernel_math::DVec3;
use kernel_variational::{
    AdaptiveXnurbsConfig, BoundaryRibbon, GeometricConstraint, MultiSidedPatch,
    solve_adaptive_xnurbs,
};

use crate::curves::shape;
use crate::document::json::{json_bool, json_f64, json_str, json_u64, json_usize};
use crate::document::state::StudioDoc;
use crate::objects::display::build_display_cache;
use crate::objects::kind::BodyKind;

impl StudioDoc {
    pub(crate) fn run_xnurbs_patch(&mut self, json: &str) -> Result<String, String> {
        let sides = json_usize(json, "sides", 5).clamp(3, 6);
        let cont = json_str(json, "continuity", "G2");
        let bubble = json_f64(json, "bubble", 0.55).clamp(-2.0, 2.0);
        let tension = json_f64(json, "tension", 0.55).clamp(0.1, 1.5);
        let origin = DVec3::new(
            json_f64(json, "x", 0.0),
            json_f64(json, "y", 0.0),
            json_f64(json, "z", 0.6),
        );
        // If user selected 3..=6 real 3D curves, fit a genuine N-sided Várady-Salvi-Vaitkus
        // transfinite ribbon xNURBS patch across the ACTUAL selected boundary curves!
        let user_curves: Vec<NurbsCurve> = self.curves_of(json).into_iter().map(|c| c.1).collect();
        Ok(if (3..=6).contains(&user_curves.len()) {
            let n_c = user_curves.len();
            let patch = build_multisided_patch_from_curves(&user_curves, &cont, bubble, tension)?;
            self.push_undo();
            let new_id = self.add_body(
                format!("xNURBS {n_c}-Curve {cont} #{}", self.next_id),
                BodyKind::MultiSided {
                    patch,
                    continuity: cont.clone(),
                },
            );
            format!(
                "Fitted Genuine {n_c}-Sided xNURBS {cont} Patch #{new_id} across {n_c} user boundary curves (bubble={bubble:+.2})"
            )
        } else if sides == 4 {
            let res = build_adaptive_xnurbs_patch(origin, &cont, bubble, tension)?;
            self.push_undo();
            let new_id = self.add_body(
                format!("xNURBS 4-Sided {cont} #{}", self.next_id),
                BodyKind::surface(res.surface),
            );
            format!(
                "Solved Adaptive xNURBS {cont} B-Spline #{new_id} ({} iters, G0={:.1e}, G1={:.2e}°, STEP ready)",
                res.iterations, res.max_position_residual, res.max_g1_angle_deg
            )
        } else {
            let patch = build_multisided_xnurbs_patch(origin, sides, &cont, bubble, tension)?;
            self.push_undo();
            let new_id = self.add_body(
                format!("xNURBS {sides}-Sided {cont} #{}", self.next_id),
                BodyKind::MultiSided {
                    patch,
                    continuity: cont.clone(),
                },
            );
            format!(
                "Solved Genuine {sides}-Sided Várady-Salvi-Vaitkus xNURBS {cont} Patch #{new_id} (bubble={bubble:+.2})"
            )
        })
    }

    pub(crate) fn run_update_multisided(&mut self, json: &str) -> Result<String, String> {
        let id = json_u64(json, "id", 0);
        let bubble = json_f64(json, "bubble", 0.0).clamp(-2.5, 2.5);
        let fullness = json_f64(json, "fullness", 0.45).clamp(0.1, 1.4);
        let cont_opt = json_str(json, "continuity", "");
        let tan_scale = json_f64(json, "tangent_scale", 1.0);
        let opt_interior = json_bool(json, "optimize", false);
        let idx = self.find_idx(id)?;
        self.push_undo();
        Ok(
            if let BodyKind::MultiSided {
                patch, continuity, ..
            } = &mut self.bodies[idx].kind
            {
                if !cont_opt.is_empty() {
                    let lvl = match cont_opt.as_str() {
                        "G0" => Continuity::G0,
                        "G1" => Continuity::G1,
                        _ => Continuity::G2,
                    };
                    patch.set_continuity_order(lvl);
                    *continuity = match lvl {
                        Continuity::G0 => "G0".into(),
                        Continuity::G1 => "G1".into(),
                        _ => "G2".into(),
                    };
                }
                if (tan_scale - 1.0).abs() > 1e-4 {
                    patch.scale_ribbon_tangents(None, tan_scale);
                }
                if opt_interior {
                    patch.optimize_interior();
                } else {
                    let mut boundary_center = DVec3::ZERO;
                    for r in patch.ribbons() {
                        boundary_center += r.position.evaluate(0.5).point;
                    }
                    boundary_center = boundary_center / (patch.sides() as f64);
                    patch.center_point = boundary_center + DVec3::new(0.0, 0.0, bubble);
                }
                patch.fullness = fullness;
                let (n_s, gap, _, g2_c) = patch.boundary_loop_report();
                let cont_lbl = continuity.clone();
                self.bodies[idx].cache = build_display_cache(&self.bodies[idx].kind);
                format!(
                    "Updated {n_s}-Sided xNURBS #{id} ({cont_lbl}, G2={g2_c}/{n_s}, gap={gap:.1e}, bubble={bubble:+.2}, fullness={fullness:.2})"
                )
            } else {
                self.undo_stack.pop();
                self.undo_ops.pop();
                return Err("Selected body is not a multi-sided xNURBS patch".into());
            },
        )
    }
}

/// Builds a 4-sided Adaptive Multi-Span xNURBS B-Spline surface with G0/G1/G2 boundary + interior bubble guide.
pub(crate) fn build_adaptive_xnurbs_patch(
    origin: DVec3,
    continuity: &str,
    bubble: f64,
    tension: f64,
) -> Result<kernel_variational::AdaptiveXnurbsResult, String> {
    let half = 2.0;
    let mut constraints = Vec::new();
    let samples = 7usize;
    let want_g1 = continuity == "G1" || continuity == "G2";
    let want_g2 = continuity == "G2";

    // Smooth curved perimeter lying on an analytical dome + saddle boundary
    let edge_pt = |u: f64, v: f64| -> (DVec3, DVec3) {
        let x = origin.x + (2.0 * u - 1.0) * half;
        let y = origin.y + (2.0 * v - 1.0) * half;
        let z = origin.z + 0.35 * ((u * PI).sin() + (v * PI).sin()) * 0.5;
        let dz_dx = (0.35 * 0.5 * PI * (u * PI).cos()) / (2.0 * half);
        let dz_dy = (0.35 * 0.5 * PI * (v * PI).cos()) / (2.0 * half);
        let normal = DVec3::new(-dz_dx, -dz_dy, 1.0).normalize();
        (DVec3::new(x, y, z), normal)
    };

    for side in 0..4 {
        for k in 0..samples {
            let s = k as f64 / (samples - 1) as f64;
            let (u, v) = match side {
                0 => (s, 0.0),
                1 => (s, 1.0),
                2 => (0.0, s),
                _ => (1.0, s),
            };
            let (pt, n) = edge_pt(u, v);
            constraints.push(GeometricConstraint::Position {
                u,
                v,
                target: pt,
                weight: 1e4,
            });
            if want_g1 {
                constraints.push(GeometricConstraint::TangentPlane {
                    u,
                    v,
                    normal: n,
                    weight: 4e2,
                });
            }
            if want_g2 && k > 0 && k + 1 < samples {
                constraints.push(GeometricConstraint::Curvature {
                    u,
                    v,
                    normal: n,
                    l_uu: -0.15 * bubble,
                    m_uv: 0.0,
                    n_vv: -0.15 * bubble,
                    weight: 40.0,
                });
            }
        }
    }
    // Interior sculptural guide point controlled by `bubble`
    constraints.push(GeometricConstraint::Position {
        u: 0.5,
        v: 0.5,
        target: origin + DVec3::new(0.0, 0.0, 0.35 + bubble),
        weight: 2.5e3,
    });

    let cfg = AdaptiveXnurbsConfig {
        degree: 3,
        initial_spans: 3,
        max_refinements: 2,
        bend_weight: tension.clamp(0.1, 2.0),
        mvs_weight: 0.06 * tension.clamp(0.1, 2.0),
        ..AdaptiveXnurbsConfig::default()
    };
    solve_adaptive_xnurbs(cfg, &constraints).map_err(|e| format!("xNURBS solver error: {e:?}"))
}

/// Builds a genuine 3-, 5-, or 6-sided Várady-Salvi-Vaitkus transfinite ribbon xNURBS patch!
pub(crate) fn build_multisided_xnurbs_patch(
    origin: DVec3,
    sides: usize,
    continuity: &str,
    bubble: f64,
    tension: f64,
) -> Result<MultiSidedPatch, String> {
    let n = sides.clamp(3, 6);
    let radius = 2.2;
    let corners: Vec<DVec3> = (0..n)
        .map(|i| {
            let a = TAU * (i as f64) / (n as f64);
            let wave = 0.22 * ((i as f64) * 1.7).sin();
            origin + DVec3::new(radius * a.cos(), radius * a.sin(), wave)
        })
        .collect();

    let mut ribbons = Vec::with_capacity(n);
    for i in 0..n {
        let p0 = corners[i];
        let p3 = corners[(i + 1) % n];
        let mid = (p0 + p3) * 0.5;
        let radial_out = (mid - origin).normalize();
        let chord = (p3 - p0).length();
        let p1 = p0 + (p3 - p0) * 0.33 + radial_out * (0.12 * chord) + DVec3::Z * (0.14 * bubble);
        let p2 = p0 + (p3 - p0) * 0.67 + radial_out * (0.12 * chord) + DVec3::Z * (0.14 * bubble);
        let pos = BezierCurve::new(vec![p0, p1, p2, p3]).map_err(|e| format!("{e:?}"))?;

        let inward = (origin - mid).normalize() * (chord * 0.75) + DVec3::Z * (bubble * 0.45);
        let ribbon = match continuity {
            "G0" => BoundaryRibbon::from_curve(pos),
            "G1" => {
                let d1 = BezierCurve::new(vec![inward, inward]).map_err(|e| format!("{e:?}"))?;
                BoundaryRibbon::from_curve_g1(pos, d1)
            }
            _ => {
                let d1 = BezierCurve::new(vec![inward, inward]).map_err(|e| format!("{e:?}"))?;
                let d2 = BezierCurve::new(vec![
                    DVec3::Z * (-0.35 * bubble),
                    DVec3::Z * (-0.35 * bubble),
                ])
                .map_err(|e| format!("{e:?}"))?;
                BoundaryRibbon::from_curve_g2(pos, d1, d2)
            }
        };
        ribbons.push(ribbon);
    }

    let mut patch = MultiSidedPatch::new(ribbons, 1e-4).map_err(|e| format!("{e}"))?;
    patch.fullness = tension.clamp(0.15, 1.3);
    patch.center_point.z += bubble;
    Ok(patch)
}

/// Fits a genuine Várady–Salvi–Vaitkus N-sided xNURBS `MultiSidedPatch` directly across 3..=6
/// real user-selected 3D boundary curves (auto-ordering and auto-orienting them into a closed loop!).
fn build_multisided_patch_from_curves(
    curves: &[NurbsCurve],
    continuity: &str,
    bubble: f64,
    tension: f64,
) -> Result<MultiSidedPatch, String> {
    let n = curves.len();
    if !(3..=6).contains(&n) {
        return Err("Multi-sided xNURBS curve fit requires 3 to 6 boundary curves".into());
    }
    // Order curves into a continuous closed loop
    let mut remaining: Vec<NurbsCurve> = curves.to_vec();
    let mut ordered: Vec<NurbsCurve> = vec![remaining.remove(0)];
    while !remaining.is_empty() {
        let cur_end = {
            let c = ordered.last().unwrap();
            c.evaluate(c.domain().1).point
        };
        let mut best: Option<(usize, bool, f64)> = None;
        for (i, cand) in remaining.iter().enumerate() {
            let (t0, t1) = cand.domain();
            let d_fwd = (cur_end - cand.evaluate(t0).point).length();
            let d_rev = (cur_end - cand.evaluate(t1).point).length();
            if best.is_none_or(|b| d_fwd < b.2) {
                best = Some((i, false, d_fwd));
            }
            if best.is_none_or(|b| d_rev < b.2) {
                best = Some((i, true, d_rev));
            }
        }
        let (idx, flip, _) = best.unwrap();
        let mut seg = remaining.remove(idx);
        if flip {
            seg = seg.reverse();
        }
        ordered.push(seg);
    }

    // Fit exact cubic Bezier curve to each ordered boundary curve, snapping corners cleanly
    let mut bezs: Vec<[DVec3; 4]> = Vec::with_capacity(n);
    for c in &ordered {
        let (t0, t1) = c.domain();
        let q0 = c.evaluate(t0).point;
        let q1 = c.evaluate(t0 + (t1 - t0) / 3.0).point;
        let q2 = c.evaluate(t0 + 2.0 * (t1 - t0) / 3.0).point;
        let q3 = c.evaluate(t1).point;
        // Exact cubic Bezier interpolating q0, q1, q2, q3 at t = 0, 1/3, 2/3, 1
        let b1 = (-5.0 * q0 + 18.0 * q1 - 9.0 * q2 + 2.0 * q3) / 6.0;
        let b2 = (2.0 * q0 - 9.0 * q1 + 18.0 * q2 - 5.0 * q3) / 6.0;
        bezs.push([q0, b1, b2, q3]);
    }
    // Snap consecutive corners to shared exact midpoint for airtight G0 loop closure
    for i in 0..n {
        let next = (i + 1) % n;
        let shared = (bezs[i][3] + bezs[next][0]) * 0.5;
        bezs[i][3] = shared;
        bezs[next][0] = shared;
    }

    let corners: Vec<DVec3> = bezs.iter().map(|b| b[0]).collect();
    let center = corners.iter().copied().fold(DVec3::ZERO, |a, b| a + b) / (n as f64);
    let loop_n = shape::plane_normal(&corners);

    let mut ribbons = Vec::with_capacity(n);
    for b in &bezs {
        let pos = BezierCurve::new(b.to_vec()).map_err(|e| format!("{e:?}"))?;
        let mid = pos.evaluate(0.5).point;
        let chord = (b[3] - b[0]).length().max(0.1);
        let to_center = center - mid;
        let inward_dir = if to_center.length_squared() > 1e-10 {
            to_center.normalize()
        } else {
            DVec3::X
        };
        let inward = inward_dir * (chord * 0.75) + loop_n * (bubble * 0.45);
        let ribbon = match continuity {
            "G0" => BoundaryRibbon::from_curve(pos),
            "G1" => {
                let d1 = BezierCurve::new(vec![inward, inward]).map_err(|e| format!("{e:?}"))?;
                BoundaryRibbon::from_curve_g1(pos, d1)
            }
            _ => {
                let d1 = BezierCurve::new(vec![inward, inward]).map_err(|e| format!("{e:?}"))?;
                let d2 =
                    BezierCurve::new(vec![loop_n * (-0.35 * bubble), loop_n * (-0.35 * bubble)])
                        .map_err(|e| format!("{e:?}"))?;
                BoundaryRibbon::from_curve_g2(pos, d1, d2)
            }
        };
        ribbons.push(ribbon);
    }

    let mut patch = MultiSidedPatch::new(ribbons, 1e-2).map_err(|e| format!("{e}"))?;
    patch.fullness = tension.clamp(0.15, 1.3);
    patch.center_point += loop_n * bubble;
    Ok(patch)
}
