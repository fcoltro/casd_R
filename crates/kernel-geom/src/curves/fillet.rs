//! Rounds between two curves: an arc, or a shape that keeps the curvature even.

use kernel_math::DVec3;

use crate::curves::bezier::CurveEnd;
use crate::curves::blend::{BlendCurveConfig, CurveContinuity, blend_curves};
use crate::curves::nurbs::NurbsCurve;
use crate::frame::Axis3;
use crate::traits::{GeomError, ParametricCurve};

/// Alias **Curve Fillet** mode: circular `G1` arc or Class-A `G2` freeform curvature fillet.
#[derive(Debug, Clone, Copy, PartialEq)]
pub enum CurveFilletMode {
    /// Exact rational quadratic circular arc of constant radius `R` (`G1`).
    CircularG1 { radius: f64 },
    /// Class-A single-span Degree-5 `G2` fillet with Alias Form Factor (`0.2..=2.0`, default `1.0`).
    CurvatureG2 { radius: f64, form_factor: f64 },
}

/// Result of Alias **Curve Fillet** (`fillet_curves`).
#[derive(Debug, Clone)]
pub struct CurveFilletResult {
    /// The NURBS fillet curve connecting the trimmed ends.
    pub fillet: NurbsCurve,
    /// Trimmed input `curve_a` ending cleanly at the fillet start.
    pub trimmed_a: NurbsCurve,
    /// Trimmed input `curve_b` starting/ending cleanly at the fillet end.
    pub trimmed_b: NurbsCurve,
    /// Trim parameter on `curve_a`.
    pub trim_t_a: f64,
    /// Trim parameter on `curve_b`.
    pub trim_t_b: f64,
    /// Detected corner intersection point of the input curves.
    pub corner_point: DVec3,
}

/// Alias **Curve Fillet**: detects the intersection/closest corner between two curves, computes
/// exact trim setbacks, and constructs either an exact rational `G1` circular arc or a Class-A
/// Degree-5 `G2` curvature-continuous fillet with Form Factor.
pub fn fillet_curves(
    curve_a: &NurbsCurve,
    curve_b: &NurbsCurve,
    mode: CurveFilletMode,
) -> Result<CurveFilletResult, GeomError> {
    let (radius, form_factor, is_g2) = match mode {
        CurveFilletMode::CircularG1 { radius } => (radius, 1.0, false),
        CurveFilletMode::CurvatureG2 {
            radius,
            form_factor,
        } => (radius, form_factor, true),
    };
    if !(radius > 0.0 && radius.is_finite()) {
        return Err(GeomError::InvalidParameter(
            "fillet radius must be positive",
        ));
    }
    if !(form_factor > 0.05 && form_factor <= 3.0 && form_factor.is_finite()) {
        return Err(GeomError::InvalidParameter(
            "fillet form_factor must lie in (0.05, 3.0]",
        ));
    }

    // 1. Find closest/intersection corner (ta0, tb0) via grid + Gauss-Newton
    let (a0, a1) = curve_a.domain();
    let (b0, b1) = curve_b.domain();
    let mut best_ta = a1;
    let mut best_tb = b0;
    let mut best_d2 = f64::INFINITY;
    for ia in 0..=24 {
        let ta = a0 + (a1 - a0) * (ia as f64) / 24.0;
        let pa = curve_a.evaluate(ta).point;
        for ib in 0..=24 {
            let tb = b0 + (b1 - b0) * (ib as f64) / 24.0;
            let d2 = (pa - curve_b.evaluate(tb).point).length_squared();
            if d2 < best_d2 {
                best_d2 = d2;
                best_ta = ta;
                best_tb = tb;
            }
        }
    }
    let mut ta_c = best_ta;
    let mut tb_c = best_tb;
    for _ in 0..24 {
        let ea = curve_a.evaluate(ta_c);
        let eb = curve_b.evaluate(tb_c);
        let r = ea.point - eb.point;
        if r.length() < 1e-12 {
            break;
        }
        let j0 = ea.d1;
        let j1 = -eb.d1;
        let h00 = j0.dot(j0) + 1e-12;
        let h01 = j0.dot(j1);
        let h11 = j1.dot(j1) + 1e-12;
        let det = h00 * h11 - h01 * h01;
        if det.abs() < 1e-24 {
            break;
        }
        let g0 = -j0.dot(r);
        let g1 = -j1.dot(r);
        let dta = ((h11 * g0 - h01 * g1) / det).clamp(-0.2 * (a1 - a0), 0.2 * (a1 - a0));
        let dtb = ((-h01 * g0 + h00 * g1) / det).clamp(-0.2 * (b1 - b0), 0.2 * (b1 - b0));
        ta_c = (ta_c + dta).clamp(a0, a1);
        tb_c = (tb_c + dtb).clamp(b0, b1);
    }
    let ea_c = curve_a.evaluate(ta_c);
    let eb_c = curve_b.evaluate(tb_c);
    let corner_point = 0.5 * (ea_c.point + eb_c.point);
    if (ea_c.point - eb_c.point).length() > radius * 0.25 + 1e-4 {
        return Err(GeomError::InvalidParameter(
            "curves do not intersect closely enough to fillet",
        ));
    }

    // Choose the longer branch of each curve away from the corner as the kept branch
    let keep_a_low = (ta_c - a0) >= (a1 - ta_c);
    let keep_b_low = (tb_c - b0) >= (b1 - tb_c);

    let dir_a_away = {
        let t = ea_c.d1.normalize();
        if keep_a_low { -t } else { t }
    };
    let dir_b_away = {
        let t = eb_c.d1.normalize();
        if keep_b_low { -t } else { t }
    };

    let cos_ang = dir_a_away.dot(dir_b_away).clamp(-1.0, 1.0);
    let corner_angle = cos_ang.acos();
    if corner_angle < 1e-4 || (std::f64::consts::PI - corner_angle) < 1e-4 {
        return Err(GeomError::InvalidParameter(
            "collinear curves cannot form a corner fillet",
        ));
    }

    let plane_n = dir_a_away.cross(dir_b_away).normalize();
    let half_ang = 0.5 * corner_angle;
    let base_setback = radius / half_ang.tan();
    let setback = if is_g2 {
        base_setback * (1.0 + 0.35 * form_factor)
    } else {
        base_setback
    };

    // Walk arc-length `setback` away from the corner on each curve
    let advance_by_arc =
        |c: &NurbsCurve, t_start: f64, go_lower: bool, dist: f64| -> Result<f64, GeomError> {
            let (d0, d1) = c.domain();
            let mut t = t_start;
            let mut rem = dist;
            for _ in 0..32 {
                let speed = c.evaluate(t).d1.length().max(1e-12);
                let step = (rem / speed).min(0.2 * (d1 - d0));
                let t_next = if go_lower { t - step } else { t + step };
                if t_next <= d0 + 1e-9 || t_next >= d1 - 1e-9 {
                    return Err(GeomError::InvalidParameter(
                        "fillet radius too large for curve length",
                    ));
                }
                let seg = (c.evaluate(t_next).point - c.evaluate(t).point).length();
                t = t_next;
                rem -= seg;
                if rem <= 1e-9 {
                    break;
                }
            }
            Ok(t)
        };

    let mut trim_t_a = advance_by_arc(curve_a, ta_c, keep_a_low, setback)?;
    let mut trim_t_b = advance_by_arc(curve_b, tb_c, keep_b_low, setback)?;

    // For circular G1 fillets on curved inputs, refine (trim_t_a, trim_t_b) so the offset circles
    // C_A(ta) + R*n_a and C_B(tb) + R*n_b coincide exactly at the rolling-circle center!
    let inward_normal = |tang_away: DVec3, toward_other: DVec3| -> DVec3 {
        let cand = plane_n.cross(tang_away).normalize();
        if cand.dot(toward_other) >= 0.0 {
            cand
        } else {
            -cand
        }
    };

    if !is_g2 {
        for _ in 0..16 {
            let ea = curve_a.evaluate(trim_t_a);
            let eb = curve_b.evaluate(trim_t_b);
            let ta_away = if keep_a_low {
                -ea.d1.normalize()
            } else {
                ea.d1.normalize()
            };
            let tb_away = if keep_b_low {
                -eb.d1.normalize()
            } else {
                eb.d1.normalize()
            };
            let na = inward_normal(ta_away, eb.point - ea.point);
            let nb = inward_normal(tb_away, ea.point - eb.point);
            let ca = ea.point + na * radius;
            let cb = eb.point + nb * radius;
            let res = ca - cb;
            if res.length() < 1e-11 {
                break;
            }
            // Finite-difference 2x2 Gauss-Newton step on offset center mismatch
            let eps_a = 1e-6 * (a1 - a0);
            let eps_b = 1e-6 * (b1 - b0);
            let ea_p = curve_a.evaluate((trim_t_a + eps_a).min(a1));
            let ta_p = if keep_a_low {
                -ea_p.d1.normalize()
            } else {
                ea_p.d1.normalize()
            };
            let na_p = inward_normal(ta_p, eb.point - ea_p.point);
            let j0 = ((ea_p.point + na_p * radius) - ca) / eps_a;

            let eb_p = curve_b.evaluate((trim_t_b + eps_b).min(b1));
            let tb_p = if keep_b_low {
                -eb_p.d1.normalize()
            } else {
                eb_p.d1.normalize()
            };
            let nb_p = inward_normal(tb_p, ea.point - eb_p.point);
            let j1 = -((eb_p.point + nb_p * radius) - cb) / eps_b;

            let h00 = j0.dot(j0) + 1e-12;
            let h01 = j0.dot(j1);
            let h11 = j1.dot(j1) + 1e-12;
            let det = h00 * h11 - h01 * h01;
            if det.abs() < 1e-22 {
                break;
            }
            let g0 = -j0.dot(res);
            let g1 = -j1.dot(res);
            let dta = ((h11 * g0 - h01 * g1) / det).clamp(-0.1 * (a1 - a0), 0.1 * (a1 - a0));
            let dtb = ((-h01 * g0 + h00 * g1) / det).clamp(-0.1 * (b1 - b0), 0.1 * (b1 - b0));
            trim_t_a = (trim_t_a + dta).clamp(a0 + 1e-7, a1 - 1e-7);
            trim_t_b = (trim_t_b + dtb).clamp(b0 + 1e-7, b1 - 1e-7);
        }
    }

    let trimmed_a = if keep_a_low {
        curve_a.split(trim_t_a)?.0
    } else {
        curve_a.split(trim_t_a)?.1
    };
    let trimmed_b = if keep_b_low {
        curve_b.split(trim_t_b)?.0
    } else {
        curve_b.split(trim_t_b)?.1
    };

    let fillet = if is_g2 {
        blend_curves(
            &trimmed_a,
            &trimmed_b,
            BlendCurveConfig {
                end_a: if keep_a_low {
                    CurveEnd::End
                } else {
                    CurveEnd::Start
                },
                end_b: if keep_b_low {
                    CurveEnd::End
                } else {
                    CurveEnd::Start
                },
                continuity_a: CurveContinuity::G2,
                continuity_b: CurveContinuity::G2,
                scale_a: 0.75 * form_factor,
                scale_b: 0.75 * form_factor,
                min_degree: 5,
            },
        )?
    } else {
        let ea = curve_a.evaluate(trim_t_a);
        let eb = curve_b.evaluate(trim_t_b);
        let ta_away = if keep_a_low {
            -ea.d1.normalize()
        } else {
            ea.d1.normalize()
        };
        let tb_away = if keep_b_low {
            -eb.d1.normalize()
        } else {
            eb.d1.normalize()
        };
        let na = inward_normal(ta_away, eb.point - ea.point);
        let nb = inward_normal(tb_away, ea.point - eb.point);
        let center = 0.5 * ((ea.point + na * radius) + (eb.point + nb * radius));
        let x_ax = (ea.point - center).normalize();
        let mut z_ax = (ea.point - center).cross(eb.point - center);
        if z_ax.length_squared() < 1e-18 {
            z_ax = plane_n;
        } else {
            z_ax = z_ax.normalize();
        }
        let y_ax = z_ax.cross(x_ax).normalize();
        let end_local = eb.point - center;
        let sweep = end_local.dot(y_ax).atan2(end_local.dot(x_ax));
        let sweep_pos = if sweep < 0.0 {
            sweep + std::f64::consts::TAU
        } else {
            sweep
        };
        let frame = Axis3 {
            origin: center,
            x_axis: x_ax,
            y_axis: y_ax,
            z_axis: z_ax,
        };
        NurbsCurve::arc(frame, radius, 0.0, sweep_pos)?
    };

    Ok(CurveFilletResult {
        fillet,
        trimmed_a,
        trimmed_b,
        trim_t_a,
        trim_t_b,
        corner_point,
    })
}
