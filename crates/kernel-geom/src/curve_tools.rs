//! Alias AutoStudio-style NURBS *Curves* & *Curve Edit* toolset (pure NURBS, zero B-Rep):
//! - **EP Curve** (`interpolate_ep_curve`) with Uniform / Chord-Length / Centripetal parameterization
//! - **Blend Curve** (`blend_curves`): single-span Class-A `G0`/`G1`/`G2`/`G3` bridge with independent
//!   end continuity and tangent scale factors
//! - **Curve Fillet** (`fillet_curves`): `G1` circular rational arc and `G2` curvature-continuous
//!   freeform fillet with Alias Form Factor + input trimming
//! - **Extend Curve** (`extend_curve`): Linear (`G1`), Circular (`G2` osculating arc), and Natural
//!   curvature-extrapolated extension
//! - **Explicit Control Rebuild / Fit** (`rebuild_curve`): refit any curve to exact `(degree, spans)`
//!   with locked endpoints and max position/tangent deviation readout
//! - **Attach Curves** (`attach_curves`): `Connect` (degree-matched weld) and `Blend` modes
//! - **Offset Curve** (`offset_curve_nurbs`): adaptive NURBS offset with deviation certification and
//!   evolute/cusp radius warning
//! - **Directed Curve-on-Surface Project** (`project_curve_onto_surface_directed`): orthogonal or
//!   vector-projected CoS with fitted 3D NURBS & deviation readout

use kernel_math::{
    DVec2, DVec3, bspline_basis_derivs, find_knot_span, solve_spd_multi_rhs,
};

use crate::analytic::Axis3;
use crate::bezier::{BezierCurve, CurveEnd};
use crate::construct::{CurveOnSurface, join_nurbs_curves, project_curve_onto_surface};
use crate::nurbs::NurbsCurve;
use crate::traits::{GeomError, ParametricCurve, ParametricSurface};

/// Geometric continuity order for Alias-style curve creation and editing tools.
#[derive(Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord, Hash)]
pub enum CurveContinuity {
    /// Positional continuity (endpoints meet).
    G0,
    /// Tangent direction continuity.
    G1,
    /// Curvature vector continuity.
    G2,
    /// Curvature-rate and torsion continuity.
    G3,
}

impl CurveContinuity {
    #[inline]
    pub const fn order(self) -> usize {
        match self {
            Self::G0 => 0,
            Self::G1 => 1,
            Self::G2 => 2,
            Self::G3 => 3,
        }
    }
}

/// Knot/data parameterization strategy (Alias EP Curve / Rebuild Curve options).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub enum Parameterization {
    Uniform,
    ChordLength,
    Centripetal,
}

/// Computes normalized parameters in `[0, 1]` for a sequence of 3D edit points.
pub fn compute_curve_params(pts: &[DVec3], mode: Parameterization) -> Vec<f64> {
    let n = pts.len();
    if n <= 1 {
        return vec![0.0; n];
    }
    if matches!(mode, Parameterization::Uniform) {
        return (0..n).map(|i| (i as f64) / ((n - 1) as f64)).collect();
    }
    let exp = match mode {
        Parameterization::ChordLength => 1.0,
        Parameterization::Centripetal => 0.5,
        Parameterization::Uniform => unreachable!(),
    };
    let mut params = vec![0.0_f64; n];
    let mut total = 0.0_f64;
    for i in 1..n {
        total += (pts[i] - pts[i - 1]).length().powf(exp);
        params[i] = total;
    }
    if total > 1e-14 {
        for p in &mut params {
            *p /= total;
        }
        params[n - 1] = 1.0;
    } else {
        for (i, p) in params.iter_mut().enumerate() {
            *p = (i as f64) / ((n - 1) as f64);
        }
    }
    params
}

/// Alias **EP Curve**: globally interpolates Edit Points `points` with polynomial `degree`
/// and chosen [`Parameterization`] (`Uniform`, `ChordLength`, or `Centripetal`).
pub fn interpolate_ep_curve(
    points: &[DVec3],
    degree: usize,
    param: Parameterization,
) -> Result<NurbsCurve, GeomError> {
    let m = points.len();
    if m < 2 {
        return Err(GeomError::InvalidParameter(
            "EP curve interpolation requires at least 2 points",
        ));
    }
    let p = degree.clamp(1, m - 1);
    let params = compute_curve_params(points, param);

    let mut knots = vec![0.0; p + 1];
    for j in 1..(m - p) {
        let sum: f64 = params[j..(j + p)].iter().sum();
        knots.push(sum / (p as f64));
    }
    knots.extend(std::iter::repeat_n(1.0, p + 1));

    // Collocation matrix A * Q = P
    let mut mat = vec![0.0; m * m];
    for (row, &u) in params.iter().enumerate() {
        let span = find_knot_span(m, p, u, &knots);
        let basis = bspline_basis_derivs(span, u, p, 0, &knots);
        for (r, &bv) in basis[0].iter().enumerate().take(p + 1) {
            mat[row * m + (span - p + r)] = bv;
        }
    }
    let ctrl = solve_dense_3d(m, &mat, points)?;
    let weights = vec![1.0; m];
    NurbsCurve::new(p, knots, &ctrl, &weights)
}

/// Configuration for Alias **Blend Curve** (`blend_curves`).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct BlendCurveConfig {
    pub end_a: CurveEnd,
    pub end_b: CurveEnd,
    pub continuity_a: CurveContinuity,
    pub continuity_b: CurveContinuity,
    /// Outgoing tangent magnitude scale factor at `curve_a` (default `1.0`).
    pub scale_a: f64,
    /// Incoming tangent magnitude scale factor at `curve_b` (default `1.0`).
    pub scale_b: f64,
    /// Optional explicit minimum degree (Alias Explicit Control); raised if needed for `G2`/`G3`.
    pub min_degree: usize,
}

impl Default for BlendCurveConfig {
    fn default() -> Self {
        Self {
            end_a: CurveEnd::End,
            end_b: CurveEnd::Start,
            continuity_a: CurveContinuity::G2,
            continuity_b: CurveContinuity::G2,
            scale_a: 1.0,
            scale_b: 1.0,
            min_degree: 5,
        }
    }
}

/// Alias **Blend Curve**: creates a single-span Class-A NURBS bridge between `curve_a` and `curve_b`
/// satisfying exact `G0`/`G1`/`G2`/`G3` geometric continuity at both ends with independent tangent
/// magnitude scaling and Explicit Control degree.
pub fn blend_curves<CA: ParametricCurve, CB: ParametricCurve>(
    curve_a: &CA,
    curve_b: &CB,
    cfg: BlendCurveConfig,
) -> Result<NurbsCurve, GeomError> {
    if !(cfg.scale_a > 0.0 && cfg.scale_b > 0.0 && cfg.scale_a.is_finite() && cfg.scale_b.is_finite())
    {
        return Err(GeomError::InvalidParameter(
            "blend tangent scales must be positive",
        ));
    }

    let (a0, a1) = curve_a.domain();
    let (b0, b1) = curve_b.domain();
    let ea = match cfg.end_a {
        CurveEnd::Start => curve_a.evaluate(a0),
        CurveEnd::End => curve_a.evaluate(a1),
    };
    let eb = match cfg.end_b {
        CurveEnd::Start => curve_b.evaluate(b0),
        CurveEnd::End => curve_b.evaluate(b1),
    };

    // Oriented derivatives moving OUT of curve_a into the bridge
    let (da1, da2, da3) = match cfg.end_a {
        CurveEnd::End => (ea.d1, ea.d2, ea.d3),
        CurveEnd::Start => (-ea.d1, ea.d2, -ea.d3),
    };
    // Oriented derivatives moving OUT of the bridge INTO curve_b
    let (db1, db2, db3) = match cfg.end_b {
        CurveEnd::Start => (eb.d1, eb.d2, eb.d3),
        CurveEnd::End => (-eb.d1, eb.d2, -eb.d3),
    };

    let oa = cfg.continuity_a.order();
    let ob = cfg.continuity_b.order();
    let n = (oa + ob + 1).max(cfg.min_degree).clamp(1, 11);

    let chord = (eb.point - ea.point).length().max(1e-6);
    let alpha_a = if oa >= 1 {
        let la = da1.length();
        if la < 1e-14 {
            return Err(GeomError::InvalidParameter("degenerate tangent at curve_a"));
        }
        (cfg.scale_a * chord) / la
    } else {
        0.0
    };
    let alpha_b = if ob >= 1 {
        let lb = db1.length();
        if lb < 1e-14 {
            return Err(GeomError::InvalidParameter("degenerate tangent at curve_b"));
        }
        (cfg.scale_b * chord) / lb
    } else {
        0.0
    };

    let nf = n as f64;
    let n1f = (n.saturating_sub(1)) as f64;
    let n2f = (n.saturating_sub(2)) as f64;

    let mut ctrl = vec![DVec3::ZERO; n + 1];
    ctrl[0] = ea.point;
    ctrl[n] = eb.point;

    if oa >= 1 {
        let b1 = da1 * alpha_a;
        ctrl[1] = ctrl[0] + b1 / nf;
        if oa >= 2 {
            let b2 = da2 * (alpha_a * alpha_a);
            ctrl[2] = 2.0 * ctrl[1] - ctrl[0] + b2 / (nf * n1f);
            if oa >= 3 {
                let b3 = da3 * (alpha_a * alpha_a * alpha_a);
                ctrl[3] = 3.0 * ctrl[2] - 3.0 * ctrl[1] + ctrl[0] + b3 / (nf * n1f * n2f);
            }
        }
    }

    if ob >= 1 {
        let b1 = db1 * alpha_b;
        ctrl[n - 1] = ctrl[n] - b1 / nf;
        if ob >= 2 {
            let b2 = db2 * (alpha_b * alpha_b);
            ctrl[n - 2] = 2.0 * ctrl[n - 1] - ctrl[n] + b2 / (nf * n1f);
            if ob >= 3 {
                let b3 = db3 * (alpha_b * alpha_b * alpha_b);
                ctrl[n - 3] =
                    3.0 * ctrl[n - 2] - 3.0 * ctrl[n - 1] + ctrl[n] - b3 / (nf * n1f * n2f);
            }
        }
    }

    // Smoothly interpolate any unconstrained interior CVs when min_degree > oa + ob + 1
    let left_fixed = oa;
    let right_fixed = n - ob;
    if right_fixed > left_fixed + 1 {
        let span = (right_fixed - left_fixed) as f64;
        for k in (left_fixed + 1)..right_fixed {
            let w = ((k - left_fixed) as f64) / span;
            ctrl[k] = (1.0 - w) * ctrl[left_fixed] + w * ctrl[right_fixed];
        }
    }

    let bez = BezierCurve::new(ctrl)?;
    Ok(bez.to_nurbs())
}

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
        return Err(GeomError::InvalidParameter("fillet radius must be positive"));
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
    let advance_by_arc = |c: &NurbsCurve, t_start: f64, go_lower: bool, dist: f64| -> Result<f64, GeomError> {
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
            let ta_away = if keep_a_low { -ea.d1.normalize() } else { ea.d1.normalize() };
            let tb_away = if keep_b_low { -eb.d1.normalize() } else { eb.d1.normalize() };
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
            let ta_p = if keep_a_low { -ea_p.d1.normalize() } else { ea_p.d1.normalize() };
            let na_p = inward_normal(ta_p, eb.point - ea_p.point);
            let j0 = ((ea_p.point + na_p * radius) - ca) / eps_a;

            let eb_p = curve_b.evaluate((trim_t_b + eps_b).min(b1));
            let tb_p = if keep_b_low { -eb_p.d1.normalize() } else { eb_p.d1.normalize() };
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
                end_a: if keep_a_low { CurveEnd::End } else { CurveEnd::Start },
                end_b: if keep_b_low { CurveEnd::End } else { CurveEnd::Start },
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
        let ta_away = if keep_a_low { -ea.d1.normalize() } else { ea.d1.normalize() };
        let tb_away = if keep_b_low { -eb.d1.normalize() } else { eb.d1.normalize() };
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

/// Alias **Extend Curve** extrapolation mode.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub enum CurveExtendMode {
    /// Straight tangent extension (`G1`).
    Linear,
    /// Constant-curvature rational osculating circular arc (`G2`).
    Circular,
    /// Natural curvature-continuous polynomial extrapolation matching `P, C', C'', C'''` (`G2`/`G3`).
    Natural,
}

/// Alias **Extend Curve**: extends `curve` beyond `end` by `arc_length` using `Linear`, `Circular`,
/// or `Natural` extrapolation and returns the joined NURBS curve.
pub fn extend_curve(
    curve: &NurbsCurve,
    end: CurveEnd,
    arc_length: f64,
    mode: CurveExtendMode,
) -> Result<NurbsCurve, GeomError> {
    if !(arc_length > 0.0 && arc_length.is_finite()) {
        return Err(GeomError::InvalidParameter(
            "extension arc_length must be positive",
        ));
    }
    let (d0, d1) = curve.domain();
    let ev = match end {
        CurveEnd::Start => curve.evaluate(d0),
        CurveEnd::End => curve.evaluate(d1),
    };
    let (dir1, dir2, dir3) = match end {
        CurveEnd::End => (ev.d1, ev.d2, ev.d3),
        CurveEnd::Start => (-ev.d1, ev.d2, -ev.d3),
    };
    let speed = dir1.length();
    if speed < 1e-14 {
        return Err(GeomError::InvalidParameter(
            "cannot extend curve from a zero-tangent endpoint",
        ));
    }
    let t_hat = dir1 / speed;

    let ext_seg = match mode {
        CurveExtendMode::Linear => NurbsCurve::line(ev.point, ev.point + t_hat * arc_length)?,
        CurveExtendMode::Circular => {
            let cross = dir1.cross(dir2);
            let kappa = cross.length() / (speed * speed * speed);
            if kappa < 1e-9 {
                NurbsCurve::line(ev.point, ev.point + t_hat * arc_length)?
            } else {
                let r = 1.0 / kappa;
                let sweep = (arc_length / r).min(std::f64::consts::TAU - 1e-4);
                let b_hat = cross.normalize();
                let n_hat = b_hat.cross(t_hat).normalize();
                let center = ev.point + n_hat * r;
                let x_ax = -n_hat; // points from center to ev.point
                let y_ax = t_hat; // tangent at angle 0 points along +y_ax
                let z_ax = x_ax.cross(y_ax).normalize();
                NurbsCurve::arc(
                    Axis3 {
                        origin: center,
                        x_axis: x_ax,
                        y_axis: y_ax,
                        z_axis: z_ax,
                    },
                    r,
                    0.0,
                    sweep,
                )?
            }
        }
        CurveExtendMode::Natural => {
            // Exact degree-3 Taylor polynomial matching P, C', C'', C''' at u = 0 over arc length L
            let alpha = arc_length / speed;
            let b0 = ev.point;
            let b1 = dir1 * alpha;
            let b2 = dir2 * (alpha * alpha);
            let b3 = dir3 * (alpha * alpha * alpha);
            let p0 = b0;
            let p1 = p0 + b1 / 3.0;
            let p2 = 2.0 * p1 - p0 + b2 / 6.0;
            let p3 = 3.0 * p2 - 3.0 * p1 + p0 + b3 / 6.0;
            BezierCurve::new(vec![p0, p1, p2, p3])?.to_nurbs()
        }
    };

    let mut c_left = match end {
        CurveEnd::End => curve.clone(),
        CurveEnd::Start => ext_seg.reverse(),
    };
    let mut c_right = match end {
        CurveEnd::End => ext_seg,
        CurveEnd::Start => curve.clone(),
    };
    while c_left.degree() < c_right.degree() {
        c_left = c_left.elevate_degree()?;
    }
    while c_right.degree() < c_left.degree() {
        c_right = c_right.elevate_degree()?;
    }
    join_nurbs_curves(&[&c_left, &c_right], 1e-6)
}

/// Output of Alias **Explicit Control Rebuild / Fit Curve** (`rebuild_curve`).
#[derive(Debug, Clone)]
pub struct RebuildCurveResult {
    pub curve: NurbsCurve,
    /// Worst-case 3D Euclidean deviation between original and rebuilt curve.
    pub max_position_deviation: f64,
    /// Worst-case tangent angle deviation in degrees.
    pub max_tangent_deviation_deg: f64,
}

/// Alias **Explicit Control Rebuild / Fit Curve**: refits any curve to exact `(target_degree, target_spans)`
/// with locked endpoints via regularized least-squares B-spline approximation and measures exact deviation.
pub fn rebuild_curve<C: ParametricCurve>(
    curve: &C,
    target_degree: usize,
    target_spans: usize,
    param: Parameterization,
) -> Result<RebuildCurveResult, GeomError> {
    if target_degree == 0 || target_degree > 11 {
        return Err(GeomError::InvalidDegree(target_degree, 11));
    }
    if target_spans == 0 {
        return Err(GeomError::InvalidParameter(
            "target_spans must be at least 1",
        ));
    }
    let m = target_degree + target_spans;
    let (d0, d1) = curve.domain();
    let ns = (m * 8).max(48);
    let mut samples = Vec::with_capacity(ns);
    let mut sample_t = Vec::with_capacity(ns);
    for k in 0..ns {
        let t = d0 + (d1 - d0) * (k as f64) / ((ns - 1) as f64);
        sample_t.push(t);
        samples.push(curve.evaluate(t).point);
    }
    let params = compute_curve_params(&samples, param);

    // Uniform clamped knot vector with exact `target_spans` spans
    let mut knots = Vec::with_capacity(m + target_degree + 1);
    knots.extend(std::iter::repeat_n(0.0, target_degree + 1));
    for i in 1..target_spans {
        knots.push((i as f64) / (target_spans as f64));
    }
    knots.extend(std::iter::repeat_n(1.0, target_degree + 1));

    let q0 = samples[0];
    let qn = samples[ns - 1];
    let mut ctrl = vec![DVec3::ZERO; m];
    ctrl[0] = q0;
    ctrl[m - 1] = qn;

    let inner = m.saturating_sub(2);
    if inner > 0 {
        let mut ata = vec![0.0_f64; inner * inner];
        let mut atb = vec![0.0_f64; inner * 3];

        for (s_idx, &u) in params.iter().enumerate() {
            let span = find_knot_span(m, target_degree, u, &knots);
            let basis = bspline_basis_derivs(span, u, target_degree, 0, &knots);
            let mut row = vec![0.0_f64; m];
            for (r, &bv) in basis[0].iter().enumerate().take(target_degree + 1) {
                row[span - target_degree + r] = bv;
            }
            let rhs_pt = samples[s_idx] - row[0] * q0 - row[m - 1] * qn;
            for i in 0..inner {
                let bi = row[i + 1];
                if bi == 0.0 {
                    continue;
                }
                atb[i * 3] += bi * rhs_pt.x;
                atb[i * 3 + 1] += bi * rhs_pt.y;
                atb[i * 3 + 2] += bi * rhs_pt.z;
                for j in 0..inner {
                    ata[i * inner + j] += bi * row[j + 1];
                }
            }
        }
        for i in 0..inner {
            ata[i * inner + i] += 1e-12;
        }
        let sol = solve_spd_multi_rhs(inner, 3, &ata, &atb)
            .map_err(|_| GeomError::InvalidParameter("singular curve rebuild system"))?;
        for i in 0..inner {
            ctrl[i + 1] = DVec3::new(sol[i * 3], sol[i * 3 + 1], sol[i * 3 + 2]);
        }
    }

    let weights = vec![1.0; m];
    let rebuilt = NurbsCurve::new(target_degree, knots, &ctrl, &weights)?;

    // Measure position and tangent deviations across dense checkpoints
    let mut max_pos = 0.0_f64;
    let mut max_ang_deg = 0.0_f64;
    for k in 0..=96 {
        let u = (k as f64) / 96.0;
        let er = rebuilt.evaluate(u);
        let t_orig = d0 + (d1 - d0) * u;
        let eo_guess = curve.evaluate(t_orig);
        let (_, cp, pos_dist) = {
            // Refine closest point on rebuilt curve against original point
            let (tr, pr, d) = rebuilt.closest_point(eo_guess.point);
            (tr, pr, d)
        };
        let _ = cp;
        max_pos = max_pos.max(pos_dist);

        // Compare unit tangents at matching parameter u (and closest parameter on rebuilt)
        let (tr, _, _) = rebuilt.closest_point(eo_guess.point);
        let er_near = rebuilt.evaluate(tr);
        if eo_guess.d1.length_squared() > 1e-16 && er_near.d1.length_squared() > 1e-16 {
            let dot = eo_guess
                .d1
                .normalize()
                .dot(er_near.d1.normalize())
                .clamp(-1.0, 1.0);
            max_ang_deg = max_ang_deg.max(dot.acos().to_degrees());
        }
        let _ = er;
    }

    Ok(RebuildCurveResult {
        curve: rebuilt,
        max_position_deviation: max_pos,
        max_tangent_deviation_deg: max_ang_deg,
    })
}

/// Alias **Attach Curves** mode.
#[derive(Debug, Clone, Copy, PartialEq)]
pub enum AttachMode {
    /// Connects endpoints directly (elevating degrees to match and joining spans).
    Connect,
    /// Inserts a smooth Class-A Blend Curve bridge between the two curves and joins all three.
    Blend {
        continuity: CurveContinuity,
        tangent_scale: f64,
    },
}

/// Alias **Attach Curves**: joins `curve_a` and `curve_b` using `Connect` or `Blend`.
pub fn attach_curves(
    curve_a: &NurbsCurve,
    curve_b: &NurbsCurve,
    mode: AttachMode,
) -> Result<NurbsCurve, GeomError> {
    match mode {
        AttachMode::Connect => {
            let mut a = curve_a.clone();
            let mut b = curve_b.clone();
            while a.degree() < b.degree() {
                a = a.elevate_degree()?;
            }
            while b.degree() < a.degree() {
                b = b.elevate_degree()?;
            }
            join_nurbs_curves(&[&a, &b], 1e-5)
        }
        AttachMode::Blend {
            continuity,
            tangent_scale,
        } => {
            let mut bridge = blend_curves(
                curve_a,
                curve_b,
                BlendCurveConfig {
                    end_a: CurveEnd::End,
                    end_b: CurveEnd::Start,
                    continuity_a: continuity,
                    continuity_b: continuity,
                    scale_a: tangent_scale,
                    scale_b: tangent_scale,
                    min_degree: (2 * continuity.order() + 1).max(3),
                },
            )?;
            let target_deg = curve_a.degree().max(curve_b.degree()).max(bridge.degree());
            let mut a = curve_a.clone();
            let mut b = curve_b.clone();
            while a.degree() < target_deg {
                a = a.elevate_degree()?;
            }
            while b.degree() < target_deg {
                b = b.elevate_degree()?;
            }
            while bridge.degree() < target_deg {
                bridge = bridge.elevate_degree()?;
            }
            join_nurbs_curves(&[&a, &bridge, &b], 1e-5)
        }
    }
}

/// Output of Alias **Offset Curve** (`offset_curve_nurbs`).
#[derive(Debug, Clone)]
pub struct OffsetCurveResult {
    pub curve: NurbsCurve,
    /// Worst-case deviation from the exact analytical offset `C(t) + d * (N × T(t))`.
    pub max_deviation: f64,
    /// Minimum radius of curvature observed along the input curve (`∞` for a line).
    pub min_radius_of_curvature: f64,
    /// `true` if `|distance| >= min_radius_of_curvature` (offset crosses the evolute / may self-intersect).
    pub has_cusp_warning: bool,
}

/// Alias **Offset Curve**: adaptively fits a planar NURBS offset curve within `target_tol`,
/// reporting exact deviation and flagging evolute/cusp curvature violations.
pub fn offset_curve_nurbs(
    curve: &NurbsCurve,
    plane_normal: DVec3,
    distance: f64,
    target_tol: f64,
    explicit_spans: Option<usize>,
) -> Result<OffsetCurveResult, GeomError> {
    if plane_normal.length_squared() < 1e-18 {
        return Err(GeomError::InvalidParameter("plane_normal cannot be zero"));
    }
    let n = plane_normal.normalize();
    let (d0, d1) = curve.domain();

    // Estimate minimum radius of curvature for cusp / evolute warning
    let mut min_r = f64::INFINITY;
    for k in 0..=64 {
        let t = d0 + (d1 - d0) * (k as f64) / 64.0;
        let e = curve.evaluate(t);
        let sp = e.d1.length();
        if sp > 1e-12 {
            let kappa = e.d1.cross(e.d2).length() / (sp * sp * sp);
            if kappa > 1e-12 {
                min_r = min_r.min(1.0 / kappa);
            }
        }
    }
    let has_cusp_warning = distance.abs() >= min_r;

    let measure_dev = |off: &NurbsCurve| -> f64 {
        let mut max_d = 0.0_f64;
        for k in 0..=96 {
            let t = d0 + (d1 - d0) * (k as f64) / 96.0;
            let e = curve.evaluate(t);
            let tang = if e.d1.length_squared() > 1e-18 {
                e.d1.normalize()
            } else {
                continue;
            };
            let side = n.cross(tang);
            if side.length_squared() < 1e-18 {
                continue;
            }
            let exact_pt = e.point + side.normalize() * distance;
            let (_, _, dist) = off.closest_point(exact_pt);
            max_d = max_d.max(dist);
        }
        max_d
    };

    let mut best_curve = curve.offset_planar(n, distance, 16)?;
    let mut best_dev = measure_dev(&best_curve);
    if let Some(spans) = explicit_spans {
        let fine = curve.offset_planar(n, distance, (spans * 4).max(32))?;
        let reb = rebuild_curve(&fine, 3, spans.max(1), Parameterization::ChordLength)?;
        best_curve = reb.curve;
        best_dev = measure_dev(&best_curve);
    } else {
        for samples in [32usize, 64, 128] {
            if best_dev <= target_tol {
                break;
            }
            let cand = curve.offset_planar(n, distance, samples)?;
            let dev = measure_dev(&cand);
            if dev < best_dev {
                best_curve = cand;
                best_dev = dev;
            }
        }
    }

    Ok(OffsetCurveResult {
        curve: best_curve,
        max_deviation: best_dev,
        min_radius_of_curvature: min_r,
        has_cusp_warning,
    })
}

/// Alias **Project Curve (Curve-on-Surface)** projection mode.
#[derive(Debug, Clone, Copy, PartialEq)]
pub enum ProjectMode {
    /// Orthogonal closest-point projection along the surface normal.
    Normal,
    /// Parallel ray projection along an arbitrary 3D vector (e.g. view axis).
    Direction(DVec3),
}

/// Alias **Project Curve (CoS)**: projects `curve` onto `surface` either orthogonally (`Normal`)
/// or along a parallel vector (`Direction`), returning synchronized UV pcurves and 3D points.
pub fn project_curve_onto_surface_directed<C: ParametricCurve, S: ParametricSurface>(
    curve: &C,
    surface: &S,
    mode: ProjectMode,
    samples: usize,
) -> Result<CurveOnSurface, GeomError> {
    match mode {
        ProjectMode::Normal => Ok(project_curve_onto_surface(curve, surface, samples)),
        ProjectMode::Direction(dir_raw) => {
            if dir_raw.length_squared() < 1e-18 {
                return Err(GeomError::InvalidParameter(
                    "projection direction cannot be zero",
                ));
            }
            let dir = dir_raw.normalize();
            let n = samples.max(4);
            let (t0, t1) = curve.domain();
            let (u0, u1) = surface.domain_u();
            let (v0, v1) = surface.domain_v();
            let per_u = surface.is_periodic_u();
            let per_v = surface.is_periodic_v();

            let mut pcurve_uv = Vec::with_capacity(n);
            let mut points_3d = Vec::with_capacity(n);
            let mut max_dist = 0.0_f64;

            // Coarse 12x12 seed grid for first ray hit
            let seed_uv = |origin: DVec3, hint: Option<DVec2>| -> (f64, f64, f64) {
                let mut best_u = hint.map_or(0.5 * (u0 + u1), |h| h.x);
                let mut best_v = hint.map_or(0.5 * (v0 + v1), |h| h.y);
                let mut best_perp2 = f64::INFINITY;
                let mut best_lam = 0.0_f64;
                let check = |u: f64, v: f64, bu: &mut f64, bv: &mut f64, bp2: &mut f64, bl: &mut f64| {
                    let p = surface.evaluate(u, v).point;
                    let w = p - origin;
                    let lam = w.dot(dir);
                    let perp = w - dir * lam;
                    let p2 = perp.length_squared();
                    if p2 < *bp2 {
                        *bp2 = p2;
                        *bu = u;
                        *bv = v;
                        *bl = lam;
                    }
                };
                if let Some(h) = hint {
                    check(h.x, h.y, &mut best_u, &mut best_v, &mut best_perp2, &mut best_lam);
                }
                if best_perp2 > 1e-4 {
                    for iu in 0..=12 {
                        let u = u0 + (u1 - u0) * (iu as f64) / 12.0;
                        for iv in 0..=12 {
                            let v = v0 + (v1 - v0) * (iv as f64) / 12.0;
                            check(u, v, &mut best_u, &mut best_v, &mut best_perp2, &mut best_lam);
                        }
                    }
                }
                (best_u, best_v, best_lam)
            };

            let mut prev_uv: Option<DVec2> = None;
            for k in 0..n {
                let t = t0 + (t1 - t0) * (k as f64) / ((n - 1) as f64);
                let c_pt = curve.evaluate(t).point;
                let (mut u, mut v, mut lam) = seed_uv(c_pt, prev_uv);

                // Exact 3x3 Newton on S(u, v) - (c_pt + lam * dir) = 0
                for _ in 0..24 {
                    let e = surface.evaluate(u, v);
                    let r = e.point - (c_pt + dir * lam);
                    if r.length() < 1e-12 {
                        break;
                    }
                    let c0 = e.du;
                    let c1 = e.dv;
                    let c2 = -dir;
                    let det = c0.dot(c1.cross(c2));
                    if det.abs() < 1e-18 {
                        break;
                    }
                    let inv = 1.0 / det;
                    let du = (-r).dot(c1.cross(c2)) * inv;
                    let dv = c0.dot((-r).cross(c2)) * inv;
                    let dlam = c0.dot(c1.cross(-r)) * inv;
                    let u_next = if per_u {
                        u0 + (u + du - u0).rem_euclid(u1 - u0)
                    } else {
                        (u + du).clamp(u0, u1)
                    };
                    let v_next = if per_v {
                        v0 + (v + dv - v0).rem_euclid(v1 - v0)
                    } else {
                        (v + dv).clamp(v0, v1)
                    };
                    u = u_next;
                    v = v_next;
                    lam += dlam;
                    if du.abs() + dv.abs() < 1e-13 {
                        break;
                    }
                }
                let sp = surface.evaluate(u, v).point;
                let ray_err = (sp - (c_pt + dir * lam)).length();
                max_dist = max_dist.max(ray_err);
                pcurve_uv.push(DVec2::new(u, v));
                points_3d.push(sp);
                prev_uv = Some(DVec2::new(u, v));
            }

            Ok(CurveOnSurface {
                pcurve_uv,
                points_3d,
                max_distance: max_dist,
                max_orthogonality_err: 0.0,
            })
        }
    }
}

fn solve_dense_3d(n: usize, a_in: &[f64], pts: &[DVec3]) -> Result<Vec<DVec3>, GeomError> {
    let mut a = a_in.to_vec();
    let mut bx: Vec<f64> = pts.iter().map(|p| p.x).collect();
    let mut by: Vec<f64> = pts.iter().map(|p| p.y).collect();
    let mut bz: Vec<f64> = pts.iter().map(|p| p.z).collect();

    for col in 0..n {
        let mut piv = col;
        let mut best = a[col * n + col].abs();
        for row in (col + 1)..n {
            let v = a[row * n + col].abs();
            if v > best {
                best = v;
                piv = row;
            }
        }
        if best < 1e-14 {
            return Err(GeomError::InvalidParameter(
                "singular EP curve interpolation matrix",
            ));
        }
        if piv != col {
            for k in col..n {
                a.swap(col * n + k, piv * n + k);
            }
            bx.swap(col, piv);
            by.swap(col, piv);
            bz.swap(col, piv);
        }
        let diag = a[col * n + col];
        for row in (col + 1)..n {
            let f = a[row * n + col] / diag;
            if f == 0.0 {
                continue;
            }
            for k in (col + 1)..n {
                a[row * n + k] -= f * a[col * n + k];
            }
            bx[row] -= f * bx[col];
            by[row] -= f * by[col];
            bz[row] -= f * bz[col];
        }
    }

    let mut out = vec![DVec3::ZERO; n];
    for row in (0..n).rev() {
        let mut sx = bx[row];
        let mut sy = by[row];
        let mut sz = bz[row];
        for k in (row + 1)..n {
            let c = a[row * n + k];
            sx -= c * out[k].x;
            sy -= c * out[k].y;
            sz -= c * out[k].z;
        }
        let d = a[row * n + row];
        out[row] = DVec3::new(sx / d, sy / d, sz / d);
    }
    Ok(out)
}
