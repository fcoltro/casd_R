//! The same curve with another degree and number of spans.

use kernel_math::{DVec3, bspline_basis_derivs, find_knot_span, solve_spd_multi_rhs};

use crate::curves::interpolate::{Parameterization, compute_curve_params};
use crate::curves::nurbs::NurbsCurve;
use crate::traits::{GeomError, ParametricCurve};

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
