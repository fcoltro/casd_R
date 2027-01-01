//! Aligning a Bézier curve to another one.

use kernel_geom::{BezierCurve, CurveEnd, ParametricCurve};

use crate::ClassAError;
use crate::continuity::order::Continuity;

/// Options controlling Alias-style single-span Bézier curve alignment.
#[derive(Debug, Clone, Copy)]
pub struct CurveAlignOptions {
    /// Automatically elevate the slave curve degree if needed to satisfy `Continuity`.
    pub auto_elevate: bool,
    /// Optional explicit G1 tangent scale factor `β₁ > 0`. If `None`, preserves the slave's speed ratio.
    pub beta1: Option<f64>,
    /// G2 shape parameter `β₂` (default `0.0` for natural uniform-speed transition).
    pub beta2: f64,
    /// G3 shape parameter `β₃` (default `0.0` for natural uniform-speed transition).
    pub beta3: f64,
}

impl Default for CurveAlignOptions {
    fn default() -> Self {
        Self {
            auto_elevate: true,
            beta1: None,
            beta2: 0.0,
            beta3: 0.0,
        }
    }
}

/// Aligns `slave` at `slave_end` to `target` at `target_end` with exact `G0`, `G1`, `G2`, or `G3` continuity.
pub fn align_bezier_curve(
    target: &BezierCurve,
    target_end: CurveEnd,
    slave: &BezierCurve,
    slave_end: CurveEnd,
    level: Continuity,
    options: CurveAlignOptions,
) -> Result<BezierCurve, ClassAError> {
    // Canonicalize: target flows into End (t = 1), slave starts at Start (t = 0).
    let canon_target = match target_end {
        CurveEnd::End => target.clone(),
        CurveEnd::Start => target.reversed(),
    };
    let mut canon_slave = match slave_end {
        CurveEnd::Start => slave.clone(),
        CurveEnd::End => slave.reversed(),
    };

    let min_deg = level.min_degree_one_end();
    if canon_slave.degree() < min_deg {
        if options.auto_elevate {
            canon_slave = canon_slave.elevate_to(level.recommended_class_a_degree())?;
        } else {
            return Err(ClassAError::InsufficientDegree {
                continuity: level,
                actual: canon_slave.degree(),
                required: min_deg,
            });
        }
    }

    let ea = canon_target.evaluate(1.0);
    let eb_orig = canon_slave.evaluate(0.0);

    let speed_a = ea.d1.length();
    if level >= Continuity::G1 && speed_a < 1e-12 {
        return Err(ClassAError::DegenerateTangent);
    }

    let beta1 = options.beta1.unwrap_or_else(|| {
        if speed_a > 1e-12 {
            (eb_orig.d1.length() / speed_a).max(0.1)
        } else {
            1.0
        }
    });
    let beta2 = options.beta2;
    let beta3 = options.beta3;

    let n = canon_slave.degree() as f64;
    let q = canon_slave.control_points_mut();

    // G0: Q0 = A(1)
    q[0] = ea.point;

    if level >= Continuity::G1 {
        let b1_vec = beta1 * ea.d1;
        q[1] = q[0] + b1_vec / n;
    }

    if level >= Continuity::G2 {
        let b2_vec = (beta1 * beta1) * ea.d2 + beta2 * ea.d1;
        q[2] = 2.0 * q[1] - q[0] + b2_vec / (n * (n - 1.0));
    }

    if level >= Continuity::G3 {
        let b3_vec =
            (beta1 * beta1 * beta1) * ea.d3 + (3.0 * beta1 * beta2) * ea.d2 + beta3 * ea.d1;
        q[3] = 3.0 * q[2] - 3.0 * q[1] + q[0] + b3_vec / (n * (n - 1.0) * (n - 2.0));
    }

    Ok(match slave_end {
        CurveEnd::Start => canon_slave,
        CurveEnd::End => canon_slave.reversed(),
    })
}

#[cfg(test)]
mod tests {
    use kernel_math::DVec3;

    use super::*;
    use crate::continuity::curves::measure_curve_continuity;

    #[test]
    fn curve_align_achieves_exact_g0_g1_g2_g3() {
        let target = BezierCurve::new(vec![
            DVec3::new(0.0, 0.0, 0.0),
            DVec3::new(1.0, 1.5, 0.3),
            DVec3::new(2.5, 2.2, 0.9),
            DVec3::new(4.0, 2.0, 1.2),
            DVec3::new(5.5, 1.0, 0.7),
            DVec3::new(7.0, 0.5, 0.0),
        ])
        .unwrap();

        let slave = BezierCurve::new(vec![
            DVec3::new(7.2, 0.1, 0.2),
            DVec3::new(8.5, -0.5, -0.3),
            DVec3::new(10.0, -1.2, 0.5),
            DVec3::new(11.5, -0.8, 1.0),
            DVec3::new(13.0, 0.0, 0.4),
            DVec3::new(14.5, 0.8, -0.2),
            DVec3::new(16.0, 1.2, 0.0),
            DVec3::new(17.5, 1.0, 0.1),
        ])
        .unwrap();

        for level in [
            Continuity::G0,
            Continuity::G1,
            Continuity::G2,
            Continuity::G3,
        ] {
            let aligned = align_bezier_curve(
                &target,
                CurveEnd::End,
                &slave,
                CurveEnd::Start,
                level,
                CurveAlignOptions::default(),
            )
            .unwrap();
            let report =
                measure_curve_continuity(&target, CurveEnd::End, &aligned, CurveEnd::Start);
            assert!(report.satisfies(level), "Failed {level:?}: {report:?}");
        }
    }
}
