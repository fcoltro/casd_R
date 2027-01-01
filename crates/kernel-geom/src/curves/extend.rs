//! Longer curves: straight on, along an arc, or as the curve itself would go on.

use crate::curves::bezier::{BezierCurve, CurveEnd};
use crate::curves::join::join_nurbs_curves;
use crate::curves::nurbs::NurbsCurve;
use crate::frame::Axis3;
use crate::traits::{GeomError, ParametricCurve};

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
