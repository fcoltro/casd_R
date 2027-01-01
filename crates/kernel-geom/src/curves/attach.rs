//! Two curves as one, with or without a blend between them.

use crate::curves::bezier::CurveEnd;
use crate::curves::blend::{BlendCurveConfig, CurveContinuity, blend_curves};
use crate::curves::join::join_nurbs_curves;
use crate::curves::nurbs::NurbsCurve;
use crate::traits::GeomError;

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
