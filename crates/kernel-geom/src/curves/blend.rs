//! The curve between the ends of two others, with continuity from `G0` to `G3` at each.

use kernel_math::DVec3;

use crate::curves::bezier::{BezierCurve, CurveEnd};
use crate::curves::nurbs::NurbsCurve;
use crate::traits::{GeomError, ParametricCurve};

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
    if !(cfg.scale_a > 0.0
        && cfg.scale_b > 0.0
        && cfg.scale_a.is_finite()
        && cfg.scale_b.is_finite())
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
