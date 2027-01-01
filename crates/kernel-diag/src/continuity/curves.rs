//! Continuity where curves join.

use kernel_class_a::Continuity;
use kernel_class_a::curve_invariants;
use kernel_geom::{CurveEnd, NurbsCurve, ParametricCurve};
use kernel_math::DVec3;

use crate::continuity::readout::{ContinuityOptions, ContinuityReadout, Reading};

/// Two curve ends that meet.
#[derive(Debug, Clone, Copy)]
pub struct CurveJoint {
    /// Index of the curve and its end, on each side.
    pub a: (usize, CurveEnd),
    pub b: (usize, CurveEnd),
    pub readout: ContinuityReadout,
    pub level: Option<Continuity>,
}

/// Measures how `b` continues `a` across the given ends.
pub fn measure_curve_joint(
    a: &NurbsCurve,
    end_a: CurveEnd,
    b: &NurbsCurve,
    end_b: CurveEnd,
    options: &ContinuityOptions,
) -> ContinuityReadout {
    let at = |c: &NurbsCurve, end: CurveEnd| match end {
        CurveEnd::Start => c.evaluate(c.domain().0),
        CurveEnd::End => c.evaluate(c.domain().1),
    };
    let (ea, eb) = (at(a, end_a), at(b, end_b));
    // Both are followed in one direction: out of `a` and into `b`.
    let (ta, ka, ra) = curve_invariants(&ea, matches!(end_a, CurveEnd::Start));
    let (tb, kb, rb) = curve_invariants(&eb, matches!(end_b, CurveEnd::End));
    let reading = Reading {
        gap: (ea.point - eb.point).length(),
        // An end without a tangent cannot be tangent to anything.
        angle_deg: if ta.length() * tb.length() < 0.5 {
            90.0
        } else {
            ta.cross(tb).length().atan2(ta.dot(tb)).to_degrees()
        },
        curvature: ((ka - kb).length(), ka.length().max(kb.length())),
        rate: ((ra - rb).length(), ra.length().max(rb.length())),
    };
    let mut out = ContinuityReadout::default();
    out.include(options, 0.5 * (ea.point + eb.point), &reading);
    out
}

/// Finds all curve ends that lie within the search distance of each other and measures them.
pub fn locate_curve_continuity(
    curves: &[&NurbsCurve],
    options: &ContinuityOptions,
) -> Vec<CurveJoint> {
    let ends: Vec<(usize, CurveEnd, DVec3)> = curves
        .iter()
        .enumerate()
        .flat_map(|(i, c)| {
            let (t0, t1) = c.domain();
            let (p0, p1) = (c.evaluate(t0).point, c.evaluate(t1).point);
            [(i, CurveEnd::Start, p0), (i, CurveEnd::End, p1)]
        })
        .collect();
    let mut out = Vec::new();
    for (k, &(i, ei, pi)) in ends.iter().enumerate() {
        for &(j, ej, pj) in &ends[k + 1..] {
            // The ends of one curve meet only if the curve is closed, not if it is tiny.
            if (pi - pj).length() > options.search_distance
                || (i == j && curves[i].arc_length(16) < 4.0 * options.search_distance)
            {
                continue;
            }
            let readout = measure_curve_joint(curves[i], ei, curves[j], ej, options);
            out.push(CurveJoint {
                a: (i, ei),
                b: (j, ej),
                readout,
                level: readout.level(options),
            });
        }
    }
    out
}
