//! Combs, inflections and the smallest radius of curves.

use kernel_geom::{NurbsCurve, ParametricCurve};
use kernel_math::DVec3;

use crate::deviation::golden_max;
use crate::differential::curves::{CurvatureCombSample, analyze_curve_eval};
use crate::face::{spans, stations};

/// A point where a curve changes the side it bends to.
#[derive(Debug, Clone, Copy)]
pub struct Inflection {
    pub t: f64,
    pub point: DVec3,
    /// The curvature jumps to the other side, as between two arcs, instead of passing through zero.
    pub jump: bool,
}

/// Curvature comb of a curve with its key figures.
#[derive(Debug, Clone)]
pub struct CombReport {
    /// Teeth in order along the curve. At each inner knot there is one tooth for either side.
    pub samples: Vec<CurvatureCombSample>,
    pub inflections: Vec<Inflection>,
    /// Tightest bend, or `None` for a straight curve.
    pub min_radius: Option<MinRadius<f64>>,
}

/// Smallest radius of curvature and where it is: `at` is the parameter `t` or `(u, v)`.
#[derive(Debug, Clone, Copy)]
pub struct MinRadius<P> {
    pub radius: f64,
    pub at: P,
    pub point: DVec3,
}

/// Curvature comb with `samples_per_span` teeth in each knot span, of length `curvature × scale`.
pub fn curvature_comb_report(c: &NurbsCurve, samples_per_span: usize, scale: f64) -> CombReport {
    let tooth = |t: f64| {
        let g = analyze_curve_eval(&c.evaluate(t));
        CurvatureCombSample {
            t,
            point: g.point,
            comb_tip: g.point - g.normal * (g.curvature * scale),
            curvature: g.curvature,
            torsion: g.torsion,
            curvature_rate_ds: g.curvature_rate_ds,
        }
    };
    CombReport {
        samples: stations(c.knots(), c.domain(), samples_per_span)
            .into_iter()
            .map(tooth)
            .collect(),
        inflections: curve_inflections(c),
        min_radius: min_curve_radius(c),
    }
}

/// Curvature times the unit binormal. It reverses where the curve starts to bend the other way.
fn bend(c: &NurbsCurve, t: f64) -> DVec3 {
    let e = c.evaluate(t);
    let v = e.d1.length();
    if v > 0.0 {
        e.d1.cross(e.d2) / (v * v * v)
    } else {
        DVec3::ZERO
    }
}

/// All inflection points of a curve, planar or not.
pub fn curve_inflections(c: &NurbsCurve) -> Vec<Inflection> {
    let domain = c.domain();
    let ts = stations(c.knots(), domain, 4 * c.degree() + 9);
    let bends: Vec<DVec3> = ts.iter().map(|&t| bend(c, t)).collect();
    let most = bends.iter().map(|b| b.length()).fold(0.0, f64::max);
    // Anything flatter than this is straight.
    let length = c.arc_length(32);
    let flat = (1e-7 * most).max(1e-10 / length.max(1e-300));
    let curved: Vec<usize> = (0..ts.len())
        .filter(|&i| bends[i].length() > flat)
        .collect();
    let mut out = Vec::new();
    for w in curved.windows(2) {
        let (b0, b1) = (bends[w[0]], bends[w[1]]);
        if b0.dot(b1) >= 0.0 {
            continue;
        }
        // Edges of the stretch where the curve has left one side and not yet reached the other.
        let edge = |keep: DVec3, mut a: f64, mut b: f64| {
            for _ in 0..60 {
                let m = 0.5 * (a + b);
                let d = bend(c, m);
                if d.dot(keep) > 0.0 && d.length() > flat {
                    a = m
                } else {
                    b = m
                }
            }
            a
        };
        let (a, b) = (edge(b0, ts[w[0]], ts[w[1]]), edge(b1, ts[w[1]], ts[w[0]]));
        let t = 0.5 * (a + b);
        let (ka, kb) = (bend(c, a), bend(c, b));
        let least = 1e-3 * b0.length().min(b1.length());
        // In space a curve may also turn its bending plane quickly without ever getting straight.
        let straight = bend(c, t).length() <= least || ka.length().min(kb.length()) <= least;
        let jump = !straight;
        if straight
            || ((b - a).abs() < 1e-9 * (domain.1 - domain.0)
                && ka.dot(kb) < -0.5 * ka.length() * kb.length())
        {
            out.push(Inflection {
                t,
                point: c.evaluate(t).point,
                jump,
            });
        }
    }
    out
}

/// Tightest bend of a curve, or `None` if it is straight.
pub fn min_curve_radius(c: &NurbsCurve) -> Option<MinRadius<f64>> {
    let n = 4 * c.degree() + 9;
    let k = |t: f64| bend(c, t).length();
    let mut best = (0.0, c.domain().0);
    for s in spans(c.knots(), c.domain()) {
        let ts = stations(&[], s, n);
        let values: Vec<f64> = ts.iter().map(|&t| k(t)).collect();
        for i in 0..n {
            let (lo, hi) = (i.saturating_sub(1), (i + 1).min(n - 1));
            if values[i] < values[lo] || values[i] < values[hi] {
                continue;
            }
            let t = golden_max(ts[lo], ts[hi], &k);
            for (v, t) in [(values[i], ts[i]), (k(t), t)] {
                if v > best.0 {
                    best = (v, t);
                }
            }
        }
    }
    let straight = best.0 <= 1e-10 / c.arc_length(32).max(1e-300);
    (!straight).then(|| MinRadius {
        radius: 1.0 / best.0,
        at: best.1,
        point: c.evaluate(best.1).point,
    })
}
