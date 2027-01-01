//! Curvature combs with inflection points, minimum radius, and draft angle.

use kernel_geom::{NurbsCurve, ParametricCurve, principal_curvatures};
use kernel_math::{DVec2, DVec3};

use crate::deviation::golden_max;
use crate::differential::{CurvatureCombSample, analyze_curve_eval};
use crate::face::{EvalFace, spans, stations};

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
        samples: stations(c.knots(), c.domain(), samples_per_span).into_iter().map(tooth).collect(),
        inflections: curve_inflections(c),
        min_radius: min_curve_radius(c),
    }
}

/// Curvature times the unit binormal. It reverses where the curve starts to bend the other way.
fn bend(c: &NurbsCurve, t: f64) -> DVec3 {
    let e = c.evaluate(t);
    let v = e.d1.length();
    if v > 0.0 { e.d1.cross(e.d2) / (v * v * v) } else { DVec3::ZERO }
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
    let curved: Vec<usize> = (0..ts.len()).filter(|&i| bends[i].length() > flat).collect();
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
                if d.dot(keep) > 0.0 && d.length() > flat { a = m } else { b = m }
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
        if straight || ((b - a).abs() < 1e-9 * (domain.1 - domain.0) && ka.dot(kb) < -0.5 * ka.length() * kb.length()) {
            out.push(Inflection { t, point: c.evaluate(t).point, jump });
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

/// Tightest bends of a face.
#[derive(Debug, Clone, Copy)]
pub struct SurfaceRadius {
    /// Tightest bend of all, or `None` for a flat face.
    pub min: Option<MinRadius<DVec2>>,
    /// Tightest bend towards the normal `du × dv`.
    pub towards_normal: Option<MinRadius<DVec2>>,
    /// Tightest bend away from the normal.
    pub away_from_normal: Option<MinRadius<DVec2>>,
}

/// Smallest radius of curvature on a face, with `n` stations across each knot span to start from.
pub fn min_surface_radius(face: EvalFace<'_>, n: usize) -> SurfaceRadius {
    let uvs = face.samples(n);
    let flat = 1e-10 / face.size().max(1e-300);
    let tightest = |side: f64| {
        let k = |p| {
            let (a, b) = principal_curvatures(&face.eval(p))?;
            Some((side * a).max(side * b))
        };
        let (at, k) = face.maximize(&uvs, n, (4, 1e-10), &k)?;
        (k > flat).then(|| MinRadius { radius: 1.0 / k, at, point: face.eval(at).point })
    };
    let (towards_normal, away_from_normal) = (tightest(1.0), tightest(-1.0));
    let both = [towards_normal, away_from_normal].into_iter().flatten();
    SurfaceRadius {
        min: both.min_by(|a, b| a.radius.total_cmp(&b.radius)),
        towards_normal,
        away_from_normal,
    }
}

/// How a part of a face behaves when the part is pulled out of its mould.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum DraftClass {
    /// The draft is at least the required angle.
    Good,
    /// It releases, but with less than the required angle.
    Low,
    /// It faces away from the pull direction and holds the part in the mould.
    Undercut,
}

#[derive(Debug, Clone, Copy)]
pub struct DraftSample {
    pub uv: DVec2,
    pub point: DVec3,
    /// Angle between the surface and the pull direction in degrees: 0 for a vertical wall, 90 where
    /// the normal points along the pull, and negative for an undercut.
    pub angle_deg: f64,
    pub class: DraftClass,
}

#[derive(Debug, Clone)]
pub struct DraftReport {
    /// Draft map over the face.
    pub samples: Vec<DraftSample>,
    pub min: DraftSample,
    pub max: DraftSample,
    /// Shares of the area, adding up to 1.
    pub good_area: f64,
    pub low_area: f64,
    pub undercut_area: f64,
}

/// Draft of a face for the direction `pull` in which the part leaves the mould. Normals must point
/// out of the part: pass `flip_normals` if `du × dv` points into it.
///
/// Only the slope of this face counts; other parts of the model that are in the way are not seen.
/// `None` if `pull` has no direction or the face has no normals.
pub fn draft_angle_report(
    face: EvalFace<'_>,
    pull: DVec3,
    required_deg: f64,
    flip_normals: bool,
    n: usize,
) -> Option<DraftReport> {
    if !(pull.length() > 0.0 && pull.length().is_finite()) {
        return None;
    }
    let pull = pull.normalize() * if flip_normals { -1.0 } else { 1.0 };
    let angle = |p: DVec2| {
        let normal = face.eval(p).normal()?;
        // Near 90 degrees the sine is flat; the other component keeps the precision.
        let side = (normal - pull * normal.dot(pull)).length();
        Some(normal.dot(pull).atan2(side).to_degrees())
    };
    let class = |angle: f64| match angle {
        a if a < -1e-7 => DraftClass::Undercut,
        a if a < required_deg - 1e-7 => DraftClass::Low,
        _ => DraftClass::Good,
    };
    let sample = |(uv, angle_deg): (DVec2, f64)| DraftSample {
        uv,
        point: face.eval(uv).point,
        angle_deg,
        class: class(angle_deg),
    };
    let uvs = face.samples(n);
    let samples = uvs.iter().filter_map(|&p| angle(p).map(|a| sample((p, a)))).collect();
    let max = face.maximize(&uvs, n, (4, 1e-10), &angle)?;
    let min = face.maximize(&uvs, n, (4, 1e-10), &|p| angle(p).map(|a| -a))?;

    let s = face.surface;
    let cells = |knots: &[f64], domain| -> Vec<(f64, f64)> {
        let m = 2 * n.max(4);
        let all = spans(knots, domain).into_iter();
        let cell = |(a, b): (f64, f64)| {
            let h = (b - a) / m as f64;
            (0..m).map(move |i| (a + h * (i as f64 + 0.5), h))
        };
        all.flat_map(cell).collect()
    };
    let mut area = [0.0; 3];
    for (u, du) in cells(s.knots_u(), kernel_geom::ParametricSurface::domain_u(s)) {
        for (v, dv) in cells(s.knots_v(), kernel_geom::ParametricSurface::domain_v(s)) {
            let p = DVec2::new(u, v);
            if let Some(a) = face.contains(p).then(|| angle(p)).flatten() {
                let e = face.eval(p);
                area[class(a) as usize] += e.du.cross(e.dv).length() * du * dv;
            }
        }
    }
    // A face too narrow for the cells is described by its samples.
    let samples: Vec<DraftSample> = samples;
    if area.iter().sum::<f64>() == 0.0 {
        samples.iter().for_each(|s| area[s.class as usize] += 1.0);
    }
    let total: f64 = area.iter().sum();
    Some(DraftReport {
        samples,
        min: sample((min.0, -min.1)),
        max: sample(max),
        good_area: area[0] / total,
        low_area: area[1] / total,
        undercut_area: area[2] / total,
    })
}
