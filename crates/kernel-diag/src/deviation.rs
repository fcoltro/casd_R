//! Smallest and largest distance between curves and surfaces.

use kernel_geom::{NurbsCurve, ParametricCurve};
use kernel_math::DVec3;

use crate::continuity::surfaces::{Side, nearest_on_boundary, sides};
use crate::face::{EvalFace, stations};

#[derive(Debug, Clone, Copy)]
pub struct DeviationOptions {
    /// Stations across each knot span of the measured object.
    pub stations: usize,
    /// Also counts points that lie past the end or edge of the reference. Their distance is that
    /// to the edge, which says how far the objects overrun each other and not how well they fit.
    pub include_overrun: bool,
}

impl Default for DeviationOptions {
    fn default() -> Self {
        Self {
            stations: 9,
            include_overrun: false,
        }
    }
}

/// A measured distance and the two points it is between.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct DeviationSample {
    pub distance: f64,
    /// Point on the measured object.
    pub point: DVec3,
    /// Nearest point on the reference.
    pub reference: DVec3,
}

#[derive(Debug, Clone, Copy)]
pub struct DeviationReport {
    pub max: DeviationSample,
    pub min: DeviationSample,
    pub mean: f64,
    /// Number of points measured, and of those left out because they overrun the reference.
    pub samples: usize,
    pub overrun: usize,
}

/// A distance, and whether the point lies past the edge of the reference.
type Measured = (DeviationSample, bool);

fn sample(point: DVec3, reference: DVec3, tangents: &[DVec3]) -> Measured {
    let d = point - reference;
    let distance = d.length();
    // At an inner nearest point the offset is perpendicular to the reference.
    let slides = |t: &DVec3| d.dot(*t).abs() > 1e-4 * distance * t.length();
    let found = DeviationSample {
        distance,
        point,
        reference,
    };
    (
        found,
        distance > 1e-9 * point.length().max(1.0) && tangents.iter().any(slides),
    )
}

fn to_curve(c: &NurbsCurve, p: DVec3) -> Measured {
    let (t, q, _) = c.closest_point(p);
    sample(p, q, &[c.evaluate(t).d1])
}

fn to_face(f: &EvalFace<'_>, edges: &[Side], p: DVec3) -> Measured {
    let (u, v, q, _) = f.surface.closest_point(p);
    let uv = kernel_math::DVec2::new(u, v);
    let e = f.eval(uv);
    let inside = sample(p, q, &[e.du, e.dv]);
    if f.contains(uv) {
        return inside;
    }
    match nearest_on_boundary(f, edges, p) {
        Some((uv, ..)) => {
            let e = f.eval(uv);
            sample(p, e.point, &[e.du, e.dv])
        }
        None => (inside.0, true),
    }
}

/// Summarizes samples. `refine` improves an extreme, given its index and sign.
fn report(
    all: &[Measured],
    o: &DeviationOptions,
    refine: &dyn Fn(usize, f64) -> Option<DeviationSample>,
) -> Option<DeviationReport> {
    let counts = |m: &Measured| o.include_overrun || !m.1;
    let used: Vec<usize> = (0..all.len()).filter(|&i| counts(&all[i])).collect();
    let d = |i: &usize| all[*i].0.distance;
    let hi = *used.iter().max_by(|a, b| d(a).total_cmp(&d(b)))?;
    let lo = *used.iter().min_by(|a, b| d(a).total_cmp(&d(b)))?;
    let better = |i: usize, sign: f64| {
        let refined = refine(i, sign).filter(|r| sign * (r.distance - all[i].0.distance) > 0.0);
        refined.unwrap_or(all[i].0)
    };
    Some(DeviationReport {
        max: better(hi, 1.0),
        min: better(lo, -1.0),
        mean: used.iter().map(d).sum::<f64>() / used.len() as f64,
        samples: used.len(),
        overrun: all.len() - used.len(),
    })
}

fn from_curve(
    c: &NurbsCurve,
    o: &DeviationOptions,
    measure: &dyn Fn(DVec3) -> Measured,
) -> Option<DeviationReport> {
    let ts = stations(c.knots(), c.domain(), o.stations);
    let all: Vec<Measured> = ts.iter().map(|&t| measure(c.evaluate(t).point)).collect();
    report(&all, o, &|i, sign| {
        let (mut a, mut b) = (ts[i.saturating_sub(1)], ts[(i + 1).min(ts.len() - 1)]);
        let at = |t: f64| Some(measure(c.evaluate(t).point)).filter(|m| o.include_overrun || !m.1);
        let value = |t: f64| at(t).map_or(f64::NEG_INFINITY, |m| sign * m.0.distance);
        // Two stations that share a knot bracket nothing; widen to the next ones.
        if b - a < 1e-6 * (c.domain().1 - c.domain().0) {
            (a, b) = (ts[i.saturating_sub(2)], ts[(i + 2).min(ts.len() - 1)]);
        }
        at(golden_max(a, b, &value)).map(|m| m.0)
    })
}

/// Largest value of a function with one peak in `[a, b]`.
pub(crate) fn golden_max(mut a: f64, mut b: f64, f: &dyn Fn(f64) -> f64) -> f64 {
    const R: f64 = 0.618_033_988_749_894_8;
    let (mut x, mut y) = (b - R * (b - a), a + R * (b - a));
    let (mut fx, mut fy) = (f(x), f(y));
    for _ in 0..48 {
        if fx > fy {
            (b, y, fy) = (y, x, fx);
            x = b - R * (b - a);
            fx = f(x);
        } else {
            (a, x, fx) = (x, y, fy);
            y = a + R * (b - a);
            fy = f(y);
        }
    }
    0.5 * (a + b)
}

/// Distance of `curve` from `reference`. `None` if all of it overruns the reference.
pub fn curve_curve_deviation(
    curve: &NurbsCurve,
    reference: &NurbsCurve,
    options: &DeviationOptions,
) -> Option<DeviationReport> {
    from_curve(curve, options, &|p| to_curve(reference, p))
}

/// Distance of `curve` from the face `reference`. `None` if all of it overruns the face.
pub fn curve_surface_deviation(
    curve: &NurbsCurve,
    reference: EvalFace<'_>,
    options: &DeviationOptions,
) -> Option<DeviationReport> {
    let edges = sides(&reference);
    from_curve(curve, options, &|p| to_face(&reference, &edges, p))
}

/// Distance of the face `surface` from the face `reference`, measured from points on `surface`.
/// `None` if all of it overruns the reference.
pub fn surface_surface_deviation(
    surface: EvalFace<'_>,
    reference: EvalFace<'_>,
    options: &DeviationOptions,
) -> Option<DeviationReport> {
    let edges = sides(&reference);
    let measure = |uv| to_face(&reference, &edges, surface.eval(uv).point);
    let uvs = surface.samples(options.stations);
    let all: Vec<Measured> = uvs.iter().map(|&p| measure(p)).collect();
    report(&all, options, &|i, sign| {
        let value = |p| {
            let m = measure(p);
            (options.include_overrun || !m.1).then_some(sign * m.0.distance)
        };
        // Near an extreme the distance is flat, so a coarse position is enough.
        let (p, _) = surface.maximize(&uvs[i..=i], options.stations, (1, 1e-3), &value)?;
        Some(measure(p).0)
    })
}
