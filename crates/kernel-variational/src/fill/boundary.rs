//! The loop of all sides, and its place in the domain of the surface.

use kernel_class_a::Continuity;
use kernel_geom::TrimLoop2D;
use kernel_geom::numeric::angle_deg;
use kernel_math::{DVec2, DVec3};

use crate::fill::error::FillError;
use crate::fill::sides::{FillBoundary, FillSide, LoopSide, SideSample, line_angle_deg};
use crate::fill::solve::{FLOW_WEIGHT, FULLNESS_WEIGHT};
use crate::fill::surface::{FillDomain, FillOptions, reject};

#[derive(Debug, Clone)]
pub(super) enum Layout {
    /// Sides follow the unit square counter-clockwise from `(0, 0)`.
    Square,
    /// Sides are projected onto the loop plane.
    Plane { ex: DVec3, ey: DVec3, shift: DVec2 },
    /// Sides are chords of a circle (for loops whose projection crosses itself).
    Polygon { corners: Vec<DVec2> },
}

/// The closed loop, normalized so that its parameter domain has unit size.
#[derive(Debug, Clone)]
pub(super) struct Boundary {
    pub(super) sides: Vec<LoopSide>,
    pub(super) layout: Layout,
    pub(super) origin: DVec3,
    pub(super) scale: f64,
    pub(super) normal: DVec3,
    pub(super) extent: DVec2,
}

const SQUARE: [DVec2; 4] = [
    DVec2::new(0.0, 0.0),
    DVec2::new(1.0, 0.0),
    DVec2::new(1.0, 1.0),
    DVec2::new(0.0, 1.0),
];

fn segments_cross(a: DVec2, b: DVec2, c: DVec2, d: DVec2) -> bool {
    let side = |p: DVec2, q: DVec2, r: DVec2| (q.x - p.x) * (r.y - p.y) - (q.y - p.y) * (r.x - p.x);
    side(a, b, c) * side(a, b, d) < 0.0 && side(c, d, a) * side(c, d, b) < 0.0
}

/// Turns the axes of the loop plane so that the sides run along them as much as they can. Each row
/// of control points then serves a side over its whole length.
fn along_the_sides(loop_points: &[DVec3], ex: DVec3, ey: DVec3) -> (DVec3, DVec3) {
    let n = loop_points.len();
    let steps: Vec<DVec2> = (0..n)
        .map(|k| loop_points[(k + 1) % n] - loop_points[k])
        .map(|d| DVec2::new(d.dot(ex), d.dot(ey)))
        .collect();
    let turned = |degrees: u32| f64::from(degrees).to_radians().sin_cos();
    let astray = |degrees: u32| -> f64 {
        let (s, c) = turned(degrees);
        (steps.iter())
            .map(|d| (d.x * c + d.y * s).abs() + (d.y * c - d.x * s).abs())
            .sum()
    };
    let best = (1..90).fold((0, astray(0)), |best, k| {
        let a = astray(k);
        if a < best.1 { (k, a) } else { best }
    });
    // A round loop has no direction of its own.
    let degrees = if best.1 < 0.95 * astray(0) { best.0 } else { 0 };
    let (s, c) = turned(degrees);
    (ex * c + ey * s, ey * c - ex * s)
}

fn is_simple_loop(pts: &[DVec2]) -> bool {
    let n = pts.len();
    for i in 0..n {
        for j in i + 2..n {
            if i == 0 && j == n - 1 {
                continue;
            }
            if segments_cross(pts[i], pts[i + 1], pts[j], pts[(j + 1) % n]) {
                return false;
            }
        }
    }
    true
}

impl Boundary {
    pub(super) fn new(specs: &[FillSide], options: &FillOptions) -> Result<Self, FillError> {
        let n = specs.len();
        if n < 3 {
            return Err(FillError::InvalidInput("a fill needs at least three sides"));
        }
        let mut sides = specs
            .iter()
            .map(LoopSide::new)
            .collect::<Result<Vec<_>, _>>()?;
        orient_loop(&mut sides, options.loop_tol)?;

        const K: usize = 24;
        let mut pts = Vec::with_capacity(n * K);
        for side in &sides {
            pts.extend((0..K).map(|k| side.sample(k as f64 / K as f64).point));
        }
        let origin = pts.iter().fold(DVec3::ZERO, |a, &p| a + p) / pts.len() as f64;
        let mut normal = DVec3::ZERO;
        for (k, &p) in pts.iter().enumerate() {
            normal += (p - origin).cross(pts[(k + 1) % pts.len()] - origin);
        }
        let size = pts
            .iter()
            .map(|&p| (p - origin).length())
            .fold(0.0_f64, f64::max);
        if !(size.is_finite() && size > 0.0) {
            return Err(FillError::InvalidInput("the loop has no size"));
        }
        // A strongly folded loop can have no net area; any direction will do for the polygon layout.
        let has_plane = normal.length() > 1e-3 * size * size;
        normal = if has_plane {
            normal.normalize()
        } else {
            DVec3::Z
        };

        for side in &mut sides {
            if matches!(side.spec.boundary, FillBoundary::CurveOnSurface { .. }) {
                let vote: f64 = (0..=8)
                    .map(|k| side.sample(k as f64 / 8.0))
                    .map(|p| p.inward.dot((origin - p.point).normalize()))
                    .sum();
                if (vote < 0.0) != side.spec.flip_side {
                    side.inward_sign = -1.0;
                }
            }
        }

        let four_sided = match options.domain {
            FillDomain::FourSided if n != 4 => {
                return Err(FillError::InvalidInput(
                    "a four-sided domain needs exactly four sides",
                ));
            }
            FillDomain::FourSided => true,
            FillDomain::Trimmed => false,
            FillDomain::Auto => {
                n == 4
                    && (0..4).all(|i| {
                        let a = sides[i].sample(1.0).tangent;
                        let b = sides[(i + 1) % 4].sample(0.0).tangent;
                        (30.0..=150.0).contains(&angle_deg(a, b))
                    })
            }
        };
        if four_sided {
            return Ok(Self {
                sides,
                layout: Layout::Square,
                origin,
                scale: size * std::f64::consts::SQRT_2,
                normal,
                extent: DVec2::new(1.0, 1.0),
            });
        }

        let ex = reject(
            if normal.x.abs() < 0.9 {
                DVec3::X
            } else {
                DVec3::Y
            },
            normal,
        );
        let ey = normal.cross(ex);
        let (ex, ey) = along_the_sides(&pts, ex, ey);
        let flat: Vec<DVec2> = pts
            .iter()
            .map(|&p| DVec2::new((p - origin).dot(ex), (p - origin).dot(ey)))
            .collect();
        if has_plane && is_simple_loop(&flat) {
            // The bounds come from samples, so leave a margin for the curve between them.
            let (lo, hi) = flat
                .iter()
                .fold((flat[0], flat[0]), |(lo, hi), &p| (lo.min(p), hi.max(p)));
            let margin = 0.02 * (hi - lo).x.max((hi - lo).y);
            let lo = lo - DVec2::splat(margin);
            let span = hi + DVec2::splat(margin) - lo;
            let scale = span.x.max(span.y);
            return Ok(Self {
                sides,
                layout: Layout::Plane {
                    ex,
                    ey,
                    shift: lo / scale,
                },
                origin,
                scale,
                normal,
                extent: span / scale,
            });
        }

        let lengths: Vec<f64> = (0..n)
            .map(|i| {
                (0..K)
                    .map(|k| (pts[(i * K + k + 1) % pts.len()] - pts[i * K + k]).length())
                    .sum()
            })
            .collect();
        let total: f64 = lengths.iter().sum();
        let mut acc = 0.0;
        let corners = lengths
            .iter()
            .map(|l| {
                let a = std::f64::consts::TAU * acc / total;
                acc += l;
                DVec2::new(0.5 + 0.49 * a.cos(), 0.5 + 0.49 * a.sin())
            })
            .collect();
        Ok(Self {
            sides,
            layout: Layout::Polygon { corners },
            origin,
            scale: 2.0 * size,
            normal,
            extent: DVec2::new(1.0, 1.0),
        })
    }

    /// Samples a side in normalized coordinates.
    pub(super) fn sample(&self, side: usize, s: f64) -> SideSample {
        let mut e = self.sides[side].sample(s);
        let k = 1.0 / self.scale;
        e.point = (e.point - self.origin) * k;
        e.tangent = e.tangent * k;
        if let Some((t, _)) = &mut e.target {
            for d in [
                &mut t.du,
                &mut t.dv,
                &mut t.duu,
                &mut t.duv,
                &mut t.dvv,
                &mut t.duuu,
                &mut t.duuv,
                &mut t.duvv,
                &mut t.dvvv,
            ] {
                *d = *d * k;
            }
        }
        e
    }

    pub(super) fn project(&self, p: DVec3) -> Option<DVec2> {
        match &self.layout {
            Layout::Plane { ex, ey, shift } => Some(DVec2::new(p.dot(*ex), p.dot(*ey)) - *shift),
            _ => None,
        }
    }

    fn chord(&self, side: usize) -> Option<(DVec2, DVec2)> {
        let corners: &[DVec2] = match &self.layout {
            Layout::Square => &SQUARE,
            Layout::Polygon { corners } => corners,
            Layout::Plane { .. } => return None,
        };
        Some((corners[side], corners[(side + 1) % corners.len()]))
    }

    /// Parameter point and its derivative along the side.
    pub(super) fn uv(&self, side: usize, s: f64, sample: &SideSample) -> (DVec2, DVec2) {
        if let Some((a, b)) = self.chord(side) {
            return (a + (b - a) * s, b - a);
        }
        let Layout::Plane { ex, ey, .. } = &self.layout else {
            unreachable!("only the plane layout has no chords")
        };
        let uv = self.project(sample.point).unwrap_or(DVec2::ZERO);
        let d = DVec2::new(sample.tangent.dot(*ex), sample.tangent.dot(*ey));
        (uv, d)
    }

    pub(super) fn uv_at(&self, side: usize, s: f64) -> DVec2 {
        self.uv(side, s, &self.sample(side, s)).0
    }

    /// Natural cross-boundary derivative of the fill for parameter direction `w`, and how strongly
    /// to hold the fill to it.
    pub(super) fn natural_flow(
        &self,
        side: usize,
        s: f64,
        sample: &SideSample,
        w: DVec2,
    ) -> (DVec3, f64) {
        match &self.layout {
            Layout::Plane { ex, ey, .. } => {
                let dir = *ex * w.x + *ey * w.y;
                if let Some((_, n)) = sample.target {
                    // Derivative of the tangent plane seen as a graph over the loop plane, unless
                    // the plane is too steep or the surface folds back under the loop.
                    let c = n.dot(self.normal);
                    if c.abs() > 0.35 {
                        let g = dir - self.normal * (n.dot(dir) / c);
                        if g.dot(sample.inward) > 0.0 {
                            return (g, FLOW_WEIGHT);
                        }
                    }
                }
                // The layout is no guide here: without a firm length the fill would stay flat and
                // turn within one span of the boundary.
                (sample.inward, FULLNESS_WEIGHT)
            }
            Layout::Square => {
                let opposite = self.sample((side + 2) % 4, 1.0 - s).point;
                let across = opposite - sample.point;
                let length = across.length();
                // A side that runs steeply up from the loop needs a firm length, as above.
                let weight = if sample.inward.dot(across) < 0.35 * length {
                    FULLNESS_WEIGHT
                } else {
                    FLOW_WEIGHT
                };
                (sample.inward * length, weight)
            }
            Layout::Polygon { .. } => (sample.inward, FULLNESS_WEIGHT),
        }
    }

    pub(super) fn trim_loop(&self) -> Result<TrimLoop2D, FillError> {
        let per = if matches!(self.layout, Layout::Plane { .. }) {
            64
        } else {
            1
        };
        let pts = (0..self.sides.len())
            .flat_map(|i| (0..per).map(move |k| (i, k as f64 / per as f64)))
            .map(|(i, s)| self.uv_at(i, s))
            .collect();
        Ok(TrimLoop2D::new(pts, true)?)
    }

    pub(super) fn corner_mismatch_deg(&self, corner: usize) -> f64 {
        let n = self.sides.len();
        let (a, b) = (corner, (corner + 1) % n);
        let (ea, eb) = (self.sample(a, 1.0), self.sample(b, 0.0));
        let smooth = |i: usize| self.sides[i].spec.continuity > Continuity::G0;
        let tilt = |e: &SideSample, other: &SideSample| {
            e.target
                .map_or(0.0, |(_, n)| 90.0 - line_angle_deg(n, other.tangent))
        };
        match (smooth(a), smooth(b)) {
            (true, true) => match (ea.target, eb.target) {
                (Some((_, na)), Some((_, nb))) => line_angle_deg(na, nb),
                _ => 0.0,
            },
            (true, false) => tilt(&ea, &eb),
            (false, true) => tilt(&eb, &ea),
            (false, false) => 0.0,
        }
    }
}

/// Orients each side to start where the previous one ends.
fn orient_loop(sides: &mut [LoopSide], tol: f64) -> Result<(), FillError> {
    let ends: Vec<[DVec3; 2]> = sides
        .iter()
        .map(|s| [s.sample(0.0).point, s.sample(1.0).point])
        .collect();
    let n = sides.len();
    let mut best: Option<(f64, usize, Vec<bool>)> = None;
    for first in [false, true] {
        let mut flips = vec![first];
        let mut worst = (0.0_f64, 0);
        let mut end = ends[0][usize::from(!first)];
        for (i, e) in ends.iter().enumerate().skip(1) {
            let (d0, d1) = ((e[0] - end).length(), (e[1] - end).length());
            let flip = d1 < d0;
            if d0.min(d1) > worst.0 {
                worst = (d0.min(d1), i - 1);
            }
            flips.push(flip);
            end = e[usize::from(!flip)];
        }
        let close = (ends[0][usize::from(first)] - end).length();
        if close > worst.0 {
            worst = (close, n - 1);
        }
        if best.as_ref().is_none_or(|b| worst.0 < b.0) {
            best = Some((worst.0, worst.1, flips));
        }
    }
    let Some((gap, side, flips)) = best else {
        return Err(FillError::InvalidInput("empty loop"));
    };
    if gap > tol || gap.is_nan() {
        return Err(FillError::OpenLoop { side, gap });
    }
    for (s, f) in sides.iter_mut().zip(flips) {
        s.reversed = f;
    }
    Ok(())
}
