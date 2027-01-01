//! Shared machinery of the NURBS blends: cross-sections defined at any rail parameter are
//! interpolated by one smooth surface, measured against the surfaces it joins, and refined until it
//! meets the tolerances.

use kernel_class_a::{Continuity, SurfaceSeamReport, measure_boundary_mismatch};
use kernel_geom::{
    CurveOnSurface, NurbsCurve, NurbsSurface, ParametricCurve, ParametricSurface, SurfaceEval,
    TrimLoop2D, TrimmedNurbsSurface,
};
use kernel_math::{DVec2, DVec3, DVec4, IntervalBox3, bspline_basis_derivs_stack, find_knot_span};

use crate::error::FilletError;

/// Accuracy a blend is refined to, and the limit on its size.
#[derive(Debug, Clone, Copy)]
pub struct BlendTolerances {
    /// Distance from the exact sections and from the surfaces the blend joins.
    pub position: f64,
    pub angle_deg: f64,
    /// Curvature error relative to that of a circle as large as the blend, `1 / size`, where the
    /// size is the fillet radius or the distance between the sides of a freeform blend.
    pub curvature: f64,
    /// Error of the curvature's rate of change relative to `1 / size²`.
    pub curvature_rate: f64,
    /// Largest number of spans along the rails.
    pub max_spans: usize,
}

impl Default for BlendTolerances {
    fn default() -> Self {
        Self {
            position: 1e-5,
            angle_deg: 0.05,
            curvature: 1e-2,
            curvature_rate: 5e-2,
            max_spans: 64,
        }
    }
}

impl BlendTolerances {
    pub(crate) fn validate(&self) -> Result<(), FilletError> {
        let all = [
            self.position,
            self.angle_deg,
            self.curvature,
            self.curvature_rate,
        ];
        if all.iter().all(|t| t.is_finite() && *t > 0.0) && self.max_spans > 0 {
            Ok(())
        } else {
            Err(FilletError::InvalidParameter("tolerances must be positive"))
        }
    }

    /// Worst error relative to the tolerances that apply at `level`.
    fn score(&self, r: &SurfaceSeamReport, level: Continuity, size: f64) -> f64 {
        let mut s = r.max_position_gap / self.position;
        if level >= Continuity::G1 {
            s = s.max(r.max_normal_angle_deg / self.angle_deg);
        }
        if level >= Continuity::G2 {
            s = s.max(r.max_normal_curvature_diff * size / self.curvature);
        }
        if level >= Continuity::G3 {
            s = s.max(r.max_cross_curvature_rate_diff * size * size / self.curvature_rate);
        }
        s
    }
}

// ---------------------------------------------------------------------------------------------
// Surfaces that may be closed
// ---------------------------------------------------------------------------------------------

/// A NURBS surface that is treated as periodic where its opposite edges join smoothly, so that a
/// rail can run across the seam.
#[derive(Debug, Clone, Copy)]
pub(crate) struct Host<'a> {
    pub surface: &'a NurbsSurface,
    closed: [bool; 2],
}

impl<'a> Host<'a> {
    pub fn new(surface: &'a NurbsSurface) -> Self {
        let (u, v) = (surface.domain_u(), surface.domain_v());
        let bb = surface.bounding_box();
        let size = (bb.max() - bb.min()).length();
        let joins = |a: SurfaceEval, b: SurfaceEval| {
            (a.point - b.point).length() < 1e-9 * size
                && match (a.normal(), b.normal()) {
                    (Some(m), Some(n)) => m.dot(n) > 1.0 - 1e-12,
                    _ => true,
                }
        };
        let at = |r: (f64, f64), k: usize| r.0 + (r.1 - r.0) * k as f64 / 8.0;
        let closed = [
            (0..=8).all(|k| {
                let t = at(v, k);
                joins(surface.evaluate(u.0, t), surface.evaluate(u.1, t))
            }),
            (0..=8).all(|k| {
                let t = at(u, k);
                joins(surface.evaluate(t, v.0), surface.evaluate(t, v.1))
            }),
        ];
        Self { surface, closed }
    }

    pub fn span(&self) -> DVec2 {
        let (u, v) = (self.surface.domain_u(), self.surface.domain_v());
        DVec2::new(u.1 - u.0, v.1 - v.0)
    }

    /// Moves `q` into the domain across closed directions, and by at most `slack` (relative to the
    /// domain size) across real edges. `None` if it lies further out.
    pub fn settle(&self, q: DVec2, slack: f64) -> Option<DVec2> {
        let one = |x: f64, d: (f64, f64), closed: bool| {
            let w = d.1 - d.0;
            if closed {
                Some(d.0 + (x - d.0).rem_euclid(w))
            } else if x >= d.0 - slack * w && x <= d.1 + slack * w {
                Some(x.clamp(d.0, d.1))
            } else {
                None
            }
        };
        Some(DVec2::new(
            one(q.x, self.surface.domain_u(), self.closed[0])?,
            one(q.y, self.surface.domain_v(), self.closed[1])?,
        ))
    }

    /// `b` shifted by whole periods so that it is the copy nearest to `a`.
    pub fn nearest_copy(&self, a: DVec2, b: DVec2) -> DVec2 {
        let w = self.span();
        let fix = |a: f64, b: f64, w: f64, closed: bool| {
            if closed { b - w * ((b - a) / w).round() } else { b }
        };
        DVec2::new(
            fix(a.x, b.x, w.x, self.closed[0]),
            fix(a.y, b.y, w.y, self.closed[1]),
        )
    }

    /// Foot point of `p` by Newton iteration from `start`, limited to the domain.
    pub fn foot(&self, p: DVec3, start: DVec2) -> Option<DVec2> {
        let w = self.span();
        let mut q = start;
        for _ in 0..30 {
            let e = self.evaluate(q.x, q.y);
            let r = e.point - p;
            let a = e.du.dot(e.du) + r.dot(e.duu);
            let b = e.du.dot(e.dv) + r.dot(e.duv);
            let c = e.dv.dot(e.dv) + r.dot(e.dvv);
            let det = a * c - b * b;
            if !(a > 0.0 && det > 0.0) {
                return None;
            }
            let (gu, gv) = (e.du.dot(r), e.dv.dot(r));
            let step = DVec2::new(b * gv - c * gu, b * gu - a * gv) / det;
            if (step.x / w.x).abs().max((step.y / w.y).abs()) < 1e-13 {
                return Some(q);
            }
            let next = self.settle(q + step, 1.0)?;
            // Also stops where the domain edge holds the point back.
            let moved = next - q;
            q = next;
            if (moved.x / w.x).abs().max((moved.y / w.y).abs()) < 1e-13 {
                return Some(q);
            }
        }
        None
    }

    /// Foot point from `start`, falling back to a global search.
    pub fn foot_or_search(&self, p: DVec3, start: DVec2) -> DVec2 {
        self.foot(p, start).unwrap_or_else(|| {
            let (u, v, _, _) = self.surface.closest_point(p);
            DVec2::new(u, v)
        })
    }
}

impl ParametricSurface for Host<'_> {
    fn domain_u(&self) -> (f64, f64) {
        self.surface.domain_u()
    }
    fn domain_v(&self) -> (f64, f64) {
        self.surface.domain_v()
    }
    fn is_periodic_u(&self) -> bool {
        self.closed[0]
    }
    fn is_periodic_v(&self) -> bool {
        self.closed[1]
    }
    fn bounding_box(&self) -> IntervalBox3 {
        self.surface.bounding_box()
    }
    fn evaluate(&self, u: f64, v: f64) -> SurfaceEval {
        let wrap = |x: f64, d: (f64, f64), closed: bool| {
            if closed && !(d.0..=d.1).contains(&x) {
                d.0 + (x - d.0).rem_euclid(d.1 - d.0)
            } else {
                x
            }
        };
        self.surface.evaluate(
            wrap(u, self.surface.domain_u(), self.closed[0]),
            wrap(v, self.surface.domain_v(), self.closed[1]),
        )
    }
}

/// Coordinates `(a, b)` with `a du + b dv` equal to the tangential part of `x`.
pub(crate) fn tangent_coords(e: &SurfaceEval, x: DVec3) -> DVec2 {
    let (a, b, c) = (e.du.dot(e.du), e.du.dot(e.dv), e.dv.dot(e.dv));
    let (p, q) = (e.du.dot(x), e.dv.dot(x));
    DVec2::new(c * p - b * q, a * q - b * p) / (a * c - b * b)
}

/// Unit component of `v` perpendicular to `axis`, or zero.
pub(crate) fn reject(v: DVec3, axis: DVec3) -> DVec3 {
    let a2 = axis.length_squared();
    let r = if a2 > 0.0 { v - axis * (v.dot(axis) / a2) } else { v };
    if r.length() > 1e-9 * v.length() {
        r.normalize()
    } else {
        DVec3::ZERO
    }
}

// ---------------------------------------------------------------------------------------------
// Interpolation along the rail
// ---------------------------------------------------------------------------------------------

/// Solves `A X = B` by Gaussian elimination with partial pivoting. `b` holds `cols` values per row.
pub(crate) fn solve_dense(n: usize, a: &mut [f64], b: &mut [f64], cols: usize) -> bool {
    for k in 0..n {
        let p = (k..n)
            .max_by(|&i, &j| a[i * n + k].abs().total_cmp(&a[j * n + k].abs()))
            .unwrap_or(k);
        let pivot = a[p * n + k];
        if !(pivot.abs() > 1e-300 && pivot.is_finite()) {
            return false;
        }
        if p != k {
            for c in 0..n {
                a.swap(k * n + c, p * n + c);
            }
            for c in 0..cols {
                b.swap(k * cols + c, p * cols + c);
            }
        }
        for i in k + 1..n {
            let f = a[i * n + k] / pivot;
            if f != 0.0 {
                for c in k..n {
                    a[i * n + c] -= f * a[k * n + c];
                }
                for c in 0..cols {
                    b[i * cols + c] -= f * b[k * cols + c];
                }
            }
        }
    }
    for k in (0..n).rev() {
        for c in 0..cols {
            let s: f64 = (k + 1..n).map(|j| a[k * n + j] * b[j * cols + c]).sum();
            b[k * cols + c] = (b[k * cols + c] - s) / a[k * n + k];
        }
    }
    true
}

/// Splines of one degree with uniform spans on `[0, 1]`, optionally periodic.
#[derive(Debug, Clone, Copy)]
pub(crate) struct RailSpace {
    deg: usize,
    spans: usize,
    closed: bool,
}

impl RailSpace {
    /// Spaces to try in order. Single spans come first, so a blend is no heavier than it has to be.
    pub fn candidates(closed: bool, max_spans: usize) -> Vec<Self> {
        let space = |deg, spans| Self { deg, spans, closed };
        let (mut out, first) = if closed {
            (Vec::new(), 6)
        } else {
            (vec![space(1, 1), space(3, 1), space(5, 1), space(7, 1)], 2)
        };
        let mut spans = first;
        while spans < max_spans {
            out.push(space(5, spans));
            spans *= 2;
        }
        if closed || max_spans > 1 {
            out.push(space(5, max_spans.max(first)));
        }
        out
    }

    fn knots(&self) -> Vec<f64> {
        let mut k = vec![0.0; self.deg];
        k.extend((0..=self.spans).map(|i| i as f64 / self.spans as f64));
        k.extend(std::iter::repeat_n(1.0, self.deg));
        k
    }

    fn greville(&self, knots: &[f64]) -> Vec<f64> {
        (0..self.spans + self.deg)
            .map(|i| knots[i + 1..=i + self.deg].iter().sum::<f64>() / self.deg as f64)
            .collect()
    }

    /// Rail parameters at which the spline is made exact.
    fn sites(&self) -> Vec<f64> {
        if self.closed {
            (0..self.spans)
                .map(|i| i as f64 / self.spans as f64)
                .collect()
        } else {
            self.greville(&self.knots())
        }
    }

    /// Control points `[row][column]` of the spline through `values[site][row]`.
    fn interpolate(&self, values: &[Vec<DVec4>]) -> Option<Vec<Vec<DVec4>>> {
        if !self.closed {
            return self.interpolate_open(values);
        }
        // Interpolate with the periodic basis, then express the same piecewise polynomial on the
        // clamped knots: it lies in that space, so interpolating it there is exact.
        let (n, p, rows) = (self.spans, self.deg, values[0].len());
        let knots: Vec<f64> = (0..=n + 2 * p)
            .map(|i| (i as f64 - p as f64) / n as f64)
            .collect();
        let mut a = vec![0.0; n * n];
        for j in 0..n {
            let b = bspline_basis_derivs_stack(j + p, knots[j + p], p, &knots);
            for (r, x) in b[0].iter().enumerate().take(p + 1) {
                a[j * n + (j + r) % n] += x;
            }
        }
        let mut rhs: Vec<f64> = values.iter().flatten().flat_map(|q| [q.x, q.y, q.z, q.w]).collect();
        if !solve_dense(n, &mut a, &mut rhs, 4 * rows) {
            return None;
        }
        let resampled: Vec<Vec<DVec4>> = self
            .greville(&self.knots())
            .into_iter()
            .map(|t| {
                let s = ((t * n as f64) as usize).min(n - 1);
                let b = bspline_basis_derivs_stack(s + p, t, p, &knots);
                (0..rows)
                    .map(|row| {
                        (0..=p).fold(DVec4::ZERO, |acc, r| {
                            let at = ((s + r) % n) * 4 * rows + 4 * row;
                            acc + b[0][r] * DVec4::new(rhs[at], rhs[at + 1], rhs[at + 2], rhs[at + 3])
                        })
                    })
                    .collect()
            })
            .collect();
        self.interpolate_open(&resampled)
    }

    fn interpolate_open(&self, values: &[Vec<DVec4>]) -> Option<Vec<Vec<DVec4>>> {
        let (n, p, rows) = (self.spans + self.deg, self.deg, values[0].len());
        let knots = self.knots();
        let mut a = vec![0.0; n * n];
        for (j, t) in self.greville(&knots).into_iter().enumerate() {
            let s = find_knot_span(n, p, t, &knots);
            let b = bspline_basis_derivs_stack(s, t, p, &knots);
            for (r, x) in b[0].iter().enumerate().take(p + 1) {
                a[j * n + s - p + r] = *x;
            }
        }
        let mut x: Vec<f64> = values.iter().flatten().flat_map(|q| [q.x, q.y, q.z, q.w]).collect();
        if !solve_dense(n, &mut a, &mut x, 4 * rows) {
            return None;
        }
        Some(
            (0..rows)
                .map(|row| {
                    (0..n)
                        .map(|j| {
                            let at = j * 4 * rows + 4 * row;
                            DVec4::new(x[at], x[at + 1], x[at + 2], x[at + 3])
                        })
                        .collect()
                })
                .collect(),
        )
    }

    /// Check parameters, which fall between the interpolation sites.
    pub fn checks(&self) -> Vec<f64> {
        let n = (4 * self.spans).max(64);
        (0..=n).map(|i| i as f64 / n as f64).collect()
    }
}

/// Homogeneous control point.
pub(crate) fn lift(p: DVec3, w: f64) -> DVec4 {
    DVec4::new(p.x * w, p.y * w, p.z * w, w)
}

fn split_weights(ctrl: &[Vec<DVec4>]) -> (Vec<DVec3>, Vec<f64>) {
    ctrl.iter()
        .flatten()
        .map(|h| (h.truncate() / h.w, h.w))
        .unzip()
}

/// Interpolates points given at any parameter in `[0, 1]` to within `tol`. The flag says whether the
/// tolerance was met.
pub(crate) fn fit_curve(
    point: &dyn Fn(f64) -> Result<DVec3, FilletError>,
    closed: bool,
    tol: f64,
    max_spans: usize,
) -> Result<(NurbsCurve, bool), FilletError> {
    let mut best: Option<(NurbsCurve, f64)> = None;
    for space in RailSpace::candidates(closed, max_spans) {
        let values = space
            .sites()
            .into_iter()
            .map(|t| Ok(vec![lift(point(t)?, 1.0)]))
            .collect::<Result<Vec<_>, FilletError>>()?;
        let Some(ctrl) = space.interpolate(&values) else {
            continue;
        };
        let (points, weights) = split_weights(&ctrl);
        let curve = NurbsCurve::new(space.deg, space.knots(), &points, &weights)?;
        let mut err = 0.0_f64;
        for t in space.checks() {
            err = err.max((curve.evaluate(t).point - point(t)?).length());
        }
        if best.as_ref().is_none_or(|b| err < b.1) {
            best = Some((curve, err));
        }
        if err <= tol {
            break;
        }
    }
    best.map(|(c, e)| (c, e <= tol))
        .ok_or(FilletError::InvalidParameter("rail could not be fitted"))
}

/// Converts a fraction of a curve's length to its parameter. Rational circles and the like change
/// speed abruptly at their knots, which a blend along them would inherit as kinks.
pub(crate) struct ArcLength<'a> {
    speed: Box<dyn Fn(f64) -> f64 + 'a>,
    /// Increasing parameters and the length up to each.
    nodes: Vec<(f64, f64)>,
}

/// Five-point Gauss–Legendre rule on `[-1, 1]`.
const GAUSS: [(f64, f64); 5] = [
    (-0.906_179_845_938_664, 0.236_926_885_056_189_08),
    (-0.538_469_310_105_683_1, 0.478_628_670_499_366_47),
    (0.0, 0.568_888_888_888_888_9),
    (0.538_469_310_105_683_1, 0.478_628_670_499_366_47),
    (0.906_179_845_938_664, 0.236_926_885_056_189_08),
];

impl<'a> ArcLength<'a> {
    pub fn new(speed: impl Fn(f64) -> f64 + 'a, knots: &[f64], range: (f64, f64)) -> Self {
        const PARTS: u32 = 16;
        let mut ends = vec![range.0];
        ends.extend(knots.iter().filter(|k| **k > range.0 && **k < range.1));
        ends.push(range.1);
        ends.dedup();
        let mut map = Self {
            speed: Box::new(speed),
            nodes: vec![(range.0, 0.0)],
        };
        for w in ends.windows(2) {
            for i in 1..=PARTS {
                let t = w[0] + (w[1] - w[0]) * f64::from(i) / f64::from(PARTS);
                let (t0, s0) = map.nodes[map.nodes.len() - 1];
                map.nodes.push((t, s0 + map.length(t0, t)));
            }
        }
        map
    }

    fn length(&self, a: f64, b: f64) -> f64 {
        let (m, h) = (0.5 * (a + b), 0.5 * (b - a));
        GAUSS.iter().map(|(x, w)| w * (self.speed)(m + h * x)).sum::<f64>() * h
    }

    pub fn param(&self, fraction: f64) -> f64 {
        let last = self.nodes.len() - 1;
        if fraction <= 0.0 {
            return self.nodes[0].0;
        }
        if fraction >= 1.0 {
            return self.nodes[last].0;
        }
        let s = fraction * self.nodes[last].1;
        let i = self.nodes.partition_point(|n| n.1 <= s).clamp(1, last);
        let ((t0, s0), (t1, s1)) = (self.nodes[i - 1], self.nodes[i]);
        let mut t = t0 + (t1 - t0) * (s - s0) / (s1 - s0);
        for _ in 0..8 {
            let step = (s - s0 - self.length(t0, t)) / (self.speed)(t);
            t = (t + step).clamp(t0, t1);
            if step.abs() < 1e-15 * (t1 - t0) {
                break;
            }
        }
        t
    }

    /// Whether the speed changes abruptly at one of `knots`, or at the ends of a closed curve.
    pub fn has_kinks(&self, knots: &[f64], closed: bool) -> bool {
        let (a, b) = (self.nodes[0].0, self.nodes[self.nodes.len() - 1].0);
        let w = b - a;
        let h = 1e-5 * w;
        let speed = &self.speed;
        let kink = |before: f64, at: f64, after: f64| {
            (speed(before) - 2.0 * speed(at) + speed(after)).abs() / h * w > 1e-3 * speed(at)
        };
        knots
            .iter()
            .any(|k| *k > a + h && *k < b - h && kink(k - h, *k, k + h))
            || closed && kink(b - h, a, a + h)
    }
}

// ---------------------------------------------------------------------------------------------
// Blend surfaces
// ---------------------------------------------------------------------------------------------

/// Exact cross-section at one rail parameter.
#[derive(Debug, Clone)]
pub(crate) struct Section {
    /// Homogeneous Bézier control points across the blend, from side A to side B.
    pub rows: Vec<DVec4>,
    /// Contact parameters on the two joined surfaces (ignored for free curves).
    pub uv: [DVec2; 2],
}

impl Section {
    fn point(&self, u: f64) -> DVec3 {
        let mut q = self.rows.clone();
        while q.len() > 1 {
            for i in 0..q.len() - 1 {
                q[i] = (1.0 - u) * q[i] + u * q[i + 1];
            }
            q.pop();
        }
        q[0].truncate() / q[0].w
    }
}

/// One side to join. `None` stands for a free curve.
#[derive(Debug, Clone, Copy)]
pub(crate) struct Joint<'a> {
    pub host: Option<Host<'a>>,
    pub continuity: Continuity,
}

/// Where two line segments cross, as shares of both.
fn crossing(a: DVec2, b: DVec2, c: DVec2, d: DVec2) -> Option<(f64, f64)> {
    let (r, s, q) = (b - a, d - c, c - a);
    let cross = |x: DVec2, y: DVec2| x.x * y.y - x.y * y.x;
    let det = cross(r, s);
    if det.abs() < 1e-300 {
        return None;
    }
    let (t, u) = (cross(q, s) / det, cross(q, r) / det);
    // With one end of each segment, so that a crossing at a corner counts once.
    ((0.0..1.0).contains(&t) && (0.0..1.0).contains(&u)).then_some((t, u))
}

/// Cuts a counter-clockwise loop along a path and keeps the parts on its left. `None` if the path
/// does not cross it.
fn cut_loop(rim: &[DVec2], path: &[DVec2]) -> Option<Vec<Vec<DVec2>>> {
    struct Hit {
        rim: f64,
        path: f64,
        point: DVec2,
        /// Whether the rim goes from the left of the path to the right.
        leaves: bool,
    }
    let n = rim.len();
    let mut hits = Vec::new();
    for i in 0..n {
        let (a, b) = (rim[i], rim[(i + 1) % n]);
        for (k, w) in path.windows(2).enumerate() {
            if let Some((t, u)) = crossing(a, b, w[0], w[1]) {
                let (r, s) = (b - a, w[1] - w[0]);
                let leaves = s.x * r.y - s.y * r.x < 0.0;
                hits.push(Hit { rim: i as f64 + t, path: k as f64 + u, point: a + r * t, leaves });
            }
        }
    }
    if hits.is_empty() || !hits.len().is_multiple_of(2) {
        return None;
    }
    hits.sort_by(|a, b| a.path.total_cmp(&b.path));
    // Along the path, each part inside the loop goes from a crossing where the rim leaves the left
    // side to the next one, where it comes back.
    if hits.chunks(2).any(|h| h[0].leaves == h[1].leaves) {
        return None;
    }
    let mut open: Vec<usize> = (0..hits.len()).filter(|k| !hits[*k].leaves).collect();
    let mut loops = Vec::new();
    while let Some(first) = open.pop() {
        let mut points = Vec::new();
        let mut at = first;
        loop {
            // Along the rim to the next crossing, which leaves the left side.
            let ahead = |k: usize| (hits[k].rim - hits[at].rim).rem_euclid(n as f64);
            let next = (0..hits.len()).filter(|k| *k != at).min_by(|a, b| ahead(*a).total_cmp(&ahead(*b)))?;
            if !hits[next].leaves {
                return None;
            }
            points.push(hits[at].point);
            let corners = (ahead(next) + hits[at].rim.fract()).floor() as usize;
            points.extend((1..=corners).map(|k| rim[(hits[at].rim as usize + k) % n]));
            points.push(hits[next].point);
            // Along the path to where the rim comes back.
            let back = if next % 2 == 0 { next + 1 } else { next - 1 };
            let (from, to) = (hits[next].path, hits[back].path);
            let between: Vec<DVec2> =
                (0..path.len()).filter(|k| (*k as f64) > from.min(to) && (*k as f64) < from.max(to)).map(|k| path[k]).collect();
            if from < to { points.extend(between) } else { points.extend(between.iter().rev()) }
            at = back;
            if at == first {
                break;
            }
            open.retain(|k| *k != at);
        }
        points.dedup_by(|a, b| (*a - *b).length() < 1e-12);
        loops.push(points);
    }
    Some(loops)
}

/// A blend's contact curve on one of the surfaces it joins.
#[derive(Debug, Clone)]
pub struct BlendRail {
    /// The contact curve in space.
    pub curve: NurbsCurve,
    /// Increasing parameters of `curve` at which [`Self::uv`] is given.
    pub params: Vec<f64>,
    /// Parameters on the joined surface at [`Self::params`], inside its domain. A rail that crosses
    /// the seam of a closed surface jumps there.
    pub uv: Vec<DVec2>,
    pub is_closed: bool,
    /// Whether the blend is on the left of the rail, seen in the surface's parameter plane.
    pub blend_on_left: bool,
}

impl BlendRail {
    pub(crate) fn new(
        curve: NurbsCurve,
        params: Vec<f64>,
        uv: &[DVec2],
        host: &Host,
        is_closed: bool,
        into_blend: impl Fn(f64) -> DVec3,
    ) -> Self {
        let uv: Vec<DVec2> = uv
            .iter()
            .map(|q| host.settle(*q, 1.0).unwrap_or(*q))
            .collect();
        let k = params.len() / 2;
        let e = host.evaluate(uv[k].x, uv[k].y);
        let along = tangent_coords(&e, curve.evaluate(params[k]).d1);
        let into = tangent_coords(&e, into_blend(params[k]));
        Self {
            curve,
            params,
            uv,
            is_closed,
            blend_on_left: along.x * into.y - along.y * into.x > 0.0,
        }
    }

    /// The rail as a polyline on `surface`, the surface it was made for.
    pub fn to_curve_on_surface(&self, surface: &NurbsSurface) -> CurveOnSurface {
        let points_3d: Vec<DVec3> = self
            .uv
            .iter()
            .map(|q| surface.evaluate(q.x, q.y).point)
            .collect();
        let max_distance = points_3d
            .iter()
            .zip(&self.params)
            .map(|(p, t)| (*p - self.curve.evaluate(*t).point).length())
            .fold(0.0, f64::max);
        CurveOnSurface {
            pcurve_uv: self.uv.clone(),
            points_3d,
            max_distance,
            max_orthogonality_err: 0.0,
        }
    }

    /// Cuts a face that can have trims already along the rail. What is left can be several faces.
    pub fn trim_face(&self, face: &TrimmedNurbsSurface) -> Result<Vec<TrimmedNurbsSurface>, FilletError> {
        let kept = self.trim(&face.surface);
        if face.is_whole() {
            return kept.map(|t| vec![t]);
        }
        let host = Host::new(&face.surface);
        let (u, v) = (face.surface.domain_u(), face.surface.domain_v());
        let (lo, hi) = (DVec2::new(u.0, v.0), DVec2::new(u.1, v.1));
        let mut path = vec![self.uv[0]];
        for q in &self.uv[1..] {
            path.push(host.nearest_copy(path[path.len() - 1], *q));
        }
        if self.is_closed {
            let kept = kept?;
            if !path.iter().all(|p| face.contains_uv(p.x, p.y)) {
                return Err(FilletError::RailDoesNotDivideSurface);
            }
            let (mut out, holes) = if kept.inner_loops.is_empty() {
                (kept, face.inner_loops.clone())
            } else {
                (face.clone(), kept.inner_loops)
            };
            for h in holes {
                if out.contains_uv(h.points_uv[0].x, h.points_uv[0].y) {
                    out.add_hole_loop(h)?;
                }
            }
            return Ok(vec![out]);
        }
        // Keep the part on the left of the path, and let it cross the border of the surface.
        if self.blend_on_left {
            path.reverse();
        }
        let n = path.len();
        let past = |end: DVec2, before: DVec2| {
            let d = end - before;
            let end = snap_to_edge(end, lo, hi).unwrap_or(end);
            end + d * (1e-6 * (hi - lo).length() / d.length().max(1e-300))
        };
        (path[0], path[n - 1]) = (past(path[0], path[1]), past(path[n - 1], path[n - 2]));
        let cut = cut_loop(&face.outer_loop.points_uv, &path).ok_or(FilletError::RailDoesNotDivideSurface)?;
        let mut faces = Vec::new();
        for outer in cut {
            let rim = TrimLoop2D::new(outer, true)?;
            faces.push(TrimmedNurbsSurface::with_trim_loops(face.surface.clone(), rim, Vec::new())?);
        }
        for hole in &face.inner_loops {
            let p = &hole.points_uv;
            let crossed = (0..p.len()).any(|i| {
                path.windows(2).any(|w| crossing(p[i], p[(i + 1) % p.len()], w[0], w[1]).is_some())
            });
            if crossed {
                return Err(FilletError::RailDoesNotDivideSurface);
            }
            if let Some(f) = faces.iter_mut().find(|f| f.contains_uv(p[0].x, p[0].y)) {
                f.add_hole_loop(hole.clone())?;
            }
        }
        Ok(faces)
    }

    /// Alias **Auto Trim**: cuts `surface` along the rail and drops the part under the blend.
    ///
    /// The rail must divide the surface: either it is closed or it ends on the surface's edges. On
    /// a closed surface it may cross the seam as long as the kept part is one piece in the
    /// parameter plane.
    pub fn trim(&self, surface: &NurbsSurface) -> Result<TrimmedNurbsSurface, FilletError> {
        let host = Host::new(surface);
        let (u, v) = (surface.domain_u(), surface.domain_v());
        let (lo, hi) = (DVec2::new(u.0, v.0), DVec2::new(u.1, v.1));
        let mut path = vec![self.uv[0]];
        for q in &self.uv[1..] {
            path.push(host.nearest_copy(path[path.len() - 1], *q));
        }
        // Keep the part on the left of the path.
        if self.blend_on_left {
            path.reverse();
        }
        let mut pieces = split_at_seams(&path, host.closed, lo, hi);
        if self.is_closed {
            let winds = path[path.len() - 1] - path[0];
            let winds = winds.x.abs() > 0.5 * (hi.x - lo.x) || winds.y.abs() > 0.5 * (hi.y - lo.y);
            if pieces.len() == 1 && !winds {
                path.pop();
                let keep_inside = signed_area(&path) > 0.0;
                let rim = TrimLoop2D::new(path, keep_inside)?;
                return Ok(if keep_inside {
                    TrimmedNurbsSurface::with_trim_loops(surface.clone(), rim, Vec::new())?
                } else {
                    let mut t = TrimmedNurbsSurface::untrimmed(surface.clone());
                    t.add_hole_loop(rim)?;
                    t
                });
            }
            // Unless the path starts on the seam, its last piece continues into the first.
            if snap_to_edge(pieces[0][0], lo, hi).is_none()
                && let Some(mut last) = pieces.pop()
            {
                last.extend_from_slice(&pieces[0][1..]);
                pieces[0] = last;
            }
        }
        for piece in &mut pieces {
            let end = piece.len() - 1;
            for k in [0, end] {
                piece[k] =
                    snap_to_edge(piece[k], lo, hi).ok_or(FilletError::RailDoesNotDivideSurface)?;
            }
        }
        // Join the pieces counter-clockwise along the domain boundary.
        let mut rim: Vec<DVec2> = Vec::new();
        let mut i = 0;
        for _ in 0..pieces.len() {
            rim.extend_from_slice(&pieces[i]);
            let from = perimeter(pieces[i][pieces[i].len() - 1], lo, hi);
            let ahead = |k: usize| (perimeter(pieces[k][0], lo, hi) - from).rem_euclid(4.0);
            let next = (0..pieces.len())
                .min_by(|a, b| ahead(*a).total_cmp(&ahead(*b)))
                .unwrap_or(0);
            let to = from + ahead(next);
            let mut c = from.floor() + 1.0;
            while c < to {
                rim.push(match c as usize % 4 {
                    0 => lo,
                    1 => DVec2::new(hi.x, lo.y),
                    2 => hi,
                    _ => DVec2::new(lo.x, hi.y),
                });
                c += 1.0;
            }
            i = next;
            if i == 0 {
                break;
            }
        }
        let whole = pieces.iter().all(|p| rim.contains(&p[0]));
        if !whole || signed_area(&rim) <= 0.0 {
            return Err(FilletError::TrimSplitBySeam);
        }
        Ok(TrimmedNurbsSurface::with_trim_loops(
            surface.clone(),
            TrimLoop2D::new(rim, true)?,
            Vec::new(),
        )?)
    }
}

fn signed_area(path: &[DVec2]) -> f64 {
    let n = path.len();
    (0..n)
        .map(|i| (path[i], path[(i + 1) % n]))
        .map(|(a, b)| 0.5 * (a.x * b.y - a.y * b.x))
        .sum()
}

/// Cuts an unwrapped path where it meets a seam and moves each piece into the domain.
fn split_at_seams(
    path: &[DVec2],
    closed: [bool; 2],
    lo: DVec2,
    hi: DVec2,
) -> Vec<Vec<DVec2>> {
    let w = hi - lo;
    // Coordinates in which every seam is at a whole number.
    let unit = |q: DVec2| [(q.x - lo.x) / w.x, (q.y - lo.y) / w.y];
    let on_seam = |x: f64| (x - x.round()).abs() < 1e-12;
    let mut pieces = vec![vec![path[0]]];
    for (i, s) in path.windows(2).enumerate() {
        let (a, b) = (unit(s[0]), unit(s[1]));
        let mut cuts: Vec<f64> = Vec::new();
        for k in (0..2).filter(|k| closed[*k]) {
            let level = a[k].max(b[k]).floor();
            let t = (level - a[k]) / (b[k] - a[k]);
            if t > 0.0 && t < 1.0 && !on_seam(a[k]) && !on_seam(b[k]) {
                cuts.push(t);
            }
        }
        cuts.sort_by(f64::total_cmp);
        if i + 2 < path.len() && (0..2).any(|k| closed[k] && on_seam(b[k])) {
            cuts.push(1.0);
        }
        for t in cuts {
            let q = s[0] + (s[1] - s[0]) * t;
            if let Some(p) = pieces.last_mut() {
                p.push(q);
            }
            pieces.push(vec![q]);
        }
        if let Some(p) = pieces.last_mut() {
            p.push(s[1]);
        }
    }
    for piece in &mut pieces {
        // A point away from the ends tells which copy of the domain the piece lies in.
        let m = piece.len() / 2;
        let inner = unit((piece[m - 1] + piece[m]) * 0.5);
        let shift = DVec2::new(
            if closed[0] { inner[0].floor() * w.x } else { 0.0 },
            if closed[1] { inner[1].floor() * w.y } else { 0.0 },
        );
        for q in piece.iter_mut() {
            *q = *q - shift;
        }
    }
    pieces
}

fn snap_to_edge(q: DVec2, lo: DVec2, hi: DVec2) -> Option<DVec2> {
    let w = hi - lo;
    [
        ((q.x - lo.x).abs() / w.x, DVec2::new(lo.x, q.y)),
        ((q.x - hi.x).abs() / w.x, DVec2::new(hi.x, q.y)),
        ((q.y - lo.y).abs() / w.y, DVec2::new(q.x, lo.y)),
        ((q.y - hi.y).abs() / w.y, DVec2::new(q.x, hi.y)),
    ]
    .into_iter()
    .min_by(|a, b| a.0.total_cmp(&b.0))
    .filter(|(d, _)| *d < 1e-6)
    .map(|(_, p)| p.max(lo).min(hi))
}

/// Position along the domain boundary, counter-clockwise from `lo`, one unit per edge.
fn perimeter(q: DVec2, lo: DVec2, hi: DVec2) -> f64 {
    let (x, y) = ((q.x - lo.x) / (hi.x - lo.x), (q.y - lo.y) / (hi.y - lo.y));
    if q.y == lo.y && q.x < hi.x {
        x
    } else if q.x == hi.x && q.y < hi.y {
        1.0 + y
    } else if q.y == hi.y && q.x > lo.x {
        3.0 - x
    } else {
        4.0 - y
    }
}

/// A fitted blend with its measurements.
#[derive(Debug, Clone)]
pub(crate) struct BlendFit {
    pub surface: NurbsSurface,
    /// Contact curves, for the sides that lie on a surface.
    pub rails: [Option<BlendRail>; 2],
    pub reports: [SurfaceSeamReport; 2],
    /// Largest distance between the surface and the exact sections.
    pub max_section_deviation: f64,
    pub converged: bool,
}

/// Surface through the rows of homogeneous control points that `rows` gives at any rail parameter,
/// or `None` if this space cannot represent them.
pub(crate) fn fit_rows(
    space: RailSpace,
    rows: &dyn Fn(f64) -> Result<Vec<DVec4>, FilletError>,
    deg_u: usize,
    knots_u: Vec<f64>,
) -> Result<Option<NurbsSurface>, FilletError> {
    let values = space
        .sites()
        .into_iter()
        .map(rows)
        .collect::<Result<Vec<_>, _>>()?;
    let Some(ctrl) = space.interpolate(&values) else {
        return Ok(None);
    };
    if ctrl.iter().flatten().any(|h| h.w.is_nan() || h.w <= 0.0) {
        return Ok(None);
    }
    let (points, weights) = split_weights(&ctrl);
    Ok(Some(NurbsSurface::new(
        deg_u,
        space.deg,
        knots_u,
        space.knots(),
        ctrl.len(),
        space.spans + space.deg,
        &points,
        &weights,
    )?))
}

/// Interpolates `section`, defined on `[0, 1]`, by a surface with `u` across and `v` along the
/// blend, adding spans until every tolerance is met between the interpolated sections too.
pub(crate) fn fit_blend(
    section: &dyn Fn(f64) -> Result<Section, FilletError>,
    joints: [Joint; 2],
    closed: bool,
    size: f64,
    tol: &BlendTolerances,
) -> Result<BlendFit, FilletError> {
    let deg_u = section(0.0)?.rows.len() - 1;
    let mut knots_u = vec![0.0; deg_u + 1];
    knots_u.extend(std::iter::repeat_n(1.0, deg_u + 1));
    let mut best: Option<(BlendFit, f64)> = None;
    for space in RailSpace::candidates(closed, tol.max_spans) {
        let Some(surface) = fit_rows(
            space,
            &|t| section(t).map(|s| s.rows),
            deg_u,
            knots_u.clone(),
        )?
        else {
            continue;
        };

        let checks = space.checks();
        let mut reports = [SurfaceSeamReport::empty(checks.len()); 2];
        let mut uv = [Vec::new(), Vec::new()];
        let mut deviation = 0.0_f64;
        for &v in &checks {
            let s = section(v)?;
            for k in 0..=4 {
                let u = f64::from(k) / 4.0;
                let d = (surface.evaluate(u, v).point - s.point(u)).length();
                deviation = deviation.max(d);
            }
            for (i, joint) in joints.iter().enumerate() {
                let Some(host) = joint.host else { continue };
                let f = surface.evaluate(i as f64, v);
                let q = host.foot_or_search(f.point, s.uv[i]);
                uv[i].push(q);
                let t = host.evaluate(q.x, q.y);
                let r = &mut reports[i];
                r.max_position_gap = r.max_position_gap.max((f.point - t.point).length());
                let n = t.normal().ok_or(FilletError::DegenerateCorner)?;
                r.include(&measure_boundary_mismatch(&f, DVec2::new(1.0, 0.0), &t, n));
            }
        }
        let score = (0..2)
            .map(|i| tol.score(&reports[i], joints[i].continuity, size))
            .fold(deviation / tol.position, f64::max);
        if best.as_ref().is_none_or(|b| score < b.1) {
            let mut rails = [None, None];
            for (i, uv) in uv.iter().enumerate() {
                if let Some(host) = &joints[i].host {
                    let end = i as f64;
                    let sign = 1.0 - 2.0 * end;
                    rails[i] = Some(BlendRail::new(
                        surface.extract_iso_u(end)?,
                        checks.clone(),
                        uv,
                        host,
                        closed,
                        |v| surface.evaluate(end, v).du * sign,
                    ));
                }
            }
            let fit = BlendFit {
                surface,
                rails,
                reports,
                max_section_deviation: deviation,
                converged: score <= 1.0,
            };
            best = Some((fit, score));
        }
        if score <= 1.0 {
            break;
        }
    }
    best.map(|b| b.0)
        .ok_or(FilletError::InvalidParameter("blend could not be fitted"))
}

/// Longest run of parameters in `[0, 1]` where `ok` holds, with its ends located by bisection, or
/// `None` if it holds nowhere. A closed rail comes back whole or, when interrupted, as the longest
/// piece that does not cross the start.
///
/// The ends found by bisection are drawn in a little: right at the limit, rounding alone decides
/// whether `ok` holds when the same place is worked out again.
pub(crate) fn valid_range(ok: &dyn Fn(f64) -> bool) -> Option<(f64, f64)> {
    const N: usize = 64;
    let at = |i: usize| i as f64 / N as f64;
    let good = (0..=N).map(|i| ok(at(i))).chain([false]);
    let mut best: Option<(usize, usize)> = None;
    let mut start = None;
    for (i, g) in good.enumerate() {
        match (g, start) {
            (true, None) => start = Some(i),
            (false, Some(s)) => {
                if best.is_none_or(|(a, b)| i - 1 - s > b - a) {
                    best = Some((s, i - 1));
                }
                start = None;
            }
            _ => {}
        }
    }
    let (a, b) = best?;
    let edge = |mut inside: f64, mut outside: f64| {
        for _ in 0..50 {
            let m = 0.5 * (inside + outside);
            if ok(m) {
                inside = m;
            } else {
                outside = m;
            }
        }
        inside
    };
    let lo = if a == 0 { 0.0 } else { edge(at(a), at(a - 1)) };
    let hi = if b == N { 1.0 } else { edge(at(b), at(b + 1)) };
    let inset = 1e-10 * (hi - lo);
    let (lo, hi) = (if a == 0 { lo } else { lo + inset }, if b == N { hi } else { hi - inset });
    (hi > lo).then_some((lo, hi))
}

// ---------------------------------------------------------------------------------------------
// Curvature-continuous sections
// ---------------------------------------------------------------------------------------------

/// How a polynomial section leaves one side.
#[derive(Debug, Clone, Copy)]
pub(crate) struct Takeoff<'a> {
    pub point: DVec3,
    /// Surface to follow, with its unit normal.
    pub target: Option<(&'a SurfaceEval, DVec3)>,
    /// Unit direction into the blend, tangent to the surface for `G1` and above.
    pub dir: DVec3,
    /// Length of the first derivative.
    pub speed: f64,
    pub continuity: Continuity,
    /// Shifts the innermost control point of this side along `dir`, in units of the control point
    /// spacing. This changes the fullness of the middle without changing the continuity.
    pub crown: f64,
}

impl Takeoff<'_> {
    /// Control points this side defines besides the end point. Two are kept even below `G2`, which
    /// gives every section a handle to shape its middle.
    fn handles(&self) -> usize {
        if self.continuity == Continuity::G3 { 3 } else { 2 }
    }

    /// The side's control points for a section of degree `n`, starting with the end point.
    fn control_points(&self, n: usize) -> Vec<DVec3> {
        let m = self.handles();
        let mut d = [self.point, self.dir * self.speed, DVec3::ZERO, DVec3::ZERO];
        if let Some((t, nrm)) = self.target {
            if self.continuity >= Continuity::G2 {
                d[2] = nrm * path_normal(t, nrm, d[1], DVec3::ZERO)[1];
            }
            if self.continuity >= Continuity::G3 {
                d[3] = nrm * path_normal(t, nrm, d[1], d[2])[2];
            }
        }
        // Finite differences of the control points: Δᵏ = d_k (n − k)! / n!.
        let mut scale = 1.0;
        for (k, dk) in d.iter_mut().enumerate().skip(1) {
            scale /= (n + 1 - k) as f64;
            *dk = *dk * scale;
        }
        let choose = [[1.0, 0.0, 0.0, 0.0], [1.0, 1.0, 0.0, 0.0], [1.0, 2.0, 1.0, 0.0], [1.0, 3.0, 3.0, 1.0]];
        let mut out: Vec<DVec3> = (0..=m)
            .map(|k| (0..=k).fold(DVec3::ZERO, |acc, j| acc + d[j] * choose[k][j]))
            .collect();
        out[m] += self.dir * (self.crown * self.speed / n as f64);
        out
    }
}

fn path_normal(t: &SurfaceEval, n: DVec3, s1: DVec3, s2: DVec3) -> [f64; 3] {
    kernel_class_a::path_normal_derivs(t, n, s1, s2)
}

/// Single-span polynomial section of the lowest degree (at least 5) that meets both sides.
pub(crate) fn polynomial_section(a: &Takeoff, b: &Takeoff) -> Vec<DVec4> {
    let n = a.handles() + b.handles() + 1;
    let mut rows = a.control_points(n);
    rows.extend(b.control_points(n).into_iter().rev());
    rows.into_iter().map(|p| lift(p, 1.0)).collect()
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn periodic_interpolation_closes_smoothly() {
        let circle = |t: f64| {
            let a = std::f64::consts::TAU * t;
            Ok(DVec3::new(a.cos(), a.sin(), (2.0 * a).sin()))
        };
        let (c, ok) = fit_curve(&circle, true, 1e-7, 64).unwrap();
        assert!(ok);
        let (a, b) = (c.evaluate(0.0), c.evaluate(1.0));
        assert!((a.point - b.point).length() < 1e-12);
        assert!((a.d1 - b.d1).length() < 1e-9);
        assert!((a.d2 - b.d2).length() < 1e-6);
    }

    #[test]
    fn arc_length_removes_the_kinks_of_a_rational_circle() {
        let c = NurbsCurve::circle(kernel_geom::Axis3::world(DVec3::ZERO), 2.0).unwrap();
        let map = ArcLength::new(|t| c.evaluate(t).d1.length(), c.knots(), c.domain());
        assert!(map.has_kinks(c.knots(), true));
        for i in 0..=50 {
            let f = f64::from(i) / 50.0;
            let a = std::f64::consts::TAU * f;
            let p = c.evaluate(map.param(f)).point;
            assert!((p - DVec3::new(2.0 * a.cos(), 2.0 * a.sin(), 0.0)).length() < 1e-9);
        }
    }

    #[test]
    fn valid_range_finds_the_ends_of_the_longest_run() {
        let ok = |t: f64| (0.1..0.2).contains(&t) || (0.43..0.9).contains(&t);
        let (a, b) = valid_range(&ok).unwrap();
        assert!((a - 0.43).abs() < 1e-9 && (b - 0.9).abs() < 1e-9);
        // Off the limit by more than rounding, so that the ends hold when worked out again.
        assert!(a - 0.43 > 1e-12 && 0.9 - b > 1e-12);
        assert_eq!(valid_range(&|_| true), Some((0.0, 1.0)));
        assert_eq!(valid_range(&|_| false), None);
    }
}
