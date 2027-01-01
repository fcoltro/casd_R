//! Alias **N-Sided / Fill / xNURBS**: fills a closed loop of NURBS curves, surface edges and
//! curves-on-surface with one adaptive multi-span [`NurbsSurface`].
//!
//! Four well-separated sides map to the natural edges of an untrimmed surface. Any other loop is
//! laid out in a planar parameter domain and returned as a [`TrimmedNurbsSurface`], the way xNURBS
//! does it, which avoids singular corners. [`FillResult::to_patches`] converts the result to a
//! network of untrimmed four-sided patches.
//!
//! Continuity is imposed geometrically. Along a boundary with unit normal `n`, and for a parameter
//! direction `w` crossing it, the `k`-th derivative of the fill satisfies `n · D_wᵏS = n · D_wᵏT`,
//! where `T` is the neighbour followed along the matching path. This is linear in the control
//! points once the lower-order derivatives are known, so those are updated by fixed-point iteration
//! against a single factorization.

use std::fmt;

use kernel_class_a::{Continuity, SurfaceSeamReport, directional_normal_curvature};
use kernel_geom::{
    EdgeSide, GeomError, NurbsCurve, NurbsSurface, ParametricCurve, ParametricSurface, SurfaceEval,
    TrimLoop2D, TrimmedNurbsSurface, interpolate_surface_grid,
};
use kernel_math::{DVec2, DVec3, bspline_basis_derivs_stack, find_knot_span};

use crate::band::{BandCholesky, BandMatrix};

/// Six-point Gauss–Legendre rule on `[0, 1]`, exact to degree 11 (products of quintic bases).
const GAUSS: [(f64, f64); 6] = [
    (0.033_765_242_898_423_97, 0.085_662_246_189_585_25),
    (0.169_395_306_766_867_7, 0.180_380_786_524_069_3),
    (0.380_690_406_958_401_5, 0.233_956_967_286_345_52),
    (0.619_309_593_041_598_5, 0.233_956_967_286_345_52),
    (0.830_604_693_233_132_4, 0.180_380_786_524_069_3),
    (0.966_234_757_101_576, 0.085_662_246_189_585_25),
];

/// Penalty on boundary rows. Multiplier updates remove the error it leaves, but slowly when it does
/// not clearly dominate the energy: at `1e5` the gap was still `3e-5` after 30 updates.
const PENALTY: f64 = 1e8;
/// Weak pull towards the natural cross-boundary flow. It picks the side of the tangent plane the
/// fill leaves on, which the tangent-plane condition alone leaves open.
const FLOW_WEIGHT: f64 = 0.05;
/// Same pull when the caller asks for an explicit fullness.
const FULLNESS_WEIGHT: f64 = 50.0;
const MAX_FIXED_POINT_ITERS: usize = 20;

#[derive(Debug, Clone, PartialEq)]
pub enum FillError {
    /// Options or sides are inconsistent.
    InvalidInput(&'static str),
    /// Consecutive sides do not meet: `gap` is the distance from the end of `side` to the next one.
    OpenLoop { side: usize, gap: f64 },
    /// An adjacent surface has no usable normal along `side`.
    DegenerateSide(usize),
    SolverFailed(&'static str),
    Geometry(GeomError),
}

impl fmt::Display for FillError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::InvalidInput(m) => write!(f, "invalid fill input: {m}"),
            Self::OpenLoop { side, gap } => {
                write!(f, "fill boundary is open after side {side} (gap {gap:.3e})")
            }
            Self::DegenerateSide(s) => write!(f, "adjacent surface is degenerate along side {s}"),
            Self::SolverFailed(m) => write!(f, "fill solver failed: {m}"),
            Self::Geometry(e) => write!(f, "fill geometry error: {e}"),
        }
    }
}

impl std::error::Error for FillError {}

impl From<GeomError> for FillError {
    fn from(e: GeomError) -> Self {
        Self::Geometry(e)
    }
}

/// Geometry of one side of the loop. Ranges are in the parameter along the edge or curve.
#[derive(Debug, Clone)]
pub enum FillBoundary {
    /// A free curve (`G0` only).
    Curve(NurbsCurve),
    /// An edge of an adjacent surface, or part of it.
    SurfaceEdge {
        surface: NurbsSurface,
        edge: EdgeSide,
        range: Option<(f64, f64)>,
    },
    /// A curve lying on `surface` (it is projected onto it).
    CurveOnSurface {
        surface: NurbsSurface,
        curve: NurbsCurve,
        range: Option<(f64, f64)>,
    },
}

/// One side of a fill with its continuity and shape controls.
#[derive(Debug, Clone)]
pub struct FillSide {
    pub boundary: FillBoundary,
    pub continuity: Continuity,
    /// Cross-boundary tangent length relative to the natural one (`None` lets the energy decide).
    pub fullness: Option<f64>,
    /// For [`FillBoundary::CurveOnSurface`]: leave towards the other side of the curve than the
    /// automatic choice, which is the side facing the middle of the loop.
    pub flip_side: bool,
}

impl FillSide {
    /// Positional side from a free curve.
    pub fn curve(curve: NurbsCurve) -> Self {
        Self::new(FillBoundary::Curve(curve), Continuity::G0)
    }

    /// Full edge of an adjacent surface.
    pub fn surface_edge(surface: NurbsSurface, edge: EdgeSide, continuity: Continuity) -> Self {
        Self::new(
            FillBoundary::SurfaceEdge {
                surface,
                edge,
                range: None,
            },
            continuity,
        )
    }

    /// Full curve lying on `surface`.
    pub fn curve_on_surface(
        surface: NurbsSurface,
        curve: NurbsCurve,
        continuity: Continuity,
    ) -> Self {
        Self::new(
            FillBoundary::CurveOnSurface {
                surface,
                curve,
                range: None,
            },
            continuity,
        )
    }

    pub fn new(boundary: FillBoundary, continuity: Continuity) -> Self {
        Self {
            boundary,
            continuity,
            fullness: None,
            flip_side: false,
        }
    }

    /// Sets the cross-boundary tangent length relative to the natural one.
    pub fn with_fullness(mut self, fullness: f64) -> Self {
        self.fullness = Some(fullness);
        self
    }
}

/// How the loop is laid out in the parameter domain.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum FillDomain {
    /// Four-sided when there are four sides with clear corners, trimmed otherwise.
    Auto,
    /// Sides are the natural edges of an untrimmed surface (exactly four sides).
    FourSided,
    /// The fill is a larger surface trimmed by the loop (any number of sides).
    Trimmed,
}

#[derive(Debug, Clone)]
pub struct FillOptions {
    /// Polynomial degree in both directions, `3..=5`. `G3` needs at least 4.
    pub degree: usize,
    pub domain: FillDomain,
    pub initial_spans: usize,
    /// Refinement stops once a direction has this many spans.
    pub max_spans: usize,
    pub max_refinements: usize,
    pub tol_position: f64,
    pub tol_angle_deg: f64,
    pub tol_curvature: f64,
    pub tol_curvature_rate: f64,
    /// Membrane weight. `0` gives the smoothest fill, larger values pull it taut.
    pub tension: f64,
    /// Height by which to push the middle along the loop normal (right-handed about the loop, in
    /// model units) without changing the boundary conditions.
    pub bubble: f64,
    /// Points the fill passes through.
    pub guide_points: Vec<DVec3>,
    /// Curves the fill passes through.
    pub guide_curves: Vec<NurbsCurve>,
    /// Largest accepted gap between consecutive sides.
    pub loop_tol: f64,
}

impl Default for FillOptions {
    fn default() -> Self {
        Self {
            degree: 4,
            domain: FillDomain::Auto,
            initial_spans: 4,
            max_spans: 20,
            max_refinements: 6,
            tol_position: 1e-4,
            tol_angle_deg: 0.05,
            tol_curvature: 1e-2,
            tol_curvature_rate: 5e-2,
            tension: 0.0,
            bubble: 0.0,
            guide_points: Vec::new(),
            guide_curves: Vec::new(),
            loop_tol: 1e-4,
        }
    }
}

/// Measured continuity along one side, sampled between the stations used by the solver.
#[derive(Debug, Clone, Copy)]
pub struct FillSideReport {
    pub requested: Continuity,
    pub seam: SurfaceSeamReport,
    /// Whether the measured values meet the tolerances for `requested`.
    pub within_tolerance: bool,
}

#[derive(Debug, Clone)]
pub struct FillResult {
    /// The fill. For a four-sided domain the trim loop is the natural boundary.
    pub surface: TrimmedNurbsSurface,
    /// `true` when the sides are the natural edges of `surface.surface`.
    pub is_four_sided: bool,
    /// Number of solves, counting the first.
    pub levels: usize,
    /// Every side and guide is within tolerance. Check this: the best surface found is returned
    /// even when the span limit or incompatible corners prevent it.
    pub converged: bool,
    pub sides: Vec<FillSideReport>,
    pub max_guide_gap: f64,
    /// Largest angle between the tangent planes two sides ask for at a shared corner. No smooth
    /// fill can meet both sides there when this exceeds the angle tolerance.
    pub max_corner_mismatch_deg: f64,
    boundary: Boundary,
}

/// Four-sided patch network from [`FillResult::to_patches`].
#[derive(Debug, Clone)]
pub struct FillPatchNetwork {
    /// One patch per side, each with its `(0, 0)` corner at the start of that side. The `U1` edge
    /// of patch `i` is the `V1` edge of patch `i + 1`, with identical control points.
    pub patches: Vec<NurbsSurface>,
    /// Largest distance measured between the patches and the original fill.
    pub max_deviation: f64,
}

// ---------------------------------------------------------------------------------------------
// Boundary sampling
// ---------------------------------------------------------------------------------------------

#[derive(Debug, Clone, Copy)]
struct SideSample {
    point: DVec3,
    /// `dP/ds` for `s` running along the loop.
    tangent: DVec3,
    /// Adjacent surface and its unit normal.
    target: Option<(SurfaceEval, DVec3)>,
    /// Unit tangent of the adjacent surface pointing into the hole, perpendicular to the edge.
    inward: DVec3,
}

#[derive(Debug, Clone)]
struct LoopSide {
    spec: FillSide,
    range: (f64, f64),
    reversed: bool,
    /// Sign that turns `n × t` into the hole direction (curves on surface only).
    inward_sign: f64,
    /// Surface parameters at evenly spaced curve parameters (curves on surface only).
    trace: Vec<DVec2>,
}

/// Number of intervals in [`LoopSide::trace`].
const TRACE: usize = 32;

/// Foot point of `p` on `surface` by Newton iteration from `start`, or `None` if it does not
/// settle inside the domain near the start.
fn project_from(surface: &NurbsSurface, p: DVec3, start: DVec2, reach: f64) -> Option<DVec2> {
    let (u, v) = (surface.domain_u(), surface.domain_v());
    let mut q = start;
    for _ in 0..12 {
        let e = surface.evaluate(q.x, q.y);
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
        q += step;
        let inside = q.x >= u.0 && q.x <= u.1 && q.y >= v.0 && q.y <= v.1;
        if !inside || (q - start).length() > reach {
            return None;
        }
        if step.length() < 1e-14 * (u.1 - u.0 + v.1 - v.0) {
            return Some(q);
        }
    }
    None
}

impl LoopSide {
    fn new(spec: &FillSide) -> Result<Self, FillError> {
        let (domain, requested) = match &spec.boundary {
            FillBoundary::Curve(c) => (c.domain(), None),
            FillBoundary::SurfaceEdge {
                surface,
                edge,
                range,
            } => (
                match edge {
                    EdgeSide::U0 | EdgeSide::U1 => surface.domain_v(),
                    EdgeSide::V0 | EdgeSide::V1 => surface.domain_u(),
                },
                *range,
            ),
            FillBoundary::CurveOnSurface { curve, range, .. } => (curve.domain(), *range),
        };
        let range = requested.unwrap_or(domain);
        let tol = 1e-9 * (domain.1 - domain.0);
        let inside = range.0 >= domain.0 - tol && range.1 <= domain.1 + tol;
        if !(range.1 > range.0 && inside) {
            return Err(FillError::InvalidInput(
                "side range must be increasing and inside the edge domain",
            ));
        }
        if matches!(spec.boundary, FillBoundary::Curve(_)) && spec.continuity > Continuity::G0 {
            return Err(FillError::InvalidInput(
                "a free curve supports only G0: use a surface edge or a curve on surface",
            ));
        }
        if spec.fullness.is_some_and(|f| !(f.is_finite() && f > 0.0)) {
            return Err(FillError::InvalidInput("fullness must be positive"));
        }
        Ok(Self {
            spec: spec.clone(),
            range: (range.0.max(domain.0), range.1.min(domain.1)),
            reversed: false,
            inward_sign: 1.0,
            trace: match &spec.boundary {
                FillBoundary::CurveOnSurface { surface, curve, .. } => (0..=TRACE)
                    .map(|k| range.0 + (range.1 - range.0) * k as f64 / TRACE as f64)
                    .map(|t| surface.closest_point(curve.evaluate(t).point))
                    .map(|(u, v, _, _)| DVec2::new(u, v))
                    .collect(),
                _ => Vec::new(),
            },
        })
    }

    fn sample(&self, s: f64) -> SideSample {
        let (r0, r1) = self.range;
        let (f, rate) = if self.reversed {
            (1.0 - s, r0 - r1)
        } else {
            (s, r1 - r0)
        };
        let t = r0 + f * (r1 - r0);
        match &self.spec.boundary {
            FillBoundary::Curve(c) => {
                let e = c.evaluate(t);
                SideSample {
                    point: e.point,
                    tangent: e.d1 * rate,
                    target: None,
                    inward: DVec3::ZERO,
                }
            }
            FillBoundary::SurfaceEdge { surface, edge, .. } => {
                let (u, v) = match edge {
                    EdgeSide::U0 => (surface.domain_u().0, t),
                    EdgeSide::U1 => (surface.domain_u().1, t),
                    EdgeSide::V0 => (t, surface.domain_v().0),
                    EdgeSide::V1 => (t, surface.domain_v().1),
                };
                let e = surface.evaluate(u, v);
                let (along, out) = match edge {
                    EdgeSide::U0 => (e.dv, -e.du),
                    EdgeSide::U1 => (e.dv, e.du),
                    EdgeSide::V0 => (e.du, -e.dv),
                    EdgeSide::V1 => (e.du, e.dv),
                };
                SideSample {
                    point: e.point,
                    tangent: along * rate,
                    target: e.normal().map(|n| (e, n)),
                    inward: reject(out, along),
                }
            }
            FillBoundary::CurveOnSurface { surface, curve, .. } => {
                let c = curve.evaluate(t);
                let (u, v) = self.foot_point(surface, c.point, f);
                let e = surface.evaluate(u, v);
                let n = e.normal();
                let raw = c.d1 * rate;
                let tangent = n.map_or(raw, |n| raw - n * raw.dot(n));
                SideSample {
                    point: e.point,
                    tangent,
                    target: n.map(|n| (e, n)),
                    inward: n.map_or(DVec3::ZERO, |n| {
                        reject(n.cross(tangent), tangent) * self.inward_sign
                    }),
                }
            }
        }
    }
}

impl LoopSide {
    /// Foot point for curve fraction `f`, started from the trace. The global search runs only when
    /// that fails, for example where the trace jumps across a seam.
    fn foot_point(&self, surface: &NurbsSurface, p: DVec3, f: f64) -> (f64, f64) {
        let x = f.clamp(0.0, 1.0) * TRACE as f64;
        let k = (x as usize).min(TRACE - 1);
        let (a, b) = (self.trace[k], self.trace[k + 1]);
        let start = a + (b - a) * (x - k as f64);
        match project_from(surface, p, start, 2.0 * (b - a).length() + 1e-9) {
            Some(q) => (q.x, q.y),
            None => {
                let (u, v, _, _) = surface.closest_point(p);
                (u, v)
            }
        }
    }
}

/// Unit component of `v` perpendicular to `axis`, or zero.
fn reject(v: DVec3, axis: DVec3) -> DVec3 {
    let a2 = axis.length_squared();
    let r = if a2 > 0.0 { v - axis * (v.dot(axis) / a2) } else { v };
    if r.length() > 1e-9 * v.length() {
        r.normalize()
    } else {
        DVec3::ZERO
    }
}

fn angle_deg(a: DVec3, b: DVec3) -> f64 {
    a.cross(b).length().atan2(a.dot(b)).to_degrees()
}

/// Angle between two lines, ignoring orientation.
fn line_angle_deg(a: DVec3, b: DVec3) -> f64 {
    a.cross(b).length().atan2(a.dot(b).abs()).to_degrees()
}

#[derive(Debug, Clone)]
enum Layout {
    /// Sides follow the unit square counter-clockwise from `(0, 0)`.
    Square,
    /// Sides are projected onto the loop plane.
    Plane { ex: DVec3, ey: DVec3, shift: DVec2 },
    /// Sides are chords of a circle (for loops whose projection crosses itself).
    Polygon { corners: Vec<DVec2> },
}

/// The closed loop, normalized so that its parameter domain has unit size.
#[derive(Debug, Clone)]
struct Boundary {
    sides: Vec<LoopSide>,
    layout: Layout,
    origin: DVec3,
    scale: f64,
    normal: DVec3,
    extent: DVec2,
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
    fn new(specs: &[FillSide], options: &FillOptions) -> Result<Self, FillError> {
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
        normal = if has_plane { normal.normalize() } else { DVec3::Z };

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

        let ex = reject(if normal.x.abs() < 0.9 { DVec3::X } else { DVec3::Y }, normal);
        let ey = normal.cross(ex);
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
    fn sample(&self, side: usize, s: f64) -> SideSample {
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

    fn project(&self, p: DVec3) -> Option<DVec2> {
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
    fn uv(&self, side: usize, s: f64, sample: &SideSample) -> (DVec2, DVec2) {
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

    fn uv_at(&self, side: usize, s: f64) -> DVec2 {
        self.uv(side, s, &self.sample(side, s)).0
    }

    /// Natural cross-boundary derivative of the fill for parameter direction `w`, and how strongly
    /// to hold the fill to it.
    fn natural_flow(&self, side: usize, s: f64, sample: &SideSample, w: DVec2) -> (DVec3, f64) {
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
                let length = (opposite - sample.point).length();
                (sample.inward * length, FLOW_WEIGHT)
            }
            Layout::Polygon { .. } => (sample.inward, FULLNESS_WEIGHT),
        }
    }

    fn trim_loop(&self) -> Result<TrimLoop2D, FillError> {
        let per = if matches!(self.layout, Layout::Plane { .. }) { 64 } else { 1 };
        let pts = (0..self.sides.len())
            .flat_map(|i| (0..per).map(move |k| (i, k as f64 / per as f64)))
            .map(|(i, s)| self.uv_at(i, s))
            .collect();
        Ok(TrimLoop2D::new(pts, true)?)
    }

    fn corner_mismatch_deg(&self, corner: usize) -> f64 {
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

// ---------------------------------------------------------------------------------------------
// Discretization
// ---------------------------------------------------------------------------------------------

#[derive(Debug, Clone)]
struct Grid {
    deg: usize,
    ku: Vec<f64>,
    kv: Vec<f64>,
}

fn clamped_knots(deg: usize, spans: usize, end: f64) -> Vec<f64> {
    let mut k = vec![0.0; deg + 1];
    k.extend((1..spans).map(|i| end * i as f64 / spans as f64));
    k.extend(std::iter::repeat_n(end, deg + 1));
    k
}

/// Basis values for `D_wᵏ S`, `k = 0..=3`, at one parameter point.
#[derive(Debug, Clone)]
struct Jet {
    nodes: Vec<usize>,
    phi: [Vec<f64>; 4],
}

impl Jet {
    fn eval(&self, k: usize, ctrl: &[DVec3]) -> DVec3 {
        self.nodes
            .iter()
            .zip(&self.phi[k])
            .fold(DVec3::ZERO, |a, (&n, &f)| a + ctrl[n] * f)
    }
}

impl Grid {
    fn nu(&self) -> usize {
        self.ku.len() - self.deg - 1
    }

    fn nv(&self) -> usize {
        self.kv.len() - self.deg - 1
    }

    /// Node numbering runs fastest along the shorter direction to keep the band narrow.
    fn node(&self, i: usize, j: usize) -> usize {
        if self.nv() <= self.nu() {
            i * self.nv() + j
        } else {
            j * self.nu() + i
        }
    }

    fn half_band(&self) -> usize {
        3 * (self.deg * self.nu().min(self.nv()) + self.deg) + 2
    }

    /// Size of the knot cell containing `uv`.
    fn cell(&self, uv: DVec2) -> f64 {
        let su = find_knot_span(self.nu(), self.deg, uv.x, &self.ku);
        let sv = find_knot_span(self.nv(), self.deg, uv.y, &self.kv);
        (self.ku[su + 1] - self.ku[su]).max(self.kv[sv + 1] - self.kv[sv])
    }

    fn min_cell(&self) -> f64 {
        self.ku
            .windows(2)
            .chain(self.kv.windows(2))
            .map(|w| w[1] - w[0])
            .filter(|d| *d > 0.0)
            .fold(f64::INFINITY, f64::min)
    }

    fn jet(&self, uv: DVec2, w: DVec2) -> Jet {
        let p = self.deg;
        let su = find_knot_span(self.nu(), p, uv.x, &self.ku);
        let sv = find_knot_span(self.nv(), p, uv.y, &self.kv);
        let bu = bspline_basis_derivs_stack(su, uv.x, p, &self.ku);
        let bv = bspline_basis_derivs_stack(sv, uv.y, p, &self.kv);
        let mut nodes = Vec::with_capacity((p + 1) * (p + 1));
        let mut phi: [Vec<f64>; 4] = Default::default();
        for (r, s) in (0..=p).flat_map(|r| (0..=p).map(move |s| (r, s))) {
            nodes.push(self.node(su - p + r, sv - p + s));
            let d = |a: usize, b: usize| bu[a][r] * bv[b][s];
            phi[0].push(d(0, 0));
            phi[1].push(w.x * d(1, 0) + w.y * d(0, 1));
            phi[2].push(
                w.x * w.x * d(2, 0) + 2.0 * w.x * w.y * d(1, 1) + w.y * w.y * d(0, 2),
            );
            phi[3].push(
                w.x.powi(3) * d(3, 0)
                    + 3.0 * w.x * w.x * w.y * d(2, 1)
                    + 3.0 * w.x * w.y * w.y * d(1, 2)
                    + w.y.powi(3) * d(0, 3),
            );
        }
        Jet { nodes, phi }
    }

    /// Thin-plate energy with a small third-order term, plus optional membrane tension. Dividing
    /// by the total weight keeps the boundary penalty dominant at any tension.
    ///
    /// Cells count by how much of them lies inside `trim`. The part that is trimmed away would
    /// otherwise pull on the visible part across the boundary; it keeps a small weight so that the
    /// system stays well posed.
    fn energy(&self, tension: f64, trim: &TrimLoop2D) -> BandMatrix {
        const OUTSIDE: f64 = 1e-2;
        const PROBE: usize = 5;
        let (nu, nv, p) = (self.nu(), self.nv(), self.deg);
        let gu = span_grams(p, &self.ku);
        let gv = span_grams(p, &self.kv);
        let m = p + 1;
        let mut a = BandMatrix::zeros(3 * nu * nv, self.half_band());
        for (su, u) in &gu {
            for (sv, v) in &gv {
                let at = |k: &[f64], s: usize, i: usize| {
                    k[s] + (k[s + 1] - k[s]) * (i as f64 + 0.5) / PROBE as f64
                };
                let inside = (0..PROBE * PROBE)
                    .map(|q| DVec2::new(at(&self.ku, *su, q / PROBE), at(&self.kv, *sv, q % PROBE)))
                    .filter(|&uv| trim.contains_point(uv))
                    .count();
                let weight =
                    (inside as f64 / (PROBE * PROBE) as f64).max(OUTSIDE) / (1.0 + tension);
                for x in 0..m * m {
                    let r = self.node(su - p + x / m, sv - p + x % m);
                    for y in 0..m * m {
                        let c = self.node(su - p + y / m, sv - p + y % m);
                        if c > r {
                            continue;
                        }
                        let u: [f64; 4] = std::array::from_fn(|k| u[k][(x / m) * m + y / m]);
                        let v: [f64; 4] = std::array::from_fn(|k| v[k][(x % m) * m + y % m]);
                        let e = tension * (u[1] * v[0] + u[0] * v[1])
                            + u[2] * v[0]
                            + 2.0 * u[1] * v[1]
                            + u[0] * v[2]
                            + 1e-3
                                * (u[3] * v[0]
                                    + 3.0 * (u[2] * v[1] + u[1] * v[2])
                                    + u[0] * v[3]);
                        for comp in 0..3 {
                            a.add(3 * r + comp, 3 * c + comp, e * weight);
                        }
                    }
                }
            }
        }
        a
    }

    fn surface(&self, ctrl: &[DVec3]) -> Result<NurbsSurface, GeomError> {
        let (nu, nv) = (self.nu(), self.nv());
        let pts: Vec<DVec3> = (0..nu)
            .flat_map(|i| (0..nv).map(move |j| (i, j)))
            .map(|(i, j)| ctrl[self.node(i, j)])
            .collect();
        NurbsSurface::new(
            self.deg,
            self.deg,
            self.ku.clone(),
            self.kv.clone(),
            nu,
            nv,
            &pts,
            &vec![1.0; nu * nv],
        )
    }
}

/// For each non-empty span, `∫ Nᵢ⁽ᵏ⁾ Nⱼ⁽ᵏ⁾` over it for its `p + 1` active functions and `k = 0..=3`.
fn span_grams(p: usize, knots: &[f64]) -> Vec<(usize, [Vec<f64>; 4])> {
    let n = knots.len() - p - 1;
    let m = p + 1;
    (p..n)
        .filter(|&span| knots[span + 1] > knots[span])
        .map(|span| {
            let (a, len) = (knots[span], knots[span + 1] - knots[span]);
            let mut g: [Vec<f64>; 4] = std::array::from_fn(|_| vec![0.0; m * m]);
            for (x, w) in GAUSS {
                let d = bspline_basis_derivs_stack(span, a + x * len, p, knots);
                for (gk, dk) in g.iter_mut().zip(&d) {
                    for r in 0..m {
                        for s in 0..m {
                            gk[r * m + s] += w * len * dk[r] * dk[s];
                        }
                    }
                }
            }
            (span, g)
        })
        .collect()
}

// ---------------------------------------------------------------------------------------------
// Constrained solve
// ---------------------------------------------------------------------------------------------

/// A boundary or guide point where the fill is constrained.
#[derive(Debug, Clone)]
struct Station {
    jet: Jet,
    point: DVec3,
    target: Option<(SurfaceEval, DVec3)>,
    /// Derivatives `1..=order` are matched across the boundary.
    order: usize,
    flow: Option<(DVec3, f64)>,
    /// Penalty per derivative order, scaled so that each has units of position.
    weight: [f64; 4],
}

/// Values `n · D_wᵏ T`, `k = 1..=3`, for the path on the target that the fill follows, given the
/// fill's own first and second derivatives.
fn target_normal_derivs(t: &SurfaceEval, n: DVec3, s1: DVec3, s2: DVec3) -> [f64; 3] {
    let (e, f, g) = (t.du.dot(t.du), t.du.dot(t.dv), t.dv.dot(t.dv));
    let det = e * g - f * f;
    let solve = |x: DVec3| -> (f64, f64) {
        let (a, b) = (x.dot(t.du), x.dot(t.dv));
        ((g * a - f * b) / det, (e * b - f * a) / det)
    };
    let second = |a: (f64, f64), b: (f64, f64)| {
        t.duu * (a.0 * b.0) + t.duv * (a.0 * b.1 + a.1 * b.0) + t.dvv * (a.1 * b.1)
    };
    let q1 = solve(s1);
    let t11 = second(q1, q1);
    let q2 = solve(s2 - t11);
    let third = t.duuu * q1.0.powi(3)
        + t.duuv * (3.0 * q1.0 * q1.0 * q1.1)
        + t.duvv * (3.0 * q1.0 * q1.1 * q1.1)
        + t.dvvv * q1.1.powi(3)
        + second(q1, q2) * 3.0;
    [0.0, n.dot(t11), n.dot(third)]
}

struct LevelSolver<'a> {
    stations: &'a [Station],
    factor: BandCholesky,
    dim: usize,
    /// Right-hand side that does not change between iterations.
    fixed: Vec<f64>,
}

impl<'a> LevelSolver<'a> {
    fn new(
        grid: &Grid,
        tension: f64,
        trim: &TrimLoop2D,
        stations: &'a [Station],
    ) -> Result<Self, FillError> {
        let mut a = grid.energy(tension, trim);
        let dim = 3 * grid.nu() * grid.nv();
        let mut fixed = vec![0.0; dim];
        for st in stations {
            let nodes = &st.jet.nodes;
            let mut iso = |k: usize, w: f64| {
                for (&r, fr) in nodes.iter().zip(&st.jet.phi[k]) {
                    for (&c, fc) in nodes.iter().zip(&st.jet.phi[k]) {
                        if c <= r {
                            for comp in 0..3 {
                                a.add(3 * r + comp, 3 * c + comp, w * fr * fc);
                            }
                        }
                    }
                }
            };
            iso(0, st.weight[0]);
            if let Some((flow, w)) = st.flow {
                iso(1, w);
                add_vector(&mut fixed, &st.jet, 1, flow * w);
            }
            let Some((_, n)) = st.target else { continue };
            let n = [n.x, n.y, n.z];
            for k in 1..=st.order {
                for (&r, fr) in nodes.iter().zip(&st.jet.phi[k]) {
                    for (&c, fc) in nodes.iter().zip(&st.jet.phi[k]) {
                        if c > r {
                            continue;
                        }
                        let w = st.weight[k] * fr * fc;
                        for (ci, ni) in n.iter().enumerate() {
                            for (cj, nj) in n.iter().enumerate() {
                                a.add(3 * r + ci, 3 * c + cj, w * ni * nj);
                            }
                        }
                    }
                }
            }
        }
        Ok(Self {
            stations,
            factor: a.factor().map_err(FillError::SolverFailed)?,
            dim,
            fixed,
        })
    }

    fn solve(&self, rhs: &[f64]) -> Vec<DVec3> {
        let x = self.factor.solve(rhs);
        (0..self.dim / 3)
            .map(|i| DVec3::new(x[3 * i], x[3 * i + 1], x[3 * i + 2]))
            .collect()
    }

    /// Method-of-multipliers iteration that also updates the curvature targets. `guess` supplies
    /// the first derivatives for the first curvature targets.
    fn run(&self, load: Option<&[f64]>, guess: impl Fn(usize) -> (DVec3, DVec3)) -> Vec<DVec3> {
        let n = self.stations.len();
        let mut lam_p = vec![DVec3::ZERO; n];
        let mut lam_n = vec![[0.0_f64; 4]; n];
        let mut derivs: Vec<(DVec3, DVec3)> = (0..n).map(&guess).collect();
        let mut ctrl: Vec<DVec3> = vec![DVec3::ZERO; self.dim / 3];
        for _ in 0..MAX_FIXED_POINT_ITERS {
            let mut rhs = self.fixed.clone();
            if let Some(l) = load {
                rhs.iter_mut().zip(l).for_each(|(r, l)| *r += l);
            }
            let mut targets = vec![[0.0; 3]; n];
            for (i, st) in self.stations.iter().enumerate() {
                add_vector(&mut rhs, &st.jet, 0, st.point * st.weight[0] + lam_p[i]);
                if let (Some((t, nrm)), true) = (&st.target, st.order > 0) {
                    targets[i] = target_normal_derivs(t, *nrm, derivs[i].0, derivs[i].1);
                    for k in 1..=st.order {
                        let c = targets[i][k - 1] * st.weight[k] + lam_n[i][k];
                        add_vector(&mut rhs, &st.jet, k, *nrm * c);
                    }
                }
            }
            let next = self.solve(&rhs);
            let change = next
                .iter()
                .zip(&ctrl)
                .map(|(a, b)| (*a - *b).length())
                .fold(0.0_f64, f64::max);
            ctrl = next;
            for (i, st) in self.stations.iter().enumerate() {
                lam_p[i] += (st.point - st.jet.eval(0, &ctrl)) * st.weight[0];
                if let (Some((_, nrm)), true) = (&st.target, st.order > 0) {
                    derivs[i] = (st.jet.eval(1, &ctrl), st.jet.eval(2, &ctrl));
                    for k in 1..=st.order {
                        let r = targets[i][k - 1] - nrm.dot(st.jet.eval(k, &ctrl));
                        lam_n[i][k] += r * st.weight[k];
                    }
                }
            }
            if change < 1e-9 {
                break;
            }
        }
        ctrl
    }
}

fn add_vector(rhs: &mut [f64], jet: &Jet, k: usize, v: DVec3) {
    for (&n, f) in jet.nodes.iter().zip(&jet.phi[k]) {
        rhs[3 * n] += f * v.x;
        rhs[3 * n + 1] += f * v.y;
        rhs[3 * n + 2] += f * v.z;
    }
}

fn boundary_stations(b: &Boundary, grid: &Grid) -> Result<Vec<Station>, FillError> {
    let n = b.sides.len();
    let compatible: Vec<bool> = (0..n).map(|c| b.corner_mismatch_deg(c) < 0.1).collect();
    let mut out = Vec::new();
    for (i, side) in b.sides.iter().enumerate() {
        let coarse: Vec<DVec2> = (0..=32).map(|k| b.uv_at(i, f64::from(k) / 32.0)).collect();
        let len: f64 = coarse.windows(2).map(|w| (w[1] - w[0]).length()).sum();
        let count = ((len / grid.min_cell()).ceil() as usize * (grid.deg + 1)).clamp(16, 400);
        for k in 0..=count {
            let s = k as f64 / count as f64;
            let e = b.sample(i, s);
            let (uv, d) = b.uv(i, s, &e);
            let speed = d.length();
            // Within one cell of a corner whose sides disagree, hold only the position. Otherwise
            // the least-squares compromise between the two tangent planes opens a gap.
            let h = grid.cell(uv);
            let near = |corner: DVec2| (uv - corner).length() <= h;
            let at_bad_corner = (!compatible[(i + n - 1) % n] && near(coarse[0]))
                || (!compatible[i] && near(coarse[32]));
            let wants = side.spec.continuity as usize;
            if wants > 0 && e.target.is_none() {
                return Err(FillError::DegenerateSide(i));
            }
            // Where the side runs straight up from the loop plane there is no crossing direction.
            let has_cross = speed > 1e-6 * e.tangent.length() && speed > 0.0;
            let order = if at_bad_corner || !has_cross { 0 } else { wants };
            let w = if has_cross {
                DVec2::new(-d.y, d.x) / speed
            } else {
                DVec2::ZERO
            };
            let ds = speed.max(1e-3 * len) / count as f64 * if k == 0 || k == count { 0.5 } else { 1.0 };
            let base = PENALTY * ds / h;
            let flow = (order > 0).then(|| {
                let (f, weight) = b.natural_flow(i, s, &e, w);
                match side.spec.fullness {
                    Some(x) => (f * x, FULLNESS_WEIGHT * ds),
                    None => (f, weight * ds),
                }
            });
            out.push(Station {
                jet: grid.jet(uv, w),
                point: e.point,
                target: e.target,
                order,
                flow,
                weight: [base, base * h * h, base * h.powi(4), base * h.powi(6)],
            });
        }
    }
    Ok(out)
}

fn guide_station(grid: &Grid, uv: DVec2, point: DVec3) -> Station {
    Station {
        jet: grid.jet(uv, DVec2::ZERO),
        point,
        target: None,
        order: 0,
        flow: None,
        weight: [PENALTY, 0.0, 0.0, 0.0],
    }
}

// ---------------------------------------------------------------------------------------------
// Certification
// ---------------------------------------------------------------------------------------------

/// Error at one check point relative to the tolerances, used to choose where to refine.
struct Indicator {
    uv: DVec2,
    dir: DVec2,
    score: f64,
}

fn certify(
    b: &Boundary,
    surface: &NurbsSurface,
    grid: &Grid,
    options: &FillOptions,
) -> (Vec<FillSideReport>, Vec<Indicator>) {
    let mut reports = Vec::new();
    let mut marks = Vec::new();
    let samples = (6 * grid.nu().max(grid.nv()) + 1).max(65);
    for (i, side) in b.sides.iter().enumerate() {
        let mut r = SurfaceSeamReport {
            samples,
            max_position_gap: 0.0,
            max_normal_angle_deg: 0.0,
            max_cross_tangent_angle_deg: 0.0,
            max_cross_curvature_diff: 0.0,
            max_normal_curvature_diff: 0.0,
            max_cross_curvature_rate_diff: 0.0,
        };
        let level = side.spec.continuity;
        for k in 0..samples {
            let s = k as f64 / (samples - 1) as f64;
            let e = b.sample(i, s);
            let (uv, d) = b.uv(i, s, &e);
            let f = surface.evaluate(uv.x, uv.y);
            let gap = (f.point - e.point).length() * b.scale;
            r.max_position_gap = r.max_position_gap.max(gap);
            let mut score = gap / options.tol_position;
            if let Some((t, n)) = &e.target {
                // A fill without a normal is as far from tangent as it can be.
                let angle = f.normal().map_or(90.0, |m| line_angle_deg(m, *n));
                r.max_normal_angle_deg = r.max_normal_angle_deg.max(angle);
                let w = DVec2::new(-d.y, d.x).normalize();
                let s1 = f.du * w.x + f.dv * w.y;
                let speed = s1.length();
                if speed > 1e-9 && w.length() > 0.5 {
                    let s2 = f.duu * (w.x * w.x) + f.duv * (2.0 * w.x * w.y) + f.dvv * (w.y * w.y);
                    let s3 = f.duuu * w.x.powi(3)
                        + f.duuv * (3.0 * w.x * w.x * w.y)
                        + f.duvv * (3.0 * w.x * w.y * w.y)
                        + f.dvvv * w.y.powi(3);
                    let want = target_normal_derivs(t, *n, s1, s2);
                    let tilt = 90.0 - line_angle_deg(*n, s1);
                    let cross = (n.dot(s2) - want[1]).abs() / speed.powi(2) / b.scale;
                    let rate = (n.dot(s3) - want[2]).abs() / speed.powi(3) / b.scale.powi(2);
                    let mut dupin = cross;
                    let t0 = t.du.normalize();
                    let t1 = n.cross(t0);
                    for a in 0..4 {
                        let a = f64::from(a) * std::f64::consts::FRAC_PI_4;
                        let dir = t0 * a.cos() + t1 * a.sin();
                        if let (Some(x), Some(y)) = (
                            directional_normal_curvature(&f, *n, dir),
                            directional_normal_curvature(t, *n, dir),
                        ) {
                            dupin = dupin.max((x - y).abs() / b.scale);
                        }
                    }
                    r.max_cross_tangent_angle_deg = r.max_cross_tangent_angle_deg.max(tilt);
                    r.max_cross_curvature_diff = r.max_cross_curvature_diff.max(cross);
                    r.max_normal_curvature_diff = r.max_normal_curvature_diff.max(dupin);
                    r.max_cross_curvature_rate_diff = r.max_cross_curvature_rate_diff.max(rate);
                    if level >= Continuity::G2 {
                        score = score.max(dupin / options.tol_curvature);
                    }
                    if level >= Continuity::G3 {
                        score = score.max(rate / options.tol_curvature_rate);
                    }
                }
                if level >= Continuity::G1 {
                    score = score.max(angle / options.tol_angle_deg);
                }
            }
            marks.push(Indicator {
                uv,
                dir: d.normalize(),
                score,
            });
        }
        let ok = r.max_position_gap <= options.tol_position
            && (level < Continuity::G1 || r.max_normal_angle_deg <= options.tol_angle_deg)
            && (level < Continuity::G2 || r.max_normal_curvature_diff <= options.tol_curvature)
            && (level < Continuity::G3
                || r.max_cross_curvature_rate_diff <= options.tol_curvature_rate);
        reports.push(FillSideReport {
            requested: level,
            seam: r,
            within_tolerance: ok,
        });
    }
    (reports, marks)
}

/// Dörfler marking: bisects the fewest spans per direction that carry most of the error.
fn refine(grid: &mut Grid, marks: &[Indicator], max_spans: usize) -> bool {
    const THETA: f64 = 0.8;
    let p = grid.deg;
    let mut changed = false;
    for axis in 0..2 {
        let knots = if axis == 0 { &mut grid.ku } else { &mut grid.kv };
        let n = knots.len() - p - 1;
        let mut eta = vec![0.0_f64; n];
        for m in marks.iter().filter(|m| m.score > 0.5) {
            let span = find_knot_span(n, p, m.uv[axis], knots);
            // Error along an edge is resolved mainly by knots crossing that edge.
            eta[span] += m.score.min(1e3).powi(2) * (0.05 + m.dir[axis].powi(2));
        }
        let total: f64 = eta.iter().sum();
        let mut order: Vec<usize> = (p..n).filter(|&s| eta[s] > 0.0).collect();
        order.sort_by(|a, b| eta[*b].total_cmp(&eta[*a]));
        let room = max_spans.saturating_sub(n - p);
        let mut covered = 0.0;
        let mut mids = Vec::new();
        for s in order.into_iter().take(room) {
            if covered >= THETA * total {
                break;
            }
            covered += eta[s];
            mids.push(0.5 * (knots[s] + knots[s + 1]));
        }
        changed |= !mids.is_empty();
        knots.extend(mids);
        knots.sort_by(f64::total_cmp);
    }
    changed
}

// ---------------------------------------------------------------------------------------------
// Public entry points
// ---------------------------------------------------------------------------------------------

fn validate(options: &FillOptions, sides: &[FillSide]) -> Result<(), FillError> {
    if !(3..=5).contains(&options.degree) {
        return Err(FillError::InvalidInput("fill degree must be 3, 4 or 5"));
    }
    if options.degree < 4 && sides.iter().any(|s| s.continuity == Continuity::G3) {
        return Err(FillError::InvalidInput("G3 needs degree 4 or 5"));
    }
    if options.initial_spans == 0 || options.max_spans < options.initial_spans {
        return Err(FillError::InvalidInput(
            "span counts must satisfy 1 <= initial_spans <= max_spans",
        ));
    }
    if options.max_spans > 64 {
        return Err(FillError::InvalidInput("max_spans must not exceed 64"));
    }
    let positive = [
        options.tol_position,
        options.tol_angle_deg,
        options.tol_curvature,
        options.tol_curvature_rate,
        options.loop_tol,
    ];
    if positive.iter().any(|t| !(t.is_finite() && *t > 0.0)) {
        return Err(FillError::InvalidInput("tolerances must be positive"));
    }
    if !(options.tension.is_finite() && options.tension >= 0.0 && options.bubble.is_finite()) {
        return Err(FillError::InvalidInput(
            "tension must be non-negative and bubble finite",
        ));
    }
    Ok(())
}

/// Fills the closed loop formed by `sides`, in order, with one surface.
///
/// Side directions are detected automatically. The surface is refined where its boundary error is
/// largest until every side meets the tolerances in `options` or the span limit is reached;
/// [`FillResult::converged`] says which, and [`FillResult::sides`] holds the measured values.
pub fn fill_surface(sides: &[FillSide], options: &FillOptions) -> Result<FillResult, FillError> {
    validate(options, sides)?;
    let b = Boundary::new(sides, options)?;
    let trim = b.trim_loop()?;
    let corner_mismatch = (0..b.sides.len())
        .map(|c| b.corner_mismatch_deg(c))
        .fold(0.0_f64, f64::max);

    let mut guides = options.guide_points.clone();
    for c in &options.guide_curves {
        let (t0, t1) = c.domain();
        guides.extend((0..=24).map(|k| c.evaluate(t0 + (t1 - t0) * f64::from(k) / 24.0).point));
    }
    let guides: Vec<DVec3> = guides
        .iter()
        .map(|&p| (p - b.origin) / b.scale)
        .collect();
    if guides.iter().any(|p| !p.length().is_finite()) {
        return Err(FillError::InvalidInput("guides must be finite"));
    }
    if guides
        .iter()
        .filter_map(|&p| b.project(p))
        .any(|uv| !trim.contains_point(uv))
    {
        return Err(FillError::InvalidInput("guides must lie inside the loop"));
    }

    let spans = |extent: f64| ((options.initial_spans as f64 * extent).ceil() as usize).max(1);
    let mut grid = Grid {
        deg: options.degree,
        ku: clamped_knots(options.degree, spans(b.extent.x), b.extent.x),
        kv: clamped_knots(options.degree, spans(b.extent.y), b.extent.y),
    };

    let mut previous: Option<NurbsSurface> = None;
    let mut level = 0;
    loop {
        level += 1;
        let mut stations = boundary_stations(&b, &grid)?;
        if !guides.is_empty() {
            // Without a plane to project on, guides attach where they are closest to the surface.
            if previous.is_none() && !matches!(b.layout, Layout::Plane { .. }) {
                previous = Some(solve_level(&b, &grid, options, &stations, &trim)?);
            }
            for &p in &guides {
                let uv = b.project(p).unwrap_or_else(|| {
                    previous.as_ref().map_or(b.extent * 0.5, |s| {
                        let (u, v, _, _) = s.closest_point(p);
                        DVec2::new(u, v)
                    })
                });
                stations.push(guide_station(&grid, uv, p));
            }
        }
        let surface = solve_level(&b, &grid, options, &stations, &trim)?;
        let (reports, marks) = certify(&b, &surface, &grid, options);
        let guide_gap = guides
            .iter()
            .map(|&p| surface.closest_point(p).3 * b.scale)
            .fold(0.0_f64, f64::max);
        let converged = guide_gap <= options.tol_position
            && reports.iter().all(|r| r.within_tolerance);
        if converged
            || level > options.max_refinements
            || !refine(&mut grid, &marks, options.max_spans)
        {
            let mut world = surface;
            for h in world.control_points_hom_mut() {
                let p = b.origin + h.truncate() * b.scale;
                *h = kernel_math::DVec4::new(p.x, p.y, p.z, 1.0);
            }
            return Ok(FillResult {
                surface: TrimmedNurbsSurface::with_trim_loops(world, trim, Vec::new())?,
                is_four_sided: matches!(b.layout, Layout::Square),
                levels: level,
                converged,
                sides: reports,
                max_guide_gap: guide_gap,
                max_corner_mismatch_deg: corner_mismatch,
                boundary: b,
            });
        }
        previous = Some(surface);
    }
}

fn solve_level(
    b: &Boundary,
    grid: &Grid,
    options: &FillOptions,
    stations: &[Station],
    trim: &TrimLoop2D,
) -> Result<NurbsSurface, FillError> {
    let solver = LevelSolver::new(grid, options.tension, trim, stations)?;
    let guess = |i: usize| (stations[i].flow.map_or(DVec3::ZERO, |f| f.0), DVec3::ZERO);
    let mut load = None;
    if options.bubble != 0.0 {
        let p = grid.deg;
        let integral = |k: &[f64], i: usize| (k[i + p + 1] - k[i]) / (p + 1) as f64;
        let mut f = vec![0.0; solver.dim];
        for i in 0..grid.nu() {
            for j in 0..grid.nv() {
                let w = integral(&grid.ku, i) * integral(&grid.kv, j);
                let r = 3 * grid.node(i, j);
                f[r] = w * b.normal.x;
                f[r + 1] = w * b.normal.y;
                f[r + 2] = w * b.normal.z;
            }
        }
        let inside: Vec<DVec2> = (1..20)
            .flat_map(|i| (1..20).map(move |j| (i, j)))
            .map(|(i, j)| {
                DVec2::new(
                    b.extent.x * f64::from(i) / 20.0,
                    b.extent.y * f64::from(j) / 20.0,
                )
            })
            .filter(|&uv| trim.contains_point(uv))
            .collect();
        let flat = grid.surface(&solver.run(None, guess))?;
        let want = options.bubble.abs() / b.scale;
        let rise = |f: &[f64]| -> Result<f64, FillError> {
            let pushed = grid.surface(&solver.run(Some(f), guess))?;
            Ok(inside
                .iter()
                .map(|q| pushed.evaluate(q.x, q.y).point - flat.evaluate(q.x, q.y).point)
                .map(|d| d.dot(b.normal).abs())
                .fold(0.0, f64::max))
        };
        // The height is proportional to the load up to the change in the curvature targets, so a
        // second pass corrects what the first leaves.
        f.iter_mut().for_each(|x| *x *= options.bubble.signum());
        for _ in 0..2 {
            let got = rise(&f)?;
            if !(got.is_finite() && got > 0.0) {
                return Err(FillError::SolverFailed("the loop leaves no room for a bubble"));
            }
            f.iter_mut().for_each(|x| *x *= want / got);
        }
        load = Some(f);
    }
    let ctrl = solver.run(load.as_deref(), guess);
    Ok(grid.surface(&ctrl)?)
}

impl FillResult {
    /// Converts the fill to one untrimmed four-sided patch per side, meeting at the middle of the
    /// loop. Neighbouring patches share their common edge exactly and are refined until they are
    /// within `tol` of the fill.
    pub fn to_patches(&self, tol: f64) -> Result<FillPatchNetwork, FillError> {
        if !(tol.is_finite() && tol > 0.0) {
            return Err(FillError::InvalidInput("tolerance must be positive"));
        }
        let b = &self.boundary;
        let n = b.sides.len();
        let p = self.surface.surface.deg_u();
        let corners: Vec<DVec2> = (0..n).map(|i| b.uv_at(i, 0.0)).collect();
        let mids: Vec<DVec2> = (0..n).map(|i| b.uv_at(i, 0.5)).collect();
        let center = corners
            .iter()
            .chain(&mids)
            .fold(DVec2::ZERO, |a, &q| a + q)
            / (2 * n) as f64;

        // Coons map of the quad at corner `i`: `a` runs along side `i`, `c` back along side `i - 1`.
        let quad = |i: usize, a: f64, c: f64| -> DVec2 {
            let prev = (i + n - 1) % n;
            let (v, m, l) = (corners[i], mids[i], mids[prev]);
            let bottom = b.uv_at(i, 0.5 * a);
            let left = b.uv_at(prev, 1.0 - 0.5 * c);
            let top = l + (center - l) * a;
            let right = m + (center - m) * c;
            bottom * (1.0 - c) + top * c + left * (1.0 - a) + right * a
                - (v * ((1.0 - a) * (1.0 - c)) + m * (a * (1.0 - c)) + l * ((1.0 - a) * c)
                    + center * (a * c))
        };
        const CHECK: usize = 12;
        let h = 1.0 / CHECK as f64;
        for i in 0..n {
            for a in 0..CHECK {
                for c in 0..CHECK {
                    let (x, y) = (a as f64 * h, c as f64 * h);
                    let o = quad(i, x, y);
                    let (du, dv) = (quad(i, x + h, y) - o, quad(i, x, y + h) - o);
                    if du.x * dv.y - du.y * dv.x <= 0.0 {
                        return Err(FillError::InvalidInput(
                            "the loop is too concave to split from its middle: keep the trimmed fill",
                        ));
                    }
                }
            }
        }

        let fill = &self.surface.surface;
        let at = |q: DVec2| fill.evaluate(q.x, q.y).point;
        let mut count = p + 5;
        loop {
            let params: Vec<f64> = (0..count).map(|k| k as f64 / (count - 1) as f64).collect();
            let mut patches = Vec::with_capacity(n);
            let mut dev = 0.0_f64;
            for i in 0..n {
                let mut pts = Vec::with_capacity(count * count);
                for &a in &params {
                    pts.extend(params.iter().map(|&c| at(quad(i, a, c))));
                }
                let s = interpolate_surface_grid(count, count, p, p, &params, &params, &pts)?;
                for x in params.windows(2).map(|w| 0.5 * (w[0] + w[1])) {
                    for y in params.windows(2).map(|w| 0.5 * (w[0] + w[1])) {
                        for (x, y) in [(x, y), (x, 0.0), (0.0, y), (x, 1.0), (1.0, y)] {
                            let d = (s.evaluate(x, y).point - at(quad(i, x, y))).length();
                            dev = dev.max(d);
                        }
                    }
                }
                patches.push(s);
            }
            if dev <= tol || count >= 48 {
                return Ok(FillPatchNetwork {
                    patches,
                    max_deviation: dev,
                });
            }
            count = (count * 3 / 2).min(48);
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use kernel_geom::Axis3;

    /// A curve drawn on the target must satisfy the boundary conditions exactly, whatever its
    /// speed. Its derivatives are taken by finite differences, independently of the formula.
    #[test]
    fn target_normal_derivs_match_a_curve_on_the_target() {
        let t = NurbsSurface::torus(Axis3::world(DVec3::ZERO), 3.0, 1.0).unwrap();
        let path = |s: f64| t.evaluate(0.13 + 0.3 * s - 0.2 * s * s, 0.08 + 0.2 * s + 0.4 * s * s);
        let e = path(0.0);
        let n = e.normal().unwrap();
        let h = 2e-3;
        let p: Vec<DVec3> = (-3..=3).map(|k| path(f64::from(k) * h).point).collect();
        let s1 = ((p[4] - p[2]) * 45.0 - (p[5] - p[1]) * 9.0 + (p[6] - p[0])) / (60.0 * h);
        let s2 = ((p[4] + p[2]) * 270.0 - (p[5] + p[1]) * 27.0 + (p[6] + p[0]) * 2.0
            - p[3] * 490.0)
            / (180.0 * h * h);
        let s3 = ((p[2] - p[4]) * 13.0 + (p[5] - p[1]) * 8.0 - (p[6] - p[0])) / (8.0 * h.powi(3));
        let got = target_normal_derivs(&e, n, s1, s2);
        assert!(n.dot(s1).abs() < 1e-8);
        assert!((got[1] - n.dot(s2)).abs() < 1e-6 * n.dot(s2).abs().max(1.0));
        assert!(n.dot(s3).abs() > 1.0, "the check needs a third derivative to compare");
        assert!((got[2] - n.dot(s3)).abs() < 1e-3 * n.dot(s3).abs());
    }
}
