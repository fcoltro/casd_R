//! The sides of a fill: curves, edges of surfaces and curves on them.

use kernel_class_a::Continuity;
use kernel_geom::{
    EdgeSide, NurbsCurve, NurbsSurface, ParametricCurve, ParametricSurface, SurfaceEval,
};
use kernel_math::{DVec2, DVec3};

use crate::fill::error::FillError;
use crate::fill::surface::reject;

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

#[derive(Debug, Clone, Copy)]
pub(super) struct SideSample {
    pub(super) point: DVec3,
    /// `dP/ds` for `s` running along the loop.
    pub(super) tangent: DVec3,
    /// Adjacent surface and its unit normal.
    pub(super) target: Option<(SurfaceEval, DVec3)>,
    /// Unit tangent of the adjacent surface pointing into the hole, perpendicular to the edge.
    pub(super) inward: DVec3,
}

#[derive(Debug, Clone)]
pub(super) struct LoopSide {
    pub(super) spec: FillSide,
    range: (f64, f64),
    pub(super) reversed: bool,
    /// Sign that turns `n × t` into the hole direction (curves on surface only).
    pub(super) inward_sign: f64,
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
    pub(super) fn new(spec: &FillSide) -> Result<Self, FillError> {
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

    pub(super) fn sample(&self, s: f64) -> SideSample {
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

/// Angle between two lines, ignoring orientation.
pub(super) fn line_angle_deg(a: DVec3, b: DVec3) -> f64 {
    a.cross(b).length().atan2(a.dot(b).abs()).to_degrees()
}
