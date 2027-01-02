//! Alias **Freeform Blend**: a bridge between two boundaries (surface edges, curves on surfaces or
//! free curves) with independent continuity, tangent scale and crown on each side.

use kernel_class_a::{Continuity, SurfaceSeamReport};
use kernel_geom::{EdgeSide, NurbsSurface, ParametricCurve, ParametricSurface, SurfaceEval};
use kernel_math::{DVec2, DVec3};
use kernel_variational::FillBoundary;

use crate::error::FilletError;
use crate::rail::arc_length::ArcLength;
use crate::rail::fit::{Section, fit_blend, reject};
use crate::rail::host::Host;
use crate::rail::takeoff::{Takeoff, polynomial_section};
use crate::rail::tolerances::BlendTolerances;
use crate::rail::trim::{BlendRail, Joint};

/// One side of a freeform blend.
#[derive(Debug, Clone)]
pub struct BlendSide {
    pub boundary: FillBoundary,
    pub continuity: Continuity,
    /// Length of the tangent leaving this side relative to the distance between the sides.
    pub tangent_scale: f64,
    /// Moves the innermost control points of this side further in (positive) or back (negative), in
    /// units of the control point spacing, keeping the continuity.
    pub crown: f64,
    /// For a curve on a surface: leave to the other side of it than the one facing the opposite
    /// boundary.
    pub flip_side: bool,
}

impl BlendSide {
    pub fn new(boundary: FillBoundary, continuity: Continuity) -> Self {
        Self {
            boundary,
            continuity,
            tangent_scale: 1.0,
            crown: 0.0,
            flip_side: false,
        }
    }

    /// Full edge of a surface.
    pub fn edge(surface: NurbsSurface, edge: EdgeSide, continuity: Continuity) -> Self {
        let boundary = FillBoundary::SurfaceEdge {
            surface,
            edge,
            range: None,
        };
        Self::new(boundary, continuity)
    }
}

#[derive(Debug, Clone, Default)]
pub struct FreeformBlendOptions {
    /// Run the second side backwards relative to the automatic choice.
    pub flip_direction: bool,
    pub tolerances: BlendTolerances,
}

#[derive(Debug, Clone)]
pub struct FreeformBlendResult {
    /// `u` runs from the first side to the second in a single span, `v` along the sides.
    pub surface: NurbsSurface,
    /// Contact curve on each joined surface (`None` for a free curve).
    pub rails: [Option<BlendRail>; 2],
    /// Measured continuity to each joined surface.
    pub seams: [SurfaceSeamReport; 2],
    pub is_closed: bool,
    /// Largest distance from the exact sections, which also covers the distance to free curves.
    pub max_section_deviation: f64,
    /// Every tolerance is met. Check this: the best surface is returned even if not.
    pub converged: bool,
}

/// A boundary that can be evaluated at any fraction of its length.
struct Rail<'a> {
    spec: &'a BlendSide,
    host: Option<Host<'a>>,
    range: (f64, f64),
    closed: bool,
    /// Curve fraction of the blend's start, and direction.
    start: f64,
    reversed: bool,
    /// Turns `n × t` into the direction of the blend (curves on surfaces only).
    sign: f64,
    trace: Vec<DVec2>,
    /// Set to walk the boundary by length instead of by its own parameter.
    by_length: Option<ArcLength<'a>>,
}

struct RailPoint {
    point: DVec3,
    tangent: DVec3,
    surface: Option<(SurfaceEval, DVec3)>,
    uv: DVec2,
    /// Unit direction into the blend, zero for a free curve.
    into: DVec3,
}

const TRACE: usize = 64;

impl<'a> Rail<'a> {
    fn new(spec: &'a BlendSide) -> Result<Self, FilletError> {
        let (host, domain, range) = match &spec.boundary {
            FillBoundary::Curve(c) => (None, c.domain(), None),
            FillBoundary::SurfaceEdge {
                surface,
                edge,
                range,
            } => {
                let domain = match edge {
                    EdgeSide::U0 | EdgeSide::U1 => surface.domain_v(),
                    EdgeSide::V0 | EdgeSide::V1 => surface.domain_u(),
                };
                (Some(Host::new(surface)), domain, *range)
            }
            FillBoundary::CurveOnSurface {
                surface,
                curve,
                range,
            } => (Some(Host::new(surface)), curve.domain(), *range),
        };
        let range = range.unwrap_or(domain);
        if !(range.0 < range.1 && range.0 >= domain.0 && range.1 <= domain.1) {
            return Err(FilletError::InvalidParameter(
                "side range must be increasing and inside the edge domain",
            ));
        }
        if host.is_none() && spec.continuity > Continuity::G0 {
            return Err(FilletError::InvalidParameter(
                "a free curve supports only G0",
            ));
        }
        let scale_ok = spec.tangent_scale.is_finite() && spec.tangent_scale > 0.0;
        if !(scale_ok && spec.crown.is_finite()) {
            return Err(FilletError::InvalidParameter(
                "tangent scale must be positive and crown finite",
            ));
        }
        let mut rail = Self {
            spec,
            host,
            range,
            closed: false,
            start: 0.0,
            reversed: false,
            sign: 1.0,
            trace: Vec::new(),
            by_length: None,
        };
        if let (FillBoundary::CurveOnSurface { curve, surface, .. }, Some(host)) =
            (&spec.boundary, &rail.host)
        {
            let mut last: Option<DVec2> = None;
            for k in 0..=TRACE {
                let t = range.0 + (range.1 - range.0) * k as f64 / TRACE as f64;
                let p = curve.evaluate(t).point;
                let q = match last {
                    Some(q) => host.nearest_copy(q, host.foot_or_search(p, q)),
                    None => {
                        let (u, v, _, _) = surface.closest_point(p);
                        DVec2::new(u, v)
                    }
                };
                last = Some(q);
                rail.trace.push(q);
            }
        }
        let (a, b) = (rail.at_fraction(0.0)?, rail.at_fraction(1.0)?);
        let middle = rail.at_fraction(0.5)?.point;
        rail.closed = (a.point - b.point).length() < 1e-9 * (middle - a.point).length()
            && a.tangent.normalize().dot(b.tangent.normalize()) > 1.0 - 1e-9;
        Ok(rail)
    }

    fn arc_length(&self) -> (ArcLength<'a>, &'a [f64]) {
        let (speed, knots): (Box<dyn Fn(f64) -> f64 + 'a>, _) = match &self.spec.boundary {
            FillBoundary::Curve(curve) | FillBoundary::CurveOnSurface { curve, .. } => (
                Box::new(move |t| curve.evaluate(t).d1.length()),
                curve.knots(),
            ),
            FillBoundary::SurfaceEdge { surface, edge, .. } => {
                let (u, v) = (surface.domain_u(), surface.domain_v());
                match edge {
                    EdgeSide::U0 | EdgeSide::U1 => {
                        let u = if *edge == EdgeSide::U0 { u.0 } else { u.1 };
                        (
                            Box::new(move |t| surface.evaluate(u, t).dv.length()),
                            surface.knots_v(),
                        )
                    }
                    EdgeSide::V0 | EdgeSide::V1 => {
                        let v = if *edge == EdgeSide::V0 { v.0 } else { v.1 };
                        (
                            Box::new(move |t| surface.evaluate(t, v).du.length()),
                            surface.knots_u(),
                        )
                    }
                }
            }
        };
        (ArcLength::new(speed, knots, self.range), knots)
    }

    /// The boundary at blend parameter `v`.
    fn at(&self, v: f64) -> Result<RailPoint, FilletError> {
        let f = if self.reversed {
            self.start - v
        } else {
            self.start + v
        };
        let f = if self.closed && !(0.0..=1.0).contains(&f) {
            f.rem_euclid(1.0)
        } else {
            f
        };
        self.at_fraction(f)
    }

    fn at_fraction(&self, f: f64) -> Result<RailPoint, FilletError> {
        let width = self.range.1 - self.range.0;
        let linear = (self.range.0 + f * width).clamp(self.range.0, self.range.1);
        let t = self.by_length.as_ref().map_or(linear, |m| m.param(f));
        let on_surface = |host: &Host, q: DVec2| {
            let e = host.evaluate(q.x, q.y);
            e.normal()
                .map(|n| (e, n))
                .ok_or(FilletError::InvalidParameter(
                    "a side has no surface normal",
                ))
        };
        match (&self.spec.boundary, &self.host) {
            (FillBoundary::SurfaceEdge { surface, edge, .. }, Some(host)) => {
                let (u, v) = (surface.domain_u(), surface.domain_v());
                let uv = match edge {
                    EdgeSide::U0 => DVec2::new(u.0, t),
                    EdgeSide::U1 => DVec2::new(u.1, t),
                    EdgeSide::V0 => DVec2::new(t, v.0),
                    EdgeSide::V1 => DVec2::new(t, v.1),
                };
                let (e, n) = on_surface(host, uv)?;
                let (along, out) = match edge {
                    EdgeSide::U0 => (e.dv, -e.du),
                    EdgeSide::U1 => (e.dv, e.du),
                    EdgeSide::V0 => (e.du, -e.dv),
                    EdgeSide::V1 => (e.du, e.dv),
                };
                Ok(RailPoint {
                    point: e.point,
                    tangent: along * width,
                    surface: Some((e, n)),
                    uv,
                    into: reject(out, along),
                })
            }
            (FillBoundary::CurveOnSurface { curve, .. }, Some(host)) => {
                let c = curve.evaluate(t);
                let x = (t - self.range.0) / width * TRACE as f64;
                let k = (x as usize).min(TRACE - 1);
                let (a, b) = (self.trace[k], self.trace[k + 1]);
                let uv = host.foot_or_search(c.point, a + (b - a) * (x - k as f64));
                let (e, n) = on_surface(host, uv)?;
                let tangent = (c.d1 - n * c.d1.dot(n)) * width;
                Ok(RailPoint {
                    point: e.point,
                    tangent,
                    surface: Some((e, n)),
                    uv,
                    into: reject(n.cross(tangent), tangent) * self.sign,
                })
            }
            (FillBoundary::Curve(curve), _)
            | (FillBoundary::CurveOnSurface { curve, .. }, None) => {
                let c = curve.evaluate(t);
                Ok(RailPoint {
                    point: c.point,
                    tangent: c.d1 * width,
                    surface: None,
                    uv: DVec2::ZERO,
                    into: DVec3::ZERO,
                })
            }
            (FillBoundary::SurfaceEdge { .. }, None) => Err(FilletError::InvalidParameter(
                "surface edge without surface",
            )),
        }
    }

    /// Chooses the side of a curve on a surface that faces `other`.
    fn face(&mut self, other: &Self) -> Result<(), FilletError> {
        if !self.trace.is_empty() {
            let p = self.at(0.5)?;
            if p.into.dot(other.at(0.5)?.point - p.point) < 0.0 {
                self.sign = -self.sign;
            }
            if self.spec.flip_side {
                self.sign = -self.sign;
            }
        }
        Ok(())
    }
}

/// Lines up `b` with `a`: direction first and, for closed boundaries, the starting point.
fn align(a: &Rail, b: &mut Rail, flip: bool) -> Result<(), FilletError> {
    let start = a.at(0.0)?;
    if b.closed {
        let origin = start.point;
        let away = |f: f64| -> Result<f64, FilletError> {
            Ok((b.at_fraction(f.rem_euclid(1.0))?.point - origin).length())
        };
        let mut best = (0.0, away(0.0)?);
        for k in 1..TRACE {
            let f = k as f64 / TRACE as f64;
            let d = away(f)?;
            if d < best.1 - 1e-9 * d {
                best = (f, d);
            }
        }
        // Golden-section search around the best sample.
        let g = 0.5 * (5.0_f64.sqrt() - 1.0);
        let (mut lo, mut hi) = (best.0 - 1.0 / TRACE as f64, best.0 + 1.0 / TRACE as f64);
        for _ in 0..40 {
            let (x, y) = (hi - g * (hi - lo), lo + g * (hi - lo));
            if away(x)? < away(y)? {
                hi = y;
            } else {
                lo = x;
            }
        }
        let f = 0.5 * (lo + hi);
        // Keep an exact seam where the two are already aligned.
        b.start = if away(f)? < best.1 * (1.0 - 1e-9) {
            f.rem_euclid(1.0)
        } else {
            best.0
        };
        b.reversed = b.at_fraction(b.start)?.tangent.dot(start.tangent) < 0.0;
    } else {
        let end = a.at(1.0)?;
        let (p, q) = (b.at_fraction(0.0)?.point, b.at_fraction(1.0)?.point);
        let straight = (p - start.point).length() + (q - end.point).length();
        let crossed = (q - start.point).length() + (p - end.point).length();
        b.reversed = crossed < straight;
    }
    b.reversed ^= flip;
    if !b.closed {
        b.start = if b.reversed { 1.0 } else { 0.0 };
    }
    Ok(())
}

/// Builds a blend between two boundaries. It connects points at the same fraction of both parameter
/// ranges or, if one of the boundaries changes speed abruptly, of both lengths.
pub fn freeform_blend(
    side_a: &BlendSide,
    side_b: &BlendSide,
    options: &FreeformBlendOptions,
) -> Result<FreeformBlendResult, FilletError> {
    options.tolerances.validate()?;
    let (mut a, mut b) = (Rail::new(side_a)?, Rail::new(side_b)?);
    if a.closed != b.closed {
        return Err(FilletError::InvalidParameter(
            "a closed side can only be blended with another closed side",
        ));
    }
    let (length_a, length_b) = (a.arc_length(), b.arc_length());
    if length_a.0.has_kinks(length_a.1, a.closed) || length_b.0.has_kinks(length_b.1, b.closed) {
        a.by_length = Some(length_a.0);
        b.by_length = Some(length_b.0);
    }
    align(&a, &mut b, options.flip_direction)?;
    a.face(&b)?;
    b.face(&a)?;
    let section = |v: f64| {
        let (pa, pb) = (a.at(v)?, b.at(v)?);
        let chord = pb.point - pa.point;
        let distance = chord.length();
        if distance == 0.0 {
            return Err(FilletError::InvalidParameter("the two sides touch"));
        }
        let takeoff = |side: &BlendSide, p: &RailPoint, toward: DVec3| {
            let free = side.continuity == Continuity::G0;
            (
                if free { toward } else { p.into },
                side.tangent_scale * distance,
            )
        };
        let (da, la) = takeoff(side_a, &pa, chord / distance);
        let (db, lb) = takeoff(side_b, &pb, -chord / distance);
        let rows = polynomial_section(
            &Takeoff {
                point: pa.point,
                target: pa.surface.as_ref().map(|(e, n)| (e, *n)),
                dir: da,
                speed: la,
                continuity: side_a.continuity,
                crown: side_a.crown,
            },
            &Takeoff {
                point: pb.point,
                target: pb.surface.as_ref().map(|(e, n)| (e, *n)),
                dir: db,
                speed: lb,
                continuity: side_b.continuity,
                crown: side_b.crown,
            },
        );
        Ok(Section {
            rows,
            uv: [pa.uv, pb.uv],
        })
    };
    let size = (b.at(0.5)?.point - a.at(0.5)?.point).length();
    let fit = fit_blend(
        &section,
        [
            Joint {
                host: a.host,
                continuity: side_a.continuity,
            },
            Joint {
                host: b.host,
                continuity: side_b.continuity,
            },
        ],
        (a.closed, &[]),
        size,
        &options.tolerances,
    )?;
    Ok(FreeformBlendResult {
        surface: fit.surface,
        rails: fit.rails,
        seams: fit.reports,
        is_closed: a.closed,
        max_section_deviation: fit.max_section_deviation,
        converged: fit.converged,
    })
}
