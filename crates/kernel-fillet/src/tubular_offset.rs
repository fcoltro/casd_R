//! Alias **Tubular Offset**: a tube of constant radius around a curve, and the two rails where it
//! cuts a surface. The rails keep a constant straight-line distance from the curve.

use std::f64::consts::{FRAC_1_SQRT_2, FRAC_PI_4};

use kernel_geom::{NurbsCurve, NurbsSurface, ParametricCurve, ParametricSurface};
use kernel_math::{DVec2, DVec3};

use crate::error::FilletError;
use crate::rail::arc_length::ArcLength;
use crate::rail::fit::{fit_rows, reject, valid_range};
use crate::rail::host::{Host, tangent_coords};
use crate::rail::space::{RailSpace, fit_curve, lift};
use crate::rail::tolerances::BlendTolerances;
use crate::rail::trim::BlendRail;

#[derive(Debug, Clone)]
pub struct TubeRail {
    /// The offset curve. `blend_on_left` marks the side on which the original curve lies, so
    /// trimming with it removes the strip covered by the tube.
    pub rail: BlendRail,
    /// Part of the original curve the rail covers, as fractions of its length. It is shorter than
    /// `(0, 1)` where the rail runs off the surface.
    pub range: (f64, f64),
    /// Largest distance from the surface.
    pub max_surface_gap: f64,
    /// Largest difference between the distance to the original curve and the radius.
    pub max_radius_error: f64,
    pub converged: bool,
}

#[derive(Debug, Clone)]
pub struct TubularOffsetResult {
    /// The tube, with `u` around and `v` along the curve.
    pub tube: NurbsSurface,
    pub max_tube_deviation: f64,
    /// Rail on the left of the curve, seen against the surface normal (`None` if it misses the
    /// surface).
    pub left: Option<TubeRail>,
    pub right: Option<TubeRail>,
    pub is_closed: bool,
}

struct Tube<'a> {
    host: Host<'a>,
    curve: &'a NurbsCurve,
    length: ArcLength<'a>,
    radius: f64,
    trace: Vec<DVec2>,
}

const TRACE: usize = 64;

impl Tube<'_> {
    fn curve_at(&self, f: f64) -> (DVec3, DVec3) {
        let e = self.curve.evaluate(self.length.param(f));
        (e.point, e.d1.normalize())
    }

    fn foot(&self, f: f64, p: DVec3) -> DVec2 {
        let x = f.clamp(0.0, 1.0) * TRACE as f64;
        let k = (x as usize).min(TRACE - 1);
        let (a, b) = (self.trace[k], self.trace[k + 1]);
        self.host.foot_or_search(p, a + (b - a) * (x - k as f64))
    }

    /// The surface point at the tube's radius from the curve, in the plane across the curve, on one
    /// side (`side = ±1`, positive to the left).
    fn cut(&self, f: f64, side: f64) -> Option<DVec2> {
        let (p, t) = self.curve_at(f);
        let mut q = self.foot(f, p);
        let foot = self.host.evaluate(q.x, q.y);
        let base = (foot.point - p).length();
        if base >= self.radius {
            return None;
        }
        // Walk outwards along the surface in steps, so that Newton's method stays on this side.
        const STEPS: u32 = 8;
        for k in 1..=STEPS {
            let r = base + (self.radius - base) * f64::from(k) / f64::from(STEPS);
            let e = self.host.evaluate(q.x, q.y);
            let out = reject(e.normal()?.cross(t), t) * side;
            q += tangent_coords(&e, out * ((self.radius - base) / f64::from(STEPS)));
            let mut done = false;
            for _ in 0..30 {
                let e = self.host.evaluate(q.x, q.y);
                let d = e.point - p;
                let (g, h) = ((d.length_squared() - r * r) / (2.0 * r), d.dot(t));
                if g.abs().max(h.abs()) < 1e-13 * (r + p.length()) {
                    done = d.dot(out) > 0.0;
                    break;
                }
                let (gu, gv) = (d.dot(e.du) / r, d.dot(e.dv) / r);
                let (hu, hv) = (t.dot(e.du), t.dot(e.dv));
                let det = gu * hv - gv * hu;
                if !(det != 0.0 && det.is_finite()) {
                    return None;
                }
                q += DVec2::new(gv * h - hv * g, hu * g - gu * h) / det;
                self.host.settle(q, 0.5)?;
            }
            if !done {
                return None;
            }
        }
        self.host.settle(q, 1e-9)
    }

    fn rail(
        &self,
        side: f64,
        closed: bool,
        tol: &BlendTolerances,
    ) -> Result<Option<TubeRail>, FilletError> {
        let Some(range) = valid_range(&|f| self.cut(f, side).is_some()) else {
            return Ok(None);
        };
        let closed = closed && range == (0.0, 1.0);
        let at = |v: f64| range.0 + v * (range.1 - range.0);
        let uv = |v: f64| self.cut(at(v), side).ok_or(FilletError::DoesNotFit);
        let point = |v: f64| uv(v).map(|q| self.host.evaluate(q.x, q.y).point);
        let (curve, converged) = fit_curve(&point, closed, tol.position, tol.max_spans)?;
        let params: Vec<f64> = (0..=256).map(|i| f64::from(i) / 256.0).collect();
        let (mut path, mut gap, mut radius_error) = (Vec::new(), 0.0_f64, 0.0_f64);
        for &v in &params {
            let p = curve.evaluate(v).point;
            let q = self.host.foot_or_search(p, uv(v)?);
            gap = gap.max((self.host.evaluate(q.x, q.y).point - p).length());
            let centre = self.curve_at(at(v)).0;
            radius_error = radius_error.max(((p - centre).length() - self.radius).abs());
            path.push(q);
        }
        let to_curve = |v: f64| self.curve_at(at(v)).0 - curve.evaluate(v).point;
        let rail = BlendRail::new(curve.clone(), params, &path, &self.host, closed, to_curve);
        Ok(Some(TubeRail {
            rail,
            range,
            max_surface_gap: gap,
            max_radius_error: radius_error,
            converged: converged && gap <= 2.0 * tol.position,
        }))
    }
}

/// Sweeps a tube of the given radius along `curve`, which should lie on or near `surface`, and
/// finds the rails where it cuts the surface on either side.
pub fn tubular_offset(
    surface: &NurbsSurface,
    curve: &NurbsCurve,
    radius: f64,
    tolerances: &BlendTolerances,
) -> Result<TubularOffsetResult, FilletError> {
    tolerances.validate()?;
    if !(radius.is_finite() && radius > 0.0) {
        return Err(FilletError::InvalidRadius);
    }
    let host = Host::new(surface);
    let speed = |t: f64| curve.evaluate(t).d1.length();
    let length = ArcLength::new(speed, curve.knots(), curve.domain());
    let mut trace: Vec<DVec2> = Vec::with_capacity(TRACE + 1);
    for k in 0..=TRACE {
        let p = curve.evaluate(length.param(k as f64 / TRACE as f64)).point;
        trace.push(match trace.last() {
            Some(q) => host.nearest_copy(*q, host.foot_or_search(p, *q)),
            None => {
                let (u, v, _, _) = surface.closest_point(p);
                DVec2::new(u, v)
            }
        });
    }
    let tube = Tube {
        host,
        curve,
        length,
        radius,
        trace,
    };
    let (a, b) = (tube.curve_at(0.0), tube.curve_at(1.0));
    let closed = (a.0 - b.0).length() < 1e-9 * radius && a.1.dot(b.1) > 1.0 - 1e-9;

    // Full circle as nine rational control points, oriented by the surface normal.
    let rows = |f: f64| {
        let (p, t) = tube.curve_at(f);
        let q = tube.foot(f, p);
        let n = host.evaluate(q.x, q.y).normal();
        let x = reject(n.ok_or(FilletError::DegenerateCorner)?, t);
        if x == DVec3::ZERO {
            return Err(FilletError::InvalidParameter(
                "the curve runs along the surface normal",
            ));
        }
        let y = t.cross(x);
        Ok((0..9)
            .map(|k| {
                let angle = f64::from(k) * FRAC_PI_4;
                let w = if k % 2 == 1 { FRAC_1_SQRT_2 } else { 1.0 };
                let dir = x * angle.cos() + y * angle.sin();
                lift(p + dir * (radius / w), w)
            })
            .collect())
    };
    let mut best: Option<(NurbsSurface, f64)> = None;
    for space in RailSpace::candidates(closed, tolerances.max_spans) {
        let knots_u = [
            0.0, 0.0, 0.0, 0.25, 0.25, 0.5, 0.5, 0.75, 0.75, 1.0, 1.0, 1.0,
        ];
        let Some(s) = fit_rows(&space, &rows, 2, knots_u.to_vec())? else {
            continue;
        };
        let mut err = 0.0_f64;
        for v in space.checks() {
            let (p, t) = tube.curve_at(v);
            for k in 0..8 {
                let d = s.evaluate(f64::from(k) / 8.0, v).point - p;
                err = err.max((d.length() - radius).abs()).max(d.dot(t).abs());
            }
        }
        if best.as_ref().is_none_or(|b| err < b.1) {
            best = Some((s, err));
        }
        if err <= tolerances.position {
            break;
        }
    }
    let (surface, deviation) =
        best.ok_or(FilletError::InvalidParameter("tube could not be fitted"))?;
    Ok(TubularOffsetResult {
        left: tube.rail(1.0, closed, tolerances)?,
        right: tube.rail(-1.0, closed, tolerances)?,
        tube: surface,
        max_tube_deviation: deviation,
        is_closed: closed,
    })
}
