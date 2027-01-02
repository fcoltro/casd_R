//! The points where a ball between two surfaces touches them, and its path.

use kernel_geom::{
    NurbsCurve, Parameterization, ParametricCurve, ParametricSurface, interpolate_ep_curve,
    principal_curvatures,
};
use kernel_math::{DVec2, DVec3, solve_dense};
use kernel_ssi::{IntersectionPoint, SsiConfig, intersect_surfaces};

use crate::error::FilletError;
use crate::offset::OffsetSurface;
use crate::rail::arc_length::{ArcLength, Density};
use crate::rail::host::Host;

/// Ball in contact with both surfaces.
#[derive(Debug, Clone, Copy)]
pub(super) struct Contact {
    pub(super) a: DVec2,
    pub(super) b: DVec2,
    pub(super) radius: f64,
}

/// What fixes the ball's size.
#[derive(Debug, Clone, Copy)]
pub(super) enum Size {
    Radius(f64),
    Chord(f64),
}

impl Size {
    fn value(self) -> f64 {
        match self {
            Self::Radius(x) | Self::Chord(x) => x,
        }
    }

    fn with(self, x: f64) -> Self {
        match self {
            Self::Radius(_) => Self::Radius(x),
            Self::Chord(_) => Self::Chord(x),
        }
    }
}

pub(super) struct Roller<'a> {
    pub(super) a: Host<'a>,
    pub(super) b: Host<'a>,
    /// Side of each surface the ball is on, along its normal.
    pub(super) side: [f64; 2],
}

impl Roller<'_> {
    /// Contact of the ball whose centre lies in the plane through `origin` with normal `axis`.
    fn solve(&self, origin: DVec3, axis: DVec3, size: Size, start: Contact) -> Option<Contact> {
        let mut c = start;
        let (wa, wb) = (self.a.span(), self.b.span());
        let scale = size.value();
        for _ in 0..40 {
            let off = |host: &Host, side: f64, q: DVec2| {
                let e = OffsetSurface {
                    base: host,
                    offset: side * c.radius,
                }
                .evaluate(q.x, q.y);
                let s = host.evaluate(q.x, q.y);
                s.normal().map(|n| (e, s, n * side))
            };
            let (ca, sa, na) = off(&self.a, self.side[0], c.a)?;
            let (cb, sb, nb) = off(&self.b, self.side[1], c.b)?;
            let gap = ca.point - cb.point;
            let mid = 0.5 * (ca.point + cb.point) - origin;
            let chord = sa.point - sb.point;
            let fit = match size {
                Size::Radius(r) => c.radius - r,
                Size::Chord(w) => (chord.length_squared() - w * w) / w,
            };
            let plane = mid.dot(axis);
            let err = gap.length().max(plane.abs()).max(fit.abs());
            if err < 1e-12 * (scale + mid.length() + ca.point.length()) {
                c.a = self.a.settle(c.a, 1e-9)?;
                c.b = self.b.settle(c.b, 1e-9)?;
                return self.ball_fits(&c).then_some(c);
            }
            let col = [ca.du, ca.dv, -cb.du, -cb.dv, na - nb];
            let along = [ca.du, ca.dv, cb.du, cb.dv, na + nb].map(|d| 0.5 * d.dot(axis));
            let size_row = match size {
                Size::Radius(_) => [0.0, 0.0, 0.0, 0.0, 1.0],
                Size::Chord(w) => {
                    let g = |d: DVec3| 2.0 * chord.dot(d) / w;
                    [g(sa.du), g(sa.dv), -g(sb.du), -g(sb.dv), 0.0]
                }
            };
            let mut m = [0.0; 25];
            for k in 0..5 {
                m[k] = col[k].x;
                m[5 + k] = col[k].y;
                m[10 + k] = col[k].z;
                m[15 + k] = along[k];
                m[20 + k] = size_row[k];
            }
            let mut d = [-gap.x, -gap.y, -gap.z, -plane, -fit];
            if !solve_dense(5, &mut m, &mut d, 1, 1e-300) {
                return None;
            }
            let biggest = [
                d[0] / wa.x,
                d[1] / wa.y,
                d[2] / wb.x,
                d[3] / wb.y,
                d[4] / scale,
            ]
            .into_iter()
            .fold(0.0_f64, |m, x| m.max(x.abs()));
            let damp = (0.2 / biggest).min(1.0);
            c.a += DVec2::new(d[0], d[1]) * damp;
            c.b += DVec2::new(d[2], d[3]) * damp;
            c.radius += d[4] * damp;
            // Leaving the domain briefly is fine, running away is not.
            self.a.settle(c.a, 0.5)?;
            self.b.settle(c.b, 0.5)?;
            if !(c.radius > 0.0 && c.radius.is_finite()) {
                return None;
            }
        }
        None
    }

    /// The ball is not larger than the hollow it lies in.
    fn ball_fits(&self, c: &Contact) -> bool {
        [(&self.a, self.side[0], c.a), (&self.b, self.side[1], c.b)]
            .into_iter()
            .all(|(host, side, q)| {
                principal_curvatures(&host.evaluate(q.x, q.y))
                    .is_none_or(|(k1, k2)| (side * k1).max(side * k2) * c.radius < 1.0 - 1e-9)
            })
    }
}

/// Path of the centre of a ball of constant size, which sets where sections are taken.
pub(super) struct Guide {
    centre: NurbsCurve,
    /// Curve parameter and contact parameters (unwrapped) of the traced points.
    points: Vec<(f64, DVec2, DVec2)>,
    /// Curve parameters of the two ends.
    range: (f64, f64),
    pub(super) radius: f64,
    pub(super) closed: bool,
}

impl Guide {
    pub(super) fn trace(
        roller: &Roller,
        radius: f64,
        near: Option<DVec3>,
    ) -> Result<Self, FilletError> {
        let extent = |h: &Host| {
            let bb = h.bounding_box();
            (bb.max() - bb.min()).length()
        };
        let step = 0.02 * extent(&roller.a).min(extent(&roller.b));
        let off = |host, side: f64| OffsetSurface {
            base: host,
            offset: side * radius,
        };
        let found = intersect_surfaces(
            &off(&roller.a, roller.side[0]),
            &off(&roller.b, roller.side[1]),
            SsiConfig {
                step_size: step,
                ..SsiConfig::default()
            },
        );
        let length = |p: &[IntersectionPoint]| -> f64 {
            p.windows(2)
                .map(|w| (w[1].point - w[0].point).length())
                .sum()
        };
        let distance = |p: &[IntersectionPoint], q: DVec3| {
            p.iter()
                .map(|x| (x.point - q).length())
                .fold(f64::INFINITY, f64::min)
        };
        let branch = found
            .curves
            .into_iter()
            .filter(|c| c.points.len() >= 3)
            .max_by(|x, y| match near {
                Some(q) => distance(&y.points, q).total_cmp(&distance(&x.points, q)),
                None => length(&x.points).total_cmp(&length(&y.points)),
            })
            .ok_or(FilletError::DoesNotFit)?;

        // Drop points crowded by a neighbour, which would make the interpolation wiggle.
        let mut pts = branch.points;
        let n = pts.len();
        let gap = |a: &IntersectionPoint, b: &IntersectionPoint| (a.point - b.point).length();
        if branch.is_closed {
            if n > 4 && gap(&pts[n - 1], &pts[0]) < 0.5 * gap(&pts[n - 2], &pts[n - 1]) {
                pts.pop();
            }
        } else {
            if n > 4 && gap(&pts[n - 1], &pts[n - 2]) < 0.5 * gap(&pts[n - 2], &pts[n - 3]) {
                pts.remove(n - 2);
            }
            if pts.len() > 4 && gap(&pts[0], &pts[1]) < 0.5 * gap(&pts[1], &pts[2]) {
                pts.remove(1);
            }
        }
        // A closed path is continued past both ends, so that the curve is smooth where it closes.
        let n = pts.len();
        let lap = if branch.is_closed { 16 } else { 0 };
        let run: Vec<IntersectionPoint> = if branch.is_closed {
            (0..=n + 2 * lap)
                .map(|i| pts[(i + n * lap - lap) % n])
                .collect()
        } else {
            pts
        };
        let centres: Vec<DVec3> = run.iter().map(|p| p.point).collect();
        let params = kernel_geom::compute_curve_params(&centres, Parameterization::ChordLength);
        let centre = interpolate_ep_curve(&centres, 5, Parameterization::ChordLength)?;
        let mut points: Vec<(f64, DVec2, DVec2)> = Vec::with_capacity(run.len());
        for (p, t) in run.iter().zip(&params) {
            let (mut a, mut b) = (DVec2::new(p.ua, p.va), DVec2::new(p.ub, p.vb));
            if let Some(last) = points.last() {
                a = roller.a.nearest_copy(last.1, a);
                b = roller.b.nearest_copy(last.2, b);
            }
            points.push((*t, a, b));
        }
        let range = (params[lap], params[run.len() - 1 - lap]);
        Ok(Self {
            centre,
            points,
            range,
            radius,
            closed: branch.is_closed,
        })
    }

    /// Fraction of the path's length to curve parameter. The traced points are unevenly spaced, so
    /// the curve parameter itself does not advance smoothly.
    pub(super) fn path(&self) -> ArcLength<'_> {
        let speed = |t: f64| self.centre.evaluate(t).d1.length();
        ArcLength::new(speed, self.centre.knots(), self.range)
    }

    /// How much to be fitted there is at each fraction of the path's length: more where it turns.
    /// `None` if that is much the same everywhere.
    pub(super) fn density(&self, path: &ArcLength) -> Option<Density> {
        const FINE: usize = 8;
        let n = Density::PARTS * FINE;
        let length = path.length_of_all();
        let turns: Vec<f64> = (0..n)
            .map(|k| {
                let e = self
                    .centre
                    .evaluate(path.param((k as f64 + 0.5) / n as f64));
                let speed = e.d1.length();
                e.d1.cross(e.d2).length() / speed.powi(3) * length / std::f64::consts::TAU
            })
            .collect();
        Density::new(&turns, self.closed)
    }

    /// Contact at guide fraction `g` for the given size, which may differ from the guide's own.
    pub(super) fn contact(
        &self,
        roller: &Roller,
        path: &ArcLength,
        g: f64,
        size: Size,
    ) -> Option<Contact> {
        let t = path.param(g);
        let i = self
            .points
            .partition_point(|p| p.0 <= t)
            .clamp(1, self.points.len() - 1);
        let (p, q) = (&self.points[i - 1], &self.points[i]);
        let x = (t - p.0) / (q.0 - p.0);
        let start = Contact {
            a: p.1 + (q.1 - p.1) * x,
            b: p.2 + (q.2 - p.2) * x,
            radius: self.radius,
        };
        let e = self.centre.evaluate(t);
        let axis = e.d1.normalize();
        if let Some(c) = roller.solve(e.point, axis, size, start) {
            return Some(c);
        }
        // Walk from the guide's own ball to the requested size.
        let mut c = roller.solve(e.point, axis, Size::Radius(self.radius), start)?;
        let pa = roller.a.evaluate(c.a.x, c.a.y).point;
        let pb = roller.b.evaluate(c.b.x, c.b.y).point;
        let from = match size {
            Size::Radius(_) => self.radius,
            Size::Chord(_) => (pa - pb).length(),
        };
        for k in 1..=8 {
            let s = from + (size.value() - from) * f64::from(k) / 8.0;
            c = roller.solve(e.point, axis, size.with(s), c)?;
        }
        Some(c)
    }
}
