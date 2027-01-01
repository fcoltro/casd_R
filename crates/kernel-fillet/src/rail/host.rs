//! The surface a blend lies against, which may be closed.

use kernel_geom::{NurbsSurface, ParametricSurface, SurfaceEval};
use kernel_math::{DVec2, DVec3, IntervalBox3};

/// A NURBS surface that is treated as periodic where its opposite edges join smoothly, so that a
/// rail can run across the seam.
#[derive(Debug, Clone, Copy)]
pub(crate) struct Host<'a> {
    pub surface: &'a NurbsSurface,
    pub(super) closed: [bool; 2],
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
            if closed {
                b - w * ((b - a) / w).round()
            } else {
                b
            }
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
