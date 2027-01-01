//! Trimmed and untrimmed NURBS surfaces as the evaluation tools see them.

use kernel_geom::{NurbsSurface, ParametricSurface, SurfaceEval, TrimmedNurbsSurface};
use kernel_math::{DVec2, DVec3};

/// A surface to evaluate: a [`NurbsSurface`] with its natural boundary, or only the part of it
/// that the trim loops of a [`TrimmedNurbsSurface`] leave.
#[derive(Debug, Clone, Copy)]
pub struct EvalFace<'a> {
    pub surface: &'a NurbsSurface,
    trim: Option<&'a TrimmedNurbsSurface>,
}

impl<'a> From<&'a NurbsSurface> for EvalFace<'a> {
    fn from(surface: &'a NurbsSurface) -> Self {
        Self {
            surface,
            trim: None,
        }
    }
}

impl<'a> From<&'a TrimmedNurbsSurface> for EvalFace<'a> {
    fn from(t: &'a TrimmedNurbsSurface) -> Self {
        Self {
            surface: &t.surface,
            trim: Some(t),
        }
    }
}

/// Spans of a knot vector that are not empty.
pub(crate) fn spans(knots: &[f64], (a, b): (f64, f64)) -> Vec<(f64, f64)> {
    let mut at = vec![a];
    for &k in knots {
        if k > at[at.len() - 1] + 1e-12 * (b - a) && k < b - 1e-12 * (b - a) {
            at.push(k);
        }
    }
    at.push(b);
    at.windows(2).map(|w| (w[0], w[1])).collect()
}

/// `n` parameters across each span, both ends included. End points lie just inside the span, so
/// that derivatives on both sides of a knot are seen.
pub(crate) fn stations(knots: &[f64], domain: (f64, f64), n: usize) -> Vec<f64> {
    let n = n.max(2);
    let at = |(a, b): (f64, f64)| {
        (0..n).map(move |i| a + (b - a) * (i as f64 / (n - 1) as f64).clamp(1e-9, 1.0 - 1e-9))
    };
    spans(knots, domain).into_iter().flat_map(at).collect()
}

impl EvalFace<'_> {
    pub fn eval(&self, p: DVec2) -> SurfaceEval {
        self.surface.evaluate(p.x, p.y)
    }

    /// Whether the point is on the face, boundary included.
    pub fn contains(&self, p: DVec2) -> bool {
        let ((u0, u1), (v0, v1)) = (self.surface.domain_u(), self.surface.domain_v());
        match self.trim {
            Some(t) => t.contains_uv(p.x, p.y),
            None => p.x >= u0 && p.x <= u1 && p.y >= v0 && p.y <= v1,
        }
    }

    /// Boundary loops in `(u, v)`, without a repeated end point. The face lies to their left.
    pub fn loops(&self) -> Vec<Vec<DVec2>> {
        match self.trim {
            Some(t) => {
                let all = std::iter::once(&t.outer_loop).chain(&t.inner_loops);
                all.map(|l| l.points_uv.clone()).collect()
            }
            None => {
                let ((u0, u1), (v0, v1)) = (self.surface.domain_u(), self.surface.domain_v());
                let corners = [(u0, v0), (u1, v0), (u1, v1), (u0, v1)];
                vec![corners.map(|(u, v)| DVec2::new(u, v)).to_vec()]
            }
        }
    }

    /// Diagonal of the box around the control points.
    pub fn size(&self) -> f64 {
        let big = f64::INFINITY;
        let (mut lo, mut hi) = (DVec3::splat(big), DVec3::splat(-big));
        for h in self.surface.control_points_hom() {
            let p = h.truncate() / h.w;
            lo = DVec3::new(lo.x.min(p.x), lo.y.min(p.y), lo.z.min(p.z));
            hi = DVec3::new(hi.x.max(p.x), hi.y.max(p.y), hi.z.max(p.z));
        }
        (hi - lo).length()
    }

    /// Points on the face: a grid with `n` stations across each knot span in both directions, and
    /// points along every boundary loop so that no narrow face is missed.
    pub fn samples(&self, n: usize) -> Vec<DVec2> {
        let s = self.surface;
        let us = stations(s.knots_u(), s.domain_u(), n);
        let vs = stations(s.knots_v(), s.domain_v(), n);
        let grid = us
            .iter()
            .flat_map(|&u| vs.iter().map(move |&v| DVec2::new(u, v)));
        let mut out: Vec<DVec2> = grid.filter(|&p| self.contains(p)).collect();
        if self.trim.is_some() {
            let (du, dv) = (s.domain_u(), s.domain_v());
            for l in self.loops() {
                for i in 0..l.len() {
                    let (a, b) = (l[i], l[(i + 1) % l.len()]);
                    let d = b - a;
                    let share = (d.x / (du.1 - du.0)).abs().max((d.y / (dv.1 - dv.0)).abs());
                    let steps = (share * us.len().max(vs.len()) as f64).ceil().max(1.0) as usize;
                    out.extend((0..steps).map(|k| a + (k as f64 / steps as f64) * d));
                }
            }
        }
        out
    }

    /// Point of the face, near the best of `from`, where `f` is largest. `f` is `None` where it
    /// has no value. Searches from up to `starts` places until steps are `precision` of a cell.
    pub(crate) fn maximize(
        &self,
        from: &[DVec2],
        n: usize,
        (starts, precision): (usize, f64),
        f: &dyn Fn(DVec2) -> Option<f64>,
    ) -> Option<(DVec2, f64)> {
        let s = self.surface;
        let mut ranked: Vec<(DVec2, f64)> =
            from.iter().filter_map(|&p| f(p).map(|v| (p, v))).collect();
        ranked.sort_by(|a, b| b.1.total_cmp(&a.1));
        let widest = |k: &[f64], d| spans(k, d).iter().map(|(a, b)| b - a).fold(0.0, f64::max);
        let step = DVec2::new(
            widest(s.knots_u(), s.domain_u()),
            widest(s.knots_v(), s.domain_v()),
        );
        let step = step / (n.max(2) - 1) as f64;
        // Refine from a few separate places: the highest sample need not be under the highest peak.
        let most = starts;
        let mut starts: Vec<(DVec2, f64)> = Vec::new();
        for &(p, v) in &ranked {
            let apart = |q: &(DVec2, f64)| {
                (p.x - q.0.x).abs() > 1.5 * step.x || (p.y - q.0.y).abs() > 1.5 * step.y
            };
            if starts.iter().all(apart) {
                starts.push((p, v));
            }
            if starts.len() == most {
                break;
            }
        }
        let climb = |(mut p, mut best): (DVec2, f64)| {
            let mut h = step;
            while h.x > precision * step.x {
                let mut moved = false;
                for (x, y) in [
                    (1, 0),
                    (-1, 0),
                    (0, 1),
                    (0, -1),
                    (1, 1),
                    (1, -1),
                    (-1, 1),
                    (-1, -1),
                ] {
                    let q = p + DVec2::new(f64::from(x) * h.x, f64::from(y) * h.y);
                    let ((u0, u1), (v0, v1)) = (s.domain_u(), s.domain_v());
                    let q = DVec2::new(q.x.clamp(u0, u1), q.y.clamp(v0, v1));
                    if let Some(v) = self.contains(q).then(|| f(q)).flatten()
                        && v > best
                    {
                        (p, best, moved) = (q, v, true);
                    }
                }
                if !moved {
                    h = h * 0.5;
                }
            }
            (p, best)
        };
        starts
            .into_iter()
            .map(climb)
            .max_by(|a, b| a.1.total_cmp(&b.1))
    }
}
