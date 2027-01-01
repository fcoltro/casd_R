//! Where the blend meets a surface, and how it trims it.

use kernel_class_a::Continuity;
use kernel_geom::{
    CurveOnSurface, NurbsCurve, NurbsSurface, ParametricCurve, ParametricSurface, TrimLoop2D,
    TrimmedNurbsSurface,
};
use kernel_math::{DVec2, DVec3};

use crate::error::FilletError;
use crate::rail::host::{Host, tangent_coords};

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
                hits.push(Hit {
                    rim: i as f64 + t,
                    path: k as f64 + u,
                    point: a + r * t,
                    leaves,
                });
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
            let next = (0..hits.len())
                .filter(|k| *k != at)
                .min_by(|a, b| ahead(*a).total_cmp(&ahead(*b)))?;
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
            let between: Vec<DVec2> = (0..path.len())
                .filter(|k| (*k as f64) > from.min(to) && (*k as f64) < from.max(to))
                .map(|k| path[k])
                .collect();
            if from < to {
                points.extend(between)
            } else {
                points.extend(between.iter().rev())
            }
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
    pub fn trim_face(
        &self,
        face: &TrimmedNurbsSurface,
    ) -> Result<Vec<TrimmedNurbsSurface>, FilletError> {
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
        let cut = cut_loop(&face.outer_loop.points_uv, &path)
            .ok_or(FilletError::RailDoesNotDivideSurface)?;
        let mut faces = Vec::new();
        for outer in cut {
            let rim = TrimLoop2D::new(outer, true)?;
            faces.push(TrimmedNurbsSurface::with_trim_loops(
                face.surface.clone(),
                rim,
                Vec::new(),
            )?);
        }
        for hole in &face.inner_loops {
            let p = &hole.points_uv;
            let crossed = (0..p.len()).any(|i| {
                path.windows(2)
                    .any(|w| crossing(p[i], p[(i + 1) % p.len()], w[0], w[1]).is_some())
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
fn split_at_seams(path: &[DVec2], closed: [bool; 2], lo: DVec2, hi: DVec2) -> Vec<Vec<DVec2>> {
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
            if closed[0] {
                inner[0].floor() * w.x
            } else {
                0.0
            },
            if closed[1] {
                inner[1].floor() * w.y
            } else {
                0.0
            },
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
