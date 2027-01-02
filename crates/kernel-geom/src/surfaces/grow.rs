//! Making a trimmed surface longer at one of its edges, whether a trim has cut it or not.

use kernel_math::{DVec2, DVec3};

use crate::surfaces::bezier::EdgeSide;
use crate::surfaces::extend::{SurfaceExtendMode, extend_surface};
use crate::surfaces::nurbs::NurbsSurface;
use crate::surfaces::trimmed::{TrimLoop2D, TrimmedNurbsSurface};
use crate::traits::{GeomError, ParametricSurface};

const SIDES: [EdgeSide; 4] = [EdgeSide::U0, EdgeSide::U1, EdgeSide::V0, EdgeSide::V1];
/// Steps in which a strip goes out.
const STEPS: usize = 16;
/// Lines shorter than this share of the domain do not show where an edge goes.
const NOISE: f64 = 5e-3;
/// Areas smaller than this share of the face are not parts of it.
const SPECK: f64 = 1e-7;
/// Parts that an edge is at least divided into.
const PARTS: f64 = 48.0;

/// Where a face becomes longer.
#[derive(Debug, Clone, Copy, PartialEq)]
pub enum GrowAt {
    /// What the trims have left of a side of the surface.
    Side(EdgeSide),
    /// The edge nearest to a point of the parameter plane.
    Near(DVec2),
    /// All around. Holes stay.
    All,
}

/// Which sides of the surface a point of the parameter plane lies on, in the order of [`SIDES`].
fn on_sides(s: &NurbsSurface, p: DVec2) -> [bool; 4] {
    let (u, v) = (s.domain_u(), s.domain_v());
    let near = |x: f64, at: f64, d: (f64, f64)| (x - at).abs() <= 1e-9 * (d.1 - d.0);
    [
        near(p.x, u.0, u),
        near(p.x, u.1, u),
        near(p.y, v.0, v),
        near(p.y, v.1, v),
    ]
}

/// The side that a line between two points lies on.
fn side_of(s: &NurbsSurface, a: DVec2, b: DVec2) -> Option<usize> {
    let (a, b) = (on_sides(s, a), on_sides(s, b));
    (0..4).find(|k| a[*k] && b[*k])
}

/// The corners of a loop, as places in its list of points. `points` are the same ones in space.
pub fn loop_corners(surface: &NurbsSurface, uv: &[DVec2], points: &[DVec3]) -> Vec<usize> {
    let n = uv.len();
    let lies_on = |k: usize| side_of(surface, uv[k % n], uv[(k + 1) % n]);
    let length = |k: usize| (points[(k + 1) % n] - points[k % n]).length();
    // A round line that touches a side may have one of its short lines on it, which is no edge.
    let side = |k: usize| {
        lies_on(k).filter(|s| {
            let beside = [k + n - 1, k + 1];
            beside.iter().any(|b| lies_on(*b) == Some(*s))
                || length(k) > 3.0 * beside.map(length).into_iter().fold(0.0, f64::max)
        })
    };
    // How sharply the line turns at a point, in degrees.
    let turn = |k: usize| {
        let (a, b) = (
            points[k % n] - points[(k + n - 1) % n],
            points[(k + 1) % n] - points[k % n],
        );
        if a.length() > 0.0 && b.length() > 0.0 {
            a.cross(b).length().atan2(a.dot(b)).to_degrees()
        } else {
            0.0
        }
    };
    (0..n)
        .filter(|&k| {
            let before = (k + n - 1) % n;
            // Where the loop comes to a side of the surface or leaves it.
            if side(before) != side(k) {
                return true;
            }
            // A blunt corner turns much more than the line does beside it.
            let here = turn(k);
            here > 31.8 || here > 10.0 && here > 4.0 * turn(k + n - 1).max(turn(k + 1))
        })
        .collect()
}

/// An edge of a face, with the face on its left.
struct Edge {
    uv: Vec<DVec2>,
    /// The points before its start and after its end. `None` if it goes all around.
    beside: Option<[DVec2; 2]>,
    /// The side of the surface that it lies on.
    side: Option<usize>,
    /// The hole that it goes around.
    hole: Option<usize>,
}

fn edges_of(face: &TrimmedNurbsSurface) -> Vec<Edge> {
    let s = &face.surface;
    let (u, v) = (s.domain_u(), s.domain_v());
    let mut out = Vec::new();
    for (k, l) in face.loops().enumerate() {
        let (uv, hole) = (&l.points_uv, k.checked_sub(1));
        let n = uv.len();
        let points: Vec<DVec3> = uv.iter().map(|p| s.evaluate(p.x, p.y).point).collect();
        let at = loop_corners(s, uv, &points);
        if at.len() < 2 {
            let start = at.first().copied().unwrap_or(0);
            out.push(Edge {
                uv: (0..=n).map(|i| uv[(start + i) % n]).collect(),
                beside: None,
                side: None,
                hole,
            });
            continue;
        }
        // Where lines were joined there may be a tiny one at the corner, which says nothing.
        let back = |from: usize, by: usize| {
            let far = |k: &usize| {
                let d = uv[*k] - uv[from];
                (d.x / (u.1 - u.0)).hypot(d.y / (v.1 - v.0)) > NOISE
            };
            let mut places = (1..n).map(|k| (from + k * by) % n);
            places.find(far).map_or(uv[from], |k| uv[k])
        };
        for (i, &from) in at.iter().enumerate() {
            let to = at.get(i + 1).copied().unwrap_or(at[0] + n);
            out.push(Edge {
                uv: (from..=to).map(|i| uv[i % n]).collect(),
                beside: Some([back(from, n - 1), back(to % n, 1)]),
                side: side_of(s, uv[from], uv[(from + 1) % n]),
                hole,
            });
        }
    }
    out
}

/// How far `p` is from a line through points, and the nearest part of it. Sizes are shares of the
/// domain.
fn distance(s: &NurbsSurface, p: DVec2, line: &[DVec2]) -> (f64, usize) {
    let (u, v) = (s.domain_u(), s.domain_v());
    let share = |p: DVec2| DVec2::new(p.x / (u.1 - u.0), p.y / (v.1 - v.0));
    let far = |w: &[DVec2]| {
        let (a, d) = (share(w[0]), share(w[1] - w[0]));
        let t = ((share(p) - a).dot(d) / d.length_squared().max(1e-300)).clamp(0.0, 1.0);
        (a + d * t - share(p)).length()
    };
    (line.windows(2).enumerate())
        .map(|(i, w)| (far(w), i))
        .fold((f64::MAX, 0), |a, b| if b.0 < a.0 { b } else { a })
}

/// A step in the parameter plane that goes `way` in space, as far as the surface lets it.
fn step(s: &NurbsSurface, at: DVec2, way: DVec3) -> Option<DVec2> {
    let e = s.evaluate(at.x, at.y);
    let (a, b, c) = (e.du.dot(e.du), e.du.dot(e.dv), e.dv.dot(e.dv));
    let det = a * c - b * b;
    if !det.is_finite() || det <= 1e-14 * a * c {
        return None;
    }
    let (x, y) = (e.du.dot(way), e.dv.dot(way));
    Some(DVec2::new((x * c - y * b) / det, (y * a - x * b) / det))
}

/// The way out of a face at a point of its border, for an edge that goes along `along` there.
fn outwards(s: &NurbsSurface, at: DVec2, along: DVec2) -> Option<(DVec3, DVec3)> {
    let e = s.evaluate(at.x, at.y);
    let t = unit(e.du * along.x + e.dv * along.y)?;
    Some((t, t.cross(e.normal()?)))
}

/// How a point of an edge goes out.
struct Path {
    from: DVec2,
    /// The whole way in space.
    way: DVec3,
    /// Along a side of the surface.
    fixed: Option<usize>,
}

/// Parts of an edge that are short enough to follow the surface.
fn divided(s: &NurbsSurface, uv: &[DVec2]) -> Vec<DVec2> {
    let (u, v) = (s.domain_u(), s.domain_v());
    let size = |d: DVec2| (d.x / (u.1 - u.0)).hypot(d.y / (v.1 - v.0));
    let all: f64 = uv.windows(2).map(|w| size(w[1] - w[0])).sum();
    let mut out = vec![uv[0]];
    for w in uv.windows(2) {
        let n = (size(w[1] - w[0]) / all * PARTS).ceil().max(1.0) as usize;
        out.extend((1..n).map(|i| w[0] + (w[1] - w[0]) * (i as f64 / n as f64)));
        out.push(w[1]);
    }
    out
}

const NO_NORMAL: GeomError =
    GeomError::InvalidParameter("the surface comes to a point at this edge");
const TOO_FAR: GeomError =
    GeomError::InvalidParameter("the edges beside it meet before that; use a shorter length");

/// The direction of a vector that has one.
fn unit(v: DVec3) -> Option<DVec3> {
    let length = v.length();
    (length > 1e-12).then(|| v / length)
}

/// How the edges beside it go on past an end of an edge: the way along for each step out.
fn lean(s: &NurbsSurface, at: DVec2, beside: DVec2, t: DVec3, out: DVec3) -> f64 {
    let e = s.evaluate(at.x, at.y);
    let d = at - beside;
    let Some(w) = unit(e.du * d.x + e.dv * d.y) else {
        return 0.0;
    };
    // One that comes from outside is followed back.
    let rise = w.dot(out);
    if rise.abs() < 0.3 {
        0.0
    } else {
        w.dot(t) / rise
    }
}

/// How the points of an edge go out by `length`.
fn paths(s: &NurbsSurface, edge: &Edge, length: f64) -> Result<Vec<Path>, GeomError> {
    let uv = divided(s, &edge.uv);
    let n = uv.len();
    let points: Vec<DVec3> = uv.iter().map(|p| s.evaluate(p.x, p.y).point).collect();
    let mut far = vec![0.0; n];
    for i in 1..n {
        far[i] = far[i - 1] + (points[i] - points[i - 1]).length();
    }
    let all = far[n - 1];
    let way = |at: usize, part: usize| outwards(s, uv[at], uv[part + 1] - uv[part]);
    let mut leans = [0.0; 2];
    if let Some([before, after]) = edge.beside {
        let (t, out) = way(0, 0).ok_or(NO_NORMAL)?;
        leans[0] = lean(s, uv[0], before, t, out);
        let (t, out) = way(n - 1, n - 2).ok_or(NO_NORMAL)?;
        leans[1] = lean(s, uv[n - 1], after, t, out);
        if all + length * (leans[1] - leans[0]) < 0.02 * all {
            return Err(TOO_FAR);
        }
    }
    (0..n)
        .map(|i| {
            let (before, after) = match (&edge.beside, i) {
                (Some(_), 0) => (0, 0),
                (None, 0) => (n - 2, 0),
                (Some(_), _) if i == n - 1 => (n - 2, n - 2),
                (None, _) if i == n - 1 => (n - 2, 0),
                _ => (i - 1, i),
            };
            let (a, b) = (
                way(i, before).ok_or(NO_NORMAL)?,
                way(i, after).ok_or(NO_NORMAL)?,
            );
            // At a corner far enough for both sides of it.
            let out = unit(a.1 + b.1).unwrap_or(a.1);
            let out = out / out.dot(a.1).max(0.5);
            let t = unit(a.0 + b.0).unwrap_or(a.0);
            let k = leans[0] + (leans[1] - leans[0]) * far[i] / all.max(1e-300);
            let fixed = (edge.beside).and_then(|[before, after]| match i {
                0 => side_of(s, before, uv[0]),
                _ if i == n - 1 => side_of(s, uv[i], after),
                _ => None,
            });
            Ok(Path {
                from: uv[i],
                way: (out + t * k) * length,
                fixed,
            })
        })
        .collect()
}

/// Goes along the surface. Where that ends, the side and what is left to go. It does not go over
/// the sides `stop`, but along them.
fn walk(s: &NurbsSurface, path: &Path, stop: [bool; 4]) -> Result<Vec<DVec2>, (usize, f64)> {
    let (u, v) = (s.domain_u(), s.domain_v());
    let size = DVec2::new(u.1 - u.0, v.1 - v.0);
    let one = path.way.length() / STEPS as f64;
    let (mut at, mut way) = (path.from, path.way);
    let mut out = vec![at];
    for k in 0..STEPS {
        // As the surface is in the middle of the step, or it goes too far where that stretches.
        let over = |at: DVec2| unit(way).and_then(|w| step(s, at, w * one));
        let half = |d: DVec2| {
            let p = at + d * 0.5;
            DVec2::new(p.x.clamp(u.0, u.1), p.y.clamp(v.0, v.1))
        };
        let Some(mut d) = over(at).and_then(|d| over(half(d)).or(Some(d))) else {
            out.push(at);
            continue;
        };
        match path.fixed {
            Some(0 | 1) => d.x = 0.0,
            Some(_) => d.y = 0.0,
            None => {}
        }
        let mut next = at + d;
        if stop[0] || stop[1] {
            let low = if stop[0] { u.0 } else { f64::MIN };
            next.x = next.x.clamp(low, if stop[1] { u.1 } else { f64::MAX });
        }
        if stop[2] || stop[3] {
            let low = if stop[2] { v.0 } else { f64::MIN };
            next.y = next.y.clamp(low, if stop[3] { v.1 } else { f64::MAX });
        }
        let left = one * (STEPS - k) as f64;
        let over = [u.0 - next.x, next.x - u.1, v.0 - next.y, next.y - v.1];
        let shares = [size.x, size.x, size.y, size.y];
        if let Some(side) = (0..4).find(|i| over[*i] > 1e-9 * shares[*i]) {
            return Err((side, left));
        }
        at = DVec2::new(next.x.clamp(u.0, u.1), next.y.clamp(v.0, v.1));
        // Straight on, as seen on the surface.
        if let Some(n) = s.evaluate(at.x, at.y).normal() {
            way -= n * n.dot(way);
        }
        out.push(at);
    }
    Ok(out)
}

/// A strip along an edge: the lines on which its points go out.
type Strip = Vec<Vec<DVec2>>;

fn is_in(strip: &Strip, p: DVec2) -> bool {
    let inside = |t: [DVec2; 3]| {
        let turn = |a: DVec2, b: DVec2| (b.x - a.x) * (p.y - a.y) - (b.y - a.y) * (p.x - a.x);
        let d = [turn(t[0], t[1]), turn(t[1], t[2]), turn(t[2], t[0])];
        // On a line between two of them it is inside as well.
        let size = turn(t[0], t[1]) + turn(t[1], t[2]) + turn(t[2], t[0]);
        let d = if size < 0.0 { d.map(|x| -x) } else { d };
        size != 0.0 && d.iter().all(|x| *x >= -1e-9 * size.abs())
    };
    strip.windows(2).any(|w| {
        (0..w[0].len() - 1).any(|k| {
            let [a, b, c, d] = [w[0][k], w[0][k + 1], w[1][k + 1], w[1][k]];
            inside([a, b, c]) || inside([a, c, d])
        })
    })
}

/// The strip beyond a part of a side, on the surface `longer` that goes on there.
fn strip_beyond(
    s: &NurbsSurface,
    longer: &NurbsSurface,
    edge: &Edge,
    side: usize,
) -> Result<Strip, GeomError> {
    let (u, v) = (longer.domain_u(), longer.domain_v());
    let border = [u.0, u.1, v.0, v.1][side];
    let across_u = side < 2;
    let split = |p: DVec2| if across_u { (p.x, p.y) } else { (p.y, p.x) };
    let limits = if across_u { v } else { u };
    let ends = [edge.uv[0], edge.uv[edge.uv.len() - 1]];
    // The edges beside it go straight on, unless they are nearly along it.
    let slope = |k: usize| -> Option<f64> {
        let d = ends[k] - edge.beside?[k];
        let e = s.evaluate(ends[k].x, ends[k].y);
        let w = unit(e.du * d.x + e.dv * d.y)?;
        let along = unit(if across_u { e.dv } else { e.du })?;
        let (out, along_it) = split(d);
        (w.cross(along).length() > 0.3).then_some(along_it / out)
    };
    let far = border - split(ends[0]).0;
    let to = [0, 1].map(|k| split(ends[k]).1 + slope(k).unwrap_or(0.0) * far);
    let (a, b) = (split(ends[0]).1, split(ends[1]).1);
    if (to[1] - to[0]) / (b - a) < 0.02 {
        return Err(TOO_FAR);
    }
    let point = |x: f64, y: f64| {
        let y = y.clamp(limits.0, limits.1);
        if across_u {
            DVec2::new(x, y)
        } else {
            DVec2::new(y, x)
        }
    };
    let line = |k: usize| -> Vec<DVec2> {
        let (x, y) = split(ends[k]);
        // With the place where it meets a limit, so that it goes along that from there.
        let hit = limits.0.max(to[k].min(limits.1));
        let share = if to[k] == y {
            1.0
        } else {
            ((hit - y) / (to[k] - y)).clamp(0.0, 1.0)
        };
        vec![ends[k], point(x + far * share, hit), point(border, to[k])]
    };
    Ok(vec![line(0), line(1)])
}

impl TrimmedNurbsSurface {
    /// The border nearest to a point of the parameter plane, and the way out of the face there.
    pub fn way_out(&self, near: DVec2) -> Option<(DVec3, DVec3)> {
        let s = &self.surface;
        let (_, a, b) = (self.loops())
            .map(|l| {
                let n = l.points_uv.len();
                let line: Vec<DVec2> = (0..=n).map(|i| l.points_uv[i % n]).collect();
                let (far, i) = distance(s, near, &line);
                (far, line[i], line[i + 1])
            })
            .min_by(|a, b| a.0.total_cmp(&b.0))?;
        let d = b - a;
        let t = ((near - a).dot(d) / d.length_squared().max(1e-300)).clamp(0.0, 1.0);
        let at = a + d * t;
        Some((s.evaluate(at.x, at.y).point, outwards(s, at, d)?.1))
    }

    /// The face made longer by `length` at an edge. It goes on along its surface, and where that
    /// ends the surface goes on as `mode` says. The edges beside it are continued, and the holes
    /// stay, unless it is their edge that moves.
    pub fn grown(
        &self,
        at: GrowAt,
        length: f64,
        mode: SurfaceExtendMode,
    ) -> Result<Self, GeomError> {
        if !(length > 0.0 && length.is_finite()) {
            return Err(GeomError::InvalidParameter("the length must be positive"));
        }
        if self.is_whole() {
            let sides = match at {
                GrowAt::Side(side) => vec![side],
                GrowAt::All => SIDES.to_vec(),
                GrowAt::Near(p) => {
                    let (u, v) = (self.surface.domain_u(), self.surface.domain_v());
                    let (x, y) = ((p.x - u.0) / (u.1 - u.0), (p.y - v.0) / (v.1 - v.0));
                    let far = [x, 1.0 - x, y, 1.0 - y].map(f64::abs);
                    let k = (0..4).min_by(|a, b| far[*a].total_cmp(&far[*b]));
                    k.map(|k| SIDES[k]).into_iter().collect()
                }
            };
            let mut s = self.surface.clone();
            for side in sides {
                s = extend_surface(&s, side, length, mode)?;
            }
            return Ok(Self::untrimmed(s));
        }
        let mut edges = edges_of(self);
        match at {
            GrowAt::Side(side) => {
                edges.retain(|e| e.side.is_some_and(|k| SIDES[k] == side));
                if edges.is_empty() {
                    return Err(GeomError::InvalidParameter("a trim cuts this edge off"));
                }
            }
            GrowAt::Near(p) => {
                let far = |e: &Edge| distance(&self.surface, p, &e.uv).0;
                let near =
                    (0..edges.len()).min_by(|a, b| far(&edges[*a]).total_cmp(&far(&edges[*b])));
                edges = near.map(|k| edges.swap_remove(k)).into_iter().collect();
            }
            GrowAt::All => {
                let uv = &self.outer_loop.points_uv;
                edges = vec![Edge {
                    uv: (0..=uv.len()).map(|i| uv[i % uv.len()]).collect(),
                    beside: None,
                    side: None,
                    hole: None,
                }];
            }
        }
        let closed = self.surface.closed_directions();
        let mut longer = self.surface.clone();
        let mut strips: Vec<(Strip, Option<usize>)> = Vec::new();
        let go_on = |s: &mut NurbsSurface, side: usize, by: f64| {
            if closed[side / 2] {
                return Err(GeomError::InvalidParameter(
                    "the surface closes there and has no end",
                ));
            }
            *s = extend_surface(s, SIDES[side], by, mode)?;
            Ok(())
        };
        if let Some(side) = edges[0].side {
            go_on(&mut longer, side, length)?;
            for e in &edges {
                strips.push((strip_beyond(&self.surface, &longer, e, side)?, e.hole));
            }
        } else {
            for e in &edges {
                let paths = paths(&self.surface, e, length)?;
                // The edges beside it stay borders of the face.
                let stop = [0, 1, 2, 3].map(|k| paths.iter().any(|p| p.fixed == Some(k)));
                let mut tries = 0;
                let strip = loop {
                    let found: Vec<_> = paths.iter().map(|p| walk(&longer, p, stop)).collect();
                    let mut needed = [0.0_f64; 4];
                    for (side, left) in found.iter().filter_map(|f| f.as_ref().err()) {
                        needed[*side] = needed[*side].max(*left);
                    }
                    if needed == [0.0; 4] {
                        break found.into_iter().flatten().collect::<Strip>();
                    }
                    tries += 1;
                    if tries > 6 {
                        return Err(GeomError::InvalidParameter(
                            "the surface cannot go on that far",
                        ));
                    }
                    for side in (0..4).filter(|k| needed[*k] > 0.0) {
                        go_on(&mut longer, side, needed[side] * 1.1)?;
                    }
                };
                strips.push((strip, e.hole));
            }
        }
        self.with_strips(longer, &strips)
    }

    /// The face on the longer surface together with the strips.
    fn with_strips(
        &self,
        longer: NurbsSurface,
        strips: &[(Strip, Option<usize>)],
    ) -> Result<Self, GeomError> {
        let mut lines: Vec<Vec<DVec2>> = (self.loops())
            .map(|l| {
                let mut line = l.points_uv.clone();
                line.push(line[0]);
                line
            })
            .collect();
        for (strip, _) in strips {
            let last = strip.len() - 1;
            let ends = strip.iter().map(|p| p[p.len() - 1]);
            let round = strip[0][0] == strip[last][0];
            lines.push(if round {
                ends.collect()
            } else {
                let back = strip[last].iter().rev().skip(1).copied();
                strip[0]
                    .iter()
                    .copied()
                    .chain(ends.skip(1))
                    .chain(back)
                    .collect()
            });
        }
        for line in &mut lines {
            line.dedup();
        }
        let holes: Vec<&TrimLoop2D> = self.inner_loops.iter().collect();
        let all = Self::untrimmed(longer).divide(&lines);
        let mut faces = all.faces_where(|p| {
            self.contains_uv(p.x, p.y)
                || (strips.iter()).any(|(strip, hole)| {
                    hole.is_none_or(|h| holes[h].contains_point(p)) && is_in(strip, p)
                })
        })?;
        // Lines that nearly meet can leave specks between them.
        let size = |f: &Self| f.outer_loop.signed_area().abs();
        let speck = SPECK * faces.iter().map(size).fold(0.0, f64::max);
        faces.retain(|f| size(f) > speck);
        for f in &mut faces {
            f.inner_loops.retain(|l| l.signed_area().abs() > speck);
        }
        match (faces.pop(), faces.is_empty()) {
            (Some(face), true) => Ok(face),
            _ => Err(GeomError::InvalidParameter("the longer face falls apart")),
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::surfaces::extrude::extrude_curve_to_nurbs;

    fn flat() -> NurbsSurface {
        let at = [(0.0, 0.0), (0.0, 2.0), (4.0, 0.0), (4.0, 2.0)];
        let points: Vec<DVec3> = at.iter().map(|(x, y)| DVec3::new(*x, *y, 0.0)).collect();
        let knots = || vec![0.0, 0.0, 1.0, 1.0];
        NurbsSurface::new(1, 1, knots(), knots(), 2, 2, &points, &[1.0; 4]).unwrap()
    }

    /// A flat face of 4 by 2, trimmed by loops in space.
    fn face(outer: &[(f64, f64)], holes: &[Vec<(f64, f64)>]) -> TrimmedNurbsSurface {
        let ring = |l: &[(f64, f64)], outer| {
            let uv = l
                .iter()
                .map(|(x, y)| DVec2::new(x / 4.0, y / 2.0))
                .collect();
            TrimLoop2D::new(uv, outer).unwrap()
        };
        let holes = holes.iter().map(|h| ring(h, false)).collect();
        TrimmedNurbsSurface::with_trim_loops(flat(), ring(outer, true), holes).unwrap()
    }

    fn circle(x: f64, y: f64, r: f64) -> Vec<(f64, f64)> {
        let at = |k: u32| f64::from(k) * std::f64::consts::TAU / 90.0;
        (0..90)
            .map(|k| (x + r * at(k).cos(), y + r * at(k).sin()))
            .collect()
    }

    /// The area in space, and the corners of the box around it.
    fn size(f: &TrimmedNurbsSurface) -> (f64, DVec3, DVec3) {
        let (mut all, mut low, mut high) = (0.0, DVec3::splat(f64::MAX), DVec3::splat(f64::MIN));
        for l in f.loops() {
            let p: Vec<DVec3> = (l.points_uv.iter())
                .map(|p| f.surface.evaluate(p.x, p.y).point)
                .collect();
            for i in 0..p.len() {
                let (a, b) = (p[i], p[(i + 1) % p.len()]);
                all += 0.5 * (a.x * b.y - b.x * a.y);
                (low, high) = (low.min(a), high.max(a));
            }
        }
        (all, low, high)
    }

    fn at(x: f64, y: f64) -> GrowAt {
        GrowAt::Near(DVec2::new(x / 4.0, y / 2.0))
    }

    fn close(a: f64, b: f64) {
        assert!((a - b).abs() < 1e-6, "{a} {b}");
    }

    const NATURAL: SurfaceExtendMode = SurfaceExtendMode::Natural;

    #[test]
    fn a_round_line_that_touches_the_sides_has_no_corners() {
        let disc = |n: i32| -> Vec<DVec2> {
            // Turned by half a step, so that a line lies flat on each side.
            (0..n)
                .map(|k| (f64::from(k) + 0.5) * std::f64::consts::TAU / f64::from(n))
                .map(|t| DVec2::new(t.cos(), t.sin()))
                .collect()
        };
        for n in [60, 120] {
            let uv = disc(n);
            let r = uv.iter().map(|p| p.x).fold(0.0, f64::max);
            let knots = vec![-r, -r, r, r];
            let points: Vec<DVec3> = [(-r, -r), (-r, r), (r, -r), (r, r)]
                .map(|(x, y)| DVec3::new(x, y, 0.0))
                .to_vec();
            let s = NurbsSurface::new(1, 1, knots.clone(), knots, 2, 2, &points, &[1.0; 4]);
            let at: Vec<DVec3> = uv.iter().map(|p| DVec3::new(p.x, p.y, 0.0)).collect();
            assert!(loop_corners(&s.unwrap(), &uv, &at).is_empty());
        }
    }

    #[test]
    fn a_cut_edge_goes_on_with_its_neighbours() {
        // Straight across, on the surface and then beyond its end.
        let f = face(&[(0.0, 0.0), (3.0, 0.0), (3.0, 2.0), (0.0, 2.0)], &[]);
        for length in [0.5, 1.5] {
            let g = f.grown(at(3.0, 1.0), length, NATURAL).unwrap();
            let (area, _, high) = size(&g);
            close(area, 2.0 * (3.0 + length));
            close(high.x, 3.0 + length);
            close(high.y, 2.0);
        }
        // A corner that is cut off slides out between the two sides.
        let f = face(
            &[(0.0, 0.0), (4.0, 0.0), (4.0, 1.0), (3.0, 2.0), (0.0, 2.0)],
            &[],
        );
        let g = f
            .grown(at(3.5, 1.5), 0.5 * 0.5_f64.sqrt(), NATURAL)
            .unwrap();
        let (area, low, high) = size(&g);
        close(area, 8.0 - 0.125);
        assert!(low.x > -1e-9 && high.x < 4.0 + 1e-9 && high.y < 2.0 + 1e-9);
        assert_eq!(g.surface, f.surface);
        let far = f.grown(at(3.5, 1.5), 0.9, NATURAL);
        assert!(far.is_err(), "the two sides meet before that");
    }

    #[test]
    fn a_side_that_is_partly_left_goes_on_there() {
        let f = face(
            &[
                (0.0, 0.0),
                (4.0, 0.0),
                (4.0, 1.0),
                (2.0, 1.0),
                (2.0, 2.0),
                (0.0, 2.0),
            ],
            &[circle(1.0, 1.0, 0.3)],
        );
        let before = size(&f).0;
        for which in [GrowAt::Side(EdgeSide::U1), at(4.0, 0.5)] {
            for mode in [
                NATURAL,
                SurfaceExtendMode::Linear,
                SurfaceExtendMode::Circular,
            ] {
                let g = f.grown(which, 1.5, mode).unwrap();
                close(size(&g).0, before + 1.5);
                close(size(&g).2.x, 5.5);
                assert_eq!(g.inner_loops.len(), 1);
            }
        }
        // The edge that faces a notch fills it from there.
        let g = f.grown(at(3.0, 1.0), 0.25, NATURAL).unwrap();
        close(size(&g).0, before + 0.5);
        // Slanted neighbours stay straight.
        let f = face(&[(0.0, 0.0), (4.0, 0.5), (4.0, 1.5), (0.0, 2.0)], &[]);
        let g = f.grown(GrowAt::Side(EdgeSide::U1), 1.0, NATURAL).unwrap();
        close(size(&g).0, 6.0 + 1.0 - 0.125);
        assert_eq!(g.surface.domain_v(), (0.0, 1.0));
        let cut = face(&[(0.0, 0.0), (3.0, 0.0), (3.0, 2.0), (0.0, 2.0)], &[]);
        assert!(cut.grown(GrowAt::Side(EdgeSide::U1), 1.0, NATURAL).is_err());
    }

    #[test]
    fn holes_close_and_outlines_grow_all_around() {
        let square = [(0.5, 0.25), (3.0, 0.25), (3.0, 1.75), (0.5, 1.75)];
        let f = face(&square, &[circle(1.5, 1.0, 0.5)]);
        let g = f.grown(at(2.0, 1.0), 0.2, NATURAL).unwrap();
        let hole = std::f64::consts::PI * 0.3 * 0.3;
        assert!((size(&g).0 - (2.5 * 1.5 - hole)).abs() < 2e-3);
        let g = f.grown(at(2.0, 1.0), 0.8, NATURAL).unwrap();
        assert!(g.inner_loops.is_empty());
        close(size(&g).0, 2.5 * 1.5);
        // All around also over the ends of the surface.
        let hole = size(&f).0 - 2.5 * 1.5;
        for by in [0.2, 0.75] {
            let g = f.grown(GrowAt::All, by, NATURAL).unwrap();
            close(size(&g).0, (2.5 + 2.0 * by) * (1.5 + 2.0 * by) + hole);
        }
        // A round one becomes a bigger one.
        let f = face(&circle(2.0, 1.0, 0.5), &[]);
        let g = f.grown(at(2.5, 1.0), 1.0, NATURAL).unwrap();
        let round = std::f64::consts::PI * 1.5 * 1.5;
        assert!((size(&g).0 - round).abs() < 0.01 * round);
    }

    #[test]
    fn a_cut_tube_gets_longer_in_its_own_direction() {
        let circle = crate::curves::nurbs::NurbsCurve::circle(
            crate::frame::Axis3 {
                origin: DVec3::ZERO,
                x_axis: DVec3::X,
                y_axis: DVec3::Y,
                z_axis: DVec3::Z,
            },
            1.0,
        );
        let s = extrude_curve_to_nurbs(&circle.unwrap(), DVec3::Z, 2.0).unwrap();
        let (u, v) = (s.domain_u(), s.domain_v());
        let along_v = (s.evaluate(u.0, v.1).point - s.evaluate(u.0, v.0).point).length() > 1.0;
        assert!(along_v);
        // Cut off in a wave, from one side of the seam to the other.
        let wave = |k: u32| {
            let t = f64::from(k) / 60.0;
            let y = 0.5 + 0.1 * (t * std::f64::consts::TAU).sin();
            DVec2::new(u.0 + (u.1 - u.0) * t, v.0 + (v.1 - v.0) * y)
        };
        let mut outer = vec![DVec2::new(u.0, v.0), DVec2::new(u.1, v.0)];
        outer.extend((0..=60).rev().map(wave));
        let outer = TrimLoop2D::new(outer, true).unwrap();
        let f = TrimmedNurbsSurface::with_trim_loops(s, outer, Vec::new()).unwrap();
        let edge = GrowAt::Near(wave(20));
        let seam = GrowAt::Near(DVec2::new(u.0, v.0 + 0.2 * (v.1 - v.0)));
        for length in [0.3, 1.5] {
            let g = f.grown(edge, length, NATURAL).unwrap();
            let (_, low, high) = size(&g);
            let old = size(&f);
            let up = (high.z - old.2.z) / length;
            assert!((up - 1.0).abs() < 0.02, "{up}");
            assert!((low.z - old.1.z).abs() < 1e-9 && (high.x - 1.0).abs() < 1e-3);
        }
        assert!(f.grown(seam, 0.3, NATURAL).is_err());
        let (p, way) = f.way_out(wave(20)).unwrap();
        assert!((p.x.hypot(p.y) - 1.0).abs() < 1e-3 && way.z > 0.8);
    }

    #[test]
    fn a_strip_has_the_same_width_on_a_ball() {
        let frame = crate::frame::Axis3 {
            origin: DVec3::ZERO,
            x_axis: DVec3::X,
            y_axis: DVec3::Y,
            z_axis: DVec3::Z,
        };
        let s = NurbsSurface::sphere(frame, 2.0).unwrap();
        // A round patch beside the seam, with its middle on the equator.
        let center = DVec3::Y * 2.0;
        let on = |r: f64, t: f64| {
            let out = DVec3::X * t.cos() + DVec3::Z * t.sin();
            center * (r / 2.0).cos() + out * (2.0 * (r / 2.0).sin())
        };
        let uv = (0..120)
            .map(|k| {
                let p = on(0.6, f64::from(k) * std::f64::consts::TAU / 120.0);
                crate::curves::project::nearest_on_surface(&s, p).0
            })
            .collect();
        let outer = TrimLoop2D::new(uv, true).unwrap();
        let f = TrimmedNurbsSurface::with_trim_loops(s, outer, Vec::new()).unwrap();
        let g = f.grown(GrowAt::All, 0.7, NATURAL).unwrap();
        for p in &g.outer_loop.points_uv {
            let p = g.surface.evaluate(p.x, p.y).point;
            let far = 2.0 * (p.dot(center) / 4.0).clamp(-1.0, 1.0).acos();
            assert!((far - 1.3).abs() < 5e-3, "{far}");
        }
    }

    #[test]
    fn a_tiny_line_at_a_corner_does_not_turn_the_strip() {
        let f = face(
            &[
                (1.0, 0.0),
                (3.0, 0.0),
                (3.0, 1.0),
                (2.9999, 1.0002),
                (1.0001, 1.0002),
                (1.0, 1.0),
            ],
            &[],
        );
        let g = f.grown(at(2.0, 1.0), 0.5, NATURAL).unwrap();
        assert!((size(&g).0 - 3.0).abs() < 2e-3, "{}", size(&g).0);
    }
}
