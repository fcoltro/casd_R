//! Cutting a trimmed surface into pieces along curves in its parameter plane.

use std::collections::HashMap;

use kernel_math::DVec2;

use crate::surfaces::nurbs::NurbsSurface;
use crate::surfaces::trimmed::{TrimLoop2D, TrimmedNurbsSurface};
use crate::traits::{GeomError, ParametricSurface};

/// Points this close are one. The unit here and below is the size of the domain.
const SAME: f64 = 1e-9;
/// Ends of cuts this close to a border or another cut go on to there.
const REACH: f64 = 2e-4;
/// Pieces narrower than this are left out.
const SLIVER: f64 = 1e-6;

fn cross(a: DVec2, b: DVec2) -> f64 {
    a.x * b.y - a.y * b.x
}

fn area(points: &[DVec2]) -> f64 {
    let n = points.len();
    let twice: f64 = (0..n)
        .map(|i| cross(points[i] - points[0], points[(i + 1) % n] - points[0]))
        .sum();
    0.5 * twice
}

/// The nearest place on a segment, as a share of it, and how far that is.
fn nearest(p: DVec2, a: DVec2, b: DVec2) -> (f64, f64) {
    let d = b - a;
    let t = ((p - a).dot(d) / d.length_squared().max(1e-300)).clamp(0.0, 1.0);
    (t, (a + d * t - p).length())
}

fn is_inside(p: DVec2, polygon: &[DVec2]) -> bool {
    let n = polygon.len();
    let mut inside = false;
    for i in 0..n {
        let (a, b) = (polygon[i], polygon[(i + 1) % n]);
        if (a.y > p.y) != (b.y > p.y) && p.x < a.x + (b.x - a.x) * (p.y - a.y) / (b.y - a.y) {
            inside = !inside;
        }
    }
    inside
}

/// A point well inside an area with holes, and how wide the area is there.
fn middle(outer: &[DVec2], holes: &[Vec<DVec2>]) -> Option<(DVec2, f64)> {
    let (low, high) =
        (outer.iter()).fold((f64::MAX, f64::MIN), |(l, h), p| (l.min(p.y), h.max(p.y)));
    let mut best: Option<(DVec2, f64)> = None;
    for k in 0..15 {
        // Uneven, so that the lines do not go through corners in the usual places.
        let y = low + (high - low) * (f64::from(k) + 0.4837) / 15.0;
        let mut at: Vec<f64> = Vec::new();
        for ring in std::iter::once(outer).chain(holes.iter().map(Vec::as_slice)) {
            for i in 0..ring.len() {
                let (a, b) = (ring[i], ring[(i + 1) % ring.len()]);
                if (a.y > y) != (b.y > y) {
                    at.push(a.x + (b.x - a.x) * (y - a.y) / (b.y - a.y));
                }
            }
        }
        at.sort_by(f64::total_cmp);
        for w in at.as_chunks::<2>().0 {
            let wide = w[1] - w[0];
            if best.is_none_or(|b| wide > b.1) {
                best = Some((DVec2::new(0.5 * (w[0] + w[1]), y), wide));
            }
        }
    }
    best
}

/// Points, where those that are close to each other are one.
#[derive(Debug, Clone, Default)]
struct Points {
    at: Vec<DVec2>,
    near: HashMap<(i64, i64), Vec<usize>>,
}

impl Points {
    fn add(&mut self, p: DVec2) -> usize {
        let cell = |x: f64| (x / (4.0 * SAME)).floor() as i64;
        let (i, j) = (cell(p.x), cell(p.y));
        for key in (i - 1..=i + 1).flat_map(|i| (j - 1..=j + 1).map(move |j| (i, j))) {
            let found = self.near.get(&key).into_iter().flatten();
            if let Some(k) = found
                .copied()
                .find(|k| (self.at[*k] - p).length() <= 2.0 * SAME)
            {
                return k;
            }
        }
        self.at.push(p);
        let k = self.at.len() - 1;
        self.near.entry((i, j)).or_default().push(k);
        k
    }
}

/// One direction along a line between two points, with a cell on its left.
#[derive(Debug, Clone, Copy)]
struct Half {
    from: usize,
    to: usize,
    /// `None` outside of the surface.
    cell: Option<usize>,
}

/// An area without lines inside.
#[derive(Debug, Clone)]
struct Cell {
    outer: Vec<DVec2>,
    holes: Vec<Vec<DVec2>>,
    inside: DVec2,
    piece: usize,
}

/// The pieces that cuts divide a face into.
#[derive(Debug, Clone)]
pub struct DividedFace {
    face: TrimmedNurbsSurface,
    low: DVec2,
    size: DVec2,
    points: Points,
    /// Both directions of each line, one after the other.
    halves: Vec<Half>,
    cells: Vec<Cell>,
    pieces: usize,
}

/// Closed walks along the chosen directions, each keeping its own area on the left. At a point
/// that it meets twice a walk is taken apart.
fn walks(points: &[DVec2], halves: &[Half], chosen: &[bool]) -> Vec<Vec<usize>> {
    let angle = |h: usize| {
        let d = points[halves[h].to] - points[halves[h].from];
        d.y.atan2(d.x)
    };
    let mut out: Vec<Vec<usize>> = vec![Vec::new(); points.len()];
    for h in (0..halves.len()).filter(|h| chosen[*h]) {
        out[halves[h].from].push(h);
    }
    // The next one is the first to the right of the way back.
    let next = |h: usize| {
        let back = angle(h ^ 1);
        let turn = |k: usize| {
            let t = (back - angle(k)).rem_euclid(std::f64::consts::TAU);
            if k == h ^ 1 || t <= 0.0 { 7.0 } else { t }
        };
        let ways = out[halves[h].to].iter().copied();
        ways.min_by(|a, b| turn(*a).total_cmp(&turn(*b)))
    };
    let mut free = chosen.to_vec();
    let mut all = Vec::new();
    for start in 0..halves.len() {
        let (mut walk, mut h) = (Vec::new(), start);
        while free[h] {
            free[h] = false;
            walk.push(h);
            match next(h) {
                Some(n) => h = n,
                None => break,
            }
        }
        if !walk.is_empty() {
            all.push(walk);
        }
    }
    all
}

/// Takes a walk apart into loops that meet no point twice.
fn simple_loops(halves: &[Half], walk: &[usize]) -> Vec<Vec<usize>> {
    let (mut path, mut loops): (Vec<usize>, Vec<Vec<usize>>) = (Vec::new(), Vec::new());
    for h in walk {
        let p = halves[*h].from;
        if let Some(k) = path.iter().position(|q| *q == p) {
            loops.push(path.split_off(k));
        }
        path.push(p);
    }
    loops.push(path);
    loops.retain(|l| l.len() >= 3);
    loops
}

/// Outlines with the holes that lie in them.
fn nested(loops: Vec<Vec<DVec2>>) -> Vec<(Vec<DVec2>, Vec<Vec<DVec2>>)> {
    let (outer, holes): (Vec<_>, Vec<_>) = loops.into_iter().partition(|l| area(l) > 0.0);
    let mut out: Vec<_> = outer.into_iter().map(|o| (o, Vec::new())).collect();
    for hole in holes {
        let mut turned = hole.clone();
        turned.reverse();
        let Some((inside, _)) = middle(&turned, &[]) else {
            continue;
        };
        let around = (out.iter_mut())
            .filter(|(o, _)| area(o) > area(&turned) * (1.0 + 1e-9) && is_inside(inside, o))
            .min_by(|a, b| area(&a.0).total_cmp(&area(&b.0)));
        if let Some((_, holes)) = around {
            holes.push(hole);
        }
    }
    out
}

/// Lets the ends of cuts that stop just short of something go on to there.
fn reach_out(rims: &[Vec<DVec2>], cuts: &mut [Vec<DVec2>]) {
    for c in 0..cuts.len() {
        if cuts[c].len() < 2 || cuts[c].first() == cuts[c].last() {
            continue;
        }
        for first in [true, false] {
            let end = if first { 0 } else { cuts[c].len() - 1 };
            let p = cuts[c][end];
            let mut best: Option<(f64, DVec2)> = None;
            let mut see = |a: DVec2, b: DVec2, handicap: f64| {
                let (t, far) = nearest(p, a, b);
                // Its end, if that is as good.
                let t = [0.0, 1.0]
                    .into_iter()
                    .find(|e| (a + (b - a) * *e - p).length() < REACH)
                    .filter(|_| handicap > 0.0)
                    .unwrap_or(t);
                if far < REACH && best.is_none_or(|b| far + handicap < b.0) {
                    best = Some((far + handicap, a + (b - a) * t));
                }
            };
            for rim in rims {
                (0..rim.len()).for_each(|i| see(rim[i], rim[(i + 1) % rim.len()], 0.0));
            }
            for (k, other) in cuts.iter().enumerate() {
                let n = other.len();
                if k != c {
                    other.windows(2).for_each(|w| see(w[0], w[1], REACH));
                } else if n > 3 {
                    // Its own other end closes it.
                    let q = other[if first { n - 1 } else { 0 }];
                    see(q, q, REACH);
                }
            }
            if let Some((_, q)) = best {
                cuts[c][end] = q;
            }
        }
    }
}

/// Where lines meet: for each line the shares of it at which another one crosses or ends.
fn meetings(lines: &[(DVec2, DVec2)]) -> Vec<Vec<(f64, DVec2)>> {
    let mut at: Vec<Vec<(f64, DVec2)>> = vec![Vec::new(); lines.len()];
    let x = |i: usize| {
        (
            lines[i].0.x.min(lines[i].1.x),
            lines[i].0.x.max(lines[i].1.x),
        )
    };
    let y = |i: usize| {
        (
            lines[i].0.y.min(lines[i].1.y),
            lines[i].0.y.max(lines[i].1.y),
        )
    };
    let mut order: Vec<usize> = (0..lines.len()).collect();
    order.sort_by(|a, b| x(*a).0.total_cmp(&x(*b).0));
    let mut open: Vec<usize> = Vec::new();
    for i in order {
        open.retain(|k| x(*k).1 >= x(i).0 - SAME);
        for &k in &open {
            if y(i).0 > y(k).1 + SAME || y(k).0 > y(i).1 + SAME {
                continue;
            }
            // The one that came first says where the crossing is, so that borders stay straight.
            let (i, k) = (i.min(k), i.max(k));
            let ((a, b), (c, d)) = (lines[i], lines[k]);
            let mut touch = false;
            for (line, other) in [(i, k), (k, i)] {
                let (p, q) = lines[line];
                for end in [lines[other].0, lines[other].1] {
                    let (t, far) = nearest(end, p, q);
                    if far <= SAME {
                        touch = true;
                        at[line].push((t, end));
                    }
                }
            }
            let det = cross(b - a, d - c);
            if touch || det == 0.0 {
                continue;
            }
            let (t, u) = (cross(c - a, d - c) / det, cross(c - a, b - a) / det);
            if (0.0..=1.0).contains(&t) && (0.0..=1.0).contains(&u) {
                let p = a + (b - a) * t;
                at[i].push((t, p));
                at[k].push((u, p));
            }
        }
        open.push(i);
    }
    at
}

impl NurbsSurface {
    /// Whether the surface closes in `u` and in `v`, so that two of its edges are one seam.
    pub fn closed_directions(&self) -> [bool; 2] {
        let (u, v) = (self.domain_u(), self.domain_v());
        let extent = {
            let b = self.bounding_box();
            (b.max() - b.min()).length()
        };
        let share = |d: (f64, f64), k: i32| d.0 + (d.1 - d.0) * f64::from(k) / 12.0;
        let gap_u = |k| {
            let y = share(v, k);
            (self.evaluate(u.0, y).point - self.evaluate(u.1, y).point).length()
        };
        let gap_v = |k| {
            let x = share(u, k);
            (self.evaluate(x, v.0).point - self.evaluate(x, v.1).point).length()
        };
        [
            (0..=12).all(|k| gap_u(k) < 1e-7 * extent),
            (0..=12).all(|k| gap_v(k) < 1e-7 * extent),
        ]
    }

    /// Where a short step from `a` to `b` goes over a seam: the point before it and the one
    /// after it.
    pub fn over_seam(&self, closed: [bool; 2], a: DVec2, b: DVec2) -> Option<(DVec2, DVec2)> {
        let (u, v) = (self.domain_u(), self.domain_v());
        if closed[0] && (b.x - a.x).abs() > 0.5 * (u.1 - u.0) {
            let (out, back) = if a.x > b.x { (u.1, u.0) } else { (u.0, u.1) };
            let (before, after) = ((out - a.x).abs(), (b.x - back).abs());
            let y = a.y + (b.y - a.y) * before / (before + after).max(1e-300);
            return Some((DVec2::new(out, y), DVec2::new(back, y)));
        }
        if closed[1] && (b.y - a.y).abs() > 0.5 * (v.1 - v.0) {
            let (out, back) = if a.y > b.y { (v.1, v.0) } else { (v.0, v.1) };
            let (before, after) = ((out - a.y).abs(), (b.y - back).abs());
            let x = a.x + (b.x - a.x) * before / (before + after).max(1e-300);
            return Some((DVec2::new(x, out), DVec2::new(x, back)));
        }
        None
    }
}

impl TrimmedNurbsSurface {
    /// Divides the face along curves given by points in its parameter plane. They may cross each
    /// other and the border, and what ends inside the face without meeting another one does not
    /// count. On a closed surface they stop at the seam, and the pieces go on beyond it.
    pub fn divide(&self, cuts: &[Vec<DVec2>]) -> DividedFace {
        let (u, v) = (self.surface.domain_u(), self.surface.domain_v());
        let low = DVec2::new(u.0, v.0);
        let size = DVec2::new(u.1 - u.0, v.1 - v.0);
        let unit = |p: &DVec2| DVec2::new((p.x - low.x) / size.x, (p.y - low.y) / size.y);
        let rims: Vec<Vec<DVec2>> = (self.loops())
            .map(|l| l.points_uv.iter().map(unit).collect())
            .collect();
        let mut cuts: Vec<Vec<DVec2>> = (cuts.iter())
            .map(|c| {
                c.iter()
                    .filter(|p| p.x.is_finite() && p.y.is_finite())
                    .map(unit)
                    .collect()
            })
            .collect();
        reach_out(&rims, &mut cuts);

        let mut lines: Vec<(DVec2, DVec2)> = Vec::new();
        for rim in &rims {
            lines.extend((0..rim.len()).map(|i| (rim[i], rim[(i + 1) % rim.len()])));
        }
        for cut in &cuts {
            lines.extend(cut.windows(2).map(|w| (w[0], w[1])));
        }
        let mut points = Points::default();
        for (a, b) in &lines {
            points.add(*a);
            points.add(*b);
        }
        let mut edges: Vec<(usize, usize)> = Vec::new();
        for ((a, b), mut on) in lines.iter().zip(meetings(&lines)) {
            on.sort_by(|a, b| a.0.total_cmp(&b.0));
            let mut from = points.add(*a);
            for p in on.into_iter().map(|(_, p)| p).chain([*b]) {
                let to = points.add(p);
                if to != from {
                    edges.push((from.min(to), from.max(to)));
                    from = to;
                }
            }
        }
        edges.sort_unstable();
        edges.dedup();

        // Without what leads nowhere, and without lines that have the same area on both sides.
        let mut divided = loop {
            loop {
                let mut ends = vec![0; points.at.len()];
                for (a, b) in &edges {
                    ends[*a] += 1;
                    ends[*b] += 1;
                }
                let before = edges.len();
                edges.retain(|(a, b)| ends[*a] > 1 && ends[*b] > 1);
                if edges.len() == before {
                    break;
                }
            }
            let halves: Vec<Half> = (edges.iter())
                .flat_map(|(a, b)| [(*a, *b), (*b, *a)])
                .map(|(from, to)| Half {
                    from,
                    to,
                    cell: None,
                })
                .collect();
            let walks = walks(&points.at, &halves, &vec![true; halves.len()]);
            let mut of = vec![0; halves.len()];
            for (w, walk) in walks.iter().enumerate() {
                walk.iter().for_each(|h| of[*h] = w);
            }
            let before = edges.len();
            let mut k = 0;
            edges.retain(|_| {
                k += 2;
                of[k - 2] != of[k - 1]
            });
            if edges.len() == before {
                break self.cells(low, size, points, halves, &walks);
            }
        };
        divided.join_at_seams();
        divided
    }

    /// Finds the cells from the walks around them.
    fn cells(
        &self,
        low: DVec2,
        size: DVec2,
        points: Points,
        mut halves: Vec<Half>,
        walks: &[Vec<usize>],
    ) -> DividedFace {
        let ring = |l: &Vec<usize>| -> Vec<DVec2> { l.iter().map(|p| points.at[*p]).collect() };
        // Walks around a cell go to the left, those around a group of lines to the right.
        let (mut outlines, mut outsides) = (Vec::new(), Vec::new());
        for walk in walks {
            let loops: Vec<Vec<DVec2>> = simple_loops(&halves, walk).iter().map(ring).collect();
            let total: f64 = loops.iter().map(|l| area(l)).sum();
            if total > 0.0 {
                outlines.push((walk, loops));
            } else {
                outsides.push((walk, loops));
            }
        }
        let mut shapes: Vec<(Vec<DVec2>, Vec<Vec<DVec2>>)> = Vec::new();
        for (walk, loops) in outlines {
            let (outer, holes): (Vec<_>, Vec<_>) = loops.into_iter().partition(|l| area(l) > 0.0);
            let Some(outer) = outer.into_iter().max_by(|a, b| area(a).total_cmp(&area(b))) else {
                continue;
            };
            walk.iter()
                .for_each(|h| halves[*h].cell = Some(shapes.len()));
            shapes.push((outer, holes));
        }
        for (walk, loops) in outsides {
            let all: f64 = loops.iter().map(|l| -area(l)).sum();
            let inside = (loops.first()).and_then(|l| {
                let mut l = l.clone();
                l.reverse();
                middle(&l, &[])
            });
            let Some((inside, _)) = inside else { continue };
            let around = (0..shapes.len())
                .filter(|c| {
                    let (outer, holes) = &shapes[*c];
                    area(outer) > all * (1.0 + 1e-9)
                        && is_inside(inside, outer)
                        && !holes.iter().any(|h| is_inside(inside, h))
                })
                .min_by(|a, b| area(&shapes[*a].0).total_cmp(&area(&shapes[*b].0)));
            if let Some(c) = around {
                walk.iter().for_each(|h| halves[*h].cell = Some(c));
                shapes[c].1.extend(loops);
            }
        }
        // Only those on the face count.
        let mut number = vec![None; shapes.len()];
        let mut cells = Vec::new();
        for (c, (outer, holes)) in shapes.into_iter().enumerate() {
            let all = area(&outer) + holes.iter().map(|h| area(h)).sum::<f64>();
            let around: f64 = std::iter::once(&outer)
                .chain(&holes)
                .flat_map(|l| (0..l.len()).map(move |i| (l[(i + 1) % l.len()] - l[i]).length()))
                .sum();
            let Some((inside, _)) = middle(&outer, &holes) else {
                continue;
            };
            let on_face = self.contains_uv(low.x + inside.x * size.x, low.y + inside.y * size.y);
            if on_face && all > SLIVER * around {
                number[c] = Some(cells.len());
                let piece = cells.len();
                cells.push(Cell {
                    outer,
                    holes,
                    inside,
                    piece,
                });
            }
        }
        for h in &mut halves {
            h.cell = h.cell.and_then(|c| number[c]);
        }
        DividedFace {
            face: self.clone(),
            low,
            size,
            points,
            halves,
            pieces: cells.len(),
            cells,
        }
    }
}

impl DividedFace {
    /// What lies on both sides of the seam of a closed surface is one piece.
    fn join_at_seams(&mut self) {
        let closed = self.face.surface.closed_directions();
        let mut group: Vec<usize> = (0..self.cells.len()).collect();
        for across_u in [true, false] {
            if !closed[usize::from(!across_u)] {
                continue;
            }
            // The cells along each of the two edges, from and to.
            let along = |edge: f64| -> Vec<(f64, f64, usize)> {
                let split = |p: DVec2| if across_u { (p.x, p.y) } else { (p.y, p.x) };
                (self.halves.iter())
                    .filter_map(|h| {
                        let (a, b) = (split(self.points.at[h.from]), split(self.points.at[h.to]));
                        let on = (a.0 - edge).abs() < 2.0 * SAME && (b.0 - edge).abs() < 2.0 * SAME;
                        on.then(|| Some((a.1.min(b.1), a.1.max(b.1), h.cell?)))?
                    })
                    .collect()
            };
            let others = along(1.0);
            for (a, b, c) in along(0.0) {
                for (from, to, d) in &others {
                    if b.min(*to) - a.max(*from) > 1e-4 {
                        let (keep, gone) = (group[c], group[*d]);
                        group
                            .iter_mut()
                            .filter(|g| **g == gone)
                            .for_each(|g| *g = keep);
                    }
                }
            }
        }
        let mut names: Vec<usize> = group.clone();
        names.sort_unstable();
        names.dedup();
        self.pieces = names.len();
        for (cell, g) in self.cells.iter_mut().zip(group) {
            cell.piece = names.partition_point(|n| *n < g);
        }
    }

    /// How many pieces there are. One if nothing divides the face.
    pub fn len(&self) -> usize {
        self.pieces
    }

    pub fn is_empty(&self) -> bool {
        self.pieces == 0
    }

    /// The pieces with their distances from a point of the parameter plane, as shares of its size.
    /// The one that the point lies in is at 0.
    pub fn distances(&self, uv: DVec2) -> Vec<f64> {
        let p = DVec2::new(
            (uv.x - self.low.x) / self.size.x,
            (uv.y - self.low.y) / self.size.y,
        );
        let mut off = vec![f64::MAX; self.pieces];
        for Cell {
            outer,
            holes,
            piece,
            ..
        } in &self.cells
        {
            let far = if is_inside(p, outer) && !holes.iter().any(|h| is_inside(p, h)) {
                0.0
            } else {
                std::iter::once(outer)
                    .chain(holes)
                    .flat_map(|l| {
                        (0..l.len()).map(move |i| nearest(p, l[i], l[(i + 1) % l.len()]).1)
                    })
                    .fold(f64::MAX, f64::min)
            };
            off[*piece] = off[*piece].min(far);
        }
        off
    }

    /// The piece at a point of the parameter plane, or the nearest one.
    pub fn piece_at(&self, uv: DVec2) -> Option<usize> {
        let off = self.distances(uv);
        (0..off.len()).min_by(|a, b| off[*a].total_cmp(&off[*b]))
    }

    /// The pieces to the left and to the right of a line between two points, at its middle. `None`
    /// beside the face.
    pub fn beside(&self, a: DVec2, b: DVec2) -> [Option<usize>; 2] {
        let way = DVec2::new((b.x - a.x) / self.size.x, (b.y - a.y) / self.size.y);
        let length = way.length();
        let m = (a + b) * 0.5;
        [1.0, -1.0].map(|side| {
            let s = side * 1e-4 / length.max(1e-300);
            let q = DVec2::new(m.x - way.y * s * self.size.x, m.y + way.x * s * self.size.y);
            self.distances(q).iter().position(|off| *off == 0.0)
        })
    }

    /// A point of the parameter plane well inside a piece.
    pub fn point_in(&self, piece: usize) -> Option<DVec2> {
        let size = |c: &&Cell| area(&c.outer);
        let cells = self.cells.iter().filter(|c| c.piece == piece);
        let p = cells.max_by(|a, b| size(a).total_cmp(&size(b)))?.inside;
        Some(DVec2::new(
            self.low.x + p.x * self.size.x,
            self.low.y + p.y * self.size.y,
        ))
    }

    /// Faces of the pieces for which `keep` says so. No border is left between two of them.
    pub fn faces(
        &self,
        keep: impl Fn(usize) -> bool,
    ) -> Result<Vec<TrimmedNurbsSurface>, GeomError> {
        if (0..self.pieces).all(&keep) {
            return Ok(vec![self.face.clone()]);
        }
        self.faces_of(&|c| keep(c.piece))
    }

    /// Faces of the areas between the cuts for which `keep` says so at a point well inside.
    pub fn faces_where(
        &self,
        keep: impl Fn(DVec2) -> bool,
    ) -> Result<Vec<TrimmedNurbsSurface>, GeomError> {
        self.faces_of(&|c| {
            keep(DVec2::new(
                self.low.x + c.inside.x * self.size.x,
                self.low.y + c.inside.y * self.size.y,
            ))
        })
    }

    fn faces_of(
        &self,
        keep: &dyn Fn(&Cell) -> bool,
    ) -> Result<Vec<TrimmedNurbsSurface>, GeomError> {
        let kept: Vec<bool> = self.cells.iter().map(keep).collect();
        let kept = |h: &Half| h.cell.is_some_and(|c| kept[c]);
        let chosen: Vec<bool> = (0..self.halves.len())
            .map(|h| kept(&self.halves[h]) && !kept(&self.halves[h ^ 1]))
            .collect();
        let mut loops = Vec::new();
        for walk in walks(&self.points.at, &self.halves, &chosen) {
            for l in simple_loops(&self.halves, &walk) {
                loops.push(l.iter().map(|p| self.points.at[*p]).collect::<Vec<_>>());
            }
        }
        let (u, v) = (self.face.surface.domain_u(), self.face.surface.domain_v());
        let back = |l: Vec<DVec2>, outer: bool| {
            let real = |p: &DVec2| {
                DVec2::new(
                    (self.low.x + p.x * self.size.x).clamp(u.0, u.1),
                    (self.low.y + p.y * self.size.y).clamp(v.0, v.1),
                )
            };
            TrimLoop2D::new(l.iter().map(real).collect(), outer)
        };
        let mut out = Vec::new();
        for (outer, holes) in nested(loops) {
            let holes: Result<Vec<_>, _> = holes.into_iter().map(|h| back(h, false)).collect();
            out.push(TrimmedNurbsSurface::with_trim_loops(
                self.face.surface.clone(),
                back(outer, true)?,
                holes?,
            )?);
        }
        Ok(out)
    }
}

#[cfg(test)]
mod tests {
    use kernel_math::DVec3;

    use super::*;
    use crate::curves::nurbs::NurbsCurve;
    use crate::frame::Axis3;
    use crate::surfaces::extrude::extrude_curve_to_nurbs;

    fn p(x: f64, y: f64) -> DVec2 {
        DVec2::new(x, y)
    }

    fn sheet() -> TrimmedNurbsSurface {
        let grid = [(0.0, 0.0), (0.0, 1.0), (2.0, 0.0), (2.0, 1.0)];
        let points: Vec<DVec3> = grid.iter().map(|(x, y)| DVec3::new(*x, *y, 0.0)).collect();
        let knots = |end| vec![0.0, 0.0, end, end];
        let s = NurbsSurface::new(1, 1, knots(2.0), knots(1.0), 2, 2, &points, &[1.0; 4]);
        TrimmedNurbsSurface::untrimmed(s.unwrap())
    }

    fn circle(x: f64, y: f64, r: f64) -> Vec<DVec2> {
        let at = |k: i32| f64::from(k % 60) * std::f64::consts::TAU / 60.0;
        (0..=60)
            .map(|k| p(x + r * at(k).cos(), y + r * at(k).sin()))
            .collect()
    }

    /// The area in the parameter plane.
    fn size(faces: &[TrimmedNurbsSurface]) -> f64 {
        faces
            .iter()
            .flat_map(|f| f.loops())
            .map(TrimLoop2D::signed_area)
            .sum()
    }

    #[test]
    fn a_cut_across_makes_two_pieces_and_one_that_ends_inside_none() {
        // It goes past the border on one side and stops just short of it on the other.
        let d = sheet().divide(&[vec![p(0.5, -0.2), p(0.5, 0.5), p(0.5, 0.99995)]]);
        assert_eq!(d.len(), 2);
        let left = d.piece_at(p(0.1, 0.5)).unwrap();
        let rest = d.faces(|k| k != left).unwrap();
        assert_eq!(rest.len(), 1);
        assert!((size(&rest) - 1.5).abs() < 1e-9);
        assert!(!rest[0].contains_uv(0.3, 0.5) && rest[0].contains_uv(0.7, 0.5));
        assert_eq!(d.piece_at(d.point_in(left).unwrap()), Some(left));

        assert_eq!(sheet().divide(&[vec![p(0.5, -0.2), p(0.5, 0.9)]]).len(), 1);
        assert_eq!(sheet().divide(&[]).len(), 1);
        // Along the border it cuts nothing off.
        assert_eq!(sheet().divide(&[vec![p(0.0, -1.0), p(0.0, 2.0)]]).len(), 1);
    }

    #[test]
    fn pieces_that_stay_grow_together_again() {
        let cuts = [
            vec![p(0.5, 0.0), p(0.5, 1.0)],
            vec![p(0.0, 0.5), p(2.0, 0.5)],
        ];
        let d = sheet().divide(&cuts);
        assert_eq!(d.len(), 4);
        let gone = d.piece_at(p(0.1, 0.1)).unwrap();
        let rest = d.faces(|k| k != gone).unwrap();
        assert_eq!((rest.len(), rest[0].inner_loops.len()), (1, 0));
        assert!((size(&rest) - 1.75).abs() < 1e-9);
        // Two that only meet at a corner stay two.
        let other = d.piece_at(p(1.5, 0.9)).unwrap();
        let ends = d.faces(|k| k == gone || k == other).unwrap();
        assert_eq!(ends.len(), 2);
    }

    #[test]
    fn rings_become_holes_and_can_be_cut_again() {
        let d = sheet().divide(&[circle(1.0, 0.5, 0.3), circle(1.0, 0.5, 0.1)]);
        assert_eq!(d.len(), 3);
        let ring = d.piece_at(p(1.2, 0.5)).unwrap();
        let rest = d.faces(|k| k != ring).unwrap();
        assert_eq!(rest.len(), 2);
        let only = d.faces(|k| k == ring).unwrap();
        assert_eq!((only.len(), only[0].inner_loops.len()), (1, 1));
        assert!((size(&rest) + size(&only) - 2.0).abs() < 1e-9);
        // Straight through the ring: two halves.
        let halves = only[0].divide(&[vec![p(0.0, 0.5), p(2.0, 0.5)]]);
        assert_eq!(halves.len(), 2);
        let up = halves.piece_at(p(1.0, 0.7)).unwrap();
        let half = halves.faces(|k| k == up).unwrap();
        assert_eq!((half.len(), half[0].inner_loops.len()), (1, 0));
        assert!((size(&half) - 0.5 * size(&only)).abs() < 1e-9);
    }

    #[test]
    fn cuts_that_cross_each_other_and_a_hole() {
        let hole = sheet().divide(&[circle(1.0, 0.5, 0.2)]);
        let inner = hole.piece_at(p(1.0, 0.5)).unwrap();
        let face = hole.faces(|k| k != inner).unwrap().remove(0);
        // Two circles that overlap: one piece is a lens, and the hole touches both.
        let d = face.divide(&[circle(0.8, 0.5, 0.3), circle(1.2, 0.5, 0.3)]);
        let all: f64 = (0..d.len())
            .map(|k| size(&d.faces(|j| j == k).unwrap()))
            .sum();
        assert!((all - size(&[face])).abs() < 1e-9, "{all}");
        assert!(d.len() >= 3);
    }

    #[test]
    fn a_ring_around_a_closed_surface_has_no_end_at_the_seam() {
        let frame = Axis3 {
            origin: DVec3::ZERO,
            x_axis: DVec3::X,
            y_axis: DVec3::Y,
            z_axis: DVec3::Z,
        };
        let c = NurbsCurve::circle(frame, 1.0).unwrap();
        let tube = extrude_curve_to_nurbs(&c, DVec3::Z, 2.0).unwrap();
        let (u, face) = (
            tube.domain_u(),
            TrimmedNurbsSurface::untrimmed(tube.clone()),
        );
        let far = |t: f64| u.0 + (u.1 - u.0) * t;
        // A window across the seam.
        let d = face.divide(&[
            vec![
                p(far(0.0), 0.3),
                p(far(0.1), 0.3),
                p(far(0.1), 0.6),
                p(far(0.0), 0.6),
            ],
            vec![
                p(far(1.0), 0.3),
                p(far(0.9), 0.3),
                p(far(0.9), 0.6),
                p(far(1.0), 0.6),
            ],
        ]);
        assert_eq!(d.len(), 2);
        assert_eq!(d.piece_at(p(far(0.05), 0.5)), d.piece_at(p(far(0.95), 0.5)));
        let window = d.piece_at(p(far(0.05), 0.5)).unwrap();
        assert_eq!(d.faces(|k| k == window).unwrap().len(), 2);
        assert_eq!(d.faces(|k| k != window).unwrap().len(), 1);
    }
}
