//! Surfaces as the graphics card gets them: not as triangles, but as the exact surface.
//!
//! Each surface is cut into cells, along the knots of a NURBS surface, so that each one is a piece
//! of a single polynomial. In every frame the card lays a grid over the cells, as fine as their
//! size on the screen asks for, and works out the points, the normals and the trims of each pixel
//! from the surface itself. So there are no facets, however close one looks.

use kernel_geom::{NurbsSurface, ParametricSurface, TrimmedNurbsSurface};
use kernel_math::{DVec2, DVec3};

use crate::objects::display::{DisplayCache, MULTI_SIDED_RINGS};
use crate::objects::kind::BodyKind;
use crate::view::matrix::Mat4;

/// The highest degree the shader can do. Anything above is drawn with triangles.
pub const MAX_DEGREE: usize = 12;

/// The finest grid in a cell has `1 << MAX_LEVEL` steps on a side.
pub const MAX_LEVEL: u32 = 7;

/// How far the grid may be from the surface, in pixels.
const TOLERANCE_PX: f32 = 0.2;

/// Samples along the sides of a cell, to see how much they bend.
const SAMPLES: usize = 8;

/// A line across a cell.
#[derive(Debug, Clone, Copy, Default)]
struct Bend {
    mid: [f32; 3],
    /// Everything of it is this near to `mid`.
    radius: f32,
    /// The distance between it and a straight line, at most.
    error: f32,
}

#[derive(Debug, Clone)]
pub struct Cell {
    /// The sides at v=0, v=1, u=0, u=1, and the inside.
    bends: [Bend; 5],
}

/// The surfaces of a body, ready for the graphics card.
#[derive(Debug, Clone, Default)]
pub struct ExactSurfaces {
    /// Control points.
    pub points: Vec<[f32; 4]>,
    /// Trims, in the coordinates of their cell.
    pub trims: Vec<[f32; 4]>,
    /// The cells as the shader reads them.
    pub cells: Vec<[u32; 16]>,
    pub shapes: Vec<Cell>,
    /// Lines on the surfaces along their parameters.
    pub wires: Vec<[DVec3; 2]>,
    /// How many triangles at the end of the mesh are still needed.
    pub rest: usize,
}

fn f3(p: DVec3) -> [f32; 3] {
    [p.x as f32, p.y as f32, p.z as f32]
}

fn bend(at: impl Fn(f64) -> DVec3) -> Bend {
    let p: [DVec3; SAMPLES + 1] = std::array::from_fn(|k| at(k as f64 / SAMPLES as f64));
    let (a, b) = (p[0], p[SAMPLES]);
    let mid = p[SAMPLES / 2];
    let (mut error, mut radius) = (0.0f64, 0.0f64);
    for (k, q) in p.iter().enumerate() {
        let straight = a + (b - a) * (k as f64 / SAMPLES as f64);
        error = error.max((*q - straight).length());
        radius = radius.max((*q - mid).length());
    }
    // The steepest bend counts as if all of it was like that.
    for w in p.windows(3) {
        let second = (w[0] - w[1] * 2.0 + w[2]).length();
        error = error.max(second * (SAMPLES * SAMPLES) as f64 / 8.0);
    }
    Bend {
        mid: f3(mid),
        radius: radius as f32,
        error: error as f32,
    }
}

/// The part of a line inside of the unit square, a little smaller so that lines on its sides, which
/// separate nothing inside, do not count.
fn crosses_cell(a: DVec2, b: DVec2) -> bool {
    const IN: f64 = 1e-5;
    let d = b - a;
    let (mut t0, mut t1) = (0.0f64, 1.0f64);
    for (p, d) in [(a.x, d.x), (a.y, d.y)] {
        if d.abs() < 1e-15 {
            if p <= IN || p >= 1.0 - IN {
                return false;
            }
            continue;
        }
        let (s, e) = ((IN - p) / d, (1.0 - IN - p) / d);
        t0 = t0.max(s.min(e));
        t1 = t1.min(s.max(e));
    }
    t0 < t1
}

fn distance(p: DVec2, a: DVec2, b: DVec2) -> f64 {
    let d = b - a;
    let t = if d.length_squared() > 0.0 {
        ((p - a).dot(d) / d.length_squared()).clamp(0.0, 1.0)
    } else {
        0.0
    };
    (a + d * t - p).length()
}

/// Whether a point is inside of loops given by their lines.
fn inside(p: DVec2, lines: &[[DVec2; 2]]) -> bool {
    let crossed = |[a, b]: &[DVec2; 2]| {
        (a.y > p.y) != (b.y > p.y) && p.x < a.x + (b.x - a.x) * (p.y - a.y) / (b.y - a.y)
    };
    lines.iter().filter(|l| crossed(l)).count() % 2 == 1
}

/// Splits each step of `at` in `n`.
fn refine(at: &[f64], n: usize) -> Vec<f64> {
    let mut out = vec![at[0]];
    for w in at.windows(2) {
        out.extend((1..n).map(|k| w[0] + (w[1] - w[0]) * k as f64 / n as f64));
        out.push(w[1]);
    }
    out
}

/// The different knots between `lo` and `hi`, with these.
fn stops(knots: &[f64], lo: f64, hi: f64) -> Vec<f64> {
    let least = (hi - lo) * 1e-9;
    let mut out = vec![lo];
    for &k in knots {
        if k > out[out.len() - 1] + least && k < hi - least {
            out.push(k);
        }
    }
    out.push(hi);
    out
}

/// What a cell is a part of.
struct Piece {
    points: u32,
    degrees: [usize; 2],
    /// Where the parameters of the piece start, and how long they are.
    from: [f64; 2],
    size: [f64; 2],
}

impl ExactSurfaces {
    /// The exact surfaces of a body, or `None` if it has none. `cache` is what it has as triangles.
    pub fn of(kind: &BodyKind, cache: &DisplayCache) -> Option<Self> {
        let mut out = Self::default();
        match kind {
            BodyKind::Surfaces { .. }
            | BodyKind::BezierGroup { .. }
            | BodyKind::MultiSided { .. } => {
                let tolerance = tolerance(cache.aabb_min, cache.aabb_max);
                for f in &kind.faces() {
                    out.add_face(f, tolerance)?;
                }
                if let BodyKind::MultiSided { patch, .. } = kind {
                    out.rest = patch.ribbons().len() * MULTI_SIDED_RINGS.pow(2);
                }
            }
            // The region in a closed flat curve.
            BodyKind::Curve3D { closed: true, .. } if !cache.positions.is_empty() => {
                let (at, normal) = (cache.positions[0], cache.normals[0]);
                let side = if normal.x.abs() < 0.9 {
                    DVec3::X
                } else {
                    DVec3::Y
                };
                let x = side.cross(normal).normalize();
                let y = normal.cross(x);
                let on = |p: DVec3| DVec2::new((p - at).dot(x), (p - at).dot(y));
                let lines: Vec<_> = cache
                    .edge_lines
                    .iter()
                    .map(|[a, b]| [on(*a), on(*b)])
                    .filter(|[a, b]| a != b)
                    .collect();
                let (mut lo, mut hi) =
                    (DVec2::splat(f64::INFINITY), DVec2::splat(f64::NEG_INFINITY));
                for p in lines.iter().flatten() {
                    (lo, hi) = (lo.min(*p), hi.max(*p));
                }
                let corner = |u: f64, v: f64| at + x * u + y * v;
                let corners = [
                    corner(lo.x, lo.y),
                    corner(lo.x, hi.y),
                    corner(hi.x, lo.y),
                    corner(hi.x, hi.y),
                ];
                let (us, vs) = (vec![lo.x, lo.x, hi.x, hi.x], vec![lo.y, lo.y, hi.y, hi.y]);
                out.add_nurbs(
                    &NurbsSurface::new(1, 1, us, vs, 2, 2, &corners, &[1.0; 4]).ok()?,
                    &lines,
                )?;
            }
            _ => return None,
        }
        (!out.cells.is_empty()).then_some(out)
    }

    fn add_face(&mut self, face: &TrimmedNurbsSurface, tolerance: f64) -> Option<()> {
        let mut lines = Vec::new();
        if !face.is_whole() {
            for l in face.loops() {
                let mut p = l.points_uv.clone();
                p.extend(l.points_uv.first());
                let p = smooth_trim(&face.surface, &p, tolerance);
                lines.extend(p.windows(2).map(|w| [w[0], w[1]]).filter(|[a, b]| a != b));
            }
        }
        self.add_nurbs(&face.surface, &lines)
    }

    fn add_nurbs(&mut self, s: &NurbsSurface, lines: &[[DVec2; 2]]) -> Option<()> {
        let (p, q) = (s.deg_u(), s.deg_v());
        if p > MAX_DEGREE || q > MAX_DEGREE {
            return None;
        }
        let ((u0, u1), (v0, v1)) = (s.domain_u(), s.domain_v());
        let (us, vs) = (stops(s.knots_u(), u0, u1), stops(s.knots_v(), v0, v1));
        let first = self.points.len() as u32;
        for u in us.windows(2) {
            let strip = s.sub_patch(u[0], u[1], v0, v1);
            for v in vs.windows(2) {
                let piece = strip.sub_patch(u[0], u[1], v[0], v[1]);
                if piece.nu() != p + 1 || piece.nv() != q + 1 {
                    return None;
                }
                let all = piece.control_points_hom().iter();
                self.points
                    .extend(all.map(|h| [h.x as f32, h.y as f32, h.z as f32, h.w as f32]));
            }
        }
        let size = ((p + 1) * (q + 1)) as u32;
        let (wide, at) = (vs.len() - 1, (us.clone(), vs.clone()));
        let piece = move |i: usize, j: usize| Piece {
            points: first + size * (i * wide + j) as u32,
            degrees: [p, q],
            from: [at.0[i], at.1[j]],
            size: [at.0[i + 1] - at.0[i], at.1[j + 1] - at.1[j]],
        };
        self.add_cells([us, vs], piece, |u, v| s.evaluate(u, v).point, lines);
        Some(())
    }

    /// Adds the cells of a grid of pieces.
    fn add_cells(
        &mut self,
        grid: [Vec<f64>; 2],
        piece: impl Fn(usize, usize) -> Piece,
        at: impl Fn(f64, f64) -> DVec3,
        lines: &[[DVec2; 2]],
    ) {
        let ends = grid.each_ref().map(|g| (g[0], g[g.len() - 1]));
        let on_sides = |[a, b]: &[DVec2; 2]| {
            let [(u0, u1), (v0, v1)] = ends;
            let size = DVec2::new(u1 - u0, v1 - v0);
            let rel = |p: &DVec2| DVec2::new((p.x - u0) / size.x, (p.y - v0) / size.y);
            !crosses_cell(rel(a), rel(b))
        };
        // Cells with trims are kept small, so that a pixel has to look at a few lines only.
        let split = grid.each_ref().map(|g| {
            if lines.iter().all(on_sides) {
                1
            } else {
                24usize.div_ceil(g.len() - 1).max(1)
            }
        });
        let fine = [refine(&grid[0], split[0]), refine(&grid[1], split[1])];
        let counts = [fine[0].len() - 1, fine[1].len() - 1];
        let mut trims: Vec<Vec<u32>> = vec![Vec::new(); counts[0] * counts[1]];
        let to_cell = |p: DVec2, i: usize, j: usize| {
            DVec2::new(
                (p.x - fine[0][i]) / (fine[0][i + 1] - fine[0][i]),
                (p.y - fine[1][j]) / (fine[1][j + 1] - fine[1][j]),
            )
        };
        for (k, &[a, b]) in lines.iter().enumerate() {
            let range = |g: &[f64], a: f64, b: f64| {
                let (lo, hi) = (a.min(b), a.max(b));
                let first = g.partition_point(|x| *x < lo).saturating_sub(1);
                first..g.partition_point(|x| *x <= hi).min(g.len() - 1)
            };
            for i in range(&fine[0], a.x, b.x) {
                for j in range(&fine[1], a.y, b.y) {
                    if crosses_cell(to_cell(a, i, j), to_cell(b, i, j)) {
                        trims[i * counts[1] + j].push(k as u32);
                    }
                }
            }
        }
        self.add_wires(&grid, &at, lines);
        for i in 0..counts[0] {
            for j in 0..counts[1] {
                let (u, v) = ([fine[0][i], fine[0][i + 1]], [fine[1][j], fine[1][j + 1]]);
                let local: Vec<[DVec2; 2]> = trims[i * counts[1] + j]
                    .iter()
                    .map(|k| lines[*k as usize].map(|p| to_cell(p, i, j)))
                    .collect();
                // A point away from the trims, from where the pixels count how many they cross.
                let clear = |p: &DVec2| {
                    local
                        .iter()
                        .map(|l| distance(*p, l[0], l[1]))
                        .fold(f64::INFINITY, f64::min)
                };
                let known = [
                    [0.47, 0.53],
                    [0.13, 0.21],
                    [0.83, 0.17],
                    [0.19, 0.87],
                    [0.79, 0.81],
                ]
                .map(|[x, y]| DVec2::new(x, y))
                .into_iter()
                .max_by(|a, b| clear(a).total_cmp(&clear(b)))
                .unwrap_or(DVec2::splat(0.5));
                let global = DVec2::new(
                    u[0] + (u[1] - u[0]) * known.x,
                    v[0] + (v[1] - v[0]) * known.y,
                );
                let is_in = lines.is_empty() || inside(global, lines);
                if !is_in && local.is_empty() {
                    continue;
                }
                let first = self.trims.len() as u32;
                self.trims.extend(
                    local
                        .iter()
                        .map(|[a, b]| [a.x as f32, a.y as f32, b.x as f32, b.y as f32]),
                );
                let p = piece(i / split[0], j / split[1]);
                let rect = [
                    (u[0] - p.from[0]) / p.size[0],
                    (v[0] - p.from[1]) / p.size[1],
                    (u[1] - p.from[0]) / p.size[0],
                    (v[1] - p.from[1]) / p.size[1],
                ]
                .map(|c| (c as f32).to_bits());
                self.cells.push([
                    rect[0],
                    rect[1],
                    rect[2],
                    rect[3],
                    0,
                    p.points,
                    p.degrees[0] as u32,
                    p.degrees[1] as u32,
                    first,
                    local.len() as u32,
                    u32::from(is_in),
                    0,
                    (known.x as f32).to_bits(),
                    (known.y as f32).to_bits(),
                    0,
                    0,
                ]);
                let on = |s: f64, t: f64| at(u[0] + (u[1] - u[0]) * s, v[0] + (v[1] - v[0]) * t);
                let mut middle = bend(|t| on(t, 0.5));
                let across = [
                    bend(|t| on(0.5, t)),
                    bend(|t| on(t, t)),
                    bend(|t| on(t, 1.0 - t)),
                ];
                for b in across {
                    middle.error = middle.error.max(b.error);
                    middle.radius = middle.radius.max(b.radius);
                }
                let sides = [
                    bend(|t| on(t, 0.0)),
                    bend(|t| on(t, 1.0)),
                    bend(|t| on(0.0, t)),
                    bend(|t| on(1.0, t)),
                ];
                self.shapes.push(Cell {
                    bends: [sides[0], sides[1], sides[2], sides[3], middle],
                });
            }
        }
    }
}

impl ExactSurfaces {
    fn add_wires(
        &mut self,
        grid: &[Vec<f64>; 2],
        at: impl Fn(f64, f64) -> DVec3,
        lines: &[[DVec2; 2]],
    ) {
        let fine = grid
            .each_ref()
            .map(|g| refine(g, 8usize.div_ceil(g.len() - 1)));
        for (k, stops) in fine.iter().enumerate() {
            let across = &grid[1 - k];
            let (lo, hi) = (across[0], across[across.len() - 1]);
            let uv = |s: f64, t: f64| {
                if k == 0 {
                    DVec2::new(s, t)
                } else {
                    DVec2::new(t, s)
                }
            };
            for &s in &stops[1..stops.len() - 1] {
                let steps = refine(&[lo, hi], 96);
                for w in steps.windows(2) {
                    if lines.is_empty() || inside(uv(s, (w[0] + w[1]) * 0.5), lines) {
                        let (a, b) = (uv(s, w[0]), uv(s, w[1]));
                        self.wires.push([at(a.x, a.y), at(b.x, b.y)]);
                    }
                }
            }
        }
    }
}

/// How far drawn lines may be from an object of this size. It shows from about 100 times closer
/// than where all of the object is on the screen.
pub fn tolerance(lo: DVec3, hi: DVec3) -> f64 {
    ((hi - lo).length() * 5e-6).max(1e-9)
}

/// Trims are stored as points. This gives the smooth line through them, as points that are so near
/// to each other that the straight lines between them stay within `tolerance` of it. Corners stay.
pub fn smooth_trim(surface: &NurbsSurface, points: &[DVec2], tolerance: f64) -> Vec<DVec2> {
    let n = points.len();
    if n < 4 {
        return points.to_vec();
    }
    let long = |k: usize| (points[k + 1] - points[k]).length();
    if (0..n - 1).any(|k| long(k) < 1e-14) {
        return points.to_vec();
    }
    let dir = |k: usize| (points[k + 1] - points[k]) / long(k);
    // The direction in the point between the lines `a` and `b`, unless there is a corner.
    let between = |a: usize, b: usize| {
        let (la, lb) = (long(a), long(b));
        (dir(a).dot(dir(b)) > 0.85 && la < lb * 8.0 && lb < la * 8.0)
            .then(|| (dir(a) * lb + dir(b) * la) / (la + lb))
    };
    let closed = (points[0] - points[n - 1]).length() < 1e-9;
    let tangents: Vec<Option<DVec2>> = (0..n)
        .map(|k| match k {
            0 if closed => between(n - 2, 0),
            k if k == n - 1 && closed => between(n - 2, 0),
            0 => None,
            k if k == n - 1 => None,
            k => between(k - 1, k),
        })
        .collect();
    fn split(
        surface: &NurbsSurface,
        at: &dyn Fn(f64) -> DVec2,
        (a, b): ((f64, DVec2), (f64, DVec2)),
        tolerance: f64,
        deep: u32,
        out: &mut Vec<DVec2>,
    ) {
        let t = (a.0 + b.0) * 0.5;
        let (m, straight) = (at(t), (a.1 + b.1) * 0.5);
        let off = (surface.evaluate(m.x, m.y).point
            - surface.evaluate(straight.x, straight.y).point)
            .length();
        if deep > 0 && off > tolerance {
            split(surface, at, (a, (t, m)), tolerance, deep - 1, out);
            split(surface, at, ((t, m), b), tolerance, deep - 1, out);
        } else {
            out.push(b.1);
        }
    }
    let mut out = vec![points[0]];
    for k in 0..n - 1 {
        let (p, q, l, d) = (points[k], points[k + 1], long(k), dir(k));
        // Beside a corner the line bends as it does at its other end.
        let (a, b) = match (tangents[k], tangents[k + 1]) {
            (None, None) => (d, d),
            (Some(a), None) => (a, d * 2.0 - a),
            (None, Some(b)) => (d * 2.0 - b, b),
            (Some(a), Some(b)) => (a, b),
        };
        if (a - d).length() + (b - d).length() < 1e-9 {
            out.push(q);
            continue;
        }
        let at = |t: f64| {
            let (t2, t3) = (t * t, t * t * t);
            p * (2.0 * t3 - 3.0 * t2 + 1.0)
                + a * l * (t3 - 2.0 * t2 + t)
                + q * (3.0 * t2 - 2.0 * t3)
                + b * l * (t3 - t2)
        };
        split(surface, &at, ((0.0, p), (1.0, q)), tolerance, 8, &mut out);
    }
    out
}

/// How large things are on the screen.
#[derive(Debug, Clone, Copy)]
pub struct Lens {
    clip: Mat4,
    /// Pixels for a length of one at a distance of one.
    scale: f32,
    /// How much the distance changes along a length of one.
    slope: f32,
    wide: f32,
}

impl Lens {
    /// For a body at `model`, seen through `vp` on a screen of this height.
    pub fn new(vp: &Mat4, model: &Mat4, height: f32) -> Self {
        let clip: Mat4 = std::array::from_fn(|c| {
            std::array::from_fn(|r| (0..4).map(|k| vp[k][r] * model[c][k]).sum())
        });
        let row = |r: usize| (0..3).map(|c| clip[c][r] * clip[c][r]).sum::<f32>().sqrt();
        Self {
            clip,
            scale: row(1) * height * 0.5,
            slope: row(3),
            wide: row(0).max(row(1)),
        }
    }

    fn at(&self, p: [f32; 3], r: usize) -> f32 {
        self.clip[0][r] * p[0] + self.clip[1][r] * p[1] + self.clip[2][r] * p[2] + self.clip[3][r]
    }

    /// How often a line has to be halved until nobody sees that it is made of straight pieces.
    fn level(&self, b: &Bend) -> u32 {
        let near = (self.at(b.mid, 3) - b.radius * self.slope).max(1e-3);
        let steps = (b.error * self.scale / near / TOLERANCE_PX).sqrt();
        (steps.max(1.0).log2().ceil() as u32).min(MAX_LEVEL)
    }

    fn sees(&self, b: &Bend) -> bool {
        let (w, far) = (self.at(b.mid, 3), b.radius * (self.slope + self.wide));
        w + b.radius * self.slope > 0.0 && (0..2).all(|r| self.at(b.mid, r).abs() <= w + far)
    }
}

impl Cell {
    /// The level of the grid, and those of its sides in a byte each. Cells beside each other come
    /// to the same result for the side between them, so that there is no gap.
    pub fn levels(&self, lens: &Lens) -> Option<(u32, u32)> {
        let [a, b, c, d, middle] = &self.bends;
        let around = Bend {
            radius: middle.radius * 1.5 + middle.error,
            ..*middle
        };
        if !lens.sees(&around) {
            return None;
        }
        let sides = [a, b, c, d].map(|s| lens.level(s));
        let most = sides
            .into_iter()
            .chain([lens.level(middle)])
            .max()
            .unwrap_or(0);
        Some((
            most,
            sides[0] | sides[1] << 8 | sides[2] << 16 | sides[3] << 24,
        ))
    }
}

/// The triangles of a grid of `1 << level` steps on a side.
pub fn grid_indices(level: u32) -> Vec<u32> {
    let n = 1u32 << level;
    let at = |i: u32, j: u32| i * (n + 1) + j;
    (0..n)
        .flat_map(|i| (0..n).map(move |j| (i, j)))
        .flat_map(|(i, j)| {
            [
                at(i, j),
                at(i + 1, j),
                at(i + 1, j + 1),
                at(i, j),
                at(i + 1, j + 1),
                at(i, j + 1),
            ]
        })
        .collect()
}

/// Points on a curve as far apart as they can be while the lines between them stay within
/// `tolerance` of it.
pub fn follow_curve(at: impl Fn(f64) -> DVec3, stops: &[f64], tolerance: f64) -> Vec<DVec3> {
    fn split(
        at: &dyn Fn(f64) -> DVec3,
        a: (f64, DVec3),
        b: (f64, DVec3),
        tol: f64,
        deep: u32,
        out: &mut Vec<DVec3>,
    ) {
        let t = (a.0 + b.0) * 0.5;
        let m = (t, at(t));
        let off = |s: f64| (at(a.0 + (b.0 - a.0) * s) - (a.1 + (b.1 - a.1) * s)).length();
        let off = off(0.25)
            .max((m.1 - (a.1 + b.1) * 0.5).length())
            .max(off(0.75));
        if deep > 0 && off > tol {
            split(at, a, m, tol, deep - 1, out);
            split(at, m, b, tol, deep - 1, out);
        } else {
            out.push(b.1);
        }
    }
    let mut out = vec![at(stops[0])];
    for w in stops.windows(2) {
        split(
            &at,
            (w[0], at(w[0])),
            (w[1], at(w[1])),
            tolerance,
            10,
            &mut out,
        );
    }
    out
}
