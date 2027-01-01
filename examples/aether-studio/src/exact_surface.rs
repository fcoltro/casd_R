//! Surfaces as the graphics card gets them: not as triangles, but as the exact surface.
//!
//! Each surface is cut into cells, along the knots of a NURBS surface, so that each one is a piece
//! of a single polynomial. In every frame the card lays a grid over the cells, as fine as their
//! size on the screen asks for, and works out the points, the normals and the trims of each pixel
//! from the surface itself. So there are no facets, however close one looks.

use kernel_brep::{SurfaceGeom, TrimmedBRep, TrimmedSolid};
use kernel_geom::{Axis3, NurbsSurface, ParametricSurface, Plane};
use kernel_math::{DVec2, DVec3};

use crate::camera::Mat4;
use crate::document::{BodyKind, DisplayCache, MULTI_SIDED_RINGS};

/// The highest degree the shader can do. Anything above is drawn with triangles.
pub const MAX_DEGREE: usize = 12;
/// The finest grid in a cell has `1 << MAX_LEVEL` steps on a side.
pub const MAX_LEVEL: u32 = 7;
/// How far the grid may be from the surface, in pixels.
const TOLERANCE_PX: f32 = 0.2;
/// Samples along the sides of a cell, to see how much they bend.
const SAMPLES: usize = 8;

const BEZIER: u32 = 0;
const PLANE: u32 = 1;
const REVOLVED: u32 = 2;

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
    /// Control points, and the frames of analytic surfaces.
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
    Bend { mid: f3(mid), radius: radius as f32, error: error as f32 }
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
    let t = if d.length_squared() > 0.0 { ((p - a).dot(d) / d.length_squared()).clamp(0.0, 1.0) } else { 0.0 };
    (a + d * t - p).length()
}

/// Whether a point is inside of loops given by their lines.
fn inside(p: DVec2, lines: &[[DVec2; 2]]) -> bool {
    let crossed = |[a, b]: &[DVec2; 2]| (a.y > p.y) != (b.y > p.y) && p.x < a.x + (b.x - a.x) * (p.y - a.y) / (b.y - a.y);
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
    kind: u32,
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
            BodyKind::NurbsGroup { surfaces, extra_mesh } => {
                for s in surfaces {
                    out.add_nurbs(s, &[], false)?;
                }
                out.rest = extra_mesh.as_ref().map_or(0, |m| m.2.len());
            }
            BodyKind::MultiSided { patch, fillets, .. } => {
                for p in fillets {
                    out.add_nurbs(&p.to_nurbs(), &[], false)?;
                }
                out.rest = patch.ribbons().len() * MULTI_SIDED_RINGS.pow(2);
            }
            BodyKind::BezierGroup { patches, .. } => {
                for p in patches {
                    out.add_nurbs(&p.to_nurbs(), &[], false)?;
                }
            }
            BodyKind::CurvedTrimmed { tbrep, solid } => {
                out.add_trimmed(tbrep, solid, tolerance(cache.aabb_min, cache.aabb_max))?
            }
            // The region in a closed flat curve.
            BodyKind::Curve3D { closed: true, .. } if !cache.positions.is_empty() => {
                let (at, normal) = (cache.positions[0], cache.normals[0]);
                let side = if normal.x.abs() < 0.9 { DVec3::X } else { DVec3::Y };
                let x = side.cross(normal).normalize();
                let plane = Plane { origin: at, x_axis: x, y_axis: normal.cross(x), u_range: (0.0, 1.0), v_range: (0.0, 1.0) };
                let on = |p: DVec3| DVec2::new((p - at).dot(plane.x_axis), (p - at).dot(plane.y_axis));
                let lines: Vec<_> = cache.edge_lines.iter().map(|[a, b]| [on(*a), on(*b)]).filter(|[a, b]| a != b).collect();
                let surface = SurfaceGeom::Plane(plane);
                let points = out.add_points(&[plane.origin, plane.x_axis, plane.y_axis], None);
                out.add_analytic(&surface, PLANE, points, &lines, false, [f64::INFINITY; 2]);
            }
            _ => return None,
        }
        (!out.cells.is_empty()).then_some(out)
    }

    fn add_trimmed(&mut self, tbrep: &TrimmedBRep, solid: &TrimmedSolid, tolerance: f64) -> Option<()> {
        for &id in &solid.faces {
            let face = tbrep.faces.get(id)?;
            let mut lines = Vec::new();
            for id in std::iter::once(face.outer_loop).chain(face.inner_loops.iter().copied()) {
                let mut p: Vec<DVec2> = Vec::new();
                for edge in tbrep.loops.get(id)?.coedges.iter().filter_map(|c| tbrep.coedges.get(*c)) {
                    let edge = smooth_trim(&face.surface, &edge.pcurve_uv, tolerance);
                    let known = usize::from(!p.is_empty() && edge.len() >= 2);
                    p.extend_from_slice(&edge[known..]);
                }
                lines.extend((0..p.len()).map(|k| [p[k], p[(k + 1) % p.len()]]).filter(|[a, b]| a != b));
            }
            if lines.is_empty() {
                return None;
            }
            let flip = !face.orientation;
            match &face.surface {
                SurfaceGeom::Nurbs(s) => self.add_nurbs(s, &lines, flip)?,
                SurfaceGeom::Bezier(s) => self.add_nurbs(&s.to_nurbs(), &lines, flip)?,
                SurfaceGeom::Plane(s) => {
                    let points = self.add_points(&[s.origin, s.x_axis, s.y_axis], None);
                    self.add_analytic(&face.surface, PLANE, points, &lines, flip, [f64::INFINITY; 2]);
                }
                SurfaceGeom::Cylinder(s) => {
                    self.add_revolved(&face.surface, &s.frame, [s.radius, 0.0, 0.0, 1.0], &lines, flip)
                }
                SurfaceGeom::Cone(s) => {
                    self.add_revolved(&face.surface, &s.frame, [0.0, s.half_angle.tan(), 0.0, 1.0], &lines, flip)
                }
                SurfaceGeom::Sphere(s) => {
                    self.add_revolved(&face.surface, &s.frame, [0.0, 0.0, s.radius, 0.0], &lines, flip)
                }
                SurfaceGeom::Torus(s) => {
                    let profile = [s.major_radius, 0.0, s.minor_radius, 0.0];
                    self.add_revolved(&face.surface, &s.frame, profile, &lines, flip)
                }
            }
        }
        Some(())
    }

    fn add_points(&mut self, points: &[DVec3], last: Option<[f64; 4]>) -> u32 {
        let first = self.points.len() as u32;
        self.points.extend(points.iter().map(|p| [p.x as f32, p.y as f32, p.z as f32, 0.0]));
        self.points.extend(last.map(|p| p.map(|c| c as f32)));
        first
    }

    /// A profile turned around an axis. Its distance from the axis is `a + b v + r cos v`, its
    /// height `c v + r sin v`, for `[a, b, r, c]`.
    fn add_revolved(
        &mut self,
        surface: &SurfaceGeom,
        frame: &Axis3,
        profile: [f64; 4],
        lines: &[[DVec2; 2]],
        flip: bool,
    ) {
        let points = self.add_points(&[frame.origin, frame.x_axis, frame.y_axis, frame.z_axis], Some(profile));
        let angle = std::f64::consts::FRAC_PI_4;
        let step_v = if profile[2] == 0.0 { f64::INFINITY } else { angle };
        self.add_analytic(surface, REVOLVED, points, lines, flip, [angle, step_v]);
    }

    fn add_analytic(
        &mut self,
        surface: &SurfaceGeom,
        kind: u32,
        points: u32,
        lines: &[[DVec2; 2]],
        flip: bool,
        step: [f64; 2],
    ) {
        let (mut lo, mut hi) = (DVec2::splat(f64::INFINITY), DVec2::splat(f64::NEG_INFINITY));
        for p in lines.iter().flatten() {
            (lo, hi) = (lo.min(*p), hi.max(*p));
        }
        let along = |lo: f64, hi: f64, step: f64| refine(&[lo, hi], ((hi - lo) / step).ceil().clamp(1.0, 64.0) as usize);
        let grid = [along(lo.x, hi.x, step[0]), along(lo.y, hi.y, step[1])];
        let piece = |_: usize, _: usize| Piece { kind, points, degrees: [0; 2], from: [0.0; 2], size: [1.0; 2] };
        self.add_cells(grid, piece, |u, v| surface.eval(u, v).point, lines, flip);
    }

    fn add_nurbs(&mut self, s: &NurbsSurface, lines: &[[DVec2; 2]], flip: bool) -> Option<()> {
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
                self.points.extend(all.map(|h| [h.x as f32, h.y as f32, h.z as f32, h.w as f32]));
            }
        }
        let size = ((p + 1) * (q + 1)) as u32;
        let (wide, at) = (vs.len() - 1, (us.clone(), vs.clone()));
        let piece = move |i: usize, j: usize| Piece {
            kind: BEZIER,
            points: first + size * (i * wide + j) as u32,
            degrees: [p, q],
            from: [at.0[i], at.1[j]],
            size: [at.0[i + 1] - at.0[i], at.1[j + 1] - at.1[j]],
        };
        self.add_cells([us, vs], piece, |u, v| s.evaluate(u, v).point, lines, flip);
        Some(())
    }

    /// Adds the cells of a grid of pieces.
    fn add_cells(
        &mut self,
        grid: [Vec<f64>; 2],
        piece: impl Fn(usize, usize) -> Piece,
        at: impl Fn(f64, f64) -> DVec3,
        lines: &[[DVec2; 2]],
        flip: bool,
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
            if lines.iter().all(on_sides) { 1 } else { 24usize.div_ceil(g.len() - 1).max(1) }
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
                let clear = |p: &DVec2| local.iter().map(|l| distance(*p, l[0], l[1])).fold(f64::INFINITY, f64::min);
                let known = [[0.47, 0.53], [0.13, 0.21], [0.83, 0.17], [0.19, 0.87], [0.79, 0.81]]
                    .map(|[x, y]| DVec2::new(x, y))
                    .into_iter()
                    .max_by(|a, b| clear(a).total_cmp(&clear(b)))
                    .unwrap_or(DVec2::splat(0.5));
                let global = DVec2::new(u[0] + (u[1] - u[0]) * known.x, v[0] + (v[1] - v[0]) * known.y);
                let is_in = lines.is_empty() || inside(global, lines);
                if !is_in && local.is_empty() {
                    continue;
                }
                let first = self.trims.len() as u32;
                self.trims.extend(local.iter().map(|[a, b]| [a.x as f32, a.y as f32, b.x as f32, b.y as f32]));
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
                    p.kind,
                    p.points,
                    p.degrees[0] as u32,
                    p.degrees[1] as u32,
                    first,
                    local.len() as u32,
                    u32::from(is_in),
                    u32::from(flip),
                    (known.x as f32).to_bits(),
                    (known.y as f32).to_bits(),
                    0,
                    0,
                ]);
                let on = |s: f64, t: f64| at(u[0] + (u[1] - u[0]) * s, v[0] + (v[1] - v[0]) * t);
                let mut middle = bend(|t| on(t, 0.5));
                let across = [bend(|t| on(0.5, t)), bend(|t| on(t, t)), bend(|t| on(t, 1.0 - t))];
                for b in across {
                    middle.error = middle.error.max(b.error);
                    middle.radius = middle.radius.max(b.radius);
                }
                let sides = [bend(|t| on(t, 0.0)), bend(|t| on(t, 1.0)), bend(|t| on(0.0, t)), bend(|t| on(1.0, t))];
                self.shapes.push(Cell { bends: [sides[0], sides[1], sides[2], sides[3], middle] });
            }
        }
    }
}

impl ExactSurfaces {
    fn add_wires(&mut self, grid: &[Vec<f64>; 2], at: impl Fn(f64, f64) -> DVec3, lines: &[[DVec2; 2]]) {
        let fine = grid.each_ref().map(|g| refine(g, 8usize.div_ceil(g.len() - 1)));
        for (k, stops) in fine.iter().enumerate() {
            let across = &grid[1 - k];
            let (lo, hi) = (across[0], across[across.len() - 1]);
            let uv = |s: f64, t: f64| if k == 0 { DVec2::new(s, t) } else { DVec2::new(t, s) };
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
pub fn smooth_trim(surface: &SurfaceGeom, points: &[DVec2], tolerance: f64) -> Vec<DVec2> {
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
        surface: &SurfaceGeom,
        at: &dyn Fn(f64) -> DVec2,
        (a, b): ((f64, DVec2), (f64, DVec2)),
        tolerance: f64,
        deep: u32,
        out: &mut Vec<DVec2>,
    ) {
        let t = (a.0 + b.0) * 0.5;
        let (m, straight) = (at(t), (a.1 + b.1) * 0.5);
        let off = (surface.eval(m.x, m.y).point - surface.eval(straight.x, straight.y).point).length();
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
        let clip: Mat4 =
            std::array::from_fn(|c| std::array::from_fn(|r| (0..4).map(|k| vp[k][r] * model[c][k]).sum()));
        let row = |r: usize| (0..3).map(|c| clip[c][r] * clip[c][r]).sum::<f32>().sqrt();
        Self { clip, scale: row(1) * height * 0.5, slope: row(3), wide: row(0).max(row(1)) }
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
        let around = Bend { radius: middle.radius * 1.5 + middle.error, ..*middle };
        if !lens.sees(&around) {
            return None;
        }
        let sides = [a, b, c, d].map(|s| lens.level(s));
        let most = sides.into_iter().chain([lens.level(middle)]).max().unwrap_or(0);
        Some((most, sides[0] | sides[1] << 8 | sides[2] << 16 | sides[3] << 24))
    }
}

/// The triangles of a grid of `1 << level` steps on a side.
pub fn grid_indices(level: u32) -> Vec<u32> {
    let n = 1u32 << level;
    let at = |i: u32, j: u32| i * (n + 1) + j;
    (0..n)
        .flat_map(|i| (0..n).map(move |j| (i, j)))
        .flat_map(|(i, j)| [at(i, j), at(i + 1, j), at(i + 1, j + 1), at(i, j), at(i + 1, j + 1), at(i, j + 1)])
        .collect()
}

/// Points on a curve as far apart as they can be while the lines between them stay within
/// `tolerance` of it.
pub fn follow_curve(at: impl Fn(f64) -> DVec3, stops: &[f64], tolerance: f64) -> Vec<DVec3> {
    fn split(at: &dyn Fn(f64) -> DVec3, a: (f64, DVec3), b: (f64, DVec3), tol: f64, deep: u32, out: &mut Vec<DVec3>) {
        let t = (a.0 + b.0) * 0.5;
        let m = (t, at(t));
        let off = |s: f64| (at(a.0 + (b.0 - a.0) * s) - (a.1 + (b.1 - a.1) * s)).length();
        let off = off(0.25).max((m.1 - (a.1 + b.1) * 0.5).length()).max(off(0.75));
        if deep > 0 && off > tol {
            split(at, a, m, tol, deep - 1, out);
            split(at, m, b, tol, deep - 1, out);
        } else {
            out.push(b.1);
        }
    }
    let mut out = vec![at(stops[0])];
    for w in stops.windows(2) {
        split(&at, (w[0], at(w[0])), (w[1], at(w[1])), tolerance, 10, &mut out);
    }
    out
}

/// The vertex shader, and how a pixel finds its place on the surface. Goes with the shading of
/// the triangles.
pub const WGSL: &str = r#"
struct Cell {
    rect: vec4<f32>,    // where it starts and ends on its piece
    piece: vec4<u32>,   // kind, first point, degrees
    trims: vec4<u32>,   // first, count, whether `known` is inside, whether the normal is turned
    known: vec4<f32>,
};

@group(1) @binding(0) var<storage, read> points: array<vec4<f32>>;
@group(1) @binding(1) var<storage, read> trims: array<vec4<f32>>;
@group(1) @binding(2) var<storage, read> cells: array<Cell>;

struct ExactOut {
    @builtin(position) clip_pos: vec4<f32>,
    @location(0) at: vec2<f32>,
    @location(1) @interpolate(flat) cell: u32,
};

struct Place {
    p: vec3<f32>,
    pu: vec3<f32>,
    pv: vec3<f32>,
    puu: vec3<f32>,
    puv: vec3<f32>,
    pvv: vec3<f32>,
};

// The next factor binomial(n, k) * t^k, from the one before.
fn next(f: f32, n: i32, k: i32, t: f32) -> f32 {
    if (k == 0) { return 1.0; }
    return f * t * f32(n - k + 1) / f32(k);
}

struct Row {
    p: vec4<f32>,
    d: vec4<f32>,
    dd: vec4<f32>,
};

// A Bezier curve with its derivatives, from points beside each other. The compiler of DirectX
// cannot do loops that write to arrays, so the sums run along with the points.
fn row(first: u32, n: i32, t: f32) -> Row {
    let s = 1.0 - t;
    var r: Row;
    var f = vec3<f32>(0.0);
    var q1 = vec4<f32>(0.0);
    var q2 = vec4<f32>(0.0);
    for (var i = 0; i <= n; i++) {
        let q = points[first + u32(i)];
        f.x = next(f.x, n, i, t);
        r.p = r.p * s + f.x * q;
        if (i >= 1) {
            f.y = next(f.y, n - 1, i - 1, t);
            r.d = r.d * s + f.y * (q - q1);
        }
        if (i >= 2) {
            f.z = next(f.z, n - 2, i - 2, t);
            r.dd = r.dd * s + f.z * (q - 2.0 * q1 + q2);
        }
        q2 = q1;
        q1 = q;
    }
    r.d *= f32(n);
    r.dd *= f32(n * (n - 1));
    return r;
}

fn place(c: Cell, at: vec2<f32>) -> Place {
    let uv = c.rect.xy * (1.0 - at) + c.rect.zw * at;
    let o = c.piece.y;
    var r: Place;
    if (c.piece.x == 1u) {
        r.pu = points[o + 1u].xyz;
        r.pv = points[o + 2u].xyz;
        r.p = points[o].xyz + uv.x * r.pu + uv.y * r.pv;
        return r;
    }
    if (c.piece.x == 2u) {
        let x = points[o + 1u].xyz;
        let y = points[o + 2u].xyz;
        let z = points[o + 3u].xyz;
        let f = points[o + 4u];
        let out = cos(uv.x) * x + sin(uv.x) * y;
        let side = cos(uv.x) * y - sin(uv.x) * x;
        let cv = cos(uv.y) * f.z;
        let sv = sin(uv.y) * f.z;
        let a = f.x + f.y * uv.y + cv;
        let da = f.y - sv;
        r.p = points[o].xyz + a * out + (f.w * uv.y + sv) * z;
        r.pu = a * side;
        r.pv = da * out + (f.w + cv) * z;
        r.puu = -a * out;
        r.puv = da * side;
        r.pvv = -cv * out - sv * z;
        return r;
    }
    let n = i32(c.piece.z);
    let m = i32(c.piece.w);
    let t = uv.x;
    let s = 1.0 - t;
    var f = vec3<f32>(0.0);
    var q1: Row;
    var q2 = vec4<f32>(0.0);
    var h = vec4<f32>(0.0);
    var hu = vec4<f32>(0.0);
    var hv = vec4<f32>(0.0);
    var huu = vec4<f32>(0.0);
    var huv = vec4<f32>(0.0);
    var hvv = vec4<f32>(0.0);
    for (var i = 0; i <= n; i++) {
        let q = row(o + u32(i * (m + 1)), m, uv.y);
        f.x = next(f.x, n, i, t);
        h = h * s + f.x * q.p;
        hv = hv * s + f.x * q.d;
        hvv = hvv * s + f.x * q.dd;
        if (i >= 1) {
            f.y = next(f.y, n - 1, i - 1, t);
            hu = hu * s + f.y * (q.p - q1.p);
            huv = huv * s + f.y * (q.d - q1.d);
        }
        if (i >= 2) {
            f.z = next(f.z, n - 2, i - 2, t);
            huu = huu * s + f.z * (q.p - 2.0 * q1.p + q2);
        }
        q2 = q1.p;
        q1 = q;
    }
    hu *= f32(n);
    huv *= f32(n);
    huu *= f32(n * (n - 1));
    r.p = h.xyz / h.w;
    r.pu = (hu.xyz - hu.w * r.p) / h.w;
    r.pv = (hv.xyz - hv.w * r.p) / h.w;
    r.puu = (huu.xyz - 2.0 * hu.w * r.pu - huu.w * r.p) / h.w;
    r.puv = (huv.xyz - hu.w * r.pv - hv.w * r.pu - huv.w * r.p) / h.w;
    r.pvv = (hvv.xyz - 2.0 * hv.w * r.pv - hvv.w * r.p) / h.w;
    return r;
}

// A place on a side of the cell, moved to where the grid of the side has a point.
fn on_side(t: f32, levels: u32, side: u32) -> f32 {
    let n = f32(1u << ((levels >> (8u * side)) & 255u));
    return floor(t * n + 0.5) / n;
}

@vertex
fn vs_exact(
    @builtin(vertex_index) index: u32,
    @location(0) cell: u32,
    @location(1) level: u32,
    @location(2) sides: u32,
) -> ExactOut {
    let n = 1u << level;
    let i = index / (n + 1u);
    let j = index % (n + 1u);
    var at = vec2<f32>(f32(i), f32(j)) / f32(n);
    if (j == 0u) { at.x = on_side(at.x, sides, 0u); }
    else if (j == n) { at.x = on_side(at.x, sides, 1u); }
    if (i == 0u) { at.y = on_side(at.y, sides, 2u); }
    else if (i == n) { at.y = on_side(at.y, sides, 3u); }
    var out: ExactOut;
    out.at = at;
    out.cell = cell;
    out.clip_pos = u.vp * (u.model * vec4<f32>(place(cells[cell], at).p, 1.0));
    return out;
}

fn turn(a: vec2<f32>, b: vec2<f32>, c: vec2<f32>) -> f32 {
    return (b.x - a.x) * (c.y - a.y) - (b.y - a.y) * (c.x - a.x);
}

// Whether this place is left after trimming.
fn is_left(c: Cell, at: vec2<f32>) -> bool {
    var left = c.trims.z == 1u;
    let k = c.known.xy;
    for (var i = c.trims.x; i < c.trims.x + c.trims.y; i++) {
        let l = trims[i];
        if (((turn(k, at, l.xy) > 0.0) != (turn(k, at, l.zw) > 0.0))
            && ((turn(l.xy, l.zw, k) > 0.0) != (turn(l.xy, l.zw, at) > 0.0))) {
            left = !left;
        }
    }
    return left;
}

struct ExactPixel {
    @location(0) color: vec4<f32>,
    @builtin(sample_mask) samples: u32,
};

@fragment
fn fs_exact(in: ExactOut, @builtin(front_facing) front: bool) -> ExactPixel {
    let c = cells[in.cell];
    let dx = dpdx(in.at);
    let dy = dpdy(in.at);
    let at = clamp(in.at, vec2<f32>(0.0), vec2<f32>(1.0));
    let m3 = mat3x3<f32>(u.model[0].xyz, u.model[1].xyz, u.model[2].xyz);
    var q = place(c, at);
    // At the pole of a sphere and where a side is a point, the normal is that of a place nearby.
    if (length(cross(q.pu, q.pv)) < 1e-5 * (dot(q.pu, q.pu) + dot(q.pv, q.pv)) + 1e-20) {
        let near = place(c, mix(at, vec2<f32>(0.5), 0.004));
        q.pu = near.pu;
        q.pv = near.pv;
        q.puu = near.puu;
        q.puv = near.puv;
        q.pvv = near.pvv;
    }
    let own = normalize(cross(q.pu, q.pv));
    let e = dot(q.pu, q.pu);
    let f = dot(q.pu, q.pv);
    let g = dot(q.pv, q.pv);
    let det = max(e * g - f * f, 1e-30);
    let l = dot(q.puu, own);
    let m = dot(q.puv, own);
    let n = dot(q.pvv, own);
    let kh = vec2<f32>((l * n - m * m) / det, (e * n - 2.0 * f * m + g * l) / (2.0 * det));
    var nrm = normalize(cross(m3 * q.pu, m3 * q.pv));
    let turned = c.trims.w == 1u;
    if (turned) { nrm = -nrm; }
    let w_pos = (u.model * vec4<f32>(q.p, 1.0)).xyz;
    // Which side is seen. At the outline the triangles know it better.
    var to_eye = u.cam_alpha.xyz - w_pos;
    if (dot(vec3<f32>(u.vp[0].w, u.vp[1].w, u.vp[2].w), vec3<f32>(u.vp[0].w, u.vp[1].w, u.vp[2].w)) < 1e-12) {
        to_eye = -vec3<f32>(u.vp[0].z, u.vp[1].z, u.vp[2].z);
    }
    let facing = dot(nrm, normalize(to_eye));
    let is_front = select(facing > 0.0, front != turned, abs(facing) < 0.05);
    var out: ExactPixel;
    out.color = shade(w_pos, nrm, kh * vec2<f32>(1.0, select(1.0, -1.0, turned)), is_front);
    out.samples = 15u;
    if (c.trims.y > 0u) {
        out.samples = 0u;
        if (is_left(c, in.at - 0.125 * dx - 0.375 * dy)) { out.samples |= 1u; }
        if (is_left(c, in.at + 0.375 * dx - 0.125 * dy)) { out.samples |= 2u; }
        if (is_left(c, in.at - 0.375 * dx + 0.125 * dy)) { out.samples |= 4u; }
        if (is_left(c, in.at + 0.125 * dx + 0.375 * dy)) { out.samples |= 8u; }
        if (out.samples == 0u) { discard; }
    }
    return out;
}
"#;
