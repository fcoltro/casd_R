//! Ready-made surfaces as trimmed NURBS: boxes, turned and pulled curves with their flat ends, and
//! the basic shapes that other programs write into their files.

use std::f64::consts::{FRAC_PI_2, TAU};

use kernel_math::{DVec2, DVec3, DVec4};

use crate::analytic::{Axis3, Cone, Cylinder, Plane, Sphere, Torus};
use crate::cdt::constrained_delaunay_2d;
use crate::construct::extrude_curve_to_nurbs;
use crate::nurbs::{NurbsCurve, NurbsSurface};
use crate::traits::{GeomError, ParametricCurve, ParametricSurface};
use crate::trimmed_nurbs::{TrimLoop2D, TrimmedNurbsSurface};

/// Triangles on a surface.
#[derive(Debug, Clone, Default)]
pub struct SurfaceMesh {
    pub positions: Vec<DVec3>,
    pub normals: Vec<DVec3>,
    /// The parameters of each point.
    pub uv: Vec<DVec2>,
    pub triangles: Vec<[u32; 3]>,
}

/// A surface that is not written as NURBS in a file, over its usual parameters.
#[derive(Debug, Clone)]
pub enum BasicSurface {
    Plane(Plane),
    Cylinder(Cylinder),
    Cone(Cone),
    Sphere(Sphere),
    Torus(Torus),
}

/// Where the angle `a` is on an arc of [`NurbsSurface::revolve`] and [`NurbsCurve::arc`] that
/// starts at angle 0 and ends at `sweep`.
fn arc_parameter(a: f64, sweep: f64) -> f64 {
    let arcs = (sweep / FRAC_PI_2).ceil().clamp(1.0, 4.0);
    let step = sweep / arcs;
    let k = (a / step).floor().clamp(0.0, arcs - 1.0);
    let from_middle = a - (k + 0.5) * step;
    let t = 0.5 * (1.0 + (0.5 * from_middle).tan() / (0.25 * step).tan());
    (k + t.clamp(0.0, 1.0)) / arcs
}

/// The line from `v0` to `v1` of a profile, with these as its parameters.
fn profile_line(a: DVec3, b: DVec3, (v0, v1): (f64, f64)) -> Result<NurbsCurve, GeomError> {
    NurbsCurve::new(1, vec![v0, v0, v1, v1], &[a, b], &[1.0; 2])
}

impl BasicSurface {
    /// The face as exact NURBS. `outer` and `holes` are in the parameters of this surface, which
    /// are angles on the round ones. No `outer` stands for all of a sphere or torus. The normal is
    /// that of the surface if `same_sense`.
    pub fn trimmed(
        &self,
        outer: &[DVec2],
        holes: &[Vec<DVec2>],
        same_sense: bool,
    ) -> Result<TrimmedNurbsSurface, GeomError> {
        let (mut lo, mut hi) = (DVec2::splat(f64::INFINITY), DVec2::splat(f64::NEG_INFINITY));
        for p in outer {
            (lo, hi) = (lo.min(*p), hi.max(*p));
        }
        if outer.is_empty() {
            (lo, hi) = match self {
                Self::Sphere(_) => (DVec2::new(0.0, -FRAC_PI_2), DVec2::new(TAU, FRAC_PI_2)),
                Self::Torus(_) => (DVec2::ZERO, DVec2::new(TAU, TAU)),
                _ => return Err(GeomError::InvalidParameter("a face needs a boundary")),
            };
        }
        if let Self::Plane(p) = self {
            let surface = NurbsSurface::plane(p.origin, p.x_axis, p.y_axis, (lo.x, hi.x), (lo.y, hi.y))?;
            return with_loops(surface, outer, holes, |p| p, same_sense);
        }
        let sweep = (hi.x - lo.x).min(TAU);
        let frame = match self {
            Self::Cylinder(s) => s.frame,
            Self::Cone(s) => s.frame,
            Self::Sphere(s) => s.frame,
            Self::Torus(s) => s.frame,
            Self::Plane(_) => unreachable!("handled above"),
        };
        // The profile lies where the face starts.
        let (sin, cos) = lo.x.sin_cos();
        let out = frame.x_axis * cos + frame.y_axis * sin;
        let at = |r: f64, z: f64| frame.origin + out * r + frame.z_axis * z;
        let arc = |middle: f64, radius: f64| {
            let arc_frame = Axis3 {
                origin: at(middle, 0.0),
                x_axis: out,
                y_axis: frame.z_axis,
                z_axis: out.cross(frame.z_axis),
            };
            NurbsCurve::arc(arc_frame, radius, lo.y, (hi.y - lo.y).min(TAU))
        };
        let profile = match self {
            Self::Cylinder(s) => profile_line(at(s.radius, lo.y), at(s.radius, hi.y), (lo.y, hi.y))?,
            Self::Cone(s) => {
                let t = s.half_angle.tan();
                profile_line(at(lo.y * t, lo.y), at(hi.y * t, hi.y), (lo.y, hi.y))?
            }
            Self::Sphere(s) => arc(0.0, s.radius)?,
            Self::Torus(s) => arc(s.major_radius, s.minor_radius)?,
            Self::Plane(_) => unreachable!("handled above"),
        };
        let surface = NurbsSurface::revolve(&profile, frame.origin, frame.z_axis, sweep)?;
        let round = matches!(self, Self::Sphere(_) | Self::Torus(_));
        let map = |p: DVec2| {
            let v = if round { arc_parameter(p.y - lo.y, (hi.y - lo.y).min(TAU)) } else { p.y };
            DVec2::new(arc_parameter(p.x - lo.x, sweep), v)
        };
        // A slanted line over the angles is not straight over the parameters of the NURBS.
        let fine = |l: &[DVec2]| -> Vec<DVec2> {
            let mut all = Vec::new();
            for (i, a) in l.iter().enumerate() {
                let d = l[(i + 1) % l.len()] - *a;
                let slanted = d.x.abs() > 1e-9 && (d.y.abs() > 1e-9);
                let n = if slanted { (d.x.abs().max(if round { d.y.abs() } else { 0.0 }) / 0.02).ceil().max(1.0) } else { 1.0 };
                all.extend((0..n as usize).map(|k| *a + d * (k as f64 / n)));
            }
            all
        };
        let outer = fine(outer);
        let holes: Vec<_> = holes.iter().map(|h| fine(h)).collect();
        with_loops(surface, &outer, &holes, map, same_sense)
    }
}

/// Puts loops on a surface, after `map` has taken them to its parameters.
fn with_loops(
    surface: NurbsSurface,
    outer: &[DVec2],
    holes: &[Vec<DVec2>],
    map: impl Fn(DVec2) -> DVec2,
    same_sense: bool,
) -> Result<TrimmedNurbsSurface, GeomError> {
    let (u, v) = (surface.domain_u(), surface.domain_v());
    let on = |l: &[DVec2]| -> Vec<DVec2> {
        let at = |p: DVec2| DVec2::new(p.x.clamp(u.0, u.1), p.y.clamp(v.0, v.1));
        l.iter().map(|p| at(map(*p))).collect()
    };
    let mut face = if outer.is_empty() {
        TrimmedNurbsSurface::untrimmed(surface)
    } else {
        TrimmedNurbsSurface::with_trim_loops(surface, TrimLoop2D::new(on(outer), true)?, Vec::new())?
    };
    for h in holes {
        face.add_hole_loop(TrimLoop2D::new(on(h), false)?)?;
    }
    Ok(if same_sense { face } else { face.reversed() })
}

impl TrimmedNurbsSurface {
    /// Whether all of the surface is used.
    pub fn is_whole(&self) -> bool {
        let (u, v) = (self.surface.domain_u(), self.surface.domain_v());
        let near = |a: f64, b: f64, d: (f64, f64)| (a - b).abs() <= 1e-9 * (d.1 - d.0);
        let on_side = |a: DVec2, b: DVec2| {
            [u.0, u.1].into_iter().any(|x| near(a.x, x, u) && near(b.x, x, u))
                || [v.0, v.1].into_iter().any(|y| near(a.y, y, v) && near(b.y, y, v))
        };
        let p = &self.outer_loop.points_uv;
        self.inner_loops.is_empty() && (0..p.len()).all(|i| on_side(p[i], p[(i + 1) % p.len()]))
    }

    /// The same face seen from behind.
    pub fn reversed(&self) -> Self {
        let (u0, u1) = self.surface.domain_u();
        let mut out = self.clone();
        out.surface = self.surface.reverse_u();
        for l in std::iter::once(&mut out.outer_loop).chain(&mut out.inner_loops) {
            l.points_uv.iter_mut().for_each(|p| p.x = (u0 + u1 - p.x).clamp(u0, u1));
            l.normalize_orientation();
        }
        out
    }

    /// Loops around the face, the outer one first.
    pub fn loops(&self) -> impl Iterator<Item = &TrimLoop2D> {
        std::iter::once(&self.outer_loop).chain(&self.inner_loops)
    }

    /// Triangles that follow the trims, on a grid of at least this many lines.
    pub fn tessellate(&self, nu: usize, nv: usize) -> SurfaceMesh {
        let (nu, nv) = (nu.max(4), nv.max(4));
        let ((u0, u1), (v0, v1)) = (self.surface.domain_u(), self.surface.domain_v());
        let (su, sv) = ((u1 - u0).max(1e-9), (v1 - v0).max(1e-9));
        let to_unit = |p: &DVec2| DVec2::new((p.x - u0) / su, (p.y - v0) / sv);
        let step = DVec2::new(1.0 / (nu - 1) as f64, 1.0 / (nv - 1) as f64);
        let unit = |l: &TrimLoop2D| l.points_uv.iter().map(to_unit).collect::<Vec<_>>();
        let outer = subdivide_loop_max_edge_uv(&unit(&self.outer_loop), step.x * 1.25, step.y * 1.25);
        let holes: Vec<Vec<DVec2>> = self.inner_loops.iter().map(unit).collect();
        let inside: Vec<DVec2> = (1..nu - 1)
            .flat_map(|i| (1..nv - 1).map(move |j| DVec2::new(i as f64 * step.x, j as f64 * step.y)))
            .collect();
        let flat = constrained_delaunay_2d(&outer, &holes, &inside, 0.25 * step.x.min(step.y));
        let uv: Vec<DVec2> = flat.vertices.iter().map(|p| DVec2::new(u0 + p.x * su, v0 + p.y * sv)).collect();
        let at: Vec<_> = uv.iter().map(|p| self.surface.evaluate(p.x, p.y)).collect();
        // At a pole the normal is that of a point beside it.
        let middle = DVec2::new(0.5 * (u0 + u1), 0.5 * (v0 + v1));
        let normal = |e: &crate::traits::SurfaceEval, p: DVec2| {
            e.normal().or_else(|| {
                let p = p + (middle - p) * 1e-4;
                self.surface.evaluate(p.x, p.y).normal()
            })
        };
        SurfaceMesh {
            positions: at.iter().map(|e| e.point).collect(),
            normals: at.iter().zip(&uv).map(|(e, p)| normal(e, *p).unwrap_or(DVec3::Z)).collect(),
            uv,
            triangles: flat.triangles.iter().map(|t| t.map(|i| i as u32)).collect(),
        }
    }
}

fn subdivide_loop_max_edge_uv(poly: &[DVec2], max_du: f64, max_dv: f64) -> Vec<DVec2> {
    let mut clean: Vec<DVec2> = Vec::with_capacity(poly.len());
    for &p in poly {
        if clean.last().is_none_or(|&q| (p - q).length_squared() > 1e-18) {
            clean.push(p);
        }
    }
    while clean.len() >= 2 && (clean[0] - *clean.last().unwrap()).length_squared() <= 1e-18 {
        clean.pop();
    }
    let n = clean.len();
    if n < 3 || max_du <= 1e-12 || max_dv <= 1e-12 {
        return clean;
    }
    let mut out = Vec::with_capacity(n * 2);
    for i in 0..n {
        let a = clean[i];
        let b = clean[(i + 1) % n];
        let d = b - a;
        let metric = (d.x / max_du).hypot(d.y / max_dv);
        let steps = (metric.ceil() as usize).clamp(1, 256);
        for s in 0..steps {
            let t = (s as f64) / (steps as f64);
            out.push(a + t * d);
        }
    }
    out
}

/// Adds the triangles of faces together.
pub fn tessellate_faces(faces: &[TrimmedNurbsSurface], nu: usize, nv: usize) -> SurfaceMesh {
    let mut all = SurfaceMesh::default();
    for f in faces {
        let m = f.tessellate(nu, nv);
        let first = all.positions.len() as u32;
        all.positions.extend(m.positions);
        all.normals.extend(m.normals);
        all.uv.extend(m.uv);
        all.triangles.extend(m.triangles.iter().map(|t| t.map(|i| i + first)));
    }
    all
}

impl NurbsCurve {
    /// The pieces between sharp corners. A curve without any stays whole.
    pub fn smooth_pieces(&self) -> Vec<Self> {
        let (a, b) = self.domain();
        let least = 1e-9 * (b - a);
        let mut rest = self.clone();
        let mut out = Vec::new();
        for (i, &k) in self.knots().iter().enumerate() {
            let times = self.knots()[i..].iter().take_while(|x| (**x - k).abs() <= least).count();
            let first = i == 0 || (self.knots()[i - 1] - k).abs() > least;
            if !first || times < self.degree() || k <= a + least || k >= b - least {
                continue;
            }
            let h = 1e-7 * (b - a);
            let corner = self.evaluate(k).point;
            let (before, after) = (corner - self.evaluate(k - h).point, self.evaluate(k + h).point - corner);
            if before.length() > 0.0 && after.length() > 0.0 && before.normalize().dot(after.normalize()) > 1.0 - 1e-6 {
                continue;
            }
            if let Ok((piece, more)) = rest.split(k) {
                out.push(piece);
                rest = more;
            }
        }
        out.push(rest);
        out
    }

    /// Points along the curve whose chords turn by a few degrees at most.
    pub fn outline(&self) -> Vec<DVec3> {
        let mut at: Vec<f64> = Vec::new();
        let (a, b) = self.domain();
        for &k in self.knots() {
            let k = k.clamp(a, b);
            let Some(&last) = at.last() else {
                at.push(k);
                continue;
            };
            if k - last > 1e-12 * (b - a) {
                let n = if self.degree() == 1 { 1 } else { 48 };
                at.extend((1..=n).map(|i| last + (k - last) * f64::from(i) / f64::from(n)));
            }
        }
        at.into_iter().map(|t| self.evaluate(t).point).collect()
    }

    /// A point on the plane of a flat closed curve and its normal, around which the curve runs
    /// against the clock. `None` if the curve is not flat.
    pub fn plane(&self) -> Option<(DVec3, DVec3)> {
        let p = self.outline();
        let middle = p.iter().fold(DVec3::ZERO, |a, b| a + *b) / p.len() as f64;
        let turn = (0..p.len()).fold(DVec3::ZERO, |n, i| n + (p[i] - middle).cross(p[(i + 1) % p.len()] - middle));
        let size = p.iter().map(|q| (*q - middle).length()).fold(0.0, f64::max);
        if turn.length() < 1e-9 * size * size {
            return None;
        }
        let normal = turn.normalize();
        p.iter().all(|q| (*q - middle).dot(normal).abs() < 1e-5 * size).then_some((middle, normal))
    }
}

/// The flat face inside of closed curves on one plane, the first one around the others. Its normal
/// points to the side of `up`.
pub fn flat_face(outer: &NurbsCurve, holes: &[&NurbsCurve], up: DVec3) -> Result<TrimmedNurbsSurface, GeomError> {
    let (origin, normal) = outer.plane().ok_or(GeomError::InvalidParameter("the curve is not flat"))?;
    let normal = if normal.dot(up) < 0.0 { -normal } else { normal };
    let frame = Axis3::from_origin_z(origin, normal)?;
    let flat = |c: &NurbsCurve| -> Vec<DVec2> {
        let on = |p: DVec3| DVec2::new((p - origin).dot(frame.x_axis), (p - origin).dot(frame.y_axis));
        c.outline().into_iter().map(on).collect()
    };
    let plane = Plane {
        origin,
        x_axis: frame.x_axis,
        y_axis: frame.y_axis,
        u_range: (0.0, 1.0),
        v_range: (0.0, 1.0),
    };
    let holes: Vec<_> = holes.iter().map(|h| flat(h)).collect();
    BasicSurface::Plane(plane).trimmed(&flat(outer), &holes, true)
}

fn moved(c: &NurbsCurve, by: DVec3) -> NurbsCurve {
    let mut c = c.clone();
    for h in c.control_points_hom_mut() {
        *h = DVec4::new(h.x + by.x * h.w, h.y + by.y * h.w, h.z + by.z * h.w, h.w);
    }
    c
}

/// Pulls a curve along `way`, one face for each smooth piece. With `ends` a flat closed curve gets
/// a face at both ends too, and all normals point out.
pub fn extrude_faces(curve: &NurbsCurve, way: DVec3, ends: bool) -> Result<Vec<TrimmedNurbsSurface>, GeomError> {
    let mut faces = Vec::new();
    for piece in curve.smooth_pieces() {
        faces.push(TrimmedNurbsSurface::untrimmed(extrude_curve_to_nurbs(&piece, way, way.length())?));
    }
    let plane = curve.plane().filter(|(_, n)| ends && n.dot(way.normalize()).abs() > 1e-6);
    if let Some((_, normal)) = plane {
        // Against the clock around the way, `du × dv` points out.
        if normal.dot(way) < 0.0 {
            faces = faces.iter().map(TrimmedNurbsSurface::reversed).collect();
        }
        faces.push(flat_face(curve, &[], -way)?);
        faces.push(flat_face(&moved(curve, way), &[], way)?);
    }
    Ok(faces)
}

/// Turns a curve around an axis, one face for each smooth piece. With `ends` a flat closed curve
/// that does not go all the way round gets a face at both ends, and all normals point out.
pub fn revolve_faces(
    curve: &NurbsCurve,
    origin: DVec3,
    axis: DVec3,
    angle: f64,
    ends: bool,
) -> Result<Vec<TrimmedNurbsSurface>, GeomError> {
    let on_axis = |p: DVec3| {
        let d = p - origin;
        (d - axis * d.dot(axis) / axis.length_squared()).length()
    };
    let mut faces = Vec::new();
    for piece in curve.smooth_pieces() {
        // A piece along the axis makes no surface.
        if piece.outline().iter().all(|p| on_axis(*p) < 1e-9) {
            continue;
        }
        faces.push(TrimmedNurbsSurface::untrimmed(NurbsSurface::revolve(&piece, origin, axis, angle)?));
    }
    if let Some((middle, normal)) = curve.plane().filter(|_| ends) {
        let way = axis.cross(middle - origin) * angle.signum();
        if normal.dot(way) > 0.0 {
            faces = faces.iter().map(TrimmedNurbsSurface::reversed).collect();
        }
        if angle.abs() < TAU - 1e-9 {
            faces.push(flat_face(curve, &[], -way)?);
            let mut end = curve.clone();
            let k = axis.normalize();
            let (sin, cos) = angle.sin_cos();
            let turn = |v: DVec3| v * cos + k.cross(v) * sin + k * (k.dot(v) * (1.0 - cos));
            for h in end.control_points_hom_mut() {
                let p = origin + turn(h.truncate() / h.w - origin);
                *h = DVec4::new(p.x * h.w, p.y * h.w, p.z * h.w, h.w);
            }
            faces.push(flat_face(&end, &[], turn(way))?);
        }
    }
    Ok(faces)
}

/// The six sides of a box, with their normals outwards.
pub fn box_faces(min: DVec3, max: DVec3) -> Result<Vec<TrimmedNurbsSurface>, GeomError> {
    let base = [DVec3::new(min.x, min.y, min.z), DVec3::new(max.x, min.y, min.z), DVec3::new(max.x, max.y, min.z), DVec3::new(min.x, max.y, min.z)];
    let outline = NurbsCurve::polyline(&[base[0], base[1], base[2], base[3], base[0]])?;
    extrude_faces(&outline, DVec3::Z * (max.z - min.z), true)
}

#[cfg(test)]
mod tests {
    use super::*;

    fn volume(faces: &[TrimmedNurbsSurface]) -> f64 {
        let m = tessellate_faces(faces, 48, 48);
        let p = |i: u32| m.positions[i as usize];
        m.triangles.iter().map(|t| p(t[0]).dot(p(t[1]).cross(p(t[2])))).sum::<f64>() / 6.0
    }

    fn frame() -> Axis3 {
        Axis3::from_origin_z(DVec3::new(1.0, -2.0, 0.5), DVec3::new(0.3, 0.5, 0.8).normalize()).unwrap()
    }

    #[test]
    fn closed_shapes_have_their_volume_and_outward_normals() {
        let pi = std::f64::consts::PI;
        let sides = box_faces(DVec3::new(-1.0, 0.0, 2.0), DVec3::new(2.0, 4.0, 4.0)).unwrap();
        assert!(sides.len() == 6 && sides.iter().all(TrimmedNurbsSurface::is_whole));
        assert!((volume(&sides) - 24.0).abs() < 1e-9);
        let f = frame();
        let circle = NurbsCurve::circle(f, 1.5).unwrap();
        for way in [f.z_axis * 3.0, -f.z_axis * 3.0] {
            let tube = extrude_faces(&circle, way, true).unwrap();
            assert_eq!(tube.len(), 3);
            assert!((volume(&tube) - pi * 1.5 * 1.5 * 3.0).abs() < 0.1, "{}", volume(&tube));
        }
        let ring = NurbsCurve::circle(Axis3 { origin: f.origin + f.x_axis * 4.0, x_axis: f.x_axis, y_axis: f.z_axis, z_axis: -f.y_axis }, 1.0).unwrap();
        for (angle, faces) in [(TAU, 1), (-FRAC_PI_2, 3), (2.0, 3)] {
            let torus = revolve_faces(&ring, f.origin, f.z_axis, angle, true).unwrap();
            assert_eq!(torus.len(), faces);
            let exact = pi * 4.0 * f64::abs(angle);
            assert!((volume(&torus) - exact).abs() < 0.01 * exact, "{angle} {} {exact}", volume(&torus));
        }
    }

    #[test]
    fn basic_surfaces_keep_every_point_of_their_trims() {
        let f = frame();
        let shapes = [
            BasicSurface::Cylinder(Cylinder::with_frame(f, 2.0, 3.0).unwrap()),
            BasicSurface::Cone(Cone::with_frame(f, 0.4, 3.0).unwrap()),
            BasicSurface::Sphere(Sphere::with_frame(f, 2.0).unwrap()),
            BasicSurface::Torus(Torus::with_frame(f, 3.0, 1.0).unwrap()),
        ];
        let around = |x: f64, y: f64, r: f64| -> Vec<DVec2> {
            (0..40).map(|k| (TAU * f64::from(k) / 40.0).sin_cos()).map(|(s, c)| DVec2::new(x + r * c, y + r * s)).collect()
        };
        let outer = [DVec2::new(1.0, 0.1), DVec2::new(5.0, 0.2), DVec2::new(5.5, 1.3), DVec2::new(1.2, 1.2)];
        for shape in &shapes {
            let on = |p: DVec2| match shape {
                BasicSurface::Plane(s) => s.evaluate(p.x, p.y),
                BasicSurface::Cylinder(s) => s.evaluate(p.x, p.y),
                BasicSurface::Cone(s) => s.evaluate(p.x, p.y),
                BasicSurface::Sphere(s) => s.evaluate(p.x, p.y),
                BasicSurface::Torus(s) => s.evaluate(p.x, p.y),
            };
            for same in [true, false] {
                let hole = around(3.0, 0.7, 0.2);
                let face = shape.trimmed(&outer, std::slice::from_ref(&hole), same).unwrap();
                let is = |p: DVec2| face.surface.evaluate(p.x, p.y);
                for (want, l) in [(&outer[..], &face.outer_loop), (&hole[..], &face.inner_loops[0])] {
                    for p in want {
                        let near = l.points_uv.iter().map(|q| (is(*q).point - on(*p).point).length()).fold(f64::MAX, f64::min);
                        assert!(near < 1e-9, "{shape:?} {near}");
                    }
                }
                let m = face.tessellate(20, 20);
                let (at, p) = (m.positions[30], m.normals[30]);
                let nearest = (0..400).map(|i| DVec2::new(1.0 + 4.5 * f64::from(i % 20) / 19.0, 0.1 + 1.2 * f64::from(i / 20) / 19.0));
                let nearest = nearest.min_by(|a, b| (on(*a).point - at).length().total_cmp(&(on(*b).point - at).length())).unwrap();
                assert_eq!(on(nearest).normal().unwrap().dot(p) > 0.0, same, "{shape:?}");
            }
        }
    }
}
