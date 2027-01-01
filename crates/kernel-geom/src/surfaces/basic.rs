//! The basic shapes that other programs write into their files, cut by their trims, as NURBS.

use std::f64::consts::{FRAC_PI_2, TAU};

use kernel_math::{DVec2, DVec3};

use crate::curves::nurbs::NurbsCurve;
use crate::frame::Axis3;
use crate::surfaces::analytic::{Cone, Cylinder, Plane, Sphere, Torus};
use crate::surfaces::nurbs::NurbsSurface;
use crate::surfaces::trimmed::{TrimLoop2D, TrimmedNurbsSurface};
use crate::traits::{GeomError, ParametricSurface};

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
            let surface =
                NurbsSurface::plane(p.origin, p.x_axis, p.y_axis, (lo.x, hi.x), (lo.y, hi.y))?;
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
            Self::Cylinder(s) => {
                profile_line(at(s.radius, lo.y), at(s.radius, hi.y), (lo.y, hi.y))?
            }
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
            let v = if round {
                arc_parameter(p.y - lo.y, (hi.y - lo.y).min(TAU))
            } else {
                p.y
            };
            DVec2::new(arc_parameter(p.x - lo.x, sweep), v)
        };
        // A slanted line over the angles is not straight over the parameters of the NURBS.
        let fine = |l: &[DVec2]| -> Vec<DVec2> {
            let mut all = Vec::new();
            for (i, a) in l.iter().enumerate() {
                let d = l[(i + 1) % l.len()] - *a;
                let slanted = d.x.abs() > 1e-9 && (d.y.abs() > 1e-9);
                let n = if slanted {
                    (d.x.abs().max(if round { d.y.abs() } else { 0.0 }) / 0.02)
                        .ceil()
                        .max(1.0)
                } else {
                    1.0
                };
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
        TrimmedNurbsSurface::with_trim_loops(
            surface,
            TrimLoop2D::new(on(outer), true)?,
            Vec::new(),
        )?
    };
    for h in holes {
        face.add_hole_loop(TrimLoop2D::new(on(h), false)?)?;
    }
    Ok(if same_sense { face } else { face.reversed() })
}

#[cfg(test)]
mod tests {
    use super::*;

    fn frame() -> Axis3 {
        Axis3::from_origin_z(
            DVec3::new(1.0, -2.0, 0.5),
            DVec3::new(0.3, 0.5, 0.8).normalize(),
        )
        .unwrap()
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
            (0..40)
                .map(|k| (TAU * f64::from(k) / 40.0).sin_cos())
                .map(|(s, c)| DVec2::new(x + r * c, y + r * s))
                .collect()
        };
        let outer = [
            DVec2::new(1.0, 0.1),
            DVec2::new(5.0, 0.2),
            DVec2::new(5.5, 1.3),
            DVec2::new(1.2, 1.2),
        ];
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
                let face = shape
                    .trimmed(&outer, std::slice::from_ref(&hole), same)
                    .unwrap();
                let is = |p: DVec2| face.surface.evaluate(p.x, p.y);
                for (want, l) in [
                    (&outer[..], &face.outer_loop),
                    (&hole[..], &face.inner_loops[0]),
                ] {
                    for p in want {
                        let near = l
                            .points_uv
                            .iter()
                            .map(|q| (is(*q).point - on(*p).point).length())
                            .fold(f64::MAX, f64::min);
                        assert!(near < 1e-9, "{shape:?} {near}");
                    }
                }
                let m = face.tessellate(20, 20);
                let (at, p) = (m.positions[30], m.normals[30]);
                let nearest = (0..400).map(|i| {
                    DVec2::new(
                        1.0 + 4.5 * f64::from(i % 20) / 19.0,
                        0.1 + 1.2 * f64::from(i / 20) / 19.0,
                    )
                });
                let nearest = nearest
                    .min_by(|a, b| {
                        (on(*a).point - at)
                            .length()
                            .total_cmp(&(on(*b).point - at).length())
                    })
                    .unwrap();
                assert_eq!(
                    on(nearest).normal().unwrap().dot(p) > 0.0,
                    same,
                    "{shape:?}"
                );
            }
        }
    }
}
