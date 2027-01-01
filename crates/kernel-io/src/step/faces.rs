//! Faces on planes, cylinders, cones, spheres, tori, and pulled and turned curves.

use std::f64::consts::TAU;

use kernel_geom::{
    Axis3, BasicSurface, Cone, Cylinder, NurbsCurve, NurbsSurface, Sphere, Torus,
    TrimmedNurbsSurface, extrude_curve_to_nurbs,
};
use kernel_math::{DVec3, DVec4};

use crate::step::assembly::RigidTf;
use crate::step::geometry::{resolve_axis1, resolve_axis3, resolve_point, resolve_vector};
use crate::step::parse::StepVal;
use crate::step::periodic::{PeriodicKind, periodic_face_uv};
use crate::step::read::Reader;

fn range_of(values: impl Iterator<Item = f64>) -> (f64, f64) {
    values.fold((f64::INFINITY, f64::NEG_INFINITY), |(lo, hi), v| {
        (lo.min(v), hi.max(v))
    })
}

impl Reader<'_> {
    /// The point and direction of a `LINE`.
    fn line(&self, id: usize, tf: RigidTf) -> Option<(DVec3, DVec3)> {
        let args = self.part(id, "LINE")?;
        let p = resolve_point(self.entities, args.get(1)?.as_ref()?, self.scale)?;
        let d = resolve_vector(self.entities, args.get(2)?.as_ref()?, 1.0)?;
        Some((tf.apply_point(p), tf.apply_vec(d).normalize()))
    }

    fn axis(&self, id: usize, tf: RigidTf) -> Option<Axis3> {
        Some(tf.apply_axis(resolve_axis3(self.entities, id, self.scale)?))
    }

    /// A whole curve that is swept, other than a `LINE`, which has no ends.
    fn profile(&self, id: usize, tf: RigidTf) -> Option<NurbsCurve> {
        for wrapper in [
            "SURFACE_CURVE",
            "SEAM_CURVE",
            "INTERSECTION_CURVE",
            "TRIMMED_CURVE",
        ] {
            if let Some(inner) = self.arg(id, wrapper, 1) {
                return self.profile(inner, tf);
            }
        }
        let length = |v: Option<&StepVal>| Some(v?.as_f64()? * self.scale);
        if let Some(c) = self.part(id, "CIRCLE") {
            return NurbsCurve::circle(self.axis(c.get(1)?.as_ref()?, tf)?, length(c.get(2))?).ok();
        }
        if let Some(e) = self.part(id, "ELLIPSE") {
            let frame = self.axis(e.get(1)?.as_ref()?, tf)?;
            let (a, b) = (length(e.get(2))?, length(e.get(3))?);
            let mut c = NurbsCurve::circle(frame, a).ok()?;
            for h in c.control_points_hom_mut() {
                let d = h.truncate() / h.w - frame.origin;
                let p = h.truncate() / h.w + frame.y_axis * (d.dot(frame.y_axis) * (b / a - 1.0));
                *h = DVec4::new(p.x * h.w, p.y * h.w, p.z * h.w, h.w);
            }
            return Some(c);
        }
        if let Some(list) = self.part(id, "POLYLINE").and_then(|p| p.get(1)?.as_list()) {
            let point = |v: &StepVal| resolve_point(self.entities, v.as_ref()?, self.scale);
            let pts: Option<Vec<DVec3>> = list
                .iter()
                .map(|v| Some(tf.apply_point(point(v)?)))
                .collect();
            return NurbsCurve::polyline(&pts?).ok();
        }
        self.curve(id, tf, self.scale)
    }

    /// A swept surface, large enough for a face with these points on its boundary.
    pub(crate) fn swept(&self, id: usize, tf: RigidTf, face: &[DVec3]) -> Option<NurbsSurface> {
        if let Some(args) = self.part(id, "SURFACE_OF_LINEAR_EXTRUSION") {
            let curve = args.get(1)?.as_ref()?;
            let way = tf.apply_vec(resolve_vector(
                self.entities,
                args.get(2)?.as_ref()?,
                self.scale,
            )?);
            let way = way.normalize();
            if let Some((origin, along)) = self.line(curve, tf) {
                let up = (way - along * way.dot(along)).normalize();
                let range = |d: DVec3| range_of(face.iter().map(|p| (*p - origin).dot(d)));
                return NurbsSurface::plane(origin, along, up, range(along), range(up)).ok();
            }
            let mut curve = self.profile(curve, tf)?;
            let points = curve.control_points_hom();
            let (c0, c1) = range_of(points.iter().map(|h| (h.truncate() / h.w).dot(way)));
            let (f0, f1) = range_of(face.iter().map(|p| p.dot(way)));
            for h in curve.control_points_hom_mut() {
                let by = way * ((f0 - c1) * h.w);
                *h = DVec4::new(h.x + by.x, h.y + by.y, h.z + by.z, h.w);
            }
            return extrude_curve_to_nurbs(&curve, way, (f1 - c0) - (f0 - c1)).ok();
        }
        let args = self.part(id, "SURFACE_OF_REVOLUTION")?;
        let curve = args.get(1)?.as_ref()?;
        let (o, d) = resolve_axis1(self.entities, args.get(2)?.as_ref()?, self.scale)?;
        let axis = Axis3::from_origin_z(tf.apply_point(o), tf.apply_vec(d).normalize()).ok()?;
        let curve = match self.line(curve, tf) {
            Some((o, d)) => turned_line(o, d, axis, face)?,
            None => self.profile(curve, tf)?,
        };
        NurbsSurface::revolve(&curve, axis.origin, axis.z_axis, TAU).ok()
    }

    /// A face on a round surface, by the angles of its boundary loops, the outer one first. Loops
    /// run against the clock around the face. `None` for a surface of another kind.
    pub(crate) fn round_face(
        &self,
        id: usize,
        tf: RigidTf,
        loops: &[Vec<DVec3>],
        same_sense: bool,
    ) -> Option<Result<TrimmedNurbsSurface, String>> {
        let args = |kind| self.part(id, kind);
        let length = |args: &[StepVal], i: usize| Some(args.get(i)?.as_f64()? * self.scale);
        let frame = |args: &[StepVal]| self.axis(args.get(1)?.as_ref()?, tf);
        let found = if let Some(a) = args("CYLINDRICAL_SURFACE") {
            let s = || Cylinder::with_frame(frame(a)?, length(a, 2)?, 1.0).ok();
            s().map(|s| (PeriodicKind::Cylinder, s.frame, BasicSurface::Cylinder(s)))
        } else if let Some(a) = args("CONICAL_SURFACE") {
            let s = || {
                let (mut ax, r) = (frame(a)?, length(a, 2)?);
                let half = a.get(3)?.as_f64()? * self.angle;
                // The parameters start at the apex.
                ax.origin -= ax.z_axis * (r / half.tan());
                Cone::with_frame(ax, half, 1.0).ok()
            };
            s().map(|s| (PeriodicKind::Cone, s.frame, BasicSurface::Cone(s)))
        } else if let Some(a) = args("SPHERICAL_SURFACE") {
            let s = || Sphere::with_frame(frame(a)?, length(a, 2)?).ok();
            s().map(|s| {
                (
                    PeriodicKind::Sphere { radius: s.radius },
                    s.frame,
                    BasicSurface::Sphere(s),
                )
            })
        } else {
            let a = args("TOROIDAL_SURFACE")?;
            let s = || Torus::with_frame(frame(a)?, length(a, 2)?, length(a, 3)?).ok();
            s().map(|s| {
                (
                    PeriodicKind::Torus {
                        major: s.major_radius,
                    },
                    s.frame,
                    BasicSurface::Torus(s),
                )
            })
        };
        let face = || {
            let (kind, frame, surface) = found.ok_or("its surface cannot be read")?;
            let (outer, holes) = periodic_face_uv(kind, frame, loops, same_sense)
                .ok_or("its boundary is not closed")?;
            surface
                .trimmed(&outer, &holes, true)
                .map_err(|e| e.to_string())
        };
        Some(face())
    }
}

/// The part of an endless line that sweeps over `face` when it turns around an axis.
fn turned_line(origin: DVec3, dir: DVec3, ax: Axis3, face: &[DVec3]) -> Option<NurbsCurve> {
    let rel = origin - ax.origin;
    let dz = dir.dot(ax.z_axis);
    let (lo, hi) = if dz.abs() > 1e-9 {
        let z0 = rel.dot(ax.z_axis);
        range_of(
            face.iter()
                .map(|&p| ((p - ax.origin).dot(ax.z_axis) - z0) / dz),
        )
    } else {
        // A flat ring: match radii on the side of the axis where the line starts.
        let near = -rel.dot(dir);
        let perp = rel - ax.z_axis * rel.dot(ax.z_axis);
        let m2 = (perp + dir * near).length_squared();
        let side = if near <= 1e-9 { 1.0 } else { -1.0 };
        range_of(face.iter().map(|&p| {
            let d = p - ax.origin;
            let r2 = d.dot(ax.x_axis).powi(2) + d.dot(ax.y_axis).powi(2);
            near + side * (r2 - m2).max(0.0).sqrt()
        }))
    };
    NurbsCurve::line(origin + dir * lo, origin + dir * hi).ok()
}
