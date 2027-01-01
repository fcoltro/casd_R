//! Faces of STEP files on surfaces that are not written as B-splines: planes, round surfaces, and
//! curves that are pulled along a line or turned around an axis. All of them become exact NURBS.

use std::f64::consts::{FRAC_PI_2, PI, TAU};

use kernel_geom::{
    Axis3, BasicSurface, Cone, Cylinder, NurbsCurve, NurbsSurface, Sphere, Torus,
    TrimmedNurbsSurface, extrude_curve_to_nurbs,
};
use kernel_math::{DVec2, DVec3, DVec4};

use crate::part21::{RigidTf, StepVal, resolve_axis1, resolve_axis3, resolve_point, resolve_vector};
use crate::step_nurbs::Reader;

fn range_of(values: impl Iterator<Item = f64>) -> (f64, f64) {
    values.fold((f64::INFINITY, f64::NEG_INFINITY), |(lo, hi), v| (lo.min(v), hi.max(v)))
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
        for wrapper in ["SURFACE_CURVE", "SEAM_CURVE", "INTERSECTION_CURVE", "TRIMMED_CURVE"] {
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
            let pts: Option<Vec<DVec3>> = list.iter().map(|v| Some(tf.apply_point(point(v)?))).collect();
            return NurbsCurve::polyline(&pts?).ok();
        }
        self.curve(id, tf, self.scale)
    }

    /// A swept surface, large enough for a face with these points on its boundary.
    pub(crate) fn swept(&self, id: usize, tf: RigidTf, face: &[DVec3]) -> Option<NurbsSurface> {
        if let Some(args) = self.part(id, "SURFACE_OF_LINEAR_EXTRUSION") {
            let curve = args.get(1)?.as_ref()?;
            let way = tf.apply_vec(resolve_vector(self.entities, args.get(2)?.as_ref()?, self.scale)?);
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
            s().map(|s| (PeriodicKind::Sphere { radius: s.radius }, s.frame, BasicSurface::Sphere(s)))
        } else {
            let a = args("TOROIDAL_SURFACE")?;
            let s = || Torus::with_frame(frame(a)?, length(a, 2)?, length(a, 3)?).ok();
            s().map(|s| (PeriodicKind::Torus { major: s.major_radius }, s.frame, BasicSurface::Torus(s)))
        };
        let face = || {
            let (kind, frame, surface) = found.ok_or("its surface cannot be read")?;
            let (outer, holes) =
                periodic_face_uv(kind, frame, loops, same_sense).ok_or("its boundary is not closed")?;
            surface.trimmed(&outer, &holes, true).map_err(|e| e.to_string())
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
        range_of(face.iter().map(|&p| ((p - ax.origin).dot(ax.z_axis) - z0) / dz))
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

/// Analytic surfaces whose `u` (and, for the torus, `v`) parameter wraps every `2π`.
#[derive(Debug, Clone, Copy)]
enum PeriodicKind {
    Cylinder,
    /// Frame origin at the apex, `v` measured along the axis.
    Cone,
    Sphere {
        radius: f64,
    },
    Torus {
        major: f64,
    },
}

impl PeriodicKind {
    /// Maps a surface point to raw `(u, v)`. The flag is true at a pole or apex, where `u` is undefined.
    fn project(self, ax: Axis3, p: DVec3) -> (DVec2, bool) {
        let d = p - ax.origin;
        let (x, y, z) = (d.dot(ax.x_axis), d.dot(ax.y_axis), d.dot(ax.z_axis));
        let r = x.hypot(y);
        let u = y.atan2(x);
        match self {
            Self::Cylinder => (DVec2::new(u, z), false),
            Self::Cone => {
                let singular = r < 1e-6;
                (DVec2::new(u, if singular { 0.0 } else { z }), singular)
            }
            Self::Sphere { radius } => {
                if r < 1e-6 * radius.max(1.0) {
                    (DVec2::new(u, FRAC_PI_2.copysign(z)), true)
                } else {
                    (DVec2::new(u, (z / radius).clamp(-1.0, 1.0).asin()), false)
                }
            }
            Self::Torus { major } => (DVec2::new(u, z.atan2(r - major)), false),
        }
    }
}

/// Boundary loop unwrapped into continuous `(u, v)`.
struct UvLoop {
    /// For a winding loop the first point is repeated at the end, offset by the full turn.
    pts: Vec<DVec2>,
    /// Net turns in `u` and `v`; both zero for a loop that closes in the parameter plane.
    turns: [i32; 2],
}

impl UvLoop {
    fn winds(&self) -> bool {
        self.turns != [0, 0]
    }

    /// Moves the start of a loop winding along `axis` to point `k`, keeping it continuous.
    fn rotate_start(&mut self, axis: usize, k: usize) {
        let n = self.pts.len() - 1;
        let period = f64::from(self.turns[axis]) * TAU;
        let rotated = (0..=n)
            .map(|i| {
                let mut p = self.pts[(k + i) % n];
                p[axis] += period * ((k + i) / n) as f64;
                p
            })
            .collect();
        self.pts = rotated;
    }

    fn reverse(&mut self) {
        self.pts.reverse();
        self.turns = self.turns.map(|t| -t);
    }
}

fn wrap_pi(a: f64) -> f64 {
    a - (a / TAU).round() * TAU
}

fn uv_bounds(pts: &[DVec2]) -> (DVec2, DVec2) {
    pts.iter().fold(
        (DVec2::splat(f64::INFINITY), DVec2::splat(f64::NEG_INFINITY)),
        |(lo, hi), &p| (lo.min(p), hi.max(p)),
    )
}

/// Unwraps one 3D loop. `ccw` states that the face interior lies to the left of the loop when
/// looking against the natural surface normal, which decides which way `u` jumps across a pole.
fn unwrap_periodic_loop(kind: PeriodicKind, ax: Axis3, pts: &[DVec3], ccw: bool) -> Option<UvLoop> {
    let raw: Vec<(DVec2, bool)> = pts.iter().map(|&p| kind.project(ax, p)).collect();
    let n = raw.len();
    let start = raw.iter().position(|&(_, singular)| !singular)?;
    let first = raw[start].0;
    let mut out = vec![first];
    let mut prev = first;
    let mut pole_v: Option<f64> = None;
    for i in 1..=n {
        let (p, singular) = raw[(start + i) % n];
        if singular {
            pole_v = Some(p.y);
            continue;
        }
        let mut du = wrap_pi(p.x - prev.x);
        if let Some(v) = pole_v.take() {
            // The interior is west of a northbound path and east of a southbound one.
            let mut positive = (v > 0.0) != ccw;
            if du.abs() < 1e-6 {
                // In and out along one seam: undo the turn already made, if there was one.
                du = 0.0;
                let made = prev.x - first.x;
                if made.abs() > PI {
                    positive = made < 0.0;
                }
            }
            if positive && du <= 0.0 {
                du += TAU;
            } else if !positive && du >= 0.0 {
                du -= TAU;
            }
            out.push(DVec2::new(prev.x, v));
            out.push(DVec2::new(prev.x + du, v));
        }
        let v = if matches!(kind, PeriodicKind::Torus { .. }) {
            prev.y + wrap_pi(p.y - prev.y)
        } else {
            p.y
        };
        prev = DVec2::new(prev.x + du, v);
        out.push(prev);
    }
    let turns = [
        ((prev.x - first.x) / TAU).round() as i32,
        ((prev.y - first.y) / TAU).round() as i32,
    ];
    if turns == [0, 0] {
        out.pop();
    }
    Some(UvLoop { pts: out, turns })
}

/// Projects the boundary loops of a periodic face into one closed outer `(u, v)` polygon plus holes.
///
/// Faces written without a seam edge have boundary loops that wind around the surface. Two such
/// loops are joined into a band, and a single one is closed over the pole or apex it surrounds.
/// With no loops at all, the whole closed surface is returned.
fn periodic_face_uv(
    kind: PeriodicKind,
    ax: Axis3,
    loops: &[Vec<DVec3>],
    ccw: bool,
) -> Option<(Vec<DVec2>, Vec<Vec<DVec2>>)> {
    let mut uv: Vec<UvLoop> = loops
        .iter()
        .filter_map(|l| unwrap_periodic_loop(kind, ax, l, ccw))
        .collect();
    if uv.is_empty() {
        let (v0, v1) = match kind {
            PeriodicKind::Sphere { .. } => (-FRAC_PI_2, FRAC_PI_2),
            PeriodicKind::Torus { .. } => (0.0, TAU),
            PeriodicKind::Cylinder | PeriodicKind::Cone => return None,
        };
        let full = vec![
            DVec2::new(0.0, v0),
            DVec2::new(TAU, v0),
            DVec2::new(TAU, v1),
            DVec2::new(0.0, v1),
        ];
        return Some((full, Vec::new()));
    }

    let mut outer = uv.remove(uv.iter().position(UvLoop::winds).unwrap_or(0));
    if outer.winds() {
        let axis = usize::from(outer.turns[0] == 0);
        let partner = uv
            .iter()
            .position(|l| l.turns[axis].abs() == outer.turns[axis].abs() && l.turns[1 - axis] == 0)
            .map(|i| uv.remove(i));

        // Put the artificial seam where it does not cross a hole.
        let hole_spans: Vec<(f64, f64)> = uv
            .iter()
            .map(|l| {
                let (lo, hi) = uv_bounds(&l.pts);
                (0.5 * (lo[axis] + hi[axis]), 0.5 * (hi[axis] - lo[axis]))
            })
            .collect();
        let clear = |p: &DVec2| {
            hole_spans
                .iter()
                .all(|&(mid, half)| wrap_pi(p[axis] - mid).abs() > half + 1e-9)
        };
        if let Some(k) = outer.pts.iter().position(clear)
            && k + 1 < outer.pts.len()
        {
            outer.rotate_start(axis, k);
        }

        let forward = outer.turns[axis] > 0;
        let (seam_start, seam_end) = (outer.pts[0], *outer.pts.last()?);
        if let Some(mut other) = partner {
            if (other.turns[axis] > 0) == forward {
                other.reverse();
            }
            let dist = |p: &DVec2| wrap_pi(p[axis] - seam_end[axis]).abs();
            let k = (0..other.pts.len() - 1)
                .min_by(|&a, &b| dist(&other.pts[a]).total_cmp(&dist(&other.pts[b])))?;
            other.rotate_start(axis, k);
            let mut by = DVec2::ZERO;
            by[axis] = ((seam_end[axis] - other.pts[0][axis]) / TAU).round() * TAU;
            if matches!(kind, PeriodicKind::Torus { .. }) {
                // Either side of the torus joins the two loops; the interior is on the left.
                let cross = 1 - axis;
                let gap = other.pts[0][cross] - seam_end[cross];
                let positive = (forward == ccw) == (axis == 0);
                by[cross] = if positive {
                    gap.rem_euclid(TAU) - gap
                } else {
                    -(-gap).rem_euclid(TAU) - gap
                };
            }
            outer.pts.extend(other.pts.iter().map(|&p| p + by));
        } else {
            let close_v = match kind {
                PeriodicKind::Sphere { .. } if forward == ccw => FRAC_PI_2,
                PeriodicKind::Sphere { .. } => -FRAC_PI_2,
                PeriodicKind::Cone => 0.0,
                PeriodicKind::Cylinder | PeriodicKind::Torus { .. } => return None,
            };
            outer.pts.push(DVec2::new(seam_end.x, close_v));
            outer.pts.push(DVec2::new(seam_start.x, close_v));
        }
    }

    // Bring every hole onto the same turn as the outer polygon.
    let (lo, hi) = uv_bounds(&outer.pts);
    let mid = (lo + hi) * 0.5;
    let holes = uv
        .into_iter()
        .map(|l| {
            let (hlo, hhi) = uv_bounds(&l.pts);
            let d = mid - (hlo + hhi) * 0.5;
            let by = DVec2::new(
                (d.x / TAU).round() * TAU,
                if matches!(kind, PeriodicKind::Torus { .. }) {
                    (d.y / TAU).round() * TAU
                } else {
                    0.0
                },
            );
            l.pts.into_iter().map(|p| p + by).collect()
        })
        .collect();
    Some((outer.pts, holes))
}
