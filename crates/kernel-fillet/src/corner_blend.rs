//! Alias **Ball Corner / Setback Blend**: closes the gap where three or more fillets meet.
//!
//! Each fillet is cut back to where its rails meet those of its neighbours, plus an optional
//! setback. The open loop, which alternates fillet ends with curves on the faces between them, is
//! then filled by [`fill_surface`].

use kernel_class_a::Continuity;
use kernel_geom::{EdgeSide, NurbsCurve, NurbsSurface, ParametricCurve, ParametricSurface};
use kernel_math::{DVec2, DVec3, solve_dense};
use kernel_variational::{FillOptions, FillResult, FillSide, fill_surface};

use crate::error::FilletError;
use crate::rail::host::Host;

/// A fillet running into the corner, with `u` across and `v` along it, as [`surface_fillet()`]
/// makes them.
///
/// [`surface_fillet()`]: crate::surface_fillet()
#[derive(Debug, Clone)]
pub struct CornerFillet {
    pub surface: NurbsSurface,
    /// The end at the corner: [`EdgeSide::V0`] or [`EdgeSide::V1`].
    pub end: EdgeSide,
    /// Extra distance to cut the fillet back by.
    pub setback: f64,
}

#[derive(Debug, Clone)]
pub struct CornerBlendOptions {
    /// Continuity to the fillets and faces. Use `G1` for circular fillets, whose curvature jumps
    /// at the faces; `G2` needs `G2` fillets.
    pub continuity: Continuity,
    /// Fillet ends closer than this are treated as meeting in a point.
    pub join_tolerance: f64,
    pub fill: FillOptions,
}

impl Default for CornerBlendOptions {
    fn default() -> Self {
        Self {
            continuity: Continuity::G1,
            join_tolerance: 1e-3,
            fill: FillOptions::default(),
        }
    }
}

#[derive(Debug, Clone)]
pub struct CornerBlendResult {
    /// The fillets cut back to the corner patch.
    pub fillets: Vec<NurbsSurface>,
    /// The corner patch. [`FillResult::to_patches`] turns it into four-sided surfaces. Check
    /// `converged` for whether the continuity was reached.
    pub patch: FillResult,
    /// Curves on the faces that bound the patch between fillets `i` and `i + 1`, `None` where those
    /// fillets meet in a point.
    pub face_curves: Vec<Option<NurbsCurve>>,
    /// Radius of the ball all fillet ends lie on, if there is one.
    pub ball_radius: Option<f64>,
}

/// A fillet with its `u` edge on the previous and on the next face.
struct Arm<'a> {
    surface: &'a NurbsSurface,
    at_start: bool,
    /// `u` of the rail on the previous face and on the next face.
    u: [f64; 2],
}

impl Arm<'_> {
    fn corner_v(&self) -> f64 {
        let (a, b) = self.surface.domain_v();
        if self.at_start { a } else { b }
    }

    fn far_v(&self) -> f64 {
        let (a, b) = self.surface.domain_v();
        if self.at_start { b } else { a }
    }

    /// `v` at `distance` along the middle of the fillet from `v`, away from the corner.
    fn walk(&self, v: f64, distance: f64) -> Option<f64> {
        const N: u32 = 200;
        let u = 0.5 * (self.u[0] + self.u[1]);
        let step = (self.far_v() - v) / f64::from(N);
        let (mut left, mut v) = (distance, v);
        for _ in 0..N {
            let speed = self.surface.evaluate(u, v + 0.5 * step).dv.length() * step.abs();
            if speed >= left {
                return Some(v + step * left / speed);
            }
            left -= speed;
            v += step;
        }
        None
    }
}

/// Where the rails `a` (next face) and `b` (previous face) cross, as their `v` parameters.
fn crossing(a: &Arm, b: &Arm, tol: f64) -> Option<DVec2> {
    const N: usize = 48;
    let (ua, ub) = (a.u[1], b.u[0]);
    let lerp = |x: &Arm, i: usize| {
        let (p, q) = x.surface.domain_v();
        p + (q - p) * i as f64 / N as f64
    };
    let pa: Vec<DVec3> = (0..=N)
        .map(|i| a.surface.evaluate(ua, lerp(a, i)).point)
        .collect();
    let pb: Vec<DVec3> = (0..=N)
        .map(|i| b.surface.evaluate(ub, lerp(b, i)).point)
        .collect();
    let (mut i, mut j, mut d) = (0, 0, f64::INFINITY);
    for (k, p) in pa.iter().enumerate() {
        for (l, q) in pb.iter().enumerate() {
            if (*p - *q).length() < d {
                (i, j, d) = (k, l, (*p - *q).length());
            }
        }
    }
    let mut v = DVec2::new(lerp(a, i), lerp(b, j));
    let (da, db) = (a.surface.domain_v(), b.surface.domain_v());
    for _ in 0..40 {
        let (e, f) = (a.surface.evaluate(ua, v.x), b.surface.evaluate(ub, v.y));
        let r = e.point - f.point;
        let (x, y, z) = (e.dv.dot(e.dv), -e.dv.dot(f.dv), f.dv.dot(f.dv));
        let det = x * z - y * y;
        if det <= 1e-12 * x * z {
            break;
        }
        let (g, h) = (e.dv.dot(r), -f.dv.dot(r));
        let next = DVec2::new(
            (v.x - (z * g - y * h) / det).clamp(da.0, da.1),
            (v.y - (x * h - y * g) / det).clamp(db.0, db.1),
        );
        let moved = (next - v).length();
        v = next;
        if moved < 1e-14 {
            break;
        }
    }
    let gap = a.surface.evaluate(ua, v.x).point - b.surface.evaluate(ub, v.y).point;
    (gap.length() <= tol).then_some(v)
}

/// Centre and radius of the sphere through all `points`, if there is one.
fn common_sphere(points: &[DVec3], tol: f64) -> Option<(DVec3, f64)> {
    let origin = points[0];
    let mut a = [0.0; 16];
    let mut b = [0.0; 4];
    for p in points {
        let d = *p - origin;
        let row = [2.0 * d.x, 2.0 * d.y, 2.0 * d.z, 1.0];
        for i in 0..4 {
            for j in 0..4 {
                a[4 * i + j] += row[i] * row[j];
            }
            b[i] += row[i] * d.length_squared();
        }
    }
    if !solve_dense(4, &mut a, &mut b, 1, 1e-300) {
        return None;
    }
    let c = DVec3::new(b[0], b[1], b[2]);
    let r = (b[3] + c.length_squared()).sqrt();
    let centre = origin + c;
    points
        .iter()
        .all(|p| ((*p - centre).length() - r).abs() <= tol)
        .then_some((centre, r))
}

/// Curve on `face` from the end of one rail to the start of the next, leaving and arriving along
/// the rails.
fn face_curve(
    face: &Host,
    from: (DVec3, DVec3),
    to: (DVec3, DVec3),
) -> Result<NurbsCurve, FilletError> {
    let handle = 0.4 * (to.0 - from.0).length();
    let ctrl = [from.0, from.0 + from.1 * handle, to.0 - to.1 * handle, to.0];
    let knots = vec![0.0, 0.0, 0.0, 0.0, 1.0, 1.0, 1.0, 1.0];
    let free = NurbsCurve::new(3, knots, &ctrl, &[1.0; 4])?;
    let (u, v, _, _) = face.surface.closest_point(from.0);
    let start = DVec2::new(u, v);
    let on_face = |t: f64| {
        let q = face.foot_or_search(free.evaluate(t).point, start);
        Ok(face.evaluate(q.x, q.y).point)
    };
    Ok(crate::rail::space::fit_curve(&on_face, false, 1e-7, 32)?.0)
}

/// Blends the corner where `fillets` meet. They are given in order around the corner, and
/// `faces[i]` is the surface between fillets `i` and `i + 1` (the last one closes the circle).
///
/// # Errors
/// [`FilletError::DoesNotFit`] if a setback is longer than its fillet.
pub fn corner_blend(
    fillets: &[CornerFillet],
    faces: &[NurbsSurface],
    options: &CornerBlendOptions,
) -> Result<CornerBlendResult, FilletError> {
    let n = fillets.len();
    if n < 3 || faces.len() != n {
        return Err(FilletError::InvalidParameter(
            "a corner needs at least three fillets and as many faces",
        ));
    }
    if !(options.join_tolerance.is_finite() && options.join_tolerance > 0.0) {
        return Err(FilletError::InvalidParameter("tolerances must be positive"));
    }
    let hosts: Vec<Host> = faces.iter().map(Host::new).collect();
    let mut arms = Vec::with_capacity(n);
    for (i, f) in fillets.iter().enumerate() {
        if !matches!(f.end, EdgeSide::V0 | EdgeSide::V1) {
            return Err(FilletError::InvalidParameter(
                "the corner end of a fillet must be V0 or V1",
            ));
        }
        if !(f.setback.is_finite() && f.setback >= 0.0) {
            return Err(FilletError::InvalidParameter(
                "setback must not be negative",
            ));
        }
        let (u, v) = (f.surface.domain_u(), f.surface.domain_v());
        let distance = |u: f64, face: &NurbsSurface| {
            let p = f.surface.evaluate(u, 0.5 * (v.0 + v.1)).point;
            face.closest_point(p).3
        };
        let (prev, next) = (&faces[(i + n - 1) % n], &faces[i]);
        let straight = distance(u.0, prev) + distance(u.1, next);
        let crossed = distance(u.1, prev) + distance(u.0, next);
        arms.push(Arm {
            surface: &f.surface,
            at_start: f.end == EdgeSide::V0,
            u: if straight <= crossed {
                [u.0, u.1]
            } else {
                [u.1, u.0]
            },
        });
    }

    // Cut each fillet at the crossing that is further from the corner, then set it back.
    let mut cut: Vec<f64> = arms.iter().map(Arm::corner_v).collect();
    for i in 0..n {
        let j = (i + 1) % n;
        if let Some(v) = crossing(&arms[i], &arms[j], options.join_tolerance) {
            for (k, x) in [(i, v.x), (j, v.y)] {
                let further = (x - arms[k].corner_v()).abs() > (cut[k] - arms[k].corner_v()).abs();
                if further {
                    cut[k] = x;
                }
            }
        }
    }
    let mut trimmed = Vec::with_capacity(n);
    for (i, arm) in arms.iter().enumerate() {
        let v = arm
            .walk(cut[i], fillets[i].setback)
            .ok_or(FilletError::DoesNotFit)?;
        cut[i] = v;
        let (u0, u1) = arm.surface.domain_u();
        let (lo, hi) = (v.min(arm.far_v()), v.max(arm.far_v()));
        trimmed.push(arm.surface.sub_patch(u0, u1, lo, hi));
    }

    // Loop: end of fillet 0, curve on face 0, end of fillet 1, ...
    let corner = |i: usize, k: usize| {
        let arm = &arms[i];
        let e = arm.surface.evaluate(arm.u[k], cut[i]);
        let out = if arm.at_start { -e.dv } else { e.dv };
        (e.point, out.normalize())
    };
    let mut sides = Vec::with_capacity(2 * n);
    let mut face_curves = Vec::with_capacity(n);
    for i in 0..n {
        sides.push(FillSide::surface_edge(
            trimmed[i].clone(),
            fillets[i].end,
            options.continuity,
        ));
        let (from, to) = (corner(i, 1), corner((i + 1) % n, 0));
        if (from.0 - to.0).length() <= options.join_tolerance {
            face_curves.push(None);
        } else {
            let c = face_curve(&hosts[i], from, (to.0, -to.1))?;
            sides.push(FillSide::curve_on_surface(
                faces[i].clone(),
                c.clone(),
                options.continuity,
            ));
            face_curves.push(Some(c));
        }
    }

    let ends: Vec<DVec3> = (0..n)
        .flat_map(|i| {
            let (u0, u1) = arms[i].surface.domain_u();
            (0..=6).map(move |k| (i, u0 + (u1 - u0) * f64::from(k) / 6.0))
        })
        .map(|(i, u)| arms[i].surface.evaluate(u, cut[i]).point)
        .collect();
    let ball = if face_curves.iter().all(Option::is_none) {
        common_sphere(&ends, options.join_tolerance)
    } else {
        None
    };
    let mut fill = options.fill.clone();
    fill.loop_tol = fill.loop_tol.max(options.join_tolerance);
    if let Some((centre, r)) = ball {
        // The ball itself is the natural corner, so make the patch touch it in the middle.
        let sum = ends.iter().fold(DVec3::ZERO, |acc, p| acc + (*p - centre));
        if sum.length() > 0.1 * r {
            fill.guide_points.push(centre + sum.normalize() * r);
        }
    }
    Ok(CornerBlendResult {
        patch: fill_surface(&sides, &fill)?,
        fillets: trimmed,
        face_curves,
        ball_radius: ball.map(|b| b.1),
    })
}
