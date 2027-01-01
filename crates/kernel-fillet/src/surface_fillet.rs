//! Alias **Surface Fillet**: a blend between two NURBS surfaces along the path of a ball rolling
//! between them, with circular, chordal or curvature-continuous sections.

use kernel_class_a::{Continuity, SurfaceSeamReport};
use kernel_geom::{
    NurbsCurve, NurbsSurface, Parameterization, ParametricCurve, ParametricSurface,
    SurfaceEval, interpolate_ep_curve, principal_curvatures,
};
use kernel_math::{solve_dense, DVec2, DVec3};
use kernel_ssi::{IntersectionPoint, SsiConfig, intersect_surfaces};

use crate::offset::OffsetSurface;
use crate::rail::{
    ArcLength, BlendRail, BlendTolerances, Host, Joint, Section, Takeoff, fit_blend, lift, polynomial_section,
    reject, valid_range,
};
use crate::error::FilletError;

/// Size of a blend along its rail, as a function of the rail fraction `0..=1`.
#[derive(Debug, Clone, PartialEq)]
pub enum SizeLaw {
    Constant(f64),
    Linear { start: f64, end: f64 },
    /// `(fraction, size)` in increasing order. Sizes change smoothly (`C²`) between keys and are
    /// level at each key. On a closed rail the first and last sizes must be equal.
    Keys(Vec<(f64, f64)>),
}

impl SizeLaw {
    pub fn eval(&self, t: f64) -> f64 {
        match self {
            Self::Constant(r) => *r,
            Self::Linear { start, end } => start + (end - start) * t,
            Self::Keys(keys) => {
                let i = keys.partition_point(|k| k.0 <= t);
                match (i.checked_sub(1).and_then(|j| keys.get(j)), keys.get(i)) {
                    (Some(a), Some(b)) => {
                        let x = (t - a.0) / (b.0 - a.0);
                        a.1 + (b.1 - a.1) * x * x * x * (10.0 + x * (6.0 * x - 15.0))
                    }
                    (Some(k), None) | (None, Some(k)) => k.1,
                    (None, None) => f64::NAN,
                }
            }
        }
    }

    fn validate(&self) -> Result<(), FilletError> {
        let good = |r: f64| r.is_finite() && r > 0.0;
        let ok = match self {
            Self::Constant(r) => good(*r),
            Self::Linear { start, end } => good(*start) && good(*end),
            Self::Keys(k) => {
                !k.is_empty()
                    && k.iter().all(|(t, r)| (0.0..=1.0).contains(t) && good(*r))
                    && k.windows(2).all(|w| w[0].0 < w[1].0)
            }
        };
        if ok { Ok(()) } else { Err(FilletError::InvalidRadius) }
    }
}

/// Shape of the fillet's cross-section and the meaning of its size.
#[derive(Debug, Clone, Copy, PartialEq)]
pub enum FilletSection {
    /// Straight line, which only touches both surfaces (`G0`). The size is the radius of the ball
    /// that sets the contact curves, which at a right angle is the distance to the corner.
    Linear,
    /// Circular arc (`G1`). The size is the radius.
    Circular,
    /// Circular arc (`G1`). The size is the distance between the two contact curves, which gives
    /// a band of even width where the angle between the surfaces changes.
    Chordal,
    /// Conic section (`G1`). The size is the radius of the ball that sets the contact curves. At a
    /// form factor of `1.0` it is the arc; see [`FilletSection::Curvature`] for other values.
    Conic { form_factor: f64 },
    /// Polynomial section joining with `G2` or `G3` continuity. The size is the radius of the ball
    /// that sets the contact curves.
    Curvature {
        continuity: Continuity,
        /// `0.1..=2.0`. At `1.0` the section is close to the arc; larger values pull it into the
        /// corner, smaller ones flatten it.
        form_factor: f64,
    },
}

#[derive(Debug, Clone)]
pub struct SurfaceFilletOptions {
    pub section: FilletSection,
    pub size: SizeLaw,
    /// Put the ball on the side opposite to the normal `S_u × S_v` of the first surface.
    pub flip_a: bool,
    /// The same for the second surface.
    pub flip_b: bool,
    /// When the surfaces meet in several places, fillet the one nearest to this point (default:
    /// the longest).
    pub near: Option<DVec3>,
    pub tolerances: BlendTolerances,
}

impl SurfaceFilletOptions {
    pub fn new(section: FilletSection, size: SizeLaw) -> Self {
        Self {
            section,
            size,
            flip_a: false,
            flip_b: false,
            near: None,
            tolerances: BlendTolerances::default(),
        }
    }
}

#[derive(Debug, Clone)]
pub struct SurfaceFilletResult {
    /// `u` runs from the first surface to the second, `v` along the fillet.
    pub surface: NurbsSurface,
    /// Contact curves, at the same `v` on both surfaces. [`BlendRail::trim`] trims a surface back
    /// to its rail.
    pub rail_a: BlendRail,
    pub rail_b: BlendRail,
    /// Measured continuity to each surface.
    pub seam_a: SurfaceSeamReport,
    pub seam_b: SurfaceSeamReport,
    pub is_closed: bool,
    /// Largest distance from the exact sections, measured between the interpolated ones.
    pub max_section_deviation: f64,
    /// Every tolerance is met. Check this: the best surface is returned even if not.
    pub converged: bool,
}

/// Ball in contact with both surfaces.
#[derive(Debug, Clone, Copy)]
struct Contact {
    a: DVec2,
    b: DVec2,
    radius: f64,
}

/// What fixes the ball's size.
#[derive(Debug, Clone, Copy)]
enum Size {
    Radius(f64),
    Chord(f64),
}

impl Size {
    fn value(self) -> f64 {
        match self {
            Self::Radius(x) | Self::Chord(x) => x,
        }
    }

    fn with(self, x: f64) -> Self {
        match self {
            Self::Radius(_) => Self::Radius(x),
            Self::Chord(_) => Self::Chord(x),
        }
    }
}

struct Roller<'a> {
    a: Host<'a>,
    b: Host<'a>,
    /// Side of each surface the ball is on, along its normal.
    side: [f64; 2],
}

impl Roller<'_> {
    /// Contact of the ball whose centre lies in the plane through `origin` with normal `axis`.
    fn solve(&self, origin: DVec3, axis: DVec3, size: Size, start: Contact) -> Option<Contact> {
        let mut c = start;
        let (wa, wb) = (self.a.span(), self.b.span());
        let scale = size.value();
        for _ in 0..40 {
            let off = |host: &Host, side: f64, q: DVec2| {
                let e = OffsetSurface {
                    base: host,
                    offset: side * c.radius,
                }
                .evaluate(q.x, q.y);
                let s = host.evaluate(q.x, q.y);
                s.normal().map(|n| (e, s, n * side))
            };
            let (ca, sa, na) = off(&self.a, self.side[0], c.a)?;
            let (cb, sb, nb) = off(&self.b, self.side[1], c.b)?;
            let gap = ca.point - cb.point;
            let mid = 0.5 * (ca.point + cb.point) - origin;
            let chord = sa.point - sb.point;
            let fit = match size {
                Size::Radius(r) => c.radius - r,
                Size::Chord(w) => (chord.length_squared() - w * w) / w,
            };
            let plane = mid.dot(axis);
            let err = gap.length().max(plane.abs()).max(fit.abs());
            if err < 1e-12 * (scale + mid.length() + ca.point.length()) {
                c.a = self.a.settle(c.a, 1e-9)?;
                c.b = self.b.settle(c.b, 1e-9)?;
                return self.ball_fits(&c).then_some(c);
            }
            let col = [ca.du, ca.dv, -cb.du, -cb.dv, na - nb];
            let along = [ca.du, ca.dv, cb.du, cb.dv, na + nb].map(|d| 0.5 * d.dot(axis));
            let size_row = match size {
                Size::Radius(_) => [0.0, 0.0, 0.0, 0.0, 1.0],
                Size::Chord(w) => {
                    let g = |d: DVec3| 2.0 * chord.dot(d) / w;
                    [g(sa.du), g(sa.dv), -g(sb.du), -g(sb.dv), 0.0]
                }
            };
            let mut m = [0.0; 25];
            for k in 0..5 {
                m[k] = col[k].x;
                m[5 + k] = col[k].y;
                m[10 + k] = col[k].z;
                m[15 + k] = along[k];
                m[20 + k] = size_row[k];
            }
            let mut d = [-gap.x, -gap.y, -gap.z, -plane, -fit];
            if !solve_dense(5, &mut m, &mut d, 1, 1e-300) {
                return None;
            }
            let biggest = [d[0] / wa.x, d[1] / wa.y, d[2] / wb.x, d[3] / wb.y, d[4] / scale]
                .into_iter()
                .fold(0.0_f64, |m, x| m.max(x.abs()));
            let damp = (0.2 / biggest).min(1.0);
            c.a += DVec2::new(d[0], d[1]) * damp;
            c.b += DVec2::new(d[2], d[3]) * damp;
            c.radius += d[4] * damp;
            // Leaving the domain briefly is fine, running away is not.
            self.a.settle(c.a, 0.5)?;
            self.b.settle(c.b, 0.5)?;
            if !(c.radius > 0.0 && c.radius.is_finite()) {
                return None;
            }
        }
        None
    }

    /// The ball is not larger than the hollow it lies in.
    fn ball_fits(&self, c: &Contact) -> bool {
        [(&self.a, self.side[0], c.a), (&self.b, self.side[1], c.b)]
            .into_iter()
            .all(|(host, side, q)| {
                principal_curvatures(&host.evaluate(q.x, q.y))
                    .is_none_or(|(k1, k2)| (side * k1).max(side * k2) * c.radius < 1.0 - 1e-9)
            })
    }
}

/// Path of the centre of a ball of constant size, which sets where sections are taken.
struct Guide {
    centre: NurbsCurve,
    /// Curve parameter and contact parameters (unwrapped) of the traced points.
    points: Vec<(f64, DVec2, DVec2)>,
    /// Curve parameters of the two ends.
    range: (f64, f64),
    radius: f64,
    closed: bool,
}

impl Guide {
    fn trace(roller: &Roller, radius: f64, near: Option<DVec3>) -> Result<Self, FilletError> {
        let extent = |h: &Host| {
            let bb = h.bounding_box();
            (bb.max() - bb.min()).length()
        };
        let step = 0.02 * extent(&roller.a).min(extent(&roller.b));
        let off = |host, side: f64| OffsetSurface {
            base: host,
            offset: side * radius,
        };
        let found = intersect_surfaces(
            &off(&roller.a, roller.side[0]),
            &off(&roller.b, roller.side[1]),
            SsiConfig {
                step_size: step,
                ..SsiConfig::default()
            },
        );
        let length = |p: &[IntersectionPoint]| -> f64 {
            p.windows(2).map(|w| (w[1].point - w[0].point).length()).sum()
        };
        let distance = |p: &[IntersectionPoint], q: DVec3| {
            p.iter().map(|x| (x.point - q).length()).fold(f64::INFINITY, f64::min)
        };
        let branch = found
            .curves
            .into_iter()
            .filter(|c| c.points.len() >= 3)
            .max_by(|x, y| match near {
                Some(q) => distance(&y.points, q).total_cmp(&distance(&x.points, q)),
                None => length(&x.points).total_cmp(&length(&y.points)),
            })
            .ok_or(FilletError::DoesNotFit)?;

        // Drop points crowded by a neighbour, which would make the interpolation wiggle.
        let mut pts = branch.points;
        let n = pts.len();
        let gap = |a: &IntersectionPoint, b: &IntersectionPoint| (a.point - b.point).length();
        if branch.is_closed {
            if n > 4 && gap(&pts[n - 1], &pts[0]) < 0.5 * gap(&pts[n - 2], &pts[n - 1]) {
                pts.pop();
            }
        } else {
            if n > 4 && gap(&pts[n - 1], &pts[n - 2]) < 0.5 * gap(&pts[n - 2], &pts[n - 3]) {
                pts.remove(n - 2);
            }
            if pts.len() > 4 && gap(&pts[0], &pts[1]) < 0.5 * gap(&pts[1], &pts[2]) {
                pts.remove(1);
            }
        }
        // A closed path is continued past both ends, so that the curve is smooth where it closes.
        let n = pts.len();
        let lap = if branch.is_closed { 16 } else { 0 };
        let run: Vec<IntersectionPoint> = if branch.is_closed {
            (0..=n + 2 * lap)
                .map(|i| pts[(i + n * lap - lap) % n])
                .collect()
        } else {
            pts
        };
        let centres: Vec<DVec3> = run.iter().map(|p| p.point).collect();
        let params = kernel_geom::compute_curve_params(&centres, Parameterization::ChordLength);
        let centre = interpolate_ep_curve(&centres, 5, Parameterization::ChordLength)?;
        let mut points: Vec<(f64, DVec2, DVec2)> = Vec::with_capacity(run.len());
        for (p, t) in run.iter().zip(&params) {
            let (mut a, mut b) = (DVec2::new(p.ua, p.va), DVec2::new(p.ub, p.vb));
            if let Some(last) = points.last() {
                a = roller.a.nearest_copy(last.1, a);
                b = roller.b.nearest_copy(last.2, b);
            }
            points.push((*t, a, b));
        }
        let range = (params[lap], params[run.len() - 1 - lap]);
        Ok(Self {
            centre,
            points,
            range,
            radius,
            closed: branch.is_closed,
        })
    }

    /// Fraction of the path's length to curve parameter. The traced points are unevenly spaced, so
    /// the curve parameter itself does not advance smoothly.
    fn path(&self) -> ArcLength<'_> {
        let speed = |t: f64| self.centre.evaluate(t).d1.length();
        ArcLength::new(speed, self.centre.knots(), self.range)
    }

    /// Contact at guide fraction `g` for the given size, which may differ from the guide's own.
    fn contact(&self, roller: &Roller, path: &ArcLength, g: f64, size: Size) -> Option<Contact> {
        let t = path.param(g);
        let i = self
            .points
            .partition_point(|p| p.0 <= t)
            .clamp(1, self.points.len() - 1);
        let (p, q) = (&self.points[i - 1], &self.points[i]);
        let x = (t - p.0) / (q.0 - p.0);
        let start = Contact {
            a: p.1 + (q.1 - p.1) * x,
            b: p.2 + (q.2 - p.2) * x,
            radius: self.radius,
        };
        let e = self.centre.evaluate(t);
        let axis = e.d1.normalize();
        if let Some(c) = roller.solve(e.point, axis, size, start) {
            return Some(c);
        }
        // Walk from the guide's own ball to the requested size.
        let mut c = roller.solve(e.point, axis, Size::Radius(self.radius), start)?;
        let pa = roller.a.evaluate(c.a.x, c.a.y).point;
        let pb = roller.b.evaluate(c.b.x, c.b.y).point;
        let from = match size {
            Size::Radius(_) => self.radius,
            Size::Chord(_) => (pa - pb).length(),
        };
        for k in 1..=8 {
            let s = from + (size.value() - from) * f64::from(k) / 8.0;
            c = roller.solve(e.point, axis, size.with(s), c)?;
        }
        Some(c)
    }
}

fn check_form(form_factor: f64) -> Result<(), FilletError> {
    if (0.1..=2.0).contains(&form_factor) {
        Ok(())
    } else {
        Err(FilletError::InvalidParameter("the form factor must be between 0.1 and 2.0"))
    }
}

/// Builds a fillet between two NURBS surfaces. They do not have to touch: it is enough that a ball
/// of the given size can roll along both. The fillet runs as far as both surfaces reach.
///
/// # Errors
/// [`FilletError::DoesNotFit`] if no ball of that size touches both surfaces on the chosen sides.
pub fn surface_fillet(
    surface_a: &NurbsSurface,
    surface_b: &NurbsSurface,
    options: &SurfaceFilletOptions,
) -> Result<SurfaceFilletResult, FilletError> {
    options.size.validate()?;
    options.tolerances.validate()?;
    let continuity = match options.section {
        FilletSection::Linear => Continuity::G0,
        FilletSection::Circular | FilletSection::Chordal => Continuity::G1,
        FilletSection::Conic { form_factor } => {
            check_form(form_factor)?;
            Continuity::G1
        }
        FilletSection::Curvature {
            continuity,
            form_factor,
        } => {
            if continuity < Continuity::G2 {
                return Err(FilletError::InvalidParameter(
                    "a curvature section needs G2 or G3",
                ));
            }
            check_form(form_factor)?;
            continuity
        }
    };
    let sign = |flip: bool| if flip { -1.0 } else { 1.0 };
    let roller = Roller {
        a: Host::new(surface_a),
        b: Host::new(surface_b),
        side: [sign(options.flip_a), sign(options.flip_b)],
    };
    let typical = options.size.eval(0.5);
    let guide = if options.section == FilletSection::Chordal {
        // The radius that gives the chord depends on the angle between the surfaces, so find a
        // ball that rolls at all and then correct its size in the middle of its path.
        let first = [0.7, 1.0, 0.5, 2.0, 0.25]
            .into_iter()
            .find_map(|f| Guide::trace(&roller, f * typical, options.near).ok())
            .ok_or(FilletError::DoesNotFit)?;
        let middle = first.contact(&roller, &first.path(), 0.5, Size::Chord(typical));
        match middle {
            Some(c) => Guide::trace(&roller, c.radius, options.near).unwrap_or(first),
            None => first,
        }
    } else {
        Guide::trace(&roller, typical, options.near)?
    };
    if guide.closed && (options.size.eval(0.0) - options.size.eval(1.0)).abs() > 1e-12 * typical {
        return Err(FilletError::InvalidParameter(
            "on a closed rail the size must be the same at both ends",
        ));
    }

    let path = guide.path();
    let contact = |g: f64| {
        let x = options.size.eval(g);
        let size = match options.section {
            FilletSection::Chordal => Size::Chord(x),
            _ => Size::Radius(x),
        };
        guide.contact(&roller, &path, g, size)
    };
    let (g0, g1) = valid_range(&|g| contact(g).is_some()).ok_or(FilletError::DoesNotFit)?;
    let closed = guide.closed && g0 == 0.0 && g1 == 1.0;
    let section = |v: f64| {
        let c = contact(g0 + v * (g1 - g0)).ok_or(FilletError::DoesNotFit)?;
        fillet_section(&roller, &c, options.section)
    };
    let fit = fit_blend(
        &section,
        [&roller.a, &roller.b].map(|h| Joint {
            host: Some(*h),
            continuity,
        }),
        closed,
        guide.radius,
        &options.tolerances,
    )?;
    let [Some(rail_a), Some(rail_b)] = fit.rails else {
        return Err(FilletError::DegenerateCorner);
    };
    let [seam_a, seam_b] = fit.reports;
    Ok(SurfaceFilletResult {
        surface: fit.surface,
        rail_a,
        rail_b,
        seam_a,
        seam_b,
        is_closed: closed,
        max_section_deviation: fit.max_section_deviation,
        converged: fit.converged,
    })
}

fn takeoff(
    e: &SurfaceEval,
    normal: DVec3,
    apex: DVec3,
    speed: f64,
    continuity: Continuity,
) -> Takeoff<'_> {
    Takeoff {
        point: e.point,
        target: Some((e, normal)),
        dir: reject(apex - e.point, normal),
        speed,
        continuity,
        crown: 0.0,
    }
}

fn fillet_section(
    roller: &Roller,
    c: &Contact,
    kind: FilletSection,
) -> Result<Section, FilletError> {
    let ea = roller.a.evaluate(c.a.x, c.a.y);
    let eb = roller.b.evaluate(c.b.x, c.b.y);
    let (Some(na), Some(nb)) = (ea.normal(), eb.normal()) else {
        return Err(FilletError::DegenerateCorner);
    };
    let r = c.radius;
    let centre = 0.5 * (ea.point + na * (roller.side[0] * r) + eb.point + nb * (roller.side[1] * r));
    let (ra, rb) = ((ea.point - centre) / r, (eb.point - centre) / r);
    let angle = ra.cross(rb).length().atan2(ra.dot(rb));
    // Near 0 the surfaces are tangent already, near 180° the arc's tangents do not meet.
    if !(1e-4..3.1).contains(&angle) {
        return Err(FilletError::DegenerateCorner);
    }
    let cos = (0.5 * angle).cos();
    let apex = centre + (ra + rb).normalize() * (r / cos);
    let rows = match kind {
        FilletSection::Linear => vec![lift(ea.point, 1.0), lift(eb.point, 1.0)],
        FilletSection::Conic { form_factor } => {
            // How far the top of the section reaches from the chord to the apex.
            let reach = 1.0 - (1.0 - cos / (1.0 + cos)).powf(form_factor);
            vec![lift(ea.point, 1.0), lift(apex, reach / (1.0 - reach)), lift(eb.point, 1.0)]
        }
        FilletSection::Circular | FilletSection::Chordal => {
            vec![lift(ea.point, 1.0), lift(apex, cos), lift(eb.point, 1.0)]
        }
        FilletSection::Curvature {
            continuity,
            form_factor,
        } => {
            // On flat sides the last control point a side defines lies a fraction `reach` of the
            // way to the apex. An arc-length derivative gives `natural`; the form factor moves it
            // between the contact and the apex without ever passing the apex, where the section
            // would fold.
            let (k, n) = if continuity == Continuity::G3 {
                (3.0, 7.0)
            } else {
                (2.0, 5.0)
            };
            let to_apex = r * (0.5 * angle).tan();
            let natural = k / n * r * angle / to_apex;
            let reach = 1.0 - (1.0 - natural).powf(form_factor);
            let speed = reach * to_apex * n / k;
            let side = |e, normal| takeoff(e, normal, apex, speed, continuity);
            polynomial_section(&side(&ea, na), &side(&eb, nb))
        }
    };
    Ok(Section {
        rows,
        uv: [c.a, c.b],
    })
}
