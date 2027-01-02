//! Surfaces of a curve that moves along one or two others.

use kernel_math::{DVec3, DVec4};

use crate::curves::join::join_exact;
use crate::curves::nurbs::NurbsCurve;
use crate::frame::Axis3;
use crate::numeric::h_from;
use crate::surfaces::carry::{Place, Way};
use crate::surfaces::nurbs::NurbsSurface;
use crate::traits::{GeomError, ParametricCurve};

/// How a profile turns on its way.
#[derive(Debug, Clone, Copy, PartialEq)]
pub enum SweepTurn {
    /// With the path, and around it as little as possible.
    Follow,
    /// With the path, while this direction stays up.
    Upright(DVec3),
    /// Not at all.
    Parallel,
}

/// Where the profile starts.
#[derive(Debug, Clone, Copy, PartialEq)]
pub enum SweepSeat {
    /// Where it was drawn: the surface goes through it.
    Drawn,
    /// This frame is put on the start of the path, square to it.
    Start(Axis3),
}

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct SweepOptions {
    pub turn: SweepTurn,
    pub seat: SweepSeat,
    /// The turn around the path from one end to the other, in radians.
    pub twist: f64,
    /// The size at the other end, as a share of that of the profile.
    pub end_size: f64,
    pub tolerance: f64,
}

/// The surfaces of a sweep, one for each smooth piece of the profile on each of the path.
#[derive(Debug, Clone)]
pub struct Swept {
    pub surfaces: Vec<NurbsSurface>,
    /// The whole profile at both ends.
    pub ends: [NurbsCurve; 2],
    /// How far they are off at most.
    pub deviation: f64,
}

/// Stations on each smooth piece of a path.
const STATIONS: usize = 256;

fn turned(v: DVec3, axis: DVec3, angle: f64) -> DVec3 {
    let (s, c) = angle.sin_cos();
    v * c + axis.cross(v) * s + axis * (axis.dot(v) * (1.0 - c))
}

/// Turns `v` as `from` has to turn to become `to`.
fn turned_with(v: DVec3, from: DVec3, to: DVec3) -> DVec3 {
    let axis = from.cross(to);
    let sin = axis.length();
    if sin < 1e-14 {
        return v;
    }
    turned(v, axis / sin, sin.atan2(from.dot(to)))
}

/// How far `d` goes in each of the directions.
fn along(d: DVec3, [x, y, z]: [DVec3; 3]) -> DVec3 {
    DVec3::new(d.dot(x), d.dot(y), d.dot(z))
}

fn bad(why: &'static str) -> GeomError {
    GeomError::InvalidParameter(why)
}

#[derive(Debug, Clone, Copy)]
struct Station {
    t: f64,
    point: DVec3,
    way: DVec3,
    /// Square to the way, and turning around it as little as possible.
    side: DVec3,
    /// The length of the path up to here.
    length: f64,
}

/// One smooth piece of a path, over `0..1`.
struct Piece {
    curve: NurbsCurve,
    stations: Vec<Station>,
    /// What a corner at the start and at the end moves along the way, for each direction.
    slides: [[f64; 3]; 2],
}

impl Piece {
    /// The length of the curve from `a` to `b`.
    fn length(&self, a: f64, b: f64) -> f64 {
        const AT: [(f64, f64); 3] = [
            (-0.774_596_669_241_483_4, 5.0 / 9.0),
            (0.0, 8.0 / 9.0),
            (0.774_596_669_241_483_4, 5.0 / 9.0),
        ];
        let (m, h) = (0.5 * (a + b), 0.5 * (b - a));
        let speed = |x: f64| self.curve.evaluate(m + h * x).d1.length();
        h * AT.iter().map(|(x, w)| w * speed(*x)).sum::<f64>()
    }

    /// Goes on from a station by double reflection (Wang et al. 2008).
    fn after(&self, s: &Station, t: f64) -> Result<Station, GeomError> {
        let e = self.curve.evaluate(t);
        let way = e.d1.normalize();
        if way.length_squared() < 0.25 {
            return Err(bad("the path stops and turns back somewhere"));
        }
        let mirrored = |v: DVec3, by: DVec3| {
            let size = by.length_squared();
            if size > 1e-28 {
                v - by * (2.0 * by.dot(v) / size)
            } else {
                v
            }
        };
        let step = e.point - s.point;
        let (side, then) = if step.length_squared() > 1e-28 {
            (mirrored(s.side, step), mirrored(s.way, step))
        } else {
            (s.side, s.way)
        };
        let side = mirrored(side, way - then);
        Ok(Station {
            t,
            point: e.point,
            way,
            side: (side - way * side.dot(way)).normalize(),
            length: s.length + self.length(s.t, t),
        })
    }

    fn at(&self, t: f64) -> Result<Station, GeomError> {
        let k = ((t * STATIONS as f64) as usize).min(STATIONS - 1);
        self.after(&self.stations[k], t)
    }

    fn lengths(&self) -> (f64, f64) {
        (self.stations[0].length, self.stations[STATIONS].length)
    }

    /// Where a share of the length is.
    fn at_length(&self, share: f64) -> f64 {
        let (a, b) = self.lengths();
        let wanted = a + (b - a) * share;
        let k = (self.stations.partition_point(|s| s.length <= wanted)).clamp(1, STATIONS) - 1;
        let s = &self.stations[k];
        let mut t = s.t + (wanted - s.length) / self.curve.evaluate(s.t).d1.length().max(1e-300);
        for _ in 0..4 {
            let t_in = t.clamp(0.0, 1.0);
            let speed = self.curve.evaluate(t_in).d1.length().max(1e-300);
            t = t_in + (wanted - s.length - self.length(s.t, t_in)) / speed;
        }
        t.clamp(0.0, 1.0)
    }

    fn is_rational(&self) -> bool {
        let w = self.curve.control_points_hom();
        w.iter().any(|h| (h.w - w[0].w).abs() > 1e-9 * w[0].w)
    }
}

struct Path {
    pieces: Vec<Piece>,
    options: SweepOptions,
    length: f64,
    closed: bool,
    /// What closes the last turn of a closed path.
    closing: f64,
    /// The share of the length where the profile is.
    from: f64,
}

impl Path {
    fn new(rail: &NurbsCurve, options: SweepOptions) -> Result<Self, GeomError> {
        let mut pieces: Vec<Piece> = Vec::new();
        for curve in rail.smooth_pieces() {
            let curve = curve.clamped()?.reparameterize(0.0, 1.0)?;
            let e = curve.evaluate(0.0);
            let way = e.d1.normalize();
            if way.length_squared() < 0.25 {
                return Err(bad("the path has no direction at its start"));
            }
            let (side, length) = match pieces.last() {
                Some(p) => {
                    let last = p.stations[STATIONS];
                    (turned_with(last.side, last.way, way), last.length)
                }
                None => {
                    let hint = if way.z.abs() < 0.9 {
                        DVec3::Z
                    } else {
                        DVec3::X
                    };
                    ((hint - way * hint.dot(way)).normalize(), 0.0)
                }
            };
            let first = Station {
                t: 0.0,
                point: e.point,
                way,
                side,
                length,
            };
            let mut piece = Piece {
                curve,
                stations: vec![first],
                slides: [[0.0; 3]; 2],
            };
            for k in 1..=STATIONS {
                let next = piece.after(&piece.stations[k - 1], k as f64 / STATIONS as f64)?;
                piece.stations.push(next);
            }
            pieces.push(piece);
        }
        let n = pieces.len();
        let (first, last) = (pieces[0].stations[0], pieces[n - 1].stations[STATIONS]);
        let length = last.length;
        if length < 1e-12 {
            return Err(bad("the path has no length"));
        }
        let closed = (first.point - last.point).length() < 1e-7 * length;
        let mut closing = 0.0;
        if closed {
            let side = turned_with(last.side, last.way, first.way);
            let angle = side.cross(first.side).dot(first.way);
            closing = angle.atan2(side.dot(first.side));
        }
        let mut path = Self {
            pieces,
            options,
            length,
            closed,
            closing,
            from: 0.0,
        };
        path.miter()?;
        Ok(path)
    }

    /// Cuts the pieces at a corner so that they meet in the plane between them.
    fn miter(&mut self) -> Result<(), GeomError> {
        if self.options.turn == SweepTurn::Parallel {
            return Ok(());
        }
        let n = self.pieces.len();
        for k in 0..n {
            if k + 1 == n && !self.closed {
                break;
            }
            let next = (k + 1) % n;
            let (a, b) = (
                self.pieces[k].stations[STATIONS],
                self.pieces[next].stations[0],
            );
            let between = a.way + b.way;
            if (a.way - b.way).length() < 1e-5 {
                continue;
            }
            if a.way.dot(between) < 0.02 {
                return Err(bad("the path turns back on itself at a corner"));
            }
            let (x, y) = (self.axes(&a)?, self.axes(&b)?);
            let meet = |i: usize| (turned_with(x[i], a.way, b.way) - y[i]).length() < 1e-3;
            if !(meet(0) && meet(1)) {
                return Err(bad(
                    "the path has a corner where the profile cannot stay upright",
                ));
            }
            self.pieces[k].slides[1] = x.map(|d| d.dot(between) / a.way.dot(between));
            self.pieces[next].slides[0] = y.map(|d| d.dot(between) / b.way.dot(between));
        }
        Ok(())
    }

    /// The directions of the profile at a station, before it is twisted and resized.
    fn axes(&self, s: &Station) -> Result<[DVec3; 3], GeomError> {
        let side = match self.options.turn {
            SweepTurn::Follow => turned(s.side, s.way, self.closing * s.length / self.length),
            SweepTurn::Upright(up) => {
                let side = up.normalize().cross(s.way);
                if side.length() < 1e-3 {
                    return Err(bad(
                        "the path runs straight up, so nothing can stay upright",
                    ));
                }
                side.normalize()
            }
            SweepTurn::Parallel => {
                let first = self.pieces[0].stations[0];
                return Ok([first.side, first.way.cross(first.side), first.way]);
            }
        };
        Ok([side, s.way.cross(side), s.way])
    }

    /// The place at a station of a piece.
    fn place(&self, piece: &Piece, s: &Station) -> Result<Place, GeomError> {
        let o = &self.options;
        let share = s.length / self.length;
        // From the end where the profile is towards the other one.
        let back = self.from > 0.5;
        let gone = |x: f64| if back { 1.0 - x } else { x };
        let sign = if back { -1.0 } else { 1.0 };
        let size = |x: f64| 1.0 + (o.end_size - 1.0) * gone(x);
        let size = size(share) / size(self.from);
        let angle = o.twist * sign * (gone(share) - gone(self.from));
        let (a, b) = piece.lengths();
        let along = (s.length - a) / (b - a);
        let axes = self.axes(s)?;
        let slid: [DVec3; 3] = std::array::from_fn(|i| {
            let by = piece.slides[0][i] * (1.0 - along) + piece.slides[1][i] * along;
            axes[i] - s.way * by
        });
        let (sin, cos) = angle.sin_cos();
        Ok([
            s.point,
            (slid[0] * cos + slid[1] * sin) * size,
            (slid[1] * cos - slid[0] * sin) * size,
            slid[2] * size,
        ])
    }

    /// The profile in the directions of the place where it is.
    fn seat(&mut self, profile: &NurbsCurve) -> Result<NurbsCurve, GeomError> {
        let (origin, axes) = match self.options.seat {
            SweepSeat::Start(f) => (f.origin, [f.x_axis, f.y_axis, f.z_axis]),
            SweepSeat::Drawn => {
                let near = profile.outline();
                let (mut best, mut found) = (f64::INFINITY, self.pieces[0].stations[0]);
                for piece in &self.pieces {
                    for s in &piece.stations {
                        let far = near.iter().map(|p| (*p - s.point).length());
                        let far = far.fold(f64::INFINITY, f64::min);
                        if far < best - 1e-9 * self.length {
                            (best, found) = (far, *s);
                        }
                    }
                }
                // Exactly there, where the nearest point of the profile is square to the path.
                let way = |s: &Station| {
                    let p = profile.closest_point(s.point).1;
                    (p - s.point).dot(s.way)
                };
                let piece = (self.pieces.iter())
                    .find(|p| p.lengths().0 <= found.length && found.length <= p.lengths().1)
                    .unwrap_or(&self.pieces[0]);
                for _ in 0..8 {
                    let speed = piece.curve.evaluate(found.t).d1.length().max(1e-300);
                    let t = (found.t + way(&found) / speed).clamp(0.0, 1.0);
                    found = piece.at(t)?;
                }
                self.from = found.length / self.length;
                (found.point, self.axes(&found)?)
            }
        };
        let mut local = profile.clone();
        for h in local.control_points_hom_mut() {
            let (p, w) = (h.truncate() / h.w, h.w);
            let d = p - origin;
            *h = h_from(along(d, axes), w);
        }
        Ok(local)
    }
}

/// How far the points of a curve go in each direction.
fn reach(curve: &NurbsCurve) -> [f64; 3] {
    let most = |of: fn(DVec4) -> f64| {
        let points = curve.control_points_hom().iter();
        points.map(|h| (of(*h) / h.w).abs()).fold(0.0, f64::max)
    };
    [most(|h| h.x), most(|h| h.y), most(|h| h.z)]
}

/// The inner knots of a curve over `0..1`.
fn inner_knots(curve: &NurbsCurve) -> Vec<f64> {
    let inner = curve.knots().iter().copied();
    inner.filter(|k| *k > 1e-9 && *k < 1.0 - 1e-9).collect()
}

/// The curve over `0..1` without weights. One that has some is followed within `tolerance`.
pub(crate) fn without_weights(curve: &NurbsCurve, tolerance: f64) -> Result<NurbsCurve, GeomError> {
    let options = SweepOptions {
        turn: SweepTurn::Parallel,
        seat: SweepSeat::Drawn,
        twist: 0.0,
        end_size: 1.0,
        tolerance,
    };
    let path = Path::new(curve, options)?;
    let mut parts = Vec::new();
    for piece in &path.pieces {
        if !piece.is_rational() {
            parts.push(piece.curve.clone());
            continue;
        }
        let at = |v: f64| {
            let p = piece.curve.evaluate(piece.at_length(v)).point;
            [p, DVec3::ZERO, DVec3::ZERO, DVec3::ZERO]
        };
        parts.push(Way::fit(&at, (3, &[]), [0.0; 3], tolerance)?.middles()?);
    }
    let whole = match &parts[..] {
        [one] => one.clone(),
        several => join_exact(several)?,
    };
    whole.clamped()?.reparameterize(0.0, 1.0)
}

/// Takes a profile along a path. The surfaces have the control points of the profile across, and
/// along the path as few as keep them within the tolerance. Corners of the path are mitred.
pub fn sweep_one_rail(
    rail: &NurbsCurve,
    profile: &NurbsCurve,
    options: &SweepOptions,
) -> Result<Swept, GeomError> {
    let mut path = Path::new(rail, *options)?;
    let local = path.seat(profile)?;
    let across = local.smooth_pieces();
    let reach = reach(&local);
    let (mut surfaces, mut deviation, mut whole) = (Vec::new(), 0.0_f64, Vec::new());
    for piece in &path.pieces {
        // A rational curve is uneven, so that its length makes the better parameter.
        let by_length = piece.is_rational();
        let at = |v: f64| {
            let t = if by_length { piece.at_length(v) } else { v };
            piece.at(t).and_then(|s| path.place(piece, &s))
        };
        for s in &piece.stations {
            path.place(piece, s)?;
        }
        let (a, b) = piece.lengths();
        let knots = inner_knots(&piece.curve)
            .into_iter()
            .map(|k| match by_length {
                true => (piece.at(k).map_or(a, |s| s.length) - a) / (b - a),
                false => k,
            });
        let knots: Vec<f64> = knots.collect();
        let start = at(0.0)?;
        let at = |v: f64| at(v).unwrap_or(start);
        let way = Way::fit(
            &at,
            (piece.curve.degree(), &knots),
            reach,
            options.tolerance,
        )?;
        deviation = deviation.max(way.deviation);
        for c in &across {
            surfaces.push(way.carry(c)?);
        }
        whole.push(way.carry(&local)?);
    }
    let ends = [
        whole[0].extract_iso_v(0.0)?,
        whole[whole.len() - 1].extract_iso_v(1.0)?,
    ];
    Ok(Swept {
        surfaces,
        ends,
        deviation,
    })
}

/// Frames at even distances along a path, from end to end, that turn around it as little as
/// possible. `z` is the way of the path. On a closed one the last comes before the first again.
pub fn frames_along(rail: &NurbsCurve, count: usize) -> Result<Vec<Axis3>, GeomError> {
    let options = SweepOptions {
        turn: SweepTurn::Follow,
        seat: SweepSeat::Drawn,
        twist: 0.0,
        end_size: 1.0,
        tolerance: 0.0,
    };
    let path = Path::new(rail, options)?;
    let last = path.pieces.len() - 1;
    let steps = if path.closed { count } else { count - 1 }.max(1) as f64;
    (0..count)
        .map(|k| {
            let length = path.length * k as f64 / steps;
            let piece = (path.pieces.iter())
                .find(|p| length <= p.lengths().1)
                .unwrap_or(&path.pieces[last]);
            let (a, b) = piece.lengths();
            let s = piece.at(piece.at_length(((length - a) / (b - a)).clamp(0.0, 1.0)))?;
            let [x_axis, y_axis, z_axis] = path.axes(&s)?;
            Ok(Axis3 {
                origin: s.point,
                x_axis,
                y_axis,
                z_axis,
            })
        })
        .collect()
}

/// Two rails that go the same way, over `0..1`.
struct Rails {
    rails: [NurbsCurve; 2],
    /// The direction out of the surface at even places along.
    normals: Vec<DVec3>,
}

impl Rails {
    const STATIONS: usize = 256;

    fn new(a: &NurbsCurve, b: &NurbsCurve) -> Result<Self, GeomError> {
        let [a, mut b] = [a, b].map(|c| c.clamped().and_then(|c| c.reparameterize(0.0, 1.0)));
        let a = a?;
        // Rails that were drawn towards each other go the same way.
        let apart = |b: &NurbsCurve, ta: f64, tb: f64| {
            (a.evaluate(ta).point - b.evaluate(tb).point).length()
        };
        if let Ok(c) = &b
            && apart(c, 0.0, 1.0) + apart(c, 1.0, 0.0) < apart(c, 0.0, 0.0) + apart(c, 1.0, 1.0)
        {
            b = c.reverse().reparameterize(0.0, 1.0);
        }
        let mut out = Self {
            rails: [a, b?],
            normals: Vec::new(),
        };
        for k in 0..=Self::STATIONS {
            let last = out.normals.last().copied();
            let place = out.raw(k as f64 / Self::STATIONS as f64, last)?;
            out.normals.push(place[3]);
        }
        Ok(out)
    }

    /// The first rail, the way to the second, and the two directions square to that, of length one.
    fn raw(&self, s: f64, before: Option<DVec3>) -> Result<Place, GeomError> {
        let [a, b] = [0, 1].map(|k| self.rails[k].evaluate(s));
        let span = b.point - a.point;
        let width = span.length();
        if width < 1e-12 {
            return Err(bad("the two rails meet"));
        }
        let x = span / width;
        let mut z = x.cross(a.d1.normalize() + b.d1.normalize());
        if z.length_squared() < 1e-10 {
            let hint = before.unwrap_or(DVec3::Z);
            z = hint - x * hint.dot(x);
        }
        z = z.normalize();
        if before.is_some_and(|b| z.dot(b) < 0.0) {
            z = -z;
        }
        Ok([a.point, span, z.cross(x).normalize(), z])
    }

    fn at(&self, s: f64) -> Result<Place, GeomError> {
        let k = (s * Self::STATIONS as f64).round() as usize;
        self.raw(s, Some(self.normals[k.min(Self::STATIONS)]))
    }
}

/// Takes a profile along two rails, from one to the other, as wide as they are apart.
pub fn sweep_two_rails(
    rail_a: &NurbsCurve,
    rail_b: &NurbsCurve,
    profile: &NurbsCurve,
    tolerance: f64,
) -> Result<Swept, GeomError> {
    let rails = Rails::new(rail_a, rail_b)?;
    let (p0, p1) = profile.domain();
    let (start, end) = (profile.evaluate(p0).point, profile.evaluate(p1).point);
    let length = (end - start).length();
    if length < 1e-12 {
        return Err(bad("the profile starts and ends at the same point"));
    }
    // A profile that was drawn from one rail to the other, at an end of them, stays as it is. Any
    // other one is set upright between them.
    let near = 1e-3 * length;
    let drawn = [0.0, 1.0].into_iter().find_map(|s| {
        let [o, x, y, z] = rails.at(s).ok()?;
        let meets = |a: DVec3, b: DVec3| (a - o).length() < near && (b - o - x).length() < near;
        let back = meets(end, start);
        (back || meets(start, end)).then_some(([x.normalize(), y, z], back))
    });
    let (axes, back) = drawn.unwrap_or_else(|| {
        let x = (end - start) / length;
        let hint = if x.z.abs() < 0.9 { DVec3::Z } else { DVec3::Y };
        let z = (hint - x * hint.dot(x)).normalize();
        ([x, z.cross(x).normalize(), z], false)
    });
    let mut local = if back {
        profile.reverse()
    } else {
        profile.clone()
    };
    let origin = if back { end } else { start };
    for h in local.control_points_hom_mut() {
        let (d, w) = (h.truncate() / h.w - origin, h.w);
        *h = h_from(along(d, axes) / length, w);
    }
    let place = |s: f64| -> Result<Place, GeomError> {
        let [o, x, y, z] = rails.at(s)?;
        Ok([o, x, y * x.length(), z * x.length()])
    };
    let first = place(0.0)?;
    let mut knots: Vec<f64> = rails.rails.iter().flat_map(inner_knots).collect();
    knots.sort_by(f64::total_cmp);
    let degree = rails
        .rails
        .iter()
        .map(NurbsCurve::degree)
        .max()
        .unwrap_or(3);
    let at = |s: f64| place(s).unwrap_or(first);
    let way = Way::fit(&at, (degree, &knots), reach(&local), tolerance)?;
    let surfaces = local
        .smooth_pieces()
        .iter()
        .map(|c| way.carry(c))
        .collect::<Result<_, _>>()?;
    let whole = way.carry(&local)?;
    Ok(Swept {
        surfaces,
        ends: [whole.extract_iso_v(0.0)?, whole.extract_iso_v(1.0)?],
        deviation: way.deviation,
    })
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::traits::ParametricSurface;

    fn options() -> SweepOptions {
        SweepOptions {
            turn: SweepTurn::Follow,
            seat: SweepSeat::Drawn,
            twist: 0.0,
            end_size: 1.0,
            tolerance: 1e-5,
        }
    }

    fn cubic(points: &[DVec3]) -> NurbsCurve {
        let knots = clamped_knots(points.len());
        NurbsCurve::new(3, knots, points, &vec![1.0; points.len()]).unwrap()
    }

    fn clamped_knots(n: usize) -> Vec<f64> {
        crate::numeric::uniform_knots(3, n - 3, 0.0, 1.0)
    }

    fn v(x: f64, y: f64, z: f64) -> DVec3 {
        DVec3::new(x, y, z)
    }

    fn nearest(s: &NurbsSurface, p: DVec3) -> f64 {
        s.closest_point(p).3
    }

    #[test]
    fn a_profile_stays_where_it_was_drawn_and_the_surface_is_light() {
        // An S-shaped path, where frames from the curvature turn over at the middle.
        let rail = cubic(&[
            v(0., 0., 0.),
            v(2., 2.5, 0.4),
            v(4., -2.5, 0.4),
            v(6., 0., 0.),
        ]);
        let way = rail.evaluate(0.0).d1.normalize();
        let side = way.cross(DVec3::Z).normalize();
        let profile = cubic(&[
            v(0., 0., 0.),
            side * 0.5 + DVec3::Z * 0.5,
            side + DVec3::Z * 0.5,
            side * 1.5,
        ]);
        let swept = sweep_one_rail(&rail, &profile, &options()).unwrap();
        let [s] = &swept.surfaces[..] else { panic!() };
        assert!(
            swept.deviation <= 1e-5 && s.nu() == 4,
            "{}",
            swept.deviation
        );
        assert!(s.nv() <= 36, "{} along", s.nv());
        for k in 0..=20 {
            let t = f64::from(k) / 20.0;
            assert!((s.evaluate(t, 0.0).point - profile.evaluate(t).point).length() < 1e-9);
            assert!((s.evaluate(0.0, t).point - rail.evaluate(t).point).length() < 1e-5);
            // The section keeps its shape and does not turn around the path.
            let (e, r) = (s.evaluate(1.0, t), rail.evaluate(t));
            let d = e.point - r.point;
            assert!((d.length() - 1.5).abs() < 1e-4 && d.dot(r.d1.normalize()).abs() < 1e-4);
            assert!(d.cross(DVec3::Z).length() > 1.2, "it turned over at {t}");
        }
        // Drawn at the other end, the result ends there.
        let back = sweep_one_rail(&rail.reverse(), &profile, &options()).unwrap();
        assert!(nearest(&back.surfaces[0], profile.evaluate(0.7).point) < 1e-6);
        let (a, b) = back.surfaces[0].domain_v();
        let (a, b) = (a.min(b), a.max(b));
        assert!(
            (back.surfaces[0].evaluate(1.0, b).point - profile.evaluate(1.0).point).length() < 1e-9
        );
        assert!(
            (back.surfaces[0].evaluate(1.0, a).point - rail.evaluate(1.0).point).length() > 1.0
        );
    }

    #[test]
    fn a_straight_path_needs_no_more_than_its_ends() {
        let rail = NurbsCurve::line(v(0., 0., 0.), v(0., 0., 5.)).unwrap();
        let circle = NurbsCurve::circle(Axis3::world(DVec3::ZERO), 1.0).unwrap();
        for (end_size, twist, most) in [(1.0, 0.0, 2), (0.5, 0.0, 2), (1.0, 1.5, 7)] {
            let o = SweepOptions {
                end_size,
                twist,
                ..options()
            };
            let swept = sweep_one_rail(&rail, &circle, &o).unwrap();
            let s = &swept.surfaces[0];
            assert!(s.nv() <= most && s.nu() == circle.control_points_hom().len());
            let top = s.evaluate(0.0, 1.0).point;
            assert!((top - v(0., 0., 5.)).length() - end_size < 1e-9);
            assert!((top.y.atan2(top.x) - twist).abs() < 1e-9, "{top:?}");
        }
    }

    #[test]
    fn corners_are_mitred_and_a_closed_path_meets() {
        let corners = [v(0., 0., 0.), v(4., 0., 0.), v(4., 3., 0.), v(0., 3., 0.)];
        let open = NurbsCurve::polyline(&corners).unwrap();
        let closed = NurbsCurve::polyline(&[&corners[..], &corners[..1]].concat()).unwrap();
        let profile = NurbsCurve::line(v(0., 0., 0.), v(0., -0.5, 0.25)).unwrap();
        for (rail, pieces) in [(&open, 3), (&closed, 4)] {
            let swept = sweep_one_rail(rail, &profile, &options()).unwrap();
            assert_eq!(swept.surfaces.len(), pieces);
            for (k, s) in swept.surfaces.iter().enumerate() {
                assert_eq!((s.nu(), s.nv()), (2, 2));
                let next = &swept.surfaces[(k + 1) % pieces];
                if pieces == 4 || k + 1 < pieces {
                    let gap = s.evaluate(1.0, 1.0).point - next.evaluate(1.0, 0.0).point;
                    assert!(gap.length() < 1e-9, "{k}: {gap:?}");
                }
            }
            // Out by half a unit on all sides.
            let at = swept.surfaces[1].evaluate(1.0, 0.0).point;
            assert!((at - v(4.5, -0.5, 0.25)).length() < 1e-9, "{at:?}");
        }
        // A closed curve out of the plane, where the section would come back turned.
        let bent = |k: f64| {
            let a = k * std::f64::consts::TAU;
            v(
                3.0 * a.cos(),
                3.0 * a.sin(),
                (2.0 * a).sin() + (3.0 * a).cos(),
            )
        };
        let points: Vec<DVec3> = (0..=24).map(|k| bent(f64::from(k) / 24.0)).collect();
        let ring = crate::curves::interpolate::interpolate_ep_curve(
            &points,
            3,
            crate::curves::interpolate::Parameterization::ChordLength,
        );
        let ring = ring.unwrap();
        let o = SweepOptions {
            seat: SweepSeat::Start(Axis3::world(DVec3::ZERO)),
            tolerance: 1e-3,
            ..options()
        };
        let swept = sweep_one_rail(&ring, &profile, &o).unwrap();
        let [s] = &swept.surfaces[..] else { panic!() };
        let gap = (s.evaluate(1.0, 0.0).point - s.evaluate(1.0, 1.0).point).length();
        assert!(gap < 0.02, "{gap}");
    }

    #[test]
    fn upright_and_parallel_profiles() {
        // A ramp that turns: upright keeps the top level, and parallel the whole profile.
        let rail = cubic(&[v(0., 0., 0.), v(3., 0., 1.), v(5., 2., 2.), v(5., 5., 3.)]);
        let way = rail.evaluate(0.0).d1.normalize();
        let side = DVec3::Z.cross(way).normalize();
        let profile = NurbsCurve::line(DVec3::ZERO, side).unwrap();
        let upright = SweepOptions {
            turn: SweepTurn::Upright(DVec3::Z),
            ..options()
        };
        let parallel = SweepOptions {
            turn: SweepTurn::Parallel,
            ..options()
        };
        let a = sweep_one_rail(&rail, &profile, &upright).unwrap();
        let b = sweep_one_rail(&rail, &profile, &parallel).unwrap();
        assert_eq!(b.surfaces[0].nv(), 4, "as exact as the path");
        for k in 0..=10 {
            let t = f64::from(k) / 10.0;
            let across = |s: &NurbsSurface| s.evaluate(1.0, t).point - s.evaluate(0.0, t).point;
            assert!(across(&a.surfaces[0]).z.abs() < 1e-5);
            assert!((across(&b.surfaces[0]) - side).length() < 1e-9);
        }
        let up = NurbsCurve::line(v(0., 0., 0.), v(0., 0., 5.)).unwrap();
        assert!(sweep_one_rail(&up, &profile, &upright).is_err());
    }

    #[test]
    fn two_rails_hold_the_profile_between_them() {
        let a = cubic(&[v(0., 0., 0.), v(0., 2., 0.5), v(0., 4., 0.5), v(0., 6., 0.)]);
        let b = cubic(&[v(3., 0., 0.), v(4., 2., 0.), v(4., 4., 1.), v(2., 6., 1.)]);
        let profile = cubic(&[v(0., 0., 0.), v(1., 0., 1.), v(2., 0., 1.), v(3., 0., 0.)]);
        let swept = sweep_two_rails(&a, &b, &profile, 1e-4).unwrap();
        let [s] = &swept.surfaces[..] else { panic!() };
        assert!(
            swept.deviation < 1e-4 && s.nu() == 4 && s.nv() <= 16,
            "{}",
            s.nv()
        );
        for k in 0..=20 {
            let t = f64::from(k) / 20.0;
            assert!((s.evaluate(t, 0.0).point - profile.evaluate(t).point).length() < 1e-9);
            assert!(nearest(s, a.evaluate(t).point) < 2e-4);
            assert!(nearest(s, b.evaluate(t).point) < 2e-4);
        }
    }
}
