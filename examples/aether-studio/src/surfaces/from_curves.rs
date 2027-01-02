//! Surfaces from curves: lofts, sweeps, pipes and tapered extrusions.

use kernel_geom::{
    Axis3, GeomError, NurbsCurve, NurbsSurface, ParametricCurve, ParametricSurface, SweepOptions,
    SweepSeat, SweepTurn, Swept, TrimmedNurbsSurface, extrude_faces, flat_face,
    interpolate_surface_grid, loft_curves, loft_loop, loft_strips, sweep_one_rail, sweep_two_rails,
};
use kernel_math::DVec3;

use crate::curves::offset::OffsetSteps;
use crate::curves::shape::{circle_of, ends, is_closed, mapped, normal_of, plane_normal};

fn failed(e: impl std::fmt::Display) -> String {
    e.to_string()
}

/// What is wrong, without what kind of error it is.
fn said(e: GeomError) -> String {
    match e {
        GeomError::InvalidParameter(why) => why.into(),
        e => e.to_string(),
    }
}

fn middle(curve: &NurbsCurve) -> DVec3 {
    let p = curve.outline();
    p.iter().copied().fold(DVec3::ZERO, |a, b| a + b) / p.len() as f64
}

/// Flat ends for faces that go from one closed curve to another, which then look outwards.
fn with_ends(
    faces: Vec<TrimmedNurbsSurface>,
    [first, last]: [&NurbsCurve; 2],
    [back, on]: [DVec3; 2],
) -> Result<Vec<TrimmedNurbsSurface>, String> {
    let mut faces = if winding(&faces, on) < 0.0 {
        faces.iter().map(TrimmedNurbsSurface::reversed).collect()
    } else {
        faces
    };
    faces.push(flat_face(first, &[], back).map_err(failed)?);
    faces.push(flat_face(last, &[], on).map_err(failed)?);
    Ok(faces)
}

/// Positive if the faces around a closed curve look outwards, seen along `way`.
fn winding(faces: &[TrimmedNurbsSurface], way: DVec3) -> f64 {
    let points = |s: &NurbsSurface| -> Vec<(DVec3, DVec3)> {
        let (u, v) = (s.domain_u(), s.domain_v());
        let at = |k: u32| s.evaluate(u.0 + (u.1 - u.0) * (f64::from(k) + 0.5) / 8.0, v.0);
        (0..8)
            .map(at)
            .filter_map(|e| Some((e.point, e.normal()? * e.du.length())))
            .collect()
    };
    let all: Vec<_> = faces.iter().flat_map(|f| points(&f.surface)).collect();
    let middle = all.iter().fold(DVec3::ZERO, |a, p| a + p.0) / all.len().max(1) as f64;
    let flat = |d: DVec3| d - way * d.dot(way) / way.length_squared();
    all.iter().map(|(p, n)| flat(*p - middle).dot(*n)).sum()
}

/// What a loft is to look like.
#[derive(Debug, Clone, Copy, Default)]
pub struct LoftWishes {
    /// Straight from each curve to the next, with an edge along those in between.
    pub straight: bool,
    /// From the last curve on to the first.
    pub around: bool,
    /// Flat ends for closed curves.
    pub ends: bool,
}

/// A surface through curves, one face for each of their smooth pieces if they all have as many.
pub fn loft(curves: &[NurbsCurve], wishes: LoftWishes) -> Result<Vec<TrimmedNurbsSurface>, String> {
    let pieces: Vec<Vec<NurbsCurve>> = curves.iter().map(NurbsCurve::smooth_pieces).collect();
    let n = pieces[0].len();
    // Around a loop only whole curves come back as they were.
    let rows: Vec<Vec<&NurbsCurve>> = if pieces.iter().all(|p| p.len() == n) && !wishes.around {
        (0..n)
            .map(|k| pieces.iter().map(|p| &p[k]).collect())
            .collect()
    } else {
        vec![curves.iter().collect()]
    };
    let faces = if wishes.straight {
        let mut faces = Vec::new();
        for mut row in rows {
            if wishes.around && row.len() > 2 {
                row.push(row[0]);
            }
            for pair in row.windows(2) {
                faces.push(loft_curves(pair, 1).map_err(said)?);
            }
        }
        faces
    } else if wishes.around {
        vec![loft_loop(&rows[0]).map_err(said)?]
    } else {
        loft_strips(&rows, 3).map_err(said)?
    };
    let faces = faces
        .into_iter()
        .map(TrimmedNurbsSurface::untrimmed)
        .collect();
    if !wishes.ends || wishes.around {
        return Ok(faces);
    }
    if !curves.iter().all(is_closed) {
        return Err("Closed ends need closed curves".into());
    }
    let (first, last) = (&curves[0], &curves[curves.len() - 1]);
    let m: Vec<DVec3> = curves.iter().map(middle).collect();
    let ways = [m[0] - m[1], m[m.len() - 1] - m[m.len() - 2]];
    with_ends(faces, [first, last], ways)
}

/// Steps along a curve that are enough for a surface to follow its bends.
fn steps_along(curve: &NurbsCurve) -> usize {
    let n = 8 * curve.control_points_hom().len().max(32);
    let (a, b) = curve.domain();
    let ways: Vec<DVec3> = (0..=n)
        .map(|k| curve.evaluate(a + (b - a) * k as f64 / n as f64).d1)
        .filter(|d| d.length() > 1e-12)
        .map(|d| d.normalize())
        .collect();
    let turn: f64 = (ways.windows(2))
        .map(|w| w[0].cross(w[1]).length().atan2(w[0].dot(w[1])))
        .sum();
    ((turn.to_degrees() / 12.0) as usize).clamp(24, 400)
}

/// The plane of a profile, which is put on the start of a path.
fn plane_of(profile: &NurbsCurve) -> Result<Axis3, String> {
    Axis3::from_origin_z(middle(profile), plane_normal(&profile.outline())).map_err(failed)
}

/// Whether a profile lies at the path and across it, so that it can stay where it was drawn.
fn lies_across(rail: &NurbsCurve, profile: &NurbsCurve) -> bool {
    let points = profile.outline();
    let size = profile.bounding_box().diagonal_len();
    let at = rail.outline().into_iter().map(|p| {
        let far = points.iter().map(|q| (*q - p).length());
        (far.fold(f64::INFINITY, f64::min), p)
    });
    let Some((gap, at)) = at.min_by(|a, b| a.0.total_cmp(&b.0)) else {
        return false;
    };
    let way = rail.evaluate(rail.closest_point(at).0).d1.normalize();
    let across = if is_closed(profile) {
        plane_normal(&points).dot(way).abs()
    } else {
        let flat = points.iter().map(|p| {
            let d = *p - points[0];
            (d - way * d.dot(way)).length()
        });
        flat.fold(0.0, f64::max) / size.max(1e-300)
    };
    gap <= size && across > 0.3
}

/// What a sweep is to look like.
pub struct SweepWishes {
    /// Whether the profile stays where it was drawn. `None` if it does where that makes sense.
    pub drawn: Option<bool>,
    pub turn: SweepTurn,
    pub twist: f64,
    pub end_size: f64,
    pub tolerance: f64,
    /// Flat ends for a closed profile.
    pub ends: bool,
}

/// The faces of a sweep and how far they are off at most.
fn with_flat_ends(
    swept: Swept,
    closed: [bool; 2],
    ends: bool,
    ways: [DVec3; 2],
) -> Result<(Vec<TrimmedNurbsSurface>, f64), String> {
    let faces: Vec<_> = (swept.surfaces.into_iter())
        .map(TrimmedNurbsSurface::untrimmed)
        .collect();
    let faces = match (ends, closed) {
        (false, _) | (_, [_, true]) => faces,
        (true, [false, _]) => return Err("Closed ends need a closed profile".into()),
        (true, _) => with_ends(faces, [&swept.ends[0], &swept.ends[1]], ways)?,
    };
    Ok((faces, swept.deviation))
}

fn ways_out(rail: &NurbsCurve) -> [DVec3; 2] {
    let (t0, t1) = rail.domain();
    [-rail.evaluate(t0).d1, rail.evaluate(t1).d1]
}

/// Takes a profile along a curve, one face for each of its smooth pieces.
pub fn sweep(
    rail: &NurbsCurve,
    profile: &NurbsCurve,
    wishes: &SweepWishes,
) -> Result<(Vec<TrimmedNurbsSurface>, f64), String> {
    let drawn = wishes.drawn.unwrap_or_else(|| lies_across(rail, profile));
    let options = SweepOptions {
        turn: wishes.turn,
        seat: if drawn {
            SweepSeat::Drawn
        } else {
            SweepSeat::Start(plane_of(profile)?)
        },
        twist: wishes.twist,
        end_size: wishes.end_size,
        tolerance: wishes.tolerance,
    };
    let swept = sweep_one_rail(rail, profile, &options).map_err(said)?;
    let closed = [is_closed(profile), is_closed(rail)];
    with_flat_ends(swept, closed, wishes.ends, ways_out(rail))
}

/// The same along two curves, from one to the other.
pub fn sweep_between(
    rails: [&NurbsCurve; 2],
    profile: &NurbsCurve,
    tolerance: f64,
) -> Result<(Vec<TrimmedNurbsSurface>, f64), String> {
    let swept = sweep_two_rails(rails[0], rails[1], profile, tolerance).map_err(said)?;
    with_flat_ends(swept, [false; 2], false, ways_out(rails[0]))
}

/// A round tube along a curve. With `ends` the ends of an open one are closed.
pub fn pipe(
    rail: &NurbsCurve,
    radius: f64,
    ends: bool,
) -> Result<Vec<TrimmedNurbsSurface>, String> {
    let frame = Axis3::world(DVec3::ZERO);
    let circle = NurbsCurve::circle(frame, radius).map_err(failed)?;
    let options = SweepOptions {
        turn: SweepTurn::Follow,
        seat: SweepSeat::Start(frame),
        twist: 0.0,
        end_size: 1.0,
        tolerance: 1e-3 * radius,
    };
    let swept = sweep_one_rail(rail, &circle, &options).map_err(said)?;
    with_flat_ends(swept, [true, is_closed(rail)], ends, ways_out(rail)).map(|f| f.0)
}

/// A wall from a bent curve straight up and inwards, so that it leans equally everywhere. `None` if
/// it does not end at `ends`, as where it is cut off at a corner, or if the curve is a plain one.
fn leaning_wall(
    low: &NurbsCurve,
    out: DVec3,
    way: DVec3,
    ends: [DVec3; 2],
) -> Result<Option<NurbsSurface>, String> {
    let (a, b) = low.domain();
    let high = |t: f64| {
        let e = low.evaluate(t);
        e.point - e.d1.normalize().cross(out)
    };
    let same = |p: DVec3, q: DVec3| (p - q).length() < 1e-3 * out.length();
    if low.degree() == 1
        || circle_of(low).is_some()
        || !same(high(a), ends[0])
        || !same(high(b), ends[1])
    {
        return Ok(None);
    }
    let n = 4 * steps_along(low);
    let at: Vec<f64> = (0..=n).map(|k| k as f64 / n as f64).collect();
    let points: Vec<DVec3> = (at.iter())
        .map(|t| a + (b - a) * t)
        .flat_map(|t| [low.evaluate(t).point, high(t) + way])
        .collect();
    interpolate_surface_grid(n + 1, 2, 3, 1, &at, &[0.0, 1.0], &points)
        .map(Some)
        .map_err(failed)
}

/// Pulls a curve straight up into faces that lean inwards by an angle, if it is closed.
pub fn extrude(
    curve: &NurbsCurve,
    way: DVec3,
    lean: f64,
    closed_ends: bool,
) -> Result<Vec<TrimmedNurbsSurface>, String> {
    if lean.abs() < 1e-9 {
        return extrude_faces(curve, way, closed_ends).map_err(failed);
    }
    let steps = OffsetSteps::of(curve, -way.length() * lean.tan())?;
    if steps.corners.iter().any(|c| !c.is_empty()) {
        return Err(
            "The draft angle needs a curve whose corners lie between straight lines".into(),
        );
    }
    let up = |c: &NurbsCurve| mapped(c, |p| p + way);
    let mut faces = Vec::new();
    let out = normal_of(curve) * (way.length() * lean.tan());
    for (low, high) in steps.from.iter().zip(&steps.parts) {
        let wall = match leaning_wall(low, out, way, ends(high))? {
            Some(wall) => wall,
            None => loft_curves(&[low, &up(high)], 1).map_err(failed)?,
        };
        faces.push(TrimmedNurbsSurface::untrimmed(wall));
    }
    if !(closed_ends && is_closed(curve)) {
        return Ok(faces);
    }
    with_ends(faces, [curve, &up(&steps.joined()?)], [-way, way])
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::objects::display::build_display_cache;
    use crate::objects::kind::BodyKind;
    use kernel_mesh::compute_mass_properties;

    fn circle(z: f64, r: f64) -> NurbsCurve {
        NurbsCurve::circle(Axis3::world(DVec3::Z * z), r).unwrap()
    }

    /// The volume of closed faces, positive if they look outwards.
    fn volume(faces: Vec<TrimmedNurbsSurface>) -> f64 {
        let c = build_display_cache(&BodyKind::Surfaces { faces });
        assert!(c.closed, "{} edges", c.edges_meta.len());
        compute_mass_properties(&c.positions, &c.triangles, 1.0).volume
    }

    #[test]
    fn closed_lofts_pipes_and_leaning_boxes_look_outwards() {
        let square = NurbsCurve::rectangle(Axis3::world(DVec3::ZERO), 4.0, 2.0, 0.0).unwrap();
        let near = |a: f64, b: f64| assert!((a - b).abs() < 0.02 * b, "{a} {b}");
        near(
            volume(extrude(&square, DVec3::Z * 3.0, 0.0, true).unwrap()),
            24.0,
        );
        near(
            volume(extrude(&square, DVec3::Z * -3.0, 0.0, true).unwrap()),
            24.0,
        );
        let top = (4.0 - 2.0 * 0.5) * (2.0 - 2.0 * 0.5);
        let frustum = (8.0 + top + (8.0_f64 * top + 0.0).sqrt()) / 3.0;
        let lean = volume(extrude(&square, DVec3::Z, 0.5_f64.atan(), true).unwrap());
        assert!((lean - frustum).abs() < 0.1, "{lean} {frustum}");
        // Also outwards, where the corners move away from each other.
        let wide = volume(extrude(&square, DVec3::Z, -(0.5_f64.atan()), true).unwrap());
        let top = 5.0 * 3.0;
        assert!(
            (wide - (8.0 + top + (8.0_f64 * top).sqrt()) / 3.0).abs() < 0.1,
            "{wide}"
        );
        // A slot has lines and arcs without corners between them.
        let slot = NurbsCurve::rectangle(Axis3::world(DVec3::ZERO), 4.0, 2.0, 1.0).unwrap();
        let faces = extrude(&slot, DVec3::Z, 0.5_f64.atan(), true).unwrap();
        for f in &faces[..4] {
            let (u, v) = (f.surface.domain_u(), f.surface.domain_v());
            for k in 0..=20 {
                let p = f
                    .surface
                    .evaluate(u.0 + (u.1 - u.0) * f64::from(k) / 20.0, v.1)
                    .point;
                let from = (p.x - p.x.clamp(-1.0, 1.0)).hypot(p.y);
                assert!(
                    (from - 0.5).abs() < 1e-9 && (p.z - 1.0).abs() < 1e-9,
                    "{p:?}"
                );
            }
        }
        volume(faces);
        for z in [1.0, -1.0] {
            let c = [circle(0.0, 1.0), circle(z, 1.0), circle(2.0 * z, 1.0)];
            near(
                volume(
                    loft(
                        &c,
                        LoftWishes {
                            ends: true,
                            ..LoftWishes::default()
                        },
                    )
                    .unwrap(),
                ),
                std::f64::consts::TAU,
            );
        }
        let rail = NurbsCurve::line(DVec3::new(1.0, 0.0, 0.0), DVec3::new(1.0, 5.0, 0.0)).unwrap();
        near(
            volume(pipe(&rail, 0.5, true).unwrap()),
            0.25 * 5.0 * std::f64::consts::PI,
        );
    }
}
