//! Surfaces from curves: lofts, sweeps, pipes and tapered extrusions.

use kernel_geom::{
    Axis3, NurbsCurve, NurbsSurface, ParametricCurve, ParametricSurface, TrimmedNurbsSurface,
    extrude_faces, flat_face, interpolate_surface_grid, loft_curves, sweep_one_rail,
};
use kernel_math::DVec3;

use crate::curves::offset::OffsetSteps;
use crate::curves::shape::{circle_of, ends, is_closed, mapped, normal_of, plane_normal};

fn failed(e: impl std::fmt::Display) -> String {
    e.to_string()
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

/// A surface through curves, one face for each of their smooth pieces if they all have as many.
pub fn loft(curves: &[NurbsCurve], ends: bool) -> Result<Vec<TrimmedNurbsSurface>, String> {
    let pieces: Vec<Vec<NurbsCurve>> = curves.iter().map(NurbsCurve::smooth_pieces).collect();
    let n = pieces[0].len();
    let rows: Vec<Vec<&NurbsCurve>> = if pieces.iter().all(|p| p.len() == n) {
        (0..n)
            .map(|k| pieces.iter().map(|p| &p[k]).collect())
            .collect()
    } else {
        vec![curves.iter().collect()]
    };
    let face = |row: &Vec<&NurbsCurve>| {
        loft_curves(row, 3)
            .map(TrimmedNurbsSurface::untrimmed)
            .map_err(failed)
    };
    let faces = rows.iter().map(face).collect::<Result<Vec<_>, _>>()?;
    if !ends {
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
pub fn steps_along(curve: &NurbsCurve) -> usize {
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

/// A profile where its middle is the origin and its plane that of x and y.
fn at_origin(profile: &NurbsCurve) -> Result<NurbsCurve, String> {
    let frame =
        Axis3::from_origin_z(middle(profile), plane_normal(&profile.outline())).map_err(failed)?;
    Ok(mapped(profile, |p| {
        let d = p - frame.origin;
        DVec3::new(
            d.dot(frame.x_axis),
            d.dot(frame.y_axis),
            d.dot(frame.z_axis),
        )
    }))
}

/// Takes a profile along a curve, one face for each of its smooth pieces.
pub fn sweep(rail: &NurbsCurve, profile: &NurbsCurve) -> Result<Vec<TrimmedNurbsSurface>, String> {
    let pieces = at_origin(profile)?.smooth_pieces();
    let face = |p| {
        sweep_one_rail(rail, p, steps_along(p), steps_along(rail))
            .map(TrimmedNurbsSurface::untrimmed)
            .map_err(failed)
    };
    pieces.iter().map(face).collect()
}

/// A round tube along a curve. With `ends` the ends of an open one are closed.
pub fn pipe(
    rail: &NurbsCurve,
    radius: f64,
    ends: bool,
) -> Result<Vec<TrimmedNurbsSurface>, String> {
    let circle = NurbsCurve::circle(Axis3::world(DVec3::ZERO), radius).map_err(failed)?;
    let tube = sweep_one_rail(rail, &circle, 24, steps_along(rail)).map_err(failed)?;
    if !ends || is_closed(rail) {
        return Ok(vec![TrimmedNurbsSurface::untrimmed(tube)]);
    }
    let (v0, v1) = tube.domain_v();
    let rims = [v0, v1].map(|v| tube.extract_iso_v(v));
    let [Ok(first), Ok(last)] = rims else {
        return Err("The ends of the pipe have no outline".into());
    };
    let (t0, t1) = rail.domain();
    let ways = [-rail.evaluate(t0).d1, rail.evaluate(t1).d1];
    with_ends(
        vec![TrimmedNurbsSurface::untrimmed(tube)],
        [&first, &last],
        ways,
    )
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
            near(volume(loft(&c, true).unwrap()), std::f64::consts::TAU);
        }
        let rail = NurbsCurve::line(DVec3::new(1.0, 0.0, 0.0), DVec3::new(1.0, 5.0, 0.0)).unwrap();
        near(
            volume(pipe(&rail, 0.5, true).unwrap()),
            0.25 * 5.0 * std::f64::consts::PI,
        );
    }
}
