//! Turning the sides of a surface so that it runs on smoothly from others.

use kernel_math::{DVec3, DVec4, bspline_basis_derivs_stack, find_knot_span};

use crate::curves::nurbs::NurbsCurve;
use crate::fitting::solve_interpolation;
use crate::surfaces::bezier::EdgeSide;
use crate::surfaces::loft::{Leaving, LoftEnd};
use crate::surfaces::nurbs::NurbsSurface;
use crate::surfaces::strips::transpose;
use crate::traits::{GeomError, ParametricCurve, ParametricSurface};

/// A side of a surface that runs on from others.
#[derive(Debug, Clone)]
pub struct RunOn {
    /// The curve that the side follows, which lies on the other surface.
    pub along: NurbsCurve,
    pub from: LoftEnd,
}

/// A surface whose sides run on from others.
#[derive(Debug, Clone)]
pub struct RunningOn {
    pub surface: NurbsSurface,
    /// The largest angle in radians at each of the sides.
    pub angle: Vec<f64>,
    /// The largest difference in curvature across them.
    pub bend: Vec<f64>,
    /// How far the rest of the outline had to move for it.
    pub moved: f64,
}

/// The value, the first and the second derivative of a correction across a side.
type Change = [DVec3; 3];

/// A surface over `0..1`, turned so that the side is at `v` = 0 or 1.
fn oriented(s: &NurbsSurface, side: EdgeSide) -> Result<(NurbsSurface, f64), GeomError> {
    Ok(match side {
        EdgeSide::V0 => (s.clone(), 0.0),
        EdgeSide::V1 => (s.clone(), 1.0),
        EdgeSide::U0 => (transpose(s)?, 0.0),
        EdgeSide::U1 => (transpose(s)?, 1.0),
    })
}

fn turned_back(s: NurbsSurface, side: EdgeSide) -> Result<NurbsSurface, GeomError> {
    match side {
        EdgeSide::V0 | EdgeSide::V1 => Ok(s),
        EdgeSide::U0 | EdgeSide::U1 => transpose(&s),
    }
}

/// The knots inside `0..1`, each as often as it is there.
fn inner(knots: &[f64]) -> Vec<(f64, usize)> {
    let mut out: Vec<(f64, usize)> = Vec::new();
    for &k in knots.iter().filter(|k| **k > 1e-9 && **k < 1.0 - 1e-9) {
        match out.last_mut() {
            Some((last, n)) if k - *last < 1e-9 => *n += 1,
            _ => out.push((k, 1)),
        }
    }
    out
}

/// Adds a change along the side at `v` to a surface without weights. It fades out towards the
/// other side, which stays as it is, and the same surface goes on from there as before.
fn changed(
    surface: &NurbsSurface,
    v: f64,
    change: &dyn Fn(f64) -> Option<Change>,
) -> Result<NurbsSurface, GeomError> {
    let mut s = surface.clone();
    while s.deg_v() < 5 {
        s = s.elevate_v()?;
    }
    let (p, n, knots) = (s.deg_u(), s.nu(), s.knots_u().to_vec());
    let (mut matrix, mut values) = (vec![0.0; n * n], Vec::with_capacity(9 * n));
    for i in 0..n {
        let u = (knots[i + 1..=i + p].iter().sum::<f64>() / p as f64).clamp(0.0, 1.0);
        let span = find_knot_span(n, p, u, &knots);
        let basis = bspline_basis_derivs_stack(span, u, p, &knots)[0];
        for (k, b) in basis.iter().enumerate().take(p + 1) {
            matrix[i * n + span - p + k] = *b;
        }
        let c = change(u).ok_or(GeomError::InvalidParameter(
            "the curve or the surface has no direction at a place",
        ))?;
        values.extend(c.iter().flat_map(|d| [d.x, d.y, d.z]));
    }
    let solved = solve_interpolation(n, 9, &matrix, &values)?;
    // One span of degree five across, which has nothing left at the other side.
    let back = if v > 0.5 { -1.0 } else { 1.0 };
    let mut points = Vec::with_capacity(6 * n);
    for row in solved.as_chunks::<9>().0 {
        let [d0, d1, d2] = [0, 3, 6].map(|k| DVec3::new(row[k], row[k + 1], row[k + 2]));
        let d1 = d1 * back;
        let own = [d0, d0 + d1 / 5.0, d0 + d1 * 0.4 + d2 / 20.0];
        let mut all = [
            own[0],
            own[1],
            own[2],
            DVec3::ZERO,
            DVec3::ZERO,
            DVec3::ZERO,
        ];
        if v > 0.5 {
            all.reverse();
        }
        points.extend(all);
    }
    let ends: Vec<f64> = [[0.0; 6], [1.0; 6]].concat();
    let mut c = NurbsSurface::new(p, 5, knots, ends, n, 6, &points, &vec![1.0; 6 * n])?;
    while c.deg_v() < s.deg_v() {
        c = c.elevate_v()?;
    }
    for (k, count) in inner(s.knots_v()) {
        for _ in 0..count {
            c = c.insert_knot_v(k)?;
        }
    }
    for (h, d) in s
        .control_points_hom_mut()
        .iter_mut()
        .zip(c.control_points_hom())
    {
        *h = DVec4::new(h.x + d.x, h.y + d.y, h.z + d.z, h.w);
    }
    Ok(s)
}

/// Adds a knot in the middle of every span along `u`.
fn finer(s: &NurbsSurface) -> Result<NurbsSurface, GeomError> {
    let mut stops = s.knots_u().to_vec();
    stops.dedup_by(|a, b| (*a - *b).abs() < 1e-9);
    let middles = stops.windows(2).map(|w| 0.5 * (w[0] + w[1]));
    middles
        .into_iter()
        .try_fold(s.clone(), |s, k| s.insert_knot_u(k))
}

/// The side of a surface that goes along a curve, if there is one.
pub fn side_along(surface: &NurbsSurface, curve: &NurbsCurve, tolerance: f64) -> Option<EdgeSide> {
    let (u, v) = (surface.domain_u(), surface.domain_v());
    let far = |side: EdgeSide| -> f64 {
        let at = |k: u32| {
            let f = f64::from(k) / 16.0;
            let (x, y) = (u.0 + (u.1 - u.0) * f, v.0 + (v.1 - v.0) * f);
            match side {
                EdgeSide::U0 => (u.0, y),
                EdgeSide::U1 => (u.1, y),
                EdgeSide::V0 => (x, v.0),
                EdgeSide::V1 => (x, v.1),
            }
        };
        let off = |k| {
            let (u, v) = at(k);
            curve.closest_point(surface.evaluate(u, v).point).2
        };
        (0..=16).map(off).fold(0.0, f64::max)
    };
    let sides = [EdgeSide::U0, EdgeSide::U1, EdgeSide::V0, EdgeSide::V1];
    let each = sides.map(|s| (s, far(s)));
    let best = each.into_iter().min_by(|a, b| a.1.total_cmp(&b.1))?;
    (best.1 <= tolerance).then_some(best.0)
}

/// Turns sides of a surface without weights so that it runs on smoothly from the surfaces that the
/// curves along them lie on. Each side then lies on its curve, and what is at the other end of the
/// surface stays. `angle` is in radians, and `tolerance` says how far the sides may be from the
/// curves before.
pub fn run_on(
    surface: &NurbsSurface,
    sides: &[RunOn],
    angle: f64,
    tolerance: f64,
) -> Result<RunningOn, GeomError> {
    const MOST: usize = 160;
    /// The difference of curvature that counts as none, on a line as long as the side.
    const BEND: f64 = 0.02;
    if surface
        .control_points_hom()
        .iter()
        .any(|h| (h.w - 1.0).abs() > 1e-12)
    {
        return Err(GeomError::InvalidParameter("the surface has weights"));
    }
    let mut out = surface.reparameterize(0.0, 1.0, 0.0, 1.0)?;
    while out.deg_u() < 3 {
        out = out.elevate_u()?;
    }
    while out.deg_v() < 3 {
        out = out.elevate_v()?;
    }
    let before = out.clone();
    let mut held = Vec::new();
    for side in sides {
        let edge = side_along(&out, &side.along, tolerance).ok_or(GeomError::InvalidParameter(
            "a side does not go along its curve",
        ))?;
        let (mut s, v) = oriented(&out, edge)?;
        let size = side.along.bounding_box().diagonal_len();
        // First onto the curve.
        loop {
            let gap = |u: f64| {
                let p = s.evaluate(u, v).point;
                side.along.closest_point(p).1 - p
            };
            let worst = (0..=60).map(|k| gap(f64::from(k) / 60.0).length());
            if worst.fold(0.0, f64::max) < 1e-7 * size || s.nu() > MOST {
                break;
            }
            let on = changed(&s, v, &|u| Some([gap(u), DVec3::ZERO, DVec3::ZERO]))?;
            s = on;
            let gap = |u: f64| side.along.closest_point(s.evaluate(u, v).point).2;
            let worst = (0..=60).map(|k| gap(f64::from(k) / 60.0));
            if worst.fold(0.0, f64::max) >= 1e-7 * size {
                s = finer(&s)?;
            }
        }
        let curve = s.extract_iso_v(v)?;
        let free = s.clone();
        let leaving = Leaving::new(&side.from, &curve, &free, v)?;
        let long = curve.arc_length(16);
        loop {
            let change = |u: f64| -> Option<Change> {
                let (w, now) = (leaving.wanted(u)?, s.evaluate(u, v));
                let n = w.normal;
                let bend = match side.from.bends {
                    true => n * (w.dvv.dot(n) - now.dvv.dot(n)),
                    false => DVec3::ZERO,
                };
                Some([DVec3::ZERO, w.dv - now.dv, bend])
            };
            let next = changed(&s, v, &change)?;
            let (off, bend) = leaving.off(&next);
            let good = off <= angle && (!side.from.bends || bend * long <= BEND);
            if good || next.nu() > MOST {
                s = next;
                break;
            }
            s = finer(&s)?;
        }
        out = turned_back(s, edge)?;
        held.push((edge, curve, free, v));
    }
    // Two sides that meet can disturb each other, so that it is measured at the end.
    let (mut angles, mut bends) = (Vec::new(), Vec::new());
    for (side, (edge, curve, free, v)) in sides.iter().zip(&held) {
        let leaving = Leaving::new(&side.from, curve, free, *v)?;
        let (a, b) = leaving.off(&oriented(&out, *edge)?.0);
        angles.push(a);
        bends.push(b);
    }
    let mut moved = 0.0_f64;
    for k in 0..=60 {
        let f = f64::from(k) / 60.0;
        for (edge, at) in [
            (EdgeSide::U0, (0.0, f)),
            (EdgeSide::U1, (1.0, f)),
            (EdgeSide::V0, (f, 0.0)),
            (EdgeSide::V1, (f, 1.0)),
        ] {
            if held.iter().all(|h| h.0 != edge) {
                let d = out.evaluate(at.0, at.1).point - before.evaluate(at.0, at.1).point;
                moved = moved.max(d.length());
            }
        }
    }
    Ok(RunningOn {
        surface: out,
        angle: angles,
        bend: bends,
        moved,
    })
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::surfaces::sweep::sweep_two_rails;
    use crate::surfaces::trimmed::TrimmedNurbsSurface;

    /// A curved sheet beside `x`, from there outwards, at the height that `side` says.
    fn sheet(x: f64, side: f64) -> NurbsSurface {
        let mut points = Vec::new();
        for i in 0..4 {
            for j in 0..4 {
                let (a, y) = (f64::from(i), 2.0 * f64::from(j));
                let z = -0.15 * a * a + 0.1 * a + 0.3 * (y * 0.7).sin();
                points.push(DVec3::new(x + side * a + 0.1 * y * a * side, y, z));
            }
        }
        let k = [[0.0; 4], [1.0; 4]].concat();
        NurbsSurface::new(3, 3, k.clone(), k, 4, 4, &points, &[1.0; 16]).unwrap()
    }

    #[test]
    fn a_sweep_between_two_sheets_runs_on_from_both() {
        let (a, b) = (sheet(0.0, -1.0), sheet(4.0, 1.0));
        let rails = [&a, &b].map(|s| s.extract_iso_u(0.0).unwrap());
        let [p, q] = [&rails[0], &rails[1]].map(|r| r.evaluate(0.0).point);
        let up = DVec3::Z * 1.2;
        let profile = crate::curves::bezier::BezierCurve::new(vec![
            p,
            p * 0.7 + q * 0.3 + up,
            p * 0.3 + q * 0.7 + up,
            q,
        ])
        .unwrap();
        let profile = NurbsCurve::from_bezier(&profile);
        let swept = sweep_two_rails(&rails[0], &rails[1], &profile, 1e-4).unwrap();
        for bends in [false, true] {
            let sides: Vec<RunOn> = [(&rails[0], &a), (&rails[1], &b)]
                .map(|(r, s)| RunOn {
                    along: r.clone(),
                    from: LoftEnd {
                        faces: vec![TrimmedNurbsSurface::untrimmed(s.clone())],
                        bends,
                        pull: 1.0,
                    },
                })
                .to_vec();
            let angle = 0.05_f64.to_radians();
            let done = run_on(&swept.surfaces[0], &sides, angle, 1e-2).unwrap();
            assert!(done.angle.iter().all(|a| *a <= angle), "{done:?}");
            if bends {
                assert!(done.bend.iter().all(|b| *b < 0.01), "{:?}", done.bend);
            }
            for (r, side) in rails.iter().zip([0.0, 1.0]) {
                for k in 0..=40 {
                    let on = done.surface.evaluate(side, f64::from(k) / 40.0).point;
                    assert!(r.closest_point(on).2 < 1e-6);
                }
            }
            assert!(done.surface.nv() < 60, "{}", done.surface.nv());
        }
    }
}
