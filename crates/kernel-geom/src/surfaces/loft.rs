//! Surfaces through a row of curves.

use kernel_math::{DVec3, bspline_basis_derivs_stack, find_knot_span};

use crate::curves::nurbs::NurbsCurve;
use crate::fitting::{averaging_knot_vector, chord_length_params, solve_interpolation};
use crate::surfaces::nurbs::NurbsSurface;
use crate::traits::{GeomError, ParametricCurve};

/// The sections of a loft with the same start and direction as the one before each of them.
fn aligned_sections(sections: &[&NurbsCurve]) -> Result<Vec<NurbsCurve>, GeomError> {
    const N: usize = 24;
    // Around their middle, as only the shape says which points belong together.
    let points = |c: &NurbsCurve, from: f64, back: bool| -> Vec<DVec3> {
        let p: Vec<DVec3> = (0..N)
            .map(|i| {
                let t = (i as f64 + 0.5) / N as f64;
                let t = from + if back { 1.0 - t } else { t };
                c.evaluate(if t > 1.0 { t - 1.0 } else { t }).point
            })
            .collect();
        let middle = p.iter().fold(DVec3::ZERO, |a, b| a + *b) / N as f64;
        p.iter().map(|q| *q - middle).collect()
    };
    let mut out: Vec<NurbsCurve> = Vec::new();
    for c in sections {
        let mut c = c.clamped()?.reparameterize(0.0, 1.0)?;
        if let Some(last) = out.last() {
            let like = points(last, 0.0, false);
            let cost = |p: &[DVec3]| -> f64 {
                p.iter()
                    .zip(&like)
                    .map(|(a, b)| (*a - *b).length_squared())
                    .sum()
            };
            let mut starts = vec![0.0];
            if (c.evaluate(0.0).point - c.evaluate(1.0).point).length() < 1e-6 {
                // The ends of the pieces first, as a cut there adds nothing.
                starts.extend(
                    c.knots()
                        .iter()
                        .copied()
                        .filter(|k| *k > 1e-9 && *k < 1.0 - 1e-9),
                );
                starts.extend((1..N).map(|i| i as f64 / N as f64));
            }
            let (mut from, mut back, mut best) = (0.0, false, f64::INFINITY);
            for (t, r) in starts.iter().flat_map(|t| [(*t, false), (*t, true)]) {
                let found = cost(&points(&c, t, r));
                if found < best - 1e-9 * (1.0 + found) {
                    (from, back, best) = (t, r, found);
                }
            }
            if from > 0.0 {
                let (a, b) = c.split(from)?;
                c = crate::curves::join::join_exact(&[b, a])?;
            }
            if back {
                c = c.reverse();
            }
        }
        out.push(c);
    }
    Ok(out)
}

/// Gives curves over `0..1` the same degree and the same knots, without changing their shape.
pub(crate) fn made_compatible(mut curves: Vec<NurbsCurve>) -> Result<Vec<NurbsCurve>, GeomError> {
    const SAME: f64 = 1e-9;
    let degree = curves.iter().map(NurbsCurve::degree).max().unwrap_or(1);
    let inner = |c: &NurbsCurve| -> Vec<(f64, usize)> {
        let mut out: Vec<(f64, usize)> = Vec::new();
        for &k in &c.knots()[c.degree() + 1..c.control_points_hom().len()] {
            match out.last_mut() {
                Some((last, n)) if k - *last < SAME => *n += 1,
                _ => out.push((k, 1)),
            }
        }
        out
    };
    let mut all: Vec<(f64, usize)> = Vec::new();
    for c in &mut curves {
        while c.degree() < degree {
            *c = c.elevate_degree()?;
        }
        for (k, n) in inner(c) {
            match all.iter_mut().find(|(other, _)| (*other - k).abs() < SAME) {
                Some((_, most)) => *most = n.max(*most),
                None => all.push((k, n)),
            }
        }
    }
    all.sort_by(|a, b| a.0.total_cmp(&b.0));
    for c in &mut curves {
        let own = inner(c);
        for &(k, n) in &all {
            let have = own.iter().find(|(other, _)| (*other - k).abs() < SAME);
            let (at, have) = have.map_or((k, 0), |h| (h.0, h.1));
            *c = c.refine_knots(&vec![at; n - have])?;
        }
    }
    Ok(curves)
}

/// A surface that goes exactly through curves, which run along `u`. `v` has the given degree, or
/// less if there are only a few curves. They may start anywhere and go either way.
pub fn loft_curves(sections: &[&NurbsCurve], v_degree: usize) -> Result<NurbsSurface, GeomError> {
    loft_strips(&[sections.to_vec()], v_degree).map(|mut s| s.remove(0))
}

/// Surfaces through rows of curves side by side. Where the curves of a row meet those of the next,
/// the surfaces do as well.
pub fn loft_strips(
    rows: &[Vec<&NurbsCurve>],
    v_degree: usize,
) -> Result<Vec<NurbsSurface>, GeomError> {
    if rows.iter().any(|r| r.len() < 2 || r.len() != rows[0].len()) {
        return Err(GeomError::InvalidParameter(
            "loft requires at least 2 section curves",
        ));
    }
    let rows = (rows.iter())
        .map(|r| made_compatible(aligned_sections(r)?))
        .collect::<Result<Vec<_>, _>>()?;
    let each: Vec<Vec<f64>> = rows.iter().map(|r| places(r)).collect();
    let mut at: Vec<f64> = (0..each[0].len())
        .map(|k| each.iter().map(|e| e[k]).sum::<f64>() / each.len() as f64)
        .collect();
    *at.last_mut().expect("two or more") = 1.0;
    rows.iter().map(|r| through(r, v_degree, &at)).collect()
}

/// The same from the last curve on to the first again, without a seam to be seen there.
pub fn loft_loop(sections: &[&NurbsCurve]) -> Result<NurbsSurface, GeomError> {
    let n = sections.len();
    if n < 3 {
        return Err(GeomError::InvalidParameter(
            "a loop needs three curves or more",
        ));
    }
    let around: Vec<&NurbsCurve> = sections.iter().chain(&sections[..1]).copied().collect();
    let aligned = aligned_sections(&around)?;
    let middle = |c: &NurbsCurve| c.evaluate(0.3).point;
    let size = aligned[0].bounding_box().diagonal_len();
    if (middle(&aligned[0]) - middle(&aligned[n])).length() > 1e-3 * size {
        return Err(GeomError::InvalidParameter(
            "the curves come back turned over at the end of the loop",
        ));
    }
    // It goes on for some curves on both sides, where the ends do not matter any more.
    const MORE: usize = 12;
    let curves = made_compatible(aligned[..n].to_vec())?;
    let round: Vec<NurbsCurve> = (0..n + 1 + 2 * MORE)
        .map(|k| curves[(k + n * MORE - MORE) % n].clone())
        .collect();
    let at = places(&round);
    let surface = through(&round, 3, &at)?;
    let (_, on) = surface.split_v(at[MORE])?;
    let (once, _) = on.split_v(at[MORE + n])?;
    once.reparameterize(0.0, 1.0, 0.0, 1.0)
}

/// Where along `0..1` each of some curves with the same knots is: the distances between them, as a
/// mean over all their points.
fn places(curves: &[NurbsCurve]) -> Vec<f64> {
    let nu = curves[0].control_points_hom().len();
    let mut at = vec![0.0; curves.len()];
    for i in 0..nu {
        let column: Vec<DVec3> = curves
            .iter()
            .map(|c| c.control_points_hom()[i])
            .map(|h| h.truncate() / h.w)
            .collect();
        for (v, p) in at.iter_mut().zip(chord_length_params(&column)) {
            *v += p / nu as f64;
        }
    }
    at[curves.len() - 1] = 1.0;
    at
}

/// A surface through curves with the same knots, each at its place along `v`.
fn through(
    curves: &[NurbsCurve],
    v_degree: usize,
    params_v: &[f64],
) -> Result<NurbsSurface, GeomError> {
    let nv = curves.len();
    let nu = curves[0].control_points_hom().len();
    let dv = v_degree.clamp(1, nv - 1);
    let knots_v = averaging_knot_vector(dv, params_v);
    let mut matrix = vec![0.0; nv * nv];
    for (row, &v) in params_v.iter().enumerate() {
        let span = find_knot_span(nv, dv, v, &knots_v);
        let basis = bspline_basis_derivs_stack(span, v, dv, &knots_v)[0];
        for (k, &b) in basis.iter().enumerate().take(dv + 1) {
            matrix[row * nv + (span - dv + k)] = b;
        }
    }
    let rows: Vec<f64> = curves
        .iter()
        .flat_map(|c| c.control_points_hom())
        .flat_map(|h| [h.x, h.y, h.z, h.w])
        .collect();
    let solved = solve_interpolation(nv, 4 * nu, &matrix, &rows)?;
    let (mut points, mut weights) = (Vec::with_capacity(nu * nv), Vec::with_capacity(nu * nv));
    for (i, j) in (0..nu).flat_map(|i| (0..nv).map(move |j| (i, j))) {
        let h = &solved[4 * (j * nu + i)..][..4];
        points.push(DVec3::new(h[0], h[1], h[2]) / h[3]);
        weights.push(h[3]);
    }
    NurbsSurface::new(
        curves[0].degree(),
        dv,
        curves[0].knots().to_vec(),
        knots_v,
        nu,
        nv,
        &points,
        &weights,
    )
}

#[cfg(test)]
mod tests {

    use super::*;
    use crate::curves::bezier::BezierCurve;
    use crate::curves::join::join_nurbs_curves;
    use crate::surfaces::extrude::extrude_curve_to_nurbs;
    use crate::traits::ParametricSurface;

    #[test]
    fn loft_interpolates_all_section_curves_exactly() {
        let s0 = BezierCurve::new(vec![
            DVec3::new(0.0, 0.0, 0.0),
            DVec3::new(1.5, 0.0, 0.8),
            DVec3::new(3.0, 0.0, 0.0),
        ])
        .unwrap();
        let s1 = BezierCurve::new(vec![
            DVec3::new(0.0, 2.0, 0.3),
            DVec3::new(1.5, 2.0, 1.4),
            DVec3::new(3.0, 2.0, 0.3),
        ])
        .unwrap();
        let s2 = BezierCurve::new(vec![
            DVec3::new(0.0, 4.0, 0.0),
            DVec3::new(1.5, 4.0, 0.5),
            DVec3::new(3.0, 4.0, 0.0),
        ])
        .unwrap();
        let s3 = BezierCurve::new(vec![
            DVec3::new(0.0, 6.0, 0.2),
            DVec3::new(1.5, 6.0, 1.1),
            DVec3::new(3.0, 6.0, 0.2),
        ])
        .unwrap();

        let surf = loft_curves(
            &[&s0, &s1, &s2, &s3]
                .map(NurbsCurve::from_bezier)
                .iter()
                .collect::<Vec<_>>(),
            3,
        )
        .unwrap();
        // Boundary sections s0 (v=0) and s3 (v=1) must match to machine precision!
        for k in 0..=37 {
            let u = k as f64 / 37.0;
            assert!((surf.evaluate(u, 0.0).point - s0.evaluate(u).point).length() < 1e-12);
            assert!((surf.evaluate(u, 1.0).point - s3.evaluate(u).point).length() < 1e-12);
        }
    }

    #[test]
    fn strips_side_by_side_meet() {
        // Rectangles at uneven distances that change their shape, so that each side would space
        // its curves differently.
        let sides: Vec<Vec<NurbsCurve>> = [(0.0, 4.0, 2.0), (1.0, 1.0, 3.0), (4.0, 3.0, 0.5)]
            .map(|(z, w, h)| {
                let at = crate::frame::Axis3::world(DVec3::Z * z);
                let c = NurbsCurve::rectangle(at, w, h, 0.0).unwrap();
                c.smooth_pieces()
            })
            .to_vec();
        let rows: Vec<Vec<&NurbsCurve>> = (0..4)
            .map(|k| sides.iter().map(|s| &s[k]).collect())
            .collect();
        let s = loft_strips(&rows, 3).unwrap();
        for k in 0..4 {
            for i in 0..=20 {
                let v = f64::from(i) / 20.0;
                let (a, b) = (s[k].evaluate(1.0, v), s[(k + 1) % 4].evaluate(0.0, v));
                assert!((a.point - b.point).length() < 1e-12);
            }
        }
    }

    #[test]
    fn a_loop_of_curves_closes_smoothly() {
        // Ellipses around a ring, of different sizes.
        let rings: Vec<NurbsCurve> = (0..5)
            .map(|k| {
                let a = f64::from(k) / 5.0 * std::f64::consts::TAU;
                let out = DVec3::new(a.cos(), a.sin(), 0.0);
                let frame = crate::frame::Axis3 {
                    origin: out * 5.0,
                    x_axis: out,
                    y_axis: DVec3::Z,
                    z_axis: out.cross(DVec3::Z),
                };
                NurbsCurve::circle(frame, 1.0 + 0.3 * (2.0 * a).sin()).unwrap()
            })
            .collect();
        let s = loft_loop(&rings.iter().collect::<Vec<_>>()).unwrap();
        for k in 0..20 {
            let u = f64::from(k) / 20.0;
            let (a, b) = (s.evaluate(u, 0.0), s.evaluate(u, 1.0));
            assert!((a.point - b.point).length() < 1e-9);
            assert!((a.dv - b.dv).length() < 1e-4 * a.dv.length());
            assert!((a.dvv - b.dvv).length() < 1e-3 * a.dvv.length().max(a.dv.length()));
        }
        for c in &rings {
            let p = c.evaluate(0.37).point;
            assert!(s.closest_point(p).3 < 1e-6);
        }
    }

    #[test]
    fn a_loft_goes_exactly_through_different_curves() {
        let at = |z: f64| crate::frame::Axis3::world(DVec3::Z * z);
        // Curves of another degree, with other knots and with the seam somewhere else.
        let turned = crate::frame::Axis3 {
            x_axis: -DVec3::X,
            y_axis: DVec3::Y,
            z_axis: -DVec3::Z,
            ..at(2.0)
        };
        let sections = [
            NurbsCurve::circle(at(0.0), 2.0).unwrap(),
            NurbsCurve::circle(turned, 1.0).unwrap(),
            NurbsCurve::rectangle(at(4.0), 3.0, 2.0, 0.0).unwrap(),
        ];
        let surface = loft_curves(&sections.iter().collect::<Vec<_>>(), 2).unwrap();
        let (v0, v1) = surface.domain_v();
        for k in 0..50 {
            let u = f64::from(k) / 49.0;
            let [low, high] = [v0, v1].map(|v| surface.evaluate(u, v).point);
            assert!(
                (low.x.hypot(low.y) - 2.0).abs() < 1e-12 && low.z.abs() < 1e-12,
                "{low:?}"
            );
            let edge = (high.x.abs() - 1.5).max(high.y.abs() - 1.0);
            assert!(
                edge.abs() < 1e-12 && (high.z - 4.0).abs() < 1e-12,
                "{high:?}"
            );
            // It is not twisted.
            let middle = surface.evaluate(u, 0.5 * (v0 + v1)).point;
            assert!(middle.x.hypot(middle.y) > 0.9, "{middle:?}");
        }
    }

    #[test]
    fn loft_auto_aligns_reversed_sections_and_extrude_join_positioned_sweep() {
        // 1. Lofting two parallel curves where the second is REVERSED must NOT twist into a bowtie!
        let c0 = BezierCurve::new(vec![
            DVec3::new(0.0, 0.0, 0.0),
            DVec3::new(2.0, 0.0, 0.0),
            DVec3::new(4.0, 0.0, 0.0),
        ])
        .unwrap();
        let c1_rev = BezierCurve::new(vec![
            DVec3::new(4.0, 3.0, 0.0),
            DVec3::new(2.0, 3.0, 0.0),
            DVec3::new(0.0, 3.0, 0.0),
        ])
        .unwrap();
        let lofted = loft_curves(
            &[
                &NurbsCurve::from_bezier(&c0),
                &NurbsCurve::from_bezier(&c1_rev),
            ],
            1,
        )
        .unwrap();
        // If twisted, u=0, v=0.5 would collapse to (2, 1.5, 0) instead of staying at x=0!
        let p_left_mid = lofted.evaluate(0.0, 0.5).point;
        assert!(
            (p_left_mid - DVec3::new(0.0, 1.5, 0.0)).length() < 1e-8,
            "Loft twisted! got {p_left_mid:?}"
        );

        // 2. Exact rational linear extrusion of quarter-circle produces exact cylinder radius everywhere
        let w = std::f64::consts::FRAC_1_SQRT_2;
        let arc = NurbsCurve::new(
            2,
            vec![0.0, 0.0, 0.0, 1.0, 1.0, 1.0],
            &[
                DVec3::new(2.0, 0.0, 0.0),
                DVec3::new(2.0, 2.0, 0.0),
                DVec3::new(0.0, 2.0, 0.0),
            ],
            &[1.0, w, 1.0],
        )
        .unwrap();
        let sheet = extrude_curve_to_nurbs(&arc, DVec3::Z, 3.0).unwrap();
        for iu in 0..=6 {
            for iv in 0..=4 {
                let p = sheet.evaluate(iu as f64 / 6.0, iv as f64 / 4.0).point;
                let r = (p.x * p.x + p.y * p.y).sqrt();
                assert!((r - 2.0).abs() < 1e-11, "extruded arc radius mismatch: {r}");
                assert!((p.z - 3.0 * (iv as f64 / 4.0)).abs() < 1e-11);
            }
        }

        // 3. join_nurbs_curves auto-reverses touching middle segment and joins 3 segments cleanly
        let s1 = NurbsCurve::new(
            1,
            vec![0.0, 0.0, 1.0, 1.0],
            &[DVec3::new(0.0, 0.0, 0.0), DVec3::new(2.0, 0.0, 0.0)],
            &[1.0, 1.0],
        )
        .unwrap();
        let s2_rev = NurbsCurve::new(
            1,
            vec![0.0, 0.0, 1.0, 1.0],
            &[DVec3::new(2.0, 3.0, 0.0), DVec3::new(2.0, 0.0, 0.0)],
            &[1.0, 1.0],
        )
        .unwrap();
        let s3 = NurbsCurve::new(
            1,
            vec![0.0, 0.0, 1.0, 1.0],
            &[DVec3::new(2.0, 3.0, 0.0), DVec3::new(0.0, 3.0, 0.0)],
            &[1.0, 1.0],
        )
        .unwrap();
        let joined = join_nurbs_curves(&[&s1, &s2_rev, &s3], 1e-4).unwrap();
        assert!((joined.arc_length(16) - 7.0).abs() < 1e-4);
    }
}
