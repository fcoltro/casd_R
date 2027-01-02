//! A wall from a curve to another one that goes along with it.

use kernel_math::{DVec3, bspline_basis_derivs_stack, find_knot_span};

use crate::curves::nurbs::NurbsCurve;
use crate::fitting::solve_interpolation;
use crate::surfaces::nurbs::NurbsSurface;
use crate::traits::{GeomError, ParametricCurve};

/// A surface straight from a curve, which it contains exactly, to the curve that `place` gives
/// with its derivative for each parameter of the first one. It gets as many points along the
/// curves as keep the second one within `tolerance`. Where the first one closes smoothly, the
/// surface does too.
pub fn ruled_beside(
    curve: &NurbsCurve,
    place: &dyn Fn(f64) -> (DVec3, DVec3),
    tolerance: f64,
) -> Result<NurbsSurface, GeomError> {
    const MOST: usize = 400;
    let mut low = curve.clamped()?;
    while low.degree() < 3 {
        low = low.elevate_degree()?;
    }
    let (a, b) = low.domain();
    let (start, end) = (low.evaluate(a), low.evaluate(b));
    let (size, speed) = (low.bounding_box().diagonal_len(), start.d1.length());
    let closes = (start.point - end.point).length() < 1e-9 * size
        && (start.d1 - end.d1).length() < 1e-6 * speed
        && (start.d2 - end.d2).length() * (b - a) < 1e-5 * speed;
    loop {
        let (p, knots) = (low.degree(), low.knots().to_vec());
        let n = low.control_points_hom().len();
        let (mut matrix, mut values) = (vec![0.0; n * n], vec![0.0; 3 * n]);
        let mut row = |i: usize, t: f64, order: usize, sign: f64| {
            let span = find_knot_span(n, p, t, &knots);
            let basis = bspline_basis_derivs_stack(span, t, p, &knots)[order];
            for (k, x) in basis.iter().enumerate().take(p + 1) {
                matrix[i * n + span - p + k] += x * sign;
            }
        };
        for i in 0..n {
            let t = (knots[i + 1..=i + p].iter().sum::<f64>() / p as f64).clamp(a, b);
            // Next to the ends it keeps the direction, or goes on where it closes.
            let value = match (i, closes && n > 2 * p) {
                (1, true) => {
                    row(i, a, 1, 1.0);
                    row(i, b, 1, -1.0);
                    DVec3::ZERO
                }
                (k, true) if k + 2 == n => {
                    row(i, a, 2, 1.0);
                    row(i, b, 2, -1.0);
                    DVec3::ZERO
                }
                (1, false) => {
                    row(i, a, 1, 1.0);
                    place(a).1
                }
                (k, false) if k + 2 == n => {
                    row(i, b, 1, 1.0);
                    place(b).1
                }
                _ => {
                    row(i, t, 0, 1.0);
                    place(t).0
                }
            };
            values[3 * i..3 * i + 3].copy_from_slice(&[value.x, value.y, value.z]);
        }
        let solved = solve_interpolation(n, 3, &matrix, &values)?;
        let high: Vec<DVec3> = (solved.as_chunks::<3>().0.iter())
            .map(|d| DVec3::new(d[0], d[1], d[2]))
            .collect();
        let side = NurbsCurve::new(p, knots.clone(), &high, &vec![1.0; n])?;
        let mut stops = knots.clone();
        stops.dedup_by(|a, b| (*a - *b).abs() < 1e-9 * (*b).abs().max(1e-9));
        // Only the spans that need it get more points.
        let finer: Vec<f64> = (stops.windows(2))
            .filter(|w| {
                (1..8).any(|k| {
                    let t = w[0] + (w[1] - w[0]) * f64::from(k) / 8.0;
                    (side.evaluate(t).point - place(t).0).length() > tolerance
                })
            })
            .map(|w| 0.5 * (w[0] + w[1]))
            .collect();
        if !finer.is_empty() && n < MOST {
            low = low.refine_knots(&finer)?;
            continue;
        }
        let (mut points, mut weights) = (Vec::new(), Vec::new());
        for (h, q) in low.control_points_hom().iter().zip(&high) {
            points.extend([h.truncate() / h.w, *q]);
            weights.extend([h.w, 1.0]);
        }
        let ends = vec![0.0, 0.0, 1.0, 1.0];
        return NurbsSurface::new(p, 1, knots, ends, n, 2, &points, &weights);
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::traits::ParametricSurface;

    #[test]
    fn a_leaning_wall_closes_smoothly_with_few_points() {
        let points: Vec<DVec3> = (0..10)
            .map(|k| {
                let t = f64::from(k) * std::f64::consts::TAU / 10.0;
                DVec3::new(6.0 * t.cos(), 3.0 * t.sin() * (1.0 + 0.1 * t.cos()), 0.0)
            })
            .collect();
        let low = NurbsCurve::closed_through(&points).unwrap();
        let out = DVec3::Z * 0.4;
        let place = |t: f64| {
            let e = low.evaluate(t);
            let way = e.d1.normalize();
            let turn = (e.d2 - way * e.d2.dot(way)) / e.d1.length();
            (e.point - way.cross(out) + DVec3::Z, e.d1 - turn.cross(out))
        };
        let wall = ruled_beside(&low, &place, 1e-4).unwrap();
        assert!(wall.nu() < 80, "{}", wall.nu());
        for v in [0.0, 0.5, 1.0] {
            let (a, b) = wall.domain_u();
            let (s, e) = (wall.evaluate(a, v), wall.evaluate(b, v));
            assert!((s.point - e.point).length() < 1e-12);
            assert!((s.du - e.du).length() < 1e-9 && (s.duu - e.duu).length() < 1e-6);
            for k in 0..=200 {
                let t = a + (b - a) * f64::from(k) / 200.0;
                let p = low.evaluate(t).point * (1.0 - v) + place(t).0 * v;
                assert!((wall.evaluate(t, v).point - p).length() < 2e-4);
            }
        }
    }
}
