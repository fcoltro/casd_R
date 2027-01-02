//! Surfaces through a net of curves: Coons patches and Gordon surfaces.

use kernel_math::DVec3;

use crate::curves::nurbs::NurbsCurve;
use crate::fitting::interpolate_surface_grid;
use crate::numeric::linspace;
use crate::surfaces::loft::made_compatible;
use crate::surfaces::nurbs::NurbsSurface;
use crate::surfaces::sweep::without_weights;
use crate::traits::{GeomError, ParametricCurve, ParametricSurface};

/// The even mix of four curves around a patch (Coons): `c_v0` and `c_v1` run along `u`, `d_u0` and
/// `d_u1` along `v`. It goes exactly through them, with no more control points than they have.
/// Rational ones are followed within `tolerance`.
pub fn coons_patch(
    c_v0: &NurbsCurve,
    c_v1: &NurbsCurve,
    d_u0: &NurbsCurve,
    d_u1: &NurbsCurve,
    tolerance: f64,
) -> Result<NurbsSurface, GeomError> {
    let alike = |a: &NurbsCurve, b: &NurbsCurve| {
        made_compatible(vec![
            without_weights(a, tolerance)?,
            without_weights(b, tolerance)?,
        ])
    };
    let (along_u, along_v) = (alike(c_v0, c_v1)?, alike(d_u0, d_u1)?);
    let points = |c: &NurbsCurve| -> Vec<DVec3> {
        let h = c.control_points_hom().iter();
        h.map(|h| h.truncate() / h.w).collect()
    };
    // Where the control points of a function that only grows evenly are.
    let even = |c: &NurbsCurve| -> Vec<f64> {
        let (p, k) = (c.degree(), c.knots());
        (0..c.control_points_hom().len())
            .map(|i| k[i + 1..=i + p].iter().sum::<f64>() / p as f64)
            .collect()
    };
    let [c0, c1] = [0, 1].map(|k| points(&along_u[k]));
    let [d0, d1] = [0, 1].map(|k| points(&along_v[k]));
    let (at_u, at_v) = (even(&along_u[0]), even(&along_v[0]));
    let (nu, nv) = (c0.len(), d0.len());
    let corner = |a: DVec3, b: DVec3| (a + b) * 0.5;
    let p00 = corner(c0[0], d0[0]);
    let p10 = corner(c0[nu - 1], d1[0]);
    let p01 = corner(c1[0], d0[nv - 1]);
    let p11 = corner(c1[nu - 1], d1[nv - 1]);
    let mut net = Vec::with_capacity(nu * nv);
    for (i, &u) in at_u.iter().enumerate() {
        for (j, &v) in at_v.iter().enumerate() {
            let across_v = c0[i] * (1.0 - v) + c1[i] * v;
            let across_u = d0[j] * (1.0 - u) + d1[j] * u;
            let flat = (p00 * (1.0 - u) + p10 * u) * (1.0 - v) + (p01 * (1.0 - u) + p11 * u) * v;
            net.push(across_v + across_u - flat);
        }
    }
    NurbsSurface::new(
        along_u[0].degree(),
        along_v[0].degree(),
        along_u[0].knots().to_vec(),
        along_v[0].knots().to_vec(),
        nu,
        nv,
        &net,
        &vec![1.0; nu * nv],
    )
}

/// What [`network_surface`] gives.
#[derive(Debug, Clone)]
pub struct NetworkSurface {
    pub surface: NurbsSurface,
    /// Number of curves in each of the two directions.
    pub counts: (usize, usize),
    /// Largest distance of the curves from the surface.
    pub max_deviation: f64,
}

/// A function through points that grows wherever the points do, smooth up to the second
/// derivative unless that would make it turn back.
struct Growing {
    x: Vec<f64>,
    y: Vec<f64>,
    slope: Vec<f64>,
}

impl Growing {
    fn through(x: Vec<f64>, y: Vec<f64>) -> Self {
        let n = x.len();
        let secant: Vec<f64> = (1..n)
            .map(|i| (y[i] - y[i - 1]) / (x[i] - x[i - 1]))
            .collect();
        // The slopes of a natural cubic spline, by elimination from the front and back again.
        let (mut up, mut slope) = (vec![0.5; n], vec![0.0; n]);
        slope[0] = 1.5 * secant[0];
        for i in 1..n {
            let (low, mid, high, rhs) = if i + 1 < n {
                let (h0, h1) = (x[i] - x[i - 1], x[i + 1] - x[i]);
                let rhs = 3.0 * (h1 * secant[i - 1] + h0 * secant[i]);
                (h1, 2.0 * (h0 + h1), h0, rhs)
            } else {
                (1.0, 2.0, 0.0, 3.0 * secant[i - 1])
            };
            let pivot = mid - low * up[i - 1];
            up[i] = high / pivot;
            slope[i] = (rhs - low * slope[i - 1]) / pivot;
        }
        for i in (0..n - 1).rev() {
            slope[i] -= up[i] * slope[i + 1];
        }
        for (i, slope) in slope.iter_mut().enumerate() {
            let beside = &secant[i.saturating_sub(1)..(i + 1).min(n - 1)];
            let least = beside.iter().copied().fold(f64::INFINITY, f64::min);
            *slope = slope.clamp(0.0, 3.0 * least);
        }
        Self { x, y, slope }
    }

    fn at(&self, x: f64) -> f64 {
        let i = self
            .x
            .partition_point(|k| *k <= x)
            .clamp(1, self.x.len() - 1);
        let h = self.x[i] - self.x[i - 1];
        let t = ((x - self.x[i - 1]) / h).clamp(0.0, 1.0);
        let (a, b) = (self.y[i - 1], self.y[i]);
        let (da, db) = (self.slope[i - 1] * h, self.slope[i] * h);
        let s = 1.0 - t;
        a * s * s * (1.0 + 2.0 * t) + b * t * t * (3.0 - 2.0 * t) + da * t * s * s - db * t * t * s
    }
}

/// Where two curves are nearest to each other: both parameters and the distance.
fn nearest(a: &NurbsCurve, b: &NurbsCurve) -> (f64, f64, f64) {
    const N: usize = 64;
    let ((a0, a1), (b0, b1)) = (a.domain(), b.domain());
    let (ta, tb) = (linspace(a0, a1, N + 1), linspace(b0, b1, N + 1));
    let points = |c: &NurbsCurve, t: &[f64]| -> Vec<DVec3> {
        t.iter().map(|&t| c.evaluate(t).point).collect()
    };
    let (pa, pb) = (points(a, &ta), points(b, &tb));
    let gap = |i: usize, j: usize| (pa[i] - pb[j]).length_squared();
    // The places that are nearer than those around them.
    let mut seeds: Vec<(f64, usize, usize)> = Vec::new();
    for i in 0..=N {
        for j in 0..=N {
            let d = gap(i, j);
            let around = (i.saturating_sub(1)..=(i + 1).min(N))
                .flat_map(|k| (j.saturating_sub(1)..=(j + 1).min(N)).map(move |l| (k, l)));
            if around.into_iter().all(|(k, l)| gap(k, l) >= d) {
                seeds.push((d, i, j));
            }
        }
    }
    seeds.sort_by(|x, y| x.0.total_cmp(&y.0));
    seeds
        .iter()
        .take(8)
        .map(|&(_, i, j)| {
            let (mut s, mut t) = (ta[i], tb[j]);
            for _ in 0..40 {
                let (ea, eb) = (a.evaluate(s), b.evaluate(t));
                let r = ea.point - eb.point;
                let (aa, ab, bb) = (ea.d1.dot(ea.d1), ea.d1.dot(eb.d1), eb.d1.dot(eb.d1));
                let (ra, rb) = (-ea.d1.dot(r), eb.d1.dot(r));
                let det = aa * bb - ab * ab;
                let (ds, dt) = if det > 1e-12 * aa * bb {
                    ((bb * ra + ab * rb) / det, (ab * ra + aa * rb) / det)
                } else {
                    (ra / aa.max(1e-30), 0.0)
                };
                let (s1, t1) = ((s + ds).clamp(a0, a1), (t + dt).clamp(b0, b1));
                let moved = (s1 - s).abs() / (a1 - a0) + (t1 - t).abs() / (b1 - b0);
                (s, t) = (s1, t1);
                if moved < 1e-14 {
                    break;
                }
            }
            let d = (a.evaluate(s).point - b.evaluate(t).point).length();
            (s, t, d)
        })
        .min_by(|x, y| x.2.total_cmp(&y.2))
        .unwrap_or((a0, b0, f64::INFINITY))
}

/// A curve of the net, run through so that it meets all others at the same values.
struct Strand<'a> {
    curve: &'a NurbsCurve,
    /// Length of the curve, as a part of the whole, to its parameter.
    at_length: Growing,
    /// Value in the net to length.
    to_length: Growing,
}

impl Strand<'_> {
    fn point(&self, x: f64) -> DVec3 {
        let t = self.at_length.at(self.to_length.at(x));
        self.curve.evaluate(t).point
    }
}

/// The curves of one direction, with the mean values at which they meet the others.
///
/// `meets[k]` are the parameters at which `curves[k]` meets the others, in their order.
fn strands<'a>(
    curves: &[&'a NurbsCurve],
    meets: &[Vec<f64>],
) -> Result<(Vec<Strand<'a>>, Vec<f64>), GeomError> {
    const N: usize = 512;
    let twisted = GeomError::InvalidParameter(
        "the curves of the net must cross each other in the same order everywhere",
    );
    let mut lengths = Vec::new();
    let mut tables = Vec::new();
    for (curve, at) in curves.iter().zip(meets) {
        let (from, to) = (at[0], at[at.len() - 1]);
        let t = linspace(from, to, N + 1);
        let p: Vec<DVec3> = t.iter().map(|&t| curve.evaluate(t).point).collect();
        let mut length = vec![0.0; N + 1];
        for i in 1..=N {
            length[i] = length[i - 1] + (p[i] - p[i - 1]).length().max(1e-300);
        }
        let whole = length[N];
        let length: Vec<f64> = length.iter().map(|l| l / whole).collect();
        let place = |t: f64| (t - from) / (to - from);
        let to_length = Growing::through(linspace(0.0, 1.0, N + 1), length.clone());
        let own: Vec<f64> = at.iter().map(|&t| to_length.at(place(t))).collect();
        if own.windows(2).any(|w| w[1] - w[0] < 1e-6) || !whole.is_finite() {
            return Err(twisted);
        }
        lengths.push(own);
        tables.push(Growing::through(length, t));
    }
    let n = curves.len() as f64;
    let values: Vec<f64> = (0..meets[0].len())
        .map(|i| lengths.iter().map(|l| l[i]).sum::<f64>() / n)
        .collect();
    let strands = (curves.iter().zip(tables).zip(lengths))
        .map(|((curve, at_length), own)| Strand {
            curve,
            at_length,
            to_length: Growing::through(values.clone(), own),
        })
        .collect();
    Ok((strands, values))
}

/// `values` with `n - 1` more between any two of them, but never fewer than four in all.
fn refined(values: &[f64], n: usize) -> Vec<f64> {
    let n = n.max(3usize.div_ceil(values.len() - 1));
    let mut out = vec![values[0]];
    for w in values.windows(2) {
        out.extend((1..=n).map(|k| w[0] + (w[1] - w[0]) * k as f64 / n as f64));
    }
    out
}

/// Gordon surface: the sum of the surfaces through the curves of each direction, without the one
/// through their crossings. Exact at the points that it is calculated from.
fn boolean_sum(
    (along_u, v): (&[Strand<'_>], &[f64]),
    (along_v, u): (&[Strand<'_>], &[f64]),
    n: usize,
) -> Result<NurbsSurface, GeomError> {
    let (us, vs) = (refined(u, n), refined(v, n));
    let (nu, nv) = (us.len(), vs.len());
    let grid = |a: &[f64], b: &[f64], f: &dyn Fn(usize, usize) -> DVec3| -> Vec<DVec3> {
        (0..a.len())
            .flat_map(|i| (0..b.len()).map(move |j| f(i, j)))
            .collect()
    };
    let rows = grid(&us, v, &|i, j| along_u[j].point(us[i]));
    let columns = grid(u, &vs, &|i, j| along_v[i].point(vs[j]));
    let crossings = grid(u, v, &|i, j| {
        0.5 * (along_u[j].point(u[i]) + along_v[i].point(v[j]))
    });
    let by_rows = interpolate_surface_grid(nu, v.len(), 3, 3, &us, v, &rows)?;
    let by_columns = interpolate_surface_grid(u.len(), nv, 3, 3, u, &vs, &columns)?;
    let common = interpolate_surface_grid(u.len(), v.len(), 3, 3, u, v, &crossings)?;
    let sum = grid(&us, &vs, &|i, j| {
        let at = |s: &NurbsSurface| s.evaluate(us[i], vs[j]).point;
        at(&by_rows) + at(&by_columns) - at(&common)
    });
    interpolate_surface_grid(nu, nv, 3, 3, &us, &vs, &sum)
}

/// Surface through a net of curves that cross each other (a Gordon surface).
///
/// The curves may come in any order and run either way. Each curve of one direction has to cross
/// all curves of the other one. What sticks out beyond the outermost curves is left out. Curves
/// that miss each other by less than a thousandth of the size of the net count as crossing, and
/// the surface then runs between them.
pub fn network_surface(curves: &[NurbsCurve]) -> Result<NetworkSurface, GeomError> {
    let n = curves.len();
    if n < 4 {
        return Err(GeomError::InvalidParameter(
            "a net needs two curves in each direction",
        ));
    }
    let boxes = curves.iter().map(ParametricCurve::bounding_box);
    let whole = boxes.reduce(|a, b| a.union(&b)).expect("there are curves");
    let size = (whole.max() - whole.min()).length();
    let mut meets = vec![vec![None; n]; n];
    for i in 0..n {
        for j in i + 1..n {
            let (s, t, d) = nearest(&curves[i], &curves[j]);
            if d <= 1e-3 * size {
                (meets[i][j], meets[j][i]) = (Some(s), Some(t));
            }
        }
    }
    // All curves that the first one meets run across it, and the others along with it.
    let (across, along): (Vec<usize>, Vec<usize>) = (0..n).partition(|&j| meets[0][j].is_some());
    if across.len() < 2 || along.len() < 2 {
        return Err(GeomError::InvalidParameter(
            "a net needs two curves in each direction that cross the others",
        ));
    }
    let crossing =
        |a: &[usize], b: &[usize]| a.iter().all(|&i| b.iter().all(|&j| meets[i][j].is_some()));
    let apart = |a: &[usize]| a.iter().all(|&i| a.iter().all(|&j| meets[i][j].is_none()));
    if !crossing(&along, &across) {
        return Err(GeomError::InvalidParameter(
            "each curve of the net must cross all curves of the other direction",
        ));
    }
    if !apart(&along) || !apart(&across) {
        return Err(GeomError::InvalidParameter(
            "curves of the same direction of the net must not meet",
        ));
    }
    let meet = |i: usize, j: usize| meets[i][j].expect("checked above");
    let sorted = |mut which: Vec<usize>, by: usize| {
        which.sort_by(|&a, &b| meet(by, a).total_cmp(&meet(by, b)));
        which
    };
    let (along, across) = (sorted(along, across[0]), sorted(across, 0));
    // Each curve in the direction in which it meets the others in their order.
    let directed = |own: &[usize], others: &[usize]| -> Result<_, GeomError> {
        let mut turned = Vec::new();
        for &i in own {
            let at: Vec<f64> = others.iter().map(|&j| meet(i, j)).collect();
            let (a, b) = curves[i].domain();
            turned.push(if at[0] > at[at.len() - 1] {
                let back = curves[i].reverse();
                let (c, _) = back.domain();
                (back, at.iter().map(|t| c + (b - t)).collect())
            } else {
                debug_assert!(a < b);
                (curves[i].clone(), at)
            });
        }
        Ok(turned)
    };
    let (rows, columns) = (directed(&along, &across)?, directed(&across, &along)?);
    let split =
        |x: &[(NurbsCurve, Vec<f64>)]| -> Vec<Vec<f64>> { x.iter().map(|c| c.1.clone()).collect() };
    let (row_curves, column_curves): (Vec<_>, Vec<_>) = (
        rows.iter().map(|c| &c.0).collect(),
        columns.iter().map(|c| &c.0).collect(),
    );
    let (rows, u) = strands(&row_curves, &split(&rows))?;
    let (columns, v) = strands(&column_curves, &split(&columns))?;

    let mut per_span = 2;
    loop {
        let surface = boolean_sum((&rows, &v), (&columns, &u), per_span)?;
        let (us, vs) = (refined(&u, 5 * per_span), refined(&v, 5 * per_span));
        let mut off = 0.0_f64;
        for (strand, &v) in rows.iter().zip(&v) {
            for &u in &us {
                off = off.max((surface.evaluate(u, v).point - strand.point(u)).length());
            }
        }
        for (strand, &u) in columns.iter().zip(&u) {
            for &v in &vs {
                off = off.max((surface.evaluate(u, v).point - strand.point(v)).length());
            }
        }
        let next = 2 * per_span;
        if off <= 1e-5 * size || next * (u.len().max(v.len()) - 1) > 96 {
            return Ok(NetworkSurface {
                surface,
                counts: (rows.len(), columns.len()),
                max_deviation: off,
            });
        }
        per_span = next;
    }
}

#[cfg(test)]
mod tests {

    use super::*;
    use crate::curves::bezier::BezierCurve;
    use crate::curves::interpolate::{Parameterization, interpolate_ep_curve};
    use crate::surfaces::sweep::sweep_two_rails;

    #[test]
    fn two_rail_sweep_and_coons_gordon_interpolate_boundary_network() {
        let rail_a = BezierCurve::new(vec![
            DVec3::new(0.0, 0.0, 0.0),
            DVec3::new(0.0, 2.5, 0.5),
            DVec3::new(0.0, 5.0, 0.0),
        ])
        .unwrap();
        let rail_b = BezierCurve::new(vec![
            DVec3::new(4.0, 0.0, 0.0),
            DVec3::new(4.5, 2.5, 0.3),
            DVec3::new(4.0, 5.0, 0.0),
        ])
        .unwrap();
        let prof = BezierCurve::new(vec![
            DVec3::new(0.0, 0.0, 0.0),
            DVec3::new(2.0, 0.0, 0.9),
            DVec3::new(4.0, 0.0, 0.0),
        ])
        .unwrap();

        let sw2 = sweep_two_rails(
            &NurbsCurve::from_bezier(&rail_a),
            &NurbsCurve::from_bezier(&rail_b),
            &NurbsCurve::from_bezier(&prof),
            1e-6,
        )
        .unwrap();
        let sw2 = &sw2.surfaces[0];
        // Check u=0 matches rail_a and u=1 matches rail_b at endpoints
        assert!((sw2.evaluate(0.0, 0.0).point - rail_a.evaluate(0.0).point).length() < 1e-10);
        assert!((sw2.evaluate(1.0, 1.0).point - rail_b.evaluate(1.0).point).length() < 1e-10);

        // Coons patch interpolating 4 boundary curves
        let c_v0 = BezierCurve::new(vec![
            DVec3::new(0.0, 0.0, 0.0),
            DVec3::new(2.0, 0.0, 0.4),
            DVec3::new(4.0, 0.0, 0.0),
        ])
        .unwrap();
        let c_v1 = BezierCurve::new(vec![
            DVec3::new(0.0, 5.0, 0.0),
            DVec3::new(2.0, 5.0, 0.6),
            DVec3::new(4.0, 5.0, 0.0),
        ])
        .unwrap();
        let coons = {
            let [a, b, c, d] = [&c_v0, &c_v1, &rail_a, &rail_b].map(NurbsCurve::from_bezier);
            coons_patch(&a, &b, &c, &d, 1e-6).unwrap()
        };
        assert_eq!((coons.nu(), coons.nv()), (3, 3));
        for k in 0..=8 {
            let s = k as f64 / 8.0;
            assert!((coons.evaluate(s, 0.0).point - c_v0.evaluate(s).point).length() < 1e-10);
            assert!((coons.evaluate(s, 1.0).point - c_v1.evaluate(s).point).length() < 1e-10);
            assert!((coons.evaluate(0.0, s).point - rail_a.evaluate(s).point).length() < 1e-10);
            assert!((coons.evaluate(1.0, s).point - rail_b.evaluate(s).point).length() < 1e-10);
        }
    }

    /// The height of a smooth hill over the floor.
    fn hill(x: f64, y: f64) -> DVec3 {
        DVec3::new(x, y, (0.6 * x).sin() * (0.5 * y).cos())
    }

    fn through(f: impl Fn(f64) -> DVec3) -> NurbsCurve {
        let points: Vec<DVec3> = (0..=24).map(|i| f(f64::from(i) / 24.0)).collect();
        interpolate_ep_curve(&points, 3, Parameterization::ChordLength).unwrap()
    }

    #[test]
    fn a_patch_between_lines_and_an_arc_is_light() {
        let v = DVec3::new;
        let line = |a, b| NurbsCurve::line(a, b).unwrap();
        let [a, b, c, d] = [v(1., 0., 0.), v(0., 1., 0.), v(1., 0., 2.), v(0., 1., 2.)];
        let plain = coons_patch(&line(a, b), &line(c, d), &line(a, c), &line(b, d), 1e-6).unwrap();
        assert_eq!((plain.nu(), plain.nv()), (2, 2));
        let frame = crate::frame::Axis3::world(DVec3::ZERO);
        let arc = NurbsCurve::arc(frame, 1.0, 0.0, std::f64::consts::FRAC_PI_2).unwrap();
        let s = coons_patch(&arc, &line(c, d), &line(a, c), &line(b, d), 1e-5).unwrap();
        assert!(s.nu() <= 8 && s.nv() == 2, "{}", s.nu());
        for k in 0..=20 {
            let p = s.evaluate(f64::from(k) / 20.0, 0.0).point;
            assert!((p.length() - 1.0).abs() < 1e-5 && p.z.abs() < 1e-12);
        }
    }

    #[test]
    fn a_net_in_any_order_and_direction_gives_a_surface_through_all_of_its_curves() {
        // They stick out on both sides, and every other one runs backwards.
        let way = |k: usize, t: f64| if k % 2 == 1 { 1.0 - t } else { t };
        let mut curves = Vec::new();
        for (k, at) in [2.0, 0.0, 4.0].into_iter().enumerate() {
            curves.push(through(|t| hill(-0.5 + 7.0 * way(k, t), at)));
        }
        for (k, at) in [6.0, 0.0, 3.5, 1.0].into_iter().enumerate() {
            curves.insert(k, through(|t| hill(at, -0.3 + 5.0 * way(k, t))));
        }
        let net = network_surface(&curves).unwrap();
        assert!(matches!(net.counts, (3, 4) | (4, 3)));
        assert!(net.max_deviation < 1e-4, "{}", net.max_deviation);
        let s = &net.surface;
        for i in 0..=20 {
            for j in 0..=20 {
                let p = s.evaluate(f64::from(i) / 20.0, f64::from(j) / 20.0).point;
                assert!(p.x > -1e-3 && p.x < 6.001 && p.y > -1e-3 && p.y < 4.001);
                assert!((p - hill(p.x, p.y)).length() < 0.03, "{p:?}");
            }
        }
    }

    #[test]
    fn a_flat_net_gives_a_flat_surface_with_few_points() {
        let line = |a: (f64, f64), b: (f64, f64)| {
            let p = |(x, y)| DVec3::new(x, y, 1.0);
            NurbsCurve::line(p(a), p(b)).unwrap()
        };
        let net = network_surface(&[
            line((0.0, 0.0), (4.0, 0.0)),
            line((4.0, 0.0), (4.0, 3.0)),
            line((4.0, 3.0), (0.0, 3.0)),
            line((0.0, 3.0), (0.0, 0.0)),
        ])
        .unwrap();
        assert!(net.max_deviation < 1e-9);
        let middle = net.surface.evaluate(0.5, 0.5).point;
        assert!((middle - DVec3::new(2.0, 1.5, 1.0)).length() < 1e-9);
        assert!(net.surface.nu() <= 4 && net.surface.nv() <= 4);
    }

    #[test]
    fn what_is_no_net_is_refused() {
        let line = |a: [f64; 2], b: [f64; 2]| {
            NurbsCurve::line(DVec3::new(a[0], a[1], 0.0), DVec3::new(b[0], b[1], 0.0)).unwrap()
        };
        let (a, b) = (line([0.0, 0.0], [4.0, 0.0]), line([0.0, 3.0], [4.0, 3.0]));
        let c = line([1.0, -1.0], [1.0, 4.0]);
        // Too short to reach the second one, one that turns aside, and too few.
        let short = line([3.0, -1.0], [3.0, 2.0]);
        let aslant = line([0.5, -1.0], [2.0, 4.0]);
        for curves in [
            vec![a.clone(), b.clone(), c.clone(), short],
            vec![a.clone(), b.clone(), c.clone(), aslant],
            vec![a, b, c],
        ] {
            assert!(network_surface(&curves).is_err());
        }
    }
}
