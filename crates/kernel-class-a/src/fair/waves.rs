//! Takes the short waves out of a shape and leaves its large form as it is.
//!
//! The new shape keeps near to the old one and changes its curvature slowly:
//! `∫ |S − S₀|² + μ⁶ ∫ |S‴|²`. A wave of length `l` is left with the share
//! `1 / (1 + (2πμ / l)⁶)`, so that those much shorter than `2πμ` go and longer ones stay.

use kernel_geom::{NurbsCurve, NurbsSurface};
use kernel_math::{DVec3, DVec4, bspline_basis_derivs, find_knot_span};

use crate::ClassAError;
use crate::fair::energy::knot_spans;
use crate::fair::nurbs_surface::{NurbsEdgeLock, solve_fairing_spd_3d};
use crate::fair::quadrature::gl_rule;

/// A shape without its short waves.
#[derive(Debug, Clone)]
pub struct Calmed<T> {
    pub shape: T,
    /// The furthest way of a control point.
    pub moved: f64,
}

/// One direction of a net of control points.
struct Way {
    n: usize,
    degree: usize,
    /// `∫ N_i N_j`.
    near: Vec<f64>,
    /// The same of the third derivatives, in parts of the length of the whole. Shapes of a lower
    /// degree have none, and the highest derivative that they do have takes its place.
    change: Vec<f64>,
    /// How many derivatives that are.
    order: usize,
    held: [usize; 2],
}

impl Way {
    fn new(degree: usize, knots: &[f64], n: usize, held: [NurbsEdgeLock; 2]) -> Self {
        let order = degree.min(3);
        let whole = knots[n] - knots[degree];
        let (nodes, weights) = gl_rule(degree, false);
        let (mut near, mut change) = (vec![0.0; n * n], vec![0.0; n * n]);
        for (a, b) in knot_spans(knots, degree, n) {
            let span = find_knot_span(n, degree, 0.5 * (a + b), knots);
            for (t, w) in nodes.iter().zip(weights) {
                let d = bspline_basis_derivs(span, a + (b - a) * t, degree, order, knots);
                let w = (b - a) * w / whole;
                let scale = whole.powi(2 * order as i32);
                for i in 0..=degree {
                    for j in 0..=degree {
                        let at = (span - degree + i) * n + span - degree + j;
                        near[at] += w * d[0][i] * d[0][j];
                        change[at] += w * scale * d[order][i] * d[order][j];
                    }
                }
            }
        }
        Self {
            n,
            degree,
            near,
            change,
            order,
            held: held.map(NurbsEdgeLock::locked_rows),
        }
    }

    /// A direction in which there is nothing.
    fn none() -> Self {
        Self {
            n: 1,
            degree: 0,
            near: vec![1.0],
            change: vec![0.0],
            order: 0,
            held: [0; 2],
        }
    }

    fn is_held(&self, i: usize) -> bool {
        i < self.held[0] || i + self.held[1] >= self.n
    }

    fn beside(&self, i: usize) -> std::ops::RangeInclusive<usize> {
        i.saturating_sub(self.degree)..=(i + self.degree).min(self.n - 1)
    }

    /// The weight of the changes for waves of a length, as a part of the whole.
    fn weight(&self, length: f64) -> f64 {
        (length / std::f64::consts::TAU).powi(2 * self.order as i32)
    }
}

/// The ways of the points of a net, in rows along `v`.
fn ways_of(points: &[DVec3], u: &Way, v: &Way, length: f64) -> Result<Vec<DVec3>, ClassAError> {
    let (weight_u, weight_v) = (u.weight(length), v.weight(length));
    let free: Vec<usize> = (0..points.len())
        .filter(|k| !u.is_held(k / v.n) && !v.is_held(k % v.n))
        .collect();
    let mut slot = vec![usize::MAX; points.len()];
    for (s, k) in free.iter().enumerate() {
        slot[*k] = s;
    }
    let mut entries = Vec::new();
    let mut pull = vec![DVec3::ZERO; free.len()];
    for (s, k) in free.iter().enumerate() {
        let (i, j) = (k / v.n, k % v.n);
        for a in u.beside(i) {
            for b in v.beside(j) {
                let (at_u, at_v, to) = (i * u.n + a, j * v.n + b, a * v.n + b);
                let change = weight_u * u.change[at_u] * v.near[at_v]
                    + weight_v * u.near[at_u] * v.change[at_v];
                // From the point itself, so that the place in the world does not matter.
                pull[s] += (points[*k] - points[to]) * change;
                if slot[to] != usize::MAX {
                    entries.push((s, slot[to], change + u.near[at_u] * v.near[at_v]));
                }
            }
        }
    }
    let moves = solve_fairing_spd_3d(free.len(), &entries, &pull)?;
    let mut out = vec![DVec3::ZERO; points.len()];
    for (k, d) in free.into_iter().zip(moves) {
        out[k] = d;
    }
    Ok(out)
}

fn points_of(net: &[DVec4]) -> Vec<DVec3> {
    net.iter().map(|h| h.truncate() / h.w).collect()
}

fn move_points(net: &mut [DVec4], ways: &[DVec3]) -> f64 {
    for (h, d) in net.iter_mut().zip(ways) {
        let p = *d * h.w;
        *h = DVec4::new(h.x + p.x, h.y + p.y, h.z + p.z, h.w);
    }
    ways.iter().map(|d| d.length()).fold(0.0, f64::max)
}

/// Takes the waves out of a surface that are shorter than `length`, a part of the whole surface.
/// The edges are held in the order U start, U end, V start, V end. Weights stay.
pub fn calm_surface(
    surface: &NurbsSurface,
    held: [NurbsEdgeLock; 4],
    length: f64,
) -> Result<Calmed<NurbsSurface>, ClassAError> {
    let s = surface;
    let [a, b, c, d] = held;
    let u = Way::new(s.deg_u(), s.knots_u(), s.nu(), [a, b]);
    let v = Way::new(s.deg_v(), s.knots_v(), s.nv(), [c, d]);
    let ways = ways_of(&points_of(s.control_points_hom()), &u, &v, length)?;
    let mut shape = s.clone();
    let moved = move_points(shape.control_points_hom_mut(), &ways);
    Ok(Calmed { shape, moved })
}

/// Takes the waves out of a curve that are shorter than `length`, a part of the whole curve.
pub fn calm_curve(
    curve: &NurbsCurve,
    held: [NurbsEdgeLock; 2],
    length: f64,
) -> Result<Calmed<NurbsCurve>, ClassAError> {
    let points = points_of(curve.control_points_hom());
    let u = Way::new(curve.degree(), curve.knots(), points.len(), held);
    let ways = ways_of(&points, &u, &Way::none(), length)?;
    let mut shape = curve.clone();
    let moved = move_points(shape.control_points_hom_mut(), &ways);
    Ok(Calmed { shape, moved })
}

/// How much the curvature of a net changes: `∫ |S‴|²` in both directions.
fn changes(points: &[DVec3], u: &Way, v: &Way) -> f64 {
    let mut sum = 0.0;
    for (k, p) in points.iter().enumerate() {
        let (i, j) = (k / v.n, k % v.n);
        for a in u.beside(i) {
            for b in v.beside(j) {
                let (at_u, at_v) = (i * u.n + a, j * v.n + b);
                let change = u.change[at_u] * v.near[at_v] + u.near[at_u] * v.change[at_v];
                sum += change * (*p - points[0]).dot(points[a * v.n + b] - points[0]);
            }
        }
    }
    sum.max(0.0)
}

/// How wavy a surface is, for comparing it with a calmer one.
pub fn surface_waves(s: &NurbsSurface) -> f64 {
    let free = [NurbsEdgeLock::Free; 2];
    let u = Way::new(s.deg_u(), s.knots_u(), s.nu(), free);
    let v = Way::new(s.deg_v(), s.knots_v(), s.nv(), free);
    changes(&points_of(s.control_points_hom()), &u, &v)
}

/// How wavy a curve is, for comparing it with a calmer one.
pub fn curve_waves(c: &NurbsCurve) -> f64 {
    let points = points_of(c.control_points_hom());
    let u = Way::new(
        c.degree(),
        c.knots(),
        points.len(),
        [NurbsEdgeLock::Free; 2],
    );
    changes(&points, &u, &Way::none())
}

#[cfg(test)]
mod tests {
    use super::*;
    use kernel_geom::{ParametricCurve, ParametricSurface, rebuild_surface};
    use kernel_geom::{SurfaceExplicitControl, interpolate_surface_grid};
    use std::f64::consts::TAU;

    const N: usize = 41;

    /// A large hill, with `ripple` of them across it as waves of a tenth of its size.
    fn hill(ripple: f64) -> NurbsSurface {
        let at: Vec<f64> = (0..N).map(|k| k as f64 / (N - 1) as f64).collect();
        let points: Vec<DVec3> = (0..N * N)
            .map(|k| {
                let (u, v) = (at[k / N], at[k % N]);
                let large = (0.5 * TAU * u).sin() * (0.5 * TAU * v).sin();
                let small = ripple * (TAU * 10.0 * u).sin() * (TAU * 10.0 * v).cos();
                DVec3::new(10.0 * u + 1e4, 10.0 * v, 2.0 * large + small)
            })
            .collect();
        interpolate_surface_grid(N, N, 3, 3, &at, &at, &points).unwrap()
    }

    fn most_apart(a: &NurbsSurface, b: &NurbsSurface) -> f64 {
        (0..=900)
            .map(|k| {
                let (u, v) = (f64::from(k / 30) / 30.0, f64::from(k % 30) / 30.0);
                (a.evaluate(u.min(1.0), v).point - b.evaluate(u.min(1.0), v).point).length()
            })
            .fold(0.0, f64::max)
    }

    #[test]
    fn ripples_go_and_the_hill_stays() {
        let (wavy, clean) = (hill(0.05), hill(0.0));
        assert!(most_apart(&wavy, &clean) > 0.04);
        let calm = calm_surface(&wavy, [NurbsEdgeLock::Free; 4], 0.4).unwrap();
        // The ripples are gone, and the hill of height 2 gives way by less than a hundredth.
        let calm_hill = calm_surface(&clean, [NurbsEdgeLock::Free; 4], 0.4).unwrap();
        let left = |k: u32| {
            let (u, v) = (f64::from(k / 30) / 30.0, f64::from(k % 30) / 30.0);
            let [a, b] = [&calm.shape, &calm_hill.shape].map(|s| s.evaluate(u, v).point);
            (
                (a - b).length(),
                (0.2..=0.8).contains(&u) && (0.2..=0.8).contains(&v),
            )
        };
        let most = |inside: bool| {
            let all = (0..=900).map(left).filter(|l| l.1 || !inside);
            all.map(|l| l.0).fold(0.0, f64::max)
        };
        assert!(most(true) < 0.001 && most(false) < 0.01);
        assert!(most_apart(&calm_hill.shape, &clean) < 0.02);
        assert!(surface_waves(&calm.shape) < 0.01 * surface_waves(&wavy));
        // What is calm already stays where it is.
        let same = calm_surface(&clean, [NurbsEdgeLock::G1; 4], 0.4).unwrap();
        assert!(same.moved < 0.01, "{}", same.moved);
    }

    #[test]
    fn held_edges_stay_exactly() {
        let wavy = hill(0.05);
        let held = [
            NurbsEdgeLock::G2,
            NurbsEdgeLock::G0,
            NurbsEdgeLock::G1,
            NurbsEdgeLock::G3,
        ];
        let calm = calm_surface(&wavy, held, 0.5).unwrap().shape;
        let (a, b) = (wavy.control_points_hom(), calm.control_points_hom());
        for (k, (a, b)) in a.iter().zip(b).enumerate() {
            let (i, j) = (k / N, k % N);
            let stays = i < 3 || i == N - 1 || j < 2 || j + 4 >= N;
            assert_eq!(stays, a.x == b.x && a.y == b.y && a.z == b.z, "{i} {j}");
        }
    }

    #[test]
    fn longer_waves_take_a_longer_length() {
        let at = |length: f64| {
            let c = {
                let p: Vec<DVec3> = (0..60)
                    .map(|k| {
                        let t = f64::from(k) / 59.0;
                        DVec3::new(20.0 * t, (TAU * 4.0 * t).sin(), 0.0)
                    })
                    .collect();
                let mut knots = vec![0.0; 4];
                knots.extend((1..57).map(|k| f64::from(k) / 57.0));
                knots.extend([1.0; 4]);
                NurbsCurve::new(3, knots, &p, &[1.0; 60]).unwrap()
            };
            let calm = calm_curve(&c, [NurbsEdgeLock::G0; 2], length)
                .unwrap()
                .shape;
            (200..800)
                .map(|k| calm.evaluate(f64::from(k) / 1000.0).point.y.abs())
                .fold(0.0, f64::max)
        };
        // The waves are a quarter of the whole long.
        assert!(at(0.1) > 0.95);
        assert!((0.3..0.7).contains(&at(0.25)), "{}", at(0.25));
        assert!(at(0.6) < 0.05, "{}", at(0.6));
    }

    #[test]
    fn few_points_and_low_degrees_work_too() {
        let wavy = hill(0.05);
        for (degree, spans) in [(1, 6), (2, 5), (3, 1), (5, 1), (7, 4)] {
            let control = SurfaceExplicitControl::new(degree, degree, spans, spans);
            let s = rebuild_surface(&wavy, control).unwrap().surface;
            for held in [NurbsEdgeLock::Free, NurbsEdgeLock::G0, NurbsEdgeLock::G3] {
                let calm = calm_surface(&s, [held; 4], 0.5).unwrap();
                assert!(calm.moved.is_finite());
                assert!(surface_waves(&calm.shape) <= surface_waves(&s) * (1.0 + 1e-6));
            }
        }
    }
}
