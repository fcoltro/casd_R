//! The length along a rail, without the kinks of its parameter.

/// Converts a fraction of a curve's length to its parameter. Rational circles and the like change
/// speed abruptly at their knots, which a blend along them would inherit as kinks.
pub(crate) struct ArcLength<'a> {
    speed: Box<dyn Fn(f64) -> f64 + 'a>,
    /// Increasing parameters and the length up to each.
    nodes: Vec<(f64, f64)>,
}

/// Five-point Gauss–Legendre rule on `[-1, 1]`.
const GAUSS: [(f64, f64); 5] = [
    (-0.906_179_845_938_664, 0.236_926_885_056_189_08),
    (-0.538_469_310_105_683_1, 0.478_628_670_499_366_47),
    (0.0, 0.568_888_888_888_888_9),
    (0.538_469_310_105_683_1, 0.478_628_670_499_366_47),
    (0.906_179_845_938_664, 0.236_926_885_056_189_08),
];

impl<'a> ArcLength<'a> {
    pub fn new(speed: impl Fn(f64) -> f64 + 'a, knots: &[f64], range: (f64, f64)) -> Self {
        const PARTS: u32 = 16;
        let mut ends = vec![range.0];
        ends.extend(knots.iter().filter(|k| **k > range.0 && **k < range.1));
        ends.push(range.1);
        ends.dedup();
        let mut map = Self {
            speed: Box::new(speed),
            nodes: vec![(range.0, 0.0)],
        };
        for w in ends.windows(2) {
            for i in 1..=PARTS {
                let t = w[0] + (w[1] - w[0]) * f64::from(i) / f64::from(PARTS);
                let (t0, s0) = map.nodes[map.nodes.len() - 1];
                map.nodes.push((t, s0 + map.length(t0, t)));
            }
        }
        map
    }

    pub fn length_of_all(&self) -> f64 {
        self.nodes[self.nodes.len() - 1].1
    }

    fn length(&self, a: f64, b: f64) -> f64 {
        let (m, h) = (0.5 * (a + b), 0.5 * (b - a));
        GAUSS
            .iter()
            .map(|(x, w)| w * (self.speed)(m + h * x))
            .sum::<f64>()
            * h
    }

    pub fn param(&self, fraction: f64) -> f64 {
        let last = self.nodes.len() - 1;
        if fraction <= 0.0 {
            return self.nodes[0].0;
        }
        if fraction >= 1.0 {
            return self.nodes[last].0;
        }
        let s = fraction * self.nodes[last].1;
        let i = self.nodes.partition_point(|n| n.1 <= s).clamp(1, last);
        let ((t0, s0), (t1, s1)) = (self.nodes[i - 1], self.nodes[i]);
        let mut t = t0 + (t1 - t0) * (s - s0) / (s1 - s0);
        for _ in 0..8 {
            let step = (s - s0 - self.length(t0, t)) / (self.speed)(t);
            t = (t + step).clamp(t0, t1);
            if step.abs() < 1e-15 * (t1 - t0) {
                break;
            }
        }
        t
    }

    /// Whether the speed changes abruptly at one of `knots`, or at the ends of a closed curve.
    pub fn has_kinks(&self, knots: &[f64], closed: bool) -> bool {
        let (a, b) = (self.nodes[0].0, self.nodes[self.nodes.len() - 1].0);
        let w = b - a;
        let h = 1e-5 * w;
        let speed = &self.speed;
        let kink = |before: f64, at: f64, after: f64| {
            (speed(before) - 2.0 * speed(at) + speed(after)).abs() / h * w > 1e-3 * speed(at)
        };
        knots
            .iter()
            .any(|k| *k > a + h && *k < b - h && kink(k - h, *k, k + h))
            || closed && kink(b - h, a, a + h)
    }
}

/// How closely the spans of a rail are to lie along it: a smooth function on `[0, 1]`, so that the
/// blend stays as smooth as it is.
pub(crate) struct Density {
    parts: Vec<f64>,
    closed: bool,
}

impl Density {
    pub const PARTS: usize = 32;

    /// From values at even distances, a multiple of `PARTS` of them.
    pub fn new(turns: &[f64], closed: bool) -> Option<Self> {
        let parts: Vec<f64> = (turns.chunks(turns.len() / Self::PARTS))
            .map(|c| c.iter().map(|t| t.hypot(1.0).powf(0.75)).sum::<f64>() / c.len() as f64)
            .collect();
        let (low, high) =
            (parts.iter()).fold((f64::INFINITY, 0.0_f64), |(a, b), x| (a.min(*x), b.max(*x)));
        (high > 1.5 * low).then_some(Self { parts, closed })
    }

    fn at(&self, g: f64) -> f64 {
        // A uniform spline of degree three over the parts.
        let n = self.parts.len() as isize;
        let x = g * n as f64 - 0.5;
        let (i, f) = (x.floor() as isize, x - x.floor());
        let weights = [
            (1.0 - f).powi(3),
            3.0 * f.powi(3) - 6.0 * f * f + 4.0,
            -3.0 * f.powi(3) + 3.0 * f * f + 3.0 * f + 1.0,
            f.powi(3),
        ];
        let part = |k: isize| {
            let k = if self.closed {
                k.rem_euclid(n)
            } else {
                k.clamp(0, n - 1)
            };
            self.parts[k as usize]
        };
        (weights.iter().enumerate())
            .map(|(k, w)| w * part(i - 1 + k as isize) / 6.0)
            .sum()
    }

    /// The map from even steps to the fractions in `range` that they lead to.
    pub fn steps(&self, range: (f64, f64)) -> ArcLength<'_> {
        let knots: Vec<f64> = (0..Self::PARTS)
            .map(|k| (k as f64 + 0.5) / Self::PARTS as f64)
            .collect();
        ArcLength::new(|g| self.at(g), &knots, range)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use kernel_geom::NurbsCurve;
    use kernel_geom::ParametricCurve;
    use kernel_math::DVec3;

    #[test]
    fn arc_length_removes_the_kinks_of_a_rational_circle() {
        let c = NurbsCurve::circle(kernel_geom::Axis3::world(DVec3::ZERO), 2.0).unwrap();
        let map = ArcLength::new(|t| c.evaluate(t).d1.length(), c.knots(), c.domain());
        assert!(map.has_kinks(c.knots(), true));
        for i in 0..=50 {
            let f = f64::from(i) / 50.0;
            let a = std::f64::consts::TAU * f;
            let p = c.evaluate(map.param(f)).point;
            assert!((p - DVec3::new(2.0 * a.cos(), 2.0 * a.sin(), 0.0)).length() < 1e-9);
        }
    }
}
