//! The smooth pieces, the outline and the plane of a curve.

use kernel_math::DVec3;

use crate::curves::nurbs::NurbsCurve;
use crate::traits::ParametricCurve;

impl NurbsCurve {
    /// The pieces between sharp corners. A curve without any stays whole.
    pub fn smooth_pieces(&self) -> Vec<Self> {
        let (a, b) = self.domain();
        let least = 1e-9 * (b - a);
        let mut rest = self.clone();
        let mut out = Vec::new();
        for (i, &k) in self.knots().iter().enumerate() {
            let times = self.knots()[i..]
                .iter()
                .take_while(|x| (**x - k).abs() <= least)
                .count();
            let first = i == 0 || (self.knots()[i - 1] - k).abs() > least;
            if !first || times < self.degree() || k <= a + least || k >= b - least {
                continue;
            }
            let h = 1e-7 * (b - a);
            let corner = self.evaluate(k).point;
            let (before, after) = (
                corner - self.evaluate(k - h).point,
                self.evaluate(k + h).point - corner,
            );
            if before.length() > 0.0
                && after.length() > 0.0
                && before.normalize().dot(after.normalize()) > 1.0 - 1e-6
            {
                continue;
            }
            if let Ok((piece, more)) = rest.split(k) {
                out.push(piece);
                rest = more;
            }
        }
        out.push(rest);
        out
    }

    /// How many chords of two degrees at most a part of the curve needs.
    fn steps_over(&self, from: f64, to: f64) -> u32 {
        if self.degree() == 1 {
            return 1;
        }
        let way = |k: u32| self.evaluate(from + (to - from) * f64::from(k) / 12.0).d1;
        let turn: f64 = (0..12)
            .map(|k| (way(k), way(k + 1)))
            .map(|(a, b)| a.cross(b).length().atan2(a.dot(b)))
            .sum();
        ((turn.to_degrees() / 1.9).ceil() as u32).clamp(4, 48)
    }

    /// Points along the curve whose chords turn by a few degrees at most.
    pub fn outline(&self) -> Vec<DVec3> {
        let mut at: Vec<f64> = Vec::new();
        let (a, b) = self.domain();
        for &k in self.knots() {
            let k = k.clamp(a, b);
            let Some(&last) = at.last() else {
                at.push(k);
                continue;
            };
            if k - last > 1e-12 * (b - a) {
                let n = self.steps_over(last, k);
                at.extend((1..=n).map(|i| last + (k - last) * f64::from(i) / f64::from(n)));
            }
        }
        at.into_iter().map(|t| self.evaluate(t).point).collect()
    }

    /// A point on the plane of a flat closed curve and its normal, around which the curve runs
    /// against the clock. `None` if the curve is not flat.
    pub fn plane(&self) -> Option<(DVec3, DVec3)> {
        let p = self.outline();
        let middle = p.iter().fold(DVec3::ZERO, |a, b| a + *b) / p.len() as f64;
        let turn = (0..p.len()).fold(DVec3::ZERO, |n, i| {
            n + (p[i] - middle).cross(p[(i + 1) % p.len()] - middle)
        });
        let size = p.iter().map(|q| (*q - middle).length()).fold(0.0, f64::max);
        if turn.length() < 1e-9 * size * size {
            return None;
        }
        let normal = turn.normalize();
        p.iter()
            .all(|q| (*q - middle).dot(normal).abs() < 1e-5 * size)
            .then_some((middle, normal))
    }
}
