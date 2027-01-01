//! Symmetric positive-definite banded solver used by the fill solver. The factorization is kept so
//! that many right-hand sides can be solved against one constraint layout.

#[derive(Debug, Clone)]
pub(crate) struct BandMatrix {
    dim: usize,
    half_band: usize,
    /// Row-major lower band: entry `(r, c)` lives at `r * (half_band + 1) + c + half_band - r`.
    data: Vec<f64>,
}

impl BandMatrix {
    pub(crate) fn zeros(dim: usize, half_band: usize) -> Self {
        let half_band = half_band.min(dim.saturating_sub(1));
        Self {
            dim,
            half_band,
            data: vec![0.0; dim * (half_band + 1)],
        }
    }

    /// Adds `val` at `(r, c)`; entries above the diagonal are ignored (symmetric storage).
    #[inline]
    pub(crate) fn add(&mut self, r: usize, c: usize, val: f64) {
        if c <= r {
            self.data[r * (self.half_band + 1) + c + self.half_band - r] += val;
        }
    }

    /// In-place Cholesky factorization `A = L Lᵀ`.
    pub(crate) fn factor(mut self) -> Result<BandCholesky, &'static str> {
        let (n, b) = (self.dim, self.half_band);
        let w = b + 1;
        for r in 0..n {
            let (done, rest) = self.data.split_at_mut(r * w);
            let row = &mut rest[..w];
            let c0 = r.saturating_sub(b);
            for c in c0..r {
                // Columns shared by rows r and c start at c0 because c0 >= c - b.
                let len = c - c0;
                let rs = c0 + b - r;
                let cs = c0 + b - c;
                let prior = &done[c * w..(c + 1) * w];
                let dot: f64 = row[rs..rs + len]
                    .iter()
                    .zip(&prior[cs..cs + len])
                    .map(|(a, b)| a * b)
                    .sum();
                row[rs + len] = (row[rs + len] - dot) / prior[b];
            }
            let sq: f64 = row[c0 + b - r..b].iter().map(|x| x * x).sum();
            let pivot = row[b] - sq;
            if !pivot.is_finite() || pivot <= 0.0 {
                return Err("fill system is not symmetric positive definite");
            }
            row[b] = pivot.sqrt();
        }
        Ok(BandCholesky(self))
    }
}

#[derive(Debug, Clone)]
pub(crate) struct BandCholesky(BandMatrix);

impl BandCholesky {
    pub(crate) fn solve(&self, rhs: &[f64]) -> Vec<f64> {
        let (n, b) = (self.0.dim, self.0.half_band);
        let w = b + 1;
        let mut x = rhs.to_vec();
        for r in 0..n {
            let c0 = r.saturating_sub(b);
            let row = &self.0.data[r * w..(r + 1) * w];
            let dot: f64 = row[c0 + b - r..b]
                .iter()
                .zip(&x[c0..r])
                .map(|(a, b)| a * b)
                .sum();
            x[r] = (x[r] - dot) / row[b];
        }
        for r in (0..n).rev() {
            let c0 = r.saturating_sub(b);
            let row = &self.0.data[r * w..(r + 1) * w];
            x[r] /= row[b];
            let xr = x[r];
            for (xc, l) in x[c0..r].iter_mut().zip(&row[c0 + b - r..b]) {
                *xc -= l * xr;
            }
        }
        x
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn band_cholesky_solves_fourth_difference_system() {
        let n = 40;
        let mut m = BandMatrix::zeros(n, 2);
        for i in 0..n {
            m.add(i, i, 6.5);
            if i >= 1 {
                m.add(i, i - 1, -4.0);
            }
            if i >= 2 {
                m.add(i, i - 2, 1.0);
            }
        }
        let expected: Vec<f64> = (0..n).map(|i| (i as f64 * 0.37).sin()).collect();
        let at = |i: i64| -> f64 {
            usize::try_from(i).ok().and_then(|k| expected.get(k)).copied().unwrap_or(0.0)
        };
        let rhs: Vec<f64> = (0..n as i64)
            .map(|i| {
                6.5 * at(i) - 4.0 * (at(i - 1) + at(i + 1)) + at(i - 2) + at(i + 2)
            })
            .collect();
        let x = m.factor().unwrap().solve(&rhs);
        for (a, b) in x.iter().zip(&expected) {
            assert!((a - b).abs() < 1e-12);
        }
        let mut bad = BandMatrix::zeros(2, 1);
        bad.add(0, 0, 1.0);
        bad.add(1, 1, 1.0);
        bad.add(1, 0, 2.0);
        assert!(bad.factor().is_err());
    }
}
