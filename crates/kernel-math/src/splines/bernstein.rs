//! The Bernstein basis of Bézier curves and surfaces.

/// Maximum supported single-span Class-A Bézier degree (covers Degree 5 G2, Degree 7 G3, up to Degree 11).
pub const MAX_BEZIER_DEGREE: usize = 11;

/// Evaluates all Bernstein basis polynomials of `degree` at `t` in `[0, 1]`.
#[inline]
pub fn bernstein_values(degree: usize, t: f64) -> [f64; MAX_BEZIER_DEGREE + 1] {
    debug_assert!(degree <= MAX_BEZIER_DEGREE);
    let mut b = [0.0; MAX_BEZIER_DEGREE + 1];
    b[0] = 1.0;
    let u = 1.0 - t;
    for j in 1..=degree {
        let mut saved = 0.0;
        for slot in b.iter_mut().take(j) {
            let temp = *slot;
            *slot = saved + u * temp;
            saved = t * temp;
        }
        b[j] = saved;
    }
    b
}

/// Evaluates all Bernstein basis functions and their 1st, 2nd, and 3rd derivatives
/// at `t` without division by `t` or `(1 - t)` (exact at endpoints `t = 0` and `t = 1`).
///
/// Returns `ders[k][i]` = $d^k/dt^k B_{i, \text{degree}}(t)$ for `k in 0..=3`, `i in 0..=degree`.
pub fn bernstein_all_derivs(degree: usize, t: f64) -> [[f64; MAX_BEZIER_DEGREE + 1]; 4] {
    assert!(
        degree <= MAX_BEZIER_DEGREE,
        "degree {degree} exceeds MAX_BEZIER_DEGREE ({MAX_BEZIER_DEGREE})"
    );
    let mut out = [[0.0; MAX_BEZIER_DEGREE + 1]; 4];

    // 0th derivative: B_{i, n}(t)
    out[0] = bernstein_values(degree, t);

    // 1st derivative: n * (B_{i-1, n-1} - B_{i, n-1})
    if degree >= 1 {
        let b1 = bernstein_values(degree - 1, t);
        let f1 = degree as f64;
        for i in 0..=degree {
            let left = if i > 0 { b1[i - 1] } else { 0.0 };
            let right = if i < degree { b1[i] } else { 0.0 };
            out[1][i] = f1 * (left - right);
        }
    }

    // 2nd derivative: n*(n-1) * (B_{i-2, n-2} - 2 B_{i-1, n-2} + B_{i, n-2})
    if degree >= 2 {
        let b2 = bernstein_values(degree - 2, t);
        let f2 = (degree * (degree - 1)) as f64;
        let m = degree - 2;
        for i in 0..=degree {
            let c0 = if i >= 2 && i - 2 <= m { b2[i - 2] } else { 0.0 };
            let c1 = if i >= 1 && i - 1 <= m { b2[i - 1] } else { 0.0 };
            let c2 = if i <= m { b2[i] } else { 0.0 };
            out[2][i] = f2 * (c0 - 2.0 * c1 + c2);
        }
    }

    // 3rd derivative: n*(n-1)*(n-2) * (B_{i-3, n-3} - 3 B_{i-2, n-3} + 3 B_{i-1, n-3} - B_{i, n-3})
    if degree >= 3 {
        let b3 = bernstein_values(degree - 3, t);
        let f3 = (degree * (degree - 1) * (degree - 2)) as f64;
        let m = degree - 3;
        for i in 0..=degree {
            let c0 = if i >= 3 && i - 3 <= m { b3[i - 3] } else { 0.0 };
            let c1 = if i >= 2 && i - 2 <= m { b3[i - 2] } else { 0.0 };
            let c2 = if i >= 1 && i - 1 <= m { b3[i - 1] } else { 0.0 };
            let c3 = if i <= m { b3[i] } else { 0.0 };
            out[3][i] = f3 * (c0 - 3.0 * c1 + 3.0 * c2 - c3);
        }
    }

    out
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn bernstein_partition_of_unity_and_finite_diff() {
        for deg in 1..=9 {
            let t = 0.37;
            let h = 1e-5;
            let d = bernstein_all_derivs(deg, t);
            let sum: f64 = d[0][..=deg].iter().sum();
            assert!((sum - 1.0).abs() < 1e-13, "deg={deg}, sum={sum}");

            let dp = bernstein_all_derivs(deg, t + h);
            let dm = bernstein_all_derivs(deg, t - h);
            for i in 0..=deg {
                let fd1 = (dp[0][i] - dm[0][i]) / (2.0 * h);
                let fd2 = (dp[1][i] - dm[1][i]) / (2.0 * h);
                let fd3 = (dp[2][i] - dm[2][i]) / (2.0 * h);
                assert!((d[1][i] - fd1).abs() < 1e-7, "d1 mismatch deg={deg} i={i}");
                assert!((d[2][i] - fd2).abs() < 1e-6, "d2 mismatch deg={deg} i={i}");
                assert!((d[3][i] - fd3).abs() < 1e-5, "d3 mismatch deg={deg} i={i}");
            }
        }
    }
}
