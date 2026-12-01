use crate::vec::{DVec3, DVec4};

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

/// Finds the knot span index `i` such that `knots[i] <= u < knots[i + 1]`
/// (Piegl & Tiller, Algorithm A2.1), handling degenerate trailing knot multiplicities safely.
pub fn find_knot_span(n_ctrl: usize, degree: usize, u: f64, knots: &[f64]) -> usize {
    let mut n = n_ctrl - 1;
    if u >= knots[n + 1] {
        while n > degree && knots[n] >= knots[n + 1] {
            n -= 1;
        }
        return n;
    }
    if u <= knots[degree] {
        let mut d = degree;
        while d < n && knots[d + 1] <= knots[d] {
            d += 1;
        }
        return d;
    }
    let mut low = degree;
    let mut high = n + 1;
    let mut mid = (low + high) / 2;
    while u < knots[mid] || u >= knots[mid + 1] {
        if u < knots[mid] {
            high = mid;
        } else {
            low = mid;
        }
        mid = (low + high) / 2;
    }
    mid
}

/// Zero-allocation stack-allocated B-spline basis derivative evaluator for `degree <= MAX_BEZIER_DEGREE`
/// and `max_deriv <= 3` (Piegl & Tiller, Algorithm A2.3).
pub fn bspline_basis_derivs_stack(
    span: usize,
    u: f64,
    degree: usize,
    knots: &[f64],
) -> [[f64; MAX_BEZIER_DEGREE + 1]; 4] {
    assert!(degree <= MAX_BEZIER_DEGREE);
    let p = degree;
    let n = 3usize.min(p);
    let mut ndu = [[0.0; MAX_BEZIER_DEGREE + 1]; MAX_BEZIER_DEGREE + 1];
    let mut left = [0.0; MAX_BEZIER_DEGREE + 1];
    let mut right = [0.0; MAX_BEZIER_DEGREE + 1];

    ndu[0][0] = 1.0;
    for j in 1..=p {
        left[j] = u - knots[span + 1 - j];
        right[j] = knots[span + j] - u;
        let mut saved = 0.0;
        for r in 0..j {
            ndu[j][r] = right[r + 1] + left[j - r];
            let temp = if ndu[j][r].abs() > 1e-15 {
                ndu[r][j - 1] / ndu[j][r]
            } else {
                0.0
            };
            ndu[r][j] = saved + right[r + 1] * temp;
            saved = left[j - r] * temp;
        }
        ndu[j][j] = saved;
    }

    let mut ders = [[0.0; MAX_BEZIER_DEGREE + 1]; 4];
    for j in 0..=p {
        ders[0][j] = ndu[j][p];
    }

    let mut a = [[0.0; MAX_BEZIER_DEGREE + 1]; 2];
    for r in 0..=p {
        let mut s1 = 0usize;
        let mut s2 = 1usize;
        a[0][0] = 1.0;
        for k in 1..=n {
            let mut d = 0.0;
            let rk = r as isize - k as isize;
            let pk = (p - k) as isize;
            if r >= k {
                let denom = ndu[(pk + 1) as usize][rk as usize];
                a[s2][0] = if denom.abs() > 1e-15 { a[s1][0] / denom } else { 0.0 };
                d = a[s2][0] * ndu[rk as usize][pk as usize];
            }
            let j1 = if rk >= -1 { 1 } else { (-rk) as usize };
            let j2 = if (r as isize - 1) <= pk { k - 1 } else { p - r };
            for j in j1..=j2 {
                let denom = ndu[(pk + 1) as usize][(rk + j as isize) as usize];
                a[s2][j] = if denom.abs() > 1e-15 {
                    (a[s1][j] - a[s1][j - 1]) / denom
                } else {
                    0.0
                };
                d += a[s2][j] * ndu[(rk + j as isize) as usize][pk as usize];
            }
            if (r as isize) <= pk {
                let denom = ndu[(pk + 1) as usize][r];
                a[s2][k] = if denom.abs() > 1e-15 { -a[s1][k - 1] / denom } else { 0.0 };
                d += a[s2][k] * ndu[r][pk as usize];
            }
            ders[k][r] = d;
            std::mem::swap(&mut s1, &mut s2);
        }
    }

    let mut r = p as f64;
    for (k, row) in ders.iter_mut().enumerate().take(n + 1).skip(1) {
        for val in row.iter_mut().take(p + 1) {
            *val *= r;
        }
        r *= (p - k) as f64;
    }

    ders
}

/// Evaluates non-zero B-spline basis functions and their derivatives up to `max_deriv`
/// (Piegl & Tiller, Algorithm A2.3).
/// Returns `ders[k][j]` for `k in 0..=max_deriv` and `j in 0..=degree`.
pub fn bspline_basis_derivs(
    span: usize,
    u: f64,
    degree: usize,
    max_deriv: usize,
    knots: &[f64],
) -> Vec<Vec<f64>> {
    let p = degree;
    let n = max_deriv.min(p);
    let mut ndu = vec![vec![0.0; p + 1]; p + 1];
    let mut left = vec![0.0; p + 1];
    let mut right = vec![0.0; p + 1];

    ndu[0][0] = 1.0;
    for j in 1..=p {
        left[j] = u - knots[span + 1 - j];
        right[j] = knots[span + j] - u;
        let mut saved = 0.0;
        for r in 0..j {
            ndu[j][r] = right[r + 1] + left[j - r];
            let temp = ndu[r][j - 1] / ndu[j][r];
            ndu[r][j] = saved + right[r + 1] * temp;
            saved = left[j - r] * temp;
        }
        ndu[j][j] = saved;
    }

    let mut ders = vec![vec![0.0; p + 1]; max_deriv + 1];
    for j in 0..=p {
        ders[0][j] = ndu[j][p];
    }

    let mut a = vec![vec![0.0; p + 1]; 2];
    for r in 0..=p {
        let mut s1 = 0usize;
        let mut s2 = 1usize;
        a[0][0] = 1.0;
        for k in 1..=n {
            let mut d = 0.0;
            let rk = r as isize - k as isize;
            let pk = (p - k) as isize;
            if r >= k {
                a[s2][0] = a[s1][0] / ndu[(pk + 1) as usize][rk as usize];
                d = a[s2][0] * ndu[rk as usize][pk as usize];
            }
            let j1 = if rk >= -1 { 1 } else { (-rk) as usize };
            let j2 = if (r as isize - 1) <= pk {
                k - 1
            } else {
                p - r
            };
            for j in j1..=j2 {
                a[s2][j] = (a[s1][j] - a[s1][j - 1])
                    / ndu[(pk + 1) as usize][(rk + j as isize) as usize];
                d += a[s2][j] * ndu[(rk + j as isize) as usize][pk as usize];
            }
            if (r as isize) <= pk {
                a[s2][k] = -a[s1][k - 1] / ndu[(pk + 1) as usize][r];
                d += a[s2][k] * ndu[r][pk as usize];
            }
            ders[k][r] = d;
            std::mem::swap(&mut s1, &mut s2);
        }
    }

    let mut r = p as f64;
    for (k, row) in ders.iter_mut().enumerate().take(n + 1).skip(1) {
        for val in row.iter_mut().take(p + 1) {
            *val *= r;
        }
        r *= (p - k) as f64;
    }

    ders
}

/// Converts homogeneous curve derivatives `[C^w, (C^w)', (C^w)'', (C^w)''']`
/// into Cartesian 3D derivatives `[C, C', C'', C''']` via the exact Leibniz quotient rule.
pub fn rational_curve_derivs(hom: [DVec4; 4]) -> [DVec3; 4] {
    const BINOM: [[f64; 4]; 4] = [
        [1.0, 0.0, 0.0, 0.0],
        [1.0, 1.0, 0.0, 0.0],
        [1.0, 2.0, 1.0, 0.0],
        [1.0, 3.0, 3.0, 1.0],
    ];
    let w0 = hom[0].w;
    let inv_w = 1.0 / w0;
    let mut c = [DVec3::ZERO; 4];
    for k in 0..4 {
        let mut v = hom[k].truncate();
        for i in 1..=k {
            v -= BINOM[k][i] * hom[i].w * c[k - i];
        }
        c[k] = v * inv_w;
    }
    c
}

/// Converts homogeneous surface partial derivatives `hom[k][l]` (for `k + l <= 3`)
/// into Cartesian 3D partial derivatives `s[k][l]` via the exact 2D Leibniz rule.
pub fn rational_surface_derivs(hom: &[[DVec4; 4]; 4]) -> [[DVec3; 4]; 4] {
    const BINOM: [[f64; 4]; 4] = [
        [1.0, 0.0, 0.0, 0.0],
        [1.0, 1.0, 0.0, 0.0],
        [1.0, 2.0, 1.0, 0.0],
        [1.0, 3.0, 3.0, 1.0],
    ];
    let inv_w = 1.0 / hom[0][0].w;
    let mut s = [[DVec3::ZERO; 4]; 4];
    for k in 0..4 {
        for l in 0..(4 - k) {
            let mut v = hom[k][l].truncate();
            for i in 0..=k {
                for j in 0..=l {
                    if i == 0 && j == 0 {
                        continue;
                    }
                    v -= BINOM[k][i] * BINOM[l][j] * hom[i][j].w * s[k - i][l - j];
                }
            }
            s[k][l] = v * inv_w;
        }
    }
    s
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

    #[test]
    fn bspline_matches_bernstein_on_clamped_single_span() {
        let deg = 5;
        let knots = [0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 1.0, 1.0, 1.0, 1.0, 1.0, 1.0];
        let u = 0.42;
        let span = find_knot_span(deg + 1, deg, u, &knots);
        let bs = bspline_basis_derivs(span, u, deg, 3, &knots);
        let bz = bernstein_all_derivs(deg, u);
        for k in 0..=3 {
            for i in 0..=deg {
                assert!((bs[k][i] - bz[k][i]).abs() < 1e-11);
            }
        }
    }
}
