//! The basis functions of B-splines and their derivatives.

use crate::splines::bernstein::MAX_BEZIER_DEGREE;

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
                a[s2][0] = if denom.abs() > 1e-15 {
                    a[s1][0] / denom
                } else {
                    0.0
                };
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
                a[s2][k] = if denom.abs() > 1e-15 {
                    -a[s1][k - 1] / denom
                } else {
                    0.0
                };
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
            let j2 = if (r as isize - 1) <= pk { k - 1 } else { p - r };
            for j in j1..=j2 {
                a[s2][j] =
                    (a[s1][j] - a[s1][j - 1]) / ndu[(pk + 1) as usize][(rk + j as isize) as usize];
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

#[cfg(test)]
mod tests {
    use super::*;
    use crate::splines::bernstein::bernstein_all_derivs;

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
