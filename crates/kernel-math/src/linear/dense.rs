/// Solves a symmetric positive-definite linear system `A * X = B` for multiple
/// right-hand-side columns (`rhs_cols`, e.g., 3 for X/Y/Z) via exact Cholesky (`L * L^T`)
/// factorization.
///
/// - `a` is an `n x n` row-major symmetric positive-definite matrix.
/// - `b` is an `n x rhs_cols` row-major matrix of right-hand sides.
/// - Returns `Ok(x)` as an `n x rhs_cols` row-major solution matrix, or `Err` if not SPD.
pub fn solve_spd_multi_rhs(
    n: usize,
    rhs_cols: usize,
    a: &[f64],
    b: &[f64],
) -> Result<Vec<f64>, &'static str> {
    if a.len() != n * n || b.len() != n * rhs_cols {
        return Err("matrix dimension mismatch");
    }
    if n == 0 {
        return Ok(Vec::new());
    }

    // Lower triangular factor L stored row-major
    let mut l = vec![0.0; n * n];
    for i in 0..n {
        for j in 0..=i {
            let mut sum = a[i * n + j];
            for k in 0..j {
                sum -= l[i * n + k] * l[j * n + k];
            }
            if i == j {
                if sum <= 0.0 || !sum.is_finite() {
                    return Err("matrix is not symmetric positive definite");
                }
                l[i * n + j] = sum.sqrt();
            } else {
                l[i * n + j] = sum / l[j * n + j];
            }
        }
    }

    // Forward substitution: L * Y = B
    let mut y = vec![0.0; n * rhs_cols];
    for col in 0..rhs_cols {
        for i in 0..n {
            let mut sum = b[i * rhs_cols + col];
            for k in 0..i {
                sum -= l[i * n + k] * y[k * rhs_cols + col];
            }
            y[i * rhs_cols + col] = sum / l[i * n + i];
        }
    }

    // Backward substitution: L^T * X = Y
    let mut x = vec![0.0; n * rhs_cols];
    for col in 0..rhs_cols {
        for i in (0..n).rev() {
            let mut sum = y[i * rhs_cols + col];
            for k in (i + 1)..n {
                sum -= l[k * n + i] * x[k * rhs_cols + col];
            }
            x[i * rhs_cols + col] = sum / l[i * n + i];
        }
    }

    Ok(x)
}

/// Solves `A * X = B` in place, for any square matrix, with partial pivoting: afterwards `b` is the
/// solution. Both are row-major, `n x n` and `n x cols`. `false` if a pivot is not larger than
/// `least`, that is, if the matrix is singular.
pub fn solve_dense(n: usize, a: &mut [f64], b: &mut [f64], cols: usize, least: f64) -> bool {
    for k in 0..n {
        let p = (k..n)
            .max_by(|&i, &j| a[i * n + k].abs().total_cmp(&a[j * n + k].abs()))
            .unwrap_or(k);
        let pivot = a[p * n + k];
        if !(pivot.abs() > least && pivot.is_finite()) {
            return false;
        }
        if p != k {
            for c in 0..n {
                a.swap(k * n + c, p * n + c);
            }
            for c in 0..cols {
                b.swap(k * cols + c, p * cols + c);
            }
        }
        for i in k + 1..n {
            let f = a[i * n + k] / pivot;
            if f != 0.0 {
                for c in k..n {
                    a[i * n + c] -= f * a[k * n + c];
                }
                for c in 0..cols {
                    b[i * cols + c] -= f * b[k * cols + c];
                }
            }
        }
    }
    for k in (0..n).rev() {
        for c in 0..cols {
            let s: f64 = (k + 1..n).map(|j| a[k * n + j] * b[j * cols + c]).sum();
            b[k * cols + c] = (b[k * cols + c] - s) / a[k * n + k];
        }
    }
    true
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn a_general_system_is_solved_and_a_singular_one_is_not() {
        let m = [0.0, 2.0, 1.0, 1.0, -1.0, 3.0, 4.0, 0.0, -2.0];
        let x = [1.0, -2.0, 0.5, 3.0, 7.0, 0.25];
        let mut b = [0.0; 6];
        for i in 0..3 {
            for c in 0..2 {
                b[i * 2 + c] = (0..3).map(|j| m[i * 3 + j] * x[j * 2 + c]).sum();
            }
        }
        assert!(solve_dense(3, &mut m.clone(), &mut b, 2, 1e-14));
        assert!(b.iter().zip(x).all(|(a, b)| (a - b).abs() < 1e-13));
        assert!(!solve_dense(
            2,
            &mut [1.0, 2.0, 2.0, 4.0],
            &mut [1.0, 1.0],
            1,
            1e-14
        ));
    }

    #[test]
    fn cholesky_solves_3x3_spd() {
        let a = [4.0, 12.0, -16.0, 12.0, 37.0, -43.0, -16.0, -43.0, 98.0];
        // True x = [1, 2, 3]^T -> b = [ -20, -43, 192 ]? Wait:
        // row0: 4*1 + 12*2 - 16*3 = 4 + 24 - 48 = -20
        // row1: 12*1 + 37*2 - 43*3 = 12 + 74 - 129 = -43
        // row2: -16*1 - 43*2 + 98*3 = -16 - 86 + 294 = 192
        let b = [-20.0, -43.0, 192.0];
        let x = solve_spd_multi_rhs(3, 1, &a, &b).unwrap();
        assert!((x[0] - 1.0).abs() < 1e-12);
        assert!((x[1] - 2.0).abs() < 1e-12);
        assert!((x[2] - 3.0).abs() < 1e-12);
    }
}
