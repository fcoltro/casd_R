/// Compressed Sparse Row (CSR) matrix builder accumulating `(row, col, value)` triplets.
#[derive(Debug, Clone)]
pub struct SparseTripletBuilder {
    dim: usize,
    triplets: Vec<(usize, usize, f64)>,
}

impl SparseTripletBuilder {
    pub fn new(dim: usize) -> Self {
        Self {
            dim,
            triplets: Vec::new(),
        }
    }

    pub fn with_capacity(dim: usize, cap: usize) -> Self {
        Self {
            dim,
            triplets: Vec::with_capacity(cap),
        }
    }

    #[inline]
    pub fn add(&mut self, row: usize, col: usize, val: f64) {
        if val != 0.0 && row < self.dim && col < self.dim {
            self.triplets.push((row, col, val));
        }
    }

    /// Adds `val` to `(row, col)` and, when `row != col`, symmetrically to `(col, row)`.
    #[inline]
    pub fn add_symmetric(&mut self, row: usize, col: usize, val: f64) {
        if val == 0.0 || row >= self.dim || col >= self.dim {
            return;
        }
        self.triplets.push((row, col, val));
        if row != col {
            self.triplets.push((col, row, val));
        }
    }

    /// Consumes the triplets, sorting and summing duplicate `(row, col)` entries into a `CsrMatrix`.
    pub fn build(mut self) -> CsrMatrix {
        self.triplets.sort_unstable_by_key(|&(r, c, _)| (r, c));

        let mut row_ptr = vec![0usize; self.dim + 1];
        let mut col_idx = Vec::with_capacity(self.triplets.len());
        let mut values = Vec::with_capacity(self.triplets.len());

        let mut iter = self.triplets.into_iter().peekable();
        for (r, ptr_slot) in row_ptr.iter_mut().enumerate().take(self.dim) {
            *ptr_slot = col_idx.len();
            while let Some(&(tr, tc, tv)) = iter.peek() {
                if tr != r {
                    break;
                }
                iter.next();
                let mut sum = tv;
                while let Some(&(nr, nc, nv)) = iter.peek() {
                    if nr == r && nc == tc {
                        sum += nv;
                        iter.next();
                    } else {
                        break;
                    }
                }
                if sum != 0.0 {
                    col_idx.push(tc);
                    values.push(sum);
                }
            }
        }
        row_ptr[self.dim] = col_idx.len();

        CsrMatrix {
            dim: self.dim,
            row_ptr,
            col_idx,
            values,
        }
    }
}

/// Square Compressed Sparse Row (CSR) matrix supporting fast SpMV, exact Skyline/Profile
/// Cholesky factorization (`solve_skyline_cholesky`), and Manteuffel-shifted Incomplete Cholesky
/// `IC(0)` Preconditioned Conjugate Gradient (`solve_pcg_ic0`).
#[derive(Debug, Clone)]
pub struct CsrMatrix {
    dim: usize,
    row_ptr: Vec<usize>,
    col_idx: Vec<usize>,
    values: Vec<f64>,
}

/// Diagnostic result returned by `CsrMatrix::solve_pcg_ic0`.
#[derive(Debug, Clone)]
pub struct PcgResult {
    pub solution: Vec<f64>,
    pub iterations: usize,
    pub relative_residual: f64,
    pub converged: bool,
}

impl CsrMatrix {
    #[inline]
    pub fn dim(&self) -> usize {
        self.dim
    }

    #[inline]
    pub fn nnz(&self) -> usize {
        self.values.len()
    }

    /// Computes `y = A * x`.
    pub fn matvec(&self, x: &[f64], y: &mut [f64]) {
        for (i, yi) in y.iter_mut().enumerate().take(self.dim) {
            let start = self.row_ptr[i];
            let end = self.row_ptr[i + 1];
            let mut sum = 0.0;
            for k in start..end {
                sum += self.values[k] * x[self.col_idx[k]];
            }
            *yi = sum;
        }
    }

    /// Exact **Sparse Skyline / Profile Cholesky** (`L * L^T = A`) solver for symmetric positive-definite
    /// matrices (ideal for multi-span B-spline & FEM systems with narrow band/profile structure and
    /// extreme `10^8+` penalty stiffness ratios where iterative solvers need many steps).
    pub fn solve_skyline_cholesky(&self, rhs: &[f64]) -> Result<Vec<f64>, &'static str> {
        let n = self.dim;
        if rhs.len() != n {
            return Err("RHS dimension mismatch");
        }
        if n == 0 {
            return Ok(Vec::new());
        }

        // 1. Determine first non-zero column per row (lower-triangle skyline envelope)
        let mut first_col = vec![0usize; n];
        let mut diag_offset = vec![0usize; n + 1];
        for i in 0..n {
            let start = self.row_ptr[i];
            let end = self.row_ptr[i + 1];
            let mut fc = i;
            for &c in &self.col_idx[start..end] {
                if c < fc {
                    fc = c;
                }
            }
            first_col[i] = fc;
            diag_offset[i + 1] = diag_offset[i] + (i - fc + 1);
        }

        // 2. Copy lower-triangle entries into contiguous row-profile storage
        let mut sky = vec![0.0; diag_offset[n]];
        for i in 0..n {
            let fc = first_col[i];
            let row_base = diag_offset[i];
            for k in self.row_ptr[i]..self.row_ptr[i + 1] {
                let c = self.col_idx[k];
                if c <= i {
                    sky[row_base + (c - fc)] = self.values[k];
                }
            }
        }

        // 3. In-place Cholesky factorization within the exact skyline envelope
        for i in 0..n {
            let fc_i = first_col[i];
            let base_i = diag_offset[i];
            for j in fc_i..=i {
                let fc_j = first_col[j];
                let base_j = diag_offset[j];
                let k_start = fc_i.max(fc_j);
                let mut sum = sky[base_i + (j - fc_i)];

                // Tight auto-vectorizable inner dot product
                let len = j - k_start;
                let si = &sky[(base_i + (k_start - fc_i))..(base_i + (k_start - fc_i) + len)];
                let sj = &sky[(base_j + (k_start - fc_j))..(base_j + (k_start - fc_j) + len)];
                for (&a, &b) in si.iter().zip(sj.iter()) {
                    sum -= a * b;
                }

                if i == j {
                    if sum <= 0.0 || !sum.is_finite() {
                        return Err("skyline matrix is not symmetric positive definite");
                    }
                    sky[base_i + (i - fc_i)] = sum.sqrt();
                } else {
                    let diag_j = sky[base_j + (j - fc_j)];
                    sky[base_i + (j - fc_i)] = sum / diag_j;
                }
            }
        }

        // 4. Forward substitution: L * y = rhs
        let mut y = vec![0.0; n];
        for i in 0..n {
            let fc_i = first_col[i];
            let base_i = diag_offset[i];
            let mut sum = rhs[i];
            let len = i - fc_i;
            let row_l = &sky[base_i..(base_i + len)];
            let y_slice = &y[fc_i..i];
            for (&lv, &yv) in row_l.iter().zip(y_slice.iter()) {
                sum -= lv * yv;
            }
            y[i] = sum / sky[base_i + len];
        }

        // 5. Backward substitution: L^T * x = y (axpy column sweep over lower skyline)
        let mut x = y;
        for i in (0..n).rev() {
            let fc_i = first_col[i];
            let base_i = diag_offset[i];
            let len = i - fc_i;
            let xi = x[i] / sky[base_i + len];
            x[i] = xi;
            let row_l = &sky[base_i..(base_i + len)];
            let x_slice = &mut x[fc_i..i];
            for (xv, &lv) in x_slice.iter_mut().zip(row_l.iter()) {
                *xv -= lv * xi;
            }
        }

        Ok(x)
    }

    /// Builds a Manteuffel-shifted zero-fill Incomplete Cholesky `IC(0)` factor `L`
    /// on the exact lower-triangle sparsity pattern of `self`.
    fn build_ic0(&self) -> IncompleteCholesky0 {
        let n = self.dim;
        let mut l_row_ptr = vec![0usize; n + 1];
        let mut l_col_idx = Vec::with_capacity(self.values.len() / 2 + n);
        let mut l_orig = Vec::with_capacity(self.values.len() / 2 + n);
        let mut diag_pos = vec![0usize; n];

        for i in 0..n {
            l_row_ptr[i] = l_col_idx.len();
            let mut has_diag = false;
            for k in self.row_ptr[i]..self.row_ptr[i + 1] {
                let c = self.col_idx[k];
                if c <= i {
                    if c == i {
                        diag_pos[i] = l_col_idx.len();
                        has_diag = true;
                    }
                    l_col_idx.push(c);
                    l_orig.push(self.values[k]);
                }
            }
            if !has_diag {
                diag_pos[i] = l_col_idx.len();
                l_col_idx.push(i);
                l_orig.push(1.0);
            }
        }
        l_row_ptr[n] = l_col_idx.len();

        // Attempt IC(0) with progressive Manteuffel diagonal shift until strictly positive pivots
        let shifts = [0.0, 1e-4, 1e-3, 1e-2, 0.1, 1.0];
        let mut l_val = l_orig.clone();
        let mut succeeded = false;

        for &shift in &shifts {
            l_val.copy_from_slice(&l_orig);
            if shift > 0.0 {
                for &dp in &diag_pos {
                    l_val[dp] *= 1.0 + shift;
                }
            }
            let mut ok = true;
            for i in 0..n {
                let rs = l_row_ptr[i];
                let re = l_row_ptr[i + 1];
                for p in rs..re {
                    let j = l_col_idx[p];
                    // Sparse merge dot product of row i (cols < j) and row j (cols < j)
                    let mut sum = l_val[p];
                    let mut pi = rs;
                    let mut pj = l_row_ptr[j];
                    let je = diag_pos[j];
                    while pi < p && pj < je {
                        let ci = l_col_idx[pi];
                        let cj = l_col_idx[pj];
                        if ci == cj {
                            sum -= l_val[pi] * l_val[pj];
                            pi += 1;
                            pj += 1;
                        } else if ci < cj {
                            pi += 1;
                        } else {
                            pj += 1;
                        }
                    }
                    if j == i {
                        if sum <= 1e-18 || !sum.is_finite() {
                            ok = false;
                            break;
                        }
                        l_val[p] = sum.sqrt();
                    } else {
                        l_val[p] = sum / l_val[diag_pos[j]];
                    }
                }
                if !ok {
                    break;
                }
            }
            if ok {
                succeeded = true;
                break;
            }
        }

        if !succeeded {
            // Safe diagonal Jacobi fallback
            l_val.fill(0.0);
            for i in 0..n {
                let d = l_orig[diag_pos[i]].abs().max(1e-12);
                l_val[diag_pos[i]] = d.sqrt();
            }
        }

        IncompleteCholesky0 {
            dim: n,
            row_ptr: l_row_ptr,
            col_idx: l_col_idx,
            values: l_val,
            diag_pos,
        }
    }

    /// Solves `A * x = b` using **Incomplete Cholesky `IC(0)` Preconditioned Conjugate Gradient**
    /// (O(nnz) memory and O(nnz) per iteration).
    pub fn solve_pcg_ic0(
        &self,
        rhs: &[f64],
        tol: f64,
        max_iters: usize,
    ) -> Result<PcgResult, &'static str> {
        let n = self.dim;
        if rhs.len() != n {
            return Err("RHS dimension mismatch");
        }
        if n == 0 {
            return Ok(PcgResult {
                solution: Vec::new(),
                iterations: 0,
                relative_residual: 0.0,
                converged: true,
            });
        }

        let rhs_norm = dot(rhs, rhs).sqrt();
        if rhs_norm <= 1e-30 {
            return Ok(PcgResult {
                solution: vec![0.0; n],
                iterations: 0,
                relative_residual: 0.0,
                converged: true,
            });
        }

        let ic0 = self.build_ic0();
        let mut x = vec![0.0; n];
        let mut r = rhs.to_vec();
        let mut z = vec![0.0; n];
        ic0.apply(&r, &mut z);
        let mut p = z.clone();
        let mut ap = vec![0.0; n];
        let rz_init = dot(&r, &z).max(1e-30);
        let mut rz_old = rz_init;

        let mut iters = 0;
        let mut rel_res = 1.0;

        for iter in 1..=max_iters {
            iters = iter;
            self.matvec(&p, &mut ap);
            let pap = dot(&p, &ap);
            if pap <= 1e-30 {
                break;
            }
            let alpha = rz_old / pap;
            for i in 0..n {
                x[i] += alpha * p[i];
                r[i] -= alpha * ap[i];
            }
            rel_res = dot(&r, &r).sqrt() / rhs_norm;
            ic0.apply(&r, &mut z);
            let rz_new = dot(&r, &z);
            let precond_rel = (rz_new.max(0.0) / rz_init).sqrt();
            if rel_res <= tol && precond_rel <= tol {
                return Ok(PcgResult {
                    solution: x,
                    iterations: iters,
                    relative_residual: rel_res.max(precond_rel),
                    converged: true,
                });
            }
            let beta = rz_new / rz_old.max(1e-30);
            for i in 0..n {
                p[i] = z[i] + beta * p[i];
            }
            rz_old = rz_new;
        }

        Ok(PcgResult {
            solution: x,
            iterations: iters,
            relative_residual: rel_res,
            converged: rel_res <= tol,
        })
    }
}

struct IncompleteCholesky0 {
    dim: usize,
    row_ptr: Vec<usize>,
    col_idx: Vec<usize>,
    values: Vec<f64>,
    diag_pos: Vec<usize>,
}

impl IncompleteCholesky0 {
    /// Solves `(L * L^T) * z = r`.
    fn apply(&self, r: &[f64], z: &mut [f64]) {
        let n = self.dim;
        // Forward: L * y = r
        for i in 0..n {
            let mut sum = r[i];
            let dp = self.diag_pos[i];
            for k in self.row_ptr[i]..dp {
                sum -= self.values[k] * z[self.col_idx[k]];
            }
            z[i] = sum / self.values[dp];
        }
        // Backward: L^T * z = y
        for i in (0..n).rev() {
            let dp = self.diag_pos[i];
            let zi = z[i] / self.values[dp];
            z[i] = zi;
            for k in self.row_ptr[i]..dp {
                z[self.col_idx[k]] -= self.values[k] * zi;
            }
        }
    }
}

#[inline]
fn dot(a: &[f64], b: &[f64]) -> f64 {
    a.iter().zip(b.iter()).map(|(&x, &y)| x * y).sum()
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn sparse_ic0_pcg_and_skyline_solve_2d_poisson_and_stiff_system_accurately() {
        // Build a 20x20 2D 5-point Poisson Laplacian (400 DOFs) + stiff 1e6 Dirichlet pins
        let m = 20usize;
        let n = m * m;
        let mut b = SparseTripletBuilder::new(n);
        let mut rhs = vec![0.0; n];

        for iy in 0..m {
            for ix in 0..m {
                let id = iy * m + ix;
                b.add(id, id, 4.0);
                if ix > 0 {
                    b.add(id, id - 1, -1.0);
                }
                if ix + 1 < m {
                    b.add(id, id + 1, -1.0);
                }
                if iy > 0 {
                    b.add(id, id - m, -1.0);
                }
                if iy + 1 < m {
                    b.add(id, id + m, -1.0);
                }
                if ix == 0 || ix + 1 == m || iy == 0 || iy + 1 == m {
                    b.add(id, id, 1e6);
                    rhs[id] = 1e6 * ((ix as f64) * 0.1 + (iy as f64) * 0.2);
                } else {
                    rhs[id] = 1.0;
                }
            }
        }

        let mat = b.build();
        let sky = mat.solve_skyline_cholesky(&rhs).unwrap();
        let pcg = mat.solve_pcg_ic0(&rhs, 1e-13, 200).unwrap();

        assert!(
            pcg.converged && pcg.iterations < 50,
            "IC(0)-PCG should converge rapidly: iters={}, res={:.3e}",
            pcg.iterations,
            pcg.relative_residual
        );

        let max_diff = sky
            .iter()
            .zip(pcg.solution.iter())
            .map(|(a, b)| (a - b).abs())
            .fold(0.0_f64, f64::max);
        assert!(
            max_diff < 1e-9,
            "Skyline vs IC(0)-PCG mismatch: {max_diff:.3e}"
        );
    }
}
