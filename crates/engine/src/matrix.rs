//! Linear algebra for the MNA system `A·x = b`.
//!
//! The solver is hidden behind [`LinearSolver`] so a sparse implementation (KLU-style)
//! can be dropped in later for large boards without touching device code.

/// Row-major dense square matrix.
#[derive(Debug, Clone)]
pub struct DenseMatrix {
    n: usize,
    data: Vec<f64>,
}

impl DenseMatrix {
    pub fn new(n: usize) -> Self {
        Self { n, data: vec![0.0; n * n] }
    }

    #[inline]
    pub fn size(&self) -> usize {
        self.n
    }

    pub fn clear(&mut self) {
        self.data.iter_mut().for_each(|v| *v = 0.0);
    }

    #[inline]
    pub fn add(&mut self, row: usize, col: usize, value: f64) {
        self.data[row * self.n + col] += value;
    }

    #[inline]
    pub fn get(&self, row: usize, col: usize) -> f64 {
        self.data[row * self.n + col]
    }

    #[inline]
    pub fn set(&mut self, row: usize, col: usize, value: f64) {
        self.data[row * self.n + col] = value;
    }
}

/// Error returned when the system has no unique solution.
#[derive(Debug, Clone, PartialEq)]
pub struct SingularMatrix {
    /// Index of the unknown where elimination broke down.
    pub column: usize,
}

/// Abstraction over linear solvers.
pub trait LinearSolver: Send {
    /// Factorise `a` and solve for `b` in place (b becomes x).
    fn solve(&mut self, a: &DenseMatrix, b: &mut [f64]) -> Result<(), SingularMatrix>;
}

/// LU factorisation with partial (row) pivoting. O(n³) but cache friendly; fine for the
/// tens-to-low-hundreds of unknowns of a typical board.
#[derive(Debug, Default)]
pub struct DenseLu {
    lu: Vec<f64>,
    perm: Vec<usize>,
}

impl LinearSolver for DenseLu {
    fn solve(&mut self, a: &DenseMatrix, b: &mut [f64]) -> Result<(), SingularMatrix> {
        let n = a.size();
        debug_assert_eq!(b.len(), n);
        self.lu.clear();
        self.lu.extend_from_slice(&a.data);
        self.perm.clear();
        self.perm.extend(0..n);
        let lu = &mut self.lu;
        for k in 0..n {
            // Pivot search.
            let mut pivot_row = k;
            let mut pivot_abs = lu[k * n + k].abs();
            for r in (k + 1)..n {
                let v = lu[r * n + k].abs();
                if v > pivot_abs {
                    pivot_abs = v;
                    pivot_row = r;
                }
            }
            if pivot_abs < 1e-300 || !pivot_abs.is_finite() {
                return Err(SingularMatrix { column: k });
            }
            if pivot_row != k {
                for c in 0..n {
                    lu.swap(k * n + c, pivot_row * n + c);
                }
                self.perm.swap(k, pivot_row);
                b.swap(k, pivot_row);
            }
            let pivot = lu[k * n + k];
            let (upper, lower) = lu.split_at_mut((k + 1) * n);
            let row_k = &upper[k * n..k * n + n];
            for r in 0..(n - k - 1) {
                let row = &mut lower[r * n..r * n + n];
                let factor = row[k] / pivot;
                if factor == 0.0 {
                    continue;
                }
                row[k] = factor;
                for c in (k + 1)..n {
                    row[c] -= factor * row_k[c];
                }
                b[k + 1 + r] -= factor * b[k];
            }
        }
        // Back substitution.
        for k in (0..n).rev() {
            let mut sum = b[k];
            for c in (k + 1)..n {
                sum -= lu[k * n + c] * b[c];
            }
            b[k] = sum / lu[k * n + k];
        }
        Ok(())
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn solves_3x3() {
        let mut a = DenseMatrix::new(3);
        let vals = [[2.0, 1.0, -1.0], [-3.0, -1.0, 2.0], [-2.0, 1.0, 2.0]];
        for (r, row) in vals.iter().enumerate() {
            for (c, v) in row.iter().enumerate() {
                a.set(r, c, *v);
            }
        }
        let mut b = vec![8.0, -11.0, -3.0];
        DenseLu::default().solve(&a, &mut b).unwrap();
        assert!((b[0] - 2.0).abs() < 1e-12);
        assert!((b[1] - 3.0).abs() < 1e-12);
        assert!((b[2] + 1.0).abs() < 1e-12);
    }

    #[test]
    fn detects_singular() {
        let a = DenseMatrix::new(2);
        let mut b = vec![1.0, 1.0];
        assert!(DenseLu::default().solve(&a, &mut b).is_err());
    }
}
