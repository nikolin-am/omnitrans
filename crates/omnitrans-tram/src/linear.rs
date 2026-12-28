//! A small dense solver.

/// Solve `n` equations in `n` unknowns; each row is `n` coefficients and the right-hand side.
pub(crate) fn solve<const N: usize, const M: usize>(mut a: [[f64; M]; N]) -> [f64; N] {
    const { assert!(M == N + 1) };
    for col in 0..N {
        let pivot = (col..N)
            .max_by(|&i, &j| a[i][col].abs().total_cmp(&a[j][col].abs()))
            .unwrap_or(col);
        a.swap(col, pivot);
        let top = a[col];
        for row in a.iter_mut().skip(col + 1) {
            let f = row[col] / top[col];
            for (x, t) in row.iter_mut().zip(top).skip(col) {
                *x -= f * t;
            }
        }
    }
    let mut x = [0.0; N];
    for i in (0..N).rev() {
        let rest: f64 = (i + 1..N).map(|j| a[i][j] * x[j]).sum();
        x[i] = (a[i][N] - rest) / a[i][i];
    }
    x
}
